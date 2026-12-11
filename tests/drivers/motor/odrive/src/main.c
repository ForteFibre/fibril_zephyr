/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 */

#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/can/can_fake.h>
#include <zephyr/fff.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include <drivers/motor.h>
#include <drivers/motor/odrive.h>

#define AXIS0_NODE_ID 0U
#define AXIS1_NODE_ID 5U

#define CMD_HEARTBEAT 0x001U
#define CMD_ESTOP 0x002U
#define CMD_GET_ERROR 0x003U
#define CMD_SET_AXIS_STATE 0x007U
#define CMD_GET_ENCODER_ESTIMATES 0x009U
#define CMD_SET_CONTROLLER_MODE 0x00BU
#define CMD_SET_INPUT_POS 0x00CU
#define CMD_SET_INPUT_VEL 0x00DU
#define CMD_SET_INPUT_TORQUE 0x00EU
#define CMD_GET_IQ 0x014U
#define CMD_GET_TEMPERATURE 0x015U
#define CMD_CLEAR_ERRORS 0x018U
#define CMD_SET_LIMITS 0x00FU
#define CMD_SET_TRAJ_VEL_LIMIT 0x011U
#define CMD_SET_ABSOLUTE_POSITION 0x019U
#define CMD_SET_POS_GAIN 0x01AU
#define CMD_GET_TORQUES 0x01CU

#define NODE_SHIFT 5U
#define CMD_MASK 0x1FU

#define PI 3.14159265358979F

/* Long enough for the driver to work through every arming stage. */
#define ARM_MS (CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS * 6)
/* One command interval plus slack, for tests that count frames per interval. */
#define TICK_MS (CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS + 2)
/* The callbacks run on the bus work queue, so give it a chance to be scheduled. */
#define DISPATCH_MS 20

static const struct device * const test_can = DEVICE_DT_GET(DT_NODELABEL(test_can0));
static const struct device * const test_can1 = DEVICE_DT_GET(DT_NODELABEL(test_can1));
static const struct device * const test_can2 = DEVICE_DT_GET(DT_NODELABEL(test_can2));
static const struct device * const axis0 = DEVICE_DT_GET(DT_NODELABEL(axis0));
static const struct device * const axis1 = DEVICE_DT_GET(DT_NODELABEL(axis1));
static const struct device * const multi_axis7 = DEVICE_DT_GET(DT_NODELABEL(multi_axis7));
static const struct device * const multi_axis8 = DEVICE_DT_GET(DT_NODELABEL(multi_axis8));

#define MULTI_AXIS7_NODE_ID 7U
#define MULTI_AXIS8_NODE_ID 8U
/* The node ID the run-time slot tests give slot 0. */
#define SLOT_NODE_ID 9U

#define CAPTURE_MAX 32

static struct can_frame captured[CAPTURE_MAX];
static const struct device * captured_dev[CAPTURE_MAX];
static size_t captured_count;

/* Every receive filter added on any of the fake controllers. */
struct rx_filter_entry
{
  const struct device * dev;
  can_rx_callback_t callback;
  void * user_data;
  struct can_filter filter;
};

static struct rx_filter_entry rx_filters[32];
static size_t rx_filter_count;

/* Frames with this command are refused at queueing, as a full controller does. */
static uint16_t refuse_cmd;
static size_t refuse_count;
/* Frames with this command are queued but reported lost on the wire. */
static uint16_t lose_cmd;
static size_t lose_count;
/*
 * Frames whose command bit is set here are queued but not reported sent until
 * released, oldest first.
 */
static uint32_t hold_cmds;
static size_t hold_count;
static can_tx_callback_t held_callbacks[4];
static void * held_user_data[4];
static size_t held_count;
/*
 * TX mailboxes the fake has, or 0 for unlimited. A command interval runs
 * within one tick of native_sim's clock, so a mailbox is freed by the next
 * tick.
 */
static size_t mailboxes;
static int64_t mailbox_tick;
static size_t mailbox_used;

DEFINE_FFF_GLOBALS;

static int test_fake_can_add_rx_filter(
  const struct device * dev, can_rx_callback_t callback, void * user_data,
  const struct can_filter * filter)
{
  if (rx_filter_count >= ARRAY_SIZE(rx_filters)) {
    return -ENOSPC;
  }

  rx_filters[rx_filter_count] = (struct rx_filter_entry){
    .dev = dev,
    .callback = callback,
    .user_data = user_data,
    .filter = *filter,
  };
  rx_filter_count++;

  return (int)rx_filter_count;
}

/* Receive filters on dev that take every frame from node_id. */
static size_t count_node_filters(const struct device * dev, uint8_t node_id)
{
  size_t count = 0;

  for (size_t i = 0; i < rx_filter_count; ++i) {
    if ((rx_filters[i].dev == dev) &&
        (rx_filters[i].filter.id == ((uint32_t)node_id << NODE_SHIFT)) &&
        (rx_filters[i].filter.mask == 0x7E0U) && (rx_filters[i].filter.flags == 0U)) {
      count++;
    }
  }

  return count;
}

static int test_fake_can_send(
  const struct device * dev, const struct can_frame * frame, k_timeout_t timeout,
  can_tx_callback_t callback, void * user_data)
{
  const uint16_t cmd = (uint16_t)(frame->id & 0x1FU);
  int error = 0;

  ARG_UNUSED(timeout);

  if ((refuse_count > 0U) && (cmd == refuse_cmd)) {
    refuse_count--;
    return -EAGAIN;
  }

  if (mailboxes != 0U) {
    const int64_t tick = k_uptime_ticks();

    if (tick != mailbox_tick) {
      mailbox_tick = tick;
      mailbox_used = 0;
    }

    if (mailbox_used >= mailboxes) {
      return -EAGAIN;
    }

    mailbox_used++;
  }

  if ((lose_count > 0U) && (cmd == lose_cmd)) {
    lose_count--;
    error = -EIO;
  }

  if (captured_count < CAPTURE_MAX) {
    captured[captured_count] = *frame;
    captured_dev[captured_count] = dev;
  }

  captured_count++;

  zassert_not_null(callback, "can_send() without a completion callback waits for the wire");

  if ((hold_count > 0U) && ((hold_cmds & BIT(cmd)) != 0U) &&
      (held_count < ARRAY_SIZE(held_callbacks))) {
    hold_count--;
    held_callbacks[held_count] = callback;
    held_user_data[held_count] = user_data;
    held_count++;
    return 0;
  }

  callback(dev, error, user_data);

  return 0;
}

static int test_fake_can_start(const struct device * dev)
{
  return (dev == test_can2) ? -EALREADY : 0;
}

static int odrive_test_init(void)
{
  fake_can_add_rx_filter_fake.custom_fake = test_fake_can_add_rx_filter;
  fake_can_send_fake.custom_fake = test_fake_can_send;
  fake_can_start_fake.custom_fake = test_fake_can_start;

  return 0;
}

SYS_INIT(odrive_test_init, PRE_KERNEL_1, 0);

static uint8_t frame_node_id(const struct can_frame * frame)
{
  return (uint8_t)((frame->id >> NODE_SHIFT) & 0x3FU);
}

static uint16_t frame_cmd(const struct can_frame * frame)
{
  return (uint16_t)(frame->id & CMD_MASK);
}

static float frame_float(const struct can_frame * frame, size_t offset)
{
  const uint32_t bits = sys_get_le32(&frame->data[offset]);
  float value;

  memcpy(&value, &bits, sizeof(value));

  return value;
}

static void clear_captures(void)
{
  captured_count = 0;
  memset(captured, 0, sizeof(captured));
  memset(captured_dev, 0, sizeof(captured_dev));
}

static const struct can_frame * find_frame(uint8_t node_id, uint16_t cmd)
{
  for (size_t i = 0; i < MIN(captured_count, (size_t)CAPTURE_MAX); ++i) {
    if ((frame_node_id(&captured[i]) == node_id) && (frame_cmd(&captured[i]) == cmd)) {
      return &captured[i];
    }
  }

  return NULL;
}

static size_t count_frames(uint8_t node_id, uint16_t cmd)
{
  size_t count = 0;

  for (size_t i = 0; i < MIN(captured_count, (size_t)CAPTURE_MAX); ++i) {
    if ((frame_node_id(&captured[i]) == node_id) && (frame_cmd(&captured[i]) == cmd)) {
      count++;
    }
  }

  return count;
}

static size_t count_frames_on(const struct device * dev, uint8_t node_id, uint16_t cmd)
{
  size_t count = 0;

  for (size_t i = 0; i < MIN(captured_count, (size_t)CAPTURE_MAX); ++i) {
    if ((captured_dev[i] == dev) && (frame_node_id(&captured[i]) == node_id) &&
        (frame_cmd(&captured[i]) == cmd)) {
      count++;
    }
  }

  return count;
}

static size_t count_axis_state_requests(uint8_t node_id, enum odrive_axis_state state)
{
  size_t count = 0;

  for (size_t i = 0; i < MIN(captured_count, (size_t)CAPTURE_MAX); ++i) {
    if ((frame_node_id(&captured[i]) == node_id) &&
        (frame_cmd(&captured[i]) == CMD_SET_AXIS_STATE) &&
        (sys_get_le32(&captured[i].data[0]) == (uint32_t)state)) {
      count++;
    }
  }

  return count;
}

/* Index of the first frame matching cmd, or SIZE_MAX. Used to assert ordering. */
static size_t index_of(uint8_t node_id, uint16_t cmd)
{
  for (size_t i = 0; i < MIN(captured_count, (size_t)CAPTURE_MAX); ++i) {
    if ((frame_node_id(&captured[i]) == node_id) && (frame_cmd(&captured[i]) == cmd)) {
      return i;
    }
  }

  return SIZE_MAX;
}

/* Deliver a frame received on dev to every filter there that takes it. */
static void inject_on(
  const struct device * dev, uint8_t node_id, uint16_t cmd, const uint8_t data[8], uint8_t len)
{
  struct can_frame frame = {
    .id = ((uint32_t)node_id << NODE_SHIFT) | cmd,
    .dlc = can_bytes_to_dlc(len),
    .flags = 0,
  };

  memcpy(frame.data, data, len);

  for (size_t i = 0; i < rx_filter_count; ++i) {
    const struct can_filter * filter = &rx_filters[i].filter;

    if ((rx_filters[i].dev == dev) && ((filter->flags & CAN_FILTER_IDE) == 0U) &&
        ((frame.id & filter->mask) == (filter->id & filter->mask))) {
      rx_filters[i].callback(dev, &frame, rx_filters[i].user_data);
    }
  }
}

static void inject(uint8_t node_id, uint16_t cmd, const uint8_t data[8], uint8_t len)
{
  inject_on(test_can, node_id, cmd, data, len);
}

static void inject_heartbeat_on(
  const struct device * dev, uint8_t node_id, enum odrive_axis_state state)
{
  uint8_t data[8] = {0};

  data[4] = (uint8_t)state;
  inject_on(dev, node_id, CMD_HEARTBEAT, data, 8U);
}

static void inject_heartbeat_with_trajectory(
  uint8_t node_id, enum odrive_axis_state state, uint32_t errors, bool trajectory_done)
{
  uint8_t data[8] = {0};

  sys_put_le32(errors, &data[0]);
  data[4] = (uint8_t)state;
  data[5] = (uint8_t)ODRIVE_PROCEDURE_RESULT_SUCCESS;
  data[6] = trajectory_done ? 0x01U : 0x00U;

  inject(node_id, CMD_HEARTBEAT, data, 8U);
}

static void inject_heartbeat(uint8_t node_id, enum odrive_axis_state state, uint32_t errors)
{
  inject_heartbeat_with_trajectory(node_id, state, errors, false);
}

static void inject_estimates(uint8_t node_id, float position, float velocity)
{
  uint8_t data[8] = {0};
  uint32_t bits;

  memcpy(&bits, &position, sizeof(bits));
  sys_put_le32(bits, &data[0]);
  memcpy(&bits, &velocity, sizeof(bits));
  sys_put_le32(bits, &data[4]);

  inject(node_id, CMD_GET_ENCODER_ESTIMATES, data, 8U);
}

/* Report the oldest held frame sent, or lost with error. */
static void complete_held_frame(int error)
{
  zassert_true(held_count > 0U, "no frame is being held");

  const can_tx_callback_t callback = held_callbacks[0];
  void * const user_data = held_user_data[0];

  held_count--;
  memmove(&held_callbacks[0], &held_callbacks[1], held_count * sizeof(held_callbacks[0]));
  memmove(&held_user_data[0], &held_user_data[1], held_count * sizeof(held_user_data[0]));
  callback(test_can, error, user_data);
}

static void release_held_frame(void)
{
  complete_held_frame(0);
}

static void inject_error(uint8_t node_id, uint32_t active_errors, uint32_t disarm_reason)
{
  uint8_t data[8] = {0};

  sys_put_le32(active_errors, &data[0]);
  sys_put_le32(disarm_reason, &data[4]);

  inject(node_id, CMD_GET_ERROR, data, 8U);
}

static void inject_float_pair(uint8_t node_id, uint16_t cmd, float first, float second)
{
  uint8_t data[8] = {0};
  uint32_t bits;

  memcpy(&bits, &first, sizeof(bits));
  sys_put_le32(bits, &data[0]);
  memcpy(&bits, &second, sizeof(bits));
  sys_put_le32(bits, &data[4]);

  inject(node_id, cmd, data, 8U);
}

static void inject_temperature(uint8_t node_id, float fet, float motor)
{
  inject_float_pair(node_id, CMD_GET_TEMPERATURE, fet, motor);
}

/*
 * Wait while keeping the axis alive. The driver drops an axis that stops
 * heartbeating, so a test that spans several command intervals has to keep
 * sending them the way a real ODrive does.
 */
static void sleep_alive(uint8_t node_id, enum odrive_axis_state state, int ms)
{
  for (int elapsed = 0; elapsed < ms; elapsed += CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS) {
    inject_heartbeat(node_id, state, 0U);
    k_sleep(K_MSEC(CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS));
  }
}

static void sleep_armed(uint8_t node_id, int ms)
{
  sleep_alive(node_id, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, ms);
}

/* Bring an axis to the point where the driver is sending setpoints. */
static void arm(const struct device * dev, uint8_t node_id)
{
  zassert_ok(motor_enable(dev));
  k_sleep(K_MSEC(ARM_MS));
  inject_heartbeat(node_id, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  k_sleep(K_MSEC(TICK_MS));
}

struct callback_record
{
  size_t count;
  struct odrive_feedback last;
};

static struct callback_record state_record;
static struct callback_record feedback_record;

static void record_state(
  const struct device * dev, const struct odrive_feedback * feedback, void * user_data)
{
  struct callback_record * record = user_data;

  ARG_UNUSED(dev);

  record->count++;
  record->last = *feedback;
}

static void * odrive_suite_setup(void)
{
  zassert_true(device_is_ready(axis0), "axis0 not ready");
  zassert_true(device_is_ready(axis1), "axis1 not ready");

  return NULL;
}

static void odrive_before(void * fixture)
{
  ARG_UNUSED(fixture);

  /* can_fake resets its fakes in a ztest rule before every test. */
  fake_can_send_fake.custom_fake = test_fake_can_send;
  fake_can_start_fake.custom_fake = test_fake_can_start;
  fake_can_add_rx_filter_fake.custom_fake = test_fake_can_add_rx_filter;
  refuse_count = 0;
  lose_count = 0;
  hold_count = 0;

  /* A frame a test left held would keep the next test's enable waiting. */
  while (held_count > 0U) {
    complete_held_frame(0);
  }
  mailboxes = 0;

  (void)motor_disable(axis0);
  (void)motor_disable(axis1);
  (void)odrive_set_state_callback(axis0, NULL, NULL);
  (void)odrive_set_feedback_callback(axis0, NULL, NULL);
#if CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS > 0
  /* -ENODEV until a test assigns it. */
  (void)motor_disable(odrive_bus_slot(DEVICE_DT_GET(DT_NODELABEL(odrive_test)), 0));
#endif

  /* Ends the idle requests the disables above leave behind. */
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_heartbeat(AXIS1_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_heartbeat(SLOT_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);

  memset(&state_record, 0, sizeof(state_record));
  memset(&feedback_record, 0, sizeof(feedback_record));

  /* Let the axes fall offline so each test starts from the same state. */
  k_sleep(K_MSEC(DISPATCH_MS + 60));
  clear_captures();
}

ZTEST_SUITE(odrive, NULL, odrive_suite_setup, odrive_before, NULL, NULL);

ZTEST(odrive, test_each_axis_gets_its_own_receive_filter)
{
  zassert_equal(count_node_filters(test_can, AXIS0_NODE_ID), 1U,
                "axis0 needs one standard-ID filter on the node ID bits");
  zassert_equal(count_node_filters(test_can, AXIS1_NODE_ID), 1U,
                "axis1 needs one standard-ID filter on the node ID bits");

  for (size_t i = 0; i < rx_filter_count; ++i) {
    zassert_equal(rx_filters[i].filter.mask, 0x7E0U, "filter %u masks the wrong bits",
                  (unsigned int)i);
    zassert_equal(rx_filters[i].filter.flags, 0U, "filter %u is not a standard-ID filter",
                  (unsigned int)i);
  }
}

ZTEST(odrive, test_enable_clears_errors_then_sets_mode_then_requests_closed_loop)
{
  zassert_ok(motor_enable(axis0));
  k_sleep(K_MSEC(ARM_MS));

  const size_t clear = index_of(AXIS0_NODE_ID, CMD_CLEAR_ERRORS);
  const size_t mode = index_of(AXIS0_NODE_ID, CMD_SET_CONTROLLER_MODE);
  const size_t state = index_of(AXIS0_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_not_equal(clear, SIZE_MAX, "Clear_Errors was never sent");
  zassert_not_equal(mode, SIZE_MAX, "Set_Controller_Mode was never sent");
  zassert_not_equal(state, SIZE_MAX, "Set_Axis_State was never sent");
  zassert_true(clear < mode, "Clear_Errors must come before Set_Controller_Mode");
  zassert_true(mode < state, "Set_Controller_Mode must come before Set_Axis_State");

  const struct can_frame * frame = find_frame(AXIS0_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_equal(sys_get_le32(&frame->data[0]), (uint32_t)ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL,
                "the requested state is not closed loop control");
}

ZTEST(odrive, test_arming_retry_does_not_clear_errors_again)
{
  zassert_ok(motor_enable(axis0));
  k_sleep(K_MSEC(ARM_MS));
  clear_captures();

  /* No heartbeat confirms closed loop, so the driver has to ask again. */
  k_sleep(K_MSEC(CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (ARM_MS * 2)));

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_AXIS_STATE) > 0U,
               "the driver gave up asking for closed loop");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_CLEAR_ERRORS), 0U,
                "a retry cleared errors, which would cycle a tripped axis through its fault");
}

ZTEST(odrive, test_setpoints_flow_only_once_the_heartbeat_confirms_closed_loop)
{
  zassert_ok(motor_enable(axis0));
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  k_sleep(K_MSEC(ARM_MS));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "a setpoint was sent before the axis reported closed loop");

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  k_sleep(K_MSEC(TICK_MS * 2));

  const struct can_frame * frame = find_frame(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE);

  zassert_not_null(frame, "no torque setpoint after the axis reported closed loop");
  zassert_within(frame_float(frame, 0), 1.0F, 0.0001F, "wrong torque on the wire");
}

ZTEST(odrive, test_axis_dropping_out_of_closed_loop_stops_commands_and_reports)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_torque(axis0, 1.0F));

  state_record.count = 0;
  clear_captures();

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0x20U);
  k_sleep(K_MSEC(DISPATCH_MS + (TICK_MS * 3)));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "the driver kept commanding an axis that disarmed itself");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_CLEAR_ERRORS), 0U,
                "the driver cleared the fault by itself");
  zassert_true(state_record.count > 0U, "the state callback did not report the disarm");
  zassert_equal(state_record.last.active_errors, 0x20U, "the reported errors are wrong");
  zassert_false(state_record.last.enabled, "the axis is still reported as enabled");
}

ZTEST(odrive, test_enable_after_a_disarm_starts_the_sequence_over)
{
  arm(axis0, AXIS0_NODE_ID);
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0x20U);
  k_sleep(K_MSEC(TICK_MS * 2));
  clear_captures();

  zassert_ok(motor_enable(axis0));
  k_sleep(K_MSEC(ARM_MS));

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_CLEAR_ERRORS) > 0U,
               "re-arming did not clear the errors that caused the disarm");
  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_AXIS_STATE) > 0U,
               "re-arming did not request closed loop again");
}

ZTEST(odrive, test_disable_requests_idle_without_waiting_for_the_next_interval)
{
  arm(axis0, AXIS0_NODE_ID);
  clear_captures();

  zassert_ok(motor_disable(axis0));

  const struct can_frame * frame = find_frame(AXIS0_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_not_null(frame, "Set_Axis_State was not sent from motor_disable() itself");
  zassert_equal(sys_get_le32(&frame->data[0]), (uint32_t)ODRIVE_AXIS_STATE_IDLE,
                "motor_disable() did not request idle");
}

ZTEST(odrive, test_estop_sends_the_estop_frame_and_stops_commanding)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  clear_captures();

  zassert_ok(odrive_estop(axis0));

  zassert_not_null(find_frame(AXIS0_NODE_ID, CMD_ESTOP), "no Estop frame");

  clear_captures();
  k_sleep(K_MSEC(TICK_MS * 3));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "the driver kept commanding after an emergency stop");
}

ZTEST(odrive, test_encoder_estimates_become_position_counts)
{
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_estimates(AXIS0_NODE_ID, 2.5F, 1.25F);

  struct motor_feedback feedback;

  zassert_ok(motor_get_feedback(axis0, &feedback));
  zassert_equal(feedback.position, (int64_t)(2.5F * 65536.0F),
                "position is not 65536 counts per revolution");
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_POSITION) != 0U,
               "position is not marked valid");
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_VELOCITY) != 0U,
               "velocity is not marked valid");
  zassert_within(feedback.velocity, 1.25F * 2.0F * PI, 0.0001F,
                 "the class velocity is not in rad/s");

  struct odrive_feedback si;

  zassert_ok(odrive_get_feedback(axis0, &si));
  zassert_within(si.position, 2.5F, 0.0001F, "wrong position in rev");
  zassert_within(si.velocity, 1.25F, 0.0001F, "wrong velocity in rev/s");
  zassert_true((si.valid_mask & ODRIVE_FEEDBACK_ESTIMATES) != 0U,
               "estimates are not marked valid");
}

/*
 * The ztest thread is cooperative and the callback work queue is preemptible,
 * so the three injections below run without the queue in between. That is the
 * same shape as a real burst, which arrives in the CAN receive interrupt.
 */
ZTEST(odrive, test_a_burst_of_estimates_yields_one_call_with_the_latest_snapshot)
{
  zassert_ok(odrive_set_feedback_callback(axis0, record_state, &feedback_record));
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  k_sleep(K_MSEC(DISPATCH_MS));
  feedback_record.count = 0;

  inject_estimates(AXIS0_NODE_ID, 1.0F, 0.0F);
  inject_estimates(AXIS0_NODE_ID, 2.0F, 0.0F);
  inject_estimates(AXIS0_NODE_ID, 3.0F, 0.0F);
  k_sleep(K_MSEC(DISPATCH_MS));

  zassert_equal(feedback_record.count, 1U, "expected one coalesced call, got %u",
                (unsigned int)feedback_record.count);
  zassert_within(feedback_record.last.position, 3.0F, 0.0001F,
                 "the coalesced call did not carry the latest snapshot");
}

ZTEST(odrive, test_losing_the_heartbeat_reports_the_axis_offline)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_estimates(AXIS0_NODE_ID, 0.0F, 0.0F);
  k_sleep(K_MSEC(DISPATCH_MS));

  struct odrive_feedback feedback;

  zassert_ok(odrive_get_feedback(axis0, &feedback));
  zassert_true(feedback.online, "the axis is not online after a heartbeat");

  state_record.count = 0;

  /* Nothing is enabled here, so this also covers the timer running regardless. */
  k_sleep(K_MSEC(DT_PROP(DT_NODELABEL(odrive_test), heartbeat_timeout_ms) + DISPATCH_MS + 40));

  zassert_equal(odrive_get_feedback(axis0, &feedback), -ENODATA,
                "a silent axis is still reported as online");
  zassert_true(state_record.count > 0U, "going offline was not reported");
  zassert_false(state_record.last.online, "the callback reported the axis as online");
}

ZTEST(odrive, test_losing_the_heartbeat_disables_the_axis_until_it_is_re_armed)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_torque(axis0, 1.0F));

  state_record.count = 0;

  k_sleep(K_MSEC(DT_PROP(DT_NODELABEL(odrive_test), heartbeat_timeout_ms) + DISPATCH_MS + 40));

  zassert_true(state_record.count > 0U, "the timeout was not reported");
  zassert_false(state_record.last.enabled,
                "a silent axis is still enabled, so the driver would re-arm it by itself");

  /* Heartbeats come back, but nothing asked for the axis to be armed again. */
  clear_captures();
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 4);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "the driver re-armed the axis on its own once frames resumed");
  zassert_equal(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL),
                0U, "the driver asked for closed loop again without being told to");
}

ZTEST(odrive, test_an_axis_left_in_closed_loop_by_a_timeout_is_told_to_go_idle)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_velocity(axis0, 5.0F, 0.0F));
  clear_captures();

  k_sleep(K_MSEC(DT_PROP(DT_NODELABEL(odrive_test), heartbeat_timeout_ms) + DISPATCH_MS + 40));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "the axis was dropped without being told to go idle");

  /* It comes back still running on its last setpoint. */
  clear_captures();
  sleep_armed(AXIS0_NODE_ID, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "an axis seen in closed loop again was not told to go idle");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_VEL), 0U,
                "the driver commanded an axis it had dropped");

  clear_captures();
  sleep_alive(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_AXIS_STATE), 0U,
                "the idle request went on after the axis reported idle");
}

ZTEST(odrive, test_temperature_reaches_the_class_only_with_a_thermistor)
{
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_heartbeat(AXIS1_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_estimates(AXIS0_NODE_ID, 0.0F, 0.0F);
  inject_estimates(AXIS1_NODE_ID, 0.0F, 0.0F);
  inject_temperature(AXIS0_NODE_ID, 40.0F, 0.0F);
  inject_temperature(AXIS1_NODE_ID, 40.0F, 31.0F);

  struct motor_feedback feedback;

  zassert_ok(motor_get_feedback(axis0, &feedback));
  zassert_equal(feedback.valid_mask & MOTOR_FEEDBACK_TEMPERATURE, 0U,
                "an axis without a thermistor published a motor temperature");

  zassert_ok(motor_get_feedback(axis1, &feedback));
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_TEMPERATURE) != 0U,
               "an axis with a thermistor published no motor temperature");
  zassert_within(feedback.temperature, 31.0F, 0.0001F,
                 "the class field does not carry the motor temperature");

  struct odrive_feedback si;

  zassert_ok(odrive_get_feedback(axis0, &si));
  zassert_within(si.fet_temperature, 40.0F, 0.0001F,
                 "the FET temperature is missing from the driver snapshot");
}

ZTEST(odrive, test_trap_traj_does_not_resend_an_unchanged_position)
{
  zassert_ok(odrive_set_input_mode(axis0, ODRIVE_INPUT_MODE_TRAP_TRAJ));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, TICK_MS * 4);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS), 0U,
                "an unchanged trap-traj target was re-sent, which re-plans the trajectory");

  zassert_ok(odrive_set_position(axis0, 2.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 3);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS), 1U,
                "a changed trap-traj target was not sent exactly once");
}

ZTEST(odrive, test_trap_traj_ignores_a_control_loop_repeating_the_same_target)
{
  zassert_ok(odrive_set_input_mode(axis0, ODRIVE_INPUT_MODE_TRAP_TRAJ));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  for (int i = 0; i < 4; ++i) {
    zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
    sleep_armed(AXIS0_NODE_ID, TICK_MS);
  }

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS), 0U,
                "re-applying the same trap-traj target re-planned the trajectory");
}

ZTEST(odrive, test_trap_traj_target_lost_on_the_wire_is_sent_again)
{
  zassert_ok(odrive_set_input_mode(axis0, ODRIVE_INPUT_MODE_TRAP_TRAJ));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  lose_cmd = CMD_SET_INPUT_POS;
  lose_count = 1;
  zassert_ok(odrive_set_position(axis0, 2.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 4);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS), 2U,
                "a lost trap-traj target was not sent exactly once more");
}

ZTEST(odrive, test_passthrough_resends_an_unchanged_position_every_interval)
{
  zassert_ok(odrive_set_input_mode(axis0, ODRIVE_INPUT_MODE_PASSTHROUGH));
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, TICK_MS * 4);

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS) >= 3U,
               "the watchdog is not being fed in passthrough mode");
}

ZTEST(odrive, test_position_feed_forward_is_int16_scaled_by_a_thousand)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_position(axis0, 0.5F, 1.5F, -0.25F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 3);

  const struct can_frame * frame = find_frame(AXIS0_NODE_ID, CMD_SET_INPUT_POS);

  zassert_not_null(frame, "no position setpoint");
  zassert_within(frame_float(frame, 0), 0.5F, 0.0001F, "wrong position on the wire");
  zassert_equal((int16_t)sys_get_le16(&frame->data[4]), 1500,
                "velocity feed-forward is not int16 scaled by 1000");
  zassert_equal((int16_t)sys_get_le16(&frame->data[6]), -250,
                "torque feed-forward is not int16 scaled by 1000");
}

ZTEST(odrive, test_switching_target_switches_control_mode)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  zassert_ok(odrive_set_velocity(axis0, 3.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 3);

  const struct can_frame * mode = find_frame(AXIS0_NODE_ID, CMD_SET_CONTROLLER_MODE);

  zassert_not_null(mode, "the control mode was not re-sent after switching target");
  zassert_equal(sys_get_le32(&mode->data[0]), (uint32_t)ODRIVE_CONTROL_MODE_VELOCITY,
                "the wrong control mode was sent");

  const struct can_frame * setpoint = find_frame(AXIS0_NODE_ID, CMD_SET_INPUT_VEL);

  zassert_not_null(setpoint, "no velocity setpoint after switching mode");
  zassert_within(frame_float(setpoint, 0), 3.0F, 0.0001F, "wrong velocity on the wire");
}

ZTEST(odrive, test_class_torque_goes_out_in_nm)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(motor_set_output(axis0, MOTOR_OUTPUT_MODE_TORQUE, 0.75F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  const struct can_frame * setpoint = find_frame(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE);

  zassert_not_null(setpoint, "no torque setpoint");
  zassert_within(frame_float(setpoint, 0), 0.75F, 0.0001F, "the class torque is in Nm");
}

ZTEST(odrive, test_class_velocity_in_rad_s_goes_out_in_rev_s_without_feed_forward)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_velocity(axis0, 1.0F, 0.5F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  zassert_ok(motor_set_output(axis0, MOTOR_OUTPUT_MODE_VELOCITY, 3.0F * 2.0F * PI));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  const struct can_frame * setpoint = find_frame(AXIS0_NODE_ID, CMD_SET_INPUT_VEL);

  zassert_not_null(setpoint, "no velocity setpoint");
  zassert_within(frame_float(setpoint, 0), 3.0F, 0.0001F, "rad/s was not turned into rev/s");
  zassert_within(frame_float(setpoint, 4), 0.0F, 0.0001F,
                 "a feed-forward from the ODrive API outlived a class command");
}

ZTEST(odrive, test_generic_set_output_refuses_the_modes_the_axis_does_not_take)
{
  zassert_equal(motor_set_output(axis0, MOTOR_OUTPUT_MODE_CURRENT, 1.0F), -ENOTSUP);
  zassert_equal(motor_set_output(axis0, MOTOR_OUTPUT_MODE_VOLTAGE, 1.0F), -ENOTSUP);
  zassert_equal(motor_set_output(axis0, MOTOR_OUTPUT_MODE_DUTY, 0.5F), -ENOTSUP);
}

ZTEST(odrive, test_generic_set_output_rejects_a_value_that_is_not_finite)
{
  zassert_equal(motor_set_output(axis0, MOTOR_OUTPUT_MODE_TORQUE, NAN), -EINVAL);
  zassert_equal(motor_set_output(axis0, MOTOR_OUTPUT_MODE_VELOCITY, INFINITY), -EINVAL);
}

ZTEST(odrive, test_info_lists_torque_and_velocity_with_zero_at_count_zero)
{
  struct motor_info info;

  zassert_ok(motor_get_info(axis0, &info));
  zassert_equal(info.output_modes, MOTOR_OUTPUT_MODE_TORQUE | MOTOR_OUTPUT_MODE_VELOCITY);
  zassert_within(info.counts_per_rev, 65536.0F, 0.001F);
  zassert_within(info.zero_counts, 0.0F, 0.001F);
}

ZTEST(odrive, test_iq_and_torques_reach_the_class_only_once_they_arrive)
{
  inject_heartbeat(AXIS1_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_estimates(AXIS1_NODE_ID, 0.0F, 0.0F);

  struct motor_feedback feedback;

  zassert_ok(motor_get_feedback(axis1, &feedback));
  zassert_equal(feedback.valid_mask & (MOTOR_FEEDBACK_CURRENT | MOTOR_FEEDBACK_TORQUE), 0U,
                "current and torque were published before their messages arrived");

  inject_float_pair(AXIS1_NODE_ID, CMD_GET_IQ, 4.0F, 3.5F);
  inject_float_pair(AXIS1_NODE_ID, CMD_GET_TORQUES, 0.3F, 0.25F);

  zassert_ok(motor_get_feedback(axis1, &feedback));
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_CURRENT) != 0U, "current is not marked valid");
  zassert_within(feedback.current, 3.5F, 0.0001F, "the class current is the measured Iq");
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_TORQUE) != 0U, "torque is not marked valid");
  zassert_within(feedback.torque, 0.25F, 0.0001F, "the class torque is the estimate");
}

ZTEST(odrive, test_axis_state_request_is_refused_while_the_driver_owns_the_axis)
{
  zassert_ok(motor_enable(axis0));

  zassert_equal(odrive_request_axis_state(axis0, ODRIVE_AXIS_STATE_MOTOR_CALIBRATION), -EBUSY,
                "a calibration request fought the driver for the axis state");

  zassert_ok(motor_disable(axis0));
  clear_captures();

  zassert_ok(odrive_request_axis_state(axis0, ODRIVE_AXIS_STATE_MOTOR_CALIBRATION));

  const struct can_frame * frame = find_frame(AXIS0_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_not_null(frame, "no Set_Axis_State for the calibration request");
  zassert_equal(sys_get_le32(&frame->data[0]), (uint32_t)ODRIVE_AXIS_STATE_MOTOR_CALIBRATION,
                "the requested state is wrong");
}

ZTEST(odrive, test_arming_frame_refused_by_the_controller_is_built_again)
{
  refuse_cmd = CMD_SET_CONTROLLER_MODE;
  refuse_count = 1;

  zassert_ok(motor_enable(axis0));
  k_sleep(K_MSEC(ARM_MS));

  const size_t mode = index_of(AXIS0_NODE_ID, CMD_SET_CONTROLLER_MODE);
  const size_t state = index_of(AXIS0_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_not_equal(mode, SIZE_MAX, "the refused Set_Controller_Mode was never sent");
  zassert_not_equal(state, SIZE_MAX, "arming stalled after a refused frame");
  zassert_true(mode < state, "closed loop was requested before the mode reached the axis");
}

ZTEST(odrive, test_clear_errors_lost_on_the_wire_is_sent_again_before_the_mode)
{
  lose_cmd = CMD_CLEAR_ERRORS;
  lose_count = 1;

  zassert_ok(motor_enable(axis0));
  k_sleep(K_MSEC(ARM_MS + TICK_MS));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_CLEAR_ERRORS), 2U,
                "a lost Clear_Errors was not sent exactly once more");
  zassert_not_equal(index_of(AXIS0_NODE_ID, CMD_SET_AXIS_STATE), SIZE_MAX,
                    "arming stalled after a lost frame");
}

ZTEST(odrive, test_axes_take_turns_when_the_controller_runs_out_of_mailboxes)
{
  mailboxes = 1;

  zassert_ok(motor_enable(axis0));
  zassert_ok(motor_enable(axis1));
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  zassert_ok(odrive_set_torque(axis1, 2.0F));

  for (int elapsed = 0; elapsed < (ARM_MS * 3); elapsed += CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS) {
    inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
    inject_heartbeat(AXIS1_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
    k_sleep(K_MSEC(CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS));
  }

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE) > 0U,
               "axis0 was starved of setpoints");
  zassert_true(count_frames(AXIS1_NODE_ID, CMD_SET_INPUT_TORQUE) > 0U,
               "axis1 was starved of setpoints");
}

ZTEST(odrive, test_closed_loop_heartbeat_from_before_the_enable_does_not_arm)
{
  zassert_ok(motor_enable(axis0));

  /* Sent before the ODrive took the idle of a preceding disable. */
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);

  struct odrive_feedback feedback;

  (void)odrive_get_feedback(axis0, &feedback);
  zassert_true(feedback.enabled, "the enable was cancelled by a stale heartbeat");

  k_sleep(K_MSEC(ARM_MS));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL) >
                 0U,
               "the arming sequence did not go on");
}

ZTEST(odrive, test_trajectory_done_reaches_the_state_callback)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  inject_heartbeat_with_trajectory(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U, false);
  k_sleep(K_MSEC(DISPATCH_MS));
  state_record.count = 0;

  inject_heartbeat_with_trajectory(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U, true);
  k_sleep(K_MSEC(DISPATCH_MS));

  zassert_true(state_record.count > 0U, "the end of the trajectory was not reported");
  zassert_true(state_record.last.trajectory_done, "the callback did not carry the flag");
}

ZTEST(odrive, test_non_finite_targets_are_refused)
{
  zassert_equal(odrive_set_position(axis0, NAN, 0.0F, 0.0F), -EINVAL);
  zassert_equal(odrive_set_position(axis0, 0.0F, INFINITY, 0.0F), -EINVAL);
  zassert_equal(odrive_set_position(axis0, 0.0F, 0.0F, NAN), -EINVAL);
  zassert_equal(odrive_set_velocity(axis0, NAN, 0.0F), -EINVAL);
  zassert_equal(odrive_set_velocity(axis0, 0.0F, -INFINITY), -EINVAL);
  zassert_equal(odrive_set_torque(axis0, NAN), -EINVAL);
}

/*
 * Keeps the axis online for at least ms of uptime. sleep_alive() counts
 * intervals, and each k_sleep() rounds up to the next tick, so it overshoots
 * by too much for a test that has to land between two timeouts.
 */
static void stay_online_for(uint8_t node_id, int64_t ms)
{
  const int64_t start = k_uptime_get();

  while ((k_uptime_get() - start) < ms) {
    inject_heartbeat(node_id, ODRIVE_AXIS_STATE_IDLE, 0U);
    k_sleep(K_MSEC(CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS));
  }
}

ZTEST(odrive, test_slow_measurements_outlive_the_estimate_timeout)
{
  const int64_t estimate_timeout = DT_PROP(DT_NODELABEL(odrive_test), estimate_timeout_ms);
  const int64_t measurement_timeout = DT_PROP(DT_NODELABEL(odrive_test), measurement_timeout_ms);
  struct odrive_feedback feedback;

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_temperature(AXIS0_NODE_ID, 40.0F, 0.0F);
  stay_online_for(AXIS0_NODE_ID, (estimate_timeout + measurement_timeout) / 2);

  (void)odrive_get_feedback(axis0, &feedback);
  zassert_true((feedback.valid_mask & ODRIVE_FEEDBACK_TEMPERATURE) != 0U,
               "a measurement slower than the estimates dropped out between frames");

  stay_online_for(AXIS0_NODE_ID, measurement_timeout);

  (void)odrive_get_feedback(axis0, &feedback);
  zassert_equal(feedback.valid_mask & ODRIVE_FEEDBACK_TEMPERATURE, 0U,
                "a measurement that stopped arriving is still valid");
}

ZTEST(odrive, test_idle_lost_on_the_wire_is_repeated_while_the_axis_stays_in_closed_loop)
{
  arm(axis0, AXIS0_NODE_ID);
  clear_captures();

  lose_cmd = CMD_SET_AXIS_STATE;
  lose_count = 1;
  zassert_ok(motor_disable(axis0));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) >= 2U,
               "a lost idle request was not repeated, leaving the axis running");

  clear_captures();
  sleep_alive(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_AXIS_STATE), 0U,
                "the idle request went on after the axis reported idle");
}

ZTEST(odrive, test_idle_still_reported_in_closed_loop_is_asked_for_again)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(motor_disable(axis0));
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "an axis still in closed loop after a disable was not asked again");
}

ZTEST(odrive, test_refused_estop_is_followed_by_idle_requests)
{
  arm(axis0, AXIS0_NODE_ID);
  clear_captures();

  refuse_cmd = CMD_ESTOP;
  refuse_count = 1;
  zassert_not_ok(odrive_estop(axis0), "a refused estop reported success");
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "a refused estop left the axis in closed loop with nothing following it");
}

ZTEST(odrive, test_disable_keeps_the_idle_request_a_timeout_started)
{
  arm(axis0, AXIS0_NODE_ID);
  k_sleep(K_MSEC(DT_PROP(DT_NODELABEL(odrive_test), heartbeat_timeout_ms) + DISPATCH_MS + 40));

  lose_cmd = CMD_SET_AXIS_STATE;
  lose_count = 1;
  zassert_ok(motor_disable(axis0));
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "a disable with a lost frame cancelled the idle requests");
}

ZTEST(odrive, test_enable_waits_for_the_preceding_idle_to_reach_the_wire)
{
  arm(axis0, AXIS0_NODE_ID);

  hold_cmds = BIT(CMD_SET_AXIS_STATE);
  hold_count = 1;
  zassert_ok(motor_disable(axis0));
  zassert_ok(motor_enable(axis0));
  clear_captures();

  /* The ODrive has not seen the idle, so it goes on reporting closed loop. */
  sleep_armed(AXIS0_NODE_ID, ARM_MS);

  zassert_equal(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL),
                0U, "closed loop was requested while the idle was still queued");

  struct odrive_feedback feedback;

  (void)odrive_get_feedback(axis0, &feedback);
  zassert_true(feedback.enabled, "the enable was cancelled while waiting");

  release_held_frame();
  sleep_alive(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, ARM_MS);

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL) >
                 0U,
               "arming did not go on once the idle was sent");
}

ZTEST(odrive, test_error_change_reported_by_get_error_reaches_the_state_callback)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  k_sleep(K_MSEC(DISPATCH_MS));
  state_record.count = 0;

  inject_error(AXIS0_NODE_ID, 0x40U, 0x40U);
  k_sleep(K_MSEC(DISPATCH_MS));

  zassert_true(state_record.count > 0U, "an error change from Get_Error was not reported");
  zassert_equal(state_record.last.active_errors, 0x40U, "the reported errors are wrong");
  zassert_equal(state_record.last.disarm_reason, 0x40U, "the disarm reason is wrong");
}

ZTEST(odrive, test_online_axis_without_estimates_has_no_position_for_the_class)
{
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);

  struct motor_feedback feedback;

  zassert_equal(motor_get_feedback(axis0, &feedback), -EAGAIN,
                "an axis with no estimates returned a position of 0 as a measurement");
  zassert_true(feedback.stale, "an axis with no estimates is not stale");
  zassert_equal(feedback.valid_mask & MOTOR_FEEDBACK_POSITION, 0U,
                "an axis with no estimates published a position");
}

ZTEST(odrive, test_non_finite_estimate_is_not_published_as_a_position)
{
  struct motor_feedback feedback;

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);

  inject_estimates(AXIS0_NODE_ID, NAN, 0.0F);
  zassert_equal(motor_get_feedback(axis0, &feedback), -EAGAIN, "a NaN estimate became a position");
  zassert_equal(feedback.valid_mask & MOTOR_FEEDBACK_POSITION, 0U,
                "a NaN estimate was marked valid");

  inject_estimates(AXIS0_NODE_ID, INFINITY, 0.0F);
  zassert_equal(motor_get_feedback(axis0, &feedback), -EAGAIN,
                "an infinite estimate became a position");
}

ZTEST(odrive, test_class_timestamp_is_when_the_estimates_arrived)
{
  struct motor_feedback feedback;

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);
  inject_estimates(AXIS0_NODE_ID, 1.0F, 0.0F);
  zassert_ok(motor_get_feedback(axis0, &feedback));

  const int64_t estimated = feedback.timestamp_ms;

  k_sleep(K_MSEC(CONFIG_MOTOR_ODRIVE_TX_INTERVAL_MS));
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, 0U);

  (void)motor_get_feedback(axis0, &feedback);
  zassert_equal(feedback.timestamp_ms, estimated,
                "heartbeats moved the timestamp of a position that did not change");
}

ZTEST(odrive, test_input_mode_outside_the_enum_is_refused)
{
  zassert_equal(odrive_set_input_mode(axis0, (enum odrive_input_mode)0), -EINVAL);
  zassert_equal(odrive_set_input_mode(axis0, (enum odrive_input_mode)4), -EINVAL);
  zassert_equal(odrive_set_input_mode(axis0, (enum odrive_input_mode)7), -EINVAL);
}

ZTEST(odrive, test_non_finite_limits_gains_and_positions_are_refused_without_sending)
{
  zassert_equal(odrive_set_limits(axis0, NAN, 10.0F), -EINVAL);
  zassert_equal(odrive_set_traj_limits(axis0, 1.0F, INFINITY, 1.0F), -EINVAL);
  zassert_equal(odrive_set_gains(axis0, 1.0F, 1.0F, NAN), -EINVAL);
  zassert_equal(odrive_set_absolute_position(axis0, -INFINITY), -EINVAL);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_LIMITS), 0U, "a NaN limit reached the wire");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_TRAJ_VEL_LIMIT), 0U,
                "half of a refused trajectory limit reached the wire");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_POS_GAIN), 0U,
                "half of a refused gain set reached the wire");
  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_ABSOLUTE_POSITION), 0U,
                "an infinite absolute position reached the wire");
}

ZTEST(odrive, test_enable_drops_the_target_set_before_it)
{
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  arm(axis0, AXIS0_NODE_ID);
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, TICK_MS * 3);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "a target given before the enable was commanded after it");

  /* The same value again is a new target, not a repeat of the dropped one. */
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE) > 0U,
               "a target given after the enable was not commanded");
}

ZTEST(odrive, test_trap_traj_target_repeating_the_dropped_one_is_sent_after_enable)
{
  zassert_ok(odrive_set_input_mode(axis0, ODRIVE_INPUT_MODE_TRAP_TRAJ));
  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  arm(axis0, AXIS0_NODE_ID);
  clear_captures();

  zassert_ok(odrive_set_position(axis0, 1.0F, 0.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 3);

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_POS), 1U,
                "the first trap-traj target after an enable was not sent exactly once");
}

ZTEST(odrive, test_late_report_for_an_older_idle_does_not_release_a_newer_stop)
{
  arm(axis0, AXIS0_NODE_ID);

  hold_cmds = BIT(CMD_SET_AXIS_STATE) | BIT(CMD_ESTOP);
  hold_count = 2;
  zassert_ok(motor_disable(axis0));
  zassert_ok(odrive_estop(axis0));
  zassert_ok(motor_enable(axis0));
  clear_captures();

  /* The idle is reported sent; the estop is still queued. */
  release_held_frame();
  sleep_armed(AXIS0_NODE_ID, ARM_MS);

  zassert_equal(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL),
                0U, "closed loop was requested while the estop was still queued");

  release_held_frame();
  sleep_alive(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE, ARM_MS);

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL) >
                 0U,
               "arming did not go on once every stop was sent");
}

ZTEST(odrive, test_lost_older_idle_does_not_release_a_newer_stop)
{
  arm(axis0, AXIS0_NODE_ID);

  hold_cmds = BIT(CMD_SET_AXIS_STATE) | BIT(CMD_ESTOP);
  hold_count = 2;
  zassert_ok(motor_disable(axis0));
  zassert_ok(odrive_estop(axis0));
  zassert_ok(motor_enable(axis0));
  clear_captures();

  /* The idle is lost; the estop is still queued. */
  complete_held_frame(-EIO);
  sleep_armed(AXIS0_NODE_ID, ARM_MS);

  zassert_equal(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL),
                0U, "a lost idle let arming go on while the estop was still queued");

  release_held_frame();
}

ZTEST(odrive, test_heartbeat_before_the_closed_loop_request_is_sent_does_not_arm)
{
  zassert_ok(motor_enable(axis0));
  zassert_ok(odrive_set_torque(axis0, 1.0F));

  hold_cmds = BIT(CMD_SET_AXIS_STATE);
  hold_count = 1;
  k_sleep(K_MSEC(ARM_MS));
  zassert_not_equal(index_of(AXIS0_NODE_ID, CMD_SET_AXIS_STATE), SIZE_MAX,
                    "the closed loop request was never queued");

  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  k_sleep(K_MSEC(TICK_MS));

  zassert_equal(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE), 0U,
                "a heartbeat ahead of the closed loop request armed the axis");

  release_held_frame();
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);

  zassert_true(count_frames(AXIS0_NODE_ID, CMD_SET_INPUT_TORQUE) > 0U,
               "the axis did not arm once the request was sent");
}

ZTEST(odrive, test_closed_loop_request_lost_after_a_mode_change_is_sent_again)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(odrive_set_torque(axis0, 1.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 2);
  clear_captures();

  lose_cmd = CMD_SET_AXIS_STATE;
  lose_count = 1;
  zassert_ok(odrive_set_velocity(axis0, 3.0F, 0.0F));
  sleep_armed(AXIS0_NODE_ID, TICK_MS * 4);

  zassert_equal(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL),
                2U, "a lost closed loop request on an armed axis was not sent exactly once more");
}

static void stop_and_expect_a_state_report(int (*stop)(const struct device *), const char * what)
{
  zassert_ok(odrive_set_state_callback(axis0, record_state, &state_record));
  arm(axis0, AXIS0_NODE_ID);
  sleep_armed(AXIS0_NODE_ID, DISPATCH_MS);
  state_record.count = 0;

  /* Fresh heartbeat, so the timeout cannot be what gets reported. */
  inject_heartbeat(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  zassert_ok(stop(axis0));
  k_sleep(K_MSEC(DISPATCH_MS));

  zassert_true(state_record.count > 0U, "%s was not reported", what);
  zassert_false(state_record.last.enabled, "the callback still reported the axis as enabled");
}

ZTEST(odrive, test_disable_reports_the_enabled_change_to_the_state_callback)
{
  stop_and_expect_a_state_report(motor_disable, "motor_disable()");
}

ZTEST(odrive, test_estop_reports_the_enabled_change_to_the_state_callback)
{
  stop_and_expect_a_state_report(odrive_estop, "odrive_estop()");
}

ZTEST(odrive, test_refused_axis_state_request_keeps_the_idle_request_going)
{
  arm(axis0, AXIS0_NODE_ID);
  zassert_ok(motor_disable(axis0));

  refuse_cmd = CMD_SET_AXIS_STATE;
  refuse_count = 1;
  zassert_not_ok(odrive_request_axis_state(axis0, ODRIVE_AXIS_STATE_IDLE),
                 "a refused request reported success");
  clear_captures();

  sleep_armed(AXIS0_NODE_ID, CONFIG_MOTOR_ODRIVE_STATE_RETRY_MS + (TICK_MS * 2));

  zassert_true(count_axis_state_requests(AXIS0_NODE_ID, ODRIVE_AXIS_STATE_IDLE) > 0U,
               "a request that never went out cancelled the idle requests");
}

#if CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS > 0

static const struct device * const odrive_bus = DEVICE_DT_GET(DT_NODELABEL(odrive_test));

static const struct device * slot(uint8_t index)
{
  const struct device * dev = odrive_bus_slot(odrive_bus, index);

  zassert_not_null(dev, "the bus has no slot %u", (unsigned int)index);

  return dev;
}

/* Slot 0 gets SLOT_NODE_ID in whichever test needs it first. */
static const struct device * assigned_slot0(void)
{
  const int ret = odrive_slot_assign(slot(0), SLOT_NODE_ID, true);

  zassert_true((ret == 0) || (ret == -EALREADY), "assigning slot 0 failed (%d)", ret);

  return slot(0);
}

ZTEST(odrive, test_bus_slot_exists_only_below_the_configured_count_and_only_on_a_bus)
{
  zassert_not_null(odrive_bus_slot(odrive_bus, 0), "slot 0 is missing");
  zassert_not_null(odrive_bus_slot(odrive_bus, CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS - 1),
                   "the last slot is missing");
  zassert_is_null(odrive_bus_slot(odrive_bus, CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS),
                  "a slot past the configured count was returned");
  zassert_is_null(odrive_bus_slot(axis0, 0), "an axis was taken for a bus");
  zassert_is_null(odrive_bus_slot(NULL, 0), "NULL was taken for a bus");
  zassert_not_equal(odrive_bus_slot(odrive_bus, 0), odrive_bus_slot(odrive_bus, 1),
                    "two slot numbers returned the same device");
}

/* Slot 1 is never assigned by any test. */
ZTEST(odrive, test_unassigned_slot_sends_nothing_and_refuses_every_command)
{
  const struct device * dev = slot(1);
  struct motor_feedback feedback;
  struct odrive_feedback snapshot;
  struct motor_info info;

  zassert_equal(motor_enable(dev), -ENODEV, "motor_enable() took an unassigned slot");
  zassert_equal(motor_disable(dev), -ENODEV, "motor_disable() took an unassigned slot");
  zassert_equal(motor_set_output(dev, MOTOR_OUTPUT_MODE_TORQUE, 1.0F), -ENODEV,
                "motor_set_output() took an unassigned slot");
  zassert_equal(odrive_set_torque(dev, 1.0F), -ENODEV, "a target was stored");
  zassert_equal(odrive_set_input_mode(dev, ODRIVE_INPUT_MODE_PASSTHROUGH), -ENODEV,
                "an input mode was stored");
  zassert_equal(odrive_set_limits(dev, 1.0F, 1.0F), -ENODEV, "limits were sent");
  zassert_equal(odrive_clear_errors(dev), -ENODEV, "Clear_Errors was sent");
  zassert_equal(odrive_estop(dev), -ENODEV, "Estop was sent");
  zassert_equal(odrive_request_axis_state(dev, ODRIVE_AXIS_STATE_IDLE), -ENODEV,
                "a state request was sent");
  zassert_equal(odrive_set_state_callback(dev, record_state, &state_record), -ENODEV,
                "a callback was registered");
  zassert_equal(motor_get_feedback(dev, &feedback), -ENODATA,
                "an unassigned slot did not read as never heard from");
  zassert_false(feedback.online, "an unassigned slot reads as online");
  zassert_equal(odrive_get_feedback(dev, &snapshot), -ENODATA,
                "an unassigned slot did not read as never heard from");
  zassert_ok(motor_get_info(dev, &info));

  k_sleep(K_MSEC(TICK_MS * 3));

  zassert_equal(captured_count, 0U, "an unassigned slot put %u frames on the bus",
                (unsigned int)captured_count);
}

ZTEST(odrive, test_slot_assign_refuses_what_is_not_a_slot_and_node_ids_out_of_range)
{
  zassert_equal(odrive_slot_assign(NULL, 10U, false), -EINVAL, "NULL was assigned");
  zassert_equal(odrive_slot_assign(axis0, 10U, false), -EINVAL,
                "a devicetree child was taken for a slot");
  zassert_equal(odrive_slot_assign(odrive_bus, 10U, false), -EINVAL,
                "the bus was taken for a slot");
  zassert_equal(odrive_slot_assign(slot(1), 63U, false), -EINVAL,
                "the unconfigured node ID 63 was assigned");
  zassert_equal(odrive_slot_assign(slot(1), 64U, false), -EINVAL,
                "a node ID past 6 bits was assigned");
  zassert_equal(motor_enable(slot(1)), -ENODEV, "a refused assignment left the slot assigned");
}

ZTEST(odrive, test_slot_assign_refuses_a_node_id_another_axis_on_the_bus_has)
{
  zassert_equal(odrive_slot_assign(slot(1), AXIS1_NODE_ID, false), -EADDRINUSE,
                "a devicetree child's node ID was assigned again");

  (void)assigned_slot0();

  zassert_equal(odrive_slot_assign(slot(1), SLOT_NODE_ID, false), -EADDRINUSE,
                "another slot's node ID was assigned again");
  zassert_equal(motor_enable(slot(1)), -ENODEV, "a refused assignment left the slot assigned");
}

ZTEST(odrive, test_slot_assigned_twice_is_refused)
{
  const struct device * dev = assigned_slot0();

  zassert_equal(odrive_slot_assign(dev, 10U, false), -EALREADY,
                "a slot took a second node ID");
}

ZTEST(odrive, test_assigned_slot_is_driven_like_a_devicetree_child)
{
  const struct device * dev = assigned_slot0();
  struct motor_feedback feedback;

  zassert_equal(count_node_filters(test_can, SLOT_NODE_ID), 1U,
                "the assigned slot has no receive filter of its own");

  zassert_ok(motor_enable(dev));
  k_sleep(K_MSEC(ARM_MS));

  const size_t clear = index_of(SLOT_NODE_ID, CMD_CLEAR_ERRORS);
  const size_t mode = index_of(SLOT_NODE_ID, CMD_SET_CONTROLLER_MODE);
  const size_t state = index_of(SLOT_NODE_ID, CMD_SET_AXIS_STATE);

  zassert_not_equal(clear, SIZE_MAX, "Clear_Errors was never sent");
  zassert_not_equal(state, SIZE_MAX, "Set_Axis_State was never sent");
  zassert_true((clear < mode) && (mode < state), "the arming stages are out of order");

  inject_heartbeat(SLOT_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  k_sleep(K_MSEC(TICK_MS));
  zassert_ok(odrive_set_torque(dev, 0.5F));
  inject_heartbeat(SLOT_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  k_sleep(K_MSEC(TICK_MS * 2));

  const struct can_frame * frame = find_frame(SLOT_NODE_ID, CMD_SET_INPUT_TORQUE);

  zassert_not_null(frame, "no torque setpoint for the armed slot");
  zassert_within(frame_float(frame, 0), 0.5F, 0.0001F, "wrong torque on the wire");

  inject_heartbeat(SLOT_NODE_ID, ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL, 0U);
  inject_estimates(SLOT_NODE_ID, 1.0F, 0.0F);
  inject_temperature(SLOT_NODE_ID, 40.0F, 35.0F);

  zassert_ok(motor_get_feedback(dev, &feedback));
  zassert_equal(feedback.position, 65536, "the slot's estimates did not reach the class");
  zassert_true((feedback.valid_mask & MOTOR_FEEDBACK_TEMPERATURE) != 0U,
               "has_motor_thermistor given at assignment was not applied");

  zassert_ok(motor_disable(dev));
  zassert_not_null(find_frame(SLOT_NODE_ID, CMD_SET_AXIS_STATE), "no idle request");
}

#endif /* CONFIG_MOTOR_ODRIVE_RUNTIME_SLOTS > 0 */

static void odrive_multi_before(void * fixture)
{
  ARG_UNUSED(fixture);

  fake_can_send_fake.custom_fake = test_fake_can_send;
  fake_can_start_fake.custom_fake = test_fake_can_start;
  fake_can_add_rx_filter_fake.custom_fake = test_fake_can_add_rx_filter;
  refuse_count = 0;
  lose_count = 0;
  hold_count = 0;
  mailboxes = 0;
  clear_captures();
}

ZTEST_SUITE(odrive_multi, NULL, NULL, odrive_multi_before, NULL, NULL);

ZTEST(odrive_multi, test_every_axis_gets_a_receive_filter_on_every_controller)
{
  zassert_equal(count_node_filters(test_can1, MULTI_AXIS7_NODE_ID), 1U, "no filter on can1");
  zassert_equal(count_node_filters(test_can2, MULTI_AXIS7_NODE_ID), 1U, "no filter on can2");
  zassert_equal(count_node_filters(test_can1, MULTI_AXIS8_NODE_ID), 1U, "no filter on can1");
  zassert_equal(count_node_filters(test_can2, MULTI_AXIS8_NODE_ID), 1U, "no filter on can2");
  zassert_equal(count_node_filters(test_can, MULTI_AXIS7_NODE_ID), 0U,
                "a filter landed on a controller of another bus");
}

/* can2 answered -EALREADY to can_start(), so this also shows it counts as started. */
ZTEST(odrive_multi, test_axis_not_heard_from_is_commanded_on_every_controller)
{
  zassert_ok(odrive_set_limits(multi_axis8, 1.0F, 1.0F));

  zassert_equal(count_frames_on(test_can1, MULTI_AXIS8_NODE_ID, CMD_SET_LIMITS), 1U,
                "Set_Limits did not go out on can1");
  zassert_equal(count_frames_on(test_can2, MULTI_AXIS8_NODE_ID, CMD_SET_LIMITS), 1U,
                "Set_Limits did not go out on can2");

  zassert_ok(motor_enable(multi_axis8));
  k_sleep(K_MSEC(ARM_MS));

  zassert_true(count_frames_on(test_can1, MULTI_AXIS8_NODE_ID, CMD_CLEAR_ERRORS) > 0U,
               "the arming stages did not go out on can1");
  zassert_true(count_frames_on(test_can2, MULTI_AXIS8_NODE_ID, CMD_CLEAR_ERRORS) > 0U,
               "the arming stages did not go out on can2");

  zassert_equal(motor_disable(multi_axis8), 0, "the idle request was not taken by both");
}

ZTEST(odrive_multi, test_axis_is_commanded_only_on_the_controller_it_was_last_heard_on)
{
  inject_heartbeat_on(test_can2, MULTI_AXIS7_NODE_ID, ODRIVE_AXIS_STATE_IDLE);
  zassert_ok(odrive_set_limits(multi_axis7, 1.0F, 1.0F));

  zassert_equal(count_frames_on(test_can1, MULTI_AXIS7_NODE_ID, CMD_SET_LIMITS), 0U,
                "a frame went to a controller the axis is not on");
  zassert_equal(count_frames_on(test_can2, MULTI_AXIS7_NODE_ID, CMD_SET_LIMITS), 1U,
                "a frame did not go to the controller the axis answered on");

  zassert_ok(motor_enable(multi_axis7));
  k_sleep(K_MSEC(ARM_MS));

  zassert_equal(count_frames_on(test_can1, MULTI_AXIS7_NODE_ID, CMD_CLEAR_ERRORS), 0U,
                "an arming stage went to a controller the axis is not on");
  zassert_true(count_frames_on(test_can2, MULTI_AXIS7_NODE_ID, CMD_CLEAR_ERRORS) > 0U,
               "the arming stages did not go to the controller the axis answered on");

  zassert_ok(motor_disable(multi_axis7));
  clear_captures();

  /* The cable moved to the other port. */
  inject_heartbeat_on(test_can1, MULTI_AXIS7_NODE_ID, ODRIVE_AXIS_STATE_IDLE);
  zassert_ok(odrive_set_limits(multi_axis7, 1.0F, 1.0F));

  zassert_equal(count_frames_on(test_can1, MULTI_AXIS7_NODE_ID, CMD_SET_LIMITS), 1U,
                "the driver did not follow the axis to the other controller");
  zassert_equal(count_frames_on(test_can2, MULTI_AXIS7_NODE_ID, CMD_SET_LIMITS), 0U,
                "a frame still went to the controller the axis left");
}
