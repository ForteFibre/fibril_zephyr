/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * RobStride actuators on the bus. Binds the schema's RobstrideMotor block
 * type to the actuators each instance's can_id and model parameters name, on
 * the robstride,bus the devicetree gives it. The connection is settled once,
 * by the configure handler, into one of the bus's run-time slots
 * (doc/adr/0027); a change to it takes a restart.
 *
 * Everything that touches the motor happens in the tick. The service
 * handlers run on whichever thread drives fcan_poll, which behind a CAN hub
 * is the driver's, so they raise a request and return; the tick consumes it.
 * That keeps the RobStride bus driven from one thread without the handlers
 * having to know which one they are on.
 */

#define DT_DRV_COMPAT fibril_fcan_robstride

#include <cmath>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drivers/motor.h>
#include <drivers/motor/robstride.h>

#include <fibril_can_node/func.h>
#if defined(CONFIG_FIBRIL_CAN_NODE_DEVICES)
#include <fibril_can_node/device_table.hpp>
#endif

#include "schema_gen.hpp"

LOG_MODULE_REGISTER(fcan_robstride, CONFIG_FIBRIL_CAN_NODE_LOG_LEVEL);

using enable_req = fcan_gen::robstridemotor::enable_req;
using enable_resp = fcan_gen::robstridemotor::enable_resp;
using fault_clear_req = fcan_gen::robstridemotor::fault_clear_req;
using fault_clear_resp = fcan_gen::robstridemotor::fault_clear_resp;
using reset_encoder_req = fcan_gen::robstridemotor::reset_encoder_req;
using reset_encoder_resp = fcan_gen::robstridemotor::reset_encoder_resp;
using save_parameters_req = fcan_gen::robstridemotor::save_parameters_req;
using save_parameters_resp = fcan_gen::robstridemotor::save_parameters_resp;

/* One node names every actuator this board exposes, and the list below reads
 * instance 0 only. A second enabled node would build and then be invisible
 * from the bus.
 */
BUILD_ASSERT(
  DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1, "exactly one enabled fibril,fcan-robstride node");

static const struct device * const bus = DEVICE_DT_GET(DT_INST_PHANDLE(0, bus));

static constexpr uint8_t max_motors = fcan_gen::robstridemotor::max_count;

/* can_id naming no actuator. */
static constexpr uint8_t can_id_none = 255;

/* The model parameter's numbers, never reused. 0 is left unassigned, so a
 * zeroed value does not read as a model. */
enum model_number : uint8_t {
  MODEL_RS00 = 1,
  MODEL_RS05 = 2,
};

/* Each instance's actuator, a slot the configure handler assigned, or NULL.
 * Written once before `connected` under `lock`; read-only afterwards. */
static const struct device * motors[max_motors];

/* fibril_control_msgs/msg/Target's constants. The message carries the output
 * domain as a number, so this table has to agree with that package.
 */
enum target_type {
  TARGET_DUTY = 0,
  TARGET_VELOCITY = 1,
  TARGET_TORQUE = 2,
  TARGET_POSITION = 3,
  TARGET_TRAJECTORY = 4,
};

/* Bit positions of the mask the params-changed handler receives. The codegen
 * assigns them in the declaration order of `params:` in type.yaml, so
 * reordering there moves every bit here without breaking the build.
 */
enum param_bit {
  PARAM_BIT_GEAR_RATIO,
  PARAM_BIT_INVERT,
  PARAM_BIT_MAX_TEMP_C,
  PARAM_BIT_COMMAND_TIMEOUT_MS,
  PARAM_BIT_MOTION_KP,
  PARAM_BIT_MOTION_KD,
  PARAM_BIT_MOTION_CUR_KP,
  PARAM_BIT_MOTION_CUR_KI,
  PARAM_BIT_POSITION_MAX_VEL,
  PARAM_BIT_POSITION_ACC,
  PARAM_BIT_POSITION_POS_KP,
  PARAM_BIT_POSITION_SPD_KP,
  PARAM_BIT_POSITION_SPD_KI,
  PARAM_BIT_POSITION_CUR_KP,
  PARAM_BIT_POSITION_CUR_KI,
  PARAM_BIT_TRAJECTORY_MAX_VEL,
  PARAM_BIT_TRAJECTORY_ACC,
  PARAM_BIT_TRAJECTORY_POS_KP,
  PARAM_BIT_TRAJECTORY_SPD_KP,
  PARAM_BIT_TRAJECTORY_SPD_KI,
  PARAM_BIT_TRAJECTORY_CUR_KP,
  PARAM_BIT_TRAJECTORY_CUR_KI,
  PARAM_BIT_VELOCITY_ACC,
  PARAM_BIT_VELOCITY_SPD_KP,
  PARAM_BIT_VELOCITY_SPD_KI,
  PARAM_BIT_VELOCITY_CUR_KP,
  PARAM_BIT_VELOCITY_CUR_KI,
  PARAM_BIT_CURRENT_CUR_KP,
  PARAM_BIT_CURRENT_CUR_KI,
  PARAM_BIT_CAN_ID,
  PARAM_BIT_MODEL,
  PARAM_BIT_LIMITS,
};

/* The parameters each run mode is written from. A change to any of them, or
 * to the gear ratio that scales max_vel and acc, hands that mode's set to the
 * driver again; the other modes are left alone, so retuning one does not
 * pause commands to a motor running in another. */
#define PARAM_MASK_RANGE(first, last) (BIT_MASK((last) + 1) & ~BIT_MASK(first))

static uint32_t mode_param_mask(enum robstride_mode mode)
{
  switch (mode) {
    case ROBSTRIDE_MODE_OPERATION:
      return PARAM_MASK_RANGE(PARAM_BIT_MOTION_CUR_KP, PARAM_BIT_MOTION_CUR_KI);
    case ROBSTRIDE_MODE_POSITION:
      return PARAM_MASK_RANGE(PARAM_BIT_TRAJECTORY_MAX_VEL, PARAM_BIT_TRAJECTORY_CUR_KI);
    case ROBSTRIDE_MODE_POSITION_CSP:
      return PARAM_MASK_RANGE(PARAM_BIT_POSITION_MAX_VEL, PARAM_BIT_POSITION_CUR_KI);
    case ROBSTRIDE_MODE_VELOCITY:
      return PARAM_MASK_RANGE(PARAM_BIT_VELOCITY_ACC, PARAM_BIT_VELOCITY_CUR_KI);
    case ROBSTRIDE_MODE_CURRENT:
    default:
      return PARAM_MASK_RANGE(PARAM_BIT_CURRENT_CUR_KP, PARAM_BIT_CURRENT_CUR_KI);
  }
}

/*
 * Snapshot of the parameters a conversion needs. Taken as a set rather than
 * read one call at a time, so a parameter write landing between two lines
 * cannot scale a position by one gear ratio and the velocity beside it by
 * another.
 */
struct tunable
{
  float gear_ratio;
  float sign;
  float max_temp_c;
  uint32_t command_timeout_ms;
  float motion_kp;
  float motion_kd;
};

/*
 * Raised on the poll thread — by a service handler, or by the runtime's
 * parameter callback — and consumed by the tick.
 *
 * `enable` goes through here rather than being written straight into
 * motor_state, so that the state the output decision reads is only ever
 * touched by the tick. Reading it under the lock instead would not be
 * enough: a disable landing between that read and the driver call would
 * still be acted on one tick late, with the output turned on in between.
 */
struct requests
{
  bool enable;
  bool enable_value;
  bool arm;
  bool clear_trip;
  bool clear_faults;
  bool save;
  bool offset;
  bool offset_absolute;
  float offset_value;
  /* Bits of the codegen's changed mask, accumulated until the tick reads the
   * parameters they stand for. */
  uint32_t params_changed;
};

struct motor_state
{
  struct tunable tune;

  struct requests req;

  /* What the master last asked for through the enable service. */
  bool enabled;

  /* Shift from the motor's own origin to the reported one, on the motor side
   * and in rad. Held here rather than written into the motor, so that a
   * re-zero costs no bus traffic and survives nothing.
   */
  float position_offset;

  int64_t last_command_ms;
  bool commanded;
  /* Set when the master was lost or the command timed out. The driver still
   * holds the target from before, so only a new command, not an enable, may
   * turn the output back on. */
  bool awaiting_command;

  /* Generations of the last command read from each M2S topic. The topics
   * keep their last value, so only a change here says a new frame arrived. */
  uint32_t target_seq;
  uint32_t motion_seq;

  /* What the driver was last told, so a disable is not re-sent every tick. */
  bool output_on;

  /* Software overtemperature trip. Latched: cooling down is not on its own a
   * reason to start driving a joint again.
   */
  bool overtemp;
};

static struct motor_state states[max_motors];

/* Under `lock`. The tick leaves an instance alone until it is set. */
static bool connected[max_motors];
/* The tick's: it has handed the driver the instance's mode parameters. */
static bool started[max_motors];
/* The connection as the configure handler settled it. */
static uint8_t settled_can_id[max_motors];
static uint8_t settled_model[max_motors];

/* Guards the request block, which is the whole of what the poll thread
 * writes. Everything else in motor_state belongs to the tick. Held only
 * around the handoff; every call into the motor driver is made outside it.
 */
static struct k_spinlock lock;

static float to_motor(const struct tunable * t, float load)
{
  return load * t->gear_ratio * t->sign;
}

static float to_load(const struct tunable * t, float motor)
{
  return (motor / t->gear_ratio) * t->sign;
}

static float torque_to_motor(const struct tunable * t, float load)
{
  return (load / t->gear_ratio) * t->sign;
}

static float torque_to_load(const struct tunable * t, float motor)
{
  return motor * t->gear_ratio * t->sign;
}

static void tunable_read(uint8_t inst, struct tunable * out)
{
  const fcan_gen::robstridemotor m(inst);

  out->gear_ratio = m.param_gear_ratio();
  out->sign = m.param_invert() ? -1.0F : 1.0F;
  out->max_temp_c = m.param_thermal__max_temp_c();
  out->command_timeout_ms = m.param_command_timeout_ms();
  out->motion_kp = m.param_motion__kp();
  out->motion_kd = m.param_motion__kd();
}

static struct robstride_mode_params read_mode_params(
  uint8_t inst, enum robstride_mode mode, float gear_ratio)
{
  const fcan_gen::robstridemotor m(inst);
  struct robstride_mode_params p = {};

  /* Only magnitudes go to the motor, so invert has no part in this. */
  switch (mode) {
    case ROBSTRIDE_MODE_OPERATION:
      p.current_kp = m.param_motion__cur_kp();
      p.current_ki = m.param_motion__cur_ki();
      break;
    case ROBSTRIDE_MODE_POSITION:
      p.max_velocity = m.param_trajectory__max_vel() * gear_ratio;
      p.acceleration = m.param_trajectory__acc() * gear_ratio;
      p.position_kp = m.param_trajectory__pos_kp();
      p.velocity_kp = m.param_trajectory__spd_kp();
      p.velocity_ki = m.param_trajectory__spd_ki();
      p.current_kp = m.param_trajectory__cur_kp();
      p.current_ki = m.param_trajectory__cur_ki();
      break;
    case ROBSTRIDE_MODE_POSITION_CSP:
      p.max_velocity = m.param_position__max_vel() * gear_ratio;
      p.acceleration = m.param_position__acc() * gear_ratio;
      p.position_kp = m.param_position__pos_kp();
      p.velocity_kp = m.param_position__spd_kp();
      p.velocity_ki = m.param_position__spd_ki();
      p.current_kp = m.param_position__cur_kp();
      p.current_ki = m.param_position__cur_ki();
      break;
    case ROBSTRIDE_MODE_VELOCITY:
      p.acceleration = m.param_velocity__acc() * gear_ratio;
      p.velocity_kp = m.param_velocity__spd_kp();
      p.velocity_ki = m.param_velocity__spd_ki();
      p.current_kp = m.param_velocity__cur_kp();
      p.current_ki = m.param_velocity__cur_ki();
      break;
    case ROBSTRIDE_MODE_CURRENT:
    default:
      p.current_kp = m.param_current__cur_kp();
      p.current_ki = m.param_current__cur_ki();
      break;
  }

  return p;
}

/* Hands the driver the values of every mode whose parameters are in the
 * mask, reading the gear ratio from the snapshot the tick has just taken. */
static void apply_mode_params(uint8_t inst, uint32_t changed_mask)
{
  const float gear_ratio = states[inst].tune.gear_ratio;
  const bool rescaled = (changed_mask & BIT(PARAM_BIT_GEAR_RATIO)) != 0U;

  for (int mode = 0; mode < ROBSTRIDE_MODE_COUNT; ++mode) {
    if (!rescaled && ((changed_mask & mode_param_mask((enum robstride_mode)mode)) == 0U)) {
      continue;
    }

    const struct robstride_mode_params p =
      read_mode_params(inst, (enum robstride_mode)mode, gear_ratio);

    if (robstride_set_mode_params(motors[inst], (enum robstride_mode)mode, &p) != 0) {
      LOG_WRN("motor %u: mode %d parameters rejected", inst, mode);
    }
  }
}

static void mark_commanded(uint8_t inst, int64_t now)
{
  states[inst].commanded = true;
  states[inst].awaiting_command = false;
  states[inst].last_command_ms = now;
}

static void set_output(uint8_t inst, bool on)
{
  struct motor_state * s = &states[inst];
  int ret;

  if (s->output_on == on) {
    return;
  }

  ret = on ? motor_enable(motors[inst]) : motor_disable(motors[inst]);

  if (ret != 0) {
    LOG_ERR("motor %u: %s failed (%d)", inst, on ? "enable" : "disable", ret);
  }

  /* Recorded as done even when the frame could not be queued. The driver
   * drops its own enabled flag before it tries to send and re-sends the stop
   * every interval, so retrying from here would add a second retry loop —
   * and on a board whose motor supply is off, one that logs at the tick
   * rate for as long as it stays off.
   */
  s->output_on = on;
}

/*
 * The single place that decides whether the output may be driven. Called after
 * anything that can change one of the three answers, so a stale reason never
 * survives a tick.
 */
static void refresh_output(uint8_t inst, int64_t now)
{
  struct motor_state * s = &states[inst];
  const uint32_t timeout = s->tune.command_timeout_ms;

  if (s->commanded && (timeout != 0U) && ((now - s->last_command_ms) > (int64_t)timeout)) {
    s->commanded = false;
    s->awaiting_command = true;
  }

  set_output(inst, s->enabled && !s->overtemp && s->commanded);
}

static void apply_target(uint8_t inst, const fcan_gen::robstridemotor::target & cmd, int64_t now)
{
  struct motor_state * s = &states[inst];
  const struct tunable * t = &s->tune;
  const struct device * dev = motors[inst];

  switch (cmd.type) {
    case TARGET_POSITION:
      (void)robstride_set_position_csp(dev, to_motor(t, cmd.value) - s->position_offset);
      break;
    case TARGET_TRAJECTORY:
      (void)robstride_set_position(dev, to_motor(t, cmd.value) - s->position_offset);
      break;
    case TARGET_VELOCITY:
      (void)robstride_set_velocity(dev, to_motor(t, cmd.value));
      break;
    case TARGET_TORQUE: {
      /* Operation control with both gains at zero is a pure torque command,
       * which keeps the newton metre the master sent a newton metre all the
       * way to the motor. */
      const struct robstride_motion_target target = {
        .torque = torque_to_motor(t, cmd.value),
      };

      (void)robstride_set_motion_target(dev, &target);
      break;
    }
    case TARGET_DUTY: {
      /* Full scale is the motor's own current limit: the `limits` parameter,
       * or the model's when that is 0. There is no other denominator the node
       * can name without holding a copy of the model table. */
      struct robstride_limits limits;

      if (robstride_get_limits(dev, &limits) != 0) {
        return;
      }

      (void)robstride_set_current(dev, cmd.value * limits.current * t->sign);
      break;
    }
    default:
      LOG_WRN("motor %u: unknown target type %u", inst, cmd.type);
      return;
  }

  mark_commanded(inst, now);
}

static void apply_motion_target(
  uint8_t inst, const fcan_gen::robstridemotor::motion_target & cmd, int64_t now)
{
  struct motor_state * s = &states[inst];
  const struct tunable * t = &s->tune;
  const struct robstride_motion_target target = {
    .position = to_motor(t, cmd.position) - s->position_offset,
    .velocity = to_motor(t, cmd.velocity),
    /* NaN is how a consumer that does not hold this joint's gains asks for
     * whatever it is tuned to. */
    .kp = std::isnan(cmd.kp) ? t->motion_kp : cmd.kp,
    .kd = std::isnan(cmd.kd) ? t->motion_kd : cmd.kd,
    .torque = torque_to_motor(t, cmd.torque_ff),
  };

  (void)robstride_set_motion_target(motors[inst], &target);
  mark_commanded(inst, now);
}

/* Consumes what the service handlers left behind. */
static void apply_limits(uint8_t inst);

static void drain_requests(uint8_t inst, const struct robstride_feedback * fb, bool measured,
                           int64_t now)
{
  struct motor_state * s = &states[inst];
  struct requests req;
  k_spinlock_key_t key;

  key = k_spin_lock(&lock);
  req = s->req;
  s->req = requests{};
  k_spin_unlock(&lock, key);

  if (req.params_changed != 0U) {
    tunable_read(inst, &s->tune);

    apply_mode_params(inst, req.params_changed);
    if ((req.params_changed & BIT(PARAM_BIT_LIMITS)) != 0U) {
      apply_limits(inst);
    }
  }

  if (req.enable) {
    s->enabled = req.enable_value;
  }

  if (req.clear_trip) {
    s->overtemp = false;
  }

  if (req.arm && !s->awaiting_command) {
    mark_commanded(inst, now);
  }

  if (req.clear_faults) {
    int ret = robstride_clear_faults(motors[inst]);

    if (ret != 0) {
      LOG_ERR("motor %u: fault clear failed (%d)", inst, ret);
    }
  }

  if (req.save) {
    int ret = robstride_save_parameters(motors[inst]);

    if (ret != 0) {
      LOG_ERR("motor %u: save failed (%d)", inst, ret);
    }
  }

  if (!req.offset) {
    return;
  }

  if (req.offset_absolute) {
    s->position_offset = to_motor(&s->tune, req.offset_value);
    return;
  }

  /* Making the current position read as a given value needs a current
   * position to subtract, so this one waits for the motor to have answered. */
  if (!measured) {
    LOG_WRN("motor %u: reset_encoder ignored, no position yet", inst);
    return;
  }

  s->position_offset = to_motor(&s->tune, req.offset_value) - fb->position;
}

static void guard_temperature(uint8_t inst, const struct robstride_feedback * fb, bool measured)
{
  struct motor_state * s = &states[inst];

  if (!measured || (fb->temperature <= s->tune.max_temp_c)) {
    return;
  }

  if (!s->overtemp) {
    LOG_ERR(
      "motor %u: over temperature %d C > %d C, output off", inst, (int)fb->temperature,
      (int)s->tune.max_temp_c);
  }

  s->overtemp = true;
}

static void publish_feedback(uint8_t inst, const struct robstride_feedback * fb, bool measured)
{
  const struct motor_state * s = &states[inst];
  const struct tunable * t = &s->tune;
  auto pub = fcan_gen::robstridemotor(inst).publish_feedback();

  if (!pub) {
    return;
  }

  /* A motor with nothing to report publishes zeros rather than the last
   * measurement, so that a consumer watching position sees the link drop
   * instead of a value frozen at whatever it was. */
  if (!measured) {
    pub->is_ready = false;
    pub->position = 0.0F;
    pub->velocity = 0.0F;
    pub->output = 0.0F;
    return;
  }

  pub->is_ready = s->output_on && !s->overtemp &&
                  fb->configured && (fb->run_state == ROBSTRIDE_RUN_STATE_RUNNING) &&
                  (fb->error_code == 0U) && (fb->fault_bits == 0U);
  pub->position = to_load(t, fb->position + s->position_offset);
  pub->velocity = to_load(t, fb->velocity);
  pub->output = torque_to_load(t, fb->torque);
}

static void publish_diagnostics(uint8_t inst, const struct robstride_feedback * fb)
{
  const struct motor_state * s = &states[inst];
  auto pub = fcan_gen::robstridemotor(inst).publish_diagnostics();

  if (!pub) {
    return;
  }

  /* Unlike the feedback above, every field here stays readable when the motor
   * has gone quiet: they are what says why. */
  pub->online = fb->online;
  pub->stale = fb->stale;
  pub->enabled = s->output_on;
  pub->mode = (uint8_t)fb->mode;
  pub->run_state = (uint8_t)fb->run_state;
  pub->error_code = fb->error_code;
  pub->fault_bits = fb->fault_bits;
  pub->warning_bits = fb->warning_bits;
  pub->temperature = fb->temperature;
  pub->configured = fb->configured;
  pub->configure_failures = fb->configure_failures;
}

/* Fires from fcan_poll, so it only records what changed; the tick is what
 * re-reads the parameters and writes the gains, for the same reason the
 * service handlers defer.
 */
static void params_changed(uint8_t inst, uint32_t changed_mask)
{
  k_spinlock_key_t key = k_spin_lock(&lock);

  states[inst].req.params_changed |= changed_mask;
  k_spin_unlock(&lock, key);
}

static fcan_gen::svc_status enable_motor(uint8_t inst, const enable_req & req, enable_resp & resp)
{
  k_spinlock_key_t key = k_spin_lock(&lock);

  states[inst].req.enable = true;
  states[inst].req.enable_value = req.on;
  /* Enabling is also the way back from an overtemperature stop, and it counts
   * as traffic in its own right: a master that enables a joint and then says
   * nothing has still been heard from within the deadline. Once the deadline
   * has passed or the master was lost, it no longer is; see
   * awaiting_command. */
  states[inst].req.clear_trip = req.on;
  states[inst].req.arm = req.on;
  k_spin_unlock(&lock, key);

  resp.success = true;

  LOG_INF("motor %u -> %s", inst, req.on ? "enabled" : "disabled");

  return FCAN_SVC_OK;
}

static fcan_gen::svc_status clear_faults(
  uint8_t inst, const fault_clear_req & req, fault_clear_resp & resp)
{
  if (req.on) {
    k_spinlock_key_t key = k_spin_lock(&lock);

    states[inst].req.clear_faults = true;
    k_spin_unlock(&lock, key);
  }

  resp.success = true;

  return FCAN_SVC_OK;
}

static fcan_gen::svc_status reset_encoder(
  uint8_t inst, const reset_encoder_req & req, reset_encoder_resp & resp)
{
  k_spinlock_key_t key;

  /* Making the current position read as a given value needs a current
   * position to subtract from. Refusing here rather than letting the tick
   * drop the request is what keeps the reply honest; the snapshot never
   * blocks, so it is safe to take on this thread. A motor that goes stale
   * between here and the tick is still dropped there.
   */
  if (!req.offset) {
    struct robstride_feedback fb;

    if ((motors[inst] == nullptr) || (robstride_get_feedback(motors[inst], &fb) != 0)) {
      LOG_WRN("motor %u: reset_encoder refused, no position yet", inst);
      resp.success = false;
      return FCAN_SVC_APP_ERROR;
    }
  }

  key = k_spin_lock(&lock);
  states[inst].req.offset_absolute = req.offset;
  states[inst].req.offset_value = req.value;
  states[inst].req.offset = true;
  k_spin_unlock(&lock, key);

  /* Reaches the wire but has nowhere to land: ResetEncoder.srv answers with
   * nothing. See the note in type.yaml for why the field exists at all. */
  resp.success = true;

  return FCAN_SVC_OK;
}

static fcan_gen::svc_status save_parameters(uint8_t inst, save_parameters_resp & resp)
{
  k_spinlock_key_t key = k_spin_lock(&lock);

  states[inst].req.save = true;
  k_spin_unlock(&lock, key);

  /* The motor does not acknowledge a save, so this says the request was taken,
   * not that the parameters reached its memory. */
  resp.success = true;

  return FCAN_SVC_OK;
}

static int robstride_func_init(void)
{
  if (!device_is_ready(bus)) {
    LOG_ERR("%s not ready", bus->name);
    return -ENODEV;
  }

  return 0;
}

static bool model_from_number(uint8_t number, enum robstride_model * model)
{
  switch (number) {
    case MODEL_RS00:
      *model = ROBSTRIDE_MODEL_RS00;
      return true;
    case MODEL_RS05:
      *model = ROBSTRIDE_MODEL_RS05;
      return true;
    default:
      return false;
  }
}

/* Assigns the bus's slots to the instances whose can_id names an actuator, in
 * instance order. Two instances naming the same can_id are both left out. */
static void connect_all(uint8_t count)
{
  uint8_t slot = 0;

  for (uint8_t i = 0; i < count; i++) {
    const fcan_gen::robstridemotor m(i);
    const uint8_t can_id = m.param_can_id();
    const uint8_t number = m.param_model();
    enum robstride_model model;

    settled_can_id[i] = can_id;
    settled_model[i] = number;

    if (can_id == can_id_none) {
      continue;
    }

    bool shared = false;

    for (uint8_t j = 0; j < count; j++) {
      if ((j != i) && (fcan_gen::robstridemotor(j).param_can_id() == can_id)) {
        shared = true;
      }
    }

    if (shared) {
      LOG_ERR("motor %u: can_id %u named twice, disabled", i, can_id);
      continue;
    }

    if (!model_from_number(number, &model)) {
      LOG_ERR("motor %u: model %u unknown, disabled", i, number);
      continue;
    }

    const struct device * dev = robstride_bus_slot(bus, slot);

    if (dev == nullptr) {
      LOG_ERR("motor %u: more actuators than CONFIG_MOTOR_ROBSTRIDE_RUNTIME_SLOTS", i);
      continue;
    }

    /* Refuses a can_id out of range, the bus's own master id, and one a
     * devicetree child already has. */
    const int ret = robstride_slot_assign(dev, can_id, model);

    if (ret != 0) {
      LOG_ERR("motor %u: can_id %u refused (%d), disabled", i, can_id, ret);
      continue;
    }

    slot++;

    k_spinlock_key_t key = k_spin_lock(&lock);

    motors[i] = dev;
    connected[i] = true;
    k_spin_unlock(&lock, key);
    LOG_INF("motor %u: can_id %u", i, can_id);
  }
}

static void configure(uint8_t count, bool * enabled)
{
  static bool applied;

#if defined(CONFIG_FIBRIL_CAN_NODE_DEVICES)
  /* The bus's bitrate comes from the device table. */
  device_table::settle();
#endif

  if (!applied) {
    applied = true;
    connect_all(count);
  }

  for (uint8_t i = 0; i < count; i++) {
    const fcan_gen::robstridemotor m(i);
    const bool unchanged =
      (m.param_can_id() == settled_can_id[i]) && (m.param_model() == settled_model[i]);
    const bool is_connected = motors[i] != nullptr;

    enabled[i] = is_connected && unchanged;
    if (is_connected && !unchanged) {
      LOG_WRN("motor %u: connection changed, disabled until a restart", i);
    }
  }
}

/* Handlers are registered per instance, so the bound index is the only thing
 * a handler captures and an out-of-range call never reaches one — the runtime
 * answers BAD_INDEX for a slot nobody claimed.
 */
static int robstride_func_start(void)
{
  fcan_gen::robstridemotor::on_configure(
    [](uint8_t count, bool * enabled) noexcept { configure(count, enabled); });

  for (uint8_t i = 0; i < max_motors; i++) {
    fcan_gen::robstridemotor m(i);

    m.on_enable([i](const enable_req & req, enable_resp & resp, fcan_gen::call_handle) noexcept {
      return enable_motor(i, req, resp);
    });
    m.on_fault_clear(
      [i](const fault_clear_req & req, fault_clear_resp & resp, fcan_gen::call_handle) noexcept {
        return clear_faults(i, req, resp);
      });
    m.on_reset_encoder(
      [i](const reset_encoder_req & req, reset_encoder_resp & resp,
          fcan_gen::call_handle) noexcept { return reset_encoder(i, req, resp); });
    m.on_save_parameters(
      [i](const save_parameters_req &, save_parameters_resp & resp,
          fcan_gen::call_handle) noexcept { return save_parameters(i, resp); });
    m.on_params_changed([i](uint32_t changed_mask) noexcept { params_changed(i, changed_mask); });
    m.on_param_set_configured(
      [i](fcan_gen::robstridemotor::param_id param, const uint8_t *, uint8_t) noexcept {
        using id = fcan_gen::robstridemotor::param_id;

        if ((param == id::can_id) || (param == id::model)) {
          LOG_WRN("motor %u: the connection changes only with a restart; PARAM_SET refused", i);
          return false;
        }
        return true;
      });

    tunable_read(i, &states[i].tune);
  }

  return 0;
}

/* The `limits` parameter, each 0 standing for the model's own. The driver
 * clamps every field to the model. */
static void apply_limits(uint8_t inst)
{
  const fcan_gen::robstridemotor m(inst);
  const auto values = m.param_limits();
  /* Above every model's, so the driver's clamp turns it into the model's. */
  const float unset = 1.0e6F;
  const auto pick = [unset](float v) { return (v > 0.0F) ? v : unset; };
  struct robstride_limits limits = {
    .current = pick(values[0]),
    .velocity = pick(values[2]),
    .torque = pick(values[1]),
  };

  if (robstride_set_limits(motors[inst], &limits) != 0) {
    LOG_WRN("motor %u: limits rejected", inst);
  }
}

/* The first tick an instance is connected on. */
static void start_motor(uint8_t inst)
{
  apply_limits(inst);

  /* Every mode, unconditionally, so that a motor whose values were edited
   * over its own USB link comes back to the schema's rather than behaving
   * differently from the identical joint beside it. */
  apply_mode_params(inst, UINT32_MAX);

  /* The ROS 2 original starts with the motor enabled and only a manual
   * disable holding it back. Nothing is driven yet: the output stays off
   * until the first command arrives. */
  states[inst].enabled = true;
  started[inst] = true;
}

/*
 * Applies the commands that arrived since the last tick, each once. Applying
 * the held value every tick would count as fresh traffic and keep
 * command_timeout_ms from ever lapsing, and once motion_target had been sent
 * it would override every later target.
 */
static void apply_commands(uint8_t inst, int64_t now)
{
  struct motor_state * s = &states[inst];
  const fcan_gen::robstridemotor m(inst);
  uint32_t target_seq = s->target_seq;
  uint32_t motion_seq = s->motion_seq;
  const auto target = m.read_target(target_seq);
  const auto motion = m.read_motion_target(motion_seq);

  if (target && (target_seq != s->target_seq)) {
    s->target_seq = target_seq;
    apply_target(inst, *target, now);
  }

  if (motion && (motion_seq != s->motion_seq)) {
    s->motion_seq = motion_seq;
    apply_motion_target(inst, *motion, now);
  }

}

static void robstride_func_tick(void)
{
  const int64_t now = k_uptime_get();
  /* Read once, so every motor acts on the same state this tick. */
  static bool was_running;
  const bool running = fibril_fcan_node_state() == FCAN_STATE_RUNNING;
  const bool master_lost = was_running && !running;

  was_running = running;

  if (master_lost) {
    LOG_WRN("master lost, every motor off until commanded again");
  }

  for (uint8_t i = 0; i < max_motors; i++) {
    k_spinlock_key_t key = k_spin_lock(&lock);
    const bool is_connected = connected[i];

    k_spin_unlock(&lock, key);

    if (!is_connected) {
      continue;
    }

    if (!started[i]) {
      start_motor(i);
    }

    struct robstride_feedback fb;
    const bool measured = robstride_get_feedback(motors[i], &fb) == 0;

    /* Order matters twice here. The requests come first so that an enable
     * arriving with a target is already in effect when the target lands. The
     * trip comes after them, so that an enable clearing the latch while the
     * motor is still too hot re-trips before anything is driven, rather than
     * energising for one tick. */
    drain_requests(i, &fb, measured, now);
    guard_temperature(i, &fb, measured);

    /* Before the commands: a frame landing in the same tick is the one that
     * brings the node back to RUNNING, and counts as the new command. */
    if (master_lost) {
      states[i].commanded = false;
      states[i].awaiting_command = true;
    }

    apply_commands(i, now);
    refresh_output(i, now);
    publish_feedback(i, &fb, measured);
    publish_diagnostics(i, &fb);
  }
}

FIBRIL_FCAN_FUNC_DEFINE(
  robstride,
  .array = fcan_gen::robstridemotor::block_array_index,
  .count = max_motors,
  .init = robstride_func_init,
  .start = robstride_func_start,
  .tick = robstride_func_tick);
