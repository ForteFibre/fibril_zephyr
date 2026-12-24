/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * The BOS descriptor of the gs_usb device. Its Microsoft OS 2.0 part has
 * Windows bind WinUSB to the board by itself, which is what lets a browser
 * open it over WebUSB with no driver installed by hand.
 *
 * The tables are CANnectivity's (app/src/usb.c) without its DFU interfaces.
 * They live in its application, not in the module this build uses, so they
 * are repeated here.
 */

#ifndef FIBRIL_ZEPHYR_LIB_FCAN_TRANSPORT_GS_USB_BOS_H_
#define FIBRIL_ZEPHYR_LIB_FCAN_TRANSPORT_GS_USB_BOS_H_

#include <errno.h>

#include <zephyr/net_buf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>
#include <zephyr/usb/bos.h>
#include <zephyr/usb/msos_desc.h>
#include <zephyr/usb/usbd.h>

#include <cannectivity/usb/class/gs_usb.h>

/* Windows 8.1, the first with Microsoft OS 2.0 descriptors. */
#define GS_USB_BOS_WINDOWS_VERSION 0x06030000UL

/* clang-format off */
/* CANnectivity's DeviceInterfaceGUID, for the same reason the VID/PID are its:
 * {B24D8379-235F-4853-95E7-7772516FA2D5}, UTF-16LE with a double NUL.
 */
#define GS_USB_BOS_INTERFACE_GUID \
  '{', 0, 'B', 0, '2', 0, '4', 0, 'D', 0, '8', 0, '3', 0, '7', 0, '9', 0, '-', 0, \
  '2', 0, '3', 0, '5', 0, 'F', 0, '-', 0, '4', 0, '8', 0, '5', 0, '3', 0, '-', 0, \
  '9', 0, '5', 0, 'E', 0, '7', 0, '-', 0, '7', 0, '7', 0, '7', 0, '2', 0, '5', 0, \
  '1', 0, '6', 0, 'F', 0, 'A', 0, '2', 0, 'D', 0, '5', 0, '}', 0, 0, 0, 0, 0

struct gs_usb_msosv2_descriptor {
  struct msosv2_descriptor_set_header header;
  struct msosv2_compatible_id compatible_id;
  struct msosv2_guids_property guids_property;
  struct msosv2_vendor_revision vendor_revision;
} __packed;

/* One interface, so the features apply to the whole device and need no
 * configuration or function subset.
 */
static const struct gs_usb_msosv2_descriptor gs_usb_msosv2_desc = {
  .header = {
    .wLength = sys_cpu_to_le16(sizeof(struct msosv2_descriptor_set_header)),
    .wDescriptorType = sys_cpu_to_le16(MS_OS_20_SET_HEADER_DESCRIPTOR),
    .dwWindowsVersion = sys_cpu_to_le32(GS_USB_BOS_WINDOWS_VERSION),
    .wTotalLength = sys_cpu_to_le16(sizeof(struct gs_usb_msosv2_descriptor)),
  },
  .compatible_id = {
    .wLength = sys_cpu_to_le16(sizeof(struct msosv2_compatible_id)),
    .wDescriptorType = sys_cpu_to_le16(MS_OS_20_FEATURE_COMPATIBLE_ID),
    .CompatibleID = {'W', 'I', 'N', 'U', 'S', 'B', 0, 0},
  },
  .guids_property = {
    .wLength = sys_cpu_to_le16(sizeof(struct msosv2_guids_property)),
    .wDescriptorType = sys_cpu_to_le16(MS_OS_20_FEATURE_REG_PROPERTY),
    .wPropertyDataType = sys_cpu_to_le16(MS_OS_20_PROPERTY_DATA_REG_MULTI_SZ),
    .wPropertyNameLength =
      sys_cpu_to_le16(sizeof(((struct msosv2_guids_property *)0)->PropertyName)),
    .PropertyName = {DEVICE_INTERFACE_GUIDS_PROPERTY_NAME},
    .wPropertyDataLength =
      sys_cpu_to_le16(sizeof(((struct msosv2_guids_property *)0)->bPropertyData)),
    .bPropertyData = {GS_USB_BOS_INTERFACE_GUID},
  },
  .vendor_revision = {
    .wLength = sys_cpu_to_le16(sizeof(struct msosv2_vendor_revision)),
    .wDescriptorType = sys_cpu_to_le16(MS_OS_20_FEATURE_VENDOR_REVISION),
    /* Windows caches what it read per device; raise this when the set changes. */
    .VendorRevision = sys_cpu_to_le16(1U),
  },
};

struct gs_usb_bos_msosv2 {
  struct usb_bos_platform_descriptor platform;
  struct usb_bos_capability_msos cap;
} __packed;

static const struct gs_usb_bos_msosv2 gs_usb_bos_cap_msosv2 = {
  .platform = {
    .bLength = sizeof(struct gs_usb_bos_msosv2),
    .bDescriptorType = USB_DESC_DEVICE_CAPABILITY,
    .bDevCapabilityType = USB_BOS_CAPABILITY_PLATFORM,
    /* MS OS 2.0 platform capability: D8DD60DF-4589-4CC7-9CD2-659D9E648A9F */
    .PlatformCapabilityUUID = {
      0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
      0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
    },
  },
  .cap = {
    .dwWindowsVersion = sys_cpu_to_le32(GS_USB_BOS_WINDOWS_VERSION),
    .wMSOSDescriptorSetTotalLength = sys_cpu_to_le16(sizeof(struct gs_usb_msosv2_descriptor)),
    .bMS_VendorCode = GS_USB_MS_VENDORCODE,
  },
};

/* USB 2.0.1 requires this one of any device with a BOS. No LPM. */
static const struct usb_bos_capability_lpm gs_usb_bos_cap_lpm = {
  .bLength = sizeof(struct usb_bos_capability_lpm),
  .bDescriptorType = USB_DESC_DEVICE_CAPABILITY,
  .bDevCapabilityType = USB_BOS_CAPABILITY_EXTENSION,
  .bmAttributes = 0UL,
};
/* clang-format on */

static int gs_usb_msosv2_to_host(
  const struct usbd_context * const ctx, const struct usb_setup_packet * const setup,
  struct net_buf * const buf)
{
  ARG_UNUSED(ctx);

  if (setup->bRequest != GS_USB_MS_VENDORCODE || setup->wIndex != MS_OS_20_DESCRIPTOR_INDEX) {
    return -ENOTSUP;
  }

  net_buf_add_mem(
    buf, &gs_usb_msosv2_desc, MIN(net_buf_tailroom(buf), sizeof(gs_usb_msosv2_desc)));
  return 0;
}

USBD_DESC_BOS_DEFINE(gs_usb_bos_lpm, sizeof(gs_usb_bos_cap_lpm), &gs_usb_bos_cap_lpm);
USBD_DESC_BOS_VREQ_DEFINE(
  gs_usb_bos_msosv2, sizeof(gs_usb_bos_cap_msosv2), &gs_usb_bos_cap_msosv2, GS_USB_MS_VENDORCODE,
  gs_usb_msosv2_to_host, NULL);

#endif /* FIBRIL_ZEPHYR_LIB_FCAN_TRANSPORT_GS_USB_BOS_H_ */
