/* SPDX-License-Identifier: ((GPL-2.0 WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * Virtio message transport header.
 *
 * Copyright (c) 2027 Advanced Micro Devices, Inc.
 * Written by Edgar E. Iglesias <edgar.iglesias@amd.com>
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 */

#ifndef _LINUX_VIRTIO_MSG_H
#define _LINUX_VIRTIO_MSG_H

#include <linux/types.h>

/* Virtio message transport definitions */

/* Message types */
#define VIRTIO_MSG_GET_DEVICE_INFO				0x02
#define VIRTIO_MSG_GET_DEVICE_FEATURES				0x03
#define VIRTIO_MSG_SET_DRIVER_FEATURES				0x04
#define VIRTIO_MSG_GET_CONFIG					0x05
#define VIRTIO_MSG_SET_CONFIG					0x06
#define VIRTIO_MSG_GET_DEVICE_STATUS				0x07
#define VIRTIO_MSG_SET_DEVICE_STATUS				0x08
#define VIRTIO_MSG_GET_VQUEUE					0x09
#define VIRTIO_MSG_SET_VQUEUE					0x0a
#define VIRTIO_MSG_RESET_VQUEUE					0x0b
#define VIRTIO_MSG_GET_SHM					0x0c
#define VIRTIO_MSG_EVENT_CONFIG					0x40
#define VIRTIO_MSG_EVENT_AVAIL					0x41
#define VIRTIO_MSG_EVENT_USED					0x42

#define VIRTIO_MSG_MIN_MAX_SIZE					52
#define VIRTIO_MSG_REC_MAX_SIZE					264
#define VIRTIO_MSG_REVISION_1					0x1

/* Transport features */
#define VIRTIO_MSG_F_STRICT_CONFIG_GENERATION			(1 << 0)

/* Message payload format */

struct get_device_info_resp {
	__le32 device_id;
	__le32 vendor_id;
	__u8 device_uuid[16];
	__le32 num_feature_blocks;
	__le32 config_size;
	__le32 max_virtqueues;
	__le32 admin_vq_start;
	__le32 admin_vq_count;
} __attribute__((packed));

struct get_features {
	__le32 block_index;
	__le32 num_blocks;
} __attribute__((packed));

struct get_features_resp {
	__le32 block_index;
	__le32 num_blocks;
	__le32 features[];
} __attribute__((packed));

struct set_features {
	__le32 block_index;
	__le32 num_blocks;
	__le32 features[];
} __attribute__((packed));

struct get_config {
	__le32 offset;
	__le32 length;
} __attribute__((packed));

struct get_config_resp {
	__le32 generation;
	__le32 offset;
	__le32 length;
	__u8 data[];
} __attribute__((packed));

struct set_config {
	__le32 generation;
	__le32 offset;
	__le32 length;
	__u8 data[];
} __attribute__((packed));

struct set_config_resp {
	__le32 generation;
	__le32 offset;
	__le32 length;
	__u8 data[];
} __attribute__((packed));

struct get_device_status_resp {
	__le32 status;
} __attribute__((packed));

struct set_device_status {
	__le32 status;
} __attribute__((packed));

struct set_device_status_resp {
	__le32 status;
} __attribute__((packed));

struct get_vqueue {
	__le32 index;
} __attribute__((packed));

struct get_vqueue_resp {
	__le32 index;
	__le32 max_size;
	__le32 cur_size;
	#define VIRTIO_MSG_VQUEUE_ENABLED			(1 << 0)
	__le32 flags;
	__le64 desc_addr;
	__le64 driver_addr;
	__le64 device_addr;
} __attribute__((packed));

struct set_vqueue {
	__le32 index;
	#define VIRTIO_MSG_SET_VQUEUE_STATE_MASK		0x3
	#define VIRTIO_MSG_SET_VQUEUE_STATE_DISABLED		0x0
	#define VIRTIO_MSG_SET_VQUEUE_STATE_ENABLE		0x1
	#define VIRTIO_MSG_SET_VQUEUE_STATE_KEEP		0x2
	#define VIRTIO_MSG_SET_VQUEUE_SIZE_IGNORE		(1 << 2)
	#define VIRTIO_MSG_SET_VQUEUE_DESC_ADDR_IGNORE		(1 << 3)
	#define VIRTIO_MSG_SET_VQUEUE_DRIVER_ADDR_IGNORE	(1 << 4)
	#define VIRTIO_MSG_SET_VQUEUE_DEVICE_ADDR_IGNORE	(1 << 5)
	__le32 flags;
	__le32 size;
	__le32 reserved;
	__le64 desc_addr;
	__le64 driver_addr;
	__le64 device_addr;
} __attribute__((packed));

struct reset_vqueue {
	__le32 index;
} __attribute__((packed));

struct get_shm {
	__le32 shmid;
} __attribute__((packed));

struct get_shm_resp {
	__le32 shmid;
	__le32 reserved;
	__le64 length;
	__le64 address;
} __attribute__((packed));

struct event_config {
	__le32 device_status;
	__le32 generation;
	__le32 offset;
	__le32 length;
	__u8 data[];
} __attribute__((packed));

struct event_avail {
	__le32 vq_index;
	#define VIRTIO_MSG_EVENT_AVAIL_WRAP_SHIFT		31
	__le32 next_offset;
} __attribute__((packed));

struct event_used {
	__le32 vq_index;
} __attribute__((packed));

struct virtio_msg {
	#define VIRTIO_MSG_TYPE_REQUEST				(0 << 0)
	#define VIRTIO_MSG_TYPE_RESPONSE			(1 << 0)
	#define VIRTIO_MSG_TYPE_TRANSPORT			(0 << 1)
	#define VIRTIO_MSG_TYPE_BUS				(1 << 1)
	__u8 type;
	#define VIRTIO_MSG_ID_EVENT				(1 << 6)
	#define VIRTIO_MSG_ID_IMPL_DEFINED			(1 << 7)
	__u8 msg_id;
	__le16 dev_num;
	__le16 token;
	__le16 msg_size;
	__u8 payload[];
} __attribute__((packed));

static inline void *virtio_msg_payload(struct virtio_msg *vmsg)
{
	return &vmsg->payload;
}

/* Virtio message bus definitions */

/* Message types */
#define VIRTIO_MSG_BUS_GET_DEVICES				0x02
#define VIRTIO_MSG_BUS_PING					0x03
#define VIRTIO_MSG_BUS_EVENT_DEVICE				0x40

struct bus_get_devices {
	__le16 offset;
	__le16 count;
} __attribute__((packed));

struct bus_get_devices_resp {
	__le16 offset;
	__le16 next_offset;
	__le16 count;
	__u8 bitmap[];
} __attribute__((packed));

struct bus_event_device {
	__le16 device_number;
	#define VIRTIO_MSG_BUS_DEVICE_STATE_NO_DATA		0x0
	#define VIRTIO_MSG_BUS_DEVICE_STATE_ADDED		0x1
	#define VIRTIO_MSG_BUS_DEVICE_STATE_REMOVED		0x2
	__le16 device_bus_state;
} __attribute__((packed));

struct bus_ping {
	__le32 data;
} __attribute__((packed));

struct bus_ping_resp {
	__le32 data;
} __attribute__((packed));

#endif /* _LINUX_VIRTIO_MSG_H */
