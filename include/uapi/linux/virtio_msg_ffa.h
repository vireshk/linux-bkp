/* SPDX-License-Identifier: ((GPL-2.0 WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * Virtio message FF-A (Arm Firmware Framework) bus header.
 *
 * Implements the Virtio Message Bus over FF-A.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 */

#ifndef _LINUX_VIRTIO_MSG_FFA_H
#define _LINUX_VIRTIO_MSG_FFA_H

#include <linux/const.h>
#include <linux/types.h>

/* Message types */
#define VIRTIO_MSG_FFA_BUS_VERSION			0x80
#define VIRTIO_MSG_FFA_BUS_AREA_SHARE			0x81
#define VIRTIO_MSG_FFA_BUS_AREA_UNSHARE			0x82
#define VIRTIO_MSG_FFA_BUS_RESET			0x83
#define VIRTIO_MSG_FFA_BUS_EVENT_POLL			0x84
#define VIRTIO_MSG_FFA_BUS_EVENT_CONFIGURE		0x85
#define VIRTIO_MSG_FFA_BUS_FIFO_CONFIGURE		0x86
#define VIRTIO_MSG_FFA_BUS_ERROR			0x87
#define VIRTIO_MSG_FFA_BUS_EVENT_AREA_RELEASE		0xC0

#define VIRTIO_MSG_FFA_BUS_VERSION_CREATE(major, minor)	\
	((((major) & 0xFFFF) << 16) | ((minor) & 0xFFFF))
#define VIRTIO_MSG_FFA_BUS_VERSION_1_0			VIRTIO_MSG_FFA_BUS_VERSION_CREATE(1, 0)

/* Fixed message size for all transfer methods, including the 8-byte header */
#define VIRTIO_MSG_FFA_BUS_MSG_SIZE			104

/* Bus address: 16-bit area identifier and 48-bit offset */
#define VIRTIO_MSG_FFA_AREA_ID_MAX			0xFFFF
#define VIRTIO_MSG_FFA_AREA_ID_OFFSET			48
#define VIRTIO_MSG_FFA_OFFSET_MASK			\
	((_ULL(1) << VIRTIO_MSG_FFA_AREA_ID_OFFSET) - 1)

/* Result of a bus request */
#define VIRTIO_MSG_FFA_RESULT_OK			0x0
#define VIRTIO_MSG_FFA_RESULT_ERROR			0x1
#define VIRTIO_MSG_FFA_RESULT_BUSY			0x2

/* Message payload format */

struct bus_ffa_version {
	__le32 bus_version;
	__le32 transport_revision;
	__le32 ffa_version;
} __attribute__((packed));

struct bus_ffa_version_resp {
	__le32 bus_version;
	__le32 transport_revision;
	__le32 ffa_version;
	__le32 transport_features;

	/* FF-A Bus Features */
	#define VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_RX_SUPP	(1 << 0)
	#define VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_TX_SUPP	(1 << 1)
	#define VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_RX_SUPP	(1 << 2)
	#define VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_TX_SUPP	(1 << 3)
	#define VIRTIO_MSG_FFA_FEATURE_NOTIFICATION_RX_SUPP	(1 << 4)
	#define VIRTIO_MSG_FFA_FEATURE_NOTIFICATION_TX_SUPP	(1 << 5)
	#define VIRTIO_MSG_FFA_FEATURE_FIFO_TX_RX_SUPP		(1 << 6)

	#define VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_SUPP		\
		(VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_RX_SUPP |	\
		 VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_TX_SUPP)

	#define VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_SUPP	\
		(VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_RX_SUPP |	\
		 VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_TX_SUPP)
	__le32 bus_features;

	__le16 max_areas;
} __attribute__((packed));

struct bus_area_share {
	__le16 area_id;
	__le64 mem_handle;
	__le64 tag;
	__le32 count;

	/* Sharing attributes of an area */
	/* Bit[1:0]: Sharing type */
	#define VIRTIO_MSG_FFA_AREA_ATTR_SHARE			(0x0 << 0)
	#define VIRTIO_MSG_FFA_AREA_ATTR_LEND			(0x1 << 0)
	#define VIRTIO_MSG_FFA_AREA_ATTR_DONATE			(0x2 << 0)
	/* Bit[2]: Read-only or read-write */
	#define VIRTIO_MSG_FFA_AREA_ATTR_WRITEABLE		(0x1 << 2)
	/* Bit[3]: Not executable or executable */
	#define VIRTIO_MSG_FFA_AREA_ATTR_EXECUTABLE		(0x1 << 3)
	/* Bit[5:4]: Shareability */
	#define VIRTIO_MSG_FFA_AREA_ATTR_NON_SHAREABLE		(0x0 << 4)
	#define VIRTIO_MSG_FFA_AREA_ATTR_OUTER_SHAREABLE	(0x2 << 4)
	#define VIRTIO_MSG_FFA_AREA_ATTR_INNER_SHAREABLE	(0x3 << 4)
	/* Bit[7:6]: Cacheability, for normal memory */
	#define VIRTIO_MSG_FFA_AREA_ATTR_NON_CACHEABLE		(0x1 << 6)
	#define VIRTIO_MSG_FFA_AREA_ATTR_WRITE_BACK		(0x3 << 6)
	/* Bit[7:6]: Device memory attributes, for device memory */
	#define VIRTIO_MSG_FFA_AREA_ATTR_DEVICE_nGnRnE		(0x0 << 6)
	#define VIRTIO_MSG_FFA_AREA_ATTR_DEVICE_nGnRE		(0x1 << 6)
	#define VIRTIO_MSG_FFA_AREA_ATTR_DEVICE_nGRE		(0x2 << 6)
	#define VIRTIO_MSG_FFA_AREA_ATTR_DEVICE_GRE		(0x3 << 6)
	/* Bit[9:8]: Memory type */
	#define VIRTIO_MSG_FFA_AREA_ATTR_MEM_NOT_SPECIFIED	(0x0 << 8)
	#define VIRTIO_MSG_FFA_AREA_ATTR_DEVICE_MEM		(0x1 << 8)
	#define VIRTIO_MSG_FFA_AREA_ATTR_NORMAL_MEM		(0x2 << 8)
	/* Bit[10]: Security state */
	#define VIRTIO_MSG_FFA_AREA_ATTR_SECURE			(0x0 << 10)
	#define VIRTIO_MSG_FFA_AREA_ATTR_NON_SECURE		(0x1 << 10)
	/* Bit[11]: Driver retention requested */
	#define VIRTIO_MSG_FFA_AREA_ATTR_RETAIN			(0x1 << 11)
	__le32 attr;
} __attribute__((packed));

struct bus_area_share_resp {
	__le16 area_id;
	__le16 result;
} __attribute__((packed));

struct bus_area_unshare {
	__le16 area_id;
} __attribute__((packed));

struct bus_area_unshare_resp {
	__le16 area_id;
	__le16 result;
} __attribute__((packed));

struct bus_reset_resp {
	__le16 result;
} __attribute__((packed));

struct bus_event_configure {
	/* Event delivery selection */
	#define VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_POLL		0
	#define VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_NOTIF	1
	#define VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_INDIRECT	2
	#define VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_FIFO		3
	__u8 type;

	__u8 reserved;
	__le16 notify_id;
} __attribute__((packed));

struct bus_event_configure_resp {
	__le16 result;
} __attribute__((packed));

struct bus_fifo_configure {
	__le64 mem_handle;
	__le16 page_count;
	__le16 notify_id;
} __attribute__((packed));

struct bus_fifo_configure_resp {
	__le16 result;
	__le16 notify_id;
} __attribute__((packed));

struct bus_error {
	/* Header of the failed request, all zeroes if it couldn't be trusted */
	__u8 failed_type;
	__u8 failed_msg_id;
	__le16 failed_dev_num;
	__le16 failed_token;
	__le16 failed_msg_size;

	#define VIRTIO_MSG_FFA_ERROR_UNSPECIFIED		0x0
	#define VIRTIO_MSG_FFA_ERROR_MALFORMED			0x1
	#define VIRTIO_MSG_FFA_ERROR_UNSUPPORTED		0x2
	#define VIRTIO_MSG_FFA_ERROR_INVALID_STATE		0x3
	#define VIRTIO_MSG_FFA_ERROR_DEV_NUM_UNAVAILABLE	0x4
	#define VIRTIO_MSG_FFA_ERROR_TRANSPORT_REJECTED		0x5
	#define VIRTIO_MSG_FFA_ERROR_TRANSPORT_NO_RESPONSE	0x6
	__le16 error_code;

	__le16 reserved;
} __attribute__((packed));

struct bus_area_release {
	__le16 area_id;
} __attribute__((packed));

#endif /* _LINUX_VIRTIO_MSG_FFA_H */
