/* SPDX-License-Identifier: ((GPL-2.0 WITH Linux-syscall-note) OR BSD-3-Clause) */
/*
 * Virtio message userspace device bus header.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 */

#ifndef _LINUX_VIRTIO_MSG_USERDEV_H
#define _LINUX_VIRTIO_MSG_USERDEV_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Device to add to, or remove from, the bus */
struct virtio_msg_userdev_info {
	__u32 dev_num;
};

#define VIRTIO_MSG_USERDEV_ADD		_IOW('P', 0, struct virtio_msg_userdev_info)
#define VIRTIO_MSG_USERDEV_REMOVE	_IOW('P', 1, struct virtio_msg_userdev_info)

#endif /* _LINUX_VIRTIO_MSG_USERDEV_H */
