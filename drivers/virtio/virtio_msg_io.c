// SPDX-License-Identifier: GPL-2.0+
/*
 * Virtio message transport userspace message I/O interface.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 */

#define pr_fmt(fmt) "virtio-msg: " fmt

#include <linux/err.h>
#include <linux/fs.h>
#include <linux/idr.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "virtio_msg_internal.h"

#define to_virtio_msg_io(_misc) \
	container_of(_misc, struct virtio_msg_io, misc)

static DEFINE_IDA(device_ids);

static ssize_t vmsg_miscdev_read(struct file *file, char __user *buf,
				 size_t count, loff_t *pos)
{
	struct miscdevice *misc = file->private_data;
	struct virtio_msg_io *vmio = to_virtio_msg_io(misc);
	size_t size;

	/* read() must be done after poll() passes */
	if (!READ_ONCE(vmio->vmsg))
		return -EAGAIN;

	size = le16_to_cpu(vmio->vmsg->msg_size);

	if (unlikely(count < size))
		return -EMSGSIZE;

	if (copy_to_user(buf, vmio->vmsg, size))
		return -EFAULT;

	vmio->vmsg = NULL;

	return size;
}

static ssize_t vmsg_miscdev_write(struct file *file, const char __user *buf,
				  size_t count, loff_t *pos)
{
	struct miscdevice *misc = file->private_data;
	struct virtio_msg_io *vmio = to_virtio_msg_io(misc);
	u16 size;
	int ret;

	if (unlikely(count < sizeof(struct virtio_msg))) {
		dev_err(vmio->parent, "Message too small: %zu\n", count);
		return -EINVAL;
	}

	struct virtio_msg *vmsg __free(kfree) = memdup_user(buf, count);
	if (IS_ERR(vmsg))
		return PTR_ERR(vmsg);

	/*
	 * The buses trust msg_size, it must cover the header and fit the write.
	 */
	size = le16_to_cpu(vmsg->msg_size);
	if (unlikely(size < sizeof(*vmsg) || size > count)) {
		dev_err(vmio->parent, "Invalid message size: %u (%zu)\n", size,
			count);
		return -EINVAL;
	}

	ret = vmio->ops->handle(vmio, vmsg);
	if (ret)
		return ret;

	return count;
}

static __poll_t vmsg_miscdev_poll(struct file *file, poll_table *wait)
{
	struct miscdevice *misc = file->private_data;
	struct virtio_msg_io *vmio = to_virtio_msg_io(misc);
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &vmio->wait, wait);

	if (READ_ONCE(vmio->vmsg))
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static const struct file_operations vmsg_miscdev_fops = {
	.owner = THIS_MODULE,
	.read = vmsg_miscdev_read,
	.write = vmsg_miscdev_write,
	.poll = vmsg_miscdev_poll,
};

/**
 * virtio_msg_io_register - Register a user-space accessible virtio message device
 * @vmio: Pointer to the virtio message I/O device
 *
 * Initializes and registers a user-accessible virtio message device as a `misc`
 * character device. Upon successful registration, the device appears in
 * userspace as `/dev/virtio-msg-N` where `N` is a unique identifier assigned at
 * runtime.
 *
 * The resulting device node allows user-space interaction with the virtio
 * message transport.
 *
 * Return: 0 on success, or a negative error code on failure.
 */
int virtio_msg_io_register(struct virtio_msg_io *vmio)
{
	int ret;
	u8 id;

	if (!vmio || !vmio->ops)
		return -EINVAL;

	ret = ida_alloc_range(&device_ids, 0, U8_MAX, GFP_KERNEL);
	if (ret < 0)
		return ret;
	id = ret;

	vmio->id = id;
	vmio->misc.parent = vmio->parent;
	vmio->misc.minor = MISC_DYNAMIC_MINOR;
	vmio->misc.fops = &vmsg_miscdev_fops;
	snprintf(vmio->name, sizeof(vmio->name), "virtio-msg-%u", id);
	vmio->misc.name = vmio->name;

	init_waitqueue_head(&vmio->wait);

	ret = misc_register(&vmio->misc);
	if (ret) {
		ida_free(&device_ids, id);
		return ret;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(virtio_msg_io_register);

/**
 * virtio_msg_io_unregister - Unregister a user-space virtio message device
 * @vmio: Pointer to the virtio message I/O device
 *
 * Unregisters a previously registered virtio message device from the misc
 * subsystem.
 */
void virtio_msg_io_unregister(struct virtio_msg_io *vmio)
{
	misc_deregister(&vmio->misc);
	ida_free(&device_ids, vmio->id);
}
EXPORT_SYMBOL_GPL(virtio_msg_io_unregister);
