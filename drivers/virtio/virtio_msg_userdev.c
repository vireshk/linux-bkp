// SPDX-License-Identifier: GPL-2.0+
/*
 * Userspace device bus for Virtio message transport.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 *
 * The devices on this bus are implemented by userspace: the requests of their
 * drivers are read, and the responses and events written, through the virtio
 * message I/O interface. The device memory is restricted to a reserved
 * memory region, which userspace maps to access the virtqueues and buffers.
 */

#define pr_fmt(fmt) "virtio-msg-userdev: " fmt

#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/err.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/virtio.h>
#include <uapi/linux/virtio_msg.h>
#include <uapi/linux/virtio_msg_userdev.h>

#include "virtio_msg_internal.h"

struct vmud_device {
	struct virtio_msg_device vmdev;
	struct list_head list;
	bool removing;
	bool published;
};

struct virtio_msg_ud {
	/* Protects list, and the devices on it while they handle events */
	struct mutex lock;
	struct list_head list;

	/* Serializes transfers */
	spinlock_t xfer_lock;

	struct miscdevice misc;
	struct virtio_msg_io vmio;
	struct virtio_msg *response;
	struct reserved_mem *rmem;
	struct device *dev;
	struct completion completion;
};

#define vmdev_to_vmud(_vmdev) \
	((struct virtio_msg_ud *)(_vmdev)->bus_data)
#define vmio_to_vmud(_vmio) \
	container_of(_vmio, struct virtio_msg_ud, vmio)
#define mdev_to_vmud(_mdev) \
	container_of(_mdev, struct virtio_msg_ud, misc)
#define vmdev_to_vmuddev(_vmdev) \
	container_of(_vmdev, struct vmud_device, vmdev)

static const char *virtio_msg_ud_bus_info(struct virtio_msg_device *vmdev,
					  u16 *msg_size, u32 *rev, u32 *features)
{
	struct virtio_msg_ud *vmud = vmdev_to_vmud(vmdev);

	*msg_size = VIRTIO_MSG_MIN_MAX_SIZE;
	*rev = VIRTIO_MSG_REVISION_1;

	/* No transport feature negotiation, use the baseline profile */
	*features = 0;

	return dev_name(vmud->dev);
}

static int virtio_msg_ud_transfer(struct virtio_msg_device *vmdev,
				  struct virtio_msg *request,
				  struct virtio_msg *response)
{
	struct virtio_msg_ud *vmud = vmdev_to_vmud(vmdev);
	struct virtio_msg_io *vmio = &vmud->vmio;

	/* Allow only one transaction to progress at once. */
	guard(spinlock)(&vmud->xfer_lock);

	/*
	 * Set `vmsg` to `request` and wake up the `read()` thread, the
	 * `write()` thread finishes the completion.
	 */
	vmud->response = response;
	WRITE_ONCE(vmio->vmsg, request);
	wake_up_poll(&vmio->wait, EPOLLIN);

	/*
	 * Wait here for the `write()` thread to finish and not return
	 * before the operation is finished to avoid any potential
	 * races.
	 *
	 * Can't make a sleep-able call here as this may get called from under
	 * RCU locks (eg: vsock).
	 */
	while (!try_wait_for_completion(&vmud->completion))
		cpu_relax();

	/* Clear the pointers, just to be safe */
	vmio->vmsg = NULL;
	vmud->response = NULL;

	return 0;
}

/*
 * Remove the device from the list, so that the receive path no longer finds it.
 * The lookups in progress finish before this returns, as they hold vmud->lock.
 */
static void unpublish_vmuddev(struct virtio_msg_ud *vmud,
			      struct vmud_device *vmuddev)
{
	if (!vmuddev->published)
		return;

	guard(mutex)(&vmud->lock);
	list_del(&vmuddev->list);
	vmuddev->published = false;
}

/*
 * Called on a failed registration, where the device is still published, or on
 * the last reference to the device. The last reference may go long after
 * remove_vmuddev() unpublished the device, when vmud may already be freed,
 * so vmud is only touched while the device is published.
 */
static void virtio_msg_ud_release(struct virtio_msg_device *vmdev)
{
	struct virtio_msg_ud *vmud = vmdev_to_vmud(vmdev);
	struct vmud_device *vmuddev = vmdev_to_vmuddev(vmdev);

	unpublish_vmuddev(vmud, vmuddev);
	kfree(vmuddev);
}

static struct virtio_msg_ops virtio_msg_ud_ops = {
	.transfer = virtio_msg_ud_transfer,
	.bus_info = virtio_msg_ud_bus_info,
	.release = virtio_msg_ud_release,
};

/* Called with lock held */
static struct vmud_device *find_vmuddev(struct virtio_msg_ud *vmud, u16 dev_num)
{
	struct vmud_device *vmuddev;

	lockdep_assert_held(&vmud->lock);

	list_for_each_entry(vmuddev, &vmud->list, list) {
		if (vmuddev->vmdev.dev_num == dev_num)
			return vmuddev;
	}

	return NULL;
}

static int virtio_msg_ud_io_handle(struct virtio_msg_io *vmio,
				   struct virtio_msg *vmsg)
{
	struct virtio_msg_ud *vmud = vmio_to_vmud(vmio);
	u16 size = le16_to_cpu(vmsg->msg_size);
	struct vmud_device *vmuddev;

	/* Messages can't exceed the size this bus advertises */
	if (unlikely(size > VIRTIO_MSG_MIN_MAX_SIZE)) {
		dev_err(vmud->dev, "Message too large: %u\n", size);
		return -EMSGSIZE;
	}

	/* The bus doesn't support bus messages */
	if (unlikely(vmsg->type & VIRTIO_MSG_TYPE_BUS)) {
		dev_err(vmud->dev, "Unsupported bus message: %02x\n",
			vmsg->msg_id);
		return -EINVAL;
	}

	/* Response message */
	if (vmsg->type & VIRTIO_MSG_TYPE_RESPONSE) {
		if (vmud->response)
			memcpy(vmud->response, vmsg, size);

		complete(&vmud->completion);
		return 0;
	}

	/* The lock keeps the device from being released under the event */
	guard(mutex)(&vmud->lock);

	vmuddev = find_vmuddev(vmud, le16_to_cpu(vmsg->dev_num));
	if (vmuddev)
		virtio_msg_event(&vmuddev->vmdev, vmsg);

	return 0;
}

static struct virtio_msg_io_ops vmud_io_ops = {
	.handle = virtio_msg_ud_io_handle,
};

static int add_vmuddev(struct virtio_msg_ud *vmud,
		       struct virtio_msg_userdev_info *info)
{
	struct vmud_device *vmuddev;
	int ret;

	if (info->dev_num > U16_MAX)
		return -EINVAL;

	scoped_guard(mutex, &vmud->lock) {
		if (find_vmuddev(vmud, info->dev_num))
			return -EEXIST;

		vmuddev = kzalloc_obj(*vmuddev);
		if (!vmuddev)
			return -ENOMEM;

		vmuddev->vmdev.dev_num = info->dev_num;
		vmuddev->vmdev.ops = &virtio_msg_ud_ops;
		vmuddev->vmdev.vdev.dev.parent = vmud->dev;
		vmuddev->vmdev.bus_data = vmud;

		/* Published before registration, to receive events at probe */
		list_add(&vmuddev->list, &vmud->list);
		vmuddev->published = true;
	}

	/*
	 * Not under the lock, as the device's driver waits for events while it
	 * probes. On failure, the device is released with
	 * virtio_msg_ud_release().
	 */
	ret = virtio_msg_register(&vmuddev->vmdev);
	if (ret)
		dev_err(vmud->dev, "Failed to register device %u (%d)\n",
			info->dev_num, ret);

	return ret;
}

/*
 * Unregister the device and unpublish it. Called without vmud->lock, as the
 * driver may wait for events while it is removed.
 *
 * The device stays published while it is unregistered, as its driver needs the
 * responses for the teardown. The reference keeps the device alive until it is
 * unpublished, it is freed by its release once the last reference goes.
 */
static void remove_vmuddev(struct virtio_msg_ud *vmud,
			   struct vmud_device *vmuddev)
{
	struct device *dev = get_device(&vmuddev->vmdev.vdev.dev);

	virtio_msg_unregister(&vmuddev->vmdev);
	unpublish_vmuddev(vmud, vmuddev);

	put_device(dev);
}

static int vmud_ioctl_remove(struct virtio_msg_ud *vmud,
			     struct virtio_msg_userdev_info *info)
{
	struct vmud_device *vmuddev;

	if (info->dev_num > U16_MAX)
		return -EINVAL;

	scoped_guard(mutex, &vmud->lock) {
		vmuddev = find_vmuddev(vmud, info->dev_num);
		if (!vmuddev || vmuddev->removing) {
			dev_err(vmud->dev, "Failed to find device %u\n",
				info->dev_num);
			return -ENODEV;
		}

		vmuddev->removing = true;
	}

	remove_vmuddev(vmud, vmuddev);
	return 0;
}

static void remove_vmuddevs(struct virtio_msg_ud *vmud)
{
	struct vmud_device *vmuddev;

	while (true) {
		scoped_guard(mutex, &vmud->lock) {
			list_for_each_entry(vmuddev, &vmud->list, list) {
				if (!vmuddev->removing) {
					vmuddev->removing = true;
					break;
				}
			}

			if (list_entry_is_head(vmuddev, &vmud->list, list))
				return;
		}

		remove_vmuddev(vmud, vmuddev);
	}
}

static int vmud_open(struct inode *inode, struct file *file)
{
	struct miscdevice *mdev = file->private_data;

	file->private_data = mdev_to_vmud(mdev);
	return 0;
}

static long vmud_ioctl(struct file *file, unsigned int cmd, unsigned long data)
{
	struct virtio_msg_ud *vmud = file->private_data;
	struct virtio_msg_userdev_info info;

	if (copy_from_user(&info, (void __user *)data, sizeof(info)))
		return -EFAULT;

	switch (cmd) {
	case VIRTIO_MSG_USERDEV_ADD:
		return add_vmuddev(vmud, &info);

	case VIRTIO_MSG_USERDEV_REMOVE:
		return vmud_ioctl_remove(vmud, &info);

	default:
		return -ENOTTY;
	}
}

static int vmud_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct virtio_msg_ud *vmud = file->private_data;
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;

	if (size > vmud->rmem->size || offset > vmud->rmem->size - size)
		return -EINVAL;

	return remap_pfn_range(vma, vma->vm_start,
			       (vmud->rmem->base + offset) >> PAGE_SHIFT, size,
			       vma->vm_page_prot);
}

static loff_t vmud_llseek(struct file *file, loff_t offset, int whence)
{
	struct virtio_msg_ud *vmud = file->private_data;

	return fixed_size_llseek(file, offset, whence, vmud->rmem->size);
}

static const struct file_operations vmud_miscdev_fops = {
	.owner = THIS_MODULE,
	.open = vmud_open,
	.unlocked_ioctl = vmud_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = vmud_mmap,
	.llseek = vmud_llseek,
};

static int virtio_msg_ud_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct virtio_msg_ud *vmud;
	int ret;

	vmud = devm_kzalloc(dev, sizeof(*vmud), GFP_KERNEL);
	if (!vmud)
		return -ENOMEM;

	vmud->rmem = of_reserved_mem_lookup(dev->of_node);
	if (!vmud->rmem) {
		dev_err(dev, "failed to acquire memory region\n");
		return -ENODEV;
	}

	ret = reserved_mem_device_init(dev, vmud->rmem);
	if (ret)
		return ret;

	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		dev_warn(dev, "Failed to enable 64-bit or 32-bit DMA\n");

	INIT_LIST_HEAD(&vmud->list);
	mutex_init(&vmud->lock);
	spin_lock_init(&vmud->xfer_lock);
	vmud->dev = dev;
	vmud->vmio.parent = dev;
	vmud->vmio.ops = &vmud_io_ops;
	init_completion(&vmud->completion);

	vmud->misc.name = "virtio-msg-userdev";
	vmud->misc.minor = MISC_DYNAMIC_MINOR;
	vmud->misc.fops = &vmud_miscdev_fops;

	/* Messages must reach userspace before devices can be added */
	ret = virtio_msg_io_register(&vmud->vmio);
	if (ret) {
		dev_err(dev, "Could not register virtio-msg I/O interface\n");
		goto mem_release;
	}

	ret = misc_register(&vmud->misc);
	if (ret)
		goto io_unregister;

	platform_set_drvdata(pdev, vmud);

	return 0;

io_unregister:
	virtio_msg_io_unregister(&vmud->vmio);
mem_release:
	of_reserved_mem_device_release(dev);
	return ret;
}

static void virtio_msg_ud_remove(struct platform_device *pdev)
{
	struct virtio_msg_ud *vmud = platform_get_drvdata(pdev);

	/* Remove the devices while userspace can still answer their messages */
	misc_deregister(&vmud->misc);
	remove_vmuddevs(vmud);
	virtio_msg_io_unregister(&vmud->vmio);
	of_reserved_mem_device_release(&pdev->dev);
}

static const struct of_device_id virtio_msg_ud_match_table[] = {
	{ .compatible = "virtio,msg-userdev" },
	{ }
};
MODULE_DEVICE_TABLE(of, virtio_msg_ud_match_table);

static struct platform_driver virtio_msg_ud_driver = {
	.probe = virtio_msg_ud_probe,
	.remove = virtio_msg_ud_remove,
	.driver = {
		.name = "virtio-msg-userdev",
		.of_match_table = virtio_msg_ud_match_table,
	},
};
module_platform_driver(virtio_msg_ud_driver);

MODULE_AUTHOR("Viresh Kumar <viresh.kumar@linaro.org>");
MODULE_DESCRIPTION("Virtio message userspace device bus driver");
MODULE_LICENSE("GPL");
