// SPDX-License-Identifier: GPL-2.0+
/*
 * AMP bus implementation for Virtio message transport.
 *
 * Copyright (c) 2027 Advanced Micro Devices, Inc and Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 *
 * The Virtio message AMP is a flavor of Virtio message that can be implemented
 * with a shared memory and bi-directional notification. Individual drivers map
 * the shared memory and provide the base level notification methods.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "virtio_msg_amp.h"

#define to_vmadev(_vmdev) \
	container_of(_vmdev, struct virtio_msg_amp_device, vmdev)
#define to_vmamp(_vmdev) ((struct virtio_msg_amp *)(_vmdev)->bus_data)

#define TIMEOUT_JIFFIES msecs_to_jiffies(100000)
#define MK_RESP(type, msg_id) (((u16)type) << 8 | (u16)(msg_id))

/* Wait up to 100ms for space in the TX queue */
#define TX_RETRIES	1000
#define TX_DELAY_US	100

static unsigned int ping_ms __read_mostly;
module_param(ping_ms, uint, 0444);

static struct virtio_msg_amp_device *
find_vmadev(struct virtio_msg_amp *vmamp, u16 dev_num)
{
	lockdep_assert_held(&vmamp->rx_lock);

	if (unlikely(dev_num >= ARRAY_SIZE(vmamp->devs)))
		return NULL;

	return vmamp->devs[dev_num];
}

static int tx_msg(struct virtio_msg_amp *vmamp, struct virtio_msg *vmsg)
{
	u16 size = le16_to_cpu(vmsg->msg_size);
	int retries = TX_RETRIES, ret;
	unsigned long flags;

	dev_dbg(vmamp->dev, "TX MSG: %*ph\n",
		min_t(int, size, VIRTIO_MSG_AMP_SIZE), vmsg);

	while (retries--) {
		spin_lock_irqsave(&vmamp->tx_lock, flags);
		ret = vmamp_shmem_send(&vmamp->shmem, vmsg, size);
		spin_unlock_irqrestore(&vmamp->tx_lock, flags);

		if (likely(!ret)) {
			vmamp->ops->tx_notify(vmamp);
			return 0;
		}

		if (unlikely(ret != -EAGAIN))
			return ret;

		udelay(TX_DELAY_US);
	}

	dev_err_ratelimited(vmamp->dev, "TX queue full\n");
	return -EIO;
}

/* Must be called with rx_lock held */
static bool rx_msg(struct virtio_msg_amp_response_data *rdata,
		   struct virtio_msg *vmsg, size_t len)
{
	if (!rdata->response ||
	    rdata->expected_response != MK_RESP(vmsg->type, vmsg->msg_id))
		return false;

	memcpy(rdata->response, vmsg, len);
	complete(&rdata->completion);
	return true;
}

static void vmamp_set_ready(struct virtio_msg_amp *vmamp, bool ready)
{
	unsigned long flags;

	spin_lock_irqsave(&vmamp->rx_lock, flags);
	WRITE_ONCE(vmamp->ready, ready);
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);
}

static int xfer_msg(struct virtio_msg_amp *vmamp,
		    struct virtio_msg_amp_response_data *rdata,
		    struct virtio_msg *request, struct virtio_msg *response)
{
	unsigned long flags;
	int ret;

	dev_dbg(vmamp->dev, "Transfer message, type/id=%x:%x\n", request->type,
		request->msg_id);

	if (unlikely(!READ_ONCE(vmamp->ready)))
		return -EIO;

	if (!response)
		return tx_msg(vmamp, request);

	spin_lock_irqsave(&vmamp->rx_lock, flags);
	reinit_completion(&rdata->completion);
	rdata->response = response;
	rdata->expected_response = MK_RESP(request->type | VIRTIO_MSG_TYPE_RESPONSE,
					   request->msg_id);
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);

	ret = tx_msg(vmamp, request);
	if (likely(!ret) &&
	    unlikely(!wait_for_completion_timeout(&rdata->completion,
						  TIMEOUT_JIFFIES))) {
		ret = -ETIMEDOUT;
		dev_err(vmamp->dev, "Failed waiting for a response: %d\n", ret);
	}

	spin_lock_irqsave(&vmamp->rx_lock, flags);
	rdata->response = NULL;
	rdata->expected_response = 0;
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);

	return ret;
}

static int virtio_msg_amp_transfer(struct virtio_msg_device *vmdev,
				   struct virtio_msg *request,
				   struct virtio_msg *response)
{
	struct virtio_msg_amp_device *vmadev = to_vmadev(vmdev);
	struct virtio_msg_amp *vmamp = to_vmamp(vmdev);

	return xfer_msg(vmamp, &vmadev->rdata, request, response);
}

static const char *virtio_msg_amp_bus_info(struct virtio_msg_device *vmdev,
					   u16 *msg_size, u32 *rev, u32 *features)
{
	struct virtio_msg_amp *vmamp = to_vmamp(vmdev);

	*msg_size = min_t(u16, vmamp->shmem.size_queue_elements,
			  VIRTIO_MSG_AMP_SIZE);
	*rev = VIRTIO_MSG_REVISION_1;
	*features = 0;

	return dev_name(vmamp->dev);
}

static void virtio_msg_amp_synchronize_cbs(struct virtio_msg_device *vmdev)
{
	struct virtio_msg_amp *vmamp = to_vmamp(vmdev);
	unsigned long flags;

	/* Wait for the virtqueue callbacks to finish */
	spin_lock_irqsave(&vmamp->rx_lock, flags);
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);
}

/* Unpublish device so that the receive path no longer finds it */
static void unpublish_vmadev(struct virtio_msg_amp *vmamp,
			     struct virtio_msg_amp_device *vmadev)
{
	unsigned long flags;

	if (!vmadev->published)
		return;

	spin_lock_irqsave(&vmamp->rx_lock, flags);
	vmamp->devs[vmadev->vmdev.dev_num] = NULL;
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);

	vmadev->published = false;
}

/*
 * Called on a failed registration, where the device is still published, or on
 * the last reference to the device. The last reference may go long after
 * remove_vmadev() unpublished the device, when vmamp may already be freed,
 * so vmamp is only touched while the device is published.
 */
static void virtio_msg_amp_release(struct virtio_msg_device *vmdev)
{
	struct virtio_msg_amp_device *vmadev = to_vmadev(vmdev);
	struct virtio_msg_amp *vmamp = to_vmamp(vmdev);

	unpublish_vmadev(vmamp, vmadev);
	kfree(vmadev);
}

static struct virtio_msg_ops virtio_msg_amp_ops = {
	.transfer = virtio_msg_amp_transfer,
	.bus_info = virtio_msg_amp_bus_info,
	.synchronize_cbs = virtio_msg_amp_synchronize_cbs,
	.release = virtio_msg_amp_release,
};

/*
 * Unregister the device and unpublish it. Called with devs_lock held.
 *
 * The device stays published while it is unregistered, as its driver needs the
 * responses for the teardown. The reference keeps the device alive until it is
 * unpublished, it is freed by its release once the last reference goes.
 */
static void remove_vmadev(struct virtio_msg_amp *vmamp, u16 dev_num)
{
	struct virtio_msg_amp_device *vmadev = vmamp->devs[dev_num];
	struct device *dev;

	lockdep_assert_held(&vmamp->devs_lock);

	if (!vmadev)
		return;

	dev = get_device(&vmadev->vmdev.vdev.dev);
	virtio_msg_unregister(&vmadev->vmdev);
	unpublish_vmadev(vmamp, vmadev);

	put_device(dev);
}

static void remove_vmdevs(struct virtio_msg_amp *vmamp)
{
	int i = ARRAY_SIZE(vmamp->devs);

	mutex_lock(&vmamp->devs_lock);
	while (i--)
		remove_vmadev(vmamp, i);
	mutex_unlock(&vmamp->devs_lock);
}

/* Must be called with devs_lock held */
static int add_vmadev(struct virtio_msg_amp *vmamp, u16 dev_num)
{
	struct virtio_msg_amp_device *vmadev;
	struct virtio_msg_device *vmdev;
	unsigned long flags;

	lockdep_assert_held(&vmamp->devs_lock);

	if (vmamp->devs[dev_num])
		return 0;

	vmadev = kzalloc_obj(*vmadev);
	if (!vmadev)
		return -ENOMEM;

	vmdev = &vmadev->vmdev;
	vmdev->dev_num = dev_num;
	vmdev->bus_data = vmamp;
	vmdev->ops = &virtio_msg_amp_ops;
	vmdev->vdev.dev.parent = vmamp->dev;
	init_completion(&vmadev->rdata.completion);

	/* Publish the device first, registration needs the responses */
	vmadev->published = true;

	spin_lock_irqsave(&vmamp->rx_lock, flags);
	vmamp->devs[dev_num] = vmadev;
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);

	/* virtio_msg_amp_release() does the cleanup on failure */
	return virtio_msg_register(vmdev);
}

static int virtio_msg_amp_add_devices(struct virtio_msg_amp *vmamp)
{
	u8 req_buf[VIRTIO_MSG_AMP_SIZE];
	u8 res_buf[VIRTIO_MSG_AMP_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_get_devices *req_payload = virtio_msg_payload(request);
	struct bus_get_devices_resp *res_payload = virtio_msg_payload(response);
	int ret = 0, i;
	u16 num;

	static_assert(sizeof(*response) + sizeof(*res_payload) +
		      VMA_MAX_DEVS / 8 <= VIRTIO_MSG_AMP_SIZE);

	virtio_msg_prepare(request, VIRTIO_MSG_BUS_GET_DEVICES, TOKEN_FIXED,
			   sizeof(*req_payload));
	req_payload->offset = 0;
	req_payload->count = cpu_to_le16(VMA_MAX_DEVS);

	ret = xfer_msg(vmamp, &vmamp->rdata, request, response);
	if (unlikely(ret < 0))
		return ret;

	num = le16_to_cpu(res_payload->count);
	if (unlikely(res_payload->offset || num > VMA_MAX_DEVS ||
		     le16_to_cpu(response->msg_size) <
		     sizeof(*response) + sizeof(*res_payload) + DIV_ROUND_UP(num, 8)))
		return -EINVAL;

	mutex_lock(&vmamp->devs_lock);
	for (i = 0; i < num; i++) {
		/* Check if the device's bit is set in the bitmap */
		if (!(res_payload->bitmap[i / 8] & (1 << (i & 7))))
			continue;

		ret = add_vmadev(vmamp, i);
		if (unlikely(ret)) {
			dev_err(vmamp->dev,
				"Failed to register virtio-msg device %d: %d\n",
				i, ret);
			break;
		}
	}
	mutex_unlock(&vmamp->devs_lock);

	if (ret)
		remove_vmdevs(vmamp);

	return ret;
}

static int virtio_msg_amp_bus_ping(struct virtio_msg_amp *vmamp,
				   bool is_response, u16 token, u32 data)
{
	u8 req_buf[VIRTIO_MSG_AMP_SIZE];
	u8 res_buf[VIRTIO_MSG_AMP_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_ping *req_payload = virtio_msg_payload(request);
	struct bus_ping_resp *res_payload = virtio_msg_payload(response);
	int ret;

	virtio_msg_prepare(request, VIRTIO_MSG_BUS_PING, token,
			   sizeof(*req_payload));
	req_payload->data = cpu_to_le32(data);

	if (is_response) {
		request->type |= VIRTIO_MSG_TYPE_RESPONSE;
		response = NULL;
	}

	ret = xfer_msg(vmamp, &vmamp->rdata, request, response);
	if (unlikely(ret < 0))
		return ret;

	if (!is_response &&
	    unlikely(le16_to_cpu(response->msg_size) <
		     sizeof(*response) + sizeof(*res_payload) ||
		     res_payload->data != req_payload->data))
		return -EIO;

	return 0;
}

static void ping_work(struct work_struct *work)
{
	struct virtio_msg_amp *vmamp =
		container_of(work, struct virtio_msg_amp, ping_work.work);
	int ret;

	ret = virtio_msg_amp_bus_ping(vmamp, false, TOKEN_FIXED, 1);
	if (unlikely(ret)) {
		vmamp_set_ready(vmamp, false);
		dev_err(vmamp->dev, "Failed to PING, stop transport: %d\n", ret);
	} else {
		schedule_delayed_work(&vmamp->ping_work, msecs_to_jiffies(ping_ms));
	}
}

static void virtio_msg_amp_event_device(struct virtio_msg_amp *vmamp,
					struct virtio_msg *vmsg)
{
	struct bus_event_device *payload = virtio_msg_payload(vmsg);
	u16 dev_num = le16_to_cpu(payload->device_number);
	u16 state = le16_to_cpu(payload->device_bus_state);
	int ret;

	if (unlikely(le16_to_cpu(vmsg->msg_size) <
		     sizeof(*vmsg) + sizeof(*payload) ||
		     dev_num >= VMA_MAX_DEVS)) {
		dev_err(vmamp->dev, "EVENT_DEVICE: invalid message, dev_num %u\n",
			dev_num);
		return;
	}

	mutex_lock(&vmamp->devs_lock);

	if (state == VIRTIO_MSG_BUS_DEVICE_STATE_REMOVED) {
		if (!vmamp->devs[dev_num]) {
			dev_dbg(vmamp->dev,
				"EVENT_DEVICE: remove for unregistered dev %u\n",
				dev_num);
		} else {
			virtio_msg_mark_removed(&vmamp->devs[dev_num]->vmdev);
			remove_vmadev(vmamp, dev_num);
		}
	} else if (state == VIRTIO_MSG_BUS_DEVICE_STATE_ADDED) {
		ret = add_vmadev(vmamp, dev_num);
		if (unlikely(ret))
			dev_err(vmamp->dev,
				"EVENT_DEVICE: failed to register dev %u: %d\n",
				dev_num, ret);
	} else {
		dev_err(vmamp->dev, "EVENT_DEVICE: unknown state %#x for dev %u\n",
			state, dev_num);
	}

	mutex_unlock(&vmamp->devs_lock);
}

static void virtio_msg_amp_bus_event(struct work_struct *work)
{
	struct virtio_msg_amp *vmamp =
		container_of(work, struct virtio_msg_amp, bus_event_work);
	struct virtio_msg_amp_bus_msg msg;
	struct virtio_msg *vmsg = (void *)msg.buf;
	int ret;

	while (kfifo_get(&vmamp->bus_events, &msg)) {
		switch (vmsg->msg_id) {
		case VIRTIO_MSG_BUS_EVENT_DEVICE:
			virtio_msg_amp_event_device(vmamp, vmsg);
			break;

		case VIRTIO_MSG_BUS_PING:
		{
			struct bus_ping *payload = virtio_msg_payload(vmsg);

			ret = virtio_msg_amp_bus_ping(vmamp, true,
						      le16_to_cpu(vmsg->token),
						      le32_to_cpu(payload->data));
			if (unlikely(ret))
				dev_err(vmamp->dev, "PING response failed: %d\n", ret);
			break;
		}

		default:
			break;
		}
	}
}

void virtio_msg_amp_event(struct virtio_msg_amp *vmamp)
{
	struct virtio_msg_amp_bus_msg msg;
	struct virtio_msg *vmsg = (struct virtio_msg *)msg.buf;
	struct virtio_msg_amp_device *vmadev;
	unsigned long flags;
	u16 dev_num;
	size_t len;
	int ret;

	/* Several notification vectors may call this in parallel */
	spin_lock_irqsave(&vmamp->rx_lock, flags);

	if (unlikely(!vmamp->ready))
		goto unlock;

	while (!vmamp_shmem_recv(&vmamp->shmem, msg.buf, sizeof(msg.buf))) {
		dev_num = le16_to_cpu(vmsg->dev_num);
		len = min_t(size_t, le16_to_cpu(vmsg->msg_size),
			    min_t(size_t, vmamp->shmem.size_queue_elements,
				  VIRTIO_MSG_AMP_SIZE));
		ret = 0;
		dev_dbg(vmamp->dev, "RX MSG: %*ph\n", (int)len, vmsg);

		if (vmsg->type & VIRTIO_MSG_TYPE_RESPONSE) {
			if (vmsg->type & VIRTIO_MSG_TYPE_BUS) {
				if (rx_msg(&vmamp->rdata, vmsg, len))
					continue;
			} else {
				vmadev = find_vmadev(vmamp, dev_num);
				if (vmadev && rx_msg(&vmadev->rdata, vmsg, len))
					continue;
			}
		} else if (vmsg->type & VIRTIO_MSG_TYPE_BUS) {
			if (vmamp->stopping)
				continue;

			if (kfifo_put(&vmamp->bus_events, msg)) {
				schedule_work(&vmamp->bus_event_work);
				continue;
			}
			ret = -ENOSPC;
		} else {
			vmadev = find_vmadev(vmamp, dev_num);
			if (vmadev) {
				ret = virtio_msg_event(&vmadev->vmdev, vmsg);
				if (!ret || ret == -EIO)
					continue;
			}
		}

		dev_warn_ratelimited(vmamp->dev,
				     "Unexpected msg dev_num=%d, type/id=%02x/%02x, ret=%d\n",
				     dev_num, vmsg->type, vmsg->msg_id, ret);
	}

unlock:
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);
}
EXPORT_SYMBOL_GPL(virtio_msg_amp_event);

static int virtio_msg_amp_init(struct virtio_msg_amp *vmamp)
{
	int ret;

	ret = vmamp_shmem_init(&vmamp->shmem);
	if (ret)
		return ret;

	if (unlikely(vmamp->shmem.size_queue_elements < VIRTIO_MSG_MIN_MAX_SIZE)) {
		dev_err(vmamp->dev, "Queue element size %u below minimum %u\n",
			vmamp->shmem.size_queue_elements, VIRTIO_MSG_MIN_MAX_SIZE);
		return -EINVAL;
	}

	ret = vmamp_shmem_queue_init(&vmamp->shmem);
	if (ret)
		return ret;

	vmamp_set_ready(vmamp, true);

	ret = virtio_msg_amp_add_devices(vmamp);
	if (ret)
		goto shutdown;

	if (ping_ms)
		schedule_delayed_work(&vmamp->ping_work, msecs_to_jiffies(ping_ms));

	return 0;

shutdown:
	vmamp_set_ready(vmamp, false);
	vmamp_shmem_queue_shutdown(&vmamp->shmem);
	return ret;
}

static void virtio_msg_amp_init_work(struct work_struct *work)
{
	struct virtio_msg_amp *vmamp =
		container_of(work, struct virtio_msg_amp, init_work);
	u32 retries = 0;
	int ret;

	do {
		ret = virtio_msg_amp_init(vmamp);
		if (!ret)
			return;

		if (ret != -EAGAIN) {
			dev_err(vmamp->dev, "AMP init failed: %d\n", ret);
			return;
		}

		usleep_range(VMAMP_SHMEM_DELAY_MIN, VMAMP_SHMEM_DELAY_MAX);
	} while (++retries < VMAMP_SHMEM_RETRIES);

	dev_err(vmamp->dev, "Timed out waiting for peer shmem layout\n");
}

int virtio_msg_amp_register(struct virtio_msg_amp *vmamp)
{
	int ret;

	vmamp->ready = false;
	vmamp->stopping = false;
	spin_lock_init(&vmamp->tx_lock);
	spin_lock_init(&vmamp->rx_lock);
	mutex_init(&vmamp->devs_lock);
	init_completion(&vmamp->rdata.completion);
	INIT_KFIFO(vmamp->bus_events);
	INIT_WORK(&vmamp->bus_event_work, virtio_msg_amp_bus_event);
	INIT_WORK(&vmamp->init_work, virtio_msg_amp_init_work);
	INIT_DELAYED_WORK(&vmamp->ping_work, ping_work);

	ret = virtio_msg_amp_init(vmamp);
	if (ret == -EAGAIN) {
		/*
		 * The peer may not be ready yet, handle rest of initialization
		 * in a separate thread.
		 */
		schedule_work(&vmamp->init_work);
		ret = 0;
	}

	return ret;
}
EXPORT_SYMBOL_GPL(virtio_msg_amp_register);

void virtio_msg_amp_unregister(struct virtio_msg_amp *vmamp)
{
	unsigned long flags;

	/* Stop new bus events, so devices are not added behind our back */
	spin_lock_irqsave(&vmamp->rx_lock, flags);
	vmamp->stopping = true;
	spin_unlock_irqrestore(&vmamp->rx_lock, flags);

	cancel_work_sync(&vmamp->init_work);
	cancel_delayed_work_sync(&vmamp->ping_work);
	cancel_work_sync(&vmamp->bus_event_work);

	/* The peer is still reachable, let the devices reset cleanly */
	remove_vmdevs(vmamp);

	/*
	 * Once ready is cleared under rx_lock, no virtio_msg_amp_event() call
	 * can use the shared memory anymore.
	 */
	vmamp_set_ready(vmamp, false);
	vmamp_shmem_queue_shutdown(&vmamp->shmem);
}
EXPORT_SYMBOL_GPL(virtio_msg_amp_unregister);

MODULE_AUTHOR("Bill Mills <bill.mills@linaro.org>");
MODULE_AUTHOR("Viresh Kumar <viresh.kumar@linaro.org>");
MODULE_DESCRIPTION("Virtio-message for AMP systems");
MODULE_LICENSE("GPL");
