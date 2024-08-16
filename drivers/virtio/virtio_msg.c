// SPDX-License-Identifier: GPL-2.0+
/*
 * Virtio message transport.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 *
 * The virtio-msg transport encapsulates virtio operations as discrete message
 * exchanges rather than relying on PCI or memory-mapped I/O regions. It
 * separates bus-level functionality (e.g., device enumeration, hotplug events)
 * from device-specific operations (e.g., feature negotiation, virtqueue setup),
 * ensuring that a single, generic transport layer can be reused across multiple
 * bus implementations (like ARM Firmware Framework (FF-A), IPC, etc.).
 *
 * This file implements the generic Virtio message transport layer.
 */

#define pr_fmt(fmt) "virtio-msg: " fmt

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/virtio.h>
#include <linux/virtio_config.h>
#include <linux/virtio_features.h>
#include <linux/virtio_ring.h>
#include <uapi/linux/virtio_msg.h>

#include "virtio_msg_internal.h"

#define to_virtio_msg_device(_vdev)	\
	container_of(_vdev, struct virtio_msg_device, vdev)

/* Feature blocks (of 32 bits each) supported by Linux */
#define VIRTIO_MSG_FEATURE_BLOCKS	(VIRTIO_FEATURES_BITS / 32)

/*
 * Every transport message must fit in the smallest maximum message size a bus
 * is allowed to advertise.
 */
#define VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(size)				\
	static_assert(sizeof(struct virtio_msg) + (size) <=		\
		      VIRTIO_MSG_MIN_MAX_SIZE)

static inline bool strict_config(struct virtio_msg_device *vmdev)
{
	return vmdev->transport_features &
		VIRTIO_MSG_F_STRICT_CONFIG_GENERATION;
}

static void msg_prepare(struct virtio_msg *vmsg, bool bus, u8 msg_id,
			u16 dev_num, u16 token, u16 payload_size)
{
	u16 size = sizeof(*vmsg) + payload_size;

	memset(vmsg, 0, size);

	if (bus) {
		vmsg->type = VIRTIO_MSG_TYPE_BUS;
	} else {
		vmsg->type = VIRTIO_MSG_TYPE_TRANSPORT;
		vmsg->dev_num = cpu_to_le16(dev_num);
	}

	vmsg->msg_id = msg_id;
	vmsg->token = cpu_to_le16(token);
	vmsg->msg_size = cpu_to_le16(size);
}

static void transport_msg_prepare(struct virtio_msg_device *vmdev, u8 msg_id,
				  u16 payload_size)
{
	msg_prepare(vmdev->request, false, msg_id, vmdev->dev_num, TOKEN_FIXED,
		    payload_size);
}

/**
 * virtio_msg_prepare - Initialize a virtio message for bus transfer
 * @vmsg: Pointer to the virtio message structure to initialize
 * @msg_id: Message ID to set in the message header
 * @token: Token for the transaction.
 * @payload_size: Size of the payload (in bytes)
 *
 * Prepares a virtio_msg structure for transmission over the bus transport
 * (VIRTIO_MSG_TYPE_BUS). The payload buffer follows the header.
 */
void virtio_msg_prepare(struct virtio_msg *vmsg, u8 msg_id, u16 token,
			u16 payload_size)
{
	msg_prepare(vmsg, true, msg_id, 0, token, payload_size);
}
EXPORT_SYMBOL_GPL(virtio_msg_prepare);

/*
 * Send the prepared request and wait for its response. The response is
 * validated to be a transport response to the same request, for the same
 * device, carrying at least @resp_payload_size bytes of payload. Malformed
 * responses are discarded and reported as a failure.
 *
 * The token is owned by the bus and is opaque to the transport, it is not
 * checked here.
 */
static int virtio_msg_xfer(struct virtio_msg_device *vmdev,
			   size_t resp_payload_size)
{
	struct virtio_msg *request = vmdev->request;
	struct virtio_msg *response = vmdev->response;
	u16 size;
	int ret;

	if (unlikely(READ_ONCE(vmdev->removed)))
		return -ENODEV;

	memset(response, 0, vmdev->msg_size);

	ret = vmdev->ops->transfer(vmdev, request, response);
	if (unlikely(ret)) {
		dev_err(&vmdev->vdev.dev, "Transfer request failed (%d)\n", ret);
		return ret;
	}

	size = le16_to_cpu(response->msg_size);

	if (unlikely(!(response->type & VIRTIO_MSG_TYPE_RESPONSE) ||
		     response->type & VIRTIO_MSG_TYPE_BUS ||
		     response->msg_id != request->msg_id ||
		     response->dev_num != request->dev_num ||
		     size < sizeof(*response) + resp_payload_size ||
		     size > vmdev->msg_size)) {
		dev_err_ratelimited(&vmdev->vdev.dev,
				    "Malformed response: type/id=%02x/%02x, dev=%u, size=%u\n",
				    response->type, response->msg_id,
				    le16_to_cpu(response->dev_num), size);
		return -EIO;
	}

	return 0;
}

static int virtio_msg_get_device_info(struct virtio_msg_device *vmdev)
{
	struct get_device_info_resp *payload = virtio_msg_payload(vmdev->response);
	struct virtio_device *vdev = &vmdev->vdev;
	u32 admin_vq_start, admin_vq_count;
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_DEVICE_INFO, 0);

	ret = virtio_msg_xfer(vmdev, sizeof(*payload));
	if (ret)
		return ret;

	vdev->id.device = le32_to_cpu(payload->device_id);
	if (vdev->id.device == 0) {
		/*
		 * A virtio device with ID 0 is a placeholder and indicates no
		 * valid device function is present.
		 */
		return -ENODEV;
	}

	vdev->id.vendor = le32_to_cpu(payload->vendor_id);
	vmdev->config_size = le32_to_cpu(payload->config_size);
	vmdev->num_feature_blocks = le32_to_cpu(payload->num_feature_blocks);
	vmdev->max_virtqueues = le32_to_cpu(payload->max_virtqueues);
	admin_vq_start = le32_to_cpu(payload->admin_vq_start);
	admin_vq_count = le32_to_cpu(payload->admin_vq_count);

	if (vmdev->max_virtqueues > 65536) {
		dev_err(&vdev->dev, "Invalid max_virtqueues (%u)\n",
			vmdev->max_virtqueues);
		return -EINVAL;
	}

	if ((!admin_vq_count && admin_vq_start) ||
	    (u64)admin_vq_start + admin_vq_count > vmdev->max_virtqueues) {
		dev_err(&vdev->dev, "Invalid admin virtqueues (%u: %u)\n",
			admin_vq_start, admin_vq_count);
		return -EINVAL;
	}

	/*
	 * Linux supports only VIRTIO_FEATURES_BITS feature bits, don't read or
	 * write more feature blocks than that. Features in the blocks beyond
	 * aren't negotiated and remain unset.
	 */
	vmdev->num_feature_blocks = min(vmdev->num_feature_blocks,
					VIRTIO_MSG_FEATURE_BLOCKS);

	return 0;
}

static void virtio_msg_get_features(struct virtio_device *vdev, u64 *features)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	struct get_features *req_payload = virtio_msg_payload(vmdev->request);
	struct get_features_resp *res_payload = virtio_msg_payload(vmdev->response);
	u32 i, num = vmdev->num_feature_blocks;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload) +
				       VIRTIO_MSG_FEATURE_BLOCKS * sizeof(__le32));

	virtio_features_zero(features);

	if (!num)
		return;

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_DEVICE_FEATURES,
			      sizeof(*req_payload));
	req_payload->block_index = 0;
	req_payload->num_blocks = cpu_to_le32(num);

	if (virtio_msg_xfer(vmdev, sizeof(*res_payload) + num * sizeof(__le32)))
		return;

	if (res_payload->block_index != req_payload->block_index ||
	    res_payload->num_blocks != req_payload->num_blocks) {
		dev_err(&vdev->dev, "Invalid feature blocks in response\n");
		return;
	}

	for (i = 0; i < num; i++)
		features[i / 2] |= (u64)le32_to_cpu(res_payload->features[i]) <<
				   ((i % 2) * 32);
}

static int virtio_msg_finalize_features(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	struct set_features *payload = virtio_msg_payload(vmdev->request);
	u32 i, num = vmdev->num_feature_blocks;
	bool ring_reset;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload) +
				       VIRTIO_MSG_FEATURE_BLOCKS * sizeof(__le32));

	ring_reset = __virtio_test_bit(vdev, VIRTIO_F_RING_RESET);

	/* Give virtio_ring a chance to accept features */
	vring_transport_features(vdev);

	/* RESET_VQUEUE is supported by the transport */
	if (ring_reset)
		__virtio_set_bit(vdev, VIRTIO_F_RING_RESET);

	/* Not supported by this transport */
	__virtio_clear_bit(vdev, VIRTIO_F_NOTIF_CONFIG_DATA);

	if (!num)
		return 0;

	transport_msg_prepare(vmdev, VIRTIO_MSG_SET_DRIVER_FEATURES,
			      sizeof(*payload) + num * sizeof(__le32));

	payload->block_index = 0;
	payload->num_blocks = cpu_to_le32(num);

	for (i = 0; i < num; i++)
		payload->features[i] =
			cpu_to_le32(vdev->features_array[i / 2] >> ((i % 2) * 32));

	return virtio_msg_xfer(vmdev, 0);
}

static u32 virtio_msg_generation(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	struct get_config *req_payload = virtio_msg_payload(vmdev->request);
	struct get_config_resp *res_payload = virtio_msg_payload(vmdev->response);

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_CONFIG, sizeof(*req_payload));
	req_payload->offset = 0;
	req_payload->length = 0;

	if (!virtio_msg_xfer(vmdev, sizeof(*res_payload)))
		vmdev->generation_count = le32_to_cpu(res_payload->generation);

	return vmdev->generation_count;
}

static void virtio_msg_get(struct virtio_device *vdev, unsigned int offset,
			   void *buf, unsigned int len)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	struct get_config *req_payload = virtio_msg_payload(vmdev->request);
	struct get_config_resp *res_payload = virtio_msg_payload(vmdev->response);
	u32 i = 0, max;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	if ((u64)offset + len > vmdev->config_size) {
		dev_err(&vmdev->vdev.dev,
			"Invalid config read operation: %u: %u: %u\n", offset,
			len, vmdev->config_size);
		return;
	}

	/* Maximum payload size available in the response message buffer */
	max = vmdev->msg_size - sizeof(*vmdev->response) - sizeof(*res_payload);

	while (i != len) {
		u32 size = min(max, len - i);

		transport_msg_prepare(vmdev, VIRTIO_MSG_GET_CONFIG, sizeof(*req_payload));
		req_payload->offset = cpu_to_le32(offset + i);
		req_payload->length = cpu_to_le32(size);

		if (virtio_msg_xfer(vmdev, sizeof(*res_payload) + size))
			return;

		if (res_payload->offset != req_payload->offset ||
		    res_payload->length != req_payload->length) {
			dev_err(&vdev->dev, "Invalid config read response\n");
			return;
		}

		vmdev->generation_count = le32_to_cpu(res_payload->generation);

		/* Buffer holds the data in little endian */
		memcpy(buf + i, res_payload->data, size);
		i += size;
	}
}

/*
 * Write a chunk of the configuration space. Returns 0 if the device applied
 * the write in full, -EAGAIN if the device didn't apply it.
 */
static int virtio_msg_set_chunk(struct virtio_msg_device *vmdev, u32 offset,
				const void *buf, u32 size)
{
	struct set_config *req_payload = virtio_msg_payload(vmdev->request);
	struct set_config_resp *res_payload = virtio_msg_payload(vmdev->response);
	bool retried = false;
	u32 generation;
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));

	if (strict_config(vmdev))
		generation = vmdev->generation_count;
	else
		generation = 0;

retry:
	transport_msg_prepare(vmdev, VIRTIO_MSG_SET_CONFIG,
			      sizeof(*req_payload) + size);
	req_payload->generation = cpu_to_le32(generation);
	req_payload->offset = cpu_to_le32(offset);
	req_payload->length = cpu_to_le32(size);

	/* Buffer holds the data in little endian */
	memcpy(req_payload->data, buf, size);

	ret = virtio_msg_xfer(vmdev, sizeof(*res_payload));
	if (ret)
		return ret;

	if (res_payload->offset != req_payload->offset) {
		dev_err(&vmdev->vdev.dev, "Invalid config write response\n");
		return -EIO;
	}

	vmdev->generation_count = le32_to_cpu(res_payload->generation);

	/* Response length is either 0 (not applied), or the requested length */
	if (!res_payload->length) {
		/*
		 * In strict profile, the device rejects writes with a stale
		 * generation count, i.e. the configuration changed since the
		 * driver last saw it. Refresh the generation count and retry
		 * once.
		 */
		if (strict_config(vmdev) && !retried) {
			retried = true;
			generation = virtio_msg_generation(&vmdev->vdev);
			goto retry;
		}

		return -EAGAIN;
	}

	if (res_payload->length != req_payload->length) {
		dev_err(&vmdev->vdev.dev, "Invalid config write length\n");
		return -EIO;
	}

	return 0;
}

static void virtio_msg_set(struct virtio_device *vdev, unsigned int offset,
			   const void *buf, unsigned int len)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	u32 i = 0, max;
	int ret;

	if ((u64)offset + len > vmdev->config_size) {
		dev_err(&vmdev->vdev.dev,
			"Invalid config write operation: %u: %u: %u\n", offset,
			len, vmdev->config_size);
		return;
	}

	/* Maximum payload size available in the request message buffer */
	max = vmdev->msg_size - sizeof(*vmdev->request) - sizeof(struct set_config);

	while (i != len) {
		u32 size = min(max, len - i);

		ret = virtio_msg_set_chunk(vmdev, offset + i, buf + i, size);
		if (ret) {
			dev_err(&vdev->dev, "Config write failed: %u: %u (%d)\n",
				offset + i, size, ret);
			return;
		}

		i += size;
	}
}

static int virtio_msg_read_status(struct virtio_msg_device *vmdev, u32 *status)
{
	struct get_device_status_resp *payload = virtio_msg_payload(vmdev->response);
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_DEVICE_STATUS, 0);

	ret = virtio_msg_xfer(vmdev, sizeof(*payload));
	if (ret)
		return ret;

	*status = le32_to_cpu(payload->status);
	return 0;
}

static u8 virtio_msg_get_status(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	u32 status;

	if (virtio_msg_read_status(vmdev, &status))
		return 0;

	return (u8)status;
}

static int virtio_msg_write_status(struct virtio_msg_device *vmdev, u8 status,
				   u32 *result)
{
	struct set_device_status *req_payload = virtio_msg_payload(vmdev->request);
	struct set_device_status_resp *res_payload = virtio_msg_payload(vmdev->response);
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_SET_DEVICE_STATUS,
			      sizeof(*req_payload));
	req_payload->status = cpu_to_le32(status);

	ret = virtio_msg_xfer(vmdev, sizeof(*res_payload));
	if (ret) {
		dev_warn(&vmdev->vdev.dev, "Set status %u failed\n", status);
		return ret;
	}

	if (result)
		*result = le32_to_cpu(res_payload->status);
	return 0;
}

static void virtio_msg_set_status(struct virtio_device *vdev, u8 status)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);

	/* The virtio core reads back the resulting status with get_status() */
	virtio_msg_write_status(vmdev, status, NULL);
}

static void virtio_msg_reset(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	unsigned long timeout;
	u32 status;

	/* Setting status to 0 initiates a device reset */
	if (virtio_msg_write_status(vmdev, 0, &status))
		return;

	/* Synchronous reset completion */
	if (!status)
		return;

	/* Asynchronous reset completion, poll until the status reads 0 */
	timeout = jiffies + VIRTIO_MSG_ASYNC_TIMEOUT;
	do {
		usleep_range(1000, 2000);

		if (virtio_msg_read_status(vmdev, &status))
			return;

		if (!status)
			return;
	} while (time_before(jiffies, timeout));

	dev_err(&vdev->dev, "Timed out waiting for device reset (status %#x)\n",
		status);
}

static int virtio_msg_vq_reset(struct virtqueue *vq)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vq->vdev);
	struct reset_vqueue *payload = virtio_msg_payload(vmdev->request);
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_RESET_VQUEUE, sizeof(*payload));
	payload->index = cpu_to_le32(vq->index);

	ret = virtio_msg_xfer(vmdev, 0);
	if (ret)
		dev_warn(&vmdev->vdev.dev, "Virtqueue reset failed\n");

	return ret;
}

static bool virtio_msg_event_avail(struct virtqueue *vq, u32 index, u32 offset,
				   bool wrap)
{
	/*
	 * Build the event in a local buffer, as the vqs of a device can be
	 * notified in parallel and must not share a buffer.
	 */
	u8 buf[sizeof(struct virtio_msg) + sizeof(struct event_avail)];
	struct virtio_msg *vmsg = (struct virtio_msg *)buf;
	struct event_avail *payload = virtio_msg_payload(vmsg);
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vq->vdev);
	u32 val;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload));

	msg_prepare(vmsg, false, VIRTIO_MSG_EVENT_AVAIL, vmdev->dev_num,
		    TOKEN_EVENT, sizeof(*payload));
	payload->vq_index = cpu_to_le32(index);

	val = offset & GENMASK(VIRTIO_MSG_EVENT_AVAIL_WRAP_SHIFT - 1, 0);
	if (wrap)
		val |= BIT(VIRTIO_MSG_EVENT_AVAIL_WRAP_SHIFT);
	payload->next_offset = cpu_to_le32(val);

	return !vmdev->ops->transfer(vmdev, vmsg, NULL);
}

static bool virtio_msg_notify(struct virtqueue *vq)
{
	return virtio_msg_event_avail(vq, vq->index, 0, 0);
}

static bool virtio_msg_notify_with_data(struct virtqueue *vq)
{
	u32 index, offset, wrap = 0, data = vring_notification_data(vq);

	index = data & GENMASK(15, 0);
	data >>= 16;

	if (virtio_has_feature(vq->vdev, VIRTIO_F_RING_PACKED)) {
		offset = data & GENMASK(VRING_PACKED_EVENT_F_WRAP_CTR - 1, 0);
		wrap = data >> VRING_PACKED_EVENT_F_WRAP_CTR;
	} else {
		offset = data;
	}

	return virtio_msg_event_avail(vq, index, offset, wrap);
}

static int virtio_msg_event_config(struct virtio_msg_device *vmdev,
				   struct virtio_msg *vmsg)
{
	struct event_config *payload = virtio_msg_payload(vmsg);

	if (unlikely(le16_to_cpu(vmsg->msg_size) <
		     sizeof(*vmsg) + sizeof(*payload)))
		return -EINVAL;

	vmdev->generation_count = le32_to_cpu(payload->generation);

	/* The driver re-reads the configuration via GET_CONFIG */
	virtio_config_changed(&vmdev->vdev);
	return 0;
}

static int virtio_msg_event_used(struct virtio_msg_device *vmdev,
				 struct virtio_msg *vmsg)
{
	struct event_used *payload = virtio_msg_payload(vmsg);
	struct virtqueue *vq;
	unsigned int index;

	if (unlikely(le16_to_cpu(vmsg->msg_size) <
		     sizeof(*vmsg) + sizeof(*payload)))
		return -EINVAL;

	index = le32_to_cpu(payload->vq_index);

	virtio_device_for_each_vq(&vmdev->vdev, vq) {
		if (index == vq->index) {
			if (vring_interrupt(0, vq) != IRQ_HANDLED)
				return -EIO;

			return 0;
		}
	}

	dev_err_ratelimited(&vmdev->vdev.dev, "Failed to find virtqueue (%u)\n",
			    index);
	return -EINVAL;
}

/**
 * virtio_msg_event - Handle an incoming event message for a virtio message device.
 * @vmdev: Pointer to the virtio message device.
 * @vmsg: Pointer to the incoming virtio message containing the event.
 *
 * Processes an event message received from the bus layer for the given virtio
 * message device.
 *
 * Return: 0 on success, -EIO if the interrupt handler fails, -ENODEV if the
 * device isn't registered with the virtio core, -EINVAL for malformed or
 * unsupported messages or invalid virtqueue indices.
 */
int virtio_msg_event(struct virtio_msg_device *vmdev, struct virtio_msg *vmsg)
{
	/*
	 * The bus publishes the device before registering it, but its
	 * virtqueues and config lock are only initialized by the registration.
	 */
	if (unlikely(!device_is_registered(&vmdev->vdev.dev)))
		return -ENODEV;

	if (!(vmsg->type & (VIRTIO_MSG_TYPE_RESPONSE | VIRTIO_MSG_TYPE_BUS))) {
		if (vmsg->msg_id == VIRTIO_MSG_EVENT_CONFIG)
			return virtio_msg_event_config(vmdev, vmsg);

		if (vmsg->msg_id == VIRTIO_MSG_EVENT_USED)
			return virtio_msg_event_used(vmdev, vmsg);
	}

	dev_err_ratelimited(&vmdev->vdev.dev,
			    "Discarding unsupported message: type/id=%02x/%02x\n",
			    vmsg->type, vmsg->msg_id);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(virtio_msg_event);

static void virtio_msg_del_vqs(struct virtio_device *vdev)
{
	struct virtqueue *vq, *n;

	list_for_each_entry_safe(vq, n, &vdev->vqs, list) {
		if (virtio_has_feature(vdev, VIRTIO_F_RING_RESET))
			virtio_msg_vq_reset(vq);
		vring_del_virtqueue(vq);
	}
}

static int virtio_msg_vq_get(struct virtio_msg_device *vmdev, unsigned int index,
			     struct get_vqueue_resp *resp)
{
	struct get_vqueue *req_payload = virtio_msg_payload(vmdev->request);
	struct get_vqueue_resp *res_payload = virtio_msg_payload(vmdev->response);
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	if (index >= vmdev->max_virtqueues)
		return -ENOENT;

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_VQUEUE, sizeof(*req_payload));
	req_payload->index = cpu_to_le32(index);

	ret = virtio_msg_xfer(vmdev, sizeof(*res_payload));
	if (ret)
		return ret;

	if (res_payload->index != req_payload->index)
		return -EIO;

	if (!res_payload->max_size)
		return -ENOENT;

	*resp = *res_payload;
	return 0;
}

static int virtio_msg_vq_set(struct virtio_msg_device *vmdev,
			     struct virtqueue *vq)
{
	struct set_vqueue *payload = virtio_msg_payload(vmdev->request);
	struct get_vqueue_resp resp;
	int ret;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_SET_VQUEUE, sizeof(*payload));
	payload->index = cpu_to_le32(vq->index);
	payload->flags = cpu_to_le32(VIRTIO_MSG_SET_VQUEUE_STATE_ENABLE);
	payload->size = cpu_to_le32(virtqueue_get_vring_size(vq));
	payload->desc_addr = cpu_to_le64(virtqueue_get_desc_addr(vq));
	payload->driver_addr = cpu_to_le64(virtqueue_get_avail_addr(vq));
	payload->device_addr = cpu_to_le64(virtqueue_get_used_addr(vq));

	ret = virtio_msg_xfer(vmdev, 0);
	if (ret)
		return ret;

	/*
	 * SET_VQUEUE has no response payload and the device silently ignores
	 * requests it can't apply, verify the queue state with GET_VQUEUE.
	 */
	ret = virtio_msg_vq_get(vmdev, vq->index, &resp);
	if (ret)
		return ret;

	if (le32_to_cpu(resp.cur_size) != virtqueue_get_vring_size(vq) ||
	    le64_to_cpu(resp.desc_addr) != virtqueue_get_desc_addr(vq) ||
	    le64_to_cpu(resp.driver_addr) != virtqueue_get_avail_addr(vq) ||
	    le64_to_cpu(resp.device_addr) != virtqueue_get_used_addr(vq) ||
	    !(le32_to_cpu(resp.flags) & VIRTIO_MSG_VQUEUE_ENABLED)) {
		dev_err(&vmdev->vdev.dev, "Virtqueue %u setup rejected by device\n",
			vq->index);
		return -EIO;
	}

	return 0;
}

static struct virtqueue *
virtio_msg_setup_vq(struct virtio_msg_device *vmdev, unsigned int index,
		    void (*callback)(struct virtqueue *vq), const char *name,
		    bool ctx)
{
	bool (*notify)(struct virtqueue *vq);
	struct get_vqueue_resp resp;
	struct virtqueue *vq;
	unsigned int num;
	int ret;

	ret = virtio_msg_vq_get(vmdev, index, &resp);
	if (ret)
		return ERR_PTR(ret);

	if (le32_to_cpu(resp.flags) & VIRTIO_MSG_VQUEUE_ENABLED) {
		dev_err(&vmdev->vdev.dev, "Virtqueue %u already enabled\n", index);
		return ERR_PTR(-EBUSY);
	}

	num = le32_to_cpu(resp.max_size);

	if (__virtio_test_bit(&vmdev->vdev, VIRTIO_F_NOTIFICATION_DATA))
		notify = virtio_msg_notify_with_data;
	else
		notify = virtio_msg_notify;

	vq = vring_create_virtqueue(index, num, PAGE_SIZE, &vmdev->vdev, true,
				    true, ctx, notify, callback, name);
	if (!vq)
		return ERR_PTR(-ENOMEM);

	vq->num_max = num;

	ret = virtio_msg_vq_set(vmdev, vq);
	if (ret)
		return ERR_PTR(ret);

	return vq;
}

static int virtio_msg_find_vqs(struct virtio_device *vdev, unsigned int nvqs,
			       struct virtqueue *vqs[],
			       struct virtqueue_info vqs_info[],
			       struct irq_affinity *desc)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	int i, queue_idx = 0;

	for (i = 0; i < nvqs; ++i) {
		struct virtqueue_info *vqi = &vqs_info[i];

		if (!vqi->name) {
			vqs[i] = NULL;
			continue;
		}

		vqs[i] = virtio_msg_setup_vq(vmdev, queue_idx++, vqi->callback,
					     vqi->name, vqi->ctx);
		if (IS_ERR(vqs[i])) {
			virtio_msg_del_vqs(vdev);
			return PTR_ERR(vqs[i]);
		}
	}

	return 0;
}

static bool virtio_msg_get_shm_region(struct virtio_device *vdev,
				      struct virtio_shm_region *region, u8 id)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);
	struct get_shm *req_payload = virtio_msg_payload(vmdev->request);
	struct get_shm_resp *res_payload = virtio_msg_payload(vmdev->response);
	u64 len;

	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VIRTIO_MSG_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	transport_msg_prepare(vmdev, VIRTIO_MSG_GET_SHM, sizeof(*req_payload));
	req_payload->shmid = cpu_to_le32(id);

	if (virtio_msg_xfer(vmdev, sizeof(*res_payload)))
		return false;

	if (res_payload->shmid != req_payload->shmid)
		return false;

	len = le64_to_cpu(res_payload->length);
	if (!len)
		return false;

	region->len = len;
	region->addr = le64_to_cpu(res_payload->address);

	return true;
}

static int virtio_msg_disable_vq_and_reset(struct virtqueue *vq)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vq->vdev);
	int ret;

	if (!virtio_has_feature(vq->vdev, VIRTIO_F_RING_RESET))
		return -ENOENT;

	ret = virtio_msg_vq_reset(vq);
	if (ret)
		return ret;

	__virtqueue_break(vq);

	if (vmdev->ops->synchronize_cbs)
		vmdev->ops->synchronize_cbs(vmdev);

	return 0;
}

static int virtio_msg_enable_vq_after_reset(struct virtqueue *vq)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vq->vdev);
	int ret;

	if (!virtio_has_feature(vq->vdev, VIRTIO_F_RING_RESET))
		return -ENOENT;

	ret = virtio_msg_vq_set(vmdev, vq);
	if (ret)
		return ret;

	__virtqueue_unbreak(vq);
	return 0;
}

static const char *virtio_msg_bus_name(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);

	return vmdev->bus_name;
}

static void virtio_msg_synchronize_cbs(struct virtio_device *vdev)
{
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);

	/* The config ops are shared by all buses, the bus op is optional */
	if (vmdev->ops->synchronize_cbs)
		vmdev->ops->synchronize_cbs(vmdev);
	else
		synchronize_rcu();
}

static void virtio_msg_release_dev(struct device *_d)
{
	struct virtio_device *vdev = container_of(_d, struct virtio_device, dev);
	struct virtio_msg_device *vmdev = to_virtio_msg_device(vdev);

	kfree(vmdev->request);

	if (vmdev->ops->release)
		vmdev->ops->release(vmdev);
}

static const struct virtio_config_ops virtio_msg_config_ops = {
	.get			= virtio_msg_get,
	.set			= virtio_msg_set,
	.generation		= virtio_msg_generation,
	.get_status		= virtio_msg_get_status,
	.set_status		= virtio_msg_set_status,
	.reset			= virtio_msg_reset,
	.find_vqs		= virtio_msg_find_vqs,
	.del_vqs		= virtio_msg_del_vqs,
	.get_extended_features	= virtio_msg_get_features,
	.finalize_features	= virtio_msg_finalize_features,
	.bus_name		= virtio_msg_bus_name,
	.get_shm_region		= virtio_msg_get_shm_region,
	.disable_vq_and_reset	= virtio_msg_disable_vq_and_reset,
	.enable_vq_after_reset	= virtio_msg_enable_vq_after_reset,
	.synchronize_cbs	= virtio_msg_synchronize_cbs,
};

/**
 * virtio_msg_register - Register a virtio message device with the virtio core
 * @vmdev: Pointer to the virtio message device to register
 *
 * Initializes and registers a virtio message device.
 *
 * On failure, the device is released with @vmdev->ops->release, directly or
 * with its last reference, and must not be freed by the caller.
 *
 * Return: 0 on success, or a negative error code on failure.
 */
int virtio_msg_register(struct virtio_msg_device *vmdev)
{
	int ret = -EINVAL;
	u32 version;

	if (!vmdev->ops->bus_info || !vmdev->ops->transfer)
		goto release;

	vmdev->bus_name = vmdev->ops->bus_info(vmdev, &vmdev->msg_size,
					       &version,
					       &vmdev->transport_features);
	if (version != VIRTIO_MSG_REVISION_1 ||
	    vmdev->msg_size < VIRTIO_MSG_MIN_MAX_SIZE)
		goto release;

	/* Larger sizes are allowed, but discouraged for interoperability */
	if (vmdev->msg_size > VIRTIO_MSG_REC_MAX_SIZE)
		dev_warn(vmdev->vdev.dev.parent,
			 "%s: message size %u exceeds recommended maximum %u\n",
			 vmdev->bus_name, vmdev->msg_size,
			 VIRTIO_MSG_REC_MAX_SIZE);

	/*
	 * Allocate per-device request and response buffers, each of size
	 * `msg_size`.
	 *
	 * Since requests are serialized per device, one pair of buffers
	 * suffices.
	 */
	vmdev->request = kzalloc(2 * vmdev->msg_size, GFP_KERNEL);
	if (!vmdev->request) {
		ret = -ENOMEM;
		goto release;
	}
	vmdev->response = (void *)vmdev->request + vmdev->msg_size;

	vmdev->vdev.config = &virtio_msg_config_ops;
	vmdev->vdev.dev.release = virtio_msg_release_dev;

	ret = virtio_msg_get_device_info(vmdev);
	if (ret)
		goto free;

	ret = register_virtio_device(&vmdev->vdev);
	if (ret)
		put_device(&vmdev->vdev.dev);

	return ret;

free:
	kfree(vmdev->request);
release:
	if (vmdev->ops->release)
		vmdev->ops->release(vmdev);
	return ret;
}
EXPORT_SYMBOL_GPL(virtio_msg_register);

/**
 * virtio_msg_unregister - Unregister a virtio message device
 * @vmdev: Pointer to the virtio message device to unregister
 *
 * Unregisters a previously registered virtio message device from the virtio
 * core.
 */
void virtio_msg_unregister(struct virtio_msg_device *vmdev)
{
	unregister_virtio_device(&vmdev->vdev);
}
EXPORT_SYMBOL_GPL(virtio_msg_unregister);

/**
 * virtio_msg_mark_removed - Mark a device removed by the device side
 * @vmdev: Pointer to the registered virtio message device
 *
 * Called by the bus before virtio_msg_unregister(), when the device side has
 * removed the device and no longer responds to it. The requests sent while the
 * driver is removed then fail immediately instead of timing out, and the
 * virtqueues are broken.
 */
void virtio_msg_mark_removed(struct virtio_msg_device *vmdev)
{
	WRITE_ONCE(vmdev->removed, true);
	virtio_break_device(&vmdev->vdev);
}
EXPORT_SYMBOL_GPL(virtio_msg_mark_removed);

MODULE_AUTHOR("Viresh Kumar <viresh.kumar@linaro.org>");
MODULE_DESCRIPTION("Virtio message transport");
MODULE_LICENSE("GPL");
