// SPDX-License-Identifier: GPL-2.0+
/*
 * FF-A bus implementation for Virtio message transport.
 *
 * Copyright (C) 2027 Linaro.
 * Viresh Kumar <viresh.kumar@linaro.org>
 *
 * This implements the driver side of the Virtio Message Bus over FF-A (Arm
 * Firmware Framework).
 */

#define pr_fmt(fmt) "virtio-msg-ffa: " fmt

#include <linux/arm_ffa.h>
#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/idr.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm.h>
#include <linux/poll.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/virtio.h>
#include <linux/virtio_ring.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>
#include <uapi/linux/virtio_msg_ffa.h>

#include "virtio_msg_internal.h"

/* Minimum FF-A version required from both endpoints */
#define VMSG_FFA_MIN_FFA_VERSION	FFA_VERSION_1_2

/* Device numbers are 16-bit */
#define VMSG_FFA_DEV_NUMS		(U16_MAX + 1)

/* Device numbers covered by one GET_DEVICES response, limited by its size */
#define VMSG_FFA_GET_DEVICES_WINDOW					\
	((VIRTIO_MSG_FFA_BUS_MSG_SIZE - sizeof(struct virtio_msg) -	\
	  sizeof(struct bus_get_devices_resp)) * BITS_PER_BYTE)

/* Queue depth of the received bus events */
#define VMSG_FFA_BUS_EVENTS		16

/* Retries for a busy peer and the delay between them */
#define VMSG_FFA_RETRIES		100
#define VMSG_FFA_BUSY_DELAY_US		10

/* Area sizes are in 4K pages, whatever the kernel page size */
#define VMSG_FFA_PAGES_PER_PAGE		(PAGE_SIZE / SZ_4K)

/* Bounded wait for FFA_BUS_EVENT_AREA_RELEASE after a Busy unshare */
#define VMSG_FFA_RELEASE_TIMEOUT	msecs_to_jiffies(5000)

/* Events retrieved with EVENT_POLL in one go, the rest are retrieved later */
#define VMSG_FFA_POLL_DRAIN_BATCH	256

/* Interval between EVENT_POLL drains in polling mode */
#define VMSG_FFA_EVENT_POLL_INTERVAL	msecs_to_jiffies(100)

#define VMSG_FFA_AREA_ATTRS				\
	(VIRTIO_MSG_FFA_AREA_ATTR_SHARE |		\
	 VIRTIO_MSG_FFA_AREA_ATTR_WRITEABLE |		\
	 VIRTIO_MSG_FFA_AREA_ATTR_INNER_SHAREABLE |	\
	 VIRTIO_MSG_FFA_AREA_ATTR_WRITE_BACK |		\
	 VIRTIO_MSG_FFA_AREA_ATTR_NORMAL_MEM |		\
	 VIRTIO_MSG_FFA_AREA_ATTR_NON_SECURE)

/* Interval for polling virtqueues in polling mode */
static unsigned int poll_us = 1000;
module_param(poll_us, uint, 0444);
MODULE_PARM_DESC(poll_us, "Virtqueue polling interval in microseconds");

/* Notification ID bound for notification-assisted event polling */
static unsigned int event_notify_id;
module_param(event_notify_id, uint, 0444);
MODULE_PARM_DESC(event_notify_id, "FF-A notification ID for event signaling");

/* Correlation state for a request expecting a response */
struct virtio_msg_indirect_data {
	struct completion completion;
	struct virtio_msg *response;
	u16 token;
	int status;
};

struct virtio_msg_device_data {
	struct virtio_msg_device vmdev;
	struct virtio_msg_indirect_data idata;
	bool published;
};

/* Represents area shared with a partition */
struct shared_area {
	u64 handle;
	u32 id;
	dma_addr_t dma_handle;
	size_t n_pages;
	u32 count;
	bool released;	/* Released by the device with AREA_RELEASE */
	bool reclaimed;	/* Reclaimed after a device-initiated release */
	bool orphan;	/* Unused by the driver, free once reclaimed */
	bool waiting;	/* Waiting for AREA_RELEASE after a Busy unshare */
	struct completion release;
	struct list_head list;
};

struct vmsg_ffa_msg_buf {
	u8 data[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
};

struct virtio_msg_ffa_device;

typedef int (*vmsg_ffa_send_t)(struct virtio_msg_ffa_device *vmfdev,
			       struct virtio_msg *request,
			       struct virtio_msg *response,
			       struct virtio_msg_indirect_data *idata);

/* Virtio-msg FF-A bus instance, for one partition */
struct virtio_msg_ffa_device {
	struct ffa_device *ffa_dev;
	struct reserved_mem *rmem;

	/* Transfer method for requests and for driver-originated events */
	vmsg_ffa_send_t send;
	vmsg_ffa_send_t send_event;

	/* Bus requests, serialized by bus_lock */
	struct mutex bus_lock;
	struct virtio_msg_indirect_data idata;

	/*
	 * Devices, indexed by device number. Lookups are done under xfer_lock,
	 * which also protects the correlation state.
	 */
	spinlock_t xfer_lock;
	struct xarray vmdevs;
	atomic_t token;

	/* Serializes device addition and removal */
	struct mutex devs_lock;

	u32 features;
	u32 transport_features;
	u16 max_areas;
	u16 msg_size;

	u8 event_method;
	bool fwk_notif;
	bool event_notif;
	bool event_poll;
	bool events_enabled;
	struct task_struct *poll_task;
	struct work_struct event_work;

	/* Bus events and requests received from the device */
	spinlock_t bus_events_lock;
	DECLARE_KFIFO(bus_events, struct vmsg_ffa_msg_buf, VMSG_FFA_BUS_EVENTS);
	struct work_struct bus_work;
	bool removing;

	/* Passive (device side) mode */
	struct virtio_msg_io vmio;
	struct completion completion;
	bool passive;

	/* Shared memory areas */
	dma_addr_t rmem_dma_handle;
	struct ida area_id_map;
	struct list_head area_list;
	struct list_head pending_list;
	spinlock_t area_lock; /* protects area_list and pending_list */
	struct mutex lock; /* serializes area share and unshare */
};

#define to_vmdevdata(_vmdev) \
	container_of(_vmdev, struct virtio_msg_device_data, vmdev)
#define to_vmfdev(_vmdev) ((struct virtio_msg_ffa_device *)(_vmdev)->bus_data)
#define vmio_to_vmfdev(_vmio) \
	container_of(_vmio, struct virtio_msg_ffa_device, vmio)

static_assert(sizeof(struct ffa_send_direct_data2) >= VIRTIO_MSG_FFA_BUS_MSG_SIZE);
static_assert(VIRTIO_MSG_FFA_BUS_MSG_SIZE >= VIRTIO_MSG_MIN_MAX_SIZE);

/* Every bus message must fit in the fixed FF-A bus message size */
#define VMSG_FFA_ASSERT_PAYLOAD_SIZE(size)				\
	static_assert(sizeof(struct virtio_msg) + (size) <=		\
		      VIRTIO_MSG_FFA_BUS_MSG_SIZE)

static inline dma_addr_t ffa_to_dma(u32 area_id, dma_addr_t offset)
{
	return ((u64)area_id << VIRTIO_MSG_FFA_AREA_ID_OFFSET) |
		(offset & VIRTIO_MSG_FFA_OFFSET_MASK);
}

static inline u32 dma_to_ffa(dma_addr_t dma_handle, dma_addr_t *offset)
{
	*offset = dma_handle & VIRTIO_MSG_FFA_OFFSET_MASK;

	return dma_handle >> VIRTIO_MSG_FFA_AREA_ID_OFFSET;
}

static bool vmsg_ffa_valid_size(struct virtio_msg *vmsg)
{
	u16 size = le16_to_cpu(vmsg->msg_size);

	return size >= sizeof(*vmsg) && size <= VIRTIO_MSG_FFA_BUS_MSG_SIZE;
}

/* Tokens are unique per partition and never 0, which is used for events */
static u16 vmsg_ffa_next_token(struct virtio_msg_ffa_device *vmfdev)
{
	u16 token;

	do {
		token = (u16)atomic_inc_return(&vmfdev->token);
	} while (unlikely(!token));

	return token;
}

/* Direct messaging is synchronous, the call boundary provides correlation */
static int vmsg_ffa_send_direct(struct virtio_msg_ffa_device *vmfdev,
				struct virtio_msg *request,
				struct virtio_msg *response,
				struct virtio_msg_indirect_data *idata_unused)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	struct ffa_send_direct_data2 data;
	struct virtio_msg *vmsg = (struct virtio_msg *)&data;
	u16 size = le16_to_cpu(request->msg_size);
	int ret, retries = VMSG_FFA_RETRIES;

	if (unlikely(!vmsg_ffa_valid_size(request)))
		return -EINVAL;

	while (true) {
		memset(&data, 0, sizeof(data));
		memcpy(&data, request, size);

		ret = ffa_dev->ops->msg_ops->sync_send_receive2(ffa_dev, &data);

		/*
		 * An all-zero direct response indicates that the receiver is
		 * temporarily busy, it is retried like FFA_BUSY.
		 */
		if (!ret && memchr_inv(&data, 0, sizeof(data)))
			break;

		if (ret && ret != -EBUSY) {
			dev_dbg(&ffa_dev->dev,
				"Unable to send direct FF-A message: %d\n", ret);
			return ret;
		}

		if (!--retries) {
			dev_err(&ffa_dev->dev, "Direct FF-A message: peer busy\n");
			return -EBUSY;
		}

		udelay(VMSG_FFA_BUSY_DELAY_US);
	}

	if (unlikely(!vmsg_ffa_valid_size(vmsg)))
		return -EIO;

	if (unlikely((vmsg->type & VIRTIO_MSG_TYPE_BUS) &&
		     vmsg->msg_id == VIRTIO_MSG_FFA_BUS_ERROR))
		return -EIO;

	if (response)
		memcpy(response, &data, le16_to_cpu(vmsg->msg_size));

	return 0;
}

/*
 * Indirect messages are asynchronous, the response is correlated with the
 * request using (dev_num, token).
 */
static int vmsg_ffa_send_indirect(struct virtio_msg_ffa_device *vmfdev,
				  struct virtio_msg *request,
				  struct virtio_msg *response,
				  struct virtio_msg_indirect_data *idata)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	struct device *dev = &ffa_dev->dev;
	int ret, retries = VMSG_FFA_RETRIES;
	bool wait = response && idata;
	unsigned long flags;
	u16 token;

	if (unlikely(!vmsg_ffa_valid_size(request)))
		return -EINVAL;

	if (wait) {
		token = vmsg_ffa_next_token(vmfdev);

		spin_lock_irqsave(&vmfdev->xfer_lock, flags);
		reinit_completion(&idata->completion);
		idata->response = response;
		idata->token = token;
		idata->status = 0;
		spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);

		/* The token is owned by the bus */
		request->token = cpu_to_le16(token);
	}

	while (true) {
		ret = ffa_dev->ops->msg_ops->indirect_send(ffa_dev, request,
							   le16_to_cpu(request->msg_size));
		if (ret != -EBUSY || !--retries)
			break;

		udelay(VMSG_FFA_BUSY_DELAY_US);
	}

	if (unlikely(ret))
		dev_err(dev, "Failed sending indirect FF-A message: %d\n", ret);

	if (!wait)
		return ret;

	/*
	 * Always wait for the operation to finish, otherwise we may start
	 * another operation while the previous one is still ongoing.
	 */
	if (!ret && !wait_for_completion_timeout(&idata->completion,
						 VIRTIO_MSG_ASYNC_TIMEOUT))
		ret = -ETIMEDOUT;

	/* vmsg_ffa_complete() clears the token after handling the response */
	spin_lock_irqsave(&vmfdev->xfer_lock, flags);
	if (idata->token != token) {
		ret = idata->status;
	} else {
		idata->response = NULL;
		idata->token = 0;
	}
	spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);

	if (ret == -ETIMEDOUT)
		dev_err(dev, "Timed out waiting for a response\n");

	return ret;
}

/* The device stays valid until xfer_lock is released */
static struct virtio_msg_device_data *
find_vmdevdata(struct virtio_msg_ffa_device *vmfdev, u16 dev_num)
{
	lockdep_assert_held(&vmfdev->xfer_lock);
	return xa_load(&vmfdev->vmdevs, dev_num);
}

/* Complete the in-flight request matching a received response */
static void vmsg_ffa_complete(struct virtio_msg_ffa_device *vmfdev,
			      struct virtio_msg *vmsg)
{
	struct virtio_msg_indirect_data *idata = NULL;
	struct virtio_msg_device_data *data;
	u16 token = le16_to_cpu(vmsg->token);
	u16 dev_num = le16_to_cpu(vmsg->dev_num);
	bool bus = vmsg->type & VIRTIO_MSG_TYPE_BUS;
	bool error = bus && vmsg->msg_id == VIRTIO_MSG_FFA_BUS_ERROR;
	unsigned long flags;
	bool done = false;

	/*
	 * An FFA_BUS_MSG_ERROR can fail either a bus or a transport request, it
	 * is correlated with the header of the failed request it carries.
	 */
	if (error) {
		struct bus_error *payload = virtio_msg_payload(vmsg);

		if (unlikely(le16_to_cpu(vmsg->msg_size) <
			     sizeof(*vmsg) + sizeof(*payload)))
			goto drop;

		bus = payload->failed_type & VIRTIO_MSG_TYPE_BUS;
		token = le16_to_cpu(payload->failed_token);
		dev_num = le16_to_cpu(payload->failed_dev_num);

		dev_dbg(&vmfdev->ffa_dev->dev,
			"Request failed: type/id=%02x/%02x token=%u error=%u\n",
			payload->failed_type, payload->failed_msg_id, token,
			le16_to_cpu(payload->error_code));
	}

	if (unlikely(!token))
		goto drop;

	spin_lock_irqsave(&vmfdev->xfer_lock, flags);

	if (bus) {
		if (vmfdev->idata.token == token)
			idata = &vmfdev->idata;
	} else {
		data = find_vmdevdata(vmfdev, dev_num);
		if (data && data->idata.token == token)
			idata = &data->idata;
	}

	if (idata && idata->response) {
		if (error)
			idata->status = -EIO;
		else
			memcpy(idata->response, vmsg, le16_to_cpu(vmsg->msg_size));

		idata->response = NULL;
		idata->token = 0;
		complete(&idata->completion);
		done = true;
	}

	spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);

	if (done)
		return;

drop:
	dev_dbg(&vmfdev->ffa_dev->dev,
		"Dropping uncorrelated response: type/id=%02x/%02x token=%u\n",
		vmsg->type, vmsg->msg_id, token);
}

static void handle_event_passive(struct virtio_msg_ffa_device *vmfdev,
				 struct virtio_msg *vmsg)
{
	struct virtio_msg_io *vmio = &vmfdev->vmio;

	/*
	 * Set `vmio.vmsg` to `vmsg` and wake up the `read()` thread, the
	 * `write()` thread finishes the completion.
	 */
	WRITE_ONCE(vmio->vmsg, vmsg);
	wake_up_poll(&vmio->wait, EPOLLIN);

	/*
	 * Wait here for the `write()` thread to finish and not return
	 * before the operation is finished to avoid any potential
	 * races.
	 *
	 * Can't make a sleep-able call here.
	 */
	while (!try_wait_for_completion(&vmfdev->completion))
		cpu_relax();
}

/*
 * Handle a message received from the device: responses, events and bus
 * requests. Called for indirect messages and for events retrieved with
 * EVENT_POLL. This can be called from atomic context.
 */
static void vmsg_ffa_notifier_cb(int notify_id, void *cb_data, void *msg)
{
	struct virtio_msg_ffa_device *vmfdev = cb_data;
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	struct virtio_msg_device_data *data;
	struct vmsg_ffa_msg_buf buf = {};
	struct virtio_msg *vmsg = msg;
	unsigned long flags;
	bool event;

	if (vmfdev->passive) {
		handle_event_passive(vmfdev, vmsg);
		return;
	}

	if (unlikely(!vmsg_ffa_valid_size(vmsg))) {
		dev_dbg(&ffa_dev->dev, "Dropping message with invalid size\n");
		return;
	}

	if (vmsg->type & VIRTIO_MSG_TYPE_RESPONSE) {
		vmsg_ffa_complete(vmfdev, vmsg);
		return;
	}

	event = vmsg->msg_id & VIRTIO_MSG_ID_EVENT;
	if (event && !READ_ONCE(vmfdev->events_enabled)) {
		dev_dbg(&ffa_dev->dev, "Dropping event before configuration: type/id=%02x/%02x\n",
			vmsg->type, vmsg->msg_id);
		return;
	}

	/* Bus events and PING requests are handled from a work */
	if (vmsg->type & VIRTIO_MSG_TYPE_BUS) {
		if (!event && vmsg->msg_id != VIRTIO_MSG_BUS_PING)
			goto unsupported;

		memcpy(buf.data, vmsg, le16_to_cpu(vmsg->msg_size));
		if (unlikely(!kfifo_in_spinlocked(&vmfdev->bus_events, &buf, 1,
						  &vmfdev->bus_events_lock))) {
			dev_warn_ratelimited(&ffa_dev->dev, "Bus event queue full\n");
			return;
		}

		schedule_work(&vmfdev->bus_work);
		return;
	}

	/* The device only originates transport events */
	if (!event)
		goto unsupported;

	spin_lock_irqsave(&vmfdev->xfer_lock, flags);
	data = find_vmdevdata(vmfdev, le16_to_cpu(vmsg->dev_num));
	if (data)
		virtio_msg_event(&data->vmdev, vmsg);
	spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);
	return;

unsupported:
	dev_dbg(&ffa_dev->dev, "Unsupported message received: type/id=%02x/%02x\n",
		vmsg->type, vmsg->msg_id);
}

static int vmsg_ffa_notify_setup(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	int ret;

	ret = ffa_dev->ops->notifier_ops->fwk_notify_request(ffa_dev,
			&vmsg_ffa_notifier_cb, vmfdev, 0);
	if (ret)
		dev_err(&ffa_dev->dev, "Unable to request notifier: %d\n", ret);
	else
		vmfdev->fwk_notif = true;

	return ret;
}

static void vmsg_ffa_notify_cleanup(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	int ret;

	if (!vmfdev->fwk_notif)
		return;

	ret = ffa_dev->ops->notifier_ops->fwk_notify_relinquish(ffa_dev, 0);
	if (ret)
		dev_err(&ffa_dev->dev, "Unable to relinquish notifier: %d\n", ret);

	vmfdev->fwk_notif = false;
}

/* Send a bus request and validate the response */
static int vmsg_ffa_bus_xfer(struct virtio_msg_ffa_device *vmfdev,
			     struct virtio_msg *request,
			     struct virtio_msg *response, size_t payload_size)
{
	int ret;

	scoped_guard(mutex, &vmfdev->bus_lock)
		ret = vmfdev->send(vmfdev, request, response, &vmfdev->idata);

	if (ret)
		return ret;

	if ((response->type & (VIRTIO_MSG_TYPE_RESPONSE | VIRTIO_MSG_TYPE_BUS)) !=
	    (VIRTIO_MSG_TYPE_RESPONSE | VIRTIO_MSG_TYPE_BUS) ||
	    response->msg_id != request->msg_id ||
	    le16_to_cpu(response->msg_size) < sizeof(*response) + payload_size) {
		dev_err(&vmfdev->ffa_dev->dev,
			"Malformed bus response: type/id=%02x/%02x\n",
			response->type, response->msg_id);
		return -EIO;
	}

	return 0;
}

/*
 * Negotiate the FF-A Bus Version and Transport Revision. We only support
 * (1.0, 1), which completes the negotiation when echoed by the device.
 *
 * Returns -EAGAIN if the device answered (0, 0), i.e. it has negotiated a
 * different pair already or a reset is in progress.
 */
static int vmsg_ffa_bus_version(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_ffa_version *req_payload = virtio_msg_payload(request);
	struct bus_ffa_version_resp *res_payload = virtio_msg_payload(response);
	u32 bus_version, revision, peer;
	int ret;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_VERSION,
			   TOKEN_FIXED, sizeof(*req_payload));
	req_payload->bus_version = cpu_to_le32(VIRTIO_MSG_FFA_BUS_VERSION_1_0);
	req_payload->transport_revision = cpu_to_le32(VIRTIO_MSG_REVISION_1);
	req_payload->ffa_version =
		cpu_to_le32(ffa_dev->ops->info_ops->api_version_get());

	ret = vmsg_ffa_bus_xfer(vmfdev, request, response, sizeof(*res_payload));
	if (ret)
		return ret;

	bus_version = le32_to_cpu(res_payload->bus_version);
	revision = le32_to_cpu(res_payload->transport_revision);

	if (!bus_version && !revision)
		return -EAGAIN;

	if (bus_version != VIRTIO_MSG_FFA_BUS_VERSION_1_0 ||
	    revision != VIRTIO_MSG_REVISION_1) {
		dev_err(&ffa_dev->dev, "Unsupported bus version %#x, revision %u\n",
			bus_version, revision);
		return -EOPNOTSUPP;
	}

	peer = le32_to_cpu(res_payload->ffa_version);
	/* Bit 31 is reserved and must be zero */
	if (peer & ~(FFA_MAJOR_VERSION_MASK | FFA_MINOR_VERSION_MASK) ||
	    peer < VMSG_FFA_MIN_FFA_VERSION) {
		dev_err(&ffa_dev->dev, "Unsupported peer FF-A version %#x\n", peer);
		return -EOPNOTSUPP;
	}

	vmfdev->transport_features = le32_to_cpu(res_payload->transport_features);
	vmfdev->features = le32_to_cpu(res_payload->bus_features);
	vmfdev->max_areas = le16_to_cpu(res_payload->max_areas);

	return 0;
}

/* Reset the bus, polling until the device reports completion */
static int vmsg_ffa_bus_reset(struct virtio_msg_ffa_device *vmfdev)
{
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_reset_resp *res_payload = virtio_msg_payload(response);
	int ret, i;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	/* A reset disables events, until they are configured again */
	WRITE_ONCE(vmfdev->events_enabled, false);

	for (i = 0; i < VMSG_FFA_RETRIES; i++) {
		virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_RESET,
				   TOKEN_FIXED, 0);

		ret = vmsg_ffa_bus_xfer(vmfdev, request, response,
					sizeof(*res_payload));
		if (ret)
			return ret;

		switch (le16_to_cpu(res_payload->result)) {
		case VIRTIO_MSG_FFA_RESULT_OK:
			return 0;
		case VIRTIO_MSG_FFA_RESULT_BUSY:
			fsleep(VMSG_FFA_BUSY_DELAY_US);
			break;
		default:
			return -EIO;
		}
	}

	dev_err(&vmfdev->ffa_dev->dev, "Timed out waiting for bus reset\n");
	return -ETIMEDOUT;
}

static int vmsg_ffa_negotiate(struct virtio_msg_ffa_device *vmfdev)
{
	int ret;

	ret = vmsg_ffa_bus_version(vmfdev);
	if (ret != -EAGAIN)
		return ret;

	/* Get back to a clean baseline and retry */
	ret = vmsg_ffa_bus_reset(vmfdev);
	if (ret)
		return ret;

	ret = vmsg_ffa_bus_version(vmfdev);
	if (ret == -EAGAIN) {
		dev_err(&vmfdev->ffa_dev->dev, "No compatible bus version\n");
		ret = -EOPNOTSUPP;
	}

	return ret;
}

/*
 * Enumerate the device numbers with BUS_MSG_GET_DEVICES, returns a bitmap of
 * VMSG_FFA_DEV_NUMS bits to be freed with bitmap_free().
 */
static unsigned long *vmsg_ffa_bus_get_devices(struct virtio_msg_ffa_device *vmfdev)
{
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_get_devices *req_payload = virtio_msg_payload(request);
	struct bus_get_devices_resp *res_payload = virtio_msg_payload(response);
	u32 offset = 0, next, num, i;
	unsigned long *map;
	int ret;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload) +
				     VMSG_FFA_GET_DEVICES_WINDOW / BITS_PER_BYTE);

	map = bitmap_zalloc(VMSG_FFA_DEV_NUMS, GFP_KERNEL);
	if (!map)
		return ERR_PTR(-ENOMEM);

	/* Walk the windows of device numbers until next_offset is 0 */
	while (true) {
		virtio_msg_prepare(request, VIRTIO_MSG_BUS_GET_DEVICES,
				   TOKEN_FIXED, sizeof(*req_payload));
		req_payload->offset = cpu_to_le16(offset);
		req_payload->count = cpu_to_le16(min_t(u32, VMSG_FFA_GET_DEVICES_WINDOW,
						       VMSG_FFA_DEV_NUMS - offset));

		ret = vmsg_ffa_bus_xfer(vmfdev, request, response,
					sizeof(*res_payload));
		if (ret)
			goto err;

		ret = -EINVAL;
		if (res_payload->offset != req_payload->offset)
			goto err;

		/* The responder may return a smaller window than requested */
		num = le16_to_cpu(res_payload->count);
		if (num > le16_to_cpu(req_payload->count) ||
		    le16_to_cpu(response->msg_size) <
		    sizeof(*response) + sizeof(*res_payload) + DIV_ROUND_UP(num, 8))
			goto err;

		for (i = 0; i < num; i++) {
			if (res_payload->bitmap[i / 8] & BIT(i % 8))
				__set_bit(offset + i, map);
		}

		/* next_offset of 0 is terminal, it can only move forward */
		next = le16_to_cpu(res_payload->next_offset);
		if (!next)
			break;

		if (next <= offset)
			goto err;

		offset = next;
	}

	return map;

err:
	bitmap_free(map);
	return ERR_PTR(ret);
}

/* The device can send us indirect messages, received with the notifier */
static bool vmsg_ffa_indirect_tx(struct virtio_msg_ffa_device *vmfdev)
{
	return (vmfdev->features & VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_TX_SUPP) &&
	       vmfdev->fwk_notif &&
	       ffa_partition_supports_indirect_msg(vmfdev->ffa_dev);
}

/* The device can receive indirect messages from us */
static bool vmsg_ffa_indirect_rx(struct virtio_msg_ffa_device *vmfdev)
{
	return (vmfdev->features & VIRTIO_MSG_FFA_FEATURE_INDIRECT_MSG_RX_SUPP) &&
	       ffa_partition_supports_indirect_msg(vmfdev->ffa_dev);
}

/*
 * Select the transfer methods based on the FF-A Bus Features advertised by the
 * device.
 *
 * Requests prefer indirect messaging over direct messaging. Driver-originated
 * events (EVENT_AVAIL) can be sent from atomic context, where the FF-A
 * indirect messaging path (which takes a mutex) can't be used, those prefer
 * direct messaging (with a synthetic response) instead.
 */
static int vmsg_ffa_select_methods(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	bool direct, indirect_rx, indirect;
	u32 f = vmfdev->features;

	direct = (f & VIRTIO_MSG_FFA_FEATURE_DIRECT_MSG_RX_SUPP) &&
		 ffa_partition_supports_direct_recv(ffa_dev);
	indirect_rx = vmsg_ffa_indirect_rx(vmfdev);
	indirect = indirect_rx && vmsg_ffa_indirect_tx(vmfdev);

	if (indirect)
		vmfdev->send = vmsg_ffa_send_indirect;
	else if (direct)
		vmfdev->send = vmsg_ffa_send_direct;
	else
		goto unsupported;

	if (direct)
		vmfdev->send_event = vmsg_ffa_send_direct;
	else if (indirect_rx)
		vmfdev->send_event = vmsg_ffa_send_indirect;
	else
		goto unsupported;

	return 0;

unsupported:
	dev_err(&ffa_dev->dev, "No supported transfer method (features %#x)\n", f);
	return -EOPNOTSUPP;
}

/* Configure the device-to-driver event delivery with EVENT_CONFIGURE */
static int vmsg_ffa_bus_event_configure(struct virtio_msg_ffa_device *vmfdev,
					u8 type, u16 notify_id)
{
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_event_configure *req_payload = virtio_msg_payload(request);
	struct bus_event_configure_resp *res_payload = virtio_msg_payload(response);
	struct device *dev = &vmfdev->ffa_dev->dev;
	int ret;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_EVENT_CONFIGURE,
			   TOKEN_FIXED, sizeof(*req_payload));
	req_payload->type = type;
	req_payload->notify_id = cpu_to_le16(notify_id);

	/*
	 * Events received before the configuration are discarded. Accept them
	 * from now on, as the device may send events before its response to
	 * the configuration is processed.
	 */
	WRITE_ONCE(vmfdev->events_enabled, true);

	ret = vmsg_ffa_bus_xfer(vmfdev, request, response, sizeof(*res_payload));
	if (!ret &&
	    le16_to_cpu(res_payload->result) != VIRTIO_MSG_FFA_RESULT_OK)
		ret = -EINVAL;

	if (ret) {
		WRITE_ONCE(vmfdev->events_enabled, false);
		dev_dbg(dev, "Failed to configure event delivery type %u: %d\n",
			type, ret);
	}

	return ret;
}

/*
 * Retrieve and dispatch pending events with EVENT_POLL, in batches. Returns
 * true if events may remain, which must be retrieved without waiting for a
 * new signal from the device.
 */
static bool vmsg_ffa_event_drain(struct virtio_msg_ffa_device *vmfdev)
{
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	int ret, i;

	for (i = 0; i < VMSG_FFA_POLL_DRAIN_BATCH; i++) {
		virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_EVENT_POLL,
				   TOKEN_FIXED, 0);

		scoped_guard(mutex, &vmfdev->bus_lock)
			ret = vmfdev->send(vmfdev, request, response,
					   &vmfdev->idata);
		if (ret)
			return false;

		/* Empty EVENT_POLL response, no events remain */
		if (response->type & VIRTIO_MSG_TYPE_RESPONSE) {
			if (!(response->type & VIRTIO_MSG_TYPE_BUS) ||
			    response->msg_id != VIRTIO_MSG_FFA_BUS_EVENT_POLL)
				dev_dbg(&vmfdev->ffa_dev->dev,
					"Unexpected EVENT_POLL response\n");
			return false;
		}

		/* One queued event per poll */
		if (!(response->msg_id & VIRTIO_MSG_ID_EVENT))
			return false;

		vmsg_ffa_notifier_cb(0, vmfdev, response);
	}

	return true;
}

/*
 * Without interrupts from the device, check all virtqueues for used buffers.
 * This is cheap compared to a round trip to the device with EVENT_POLL.
 */
static void vmsg_ffa_poll_vqs(struct virtio_msg_ffa_device *vmfdev)
{
	struct virtio_msg_device_data *data;
	unsigned long flags, dev_num;
	struct virtqueue *vq;

	spin_lock_irqsave(&vmfdev->xfer_lock, flags);
	xa_for_each(&vmfdev->vmdevs, dev_num, data) {
		/* Removed devices have their virtqueues broken */
		if (!device_is_registered(&data->vmdev.vdev.dev))
			continue;

		virtio_device_for_each_vq(&data->vmdev.vdev, vq)
			vring_interrupt(0, vq);
	}
	spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);
}

static int vmsg_ffa_poll_task(void *data)
{
	struct virtio_msg_ffa_device *vmfdev = data;
	unsigned long next_drain = jiffies;

	while (!kthread_should_stop()) {
		vmsg_ffa_poll_vqs(vmfdev);

		/* Config and bus events are less latency sensitive */
		if (vmfdev->event_poll && time_after_eq(jiffies, next_drain) &&
		    !vmsg_ffa_event_drain(vmfdev))
			next_drain = jiffies + VMSG_FFA_EVENT_POLL_INTERVAL;

		fsleep(poll_us);
	}

	return 0;
}

static void vmsg_ffa_event_work(struct work_struct *work)
{
	struct virtio_msg_ffa_device *vmfdev =
		container_of(work, struct virtio_msg_ffa_device, event_work);

	if (vmsg_ffa_event_drain(vmfdev))
		schedule_work(&vmfdev->event_work);
}

/* Notification-assisted polling: the device has queued events */
static void vmsg_ffa_event_notif_cb(int notify_id, void *cb_data)
{
	struct virtio_msg_ffa_device *vmfdev = cb_data;

	schedule_work(&vmfdev->event_work);
}

/*
 * Select the device-to-driver event delivery method, in the order mandated by
 * the specification: FIFO (unsupported), indirect, notification-assisted
 * polling and polling.
 *
 * Virtqueues are polled locally in polling mode, and also when the device
 * supports none of the methods, so that the device still makes progress.
 */
static int vmsg_ffa_configure_events(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	u32 f = vmfdev->features;
	int ret;

	if (vmsg_ffa_indirect_tx(vmfdev) &&
	    !vmsg_ffa_bus_event_configure(vmfdev,
					  VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_INDIRECT,
					  0)) {
		vmfdev->event_method = VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_INDIRECT;
		return 0;
	}

	/* EVENT_POLL is only valid over direct messaging */
	if (vmfdev->send != vmsg_ffa_send_direct)
		goto local_poll;

	if (f & VIRTIO_MSG_FFA_FEATURE_NOTIFICATION_TX_SUPP) {
		ret = ffa_dev->ops->notifier_ops->notify_request(ffa_dev, false,
				vmsg_ffa_event_notif_cb, vmfdev, event_notify_id);
		if (!ret) {
			ret = vmsg_ffa_bus_event_configure(vmfdev,
							   VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_NOTIF,
							   event_notify_id);
			if (!ret) {
				vmfdev->event_method = VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_NOTIF;
				vmfdev->event_notif = true;
				return 0;
			}

			ffa_dev->ops->notifier_ops->notify_relinquish(ffa_dev,
							event_notify_id);
		}
	}

	if (!vmsg_ffa_bus_event_configure(vmfdev,
					  VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_POLL,
					  0)) {
		vmfdev->event_method = VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_POLL;
		vmfdev->event_poll = true;
		return 0;
	}

local_poll:
	vmfdev->event_method = VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_POLL;
	dev_warn(&ffa_dev->dev,
		 "No event delivery method, polling virtqueues only\n");
	return 0;
}

static int vmsg_ffa_start_events(struct virtio_msg_ffa_device *vmfdev)
{
	switch (vmfdev->event_method) {
	case VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_POLL:
		vmfdev->poll_task = kthread_run(vmsg_ffa_poll_task, vmfdev,
						"vmsg-ffa-poll");
		if (IS_ERR(vmfdev->poll_task)) {
			int ret = PTR_ERR(vmfdev->poll_task);

			vmfdev->poll_task = NULL;
			return ret;
		}
		break;
	case VIRTIO_MSG_FFA_EVENT_DELIVERY_TYPE_NOTIF:
		/* Drain events queued before the notification was bound */
		schedule_work(&vmfdev->event_work);
		break;
	}

	return 0;
}

static void vmsg_ffa_stop_events(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;

	if (vmfdev->poll_task) {
		kthread_stop(vmfdev->poll_task);
		vmfdev->poll_task = NULL;
	}

	if (vmfdev->event_notif) {
		ffa_dev->ops->notifier_ops->notify_relinquish(ffa_dev,
							      event_notify_id);
		vmfdev->event_notif = false;
	}

	cancel_work_sync(&vmfdev->event_work);
}

#if IS_REACHABLE(CONFIG_VIRTIO_MSG_FFA_DMA_OPS)
static unsigned int sg_npages(struct scatterlist *sgl, int nents)
{
	struct scatterlist *sg;
	unsigned int npages = 0;
	int i;

	for_each_sg(sgl, sg, nents, i)
		npages += DIV_ROUND_UP(sg->offset + sg->length, PAGE_SIZE);

	return npages;
}

static void vmsg_ffa_area_free(struct virtio_msg_ffa_device *vmfdev,
			       struct shared_area *area)
{
	/* Area identifiers are only reused after the memory is reclaimed */
	ida_free(&vmfdev->area_id_map, area->id);
	kfree(area);
}

static int vmsg_ffa_area_reclaim(struct virtio_msg_ffa_device *vmfdev,
				 struct shared_area *area)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	int ret;

	ret = ffa_dev->ops->mem_ops->memory_reclaim(area->handle, 0);
	if (ret)
		dev_err(&ffa_dev->dev, "Failed to reclaim area %u: %d\n",
			area->id, ret);

	return ret;
}

static int vmsg_ffa_bus_area_share_sgl_unlocked(struct ffa_device *ffa_dev,
						struct scatterlist *sgl,
						size_t n_pages,
						dma_addr_t *dma_handle)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;
	struct ffa_mem_region_attributes mem_attr = {
		.receiver = ffa_dev->vm_id,
		.attrs = FFA_MEM_RW,
	};
	struct ffa_mem_ops_args args = {
		.use_txbuf = true,
		.attrs = &mem_attr,
		.nattrs = 1,
		.sg = sgl,
	};
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_area_share *req_payload = virtio_msg_payload(request);
	struct bus_area_share_resp *res_payload = virtio_msg_payload(response);
	unsigned int max_id = min_t(unsigned int, vmfdev->max_areas,
				    VIRTIO_MSG_FFA_AREA_ID_MAX);
	struct shared_area *area;
	int ret;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	/* Limited by the maximum number of areas supported by the device */
	if (!max_id)
		return -ENOSPC;

	area = kzalloc_obj(*area);
	if (!area)
		return -ENOMEM;

	ret = ida_alloc_range(&vmfdev->area_id_map, 1, max_id, GFP_KERNEL);
	if (ret < 0)
		goto free_area;
	area->id = ret;

	ret = ffa_dev->ops->mem_ops->memory_share(&args);
	if (ret)
		goto free_ida;

	area->handle = args.g_handle;
	area->dma_handle = *dma_handle;
	area->n_pages = n_pages;
	area->count = 1;
	init_completion(&area->release);

	virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_AREA_SHARE,
			   TOKEN_FIXED, sizeof(*req_payload));
	req_payload->area_id = cpu_to_le16(area->id);
	req_payload->mem_handle = cpu_to_le64(area->handle);
	req_payload->tag = cpu_to_le64(args.tag);
	req_payload->count = cpu_to_le32(n_pages * VMSG_FFA_PAGES_PER_PAGE);
	req_payload->attr = cpu_to_le32(VMSG_FFA_AREA_ATTRS);

	ret = vmsg_ffa_bus_xfer(vmfdev, request, response, sizeof(*res_payload));
	if (unlikely(ret))
		goto mem_reclaim;

	if (unlikely(res_payload->area_id != req_payload->area_id ||
		     le16_to_cpu(res_payload->result) !=
		     VIRTIO_MSG_FFA_RESULT_OK)) {
		ret = -EIO;
		goto mem_reclaim;
	}

	*dma_handle = ffa_to_dma(area->id, 0);

	scoped_guard(spinlock, &vmfdev->area_lock)
		list_add(&area->list, &vmfdev->area_list);

	return 0;

mem_reclaim:
	if (vmsg_ffa_area_reclaim(vmfdev, area)) {
		/* The area id can't be reused until reclaimed, leak it */
		return ret;
	}
free_ida:
	ida_free(&vmfdev->area_id_map, area->id);
free_area:
	kfree(area);

	return ret;
}

int vmsg_ffa_bus_area_share_sgl(struct ffa_device *ffa_dev,
				struct scatterlist *sgl, int nents,
				dma_addr_t *dma_handle)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;
	size_t n_pages = sg_npages(sgl, nents);

	guard(mutex)(&vmfdev->lock);

	return vmsg_ffa_bus_area_share_sgl_unlocked(ffa_dev, sgl, n_pages, dma_handle);
}
EXPORT_SYMBOL_GPL(vmsg_ffa_bus_area_share_sgl);

static int vmsg_ffa_bus_area_share_single(struct ffa_device *ffa_dev,
					  dma_addr_t *dma_handle,
					  size_t n_pages)
{
	struct page *page = phys_to_page(*dma_handle);
	struct sg_table sgt;
	int ret, i;

	struct page **pages __free(kfree) =
		kmalloc(sizeof(*pages) * n_pages, GFP_KERNEL);
	if (!pages)
		return -ENOMEM;

	for (i = 0; i < n_pages; i++)
		pages[i] = page + i;

	ret = sg_alloc_table_from_pages(&sgt, pages, n_pages, 0,
					n_pages << PAGE_SHIFT, GFP_KERNEL);
	if (ret)
		return ret;

	ret = vmsg_ffa_bus_area_share_sgl_unlocked(ffa_dev, sgt.sgl, n_pages, dma_handle);
	sg_free_table(&sgt);
	return ret;
}

int vmsg_ffa_bus_area_share(struct ffa_device *ffa_dev, dma_addr_t *dma_handle,
			    size_t n_pages)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;
	struct shared_area *area;

	guard(mutex)(&vmfdev->lock);

	/*
	 * If "restricted-dma-pool" is supported, we should have already mapped
	 * a big enough area at initialization time. Make sure that "dma_handle"
	 * lies within that and update dma_handle properly.
	 */
	if (vmfdev->rmem_dma_handle) {
		guard(spinlock)(&vmfdev->area_lock);

		if (!list_empty(&vmfdev->area_list)) {
			area = list_last_entry(&vmfdev->area_list,
					       struct shared_area, list);

			if (!area->released && (*dma_handle >= area->dma_handle) &&
			    ((*dma_handle + n_pages * PAGE_SIZE) <=
			     (area->dma_handle + area->n_pages * PAGE_SIZE))) {
				*dma_handle = ffa_to_dma(area->id,
							 *dma_handle - area->dma_handle);
				area->count++;
				return 0;
			}
		}
	}

	return vmsg_ffa_bus_area_share_single(ffa_dev, dma_handle, n_pages);
}
EXPORT_SYMBOL_GPL(vmsg_ffa_bus_area_share);

/*
 * Reclaim is only allowed after FFA_BUS_MSG_AREA_UNSHARE(Success) or
 * FFA_BUS_EVENT_AREA_RELEASE. On failure, the device may still access the
 * memory and it must not be reused.
 */
static int vmsg_ffa_bus_area_unshare_single(struct ffa_device *ffa_dev,
					    struct shared_area *area)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;
	u8 req_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *request = (struct virtio_msg *)&req_buf;
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_area_unshare *req_payload = virtio_msg_payload(request);
	struct bus_area_unshare_resp *res_payload = virtio_msg_payload(response);
	unsigned long left;
	int ret;

	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*req_payload));
	VMSG_FFA_ASSERT_PAYLOAD_SIZE(sizeof(*res_payload));

	virtio_msg_prepare(request, VIRTIO_MSG_FFA_BUS_AREA_UNSHARE,
			   TOKEN_FIXED, sizeof(*req_payload));
	req_payload->area_id = cpu_to_le16(area->id);

	ret = vmsg_ffa_bus_xfer(vmfdev, request, response, sizeof(*res_payload));
	if (!ret && res_payload->area_id != req_payload->area_id)
		ret = -EIO;

	if (!ret && le16_to_cpu(res_payload->result) == VIRTIO_MSG_FFA_RESULT_BUSY) {
		/*
		 * The device is still using the memory, reclaim it only after
		 * the device releases it with FFA_BUS_EVENT_AREA_RELEASE.
		 */
		scoped_guard(spinlock, &vmfdev->area_lock) {
			area->waiting = true;
			list_add(&area->list, &vmfdev->pending_list);
		}

		left = wait_for_completion_timeout(&area->release,
						   VMSG_FFA_RELEASE_TIMEOUT);

		scoped_guard(spinlock, &vmfdev->area_lock) {
			if (!left && area->waiting) {
				/* Reclaimed when the release finally arrives */
				area->waiting = false;
				dev_err(&ffa_dev->dev,
					"Timed out waiting for area %u release\n",
					area->id);
				return -ETIMEDOUT;
			}
		}
	} else if (!ret &&
		   le16_to_cpu(res_payload->result) != VIRTIO_MSG_FFA_RESULT_OK) {
		ret = -EIO;
	}

	if (ret) {
		/*
		 * Reclaim is only allowed after a Success, or a later
		 * FFA_BUS_EVENT_AREA_RELEASE, wait for the latter.
		 */
		scoped_guard(spinlock, &vmfdev->area_lock)
			list_add(&area->list, &vmfdev->pending_list);

		dev_err(&ffa_dev->dev, "Failed to unshare area %u: %d\n",
			area->id, ret);
		return ret;
	}

	if (vmsg_ffa_area_reclaim(vmfdev, area)) {
		/* The area id can't be reused until reclaimed, leak it */
		return -EIO;
	}

	vmsg_ffa_area_free(vmfdev, area);
	return 0;
}

int vmsg_ffa_bus_area_unshare(struct ffa_device *ffa_dev,
			      dma_addr_t *dma_handle)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;
	struct shared_area *area, *found = NULL;
	bool free = false, released;
	dma_addr_t offset;
	u32 area_id = dma_to_ffa(*dma_handle, &offset);

	guard(mutex)(&vmfdev->lock);

	scoped_guard(spinlock, &vmfdev->area_lock) {
		list_for_each_entry(area, &vmfdev->area_list, list) {
			if (area->id == area_id) {
				found = area;
				break;
			}
		}

		if (unlikely(!found))
			return -EINVAL;

		*dma_handle = found->dma_handle + offset;

		if (--found->count)
			return 0;

		list_del(&found->list);
		released = found->released;

		if (released) {
			/* Already released by the device, no unshare needed */
			if (found->reclaimed)
				free = true;
			else
				found->orphan = true;
		}
	}

	if (released) {
		if (free)
			vmsg_ffa_area_free(vmfdev, found);
		return 0;
	}

	return vmsg_ffa_bus_area_unshare_single(ffa_dev, found);
}
EXPORT_SYMBOL_GPL(vmsg_ffa_bus_area_unshare);

/* FFA_BUS_EVENT_AREA_RELEASE: the device has relinquished an area */
static void vmsg_ffa_area_release(struct virtio_msg_ffa_device *vmfdev,
				  u16 area_id)
{
	struct shared_area *area, *found = NULL;
	bool pending = false, free;
	int ret;

	scoped_guard(spinlock, &vmfdev->area_lock) {
		/* Release after a Busy unshare */
		list_for_each_entry(area, &vmfdev->pending_list, list) {
			if (area->id == area_id) {
				list_del(&area->list);
				found = area;
				pending = true;

				if (area->waiting) {
					area->waiting = false;
					complete(&area->release);
					return;
				}
				break;
			}
		}

		/* Device-initiated release of an area in use */
		if (!found) {
			list_for_each_entry(area, &vmfdev->area_list, list) {
				if (area->id == area_id && !area->released) {
					area->released = true;
					found = area;
					break;
				}
			}
		}
	}

	if (!found) {
		dev_dbg(&vmfdev->ffa_dev->dev, "Release of unknown area %u\n",
			area_id);
		return;
	}

	ret = vmsg_ffa_area_reclaim(vmfdev, found);

	if (pending) {
		if (!ret)
			vmsg_ffa_area_free(vmfdev, found);
		return;
	}

	scoped_guard(spinlock, &vmfdev->area_lock) {
		found->reclaimed = !ret;
		free = found->reclaimed && found->orphan;
	}

	if (free)
		vmsg_ffa_area_free(vmfdev, found);
}
#else
static void vmsg_ffa_area_release(struct virtio_msg_ffa_device *vmfdev,
				  u16 area_id)
{
}
#endif

static int virtio_msg_ffa_transfer(struct virtio_msg_device *vmdev,
				   struct virtio_msg *request,
				   struct virtio_msg *response)
{
	struct virtio_msg_device_data *data = to_vmdevdata(vmdev);
	struct virtio_msg_ffa_device *vmfdev = to_vmfdev(vmdev);

	if (!response)
		return vmfdev->send_event(vmfdev, request, NULL, NULL);

	return vmfdev->send(vmfdev, request, response, &data->idata);
}

static const char *virtio_msg_ffa_bus_info(struct virtio_msg_device *vmdev,
					   u16 *msg_size, u32 *rev, u32 *features)
{
	struct virtio_msg_ffa_device *vmfdev = to_vmfdev(vmdev);

	*msg_size = vmfdev->msg_size;
	*rev = VIRTIO_MSG_REVISION_1;
	*features = vmfdev->transport_features;

	return dev_name(&vmfdev->ffa_dev->dev);
}

/*
 * Remove the device from vmdevs, so that the receive path no longer finds it.
 * The lookups in progress finish before this returns, as they hold xfer_lock.
 */
static void unpublish_vmdev(struct virtio_msg_ffa_device *vmfdev,
			    struct virtio_msg_device_data *data)
{
	unsigned long flags;

	lockdep_assert_held(&vmfdev->devs_lock);

	if (!data->published)
		return;

	spin_lock_irqsave(&vmfdev->xfer_lock, flags);
	xa_erase(&vmfdev->vmdevs, data->vmdev.dev_num);
	spin_unlock_irqrestore(&vmfdev->xfer_lock, flags);
	data->published = false;
}

/*
 * Called on a failed registration, where the device is still published, or on
 * the last reference to the device. The last reference may go long after
 * remove_vmdev() unpublished the device, when vmfdev may already be freed,
 * so vmfdev is only touched while the device is published.
 */
static void virtio_msg_ffa_release(struct virtio_msg_device *vmdev)
{
	struct virtio_msg_device_data *data = to_vmdevdata(vmdev);

	unpublish_vmdev(to_vmfdev(vmdev), data);
	kfree(data);
}

static struct virtio_msg_ops vmf_ops = {
	.transfer = virtio_msg_ffa_transfer,
	.bus_info = virtio_msg_ffa_bus_info,
	.release = virtio_msg_ffa_release,
};

static void add_vmdev(struct virtio_msg_ffa_device *vmfdev, u16 dev_num)
{
	struct device *dev = &vmfdev->ffa_dev->dev;
	struct virtio_msg_device_data *data;
	struct virtio_msg_device *vmdev;
	int ret;

	lockdep_assert_held(&vmfdev->devs_lock);

	if (xa_load(&vmfdev->vmdevs, dev_num) || READ_ONCE(vmfdev->removing))
		return;

	data = kzalloc_obj(*data);
	if (!data)
		return;

	init_completion(&data->idata.completion);
	vmdev = &data->vmdev;
	vmdev->dev_num = dev_num;
	vmdev->ops = &vmf_ops;
	vmdev->vdev.dev.parent = dev;
	vmdev->bus_data = vmfdev;

#if IS_REACHABLE(CONFIG_VIRTIO_MSG_FFA_DMA_OPS)
	/* Set DMA-OPS for virtio-msg devices to allow DMA operations */
	vmdev->vdev.dev.dma_ops = &virtio_msg_ffa_dev_dma_ops;
	dma_coerce_mask_and_coherent(&vmdev->vdev.dev, DMA_BIT_MASK(64));
#endif

	ret = xa_insert(&vmfdev->vmdevs, dev_num, data, GFP_KERNEL);
	if (ret) {
		kfree(data);
		return;
	}
	data->published = true;

	ret = virtio_msg_register(vmdev);
	if (ret)
		dev_err(dev, "Failed to register virtio-msg device %u (%d)\n",
			dev_num, ret);
}

/*
 * Unregister the device and unpublish it. Called with devs_lock held.
 *
 * The device stays published while it is unregistered, as its driver needs the
 * responses for the teardown. The reference keeps the device alive until it is
 * unpublished, it is freed by its release once the last reference goes.
 */
static void remove_vmdev(struct virtio_msg_ffa_device *vmfdev,
			 struct virtio_msg_device_data *data)
{
	struct device *dev = &data->vmdev.vdev.dev;

	lockdep_assert_held(&vmfdev->devs_lock);

	get_device(dev);
	virtio_msg_unregister(&data->vmdev);
	unpublish_vmdev(vmfdev, data);

	put_device(dev);
}

static void remove_vmdevs(struct virtio_msg_ffa_device *vmfdev)
{
	struct virtio_msg_device_data *data;
	unsigned long dev_num;

	guard(mutex)(&vmfdev->devs_lock);

	xa_for_each(&vmfdev->vmdevs, dev_num, data)
		remove_vmdev(vmfdev, data);
}

static void vmsg_ffa_vmdev_gone(struct virtio_msg_ffa_device *vmfdev,
				u16 dev_num)
{
	struct virtio_msg_device_data *data;

	lockdep_assert_held(&vmfdev->devs_lock);

	data = xa_load(&vmfdev->vmdevs, dev_num);
	if (!data)
		return;

	virtio_msg_mark_removed(&data->vmdev);
	remove_vmdev(vmfdev, data);
}

/* Reconcile the device list with BUS_MSG_GET_DEVICES */
static void vmsg_ffa_rescan(struct virtio_msg_ffa_device *vmfdev)
{
	struct virtio_msg_device_data *data;
	unsigned long *devices, dev_num;
	int bit;

	devices = vmsg_ffa_bus_get_devices(vmfdev);
	if (IS_ERR(devices)) {
		dev_err(&vmfdev->ffa_dev->dev, "Failed to re-enumerate devices\n");
		return;
	}

	scoped_guard(mutex, &vmfdev->devs_lock) {
		xa_for_each(&vmfdev->vmdevs, dev_num, data) {
			if (!test_bit(dev_num, devices))
				vmsg_ffa_vmdev_gone(vmfdev, dev_num);
		}

		for_each_set_bit(bit, devices, VMSG_FFA_DEV_NUMS)
			add_vmdev(vmfdev, bit);
	}

	bitmap_free(devices);
}

static void vmsg_ffa_event_device(struct virtio_msg_ffa_device *vmfdev,
				  struct virtio_msg *vmsg)
{
	struct bus_event_device *payload = virtio_msg_payload(vmsg);
	u16 dev_num, state;

	if (le16_to_cpu(vmsg->msg_size) < sizeof(*vmsg) + sizeof(*payload))
		return;

	dev_num = le16_to_cpu(payload->device_number);
	state = le16_to_cpu(payload->device_bus_state);

	switch (state) {
	case VIRTIO_MSG_BUS_DEVICE_STATE_ADDED:
		scoped_guard(mutex, &vmfdev->devs_lock)
			add_vmdev(vmfdev, dev_num);
		break;
	case VIRTIO_MSG_BUS_DEVICE_STATE_REMOVED:
		scoped_guard(mutex, &vmfdev->devs_lock)
			vmsg_ffa_vmdev_gone(vmfdev, dev_num);
		break;
	case VIRTIO_MSG_BUS_DEVICE_STATE_NO_DATA:
		vmsg_ffa_rescan(vmfdev);
		break;
	default:
		dev_dbg(&vmfdev->ffa_dev->dev,
			"Ignoring unknown device state %u for device %u\n",
			state, dev_num);
		break;
	}
}

/* Respond to a BUS_MSG_PING from the device */
static void vmsg_ffa_ping(struct virtio_msg_ffa_device *vmfdev,
			  struct virtio_msg *vmsg)
{
	struct bus_ping *req_payload = virtio_msg_payload(vmsg);
	u8 res_buf[VIRTIO_MSG_FFA_BUS_MSG_SIZE];
	struct virtio_msg *response = (struct virtio_msg *)&res_buf;
	struct bus_ping_resp *res_payload = virtio_msg_payload(response);

	if (le16_to_cpu(vmsg->msg_size) < sizeof(*vmsg) + sizeof(*req_payload))
		return;

	/* The response can only be sent asynchronously */
	if (!vmsg_ffa_indirect_rx(vmfdev))
		return;

	virtio_msg_prepare(response, VIRTIO_MSG_BUS_PING,
			   le16_to_cpu(vmsg->token), sizeof(*res_payload));
	response->type |= VIRTIO_MSG_TYPE_RESPONSE;
	res_payload->data = req_payload->data;

	vmsg_ffa_send_indirect(vmfdev, response, NULL, NULL);
}

static void vmsg_ffa_bus_work(struct work_struct *work)
{
	struct virtio_msg_ffa_device *vmfdev =
		container_of(work, struct virtio_msg_ffa_device, bus_work);
	struct vmsg_ffa_msg_buf buf;
	struct virtio_msg *vmsg = (struct virtio_msg *)buf.data;
	struct bus_area_release *release = virtio_msg_payload(vmsg);

	while (kfifo_out_spinlocked(&vmfdev->bus_events, &buf, 1,
				    &vmfdev->bus_events_lock)) {
		switch (vmsg->msg_id) {
		case VIRTIO_MSG_BUS_EVENT_DEVICE:
			if (!READ_ONCE(vmfdev->removing))
				vmsg_ffa_event_device(vmfdev, vmsg);
			break;
		case VIRTIO_MSG_FFA_BUS_EVENT_AREA_RELEASE:
			if (le16_to_cpu(vmsg->msg_size) >=
			    sizeof(*vmsg) + sizeof(*release))
				vmsg_ffa_area_release(vmfdev,
						      le16_to_cpu(release->area_id));
			break;
		case VIRTIO_MSG_BUS_PING:
			vmsg_ffa_ping(vmfdev, vmsg);
			break;
		default:
			dev_dbg(&vmfdev->ffa_dev->dev,
				"Unsupported bus event %02x\n", vmsg->msg_id);
			break;
		}
	}
}

static int virtio_msg_ffa_io_handle(struct virtio_msg_io *vmio,
				    struct virtio_msg *vmsg)
{
	struct virtio_msg_ffa_device *vmfdev = vmio_to_vmfdev(vmio);

	vmfdev->send(vmfdev, vmsg, NULL, NULL);
	complete(&vmfdev->completion);
	return 0;
}

static struct virtio_msg_io_ops vmf_io_ops = {
	.handle = virtio_msg_ffa_io_handle,
};

static int virtio_msg_ffa_rmem_init(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;
	struct device *dev = &ffa_dev->dev;
#if IS_REACHABLE(CONFIG_VIRTIO_MSG_FFA_DMA_OPS)
	dma_addr_t dma_handle;
#endif
	int ret;

	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "virtio,msg-ffa");

	if (!np) {
		dev_dbg(dev, "Continuing without reserved-memory block\n");
		return 0;
	}

	vmfdev->rmem = of_reserved_mem_lookup(np);
	if (!vmfdev->rmem)
		return -ENODEV;

	ret = reserved_mem_device_init(dev, vmfdev->rmem);
	if (ret)
		return ret;

#if IS_REACHABLE(CONFIG_VIRTIO_MSG_FFA_DMA_OPS)
	dma_handle = vmfdev->rmem->base;
	ret = vmsg_ffa_bus_area_share(ffa_dev, &dma_handle,
				      PFN_UP(vmfdev->rmem->size));
	if (ret) {
		of_reserved_mem_device_release(dev);
		return ret;
	}

	vmfdev->rmem_dma_handle = dma_handle;
	dev->dma_ops = &virtio_msg_ffa_rmem_dma_ops;
#endif

	return 0;
}

static void virtio_msg_ffa_rmem_release(struct virtio_msg_ffa_device *vmfdev)
{
	struct ffa_device *ffa_dev = vmfdev->ffa_dev;

	if (IS_ERR(vmfdev->rmem))
		return;

#if IS_REACHABLE(CONFIG_VIRTIO_MSG_FFA_DMA_OPS)
	vmsg_ffa_bus_area_unshare(ffa_dev, &vmfdev->rmem_dma_handle);
#endif

	of_reserved_mem_device_release(&ffa_dev->dev);
}

static int virtio_msg_ffa_probe(struct ffa_device *ffa_dev)
{
	struct virtio_msg_ffa_device *vmfdev;
	struct device *dev = &ffa_dev->dev;
	unsigned long *devices;
	int ret, bit;

	vmfdev = devm_kzalloc(dev, sizeof(*vmfdev), GFP_KERNEL);
	if (!vmfdev)
		return -ENOMEM;

	/* Initial method, used until the bus features are known */
	if (ffa_partition_supports_direct_recv(ffa_dev)) {
		vmfdev->send = vmsg_ffa_send_direct;
	} else if (ffa_partition_supports_indirect_msg(ffa_dev)) {
		vmfdev->send = vmsg_ffa_send_indirect;
	} else {
		dev_err(dev, "Direct or Indirect messages not supported\n");
		return -EINVAL;
	}
	vmfdev->send_event = vmfdev->send;
	vmfdev->ffa_dev = ffa_dev;
	vmfdev->msg_size = VIRTIO_MSG_FFA_BUS_MSG_SIZE;
	vmfdev->rmem = ERR_PTR(-ENOMEM);
	init_completion(&vmfdev->completion);
	ffa_dev_set_drvdata(ffa_dev, vmfdev);
	init_completion(&vmfdev->idata.completion);
	INIT_LIST_HEAD(&vmfdev->area_list);
	INIT_LIST_HEAD(&vmfdev->pending_list);
	spin_lock_init(&vmfdev->area_lock);
	spin_lock_init(&vmfdev->xfer_lock);
	xa_init(&vmfdev->vmdevs);
	spin_lock_init(&vmfdev->bus_events_lock);
	INIT_KFIFO(vmfdev->bus_events);
	INIT_WORK(&vmfdev->bus_work, vmsg_ffa_bus_work);
	INIT_WORK(&vmfdev->event_work, vmsg_ffa_event_work);
	ida_init(&vmfdev->area_id_map);
	mutex_init(&vmfdev->lock);
	mutex_init(&vmfdev->bus_lock);
	mutex_init(&vmfdev->devs_lock);

	/* Activate passive mode on host domain */
	vmfdev->passive = ffa_dev->vm_id != 1;

	ret = vmsg_ffa_notify_setup(vmfdev);
	if (ret && ffa_partition_supports_indirect_msg(ffa_dev))
		goto ida_destroy;

	if (vmfdev->passive) {
		vmfdev->vmio.ops = &vmf_io_ops;
		vmfdev->vmio.parent = &ffa_dev->dev;

		ret = virtio_msg_io_register(&vmfdev->vmio);
		if (ret) {
			dev_err(&ffa_dev->dev, "Could not register virtio-msg I/O device\n");
			goto notify_cleanup;
		}

		return 0;
	}

	ret = vmsg_ffa_negotiate(vmfdev);
	if (ret)
		goto notify_cleanup;

	ret = vmsg_ffa_select_methods(vmfdev);
	if (ret)
		goto notify_cleanup;

	devices = vmsg_ffa_bus_get_devices(vmfdev);
	if (IS_ERR(devices)) {
		ret = PTR_ERR(devices);
		goto notify_cleanup;
	}

	ret = vmsg_ffa_configure_events(vmfdev);
	if (ret)
		goto free_devices;

	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		dev_warn(dev, "Failed to enable 64-bit or 32-bit DMA\n");

	ret = virtio_msg_ffa_rmem_init(vmfdev);
	if (ret)
		goto stop_events;

	ret = vmsg_ffa_start_events(vmfdev);
	if (ret)
		goto rmem_free;

	scoped_guard(mutex, &vmfdev->devs_lock) {
		for_each_set_bit(bit, devices, VMSG_FFA_DEV_NUMS)
			add_vmdev(vmfdev, bit);
	}

	bitmap_free(devices);
	return 0;

rmem_free:
	virtio_msg_ffa_rmem_release(vmfdev);
stop_events:
	vmsg_ffa_stop_events(vmfdev);
	vmsg_ffa_bus_reset(vmfdev);
free_devices:
	bitmap_free(devices);
notify_cleanup:
	vmsg_ffa_notify_cleanup(vmfdev);
	cancel_work_sync(&vmfdev->bus_work);
	/* Bus events may have added devices meanwhile */
	remove_vmdevs(vmfdev);
ida_destroy:
	ida_destroy(&vmfdev->area_id_map);
	return ret;
}

static void virtio_msg_ffa_remove(struct ffa_device *ffa_dev)
{
	struct virtio_msg_ffa_device *vmfdev = ffa_dev->dev.driver_data;

	if (vmfdev->passive) {
		virtio_msg_io_unregister(&vmfdev->vmio);
	} else {
		WRITE_ONCE(vmfdev->removing, true);
		remove_vmdevs(vmfdev);

		/* Events are still needed for AREA_RELEASE while unsharing */
		virtio_msg_ffa_rmem_release(vmfdev);
		vmsg_ffa_stop_events(vmfdev);

		/* Clean shutdown of the device endpoint */
		vmsg_ffa_bus_reset(vmfdev);
	}

	vmsg_ffa_notify_cleanup(vmfdev);
	/* No new bus messages are received once the notifier is relinquished */
	cancel_work_sync(&vmfdev->bus_work);
	ida_destroy(&vmfdev->area_id_map);
	xa_destroy(&vmfdev->vmdevs);
}

static const struct ffa_device_id virtio_msg_ffa_device_ids[] = {
	{ UUID_INIT(0xc66028b5, 0x2498, 0x4aa1,
		    0x9d, 0xe7, 0x77, 0xda, 0x61, 0x22, 0xab, 0xf0) },
	{}
};

#ifdef CONFIG_PM_SLEEP
static int virtio_msg_ffa_suspend(struct device *dev)
{
	struct virtio_msg_ffa_device *vmfdev = dev_get_drvdata(dev);
	struct virtio_msg_device_data *data;
	unsigned long dev_num;
	int ret;

	guard(mutex)(&vmfdev->devs_lock);

	xa_for_each(&vmfdev->vmdevs, dev_num, data) {
		ret = virtio_device_freeze(&data->vmdev.vdev);
		if (ret)
			return ret;
	}

	return 0;
}

static int virtio_msg_ffa_resume(struct device *dev)
{
	struct virtio_msg_ffa_device *vmfdev = dev_get_drvdata(dev);
	struct virtio_msg_device_data *data;
	unsigned long dev_num;
	int ret;

	guard(mutex)(&vmfdev->devs_lock);

	xa_for_each(&vmfdev->vmdevs, dev_num, data) {
		ret = virtio_device_restore(&data->vmdev.vdev);
		if (ret)
			return ret;
	}

	return 0;
}
#endif

static const struct dev_pm_ops virtio_msg_ffa_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(virtio_msg_ffa_suspend, virtio_msg_ffa_resume)
};

static struct ffa_driver virtio_msg_ffa_driver = {
	.name = "virtio-msg-ffa",
	.probe = virtio_msg_ffa_probe,
	.remove = virtio_msg_ffa_remove,
	.id_table = virtio_msg_ffa_device_ids,
	.driver = {
		.pm = &virtio_msg_ffa_pm_ops,
	},
};

static int virtio_msg_ffa_init(void)
{
	virtio_msg_ffa_dma_init();

	if (IS_REACHABLE(CONFIG_ARM_FFA_TRANSPORT))
		return ffa_register(&virtio_msg_ffa_driver);
	else
		return -EOPNOTSUPP;
}
module_init(virtio_msg_ffa_init);

static void virtio_msg_ffa_exit(void)
{
	if (IS_REACHABLE(CONFIG_ARM_FFA_TRANSPORT))
		ffa_unregister(&virtio_msg_ffa_driver);
}
module_exit(virtio_msg_ffa_exit);

MODULE_AUTHOR("Viresh Kumar <viresh.kumar@linaro.org>");
MODULE_DESCRIPTION("Virtio message FF-A bus driver");
MODULE_LICENSE("GPL");
