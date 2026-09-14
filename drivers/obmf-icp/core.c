// SPDX-License-Identifier: GPL-2.0
/*
 * Open Boot Management Framework: Interface Consolidation Protocol (OBMF-ICP)
 * support.
 *
 * Core OBMF-ICP definitions: messaging support, bus type, channel device/driver
 * implementation
 *
 * Copyright (c) 2026 Code Construct
 */

#include <linux/bitfield.h>
#include <linux/container_of.h>
#include <linux/device/devres.h>
#include <linux/idr.h>
#include <linux/list.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include "obmf-icp.h"

/* bound on each wait for the transport or the device */
#define OBMF_ICP_TIMEOUT_MS 1000

#define to_obmf_icp_dev(devp) \
	container_of(devp, struct obmf_icp_channel_device, dev)
#define to_obmf_icp_drv(drvp) \
	container_of_const(drvp, struct obmf_icp_channel_driver, drv)

static int obmf_icp_bus_match_one(struct obmf_icp_channel_device *dev,
				  const struct obmf_icp_channel_device_id *id)
{
	if (id->match_flags & OBMF_ICP_DEV_MATCH_TYPE) {
		if (id->type != dev->type)
			return 0;
	}

	return 1;
}

static int obmf_icp_bus_match(struct device *dev,
			      const struct device_driver *drv)
{
	const struct obmf_icp_channel_driver *chan_drv = to_obmf_icp_drv(drv);
	struct obmf_icp_channel_device *chan_dev = to_obmf_icp_dev(dev);
	const struct obmf_icp_channel_device_id *id;

	if (!chan_drv->id_table)
		return 0;

	for (id = chan_drv->id_table; id->match_flags; id++) {
		if (obmf_icp_bus_match_one(chan_dev, id))
			return 1;
	}

	return 0;
}

static void obmf_icp_channel_detach(struct obmf_icp_channel_device *chan_dev);

static int obmf_icp_channel_device_probe(struct device *dev)
{
	struct obmf_icp_channel_driver *chan_drv = to_obmf_icp_drv(dev->driver);
	struct obmf_icp_channel_device *chan_dev = to_obmf_icp_dev(dev);
	int rc;

	if (!chan_drv->probe)
		return 0;

	rc = chan_drv->probe(chan_dev);
	if (rc)
		obmf_icp_channel_detach(chan_dev);

	return rc;
}

static void obmf_icp_requester_kref_release(struct kref *kref);
static void obmf_icp_responder_kref_release(struct kref *kref);

static void obmf_icp_channel_detach(struct obmf_icp_channel_device *chan_dev)
{
	struct obmf_icp_requester *req = NULL;
	struct obmf_icp_responder *rsp = NULL;
	struct obmf_icp *icp = chan_dev->icp;
	struct obmf_icp_transport *ts = icp->transport;

	obmf_icp_channel_disable(chan_dev);

	scoped_guard(spinlock_irqsave, &icp->lock) {
		swap(chan_dev->req, req);
		swap(chan_dev->rsp, rsp);
	}

	if (req) {
		ts->ops->tx_cancel(icp, &req->tx);
		kref_put(&req->kref, obmf_icp_requester_kref_release);
	}

	if (rsp) {
		flush_work(&rsp->msg_work);

		ts->ops->tx_cancel(icp, &rsp->tx);
		kref_put(&rsp->kref, obmf_icp_responder_kref_release);
	}
}

static void obmf_icp_channel_device_remove(struct device *dev)
{
	struct obmf_icp_channel_driver *chan_drv = to_obmf_icp_drv(dev->driver);
	struct obmf_icp_channel_device *chan_dev = to_obmf_icp_dev(dev);
	struct obmf_icp_responder *rsp;

	scoped_guard(spinlock_irqsave, &chan_dev->icp->lock)
		rsp = chan_dev->rsp;

	if (rsp) {
		scoped_guard(mutex, &rsp->mutex)
			rsp->active = false;
	}

	if (chan_drv->remove)
		chan_drv->remove(chan_dev);

	obmf_icp_channel_detach(chan_dev);
}

#define OBMF_ICP_CHANNEL_CONTROL_ENABLE		(1<<0)
#define OBMF_ICP_CHANNEL_STATUS_CFG_VALID	(1<<5)

static int __obmf_icp_channel_set_enable(struct obmf_icp_channel_device *chan,
					 bool enable)
{
	u32 addr = offsetof(struct obmf_icp_ch0_channel_common, control);
	bool update;
	u8 ctrl;
	int rc;

	/* waits for the requests being submitted; new ones wait until the
	 * state has the result of the CHANNEL_CONTROL write
	 */
	guard(rwsem_write)(&chan->lock);

	/* set the state now; the config write may trigger incoming messages */
	scoped_guard(spinlock_irqsave, &chan->icp->lock) {
		if (enable) {
			update = chan->state == OBMF_ICP_CHANNEL_DISABLED;
			if (update)
				chan->state = OBMF_ICP_CHANNEL_ENABLING;
		} else {
			update = chan->state != OBMF_ICP_CHANNEL_DISABLED;
			chan->state = OBMF_ICP_CHANNEL_DISABLED;
			/* its response is dropped from now: end the wait */
			if (chan->req && chan->req->rx.waiting) {
				chan->req->rx.waiting = false;
				complete(&chan->req->rx.completion);
			}
		}
	}

	if (!update)
		return 0;

	ctrl = enable ? OBMF_ICP_CHANNEL_CONTROL_ENABLE : 0;

	rc = obmf_icp_channel_config_write(chan, addr, sizeof(ctrl), &ctrl);
	if (enable) {
		scoped_guard(spinlock_irqsave, &chan->icp->lock)
			chan->state = rc ? OBMF_ICP_CHANNEL_DISABLED :
					   OBMF_ICP_CHANNEL_ENABLED;
	}

	return rc;
}

int obmf_icp_channel_enable(struct obmf_icp_channel_device *chan)
{
	u32 addr = offsetof(struct obmf_icp_ch0_channel_common, status);
	u8 status;
	int rc;

	rc = obmf_icp_channel_config_read(chan, addr, sizeof(status), &status);
	if (rc)
		return rc;

	if (!(status & OBMF_ICP_CHANNEL_STATUS_CFG_VALID)) {
		dev_warn(&chan->dev,
			 "cannot enable channel: invalid configuration (status 0x%02x)",
			 status);
		return -EINVAL;
	}

	rc = __obmf_icp_channel_set_enable(chan, true);
	if (rc)
		dev_warn(&chan->dev, "failed to enable channel: %d\n", rc);

	return rc;
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_enable);

void obmf_icp_channel_disable(struct obmf_icp_channel_device *chan)
{
	__obmf_icp_channel_set_enable(chan, false);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_disable);

static const struct bus_type obmf_icp_bus_type;

static int
obmf_icp_channel_driver_check_id(const struct obmf_icp_channel_device_id *id)
{
	/* disallow binding against the discovery channel */
	if ((id->match_flags & OBMF_ICP_DEV_MATCH_TYPE) &&
	    (id->type == OBMF_ICP_CHANNEL_TYPE_DISCOVERY)) {
		return -1;
	}

	return 0;
}

int obmf_icp_channel_driver_register(struct obmf_icp_channel_driver *drv)
{
	const struct obmf_icp_channel_device_id *id;

	if (!drv)
		return -EINVAL;

	if (!drv->id_table)
		return -EINVAL;

	for (id = drv->id_table; id->match_flags; id++) {
		int rc;

		rc = obmf_icp_channel_driver_check_id(id);
		if (rc)
			return rc;
	}

	drv->drv.bus = &obmf_icp_bus_type;

	return driver_register(&drv->drv);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_driver_register);

void obmf_icp_channel_driver_unregister(struct obmf_icp_channel_driver *drv)
{
	driver_unregister(&drv->drv);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_driver_unregister);

static const struct bus_type obmf_icp_bus_type = {
	.name = "obmf-icp",
	.match = obmf_icp_bus_match,
	.probe = obmf_icp_channel_device_probe,
	.remove = obmf_icp_channel_device_remove,
};

static void obmf_icp_channel_device_release(struct device *dev)
{
	struct obmf_icp_channel_device *chan = to_obmf_icp_dev(dev);

	kfree(chan);
}

static void obmf_icp_requester_kref_release(struct kref *kref)
{
	struct obmf_icp_requester *req =
		container_of(kref, struct obmf_icp_requester, kref);

	kfree(req);
}

int obmf_icp_channel_init_requester(struct obmf_icp_channel_device *chan)
{
	struct obmf_icp_transport *ts = chan->icp->transport;
	struct obmf_icp_requester *req;
	int rc;

	req = kmalloc_obj(*req, GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	init_completion(&req->tx.completion);
	init_completion(&req->rx.completion);
	kref_init(&req->kref);
	mutex_init(&req->mutex);
	req->rx.chan = chan;
	req->rx.status = 0;
	req->rx.waiting = false;

	if (ts->ops->tx_init) {
		rc = ts->ops->tx_init(ts, &req->tx);
		if (rc) {
			dev_err(&chan->dev, "tx init failed: %d\n", rc);
			goto err_free;
		}
	}

	rc = 0;

	scoped_guard(spinlock_irqsave, &chan->icp->lock) {
		if (chan->state != OBMF_ICP_CHANNEL_DISABLED || chan->req)
			rc = -EBUSY;
		else
			chan->req = req;
	}

	if (rc) {
		dev_err(&chan->dev,
			"channel in invalid state to init requester");
		goto err_fini;
	}

	return 0;

err_fini:
	if (ts->ops->tx_fini)
		ts->ops->tx_fini(ts, &req->tx);
err_free:
	kfree(req);
	return rc;
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_init_requester);

struct obmf_icp_requester *
obmf_icp_channel_get_requester(struct obmf_icp_channel_device *chan)
{
	struct obmf_icp_requester *req;

	scoped_guard(spinlock_irqsave, &chan->icp->lock) {
		if (chan->state == OBMF_ICP_CHANNEL_DISABLED)
			return NULL;

		if (!chan->req)
			return NULL;

		req = chan->req;
		kref_get(&req->kref);
	}

	mutex_lock(&req->mutex);

	return req;
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_get_requester);

void obmf_icp_channel_put_requester(struct obmf_icp_requester *req)
{
	mutex_unlock(&req->mutex);
	kref_put(&req->kref, obmf_icp_requester_kref_release);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_put_requester);

/* len is total message length, including ICP header. returns a payload
 * pointer, of @payload_len bytes
 */
static void *obmf_icp_format_tx(struct obmf_icp_channel_device *chan,
				struct obmf_icp_tx *tx, u8 status_rq,
				size_t payload_len, u16 max_len)
{
	struct obmf_icp_msg_hdr *hdr;
	size_t len;

	if (payload_len > U16_MAX)
		return ERR_PTR(-EMSGSIZE);

	len = payload_len + sizeof(*hdr);

	if (len > sizeof(tx->buf) || len > max_len) {
		dev_err(&chan->dev,
			"tx too large: requested %zd, buf max %zd, chan max %d\n",
			len, sizeof(tx->buf), max_len);
		return ERR_PTR(-EMSGSIZE);
	}

	memset(tx->buf, 0, payload_len + sizeof(*hdr));
	hdr = (void *)tx->buf;

	hdr->channel = chan->idx;
	hdr->status_rq = status_rq;
	hdr->size = cpu_to_le16(payload_len);
	tx->len = payload_len + sizeof(*hdr);

	return tx->buf + sizeof(*hdr);
}

static bool obmf_icp_msg_size_valid(const void *buf, size_t len)
{
	const struct obmf_icp_msg_hdr *hdr = buf;

	return len == sizeof(*hdr) + le16_to_cpu(hdr->size);
}

/* returns a payload pointer, of len *lenp */
static void *obmf_icp_get_rx(struct obmf_icp_rx *rx, u8 *statusp, size_t *lenp)
{
	struct obmf_icp_msg_hdr *hdr = (void *)rx->buf;
	size_t len = rx->len;

	if (len < sizeof(*hdr)) {
		/* we will have checked for a valid message on receive,
		 * so the caller would not have completed the rx.
		 */
		pr_err("invalid length %zd, corrupt requester?\n", len);
		return ERR_PTR(-EIO);
	}

	if (lenp)
		*lenp = len - sizeof(*hdr);

	if (statusp)
		*statusp = FIELD_GET(OBMF_ICP_MSG_HDR_STATUS_FIELD,
				     hdr->status_rq);

	return rx->buf + sizeof(*hdr);
}

void *obmf_icp_format_request(struct obmf_icp_channel_device *chan,
			      struct obmf_icp_requester *req,
			      size_t payload_len)
{
	u8 status_rq = FIELD_PREP(OBMF_ICP_MSG_HDR_RQRESP_FIELD,
				  OBMF_ICP_MSG_HDR_RQRESP_VALUE_REQUEST);

	return obmf_icp_format_tx(chan, &req->tx, status_rq,
				  payload_len, chan->max_req_payload_size);
}
EXPORT_SYMBOL_GPL(obmf_icp_format_request);

void *obmf_icp_get_response(struct obmf_icp_requester *req,
			    u8 *statusp, size_t *lenp)
{
	return obmf_icp_get_rx(&req->rx, statusp, lenp);
}
EXPORT_SYMBOL_GPL(obmf_icp_get_response);

static struct obmf_icp_channel_device *
obmf_icp_channel_init(struct obmf_icp *icp, u8 idx)
{
	struct obmf_icp_channel_device *chan;

	chan = kzalloc_obj(*chan, GFP_KERNEL);
	if (!chan)
		return NULL;

	chan->icp = icp;
	chan->idx = idx;
	chan->dev.parent = &icp->dev;
	chan->dev.bus = &obmf_icp_bus_type;
	chan->dev.release = obmf_icp_channel_device_release;
	chan->state = OBMF_ICP_CHANNEL_DISABLED;
	init_rwsem(&chan->lock);
	dev_set_name(&chan->dev, "%d:%02x", icp->idx, idx);
	device_initialize(&chan->dev);

	return chan;
}

static void obmf_icp_responder_kref_release(struct kref *kref)
{
	struct obmf_icp_responder *rsp =
		container_of(kref, struct obmf_icp_responder, kref);

	kfree(rsp);
}

static int obmf_icp_responder_tx(struct obmf_icp *icp,
			  struct obmf_icp_responder *rsp)
{
	const unsigned long timeout = msecs_to_jiffies(OBMF_ICP_TIMEOUT_MS);
	struct obmf_icp_tx *tx = &rsp->tx;
	long ret;
	int rc;

	reinit_completion(&tx->completion);

	rc = icp->transport->ops->tx_submit(icp, tx);
	if (rc)
		return rc;

	ret = wait_for_completion_interruptible_timeout(&tx->completion,
							timeout);
	if (ret <= 0) {
		icp->transport->ops->tx_cancel(icp, tx);
		return ret ?: -ETIMEDOUT;
	}

	if (tx->status != 0) {
		dev_warn(&icp->dev, "tx status %d\n", tx->status);
		return tx->status;
	}

	return 0;
}

static void obmf_icp_responder_msg_work(struct work_struct *work)
{
	struct obmf_icp_responder *rsp = container_of(work,
						      struct obmf_icp_responder,
						      msg_work);
	struct obmf_icp_channel_device *chan = rsp->chan;
	int rc;

	/* we will only be contended here if we see multiple incoming
	 * requests for the same channel (a protocol violation), within the
	 * window where we had cleared in_use - otherwise the request would
	 * have been dropped in the early rx path.
	 *
	 * However, this ensures that invocations of msg_fn -> tx remain
	 * sequential, and that we are serialised against channel destruction.
	 */
	guard(mutex)(&rsp->mutex);

	if (rsp->active) {
		u8 status;

		rsp->tx.len = 0;

		status = rsp->msg_fn(chan, rsp);

		if (!status && !rsp->tx.len) {
			dev_warn(&chan->dev,
				"channel responder did not format a response?");
			status = OBMF_ICP_MSG_STS_CHAN_PERM_ERR;
			rsp->active = false;
		}

		if (status)
			obmf_icp_format_response_error(chan, rsp, status);
	} else {
		obmf_icp_format_response_error(chan, rsp,
					       OBMF_ICP_MSG_STS_CHAN_PERM_ERR);
	}

	/* We are done with the RX data; clear in_use for new incoming
	 * requests, which may arrive any time after transmitting the
	 * response.
	 */
	atomic_set_release(&rsp->in_use, false);

	rc = obmf_icp_responder_tx(chan->icp, rsp);
	if (rc)
		dev_warn(&chan->dev, "can't tx response %d\n", rc);

	kref_put(&rsp->kref, obmf_icp_responder_kref_release);
}

int obmf_icp_channel_init_responder(struct obmf_icp_channel_device *chan,
				    obmf_icp_responder_msg_fn msg_fn)
{
	struct obmf_icp_transport *ts = chan->icp->transport;
	struct obmf_icp_responder *rsp;
	int rc = 0;

	rsp = kmalloc_obj(*rsp, GFP_KERNEL);
	if (!rsp)
		return -ENOMEM;

	init_completion(&rsp->tx.completion);
	init_completion(&rsp->rx.completion);
	kref_init(&rsp->kref);
	mutex_init(&rsp->mutex);
	rsp->active = true;

	rsp->chan = chan;
	rsp->msg_fn = msg_fn;
	atomic_set_release(&rsp->in_use, false);
	INIT_WORK(&rsp->msg_work, obmf_icp_responder_msg_work);

	if (ts->ops->tx_init) {
		rc = ts->ops->tx_init(ts, &rsp->tx);
		if (rc) {
			dev_err(&chan->dev, "tx init failed: %d\n", rc);
			kfree(rsp);
			return rc;
		}
	}

	rsp->rx.chan = chan;

	scoped_guard(spinlock_irqsave, &chan->icp->lock) {
		if (chan->rsp)
			rc = -EBUSY;
		else
			chan->rsp = rsp;
	}

	if (rc) {
		dev_err(&chan->dev, "channel already has a responder\n");
		if (ts->ops->tx_fini)
			ts->ops->tx_fini(ts, &rsp->tx);
		kfree(rsp);
		return rc;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_init_responder);

/* len is total message length, including ICP header. returns a payload
 * pointer, of @payload_len bytes
 */
void *obmf_icp_format_response(struct obmf_icp_channel_device *chan,
			      struct obmf_icp_responder *rsp, u8 status,
			      size_t payload_len)
{
	u8 status_rq = FIELD_PREP(OBMF_ICP_MSG_HDR_STATUS_FIELD, status) |
		FIELD_PREP(OBMF_ICP_MSG_HDR_RQRESP_FIELD,
			   OBMF_ICP_MSG_HDR_RQRESP_VALUE_RESPONSE);

	return obmf_icp_format_tx(chan, &rsp->tx, status_rq,
				  payload_len, chan->max_resp_payload_size);
}
EXPORT_SYMBOL_GPL(obmf_icp_format_response);

void obmf_icp_format_response_error(struct obmf_icp_channel_device *chan,
				    struct obmf_icp_responder *rsp,
				    u8 status)
{
	/* format_response() is infallible with a zero payload length */
	obmf_icp_format_response(chan, rsp, status, 0);
}
EXPORT_SYMBOL_GPL(obmf_icp_format_response_error);

/* returns a payload pointer, of len *lenp */
void *obmf_icp_get_request(struct obmf_icp_responder *rsp,
			    u8 *statusp, size_t *lenp)
{
	return obmf_icp_get_rx(&rsp->rx, statusp, lenp);
}
EXPORT_SYMBOL_GPL(obmf_icp_get_request);

static void __obmf_icp_handle_rx(struct obmf_icp *icp, size_t len)
{
	struct obmf_icp_channel_device *chan;
	struct device *dev = &icp->dev;
	struct obmf_icp_msg *msg;
	u8 chan_idx;
	bool rq;

	msg = (struct obmf_icp_msg *)icp->in_buf;
	rq = FIELD_GET(OBMF_ICP_MSG_HDR_RQRESP_FIELD, msg->hdr.status_rq)
		== OBMF_ICP_MSG_HDR_RQRESP_VALUE_REQUEST;

	chan_idx = msg->hdr.channel;
	if (chan_idx >= icp->n_channels) {
		dev_err(dev, "RX for invalid channel %d\n", chan_idx);
		return;
	}

	chan = icp->channels[chan_idx];
	if (!chan) {
		dev_err(dev, "invalid rx for missing channel %d\n",
			chan_idx);
		return;
	}

	if (chan->state == OBMF_ICP_CHANNEL_DISABLED) {
		dev_err(dev, "invalid rx for disabled channel %d\n",
			chan_idx);
		return;
	}

	if (rq) {
		struct obmf_icp_responder *rsp = chan->rsp;

		if (!rsp) {
			dev_err(dev,
				"invalid request for non-responder channel %d\n",
				chan_idx);
			return;
		}

		if (!obmf_icp_msg_size_valid(msg, len)) {
			dev_err(dev,
				"request size %d does not match length %zd for channel %d\n",
				le16_to_cpu(msg->hdr.size), len, chan_idx);
			return;
		}

		if (atomic_cmpxchg(&rsp->in_use, false, true)) {
			dev_err(dev,
				"multiple incoming requests for responder channel %d\n",
				chan_idx);
			return;
		}

		rsp->rx.len = len;
		memcpy(rsp->rx.buf, icp->in_buf, rsp->rx.len);
		kref_get(&rsp->kref);
		// TODO: workqueue for icp?
		schedule_work(&rsp->msg_work);
	} else {
		struct obmf_icp_requester *req = chan->req;

		if (!req) {
			dev_err(dev,
				"invalid response for non-requester channel %d\n",
				chan_idx);
			return;
		}

		if (!req->rx.waiting) {
			dev_warn_ratelimited(dev,
					     "response with no request waiting on channel %d\n",
					     chan_idx);
			return;
		}

		req->rx.waiting = false;
		req->rx.len = len;
		memcpy(req->rx.buf, icp->in_buf, req->rx.len);
		complete(&req->rx.completion);
	}
}

static void obmf_icp_end_requests(struct obmf_icp *icp);

void obmf_icp_transport_rx_complete(struct obmf_icp *icp, int status,
				    size_t len)
{
	struct device *dev = &icp->dev;
	int rc;

	dev_dbg(dev, "%s: status %d len %zd\n", __func__, status, len);

	if (status) {
		obmf_icp_end_requests(icp);
		return;
	}

	if (len < sizeof(struct obmf_icp_msg)) {
		dev_err(dev, "short (%zd) receive?\n", len);
		goto resubmit;
	}

	scoped_guard(spinlock_irqsave, &icp->lock) {
		__obmf_icp_handle_rx(icp, len);
	}

resubmit:
	rc = icp->transport->ops->rx_submit(icp);
	if (rc) {
		dev_err(&icp->dev, "can't prepare for receive: %d\n", rc);
		// TODO: handling; aborting the current transaction is
		// not sufficient
	}
}
EXPORT_SYMBOL_GPL(obmf_icp_transport_rx_complete);

int obmf_icp_requester_txn(struct obmf_icp_channel_device *chan,
			   struct obmf_icp_requester *req)
{
	const unsigned long timeout = msecs_to_jiffies(OBMF_ICP_TIMEOUT_MS);
	struct obmf_icp_tx *tx = &req->tx;
	struct obmf_icp_rx *rx = &req->rx;
	struct obmf_icp *icp = chan->icp;
	long ret;
	int rc;

	if (WARN_ONCE(!mutex_is_locked(&req->mutex), "txn with req unlocked"))
		return -EINVAL;

	/* normal use: an enable or disable waits for this submit, and this
	 * request for an enable or disable in progress
	 */
	scoped_guard(rwsem_read, &chan->lock) {
		scoped_guard(spinlock_irqsave, &icp->lock) {
			if (icp->rx_status)
				return icp->rx_status;
			if (chan->state != OBMF_ICP_CHANNEL_ENABLED)
				return -ESHUTDOWN;
			reinit_completion(&rx->completion);
			rx->len = 0;
			rx->waiting = true;
		}
		reinit_completion(&tx->completion);

		rc = icp->transport->ops->tx_submit(icp, tx);
	}
	if (rc)
		goto err_stop_waiting;

	ret = wait_for_completion_interruptible_timeout(&tx->completion,
							timeout);
	if (ret <= 0) {
		icp->transport->ops->tx_cancel(icp, tx);
		rc = ret ?: -ETIMEDOUT;
		goto err_stop_waiting;
	}

	if (tx->status != 0) {
		dev_warn(&icp->dev, "tx status %d\n", tx->status);
		rc = tx->status;
		goto err_stop_waiting;
	}

	ret = wait_for_completion_interruptible_timeout(&rx->completion,
							timeout);

	scoped_guard(spinlock_irqsave, &icp->lock) {
		rx->waiting = false;
		/* a response taken before reception ended is still this one's */
		if (rx->len)
			rc = 0;
		else if (rx->status)
			rc = rx->status;
		else if (ret > 0)
			rc = -ESHUTDOWN;
		else
			rc = ret ?: -ETIMEDOUT;
	}
	if (rc)
		return rc;

	if (!obmf_icp_msg_size_valid(rx->buf, rx->len)) {
		dev_warn(&chan->dev, "response size does not match length %zd\n",
			 rx->len);
		return -EPROTO;
	}

	return 0;

err_stop_waiting:
	scoped_guard(spinlock_irqsave, &icp->lock)
		rx->waiting = false;
	return rc;
}
EXPORT_SYMBOL_GPL(obmf_icp_requester_txn);

void obmf_icp_transport_tx_complete(struct obmf_icp *icp,
				    struct obmf_icp_tx *tx)
{
	complete(&tx->completion);
}
EXPORT_SYMBOL_GPL(obmf_icp_transport_tx_complete);

static int obmf_icp_channel_configure(struct obmf_icp *icp,
				      struct obmf_icp_channel_device *chan,
				      u32 cfg_ptr)
{
	struct obmf_icp_ch0_channel_common config;
	struct device *dev = &chan->dev;
	u8 idx = chan->idx;
	int rc;

	chan->cfg_ptr = cfg_ptr;

	/* read common channel header */
	rc = obmf_icp_mmio_short_read(icp->ch0, chan->cfg_ptr,
				      sizeof(config), &config);
	if (rc) {
		dev_warn(dev,
			 "discovery read (chan %d common) failed: %d\n",
			 idx, rc);
		return rc;
	}

	if (config.idx != idx) {
		dev_warn(dev, "invalid index (%d) for channel %d\n",
			 config.idx, idx);
		return -EINVAL;
	}

	if (config.type == OBMF_ICP_CHANNEL_TYPE_DISCOVERY) {
		dev_warn(dev,
			 "channel %d reports as discovery type, ignoring\n",
			 idx);
		return -EINVAL;
	}

	chan->type = config.type;
	chan->cfg_size = le32_to_cpu(config.config_size);

	chan->max_req_payload_size = le16_to_cpu(config.max_req_payload_size);
	chan->max_resp_payload_size = le16_to_cpu(config.max_resp_payload_size);
	if (chan->max_req_payload_size < 64 ||
	    chan->max_resp_payload_size < 64) {
		dev_warn(dev,
			 "invalid max req/resp sizes (%d/%d) for channel %02x",
			 chan->max_req_payload_size,
			 chan->max_resp_payload_size, idx);
		return -EINVAL;
	}

	dev_dbg(&chan->dev, "idx %d, type %x, cfg_ptr 0x%x, cfg_size 0x%x\n",
		chan->idx, chan->type, chan->cfg_ptr, chan->cfg_size);

	scoped_guard(spinlock_irqsave, &icp->lock) {
		icp->channels[idx] = chan;
	}

	rc = device_add(&chan->dev);
	if (rc) {
		dev_warn(dev,
			 "device_add failed for idx %d\n", idx);
		scoped_guard(spinlock_irqsave, &icp->lock) {
			icp->channels[idx] = NULL;
		}
		return rc;
	}

	return 0;
}

struct obmf_icp_ch0_regs {
	u8	ver_min;
	u8	ver_maj;
	__le16	vendor_id;
	__le16	device_id;
	u8	name[32];
	u8	n_chans;
	u8	config_status;
	__le32	vendor_config_offset;
} __packed;

static void obmf_icp_ch0_discover_one(struct obmf_icp *icp, u8 idx,
				      u32 cfg_addr)
{
	struct obmf_icp_channel_device *chan;
	struct device *dev = &icp->dev;
	int rc;

	chan = obmf_icp_channel_init(icp, idx);
	if (!chan) {
		dev_warn(dev, "channel 0x%02x init failed\n", idx);
		return;
	}

	rc = obmf_icp_channel_configure(icp, chan, cfg_addr);
	if (rc) {
		dev_warn(dev, "channel 0x%02x configuration failed\n", idx);
		put_device(&chan->dev);
		return;
	}
}

static int obmf_icp_ch0_discover(struct obmf_icp *icp)
{
	struct obmf_icp_channel_device **chans;
	struct device *dev = &icp->dev;
	struct obmf_icp_ch0_regs regs;
	u8 name[sizeof(regs.name)];
	/* a Short Read of 14 offsets fits channel 0's 64-byte minimum */
	__le32 chan_ptrs[14];
	unsigned int i;
	int rc;

	rc = obmf_icp_mmio_short_read(icp->ch0, 0, sizeof(regs), &regs);
	if (rc) {
		dev_warn(dev, "discovery read (header) failed: %d\n", rc);
		return rc;
	}

	memcpy(name, regs.name, sizeof(name));
	name[sizeof(name)-1] = '\0';

	dev_info(dev,
		 "ICP device: v:d %04x:%04x ver %d.%d, %s, %d channels\n",
		 le16_to_cpu(regs.vendor_id), le16_to_cpu(regs.device_id),
		 regs.ver_maj, regs.ver_min, name, regs.n_chans);

	chans = devm_kcalloc(dev, regs.n_chans + 1, sizeof(*chans), GFP_KERNEL);
	if (!chans)
		return -ENOMEM;

	scoped_guard(spinlock_irqsave, &icp->lock) {
		chans[0] = icp->channels[0];
		swap(icp->channels, chans);
		icp->n_channels = regs.n_chans + 1;
	}

	devm_kfree(dev, chans);

	for (i = 0; i < regs.n_chans; i++) {
		u8 idx = i + 1;
		u32 chan_ptr;

		if (!(i % ARRAY_SIZE(chan_ptrs))) {
			unsigned int n = min(ARRAY_SIZE(chan_ptrs),
					     regs.n_chans - i);
			u16 ptr = sizeof(regs) + i * sizeof(chan_ptr);

			rc = obmf_icp_mmio_short_read(icp->ch0, ptr,
						      n * sizeof(*chan_ptrs),
						      &chan_ptrs);
			if (rc) {
				dev_warn(dev,
					 "discovery read (chan ptrs %d) failed: %d\n",
					 i, rc);
				return rc;
			}
		}

		chan_ptr = le32_to_cpu(chan_ptrs[i % ARRAY_SIZE(chan_ptrs)]);

		if (!chan_ptr) {
			dev_warn(dev,
				 "discovery: chan %d reports unimplemented",
				 idx);
			continue;
		}

		obmf_icp_ch0_discover_one(icp, idx, chan_ptr);
	}

	/* a channel's read that failed because reception ended fails
	 * discovery; a channel the device describes badly is left out
	 */
	scoped_guard(spinlock_irqsave, &icp->lock)
		rc = icp->rx_status;
	return rc;
}

/* channel configuration access */
int obmf_icp_channel_config_read(struct obmf_icp_channel_device *chan,
				 u32 addr, u16 size, void *data)
{
	struct obmf_icp *icp = chan->icp;
	u32 offset;
	u64 end;

	end = sizeof(struct obmf_icp_ch0_channel_common) + (u64)chan->cfg_size;

	if (addr >= end || (u64)addr + size > end ||
	    (u64)chan->cfg_ptr + addr + size > SZ_4G)
		return -EINVAL;

	offset = chan->cfg_ptr + addr;

	return obmf_icp_mmio_short_read(icp->ch0, offset, size, data);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_config_read);

int obmf_icp_channel_config_write(struct obmf_icp_channel_device *chan,
				  u32 addr, u16 size, const void *data)
{
	struct obmf_icp *icp = chan->icp;
	u32 offset;
	u64 end;

	end = sizeof(struct obmf_icp_ch0_channel_common) + (u64)chan->cfg_size;
	if (addr >= end || (u64)addr + size > end ||
	    (u64)chan->cfg_ptr + addr + size > SZ_4G)
		return -EINVAL;

	offset = chan->cfg_ptr + addr;

	return obmf_icp_mmio_short_write(icp->ch0, offset, size, data);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_config_write);

static int obmf_icp_ch0_init(struct obmf_icp *icp)
{
	struct obmf_icp_channel_device *ch0;
	int rc;

	ch0 = obmf_icp_channel_init(icp, 0);
	if (!ch0) {
		dev_err(&icp->dev, "ch0 init failed\n");
		return -ENOMEM;
	}

	ch0->type = OBMF_ICP_CHANNEL_TYPE_DISCOVERY;
	ch0->cfg_ptr = 0;
	ch0->cfg_size = 0;
	ch0->state = OBMF_ICP_CHANNEL_ENABLED;
	/* spec-defined minimum of 64-byte transfers */
	ch0->max_req_payload_size = 64;
	ch0->max_resp_payload_size = 64;

	/* taken inside another channel's lock, for its CHANNEL_CONTROL write */
	lockdep_set_subclass(&ch0->lock, SINGLE_DEPTH_NESTING);
	lockdep_set_subclass(&ch0->req->mutex, SINGLE_DEPTH_NESTING);

	/* If the MMIO channel driver is even modified to be used standalone,
	 * we may want to consolidate the requester setup with the common probe
	 * path there.
	 */
	rc = obmf_icp_channel_init_requester(ch0);
	if (rc) {
		dev_err(&icp->dev, "ch0 init req failed: %d\n", rc);
		goto err_put_device;
	}

	scoped_guard(spinlock_irqsave, &icp->lock) {
		icp->channels[0] = ch0;
		icp->ch0 = ch0;
	}

	rc = device_add(&ch0->dev);
	if (rc) {
		dev_err(&icp->dev, "ch0 device_add failed: %d\n", rc);
		scoped_guard(spinlock_irqsave, &icp->lock) {
			icp->channels[0] = NULL;
			icp->ch0 = NULL;
		}
		goto err_put_device;
	}

	return 0;

err_put_device:
	put_device(&ch0->dev);
	return rc;
}

static DEFINE_IDA(obmf_icp_ida);

static void obmf_icp_remove_channels(struct obmf_icp *icp);

int obmf_icp_bus_register(struct obmf_icp *icp)
{
	struct device *dev = &icp->dev;
	int rc;

	device_initialize(dev);

	rc = -EINVAL;
	if (!icp->transport) {
		dev_err(dev, "no transport?\n");
		goto err_put;
	}

	if (!icp->transport->ops->rx_submit) {
		dev_err(dev, "no transport->rx_submit?\n");
		goto err_put;
	}

	/* a request's wait can end before its transmit does */
	if (!icp->transport->ops->tx_submit ||
	    !icp->transport->ops->tx_cancel) {
		dev_err(dev, "no transport->tx_submit or ->tx_cancel?\n");
		goto err_put;
	}

	icp->transport->icp = icp;

	spin_lock_init(&icp->lock);
	icp->rx_status = 0;

	rc = ida_alloc(&obmf_icp_ida, GFP_KERNEL);
	if (rc < 0)
		goto err_put;

	icp->idx = rc;

	dev_set_name(&icp->dev, "obmf-icp%u", icp->idx);

	/* initial channel configuration */
	icp->n_channels = 1;
	icp->channels = devm_kcalloc(dev, icp->n_channels,
				     sizeof(*icp->channels), GFP_KERNEL);
	if (!icp->channels) {
		rc = -ENOMEM;
		goto err_free_ida;
	}

	icp->in_buf = devm_kmalloc(dev, OBMF_ICP_MTU, GFP_KERNEL);
	if (!icp->in_buf) {
		rc = -ENOMEM;
		goto err_free_ida;
	}

	rc = device_add(dev);
	if (rc)
		goto err_free_ida;

	rc = icp->transport->ops->rx_submit(icp);
	if (rc) {
		dev_err(dev, "can't prepare for receive: %d\n", rc);
		goto err_del;
	}

	rc = obmf_icp_ch0_init(icp);
	if (rc) {
		dev_err(dev, "channel 0 init failed\n");
		goto err_cancel;
	}

	rc = obmf_icp_ch0_discover(icp);
	if (rc) {
		dev_err(dev, "channel discovery failed\n");
		goto err_remove;
	}

	return 0;

err_remove:
	obmf_icp_remove_channels(icp);
err_cancel:
	if (icp->transport->ops->rx_cancel)
		icp->transport->ops->rx_cancel(icp->transport);
err_del:
	device_del(dev);
err_free_ida:
	ida_free(&obmf_icp_ida, icp->idx);
err_put:
	put_device(dev);
	return rc;
}
EXPORT_SYMBOL_GPL(obmf_icp_bus_register);

static void obmf_icp_remove_channels(struct obmf_icp *icp)
{
	struct obmf_icp_channel_device *chan = NULL;
	int i;

	/* We walk backwards through the channels, to leave 0 to last;
	 * drivers will typically attempt a channel disable (via ch0 config
	 * write) during quiesce
	 */
	for (i = icp->n_channels - 1; i >= 0; i--) {
		chan = NULL;

		scoped_guard(spinlock_irqsave, &icp->lock) {
			swap(chan, icp->channels[i]);
			if (i == 0)
				icp->ch0 = NULL;
		}

		if (!chan)
			continue;

		device_unregister(&chan->dev);
	}
}

/* No response can arrive once reception has stopped: end the requests
 * waiting for one, and fail any later request, on a requester made later
 * too.
 */
static void obmf_icp_end_requests(struct obmf_icp *icp)
{
	struct obmf_icp_requester *req;
	unsigned int i;

	guard(spinlock_irqsave)(&icp->lock);

	icp->rx_status = -ESHUTDOWN;

	for (i = 0; i < icp->n_channels; i++) {
		if (!icp->channels[i] || !icp->channels[i]->req)
			continue;

		req = icp->channels[i]->req;
		req->rx.status = -ESHUTDOWN;
		complete(&req->rx.completion);
	}
}

void obmf_icp_bus_unregister(struct obmf_icp *icp)
{
	struct obmf_icp_transport *ts = icp->transport;
	unsigned int idx = icp->idx;

	if (ts->ops->rx_cancel)
		ts->ops->rx_cancel(ts);

	obmf_icp_end_requests(icp);

	obmf_icp_remove_channels(icp);

	device_unregister(&icp->dev);
	ida_free(&obmf_icp_ida, idx);
}
EXPORT_SYMBOL_GPL(obmf_icp_bus_unregister);

static int __init obmf_icp_init(void)
{
	int rc;

	rc = bus_register(&obmf_icp_bus_type);
	if (rc)
		pr_err("obmf-icp bus-type registration failure: %d\n", rc);

	return rc;
}

static void obmf_icp_exit(void)
{
	bus_unregister(&obmf_icp_bus_type);
}

module_init(obmf_icp_init);
module_exit(obmf_icp_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Jeremy Kerr <jk@codeconstruct.com.au>");
MODULE_AUTHOR("Andrew Jeffery <andrew@codeconstruct.com.au>");
MODULE_DESCRIPTION("OBMF ICP");
