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
#include <linux/spinlock.h>
#include <linux/usb.h>

#include "obmf-icp.h"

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

static int obmf_icp_channel_device_probe(struct device *dev)
{
	struct obmf_icp_channel_driver *chan_drv = to_obmf_icp_drv(dev->driver);
	struct obmf_icp_channel_device *chan_dev = to_obmf_icp_dev(dev);

	if (!chan_drv->probe)
		return 0;

	return chan_drv->probe(chan_dev);
}

static void obmf_icp_channel_device_remove(struct device *dev)
{
	struct obmf_icp_channel_driver *chan_drv = to_obmf_icp_drv(dev->driver);
	struct obmf_icp_channel_device *chan_dev = to_obmf_icp_dev(dev);

	if (chan_drv->remove)
		chan_drv->remove(chan_dev);

	obmf_icp_channel_disable(chan_dev);
}

static int __obmf_icp_channel_set_enable(struct obmf_icp_channel_device *chan,
					 bool enable)
{
	bool update;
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
		}
	}

	if (!update)
		return 0;

	/* todo: update remote device channel status via config write */
	rc = 0;

	if (enable) {
		scoped_guard(spinlock_irqsave, &chan->icp->lock)
			chan->state = rc ? OBMF_ICP_CHANNEL_DISABLED :
					   OBMF_ICP_CHANNEL_ENABLED;
	}

	return rc;
}

int obmf_icp_channel_enable(struct obmf_icp_channel_device *chan)
{
	return __obmf_icp_channel_set_enable(chan, true);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_enable);

void obmf_icp_channel_disable(struct obmf_icp_channel_device *chan)
{
	__obmf_icp_channel_set_enable(chan, false);
}
EXPORT_SYMBOL_GPL(obmf_icp_channel_disable);

static const struct bus_type obmf_icp_bus_type;

int obmf_icp_channel_driver_register(struct obmf_icp_channel_driver *drv)
{
	if (!drv)
		return -EINVAL;

	if (!drv->id_table)
		return -EINVAL;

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
		dev_err(dev,
			"responder not implemented, channel %d\n",
			chan_idx);
	} else {
		dev_err(dev,
			"requester not implemented, channel %d\n",
			chan_idx);
	}
}

void obmf_icp_transport_rx_complete(struct obmf_icp *icp, int status,
				    size_t len)
{
	struct device *dev = &icp->dev;
	int rc;

	dev_dbg(dev, "%s: status %d len %zd\n", __func__, status, len);

	if (status) {
		/* todo */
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

void obmf_icp_transport_tx_complete(struct obmf_icp *icp,
				    struct obmf_icp_tx *tx)
{
	complete(&tx->completion);
}
EXPORT_SYMBOL_GPL(obmf_icp_transport_tx_complete);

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

	/* taken inside another channel's lock, for its CHANNEL_CONTROL write */
	lockdep_set_subclass(&ch0->lock, SINGLE_DEPTH_NESTING);

	scoped_guard(spinlock_irqsave, &icp->lock) {
		icp->channels[0] = ch0;
		icp->ch0 = ch0;
	}

	rc = device_add(&ch0->dev);
	if (rc) {
		scoped_guard(spinlock_irqsave, &icp->lock) {
			icp->channels[0] = NULL;
			icp->ch0 = NULL;
		}
		dev_err(&icp->dev, "ch0 device_add failed: %d\n", rc);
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

	/* todo: discover channels */

	return 0;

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

void obmf_icp_bus_unregister(struct obmf_icp *icp)
{
	struct obmf_icp_transport *ts = icp->transport;
	unsigned int idx = icp->idx;

	if (ts->ops->rx_cancel)
		ts->ops->rx_cancel(ts);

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
