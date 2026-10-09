// SPDX-License-Identifier: GPL-2.0
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - Messaging Unit transport
 *
 * The engine is not memory mapped to the host. Everything the driver does
 * reaches the firmware through a Messaging Unit: control commands and request
 * descriptors are sent as messages, and request completion is reported on a
 * separate doorbell channel.
 *
 * Copyright 2026 NXP
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/mailbox_client.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>

#include "pfce_mu.h"

void pfce_mu_set_doorbell(struct pfce_mu_ctx *ctx, void (*doorbell)(void *data),
			  void *data)
{
	ctx->doorbell_data = data;
	ctx->doorbell = doorbell;
}

static void pfce_mu_rxdb_callback(struct mbox_client *cl, void *msg)
{
	struct pfce_mu_ctx *ctx = container_of(cl, struct pfce_mu_ctx, rxdb_cl);

	/*
	 * Runs in hard interrupt context. The doorbell carries no payload; it
	 * only says that the engine made progress, so hand straight over to the
	 * registered callback.
	 */
	if (ctx->doorbell)
		ctx->doorbell(ctx->doorbell_data);
}

static void pfce_unmap_mu_mem(void *ptr)
{
	iounmap((void __iomem *)ptr);
}

/*
 * Map the buffer region of the message unit this device is wired to. The
 * region is described by the mailbox node rather than by this one, because it
 * belongs to the message unit; the driver resolves it through the phandle it
 * already uses to request the channels.
 */
static int pfce_init_mu_mem(struct device *dev, struct pfce_mu_ctx *ctx)
{
	struct device_node *mu_np;
	struct resource res;
	void __iomem *ptr;
	int idx, ret;

	mu_np = of_parse_phandle(dev->of_node, "mboxes", 0);
	if (!mu_np)
		return dev_err_probe(dev, -EINVAL,
				     "no mailbox phandle to take the buffer region from\n");

	/*
	 * Resolved by name rather than by position: the region belongs to the
	 * message unit, so the order of that node's reg entries is not this
	 * driver's to rely on. Taking it by index would silently pick up a
	 * neighbouring window if the order ever changed.
	 */
	idx = of_property_match_string(mu_np, "reg-names", "mubuf");
	if (idx < 0) {
		of_node_put(mu_np);
		return dev_err_probe(dev, idx,
				     "mailbox node names no \"mubuf\" region\n");
	}

	ret = of_address_to_resource(mu_np, idx, &res);
	of_node_put(mu_np);
	if (ret)
		return dev_err_probe(dev, ret,
				     "mailbox node describes no buffer region\n");

	/*
	 * Descriptors are built in this region, so it has to hold a full batch
	 * of them as well as the identifier firmware publishes at the top.
	 */
	if (resource_size(&res) < PFCE_MU_BUF_MIN_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "buffer region %pR is smaller than %zu bytes\n",
				     &res, (size_t)PFCE_MU_BUF_MIN_SIZE);

	ptr = ioremap(res.start, resource_size(&res));
	if (!ptr)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to map buffer region %pR\n", &res);

	ret = devm_add_action_or_reset(dev, pfce_unmap_mu_mem, (void *)ptr);
	if (ret)
		return ret;

	ctx->msg_buf = ptr;

	dev_dbg(dev, "message unit buffer region %pR\n", &res);

	return 0;
}

int pfce_mu_init(struct device *dev, struct pfce_mu_ctx *ctx)
{
	int ret;

	ctx->dev = dev;

	ctx->rxdb_cl.dev = dev;
	ctx->rxdb_cl.rx_callback = pfce_mu_rxdb_callback;

	ctx->rxdb_chan = mbox_request_channel_byname(&ctx->rxdb_cl, "rxdb");
	if (IS_ERR(ctx->rxdb_chan))
		return dev_err_probe(dev, PTR_ERR(ctx->rxdb_chan),
				     "failed to request rxdb channel\n");

	/*
	 * Descriptors are built directly in the MU message buffer rather than
	 * being sent as messages, so keep a pointer to it.
	 */
	ret = pfce_init_mu_mem(dev, ctx);
	if (ret)
		goto err_free_rxdb;

	return 0;

err_free_rxdb:
	mbox_free_channel(ctx->rxdb_chan);

	return ret;
}

void pfce_mu_cleanup(struct pfce_mu_ctx *ctx)
{
	mbox_free_channel(ctx->rxdb_chan);
}
