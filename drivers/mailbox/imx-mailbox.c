// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018 Pengutronix, Oleksij Rempel <o.rempel@pengutronix.de>
 * Copyright 2022 NXP, Peng Fan <peng.fan@nxp.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/firmware/imx/ipc.h>
#include <linux/firmware/imx/s4.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mailbox_controller.h>
#include <linux/mailbox/imx.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/workqueue.h>

#include "mailbox.h"

#define IMX_MU_CHANS		24
/* TX0/RX0/RXDB[0-3] */
#define IMX_MU_SCU_CHANS	6
/* TX0/RX0/RXDB0 */
#define IMX_MU_S4_CHANS		3
#define IMX_MU_CHAN_NAME_SIZE	32

#define IMX_MU_V2_PAR_OFF	0x4
#define IMX_MU_V2_TR_MASK	GENMASK(7, 0)
#define IMX_MU_V2_RR_MASK	GENMASK(15, 8)

#define IMX_MU_SECO_TX_TOUT (msecs_to_jiffies(3000))
#define IMX_MU_SECO_RX_TOUT (msecs_to_jiffies(3000))

/* Please not change TX & RX */
enum imx_mu_chan_type {
	IMX_MU_TYPE_TX		= 0, /* Tx */
	IMX_MU_TYPE_RX		= 1, /* Rx */
	IMX_MU_TYPE_TXDB	= 2, /* Tx doorbell */
	IMX_MU_TYPE_RXDB	= 3, /* Rx doorbell */
	IMX_MU_TYPE_RST		= 4, /* Reset */
	IMX_MU_TYPE_TXDB_V2	= 5, /* Tx doorbell with S/W ACK */
};

enum imx_mu_xcr {
	IMX_MU_CR,
	IMX_MU_GIER,
	IMX_MU_GCR,
	IMX_MU_TCR,
	IMX_MU_RCR,
	IMX_MU_xCR_MAX,
};

enum imx_mu_xsr {
	IMX_MU_SR,
	IMX_MU_GSR,
	IMX_MU_TSR,
	IMX_MU_RSR,
	IMX_MU_xSR_MAX,
};

struct imx_sc_rpc_msg_max {
	struct imx_sc_rpc_msg hdr;
	u32 data[30];
};

struct imx_s4_rpc_msg_max {
	struct imx_s4_rpc_msg hdr;
	u32 data[254];
};

struct imx_mu_con_priv {
	unsigned int		idx;
	char			irq_desc[IMX_MU_CHAN_NAME_SIZE];
	enum imx_mu_chan_type	type;
	struct mbox_chan	*chan;
	struct work_struct 	txdb_work;
	bool			shutdown;
};

struct imx_mu_priv {
	struct device		*dev;
	void __iomem		*base;
	void			*msg;
	spinlock_t		xcr_lock; /* control register lock */

	struct mbox_controller	mbox;
	struct mbox_chan	mbox_chans[IMX_MU_CHANS];

	struct imx_mu_con_priv  con_priv[IMX_MU_CHANS];
	const struct imx_mu_dcfg	*dcfg;
	struct clk		*clk;
	int			irq[IMX_MU_CHANS];
	bool			suspend;
	bool			side_b;

	u32			xcr[IMX_MU_xCR_MAX];
	u32			num_tr;
	u32			num_rr;

	/*
	 * Interrupt driven transfer, used when dcfg->irq_xfer is set, see
	 * imx_mu_xfer_tx(). xfer_lock protects the tx_* fields. The rx_*
	 * fields are only used by the RX interrupt handler, which the IRQ
	 * core never runs concurrently with itself, and by startup and
	 * shutdown while that interrupt is masked.
	 */
	spinlock_t		xfer_lock;
	call_single_data_t	tx_csd;		/* Runs the pump on tx_cpu */
	u32			*tx_msg;	/* Driver copy of the message */
	u32			tx_size;	/* Words in tx_msg */
	u32			tx_idx;		/* Next word to write */
	bool			tx_busy;	/* A message is being sent */
	int			tx_arm;		/* TR whose TIE is set, or -1 */
	int			tx_cpu;		/* CPU that writes every word */
	unsigned long		tx_start;	/* jiffies when the message was taken */
	u32			rx_size;	/* Words of the message being read, 0 if none */
	u32			rx_idx;		/* Next word to read */
	int			rx_arm;		/* RR whose RIE is set, or -1 */
	unsigned long		rx_start;	/* jiffies when the header was read */
};

/* A message the remote side takes longer than this to read is logged */
#define IMX_MU_XFER_SLOW_MS	5000

enum imx_mu_type {
	IMX_MU_V1,
	IMX_MU_V2 = BIT(1),
	IMX_MU_V2_S4 = BIT(15),
	IMX_MU_V2_IRQ = BIT(16),
	IMX_MU_IMX94_ELE = BIT(17),
	IMX_MU_V2_V2X = BIT(18),
};

struct imx_mu_dcfg {
	int (*tx)(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp, void *data);
	int (*rx)(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp);
	int (*rxdb)(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp);
	int (*init)(struct imx_mu_priv *priv);
	enum imx_mu_type type;
	u32	xTR;		/* Transmit Register0 */
	u32	xRR;		/* Receive Register0 */
	u32	xSR[IMX_MU_xSR_MAX];	/* Status Registers */
	u32	xCR[IMX_MU_xCR_MAX];	/* Control Registers */
	u32	xBUF;		/* MU Buffer Register */
	bool	skip_suspend_flag;
	/* TX and RX words are moved by interrupt, never by polling */
	bool	irq_xfer;
};

#define IMX_MU_xSR_GIPn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(28 + (3 - (x))))
#define IMX_MU_xSR_RFn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(24 + (3 - (x))))
#define IMX_MU_xSR_TEn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(20 + (3 - (x))))

/* General Purpose Interrupt Enable */
#define IMX_MU_xCR_GIEn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(28 + (3 - (x))))
/* Receive Interrupt Enable */
#define IMX_MU_xCR_RIEn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(24 + (3 - (x))))
/* Transmit Interrupt Enable */
#define IMX_MU_xCR_TIEn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(20 + (3 - (x))))
/* General Purpose Interrupt Request */
#define IMX_MU_xCR_GIRn(type, x) (type & IMX_MU_V2 ? BIT(x) : BIT(16 + (3 - (x))))
/* MU reset */
#define IMX_MU_xCR_RST(type)	(type & IMX_MU_V2 ? BIT(0) : BIT(5))
#define IMX_MU_xSR_RST(type)	(type & IMX_MU_V2 ? BIT(0) : BIT(7))


static struct imx_mu_priv *to_imx_mu_priv(struct mbox_controller *mbox)
{
	return container_of(mbox, struct imx_mu_priv, mbox);
}

static u32 imx_mu_read(struct imx_mu_priv *priv, u32 offs)
{
	return ioread32(priv->base + offs);
}

uint8_t *get_mu_buf(struct mbox_chan *chan)
{
	uint8_t *addr;
	struct imx_mu_priv *priv = to_imx_mu_priv(chan->mbox);

	addr = priv->base + priv->dcfg->xBUF;
	return addr;
}
EXPORT_SYMBOL(get_mu_buf);

static void imx_mu_write(struct imx_mu_priv *priv, u32 val, u32 offs)
{
	iowrite32(val, priv->base + offs);
}

static int imx_mu_tx_waiting_write(struct imx_mu_priv *priv, u32 val, u32 idx)
{
	u64 timeout_time = get_jiffies_64() + IMX_MU_SECO_TX_TOUT;
	u32 status;
	u32 can_write;

	dev_dbg(priv->dev, "Trying to write %.8x to idx %d\n", val, idx);

	do {
		status = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_TSR]);
		can_write = status & IMX_MU_xSR_TEn(priv->dcfg->type, idx % 4);
	} while (!can_write && time_is_after_jiffies64(timeout_time));

	if (!can_write) {
		dev_err(priv->dev, "timeout trying to write %.8x at %d(%.8x)\n",
			val, idx, status);
		return -ETIME;
	}

	imx_mu_write(priv, val, priv->dcfg->xTR + (idx % 4) * 4);

	return 0;
}

static int imx_mu_rx_waiting_read(struct imx_mu_priv *priv, u32 *val, u32 idx)
{
	u64 timeout_time = get_jiffies_64() + IMX_MU_SECO_RX_TOUT;
	u32 status;
	u32 can_read;

	dev_dbg(priv->dev, "Trying to read from idx %d\n", idx);

	do {
		status = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_RSR]);
		can_read = status & IMX_MU_xSR_RFn(priv->dcfg->type, idx % 4);
	} while (!can_read && time_is_after_jiffies64(timeout_time));

	if (!can_read) {
		dev_err(priv->dev, "timeout trying to read idx %d (%.8x)\n",
			idx, status);
		return -ETIME;
	}

	*val = imx_mu_read(priv, priv->dcfg->xRR + (idx % 4) * 4);
	dev_dbg(priv->dev, "Read %.8x\n", *val);

	return 0;
}

static u32 imx_mu_xcr_rmw(struct imx_mu_priv *priv, enum imx_mu_xcr type, u32 set, u32 clr)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&priv->xcr_lock, flags);
	val = imx_mu_read(priv, priv->dcfg->xCR[type]);
	val &= ~clr;
	val |= set;
	imx_mu_write(priv, val, priv->dcfg->xCR[type]);
	spin_unlock_irqrestore(&priv->xcr_lock, flags);

	return val;
}

static void imx_mu_xcr_clr_shut(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp,
				enum imx_mu_xcr type, u32 clr)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&priv->xcr_lock, flags);
	cp->shutdown = true;

	val = imx_mu_read(priv, priv->dcfg->xCR[type]);
	val &= ~clr;
	imx_mu_write(priv, val, priv->dcfg->xCR[type]);
	spin_unlock_irqrestore(&priv->xcr_lock, flags);
}

static void imx_mu_xcr_set_act(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp,
			       enum imx_mu_xcr type, u32 set)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&priv->xcr_lock, flags);
	if (!cp->shutdown) {
		val = imx_mu_read(priv, priv->dcfg->xCR[type]);
		val |= set;
		imx_mu_write(priv, val, priv->dcfg->xCR[type]);
	}
	spin_unlock_irqrestore(&priv->xcr_lock, flags);
}

/*
 * Clear @clr and set @set in control register @type. @set is skipped once the
 * channel has been shut down, so that an interrupt handler racing with
 * imx_mu_shutdown() cannot re-enable an interrupt that shutdown disabled.
 */
static void imx_mu_xcr_move(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp,
			    enum imx_mu_xcr type, u32 set, u32 clr)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&priv->xcr_lock, flags);
	val = imx_mu_read(priv, priv->dcfg->xCR[type]);
	val &= ~clr;
	if (!cp->shutdown)
		val |= set;
	imx_mu_write(priv, val, priv->dcfg->xCR[type]);
	spin_unlock_irqrestore(&priv->xcr_lock, flags);
}

static int imx_mu_generic_tx(struct imx_mu_priv *priv,
			     struct imx_mu_con_priv *cp,
			     void *data)
{
	u32 *arg = data;
	u32 val;
	int ret, count;

	switch (cp->type) {
	case IMX_MU_TYPE_TX:
		imx_mu_write(priv, *arg, priv->dcfg->xTR + cp->idx * 4);
		imx_mu_xcr_rmw(priv, IMX_MU_TCR, IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx), 0);
		break;
	case IMX_MU_TYPE_TXDB:
		imx_mu_xcr_rmw(priv, IMX_MU_GCR, IMX_MU_xCR_GIRn(priv->dcfg->type, cp->idx), 0);
		queue_work(system_bh_wq, &cp->txdb_work);
		break;
	case IMX_MU_TYPE_TXDB_V2:
		imx_mu_write(priv, IMX_MU_xCR_GIRn(priv->dcfg->type, cp->idx),
			     priv->dcfg->xCR[IMX_MU_GCR]);
		ret = -ETIMEDOUT;
		count = 0;
		while (ret && (count < 10)) {
			ret =
			readl_poll_timeout(priv->base + priv->dcfg->xCR[IMX_MU_GCR], val,
					   !(val & IMX_MU_xCR_GIRn(priv->dcfg->type, cp->idx)),
					   0, 10000);

			if (ret) {
				dev_warn_ratelimited(priv->dev,
						     "channel type: %d timeout, %d times, retry\n",
						     cp->type, ++count);
			}
		}
		break;
	default:
		dev_warn_ratelimited(priv->dev, "Send data on wrong channel type: %d\n", cp->type);
		return -EINVAL;
	}

	return 0;
}

static int imx_mu_generic_rx(struct imx_mu_priv *priv,
			     struct imx_mu_con_priv *cp)
{
	u32 dat;

	dat = imx_mu_read(priv, priv->dcfg->xRR + (cp->idx) * 4);
	mbox_chan_received_data(cp->chan, (void *)&dat);

	return 0;
}

static int imx_mu_generic_rxdb(struct imx_mu_priv *priv,
			       struct imx_mu_con_priv *cp)
{
	imx_mu_write(priv, IMX_MU_xSR_GIPn(priv->dcfg->type, cp->idx),
		     priv->dcfg->xSR[IMX_MU_GSR]);
	mbox_chan_received_data(cp->chan, NULL);

	return 0;
}

static int imx_mu_specific_tx(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp, void *data)
{
	u32 *arg = data;
	u32 num_tr = priv->num_tr;
	int i, ret;
	u32 xsr;
	u32 size, max_size;

	if (priv->dcfg->type & IMX_MU_V2_S4) {
		size = ((struct imx_s4_rpc_msg_max *)data)->hdr.size;
		max_size = sizeof(struct imx_s4_rpc_msg_max);
		if (priv->dcfg->type & IMX_MU_V2_V2X)
			num_tr = 4;
	} else {
		size = ((struct imx_sc_rpc_msg_max *)data)->hdr.size;
		max_size = sizeof(struct imx_sc_rpc_msg_max);
	}

	switch (cp->type) {
	case IMX_MU_TYPE_TX:
		/*
		 * msg->hdr.size specifies the number of u32 words while
		 * sizeof yields bytes.
		 */

		if (size > max_size / 4) {
			/*
			 * The real message size can be different to
			 * struct imx_sc_rpc_msg_max/imx_s4_rpc_msg_max size
			 */
			dev_err(priv->dev, "Maximal message size (%u bytes) exceeded on TX; got: %i bytes\n", max_size, size << 2);
			return -EINVAL;
		}

		for (i = 0; i < num_tr && i < size; i++)
			imx_mu_write(priv, *arg++, priv->dcfg->xTR + (i % num_tr) * 4);
		for (; i < size; i++) {
			ret = readl_poll_timeout(priv->base + priv->dcfg->xSR[IMX_MU_TSR],
						 xsr,
						 xsr & IMX_MU_xSR_TEn(priv->dcfg->type, i % num_tr),
						 0, 5 * USEC_PER_SEC);
			if (ret) {
				dev_err(priv->dev, "Send data index: %d timeout\n", i);
				return ret;
			}
			imx_mu_write(priv, *arg++, priv->dcfg->xTR + (i % num_tr) * 4);
		}

		imx_mu_xcr_rmw(priv, IMX_MU_TCR, IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx), 0);
		break;
	default:
		dev_warn_ratelimited(priv->dev, "Send data on wrong channel type: %d\n", cp->type);
		return -EINVAL;
	}

	return 0;
}

static int imx_mu_specific_rx(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp)
{
	u32 *data;
	int i, ret;
	u32 xsr;
	u32 size, max_size;
	u32 num_rr = priv->num_rr;

	data = (u32 *)priv->msg;

	imx_mu_xcr_rmw(priv, IMX_MU_RCR, 0, IMX_MU_xCR_RIEn(priv->dcfg->type, 0));
	*data++ = imx_mu_read(priv, priv->dcfg->xRR);

	if (priv->dcfg->type & IMX_MU_V2_S4) {
		size = ((struct imx_s4_rpc_msg_max *)priv->msg)->hdr.size;
		max_size = sizeof(struct imx_s4_rpc_msg_max);
	} else {
		size = ((struct imx_sc_rpc_msg_max *)priv->msg)->hdr.size;
		max_size = sizeof(struct imx_sc_rpc_msg_max);
	}

	if (size > max_size / 4) {
		dev_err(priv->dev, "Maximal message size (%u bytes) exceeded on RX; got: %i bytes\n", max_size, size << 2);
		return -EINVAL;
	}

	for (i = 1; i < size; i++) {
		ret = readl_poll_timeout(priv->base + priv->dcfg->xSR[IMX_MU_RSR], xsr,
					 xsr & IMX_MU_xSR_RFn(priv->dcfg->type, i % num_rr), 0,
					 5 * USEC_PER_SEC);
		if (ret) {
			dev_err(priv->dev, "timeout read idx %d\n", i);
			return ret;
		}
		*data++ = imx_mu_read(priv, priv->dcfg->xRR + (i % num_rr) * 4);
	}

	imx_mu_xcr_set_act(priv, cp, IMX_MU_RCR, IMX_MU_xCR_RIEn(priv->dcfg->type, 0));
	mbox_chan_received_data(cp->chan, (void *)priv->msg);

	return 0;
}

/*
 * Interrupt driven transfer, for MUs whose remote side can leave the
 * registers unread for minutes.
 *
 * The EdgeLock Enclave firmware runs on a single core and serves its MUs in
 * turn: once it starts on a command from one MU, it does not read any other MU
 * until that command is done. A long command from another MU, such as an
 * RSA-4096 operation that OP-TEE issues and that takes about 240 s, leaves the
 * Linux MU unread for that whole time, and longer if more such commands are
 * queued ahead of it. No timeout can be picked that a working ELE never
 * exceeds.
 *
 * A message longer than the MU has transmit registers therefore cannot always
 * be written in one go, and a response can arrive in pieces. Polling for the
 * registers, as imx_mu_specific_tx() and imx_mu_specific_rx() do, holds a CPU
 * with interrupts off, or inside the MU interrupt handler, for that long.
 * Giving up after a timeout is worse: the words already written stay in the
 * MU, the ELE takes the next message as the rest of the previous one, and
 * Linux and the ELE stay out of step until reboot.
 *
 * Instead, write or read the registers that are ready and let the MU tell us
 * when the next one is: the TX interrupt of the transmit register that is to
 * take the next word, the RX interrupt of the receive register that is to
 * hold it. No CPU waits for the ELE, and this driver has no timeout: a message
 * that has been started is always finished. How long to wait for a response
 * is up to the client.
 *
 * The ELE checks that all words of a message come from the same bus master,
 * and on i.MX9 each Cortex-A core is a separate one. So every word is written
 * on tx_cpu, the CPU that started the message: from the TX interrupt when it
 * runs there, otherwise from an IPI sent to that CPU. A work item cannot be
 * used for this: queue_work_on() runs a work item that is still executing
 * on the CPU it is executing on, not on the CPU asked for.
 *
 * The message is copied to tx_msg when it is taken, and TX done is reported
 * once the ELE has read the register that holds the last word.
 */

static u32 imx_mu_xfer_tie_mask(struct imx_mu_priv *priv)
{
	u32 mask = 0;
	int i;

	for (i = 0; i < priv->num_tr; i++)
		mask |= IMX_MU_xCR_TIEn(priv->dcfg->type, i);

	return mask;
}

static u32 imx_mu_xfer_rie_mask(struct imx_mu_priv *priv)
{
	u32 mask = 0;
	int i;

	for (i = 0; i < priv->num_rr; i++)
		mask |= IMX_MU_xCR_RIEn(priv->dcfg->type, i);

	return mask;
}

/* Move the TX interrupt to transmit register @r, or turn it off if @r < 0. */
static void imx_mu_xfer_tx_arm(struct imx_mu_priv *priv,
			       struct imx_mu_con_priv *cp, int r)
{
	u32 type = priv->dcfg->type;
	u32 set = 0, clr = 0;

	lockdep_assert_held(&priv->xfer_lock);

	if (priv->tx_arm == r)
		return;
	if (priv->tx_arm >= 0)
		clr = IMX_MU_xCR_TIEn(type, priv->tx_arm);
	if (r >= 0)
		set = IMX_MU_xCR_TIEn(type, r);
	priv->tx_arm = r;
	imx_mu_xcr_move(priv, cp, IMX_MU_TCR, set, clr);
}

/*
 * Write every word whose transmit register is empty. Then arm the TX
 * interrupt for the register that is to take the next word or, once every
 * word has been written, for the register that holds the last one. If that
 * register is already empty, the interrupt fires at once.
 *
 * Called with xfer_lock held, on tx_cpu.
 */
static void imx_mu_xfer_tx_pump(struct imx_mu_priv *priv,
				struct imx_mu_con_priv *cp)
{
	u32 type = priv->dcfg->type;
	u32 tsr, r;

	lockdep_assert_held(&priv->xfer_lock);

	if (!priv->tx_busy)
		return;

	tsr = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_TSR]);
	while (priv->tx_idx < priv->tx_size) {
		r = priv->tx_idx % priv->num_tr;
		if (!(tsr & IMX_MU_xSR_TEn(type, r))) {
			tsr = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_TSR]);
			if (!(tsr & IMX_MU_xSR_TEn(type, r)))
				break;
		}
		imx_mu_write(priv, priv->tx_msg[priv->tx_idx],
			     priv->dcfg->xTR + r * 4);
		priv->tx_idx++;
		/* The register just written is no longer empty */
		tsr &= ~IMX_MU_xSR_TEn(type, r);
	}

	if (priv->tx_idx < priv->tx_size)
		r = priv->tx_idx % priv->num_tr;
	else
		r = (priv->tx_size - 1) % priv->num_tr;

	imx_mu_xfer_tx_arm(priv, cp, r);
}

/*
 * IPI handler, hard interrupt context on the CPU the IPI was sent to.
 *
 * An IPI sent for an earlier message can still be in flight when the next
 * message is taken on another CPU. If this is not tx_cpu, write nothing:
 * re-arm the TX interrupt instead, so that its handler sends a new IPI to
 * the right CPU.
 */
static void imx_mu_xfer_tx_ipi(void *data)
{
	struct imx_mu_priv *priv = data;
	struct imx_mu_con_priv *cp = &priv->con_priv[IMX_MU_TYPE_TX];
	unsigned long flags;

	spin_lock_irqsave(&priv->xfer_lock, flags);
	if (priv->tx_busy && priv->tx_idx < priv->tx_size) {
		if (smp_processor_id() == priv->tx_cpu)
			imx_mu_xfer_tx_pump(priv, cp);
		else
			imx_mu_xfer_tx_arm(priv, cp, priv->tx_idx % priv->num_tr);
	}
	spin_unlock_irqrestore(&priv->xfer_lock, flags);
}

/* Called with xfer_lock held, from the TX interrupt, not on tx_cpu. */
static void imx_mu_xfer_tx_kick(struct imx_mu_priv *priv,
				struct imx_mu_con_priv *cp)
{
	int ret;

	ret = smp_call_function_single_async(priv->tx_cpu, &priv->tx_csd);
	if (!ret || ret == -EBUSY)
		/* -EBUSY: the IPI in flight re-arms or writes when it runs */
		return;

	/*
	 * tx_cpu has gone offline in the middle of a message. The ELE will
	 * reject the message, but it must still be finished, or what was
	 * written so far stays in the MU and is taken as the start of the
	 * next message.
	 */
	dev_warn(priv->dev,
		 "MU TX of message 0x%08x moved off CPU%d, remote side may reject it\n",
		 priv->tx_msg[0], priv->tx_cpu);
	priv->tx_cpu = smp_processor_id();
	imx_mu_xfer_tx_pump(priv, cp);
}

static int imx_mu_xfer_tx(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp,
			  void *data)
{
	u32 size = ((struct imx_s4_rpc_msg *)data)->size;
	unsigned long flags;

	if (cp->type != IMX_MU_TYPE_TX) {
		dev_warn_ratelimited(priv->dev, "Send data on wrong channel type: %d\n", cp->type);
		return -EINVAL;
	}

	/* hdr.size is in u32 words */
	if (!size || size > sizeof(struct imx_s4_rpc_msg_max) / 4) {
		dev_err(priv->dev, "Invalid message size on TX: %u words\n", size);
		return -EINVAL;
	}

	spin_lock_irqsave(&priv->xfer_lock, flags);
	if (priv->tx_busy) {
		/* Cannot happen: the mailbox core sends one message at a time */
		spin_unlock_irqrestore(&priv->xfer_lock, flags);
		return -EBUSY;
	}

	memcpy(priv->tx_msg, data, size * 4);
	priv->tx_size = size;
	priv->tx_idx = 0;
	priv->tx_busy = true;
	priv->tx_start = jiffies;
	/* The mailbox core calls us under a spinlock, so this is stable */
	priv->tx_cpu = smp_processor_id();
	imx_mu_xfer_tx_pump(priv, cp);
	spin_unlock_irqrestore(&priv->xfer_lock, flags);

	return 0;
}

static irqreturn_t imx_mu_xfer_tx_isr(struct imx_mu_priv *priv,
				      struct imx_mu_con_priv *cp)
{
	u32 type = priv->dcfg->type;
	bool done = false;
	unsigned int ms = 0;
	unsigned long flags;
	u32 tsr, tcr, hdr = 0;

	spin_lock_irqsave(&priv->xfer_lock, flags);
	if (!priv->tx_busy || priv->tx_arm < 0)
		goto none;

	tcr = imx_mu_read(priv, priv->dcfg->xCR[IMX_MU_TCR]);
	tsr = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_TSR]);
	if (!(tsr & IMX_MU_xSR_TEn(type, priv->tx_arm)) ||
	    !(tcr & IMX_MU_xCR_TIEn(type, priv->tx_arm)))
		goto none;

	/* Level triggered: turn it off before leaving the handler */
	imx_mu_xfer_tx_arm(priv, cp, -1);

	if (priv->tx_idx == priv->tx_size) {
		/* The ELE has read the register that holds the last word */
		priv->tx_busy = false;
		done = true;
		hdr = priv->tx_msg[0];
		ms = jiffies_to_msecs(jiffies - priv->tx_start);
	} else if (smp_processor_id() == priv->tx_cpu) {
		imx_mu_xfer_tx_pump(priv, cp);
	} else {
		imx_mu_xfer_tx_kick(priv, cp);
	}
	spin_unlock_irqrestore(&priv->xfer_lock, flags);

	if (done) {
		if (ms >= IMX_MU_XFER_SLOW_MS)
			dev_info_ratelimited(priv->dev,
					     "MU TX of message 0x%08x took %u ms, remote side busy\n",
					     hdr, ms);
		/* Not under xfer_lock: this can send the next message */
		mbox_chan_txdone(cp->chan, 0);
	}

	if (priv->suspend)
		pm_system_irq_wakeup(priv->irq[0]);

	return IRQ_HANDLED;

none:
	spin_unlock_irqrestore(&priv->xfer_lock, flags);
	return IRQ_NONE;
}

/* Move the RX interrupt to receive register @r. */
static void imx_mu_xfer_rx_arm(struct imx_mu_priv *priv,
			       struct imx_mu_con_priv *cp, int r)
{
	u32 type = priv->dcfg->type;
	u32 clr = 0;

	if (priv->rx_arm == r)
		return;
	if (priv->rx_arm >= 0)
		clr = IMX_MU_xCR_RIEn(type, priv->rx_arm);
	priv->rx_arm = r;
	imx_mu_xcr_move(priv, cp, IMX_MU_RCR, IMX_MU_xCR_RIEn(type, r), clr);
}

static irqreturn_t imx_mu_xfer_rx_isr(struct imx_mu_priv *priv,
				      struct imx_mu_con_priv *cp)
{
	u32 type = priv->dcfg->type;
	u32 *data = priv->msg;
	u32 rsr, rcr, size, r;
	unsigned int ms;

	if (priv->rx_arm < 0)
		return IRQ_NONE;

	rcr = imx_mu_read(priv, priv->dcfg->xCR[IMX_MU_RCR]);
	rsr = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_RSR]);
	if (!(rsr & IMX_MU_xSR_RFn(type, priv->rx_arm)) ||
	    !(rcr & IMX_MU_xCR_RIEn(type, priv->rx_arm)))
		return IRQ_NONE;

	if (!priv->rx_size) {
		/* A new message: its header is in RR0 */
		data[0] = imx_mu_read(priv, priv->dcfg->xRR);
		size = ((struct imx_s4_rpc_msg *)data)->size;
		/*
		 * The size field is 8 bits and the buffer takes 255 words,
		 * so only a zero size is invalid. Deliver the header alone.
		 */
		priv->rx_size = max(size, 1U);
		priv->rx_idx = 1;
		priv->rx_start = jiffies;
		rsr &= ~IMX_MU_xSR_RFn(type, 0);
	}

	while (priv->rx_idx < priv->rx_size) {
		r = priv->rx_idx % priv->num_rr;
		if (!(rsr & IMX_MU_xSR_RFn(type, r))) {
			rsr = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_RSR]);
			if (!(rsr & IMX_MU_xSR_RFn(type, r)))
				break;
		}
		data[priv->rx_idx++] = imx_mu_read(priv, priv->dcfg->xRR + r * 4);
		rsr &= ~IMX_MU_xSR_RFn(type, r);
	}

	if (priv->rx_idx < priv->rx_size) {
		/* Wait for the register that is to hold the next word */
		imx_mu_xfer_rx_arm(priv, cp, priv->rx_idx % priv->num_rr);
		goto out;
	}

	ms = jiffies_to_msecs(jiffies - priv->rx_start);
	priv->rx_size = 0;
	/* Back to waiting for the header of the next message */
	imx_mu_xfer_rx_arm(priv, cp, 0);

	if (ms >= IMX_MU_XFER_SLOW_MS)
		dev_info_ratelimited(priv->dev,
				     "MU RX of message 0x%08x took %u ms, remote side busy\n",
				     data[0], ms);
	mbox_chan_received_data(cp->chan, priv->msg);

out:
	if (priv->suspend)
		pm_system_irq_wakeup(priv->irq[0]);

	return IRQ_HANDLED;
}

static int imx_mu_cm0p_tx(struct imx_mu_priv *priv,
			  struct imx_mu_con_priv *cp,
			  void *data)
{
	u32 *arg = data;
	int i;
	u32 num_tr = 4;

	if (cp->type != IMX_MU_TYPE_TX) {
		dev_warn_ratelimited(priv->dev,
				     "Send data on wrong channel type: %d\n",
				     cp->type);
		return -EINVAL;
	}

	for (i = 0; i < num_tr; i++)
		imx_mu_write(priv, *arg++, priv->dcfg->xTR + i * 4);

	imx_mu_xcr_rmw(priv,
		       IMX_MU_TCR,
		       IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx),
		       0);

	return 0;
}

static int imx_mu_cm0p_rx(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp)
{
	u32 num_tr = 4;
	u32 rsr, xsr;
	int ret = 0;
	u32 *data;
	int i;

	data = (u32 *)priv->msg;
	rsr = priv->dcfg->xSR[IMX_MU_RSR];

	for (i = 0; i < num_tr; i++) {
		ret = readl_poll_timeout(priv->base + rsr, xsr,
					 xsr & IMX_MU_xSR_RFn(priv->dcfg->type, i), 0,
					 5 * USEC_PER_SEC);
		if (ret) {
			dev_err(priv->dev, "timeout read idx %d\n", i);
			return ret;
		}

		*data++ = imx_mu_read(priv, priv->dcfg->xRR + i * 4);
	}

	imx_mu_xcr_rmw(priv,
		       IMX_MU_RCR,
		       IMX_MU_xCR_RIEn(priv->dcfg->type, cp->idx),
		       0);

	mbox_chan_received_data(cp->chan, (void *)priv->msg);

	return 0;
}

static int imx_mu_seco_tx(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp,
			  void *data)
{
	struct imx_sc_rpc_msg_max *msg = data;
	u32 *arg = data;
	u32 byte_size;
	int err;
	int i;

	dev_dbg(priv->dev, "Sending message\n");

	switch (cp->type) {
	case IMX_MU_TYPE_TXDB:
		byte_size = msg->hdr.size * sizeof(u32);
		if (byte_size > sizeof(*msg)) {
			/*
			 * The real message size can be different to
			 * struct imx_sc_rpc_msg_max size
			 */
			dev_err(priv->dev,
				"Exceed max msg size (%zu) on TX, got: %i\n",
				sizeof(*msg), byte_size);
			return -EINVAL;
		}

		print_hex_dump_debug("from client ", DUMP_PREFIX_OFFSET, 4, 4,
				     data, byte_size, false);

		/* Send first word */
		dev_dbg(priv->dev, "Sending header\n");
		imx_mu_write(priv, *arg++, priv->dcfg->xTR);

		/* Send signaling */
		dev_dbg(priv->dev, "Sending signaling\n");
		imx_mu_xcr_rmw(priv, IMX_MU_GCR,
			       IMX_MU_xCR_GIRn(priv->dcfg->type, cp->idx), 0);

		/* Send words to fill the mailbox */
		for (i = 1; i < 4 && i < msg->hdr.size; i++) {
			dev_dbg(priv->dev, "Sending word %d\n", i);
			imx_mu_write(priv, *arg++,
				     priv->dcfg->xTR + (i % 4) * 4);
		}

		/* Send rest of message waiting for remote read */
		for (; i < msg->hdr.size; i++) {
			dev_dbg(priv->dev, "Sending word %d\n", i);
			err = imx_mu_tx_waiting_write(priv, *arg++, i);
			if (err) {
				dev_err(priv->dev, "Timeout tx %d\n", i);
				return err;
			}
		}

		/* Simulate hack for mbox framework */
		queue_work(system_bh_wq, &cp->txdb_work);

		break;
	default:
		dev_warn_ratelimited(priv->dev,
				     "Send data on wrong channel type: %d\n",
				     cp->type);
		return -EINVAL;
	}

	return 0;
}

static int imx_mu_seco_rxdb(struct imx_mu_priv *priv, struct imx_mu_con_priv *cp)
{
	struct imx_sc_rpc_msg_max msg;
	u32 *data = (u32 *)&msg;
	u32 byte_size;
	int err = 0;
	int i;

	dev_dbg(priv->dev, "Receiving message\n");

	/* Read header */
	dev_dbg(priv->dev, "Receiving header\n");
	*data++ = imx_mu_read(priv, priv->dcfg->xRR);
	byte_size = msg.hdr.size * sizeof(u32);
	if (byte_size > sizeof(msg)) {
		dev_err(priv->dev, "Exceed max msg size (%zu) on RX, got: %i\n",
			sizeof(msg), byte_size);
		err = -EINVAL;
		goto error;
	}

	/* Read message waiting they are written */
	for (i = 1; i < msg.hdr.size; i++) {
		dev_dbg(priv->dev, "Receiving word %d\n", i);
		err = imx_mu_rx_waiting_read(priv, data++, i);
		if (err) {
			dev_err(priv->dev, "Timeout rx %d\n", i);
			goto error;
		}
	}

	/* Clear GIP */
	imx_mu_write(priv, IMX_MU_xSR_GIPn(priv->dcfg->type, cp->idx),
		     priv->dcfg->xSR[IMX_MU_GSR]);

	print_hex_dump_debug("to client ", DUMP_PREFIX_OFFSET, 4, 4,
			     &msg, byte_size, false);

	/* send data to client */
	dev_dbg(priv->dev, "Sending message to client\n");
	mbox_chan_received_data(cp->chan, (void *)&msg);

	goto exit;

error:
	mbox_chan_received_data(cp->chan, ERR_PTR(err));

exit:
	return err;
}

static void imx_mu_txdb_work(struct work_struct *t)
{
	struct imx_mu_con_priv *cp = from_work(cp, t, txdb_work);

	mbox_chan_txdone(cp->chan, 0);
}

static irqreturn_t imx_mu_isr(int irq, void *p)
{
	struct mbox_chan *chan = p;
	struct imx_mu_priv *priv = to_imx_mu_priv(chan->mbox);
	struct imx_mu_con_priv *cp = chan->con_priv;
	u32 val, ctrl;

	if (priv->dcfg->irq_xfer) {
		if (cp->type == IMX_MU_TYPE_TX)
			return imx_mu_xfer_tx_isr(priv, cp);
		if (cp->type == IMX_MU_TYPE_RX)
			return imx_mu_xfer_rx_isr(priv, cp);
	}

	switch (cp->type) {
	case IMX_MU_TYPE_TX:
		ctrl = imx_mu_read(priv, priv->dcfg->xCR[IMX_MU_TCR]);
		val = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_TSR]);
		val &= IMX_MU_xSR_TEn(priv->dcfg->type, cp->idx) &
			(ctrl & IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RX:
		ctrl = imx_mu_read(priv, priv->dcfg->xCR[IMX_MU_RCR]);
		val = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_RSR]);
		val &= IMX_MU_xSR_RFn(priv->dcfg->type, cp->idx) &
			(ctrl & IMX_MU_xCR_RIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RXDB:
		ctrl = imx_mu_read(priv, priv->dcfg->xCR[IMX_MU_GIER]);
		val = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_GSR]);
		val &= IMX_MU_xSR_GIPn(priv->dcfg->type, cp->idx) &
			(ctrl & IMX_MU_xCR_GIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RST:
		return IRQ_NONE;
	default:
		dev_warn_ratelimited(priv->dev, "Unhandled channel type %d\n",
				     cp->type);
		return IRQ_NONE;
	}

	if (!val)
		return IRQ_NONE;

	if ((val == IMX_MU_xSR_TEn(priv->dcfg->type, cp->idx)) &&
	    (cp->type == IMX_MU_TYPE_TX)) {
		imx_mu_xcr_rmw(priv, IMX_MU_TCR, 0, IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx));
		mbox_chan_txdone(chan, 0);
	} else if ((val == IMX_MU_xSR_RFn(priv->dcfg->type, cp->idx)) &&
		   (cp->type == IMX_MU_TYPE_RX)) {
		priv->dcfg->rx(priv, cp);
	} else if ((val == IMX_MU_xSR_GIPn(priv->dcfg->type, cp->idx)) &&
		   (cp->type == IMX_MU_TYPE_RXDB)) {
		priv->dcfg->rxdb(priv, cp);
	} else {
		dev_warn_ratelimited(priv->dev, "Not handled interrupt\n");
		return IRQ_NONE;
	}

	if (priv->suspend)
		pm_system_wakeup();

	return IRQ_HANDLED;
}

static int imx_mu_send_data(struct mbox_chan *chan, void *data)
{
	struct imx_mu_priv *priv = to_imx_mu_priv(chan->mbox);
	struct imx_mu_con_priv *cp = chan->con_priv;

	return priv->dcfg->tx(priv, cp, data);
}

static int imx_mu_startup(struct mbox_chan *chan)
{
	struct imx_mu_priv *priv = to_imx_mu_priv(chan->mbox);
	struct imx_mu_con_priv *cp = chan->con_priv;
	unsigned long irq_flag = 0;
	int ret;

	pm_runtime_get_sync(priv->dev);
	if (cp->type == IMX_MU_TYPE_TXDB_V2)
		return 0;

	if (cp->type == IMX_MU_TYPE_TXDB) {
		/* Tx doorbell don't have ACK support */
		INIT_WORK(&cp->txdb_work, imx_mu_txdb_work);
		return 0;
	}

	if (priv->dcfg->irq_xfer) {
		unsigned long flags;

		spin_lock_irqsave(&priv->xfer_lock, flags);
		if (cp->type == IMX_MU_TYPE_TX) {
			priv->tx_busy = false;
			priv->tx_arm = -1;
		} else if (cp->type == IMX_MU_TYPE_RX) {
			priv->rx_size = 0;
			priv->rx_arm = -1;
		}
		spin_unlock_irqrestore(&priv->xfer_lock, flags);
	}

	/* IPC MU should be with IRQF_NO_SUSPEND set */
	if (!priv->dev->pm_domain)
		irq_flag |= IRQF_NO_SUSPEND;

	if (!(priv->dcfg->type & IMX_MU_V2_IRQ))
		irq_flag |= IRQF_SHARED;

	ret = request_irq(priv->irq[cp->type], imx_mu_isr, irq_flag, cp->irq_desc, chan);
	if (ret) {
		dev_err(priv->dev, "Unable to acquire IRQ %d\n", priv->irq[cp->type]);
		return ret;
	}

	cp->shutdown = false;
	switch (cp->type) {
	case IMX_MU_TYPE_RX:
		/* The header of each message arrives in RR0 */
		if (priv->dcfg->irq_xfer)
			priv->rx_arm = cp->idx;
		imx_mu_xcr_rmw(priv, IMX_MU_RCR, IMX_MU_xCR_RIEn(priv->dcfg->type, cp->idx), 0);
		break;
	case IMX_MU_TYPE_RXDB:
		imx_mu_xcr_rmw(priv, IMX_MU_GIER, IMX_MU_xCR_GIEn(priv->dcfg->type, cp->idx), 0);
		break;
	default:
		break;
	}

	return 0;
}

static void imx_mu_shutdown(struct mbox_chan *chan)
{
	struct imx_mu_priv *priv = to_imx_mu_priv(chan->mbox);
	struct imx_mu_con_priv *cp = chan->con_priv;
	int ret;
	u32 sr;

	if (cp->type == IMX_MU_TYPE_TXDB_V2) {
		pm_runtime_put_sync(priv->dev);
		return;
	}

	if (cp->type == IMX_MU_TYPE_TXDB) {
		cancel_work_sync(&cp->txdb_work);
		pm_runtime_put_sync(priv->dev);
		return;
	}

	switch (cp->type) {
	case IMX_MU_TYPE_TX:
		if (priv->dcfg->irq_xfer) {
			unsigned long flags;

			spin_lock_irqsave(&priv->xfer_lock, flags);
			if (priv->tx_busy)
				dev_warn(priv->dev,
					 "MU TX shut down at word %u of %u of message 0x%08x\n",
					 priv->tx_idx, priv->tx_size, priv->tx_msg[0]);
			priv->tx_busy = false;
			priv->tx_arm = -1;
			spin_unlock_irqrestore(&priv->xfer_lock, flags);
			imx_mu_xcr_clr_shut(priv, cp, IMX_MU_TCR, imx_mu_xfer_tie_mask(priv));
			break;
		}
		imx_mu_xcr_clr_shut(priv, cp, IMX_MU_TCR, IMX_MU_xCR_TIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RX:
		if (priv->dcfg->irq_xfer) {
			imx_mu_xcr_clr_shut(priv, cp, IMX_MU_RCR, imx_mu_xfer_rie_mask(priv));
			break;
		}
		imx_mu_xcr_clr_shut(priv, cp, IMX_MU_RCR, IMX_MU_xCR_RIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RXDB:
		imx_mu_xcr_clr_shut(priv, cp, IMX_MU_GIER, IMX_MU_xCR_GIEn(priv->dcfg->type, cp->idx));
		break;
	case IMX_MU_TYPE_RST:
		imx_mu_xcr_rmw(priv, IMX_MU_CR, IMX_MU_xCR_RST(priv->dcfg->type), 0);
		ret = readl_poll_timeout(priv->base + priv->dcfg->xSR[IMX_MU_SR], sr,
					 !(sr & IMX_MU_xSR_RST(priv->dcfg->type)), 1, 5);
		if (ret)
			dev_warn(priv->dev, "RST channel timeout\n");
		break;
	default:
		break;
	}

	free_irq(priv->irq[cp->type], chan);
	/* An IPI still in flight finds tx_busy clear and does nothing */
	pm_runtime_put_sync(priv->dev);
}

static const struct mbox_chan_ops imx_mu_ops = {
	.send_data = imx_mu_send_data,
	.startup = imx_mu_startup,
	.shutdown = imx_mu_shutdown,
};

static struct mbox_chan *imx_mu_specific_xlate(struct mbox_controller *mbox,
					       const struct of_phandle_args *sp)
{
	u32 type, idx, chan;

	if (sp->args_count != 2) {
		dev_err(mbox->dev, "Invalid argument count %d\n", sp->args_count);
		return ERR_PTR(-EINVAL);
	}

	type = sp->args[0]; /* channel type */
	idx = sp->args[1]; /* index */

	switch (type) {
	case IMX_MU_TYPE_TX:
	case IMX_MU_TYPE_RX:
		if (idx != 0)
			dev_err(mbox->dev, "Invalid chan idx: %d\n", idx);
		chan = type;
		break;
	case IMX_MU_TYPE_RXDB:
		chan = 2 + idx;
		break;
	default:
		dev_err(mbox->dev, "Invalid chan type: %d\n", type);
		return ERR_PTR(-EINVAL);
	}

	if (chan >= mbox->num_chans) {
		dev_err(mbox->dev, "Not supported channel number: %d. (type: %d, idx: %d)\n", chan, type, idx);
		return ERR_PTR(-EINVAL);
	}

	return &mbox->chans[chan];
}

static struct mbox_chan * imx_mu_xlate(struct mbox_controller *mbox,
				       const struct of_phandle_args *sp)
{
	struct mbox_chan *p_chan;
	u32 type, idx, chan;

	if (sp->args_count != 2) {
		dev_err(mbox->dev, "Invalid argument count %d\n", sp->args_count);
		return ERR_PTR(-EINVAL);
	}

	type = sp->args[0]; /* channel type */
	idx = sp->args[1]; /* index */

	/* RST only supports 1 channel */
	if ((type == IMX_MU_TYPE_RST) && idx) {
		dev_err(mbox->dev, "Invalid RST channel %d\n", idx);
		return ERR_PTR(-EINVAL);
	}

	chan = type * 4 + idx;
	if (chan >= mbox->num_chans) {
		dev_err(mbox->dev, "Not supported channel number: %d. (type: %d, idx: %d)\n", chan, type, idx);
		return ERR_PTR(-EINVAL);
	}

	p_chan = &mbox->chans[chan];

	if (type == IMX_MU_TYPE_TXDB_V2)
		p_chan->txdone_method = TXDONE_BY_ACK;

	return p_chan;
}

static struct mbox_chan *imx_mu_seco_xlate(struct mbox_controller *mbox,
					   const struct of_phandle_args *sp)
{
	u32 type;

	if (sp->args_count < 1) {
		dev_err(mbox->dev, "Invalid argument count %d\n", sp->args_count);
		return ERR_PTR(-EINVAL);
	}

	type = sp->args[0]; /* channel type */

	/* Only supports TXDB and RXDB */
	if (type == IMX_MU_TYPE_TX || type == IMX_MU_TYPE_RX) {
		dev_err(mbox->dev, "Invalid type: %d\n", type);
		return ERR_PTR(-EINVAL);
	}

	return imx_mu_xlate(mbox, sp);
}

static void imx_mu_get_tr_rr(struct imx_mu_priv *priv)
{
	u32 val;

	if (priv->dcfg->type & IMX_MU_V2) {
		val = imx_mu_read(priv, IMX_MU_V2_PAR_OFF);
		priv->num_tr = FIELD_GET(IMX_MU_V2_TR_MASK, val);
		priv->num_rr = FIELD_GET(IMX_MU_V2_RR_MASK, val);
	} else {
		priv->num_tr = 4;
		priv->num_rr = 4;
	}
}

static struct mbox_chan *imx_mu_cm0p_xlate(struct mbox_controller *mbox,
					   const struct of_phandle_args *sp)
{
	u32 type, idx, chan;

	if (sp->args_count != 2) {
		dev_err(mbox->dev, "Invalid argument count %d\n", sp->args_count);
		return ERR_PTR(-EINVAL);
	}

	type = sp->args[0]; /* channel type */
	idx = sp->args[1]; /* index */

	switch (type) {
	case IMX_MU_TYPE_TX:
	case IMX_MU_TYPE_RX:
		if (idx != 0) {
			dev_err(mbox->dev, "Invalid chan idx: %d\n", idx);
			return ERR_PTR(-EINVAL);
		}

		chan = type;
		break;
	default:
		dev_err(mbox->dev, "Invalid chan type: %d\n", type);
		return ERR_PTR(-EINVAL);
	}

	return &mbox->chans[chan];
}

static int imx_mu_init_generic(struct imx_mu_priv *priv)
{
	unsigned int i;
	unsigned int val;

	if (priv->num_rr > 4 || priv->num_tr > 4) {
		WARN_ONCE(true, "%s not support TR/RR larger than 4\n", __func__);
		return -EOPNOTSUPP;
	}

	for (i = 0; i < IMX_MU_CHANS; i++) {
		struct imx_mu_con_priv *cp = &priv->con_priv[i];

		cp->idx = i % 4;
		cp->type = i >> 2;
		cp->chan = &priv->mbox_chans[i];
		priv->mbox_chans[i].con_priv = cp;
		snprintf(cp->irq_desc, sizeof(cp->irq_desc),
			 "%s[%i-%u]", dev_name(priv->dev), cp->type, cp->idx);
	}

	priv->mbox.num_chans = IMX_MU_CHANS;
	priv->mbox.of_xlate = imx_mu_xlate;

	if (priv->side_b)
		return 0;

	/* Set default MU configuration */
	for (i = 0; i < IMX_MU_xCR_MAX; i++)
		imx_mu_write(priv, 0, priv->dcfg->xCR[i]);

	/* Clear any pending GIP */
	val = imx_mu_read(priv, priv->dcfg->xSR[IMX_MU_GSR]);
	imx_mu_write(priv, val, priv->dcfg->xSR[IMX_MU_GSR]);

	/* Clear any pending RSR */
	for (i = 0; i < priv->num_rr; i++)
		imx_mu_read(priv, priv->dcfg->xRR + i * 4);

	return 0;
}

static int imx_mu_init_specific(struct imx_mu_priv *priv)
{
	unsigned int i;
	int num_chans = priv->dcfg->type & IMX_MU_V2_S4 ? IMX_MU_S4_CHANS : IMX_MU_SCU_CHANS;

	for (i = 0; i < num_chans; i++) {
		struct imx_mu_con_priv *cp = &priv->con_priv[i];

		cp->idx = i < 2 ? 0 : i - 2;
		cp->type = i < 2 ? i : IMX_MU_TYPE_RXDB;
		cp->chan = &priv->mbox_chans[i];
		priv->mbox_chans[i].con_priv = cp;
		snprintf(cp->irq_desc, sizeof(cp->irq_desc),
			 "%s[%i-%u]", dev_name(priv->dev), cp->type, cp->idx);
	}

	priv->mbox.num_chans = num_chans;
	priv->mbox.of_xlate = imx_mu_specific_xlate;

	/* Set default MU configuration */
	for (i = 0; i < IMX_MU_xCR_MAX; i++)
		imx_mu_write(priv, 0, priv->dcfg->xCR[i]);

	return 0;
}

static int imx_mu_init_seco(struct imx_mu_priv *priv)
{
	int ret;

	ret = imx_mu_init_generic(priv);
	if (ret)
		return ret;
	priv->mbox.of_xlate = imx_mu_seco_xlate;

	return 0;
}

static int imx_mu_init_cm0p(struct imx_mu_priv *priv)
{
	unsigned int i;

	for (i = 0; i < IMX_MU_S4_CHANS; i++) {
		struct imx_mu_con_priv *cp = &priv->con_priv[i];

		/*ISP FW uses RR3 as MSG-ID, so use this as index reference */
		cp->idx = 0;
		cp->type = i;
		cp->chan = &priv->mbox_chans[i];
		priv->mbox_chans[i].con_priv = cp;
		snprintf(cp->irq_desc, sizeof(cp->irq_desc),
			 "imx_mu_chan[%i-%i]", cp->type, cp->idx);
	}

	priv->mbox.num_chans = IMX_MU_S4_CHANS;
	priv->mbox.of_xlate = imx_mu_cm0p_xlate;

	/* Set default MU configuration */
	for (i = 0; i < IMX_MU_xCR_MAX; i++)
		imx_mu_write(priv, 0, priv->dcfg->xCR[i]);

	return 0;
}

static int imx_mu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct imx_mu_priv *priv;
	const struct imx_mu_dcfg *dcfg;
	int i, ret;
	u32 size;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	dcfg = of_device_get_match_data(dev);
	if (!dcfg)
		return -EINVAL;
	priv->dcfg = dcfg;
	if (priv->dcfg->type & IMX_MU_V2_IRQ) {
		priv->irq[IMX_MU_TYPE_TX] = platform_get_irq_byname(pdev, "tx");
		if (priv->irq[IMX_MU_TYPE_TX] < 0)
			return priv->irq[IMX_MU_TYPE_TX];
		priv->irq[IMX_MU_TYPE_RX] = platform_get_irq_byname(pdev, "rx");
		if (priv->irq[IMX_MU_TYPE_RX] < 0)
			return priv->irq[IMX_MU_TYPE_RX];
	} else {
		ret = platform_get_irq(pdev, 0);
		if (ret < 0)
			return ret;

		for (i = 0; i < IMX_MU_CHANS; i++)
			priv->irq[i] = ret;
	}

	if (priv->dcfg->type & IMX_MU_V2_S4)
		size = sizeof(struct imx_s4_rpc_msg_max);
	else
		size = sizeof(struct imx_sc_rpc_msg_max);

	priv->msg = devm_kzalloc(dev, size, GFP_KERNEL);
	if (!priv->msg)
		return -ENOMEM;

	if (dcfg->irq_xfer) {
		/* irq_xfer is only set on S4 type MUs */
		priv->tx_msg = devm_kzalloc(dev, sizeof(struct imx_s4_rpc_msg_max),
					    GFP_KERNEL);
		if (!priv->tx_msg)
			return -ENOMEM;
		spin_lock_init(&priv->xfer_lock);
		INIT_CSD(&priv->tx_csd, imx_mu_xfer_tx_ipi, priv);
		priv->tx_arm = -1;
		priv->rx_arm = -1;
	}

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk)) {
		if (PTR_ERR(priv->clk) != -ENOENT)
			return PTR_ERR(priv->clk);

		priv->clk = NULL;
	}

	ret = clk_prepare_enable(priv->clk);
	if (ret) {
		dev_err(dev, "Failed to enable clock\n");
		return ret;
	}

	imx_mu_get_tr_rr(priv);

	priv->side_b = of_property_read_bool(np, "fsl,mu-side-b");

	ret = priv->dcfg->init(priv);
	if (ret) {
		dev_err(dev, "Failed to init MU\n");
		goto disable_clk;
	}

	spin_lock_init(&priv->xcr_lock);

	priv->mbox.dev = dev;
	priv->mbox.ops = &imx_mu_ops;
	priv->mbox.chans = priv->mbox_chans;
	priv->mbox.txdone_irq = true;

	platform_set_drvdata(pdev, priv);

	ret = devm_mbox_controller_register(dev, &priv->mbox);
	if (ret)
		goto disable_clk;

	of_platform_populate(dev->of_node, NULL, NULL, dev);

	pm_runtime_enable(dev);

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto disable_runtime_pm;

	ret = pm_runtime_put_sync(dev);
	if (ret < 0)
		goto disable_runtime_pm;

	clk_disable_unprepare(priv->clk);

	return 0;

disable_runtime_pm:
	pm_runtime_disable(dev);
disable_clk:
	clk_disable_unprepare(priv->clk);
	return ret;
}

static void imx_mu_remove(struct platform_device *pdev)
{
	struct imx_mu_priv *priv = platform_get_drvdata(pdev);

	pm_runtime_disable(priv->dev);
}

static const struct imx_mu_dcfg imx_mu_cfg_imx6sx = {
	.tx	= imx_mu_generic_tx,
	.rx	= imx_mu_generic_rx,
	.rxdb	= imx_mu_generic_rxdb,
	.init	= imx_mu_init_generic,
	.xTR	= 0x0,
	.xRR	= 0x10,
	.xSR	= {0x20, 0x20, 0x20, 0x20},
	.xCR	= {0x24, 0x24, 0x24, 0x24, 0x24},
};

static const struct imx_mu_dcfg imx_mu_cfg_imx7ulp = {
	.tx	= imx_mu_generic_tx,
	.rx	= imx_mu_generic_rx,
	.rxdb	= imx_mu_generic_rxdb,
	.init	= imx_mu_init_generic,
	.xTR	= 0x20,
	.xRR	= 0x40,
	.xSR	= {0x60, 0x60, 0x60, 0x60},
	.xCR	= {0x64, 0x64, 0x64, 0x64, 0x64},
	.skip_suspend_flag = true,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx8ulp = {
	.tx	= imx_mu_generic_tx,
	.rx	= imx_mu_generic_rx,
	.rxdb	= imx_mu_generic_rxdb,
	.init	= imx_mu_init_generic,
	.type	= IMX_MU_V2,
	.xTR	= 0x200,
	.xRR	= 0x280,
	.xSR	= {0xC, 0x118, 0x124, 0x12C},
	.xCR	= {0x8, 0x110, 0x114, 0x120, 0x128},
};

static const struct imx_mu_dcfg imx_mu_cfg_imx8ulp_s4 = {
	.tx	= imx_mu_xfer_tx,
	.init	= imx_mu_init_specific,
	.type	= IMX_MU_V2 | IMX_MU_V2_S4,
	.xTR	= 0x200,
	.xRR	= 0x280,
	.xSR	= {0xC, 0x118, 0x124, 0x12C},
	.xCR	= {0x8, 0x110, 0x114, 0x120, 0x128},
	.irq_xfer = true,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx93_s4 = {
	.tx	= imx_mu_xfer_tx,
	.init	= imx_mu_init_specific,
	.type	= IMX_MU_V2 | IMX_MU_V2_S4 | IMX_MU_V2_IRQ,
	.xTR	= 0x200,
	.xRR	= 0x280,
	.xSR	= {0xC, 0x118, 0x124, 0x12C},
	.xCR	= {0x8, 0x110, 0x114, 0x120, 0x128},
	.irq_xfer = true,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx94_ele = {
	.tx	= imx_mu_xfer_tx,
	.init	= imx_mu_init_specific,
	.type	= IMX_MU_V2 | IMX_MU_V2_S4 | IMX_MU_IMX94_ELE,
	.xTR	= 0x200,
	.xRR	= 0x280,
	.xSR	= {0xC, 0x118, 0x124, 0x12C},
	.xCR	= {0x8, 0x110, 0x114, 0x120, 0x128},
	.irq_xfer = true,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx94_v2x = {
	.tx     = imx_mu_specific_tx,
	.rx     = imx_mu_specific_rx,
	.init   = imx_mu_init_specific,
	.rxdb   = imx_mu_generic_rxdb,
	.type   = IMX_MU_V2 | IMX_MU_V2_S4 | IMX_MU_V2_V2X,
	.xTR    = 0x200,
	.xRR    = 0x280,
	.xSR    = {0xC, 0x118, 0x124, 0x12C},
	.xCR    = {0x8, 0x110, 0x114, 0x120, 0x128},
	.xBUF   = 0x8000,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx95_v2x = {
	.tx     = imx_mu_specific_tx,
	.rx     = imx_mu_specific_rx,
	.init   = imx_mu_init_specific,
	.type   = IMX_MU_V2 | IMX_MU_V2_S4 | IMX_MU_V2_V2X,
	.xTR    = 0x200,
	.xRR    = 0x280,
	.xSR    = {0xC, 0x118, 0x124, 0x12C},
	.xCR    = {0x8, 0x110, 0x114, 0x120, 0x128},
	.xBUF   = 0x8000,
};

static const struct imx_mu_dcfg imx_mu_cfg_imx95_cm0p = {
	.tx	= imx_mu_cm0p_tx,
	.rx	= imx_mu_cm0p_rx,
	.init	= imx_mu_init_cm0p,
	.type	= IMX_MU_V2 | IMX_MU_V2_S4,
	.xTR	= 0x200,
	.xRR	= 0x280,
	.xSR	= {0xC, 0x118, 0x124, 0x12C},
	.xCR	= {0x8, 0x110, 0x114, 0x120, 0x128},
};

static const struct imx_mu_dcfg imx_mu_cfg_imx8_scu = {
	.tx	= imx_mu_specific_tx,
	.rx	= imx_mu_specific_rx,
	.init	= imx_mu_init_specific,
	.rxdb	= imx_mu_generic_rxdb,
	.xTR	= 0x0,
	.xRR	= 0x10,
	.xSR	= {0x20, 0x20, 0x20, 0x20},
	.xCR	= {0x24, 0x24, 0x24, 0x24, 0x24},
};

static const struct imx_mu_dcfg imx_mu_cfg_imx8_seco = {
	.tx	= imx_mu_seco_tx,
	.rx	= imx_mu_generic_rx,
	.rxdb	= imx_mu_seco_rxdb,
	.init	= imx_mu_init_seco,
	.xTR	= 0x0,
	.xRR	= 0x10,
	.xSR	= {0x20, 0x20, 0x20, 0x20},
	.xCR	= {0x24, 0x24, 0x24, 0x24, 0x24},
	.xBUF	= 0x8000,
};

static const struct of_device_id imx_mu_dt_ids[] = {
	{ .compatible = "fsl,imx7ulp-mu", .data = &imx_mu_cfg_imx7ulp },
	{ .compatible = "fsl,imx6sx-mu", .data = &imx_mu_cfg_imx6sx },
	{ .compatible = "fsl,imx8ulp-mu", .data = &imx_mu_cfg_imx8ulp },
	{ .compatible = "fsl,imx8ulp-mu-s4", .data = &imx_mu_cfg_imx8ulp_s4 },
	{ .compatible = "fsl,imx93-mu-s4", .data = &imx_mu_cfg_imx93_s4 },
	{ .compatible = "fsl,imx94-mu-ele", .data = &imx_mu_cfg_imx94_ele },
	{ .compatible = "fsl,imx94-mu-prime", .data = &imx_mu_cfg_imx94_v2x },
	{ .compatible = "fsl,imx94-mu-v2x", .data = &imx_mu_cfg_imx94_v2x },
	{ .compatible = "fsl,imx95-mu", .data = &imx_mu_cfg_imx8ulp },
	{ .compatible = "fsl,imx95-mu-cm0p", .data = &imx_mu_cfg_imx95_cm0p },
	{ .compatible = "fsl,imx95-mu-ele", .data = &imx_mu_cfg_imx8ulp_s4 },
	{ .compatible = "fsl,imx95-mu-v2x", .data = &imx_mu_cfg_imx95_v2x },
	{ .compatible = "fsl,imx952-mu-prime", .data = &imx_mu_cfg_imx94_v2x },
	{ .compatible = "fsl,imx8-mu-scu", .data = &imx_mu_cfg_imx8_scu },
	{ .compatible = "fsl,imx8-mu-seco", .data = &imx_mu_cfg_imx8_seco },
	{ },
};
MODULE_DEVICE_TABLE(of, imx_mu_dt_ids);

static int __maybe_unused imx_mu_suspend_noirq(struct device *dev)
{
	struct imx_mu_priv *priv = dev_get_drvdata(dev);
	int i;

	if (!priv->clk) {
		for (i = 0; i < IMX_MU_xCR_MAX; i++)
			priv->xcr[i] = imx_mu_read(priv, priv->dcfg->xCR[i]);
	}

	if (!priv->dcfg->skip_suspend_flag)
		priv->suspend = true;

	return 0;
}

static int __maybe_unused imx_mu_resume_noirq(struct device *dev)
{
	struct imx_mu_priv *priv = dev_get_drvdata(dev);
	int i;

	/*
	 * ONLY restore MU when context lost, the TIE could
	 * be set during noirq resume as there is MU data
	 * communication going on, and restore the saved
	 * value will overwrite the TIE and cause MU data
	 * send failed, may lead to system freeze. This issue
	 * is observed by testing freeze mode suspend.
	 */
	if (!priv->clk && !imx_mu_read(priv, priv->dcfg->xCR[0])) {
		for (i = 0; i < IMX_MU_xCR_MAX; i++)
			imx_mu_write(priv, priv->xcr[i], priv->dcfg->xCR[i]);
	}

	if (!priv->dcfg->skip_suspend_flag)
		priv->suspend = false;

	return 0;
}

static int __maybe_unused imx_mu_runtime_suspend(struct device *dev)
{
	struct imx_mu_priv *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->clk);

	return 0;
}

static int __maybe_unused imx_mu_runtime_resume(struct device *dev)
{
	struct imx_mu_priv *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		dev_err(dev, "failed to enable clock\n");

	return ret;
}

static const struct dev_pm_ops imx_mu_pm_ops = {
	SET_NOIRQ_SYSTEM_SLEEP_PM_OPS(imx_mu_suspend_noirq,
				      imx_mu_resume_noirq)
	SET_RUNTIME_PM_OPS(imx_mu_runtime_suspend,
			   imx_mu_runtime_resume, NULL)
};

static struct platform_driver imx_mu_driver = {
	.probe		= imx_mu_probe,
	.remove		= imx_mu_remove,
	.driver = {
		.name	= "imx_mu",
		.of_match_table = imx_mu_dt_ids,
		.pm = &imx_mu_pm_ops,
	},
};
static int __init imx_mu_init(void)
{
	int ret;

	ret = platform_driver_register(&imx_mu_driver);
	if (ret)
		pr_err("Unable to initialize mu driver\n");
	else
		pr_info("imx mu driver is registered.\n");

	return ret;
}

arch_initcall(imx_mu_init);

MODULE_AUTHOR("Oleksij Rempel <o.rempel@pengutronix.de>");
MODULE_DESCRIPTION("Message Unit driver for i.MX");
MODULE_LICENSE("GPL v2");
