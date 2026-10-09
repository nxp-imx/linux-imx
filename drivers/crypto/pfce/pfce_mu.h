/* SPDX-License-Identifier: GPL-2.0 */
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - Messaging Unit transport
 *
 * Copyright 2026 NXP
 */

#ifndef _PFCE_MU_H_
#define _PFCE_MU_H_

#include <linux/device.h>
#include <linux/mailbox_client.h>
#include <linux/minmax.h>
#include <linux/types.h>

/*
 * Geometry of the buffer region. Descriptors are built there, one per packing
 * slot at a fixed stride, and firmware publishes the identifier of the last
 * request it finished in a word near the top. All three are fixed by the
 * hardware.
 */
#define PFCE_SLOT_WORDS		16
#define PFCE_SLOT_SIZE		(PFCE_SLOT_WORDS * sizeof(u32))
#define PFCE_BATCH_SIZE		4
#define PFCE_DONE_ID_OFFSET	0xFC

/*
 * Smallest region the push path can work in: enough for a full batch of
 * descriptors and for the word firmware writes above them. Derived rather
 * than spelled out, so it follows the geometry if that ever changes.
 */
#define PFCE_MU_BUF_MIN_SIZE \
	umax(PFCE_BATCH_SIZE * PFCE_SLOT_SIZE, \
	     PFCE_DONE_ID_OFFSET + sizeof(u32))

/*
 * Per-request status written back by firmware. The engine only writes this
 * buffer, the driver only reads it.
 */
struct pfce_status_buf {
	u8 status_code;
	u8 error_info;
	u8 reserved[2];
} __packed;

/**
 * struct pfce_mu_ctx - Messaging Unit transport context
 * @dev: device owning the transport
 * @rxdb_cl: mailbox client for the completion doorbell
 * @rxdb_chan: channel delivering the asynchronous completion doorbell
 * @msg_buf: buffer region of the message unit, shared with firmware
 * @doorbell: callback invoked from the doorbell, may be NULL
 * @doorbell_data: opaque argument passed to @doorbell
 */
struct pfce_mu_ctx {
	struct device *dev;

	struct mbox_client rxdb_cl;
	struct mbox_chan *rxdb_chan;

	void __iomem *msg_buf;

	void (*doorbell)(void *data);
	void *doorbell_data;
};

int pfce_mu_init(struct device *dev, struct pfce_mu_ctx *ctx);
void pfce_mu_cleanup(struct pfce_mu_ctx *ctx);
void pfce_mu_set_doorbell(struct pfce_mu_ctx *ctx, void (*doorbell)(void *data),
			  void *data);

#endif /* _PFCE_MU_H_ */
