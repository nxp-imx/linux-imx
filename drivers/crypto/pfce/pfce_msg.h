/* SPDX-License-Identifier: GPL-2.0 */
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - request descriptors
 *
 * Copyright 2026 NXP
 */

#ifndef _PFCE_MSG_H_
#define _PFCE_MSG_H_

#include <linux/types.h>

#include "pfce_mu.h"

/* Every descriptor carries this protocol version and tag. */
#define PFCE_VERSION	0x02
#define PFCE_TAG	0x1B

/* Key slots the PFCE crypto engine provides. */
#define PFCE_MAX_KEY_SLOTS		8U

/*
 * Status byte the PFCE firmware reports. It is returned in the first response
 * word and is also written into the per-request status buffer, which the
 * crypto driver reads directly.
 */
#define PFCE_PACK_MSG_STATUS_SUCCESS	0xD6

/*
 * AES request descriptors, built in the MU message buffer. The size is the
 * descriptor length in bytes, header included: an ECB descriptor is a strict
 * prefix of a CBC one, sharing the first seven words, and only CBC continues
 * into the four IV words after them.
 *
 * A CTR descriptor has the same shape as a CBC one, with the four words after
 * the seven shared ones holding the initial counter block instead of the IV,
 * most significant word first.
 */
#define PFCE_ECB_ENC		0x60
#define PFCE_ECB_DEC		0x61
#define PFCE_ECB_SZ		0x1C
#define PFCE_CBC_ENC		0x64
#define PFCE_CBC_DEC		0x65
#define PFCE_CBC_SZ		0x2C
#define PFCE_CTR_ENC		0x6C
#define PFCE_CTR_DEC		0x6D
#define PFCE_CTR_SZ		0x2C
#define PFCE_IV_SZ		0x10

/*
 * AES chaining mode of a request. Selects the descriptor command ids, the
 * size declared in its header and whether it carries an IV; nothing else
 * about a request depends on it.
 */
enum pfce_aes_chain_mode {
	PFCE_AES_CHAIN_ECB,
	PFCE_AES_CHAIN_CBC,
	PFCE_AES_CHAIN_CTR,
};

/*
 * Request ids advance by this much per request. Firmware reports the id of the
 * last request in a push, so the others are derived by stepping back.
 */
#define PFCE_REQID_STEP		0x10

/* Position of the key slot in the descriptor flag word. */
#define PFCE_KEY_SLOT_SHIFT	16

/*
 * Flag bits in descriptor word 2:
 *   bit0 raise the completion doorbell when this request finishes
 *   bit1 pop the request from the engine FIFO when it finishes
 * bit1 must always be set or the request never leaves the FIFO.
 */
#define PFCE_FLAG_IRQ		0x1
#define PFCE_FLAG_POP		0x2
#define PFCE_FLAG_POP_IRQ	(PFCE_FLAG_POP | PFCE_FLAG_IRQ)

void pfce_msg_aes_pack(struct pfce_mu_ctx *ctx, enum pfce_aes_chain_mode, bool encrypt,
		       u8 keyslot, const u8 *iv, dma_addr_t src, dma_addr_t dst, u32 len,
		       u32 slot, u8 flag, struct pfce_status_buf *status_buf,
		       dma_addr_t status_buf_dma);
void pfce_msg_set_irq(struct pfce_mu_ctx *ctx, u32 slot);
u32 pfce_msg_done_id(struct pfce_mu_ctx *ctx);

#endif /* _PFCE_MSG_H_ */
