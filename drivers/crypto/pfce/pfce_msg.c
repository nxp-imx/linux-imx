// SPDX-License-Identifier: GPL-2.0
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - request descriptors
 *
 * Builds the request descriptors in the buffer region of the message unit.
 * The control messages are exchanged by the secure-enclave interface.
 *
 * Copyright 2026 NXP
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/string.h>

#include <linux/firmware/imx/se_api.h>

#include "pfce_msg.h"
#include "pfce_mu.h"

/**
 * pfce_msg_aes_pack - build one AES descriptor in the MU buffer
 * @ctx: transport context
 * @chain_mode: chaining mode of the request
 * @encrypt: true to encrypt, false to decrypt
 * @keyslot: key slot to use
 * @iv: initialisation vector, only read for a mode that carries one. For CTR
 *	this is the initial counter block
 * @src: DMA address of the input buffer
 * @dst: DMA address of the output buffer
 * @len: payload length in bytes
 * @slot: packing slot to write the descriptor into
 * @flag: descriptor flag bits, see PFCE_FLAG_*
 * @status_buf: per-request status buffer
 * @status_buf_dma: DMA address of @status_buf
 *
 * The modes share the first seven words, so only the command id, the size
 * declared in the header and the trailing IV depend on @chain_mode. Whether
 * the IV is read is decided by @chain_mode alone, so a mode without one may
 * pass @iv as NULL.
 *
 * CBC and CTR declare the same descriptor size and differ only in what those
 * four trailing words mean: the IV for CBC, the initial counter block for CTR.
 * Both are laid down as a big-endian byte stream, so the first word holds the
 * most significant 32 bits, which is what the engine expects of CTR0.
 *
 * Only writes the descriptor; the caller submits it with pfce_msg_push(). The
 * status buffer is preset to success because firmware writes it only when the
 * request fails.
 */
void pfce_msg_aes_pack(struct pfce_mu_ctx *ctx, enum pfce_aes_chain_mode chain_mode,
		       bool encrypt, u8 keyslot, const u8 *iv, dma_addr_t src,
		       dma_addr_t dst, u32 len, u32 slot, u8 flag,
		       struct pfce_status_buf *status_buf, dma_addr_t status_buf_dma)
{
	void __iomem *desc = ctx->msg_buf + slot * PFCE_SLOT_SIZE;
	bool has_iv = chain_mode != PFCE_AES_CHAIN_ECB;
	u8 size, cmd;

	switch (chain_mode) {
	case PFCE_AES_CHAIN_CTR:
		cmd = encrypt ? PFCE_CTR_ENC : PFCE_CTR_DEC;
		size = PFCE_CTR_SZ;
		break;
	case PFCE_AES_CHAIN_CBC:
		cmd = encrypt ? PFCE_CBC_ENC : PFCE_CBC_DEC;
		size = PFCE_CBC_SZ;
		break;
	default:
		cmd = encrypt ? PFCE_ECB_ENC : PFCE_ECB_DEC;
		size = PFCE_ECB_SZ;
		break;
	}

	memset(status_buf, 0, sizeof(*status_buf));
	status_buf->status_code = PFCE_PACK_MSG_STATUS_SUCCESS;

	iowrite32(PFCE_VERSION | (size >> 2) << 8 | cmd << 16 |
		  PFCE_TAG << 24, desc);
	iowrite32(status_buf_dma, desc + 0x04);
	iowrite32((keyslot << PFCE_KEY_SLOT_SHIFT) | flag, desc + 0x08);
	iowrite32(0, desc + 0x0c);
	iowrite32(len, desc + 0x10);
	iowrite32(src, desc + 0x14);
	iowrite32(dst, desc + 0x18);
	/*
	 * Left out entirely for a mode without an IV: the size in the header
	 * stops short of these words, so firmware does not read them and
	 * whatever an earlier request left in the slot is not seen.
	 */
	if (has_iv)
		memcpy_toio(desc + 0x1c, iv, PFCE_IV_SZ);
}

/**
 * pfce_msg_set_irq - ask an already-staged descriptor for a doorbell
 * @ctx: transport context
 * @slot: packing slot holding the descriptor
 *
 * Used when a batch is submitted before it is full and the descriptor that
 * would have carried the doorbell was never staged.
 */
void pfce_msg_set_irq(struct pfce_mu_ctx *ctx, u32 slot)
{
	void __iomem *flags = ctx->msg_buf + slot * PFCE_SLOT_SIZE + 0x08;

	iowrite32(ioread32(flags) | PFCE_FLAG_IRQ, flags);
}

/**
 * pfce_msg_done_id - read the id of the last request the engine finished
 * @ctx: transport context
 *
 * Firmware keeps this in the MU buffer rather than sending it, so it can be
 * read at any time, including from the doorbell.
 */
u32 pfce_msg_done_id(struct pfce_mu_ctx *ctx)
{
	return ioread32(ctx->msg_buf + PFCE_DONE_ID_OFFSET);
}
