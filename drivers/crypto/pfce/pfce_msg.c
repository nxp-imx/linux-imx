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
 * @token: token bound to @keyslot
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
		       bool encrypt, u8 keyslot, u32 token, const u8 *iv,
		       dma_addr_t src, dma_addr_t dst, u32 len, u32 slot,
		       u8 flag, struct pfce_status_buf *status_buf,
		       dma_addr_t status_buf_dma)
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
	 * Left out entirely for a mode without an IV: the token that follows
	 * moves up to take their place, so firmware does not read them and
	 * whatever an earlier request left in the slot is not seen.
	 */
	if (has_iv)
		memcpy_toio(desc + 0x1c, iv, PFCE_IV_SZ);

	/*
	 * The token closes the descriptor, so where it sits depends on whether
	 * the IV words are there: straight after the output address for ECB,
	 * after the IV for the chaining modes.
	 */
	iowrite32(token, desc + (has_iv ? 0x2c : 0x1c));
}

/**
 * pfce_msg_gcm_pack - build one AES-GCM descriptor in the MU buffer
 * @ctx: transport context
 * @encrypt: true to encrypt and authenticate, false to verify and decrypt
 * @keyslot: key slot to use
 * @token: token bound to @keyslot
 * @iv: initialisation vector
 * @ivlen: length of @iv in bytes
 * @src: DMA address of the input buffer
 * @dst: DMA address of the output buffer
 * @len: payload length in bytes
 * @tag: DMA address of the authentication tag
 * @taglen: length of the tag in bytes
 * @aad: DMA address of the additional authenticated data, may be zero
 * @aadlen: length of the data at @aad in bytes, may be zero
 * @slot: packing slot to write the descriptor into
 * @flag: descriptor flag bits, see PFCE_FLAG_*
 * @status_buf: per-request status buffer
 * @status_buf_dma: DMA address of @status_buf
 *
 * GCM extends the descriptor the chaining modes share. The first seven words
 * are laid out as they are for CBC, except that the digest word carries the
 * address of the authentication tag: on encrypt firmware writes the tag there,
 * on decrypt it reads the expected tag from there. The four IV words follow,
 * and two more words after them give the additional authenticated data.
 *
 * The flag word carries the tag and IV lengths as well as the key slot, since
 * GCM accepts an IV that is not one block and a tag that may be truncated.
 *
 * Only writes the descriptor; the caller submits it with pfce_msg_push(). The
 * status buffer is preset to success because firmware writes it only when the
 * request fails, which for GCM includes a tag that does not verify.
 */
void pfce_msg_gcm_pack(struct pfce_mu_ctx *ctx, bool encrypt, u8 keyslot,
		       u32 token, const u8 *iv, u32 ivlen, dma_addr_t src,
		       dma_addr_t dst, u32 len, dma_addr_t tag, u32 taglen,
		       dma_addr_t aad, u32 aadlen, u32 slot, u8 flag,
		       struct pfce_status_buf *status_buf,
		       dma_addr_t status_buf_dma)
{
	void __iomem *desc = ctx->msg_buf + slot * PFCE_SLOT_SIZE;
	u8 cmd = encrypt ? PFCE_GCM_ENC : PFCE_GCM_DEC;

	memset(status_buf, 0, sizeof(*status_buf));
	status_buf->status_code = PFCE_PACK_MSG_STATUS_SUCCESS;

	iowrite32(PFCE_VERSION | (PFCE_GCM_SZ >> 2) << 8 | cmd << 16 |
		  PFCE_TAG << 24, desc);
	iowrite32(status_buf_dma, desc + 0x04);
	iowrite32(ivlen << PFCE_IV_LEN_SHIFT |
		  (u32)keyslot << PFCE_KEY_SLOT_SHIFT |
		  taglen << PFCE_TAG_LEN_SHIFT | flag, desc + 0x08);
	iowrite32(tag, desc + 0x0c);
	iowrite32(len, desc + 0x10);
	iowrite32(src, desc + 0x14);
	iowrite32(dst, desc + 0x18);

	/*
	 * The IV field is four words wide whatever the IV length, and a GCM IV
	 * is typically twelve bytes, so clear it before copying: firmware is
	 * told the length, but the words it does not use still sit in a slot
	 * an earlier request wrote.
	 */
	iowrite32(0, desc + 0x1c);
	iowrite32(0, desc + 0x20);
	iowrite32(0, desc + 0x24);
	iowrite32(0, desc + 0x28);
	memcpy_toio(desc + 0x1c, iv, ivlen);

	/*
	 * Zeroed rather than left out when there is no associated data: the
	 * size in the header covers these words either way, so firmware reads
	 * them and would otherwise see whatever the previous request left in
	 * this slot.
	 */
	iowrite32(aadlen, desc + 0x2c);
	iowrite32(aad, desc + 0x30);

	/* The token closes the descriptor, after the associated data. */
	iowrite32(token, desc + 0x34);
}

/**
 * pfce_msg_hmac_pack - build one HMAC descriptor in the MU buffer
 * @ctx: transport context
 * @generate: true to produce a digest, false to verify one
 * @keyslot: slot in the HMAC key cache to use
 * @token: token bound to @keyslot
 * @hash_algo: hash to compute, one of PFCE_HASH_*
 * @src: DMA address of the input buffer
 * @len: payload length in bytes
 * @digest: DMA address of the digest
 * @slot: packing slot to write the descriptor into
 * @flag: descriptor flag bits, see PFCE_FLAG_*
 * @status_buf: per-request status buffer
 * @status_buf_dma: DMA address of @status_buf
 *
 * The descriptor is a prefix of the cipher ones: the first six words are laid
 * out alike, and it stops after the input address because an HMAC request
 * produces only a digest. @digest is where firmware writes the result of a
 * generate, and where it reads the expected value for a verify.
 *
 * The hash is selected through the same field of the flag word that the cipher
 * modes leave at zero, so @hash_algo is folded in alongside @flag rather than
 * occupying a word of its own.
 *
 * Only writes the descriptor; the caller submits it with pfce_msg_push(). The
 * status buffer is preset to success because firmware writes it only when the
 * request fails, which for a verify includes a digest that does not match.
 */
void pfce_msg_hmac_pack(struct pfce_mu_ctx *ctx, bool generate, u8 keyslot,
			u32 token, u32 hash_algo, dma_addr_t src, u32 len,
			dma_addr_t digest, u32 slot, u8 flag,
			struct pfce_status_buf *status_buf,
			dma_addr_t status_buf_dma)
{
	void __iomem *desc = ctx->msg_buf + slot * PFCE_SLOT_SIZE;
	u8 cmd = generate ? PFCE_HMAC_GEN : PFCE_HMAC_VRFY;

	memset(status_buf, 0, sizeof(*status_buf));
	status_buf->status_code = PFCE_PACK_MSG_STATUS_SUCCESS;

	iowrite32(PFCE_VERSION | (PFCE_HMAC_SZ >> 2) << 8 | cmd << 16 |
		  PFCE_TAG << 24, desc);
	iowrite32(status_buf_dma, desc + 0x04);
	iowrite32((u32)keyslot << PFCE_KEY_SLOT_SHIFT |
		  hash_algo << PFCE_HASH_ALGO_SHIFT | flag, desc + 0x08);
	iowrite32(digest, desc + 0x0c);
	iowrite32(len, desc + 0x10);
	iowrite32(src, desc + 0x14);

	/* The token closes the descriptor, after the input address. */
	iowrite32(token, desc + 0x18);
}

/**
 * pfce_msg_hash_pack - build one plain hash descriptor in the MU buffer
 * @ctx: transport context
 * @hash_algo: hash to compute, one of PFCE_HASH_*
 * @src: DMA address of the input buffer
 * @len: payload length in bytes
 * @digest: DMA address the digest is written to
 * @slot: packing slot to write the descriptor into
 * @flag: descriptor flag bits, see PFCE_FLAG_*
 * @status_buf: per-request status buffer
 * @status_buf_dma: DMA address of @status_buf
 *
 * The same descriptor as an HMAC request, less the key: an unkeyed hash names
 * no key slot, so the upper half of the flag word is reserved and only the
 * hash selector is folded in alongside @flag. Written as a whole word rather
 * than through the HMAC packer with a zero slot, because a zero slot is a
 * valid key slot and the two requests mean different things by that field.
 *
 * There is no direction to choose: the engine only generates a digest for an
 * unkeyed hash, so the command id is fixed.
 *
 * Only writes the descriptor; the caller submits it with pfce_msg_push(). The
 * status buffer is preset to success because firmware writes it only when the
 * request fails.
 */
void pfce_msg_hash_pack(struct pfce_mu_ctx *ctx, u32 hash_algo, dma_addr_t src,
			u32 len, dma_addr_t digest, u32 slot, u8 flag,
			struct pfce_status_buf *status_buf,
			dma_addr_t status_buf_dma)
{
	void __iomem *desc = ctx->msg_buf + slot * PFCE_SLOT_SIZE;

	memset(status_buf, 0, sizeof(*status_buf));
	status_buf->status_code = PFCE_PACK_MSG_STATUS_SUCCESS;

	iowrite32(PFCE_VERSION | (PFCE_HASH_SZ >> 2) << 8 | PFCE_HASH << 16 |
		  PFCE_TAG << 24, desc);
	iowrite32(status_buf_dma, desc + 0x04);
	iowrite32(hash_algo << PFCE_HASH_ALGO_SHIFT | flag, desc + 0x08);
	iowrite32(digest, desc + 0x0c);
	iowrite32(len, desc + 0x10);
	iowrite32(src, desc + 0x14);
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
