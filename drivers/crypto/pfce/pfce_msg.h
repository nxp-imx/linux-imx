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

/*
 * Key slots each PFCE key cache provides. The AES and HMAC caches are
 * independent banks of this depth. Firmware allocates from them, so this is
 * only the bound on a slot number it can return, not a count the driver hands
 * out from.
 */
#define PFCE_MAX_KEY_SLOTS		64U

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
 *
 * A GCM descriptor extends that again: after the four IV words it carries the
 * length and the address of the additional authenticated data, and it reuses
 * the digest word of the shared prefix as the address of the authentication
 * tag.
 *
 * Every one of them ends with the token of the key slot it names, so each is
 * one word longer than the fields above it would suggest. The engine rejects a
 * request whose token does not match the one it minted for that slot, which is
 * what stops a slot being used by anything that did not load it.
 */
#define PFCE_ECB_ENC		0x60
#define PFCE_ECB_DEC		0x61
#define PFCE_ECB_SZ		0x20
#define PFCE_CBC_ENC		0x64
#define PFCE_CBC_DEC		0x65
#define PFCE_CBC_SZ		0x30
#define PFCE_CTR_ENC		0x6C
#define PFCE_CTR_DEC		0x6D
#define PFCE_CTR_SZ		0x30
#define PFCE_GCM_ENC		0x68
#define PFCE_GCM_DEC		0x69
#define PFCE_GCM_SZ		0x38
#define PFCE_IV_SZ		0x10

/*
 * HMAC request descriptors. Shorter than any of the cipher ones: an HMAC
 * request names one input buffer and the place to put the digest, so it stops
 * after the input address and carries neither an output buffer nor an IV. The
 * token of the key slot follows, as it does for the cipher modes.
 *
 * Generate writes the digest at the digest address. Verify reads the expected
 * digest from there instead and reports the comparison through the status
 * buffer, so neither direction needs a second buffer.
 */
#define PFCE_HMAC_GEN		0x88
#define PFCE_HMAC_VRFY		0x89
#define PFCE_HMAC_SZ		0x1C

/*
 * Plain hash request descriptor. The same shape and size as an HMAC one, and
 * it differs in exactly one respect: an unkeyed hash names no key, so the flag
 * word has no key slot field and the whole of its upper half is reserved.
 *
 * There is only one command id, because a hash has no direction: it always
 * writes a digest at the digest address.
 */
#define PFCE_HASH		0x80
#define PFCE_HASH_SZ		0x18

/*
 * Hash algorithm of a request, in the flag word. The field is the one the
 * cipher modes leave at zero to ask for no digest at all.
 */
#define PFCE_HASH_ALGO_SHIFT	4

/*
 * AES chaining mode of a request. Selects the descriptor command ids, the
 * size declared in its header and whether it carries an IV; nothing else
 * about a request depends on it.
 *
 * PFCE_AES_CHAIN_HMAC is not a chaining mode at all, but it names the one
 * other descriptor shape the driver builds, so the request paths can keep
 * deciding everything from this one field. PFCE_AES_CHAIN_HASH is the same
 * shape again without a key, and is kept apart from it because the two differ
 * in which key cache, if any, a transform draws on.
 */
enum pfce_aes_chain_mode {
	PFCE_AES_CHAIN_ECB,
	PFCE_AES_CHAIN_CBC,
	PFCE_AES_CHAIN_CTR,
	PFCE_AES_CHAIN_GCM,
	PFCE_AES_CHAIN_HMAC,
	PFCE_AES_CHAIN_HASH,
};

/*
 * Request ids advance by this much per request. Firmware reports the id of the
 * last request in a push, so the others are derived by stepping back.
 */
#define PFCE_REQID_STEP		0x10

/* Position of the key slot in the descriptor flag word. */
#define PFCE_KEY_SLOT_SHIFT	16

/*
 * A GCM descriptor packs two more lengths into the flag word: the tag size
 * just above the flags, and the IV size in the top byte.
 */
#define PFCE_TAG_LEN_SHIFT	8
#define PFCE_IV_LEN_SHIFT	24

/*
 * Error class firmware reports in the second byte of the status buffer when a
 * request fails. Every failure rating shares the same low byte, so the class
 * is what says which failure it was; this is the one that means an
 * authentication tag did not verify, which is an ordinary outcome of a GCM
 * decrypt rather than a fault of the device.
 */
#define PFCE_EINFO_VERIFY_FAILED	0x60

/*
 * Error class reported when the token presented with a request does not match
 * the one firmware minted for the slot it names. Also reported for every later
 * use of a slot firmware wiped after repeated mismatches, so it is terminal
 * for the key rather than something to retry.
 */
#define PFCE_EINFO_TOKEN_MISMATCH	0x42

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
		       u8 keyslot, u32 token, const u8 *iv, dma_addr_t src,
		       dma_addr_t dst, u32 len, u32 slot, u8 flag,
		       struct pfce_status_buf *status_buf,
		       dma_addr_t status_buf_dma);
void pfce_msg_gcm_pack(struct pfce_mu_ctx *ctx, bool encrypt, u8 keyslot,
		       u32 token, const u8 *iv, u32 ivlen, dma_addr_t src,
		       dma_addr_t dst, u32 len, dma_addr_t tag, u32 taglen,
		       dma_addr_t aad, u32 aadlen, u32 slot, u8 flag,
		       struct pfce_status_buf *status_buf,
		       dma_addr_t status_buf_dma);
void pfce_msg_hmac_pack(struct pfce_mu_ctx *ctx, bool generate, u8 keyslot,
			u32 token, u32 hash_algo, dma_addr_t src, u32 len,
			dma_addr_t digest, u32 slot, u8 flag,
			struct pfce_status_buf *status_buf,
			dma_addr_t status_buf_dma);
void pfce_msg_hash_pack(struct pfce_mu_ctx *ctx, u32 hash_algo, dma_addr_t src,
			u32 len, dma_addr_t digest, u32 slot, u8 flag,
			struct pfce_status_buf *status_buf,
			dma_addr_t status_buf_dma);
void pfce_msg_set_irq(struct pfce_mu_ctx *ctx, u32 slot);
u32 pfce_msg_done_id(struct pfce_mu_ctx *ctx);

#endif /* _PFCE_MSG_H_ */
