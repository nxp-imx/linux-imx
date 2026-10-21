// SPDX-License-Identifier: GPL-2.0+
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - firmware message protocol
 *
 * Builds the messages the engine understands and interprets the responses.
 * They are exchanged over the transport the secure enclave interfaces share,
 * so the engine carries no transport of its own.
 *
 * Copyright 2026 NXP
 */

#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <uapi/linux/se_ioctl.h>

#include "ele_common.h"
#include "pfce_msg.h"
#include "se_ctrl.h"

/*
 * Load-key request. The key is followed by a checksum word.
 *
 * The slot is not named: firmware allocates one and reports it back. The byte
 * that used to carry it is reserved, and the key length sits in the low byte
 * of the same word.
 */
struct pfce_load_key_req {
	struct se_msg_hdr hdr;
	u8 keylen;
	u8 reserved;
	u8 rfu[2];
	u32 key[PFCE_MSG_MAX_WORD - 2U];
} __packed;

/*
 * Load-key request of the HMAC cache. Same shape as the AES one, except that
 * the low byte names the hash algorithm the key belongs to rather than giving
 * a length, and the key area is long enough for the block size of the largest
 * hash supported.
 *
 * The key area is wider than the longest key the engine accepts, so that the
 * request is exactly the length the protocol declares; the tail is sent as
 * zeros.
 */
struct pfce_load_hmac_key_req {
	struct se_msg_hdr hdr;
	u8 hash_algo;
	u8 reserved;
	u8 rfu[2];
	u32 key[PFCE_LOAD_HMAC_KEY_KEY_WORDS];
	u32 crc;
} __packed;

static_assert(sizeof(struct pfce_load_hmac_key_req) ==
	      PFCE_LOAD_HMAC_KEY_REQ_SZ,
	      "PFCE HMAC load-key request must match the declared size");
static_assert(PFCE_HMAC_KEY_MAX <=
	      PFCE_LOAD_HMAC_KEY_KEY_WORDS * sizeof(u32),
	      "PFCE HMAC key area must hold the longest key accepted");

/*
 * The length and the algorithm are read from the low byte of the word after
 * the header. Asserted rather than trusted to the declaration order, because
 * naming them in the wrong byte is accepted by the compiler and rejected by
 * firmware only as an invalid key size.
 */
static_assert(offsetof(struct pfce_load_key_req, keylen) ==
	      sizeof(struct se_msg_hdr),
	      "PFCE key length must sit in the low byte of word 1");
static_assert(offsetof(struct pfce_load_hmac_key_req, hash_algo) ==
	      sizeof(struct se_msg_hdr),
	      "PFCE hash algorithm must sit in the low byte of word 1");

/*
 * Unload request. Names the slot and which of the two caches it belongs to,
 * and carries no token: the slot number alone is enough to wipe it.
 */
struct pfce_unload_key_req {
	struct se_msg_hdr hdr;
	u8 keyslot;
	u8 key_type;
	u8 rfu[2];
} __packed;

static_assert(sizeof(struct pfce_unload_key_req) == PFCE_UNLOAD_KEY_REQ_SZ,
	      "PFCE unload request must match the declared size");

/*
 * Exchange one message. The response status is reported separately from the
 * transport result, so a caller can tell a firmware refusal from a failure to
 * reach it.
 */
static int pfce_msg_send_rcv(struct se_if_priv *priv, void *tx_msg,
			     int tx_msg_sz, struct se_api_msg *rx_msg,
			     int exp_rx_msg_sz)
{
	int ret;

	ret = ele_msg_send_rcv(priv->priv_dev_ctx, tx_msg, tx_msg_sz,
			       rx_msg, exp_rx_msg_sz);

	return ret < 0 ? ret : 0;
}

/**
 * pfce_msg_service_open - open the firmware service
 * @se_data: handle for the secure-enclave interface to exchange messages on
 *
 * May sleep. Returns 0 on success or a negative errno.
 */
int pfce_msg_service_open(void *se_data)
{
	struct se_if_priv *priv = se_data;
	struct se_msg_hdr hdr = {};
	u32 rsp;
	int ret;

	if (!priv)
		return -EINVAL;

	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_SERVICE_OPEN_RSP_SZ, GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	se_fill_cmd_msg_hdr(priv, &hdr, PFCE_SERVICE_OPEN_REQ,
			    PFCE_SERVICE_OPEN_REQ_SZ, true);

	ret = pfce_msg_send_rcv(priv, &hdr, PFCE_SERVICE_OPEN_REQ_SZ, rx_msg,
				PFCE_SERVICE_OPEN_RSP_SZ);
	if (ret)
		return ret;

	rsp = rx_msg->data[0];

	/*
	 * A session left open by a previous driver instance is reusable, so
	 * treat "already open" as success. Tested before the response is
	 * validated, because the validator reports any unexpected status as a
	 * firmware failure and this one is routine.
	 */
	if ((rsp & 0xffff) == PFCE_STATUS_ALREADY_OPEN)
		return 0;

	ret = se_val_rsp_hdr_n_status(priv, rx_msg,
				      PFCE_SERVICE_OPEN_REQ, PFCE_SERVICE_OPEN_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to open service: status 0x%x\n", rsp);
		return -EIO;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(pfce_msg_service_open);

/**
 * pfce_msg_service_close - close the firmware service
 * @se_data: handle for the secure-enclave interface to exchange messages on
 *
 * May sleep.
 */
void pfce_msg_service_close(void *se_data)
{
	struct se_if_priv *priv = se_data;
	struct se_msg_hdr hdr = {};
	int ret;

	if (!priv)
		return;

	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_SERVICE_CLOSE_RSP_SZ, GFP_KERNEL);
	if (!rx_msg)
		return;

	se_fill_cmd_msg_hdr(priv, &hdr, PFCE_SERVICE_CLOSE_REQ,
			    PFCE_SERVICE_CLOSE_REQ_SZ, true);

	/*
	 * Only called while tearing the device down, so there is nothing left
	 * to recover; report the failure and carry on.
	 */
	ret = pfce_msg_send_rcv(priv, &hdr, PFCE_SERVICE_CLOSE_REQ_SZ, rx_msg,
				PFCE_SERVICE_CLOSE_RSP_SZ);
	if (ret)
		dev_err(priv->dev, "failed to close service: %d\n", ret);

	ret = se_val_rsp_hdr_n_status(priv, rx_msg,
				      PFCE_SERVICE_CLOSE_REQ, PFCE_SERVICE_CLOSE_RSP_SZ, true);
	if (ret)
		dev_err(priv->dev, "failed to close service: %d\n", ret);
}
EXPORT_SYMBOL_GPL(pfce_msg_service_close);

/**
 * pfce_msg_get_info - query firmware version and engine FIFO depth
 * @se_data: handle for the secure-enclave interface to exchange messages on
 * @info: filled in on success
 *
 * May sleep. Returns 0 on success or a negative errno.
 */
int pfce_msg_get_info(void *se_data, struct pfce_fw_info *info)
{
	struct se_if_priv *priv = se_data;
	struct se_msg_hdr hdr = {};
	u32 ver;
	int ret;

	if (!priv)
		return -EINVAL;

	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_GET_INFO_RSP_SZ, GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	se_fill_cmd_msg_hdr(priv, &hdr, PFCE_GET_INFO_REQ,
			    PFCE_GET_INFO_REQ_SZ, true);

	ret = pfce_msg_send_rcv(priv, &hdr, PFCE_GET_INFO_REQ_SZ, rx_msg,
				PFCE_GET_INFO_RSP_SZ);
	if (ret)
		return ret;

	ret = se_val_rsp_hdr_n_status(priv, rx_msg,
				      PFCE_GET_INFO_REQ, PFCE_GET_INFO_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to query info: status 0x%x\n",
			ret);
		return -EIO;
	}

	/* data[1]: [23:16] major, [15:8] minor, [7:0] patch. */
	ver = rx_msg->data[1];
	info->version_major = (ver >> 16) & 0xff;
	info->version_minor = (ver >> 8) & 0xff;
	info->version_patch = ver & 0xff;

	info->fifo_entries = rx_msg->data[2];

	return 0;
}
EXPORT_SYMBOL_GPL(pfce_msg_get_info);

/**
 * pfce_msg_load_key - install an AES key in an engine key slot
 * @se_data: handle for the secure-enclave interface to exchange messages on
 * @key: key material
 * @keylen: length of @key in bytes
 * @ref: filled in on success with the slot firmware chose and its token
 *
 * The key is held by the engine; requests refer to it by slot number and
 * token, never by the material. Firmware allocates the first free slot of the
 * AES cache rather than taking one named here, so the slot is an output: the
 * same cache is also fed by the enclave pushing a key from its own key store,
 * and the caller cannot know which slots that has taken.
 *
 * May sleep. Returns 0 on success or a negative errno.
 */
int pfce_msg_load_key(void *se_data, const u8 *key, unsigned int keylen,
		      struct pfce_key_ref *ref)
{
	struct se_if_priv *priv = se_data;
	struct pfce_load_key_req req = {};
	int ret;

	if (!priv || !ref)
		return -EINVAL;

	/*
	 * The response carries the slot and its token, neither of which is key
	 * material, so it does not need to be wiped before it is freed. Only
	 * the request, which holds the key, is zeroed below.
	 */
	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_LOAD_AES_KEY_RSP_SZ,
							  GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	se_fill_cmd_msg_hdr(priv, &req.hdr, PFCE_LOAD_AES_KEY_REQ,
			    PFCE_LOAD_AES_KEY_REQ_SZ, true);
	req.keylen = keylen;
	memcpy(req.key, key, keylen);

	/* The checksum occupies the last word of the request. */
	req.key[8] = se_add_msg_crc((u32 *)&req, PFCE_LOAD_AES_KEY_REQ_SZ);

	ret = pfce_msg_send_rcv(priv, &req, PFCE_LOAD_AES_KEY_REQ_SZ, rx_msg,
				PFCE_LOAD_AES_KEY_RSP_SZ);
	if (ret)
		goto out;

	/*
	 * Tested before the response is validated, because the validator
	 * reports any unexpected status as a firmware failure and an exhausted
	 * cache is an ordinary outcome the caller handles by not offloading.
	 */
	if ((rx_msg->data[0] & 0xffff) == PFCE_STATUS_NO_SLOTS) {
		ret = -ENOSPC;
		goto out;
	}

	ret = se_val_rsp_hdr_n_status(priv, rx_msg,
				      PFCE_LOAD_AES_KEY_REQ, PFCE_LOAD_AES_KEY_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to load key: status 0x%x\n", ret);
		goto out;
	}

	ref->slot = rx_msg->data[1];
	ref->token = rx_msg->data[2];

out:
	memzero_explicit(&req, sizeof(req));

	return ret;
}
EXPORT_SYMBOL_GPL(pfce_msg_load_key);

/**
 * pfce_msg_load_hmac_key - install an HMAC key in an engine key slot
 * @se_data: handle for the secure-enclave interface to exchange messages on
 * @hash_algo: hash the key belongs to, one of PFCE_HASH_*
 * @key: key material
 * @keylen: length of @key in bytes
 * @ref: filled in on success with the slot firmware chose and its token
 *
 * The HMAC key cache is separate from the AES one and is indexed by its own
 * slot numbers. The engine derives the inner and outer padding from
 * @hash_algo, so a key is bound to one hash and has to be reloaded to be used
 * with another.
 *
 * As for the AES cache, firmware allocates the slot and mints a token for it.
 *
 * May sleep. Returns 0 on success or a negative errno.
 */
int pfce_msg_load_hmac_key(void *se_data, u32 hash_algo, const u8 *key,
			   unsigned int keylen, struct pfce_key_ref *ref)
{
	struct se_if_priv *priv = se_data;
	struct pfce_load_hmac_key_req req = {};
	int ret;

	if (!priv || !ref)
		return -EINVAL;

	if (keylen > PFCE_HMAC_KEY_MAX)
		return -EINVAL;

	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_LOAD_HMAC_KEY_RSP_SZ,
							  GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	se_fill_cmd_msg_hdr(priv, &req.hdr, PFCE_LOAD_HMAC_KEY_REQ,
			    PFCE_LOAD_HMAC_KEY_REQ_SZ, true);
	req.hash_algo = hash_algo;
	memcpy(req.key, key, keylen);

	/* The checksum occupies the last word of the request. */
	req.crc = se_add_msg_crc((u32 *)&req, PFCE_LOAD_HMAC_KEY_REQ_SZ);

	ret = pfce_msg_send_rcv(priv, &req, PFCE_LOAD_HMAC_KEY_REQ_SZ, rx_msg,
				PFCE_LOAD_HMAC_KEY_RSP_SZ);
	if (ret)
		goto out;

	/* An exhausted cache is ordinary, exactly as for the AES one. */
	if ((rx_msg->data[0] & 0xffff) == PFCE_STATUS_NO_SLOTS) {
		ret = -ENOSPC;
		goto out;
	}

	ret = se_val_rsp_hdr_n_status(priv, rx_msg, PFCE_LOAD_HMAC_KEY_REQ,
				      PFCE_LOAD_HMAC_KEY_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to load HMAC key: status 0x%x\n", ret);
		goto out;
	}

	ref->slot = rx_msg->data[1];
	ref->token = rx_msg->data[2];

out:
	memzero_explicit(&req, sizeof(req));

	return ret;
}
EXPORT_SYMBOL_GPL(pfce_msg_load_hmac_key);

/**
 * pfce_msg_unload_key - wipe a key slot and the token bound to it
 * @se_data: handle for the secure-enclave interface to exchange messages on
 * @keyslot: slot to wipe
 * @key_type: cache the slot belongs to, PFCE_KEY_TYPE_AES or
 *	      PFCE_KEY_TYPE_HMAC
 *
 * The only way to free a slot before the engine is reset: a key stays loaded
 * across a close of the service, so a slot that is not unloaded is lost for
 * the lifetime of the engine.
 *
 * One command serves both caches, and it applies however the key got there,
 * including a key the enclave pushed from its own key store. No token is
 * presented, which is what lets this be called for a slot whose token is no
 * longer known.
 *
 * May sleep. Returns 0 on success or a negative errno.
 */
int pfce_msg_unload_key(void *se_data, u32 keyslot, u32 key_type)
{
	struct se_if_priv *priv = se_data;
	struct pfce_unload_key_req req = {};
	int ret;

	if (!priv)
		return -EINVAL;

	struct se_api_msg *rx_msg __free(kfree) = kzalloc(PFCE_UNLOAD_KEY_RSP_SZ,
							  GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	se_fill_cmd_msg_hdr(priv, &req.hdr, PFCE_UNLOAD_KEY_REQ,
			    PFCE_UNLOAD_KEY_REQ_SZ, true);
	req.keyslot = keyslot;
	req.key_type = key_type;

	ret = pfce_msg_send_rcv(priv, &req, PFCE_UNLOAD_KEY_REQ_SZ, rx_msg,
				PFCE_UNLOAD_KEY_RSP_SZ);
	if (ret)
		return ret;

	ret = se_val_rsp_hdr_n_status(priv, rx_msg, PFCE_UNLOAD_KEY_REQ,
				      PFCE_UNLOAD_KEY_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to unload key slot %u: status 0x%x\n",
			keyslot, ret);
		return -EIO;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(pfce_msg_unload_key);

/**
 * pfce_msg_push - hand the packed descriptors to the engine
 * @se_data: handle for the secure-enclave interface to exchange messages on
 * @mask: bitmask of packed slots, bit0 is the first slot
 * @last_id: on success, the id firmware gave the last request in the batch
 *
 * Returns once firmware has taken the descriptors into its request FIFO, which
 * is well before they complete. May sleep. Returns 0 on success or a negative
 * errno.
 */
int pfce_msg_push(void *se_data, u8 mask, u32 *last_id)
{
	u32 data[PFCE_PUSH_RSP_SZ >> 2] = {0};
	struct se_if_priv *priv = se_data;
	struct se_msg_hdr hdr = {};
	struct se_api_msg *rx_msg;
	int ret;

	if (!priv)
		return -EINVAL;

	rx_msg = (struct se_api_msg *)data;
	se_fill_cmd_msg_hdr(priv, &hdr, PFCE_PUSH_REQ(mask),
			    PFCE_PUSH_REQ_SZ, true);

	ret = pfce_msg_send_rcv(priv, &hdr, PFCE_PUSH_REQ_SZ, rx_msg,
				PFCE_PUSH_RSP_SZ);
	if (ret)
		return ret;

	ret = se_val_rsp_hdr_n_status(priv, rx_msg,
				      PFCE_PUSH_REQ(mask), PFCE_PUSH_RSP_SZ, true);
	if (ret) {
		dev_err(priv->dev, "failed to push batch: status 0x%x\n", ret);
		return -EIO;
	}

	/*
	 * Success means the batch is queued in the engine and the packing area
	 * can be reused; it does not mean the requests have completed.
	 */
	if (last_id)
		*last_id = rx_msg->data[1];

	return 0;
}
EXPORT_SYMBOL_GPL(pfce_msg_push);
