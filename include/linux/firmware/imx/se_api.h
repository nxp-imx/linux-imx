/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright 2024-2026 NXP
 */

#ifndef __SE_API_H__
#define __SE_API_H__

#include <linux/kconfig.h>
#include <linux/types.h>

#define SOC_ID_OF_IMX8ULP		0x084D
#define SOC_ID_OF_IMX8DXL		0xE
#define SOC_ID_OF_IMX8QM		0x1
#define SOC_ID_OF_IMX8QXP		0x2
#define SOC_ID_OF_IMX93			0x9300
#define SOC_ID_OF_IMX91			0x9100
#define SOC_ID_OF_IMX941		0x9410
#define SOC_ID_OF_IMX942		0x9420
#define SOC_ID_OF_IMX943		0x9430
#define SOC_ID_OF_IMX95			0x9500
#define SOC_ID_OF_IMX937		0x9370
#define SOC_ID_OF_IMX952		0x9520

/* To check if the SoC belongs to i.MX 94 family */
#define SOC_ID_OF_IMX94			0x9400
#define SOC_ID_MASK_IMX94		0xFF00

#define OTP_UNIQ_ID			0x01
#define OTFAD_CONFIG			0x2

void *imx_get_se_data_info(uint32_t soc_id, u32 idx);

int imx_se_write_fuse(void *se_if_data, uint16_t fuse_index,
		   u32 value, bool block);
int imx_se_voltage_change_req(void *se_if_data, void *regulator_soc_reg,
			      int new_uV, int tol_uV);
int imx_se_read_fuse(void *se_if_data,
		     uint16_t fuse_id, u32 *value);

#if IS_ENABLED(CONFIG_CRYPTO_DEV_PFCE)

/**
 * struct pfce_fw_info - capabilities reported by the PFCE firmware
 * @version_major: firmware major version
 * @version_minor: firmware minor version
 * @version_patch: firmware patch version
 * @fifo_entries: depth of the engine internal request FIFO
 */
struct pfce_fw_info {
	u8 version_major;
	u8 version_minor;
	u8 version_patch;
	u32 fifo_entries;
};

/*
 * Hash algorithm selector. Used both to name the algorithm an HMAC key
 * belongs to when it is loaded, and in the flag word of a request to say
 * which digest to compute.
 */
#define PFCE_HASH_NONE			0U
#define PFCE_HASH_SHA256		1U
#define PFCE_HASH_SHA384		2U
#define PFCE_HASH_SHA512		3U

/*
 * Longest HMAC key the engine takes, in bytes: the block size of the largest
 * hash it supports. A longer key is hashed down before being loaded, which is
 * what HMAC prescribes anyway.
 */
#define PFCE_HMAC_KEY_MAX		0x80

/*
 * Key cache a slot belongs to, as named in an unload request. The two caches
 * are independent banks, so a slot number only means something together with
 * the cache it came from.
 */
#define PFCE_KEY_TYPE_AES		0U
#define PFCE_KEY_TYPE_HMAC		1U

/**
 * struct pfce_key_ref - what the engine returns when a key is loaded
 * @slot: key cache slot firmware allocated for the key
 * @token: token firmware minted for @slot
 *
 * Firmware chooses the slot rather than taking one named by the caller, and
 * binds a random token to it. Both have to be presented together on every
 * later request that uses the key, so they are kept and passed around as one
 * value.
 */
struct pfce_key_ref {
	u32 slot;
	u32 token;
};

/*
 * Control messages of the PFCE crypto service. The handle is the one
 * imx_get_se_data_info() returns for the interface that service runs on.
 */
int pfce_msg_service_open(void *se_data);
void pfce_msg_service_close(void *se_data);
int pfce_msg_get_info(void *se_data, struct pfce_fw_info *info);
int pfce_msg_load_key(void *se_data, const u8 *key, unsigned int keylen,
		      struct pfce_key_ref *ref);
int pfce_msg_load_hmac_key(void *se_data, u32 hash_algo, const u8 *key,
			   unsigned int keylen, struct pfce_key_ref *ref);
int pfce_msg_unload_key(void *se_data, u32 keyslot, u32 key_type);
int pfce_msg_push(void *se_data, u8 mask, u32 *last_id);

#endif /* CONFIG_CRYPTO_DEV_PFCE */

#endif /* __SE_API_H__ */
