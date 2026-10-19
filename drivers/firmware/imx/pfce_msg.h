/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * NXP PFCE (PRIME Fast Crypto Engine) - firmware message protocol
 *
 * Copyright 2026 NXP
 */

#ifndef __PFCE_MSG_H__
#define __PFCE_MSG_H__

#include <linux/types.h>

#include <linux/firmware/imx/se_api.h>

/* Control commands. Sizes are in bytes and include the header. */
#define PFCE_SERVICE_OPEN_REQ		0x10
#define PFCE_SERVICE_OPEN_REQ_SZ	0x04
#define PFCE_SERVICE_OPEN_RSP_SZ	0x08

#define PFCE_SERVICE_CLOSE_REQ		0x11
#define PFCE_SERVICE_CLOSE_REQ_SZ	0x04
#define PFCE_SERVICE_CLOSE_RSP_SZ	0x08

#define PFCE_GET_INFO_REQ		0x18
#define PFCE_GET_INFO_REQ_SZ		0x04
#define PFCE_GET_INFO_RSP_SZ		0x10

#define PFCE_LOAD_AES_KEY_REQ		0x41
#define PFCE_LOAD_AES_KEY_REQ_SZ	0x2C
#define PFCE_LOAD_AES_KEY_RSP_SZ	0x08

/*
 * Load a key into the HMAC key cache, which is separate from the AES one and
 * holds a key as long as the block size of the hash it is used with, so the
 * request is correspondingly longer. The algorithm the key belongs to is named
 * in the request, because the engine derives the padding from it.
 *
 * The request is a header word, a word naming the slot and the algorithm, the
 * key area, and a trailing checksum word.
 */
#define PFCE_LOAD_HMAC_KEY_REQ		0x45
#define PFCE_LOAD_HMAC_KEY_KEY_WORDS	34U
#define PFCE_LOAD_HMAC_KEY_REQ_SZ	\
	((3U + PFCE_LOAD_HMAC_KEY_KEY_WORDS) * sizeof(u32))
#define PFCE_LOAD_HMAC_KEY_RSP_SZ	0x08

/* Hand the slots named by the mask to the engine. */
#define PFCE_PUSH_REQ(mask)		(0xB0 | (mask))
#define PFCE_PUSH_REQ_SZ		0x04
#define PFCE_PUSH_RSP_SZ		0x0C

/* Response seen when the service is already open; harmless. */
#define PFCE_STATUS_ALREADY_OPEN	0x1529

/* Longest message the protocol defines, in words. */
#define PFCE_MSG_MAX_WORD		40U

#endif /* __PFCE_MSG_H__ */
