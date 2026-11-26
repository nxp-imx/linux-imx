/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright 2024-2025 NXP
 */

#ifndef ELE_FW_API_H
#define ELE_FW_API_H

#include <linux/hw_random.h>

#define MESSAGING_VERSION_7		0x7

#define SE_OPEN_SESS_REQ            0x10
#define SE_CLOSE_SESS_REQ           0x11
#define SE_CLOSE_SESS_REQ_SZ        0x08
#define SE_CLOSE_SESS_RSP_SZ        0x08

#define ELE_STORAGE_OPEN_REQ		0xE0
#define ELE_STORAGE_OPEN_RSP_SZ		0x0C
#define ELE_STORAGE_CLOSE_REQ		0xE1
#define ELE_STORAGE_CLOSE_REQ_SZ	0x08
#define ELE_STORAGE_CLOSE_RSP_SZ	0x08

#define ELE_INIT_FW_REQ                 0x17
#define ELE_INIT_FW_REQ_SZ              0x04
#define ELE_INIT_FW_RSP_SZ              0x08

#define ELE_GET_RANDOM_REQ		0xCD
#define ELE_GET_RANDOM_REQ_SZ		0x10
#define ELE_GET_RANDOM_RSP_SZ		0x08
#define ELE_RNG_MAX_SIZE		32

int ele_init_fw(struct se_if_priv *priv);
int ele_get_random(struct se_if_priv *priv, void *data, size_t len);
int ele_get_hwrng(struct hwrng *rng, void *data, size_t len, bool wait);
int se_close_session(struct se_if_priv *priv, u32 session_hdl);
int se_close_storage(struct se_if_priv *priv, u32 storage_hdl);

#endif /* ELE_FW_API_H */
