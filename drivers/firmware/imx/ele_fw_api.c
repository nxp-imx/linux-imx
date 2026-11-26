// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright 2023-2025 NXP
 */

#include <linux/dma-mapping.h>
#include <linux/firmware/imx/se_api.h>
#include <linux/moduleparam.h>

#include "ele_common.h"
#include "ele_fw_api.h"

struct ele_rng_msg_data {
	u16 rsv;
	u16 flags;
	u32 data[2];
};

static bool ele_rng_reseed;
module_param(ele_rng_reseed, bool, 0444);
MODULE_PARM_DESC(ele_rng_reseed,
		 "Request a blocking TRNG reseed on every ELE get-random (default: off)");

int ele_init_fw(struct se_if_priv *priv)
{
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_api_msg *rx_msg __free(kfree) = NULL;
	int ret = 0;

	if (!priv) {
		ret = -EINVAL;
		goto exit;
	}

	tx_msg = kzalloc(ELE_INIT_FW_REQ_SZ, GFP_KERNEL);
	if (!tx_msg) {
		ret = -ENOMEM;
		goto exit;
	}

	rx_msg = kzalloc(ELE_INIT_FW_RSP_SZ, GFP_KERNEL);
	if (!rx_msg) {
		ret = -ENOMEM;
		goto exit;
	}

	ret = se_fill_cmd_msg_hdr(priv,
				  (struct se_msg_hdr *)&tx_msg->header,
				  ELE_INIT_FW_REQ,
				  ELE_INIT_FW_REQ_SZ,
				  false);
	if (ret)
		goto exit;

	ret = ele_msg_send_rcv(priv->priv_dev_ctx,
			       tx_msg,
			       ELE_INIT_FW_REQ_SZ,
			       rx_msg,
			       ELE_INIT_FW_RSP_SZ);
	if (ret < 0)
		goto exit;

	ret = se_val_rsp_hdr_n_status(priv,
				      rx_msg,
				      ELE_INIT_FW_REQ,
				      ELE_INIT_FW_RSP_SZ,
				      false);
exit:
	return ret;
}

/*
 * ele_get_random() - prepare and send the command to proceed
 *                    with a random number generation operation
 *
 * returns:  size of the random number generated
 */
int ele_get_random(struct se_if_priv *priv,
		   void *data, size_t len)
{
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_api_msg *rx_msg __free(kfree) = NULL;
	struct ele_rng_msg_data *rng_msg_data;
	dma_addr_t dst_dma;
	void *buf = NULL;
	int ret;

	if (!priv)
		return -EINVAL;

	if (!len)
		return 0;

	tx_msg = kzalloc(ELE_GET_RANDOM_REQ_SZ, GFP_KERNEL);
	if (!tx_msg)
		return -ENOMEM;

	rx_msg = kzalloc(ELE_GET_RANDOM_RSP_SZ, GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	ret = get_shared_mem_slot(priv->priv_dev_ctx, SE_IO_BUF_FLAGS_IS_OUTPUT,
				  len, &dst_dma, &buf);
	if (ret) {
		dev_err(priv->dev, "Failed to allocate buffer.\n");
		goto exit;
	}

	ret = se_fill_cmd_msg_hdr(priv,
				  (struct se_msg_hdr *)&tx_msg->header,
				  ELE_GET_RANDOM_REQ,
				  ELE_GET_RANDOM_REQ_SZ,
				  false);
	if (ret)
		goto exit;

	rng_msg_data = (struct ele_rng_msg_data *)tx_msg->data;
	/*
	 * bit 1 (blocking reseed): ELE waits until its TRNG is ready, then
	 * reseeds the DRBG once before generating the output.
	 *
	 * Off by default (ele_rng_reseed): the reseed puts ELE in the RROT
	 * state, where it does not service the SRC hardware handshake for up
	 * to ~12 ms, delaying MIX power transitions system-wide.
	 */
	if (ele_rng_reseed)
		rng_msg_data->flags = BIT(1);

	rng_msg_data->data[0] = dst_dma;
	rng_msg_data->data[1] = len;

	ret = ele_msg_send_rcv(priv->priv_dev_ctx,
			       tx_msg,
			       ELE_GET_RANDOM_REQ_SZ,
			       rx_msg,
			       ELE_GET_RANDOM_RSP_SZ);
	if (ret < 0)
		goto exit;

	ret = se_val_rsp_hdr_n_status(priv,
				      rx_msg,
				      ELE_GET_RANDOM_REQ,
				      ELE_GET_RANDOM_RSP_SZ,
				      false);
	if (!ret) {
		memcpy(data, buf, len);
		ret = len;
	}
exit:
	se_dev_ctx_shared_mem_cleanup(priv->priv_dev_ctx);

	return ret;
}

/*
 * se_close_session() - prepare and send the command to close session
 */
int se_close_session(struct se_if_priv *priv, u32 session_hdl)
{
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_api_msg *rx_msg __free(kfree) = NULL;
	int ret;

	if (!priv) {
		ret = -EINVAL;
		goto exit;
	}

	tx_msg = kzalloc(SE_CLOSE_SESS_REQ_SZ, GFP_KERNEL);
	if (!tx_msg) {
		ret = -ENOMEM;
		goto exit;
	}

	rx_msg = kzalloc(SE_CLOSE_SESS_RSP_SZ, GFP_KERNEL);
	if (!rx_msg) {
		ret = -ENOMEM;
		goto exit;
	}

	ret = se_fill_cmd_msg_hdr(priv,
				  (struct se_msg_hdr *)&tx_msg->header,
				  SE_CLOSE_SESS_REQ,
				  SE_CLOSE_SESS_REQ_SZ,
				  false);
	if (ret)
		goto exit;

	tx_msg->data[0] = session_hdl;
	ret = ele_msg_send_rcv(priv->priv_dev_ctx,
			       tx_msg,
			       SE_CLOSE_SESS_REQ_SZ,
			       rx_msg,
			       SE_CLOSE_SESS_RSP_SZ);
	if (ret < 0 && (ret != -EINTR))
		goto exit;

	ret = se_val_rsp_hdr_n_status(priv,
				      rx_msg,
				      SE_CLOSE_SESS_REQ,
				      SE_CLOSE_SESS_RSP_SZ,
				      false);
exit:
	return ret;
}

/*
 * se_close_storage() - prepare and send the command to close storage
 * @priv: SE interface private data.
 * @storage_hdl: storage handle returned by the storage open.
 *
 * Sent on the internal context, like se_close_session().
 *
 * Return: 0 if firmware closed the storage, a negative error otherwise.
 */
int se_close_storage(struct se_if_priv *priv, u32 storage_hdl)
{
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_api_msg *rx_msg __free(kfree) = NULL;
	int ret;

	if (!priv)
		return -EINVAL;

	tx_msg = kzalloc(ELE_STORAGE_CLOSE_REQ_SZ, GFP_KERNEL);
	if (!tx_msg)
		return -ENOMEM;

	rx_msg = kzalloc(ELE_STORAGE_CLOSE_RSP_SZ, GFP_KERNEL);
	if (!rx_msg)
		return -ENOMEM;

	ret = se_fill_cmd_msg_hdr(priv,
				  (struct se_msg_hdr *)&tx_msg->header,
				  ELE_STORAGE_CLOSE_REQ,
				  ELE_STORAGE_CLOSE_REQ_SZ,
				  false);
	if (ret)
		return ret;

	tx_msg->data[0] = storage_hdl;
	ret = ele_msg_send_rcv(priv->priv_dev_ctx,
			       tx_msg,
			       ELE_STORAGE_CLOSE_REQ_SZ,
			       rx_msg,
			       ELE_STORAGE_CLOSE_RSP_SZ);
	if (ret < 0 && ret != -EINTR)
		return ret;

	return se_val_rsp_hdr_n_status(priv,
				       rx_msg,
				       ELE_STORAGE_CLOSE_REQ,
				       ELE_STORAGE_CLOSE_RSP_SZ,
				       false);
}
