// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright 2024-2026 NXP
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dev_printk.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/firmware.h>
#include <linux/firmware/imx/se_api.h>
#include <linux/fs_struct.h>
#include <linux/genalloc.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sys_soc.h>
#include <uapi/linux/se_ioctl.h>

#include "ele_base_msg.h"
#include "ele_common.h"
#include "ele_fw_api.h"
#include "ele_trng.h"
#include "se_ctrl.h"
#include "seco_init.h"
#include "v2x_base_msg.h"
#include "v2x_common.h"

#define MAX_SOC_INFO_DATA_SZ		256
#define MBOX_TX_NAME			"tx"
#define MBOX_RX_NAME			"rx"
#define MBOX_TXDB_NAME			"txdb"
#define MBOX_RXDB_NAME			"rxdb"

#define SOC_ID_MASK_IMX937		0xFFF0
#define SOC_ID_MASK_IMX94X		0xFFF0
#define SOC_ID_MASK_IMX952		0xFFF0
#define SOC_ID_MASK_IMX95		0xFF00
/*
 * Default response timeout, in ms, for a plain command, used for the driver's
 * internal device context. Two bounds apply. It must stay well below the 120 s
 * hung-task watchdog threshold, so that a stalled firmware is reported as a
 * timeout by the driver rather than as a hung task by the kernel. It must also
 * stay above the slowest response a working firmware can give, because every
 * timeout opens the circuit breaker and makes the driver reject unrelated
 * commands until firmware answers. Measured on i.MX93 with the hardware RNG
 * running alongside a loaded enclave, 3000 ms is below that second bound: it
 * produced timeouts whose responses arrived 0.1 s to 2 s afterwards, which
 * 5000 ms does not.
 */
#define SE_RCV_MSG_DEFAULT_TIMEOUT	5000
#define SE_RCV_MSG_LONG_TIMEOUT		5000000
#define IMX_SE_LOG_PATH			"/var/lib/se_"

#define FW_NAME_SIZE			50

/* Primary HSM MU interface index */
#define SE_PRIMARY_HSM_INSTANCE		0

#define VAL_TO_REQ_LOADING_RUNTIME_FW	1

static int se_log;
static struct kobject *se_kobj;
/*
 * Response timeout, in ms, for the driver's internal device context.
 * Settable via sysfs and read at the start of each wait, so a write applies
 * to the next command rather than only to contexts created after it.
 */
static u32 se_rcv_msg_timeout = SE_RCV_MSG_DEFAULT_TIMEOUT;

static struct work_struct se_fw_load_work;

struct fw_info {
	u8 fw_name[FW_NAME_SIZE];
	bool is_fw_name_valid;
};

struct se_fw_img_name {
	struct fw_info prim_fw;
	struct fw_info secn_fw;
};

struct se_fw_load_info {
	struct se_fw_img_name se_fw_img_nm;
	bool is_fw_loaded;
	bool imem_mgmt;
	struct mutex inprogress;
	struct se_imem_buf imem;
};

struct se_if_node_info {
	u8 se_if_id;
	u8 se_if_did;
	struct se_if_defines if_defs;
	u8 *pool_name;
	uint32_t mu_buff_size;
	bool reserved_dma_ranges;
	/*
	 * Interfaces driven only from within the kernel set this, so that no
	 * character device is registered for them.
	 */
	bool no_misc_dev;
	int (*start_rng)(struct se_if_priv *priv);
	int (*init_trng)(struct se_if_priv *priv);
	int (*se_if_early_init)(struct se_if_priv *priv);
	int (*se_if_late_init)(struct se_if_priv *priv);
};

/* contains fixed information */
struct se_if_node_info_list {
	const u8 num_mu;
	const u16 soc_id;
	bool soc_register;
	int (*se_fetch_soc_info)(struct se_if_priv *priv, void *data);
	const struct se_if_node_info info[];
};

struct se_var_info {
	uint8_t board_type;
	u16 soc_id;
	u16 soc_rev;
	u32 fw_vers_word;
	u32 commit_sha1;
	struct se_fw_load_info load_fw;
};

static struct se_var_info var_se_info = {
	.board_type = 0,
	.soc_id = 0,
	.soc_rev = 0,
	.load_fw = {
		.is_fw_loaded = true,
		.imem_mgmt = false,
	},
};

static LIST_HEAD(priv_data_list);

static struct se_if_node_info_list imx8ulp_info = {
	.num_mu = 1,
	.soc_id = SOC_ID_OF_IMX8ULP,
	.soc_register = true,
	.se_fetch_soc_info = ele_fetch_soc_info,
	.info = {
			{
			.se_if_id = 0,
			.se_if_did = 7,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_HSM,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_7,
			},
			.pool_name = "sram",
			.reserved_dma_ranges = true,
			},
	},
};

static struct se_if_node_info_list imx93_info = {
	.num_mu = 1,
	.soc_id = SOC_ID_OF_IMX93,
	.soc_register = false,
	.se_fetch_soc_info = ele_fetch_soc_info,
	.info = {
			{
			.se_if_id = 0,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_HSM,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_7,
			},
			.reserved_dma_ranges = true,
			.start_rng = ele_start_rng,
			.init_trng = ele_trng_init,
			.se_if_early_init = NULL,
			.se_if_late_init = ele_late_init,
			},
	},
};

static struct se_if_node_info_list imx95_info = {
	.num_mu = 7,
	.soc_id = SOC_ID_OF_IMX95,
	.soc_register = false,
	.se_fetch_soc_info = ele_fetch_soc_info,
	.info = {
			{
			.se_if_id = 0,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_HSM,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_7,
			},
			.reserved_dma_ranges = true,
			.start_rng = ele_start_rng,
			.init_trng = ele_trng_init,
			.se_if_early_init = NULL,
			.se_if_late_init = v2x_late_init,
			},
			{
			.se_if_id = 1,
			.mu_buff_size = 64,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_DBG,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = v2x_start_rng,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 2,
			.mu_buff_size = 64,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SV,
				.se_instance_id = 0,
				.cmd_tag = 0x18,
				.rsp_tag = 0xe2,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 3,
			.mu_buff_size = 256,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SHE,
				.se_instance_id = 0,
				.cmd_tag = 0x1a,
				.rsp_tag = 0xe4,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 4,
			.mu_buff_size = 16,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 0,
				.cmd_tag = 0x1d,
				.rsp_tag = 0xe7,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 5,
			.mu_buff_size = 16,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 1,
				.cmd_tag = 0x1e,
				.rsp_tag = 0xe8,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			/*
			 * The crypto engine shares its message unit with
			 * Prime-SHE. Only one of the two can be enabled
			 * at a time. Driven from the crypto API alone,
			 * hence no character device.
			 */
			.se_if_id = 6,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_PFCE,
				.se_instance_id = 0,
				.cmd_tag = 0x1b,
				.rsp_tag = 0xe5,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.no_misc_dev = true,
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
	},
};

static struct se_if_node_info_list imx94_info = {
	.num_mu = 8,
	.soc_id = SOC_ID_OF_IMX94,
	.soc_register = false,
	.se_fetch_soc_info = ele_fetch_soc_info,
	.info = {
			{
			.se_if_id = 0,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_HSM,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_7,
			},
			.reserved_dma_ranges = true,
			.start_rng = ele_start_rng,
			.init_trng = ele_trng_init,
			.se_if_early_init = NULL,
			.se_if_late_init = v2x_late_init, // add ele_init_fw
			},
			{
			.se_if_id = 1,
			.mu_buff_size = 64,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_DBG,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = v2x_start_rng,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 2,
			.mu_buff_size = 256,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SHE,
				.se_instance_id = 0,
				.cmd_tag = 0x1a,
				.rsp_tag = 0xe4,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 3,
			.mu_buff_size = 64,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SHE,
				.se_instance_id = 1,
				.cmd_tag = 0x1a,
				.rsp_tag = 0xe4,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 4,
			.mu_buff_size = 64,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SV,
				.se_instance_id = 0,
				.cmd_tag = 0x18,
				.rsp_tag = 0xe2,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 5,
			.mu_buff_size = 16,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 0,
				.cmd_tag = 0x1d,
				.rsp_tag = 0xe7,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 6,
			.mu_buff_size = 16,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 1,
				.cmd_tag = 0x1e,
				.rsp_tag = 0xe8,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
			{
			/*
			 * The crypto engine shares its message unit with
			 * Prime-SHE. Only one of the two can be enabled
			 * at a time. Driven from the crypto API alone,
			 * hence no character device.
			 */
			.se_if_id = 7,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_PFCE,
				.se_instance_id = 0,
				.cmd_tag = 0x1b,
				.rsp_tag = 0xe5,
				.success_tag = ELE_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.no_misc_dev = true,
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = v2x_early_init,
			.se_if_late_init = NULL,
			},
	},
};

static struct se_if_node_info_list imx8dxl_info = {
	.num_mu = 7,
	.soc_id = SOC_ID_OF_IMX8DXL,
	.soc_register = false,
	.se_fetch_soc_info = seco_fetch_soc_info,
	.info = {
			{
			.se_if_id = 0,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_SHE,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_6,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 1,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_HSM,
				.se_instance_id = 0,
				.cmd_tag = 0x17,
				.rsp_tag = 0xe1,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_6,
				.fw_api_ver = MESSAGING_VERSION_6,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 2,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SV,
				.se_instance_id = 0,
				.cmd_tag = 0x18,
				.rsp_tag = 0xe2,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 3,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SV,
				.se_instance_id = 1,
				.cmd_tag = 0x19,
				.rsp_tag = 0xe3,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 4,
			.mu_buff_size = 16,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SHE,
				.se_instance_id = 0,
				.cmd_tag = 0x1a,
				.rsp_tag = 0xe4,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 5,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 0,
				.cmd_tag = 0x1d,
				.rsp_tag = 0xe7,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
			{
			.se_if_id = 6,
			.mu_buff_size = 0,
			.if_defs = {
				.se_if_type = SE_TYPE_ID_V2X_SG,
				.se_instance_id = 1,
				.cmd_tag = 0x1e,
				.rsp_tag = 0xe8,
				.success_tag = SECO_SUCCESS_IND,
				.base_api_ver = MESSAGING_VERSION_2,
				.fw_api_ver = MESSAGING_VERSION_2,
			},
			.reserved_dma_ranges = false,
			.start_rng = NULL,
			.init_trng = NULL,
			.se_if_early_init = imx_scu_init_fw,
			.se_if_late_init = NULL,
			},
	},
};

static const struct of_device_id se_match[] = {
	{ .compatible = "fsl,imx8ulp-se", .data = (void *)&imx8ulp_info},
	{ .compatible = "fsl,imx93-se", .data = (void *)&imx93_info},
	{ .compatible = "fsl,imx95-se", .data = (void *)&imx95_info},
	{ .compatible = "fsl,imx8dxl-se", .data = (void *)&imx8dxl_info},
	{ .compatible = "fsl,imx94-se", .data = (void *)&imx94_info},
	{},
};

/* Device attribute show/store functions */
static ssize_t timeout_count_show(struct device *dev,
				  struct device_attribute *attr,
				  char *buf)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", atomic_read(&priv->timeout_count));
}

static DEVICE_ATTR_RO(timeout_count);

static ssize_t abandon_count_show(struct device *dev,
				  struct device_attribute *attr,
				  char *buf)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", atomic_read(&priv->abandon_count));
}
static DEVICE_ATTR_RO(abandon_count);

static ssize_t recovery_count_show(struct device *dev,
				   struct device_attribute *attr,
				   char *buf)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", atomic_read(&priv->recovery_count));
}
static DEVICE_ATTR_RO(recovery_count);

static ssize_t circuit_breaker_state_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", atomic_read(&priv->fw_busy) ? "open" : "closed");
}
static DEVICE_ATTR_RO(circuit_breaker_state);

static void se_clear_fw_busy(struct se_if_priv *priv);

static ssize_t circuit_breaker_reset_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);

	/*
	 * Go through the same recovery as a late response, so that a handle
	 * firmware granted to a caller that has gone is still closed if the
	 * response did arrive. With no response recorded this just closes
	 * the breaker, wakes the waiters and retries the deferred closes.
	 */
	se_clear_fw_busy(priv);
	dev_info(dev, "Circuit breaker manually reset\n");

	return count;
}
static DEVICE_ATTR_WO(circuit_breaker_reset);

static struct attribute *se_dev_attrs[] = {
	&dev_attr_timeout_count.attr,
	&dev_attr_abandon_count.attr,
	&dev_attr_recovery_count.attr,
	&dev_attr_circuit_breaker_state.attr,
	&dev_attr_circuit_breaker_reset.attr,
	NULL,
};

static const struct attribute_group se_dev_attr_group = {
	.attrs = se_dev_attrs,
	.name = "ele_stats",  /* Creates a subdirectory */
};

/**
 * se_reserve_msg_if() - reserve the SE messaging interface for this task.
 * @priv: SE interface private data.
 *
 * Used by a flow that sends several messages which FW must see together,
 * such as the voltage change. While the reservation is held,
 * ele_msg_send_rcv() accepts commands only from the owning task; any
 * other caller waits killably until the reservation is released. A
 * second such flow sleeps here until the current owner releases.
 *
 * May sleep. Every call must be paired with se_release_msg_if().
 *
 * Return: 0, the reservation is held once this returns.
 */
int se_reserve_msg_if(struct se_if_priv *priv)
{
	unsigned long flags;

	mutex_lock(&priv->msg_excl_flow.msg_excl_flow_lock);
	/*
	 * The mutex makes this task the only reserver, so the owner is
	 * either NULL or already current. Publish it under msg_excl_lock so
	 * the lockless read in ele_msg_send_rcv() sees a whole pointer.
	 */
	spin_lock_irqsave(&priv->msg_excl_flow.msg_excl_lock, flags);
	priv->msg_excl_flow.msg_excl_owner = current;
	spin_unlock_irqrestore(&priv->msg_excl_flow.msg_excl_lock, flags);

	return 0;
}

/**
 * se_get_rcv_msg_timeout() - response deadline for a command on this context.
 * @dev_ctx: device context the command is sent on.
 *
 * Read once at the start of each wait rather than cached when the context is
 * created, so that a write to /sys/kernel/se/se_rcv_msg_timeout takes effect
 * on the next command instead of only on contexts opened afterwards.
 *
 * A user-space context keeps the long timeout while the settable value is
 * still at its default, because such a context may issue operations that
 * legitimately run for minutes and must not be held to the short deadline.
 * Once a different value has been written it governs these contexts too, so
 * that the deadline can be tuned at runtime. The driver's internal context
 * always follows the settable value.
 *
 * Return: the timeout in ms.
 */
u32 se_get_rcv_msg_timeout(struct se_if_device_ctx *dev_ctx)
{
	u32 timeout = READ_ONCE(se_rcv_msg_timeout);

	/*
	 * The default is what the value holds until someone writes to sysfs,
	 * so comparing against it is how "left alone" is distinguished from
	 * "deliberately set". Writing the default back is therefore not
	 * distinguishable from never having written at all, and leaves these
	 * contexts on the long timeout.
	 */
	if (dev_ctx->use_long_rcv_timeout && timeout == SE_RCV_MSG_DEFAULT_TIMEOUT)
		return SE_RCV_MSG_LONG_TIMEOUT;

	return timeout;
}

/* se_release_msg_if() - release a reservation from se_reserve_msg_if(). */
void se_release_msg_if(struct se_if_priv *priv)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->msg_excl_flow.msg_excl_lock, flags);
	priv->msg_excl_flow.msg_excl_owner = NULL;
	spin_unlock_irqrestore(&priv->msg_excl_flow.msg_excl_lock, flags);
	/* Let commands that were waiting for the interface proceed. */
	wake_up_all(&priv->msg_excl_flow.msg_excl_wq);
	mutex_unlock(&priv->msg_excl_flow.msg_excl_flow_lock);
}

char *get_se_if_name(u8 se_if_id)
{
	switch (se_if_id) {
	case SE_TYPE_ID_DBG: return SE_TYPE_STR_DBG;
	case SE_TYPE_ID_HSM: return SE_TYPE_STR_HSM;
	case SE_TYPE_ID_SHE: return SE_TYPE_STR_SHE;
	case SE_TYPE_ID_V2X_DBG: return SE_TYPE_STR_V2X_DBG;
	case SE_TYPE_ID_V2X_SHE: return SE_TYPE_STR_V2X_SHE;
	case SE_TYPE_ID_V2X_SV: return SE_TYPE_STR_V2X_SV;
	case SE_TYPE_ID_V2X_SG: return SE_TYPE_STR_V2X_SG;
	case SE_TYPE_ID_PFCE: return SE_TYPE_STR_PFCE;
	}

	return NULL;
}

/*
 * Writing the sysfs entry for -
 *
 * se_log: to enable/disable the SE logging
 * echo 1 > /sys/kernel/se/se_log // enable logging
 * echo 0 > /sys/kernel/se/se_log // disable logging
 *
 * se_rcv_msg_timeout: to change the rcv_msg timeout, in ms. It applies from
 *                     the next command sent, on contexts that already exist
 *                     as well as on ones opened later. Writing a value other
 *                     than the default applies it to user-space contexts too,
 *                     which otherwise use the long timeout for the operations
 *                     that take more time.
 * echo 180000 > /sys/kernel/se/se_rcv_msg_timeout
 *
 * se_load_fw: to trigger firmware load
 * echo 1 > /sys/kernel/se/se_load_fw
 */
static ssize_t se_store(struct kobject *kobj,
			struct kobj_attribute *attr,
			const char *buf, size_t count)
{
	int var, ret;

	ret = kstrtoint(buf, 10, &var);
	if (ret < 0) {
		pr_err("Failed to convert to int\n");
		return ret;
	}

	if (strcmp(attr->attr.name, "se_log") == 0) {
		se_log = var;
	} else if (strcmp(attr->attr.name, "se_rcv_msg_timeout") == 0) {
		if (var <= 0) {
			pr_err("Receive timeout must be a positive number of ms\n");
			return -EINVAL;
		}
		WRITE_ONCE(se_rcv_msg_timeout, var);
	} else if (strcmp(attr->attr.name, "se_load_fw") == 0) {
		if (var != VAL_TO_REQ_LOADING_RUNTIME_FW ) {
			pr_err("Invalid value. Write 1 to trigger firmware load\n");
			return -EINVAL;
		}
		if (var_se_info.load_fw.is_fw_loaded) {
			pr_info("Firmware already loaded\n");
			return count;
		}
		schedule_work(&se_fw_load_work);
	}

	return count;
}

/*
 * Reading the sysfs entry for -
 *
 * se_log: to know SE logging is enabled/disabled
 *
 * se_rcv_msg_timeout: to read the current rcv_msg timeout value, in ms
 *
 * se_load_fw: to check if firmware is loaded
 */
static ssize_t se_show(struct kobject *kobj,
		       struct kobj_attribute *attr,
		       char *buf)
{
	int var = 0;

	if (strcmp(attr->attr.name, "se_log") == 0)
		var = se_log;
	else if (strcmp(attr->attr.name, "se_rcv_msg_timeout") == 0)
		var = se_rcv_msg_timeout;
	else if (strcmp(attr->attr.name, "se_load_fw") == 0)
		var = var_se_info.load_fw.is_fw_loaded ? 1 : 0;

	return sysfs_emit(buf, "%d\n", var);
}

struct kobj_attribute se_log_attr = __ATTR(se_log, 0664,
					   se_show,
					   se_store);

struct kobj_attribute se_rcv_msg_timeout_attr = __ATTR(se_rcv_msg_timeout,
						       0664, se_show,
						       se_store);

struct kobj_attribute se_load_fw_attr = __ATTR(se_load_fw, 0664,
					       se_show,
					       se_store);

/* Expose sysfs attributes for se_log, se_rcv_msg_timeout, and se_load_fw */
static int se_sysfs_init(void)
{
	int ret = 0;

	/* Create kobject "se" located under /sys/kernel */
	se_kobj = kobject_create_and_add("se", kernel_kobj);
	if (!se_kobj) {
		pr_warn("kobject creation failed\n");
		ret = -ENOMEM;
		goto out;
	}

	/* Create file for the se_log attribute */
	if (sysfs_create_file(se_kobj, &se_log_attr.attr)) {
		pr_err("Failed to create se file\n");
		ret = -ENOMEM;
		goto out;
	}

	/* Create file for the se_rcv_msg_timeout attribute */
	if (sysfs_create_file(se_kobj, &se_rcv_msg_timeout_attr.attr)) {
		pr_err("Failed to create se_rcv_msg_timeout file\n");
		ret = -ENOMEM;
		goto out;
	}

	/* Create file for the se_load_fw attribute */
	if (sysfs_create_file(se_kobj, &se_load_fw_attr.attr)) {
		pr_err("Failed to create se_load_fw file\n");
		ret = -ENOMEM;
	}

out:
	if (ret)
		kobject_put(se_kobj);
	return ret;
}

static bool runtime_fw_status(struct se_if_priv *priv)
{
	/*
	 * Initializing to false as not sure if
	 * the run-time FW status can be fetched for the SoC.
	 */
	bool fw_prsnt_n_running = false;

	if (get_se_soc_id(priv) == SOC_ID_OF_IMX95 ||
	    (get_se_soc_id(priv) & SOC_ID_MASK_IMX94) == SOC_ID_OF_IMX94 ||
	    get_se_soc_id(priv) == SOC_ID_OF_IMX937 ||
	    get_se_soc_id(priv) == SOC_ID_OF_IMX952)
		fw_prsnt_n_running =
			(var_se_info.fw_vers_word & 0x1000000) ? true : false;

	return fw_prsnt_n_running;
}

/**
 * get_ele_fw_vers_word() - Get ELE firmware version word
 *
 * Return: Firmware version word on success, 0 on failure.
 */
u32 get_ele_fw_vers_word(void)
{
	return var_se_info.fw_vers_word;
}

/*
 * get_se_soc_id() - to fetch the soc_id of the platform
 *
 * @priv  : reference to the private data per SE MU interface.
 *
 * This function returns the SoC ID.
 *
 * Context: Other module, requiring to access the secure services based on SoC Id.
 *
 * Return: SoC Id of the device.
 */
uint32_t get_se_soc_id(struct se_if_priv *priv)
{
	const struct se_if_node_info_list *info_list
			= device_get_match_data(priv->dev);

	if (var_se_info.soc_rev)
		return var_se_info.soc_id;
	else
		return info_list->soc_id;

}

void *imx_get_se_data_info(uint32_t soc_id, u32 idx)
{
	const struct se_if_node_info_list *info_list;
	struct se_if_priv *priv;

	if ((soc_id & SOC_ID_MASK_IMX94) == SOC_ID_OF_IMX94)
		soc_id = SOC_ID_OF_IMX94;

	switch (soc_id) {
	case SOC_ID_OF_IMX8ULP:
		info_list = &imx8ulp_info; break;
	case SOC_ID_OF_IMX93:
		info_list = &imx93_info; break;
	case SOC_ID_OF_IMX95:
	case SOC_ID_OF_IMX937:
	case SOC_ID_OF_IMX952:
		info_list = &imx95_info; break;
	case SOC_ID_OF_IMX8DXL:
	case SOC_ID_OF_IMX8QXP:
		info_list = &imx8dxl_info; break;
	case SOC_ID_OF_IMX94:
		info_list = &imx94_info; break;
	default:
		return NULL;
	}

	if (idx >= info_list->num_mu) {
		pr_err("%s-<index>, acceptable index range is 0..%d\n",
			NODE_NAME,
			info_list->num_mu - 1);
		return NULL;
	}

	list_for_each_entry(priv, &priv_data_list, priv_data) {
		if (priv->if_defs == &info_list->info[idx].if_defs)
			return (void *)priv;
	}
	pr_err("No matching index found for soc_id = %d.", soc_id);

	return NULL;
}
EXPORT_SYMBOL_GPL(imx_get_se_data_info);

static struct se_fw_load_info *get_load_fw_instance(struct se_if_priv *priv)
{
	if (priv->if_defs->se_if_type != SE_TYPE_ID_HSM)
		return NULL;

	return &var_se_info.load_fw;
}

static char *get_soc_id_str(struct se_if_priv *priv)
{
	u32 soc_id = get_se_soc_id(priv);

	if ((soc_id & SOC_ID_MASK_IMX94) == SOC_ID_OF_IMX94)
		soc_id = SOC_ID_OF_IMX94;

	switch (soc_id) {
	case SOC_ID_OF_IMX8ULP:
		return "mx8ulp";
	case SOC_ID_OF_IMX95:
		return "mx95";
	case SOC_ID_OF_IMX94:
		return "mx94";
	case SOC_ID_OF_IMX937:
		return "mx937";
	case SOC_ID_OF_IMX952:
		return "mx952";
	default:
		return "Unknown SoC ID";
	}
}

static void get_fw_nm_in_rfs(struct se_if_priv *priv)
{
	if (get_se_soc_id(priv) == SOC_ID_OF_IMX8ULP) {
		strscpy(var_se_info.load_fw.se_fw_img_nm.prim_fw.fw_name,
			IMX_ELE_FW_DIR"mx8ulpa2-ahab-container.img",
			FW_NAME_SIZE);

		strscpy(var_se_info.load_fw.se_fw_img_nm.secn_fw.fw_name,
			IMX_ELE_FW_DIR"mx8ulpa2ext-ahab-container.img",
			FW_NAME_SIZE);

		var_se_info.load_fw.se_fw_img_nm.prim_fw.is_fw_name_valid = true;
		var_se_info.load_fw.se_fw_img_nm.secn_fw.is_fw_name_valid = true;
	} else if (get_se_soc_id(priv) == SOC_ID_OF_IMX95 ||
		   (get_se_soc_id(priv) & SOC_ID_MASK_IMX94) == SOC_ID_OF_IMX94 ||
		   get_se_soc_id(priv) == SOC_ID_OF_IMX937 ||
		   get_se_soc_id(priv) == SOC_ID_OF_IMX952) {
		sprintf(var_se_info.load_fw.se_fw_img_nm.secn_fw.fw_name,
			"%s%s%xruntime-ahab-container.img",
			IMX_ELE_FW_DIR,
			get_soc_id_str(priv),
			FIELD_GET(DEV_GETINFO_MAJ_VER_MASK,
				  var_se_info.soc_rev));
		var_se_info.load_fw.se_fw_img_nm.secn_fw.is_fw_name_valid = true;
	}
}

static u32 get_normalized_soc_id(u32 info_list_soc_id, u32 get_info_soc_id)
{
	/* Handle SOC-specific ID normalization */
	if (info_list_soc_id == SOC_ID_OF_IMX93)
		return get_info_soc_id;  /* iMX93 uses Get-Info value */

	if (info_list_soc_id == SOC_ID_OF_IMX95) {
		if ((get_info_soc_id & SOC_ID_MASK_IMX937) == SOC_ID_OF_IMX937)
			return SOC_ID_OF_IMX937;

		if ((get_info_soc_id & SOC_ID_MASK_IMX952) == SOC_ID_OF_IMX952)
			return SOC_ID_OF_IMX952;
	}

	if (info_list_soc_id == SOC_ID_OF_IMX94) {
		if ((get_info_soc_id & SOC_ID_MASK_IMX94X) == SOC_ID_OF_IMX941)
			return SOC_ID_OF_IMX941;

		if ((get_info_soc_id & SOC_ID_MASK_IMX94X) == SOC_ID_OF_IMX942)
			return SOC_ID_OF_IMX942;

		if ((get_info_soc_id & SOC_ID_MASK_IMX94X) == SOC_ID_OF_IMX943)
			return SOC_ID_OF_IMX943;
	}

	return info_list_soc_id;  /* Default to list value */
}

static int se_soc_info(struct se_if_priv *priv)
{
	const struct se_if_node_info_list *info_list = device_get_match_data(priv->dev);
	struct se_fw_load_info *load_fw = get_load_fw_instance(priv);
	struct soc_device_attribute *attr;
	struct ele_dev_info *s_info;
	struct soc_device *sdev;
	u8 data[MAX_SOC_INFO_DATA_SZ];
	int err = 0;

	/* This function should be called once.
	 * Check if the se_soc_rev is zero to continue.
	 */
	if (var_se_info.soc_rev)
		return err;

	if (info_list->se_fetch_soc_info) {
		err = info_list->se_fetch_soc_info(priv, &data);
		if (err < 0) {
			dev_err(priv->dev, "Failed to fetch SoC Info.");
			return err;
		}
		if (info_list->soc_id == SOC_ID_OF_IMX8DXL) {
			struct seco_soc_info *soc_data = (void *)data;

			var_se_info.board_type = soc_data->board_type;
			var_se_info.soc_id = soc_data->soc_id;
			var_se_info.soc_rev = soc_data->soc_rev;
		} else {
			err = ele_get_fw_version(priv, &var_se_info.fw_vers_word,
						 &var_se_info.commit_sha1);
			if (err)
				dev_err(priv->dev, "Failed to fetch FW version");

			s_info = (void *)data;

			var_se_info.board_type = 0;
			var_se_info.soc_id = get_normalized_soc_id(info_list->soc_id,
								   s_info->d_info.soc_id);

			var_se_info.soc_rev = s_info->d_info.soc_rev;
			if (load_fw)
				load_fw->imem.state = s_info->d_addn_info.imem_state;

			/* By default, there is no pending FW to be loaded.*/
			get_fw_nm_in_rfs(priv);
		}
	} else {
		dev_err(priv->dev, "Failed to fetch SoC revision.");
		if (info_list->soc_register)
			dev_err(priv->dev, "Failed to do SoC registration.");
		err = -EINVAL;
		return err;
	}

	if (!info_list->soc_register)
		return 0;

	attr = devm_kzalloc(priv->dev, sizeof(*attr), GFP_KERNEL);
	if (!attr)
		return -ENOMEM;

	if (FIELD_GET(DEV_GETINFO_MIN_VER_MASK, var_se_info.soc_rev))
		attr->revision = devm_kasprintf(priv->dev, GFP_KERNEL, "%x.%x",
						FIELD_GET(DEV_GETINFO_MIN_VER_MASK,
							  var_se_info.soc_rev),
						FIELD_GET(DEV_GETINFO_MAJ_VER_MASK,
							  var_se_info.soc_rev));
	else
		attr->revision = devm_kasprintf(priv->dev, GFP_KERNEL, "%x",
						FIELD_GET(DEV_GETINFO_MAJ_VER_MASK,
							  var_se_info.soc_rev));

	switch (get_se_soc_id(priv)) {
	case SOC_ID_OF_IMX8ULP:
		attr->soc_id = devm_kasprintf(priv->dev, GFP_KERNEL,
					      "i.MX8ULP");
		break;
	case SOC_ID_OF_IMX93:
		attr->soc_id = devm_kasprintf(priv->dev, GFP_KERNEL,
					      "i.MX93");
		break;
	}

	err = of_property_read_string(of_root, "model",
				      &attr->machine);
	if (err)
		return -EINVAL;

	attr->family = devm_kasprintf(priv->dev, GFP_KERNEL, "Freescale i.MX");

	attr->serial_number
		= devm_kasprintf(priv->dev, GFP_KERNEL, "%016llX",
				 GET_SERIAL_NUM_FROM_UID(s_info->d_info.uid, MAX_UID_SIZE >> 2));

	sdev = soc_device_register(attr);
	if (IS_ERR(sdev))
		return PTR_ERR(sdev);

	return 0;
}

static int se_load_firmware(struct se_if_priv *priv)
{
	struct se_fw_load_info *load_fw = get_load_fw_instance(priv);
	const struct firmware *fw;
	phys_addr_t se_fw_phyaddr;
	const u8 *se_img_file_to_load;
	u8 *se_fw_buf;
	int ret;

	if (!load_fw)
		return 0;

	guard(mutex)(&load_fw->inprogress);

	if (load_fw->is_fw_loaded)
		return 0;

	se_img_file_to_load = load_fw->se_fw_img_nm.secn_fw.fw_name;
	if (load_fw->se_fw_img_nm.prim_fw.is_fw_name_valid &&
			load_fw->imem.state == ELE_IMEM_STATE_BAD)
		se_img_file_to_load = load_fw->se_fw_img_nm.prim_fw.fw_name;

	do {
		ret = request_firmware(&fw, se_img_file_to_load, priv->dev);
		if (ret)
			goto exit;

		dev_info(priv->dev, "loading firmware %s\n", se_img_file_to_load);

		/* allocate buffer to store the SE FW */
		se_fw_buf = dma_alloc_coherent(priv->dev, fw->size,
				&se_fw_phyaddr, GFP_KERNEL);
		if (!se_fw_buf) {
			ret = -ENOMEM;
			goto exit;
		}

		memcpy(se_fw_buf, fw->data, fw->size);
		ret = ele_fw_authenticate(priv, se_fw_phyaddr);
		if (ret < 0) {
			dev_err(priv->dev,
					"Error %pe: Authenticate & load SE firmware %s.\n",
					ERR_PTR(ret),
					se_img_file_to_load);
			ret = -EPERM;
		}

		dma_free_coherent(priv->dev,
				  fw->size,
				  se_fw_buf,
				  se_fw_phyaddr);

		release_firmware(fw);
		fw = NULL;

		if (!ret && load_fw->imem.state == ELE_IMEM_STATE_BAD &&
				se_img_file_to_load == load_fw->se_fw_img_nm.prim_fw.fw_name)
			se_img_file_to_load = load_fw->se_fw_img_nm.secn_fw.fw_name;
		else
			se_img_file_to_load = NULL;

	} while (se_img_file_to_load);

	ret = ele_get_fw_version(priv, &var_se_info.fw_vers_word,
				 &var_se_info.commit_sha1);
	if (ret)
		dev_err(priv->dev, "Failed to fetch FW version");

	if (!ret) {
		/* ELE INIT FW not to be sent for SoC: i.MX8ULP and i.MX8DXL. */
		if (get_se_soc_id(priv) != SOC_ID_OF_IMX8ULP &&
		    get_se_soc_id(priv) != SOC_ID_OF_IMX8DXL) {
			ret = ele_init_fw(priv);
			if (ret) {
				dev_err(priv->dev, "ELE INIT FW failed.");
				ret = -EPERM;
			}
		}
		/* FW-version API(s) are mandated to be exchanged with FW,
		 * only after ele-init-fw().
		 */
		load_fw->is_fw_loaded = true;
	}
exit:
	return ret;
}

/* Work handler */
static void se_fw_load_work_handler(struct work_struct *work)
{
	struct se_if_priv *priv;
	int ret;

	priv = imx_get_se_data_info(var_se_info.soc_id, SE_PRIMARY_HSM_INSTANCE);
	if (!priv) {
		pr_err("Failed to get SE data\n");
		return;
	}

	ret = se_load_firmware(priv);
	if (ret)
		dev_err(priv->dev, "Firmware load failed: %d\n", ret);
	else
		dev_info(priv->dev, "Firmware loaded successfully\n");
}

#define NANO_SEC_PRN_LEN	9
#define SEC_PRN_LEN		5

#ifndef CONFIG_IMX_GKI_FIX
int se_dump_to_logfl(struct se_if_device_ctx *dev_ctx,
		     u8 caller_type, int buf_size,
		     const char *buf, ...)
{
	struct se_lg_fl_info *lg_fl_info = &dev_ctx->priv->lg_fl_info;
	u8 fmt_str[256] = "[%lld.%ld]: %s: %s: %s";
	const u8 *devname = dev_ctx->devname;
	int fmt_str_idx = strlen(fmt_str);
	const u8 *caller_type_str;
	u8 dump_ln[512] = {'\0'};
	u8 loc_buf[256] = {'\0'};
	u8 file_name[128] = {'\0'};
	struct timespec64 log_tm;
	bool is_hex = true;
	int dump_ln_len;
	ssize_t wret;
	int w_ct;
	va_list args;

	/* if logging is set to be disabled, return */
	if (!se_log)
		return 0;

	switch (caller_type) {
	case SE_DUMP_IOCTL_BUFS:
		caller_type_str = "_IOCTL";
		break;
	case SE_DUMP_MU_SND_BUFS:
		caller_type_str = "MU_SND";
		break;
	case SE_DUMP_MU_RCV_BUFS:
		caller_type_str = "MU_RCV";
		break;
	default:
		is_hex = false;
		caller_type_str = "SE_DBG";
		va_start(args, buf);
		buf_size = vsprintf(loc_buf, buf, args);
		va_end(args);
	}

	if (is_hex) {
		for (w_ct = 0; w_ct < buf_size >> 2; w_ct++) {
			fmt_str[fmt_str_idx] = '%';
			fmt_str_idx++;
			fmt_str[fmt_str_idx] = '0';
			fmt_str_idx++;
			fmt_str[fmt_str_idx] = '8';
			fmt_str_idx++;
			fmt_str[fmt_str_idx] = 'x';
			fmt_str_idx++;
			fmt_str[fmt_str_idx] = ' ';
			fmt_str_idx++;
		}
	}

	fmt_str[fmt_str_idx] = '\n';

	ktime_get_ts64(&log_tm);
	if (!lg_fl_info->lg_file) {
		task_lock(&init_task);
		get_fs_root(init_task.fs, &lg_fl_info->root);
		task_unlock(&init_task);

		sprintf(file_name, "%s%s_%d.%lld_%ld",
			IMX_SE_LOG_PATH,
			get_se_if_name(dev_ctx->priv->if_defs->se_if_type),
			dev_ctx->priv->if_defs->se_instance_id,
			log_tm.tv_sec,
			log_tm.tv_nsec);

		lg_fl_info->lg_file = file_open_root(&lg_fl_info->root,
						file_name,
						O_CREAT | O_WRONLY | O_SYNC,
						0);
		path_put(&lg_fl_info->root);
		if (IS_ERR(lg_fl_info->lg_file)) {
			dev_err(dev_ctx->priv->dev, "open file %s failed[%ld]\n",
				file_name, PTR_ERR(lg_fl_info->lg_file));

			wret = PTR_ERR(lg_fl_info->lg_file);
			lg_fl_info->lg_file = NULL;
			return wret;
		}
	}
	dump_ln_len = SEC_PRN_LEN + NANO_SEC_PRN_LEN +
			fmt_str_idx + strlen(devname) +
			strlen(caller_type_str) + buf_size;
	snprintf(dump_ln, dump_ln_len, fmt_str,
					log_tm.tv_sec,
					log_tm.tv_nsec,
					devname,
					caller_type_str,
					loc_buf,
					((uint32_t *)buf)[0], ((uint32_t *)buf)[1],
					((uint32_t *)buf)[2], ((uint32_t *)buf)[3],
					((uint32_t *)buf)[4], ((uint32_t *)buf)[5],
					((uint32_t *)buf)[6], ((uint32_t *)buf)[7],
					((uint32_t *)buf)[8], ((uint32_t *)buf)[9],
					((uint32_t *)buf)[10], ((uint32_t *)buf)[11],
					((uint32_t *)buf)[12], ((uint32_t *)buf)[13],
					((uint32_t *)buf)[14], ((uint32_t *)buf)[15]);

	wret = kernel_write(lg_fl_info->lg_file,
				dump_ln, dump_ln_len,
				&lg_fl_info->offset);
	if (wret < 0) {
		dev_err(dev_ctx->priv->dev,
			"Error writing log file: %s.\n",
			file_name);
	} else if (wret != dump_ln_len) {
		dev_err(dev_ctx->priv->dev,
			"Wrote only %ld bytes of %d writing to log file %s\n",
			wret, dump_ln_len, file_name);
	}

	return 0;
}
#endif

static int init_se_shared_mem(struct se_if_device_ctx *dev_ctx)
{
	struct se_shared_mem_mgmt_info *se_shared_mem_mgmt = &dev_ctx->se_shared_mem_mgmt;
	struct se_if_priv *priv = dev_ctx->priv;

	INIT_LIST_HEAD(&se_shared_mem_mgmt->pending_out);
	INIT_LIST_HEAD(&se_shared_mem_mgmt->pending_in);

	/*
	 * Allocate some memory for data exchanges with S40x.
	 * This will be used for data not requiring secure memory.
	 */
	se_shared_mem_mgmt->non_secure_mem.ptr
			= dma_alloc_coherent(priv->dev,
					     MAX_DATA_SIZE_PER_USER,
					     &se_shared_mem_mgmt->non_secure_mem.dma_addr,
					     GFP_KERNEL);
	if (!se_shared_mem_mgmt->non_secure_mem.ptr)
		return -ENOMEM;

	if (priv->flags & SCU_MEM_CFG) {
		if (imx_scu_mem_access(dev_ctx)) {
			dev_err(dev_ctx->priv->dev,
				"%s: Failed to share access to shared memory\n",
				dev_ctx->devname);
			return -EPERM;
		}
	}

	se_shared_mem_mgmt->non_secure_mem.size = MAX_DATA_SIZE_PER_USER;
	se_shared_mem_mgmt->non_secure_mem.pos = 0;

	return 0;
}

/*
 * se_ctx_is_stranded() - is firmware still owed this context's response?
 * @priv: SE interface private data.
 * @dev_ctx: context to test.
 *
 * True when the circuit breaker is open on behalf of this very context, so
 * firmware has a command of its own outstanding and may still be reading
 * the input staged in its shared buffer, or writing the response.
 *
 * This is the fact that decides whether that buffer may be touched. The
 * amount staged in it is not: se_dev_ctx_shared_mem_cleanup() resets pos,
 * and the callers run it first, so a test on pos always reports an idle
 * context.
 */
static bool se_ctx_is_stranded(struct se_if_priv *priv,
			       struct se_if_device_ctx *dev_ctx)
{
	unsigned long flags;
	bool stranded;

	spin_lock_irqsave(&priv->clbk_rx_lock, flags);
	stranded = atomic_read(&priv->fw_busy) &&
		   priv->fw_busy_info.dev_ctx == dev_ctx;
	spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

	return stranded;
}

/*
 * cleanup_se_shared_mem() - release a context's shared memory.
 * @dev_ctx: device context being torn down.
 * @reclaim: free the DMA buffer even if data is still staged for firmware.
 *
 * Firmware learns the address of the non-secure buffer from the input
 * descriptors staged in it, and keeps writing there for as long as it owes
 * a response. A client that timed out or was killed leaves the circuit
 * breaker open with exactly that debt outstanding, so freeing the buffer
 * on its behalf would hand firmware a DMA target that the allocator may
 * have given to someone else.
 *
 * With @reclaim false the buffer is therefore released only when nothing
 * is staged; otherwise it is deliberately abandoned. That leaks at most
 * MAX_DATA_SIZE_PER_USER per such client, which is the price of not
 * corrupting whatever would have been allocated in its place.
 *
 * @reclaim is for teardown, where the DMA configuration is about to go
 * away and the buffer has to be released whatever firmware still intends
 * to do with it.
 */
static void cleanup_se_shared_mem(struct se_if_device_ctx *dev_ctx, bool reclaim)
{
	struct se_shared_mem_mgmt_info *se_shared_mem_mgmt = &dev_ctx->se_shared_mem_mgmt;
	struct se_if_priv *priv = dev_ctx->priv;
	unsigned long flags;
	bool free_dma_buf;
	void *slot_taken;

	/* Unmap secure memory shared buffer. */
	if (se_shared_mem_mgmt->secure_mem.ptr)
		devm_iounmap(priv->dev,
				(void __iomem *)se_shared_mem_mgmt->secure_mem.ptr);

	se_shared_mem_mgmt->secure_mem.ptr = NULL;
	se_shared_mem_mgmt->secure_mem.dma_addr = 0;
	se_shared_mem_mgmt->secure_mem.size = 0;
	se_shared_mem_mgmt->secure_mem.pos = 0;

	/*
	 * Nothing was ever allocated, so there is nothing to free. Guards a
	 * probe that failed before init_se_shared_mem() succeeded.
	 */
	if (!se_shared_mem_mgmt->non_secure_mem.ptr)
		return;

	/*
	 * Firmware may still be reading this buffer, or about to write the
	 * response into it, exactly when it still owes this context an
	 * answer. Hand the buffer to the recovery in that case:
	 * se_clear_fw_busy() releases it once the response has arrived, by
	 * which point firmware is done with it. Only one context can be
	 * stranded at a time, because the breaker records the first timeout
	 * and refuses every command after it.
	 */
	free_dma_buf = reclaim || !se_ctx_is_stranded(priv, dev_ctx);

	if (free_dma_buf) {
		dma_free_coherent(priv->dev, MAX_DATA_SIZE_PER_USER,
				  se_shared_mem_mgmt->non_secure_mem.ptr,
				  se_shared_mem_mgmt->non_secure_mem.dma_addr);
	} else {
		spin_lock_irqsave(&priv->clbk_rx_lock, flags);
		slot_taken = priv->fw_busy_info.buf_ptr;
		if (!slot_taken) {
			priv->fw_busy_info.buf_ptr =
				se_shared_mem_mgmt->non_secure_mem.ptr;
			priv->fw_busy_info.buf_dma_addr =
				se_shared_mem_mgmt->non_secure_mem.dma_addr;
		}
		/*
		 * Stop matching this context. It is about to be freed, and
		 * kzalloc() can hand the same address to the next open(),
		 * which would then be taken for the stranded one. From here
		 * the parked buffer is the only record the recovery needs.
		 */
		priv->fw_busy_info.dev_ctx = NULL;
		spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

		if (slot_taken)
			dev_warn(priv->dev,
				 "%s: a buffer is already held for recovery, leaking this one.\n",
				 dev_ctx->devname);
		else
			dev_dbg(priv->dev,
				"%s: shared buffer held for recovery, ELE still owes a response.\n",
				dev_ctx->devname);
	}

	/*
	 * Drop the tracking either way. Where the buffer was handed over,
	 * this is what stops a later pass from freeing it a second time.
	 */
	se_shared_mem_mgmt->non_secure_mem.ptr = NULL;
	se_shared_mem_mgmt->non_secure_mem.dma_addr = 0;
	se_shared_mem_mgmt->non_secure_mem.size = 0;
	se_shared_mem_mgmt->non_secure_mem.pos = 0;
}

/* Need to copy the output data to user-device context.
 */
static int se_dev_ctx_cpy_out_data(struct se_if_device_ctx *dev_ctx)
{
	struct se_shared_mem_mgmt_info *se_shared_mem_mgmt = &dev_ctx->se_shared_mem_mgmt;
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_buf_desc *b_desc, *temp;
	bool do_cpy = true;

	list_for_each_entry_safe(b_desc, temp, &se_shared_mem_mgmt->pending_out, link) {
		if (b_desc->usr_buf_ptr && b_desc->shared_buf_ptr && do_cpy) {

			dev_dbg(priv->dev,
				"Copying output data to user.");
			if (do_cpy && copy_to_user(b_desc->usr_buf_ptr,
					 b_desc->shared_buf_ptr,
					 b_desc->size)) {
				dev_err(priv->dev,
					"Failure copying output data to user.");
				do_cpy = false;
			}
		}

		if (b_desc->shared_buf_ptr) {
			void *p = b_desc->shared_buf_ptr;

			/* use memset_io() for IO-mapped memory, memset() otherwise. */
			if (!virt_addr_valid(p))
				memset_io((void __iomem *)p, 0, b_desc->size);
			else
				memset(p, 0, b_desc->size);
		}

		list_del(&b_desc->link);
		kfree(b_desc);
	}

	return do_cpy ? 0 : -EFAULT;
}

/*
 * Clean the used Shared Memory space,
 * whether its Input Data copied from user buffers, or
 * Data received from FW.
 */
void se_dev_ctx_shared_mem_cleanup(struct se_if_device_ctx *dev_ctx)
{
	struct se_shared_mem_mgmt_info *se_shared_mem_mgmt = &dev_ctx->se_shared_mem_mgmt;
	struct list_head *pending_lists[] = {&se_shared_mem_mgmt->pending_in,
						&se_shared_mem_mgmt->pending_out};
	struct mu_mem_info *mu_mem = &dev_ctx->priv->mu_mem;
	struct se_buf_desc *b_desc, *temp;
	bool stranded;
	int i;

	/*
	 * Leave the staged data alone if firmware still owes this context a
	 * response: it may be reading the input out of these buffers, and
	 * zeroing them under it corrupts the command in flight. The
	 * descriptors are still released; only the contents are left.
	 */
	stranded = se_ctx_is_stranded(dev_ctx->priv, dev_ctx);

	for (i = 0; i < 2; i++) {
		list_for_each_entry_safe(b_desc, temp,
					 pending_lists[i], link) {

			if (b_desc->shared_buf_ptr && !stranded) {
				void *p = b_desc->shared_buf_ptr;

				/* use memset_io() for IO-mapped memory, memset() otherwise. */
				if (!virt_addr_valid(p))
					memset_io((void __iomem *)p, 0, b_desc->size);
				else
					memset(p, 0, b_desc->size);
			}

			list_del(&b_desc->link);
			kfree(b_desc);
		}
	}
	se_shared_mem_mgmt->secure_mem.pos = 0;
	se_shared_mem_mgmt->non_secure_mem.pos = 0;
	/* Release the mu_mem lock if this context holds it. */
	if (READ_ONCE(mu_mem->owner_dev_ctx) == dev_ctx) {
		lockdep_assert_held(&mu_mem->owner_lock);
		mu_mem->shared_mem.pos = 0;
		WRITE_ONCE(mu_mem->owner_dev_ctx, NULL);
		mutex_unlock(&mu_mem->owner_lock);
	}
}

static int add_b_desc_to_pending_list(void *shared_ptr_with_pos,
			       struct se_ioctl_setup_iobuf *io,
			       struct se_if_device_ctx *dev_ctx)
{
	struct se_shared_mem_mgmt_info *se_shared_mem_mgmt = &dev_ctx->se_shared_mem_mgmt;
	struct se_buf_desc *b_desc = NULL;

	b_desc = kzalloc(sizeof(*b_desc), GFP_KERNEL);
	if (!b_desc)
		return -ENOMEM;

	b_desc->shared_buf_ptr = shared_ptr_with_pos;
	b_desc->usr_buf_ptr = io->user_buf;
	b_desc->size = io->length;

	if (io->flags & SE_IO_BUF_FLAGS_IS_INPUT) {
		/*
		 * buffer is input:
		 * add an entry in the "pending input buffers" list so
		 * that copied data can be cleaned from shared memory
		 * later.
		 */
		list_add_tail(&b_desc->link, &se_shared_mem_mgmt->pending_in);
	} else {
		/*
		 * buffer is output:
		 * add an entry in the "pending out buffers" list so data
		 * can be copied to user space when receiving Secure-Enclave
		 * response.
		 */
		list_add_tail(&b_desc->link, &se_shared_mem_mgmt->pending_out);
	}

	return 0;
}

/* interface for managed res to unregister a character device */
static void if_misc_deregister(void *miscdevice)
{
	misc_deregister(miscdevice);
}

static int init_device_context(struct se_if_priv *priv, int ch_id,
			struct se_if_device_ctx **new_dev_ctx,
			const struct file_operations *se_if_fops)
{
	struct se_if_device_ctx *dev_ctx;
	int ret = 0;

	if (ch_id)
		dev_ctx = kzalloc(sizeof(*dev_ctx), GFP_KERNEL);
	else
		dev_ctx = devm_kzalloc(priv->dev, sizeof(*dev_ctx), GFP_KERNEL);

	if (!dev_ctx) {
		ret = -ENOMEM;
		return ret;
	}

	dev_ctx->priv = priv;

	if (ch_id)
		dev_ctx->devname = kasprintf(GFP_KERNEL, "%s%d_ch%d",
					     get_se_if_name(priv->if_defs->se_if_type),
					     priv->if_defs->se_instance_id,
					     ch_id);
	else
		dev_ctx->devname = devm_kasprintf(priv->dev, GFP_KERNEL, "%s%d_ch%d",
					     get_se_if_name(priv->if_defs->se_if_type),
					     priv->if_defs->se_instance_id,
					     ch_id);
	if (!dev_ctx->devname) {
		ret = -ENOMEM;
		if (ch_id)
			kfree(dev_ctx);

		return ret;
	}

	mutex_init(&dev_ctx->fops_lock);

	/*
	 * ch_id 0 is the driver's internal context, used for probe-time and
	 * PM transactions. Those are plain commands, so they keep the
	 * default timeout. A user-space context may issue long-running
	 * operations such as key generation or attestation, so it gets the
	 * long timeout. Which one applies is a property of the context, so a
	 * slow command on one cannot stretch another context's deadline.
	 */
	dev_ctx->use_long_rcv_timeout = ch_id != 0;

	*new_dev_ctx = dev_ctx;

	ret = init_se_shared_mem(dev_ctx);
	if (ret < 0) {
		kfree(dev_ctx->devname);
		kfree(dev_ctx);
		*new_dev_ctx = NULL;
		return ret;
	}

	if (ch_id) {
		list_add_tail(&dev_ctx->link, &priv->dev_ctx_list);
		priv->active_devctx_count++;

		return ret;
	}

	/*
	 * Interfaces driven only from within the kernel pass no file
	 * operations. They still need the context to exchange messages
	 * through, but no character device, so that they are not reachable
	 * from user space.
	 */
	if (!se_if_fops)
		return ret;

	/* Only for ch_id = 0:
	 * - register the misc device.
	 * - add action
	 */
	dev_ctx->miscdev = devm_kzalloc(priv->dev, sizeof(*dev_ctx->miscdev), GFP_KERNEL);
	if (!dev_ctx->miscdev) {
		ret = -ENOMEM;
		*new_dev_ctx = NULL;
		return ret;
	}

	dev_ctx->miscdev->name = dev_ctx->devname;
	dev_ctx->miscdev->minor = MISC_DYNAMIC_MINOR;
	dev_ctx->miscdev->fops = se_if_fops;
	dev_ctx->miscdev->parent = priv->dev;
	ret = misc_register(dev_ctx->miscdev);
	if (ret) {
		dev_err(priv->dev, "failed to register misc device %d\n",
			ret);
		return ret;
	}

	ret = devm_add_action(priv->dev, if_misc_deregister,
			      dev_ctx->miscdev);
	if (ret) {
		dev_err(priv->dev,
			"failed[%d] to add action to the misc-dev\n",
			ret);
		misc_deregister(dev_ctx->miscdev);
	}

	return ret;
}

static void se_forget_deferred_close(struct se_if_priv *priv, u32 sess_hdl);
static void se_forget_deferred_strg_close(struct se_if_priv *priv, u32 strg_hdl);

/*
 * check_cmd_rcvr_status() - command-receiver state of @dev_ctx.
 * @dev_ctx: context to check.
 *
 * Caller must hold priv->cmd_rcvr_lock.
 *
 * Return:
 *   0        - @dev_ctx is the registered command receiver
 *   -EBUSY   - another context is the command receiver
 *   -EINVAL  - @dev_ctx has no storage handle: storage is not open on it
 *   -ENXIO   - @dev_ctx holds a storage handle but is not registered yet
 */
int check_cmd_rcvr_status(struct se_if_device_ctx *dev_ctx)
{
	struct se_if_priv *priv = dev_ctx->priv;

	lockdep_assert_held(&priv->cmd_rcvr_lock);

	if (priv->cmd_receiver_clbk_hdl.dev_ctx == dev_ctx)
		return 0;

	if (priv->cmd_receiver_clbk_hdl.dev_ctx)
		return -EBUSY;

	if (!dev_ctx->strg_hdl)
		return -EINVAL;

	return -ENXIO;
}

/*
 * set_dev_ctx_as_command_receiver() - make @dev_ctx the command receiver.
 * @dev_ctx: context that has just opened storage.
 *
 * Firmware sends storage commands as soon as storage is open, so the
 * receiver is registered from the successful storage-open response rather
 * than from a separate ioctl, which left a window in which those commands
 * had nowhere to go. The buffer is published before the context, both under
 * clbk_rx_lock, so se_if_rx_callback() never sees a receiver without one.
 *
 * Return: 0 on success or if already registered, -EBUSY if another context
 * is the receiver, -EINVAL without a storage handle, -ENOMEM.
 */
int set_dev_ctx_as_command_receiver(struct se_if_device_ctx *dev_ctx)
{
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_clbk_handle *se_clbk_hdl = &priv->cmd_receiver_clbk_hdl;
	struct se_api_msg *new_rx_msg = NULL;
	void *stale_rx_msg = NULL;
	unsigned long flags;
	int ret;

	guard(mutex)(&priv->cmd_rcvr_lock);

	ret = check_cmd_rcvr_status(dev_ctx);
	if (ret != -ENXIO)
		return ret;

	new_rx_msg = kzalloc(MAX_NVM_MSG_LEN, GFP_KERNEL);
	if (!new_rx_msg)
		return -ENOMEM;

	spin_lock_irqsave(&priv->clbk_rx_lock, flags);
	stale_rx_msg = se_clbk_hdl->rx_msg;
	se_clbk_hdl->rx_msg = new_rx_msg;
	se_clbk_hdl->rx_msg_sz = MAX_NVM_MSG_LEN;
	reinit_completion(&se_clbk_hdl->done);
	se_clbk_hdl->dev_ctx = dev_ctx;
	spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

	/* No receiver was registered, so nothing can be using it. */
	kfree(stale_rx_msg);
#ifndef CONFIG_IMX_GKI_FIX
	se_dump_to_logfl(dev_ctx, SE_DUMP_KDEBUG_BUFS, 0,
			 "%s registered as command receiver", dev_ctx->devname);
#endif
	return 0;
}

/*
 * unset_dev_ctx_as_command_receiver() - retire @dev_ctx as command receiver.
 * @dev_ctx: context whose storage has been closed.
 *
 * Called once firmware has confirmed the storage close, so that firmware
 * sends no further storage command to this context, and when the context is
 * released. A no-op if @dev_ctx is not the receiver. Retires the context and
 * its buffer under clbk_rx_lock, so se_if_rx_callback() cannot pass its test
 * and then write into the buffer freed here, and wakes a reader still
 * waiting for a command.
 */
void unset_dev_ctx_as_command_receiver(struct se_if_device_ctx *dev_ctx)
{
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_clbk_handle *se_clbk_hdl = &priv->cmd_receiver_clbk_hdl;
	void *old_rx_msg;
	unsigned long flags;

	guard(mutex)(&priv->cmd_rcvr_lock);

	if (se_clbk_hdl->dev_ctx != dev_ctx)
		return;

	spin_lock_irqsave(&priv->clbk_rx_lock, flags);
	old_rx_msg = se_clbk_hdl->rx_msg;
	se_clbk_hdl->dev_ctx = NULL;
	se_clbk_hdl->rx_msg = NULL;
	se_clbk_hdl->rx_msg_sz = 0;
	spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

	kfree(old_rx_msg);
	complete_all(&se_clbk_hdl->done);
#ifndef CONFIG_IMX_GKI_FIX
	se_dump_to_logfl(dev_ctx, SE_DUMP_KDEBUG_BUFS, 0,
			 "%s unregistered as command receiver", dev_ctx->devname);
#endif
}

/*
 * manage_strg_hdl() - track storage open/close sent from user space.
 * @dev_ctx: context the command was sent on.
 * @rx_msg: firmware response, already checked by se_val_rsp_hdr_n_status().
 *
 * A successful storage open records the handle and registers @dev_ctx as
 * the command receiver. If another context is already the receiver, the
 * storage just opened is closed again so that firmware does not keep a
 * handle nobody serves. A successful storage close retires the receiver.
 *
 * Return: 0, or the registration error reported to user space.
 */
static int manage_strg_hdl(struct se_if_device_ctx *dev_ctx,
			   struct se_api_msg *rx_msg, u32 rx_msg_sz)
{
	struct se_if_priv *priv = dev_ctx->priv;
	int ret;

	switch (rx_msg->header.command) {
	case ELE_STORAGE_OPEN_REQ:
		/* The handle is data[1]; do not read past the caller's buffer. */
		if (rx_msg_sz < ELE_STORAGE_OPEN_RSP_SZ)
			return -EINVAL;
		dev_ctx->strg_hdl = rx_msg->data[1];
		/* Firmware reissued the handle: a queued close would end it. */
		se_forget_deferred_strg_close(priv, dev_ctx->strg_hdl);
		ret = set_dev_ctx_as_command_receiver(dev_ctx);
		if (ret) {
			dev_err(priv->dev,
				"%s: failed[%d] to register as command receiver.\n",
				dev_ctx->devname, ret);
			if (se_close_storage(priv, dev_ctx->strg_hdl))
				dev_err(priv->dev, "%s: failed to close storage 0x%x.\n",
					dev_ctx->devname, dev_ctx->strg_hdl);
			dev_ctx->strg_hdl = 0;
			return ret;
		}
		break;
	case ELE_STORAGE_CLOSE_REQ:
		unset_dev_ctx_as_command_receiver(dev_ctx);
		dev_ctx->strg_hdl = 0;
		break;
	}

	return 0;
}

static void manage_sess_hdl(struct se_if_device_ctx *dev_ctx, struct se_api_msg *rx_msg)
{
	if (rx_msg->header.command == SE_OPEN_SESS_REQ &&
	    rx_msg->data[0] == dev_ctx->priv->if_defs->success_tag) {
		dev_ctx->sess_hdl = rx_msg->data[1];
		se_forget_deferred_close(dev_ctx->priv, dev_ctx->sess_hdl);
	}

	if (rx_msg->header.command == SE_CLOSE_SESS_REQ &&
	    rx_msg->data[0] == dev_ctx->priv->if_defs->success_tag)
		dev_ctx->sess_hdl = 0;
}

static int se_ioctl_cmd_snd_rcv_rsp_handler(struct se_if_device_ctx *dev_ctx,
					    u64 arg)
{
	struct se_ioctl_cmd_snd_rcv_rsp_info cmd_snd_rcv_rsp_info = {0};
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_api_msg *rx_msg __free(kfree) = NULL;
	int rsp_status_err = 0;
	int err = 0;

	if (copy_from_user(&cmd_snd_rcv_rsp_info, (u8 __user *)arg,
			   sizeof(cmd_snd_rcv_rsp_info))) {
		dev_err(priv->dev,
			"%s: Failed to copy cmd_snd_rcv_rsp_info from user\n",
			dev_ctx->devname);
		err = -EFAULT;
		goto exit;
	}

	if (cmd_snd_rcv_rsp_info.tx_buf_sz < SE_MU_HDR_SZ) {
		dev_err(priv->dev,
			"%s: User buffer too small(%d < %d)\n",
			dev_ctx->devname,
			cmd_snd_rcv_rsp_info.tx_buf_sz,
			SE_MU_HDR_SZ);
		err = -ENOSPC;
		goto exit;
	}

	rx_msg = kzalloc(cmd_snd_rcv_rsp_info.rx_buf_sz, GFP_KERNEL);
	if (!rx_msg) {
		err = -ENOMEM;
		goto exit;
	}

	tx_msg = memdup_user(cmd_snd_rcv_rsp_info.tx_buf,
			     cmd_snd_rcv_rsp_info.tx_buf_sz);
	if (IS_ERR(tx_msg)) {
		err = PTR_ERR(tx_msg);
		goto exit;
	}

	if (tx_msg->header.tag != priv->if_defs->cmd_tag) {
		err = -EINVAL;
		goto exit;
	}

	/*
	 * One storage per context: a second open would make firmware allocate
	 * another handle while this context already holds one and is the
	 * command receiver for it, and the first handle would then be lost.
	 * Refuse it before it reaches firmware.
	 */
	if (tx_msg->header.command == ELE_STORAGE_OPEN_REQ && dev_ctx->strg_hdl) {
		dev_err(priv->dev, "%s: storage already open (0x%x).\n",
			dev_ctx->devname, dev_ctx->strg_hdl);
		err = -EEXIST;
		goto exit;
	}

	if (tx_msg->header.ver == priv->if_defs->fw_api_ver &&
	    get_load_fw_instance(priv) &&
	    !get_load_fw_instance(priv)->is_fw_loaded) {
		err = se_load_firmware(priv);
		if (err) {
			dev_err(priv->dev, "Could not send the message as FW is not loaded.");
			err = -EPERM;
			goto exit;
		}
	}

	err = ele_msg_send_rcv(dev_ctx,
			       tx_msg,
			       cmd_snd_rcv_rsp_info.tx_buf_sz,
			       rx_msg,
			       cmd_snd_rcv_rsp_info.rx_buf_sz);
	if (err < 0)
		goto exit;

	rsp_status_err
		= se_val_rsp_hdr_n_status(priv, rx_msg, tx_msg->header.command,
					  cmd_snd_rcv_rsp_info.rx_buf_sz,
					  tx_msg->header.ver
					     == priv->if_defs->fw_api_ver ? false : true);

	if (!rsp_status_err && (rx_msg->header.command == SE_OPEN_SESS_REQ ||
				rx_msg->header.command == SE_CLOSE_SESS_REQ))
		manage_sess_hdl(dev_ctx, rx_msg);

	if (!rsp_status_err && (rx_msg->header.command == ELE_STORAGE_OPEN_REQ ||
				rx_msg->header.command == ELE_STORAGE_CLOSE_REQ)) {
		err = manage_strg_hdl(dev_ctx, rx_msg,
				      cmd_snd_rcv_rsp_info.rx_buf_sz);
		if (err)
			goto exit;
	}

	dev_dbg(priv->dev,
		"%s: %s %s\n",
		dev_ctx->devname,
		__func__,
		"message received, start transmit to user");

	/* We may need to copy the output data to user before
	 * delivering the completion message.
	 */
	if (!rsp_status_err)
		err = se_dev_ctx_cpy_out_data(dev_ctx);

	/* Copy data from the buffer */
	print_hex_dump_debug("to user ", DUMP_PREFIX_OFFSET, 4, 4,
			     rx_msg,
			     cmd_snd_rcv_rsp_info.rx_buf_sz, false);

	if (copy_to_user(cmd_snd_rcv_rsp_info.rx_buf, rx_msg,
			 cmd_snd_rcv_rsp_info.rx_buf_sz)) {
		dev_err(priv->dev,
			"%s: Failed to copy to user\n",
			dev_ctx->devname);
		err = -EFAULT;
	}

exit:
	se_dev_ctx_shared_mem_cleanup(dev_ctx);

	if (copy_to_user((void __user *)arg, &cmd_snd_rcv_rsp_info,
			 sizeof(cmd_snd_rcv_rsp_info))) {
		dev_err(priv->dev,
			"%s: Failed to copy cmd_snd_rcv_rsp_info from user\n",
			dev_ctx->devname);
		err = -EFAULT;
	}

	return err;
}

static int se_ioctl_get_v2x_version(struct se_if_device_ctx *dev_ctx,
				    u64 arg)
{
	struct se_ioctl_get_v2x_version v2x_version = {0};
	struct se_if_priv *priv = dev_ctx->priv;

	if (v2x_get_version(priv, &v2x_version))
		return -EFAULT;

	if (v2x_version.commit_id &&
	    copy_to_user((u8 __user *)arg, &v2x_version, sizeof(v2x_version))) {
		dev_err(priv->dev,
			"%s: Failed to copy V2X version to user\n",
			dev_ctx->devname);
		return -EFAULT;
	}

	return 0;
}

static int se_ioctl_get_mu_info(struct se_if_device_ctx *dev_ctx,
				u64 arg)
{
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_if_node_info *info;
	struct se_ioctl_get_if_info if_info;
	int err = 0;

	info = container_of(priv->if_defs, typeof(*info), if_defs);

	if_info.se_if_id = 0;
	if_info.interrupt_idx = 0;
	if_info.tz = 0;
	if (get_se_soc_id(priv) == SOC_ID_OF_IMX8DXL ||
		get_se_soc_id(priv) == SOC_ID_OF_IMX8QXP) {
		if_info.se_if_id = info->se_if_id + 1;
		if (priv->if_defs->se_if_type > SE_TYPE_ID_SHE)
			if_info.se_if_id++;
	}

	if_info.did = info->se_if_did;
	if_info.cmd_tag = priv->if_defs->cmd_tag;
	if_info.rsp_tag = priv->if_defs->rsp_tag;
	if_info.success_tag = priv->if_defs->success_tag;
	if_info.base_api_ver = priv->if_defs->base_api_ver;
	if_info.fw_api_ver = priv->if_defs->fw_api_ver;

	dev_dbg(priv->dev,
		"%s: info [se_if_id: %d, irq_idx: %d, tz: 0x%x, did: 0x%x]\n",
			dev_ctx->devname,
			if_info.se_if_id, if_info.interrupt_idx,
			if_info.tz, if_info.did);

	if (copy_to_user((u8 __user *)arg, &if_info, sizeof(if_info))) {
		dev_err(priv->dev,
			"%s: Failed to copy mu info to user\n",
			dev_ctx->devname);
		err = -EFAULT;
		goto exit;
	}

exit:
	return err;
}

int get_shared_mem_slot(struct se_if_device_ctx *dev_ctx, uint32_t flags,
			u32 length, dma_addr_t *ele_dma_addr, void **ptr)
{
	struct se_shared_mem *shared_mem = NULL;
	struct mu_mem_info *mu_mem = NULL;
	u32 pos;

	/* Select the shared memory to be used for this buffer. */
	if (flags & SE_IO_BUF_FLAGS_USE_MU_BUF) {
		mu_mem = &dev_ctx->priv->mu_mem;
		/*
		 * Lockless read: READ_ONCE pairs with the WRITE_ONCE stores
		 * in se_dev_ctx_shared_mem_cleanup() to document intent and
		 * silence KCSAN.  owner_dev_ctx is only written while
		 * owner_lock is held, so once we hold the lock the value is
		 * stable.
		 */
		if (READ_ONCE(mu_mem->owner_dev_ctx) != dev_ctx) {
			/*
			 * owner_lock is acquired here and intentionally held
			 * across all subsequent SE_IOCTL_SETUP_IOBUF calls from
			 * this file descriptor.  It is released either by
			 * se_dev_ctx_shared_mem_cleanup() after the matching
			 * SE_IOCTL_CMD_SEND_RCV_RSP completes, when a
			 * SE_IOCTL_SETUP_IOBUF fails, or when the fd is
			 * closed.  This serialises concurrent contexts sharing
			 * the same MU memory buffer.
			 *
			 * pos is guaranteed zero whenever the lock is free
			 * (every release path resets it first), so the explicit
			 * reset here is intentionally omitted.
			 *
			 * -EINTR, not -ERESTARTSYS: a restarted call would
			 * re-issue only this buffer, after the failure has
			 * already dropped the buffers set up before it.
			 */
			if (mutex_lock_interruptible(&mu_mem->owner_lock))
				return -EINTR;
			WRITE_ONCE(mu_mem->owner_dev_ctx, dev_ctx);
		}
		shared_mem = &mu_mem->shared_mem;
	} else {
		if ((flags & SE_IO_BUF_FLAGS_USE_SEC_MEM) &&
		    (dev_ctx->priv->flags & SCU_MEM_CFG)) {
			/* App requires to use secure memory for this buffer.*/
			shared_mem = &dev_ctx->se_shared_mem_mgmt.secure_mem;
		} else {
			/* No specific requirement for this buffer. */
			shared_mem = &dev_ctx->se_shared_mem_mgmt.non_secure_mem;
		}
	}
	/* Check there is enough space in the shared memory. */
	dev_dbg(dev_ctx->priv->dev,
		"%s: req_size = %d, max_size= %d, curr_pos = %d",
		dev_ctx->devname,
		round_up(length, 8u),
		shared_mem->size, shared_mem->pos);

	if (shared_mem->size < shared_mem->pos ||
		round_up(length, 8u) > (shared_mem->size - shared_mem->pos)) {
		dev_err(dev_ctx->priv->dev,
			"%s: Not enough space in shared memory\n",
			dev_ctx->devname);
		/*
		 * Nothing is unwound here, not even with
		 * SE_IO_BUF_FLAGS_RESET_ON_ERROR: the ioctl handler drops the
		 * whole command on any failure, and releases the MU buffer
		 * lock only after this context's slots in it are cleared.
		 */
		return -ENOMEM;
	}

	/* Allocate space in shared memory. 8 bytes aligned. */
	pos = shared_mem->pos;
	shared_mem->pos += round_up(length, 8u);
	*ele_dma_addr = (u64)shared_mem->dma_addr + pos;
	*ptr = shared_mem->ptr + pos;

	if (dev_ctx->priv->flags & SCU_MEM_CFG) {
		if ((flags & SE_IO_BUF_FLAGS_USE_SEC_MEM) &&
		    !(flags & SE_IO_BUF_FLAGS_USE_SHORT_ADDR)) {
			/*Add base address to get full address.#TODO: Add API*/
			*ele_dma_addr += SECURE_RAM_BASE_ADDRESS_SCU;
			*ptr += SECURE_RAM_BASE_ADDRESS_SCU;
		}
	}

	/* Use virt_addr_valid() to distinguish IO-mapped from normal memory,
	 * consistent with every other memset site in this driver.  The earlier
	 * "mu_mem && shared_mem->pos" test was unreliable because pos is
	 * non-zero after the advance above, and zero on the very first alloc
	 * into an IO-mapped MU buffer.
	 */
	if (!virt_addr_valid(shared_mem->ptr + pos))
		memset_io((void __iomem *)(shared_mem->ptr + pos), 0, length);
	else
		memset(shared_mem->ptr + pos, 0, length);

	return 0;
}

/*
 * Copy a buffer of data to/from the user and return the address to use in
 * messages
 */
static int se_ioctl_setup_iobuf_handler(struct se_if_device_ctx *dev_ctx,
					u64 arg)
{
	struct se_ioctl_setup_iobuf io = {0};
	void *dma_buf_ptr = NULL;
	int err = 0;

	if (copy_from_user(&io, (u8 __user *)arg, sizeof(io))) {
		dev_err(dev_ctx->priv->dev,
			"%s: Failed copy iobuf config from user\n",
			dev_ctx->devname);
		err = -EFAULT;
		goto exit;
	}

	dev_dbg(dev_ctx->priv->dev,
		"%s: io [buf: %p(%d) flag: %x]\n",
		dev_ctx->devname,
		io.user_buf, io.length, io.flags);

	if (io.length == 0 || !io.user_buf) {
		/*
		 * Accept NULL pointers since some buffers are optional
		 * in FW commands. In this case we should return 0 as
		 * pointer to be embedded into the message.
		 * Skip all data copy part of code below.
		 */
		io.ele_addr = 0;
		goto copy;
	}

	err = get_shared_mem_slot(dev_ctx, io.flags, io.length, &io.ele_addr, &dma_buf_ptr);
	if (err)
		goto exit;

	if ((io.flags & SE_IO_BUF_FLAGS_IS_INPUT) ||
	    (io.flags & SE_IO_BUF_FLAGS_IS_IN_OUT)) {
		/*
		 * buffer is input:
		 * copy data from user space to this allocated buffer.
		 */
		if (copy_from_user(dma_buf_ptr, io.user_buf,
				   io.length)) {
			dev_err(dev_ctx->priv->dev,
				"%s: Failed copy data to shared memory\n",
				dev_ctx->devname);
			err = -EFAULT;
			goto exit;
		}
	}

	err = add_b_desc_to_pending_list(dma_buf_ptr,
					 &io,
					 dev_ctx);
	if (err < 0)
		dev_err(dev_ctx->priv->dev,
			"%s: Failed to allocate/link b_desc.",
			dev_ctx->devname);

copy:
	/* Provide the EdgeLock Enclave address to user space only if success.*/
	if (copy_to_user((u8 __user *)arg, &io, sizeof(io))) {
		dev_err(dev_ctx->priv->dev,
			"%s: Failed to copy iobuff setup to user.",
			dev_ctx->devname);
		err = -EFAULT;
		goto exit;
	}
exit:
	/*
	 * A failed SETUP_IOBUF aborts the whole command being built on this
	 * context, not just this one buffer.  The buffers set up before it
	 * are still linked on pending_in/pending_out, and nothing else
	 * releases them until the next CMD_SEND_RCV_RSP, read() or close().
	 * If user space gives up on the command instead of sending it, the
	 * next command on this fd would carry them along, and the copy-out
	 * after its response would write into the previous command's user
	 * buffers.  So drop every pending buffer and reset the pools now.
	 * User space must then build the command again from its first
	 * buffer.
	 *
	 * This slot is not linked on a pending list yet, so clear it here.
	 */
	if (err) {
		if (dma_buf_ptr) {
			if (!virt_addr_valid(dma_buf_ptr))
				memset_io((void __iomem *)dma_buf_ptr, 0, io.length);
			else
				memset(dma_buf_ptr, 0, io.length);
		}
		se_dev_ctx_shared_mem_cleanup(dev_ctx);
	}

	return err;
}

/* IOCTL to provide SoC information */
static int se_ioctl_get_se_soc_info_handler(struct se_if_device_ctx *dev_ctx,
					     u64 arg)
{
	struct se_ioctl_get_soc_info soc_info;
	int err = -EINVAL;

	soc_info.soc_id = var_se_info.soc_id;
	soc_info.soc_rev = var_se_info.soc_rev;
	soc_info.board_type = var_se_info.board_type;

	err = (int)copy_to_user((u8 __user *)arg, (u8 *)(&soc_info), sizeof(soc_info));
	if (err) {
		dev_err(dev_ctx->priv->dev,
			"%s: Failed to copy soc info to user\n",
			dev_ctx->devname);
		err = -EFAULT;
		goto exit;
	}

exit:
	return err;
}

/* Configure the shared memory according to user config */
static int se_ioctl_shared_mem_cfg_handler(struct file *fp,
					   struct se_if_device_ctx *dev_ctx,
					   unsigned long arg)
{
	struct se_ioctl_shared_mem_cfg cfg;
	int err = -EINVAL;

	/* Check if not already configured. */
	if (dev_ctx->se_shared_mem_mgmt.secure_mem.dma_addr != 0u) {
		dev_err(dev_ctx->priv->dev, "Shared memory not configured\n");
		return err;
	}

	err = (int)copy_from_user(&cfg, (u8 *)arg, sizeof(cfg));
	if (err) {
		dev_err(dev_ctx->priv->dev, "Fail copy memory config\n");
		err = -EFAULT;
		return err;
	}

	dev_dbg(dev_ctx->priv->dev, "cfg offset: %u(%d)\n", cfg.base_offset, cfg.size);

	err = imx_scu_sec_mem_cfg(fp, cfg.base_offset, cfg.size);
	if (err) {
		dev_err(dev_ctx->priv->dev, "Failt to map memory\n");
		err = -ENOMEM;
		return err;
	}

	return err;
}

static int se_ioctl_signed_msg_handler(struct file *fp,
				       struct se_if_device_ctx *dev_ctx,
				       unsigned long arg)
{
	struct se_ioctl_signed_message msg;
	int err;

	err = copy_from_user(&msg, (u8 *)arg, sizeof(msg));
	if (err) {
		dev_err(dev_ctx->priv->dev, "Failed to copy from user: %d\n", err);
		return -EFAULT;
	}

	err = imx_scu_signed_msg(fp, msg.message, msg.msg_size, &msg.error_code);
	if (err) {
		dev_err(dev_ctx->priv->dev,
			"Failed to send signed message: %d\n",
			err);
		return err;
	}

	err = copy_to_user((u8 *)arg, &msg, sizeof(msg));
	if (err) {
		dev_err(dev_ctx->priv->dev, "Failed to copy to user: %d\n", err);
		return -EFAULT;
	}

	return err;
}

/* IOCTL to provide request and response timestamps from FW for a crypto
 * operation
 */
static int se_ioctl_get_time(struct se_if_device_ctx *dev_ctx, unsigned long arg)
{
	int err = -EINVAL;
	struct se_time_frame time_frame;

	time_frame.t_start = dev_ctx->time_frame.t_start;
	time_frame.t_end = dev_ctx->time_frame.t_end;
	err = (int)copy_to_user((u8 *)arg, (u8 *)(&time_frame), sizeof(time_frame));
	if (err) {
		dev_err(dev_ctx->priv->dev,
			"%s: Failed to copy timer to user\n",
			dev_ctx->devname);
		err  = -EFAULT;
		goto exit;
	}
exit:
	return err;
}


/*
 * File operations for user-space
 */

/* Write a message to the MU. */
static ssize_t se_if_fops_write(struct file *fp, const char __user *buf,
				size_t size, loff_t *ppos)
{
	struct se_if_device_ctx *dev_ctx = fp->private_data;
	struct se_api_msg *tx_msg __free(kfree) = NULL;
	struct se_if_priv *priv = dev_ctx->priv;
	int err;

	dev_dbg(priv->dev,
		"%s: write from buf (%p)%zu, ppos=%lld\n",
		dev_ctx->devname,
		buf, size, ((ppos) ? *ppos : 0));

	if (mutex_lock_interruptible(&dev_ctx->fops_lock))
		return -EBUSY;

	if (dev_ctx != priv->cmd_receiver_clbk_hdl.dev_ctx) {
		err = -EINVAL;
		goto exit;
	}

	if (size < SE_MU_HDR_SZ) {
		dev_err(priv->dev,
			"%s: User buffer too small(%zu < %d)\n",
			dev_ctx->devname,
			size, SE_MU_HDR_SZ);
		err = -ENOSPC;
		goto exit;
	}

	tx_msg = memdup_user(buf, size);
	if (IS_ERR(tx_msg)) {
		err = PTR_ERR(tx_msg);
		goto exit;
	}

	print_hex_dump_debug("from user ", DUMP_PREFIX_OFFSET, 4, 4,
			     tx_msg, size, false);

	err = ele_msg_send(dev_ctx, tx_msg, size);
	if (err < 0)
		goto exit;
exit:
	mutex_unlock(&dev_ctx->fops_lock);
	return err;
}

/*
 * Read a message from the MU.
 * Blocking until a message is available.
 */
static ssize_t se_if_fops_read(struct file *fp, char __user *buf,
			       size_t size, loff_t *ppos)
{
	struct se_if_device_ctx *dev_ctx = fp->private_data;
	struct se_if_priv *priv = dev_ctx->priv;
	int err;

	dev_dbg(priv->dev,
		"%s: read to buf %p(%zu), ppos=%lld\n",
		dev_ctx->devname,
		buf, size, ((ppos) ? *ppos : 0));

	if (mutex_lock_interruptible(&dev_ctx->fops_lock))
		return -EBUSY;

	if (dev_ctx != priv->cmd_receiver_clbk_hdl.dev_ctx) {
		err = -EINVAL;
		goto exit;
	}

	err = ele_msg_rcv(dev_ctx, &priv->cmd_receiver_clbk_hdl);
	if (err < 0) {
		dev_err(priv->dev,
			"%s: Err[0x%x]:Interrupted by signal.\n",
			dev_ctx->devname, err);
		dev_dbg(priv->dev,
			"Current active dev-ctx count = %d.\n",
			dev_ctx->priv->active_devctx_count);
		goto exit;
	}

	/* We may need to copy the output data to user before
	 * delivering the completion message.
	 */
	err = se_dev_ctx_cpy_out_data(dev_ctx);
	if (err < 0)
		goto exit;

	/* Copy data from the buffer */
	print_hex_dump_debug("to user ", DUMP_PREFIX_OFFSET, 4, 4,
			     priv->cmd_receiver_clbk_hdl.rx_msg,
			     priv->cmd_receiver_clbk_hdl.rx_msg_sz,
			     false);

	if (copy_to_user(buf, priv->cmd_receiver_clbk_hdl.rx_msg,
			 priv->cmd_receiver_clbk_hdl.rx_msg_sz)) {
		dev_err(priv->dev,
			"%s: Failed to copy to user\n",
			dev_ctx->devname);
		err = -EFAULT;
	}
	err = priv->cmd_receiver_clbk_hdl.rx_msg_sz;
exit:
	priv->cmd_receiver_clbk_hdl.rx_msg_sz = 0;

	se_dev_ctx_shared_mem_cleanup(dev_ctx);

	mutex_unlock(&dev_ctx->fops_lock);
	return err;
}

/* Open a character device. */
static int se_if_fops_open(struct inode *nd, struct file *fp)
{
	struct miscdevice *miscdev = fp->private_data;
	struct se_if_priv *priv = dev_get_drvdata(miscdev->parent);
	struct se_if_device_ctx *misc_dev_ctx = priv->priv_dev_ctx;
	struct se_if_device_ctx *dev_ctx;
	int err = 0;

	if (mutex_lock_interruptible(&misc_dev_ctx->fops_lock))
		return -EBUSY;

	priv->dev_ctx_mono_count++;
	err = init_device_context(priv,
				  priv->dev_ctx_mono_count ?
					priv->dev_ctx_mono_count
					: priv->dev_ctx_mono_count++,
				  &dev_ctx, NULL);
	if (err) {
		dev_err(priv->dev,
			"Failed[0x%x] to create device contexts.\n",
			err);
		goto exit;
	}
#ifndef CONFIG_IMX_GKI_FIX
	se_dump_to_logfl(dev_ctx,
			 SE_DUMP_KDEBUG_BUFS, 0,
			 "IOCTL: %s", __func__);
#endif
	fp->private_data = dev_ctx;

exit:
	mutex_unlock(&misc_dev_ctx->fops_lock);
	return err;
}

/*
 * se_mark_fw_busy() - open the circuit breaker and park the stranded context.
 * @priv: SE interface private data.
 * @dev_ctx: context whose command is being abandoned.
 *
 * Called with clbk_rx_lock held, from the task that gave up on a response.
 * Firmware still owes that response, so the breaker stays open until it
 * arrives. Park the context, and a copy of its name, so that
 * se_clear_fw_busy() can later tell what the command left behind: the
 * context itself may be freed before the response turns up.
 *
 * Only the first timeout is recorded. A second one while the breaker is
 * already open belongs to a command that was refused, so it stranded
 * nothing of its own.
 */
void se_mark_fw_busy(struct se_if_priv *priv, struct se_if_device_ctx *dev_ctx)
{
	struct fw_busy_info *fbusy = &priv->fw_busy_info;

	lockdep_assert_held(&priv->clbk_rx_lock);

	if (!atomic_xchg(&priv->fw_busy, 1)) {
		fbusy->dev_ctx = dev_ctx;
		fbusy->have_rsp = false;
		if (dev_ctx && dev_ctx->devname)
			strscpy(fbusy->devname, dev_ctx->devname,
				sizeof(fbusy->devname));
		else
			fbusy->devname[0] = '\0';
	}
}

/*
 * se_snapshot_late_rsp() - keep the response that closed the breaker.
 * @priv: SE interface private data.
 * @msg: the firmware message, as handed to the mailbox callback.
 * @msg_sz: its length in bytes.
 *
 * Called from the mailbox interrupt with clbk_rx_lock held. The task that
 * sent this command has gone, so the message is about to be dropped; copy
 * what se_clear_fw_busy() needs to identify a handle firmware opened for
 * a caller that is no longer there to close it.
 *
 * Only the header and the first data words are parsed, so a longer
 * message is truncated rather than rejected.
 */
void se_snapshot_late_rsp(struct se_if_priv *priv, void *msg, u32 msg_sz)
{
	struct fw_busy_info *fbusy = &priv->fw_busy_info;

	lockdep_assert_held(&priv->clbk_rx_lock);

	if (!msg || !msg_sz)
		return;

	memcpy(fbusy->late_rsp, msg, min_t(u32, msg_sz, sizeof(fbusy->late_rsp)));
	fbusy->have_rsp = true;
}

/*
 * se_clear_fw_busy() - close the breaker, after recovering what was stranded.
 * @priv: SE interface private data.
 *
 * A command that was abandoned may have been a session open that firmware
 * went on to grant. The handle then exists in firmware with nobody left to
 * close it, and sessions are a finite resource, so it would be leaked for
 * as long as the driver stays loaded.
 *
 * Reserve the interface before closing it. ele_msg_send_rcv() admits only
 * the reservation owner while the breaker is open, so the close goes
 * through while every other caller is still refused; the breaker is
 * cleared once the recovery is done.
 */
static void se_clear_fw_busy(struct se_if_priv *priv)
{
	struct fw_busy_info *fbusy = &priv->fw_busy_info;
	u8 rsp[MAX_LATE_RSP_SZ];
	struct se_msg_hdr *hdr;
	bool have_rsp;
	u32 sess_hdl = 0;
	unsigned long flags;
	void *buf_ptr;
	dma_addr_t buf_dma_addr;

	/* The parser reads the header and the first two data words. */
	BUILD_BUG_ON(sizeof(struct se_msg_hdr) + 2 * sizeof(u32) >
		     MAX_LATE_RSP_SZ);

	/*
	 * Consume the snapshot under the lock that published it, so a
	 * response arriving now is either fully captured or not seen at all.
	 * The buffer of the stranded context comes with it: taking both here
	 * means the context is forgotten in one step.
	 */
	spin_lock_irqsave(&priv->clbk_rx_lock, flags);
	have_rsp = fbusy->have_rsp;
	if (have_rsp)
		memcpy(rsp, fbusy->late_rsp, sizeof(rsp));
	/*
	 * Only a response proves firmware has finished with the buffer. A
	 * manual reset closes the breaker without one, and firmware can
	 * still DMA into the buffer afterwards, so leave it parked: it is
	 * freed by a later recovery that does see a response, or at
	 * teardown by se_if_probe_cleanup().
	 */
	if (have_rsp) {
		buf_ptr = fbusy->buf_ptr;
		buf_dma_addr = fbusy->buf_dma_addr;
		fbusy->buf_ptr = NULL;
		fbusy->buf_dma_addr = 0;
	} else {
		buf_ptr = NULL;
		buf_dma_addr = 0;
	}
	fbusy->have_rsp = false;
	fbusy->dev_ctx = NULL;
	spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

	/*
	 * A session open that succeeded names its handle in the first data
	 * word. Nothing else needs recovering here: a close that was
	 * abandoned has already taken effect in firmware, and this driver
	 * does not track storage handles.
	 */
	if (have_rsp) {
		hdr = (struct se_msg_hdr *)rsp;
		if (hdr->command == SE_OPEN_SESS_REQ &&
		    hdr->tag == priv->if_defs->rsp_tag) {
			u32 *data = (u32 *)(rsp + sizeof(*hdr));

			if (data[0] == priv->if_defs->success_tag)
				sess_hdl = data[1];
		}
	}

	if (sess_hdl) {
		/*
		 * Reserving can sleep until another flow releases the
		 * interface. A voltage change reserving at this moment waits
		 * for the breaker while this waits for it, but that wait is
		 * bounded by the breaker deadline, so neither is stuck.
		 */
		se_reserve_msg_if(priv);

		/*
		 * Admit this task through the open breaker, and only this
		 * task. Nothing is owed at this point: a close is sent only
		 * where a response has arrived, so firmware has answered the
		 * command that opened the breaker.
		 */
		WRITE_ONCE(fbusy->recovery_task, current);

		if (se_close_session(priv, sess_hdl))
			dev_err(priv->dev,
				"%s: failed to close stranded session 0x%x.\n",
				fbusy->devname, sess_hdl);
		else
			dev_info(priv->dev,
				 "%s: closed stranded session 0x%x.\n",
				 fbusy->devname, sess_hdl);

		WRITE_ONCE(fbusy->recovery_task, NULL);
		se_release_msg_if(priv);
	}

	/*
	 * Firmware has finished with the buffer of the stranded context, so
	 * the free it was spared in cleanup_se_shared_mem() happens here.
	 */
	if (buf_ptr)
		dma_free_coherent(priv->dev, MAX_DATA_SIZE_PER_USER,
				  buf_ptr, buf_dma_addr);

	/*
	 * Closing the breaker last is what keeps a second timeout out of the
	 * window above: se_mark_fw_busy() records only the first, and until
	 * this point no command but the recovery's own is admitted.
	 */
	atomic_set(&priv->fw_busy, 0);
	atomic_inc(&priv->recovery_count);

	/* Let the commands that were refused while it was open proceed. */
	wake_up_all(&priv->fw_busy_wq);
	se_kick_deferred_close(priv);
}

static void se_fw_busy_work(struct work_struct *work)
{
	struct fw_busy_info *fbusy = container_of(work, struct fw_busy_info, work);
	struct se_if_priv *priv = container_of(fbusy, struct se_if_priv, fw_busy_info);

	se_clear_fw_busy(priv);
}

/*
 * se_queue_fw_busy_recovery() - run the recovery for a late response.
 * @priv: SE interface private data.
 *
 * Called from the mailbox interrupt. The recovery sends a command and so
 * must sleep; defer it to a worker, which also closes the breaker.
 */
void se_queue_fw_busy_recovery(struct se_if_priv *priv)
{
	queue_work(system_long_wq, &priv->fw_busy_info.work);
}

/*
 * se_kick_deferred_close() - schedule the closing of deferred sessions.
 * @priv: SE interface private data.
 *
 * Called whenever the interface may have become usable again: when a late
 * firmware response closes the circuit breaker, and when the breaker is
 * reset by hand. Safe from interrupt context.
 *
 * The work is queued under the lock that publishes dying, so a kick cannot
 * outlive se_flush_deferred_close() and touch a freed priv.
 */
void se_kick_deferred_close(struct se_if_priv *priv)
{
	unsigned long flags;

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	if (!priv->deferred_close.dying &&
	    !list_empty(&priv->deferred_close.list))
		queue_work(system_long_wq, &priv->deferred_close.work);
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
}

/*
 * se_deferred_close_work() - close the sessions queued by se_if_fops_close().
 * @work: the deferred_close work item.
 *
 * Each close is an ordinary ele_msg_send_rcv() exchange on the internal
 * context, so this waits for the interface like any other in-kernel user:
 * behind a holder that is stuck on firmware it waits, but no user task is
 * waiting for it. It runs on system_long_wq because that wait can be long.
 *
 * A close that fails because the interface is unusable is put back and
 * retried on the next kick; any other failure is final, since firmware has
 * then answered for that handle.
 */
static void se_deferred_close_work(struct work_struct *work)
{
	struct se_if_priv *priv = container_of(work, struct se_if_priv,
					       deferred_close.work);
	struct se_deferred_close *dc;
	unsigned long flags;
	int ret;

	for (;;) {
		spin_lock_irqsave(&priv->deferred_close.lock, flags);
		/*
		 * Stop at teardown. se_flush_deferred_close() waits for this
		 * work, so draining the queue there would hold up the unbind
		 * for one firmware timeout per session still queued.
		 */
		if (priv->deferred_close.dying) {
			spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
			return;
		}
		dc = list_first_entry_or_null(&priv->deferred_close.list,
					      struct se_deferred_close, link);
		if (dc)
			list_del(&dc->link);
		spin_unlock_irqrestore(&priv->deferred_close.lock, flags);

		if (!dc)
			return;

		/*
		 * Close the storage before the session it was opened on. A
		 * storage close that the interface refused is retried like a
		 * session close; once firmware has answered, the storage
		 * handle is done with whatever the answer was.
		 */
		if (dc->strg_hdl) {
			ret = se_close_storage(priv, dc->strg_hdl);
			if (ret == -EBUSY || ret == -ETIMEDOUT) {
				spin_lock_irqsave(&priv->deferred_close.lock, flags);
				list_add(&dc->link, &priv->deferred_close.list);
				spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
				return;
			}
			if (ret)
				dev_err(priv->dev, "failed[%d] to close deferred storage 0x%x.\n",
					ret, dc->strg_hdl);
			dc->strg_hdl = 0;
		}

		if (!dc->sess_hdl) {
			kfree(dc);
			continue;
		}

		ret = se_close_session(priv, dc->sess_hdl);
		if (ret == -EBUSY || ret == -ETIMEDOUT) {
			/* Interface still unusable: keep it for the next kick. */
			spin_lock_irqsave(&priv->deferred_close.lock, flags);
			list_add(&dc->link, &priv->deferred_close.list);
			spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
			return;
		}

		if (ret)
			dev_err(priv->dev, "failed[%d] to close deferred session 0x%x.\n",
				ret, dc->sess_hdl);
		else
			dev_dbg(priv->dev, "closed deferred session 0x%x.\n",
				dc->sess_hdl);
		kfree(dc);
	}
}

/*
 * se_forget_deferred_close() - drop a queued close for a reissued handle.
 * @priv: SE interface private data.
 * @sess_hdl: handle firmware has just returned for a new session.
 *
 * Firmware handing out a handle again means it no longer considers it in
 * use, and sending the queued close now would end the new owner's session.
 */
static void se_forget_deferred_close(struct se_if_priv *priv, u32 sess_hdl)
{
	struct se_deferred_close *dc, *tmp;
	unsigned long flags;
	LIST_HEAD(stale);

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	list_for_each_entry_safe(dc, tmp, &priv->deferred_close.list, link)
		if (dc->sess_hdl == sess_hdl)
			list_move(&dc->link, &stale);
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);

	list_for_each_entry_safe(dc, tmp, &stale, link)
		kfree(dc);
}

/*
 * se_forget_deferred_strg_close() - drop a queued storage close for a
 * reissued storage handle.
 * @priv: SE interface private data.
 * @strg_hdl: handle firmware has just returned for a new storage open.
 *
 * As for sessions: the handle is in use again, and closing it now would end
 * the new owner's storage. Only the storage part of the queued entry is
 * dropped; its session, if any, is still closed.
 */
static void se_forget_deferred_strg_close(struct se_if_priv *priv, u32 strg_hdl)
{
	struct se_deferred_close *dc;
	unsigned long flags;

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	list_for_each_entry(dc, &priv->deferred_close.list, link)
		if (dc->strg_hdl == strg_hdl)
			dc->strg_hdl = 0;
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
}

/*
 * se_flush_deferred_close() - discard all queued closes, at teardown.
 * @priv: SE interface private data.
 *
 * misc_deregister() does not wait for open file descriptors, so a release
 * can still run once this has returned, when the device is unbound rather
 * than the module removed. dying is published before the work is cancelled
 * so that neither a release nor a kick can queue the work afterwards and
 * leave it running against a freed priv.
 */
static void se_flush_deferred_close(struct se_if_priv *priv)
{
	struct se_deferred_close *dc, *tmp;
	unsigned long flags;
	LIST_HEAD(all);

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	priv->deferred_close.dying = true;
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);

	cancel_work_sync(&priv->deferred_close.work);

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	list_splice_init(&priv->deferred_close.list, &all);
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);

	list_for_each_entry_safe(dc, tmp, &all, link) {
		dev_warn(priv->dev,
			 "dropping deferred close of session 0x%x, storage 0x%x.\n",
			 dc->sess_hdl, dc->strg_hdl);
		kfree(dc);
	}
}

/*
 * se_defer_close_session() - queue a session for se_deferred_close_work().
 * @priv: SE interface private data.
 * @sess_hdl: session handle to close, or 0.
 * @strg_hdl: storage handle to close before the session, or 0.
 *
 * Return: 0 if queued, -ENODEV if the interface is being torn down,
 * -ENOMEM on allocation failure.
 */
static int se_defer_close_session(struct se_if_priv *priv, u32 sess_hdl,
				  u32 strg_hdl)
{
	struct se_deferred_close *dc;
	unsigned long flags;

	dc = kzalloc(sizeof(*dc), GFP_KERNEL);
	if (!dc)
		return -ENOMEM;

	dc->sess_hdl = sess_hdl;
	dc->strg_hdl = strg_hdl;

	spin_lock_irqsave(&priv->deferred_close.lock, flags);
	if (priv->deferred_close.dying) {
		spin_unlock_irqrestore(&priv->deferred_close.lock, flags);
		kfree(dc);
		return -ENODEV;
	}
	list_add_tail(&dc->link, &priv->deferred_close.list);
	/*
	 * Queued under the lock, with the list, so that a flush that has
	 * published dying is the last word: a queue_work() after the lock
	 * was dropped could run the work against a freed priv.
	 */
	queue_work(system_long_wq, &priv->deferred_close.work);
	spin_unlock_irqrestore(&priv->deferred_close.lock, flags);

	return 0;
}

/* Close a character device. */
static int se_if_fops_close(struct inode *nd, struct file *fp)
{
	struct se_if_device_ctx *dev_ctx = fp->private_data;
	struct se_if_priv *priv = dev_ctx->priv;

	if (mutex_lock_interruptible(&dev_ctx->fops_lock))
		return -EBUSY;

	/*
	 * A session handle is still set here only if userspace never sent the
	 * close-session command, or if its last attempt failed: the handle is
	 * cleared in manage_sess_hdl() when a close succeeds. Either way this
	 * is the only remaining chance to give the slot back to firmware, and
	 * nothing else reclaims it, so make the exchange rather than skip it.
	 *
	 * Waiting is correct even though this runs in the close path. An
	 * interface that is momentarily busy is a condition to wait on, not an
	 * error to report, which is how a reservation by another flow is
	 * already treated in ele_msg_send_rcv(), and closing the session also
	 * closes any service opened on it, such as storage.
	 *
	 * Who waits depends on whether a signal can still end the wait. A task
	 * that called close() can be killed out of the killable waits in
	 * ele_msg_send_rcv(), so it closes the session itself. A task in
	 * do_exit(), or a kernel thread running a delayed fput, cannot: the
	 * fatal signal has already been dequeued, or there never is one, and
	 * the lock holder may be waiting on firmware for the long user-space
	 * timeout, or on firmware that is waiting on this very task. Such a
	 * task hands the handle to se_deferred_close_work() and returns, so
	 * that it never sleeps behind se_if_cmd_lock, and the close is still
	 * sent once the interface is free.
	 *
	 * A storage handle is closed the same way and before the session, and
	 * the context stays the command receiver until then: firmware may
	 * still send a storage command up to the storage close, and it must
	 * find a receiver rather than be dropped.
	 */
	if (dev_ctx->sess_hdl || dev_ctx->strg_hdl) {
		bool defer = current->flags & (PF_EXITING | PF_KTHREAD);

		if (!defer && dev_ctx->strg_hdl) {
			int ret = se_close_storage(priv, dev_ctx->strg_hdl);

			/* Same rules as for the session close below. */
			if (ret == -EBUSY || ret == -ETIMEDOUT)
				defer = true;
			else if (ret == -EINTR)
				dev_err(priv->dev,
					"%s: interrupted closing storage 0x%x.\n",
					dev_ctx->devname, dev_ctx->strg_hdl);
			else if (ret)
				dev_err(priv->dev, "%s: failed to close storage 0x%x.\n",
					dev_ctx->devname, dev_ctx->strg_hdl);
			if (!defer)
				dev_ctx->strg_hdl = 0;
		}

		if (!defer && dev_ctx->sess_hdl) {
			int ret = se_close_session(priv, dev_ctx->sess_hdl);

			/*
			 * An unusable interface is not an answer about this
			 * handle, so the close still has to happen. Both
			 * errors say the exchange never reached firmware: the
			 * circuit breaker refused it, or it timed out in turn.
			 * That is likely here, because the breaker is open
			 * exactly when a client has just abandoned a command
			 * and is now closing its device. Hand the handle over
			 * instead of dropping it, and the work retries when
			 * the breaker closes.
			 *
			 * Any other failure is final: firmware has answered
			 * for this handle, so there is nothing left to retry.
			 * -EINTR is one of those as far as the handle goes,
			 * and is reported separately so that a signal is
			 * distinguishable from an unusable interface.
			 */
			if (ret == -EBUSY || ret == -ETIMEDOUT)
				defer = true;
			else if (ret == -EINTR)
				dev_err(priv->dev,
					"%s: interrupted closing session 0x%x.\n",
					dev_ctx->devname, dev_ctx->sess_hdl);
			else if (ret)
				dev_err(priv->dev, "failed to close session.\n");
		}

		if (defer && se_defer_close_session(priv, dev_ctx->sess_hdl,
						    dev_ctx->strg_hdl))
			dev_err(priv->dev,
				"%s: failed to defer close of session 0x%x, storage 0x%x.\n",
				dev_ctx->devname, dev_ctx->sess_hdl, dev_ctx->strg_hdl);

		dev_ctx->sess_hdl = 0;
		dev_ctx->strg_hdl = 0;
	}

	/*
	 * The storage is closed, or its close is queued and nobody will read
	 * from this context any more: retire it as command receiver.
	 */
	unset_dev_ctx_as_command_receiver(dev_ctx);

	se_dev_ctx_shared_mem_cleanup(dev_ctx);
	cleanup_se_shared_mem(dev_ctx, false);

	priv->active_devctx_count--;
	list_del(&dev_ctx->link);

	mutex_unlock(&dev_ctx->fops_lock);
#ifndef CONFIG_IMX_GKI_FIX
	se_dump_to_logfl(dev_ctx,
			 SE_DUMP_KDEBUG_BUFS, 0,
			 "IOCTL: %s", __func__);
#endif
	kfree(dev_ctx->devname);
	kfree(dev_ctx);

	return 0;
}

/* IOCTL entry point of a character device */
static long se_ioctl(struct file *fp, unsigned int cmd, unsigned long arg)
{
	struct se_if_device_ctx *dev_ctx = fp->private_data;
	struct se_if_priv *priv = dev_ctx->priv;
	int err;

	/* Prevent race during change of device context */
	if (mutex_lock_interruptible(&dev_ctx->fops_lock))
		return -EBUSY;

	switch (cmd) {
	case SE_IOCTL_ENABLE_CMD_RCV:
		/*
		 * The context is registered as command receiver when its
		 * storage open succeeds, see manage_strg_hdl(). The ioctl
		 * keeps its number for existing users and now reports that
		 * state: 0 if this context is the receiver, -EBUSY if another
		 * one is, -EINVAL if storage is not open on this context.
		 */
		scoped_guard(mutex, &priv->cmd_rcvr_lock)
			err = check_cmd_rcvr_status(dev_ctx);
#ifndef CONFIG_IMX_GKI_FIX
		se_dump_to_logfl(dev_ctx, SE_DUMP_KDEBUG_BUFS, 0,
				 "IOCTL: %s ret %d", "SE_IOCTL_ENABLE_CMD_RCV", err);
#endif
		break;
	case SE_IOCTL_GET_MU_INFO:
		err = se_ioctl_get_mu_info(dev_ctx, arg);
		break;
	case SE_IOCTL_SETUP_IOBUF:
		err = se_ioctl_setup_iobuf_handler(dev_ctx, arg);
		break;
	case SE_IOCTL_GET_SOC_INFO:
		err = se_ioctl_get_se_soc_info_handler(dev_ctx, arg);
		break;
	case SE_IOCTL_CMD_SEND_RCV_RSP:
		err = se_ioctl_cmd_snd_rcv_rsp_handler(dev_ctx, arg);
		break;
	case SE_IOCTL_SHARED_BUF_CFG:
		if (priv->flags & SCU_MEM_CFG)
			err = se_ioctl_shared_mem_cfg_handler(fp, dev_ctx, arg);
		else
			err = -EPERM;
		break;
	case SE_IOCTL_SIGNED_MESSAGE:
		if (priv->flags & SCU_SIGNED_MSG_CFG)
			err = se_ioctl_signed_msg_handler(fp, dev_ctx, arg);
		else
			err = -EPERM;
		break;
	case SE_IOCTL_GET_TIMER:
		err = se_ioctl_get_time(dev_ctx, arg);
		break;
	case SE_IOCTL_GET_V2X_VERSION:
		err = se_ioctl_get_v2x_version(dev_ctx, arg);
		break;
	default:
		err = -EINVAL;
		dev_dbg(priv->dev,
			"%s: IOCTL %.8x not supported\n",
			dev_ctx->devname,
			cmd);
	}

	mutex_unlock(&dev_ctx->fops_lock);

	return (long)err;
}

/* Char driver setup */
static const struct file_operations se_if_fops = {
	.open		= se_if_fops_open,
	.owner		= THIS_MODULE,
	.release	= se_if_fops_close,
	.unlocked_ioctl = se_ioctl,
	.read		= se_if_fops_read,
	.write		= se_if_fops_write,
};

/* interface for managed res to free a mailbox channel */
static void if_mbox_free_channel(void *mbox_chan)
{
	mbox_free_channel(mbox_chan);
}

static int se_if_request_channel(struct device *dev,
				 struct mbox_chan **chan,
				 struct mbox_client *cl,
				 const char *name)
{
	struct mbox_chan *t_chan;
	int ret = 0;

	t_chan = mbox_request_channel_byname(cl, name);
	if (IS_ERR(t_chan)) {
		ret = PTR_ERR(t_chan);
		return dev_err_probe(dev, ret,
				     "Failed to request %s channel.", name);
	}

	ret = devm_add_action(dev, if_mbox_free_channel, t_chan);
	if (ret) {
		dev_err(dev, "failed to add devm removal of mbox %s\n", name);
		goto exit;
	}

	*chan = t_chan;

exit:
	return ret;
}

static void se_if_probe_cleanup(void *plat_dev)
{
	struct se_if_device_ctx *dev_ctx, *t_dev_ctx;
	struct platform_device *pdev = plat_dev;
	struct device *dev = &pdev->dev;
	struct se_fw_load_info *load_fw;
	struct se_if_priv *priv;
	int wret;

	priv = dev_get_drvdata(dev);
	load_fw = get_load_fw_instance(priv);

	sysfs_remove_group(&dev->kobj, &se_dev_attr_group);

	/* Cancel work if it exists */
	cancel_work_sync(&se_fw_load_work);

	/*
	 * Before the deferred closes are flushed: this worker can queue one,
	 * and it must not do so after that flush has run.
	 */
	cancel_work_sync(&priv->fw_busy_info.work);

	se_flush_deferred_close(priv);

	/* In se_if_request_channel(), passed the clean-up functional
	 * pointer reference as action to devm_add_action().
	 * No need to free the mbox channels here.
	 */

	/* free the buffer in se remove, previously allocated
	 * in se probe to store encrypted IMEM
	 */
	if (load_fw && load_fw->imem.buf) {
		dmam_free_coherent(dev,
				   ELE_IMEM_SIZE,
				   load_fw->imem.buf,
				   load_fw->imem.phyaddr);
		load_fw->imem.buf = NULL;
	}

	if (priv->dev_ctx_mono_count) {
		list_for_each_entry_safe(dev_ctx, t_dev_ctx, &priv->dev_ctx_list, link) {
			list_del(&dev_ctx->link);
			priv->active_devctx_count--;
		}
	}

	if (priv->lg_fl_info.lg_file) {
		wret = filp_close(priv->lg_fl_info.lg_file, NULL);
		if (wret)
			pr_err("Error %pe closing log file.\n",
				ERR_PTR(wret));
		priv->lg_fl_info.lg_file = NULL;
	}

	__list_del_entry(&priv->priv_data);

	/*
	 * Release the internal context's shared memory while the DMA
	 * configuration is still in place, so it must precede
	 * of_reserved_mem_device_release() below. reclaim is true because the
	 * buffer cannot outlive that configuration: the ELE region is
	 * no-map/shared-dma-pool, so freeing drops the kernel mapping while
	 * the physical pages stay reserved, and the next probe exchanges on a
	 * freshly allocated buffer, so a late firmware write to this one is
	 * never read back.
	 */
	if (priv->priv_dev_ctx) {
		mutex_lock(&priv->priv_dev_ctx->fops_lock);
		cleanup_se_shared_mem(priv->priv_dev_ctx, true);
		mutex_unlock(&priv->priv_dev_ctx->fops_lock);
	}

	/*
	 * A buffer still held for a recovery that never came, for the same
	 * reason and with the same caveat as the reclaim above: the DMA
	 * configuration is going away, so it has to be released here. The
	 * recovery that would have freed it cannot run any more, because
	 * cancel_work_sync() above has retired the worker.
	 */
	if (priv->fw_busy_info.buf_ptr) {
		dev_warn(dev,
			 "%s: releasing a shared buffer ELE never answered for.\n",
			 priv->fw_busy_info.devname);
		dma_free_coherent(priv->dev, MAX_DATA_SIZE_PER_USER,
				  priv->fw_busy_info.buf_ptr,
				  priv->fw_busy_info.buf_dma_addr);
		priv->fw_busy_info.buf_ptr = NULL;
		priv->fw_busy_info.buf_dma_addr = 0;
	}

	/* No need to check, if reserved memory is allocated
	 * before calling for its release. Or clearing the
	 * un-set bit.
	 */
	of_reserved_mem_device_release(dev);

	/* Free Kobj created for logging */
	if (se_kobj) {
		sysfs_remove_file(se_kobj, &se_log_attr.attr);
		sysfs_remove_file(se_kobj, &se_rcv_msg_timeout_attr.attr);
		sysfs_remove_file(se_kobj, &se_load_fw_attr.attr);
		kobject_put(se_kobj);
		se_kobj = NULL;
	}
}

static int se_if_probe(struct platform_device *pdev)
{
	const struct se_if_node_info_list *info_list;
	const struct se_if_node_info *info;
	struct device *dev = &pdev->dev;
	struct se_fw_load_info *load_fw;
	struct se_if_priv *priv;
	u32 idx;
	int ret;

	idx = GET_IDX_FROM_DEV_NODE_NAME(dev->of_node);
	info_list = device_get_match_data(dev);
	if (idx >= info_list->num_mu) {
		dev_err(dev,
			"Incorrect node name :%s\n",
			dev->of_node->full_name);
		dev_err(dev,
			"%s-<index>, acceptable index range is 0..%d\n",
			dev->of_node->name,
			info_list->num_mu - 1);
		ret = -EINVAL;
		return ret;
	}

	info = &info_list->info[idx];
	if (!info) {
		ret = -EINVAL;
		goto exit;
	}

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		ret = -ENOMEM;
		goto exit;
	}

	priv->dev = dev;
	priv->if_defs = &info->if_defs;
	dev_set_drvdata(dev, priv);

	/* Before se_if_probe_cleanup() can run, as it flushes these. */
	INIT_WORK(&priv->fw_busy_info.work, se_fw_busy_work);

	spin_lock_init(&priv->deferred_close.lock);
	INIT_LIST_HEAD(&priv->deferred_close.list);
	INIT_WORK(&priv->deferred_close.work, se_deferred_close_work);

	if (info->se_if_early_init) {
		/* start initializing ele/v2x fw */
		ret = info->se_if_early_init(priv);
		if (ret)
			goto exit;
	}

	/* Setup firmware load work for HSM instance 0 */
	if (info->if_defs.se_if_type == SE_TYPE_ID_HSM &&
	    info->if_defs.se_instance_id == SE_PRIMARY_HSM_INSTANCE) {
		dev_info(dev, "INIT_WORK call for i.MX secure-enclave: %s%d.\n",
				get_se_if_name(priv->if_defs->se_if_type),
				priv->if_defs->se_instance_id);

		INIT_WORK(&se_fw_load_work, se_fw_load_work_handler);
	}

	list_add_tail(&priv->priv_data, &priv_data_list);

	ret = devm_add_action(dev, se_if_probe_cleanup, pdev);
	if (ret)
		goto exit;

	/* Create device attribute group */
	ret = sysfs_create_group(&dev->kobj, &se_dev_attr_group);
	if (ret) {
		dev_warn(dev, "Failed to create sysfs group: %d\n", ret);
		/* Non-fatal, continue */
	}

	/* Mailbox client configuration */
	priv->se_mb_cl.dev		= dev;
	priv->se_mb_cl.tx_block		= false;
	priv->se_mb_cl.knows_txdone	= true;
	priv->se_mb_cl.rx_callback	= se_if_rx_callback;
	priv->se_mb_cl.tx_done		= se_if_tx_done;

	ret = se_if_request_channel(dev, &priv->tx_chan,
				    &priv->se_mb_cl,
				    (get_se_soc_id(priv) == SOC_ID_OF_IMX8DXL) ?
					MBOX_TXDB_NAME : MBOX_TX_NAME);
	if (ret)
		goto exit;

	ret = se_if_request_channel(dev,
				    &priv->rx_chan,
				    &priv->se_mb_cl,
				    (get_se_soc_id(priv) == SOC_ID_OF_IMX8DXL) ?
					MBOX_RXDB_NAME : MBOX_RX_NAME);
	if (ret)
		goto exit;

	if (info->mu_buff_size) {
		/* TODO: to get func get_mu_buf(), part of imx-mailbox.c */
		priv->mu_mem.shared_mem.ptr = get_mu_buf(priv->tx_chan);
		priv->mu_mem.shared_mem.size = info->mu_buff_size;
		priv->mu_mem.shared_mem.dma_addr = (u64)priv->mu_mem.shared_mem.ptr;
	}
	mutex_init(&priv->se_if_cmd_lock);
	mutex_init(&priv->cmd_rcvr_lock);
	spin_lock_init(&priv->clbk_rx_lock);
	mutex_init(&priv->msg_excl_flow.msg_excl_flow_lock);
	spin_lock_init(&priv->msg_excl_flow.msg_excl_lock);
	init_waitqueue_head(&priv->msg_excl_flow.msg_excl_wq);
	priv->msg_excl_flow.msg_excl_owner = NULL;

	/*
	 * Initialise the mu_mem exclusive-access mutex and clear the owner
	 * pointer.  mu_mem_lock serialises concurrent SE_IOCTL_SETUP_IOBUF
	 * calls from different file descriptors so that only one context at
	 * a time can allocate slots in the MU shared memory buffer.
	 * mu_mem_owner records which se_if_device_ctx currently holds the
	 * lock; NULL means the buffer is free.
	 */
	mutex_init(&priv->mu_mem.owner_lock);
	priv->mu_mem.owner_dev_ctx = NULL;

	/* Initialize circuit breaker state */
	atomic_set(&priv->fw_busy, 0);
	init_waitqueue_head(&priv->fw_busy_wq);

	atomic_set(&priv->timeout_count, 0);
	atomic_set(&priv->abandon_count, 0);
	atomic_set(&priv->recovery_count, 0);

	init_completion(&priv->waiting_rsp_clbk_hdl.done);
	init_completion(&priv->cmd_receiver_clbk_hdl.done);

	if (info->pool_name) {
		priv->mem_pool = of_gen_pool_get(dev->of_node,
							 info->pool_name, 0);
		if (!priv->mem_pool) {
			dev_err(dev,
				"Unable to get sram pool = %s\n",
				info->pool_name);
			goto exit;
		}
	}
	INIT_LIST_HEAD(&priv->dev_ctx_list);

	if (info->reserved_dma_ranges) {
		ret = of_reserved_mem_device_init(dev);
		if (ret) {
			dev_err(dev,
				"failed to init reserved memory region %d\n",
				ret);
			goto exit;
		}
	}

	ret = init_device_context(priv, 0, &priv->priv_dev_ctx,
				  info->no_misc_dev ? NULL : &se_if_fops);
	if (ret) {
		dev_err(dev,
			"Failed[0x%x] to create device contexts.\n",
			ret);
		goto exit;
	}

	if (info->if_defs.se_if_type == SE_TYPE_ID_HSM) {
		ret = se_soc_info(priv);
		if (ret) {
			dev_err(dev,
				"failed[%pe] to fetch SoC Info\n", ERR_PTR(ret));
			goto exit;
		}
	}

	if (info->se_if_late_init) {
		ret = info->se_if_late_init(priv);
		if (ret)
			goto exit;
	}

	/* start ele/v2x rng */
	if (info->start_rng) {
		ret = info->start_rng(priv);
		if (ret)
			dev_err(dev, "Failed[0x%x] to start rng.\n", ret);
	}

	if (info->init_trng) {
		ret = info->init_trng(priv);
		if (ret)
			dev_err(dev, "Failed[0x%x] to init trng.\n", ret);
	}

	if (var_se_info.load_fw.se_fw_img_nm.secn_fw.is_fw_name_valid) {
		load_fw = get_load_fw_instance(priv);

		if (load_fw) {
			load_fw->is_fw_loaded = runtime_fw_status(priv);

			mutex_init(&load_fw->inprogress);
			if (load_fw->se_fw_img_nm.prim_fw.is_fw_name_valid) {
				/* allocate buffer where SE store encrypted IMEM */
				load_fw->imem.buf = dmam_alloc_coherent(priv->dev,
									ELE_IMEM_SIZE,
									&load_fw->imem.phyaddr,
									GFP_KERNEL);
				if (!load_fw->imem.buf) {
					dev_err(priv->dev,
						"dmam-alloc-failed: To store encr-IMEM.\n");
					ret = -ENOMEM;
					goto exit;
				}
				load_fw->imem_mgmt = true;
			}
		}
	}

	/* exposing variables se_log, se_rcv_msg_timeout and se_load_fw via sysfs */
	if (!se_kobj) {
		ret = se_sysfs_init();
		if (ret)
			pr_warn("Failed to create SE sysfs entries: %d\n", ret);
	}

	dev_info(dev, "i.MX secure-enclave: %s%d interface to firmware, configured.\n",
			get_se_if_name(priv->if_defs->se_if_type),
			priv->if_defs->se_instance_id);
	return ret;

exit:
	/* if execution control reaches here, if probe fails.
	 */
	return dev_err_probe(dev, ret, "%s: Probe failed.", __func__);
}

static void se_if_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct se_if_priv *priv;
	struct se_if_node_info *info;

	priv = dev_get_drvdata(dev);
	info = container_of(priv->if_defs, typeof(*info), if_defs);

	se_if_probe_cleanup(pdev);

	if (info->init_trng)
		ele_trng_exit(priv);
}

static int se_suspend(struct device *dev)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);
	struct se_fw_load_info *load_fw;
	struct se_if_node_info *info;
	int ret = 0;

	info = container_of(priv->if_defs, typeof(*info), if_defs);

	/*
	 * Unregister the hwrng before taking the reservation below, not after.
	 * hwrng_unregister() waits uninterruptibly for the hwrng fill kthread
	 * to drop its reference to the device, and that kthread is not
	 * freezable, so it can be inside ele_get_random() at this point. With
	 * the reservation already held, that command would wait for the
	 * reservation to be released, which only happens in se_resume(), which
	 * this task would never reach: suspend would hang. Unregistering first
	 * lets any command already in flight finish, and once this returns the
	 * in-kernel random path can no longer send anything.
	 */
	if (info->init_trng)
		ele_trng_exit(priv);

	/*
	 * Reserve the messaging interface for the rest of the transition. The
	 * messages sent from here (the V2X suspend request and the IMEM save)
	 * and the ones sent from se_resume() (the V2X resume and the IMEM
	 * restore) take the enclave down and bring it back up, so firmware
	 * must see them with no other command in between, and nothing may be
	 * sent at all while the enclave is down. With the reservation held, a
	 * command from any other flow waits killably in ele_msg_send_rcv()
	 * instead of reaching firmware, while this task's own messages still
	 * go through.
	 *
	 * The reservation is released in se_resume(). The PM core runs both
	 * callbacks of a device in the same thread unless asynchronous suspend
	 * is enabled for it, which this driver does not do, so the two always
	 * pair up on the same task.
	 */
	ret = se_reserve_msg_if(priv);
	if (ret)
		return ret;

	if (priv->if_defs->se_if_type == SE_TYPE_ID_V2X_DBG) {
		ret = v2x_suspend(priv);
		if (ret) {
			dev_err(dev, "Failure V2X-FW suspend[0x%x].", ret);
			goto release;
		}
	}

	load_fw = get_load_fw_instance(priv);

	if (load_fw && load_fw->imem_mgmt)
		ret = se_save_imem_state(priv, &load_fw->imem);

	if (ret)
		goto release;

	return 0;

release:
	/*
	 * The PM core does not call the resume callback of a device whose
	 * suspend failed, so a failing suspend has to undo its own work. The
	 * transition is aborted and the enclave stays up, so release the
	 * reservation to let other flows through and put the hwrng back, in
	 * that order, for the same reason se_resume() uses it. Without this
	 * the in-kernel random source would stay gone until the next reboot.
	 */
	se_release_msg_if(priv);

	if (info->init_trng) {
		int trng_ret = info->init_trng(priv);

		if (trng_ret)
			dev_err(dev, "Failed[0x%x] to re-init trng.\n", trng_ret);
	}

	return ret;
}

static int se_resume(struct device *dev)
{
	struct se_if_priv *priv = dev_get_drvdata(dev);
	struct se_fw_load_info *load_fw;
	struct se_if_node_info *info;
	int ret = 0;

	if (priv->if_defs->se_if_type == SE_TYPE_ID_V2X_DBG) {
		if (v2x_resume(priv))
			dev_err(dev, "Failure V2X-FW resume[0x%x].", ret);
	}

	load_fw = get_load_fw_instance(priv);

	if (load_fw && load_fw->imem_mgmt)
		se_restore_imem_state(priv, &load_fw->imem);

	/* The enclave is back up, so release the reservation taken in se_suspend(). */
	se_release_msg_if(priv);

	info = container_of(priv->if_defs, typeof(*info), if_defs);

	/*
	 * Register the hwrng only once the reservation is released and the
	 * enclave is fully back, because registering can start the fill
	 * kthread, whose first read would otherwise wait for the reservation
	 * or reach a firmware whose IMEM has not been restored yet.
	 */
	if (info->init_trng) {
		ret = info->init_trng(priv);
		if (ret)
			dev_err(dev, "Failed[0x%x] to init trng.\n", ret);
	}

	return ret;
}

static const struct dev_pm_ops se_pm = {
	SET_SYSTEM_SLEEP_PM_OPS(se_suspend, se_resume)
};

static struct platform_driver se_driver = {
	.driver = {
		.name = "fsl-se",
		.of_match_table = se_match,
		.pm = &se_pm,
	},
	.probe = se_if_probe,
	.remove = se_if_remove,
};
MODULE_DEVICE_TABLE(of, se_match);

module_platform_driver(se_driver);
MODULE_AUTHOR("Pankaj Gupta <pankaj.gupta@nxp.com>");
MODULE_DESCRIPTION("iMX Secure Enclave Driver.");
MODULE_LICENSE("GPL");
