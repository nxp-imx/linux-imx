// SPDX-License-Identifier: GPL-2.0
/*
 * NXP PFCE (ELA(PRIME) Fast Crypto Engine) crypto driver
 *
 * PFCE is the symmetric-crypto accelerator in the Edgelock Accelerator (Prime)
 * subsystem of the i.MX94 onwards family. It is not memory mapped to the host:
 * request descriptors are written into the buffer region of a Messaging Unit
 * and the control messages that drive the engine are exchanged by the
 * secure-enclave interface which owns that unit.
 *
 * Copyright 2026 NXP
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <linux/firmware/imx/se_api.h>

#include "pfce_msg.h"
#include "pfce_mu.h"

/**
 * struct pfce_dev - per-device state
 * @dev: backing platform device
 * @transport: MU transport and the enclave interface carrying the commands
 * @hw_fifo_depth: depth of the engine internal request FIFO
 */
struct pfce_dev {
	struct device *dev;

	struct {
		struct pfce_mu_ctx mu;

		/*
		 * Secure-enclave interface carrying the control messages.
		 * The engine shares its message unit with that interface,
		 * which owns the transmit and receive channels.
		 */
		void *se;
	} transport;

	u32 hw_fifo_depth;
};

/*
 * Index of the crypto service in the secure-enclave interface table of each
 * SoC. The table is per SoC and the entry is picked by position, so the
 * position has to be named here.
 */
struct pfce_se_location {
	u32 soc_id;
	u32 idx;
};

static const struct pfce_se_location pfce_se_imx94 = {
	.soc_id = SOC_ID_OF_IMX94,
	.idx = 7,
};

/*
 * The i.MX95, i.MX937 and i.MX952 share one interface table, so one entry
 * serves all three.
 */
static const struct pfce_se_location pfce_se_imx95 = {
	.soc_id = SOC_ID_OF_IMX95,
	.idx = 6,
};

/*
 * Resolve the secure-enclave interface the control messages travel through.
 * The interface is a separate device, so it may not have probed yet.
 */
static int pfce_resolve_se(struct pfce_dev *pfce)
{
	const struct pfce_se_location *loc;
	struct device *dev = pfce->dev;
	void *se;

	if (of_machine_is_compatible("fsl,imx94"))
		loc = &pfce_se_imx94;
	else if (of_machine_is_compatible("fsl,imx95") ||
		 of_machine_is_compatible("fsl,imx937") ||
		 of_machine_is_compatible("fsl,imx952"))
		loc = &pfce_se_imx95;
	else
		return dev_err_probe(dev, -ENODEV,
				     "no crypto service on this SoC\n");

	se = imx_get_se_data_info(loc->soc_id, loc->idx);
	if (!se)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "secure-enclave interface not ready\n");

	pfce->transport.se = se;

	return 0;
}

static int pfce_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pfce_fw_info fw_info;
	struct pfce_dev *pfce;
	int ret;

	pfce = devm_kzalloc(dev, sizeof(*pfce), GFP_KERNEL);
	if (!pfce)
		return -ENOMEM;

	pfce->dev = dev;
	platform_set_drvdata(pdev, pfce);

	ret = pfce_resolve_se(pfce);
	if (ret)
		return ret;

	ret = pfce_mu_init(dev, &pfce->transport.mu);
	if (ret)
		return ret;

	ret = pfce_msg_service_open(pfce->transport.se);
	if (ret)
		goto err_mu_cleanup;

	ret = pfce_msg_get_info(pfce->transport.se, &fw_info);
	if (ret)
		goto err_msg_cleanup;

	pfce->hw_fifo_depth = fw_info.fifo_entries;

	dev_info(dev, "firmware %u.%u.%u, request FIFO depth %u\n",
		 fw_info.version_major, fw_info.version_minor,
		 fw_info.version_patch, pfce->hw_fifo_depth);

	return 0;

err_msg_cleanup:
	pfce_msg_service_close(pfce->transport.se);
err_mu_cleanup:
	pfce_mu_cleanup(&pfce->transport.mu);

	return ret;
}

static void pfce_remove(struct platform_device *pdev)
{
	struct pfce_dev *pfce = platform_get_drvdata(pdev);

	pfce_msg_service_close(pfce->transport.se);
	pfce_mu_cleanup(&pfce->transport.mu);
}

static const struct of_device_id pfce_dt_ids[] = {
	{ .compatible = "nxp,pfce-crypto" },
	{ }
};
MODULE_DEVICE_TABLE(of, pfce_dt_ids);

static struct platform_driver pfce_driver = {
	.probe = pfce_probe,
	.remove = pfce_remove,
	.driver = {
		.name = "pfce-crypto",
		.of_match_table = pfce_dt_ids,
	},
};
module_platform_driver(pfce_driver);

MODULE_DESCRIPTION("NXP PFCE (PRIME Fast Crypto Engine) crypto driver");
MODULE_AUTHOR("NXP");
MODULE_LICENSE("GPL");
