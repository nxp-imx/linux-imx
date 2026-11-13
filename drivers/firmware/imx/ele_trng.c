// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ELE Random Number Generator Driver NXP's Platforms
 *
 * Copyright 2024-2025 NXP
 */

#include "ele_trng.h"
#include "ele_fw_api.h"

struct ele_trng {
	struct hwrng rng;
	struct se_if_priv *priv;
};

static struct ele_trng trng;

int ele_trng_init(struct se_if_priv *priv)
{
	int ret;

	trng.priv        = priv;
	trng.rng.name    = "ele-trng";
	trng.rng.read    = ele_get_hwrng;
	trng.rng.priv    = (unsigned long)&trng;

	/*
	 * Credit full entropy in both modes: with and without reseed.
	 * The kernel credits hwrng input only until the CRNG is initialised
	 * (POOL_READY_BITS = 256 bits, see credit_init_bits() in
	 * drivers/char/random.c), which the 256-bit security strength of
	 * the ELE DRBG covers even without a reseed.
	 */
	trng.rng.quality = 1024;

	dev_dbg(priv->dev, "registering ele-trng\n");

	ret = hwrng_register(&trng.rng);
	if (ret)
		return ret;

	dev_info(priv->dev, "Successfully registered ele-trng\n");
	return 0;
}

int ele_trng_exit(struct se_if_priv *priv)
{
	hwrng_unregister(&trng.rng);

	dev_info(priv->dev, "Successfully unregistered ele-trng\n");
	return 0;
}

int ele_get_hwrng(struct hwrng *rng,
		  void *data, size_t len, bool wait)
{
	struct ele_trng *trng = (struct ele_trng *)rng->priv;

	/*
	 * Return at most ELE_RNG_MAX_SIZE (32) bytes per ELE call;
	 * the hwrng core calls again for more.
	 */
	return ele_get_random(trng->priv, data,
			      min_t(size_t, len, ELE_RNG_MAX_SIZE));
}
