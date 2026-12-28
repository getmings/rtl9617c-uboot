// SPDX-License-Identifier: GPL-2.0+
/*
 * TYFCA1 network board code.
 *
 * The panel's 2.5G jack is an RTL8221B on MDIO 7 behind switch port 4.  Its
 * reset line is GPIO 113 (bank 3, pin 17), active low.  After the line is
 * released the PHY keeps its Clause 45 space unresponsive for about 60 ms, so
 * wait well beyond that before the NI driver scans the bus; a scan that is too
 * early reads all-ones for every MMD and the PHY is never matched.
 *
 * The SoC side of the port 4 serdes is brought up by the NI driver itself;
 * the port map lives in the board device tree.
 */
#include <config.h>
#include <asm/io.h>
#include <asm/arch/registers.h>
#include <asm/arch/soc.h>
#include <linux/delay.h>
#include <rtl9617c_ni.h>

#define TYFCA1_PHY_RESET_PIN	113	/* bank 3, pin 17 */

static int tyfca1_ni_prepare(void)
{
	/* Preserve the MDC divider, but explicitly select software MDIO control. */
	setbits_le32(PER_MDIO_CFG, BIT(0));

	rtl9617c_gpio_output(TYFCA1_PHY_RESET_PIN, false);
	mdelay(30);
	rtl9617c_gpio_output(TYFCA1_PHY_RESET_PIN, true);
	mdelay(300);

	return 0;
}

const struct rtl9617c_ni_ops *rtl9617c_ni_board_ops(void)
{
	static const struct rtl9617c_ni_ops ops = {
		.prepare = tyfca1_ni_prepare,
	};

	return &ops;
}
