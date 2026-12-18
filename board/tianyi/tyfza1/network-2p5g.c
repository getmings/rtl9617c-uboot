// SPDX-License-Identifier: GPL-2.0+
/*
 * TYFZA1 network board code.
 *
 * The 2.5G board carries an RTL8221B on MDIO 7 behind switch port 4.  The 4GE
 * board is the same PCB without that part, which is why one image serves both:
 * the sequence below only touches the PHY's reset and enable nets, and on the
 * 4GE board the NI driver simply finds no PHY at MDIO 7 and drops port 4.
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

#define TYFZA1_PHY_RESET_PIN	128	/* bank 4, pin 0 */
#define TYFZA1_PHY_ENABLE_PIN	14	/* bank 0, pin 14 */

static int tyfza1_ni_prepare(void)
{
	/* Preserve the MDC divider, but explicitly select software MDIO control. */
	setbits_le32(PER_MDIO_CFG, BIT(0));

	/* Hard reset the PHY, then let it enable its supply and boot. */
	rtl9617c_gpio_output(TYFZA1_PHY_RESET_PIN, false);
	mdelay(30);
	rtl9617c_gpio_output(TYFZA1_PHY_RESET_PIN, true);
	mdelay(300);
	rtl9617c_gpio_output(TYFZA1_PHY_ENABLE_PIN, true);
	mdelay(300);

	return 0;
}

const struct rtl9617c_ni_ops *rtl9617c_ni_board_ops(void)
{
	static const struct rtl9617c_ni_ops ops = {
		.prepare = tyfza1_ni_prepare,
	};

	return &ops;
}
