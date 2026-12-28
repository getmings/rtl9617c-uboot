// SPDX-License-Identifier: GPL-2.0+
/*
 * PT1500-H10-CT network board code.
 *
 * The 2.5G jack is an RTL8221B on MDIO 6 behind SoC port 6.  The PHY needs no
 * reset from here, the board only has to hand the MDIO controller to software
 * so the external PHY can be reached.  The serdes side is brought up by the NI
 * driver once the PHY reports a link; the port map lives in the board device
 * tree.
 */
#include <config.h>
#include <asm/io.h>
#include <asm/arch/registers.h>
#include <rtl9617c_ni.h>

static int pt1500_ni_prepare(void)
{
	/* Preserve the MDC divider, but explicitly select software MDIO control. */
	setbits_le32(PER_MDIO_CFG, BIT(0));

	return 0;
}

const struct rtl9617c_ni_ops *rtl9617c_ni_board_ops(void)
{
	static const struct rtl9617c_ni_ops ops = {
		.prepare = pt1500_ni_prepare,
	};

	return &ops;
}
