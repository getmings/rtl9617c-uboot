// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Realtek RTL8221B 2.5G PHY, HiSGMII/SGMII host interface (serdes option 1).
 *
 * This is the PHY that sits behind port 4 of the RTL9617C on the Tianyi
 * TYFZA1 and TYFCA1 (MDIO address 7).  It is a Clause 45 device that U-Boot's
 * generic code knows nothing about, and in HiSGMII mode it needs a vendor
 * sequence before the host serdes can see a link.
 *
 * The bring-up order follows the OpenWrt driver for the same boards
 * (realtek_hisgmii.c, which is known to work on this hardware):
 *
 *	wait for the PHY firmware -> revision specific prep -> serdes option
 *	-> copper power-down -> HiSGMII enable + BMCR reset -> advertisement
 *	-> power-up + autonegotiation restart
 *
 * The revision 8 patch (the only part OpenWrt does not exercise) is the OEM
 * rtl8221b.ko sequence, and the tables are the same data OpenWrt carries.
 *
 * Only Clause 45 cycles are used.  On this SoC a Clause 22 read of address 7
 * is deliberately blanked by the NI driver, and everything the driver needs
 * from the Clause 22 register file is reachable at MMD 31 offset
 * 0xa400 + 2 * register (BMCR = 0xa400, ANAR = 0xa408, GBCR = 0xa412).
 */
#include <config.h>
#include <phy.h>
#include <stdio.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/iopoll.h>

#include "rtl8221b-patch-r8.h"

#define RTL8221B_REV_MASK		0xfU
#define RTL8221B_REV_8			8U

/* MMD 30 (VEND1) */
#define RTL8221B_VND1_SERDES_OPTION	0x697a
#define RTL8221B_SERDES_OPTION_MODE	0x3f
#define RTL8221B_SERDES_OPT_HISGMII_SGMII 1
#define RTL8221B_VND1_SERDES_APPLY0	0x6a04
#define RTL8221B_VND1_SERDES_APPLY1	0x6f10
#define RTL8221B_VND1_SERDES_APPLY2	0x6f11
#define RTL8221B_VND1_SERDES_PREP	0x75b5
#define RTL8221B_SERDES_PREP_MASK	0xf
#define RTL8221B_SERDES_PREP_VAL	0x4
#define RTL8221B_VND1_SERDES_CTRL	0x75f3

/* MMD 31 (VEND2) */
#define RTL8221B_VND2_BMCR		0xa400
#define RTL8221B_VND2_ANAR		0xa408
#define RTL8221B_VND2_GBCR		0xa412
#define RTL8221B_VND2_PHY_STATE		0xa420
#define RTL8221B_PHY_STATE_MASK		0x3
#define RTL8221B_PHY_STATE_READY	0x3
#define RTL8221B_VND2_PHYSR		0xa434
#define RTL8221B_VND2_SRAM_ADDR		0xa436
#define RTL8221B_VND2_SRAM_DATA		0xa438
#define RTL8221B_VND2_PHY_CTRL		0xa468
#define RTL8221B_PHY_CTRL_HISGMII	BIT(1)
#define RTL8221B_VND2_ADV_2500		0xa5d4
#define RTL8221B_ADV_2500_FULL		BIT(7)
#define RTL8221B_VND2_PATCH_STATE	0xb800
#define RTL8221B_PATCH_STATE_READY	BIT(6)
#define RTL8221B_VND2_PATCH_CTRL	0xb820
#define RTL8221B_PATCH_CTRL_REQ		BIT(4)
#define RTL8221B_PATCH_CTRL_RAM		BIT(7)
#define RTL8221B_VND2_PATCH_KEY		0xb82e
#define RTL8221B_PATCH_KEY_EN		BIT(0)
#define RTL8221B_VND2_PATCH_LOCK	0xb892
#define RTL8221B_VND2_PATCH_LOCK_CTRL	0xb896
#define RTL8221B_PATCH_LOCK_EN		BIT(0)

#define RTL8221B_SRAM_PATCH_FLAG	0x801e
#define RTL8221B_SRAM_PATCH_DONE	0x0020
#define RTL8221B_SRAM_PATCH_KEY		0x8024
#define RTL8221B_PATCH_KEY		0x3701

#define RTL8221B_BMCR_RESET		BIT(15)

static int r8221b_read(struct phy_device *phy, int mmd, int reg)
{
	if (!phy->is_c45 || mmd < 0 || mmd > 31 || reg < 0 || reg > 0xffff)
		return -EINVAL;

	return phy_read(phy, mmd, reg);
}

static int r8221b_write(struct phy_device *phy, int mmd, int reg, u16 val)
{
	if (!phy->is_c45 || mmd < 0 || mmd > 31 || reg < 0 || reg > 0xffff)
		return -EINVAL;

	return phy_write(phy, mmd, reg, val);
}

/* Read-modify-write: clear @clear, then set @set. */
static int r8221b_update(struct phy_device *phy, int mmd, u16 reg, u16 clear,
			 u16 set)
{
	int old = r8221b_read(phy, mmd, reg);

	if (old < 0)
		return old;

	return r8221b_write(phy, mmd, reg, (old & ~clear) | set);
}

/*
 * Poll one MMD register until @cond holds.  Returns 0 on success, -ETIMEDOUT
 * when it never did, or the negative MDIO error; @val keeps the last read.
 */
#define r8221b_poll(phy, mmd, reg, val, cond, sleep_us, timeout_us) ({	\
	int __rc = read_poll_timeout(r8221b_read, val,			\
				     (val) < 0 || (cond), sleep_us,	\
				     timeout_us, phy, mmd, reg);	\
	(val) < 0 ? (val) : __rc;					\
})

static int r8221b_wait_ready(struct phy_device *phy)
{
	int val, ret;

	ret = r8221b_poll(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PHY_STATE, val,
			  (val & RTL8221B_PHY_STATE_MASK) ==
			  RTL8221B_PHY_STATE_READY, 2000, 1500000);
	if (ret < 0)
		printf("RTL8221B: PHY not ready, 0xa420=%04x (%d)\n", val, ret);

	return ret;
}

static int r8221b_write_table(struct phy_device *phy,
			      const struct rtl8221b_reg *regs,
			      unsigned int count)
{
	unsigned int i;
	int ret;

	/* Register order and repeated writes are significant. */
	for (i = 0; i < count; i++) {
		ret = r8221b_write(phy, MDIO_MMD_VEND2, regs[i].reg,
				   regs[i].value);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int r8221b_sram_write(struct phy_device *phy, u16 addr, u16 val)
{
	int ret = r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_SRAM_ADDR,
			       addr);

	if (ret < 0)
		return ret;

	return r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_SRAM_DATA, val);
}

static int r8221b_patch_request(struct phy_device *phy, bool request)
{
	int ret, val;

	if (request)
		ret = r8221b_update(phy, MDIO_MMD_VEND2,
				    RTL8221B_VND2_PATCH_CTRL, 0,
				    RTL8221B_PATCH_CTRL_REQ);
	else
		ret = r8221b_update(phy, MDIO_MMD_VEND2,
				    RTL8221B_VND2_PATCH_CTRL,
				    RTL8221B_PATCH_CTRL_REQ, 0);
	if (ret < 0)
		return ret;

	return r8221b_poll(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_STATE, val,
			   !!(val & RTL8221B_PATCH_STATE_READY) == request,
			   1000, 100000);
}

/*
 * Revision 8 only.  The patch survives until the PHY is reset again and is
 * flagged in PHY SRAM, so a PHY that kept power across a warm boot is left
 * alone.
 */
static int r8221b_load_patch(struct phy_device *phy)
{
	int ret, val;

	ret = r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_SRAM_ADDR,
			   RTL8221B_SRAM_PATCH_FLAG);
	if (ret < 0)
		return ret;
	val = r8221b_read(phy, MDIO_MMD_VEND2, RTL8221B_VND2_SRAM_DATA);
	if (val < 0)
		return val;
	if (val == RTL8221B_SRAM_PATCH_DONE)
		return 0;

	ret = r8221b_patch_request(phy, true);
	if (ret < 0)
		return ret;
	ret = r8221b_sram_write(phy, RTL8221B_SRAM_PATCH_KEY,
				RTL8221B_PATCH_KEY);
	if (ret < 0)
		return ret;
	ret = r8221b_sram_write(phy, RTL8221B_VND2_PATCH_KEY,
				RTL8221B_PATCH_KEY_EN);
	if (ret < 0)
		return ret;

	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_CTRL, 0,
			    RTL8221B_PATCH_CTRL_RAM);
	if (ret < 0)
		return ret;
	ret = r8221b_write_table(phy, rtl8221b_patch_ram,
				 ARRAY_SIZE(rtl8221b_patch_ram));
	if (ret < 0)
		return ret;
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_CTRL,
			    RTL8221B_PATCH_CTRL_RAM, 0);
	if (ret < 0)
		return ret;

	ret = r8221b_write_table(phy, rtl8221b_patch_regs,
				 ARRAY_SIZE(rtl8221b_patch_regs));
	if (ret < 0)
		return ret;

	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_LOCK_CTRL,
			    RTL8221B_PATCH_LOCK_EN, 0);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_LOCK, 0);
	if (ret < 0)
		return ret;
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_LOCK_CTRL,
			    0, RTL8221B_PATCH_LOCK_EN);
	if (ret < 0)
		return ret;

	ret = r8221b_sram_write(phy, 0, 0);
	if (ret < 0)
		return ret;
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PATCH_KEY,
			    RTL8221B_PATCH_KEY_EN, 0);
	if (ret < 0)
		return ret;
	ret = r8221b_sram_write(phy, RTL8221B_SRAM_PATCH_KEY, 0);
	if (ret < 0)
		return ret;

	ret = r8221b_patch_request(phy, false);
	if (ret < 0)
		return ret;

	ret = r8221b_write_table(phy, rtl8221b_patch_analog,
				 ARRAY_SIZE(rtl8221b_patch_analog));
	if (ret < 0)
		return ret;

	/* OEM tail: serdes tuning words, then the "patch done" flag. */
	ret = r8221b_write(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_PREP,
			   0xe086);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND1, 0x75b6, 0x0024);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND1, 0x75b1, 0x0013);
	if (ret < 0)
		return ret;
	ret = r8221b_sram_write(phy, RTL8221B_SRAM_PATCH_FLAG,
				RTL8221B_SRAM_PATCH_DONE);
	if (ret < 0)
		return ret;

	return r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_BMCR, 0x9200);
}

/* Host side HiSGMII (2.5G) / SGMII (10/100/1000) with no rate matching. */
static int r8221b_serdes_option(struct phy_device *phy)
{
	int ret;

	ret = r8221b_update(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_CTRL,
			    BIT(0), 0);
	if (ret < 0)
		return ret;
	ret = r8221b_update(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_OPTION,
			    RTL8221B_SERDES_OPTION_MODE,
			    RTL8221B_SERDES_OPT_HISGMII_SGMII);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_APPLY0,
			   0x0503);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_APPLY1,
			   0xd433);
	if (ret < 0)
		return ret;
	ret = r8221b_write(phy, MDIO_MMD_VEND1, RTL8221B_VND1_SERDES_APPLY2,
			   0x8020);
	if (ret < 0)
		return ret;

	return 0;
}

static int r8221b_enable_hisgmii(struct phy_device *phy)
{
	int ret, val;

	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PHY_CTRL, 0,
			    RTL8221B_PHY_CTRL_HISGMII);
	if (ret < 0)
		return ret;

	/* BMCR soft reset applies the mode; it clears itself. */
	ret = r8221b_write(phy, MDIO_MMD_VEND2, RTL8221B_VND2_BMCR,
			   RTL8221B_BMCR_RESET);
	if (ret < 0)
		return ret;
	ret = r8221b_poll(phy, MDIO_MMD_VEND2, RTL8221B_VND2_BMCR, val,
			  !(val & RTL8221B_BMCR_RESET), 10000, 2000000);
	if (ret < 0)
		printf("RTL8221B: BMCR reset did not clear (%d)\n", ret);

	return 0;
}

static int r8221b_config(struct phy_device *phy)
{
	unsigned int rev = phy->phy_id & RTL8221B_REV_MASK;
	const char *stage = "ready";
	int ret, val;

	/* Clause 45 only: the driver is matched by ID, not by board address. */
	if (!phy->is_c45)
		return -ENODEV;

	ret = r8221b_wait_ready(phy);
	if (ret < 0)
		goto error;

	stage = "patch";
	if (rev == RTL8221B_REV_8)
		ret = r8221b_load_patch(phy);
	else
		ret = r8221b_update(phy, MDIO_MMD_VEND1,
				    RTL8221B_VND1_SERDES_PREP,
				    RTL8221B_SERDES_PREP_MASK,
				    RTL8221B_SERDES_PREP_VAL);
	if (ret < 0)
		goto error;

	stage = "serdes option";
	ret = r8221b_serdes_option(phy);
	if (ret < 0)
		goto error;

	/* The copper side stays down while the host interface changes mode. */
	stage = "copper power-down";
	ret = r8221b_update(phy, MDIO_MMD_PMAPMD, MDIO_CTRL1, 0,
			    MDIO_CTRL1_LPOWER);
	if (ret < 0)
		goto error;

	stage = "HiSGMII enable";
	ret = r8221b_enable_hisgmii(phy);
	if (ret < 0)
		goto error;

	/* Advertise 10/100/1000/2500 full duplex. */
	stage = "advertisement";
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_ANAR, 0x1e0,
			    0x140);
	if (ret < 0)
		goto error;
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_GBCR, 0x300,
			    0x200);
	if (ret < 0)
		goto error;
	ret = r8221b_update(phy, MDIO_MMD_VEND2, RTL8221B_VND2_ADV_2500, 0,
			    RTL8221B_ADV_2500_FULL);
	if (ret < 0)
		goto error;

	stage = "power-up";
	ret = r8221b_update(phy, MDIO_MMD_PMAPMD, MDIO_CTRL1, MDIO_CTRL1_LPOWER,
			    0);
	if (ret < 0)
		goto error;
	val = r8221b_read(phy, MDIO_MMD_AN, MDIO_CTRL1);
	if (val < 0) {
		ret = val;
		goto error;
	}
	ret = r8221b_write(phy, MDIO_MMD_AN, MDIO_CTRL1,
			   val | MDIO_AN_CTRL1_ENABLE | MDIO_AN_CTRL1_RESTART);
	if (ret < 0)
		goto error;

	stage = "final ready";
	ret = r8221b_wait_ready(phy);
	if (ret < 0)
		goto error;

	return 0;

error:
	printf("RTL8221B: initialization failed at %s: %d\n", stage, ret);

	return ret;
}

static int r8221b_startup(struct phy_device *phy)
{
	int status, val;

	phy->link = 0;

	/* Clause 45 link status is latch-low: drop the stale value first. */
	status = r8221b_read(phy, MDIO_MMD_PMAPMD, MDIO_STAT1);
	if (status < 0)
		return status;
	status = r8221b_read(phy, MDIO_MMD_PMAPMD, MDIO_STAT1);
	if (status < 0)
		return status;
	if (!(status & MDIO_STAT1_LSTATUS))
		return 0;

	val = r8221b_read(phy, MDIO_MMD_VEND2, RTL8221B_VND2_PHYSR);
	if (val < 0)
		return val;

	switch (val & 0x630) {
	case 0x000:
		phy->speed = SPEED_10;
		break;
	case 0x010:
		phy->speed = SPEED_100;
		break;
	case 0x020:
		phy->speed = SPEED_1000;
		break;
	case 0x210:
		phy->speed = SPEED_2500;
		break;
	default:
		return -EINVAL;
	}

	phy->duplex = (val & BIT(3)) ? DUPLEX_FULL : DUPLEX_HALF;
	phy->link = 1;

	return 0;
}

U_BOOT_PHY_DRIVER(rtl8221b) = {
	.name = "Realtek RTL8221B",
	.uid = 0x001cc840,
	.mask = 0xfffffff0,
	.features = PHY_GBIT_FEATURES | SUPPORTED_2500baseX_Full,
	.config = r8221b_config,
	.startup = r8221b_startup,
};
