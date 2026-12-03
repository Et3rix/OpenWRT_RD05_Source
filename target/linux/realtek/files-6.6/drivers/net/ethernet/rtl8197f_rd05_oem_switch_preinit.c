// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL8197F board-local external switch GPIO/pinmux pre-initialisation.
 *
 * The Realtek SMI device probes before ordinary userspace.  Xiaomi RD05 and
 * Tenda Nova MW5 need their OEM pinmux/reset state established before the
 * rtl8365mb DSA driver sends its first SMI transaction.
 */

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/printk.h>
#include <linux/reboot.h>

#define RTL8197F_SYS_BASE	0x18000000
#define RTL8197F_SYS_SIZE	0x00020000
#define RTL8197F_PINMUX0	0x0800
#define RTL8197F_PINMUX1	0x0804
#define RTL8197F_PINMUX2	0x0808
#define RTL8197F_PINMUX14	0x0838
#define RTL8197F_SYS_CLK_MAG	0x0010
#define RTL8197F_WDTCNR		0x311c

#define RTL8197F_GPIO_BASE	0x18003500
#define RTL8197F_GPIO_SIZE	0x00000038
#define RTL8197F_PABCD_CNR	0x0000
#define RTL8197F_PABCD_DIR	0x0008
#define RTL8197F_PABCD_DAT	0x000c
#define RTL8197F_PEFGH_CNR	0x001c
#define RTL8197F_PEFGH_DIR	0x0024
#define RTL8197F_PEFGH_DAT	0x0028

#define RD05_RESET_H2_BIT	26
#define RD05_MDC_H0_BIT		24
#define RD05_MDIO_G7_BIT	23

/* RTL8197F SwitchCore P0 registers (physical 0x1b800000). */
#define RTL8197F_SWCORE_BASE	0x1b800000
#define RTL8197F_SWCORE_SIZE	0x00010000
#define RD05_P0_PCRP0		0x4104
#define RD05_P0_MACCR		0x4000
#define RD05_P0_MACCR1		0x4058
#define RD05_P0_PITCR		0x4100
#define RD05_P0_GMIICR		0x414c
#define RD05_P0_EXTPCR0		0x5108
#define RD05_P0_MACCTRL1	0x5100
#define RD05_P0_PAD_CTRL1	0x0850
#define RD05_PITCR_SDK_BASE	0x154U
#define RD05_SWCORE_RESET	0x4204
#define RD05_SWCORE_IPV6CR1	0x5204
#define RD05_SWCORE_PQPLGR	0x45d8
#define RD05_SWCORE_QRR		0x45dc
#define RD05_SWCORE_IGPRIVCR0	0x5168
#define RD05_SWCORE_IGPRIVCR1	0x516c
#define RD05_SWCORE_IGPRIVCR2	0x5170
#define RD05_SYS_DMA_CLK_CFG	0x100a4
#define RD05_SYS_TXRINGCR	0x10078
#define RD05_TXRINGCR_VG_INIT	0x80090f13U
#define RD05_SWCORE_RESET_BIT	BIT(2)

#define RD05_MACCTRL1_CMAC_CLK_SEL	BIT(0)
#define RD05_MACCTRL1_CMAC_LATPKT_EN	BIT(5)
#define RD05_MACCTRL1_CMAC_LATPKT_TYPE	BIT(6)

#define RD05_PCRP_MAC_SW_RESET		BIT(3)
#define RD05_PCRP_ENABLE_PHY_IF		BIT(0)
#define RD05_PCRP_EN_FORCE_MODE		BIT(25)
#define RD05_PCRP_POLL_LINK_STATUS	BIT(24)
#define RD05_PCRP_EXT_PHYID_SHIFT	26
#define RD05_PCRP_EXT_PHYID_MASK	(0x1fU << RD05_PCRP_EXT_PHYID_SHIFT)
#define RD05_PCRP_FORCE_LINK		BIT(23)
#define RD05_PCRP_FORCE_STATUS_MASK	GENMASK(22, 18)
#define RD05_PCRP_FORCE_SPEED_1000M	(2U << 19)
#define RD05_PCRP_FORCE_DUPLEX		BIT(18)
#define RD05_PCRP_PAUSE_MASK		GENMASK(17, 16)
#define RD05_PCRP_PAUSE_TXRX		(3U << 16)
#define RD05_PCRP_MII_RXER		BIT(13)
#define RD05_PCRP_STP_MASK		GENMASK(5, 4)
#define RD05_PCRP_STP_FORWARDING	(3U << 4)
#define RD05_P0_EXT_PHY_ID		5U

#define RD05_P0GMIICR_CPU_TAG_RX	BIT(25)
#define RD05_P0GMIICR_CPU_TAG_TX	BIT(26)
#define RD05_P0GMIICR_GMAC_MASK		GENMASK(24, 23)
#define RD05_P0GMIICR_RGTXC_MASK	GENMASK(19, 18)
#define RD05_P0GMIICR_RGTXC_3		(3U << 18)
#define RD05_P0GMIICR_TX_DELAY_MASK	BIT(4)
#define RD05_P0GMIICR_RX_DELAY_MASK	GENMASK(2, 0)
#define RD05_P0GMIICR_CONF_DONE		BIT(6)

#define RD05_MACCR_P0_GIGA_LINK		BIT(12)
#define RD05_MACCR1_P0_ROUTER_MODE	BIT(0)
#define RD05_MACCR1_RMD_TAG_MASK	GENMASK(7, 6)
#define RD05_PITCR_P0_EXT_INTERFACE	BIT(0)
#define RD05_PITCR_FIX_IPG_MASK		GENMASK(17, 12)
#define RD05_PITCR_FIX_IPG_8BYTE	BIT(12)
#define RD05_EXTPCR0_TX_IPG_MASK	GENMASK(19, 16)
#define RD05_EXTPCR0_TX_IPG_8BYTE	(8U << 16)

#define MW5_MDC_C2_BIT		18
#define MW5_MDIO_C3_BIT		19
#define MW5_RESET_H2_BIT	26

#define RTL8197F_WDT_ENABLE		BIT(24)
#define RTL8197F_WDT_CLEAR		BIT(23)
#define RTL8197F_WDT_OVSEL_MASK	(BIT(22) | BIT(21))
#define RTL8197F_WDT_OVSEL_15		0
#define RTL8197F_WDT_STOP_PATTERN	(0xa5u << 24)
#define RTL8197F_SYS_SW_RESET		BIT(11)

static void __iomem *rtl8197f_sys_base;
static bool rd05_stock_reset_done;

/*
 * The RTL8197F vendor watchdog driver documents that a bare write of the
 * 0xa5000000 stop pattern can occasionally reset the SoC immediately.
 * Always reload the counter first, then write the exact stop pattern and
 * perform readbacks before the long MW5 switch-reset delays.
 */
static void rtl8197f_stop_watchdog(void)
{
	u32 v;

	if (!rtl8197f_sys_base)
		return;

	v = readl(rtl8197f_sys_base + RTL8197F_WDTCNR);
	writel(v | RTL8197F_WDT_CLEAR,
	       rtl8197f_sys_base + RTL8197F_WDTCNR);
	readl(rtl8197f_sys_base + RTL8197F_WDTCNR);
	writel(RTL8197F_WDT_STOP_PATTERN,
	       rtl8197f_sys_base + RTL8197F_WDTCNR);
	readl(rtl8197f_sys_base + RTL8197F_WDTCNR);
}

static void rtl8197f_assert_reset(void)
{
	u32 v;

	if (!rtl8197f_sys_base)
		return;

	writel(RTL8197F_WDT_CLEAR, rtl8197f_sys_base + RTL8197F_WDTCNR);
	v = readl(rtl8197f_sys_base + RTL8197F_WDTCNR);
	v &= ~RTL8197F_WDT_OVSEL_MASK;
	v &= ~RTL8197F_WDT_STOP_PATTERN;
	v |= RTL8197F_WDT_ENABLE | RTL8197F_WDT_OVSEL_15;
	writel(v, rtl8197f_sys_base + RTL8197F_WDTCNR);

	v = readl(rtl8197f_sys_base + RTL8197F_SYS_CLK_MAG);
	writel(v & ~RTL8197F_SYS_SW_RESET,
	       rtl8197f_sys_base + RTL8197F_SYS_CLK_MAG);
	udelay(1000);
	writel(v | RTL8197F_SYS_SW_RESET,
	       rtl8197f_sys_base + RTL8197F_SYS_CLK_MAG);

	mdelay(2500);
}

static int rtl8197f_restart_handler(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	pr_emerg("rtl8197f-restart: asserting watchdog/software reset\n");
	rtl8197f_assert_reset();
	return NOTIFY_DONE;
}

static struct notifier_block rtl8197f_restart_nb = {
	.notifier_call = rtl8197f_restart_handler,
	.priority = 192,
};

static void rtl8197f_poweroff(void)
{
	pr_emerg("rtl8197f-poweroff: no soft power-off path; resetting\n");
	rtl8197f_assert_reset();
}

/* Stock order: start the SoC P0 RGMII clock/timing before the external
 * RTL8367D is taken out of reset.  Otherwise EXT1 latches its RX sampling
 * phase against a dead clock and the link only works on some boots.
 */
void rtl8197f_rd05_p0_preinit(void)
{
	void __iomem *sw;
	void __iomem *sys = rtl8197f_sys_base;
	struct device_node *eth_np;
	bool local_sys = false;
	bool p0_router_tag = false;
	u32 v;

	eth_np = of_find_compatible_node(NULL, NULL, "realtek,rtl8197f-rtknet");
	if (eth_np) {
		p0_router_tag = of_property_read_bool(eth_np,
						      "realtek,rd05-p0-router-tag");
		of_node_put(eth_np);
	}

	sw = ioremap(RTL8197F_SWCORE_BASE, RTL8197F_SWCORE_SIZE);
	if (!sw) {
		pr_warn("rtl8197f-switch-preinit: failed to map P0 switchcore\n");
		return;
	}
	if (!sys) {
		sys = ioremap(RTL8197F_SYS_BASE, RTL8197F_SYS_SIZE);
		local_sys = true;
	}

	if (sys) {
		/* OEM FullAndSemiReset(): switch-core reset + SYS_CLK_MAG
		 * bit11 pulse, then the initAsicL2 clock gates.  Stock runs
		 * this exactly once before init_8197f_p0(); without it the P0
		 * RGMII clock source is whatever the bootloader left behind,
		 * which is the per-boot latch variable.
		 */
		if (!rd05_stock_reset_done) {
			v = readl(sw + RD05_SWCORE_RESET);
			writel(v | RD05_SWCORE_RESET_BIT,
			       sw + RD05_SWCORE_RESET);
			mdelay(300);

			v = readl(sys + RTL8197F_SYS_CLK_MAG);
			writel(v & ~RTL8197F_SYS_SW_RESET,
			       sys + RTL8197F_SYS_CLK_MAG);
			mdelay(300);
			writel(v | RTL8197F_SYS_SW_RESET,
			       sys + RTL8197F_SYS_CLK_MAG);
			mdelay(50);

			v = readl(sw + RD05_SWCORE_IPV6CR1);
			writel(v | 3, sw + RD05_SWCORE_IPV6CR1);
			v = readl(sys + RD05_SYS_DMA_CLK_CFG);
			writel(v | 0x13, sys + RD05_SYS_DMA_CLK_CFG);
			readl(sys + RD05_SYS_DMA_CLK_CFG);

			rd05_stock_reset_done = true;
			pr_debug("rtl8197f-switch-preinit: RD05 FullAndSemiReset + clock gates done\n");
		}
	}

	v = readl(sw + RD05_P0_PCRP0);
	v &= ~(RD05_PCRP_EXT_PHYID_MASK |
	       RD05_PCRP_EN_FORCE_MODE |
	       RD05_PCRP_POLL_LINK_STATUS |
	       RD05_PCRP_FORCE_LINK |
	       RD05_PCRP_FORCE_STATUS_MASK |
	       RD05_PCRP_PAUSE_MASK |
	       RD05_PCRP_STP_MASK |
	       RD05_PCRP_MAC_SW_RESET |
	       RD05_PCRP_ENABLE_PHY_IF);
	v |= (RD05_P0_EXT_PHY_ID << RD05_PCRP_EXT_PHYID_SHIFT) |
	     RD05_PCRP_EN_FORCE_MODE |
	     RD05_PCRP_FORCE_LINK |
	     RD05_PCRP_FORCE_SPEED_1000M |
	     RD05_PCRP_FORCE_DUPLEX |
	     RD05_PCRP_PAUSE_TXRX |
	     RD05_PCRP_MII_RXER |
	     RD05_PCRP_STP_FORWARDING |
	     RD05_PCRP_ENABLE_PHY_IF;
	writel(v, sw + RD05_P0_PCRP0);
	readl(sw + RD05_P0_PCRP0);
	udelay(10);
	writel(v | RD05_PCRP_MAC_SW_RESET, sw + RD05_P0_PCRP0);
	readl(sw + RD05_P0_PCRP0);

	v = readl(sw + RD05_P0_GMIICR);
	v &= ~(RD05_P0GMIICR_CPU_TAG_RX |
	       RD05_P0GMIICR_CPU_TAG_TX |
	       RD05_P0GMIICR_GMAC_MASK |
	       RD05_P0GMIICR_RGTXC_MASK |
	       RD05_P0GMIICR_TX_DELAY_MASK |
	       RD05_P0GMIICR_RX_DELAY_MASK |
	       RD05_P0GMIICR_CONF_DONE);
	/* RD05 SoC id 0x81970001 takes the VG branch: RX delay 6, TX 0. */
	v |= RD05_P0GMIICR_RGTXC_3 | 6U;
	if (p0_router_tag)
		v |= RD05_P0GMIICR_CPU_TAG_RX | RD05_P0GMIICR_CPU_TAG_TX;
	writel(v, sw + RD05_P0_GMIICR);

	v = readl(sw + RD05_P0_MACCR1);
	v &= ~(RD05_MACCR1_P0_ROUTER_MODE | RD05_MACCR1_RMD_TAG_MASK);
	if (p0_router_tag)
		v |= RD05_MACCR1_P0_ROUTER_MODE;
	writel(v, sw + RD05_P0_MACCR1);

	v = readl(sw + RD05_P0_PITCR);
	v |= RD05_PITCR_P0_EXT_INTERFACE;
	v &= ~RD05_PITCR_FIX_IPG_MASK;
	v |= RD05_PITCR_FIX_IPG_8BYTE;
	writel(v, sw + RD05_P0_PITCR);

	v = readl(sw + RD05_P0_EXTPCR0);
	v &= ~RD05_EXTPCR0_TX_IPG_MASK;
	v |= RD05_EXTPCR0_TX_IPG_8BYTE;
	writel(v, sw + RD05_P0_EXTPCR0);

	v = readl(sw + RD05_P0_MACCR);
	v |= RD05_MACCR_P0_GIGA_LINK;
	writel(v, sw + RD05_P0_MACCR);

	if (sys) {
		v = readl(sys + RD05_P0_PAD_CTRL1);
		v &= 0x019fffff;
		v |= 0xda600000;
		writel(v, sys + RD05_P0_PAD_CTRL1);
		readl(sys + RD05_P0_PAD_CTRL1);
	}

	v = readl(sw + RD05_P0_GMIICR);
	v |= RD05_P0GMIICR_CONF_DONE;
	writel(v, sw + RD05_P0_GMIICR);
	readl(sw + RD05_P0_GMIICR);

	/* Exact OEM initAsicL2 clock block: gates -> MACCTRL1 CMAC_CLK_SEL
	 * -> VG SYS_CLK_MAG 0x3000 -> TXRINGCR/PQPLGR/QRR/IGPRIVCR ->
	 * MACCTRL1 LATPKT_EN/clear type.  This runs before the RTL8367D
	 * reset pulse so EXT1 latches against a live, stock-configured P0
	 * TXC instead of a bootloader/boot-order leftover.
	 */
	v = readl(sw + RD05_P0_MACCTRL1);
	v |= RD05_MACCTRL1_CMAC_CLK_SEL;
	writel(v, sw + RD05_P0_MACCTRL1);
	readl(sw + RD05_P0_MACCTRL1);

	if (sys) {
		v = readl(sys + RTL8197F_SYS_CLK_MAG);
		v |= BIT(12) | BIT(13);
		writel(v, sys + RTL8197F_SYS_CLK_MAG);
		readl(sys + RTL8197F_SYS_CLK_MAG);

		writel(RD05_TXRINGCR_VG_INIT, sys + RD05_SYS_TXRINGCR);
		readl(sys + RD05_SYS_TXRINGCR);
	}

	v = readl(sw + RD05_SWCORE_PQPLGR);
	v = (v & 0xff000000) | 0x00181818;
	writel(v, sw + RD05_SWCORE_PQPLGR);
	writel(0, sw + RD05_SWCORE_QRR);
	writel(0, sw + RD05_SWCORE_IGPRIVCR0);
	writel(0, sw + RD05_SWCORE_IGPRIVCR1);
	writel(0, sw + RD05_SWCORE_IGPRIVCR2);
	readl(sw + RD05_SWCORE_IGPRIVCR2);

	v = readl(sw + RD05_P0_MACCTRL1);
	v |= RD05_MACCTRL1_CMAC_LATPKT_EN;
	v &= ~RD05_MACCTRL1_CMAC_LATPKT_TYPE;
	writel(v, sw + RD05_P0_MACCTRL1);
	readl(sw + RD05_P0_MACCTRL1);

	pr_info("rtl8197f-switch-preinit: RD05 P0 preinit before EXT1 reset (pcrp0=0x%08x p0gmii=0x%08x maccr1=0x%08x router_tag=%u)\n",
		readl(sw + RD05_P0_PCRP0), readl(sw + RD05_P0_GMIICR),
		readl(sw + RD05_P0_MACCR1), p0_router_tag);
	if (local_sys)
		iounmap(sys);
	iounmap(sw);
}
EXPORT_SYMBOL_GPL(rtl8197f_rd05_p0_preinit);

static void rtl8197f_rd05_switch_gpio_init(void __iomem *gpio)
{
	u32 pinmux14, pinmux2, cnr, dir, dat;

	/* OEM PINMUX for RD05: route RGMII RX/TX pins to GMAC P0 */
	writel(0, rtl8197f_sys_base + RTL8197F_PINMUX0);
	writel(0, rtl8197f_sys_base + RTL8197F_PINMUX1);
	pinmux2 = readl(rtl8197f_sys_base + RTL8197F_PINMUX2);
	pinmux2 &= 0xfff0ffff;
	writel(pinmux2, rtl8197f_sys_base + RTL8197F_PINMUX2);

	pinmux14 = readl(rtl8197f_sys_base + RTL8197F_PINMUX14);
	pinmux14 = (pinmux14 & ~(0xf << 28)) | (2 << 28);
	writel(pinmux14, rtl8197f_sys_base + RTL8197F_PINMUX14);

	/* P0 is programmed by realtek-smi immediately before its single
	 * EXT1 reset pulse; doing it here would run the OEM clock block long
	 * before the switch is taken out of reset.
	 */

	cnr = readl(gpio + RTL8197F_PEFGH_CNR);
	dir = readl(gpio + RTL8197F_PEFGH_DIR);
	dat = readl(gpio + RTL8197F_PEFGH_DAT);
	cnr &= ~BIT(RD05_MDC_H0_BIT);
	cnr &= ~BIT(RD05_MDIO_G7_BIT);
	cnr &= ~BIT(RD05_RESET_H2_BIT);
	dir |= BIT(RD05_RESET_H2_BIT);
	/* Pulse the RTL8367D reset (active low) so the external switch always
	 * starts from its default state.  Previously only the release was
	 * performed, so a switch left configured by another firmware (e.g. the
	 * stock image) kept that state across a warm reboot and broke the DSA
	 * CPU-tag path. */
	/* Hold the RTL8367D in reset until realtek-smi has programmed P0 and
	 * performs the single OEM 1 s assert / 1 s release pulse.  The old
	 * postcore 100 ms release created a second, earlier EXT1 latch before
	 * the P0 clock block was live; stock resets EXT1 exactly once.
	 */
	dat &= ~BIT(RD05_RESET_H2_BIT);
	writel(cnr, gpio + RTL8197F_PEFGH_CNR);
	writel(dat, gpio + RTL8197F_PEFGH_DAT);
	writel(dir, gpio + RTL8197F_PEFGH_DIR);

	pr_debug("rtl8197f-switch-preinit: RD05 H2 held low for single realtek-smi reset, SMI H0/G7 prepared\n");
}

static void rtl8197f_mw5_switch_gpio_init(void __iomem *gpio)
{
	u32 abcd_cnr, abcd_dir, abcd_dat;
	u32 efgh_cnr, efgh_dir, efgh_dat;

	/* Exact RTL8197FS vendor sequence before C2/C3 SMI setup. */
	writel(0, rtl8197f_sys_base + RTL8197F_PINMUX0);
	writel(0, rtl8197f_sys_base + RTL8197F_PINMUX1);

	abcd_cnr = readl(gpio + RTL8197F_PABCD_CNR);
	abcd_dir = readl(gpio + RTL8197F_PABCD_DIR);
	abcd_dat = readl(gpio + RTL8197F_PABCD_DAT);
	abcd_cnr &= ~(BIT(MW5_MDC_C2_BIT) | BIT(MW5_MDIO_C3_BIT));
	abcd_dir |= BIT(MW5_MDC_C2_BIT) | BIT(MW5_MDIO_C3_BIT);
	abcd_dat |= BIT(MW5_MDC_C2_BIT) | BIT(MW5_MDIO_C3_BIT);
	writel(abcd_cnr, gpio + RTL8197F_PABCD_CNR);
	writel(abcd_dat, gpio + RTL8197F_PABCD_DAT);
	writel(abcd_dir, gpio + RTL8197F_PABCD_DIR);

	efgh_cnr = readl(gpio + RTL8197F_PEFGH_CNR);
	efgh_dir = readl(gpio + RTL8197F_PEFGH_DIR);
	efgh_dat = readl(gpio + RTL8197F_PEFGH_DAT);
	efgh_cnr &= ~BIT(MW5_RESET_H2_BIT);
	efgh_dir |= BIT(MW5_RESET_H2_BIT);
	efgh_dat &= ~BIT(MW5_RESET_H2_BIT);
	writel(efgh_cnr, gpio + RTL8197F_PEFGH_CNR);
	writel(efgh_dat, gpio + RTL8197F_PEFGH_DAT);
	writel(efgh_dir, gpio + RTL8197F_PEFGH_DIR);
	msleep(1000);

	efgh_dat |= BIT(MW5_RESET_H2_BIT);
	writel(efgh_dat, gpio + RTL8197F_PEFGH_DAT);
	msleep(1000);

	/* Vendor PIN_MUX_SEL2 value selecting C2/C3 for the 83xx SMI path. */
	writel(0x0660, rtl8197f_sys_base + RTL8197F_PINMUX2);

	pr_info("rtl8197f-switch-preinit: MW5 SMI C2/C3, H2 reset low/high 1s, PINMUX2=0x0660\n");
}

static int __init rtl8197f_oem_switch_preinit(void)
{
	bool rd05 = of_machine_is_compatible("xiaomi,r4-rd05");
	bool mw5 = of_machine_is_compatible("tenda,nova-mw5");
	void __iomem *gpio;
	int ret;

	if (!rd05 && !mw5)
		return 0;

	rtl8197f_sys_base = ioremap(RTL8197F_SYS_BASE, RTL8197F_SYS_SIZE);
	if (!rtl8197f_sys_base) {
		pr_warn("rtl8197f-switch-preinit: failed to map system registers\n");
		return 0;
	}

	/* Stop the bootloader watchdog before the MW5 2 x 1 s reset delays. */
	rtl8197f_stop_watchdog();

	gpio = ioremap(RTL8197F_GPIO_BASE, RTL8197F_GPIO_SIZE);
	if (!gpio) {
		pr_warn("rtl8197f-switch-preinit: failed to map GPIO registers\n");
		return 0;
	}

	if (rd05)
		rtl8197f_rd05_switch_gpio_init(gpio);
	else
		rtl8197f_mw5_switch_gpio_init(gpio);

	iounmap(gpio);

	/* Repeat the safe kick-then-stop sequence after switch reset/pinmux. */
	rtl8197f_stop_watchdog();
	ret = register_restart_handler(&rtl8197f_restart_nb);
	if (ret)
		pr_warn("rtl8197f-restart: handler registration failed: %d\n", ret);
	else
		pr_info("rtl8197f-restart: watchdog/software reset handler registered\n");

	pm_power_off = rtl8197f_poweroff;
	return 0;
}
postcore_initcall(rtl8197f_oem_switch_preinit);
