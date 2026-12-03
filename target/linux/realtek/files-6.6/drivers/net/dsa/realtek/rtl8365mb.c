// SPDX-License-Identifier: GPL-2.0
/* Realtek SMI subdriver for the Realtek RTL8365MB-VC ethernet switch.
 *
 * Copyright (C) 2021 Alvin Šipraga <alsi@bang-olufsen.dk>
 * Copyright (C) 2021 Michael Rasmussen <mir@bang-olufsen.dk>
 *
 * The RTL8365MB-VC is a 4+1 port 10/100/1000M switch controller. It includes 4
 * integrated PHYs for the user facing ports, and an extension interface which
 * can be connected to the CPU - or another PHY - via either MII, RMII, or
 * RGMII. The switch is configured via the Realtek Simple Management Interface
 * (SMI), which uses the MDIO/MDC lines.
 *
 * Below is a simplified block diagram of the chip and its relevant interfaces.
 *
 *                          .-----------------------------------.
 *                          |                                   |
 *         UTP <---------------> Giga PHY <-> PCS <-> P0 GMAC   |
 *         UTP <---------------> Giga PHY <-> PCS <-> P1 GMAC   |
 *         UTP <---------------> Giga PHY <-> PCS <-> P2 GMAC   |
 *         UTP <---------------> Giga PHY <-> PCS <-> P3 GMAC   |
 *                          |                                   |
 *     CPU/PHY <-MII/RMII/RGMII--->  Extension  <---> Extension |
 *                          |       interface 1        GMAC 1   |
 *                          |                                   |
 *     SMI driver/ <-MDC/SCL---> Management    ~~~~~~~~~~~~~~   |
 *        EEPROM   <-MDIO/SDA--> interface     ~REALTEK ~~~~~   |
 *                          |                  ~RTL8365MB ~~~   |
 *                          |                  ~GXXXC TAIWAN~   |
 *        GPIO <--------------> Reset          ~~~~~~~~~~~~~~   |
 *                          |                                   |
 *      Interrupt  <----------> Link UP/DOWN events             |
 *      controller          |                                   |
 *                          '-----------------------------------'
 *
 * The driver uses DSA to integrate the 4 user and 1 extension ports into the
 * kernel. Netdevices are created for the user ports, as are PHY devices for
 * their integrated PHYs. The device tree firmware should also specify the link
 * partner of the extension port - either via a fixed-link or other phy-handle.
 * See the device tree bindings for more detailed information. Note that the
 * driver has only been tested with a fixed-link, but in principle it should not
 * matter.
 *
 * NOTE: Currently, only the RGMII interface is implemented in this driver.
 *
 * The interrupt line is asserted on link UP/DOWN events. The driver creates a
 * custom irqchip to handle this interrupt and demultiplex the events by reading
 * the status registers via SMI. Interrupts are then propagated to the relevant
 * PHY device.
 *
 * The EEPROM contains initial register values which the chip will read over I2C
 * upon hardware reset. It is also possible to omit the EEPROM. In both cases,
 * the driver will manually reprogram some registers using jam tables to reach
 * an initial state defined by the vendor driver.
 *
 * This Linux driver is written based on an OS-agnostic vendor driver from
 * Realtek. The reference GPL-licensed sources can be found in the OpenWrt
 * source tree under the name rtl8367c. The vendor driver claims to support a
 * number of similar switch controllers from Realtek, but the only hardware we
 * have is the RTL8365MB-VC. Moreover, there does not seem to be any chip under
 * the name RTL8367C. Although one wishes that the 'C' stood for some kind of
 * common hardware revision, there exist examples of chips with the suffix -VC
 * which are explicitly not supported by the rtl8367c driver and which instead
 * require the rtl8367d vendor driver. With all this uncertainty, the driver has
 * been modestly named rtl8365mb. Future implementors may wish to rename things
 * accordingly.
 *
 * In the same family of chips, some carry up to 8 user ports and up to 2
 * extension ports. Where possible this driver tries to make things generic, but
 * more work must be done to support these configurations. According to
 * documentation from Realtek, the family should include the following chips:
 *
 *  - RTL8363NB
 *  - RTL8363NB-VB
 *  - RTL8363SC
 *  - RTL8363SC-VB
 *  - RTL8364NB
 *  - RTL8364NB-VB
 *  - RTL8365MB-VC
 *  - RTL8366SC
 *  - RTL8367RB-VB
 *  - RTL8367SB
 *  - RTL8367S
 *  - RTL8370MB
 *  - RTL8310SR
 *
 * Some of the register logic for these additional chips has been skipped over
 * while implementing this driver. It is therefore not possible to assume that
 * things will work out-of-the-box for other chips, and a careful review of the
 * vendor driver may be needed to expand support. The RTL8365MB-VC seems to be
 * one of the simpler chips.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/irqdomain.h>
#include <linux/mutex.h>
#include <linux/moduleparam.h>
#include <linux/of_irq.h>
#include <linux/proc_fs.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/if_bridge.h>
#include <linux/if_vlan.h>

#include <linux/mii.h>
#include <linux/phy.h>
#include "realtek.h"

/* Family-specific data and limits */
#define RTL8365MB_PHYADDRMAX		7
#define RTL8365MB_NUM_PHYREGS		32
#define RTL8365MB_PHYREGMAX		(RTL8365MB_NUM_PHYREGS - 1)
#define RTL8365MB_MAX_NUM_PORTS		11
#define RTL8365MB_MAX_NUM_EXTINTS	3
#define RTL8365MB_LEARN_LIMIT_MAX	2112

/* Chip identification registers */
#define RTL8365MB_CHIP_ID_REG		0x1300

#define RTL8365MB_CHIP_VER_REG		0x1301

#define RTL8365MB_MAGIC_REG		0x13C2
#define   RTL8365MB_MAGIC_VALUE		0x0249

/* Chip reset register */
#define RTL8365MB_CHIP_RESET_REG	0x1322
#define RTL8365MB_CHIP_RESET_SW_MASK	0x0002
#define RTL8365MB_CHIP_RESET_HW_MASK	0x0001

/* Interrupt polarity register */
#define RTL8365MB_INTR_POLARITY_REG	0x1100
#define   RTL8365MB_INTR_POLARITY_MASK	0x0001
#define   RTL8365MB_INTR_POLARITY_HIGH	0
#define   RTL8365MB_INTR_POLARITY_LOW	1

/* Interrupt control/status register - enable/check specific interrupt types */
#define RTL8365MB_INTR_CTRL_REG			0x1101
#define RTL8365MB_INTR_STATUS_REG		0x1102
#define   RTL8365MB_INTR_SLIENT_START_2_MASK	0x1000
#define   RTL8365MB_INTR_SLIENT_START_MASK	0x0800
#define   RTL8365MB_INTR_ACL_ACTION_MASK	0x0200
#define   RTL8365MB_INTR_CABLE_DIAG_FIN_MASK	0x0100
#define   RTL8365MB_INTR_INTERRUPT_8051_MASK	0x0080
#define   RTL8365MB_INTR_LOOP_DETECTION_MASK	0x0040
#define   RTL8365MB_INTR_GREEN_TIMER_MASK	0x0020
#define   RTL8365MB_INTR_SPECIAL_CONGEST_MASK	0x0010
#define   RTL8365MB_INTR_SPEED_CHANGE_MASK	0x0008
#define   RTL8365MB_INTR_LEARN_OVER_MASK	0x0004
#define   RTL8365MB_INTR_METER_EXCEEDED_MASK	0x0002
#define   RTL8365MB_INTR_LINK_CHANGE_MASK	0x0001
#define   RTL8365MB_INTR_ALL_MASK                      \
		(RTL8365MB_INTR_SLIENT_START_2_MASK |  \
		 RTL8365MB_INTR_SLIENT_START_MASK |    \
		 RTL8365MB_INTR_ACL_ACTION_MASK |      \
		 RTL8365MB_INTR_CABLE_DIAG_FIN_MASK |  \
		 RTL8365MB_INTR_INTERRUPT_8051_MASK |  \
		 RTL8365MB_INTR_LOOP_DETECTION_MASK |  \
		 RTL8365MB_INTR_GREEN_TIMER_MASK |     \
		 RTL8365MB_INTR_SPECIAL_CONGEST_MASK | \
		 RTL8365MB_INTR_SPEED_CHANGE_MASK |    \
		 RTL8365MB_INTR_LEARN_OVER_MASK |      \
		 RTL8365MB_INTR_METER_EXCEEDED_MASK |  \
		 RTL8365MB_INTR_LINK_CHANGE_MASK)

/* Per-port interrupt type status registers */
#define RTL8365MB_PORT_LINKDOWN_IND_REG		0x1106
#define   RTL8365MB_PORT_LINKDOWN_IND_MASK	0x07FF

#define RTL8365MB_PORT_LINKUP_IND_REG		0x1107
#define   RTL8365MB_PORT_LINKUP_IND_MASK	0x07FF

/* PHY indirect access registers */
#define RTL8365MB_INDIRECT_ACCESS_CTRL_REG			0x1F00
#define   RTL8365MB_INDIRECT_ACCESS_CTRL_RW_MASK		0x0002
#define   RTL8365MB_INDIRECT_ACCESS_CTRL_RW_READ		0
#define   RTL8365MB_INDIRECT_ACCESS_CTRL_RW_WRITE		1
#define   RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_MASK		0x0001
#define   RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_VALUE		1
#define RTL8365MB_INDIRECT_ACCESS_STATUS_REG			0x1F01
#define RTL8365MB_INDIRECT_ACCESS_ADDRESS_REG			0x1F02
#define   RTL8365MB_INDIRECT_ACCESS_ADDRESS_OCPADR_5_1_MASK	GENMASK(4, 0)
#define   RTL8365MB_INDIRECT_ACCESS_ADDRESS_PHYNUM_MASK		GENMASK(7, 5)
#define   RTL8365MB_INDIRECT_ACCESS_ADDRESS_OCPADR_9_6_MASK	GENMASK(11, 8)
#define   RTL8365MB_PHY_BASE					0x2000
#define RTL8365MB_INDIRECT_ACCESS_WRITE_DATA_REG		0x1F03
#define RTL8365MB_INDIRECT_ACCESS_READ_DATA_REG			0x1F04

/* PHY OCP address prefix register */
#define RTL8365MB_GPHY_OCP_MSB_0_REG			0x1D15
#define   RTL8365MB_GPHY_OCP_MSB_0_CFG_CPU_OCPADR_MASK	0x0FC0
#define RTL8365MB_PHY_OCP_ADDR_PREFIX_MASK		0xFC00

/* The PHY OCP addresses of PHY registers 0~31 start here */
#define RTL8365MB_PHY_OCP_ADDR_PHYREG_BASE		0xA400

/* External interface port mode values - used in DIGITAL_INTERFACE_SELECT */
#define RTL8365MB_EXT_PORT_MODE_DISABLE		0
#define RTL8365MB_EXT_PORT_MODE_RGMII		1
#define RTL8365MB_EXT_PORT_MODE_MII_MAC		2
#define RTL8365MB_EXT_PORT_MODE_MII_PHY		3
#define RTL8365MB_EXT_PORT_MODE_TMII_MAC	4
#define RTL8365MB_EXT_PORT_MODE_TMII_PHY	5
#define RTL8365MB_EXT_PORT_MODE_GMII		6
#define RTL8365MB_EXT_PORT_MODE_RMII_MAC	7
#define RTL8365MB_EXT_PORT_MODE_RMII_PHY	8
#define RTL8365MB_EXT_PORT_MODE_SGMII		9
#define RTL8365MB_EXT_PORT_MODE_HSGMII		10
#define RTL8365MB_EXT_PORT_MODE_1000X_100FX	11
#define RTL8365MB_EXT_PORT_MODE_1000X		12
#define RTL8365MB_EXT_PORT_MODE_100FX		13

/* External interface mode configuration registers 0~1 */
#define RTL8365MB_DIGITAL_INTERFACE_SELECT_REG0		0x1305 /* EXT1 */
#define RTL8365MB_DIGITAL_INTERFACE_SELECT_REG1		0x13C3 /* EXT2 */
#define RTL8365MB_DIGITAL_INTERFACE_SELECT_REG(_extint) \
		((_extint) == 1 ? RTL8365MB_DIGITAL_INTERFACE_SELECT_REG0 : \
		 (_extint) == 2 ? RTL8365MB_DIGITAL_INTERFACE_SELECT_REG1 : \
		 0x0)
#define   RTL8365MB_DIGITAL_INTERFACE_SELECT_MODE_MASK(_extint) \
		(0xF << RTL8365MB_DIGITAL_INTERFACE_SELECT_MODE_OFFSET(_extint))
#define   RTL8365MB_DIGITAL_INTERFACE_SELECT_MODE_OFFSET(_extint) \
		(((_extint) % 2) * 4)

/* External interface RGMII TX/RX delay configuration registers 0~2 */
#define RTL8365MB_EXT_RGMXF_REG0		0x1306 /* EXT0 */
#define RTL8365MB_EXT_RGMXF_REG1		0x1307 /* EXT1 */
#define RTL8365MB_EXT_RGMXF_REG2		0x13C5 /* EXT2 */
#define RTL8365MB_EXT_RGMXF_REG(_extint) \
		((_extint) == 0 ? RTL8365MB_EXT_RGMXF_REG0 : \
		 (_extint) == 1 ? RTL8365MB_EXT_RGMXF_REG1 : \
		 (_extint) == 2 ? RTL8365MB_EXT_RGMXF_REG2 : \
		 0x0)
#define   RTL8365MB_EXT_RGMXF_RXDELAY_MASK	0x0007
#define   RTL8365MB_EXT_RGMXF_TXDELAY_MASK	0x0008

/* External interface port speed values - used in DIGITAL_INTERFACE_FORCE */
#define RTL8365MB_PORT_SPEED_10M	0
#define RTL8365MB_PORT_SPEED_100M	1
#define RTL8365MB_PORT_SPEED_1000M	2

/* External interface force configuration registers 0~2 */
#define RTL8365MB_DIGITAL_INTERFACE_FORCE_REG0		0x1310 /* EXT0 */
#define RTL8365MB_DIGITAL_INTERFACE_FORCE_REG1		0x1311 /* EXT1 */
#define RTL8365MB_DIGITAL_INTERFACE_FORCE_REG2		0x13C4 /* EXT2 */
#define RTL8365MB_DIGITAL_INTERFACE_FORCE_REG(_extint) \
		((_extint) == 0 ? RTL8365MB_DIGITAL_INTERFACE_FORCE_REG0 : \
		 (_extint) == 1 ? RTL8365MB_DIGITAL_INTERFACE_FORCE_REG1 : \
		 (_extint) == 2 ? RTL8365MB_DIGITAL_INTERFACE_FORCE_REG2 : \
		 0x0)
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_EN_MASK		0x1000
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_NWAY_MASK		0x0080
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_TXPAUSE_MASK	0x0040
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_RXPAUSE_MASK	0x0020
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_LINK_MASK		0x0010
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_DUPLEX_MASK		0x0004
#define   RTL8365MB_DIGITAL_INTERFACE_FORCE_SPEED_MASK		0x0003

/* RTL8367D-specific EXT/RGMII and MAC force registers. These are the
 * mainline-safe subset of the GPL RTL8367D DAL needed to expose the
 * external CPU link through DSA/phylink.
 */
#define RTL8367D_MAC_FORCE_REG(_port)		(0x12c0 + (_port))
#define RTL8367D_MAC_FORCE_EN_REG(_port)	(0x12c8 + (_port))
#define RTL8367D_CHIP_DEBUG0_REG		0x1303
#define   RTL8367D_CHIP_DEBUG0_EXT1_MASK	(BIT(9) | BIT(6) | BIT(4) | BIT(1))
#define RTL8367D_CHIP_DEBUG1_REG		0x1304
#define   RTL8367D_CHIP_DEBUG1_EXT1_MASK	(GENMASK(14, 12) | GENMASK(10, 8))
#define   RTL8367D_CHIP_DEBUG1_EXT1_VAL		(FIELD_PREP(GENMASK(14, 12), 7) | \
						 FIELD_PREP(GENMASK(10, 8), 5))
#define RTL8367D_TOP_CON0_REG			0x1d70
#define   RTL8367D_TOP_CON0_MAC7_EXT1		BIT(13)
#define   RTL8367D_TOP_CON0_MAC4_EXT1		BIT(12)
#define RTL8367D_SDS1_MISC0_REG		0x1d78
#define   RTL8367D_SDS1_MODE_MASK		GENMASK(4, 0)
#define   RTL8367D_SDS1_MODE_DISABLE		0x1f
#define RTL8367D_SYNC_FIFO1_REG		0x13f7
#define   RTL8367D_SYNC_FIFO_TX_ERR_MASK	GENMASK(10, 8)
#define   RTL8367D_SYNC_FIFO_RX_ERR_MASK	GENMASK(7, 0)
#define RTL8367D_EXT_TXC_DLY_REG		0x13f9
#define   RTL8367D_EXT1_RGMII_TX_DLY_MASK	GENMASK(5, 3)
#define RTL8367D_PORT7_MISC_CFG_REG		0x00ee
#define   RTL8367D_PORT7_CRC_SKIP		BIT(8)
#define RTL8367D_EXT1_SSC_CTRL_REG		0x1d52
#define RTL8367D_EXT1_SSC_SEED_REG		0x1d53
#define RTL8367D_EXT1_SSC_POLY_REG		0x1d54
#define RTL8367D_EXT1_SSC_DIV_REG		0x1d55
#define RTL8367D_EXT1_SSC_CTRL_ENABLE		0x2473
#define RTL8367D_EXT1_SSC_SEED_ENABLE		0x0001
#define RTL8367D_EXT1_SSC_POLY_ENABLE		0x05fa
#define RTL8367D_EXT1_SSC_DIV_ENABLE		0x000f
#define RTL8367D_EXT1_SSC_CTRL_DISABLE		0x2411
#define RTL8367D_EXT1_SSC_SEED_DISABLE		0x8000
#define RTL8367D_EXT1_SSC_POLY_DISABLE		0x0008
#define RTL8367D_EXT1_SSC_DIV_DISABLE		0x000f
#define RTL8367D_BYPASS_LINE_RATE_REG		0x03f7
#define RTL8367D_BYPASS_EXT1_BIT		BIT(2)
#define   RTL8367D_PORT_STATUS_SPEED1_MASK	GENMASK(13, 12)
#define   RTL8367D_PORT_STATUS_SPEED1_SHIFT	10

/* CPU port mask register - controls which ports are treated as CPU ports */
#define RTL8365MB_CPU_PORT_MASK_REG	0x1219
#define   RTL8365MB_CPU_PORT_MASK_MASK	0x07FF

/* CPU control register */
#define RTL8365MB_CPU_CTRL_REG			0x121A
#define   RTL8365MB_CPU_CTRL_TRAP_PORT_EXT_MASK	0x0400
#define   RTL8365MB_CPU_CTRL_TAG_FORMAT_MASK	0x0200
#define   RTL8365MB_CPU_CTRL_RXBYTECOUNT_MASK	0x0080
#define   RTL8365MB_CPU_CTRL_TAG_POSITION_MASK	0x0040
#define   RTL8365MB_CPU_CTRL_TRAP_PORT_MASK	0x0038
#define   RTL8365MB_CPU_CTRL_INSERTMODE_MASK	0x0006
#define   RTL8365MB_CPU_CTRL_EN_MASK		0x0001

#define RTL8367D_PORT_BASED_FID_EN_REG		0x07AC
#define RTL8367D_PORT_BASED_FID_REG(port)	(0x07AD + (port))

/* RTL8367D SDK/OEM forwarding, flooding and VLAN registers used by the
 * Xiaomi RD05 board.  These are programmed only for RTL8367D and only to
 * establish the standard DSA CPU-port datapath; swconfig/private IOCTL ABI is
 * intentionally not reintroduced.
 */
#define RTL8365MB_UNDA_FLOODING_PMSK_REG		0x0890
#define RTL8365MB_UNMCAST_FLOODING_PMSK_REG	0x0891
#define RTL8365MB_BCAST_FLOODING_PMSK_REG		0x0892
#define RTL8365MB_SOURCE_PORT_PERMIT_REG		0x08c5
#define RTL8365MB_UNKNOWN_IPV4_MULTICAST_CTRL0_REG	0x08c9
#define RTL8365MB_UNKNOWN_IPV6_MULTICAST_CTRL0_REG	0x08cb
#define RTL8365MB_UNKNOWN_L2_MULTICAST_CTRL0_REG	0x08cd
#define RTL8365MB_UNKNOWN_UCAST_DA_PORT_BEHAVE_REG	0x09c0
#define RTL8365MB_LOOKUP_HIT_ISO_ACT_REG		0x0a10
#define RTL8365MB_RTL8367D_PHY_PORTS_MASK		0x00ff

/* RTL8367D/C-family mirror/monitor registers.  They are used only by the RD05
 * v29 diagnostic ingress-force-to-CPU matrix.  The default mode leaves mirror
 * disabled; non-zero modes can copy ingress traffic from UTP1/lan2 to CPU7/6
 * before normal VLAN/FDB/flood decisions would otherwise drop it.
 */
#define RTL8367D_MIRROR_CTRL3_REG		0x09c1
#define   RTL8367D_MIRROR_RX_OVERRIDE_EN	BIT(0)
#define RTL8367D_MIRROR_CTRL2_REG		0x09da
#define   RTL8367D_MIRROR_RX_VLAN_LEAKY	BIT(1)
#define   RTL8367D_MIRROR_RX_ISO_LEAKY	BIT(3)
#define RTL8367D_MIRROR_CTRL_REG		0x121c
#define   RTL8367D_MIRROR_SOURCE_PORT_MASK	GENMASK(3, 0)
#define   RTL8367D_MIRROR_MONITOR_PORT_MASK	GENMASK(7, 4)
#define   RTL8367D_MIRROR_RX_EN		BIT(9)
#define   RTL8367D_MIRROR_TX_EN		BIT(10)
#define   RTL8367D_MIRROR_ISO_EN		BIT(11)
#define RTL8367D_MIRROR_SRC_PMSK_REG		0x12fb
#define   RTL8367D_MIRROR_SRC_PMSK_MASK	0x07ff

/* RTL8367D CVLAN/PVID registers from the GPL vendor DAL.  The PVID registers
 * are direct 12-bit per-physical-port VID fields on RTL8367D.
 */
#define RTL8367D_TABLE_ACCESS_CTRL_REG		0x0500
#define RTL8367D_TABLE_ACCESS_ADDR_REG		0x0501
#define RTL8367D_TABLE_WRITE_DATA0_REG		0x0510
#define RTL8367D_TABLE_WRITE_DATA1_REG		0x0511
#define RTL8367D_TABLE_ACCESS_CVLAN_WRITE	0x000b
#define RTL8367D_TABLE_ACCESS_MASK		0x000f
#define RTL8367D_VLAN_PVID_CTRL_BASE		0x0700
#define RTL8367D_VLAN_PVID_CTRL_REG(_port)	(RTL8367D_VLAN_PVID_CTRL_BASE + (_port))
#define RTL8367D_VLAN_PVID_CTRL_MASK		0x0fff
#define RTL8367D_VLAN_CTRL_REG			0x07a8
#define RTL8367D_VLAN_INGRESS_REG		0x07a9
#define RTL8367D_VLAN_ACCEPT_CTRL0_REG		0x07aa
#define RTL8367D_RD05_OEM_VID			9

/* Maximum packet length register */
#define RTL8365MB_CFG0_MAX_LEN_REG	0x088C
#define   RTL8365MB_CFG0_MAX_LEN_MASK	0x3FFF
#define RTL8365MB_CFG0_MAX_LEN_MAX	0x3FFF

/* Port learning limit registers */
#define RTL8365MB_LUT_PORT_LEARN_LIMIT_BASE		0x0A20
#define RTL8365MB_LUT_PORT_LEARN_LIMIT_REG(_physport) \
		(RTL8365MB_LUT_PORT_LEARN_LIMIT_BASE + (_physport))

/* Port isolation (forwarding mask) registers */
#define RTL8365MB_PORT_ISOLATION_REG_BASE		0x08A2
#define RTL8365MB_PORT_ISOLATION_REG(_physport) \
		(RTL8365MB_PORT_ISOLATION_REG_BASE + (_physport))
#define   RTL8365MB_PORT_ISOLATION_MASK			0x07FF

/* MSTP port state registers - indexed by tree instance */
#define RTL8365MB_MSTI_CTRL_BASE			0x0A00
#define RTL8365MB_MSTI_CTRL_REG(_msti, _physport) \
		(RTL8365MB_MSTI_CTRL_BASE + ((_msti) << 1) + ((_physport) >> 3))
#define   RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET(_physport) ((_physport) << 1)
#define   RTL8365MB_MSTI_CTRL_PORT_STATE_MASK(_physport) \
		(0x3 << RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET((_physport)))

/* MIB counter value registers */
#define RTL8365MB_MIB_COUNTER_BASE	0x1000
#define RTL8365MB_MIB_COUNTER_REG(_x)	(RTL8365MB_MIB_COUNTER_BASE + (_x))

/* MIB counter address register */
#define RTL8365MB_MIB_ADDRESS_REG		0x1004
#define   RTL8365MB_MIB_ADDRESS_PORT_OFFSET	0x007C
#define   RTL8365MB_MIB_ADDRESS(_p, _x) \
		(((RTL8365MB_MIB_ADDRESS_PORT_OFFSET) * (_p) + (_x)) >> 2)

#define RTL8365MB_MIB_CTRL0_REG			0x1005
#define   RTL8365MB_MIB_CTRL0_RESET_MASK	0x0002
#define   RTL8365MB_MIB_CTRL0_BUSY_MASK		0x0001

/* The DSA callback .get_stats64 runs in atomic context, so we are not allowed
 * to block. On the other hand, accessing MIB counters absolutely requires us to
 * block. The solution is thus to schedule work which polls the MIB counters
 * asynchronously and updates some private data, which the callback can then
 * fetch atomically. Three seconds should be a good enough polling interval.
 */
#define RTL8365MB_STATS_INTERVAL_JIFFIES	(3 * HZ)

enum rtl8365mb_mib_counter_index {
	RTL8365MB_MIB_ifInOctets,
	RTL8365MB_MIB_dot3StatsFCSErrors,
	RTL8365MB_MIB_dot3StatsSymbolErrors,
	RTL8365MB_MIB_dot3InPauseFrames,
	RTL8365MB_MIB_dot3ControlInUnknownOpcodes,
	RTL8365MB_MIB_etherStatsFragments,
	RTL8365MB_MIB_etherStatsJabbers,
	RTL8365MB_MIB_ifInUcastPkts,
	RTL8365MB_MIB_etherStatsDropEvents,
	RTL8365MB_MIB_ifInMulticastPkts,
	RTL8365MB_MIB_ifInBroadcastPkts,
	RTL8365MB_MIB_inMldChecksumError,
	RTL8365MB_MIB_inIgmpChecksumError,
	RTL8365MB_MIB_inMldSpecificQuery,
	RTL8365MB_MIB_inMldGeneralQuery,
	RTL8365MB_MIB_inIgmpSpecificQuery,
	RTL8365MB_MIB_inIgmpGeneralQuery,
	RTL8365MB_MIB_inMldLeaves,
	RTL8365MB_MIB_inIgmpLeaves,
	RTL8365MB_MIB_etherStatsOctets,
	RTL8365MB_MIB_etherStatsUnderSizePkts,
	RTL8365MB_MIB_etherOversizeStats,
	RTL8365MB_MIB_etherStatsPkts64Octets,
	RTL8365MB_MIB_etherStatsPkts65to127Octets,
	RTL8365MB_MIB_etherStatsPkts128to255Octets,
	RTL8365MB_MIB_etherStatsPkts256to511Octets,
	RTL8365MB_MIB_etherStatsPkts512to1023Octets,
	RTL8365MB_MIB_etherStatsPkts1024to1518Octets,
	RTL8365MB_MIB_ifOutOctets,
	RTL8365MB_MIB_dot3StatsSingleCollisionFrames,
	RTL8365MB_MIB_dot3StatsMultipleCollisionFrames,
	RTL8365MB_MIB_dot3StatsDeferredTransmissions,
	RTL8365MB_MIB_dot3StatsLateCollisions,
	RTL8365MB_MIB_etherStatsCollisions,
	RTL8365MB_MIB_dot3StatsExcessiveCollisions,
	RTL8365MB_MIB_dot3OutPauseFrames,
	RTL8365MB_MIB_ifOutDiscards,
	RTL8365MB_MIB_dot1dTpPortInDiscards,
	RTL8365MB_MIB_ifOutUcastPkts,
	RTL8365MB_MIB_ifOutMulticastPkts,
	RTL8365MB_MIB_ifOutBroadcastPkts,
	RTL8365MB_MIB_outOampduPkts,
	RTL8365MB_MIB_inOampduPkts,
	RTL8365MB_MIB_inIgmpJoinsSuccess,
	RTL8365MB_MIB_inIgmpJoinsFail,
	RTL8365MB_MIB_inMldJoinsSuccess,
	RTL8365MB_MIB_inMldJoinsFail,
	RTL8365MB_MIB_inReportSuppressionDrop,
	RTL8365MB_MIB_inLeaveSuppressionDrop,
	RTL8365MB_MIB_outIgmpReports,
	RTL8365MB_MIB_outIgmpLeaves,
	RTL8365MB_MIB_outIgmpGeneralQuery,
	RTL8365MB_MIB_outIgmpSpecificQuery,
	RTL8365MB_MIB_outMldReports,
	RTL8365MB_MIB_outMldLeaves,
	RTL8365MB_MIB_outMldGeneralQuery,
	RTL8365MB_MIB_outMldSpecificQuery,
	RTL8365MB_MIB_inKnownMulticastPkts,
	RTL8365MB_MIB_END,
};

struct rtl8365mb_mib_counter {
	u32 offset;
	u32 length;
	const char *name;
};

#define RTL8365MB_MAKE_MIB_COUNTER(_offset, _length, _name) \
		[RTL8365MB_MIB_ ## _name] = { _offset, _length, #_name }

static struct rtl8365mb_mib_counter rtl8365mb_mib_counters[] = {
	RTL8365MB_MAKE_MIB_COUNTER(0, 4, ifInOctets),
	RTL8365MB_MAKE_MIB_COUNTER(4, 2, dot3StatsFCSErrors),
	RTL8365MB_MAKE_MIB_COUNTER(6, 2, dot3StatsSymbolErrors),
	RTL8365MB_MAKE_MIB_COUNTER(8, 2, dot3InPauseFrames),
	RTL8365MB_MAKE_MIB_COUNTER(10, 2, dot3ControlInUnknownOpcodes),
	RTL8365MB_MAKE_MIB_COUNTER(12, 2, etherStatsFragments),
	RTL8365MB_MAKE_MIB_COUNTER(14, 2, etherStatsJabbers),
	RTL8365MB_MAKE_MIB_COUNTER(16, 2, ifInUcastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(18, 2, etherStatsDropEvents),
	RTL8365MB_MAKE_MIB_COUNTER(20, 2, ifInMulticastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(22, 2, ifInBroadcastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(24, 2, inMldChecksumError),
	RTL8365MB_MAKE_MIB_COUNTER(26, 2, inIgmpChecksumError),
	RTL8365MB_MAKE_MIB_COUNTER(28, 2, inMldSpecificQuery),
	RTL8365MB_MAKE_MIB_COUNTER(30, 2, inMldGeneralQuery),
	RTL8365MB_MAKE_MIB_COUNTER(32, 2, inIgmpSpecificQuery),
	RTL8365MB_MAKE_MIB_COUNTER(34, 2, inIgmpGeneralQuery),
	RTL8365MB_MAKE_MIB_COUNTER(36, 2, inMldLeaves),
	RTL8365MB_MAKE_MIB_COUNTER(38, 2, inIgmpLeaves),
	RTL8365MB_MAKE_MIB_COUNTER(40, 4, etherStatsOctets),
	RTL8365MB_MAKE_MIB_COUNTER(44, 2, etherStatsUnderSizePkts),
	RTL8365MB_MAKE_MIB_COUNTER(46, 2, etherOversizeStats),
	RTL8365MB_MAKE_MIB_COUNTER(48, 2, etherStatsPkts64Octets),
	RTL8365MB_MAKE_MIB_COUNTER(50, 2, etherStatsPkts65to127Octets),
	RTL8365MB_MAKE_MIB_COUNTER(52, 2, etherStatsPkts128to255Octets),
	RTL8365MB_MAKE_MIB_COUNTER(54, 2, etherStatsPkts256to511Octets),
	RTL8365MB_MAKE_MIB_COUNTER(56, 2, etherStatsPkts512to1023Octets),
	RTL8365MB_MAKE_MIB_COUNTER(58, 2, etherStatsPkts1024to1518Octets),
	RTL8365MB_MAKE_MIB_COUNTER(60, 4, ifOutOctets),
	RTL8365MB_MAKE_MIB_COUNTER(64, 2, dot3StatsSingleCollisionFrames),
	RTL8365MB_MAKE_MIB_COUNTER(66, 2, dot3StatsMultipleCollisionFrames),
	RTL8365MB_MAKE_MIB_COUNTER(68, 2, dot3StatsDeferredTransmissions),
	RTL8365MB_MAKE_MIB_COUNTER(70, 2, dot3StatsLateCollisions),
	RTL8365MB_MAKE_MIB_COUNTER(72, 2, etherStatsCollisions),
	RTL8365MB_MAKE_MIB_COUNTER(74, 2, dot3StatsExcessiveCollisions),
	RTL8365MB_MAKE_MIB_COUNTER(76, 2, dot3OutPauseFrames),
	RTL8365MB_MAKE_MIB_COUNTER(78, 2, ifOutDiscards),
	RTL8365MB_MAKE_MIB_COUNTER(80, 2, dot1dTpPortInDiscards),
	RTL8365MB_MAKE_MIB_COUNTER(82, 2, ifOutUcastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(84, 2, ifOutMulticastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(86, 2, ifOutBroadcastPkts),
	RTL8365MB_MAKE_MIB_COUNTER(88, 2, outOampduPkts),
	RTL8365MB_MAKE_MIB_COUNTER(90, 2, inOampduPkts),
	RTL8365MB_MAKE_MIB_COUNTER(92, 4, inIgmpJoinsSuccess),
	RTL8365MB_MAKE_MIB_COUNTER(96, 2, inIgmpJoinsFail),
	RTL8365MB_MAKE_MIB_COUNTER(98, 2, inMldJoinsSuccess),
	RTL8365MB_MAKE_MIB_COUNTER(100, 2, inMldJoinsFail),
	RTL8365MB_MAKE_MIB_COUNTER(102, 2, inReportSuppressionDrop),
	RTL8365MB_MAKE_MIB_COUNTER(104, 2, inLeaveSuppressionDrop),
	RTL8365MB_MAKE_MIB_COUNTER(106, 2, outIgmpReports),
	RTL8365MB_MAKE_MIB_COUNTER(108, 2, outIgmpLeaves),
	RTL8365MB_MAKE_MIB_COUNTER(110, 2, outIgmpGeneralQuery),
	RTL8365MB_MAKE_MIB_COUNTER(112, 2, outIgmpSpecificQuery),
	RTL8365MB_MAKE_MIB_COUNTER(114, 2, outMldReports),
	RTL8365MB_MAKE_MIB_COUNTER(116, 2, outMldLeaves),
	RTL8365MB_MAKE_MIB_COUNTER(118, 2, outMldGeneralQuery),
	RTL8365MB_MAKE_MIB_COUNTER(120, 2, outMldSpecificQuery),
	RTL8365MB_MAKE_MIB_COUNTER(122, 2, inKnownMulticastPkts),
};

static_assert(ARRAY_SIZE(rtl8365mb_mib_counters) == RTL8365MB_MIB_END);

struct rtl8365mb_jam_tbl_entry {
	u16 reg;
	u16 val;
};

/* Lifted from the vendor driver sources */
static const struct rtl8365mb_jam_tbl_entry rtl8365mb_init_jam_8365mb_vc[] = {
	{ 0x13EB, 0x15BB }, { 0x1303, 0x06D6 }, { 0x1304, 0x0700 },
	{ 0x13E2, 0x003F }, { 0x13F9, 0x0090 }, { 0x121E, 0x03CA },
	{ 0x1233, 0x0352 }, { 0x1237, 0x00A0 }, { 0x123A, 0x0030 },
	{ 0x1239, 0x0084 }, { 0x0301, 0x1000 }, { 0x1349, 0x001F },
	{ 0x18E0, 0x4004 }, { 0x122B, 0x241C }, { 0x1305, 0xC000 },
	{ 0x13F0, 0x0000 },
};

static const struct rtl8365mb_jam_tbl_entry rtl8365mb_init_jam_common[] = {
	{ 0x1200, 0x7FCB }, { 0x0884, 0x0003 }, { 0x06EB, 0x0001 },
	{ 0x03Fa, 0x0007 }, { 0x08C8, 0x00C0 }, { 0x0A30, 0x020E },
	{ 0x0800, 0x0000 }, { 0x0802, 0x0000 }, { 0x09DA, 0x0013 },
	{ 0x1D32, 0x0002 },
};

enum rtl8365mb_phy_interface_mode {
	RTL8365MB_PHY_INTERFACE_MODE_INVAL = 0,
	RTL8365MB_PHY_INTERFACE_MODE_INTERNAL = BIT(0),
	RTL8365MB_PHY_INTERFACE_MODE_MII = BIT(1),
	RTL8365MB_PHY_INTERFACE_MODE_TMII = BIT(2),
	RTL8365MB_PHY_INTERFACE_MODE_RMII = BIT(3),
	RTL8365MB_PHY_INTERFACE_MODE_RGMII = BIT(4),
	RTL8365MB_PHY_INTERFACE_MODE_SGMII = BIT(5),
	RTL8365MB_PHY_INTERFACE_MODE_HSGMII = BIT(6),
};

/**
 * struct rtl8365mb_extint - external interface info
 * @port: the port with an external interface
 * @id: the external interface ID, which is either 0, 1, or 2
 * @supported_interfaces: a bitmask of supported PHY interface modes
 *
 * Represents a mapping: port -> { id, supported_interfaces }. To be embedded
 * in &struct rtl8365mb_chip_info for every port with an external interface.
 */
struct rtl8365mb_extint {
	int port;
	int id;
	unsigned int supported_interfaces;
};

/**
 * struct rtl8365mb_chip_info - static chip-specific info
 * @name: human-readable chip name
 * @chip_id: chip identifier
 * @chip_ver: chip silicon revision
 * @chip_ver_mask: optional mask to match a chip revision family
 * @chip_ver_any: accept every revision for chip IDs whose SDK uses one common DAL
 * @num_ports: optional number of ports for this chip
 * @rtl8367d: this chip uses RTL8367D-specific EXT/MAC force registers
 * @extints: available external interfaces
 * @jam_table: chip-specific initialization jam table
 * @jam_size: size of the chip's jam table
 *
 * These data are specific to a given chip in the family of switches supported
 * by this driver. When adding support for another chip in the family, a new
 * chip info should be added to the rtl8365mb_chip_infos array.
 */
struct rtl8365mb_chip_info {
	const char *name;
	u32 chip_id;
	u32 chip_ver;
	u32 chip_ver_mask;
	bool chip_ver_any;
	u8 num_ports;
	bool rtl8367d;
	const struct rtl8365mb_extint extints[RTL8365MB_MAX_NUM_EXTINTS];
	const struct rtl8365mb_jam_tbl_entry *jam_table;
	size_t jam_size;
};

/* Chip info for each supported switch in the family */
#define PHY_INTF(_mode) (RTL8365MB_PHY_INTERFACE_MODE_ ## _mode)
static const struct rtl8365mb_chip_info rtl8365mb_chip_infos[] = {
	{
		.name = "RTL8365MB-VC",
		.chip_id = 0x6367,
		.chip_ver = 0x0040,
		.extints = {
			{ 6, 1, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	{
		.name = "RTL8367S",
		.chip_id = 0x6367,
		.chip_ver = 0x00A0,
		.extints = {
			{ 6, 1, PHY_INTF(SGMII) | PHY_INTF(HSGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	{
		.name = "RTL8367RB-VB",
		.chip_id = 0x6367,
		.chip_ver = 0x0020,
		.extints = {
			{ 6, 1, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	/* The v1.3.9/v1.4 SDK auto-probe routes IDs 0x0276, 0x0597 and
	 * 0x6367 through the rtl8367c common DAL.  Keep the known 0x6367
	 * revisions above so their narrower interface capabilities win, then
	 * provide fallbacks for older RTL8367R/RB/SB and RB-VB steppings.
	 */
	{
		.name = "RTL8367R/RB legacy (0x0276)",
		.chip_id = 0x0276,
		.chip_ver_any = true,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) |
				PHY_INTF(SGMII) | PHY_INTF(HSGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	{
		.name = "RTL8367R/RB legacy (0x0597)",
		.chip_id = 0x0597,
		.chip_ver_any = true,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) |
				PHY_INTF(SGMII) | PHY_INTF(HSGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	{
		.name = "RTL8367C/R/RB/SB family",
		.chip_id = 0x6367,
		.chip_ver_any = true,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) |
				PHY_INTF(SGMII) | PHY_INTF(HSGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		.jam_table = rtl8365mb_init_jam_8365mb_vc,
		.jam_size = ARRAY_SIZE(rtl8365mb_init_jam_8365mb_vc),
	},
	{
		.name = "RTL8367D / RTL8367RB-VC",
		.chip_id = 0x6642,
		.chip_ver = 0x0030,
		.chip_ver_mask = 0xfff0, /* accept minor 0x003x steppings */
		.num_ports = 8,
		.rtl8367d = true,
		.extints = {
			{ 7, 1, PHY_INTF(RGMII) },
		},
	},
	/* rtl83xx switch API v1.3.9 probes 0x0801/0x6511 as
	 * RTL8363SC-VB when revision bits 7:4 are 0x8, otherwise RTL8364B.
	 * Both packages expose the bonded copper PHYs at physical ports 1 and
	 * 3 and the first CPU extension interface at physical port 6.
	 */
	{
		.name = "RTL8363SC-VB / RTL8363NB class (0x0801)",
		.chip_id = 0x0801,
		.chip_ver = 0x0080,
		.chip_ver_mask = 0x00f0,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(RGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		/* No exact RTL8363NB cold-start table exists in the collected SDKs.
		 * Applying the unrelated RTL8365MB-VC table can program invalid
		 * analog/PHY values, so v42 deliberately uses only the recovered
		 * 8363/8364 sparse sequence and MW5 OEM post-init below.
		 */
		.jam_table = NULL,
		.jam_size = 0,
	},
	{
		.name = "RTL8364B / RTL8363NB class (0x0801)",
		.chip_id = 0x0801,
		.chip_ver_any = true,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(RGMII) },
			{ 7, 2, PHY_INTF(MII) | PHY_INTF(TMII) |
				PHY_INTF(RMII) | PHY_INTF(RGMII) },
		},
		/* No exact RTL8363NB cold-start table exists in the collected SDKs.
		 * Applying the unrelated RTL8365MB-VC table can program invalid
		 * analog/PHY values, so v42 deliberately uses only the recovered
		 * 8363/8364 sparse sequence and MW5 OEM post-init below.
		 */
		.jam_table = NULL,
		.jam_size = 0,
	},
	{
		.name = "RTL8363SC-VB / RTL8363NB class (0x6511)",
		.chip_id = 0x6511,
		.chip_ver = 0x0080,
		.chip_ver_mask = 0x00f0,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(RGMII) },
			{ 7, 2, PHY_INTF(RGMII) },
		},
		/* No exact RTL8363NB cold-start table exists in the collected SDKs.
		 * Applying the unrelated RTL8365MB-VC table can program invalid
		 * analog/PHY values, so v42 deliberately uses only the recovered
		 * 8363/8364 sparse sequence and MW5 OEM post-init below.
		 */
		.jam_table = NULL,
		.jam_size = 0,
	},
	{
		.name = "RTL8364B / RTL8363NB class (0x6511)",
		.chip_id = 0x6511,
		.chip_ver_any = true,
		.num_ports = 8,
		.extints = {
			{ 6, 1, PHY_INTF(RGMII) },
			{ 7, 2, PHY_INTF(RGMII) },
		},
		/* No exact RTL8363NB cold-start table exists in the collected SDKs.
		 * Applying the unrelated RTL8365MB-VC table can program invalid
		 * analog/PHY values, so v42 deliberately uses only the recovered
		 * 8363/8364 sparse sequence and MW5 OEM post-init below.
		 */
		.jam_table = NULL,
		.jam_size = 0,
	},
};

enum rtl8365mb_stp_state {
	RTL8365MB_STP_STATE_DISABLED = 0,
	RTL8365MB_STP_STATE_BLOCKING = 1,
	RTL8365MB_STP_STATE_LEARNING = 2,
	RTL8365MB_STP_STATE_FORWARDING = 3,
};

enum rtl8365mb_cpu_insert {
	RTL8365MB_CPU_INSERT_TO_ALL = 0,
	RTL8365MB_CPU_INSERT_TO_TRAPPING = 1,
	RTL8365MB_CPU_INSERT_TO_NONE = 2,
};

enum rtl8365mb_cpu_position {
	RTL8365MB_CPU_POS_AFTER_SA = 0,
	RTL8365MB_CPU_POS_BEFORE_CRC = 1,
};

enum rtl8365mb_cpu_format {
	RTL8365MB_CPU_FORMAT_8BYTES = 0,
	RTL8365MB_CPU_FORMAT_4BYTES = 1,
};

enum rtl8365mb_cpu_rxlen {
	RTL8365MB_CPU_RXLEN_72BYTES = 0,
	RTL8365MB_CPU_RXLEN_64BYTES = 1,
};

/**
 * struct rtl8365mb_cpu - CPU port configuration
 * @enable: enable/disable hardware insertion of CPU tag in switch->CPU frames
 * @mask: port mask of ports that parse should parse CPU tags
 * @trap_port: forward trapped frames to this port
 * @insert: CPU tag insertion mode in switch->CPU frames
 * @position: position of CPU tag in frame
 * @rx_length: minimum CPU RX length
 * @format: CPU tag format
 *
 * Represents the CPU tagging and CPU port configuration of the switch. These
 * settings are configurable at runtime.
 */
struct rtl8365mb_cpu {
	bool enable;
	u32 mask;
	u32 trap_port;
	enum rtl8365mb_cpu_insert insert;
	enum rtl8365mb_cpu_position position;
	enum rtl8365mb_cpu_rxlen rx_length;
	enum rtl8365mb_cpu_format format;
};

/**
 * struct rtl8365mb_port - private per-port data
 * @priv: pointer to parent realtek_priv data
 * @index: DSA port index, same as dsa_port::index
 * @stats: link statistics populated by rtl8365mb_stats_poll, ready for atomic
 *         access via rtl8365mb_get_stats64
 * @stats_lock: protect the stats structure during read/update
 * @mib_work: delayed work for polling MIB counters
 */
struct rtl8365mb_port {
	struct realtek_priv *priv;
	unsigned int index;
	struct rtnl_link_stats64 stats;
	spinlock_t stats_lock;
	struct delayed_work mib_work;
};

/**
 * struct rtl8365mb - driver private data
 * @priv: pointer to parent realtek_priv data
 * @irq: registered IRQ or zero
 * @chip_info: chip-specific info about the attached switch
 * @cpu: CPU tagging and CPU port configuration for this chip
 * @mib_lock: prevent concurrent reads of MIB counters
 * @ports: per-port data
 *
 * Private data for this driver.
 */
struct rtl8365mb {
	struct realtek_priv *priv;
	int irq;
	const struct rtl8365mb_chip_info *chip_info;
	u32 detected_chip_id;
	u32 detected_chip_ver;
	struct rtl8365mb_cpu cpu;
	struct mutex mib_lock;
	struct rtl8365mb_port ports[RTL8365MB_MAX_NUM_PORTS];
};

static int rtl8365mb_phy_poll_busy(struct realtek_priv *priv)
{
	u32 val;

	return regmap_read_poll_timeout(priv->map_nolock,
					RTL8365MB_INDIRECT_ACCESS_STATUS_REG,
					val, !val, 10, 100);
}

static int rtl8365mb_phy_ocp_prepare(struct realtek_priv *priv, int phy,
				     u32 ocp_addr)
{
	u32 val;
	int ret;

	/* Set OCP prefix */
	val = FIELD_GET(RTL8365MB_PHY_OCP_ADDR_PREFIX_MASK, ocp_addr);
	ret = regmap_update_bits(
		priv->map_nolock, RTL8365MB_GPHY_OCP_MSB_0_REG,
		RTL8365MB_GPHY_OCP_MSB_0_CFG_CPU_OCPADR_MASK,
		FIELD_PREP(RTL8365MB_GPHY_OCP_MSB_0_CFG_CPU_OCPADR_MASK, val));
	if (ret)
		return ret;

	/* Set PHY register address */
	val = RTL8365MB_PHY_BASE;
	val |= FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_ADDRESS_PHYNUM_MASK, phy);
	val |= FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_ADDRESS_OCPADR_5_1_MASK,
			  ocp_addr >> 1);
	val |= FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_ADDRESS_OCPADR_9_6_MASK,
			  ocp_addr >> 6);
	ret = regmap_write(priv->map_nolock,
			   RTL8365MB_INDIRECT_ACCESS_ADDRESS_REG, val);
	if (ret)
		return ret;

	return 0;
}

static int rtl8365mb_phy_ocp_read(struct realtek_priv *priv, int phy,
				  u32 ocp_addr, u16 *data)
{
	u32 val;
	int ret;

	mutex_lock(&priv->map_lock);

	ret = rtl8365mb_phy_poll_busy(priv);
	if (ret)
		goto out;

	ret = rtl8365mb_phy_ocp_prepare(priv, phy, ocp_addr);
	if (ret)
		goto out;

	/* Execute read operation */
	val = FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_MASK,
			 RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_VALUE) |
	      FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_CTRL_RW_MASK,
			 RTL8365MB_INDIRECT_ACCESS_CTRL_RW_READ);
	ret = regmap_write(priv->map_nolock, RTL8365MB_INDIRECT_ACCESS_CTRL_REG,
			   val);
	if (ret)
		goto out;

	ret = rtl8365mb_phy_poll_busy(priv);
	if (ret)
		goto out;

	/* Get PHY register data */
	ret = regmap_read(priv->map_nolock,
			  RTL8365MB_INDIRECT_ACCESS_READ_DATA_REG, &val);
	if (ret)
		goto out;

	*data = val & 0xFFFF;

out:
	mutex_unlock(&priv->map_lock);

	return ret;
}

static int rtl8365mb_phy_ocp_write(struct realtek_priv *priv, int phy,
				   u32 ocp_addr, u16 data)
{
	u32 val;
	int ret;

	mutex_lock(&priv->map_lock);

	ret = rtl8365mb_phy_poll_busy(priv);
	if (ret)
		goto out;

	ret = rtl8365mb_phy_ocp_prepare(priv, phy, ocp_addr);
	if (ret)
		goto out;

	/* Set PHY register data */
	ret = regmap_write(priv->map_nolock,
			   RTL8365MB_INDIRECT_ACCESS_WRITE_DATA_REG, data);
	if (ret)
		goto out;

	/* Execute write operation */
	val = FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_MASK,
			 RTL8365MB_INDIRECT_ACCESS_CTRL_CMD_VALUE) |
	      FIELD_PREP(RTL8365MB_INDIRECT_ACCESS_CTRL_RW_MASK,
			 RTL8365MB_INDIRECT_ACCESS_CTRL_RW_WRITE);
	ret = regmap_write(priv->map_nolock, RTL8365MB_INDIRECT_ACCESS_CTRL_REG,
			   val);
	if (ret)
		goto out;

	ret = rtl8365mb_phy_poll_busy(priv);
	if (ret)
		goto out;

out:
	mutex_unlock(&priv->map_lock);

	return 0;
}

#define RTL8367D_PORT_STATUS_REG(_port)		(0x12d0 + (_port))

static int rtl8365mb_phy_read(struct realtek_priv *priv, int phy, int regnum)
{
	struct rtl8365mb *mb = priv->chip_data;
	u32 ocp_addr;
	u16 val;
	int ret;

	if (phy > RTL8365MB_PHYADDRMAX)
		return -EINVAL;

	if (regnum > RTL8365MB_PHYREGMAX)
		return -EINVAL;

	if (mb->chip_info && mb->chip_info->rtl8367d) {
		u32 status = 0;
		bool link;
		u32 speed;
		bool duplex;

		ret = regmap_read(priv->map, RTL8367D_PORT_STATUS_REG(phy), &status);
		if (ret)
			return ret;

		link = !!(status & BIT(4));
		speed = status & 0x3;
		duplex = !!(status & BIT(2));

		switch (regnum) {
		case MII_BMCR:
			val = BMCR_ANENABLE;
			if (speed == 2)
				val |= BMCR_SPEED1000;
			else if (speed == 1)
				val |= BMCR_SPEED100;
			if (duplex)
				val |= BMCR_FULLDPLX;
			return val;

		case MII_BMSR:
			val = BMSR_100FULL | BMSR_100HALF | BMSR_10FULL |
			      BMSR_10HALF | BMSR_ESTATEN | BMSR_ANEGCAPABLE;
			if (link)
				val |= BMSR_LSTATUS | BMSR_ANEGCOMPLETE;
			return val;

		case MII_PHYSID1:
			return 0x001c;

		case MII_PHYSID2:
			return 0xc940;

		case MII_ADVERTISE:
			return ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM |
			       ADVERTISE_ALL | ADVERTISE_CSMA;

		case MII_LPA:
			if (!link)
				return 0;
			val = LPA_PAUSE_CAP | LPA_PAUSE_ASYM | 0x0001;
			if (speed == 1)
				val |= duplex ? LPA_100FULL : LPA_100HALF;
			else if (speed == 0)
				val |= duplex ? LPA_10FULL : LPA_10HALF;
			return val;

		case MII_CTRL1000:
			return ADVERTISE_1000FULL | ADVERTISE_1000HALF;

		case MII_STAT1000:
			if (link && speed == 2)
				return duplex ? LPA_1000FULL : LPA_100HALF;
			return 0;

		case MII_ESTATUS:
			return ESTATUS_1000_TFULL | ESTATUS_1000_THALF;

		default:
			return 0;
		}
	}

	ocp_addr = RTL8365MB_PHY_OCP_ADDR_PHYREG_BASE + regnum * 2;

	ret = rtl8365mb_phy_ocp_read(priv, phy, ocp_addr, &val);
	if (ret) {
		dev_err(priv->dev,
			"failed to read PHY%d reg %02x @ %04x, ret %d\n", phy,
			regnum, ocp_addr, ret);
		return ret;
	}

	dev_dbg(priv->dev, "read PHY%d register 0x%02x @ %04x, val <- %04x\n",
		phy, regnum, ocp_addr, val);

	return val;
}

static int rtl8365mb_phy_write(struct realtek_priv *priv, int phy, int regnum,
			       u16 val)
{
	struct rtl8365mb *mb = priv->chip_data;
	u32 ocp_addr;
	int ret;

	if (phy > RTL8365MB_PHYADDRMAX)
		return -EINVAL;

	if (regnum > RTL8365MB_PHYREGMAX)
		return -EINVAL;

	if (mb->chip_info && mb->chip_info->rtl8367d)
		return 0;

	ocp_addr = RTL8365MB_PHY_OCP_ADDR_PHYREG_BASE + regnum * 2;

	ret = rtl8365mb_phy_ocp_write(priv, phy, ocp_addr, val);
	if (ret) {
		dev_err(priv->dev,
			"failed to write PHY%d reg %02x @ %04x, ret %d\n", phy,
			regnum, ocp_addr, ret);
		return ret;
	}

	dev_dbg(priv->dev, "write PHY%d register 0x%02x @ %04x, val -> %04x\n",
		phy, regnum, ocp_addr, val);

	return 0;
}

static int rtl8365mb_dsa_phy_read(struct dsa_switch *ds, int phy, int regnum)
{
	return rtl8365mb_phy_read(ds->priv, phy, regnum);
}

static int rtl8365mb_dsa_phy_write(struct dsa_switch *ds, int phy, int regnum,
				   u16 val)
{
	return rtl8365mb_phy_write(ds->priv, phy, regnum, val);
}

static const struct rtl8365mb_extint *
rtl8365mb_get_port_extint(struct realtek_priv *priv, int port)
{
	struct rtl8365mb *mb = priv->chip_data;
	int i;

	for (i = 0; i < RTL8365MB_MAX_NUM_EXTINTS; i++) {
		const struct rtl8365mb_extint *extint =
			&mb->chip_info->extints[i];

		if (!extint->supported_interfaces)
			continue;

		if (extint->port == port)
			return extint;
	}

	return NULL;
}

static enum dsa_tag_protocol
rtl8365mb_get_tag_protocol(struct dsa_switch *ds, int port,
			   enum dsa_tag_protocol mp)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_cpu *cpu;
	struct rtl8365mb *mb;

	mb = priv->chip_data;
	cpu = &mb->cpu;

	if (of_property_read_bool(priv->dev->of_node,
				  "realtek,cpu-tag-4bytes-proto9"))
		return DSA_TAG_PROTO_RTL4_9;

	/* RD05: the extcpu mode is applied in ->setup(), which may run before
	 * the position is visible here; honor the DT request directly so the
	 * Linux tagger always matches the switch hardware. */
	if (mb->chip_info && mb->chip_info->rtl8367d) {
		u32 dt_mode;

		if (!of_property_read_u32(priv->dev->of_node,
					  "realtek,rd05-extcpu-mode", &dt_mode) &&
		    dt_mode == 3)
			return DSA_TAG_PROTO_RTL8_4T;
	}

	if (cpu->position == RTL8365MB_CPU_POS_BEFORE_CRC)
		return DSA_TAG_PROTO_RTL8_4T;

	return DSA_TAG_PROTO_RTL8_4;
}

/* The SDK exposes two independent switch-side TX controls on RTL8367D:
 * coarse delay in EXT1_RGMXF (0x1307) and a three-bit TX-clock tap in
 * EXT_TXC_DLY (0x13f9).  v36 swept only the coarse field, while the hardware
 * log kept the RTL8197F RX descriptor at OWN.  v38 retains both bounded
 * controls for diagnostics, but boots with the exact D-SDK production
 * baseline: coarse TX0, fine tap0, RX5 and SSC enabled.
 */
static unsigned int rtl8367d_rd05_ext1_tx_delay;
static unsigned int rtl8367d_rd05_ext1_txc_tap;
/* OEM final EXT1 RGMII RX delay: TX0/RX2 staging, SSC on, then TX0/RX5. */
static unsigned int rtl8367d_rd05_ext1_rx_delay = 5;

/* OEM stock parity: RTL83XX_cpu_tag() calls cpu_tagLength_set(1) and
 * cpu_acceptLength_set(1) => 0x121A bit9 = 1, bit7 = 1.
 */
static bool rtl8367d_rd05_cputag_stock_len;

/* DSA mode: acceptLength/RXBYTECOUNT bit7.  A/B-able at overlay replay. */
static bool rtl8367d_rd05_cputag_bit7 = true;
module_param(rtl8367d_rd05_cputag_bit7, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_cputag_bit7,
		 "RD05: DSA mode 0x121A bit7 (acceptLength) value (default 1)");

/* A/B: skip the EXT1 force-link step at overlay time (latch-moment test). */
/* A/B the latch MOMENT: 1 = rtknet delayed-linkup hook (default),
 * 0 = latch at the first user-port (lan1) link-up instead (one-shot, no bounce).
 */
static bool rtl8367d_rd05_ext1_latch_at_link = false;
module_param(rtl8367d_rd05_ext1_latch_at_link, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_latch_at_link,
		 "RD05: 1=latch in rtknet delayed-linkup (default), 0=latch at first user-port link-up");

static bool rtl8367d_rd05_ext1_force_link = true;
module_param(rtl8367d_rd05_ext1_force_link, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_force_link,
		 "RD05: apply EXT1 force-link 1000/full/UP in the OEM overlay (default 1)");
module_param(rtl8367d_rd05_cputag_stock_len, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_cputag_stock_len,
		 "RD05: mirror OEM cpu_tagLength(1)/acceptLength(1) on 0x121A (default 1)");

/* OEM RTL83XX_init() FC thresholds for the 8367D (0x121F..0x1226). */
static const struct rtl8365mb_jam_tbl_entry rtl8367d_rd05_fc_thresholds[] = {
	{ 0x121f, 0x01d6 }, { 0x1220, 0x01b8 }, { 0x1221, 0x01cc },
	{ 0x1222, 0x01ae }, { 0x1223, 0x0302 }, { 0x1224, 0x02e4 },
	{ 0x1225, 0x02d0 }, { 0x1226, 0x02a8 },
};

static atomic_t rtl8367d_rd05_overlay_seq = ATOMIC_INIT(0);
static atomic_t rtl8367d_rd05_overlay_once = ATOMIC_INIT(0);
static bool rtl8367d_rd05_overlay_alive;
/* Disable EXT1 Spread Spectrum Clocking by default on RD05: SSC continuously
 * modulates the 125 MHz RGMII clock by ~0.5% for EMI compliance and caused
 * thermal phase slips after ~1.5 hours of continuous operation.
 */
static bool rtl8367d_rd05_ext1_ssc = false;

static int rtl8367d_ext1_set_ssc(struct realtek_priv *priv, bool enable)
{
	int ret;

	ret = regmap_write(priv->map, RTL8367D_EXT1_SSC_SEED_REG,
			   enable ? RTL8367D_EXT1_SSC_SEED_ENABLE :
				    RTL8367D_EXT1_SSC_SEED_DISABLE);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_EXT1_SSC_DIV_REG,
			   enable ? RTL8367D_EXT1_SSC_DIV_ENABLE :
				    RTL8367D_EXT1_SSC_DIV_DISABLE);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_EXT1_SSC_POLY_REG,
			   enable ? RTL8367D_EXT1_SSC_POLY_ENABLE :
				    RTL8367D_EXT1_SSC_POLY_DISABLE);
	if (ret)
		return ret;
	return regmap_write(priv->map, RTL8367D_EXT1_SSC_CTRL_REG,
			    enable ? RTL8367D_EXT1_SSC_CTRL_ENABLE :
				     RTL8367D_EXT1_SSC_CTRL_DISABLE);
}

static int rtl8367d_ext_config_forcemode(struct realtek_priv *priv, int port,
					 bool link, int speed, int duplex,
					 bool tx_pause, bool rx_pause);

static int rtl8367d_ext1_config_rgmii(struct realtek_priv *priv)
{
	int ret;

	/* Equivalent of _dal_rtl8367d_setAsicPortExtMode(ext_id=2, RGMII).
	 * The missing BYPASS_LINE_RATE bit clear is significant: v35 inherited
	 * bootloader state because the RTL8367D software reset is intentionally
	 * skipped, and every SoC-origin frame was counted as a CPU7 FCS error.
	 */
	ret = regmap_update_bits(priv->map, RTL8367D_BYPASS_LINE_RATE_REG,
				 RTL8367D_BYPASS_EXT1_BIT, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8367D_CHIP_DEBUG0_REG,
				 RTL8367D_CHIP_DEBUG0_EXT1_MASK,
				 RTL8367D_CHIP_DEBUG0_EXT1_MASK);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8367D_CHIP_DEBUG1_REG,
				 RTL8367D_CHIP_DEBUG1_EXT1_MASK,
				 RTL8367D_CHIP_DEBUG1_EXT1_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8367D_TOP_CON0_REG,
				 RTL8367D_TOP_CON0_MAC7_EXT1 |
					 RTL8367D_TOP_CON0_MAC4_EXT1,
				 RTL8367D_TOP_CON0_MAC7_EXT1);
	if (ret)
		return ret;

	/* RTL8367D_REG_EXT_TXC_DLY is present in the exact family-D register
	 * map.  Its EXT1 field is a fine TX-clock tap in addition to the public
	 * API's coarse 0x1307 TX delay bit.  Preserve EXT0/EXT2 fields.
	 */
	ret = regmap_update_bits(priv->map, RTL8367D_EXT_TXC_DLY_REG,
				 RTL8367D_EXT1_RGMII_TX_DLY_MASK,
				 FIELD_PREP(RTL8367D_EXT1_RGMII_TX_DLY_MASK,
					    min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_txc_tap), 7)));
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map,
				 RTL8365MB_DIGITAL_INTERFACE_SELECT_REG0,
				 GENMASK(7, 4),
				 RTL8365MB_EXT_PORT_MODE_RGMII << 4);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8367D_SDS1_MISC0_REG,
				 RTL8367D_SDS1_MODE_MASK,
				 RTL8367D_SDS1_MODE_DISABLE);
	if (ret)
		return ret;

	/* Match the SDK ordering: force EXT1 link down before changing timing,
	 * pre-program TX0/RX2 before enabling SSC, wait for the SSC PLL to
	 * settle, then apply final TX0/RX5 timing before phylink forces link up.
	 */
	rtl8367d_ext_config_forcemode(priv, 7, false, 0, 0, false, false);
	usleep_range(2000, 3000);

	ret = regmap_update_bits(priv->map, RTL8365MB_EXT_RGMXF_REG(1),
				 RTL8365MB_EXT_RGMXF_TXDELAY_MASK |
				 RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_TXDELAY_MASK, 0) |
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_RXDELAY_MASK, 2));
	if (ret)
		return ret;
	ret = rtl8367d_ext1_set_ssc(priv, READ_ONCE(rtl8367d_rd05_ext1_ssc));
	if (ret)
		return ret;
	msleep(15);

	ret = regmap_update_bits(priv->map, RTL8365MB_EXT_RGMXF_REG(1),
				 RTL8365MB_EXT_RGMXF_TXDELAY_MASK |
				 RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_TXDELAY_MASK,
					    min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_tx_delay), 1)) |
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
					    min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_rx_delay), 7)));
	if (ret)
		return ret;
	msleep(5);
	return 0;
}

static int rtl8365mb_ext_config_rgmii(struct realtek_priv *priv, int port,
				      phy_interface_t interface)
{
	const struct rtl8365mb_extint *extint =
		rtl8365mb_get_port_extint(priv, port);
	struct device_node *dn;
	struct dsa_port *dp;
	int tx_delay = 0;
	int rx_delay = 0;
	u32 val;
	int ret;

	if (!extint)
		return -ENODEV;

	dp = dsa_to_port(priv->ds, port);
	dn = dp->dn;

	/* Set the RGMII TX/RX delay
	 *
	 * The Realtek vendor driver indicates the following possible
	 * configuration settings:
	 *
	 *   TX delay:
	 *     0 = no delay, 1 = 2 ns delay
	 *   RX delay:
	 *     0 = no delay, 7 = maximum delay
	 *     Each step is approximately 0.3 ns, so the maximum delay is about
	 *     2.1 ns.
	 *
	 * The vendor driver also states that this must be configured *before*
	 * forcing the external interface into a particular mode, which is done
	 * in the rtl8365mb_phylink_mac_link_{up,down} functions.
	 *
	 * Only configure an RGMII TX (resp. RX) delay if the
	 * tx-internal-delay-ps (resp. rx-internal-delay-ps) OF property is
	 * specified. We ignore the detail of the RGMII interface mode
	 * (RGMII_{RXID, TXID, etc.}), as this is considered to be a PHY-only
	 * property.
	 */
	if (!of_property_read_u32(dn, "tx-internal-delay-ps", &val)) {
		val = val / 1000; /* convert to ns */

		if (val == 0 || val == 2)
			tx_delay = val / 2;
		else
			dev_warn(priv->dev,
				 "RGMII TX delay must be 0 or 2 ns\n");
	}

	if (!of_property_read_u32(dn, "rx-internal-delay-ps", &val)) {
		val = DIV_ROUND_CLOSEST(val, 300); /* convert to 0.3 ns step */

		if (val <= 7)
			rx_delay = val;
		else
			dev_warn(priv->dev,
				 "RGMII RX delay must be 0 to 2.1 ns\n");
	}

	ret = regmap_update_bits(
		priv->map, RTL8365MB_EXT_RGMXF_REG(extint->id),
		RTL8365MB_EXT_RGMXF_TXDELAY_MASK |
			RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
		FIELD_PREP(RTL8365MB_EXT_RGMXF_TXDELAY_MASK, tx_delay) |
			FIELD_PREP(RTL8365MB_EXT_RGMXF_RXDELAY_MASK, rx_delay));
	if (ret)
		return ret;

	if (((struct rtl8365mb *)priv->chip_data)->chip_info->rtl8367d)
		return rtl8367d_ext1_config_rgmii(priv);

	ret = regmap_update_bits(
		priv->map, RTL8365MB_DIGITAL_INTERFACE_SELECT_REG(extint->id),
		RTL8365MB_DIGITAL_INTERFACE_SELECT_MODE_MASK(extint->id),
		RTL8365MB_EXT_PORT_MODE_RGMII
			<< RTL8365MB_DIGITAL_INTERFACE_SELECT_MODE_OFFSET(
				   extint->id));
	if (ret)
		return ret;

	return 0;
}

static int rtl8367d_ext_config_forcemode(struct realtek_priv *priv, int port,
					 bool link, int speed, int duplex,
					 bool tx_pause, bool rx_pause)
{
	u32 speed_code;
	u32 val = 0;
	int ret;

	if (port < 0 || port > 7)
		return -EINVAL;

	if (link) {
		switch (speed) {
		case SPEED_1000:
			speed_code = RTL8365MB_PORT_SPEED_1000M;
			break;
		case SPEED_100:
			speed_code = RTL8365MB_PORT_SPEED_100M;
			break;
		case SPEED_10:
			speed_code = RTL8365MB_PORT_SPEED_10M;
			break;
		default:
			return -EINVAL;
		}

		if (duplex != DUPLEX_FULL && duplex != DUPLEX_HALF)
			return -EINVAL;

		val |= tx_pause ? BIT(6) : 0;
		val |= rx_pause ? BIT(5) : 0;
		val |= BIT(4);
		val |= duplex == DUPLEX_FULL ? BIT(2) : 0;
		val |= speed_code & GENMASK(1, 0);
		/* Family-D register 0x12c0 mirrors the extended speed status bits
		 * used by RTL8367D_PORT_STATUS_REG.  Keep them coherent with the
		 * low speed field, matching OpenWrt's rtl8367d swconfig family patch.
		 */
		val |= (speed_code << RTL8367D_PORT_STATUS_SPEED1_SHIFT) &
		       RTL8367D_PORT_STATUS_SPEED1_MASK;
	}

	ret = regmap_write(priv->map, RTL8367D_MAC_FORCE_REG(port), val);
	if (ret)
		return ret;

	return regmap_write(priv->map, RTL8367D_MAC_FORCE_EN_REG(port), 0xffff);
}

static int rtl8365mb_ext_config_forcemode(struct realtek_priv *priv, int port,
					  bool link, int speed, int duplex,
					  bool tx_pause, bool rx_pause)
{
	const struct rtl8365mb_extint *extint =
		rtl8365mb_get_port_extint(priv, port);
	u32 r_tx_pause;
	u32 r_rx_pause;
	u32 r_duplex;
	u32 r_speed;
	u32 r_link;
	int val;
	int ret;

	if (!extint)
		return -ENODEV;

	if (((struct rtl8365mb *)priv->chip_data)->chip_info->rtl8367d)
		return rtl8367d_ext_config_forcemode(priv, port, link, speed,
						     duplex, tx_pause, rx_pause);

	if (link) {
		/* Force the link up with the desired configuration */
		r_link = 1;
		r_rx_pause = rx_pause ? 1 : 0;
		r_tx_pause = tx_pause ? 1 : 0;

		if (speed == SPEED_1000) {
			r_speed = RTL8365MB_PORT_SPEED_1000M;
		} else if (speed == SPEED_100) {
			r_speed = RTL8365MB_PORT_SPEED_100M;
		} else if (speed == SPEED_10) {
			r_speed = RTL8365MB_PORT_SPEED_10M;
		} else {
			dev_err(priv->dev, "unsupported port speed %s\n",
				phy_speed_to_str(speed));
			return -EINVAL;
		}

		if (duplex == DUPLEX_FULL) {
			r_duplex = 1;
		} else if (duplex == DUPLEX_HALF) {
			r_duplex = 0;
		} else {
			dev_err(priv->dev, "unsupported duplex %s\n",
				phy_duplex_to_str(duplex));
			return -EINVAL;
		}
	} else {
		/* Force the link down and reset any programmed configuration */
		r_link = 0;
		r_tx_pause = 0;
		r_rx_pause = 0;
		r_speed = 0;
		r_duplex = 0;
	}

	val = FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_EN_MASK, 1) |
	      FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_TXPAUSE_MASK,
			 r_tx_pause) |
	      FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_RXPAUSE_MASK,
			 r_rx_pause) |
	      FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_LINK_MASK, r_link) |
	      FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_DUPLEX_MASK,
			 r_duplex) |
	      FIELD_PREP(RTL8365MB_DIGITAL_INTERFACE_FORCE_SPEED_MASK, r_speed);
	ret = regmap_write(priv->map,
			   RTL8365MB_DIGITAL_INTERFACE_FORCE_REG(extint->id),
			   val);
	if (ret)
		return ret;

	return 0;
}

static void rtl8365mb_phylink_get_caps(struct dsa_switch *ds, int port,
				       struct phylink_config *config)
{
	const struct rtl8365mb_extint *extint =
		rtl8365mb_get_port_extint(ds->priv, port);

	config->mac_capabilities = MAC_SYM_PAUSE | MAC_ASYM_PAUSE |
				   MAC_10 | MAC_100 | MAC_1000FD;

	if (!extint) {
		__set_bit(PHY_INTERFACE_MODE_INTERNAL,
			  config->supported_interfaces);

		/* GMII is the default interface mode for phylib, so
		 * we have to support it for ports with integrated PHY.
		 */
		__set_bit(PHY_INTERFACE_MODE_GMII,
			  config->supported_interfaces);
		return;
	}

	/* Populate according to the modes supported by _this driver_,
	 * not necessarily the modes supported by the hardware, some of
	 * which remain unimplemented.
	 */

	if (extint->supported_interfaces & RTL8365MB_PHY_INTERFACE_MODE_RGMII)
		phy_interface_set_rgmii(config->supported_interfaces);
}

static void rtl8365mb_phylink_mac_config(struct dsa_switch *ds, int port,
					 unsigned int mode,
					 const struct phylink_link_state *state)
{
	struct realtek_priv *priv = ds->priv;
	int ret;

	if (mode != MLO_AN_PHY && mode != MLO_AN_FIXED) {
		dev_err(priv->dev,
			"port %d supports only conventional PHY or fixed-link\n",
			port);
		return;
	}

	if (phy_interface_mode_is_rgmii(state->interface)) {
		ret = rtl8365mb_ext_config_rgmii(priv, port, state->interface);
		if (ret)
			dev_err(priv->dev,
				"failed to configure RGMII mode on port %d: %d\n",
				port, ret);
		return;
	}

	/* TODO: Implement MII and RMII modes, which the RTL8365MB-VC also
	 * supports
	 */
}

/* RD05: deterministic EXT1 RGMII re-latch after the first user-port link-up.
 * The RTL8367D latches its EXT1 RX sampling delays when the CPU-port force mode
 * is applied.  The probe-time apply happens before lan1/wan link-up and the
 * resulting latch is nondeterministic: most boots end up with a marginal
 * sampling point that corrupts frames >~116 bytes in both directions.  This
 * work drives the EXT1 force mode down, re-applies the delay/SSC registers and
 * forces it up again 200-500 ms after lan1 link-up (SoC P0 already stable).
 */
static bool rtl8367d_rd05_ext1_relatch = false;
module_param(rtl8367d_rd05_ext1_relatch, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_relatch,
		 "RD05: re-latch RTL8367D EXT1 RGMII after the first user-port link-up (default 1)");

static unsigned int rtl8367d_rd05_ext1_relatch_delay_ms = 300;
module_param(rtl8367d_rd05_ext1_relatch_delay_ms, uint, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_relatch_delay_ms,
		 "RD05: delay in ms between first link-up and the EXT1 RGMII re-latch (default 300)");

static unsigned int rtl8367d_rd05_ext1_relatch_period_ms = 0; /* one-shot only */
module_param(rtl8367d_rd05_ext1_relatch_period_ms, uint, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_relatch_period_ms,
		 "RD05: periodic EXT1 RGMII re-latch interval in ms, 0 = one-shot only (default 60000)");

static unsigned int rtl8367d_rd05_ext1_relatch_rounds = 2;
module_param(rtl8367d_rd05_ext1_relatch_rounds, uint, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_relatch_rounds,
		 "RD05: force-mode bounce rounds per re-latch (1..4, default 2)");

static atomic_t rtl8367d_rd05_relatch_seq = ATOMIC_INIT(0);

/* Explicit hang-escalation bounce; default off (the OEM has none). */
static bool rtl8367d_rd05_ext1_relatch_bounce;
module_param(rtl8367d_rd05_ext1_relatch_bounce, bool, 0644);
MODULE_PARM_DESC(rtl8367d_rd05_ext1_relatch_bounce,
		 "RD05: allow the force-mode down/up bounce during re-latch (default 0)");

static struct delayed_work rtl8367d_rd05_relatch_work;
static atomic_t rtl8367d_rd05_relatch_done = ATOMIC_INIT(0);
static bool rtl8367d_rd05_relatch_ready;
int rtl8367d_rd05_ext1_overlay(void);
void rtl8197f_rd05_p0_preinit(void);
static void rtl8367d_rd05_relatch_work_fn(struct work_struct *work);

static void rtl8365mb_phylink_mac_link_down(struct dsa_switch *ds, int port,
					    unsigned int mode,
					    phy_interface_t interface)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_port *p;
	struct rtl8365mb *mb;
	int ret;

	mb = priv->chip_data;
	p = &mb->ports[port];
	cancel_delayed_work_sync(&p->mib_work);

	if (phy_interface_mode_is_rgmii(interface)) {
		ret = rtl8365mb_ext_config_forcemode(priv, port, false, 0, 0,
						     false, false);
		if (ret)
			dev_err(priv->dev,
				"failed to reset forced mode on port %d: %d\n",
				port, ret);

		return;
	}
}

static void rtl8365mb_phylink_mac_link_up(struct dsa_switch *ds, int port,
					  unsigned int mode,
					  phy_interface_t interface,
					  struct phy_device *phydev, int speed,
					  int duplex, bool tx_pause,
					  bool rx_pause)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_port *p;
	struct rtl8365mb *mb;
	int ret;

	mb = priv->chip_data;
	p = &mb->ports[port];
	schedule_delayed_work(&p->mib_work, 0);

	if (phy_interface_mode_is_rgmii(interface)) {
		ret = rtl8365mb_ext_config_forcemode(priv, port, true, speed,
						     duplex, tx_pause,
						     rx_pause);
		if (ret) {
			dev_err(priv->dev,
				"failed to force mode on port %d: %d\n", port,
				ret);
			return;
		}

		/* RD05: verify EXT1 RGMII sync FIFO has zero TX/RX phase errors;
		 * if a marginal clock latch occurred, cleanly re-latch up to 4 times.
		 */
		if (mb->chip_info->rtl8367d && port == 7 &&
		    of_machine_is_compatible("xiaomi,r4-rd05")) {
			u32 sync = 0;
			int retry;

			for (retry = 0; retry < 4; retry++) {
				msleep(20);
				if (regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &sync))
					break;
				if (!FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK, sync) &&
				    !FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK, sync))
					break;
				dev_info(priv->dev,
					 "RD05 EXT1 RGMII sync_fifo=0x%04x, re-latching (%d/4)\n",
					 sync, retry + 1);
				rtl8367d_ext1_config_rgmii(priv);
				rtl8365mb_ext_config_forcemode(priv, port, true,
							       speed, duplex,
							       tx_pause, rx_pause);
			}
		}

		return;
	}

	/* lan1 is a phy/gmii user port, not RGMII; never re-latch EXT1 on
	 * user-port link-up unless explicitly opted in via rtl8367d_rd05_ext1_relatch.
	 */
	if (port == 0 && of_machine_is_compatible("xiaomi,r4-rd05") &&
	    READ_ONCE(rtl8367d_rd05_ext1_relatch) &&
	    atomic_cmpxchg(&rtl8367d_rd05_relatch_done, 0, 1) == 0) {
		unsigned int d = READ_ONCE(rtl8367d_rd05_ext1_relatch_delay_ms);

		schedule_delayed_work(&rtl8367d_rd05_relatch_work,
				      msecs_to_jiffies(d));
		dev_info(priv->dev,
			 "RTL8367D RD05 EXT1 relatch scheduled in %u ms after lan1 link-up\n",
			 d);
	}
}

/* RTL8367D selects length profile 0/1 independently for each physical
 * port and link speed. DSA owns one global limit in CFG0; explicitly select
 * that profile on active ports instead of inheriting a bootloader selector.
 */
static int rtl8367d_mtu_select_cfg0(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct dsa_switch *ds = priv->ds;
	u32 ports = 0;
	unsigned int port;

	if (!mb->chip_info->rtl8367d)
		return 0;

	for (port = 0; port < ds->num_ports && port < 8; port++)
		if (dsa_is_user_port(ds, port) || dsa_is_cpu_port(ds, port) ||
		    dsa_is_dsa_port(ds, port))
			ports |= BIT(port);

	if (!ports)
		return 0;

	/* SDK/OEM: 0x0883 bit (physical_port + speed * 8), cfgId=0. */
	return regmap_update_bits(priv->map, 0x0883, ports | (ports << 8), 0);
}

static int rtl8365mb_port_change_mtu(struct dsa_switch *ds, int port,
				     int new_mtu)
{
	struct realtek_priv *priv = ds->priv;
	int frame_size;
	int ret;

	/* When a new MTU is set, DSA always sets the CPU port's MTU to the
	 * largest MTU of the slave ports. Because the switch only has a global
	 * RX length register, only allowing CPU port here is enough.
	 */
	if (!dsa_is_cpu_port(ds, port))
		return 0;

	frame_size = new_mtu + VLAN_ETH_HLEN + ETH_FCS_LEN;

	dev_dbg(priv->dev, "changing mtu to %d (frame size: %d)\n",
		new_mtu, frame_size);

	ret = regmap_update_bits(priv->map, RTL8365MB_CFG0_MAX_LEN_REG,
				  RTL8365MB_CFG0_MAX_LEN_MASK,
				  FIELD_PREP(RTL8365MB_CFG0_MAX_LEN_MASK,
					     frame_size));
	if (ret)
		return ret;

	return rtl8367d_mtu_select_cfg0(priv);
}

static int rtl8365mb_port_max_mtu(struct dsa_switch *ds, int port)
{
	return RTL8365MB_CFG0_MAX_LEN_MAX - VLAN_ETH_HLEN - ETH_FCS_LEN;
}

static void rtl8365mb_port_stp_state_set(struct dsa_switch *ds, int port,
					 u8 state)
{
	struct realtek_priv *priv = ds->priv;
	enum rtl8365mb_stp_state val;
	int msti = 0;

	switch (state) {
	case BR_STATE_DISABLED:
		val = RTL8365MB_STP_STATE_DISABLED;
		break;
	case BR_STATE_BLOCKING:
	case BR_STATE_LISTENING:
		val = RTL8365MB_STP_STATE_BLOCKING;
		break;
	case BR_STATE_LEARNING:
		val = RTL8365MB_STP_STATE_LEARNING;
		break;
	case BR_STATE_FORWARDING:
		val = RTL8365MB_STP_STATE_FORWARDING;
		break;
	default:
		dev_err(priv->dev, "invalid STP state: %u\n", state);
		return;
	}

	regmap_update_bits(priv->map, RTL8365MB_MSTI_CTRL_REG(msti, port),
			   RTL8365MB_MSTI_CTRL_PORT_STATE_MASK(port),
			   val << RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET(port));
}

static int rtl8365mb_port_set_learning(struct realtek_priv *priv, int port,
				       bool enable)
{
	/* Enable/disable learning by limiting the number of L2 addresses the
	 * port can learn. Realtek documentation states that a limit of zero
	 * disables learning. When enabling learning, set it to the chip's
	 * maximum.
	 */
	return regmap_write(priv->map, RTL8365MB_LUT_PORT_LEARN_LIMIT_REG(port),
			    enable ? RTL8365MB_LEARN_LIMIT_MAX : 0);
}

static int rtl8365mb_port_set_isolation(struct realtek_priv *priv, int port,
					u32 mask)
{
	return regmap_write(priv->map, RTL8365MB_PORT_ISOLATION_REG(port), mask);
}

static bool rtl8365mb_is_mw5_cpu_cascade(struct realtek_priv *priv)
{
	return of_property_read_bool(priv->dev->of_node,
				     "realtek,mw5-cpu-cascade");
}

/* RTL8367C/R family register layout from the Realtek SDK.  v44.66.12 keeps
 * the upstream RTL8365MB protocol-4 eight-byte CPU tag on P0/RGMII and uses
 * the real CPU port as the only tag parser.  Do not widen CPU-awareness to user ports: they are
 * destinations selected by the CPU tag, not additional parser ports. Use KEEP
 * on wire-facing user ports so CPU frames that enter without an 802.1Q tag
 * also egress untagged; keep the CPU port itself in SDK ORIGINAL mode.
 */
#define RTL8365MB_MW5_PORT_MISC_CFG_BASE		0x000e
#define RTL8365MB_MW5_PORT_MISC_CFG_REG(_port)	\
	(RTL8365MB_MW5_PORT_MISC_CFG_BASE + ((_port) << 5))
#define RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK	0x0030
#define RTL8365MB_MW5_VLAN_EGRESS_MODE_ORI	0x0000
#define RTL8365MB_MW5_VLAN_EGRESS_MODE_KEEP	0x0010
#define RTL8365MB_MW5_VLAN_EXT_CTRL		0x07b5
#define RTL8365MB_MW5_VID0_ACTION		BIT(0)
#define RTL8365MB_MW5_CPU_EN			BIT(0)
#define RTL8365MB_MW5_CPU_INSERT_MODE		GENMASK(2, 1)
#define RTL8365MB_MW5_CPU_TRAP_PORT		GENMASK(5, 3)
#define RTL8365MB_MW5_CPU_TAG_POSITION		BIT(6)
#define RTL8365MB_MW5_CPU_RXBYTECOUNT		BIT(7)
#define RTL8365MB_MW5_CPU_TAG_FORMAT		BIT(9)
#define RTL8365MB_MW5_CPU_TRAP_PORT_EXT		BIT(10)

static int rtl8365mb_mw5_set_egress_mode(struct realtek_priv *priv, int port,
					u32 mode, u32 *before, u32 *after)
{
	u32 reg = RTL8365MB_MW5_PORT_MISC_CFG_REG(port);
	int ret;

	ret = regmap_read(priv->map, reg, before);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, reg,
				 RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK,
				 mode);
	if (ret)
		return ret;

	return regmap_read(priv->map, reg, after);
}

static int rtl8365mb_mw5_fix_cpu_tag_strip(struct realtek_priv *priv,
					  u32 user_mask, int cpu_port)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_cpu *cpu = &mb->cpu;
	u32 parse_before = 0, parse_after = 0;
	u32 cpu_ctrl = 0;
	u32 p1_before = 0, p1_after = 0;
	u32 p3_before = 0, p3_after = 0;
	u32 pcpu_before = 0, pcpu_after = 0;
	u32 parse_mask;
	int ret;

	/* v44.66.12: the RTL8197F master preserves the upstream protocol-4
	 * eight-byte CPU tag and sends it through physical P0/RGMII. V212's
	 * rtl8367c_setAsicCputagPortmask API maps exactly to 0x1219, so keep only
	 * the actual CPU port able to parse switch CPU tags. P1/P3 stay ordinary
	 * destinations and no guessed tag-mode/position values are written here.
	 */
	parse_mask = cpu->mask & RTL8365MB_CPU_PORT_MASK_MASK;

	ret = regmap_read(priv->map, RTL8365MB_CPU_PORT_MASK_REG, &parse_before);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8365MB_CPU_PORT_MASK_REG,
				 RTL8365MB_CPU_PORT_MASK_MASK, parse_mask);
	if (ret)
		return ret;

	ret = regmap_read(priv->map, RTL8365MB_CPU_PORT_MASK_REG, &parse_after);
	if (ret)
		return ret;

	if (user_mask & BIT(1)) {
		ret = rtl8365mb_mw5_set_egress_mode(priv, 1,
						 RTL8365MB_MW5_VLAN_EGRESS_MODE_KEEP,
						 &p1_before, &p1_after);
		if (ret)
			return ret;
	}

	if (user_mask & BIT(3)) {
		ret = rtl8365mb_mw5_set_egress_mode(priv, 3,
						 RTL8365MB_MW5_VLAN_EGRESS_MODE_KEEP,
						 &p3_before, &p3_after);
		if (ret)
			return ret;
	}

	ret = rtl8365mb_mw5_set_egress_mode(priv, cpu_port,
					 RTL8365MB_MW5_VLAN_EGRESS_MODE_ORI,
					 &pcpu_before, &pcpu_after);
	if (ret)
		return ret;

	/* v44.66.12: captures prove that rtl8_4 is consumed by the RTL8367,
	 * but the resulting user frame is still emitted as an 802.1Q priority
	 * tag with VID 0. The included RTL8367C SDK documents REG_VLAN_EXT_CTRL
	 * bit 0 as the reserved-VID0 action: 0=UNTAG, 1=TAG. Force only that
	 * documented MW5 policy bit to UNTAG; leave VID4095 and unrelated VLAN
	 * and flow-control state untouched. */
	ret = regmap_update_bits(priv->map, RTL8365MB_MW5_VLAN_EXT_CTRL,
				 RTL8365MB_MW5_VID0_ACTION, 0);
	if (ret)
		return ret;

	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &cpu_ctrl);

	dev_info(priv->dev,
		 "MW5 CPU tag parser v44.66.12: cpu=%d users=0x%x parse-mask=0x%x->0x%x cpu-ctrl=0x%x egress-keep-users p1=0x%x->0x%x p3=0x%x->0x%x p%d=0x%x->0x%x\n",
		 cpu_port, user_mask, parse_before, parse_after, cpu_ctrl,
		 p1_before, p1_after, p3_before, p3_after, cpu_port,
		 pcpu_before, pcpu_after);

	return 0;
}

static int rtl8365mb_mw5_fix_cpu_egress_isolation(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_cpu *cpu = &mb->cpu;
	u32 cpu_iso_before = 0;
	u32 cpu_iso_after = 0;
	u32 cpu_mask_reg = 0;
	u32 cpu_ctrl_reg = 0;
	u32 user_mask = 0;
	int cpu_port = -1;
	int ret;
	int i;

	if (!rtl8365mb_is_mw5_cpu_cascade(priv))
		return 0;

	for (i = 0; i < priv->num_ports; i++) {
		if (dsa_is_unused_port(priv->ds, i))
			continue;

		if (dsa_is_cpu_port(priv->ds, i))
			cpu_port = i;
		else
			user_mask |= BIT(i);
	}

	if (cpu_port < 0 || !cpu->mask || !user_mask) {
		dev_err(priv->dev,
			"MW5 v43.13 invalid CPU/user isolation topology cpu=%d cpu-mask=0x%x users=0x%x\n",
			cpu_port, cpu->mask, user_mask);
		return -EINVAL;
	}

	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(cpu_port),
		    &cpu_iso_before);

	/* The generic setup already keeps each user port pointed at cpu->mask.
	 * Only widen CPU-port reachability. LAN/WAN selection is performed by the
	 * rtl8_4 CPU tag after the frame arrives over RTL8197F P0/RGMII.
	 */
	ret = rtl8365mb_port_set_isolation(priv, cpu_port, user_mask);
	if (ret)
		return ret;

	ret = rtl8365mb_mw5_fix_cpu_tag_strip(priv, user_mask, cpu_port);
	if (ret)
		return ret;

	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(cpu_port),
		    &cpu_iso_after);
	regmap_read(priv->map, RTL8365MB_CPU_PORT_MASK_REG, &cpu_mask_reg);
	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &cpu_ctrl_reg);

	dev_info(priv->dev,
		 "MW5 CPU egress isolation v43.13: cpu=%d users=0x%x cpu-mask=0x%x isolation=0x%x->0x%x cpu-mask-reg=0x%x cpu-ctrl=0x%x\n",
		 cpu_port, user_mask, cpu->mask, cpu_iso_before, cpu_iso_after,
		 cpu_mask_reg, cpu_ctrl_reg);

	return 0;
}

static int rtl8365mb_mib_counter_read(struct realtek_priv *priv, int port,
				      u32 offset, u32 length, u64 *mibvalue)
{
	u64 tmpvalue = 0;
	u32 val;
	int ret;
	int i;

	/* The MIB address is an SRAM address. We request a particular address
	 * and then poll the control register before reading the value from some
	 * counter registers.
	 */
	ret = regmap_write(priv->map, RTL8365MB_MIB_ADDRESS_REG,
			   RTL8365MB_MIB_ADDRESS(port, offset));
	if (ret)
		return ret;

	/* Poll for completion */
	ret = regmap_read_poll_timeout(priv->map, RTL8365MB_MIB_CTRL0_REG, val,
				       !(val & RTL8365MB_MIB_CTRL0_BUSY_MASK),
				       10, 100);
	if (ret)
		return ret;

	/* Presumably this indicates a MIB counter read failure */
	if (val & RTL8365MB_MIB_CTRL0_RESET_MASK)
		return -EIO;

	/* There are four MIB counter registers each holding a 16 bit word of a
	 * MIB counter. Depending on the offset, we should read from the upper
	 * two or lower two registers. In case the MIB counter is 4 words, we
	 * read from all four registers.
	 */
	if (length == 4)
		offset = 3;
	else
		offset = (offset + 1) % 4;

	/* Read the MIB counter 16 bits at a time */
	for (i = 0; i < length; i++) {
		ret = regmap_read(priv->map,
				  RTL8365MB_MIB_COUNTER_REG(offset - i), &val);
		if (ret)
			return ret;

		tmpvalue = ((tmpvalue) << 16) | (val & 0xFFFF);
	}

	/* Only commit the result if no error occurred */
	*mibvalue = tmpvalue;

	return 0;
}

static struct proc_dir_entry *rtl8365mb_mw5_proc;
static struct proc_dir_entry *rtl8365mb_mw5_regs_proc;
static struct proc_dir_entry *rtl8365mb_mw5_mib_proc;
static struct proc_dir_entry *rtl8365mb_mw5_ports_proc;
static struct proc_dir_entry *rtl8365mb_mw5_flowctrl_proc;
static struct realtek_priv *rtl8365mb_mw5_proc_priv;

/* Direct configuration registers recovered from the supplied MW5/Realtek
 * material and from the board init sequence in patch 328.  These are only
 * read here; no indirect table command, PHY latch or clear-on-read MIB
 * register is exposed by this raw snapshot.
 */
struct rtl8365mb_mw5_diag_reg {
	const char *name;
	u16 reg;
};

static const struct rtl8365mb_mw5_diag_reg rtl8365mb_mw5_diag_regs[] = {
	{ "port1_ctrl", 0x0038 },
	{ "port3_ctrl", 0x0078 },
	{ "port6_ctrl", 0x00d8 },
	{ "sdk_tail_0301", 0x0301 },
	{ "vlan_filter", 0x07a8 },
	{ "ingress_filter", 0x07a9 },
	{ "cpu_port_mask", RTL8365MB_CPU_PORT_MASK_REG },
	{ "cpu_ctrl", RTL8365MB_CPU_CTRL_REG },
	{ "sdk_tail_121e", 0x121e },
	{ "mw5_thresh_121f", 0x121f },
	{ "mw5_thresh_1220", 0x1220 },
	{ "mw5_thresh_1221", 0x1221 },
	{ "mw5_thresh_1222", 0x1222 },
	{ "mw5_thresh_1223", 0x1223 },
	{ "mw5_thresh_1224", 0x1224 },
	{ "mw5_thresh_1225", 0x1225 },
	{ "mw5_thresh_1226", 0x1226 },
	{ "sdk_ctrl_122b", 0x122b },
	{ "sdk_tail_1233", 0x1233 },
	{ "sdk_tail_1237", 0x1237 },
	{ "sdk_tail_1239", 0x1239 },
	{ "sdk_tail_123a", 0x123a },
	{ "sdk_tail_1303", 0x1303 },
	{ "sdk_tail_1304", 0x1304 },
	{ "sdk_ctrl_1305", 0x1305 },
	{ "sdk_tail_1349", 0x1349 },
	{ "mw5_board_13c3", 0x13c3 },
	{ "mw5_board_13c4", 0x13c4 },
	{ "sdk_tail_13e2", 0x13e2 },
	{ "sdk_tail_13eb", 0x13eb },
	{ "sdk_tail_13f9", 0x13f9 },
	{ "sdk_ctrl_18e0", 0x18e0 },
	{ "mw5_board_1b03", 0x1b03 },
	{ "mw5_ssc_1d52", 0x1d52 },
	{ "mw5_ssc_1d53", 0x1d53 },
	{ "mw5_ssc_1d54", 0x1d54 },
	{ "mw5_ssc_1d55", 0x1d55 },
	{ "mw5_ssc_1d59", 0x1d59 },
	{ "mw5_ssc_1d5a", 0x1d5a },
	{ "mw5_ssc_1d5b", 0x1d5b },
	{ "mw5_ssc_1d5c", 0x1d5c },
};

#define RTL8365MB_MW5_MIB_IN_OCTETS		0
#define RTL8365MB_MW5_MIB_IN_UCAST		16
#define RTL8365MB_MW5_MIB_IN_MCAST		20
#define RTL8365MB_MW5_MIB_IN_BCAST		22
#define RTL8365MB_MW5_MIB_OUT_OCTETS		60
#define RTL8365MB_MW5_MIB_OUT_DISCARDS		78
#define RTL8365MB_MW5_MIB_OUT_UCAST		82
#define RTL8365MB_MW5_MIB_OUT_MCAST		84
#define RTL8365MB_MW5_MIB_OUT_BCAST		86

static int rtl8365mb_mw5_read_port_mib(struct realtek_priv *priv, int port,
				       u64 *in_packets, u64 *out_packets,
				       u64 *in_octets, u64 *out_octets,
				       u64 *out_discards)
{
	struct rtl8365mb *mb = priv->chip_data;
	u64 in_ucast = 0, in_mcast = 0, in_bcast = 0;
	u64 out_ucast = 0, out_mcast = 0, out_bcast = 0;
	int ret;

	mutex_lock(&mb->mib_lock);

	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_IN_UCAST, 2,
					 &in_ucast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_IN_MCAST, 2,
					 &in_mcast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_IN_BCAST, 2,
					 &in_bcast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_OUT_UCAST, 2,
					 &out_ucast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_OUT_MCAST, 2,
					 &out_mcast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_OUT_BCAST, 2,
					 &out_bcast);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_IN_OCTETS, 4,
					 in_octets);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_OUT_OCTETS, 4,
					 out_octets);
	if (ret)
		goto out_unlock;
	ret = rtl8365mb_mib_counter_read(priv, port,
					 RTL8365MB_MW5_MIB_OUT_DISCARDS, 2,
					 out_discards);
	if (ret)
		goto out_unlock;

	*in_packets = in_ucast + in_mcast + in_bcast;
	*out_packets = out_ucast + out_mcast + out_bcast;

out_unlock:
	mutex_unlock(&mb->mib_lock);
	return ret;
}

static int rtl8365mb_mw5_proc_show(struct seq_file *m, void *v)
{
	struct realtek_priv *priv = m->private;
	struct rtl8365mb *mb = priv->chip_data;
	u32 cpu_mask = 0, cpu_ctrl = 0;
	u32 iso1 = 0, iso3 = 0, iso6 = 0;
	u32 msti1 = 0, msti3 = 0, msti6 = 0;
	u32 misc1 = 0, misc3 = 0, misc6 = 0, vlan_ext = 0;
	u64 in_pkts, out_pkts, in_octets, out_octets, out_discards;
	static const int ports[] = { 1, 3, 6 };
	u32 user_mask = 0;
	int ret;
	int i;

	for (i = 0; i < priv->num_ports; i++) {
		if (dsa_is_unused_port(priv->ds, i) || dsa_is_cpu_port(priv->ds, i))
			continue;
		user_mask |= BIT(i);
	}

	regmap_read(priv->map, RTL8365MB_CPU_PORT_MASK_REG, &cpu_mask);
	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &cpu_ctrl);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(1), &iso1);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(3), &iso3);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(6), &iso6);
	regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, 1), &msti1);
	regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, 3), &msti3);
	regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, 6), &msti6);
	regmap_read(priv->map, RTL8365MB_MW5_PORT_MISC_CFG_REG(1), &misc1);
	regmap_read(priv->map, RTL8365MB_MW5_PORT_MISC_CFG_REG(3), &misc3);
	regmap_read(priv->map, RTL8365MB_MW5_PORT_MISC_CFG_REG(6), &misc6);
	regmap_read(priv->map, RTL8365MB_MW5_VLAN_EXT_CTRL, &vlan_ext);

	seq_puts(m, "driver=rtl8365mb mw5_diag=v44.66.12\n");
	seq_printf(m, "cpu_port=6 user_mask=0x%x cpu_mask=0x%x cpu_ctrl=0x%x\n",
		   user_mask, cpu_mask, cpu_ctrl);
	seq_printf(m, "cpu_tag_policy=v44.66.12 user_egress=keep cpu_egress=original cpu_aware_mask=0x%x expected_cpu_only=0x%x insert_mode=%u enabled=%u port1_misc=0x%x port3_misc=0x%x port6_misc=0x%x egress_tagmode1=%u egress_tagmode3=%u egress_tagmode6=%u\n",
		   cpu_mask, mb->cpu.mask,
		   (unsigned int)FIELD_GET(RTL8365MB_CPU_CTRL_INSERTMODE_MASK, cpu_ctrl),
		   (unsigned int)!!(cpu_ctrl & RTL8365MB_CPU_CTRL_EN_MASK),
		   misc1, misc3, misc6,
		   (unsigned int)FIELD_GET(RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK, misc1),
		   (unsigned int)FIELD_GET(RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK, misc3),
		   (unsigned int)FIELD_GET(RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK, misc6));
	seq_printf(m, "vid0_egress_action=%s vlan_ext_ctrl=0x%x (0=UNTAG 1=TAG)\n",
		   (vlan_ext & RTL8365MB_MW5_VID0_ACTION) ? "tag" : "untag",
		   vlan_ext);
	seq_printf(m, "cpu_tag_decode enable=%u format4b=%u format8b=%u position=%u insert_mode=%u trap_port=%u rx_byte_count=%u\n",
		   !!(cpu_ctrl & RTL8365MB_MW5_CPU_EN),
		   !!(cpu_ctrl & RTL8365MB_MW5_CPU_TAG_FORMAT),
		   !(cpu_ctrl & RTL8365MB_MW5_CPU_TAG_FORMAT),
		   !!(cpu_ctrl & RTL8365MB_MW5_CPU_TAG_POSITION),
		   (unsigned int)FIELD_GET(RTL8365MB_MW5_CPU_INSERT_MODE, cpu_ctrl),
		   (unsigned int)FIELD_GET(RTL8365MB_MW5_CPU_TRAP_PORT, cpu_ctrl) |
			((cpu_ctrl & RTL8365MB_MW5_CPU_TRAP_PORT_EXT) ? 8 : 0),
		   !!(cpu_ctrl & RTL8365MB_MW5_CPU_RXBYTECOUNT));
	seq_printf(m, "isolation_port1=0x%x isolation_port3=0x%x isolation_port6=0x%x\n",
		   iso1, iso3, iso6);
	seq_printf(m, "stp_port1=%u stp_port3=%u stp_port6=%u\n",
		   (unsigned int)FIELD_GET(RTL8365MB_MSTI_CTRL_PORT_STATE_MASK(1), msti1),
		   (unsigned int)FIELD_GET(RTL8365MB_MSTI_CTRL_PORT_STATE_MASK(3), msti3),
		   (unsigned int)FIELD_GET(RTL8365MB_MSTI_CTRL_PORT_STATE_MASK(6), msti6));

	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int port = ports[i];

		in_pkts = 0;
		out_pkts = 0;
		in_octets = 0;
		out_octets = 0;
		out_discards = 0;
		ret = rtl8365mb_mw5_read_port_mib(priv, port, &in_pkts,
						  &out_pkts, &in_octets,
						  &out_octets, &out_discards);
		if (ret) {
			seq_printf(m, "port%d_mib_error=%d\n", port, ret);
			continue;
		}

		seq_printf(m, "port%d_in_packets=%llu\n", port,
			   (unsigned long long)in_pkts);
		seq_printf(m, "port%d_out_packets=%llu\n", port,
			   (unsigned long long)out_pkts);
		seq_printf(m, "port%d_in_octets=%llu\n", port,
			   (unsigned long long)in_octets);
		seq_printf(m, "port%d_out_octets=%llu\n", port,
			   (unsigned long long)out_octets);
		seq_printf(m, "port%d_out_discards=%llu\n", port,
			   (unsigned long long)out_discards);
	}

	seq_printf(m, "chip_id=0x%04x chip_ver=0x%04x\n",
		   mb->detected_chip_id, mb->detected_chip_ver);
	return 0;
}

static void rtl8365mb_mw5_seq_reg(struct seq_file *m,
				  struct realtek_priv *priv,
				  const char *name, u32 reg)
{
	u32 val = 0;
	int ret;

	ret = regmap_read(priv->map, reg, &val);
	if (ret)
		seq_printf(m, "%s reg=0x%04x error=%d\n", name, reg, ret);
	else
		seq_printf(m, "%s reg=0x%04x value=0x%04x\n",
			   name, reg, val & 0xffff);
}

static int rtl8365mb_mw5_regs_proc_show(struct seq_file *m, void *v)
{
	struct realtek_priv *priv = m->private;
	struct rtl8365mb *mb = priv->chip_data;
	unsigned int i;

	seq_puts(m, "driver=rtl8365mb mw5_diag=v44.65.24.1 view=regs read_only=1\n");
	seq_printf(m, "chip_id=0x%04x chip_ver=0x%04x\n",
		   mb->detected_chip_id, mb->detected_chip_ver);

	for (i = 0; i < ARRAY_SIZE(rtl8365mb_mw5_diag_regs); i++)
		rtl8365mb_mw5_seq_reg(m, priv,
				      rtl8365mb_mw5_diag_regs[i].name,
				      rtl8365mb_mw5_diag_regs[i].reg);

	/* Per-port direct configuration/state registers used by the in-tree
	 * DSA driver.  Values are deliberately reported raw as well as through
	 * the interpreted ports view.
	 */
	for (i = 0; i < priv->num_ports; i++) {
		char name[40];

		if (dsa_is_unused_port(priv->ds, i))
			continue;
		snprintf(name, sizeof(name), "port%u_isolation", i);
		rtl8365mb_mw5_seq_reg(m, priv, name,
				      RTL8365MB_PORT_ISOLATION_REG(i));
		snprintf(name, sizeof(name), "port%u_misc", i);
		rtl8365mb_mw5_seq_reg(m, priv, name,
				      RTL8365MB_MW5_PORT_MISC_CFG_REG(i));
	}

	return 0;
}

static int rtl8365mb_mw5_mib_proc_show(struct seq_file *m, void *v)
{
	struct realtek_priv *priv = m->private;
	static const int ports[] = { 1, 3, 6 };
	u64 in_pkts, out_pkts, in_octets, out_octets, out_discards;
	int i, ret;

	seq_puts(m, "driver=rtl8365mb mw5_diag=v44.65.24.1 view=mib read_only=1\n");
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		int port = ports[i];

		in_pkts = 0;
		out_pkts = 0;
		in_octets = 0;
		out_octets = 0;
		out_discards = 0;
		ret = rtl8365mb_mw5_read_port_mib(priv, port, &in_pkts,
						  &out_pkts, &in_octets,
						  &out_octets, &out_discards);
		if (ret) {
			seq_printf(m, "port%d_error=%d\n", port, ret);
			continue;
		}
		seq_printf(m,
			   "port%d in_packets=%llu out_packets=%llu in_octets=%llu out_octets=%llu out_discards=%llu\n",
			   port, (unsigned long long)in_pkts,
			   (unsigned long long)out_pkts,
			   (unsigned long long)in_octets,
			   (unsigned long long)out_octets,
			   (unsigned long long)out_discards);
	}
	return 0;
}

static int rtl8365mb_mw5_ports_proc_show(struct seq_file *m, void *v)
{
	struct realtek_priv *priv = m->private;
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_cpu *cpu = &mb->cpu;
	u32 user_mask = 0, val = 0, msti = 0;
	int i;

	seq_puts(m, "driver=rtl8365mb mw5_diag=v44.65.24.1 view=ports read_only=1\n");
	for (i = 0; i < priv->num_ports; i++)
		if (!dsa_is_unused_port(priv->ds, i) &&
		    !dsa_is_cpu_port(priv->ds, i))
			user_mask |= BIT(i);
	seq_printf(m, "cpu_mask_expected=0x%x user_mask_expected=0x%x\n",
		   cpu->mask, user_mask);

	for (i = 0; i < priv->num_ports; i++) {
		if (dsa_is_unused_port(priv->ds, i))
			continue;
		regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(i), &val);
		regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, i), &msti);
		seq_printf(m,
			   "port%d role=%s isolation=0x%x stp=%u\n", i,
			   dsa_is_cpu_port(priv->ds, i) ? "cpu" : "user", val,
			   (unsigned int)((msti >>
				RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET(i)) & 0x3));
	}
	return 0;
}

static int rtl8365mb_mw5_flowctrl_proc_show(struct seq_file *m, void *v)
{
	struct realtek_priv *priv = m->private;
	static const int ports[] = { 1, 3, 6 };
	static const u16 threshold_regs[] = {
		0x121f, 0x1220, 0x1221, 0x1222,
		0x1223, 0x1224, 0x1225, 0x1226,
	};
	static const u16 ssc_regs[] = {
		0x1d52, 0x1d53, 0x1d54, 0x1d55,
		0x1d59, 0x1d5a, 0x1d5b, 0x1d5c,
	};
	u32 val = 0;
	int i;

	seq_puts(m, "driver=rtl8365mb mw5_diag=v44.65.24.1 view=flowctrl read_only=1\n");
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		u32 reg = 0x0018 + 0x20 * ports[i];

		if (!regmap_read(priv->map, reg, &val))
			seq_printf(m,
				   "port%d_ctrl reg=0x%04x value=0x%04x sdk_init_field_0f00=0x%03x\n",
			   ports[i], reg, val & 0xffff, val & 0x0f00);
	}
	for (i = 0; i < ARRAY_SIZE(threshold_regs); i++) {
		char name[32];

		snprintf(name, sizeof(name), "threshold_%04x", threshold_regs[i]);
		rtl8365mb_mw5_seq_reg(m, priv, name, threshold_regs[i]);
	}
	for (i = 0; i < ARRAY_SIZE(ssc_regs); i++) {
		char name[32];

		snprintf(name, sizeof(name), "ssc_%04x", ssc_regs[i]);
		rtl8365mb_mw5_seq_reg(m, priv, name, ssc_regs[i]);
	}
	return 0;
}

static void rtl8365mb_mw5_diag_create(struct realtek_priv *priv)
{
	if (!rtl8365mb_is_mw5_cpu_cascade(priv) || rtl8365mb_mw5_proc)
		return;

	rtl8365mb_mw5_proc = proc_create_single_data("mw5-rtl8367", 0444, NULL,
						     rtl8365mb_mw5_proc_show, priv);
	rtl8365mb_mw5_regs_proc =
		proc_create_single_data("mw5-rtl8367-regs", 0444, NULL,
					rtl8365mb_mw5_regs_proc_show, priv);
	rtl8365mb_mw5_mib_proc =
		proc_create_single_data("mw5-rtl8367-mib", 0444, NULL,
					rtl8365mb_mw5_mib_proc_show, priv);
	rtl8365mb_mw5_ports_proc =
		proc_create_single_data("mw5-rtl8367-ports", 0444, NULL,
					rtl8365mb_mw5_ports_proc_show, priv);
	rtl8365mb_mw5_flowctrl_proc =
		proc_create_single_data("mw5-rtl8367-flowctrl", 0444, NULL,
					rtl8365mb_mw5_flowctrl_proc_show, priv);

	if (!rtl8365mb_mw5_proc || !rtl8365mb_mw5_regs_proc ||
	    !rtl8365mb_mw5_mib_proc || !rtl8365mb_mw5_ports_proc ||
	    !rtl8365mb_mw5_flowctrl_proc)
		dev_warn(priv->dev,
			 "failed to create one or more MW5 RTL8367 diagnostic proc files\n");

	rtl8365mb_mw5_proc_priv = priv;
}

static void rtl8365mb_mw5_diag_remove(struct realtek_priv *priv)
{
	if (rtl8365mb_mw5_proc_priv != priv)
		return;

	if (rtl8365mb_mw5_flowctrl_proc)
		proc_remove(rtl8365mb_mw5_flowctrl_proc);
	if (rtl8365mb_mw5_ports_proc)
		proc_remove(rtl8365mb_mw5_ports_proc);
	if (rtl8365mb_mw5_mib_proc)
		proc_remove(rtl8365mb_mw5_mib_proc);
	if (rtl8365mb_mw5_regs_proc)
		proc_remove(rtl8365mb_mw5_regs_proc);
	if (rtl8365mb_mw5_proc)
		proc_remove(rtl8365mb_mw5_proc);
	rtl8365mb_mw5_flowctrl_proc = NULL;
	rtl8365mb_mw5_ports_proc = NULL;
	rtl8365mb_mw5_mib_proc = NULL;
	rtl8365mb_mw5_regs_proc = NULL;
	rtl8365mb_mw5_proc = NULL;
	rtl8365mb_mw5_proc_priv = NULL;
}

/* Expose the otherwise invisible RTL8367D CPU/RGMII endpoint alongside
 * each user port. Read failures are U64_MAX, not misleading zero counters.
 */
static const char rtl8367d_cpu_stat_names[][ETH_GSTRING_LEN] = {
	"cpu_ifInOctets", "cpu_ifOutOctets", "cpu_fcs_errors",
	"cpu_stp_state", "user_stp_state", "cpu_isolation", "user_isolation",
};

static void rtl8367d_get_cpu_path_stats(struct realtek_priv *priv, int port,
				      u64 *data)
{
	struct rtl8365mb *mb = priv->chip_data;
	int cpu_port = mb->cpu.trap_port;
	u32 val;
	int i;

	for (i = 0; i < ARRAY_SIZE(rtl8367d_cpu_stat_names); i++)
		data[i] = U64_MAX;
	if (cpu_port < 0 || cpu_port >= priv->num_ports)
		return;

	mutex_lock(&mb->mib_lock);
	if (rtl8365mb_mib_counter_read(priv, cpu_port, 0, 4, &data[0]))
		data[0] = U64_MAX;
	if (rtl8365mb_mib_counter_read(priv, cpu_port, 60, 4, &data[1]))
		data[1] = U64_MAX;
	if (rtl8365mb_mib_counter_read(priv, cpu_port, 4, 2, &data[2]))
		data[2] = U64_MAX;
	mutex_unlock(&mb->mib_lock);

	if (!regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, cpu_port), &val))
		data[3] = (val >> RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET(cpu_port)) & 3;
	if (!regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, port), &val))
		data[4] = (val >> RTL8365MB_MSTI_CTRL_PORT_STATE_OFFSET(port)) & 3;
	if (!regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(cpu_port), &val))
		data[5] = val;
	if (!regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(port), &val))
		data[6] = val;
}

static void rtl8365mb_get_ethtool_stats(struct dsa_switch *ds, int port, u64 *data)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb *mb;
	int ret;
	int i;

	mb = priv->chip_data;

	mutex_lock(&mb->mib_lock);
	for (i = 0; i < RTL8365MB_MIB_END; i++) {
		struct rtl8365mb_mib_counter *mib = &rtl8365mb_mib_counters[i];

		ret = rtl8365mb_mib_counter_read(priv, port, mib->offset,
						 mib->length, &data[i]);
		if (ret) {
			dev_err(priv->dev,
				"failed to read port %d counters: %d\n", port,
				ret);
			break;
		}
	}
	mutex_unlock(&mb->mib_lock);
	if (mb->chip_info->rtl8367d)
		rtl8367d_get_cpu_path_stats(priv, port, data + RTL8365MB_MIB_END);
}

static void rtl8365mb_get_strings(struct dsa_switch *ds, int port, u32 stringset, u8 *data)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb *mb = priv->chip_data;
	int i;

	if (stringset != ETH_SS_STATS)
		return;

	for (i = 0; i < RTL8365MB_MIB_END; i++) {
		struct rtl8365mb_mib_counter *mib = &rtl8365mb_mib_counters[i];

		strncpy(data + i * ETH_GSTRING_LEN, mib->name, ETH_GSTRING_LEN);
	}
	if (mb->chip_info->rtl8367d)
		memcpy(data + RTL8365MB_MIB_END * ETH_GSTRING_LEN,
		       rtl8367d_cpu_stat_names, sizeof(rtl8367d_cpu_stat_names));
}

static int rtl8365mb_get_sset_count(struct dsa_switch *ds, int port, int sset)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb *mb = priv->chip_data;

	if (sset != ETH_SS_STATS)
		return -EOPNOTSUPP;

	return RTL8365MB_MIB_END + (mb->chip_info->rtl8367d ?
		ARRAY_SIZE(rtl8367d_cpu_stat_names) : 0);
}

static void rtl8365mb_get_phy_stats(struct dsa_switch *ds, int port,
				    struct ethtool_eth_phy_stats *phy_stats)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_mib_counter *mib;
	struct rtl8365mb *mb;

	mb = priv->chip_data;
	mib = &rtl8365mb_mib_counters[RTL8365MB_MIB_dot3StatsSymbolErrors];

	mutex_lock(&mb->mib_lock);
	rtl8365mb_mib_counter_read(priv, port, mib->offset, mib->length,
				   &phy_stats->SymbolErrorDuringCarrier);
	mutex_unlock(&mb->mib_lock);
}

static void rtl8365mb_get_mac_stats(struct dsa_switch *ds, int port,
				    struct ethtool_eth_mac_stats *mac_stats)
{
	u64 cnt[RTL8365MB_MIB_END] = {
		[RTL8365MB_MIB_ifOutOctets] = 1,
		[RTL8365MB_MIB_ifOutUcastPkts] = 1,
		[RTL8365MB_MIB_ifOutMulticastPkts] = 1,
		[RTL8365MB_MIB_ifOutBroadcastPkts] = 1,
		[RTL8365MB_MIB_dot3OutPauseFrames] = 1,
		[RTL8365MB_MIB_ifOutDiscards] = 1,
		[RTL8365MB_MIB_ifInOctets] = 1,
		[RTL8365MB_MIB_ifInUcastPkts] = 1,
		[RTL8365MB_MIB_ifInMulticastPkts] = 1,
		[RTL8365MB_MIB_ifInBroadcastPkts] = 1,
		[RTL8365MB_MIB_dot3InPauseFrames] = 1,
		[RTL8365MB_MIB_dot3StatsSingleCollisionFrames] = 1,
		[RTL8365MB_MIB_dot3StatsMultipleCollisionFrames] = 1,
		[RTL8365MB_MIB_dot3StatsFCSErrors] = 1,
		[RTL8365MB_MIB_dot3StatsDeferredTransmissions] = 1,
		[RTL8365MB_MIB_dot3StatsLateCollisions] = 1,
		[RTL8365MB_MIB_dot3StatsExcessiveCollisions] = 1,

	};
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb *mb;
	int ret;
	int i;

	mb = priv->chip_data;

	mutex_lock(&mb->mib_lock);
	for (i = 0; i < RTL8365MB_MIB_END; i++) {
		struct rtl8365mb_mib_counter *mib = &rtl8365mb_mib_counters[i];

		/* Only fetch required MIB counters (marked = 1 above) */
		if (!cnt[i])
			continue;

		ret = rtl8365mb_mib_counter_read(priv, port, mib->offset,
						 mib->length, &cnt[i]);
		if (ret)
			break;
	}
	mutex_unlock(&mb->mib_lock);

	/* The RTL8365MB-VC exposes MIB objects, which we have to translate into
	 * IEEE 802.3 Managed Objects. This is not always completely faithful,
	 * but we try out best. See RFC 3635 for a detailed treatment of the
	 * subject.
	 */

	mac_stats->FramesTransmittedOK = cnt[RTL8365MB_MIB_ifOutUcastPkts] +
					 cnt[RTL8365MB_MIB_ifOutMulticastPkts] +
					 cnt[RTL8365MB_MIB_ifOutBroadcastPkts] +
					 cnt[RTL8365MB_MIB_dot3OutPauseFrames] -
					 cnt[RTL8365MB_MIB_ifOutDiscards];
	mac_stats->SingleCollisionFrames =
		cnt[RTL8365MB_MIB_dot3StatsSingleCollisionFrames];
	mac_stats->MultipleCollisionFrames =
		cnt[RTL8365MB_MIB_dot3StatsMultipleCollisionFrames];
	mac_stats->FramesReceivedOK = cnt[RTL8365MB_MIB_ifInUcastPkts] +
				      cnt[RTL8365MB_MIB_ifInMulticastPkts] +
				      cnt[RTL8365MB_MIB_ifInBroadcastPkts] +
				      cnt[RTL8365MB_MIB_dot3InPauseFrames];
	mac_stats->FrameCheckSequenceErrors =
		cnt[RTL8365MB_MIB_dot3StatsFCSErrors];
	mac_stats->OctetsTransmittedOK = cnt[RTL8365MB_MIB_ifOutOctets] -
					 18 * mac_stats->FramesTransmittedOK;
	mac_stats->FramesWithDeferredXmissions =
		cnt[RTL8365MB_MIB_dot3StatsDeferredTransmissions];
	mac_stats->LateCollisions = cnt[RTL8365MB_MIB_dot3StatsLateCollisions];
	mac_stats->FramesAbortedDueToXSColls =
		cnt[RTL8365MB_MIB_dot3StatsExcessiveCollisions];
	mac_stats->OctetsReceivedOK = cnt[RTL8365MB_MIB_ifInOctets] -
				      18 * mac_stats->FramesReceivedOK;
	mac_stats->MulticastFramesXmittedOK =
		cnt[RTL8365MB_MIB_ifOutMulticastPkts];
	mac_stats->BroadcastFramesXmittedOK =
		cnt[RTL8365MB_MIB_ifOutBroadcastPkts];
	mac_stats->MulticastFramesReceivedOK =
		cnt[RTL8365MB_MIB_ifInMulticastPkts];
	mac_stats->BroadcastFramesReceivedOK =
		cnt[RTL8365MB_MIB_ifInBroadcastPkts];
}

static void rtl8365mb_get_ctrl_stats(struct dsa_switch *ds, int port,
				     struct ethtool_eth_ctrl_stats *ctrl_stats)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_mib_counter *mib;
	struct rtl8365mb *mb;

	mb = priv->chip_data;
	mib = &rtl8365mb_mib_counters[RTL8365MB_MIB_dot3ControlInUnknownOpcodes];

	mutex_lock(&mb->mib_lock);
	rtl8365mb_mib_counter_read(priv, port, mib->offset, mib->length,
				   &ctrl_stats->UnsupportedOpcodesReceived);
	mutex_unlock(&mb->mib_lock);
}

static void rtl8365mb_stats_update(struct realtek_priv *priv, int port)
{
	u64 cnt[RTL8365MB_MIB_END] = {
		[RTL8365MB_MIB_ifOutOctets] = 1,
		[RTL8365MB_MIB_ifOutUcastPkts] = 1,
		[RTL8365MB_MIB_ifOutMulticastPkts] = 1,
		[RTL8365MB_MIB_ifOutBroadcastPkts] = 1,
		[RTL8365MB_MIB_ifOutDiscards] = 1,
		[RTL8365MB_MIB_ifInOctets] = 1,
		[RTL8365MB_MIB_ifInUcastPkts] = 1,
		[RTL8365MB_MIB_ifInMulticastPkts] = 1,
		[RTL8365MB_MIB_ifInBroadcastPkts] = 1,
		[RTL8365MB_MIB_etherStatsDropEvents] = 1,
		[RTL8365MB_MIB_etherStatsCollisions] = 1,
		[RTL8365MB_MIB_etherStatsFragments] = 1,
		[RTL8365MB_MIB_etherStatsJabbers] = 1,
		[RTL8365MB_MIB_dot3StatsFCSErrors] = 1,
		[RTL8365MB_MIB_dot3StatsLateCollisions] = 1,
	};
	struct rtl8365mb *mb = priv->chip_data;
	struct rtnl_link_stats64 *stats;
	int ret;
	int i;

	stats = &mb->ports[port].stats;

	mutex_lock(&mb->mib_lock);
	for (i = 0; i < RTL8365MB_MIB_END; i++) {
		struct rtl8365mb_mib_counter *c = &rtl8365mb_mib_counters[i];

		/* Only fetch required MIB counters (marked = 1 above) */
		if (!cnt[i])
			continue;

		ret = rtl8365mb_mib_counter_read(priv, port, c->offset,
						 c->length, &cnt[i]);
		if (ret)
			break;
	}
	mutex_unlock(&mb->mib_lock);

	/* Don't update statistics if there was an error reading the counters */
	if (ret)
		return;

	spin_lock(&mb->ports[port].stats_lock);

	stats->rx_packets = cnt[RTL8365MB_MIB_ifInUcastPkts] +
			    cnt[RTL8365MB_MIB_ifInMulticastPkts] +
			    cnt[RTL8365MB_MIB_ifInBroadcastPkts] -
			    cnt[RTL8365MB_MIB_ifOutDiscards];

	stats->tx_packets = cnt[RTL8365MB_MIB_ifOutUcastPkts] +
			    cnt[RTL8365MB_MIB_ifOutMulticastPkts] +
			    cnt[RTL8365MB_MIB_ifOutBroadcastPkts];

	/* if{In,Out}Octets includes FCS - remove it */
	stats->rx_bytes = cnt[RTL8365MB_MIB_ifInOctets] - 4 * stats->rx_packets;
	stats->tx_bytes =
		cnt[RTL8365MB_MIB_ifOutOctets] - 4 * stats->tx_packets;

	stats->rx_dropped = cnt[RTL8365MB_MIB_etherStatsDropEvents];
	stats->tx_dropped = cnt[RTL8365MB_MIB_ifOutDiscards];

	stats->multicast = cnt[RTL8365MB_MIB_ifInMulticastPkts];
	stats->collisions = cnt[RTL8365MB_MIB_etherStatsCollisions];

	stats->rx_length_errors = cnt[RTL8365MB_MIB_etherStatsFragments] +
				  cnt[RTL8365MB_MIB_etherStatsJabbers];
	stats->rx_crc_errors = cnt[RTL8365MB_MIB_dot3StatsFCSErrors];
	stats->rx_errors = stats->rx_length_errors + stats->rx_crc_errors;

	stats->tx_aborted_errors = cnt[RTL8365MB_MIB_ifOutDiscards];
	stats->tx_window_errors = cnt[RTL8365MB_MIB_dot3StatsLateCollisions];
	stats->tx_errors = stats->tx_aborted_errors + stats->tx_window_errors;

	spin_unlock(&mb->ports[port].stats_lock);
}

static u64 rtl8367d_rd05_last_p7_fcs;
static bool rtl8367d_rd05_p7_fcs_init;
static u32 rtl8367d_rd05_last_p0_crc;
static bool rtl8367d_rd05_p0_crc_init;
static unsigned int rtl8367d_rd05_poll_ticks;
static unsigned long rtl8367d_rd05_last_heal_jiffies;
typedef u32 (*rtl8367d_rd05_get_p0_crc_fn_t)(void);
typedef void (*rtl8367d_rd05_p0_resync_fn_t)(void);
static rtl8367d_rd05_get_p0_crc_fn_t rtl8367d_rd05_get_p0_crc_fn;
static rtl8367d_rd05_p0_resync_fn_t rtl8367d_rd05_p0_resync_fn;
int rtl8367d_rd05_ext1_verify_and_heal(const char *reason,
				       bool force_relatch_first);

static void rtl8365mb_stats_poll(struct work_struct *work)
{
	struct rtl8365mb_port *p = container_of(to_delayed_work(work),
						struct rtl8365mb_port,
						mib_work);
	struct realtek_priv *priv = p->priv;
	struct rtl8365mb *mb = priv->chip_data;

	rtl8365mb_stats_update(priv, p->index);

	/* RD05 bidirectional runtime RGMII health monitor on CPU port 7 (EXT1):
	 * Watches BOTH directions:
	 *  - SoC P0 TX -> RTL8367D EXT1 RX: p07 dot3StatsFCSErrors + 15s active 1420B probe
	 *  - RTL8367D EXT1 TX -> SoC P0 RX: SoC SwitchCore P0 CRCAlignErr (0x114c)
	 *  - EXT1 sync FIFO status (0x13f7)
	 */
	if (p->index == 7 && mb && mb->chip_info->rtl8367d &&
	    of_machine_is_compatible("xiaomi,r4-rd05")) {
		rtl8367d_rd05_get_p0_crc_fn_t get_p0_crc =
			READ_ONCE(rtl8367d_rd05_get_p0_crc_fn);
		u64 cur_fcs, fcs_delta = 0;
		u32 cur_p0_crc = 0, p0_crc_delta = 0, sync = 0;
		bool sync_err = false;

		spin_lock(&p->stats_lock);
		cur_fcs = p->stats.rx_crc_errors;
		spin_unlock(&p->stats_lock);

		if (get_p0_crc) {
			cur_p0_crc = get_p0_crc();
			if (!rtl8367d_rd05_p0_crc_init) {
				rtl8367d_rd05_last_p0_crc = cur_p0_crc;
				rtl8367d_rd05_p0_crc_init = true;
			} else {
				p0_crc_delta = cur_p0_crc - rtl8367d_rd05_last_p0_crc;
			}
		}

		if (!regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &sync))
			sync_err = FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK, sync) ||
				   FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK, sync);

		if (!rtl8367d_rd05_p7_fcs_init) {
			rtl8367d_rd05_last_p7_fcs = cur_fcs;
			rtl8367d_rd05_p7_fcs_init = true;
		} else {
			if (cur_fcs >= rtl8367d_rd05_last_p7_fcs)
				fcs_delta = cur_fcs - rtl8367d_rd05_last_p7_fcs;
			if ((fcs_delta >= 1 || p0_crc_delta >= 1 || sync_err) &&
			    time_after(jiffies, rtl8367d_rd05_last_heal_jiffies + 5 * HZ)) {
				rtl8367d_rd05_last_heal_jiffies = jiffies;
				dev_warn(priv->dev,
					 "RD05 EXT1 RGMII runtime error (p7_fcs+=%llu p0_crc+=%u sync=0x%04x), auto-healing\n",
					 (unsigned long long)fcs_delta, p0_crc_delta, sync);
				rtl8367d_rd05_ext1_verify_and_heal("runtime-watchdog", true);
			} else {
				if (cur_fcs < rtl8367d_rd05_last_p7_fcs)
					rtl8367d_rd05_last_p7_fcs = cur_fcs;
				/* Periodic 15-second active 1420B probe catches silent slips even when idle */
				if (++rtl8367d_rd05_poll_ticks >= 5) {
					rtl8367d_rd05_poll_ticks = 0;
					rtl8367d_rd05_ext1_verify_and_heal("periodic-probe", false);
				}
			}
		}
	}

	schedule_delayed_work(&p->mib_work, RTL8365MB_STATS_INTERVAL_JIFFIES);
}

static void rtl8365mb_get_stats64(struct dsa_switch *ds, int port,
				  struct rtnl_link_stats64 *s)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_port *p;
	struct rtl8365mb *mb;

	mb = priv->chip_data;
	p = &mb->ports[port];

	spin_lock(&p->stats_lock);
	memcpy(s, &p->stats, sizeof(*s));
	spin_unlock(&p->stats_lock);
}

static void rtl8365mb_stats_setup(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	int i;

	/* Per-chip global mutex to protect MIB counter access, since doing
	 * so requires accessing a series of registers in a particular order.
	 */
	mutex_init(&mb->mib_lock);

	for (i = 0; i < priv->num_ports; i++) {
		struct rtl8365mb_port *p = &mb->ports[i];

		if (dsa_is_unused_port(priv->ds, i))
			continue;

		/* Per-port spinlock to protect the stats64 data */
		spin_lock_init(&p->stats_lock);

		/* This work polls the MIB counters and keeps the stats64 data
		 * up-to-date.
		 */
		INIT_DELAYED_WORK(&p->mib_work, rtl8365mb_stats_poll);
	}
}

static void rtl8365mb_stats_teardown(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	int i;

	for (i = 0; i < priv->num_ports; i++) {
		struct rtl8365mb_port *p = &mb->ports[i];

		if (dsa_is_unused_port(priv->ds, i))
			continue;

		cancel_delayed_work_sync(&p->mib_work);
	}
}

static int rtl8365mb_get_and_clear_status_reg(struct realtek_priv *priv, u32 reg,
					      u32 *val)
{
	int ret;

	ret = regmap_read(priv->map, reg, val);
	if (ret)
		return ret;

	return regmap_write(priv->map, reg, *val);
}

static irqreturn_t rtl8365mb_irq(int irq, void *data)
{
	struct realtek_priv *priv = data;
	unsigned long line_changes = 0;
	u32 stat;
	int line;
	int ret;

	ret = rtl8365mb_get_and_clear_status_reg(priv, RTL8365MB_INTR_STATUS_REG,
						 &stat);
	if (ret)
		goto out_error;

	if (stat & RTL8365MB_INTR_LINK_CHANGE_MASK) {
		u32 linkdown_ind;
		u32 linkup_ind;
		u32 val;

		ret = rtl8365mb_get_and_clear_status_reg(
			priv, RTL8365MB_PORT_LINKUP_IND_REG, &val);
		if (ret)
			goto out_error;

		linkup_ind = FIELD_GET(RTL8365MB_PORT_LINKUP_IND_MASK, val);

		ret = rtl8365mb_get_and_clear_status_reg(
			priv, RTL8365MB_PORT_LINKDOWN_IND_REG, &val);
		if (ret)
			goto out_error;

		linkdown_ind = FIELD_GET(RTL8365MB_PORT_LINKDOWN_IND_MASK, val);

		line_changes = linkup_ind | linkdown_ind;
	}

	if (!line_changes)
		goto out_none;

	for_each_set_bit(line, &line_changes, priv->num_ports) {
		int child_irq = irq_find_mapping(priv->irqdomain, line);

		handle_nested_irq(child_irq);
	}

	return IRQ_HANDLED;

out_error:
	dev_err(priv->dev, "failed to read interrupt status: %d\n", ret);

out_none:
	return IRQ_NONE;
}

static struct irq_chip rtl8365mb_irq_chip = {
	.name = "rtl8365mb",
	/* The hardware doesn't support masking IRQs on a per-port basis */
};

static int rtl8365mb_irq_map(struct irq_domain *domain, unsigned int irq,
			     irq_hw_number_t hwirq)
{
	irq_set_chip_data(irq, domain->host_data);
	irq_set_chip_and_handler(irq, &rtl8365mb_irq_chip, handle_simple_irq);
	irq_set_nested_thread(irq, 1);
	irq_set_noprobe(irq);

	return 0;
}

static void rtl8365mb_irq_unmap(struct irq_domain *d, unsigned int irq)
{
	irq_set_nested_thread(irq, 0);
	irq_set_chip_and_handler(irq, NULL, NULL);
	irq_set_chip_data(irq, NULL);
}

static const struct irq_domain_ops rtl8365mb_irqdomain_ops = {
	.map = rtl8365mb_irq_map,
	.unmap = rtl8365mb_irq_unmap,
	.xlate = irq_domain_xlate_onecell,
};

static int rtl8365mb_set_irq_enable(struct realtek_priv *priv, bool enable)
{
	return regmap_update_bits(priv->map, RTL8365MB_INTR_CTRL_REG,
				  RTL8365MB_INTR_LINK_CHANGE_MASK,
				  FIELD_PREP(RTL8365MB_INTR_LINK_CHANGE_MASK,
					     enable ? 1 : 0));
}

static int rtl8365mb_irq_enable(struct realtek_priv *priv)
{
	return rtl8365mb_set_irq_enable(priv, true);
}

static int rtl8365mb_irq_disable(struct realtek_priv *priv)
{
	return rtl8365mb_set_irq_enable(priv, false);
}

static int rtl8365mb_irq_setup(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct device_node *intc;
	u32 irq_trig;
	int virq;
	int irq;
	u32 val;
	int ret;
	int i;

	intc = of_get_child_by_name(priv->dev->of_node, "interrupt-controller");
	if (!intc) {
		dev_err(priv->dev, "missing child interrupt-controller node\n");
		return -EINVAL;
	}

	/* rtl8365mb IRQs cascade off this one */
	irq = of_irq_get(intc, 0);
	if (irq <= 0) {
		if (irq != -EPROBE_DEFER)
			dev_err(priv->dev, "failed to get parent irq: %d\n",
				irq);
		ret = irq ? irq : -EINVAL;
		goto out_put_node;
	}

	priv->irqdomain = irq_domain_add_linear(intc, priv->num_ports,
						&rtl8365mb_irqdomain_ops, priv);
	if (!priv->irqdomain) {
		dev_err(priv->dev, "failed to add irq domain\n");
		ret = -ENOMEM;
		goto out_put_node;
	}

	for (i = 0; i < priv->num_ports; i++) {
		virq = irq_create_mapping(priv->irqdomain, i);
		if (!virq) {
			dev_err(priv->dev,
				"failed to create irq domain mapping\n");
			ret = -EINVAL;
			goto out_remove_irqdomain;
		}

		irq_set_parent(virq, irq);
	}

	/* Configure chip interrupt signal polarity */
	irq_trig = irqd_get_trigger_type(irq_get_irq_data(irq));
	switch (irq_trig) {
	case IRQF_TRIGGER_RISING:
	case IRQF_TRIGGER_HIGH:
		val = RTL8365MB_INTR_POLARITY_HIGH;
		break;
	case IRQF_TRIGGER_FALLING:
	case IRQF_TRIGGER_LOW:
		val = RTL8365MB_INTR_POLARITY_LOW;
		break;
	default:
		dev_err(priv->dev, "unsupported irq trigger type %u\n",
			irq_trig);
		ret = -EINVAL;
		goto out_remove_irqdomain;
	}

	ret = regmap_update_bits(priv->map, RTL8365MB_INTR_POLARITY_REG,
				 RTL8365MB_INTR_POLARITY_MASK,
				 FIELD_PREP(RTL8365MB_INTR_POLARITY_MASK, val));
	if (ret)
		goto out_remove_irqdomain;

	/* Disable the interrupt in case the chip has it enabled on reset */
	ret = rtl8365mb_irq_disable(priv);
	if (ret)
		goto out_remove_irqdomain;

	/* Clear the interrupt status register */
	ret = regmap_write(priv->map, RTL8365MB_INTR_STATUS_REG,
			   RTL8365MB_INTR_ALL_MASK);
	if (ret)
		goto out_remove_irqdomain;

	ret = request_threaded_irq(irq, NULL, rtl8365mb_irq, IRQF_ONESHOT,
				   "rtl8365mb", priv);
	if (ret) {
		dev_err(priv->dev, "failed to request irq: %d\n", ret);
		goto out_remove_irqdomain;
	}

	/* Store the irq so that we know to free it during teardown */
	mb->irq = irq;

	ret = rtl8365mb_irq_enable(priv);
	if (ret)
		goto out_free_irq;

	of_node_put(intc);

	return 0;

out_free_irq:
	free_irq(mb->irq, priv);
	mb->irq = 0;

out_remove_irqdomain:
	for (i = 0; i < priv->num_ports; i++) {
		virq = irq_find_mapping(priv->irqdomain, i);
		irq_dispose_mapping(virq);
	}

	irq_domain_remove(priv->irqdomain);
	priv->irqdomain = NULL;

out_put_node:
	of_node_put(intc);

	return ret;
}

static void rtl8365mb_irq_teardown(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	int virq;
	int i;

	if (mb->irq) {
		free_irq(mb->irq, priv);
		mb->irq = 0;
	}

	if (priv->irqdomain) {
		for (i = 0; i < priv->num_ports; i++) {
			virq = irq_find_mapping(priv->irqdomain, i);
			irq_dispose_mapping(virq);
		}

		irq_domain_remove(priv->irqdomain);
		priv->irqdomain = NULL;
	}
}

static int rtl8365mb_cpu_config(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_cpu *cpu = &mb->cpu;
	u32 val;
	int ret;

	ret = regmap_update_bits(priv->map, RTL8365MB_CPU_PORT_MASK_REG,
				 RTL8365MB_CPU_PORT_MASK_MASK,
				 FIELD_PREP(RTL8365MB_CPU_PORT_MASK_MASK,
					    cpu->mask));
	if (ret)
		return ret;

	val = FIELD_PREP(RTL8365MB_CPU_CTRL_EN_MASK, cpu->enable ? 1 : 0) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_INSERTMODE_MASK, cpu->insert) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_TAG_POSITION_MASK, cpu->position) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_RXBYTECOUNT_MASK, cpu->rx_length) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_TAG_FORMAT_MASK, cpu->format) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_TRAP_PORT_MASK, cpu->trap_port & 0x7) |
	      FIELD_PREP(RTL8365MB_CPU_CTRL_TRAP_PORT_EXT_MASK,
			 cpu->trap_port >> 3 & 0x1);
	ret = regmap_write(priv->map, RTL8365MB_CPU_CTRL_REG, val);
	if (ret)
		return ret;

	return 0;
}

static int rtl8365mb_change_tag_protocol(struct dsa_switch *ds,
					 enum dsa_tag_protocol proto)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_cpu *cpu;
	struct rtl8365mb *mb;

	mb = priv->chip_data;
	cpu = &mb->cpu;

	switch (proto) {
	case DSA_TAG_PROTO_RTL4_9:
		cpu->format = RTL8365MB_CPU_FORMAT_4BYTES;
		cpu->position = RTL8365MB_CPU_POS_AFTER_SA;
		break;

	case DSA_TAG_PROTO_RTL8_4:
		cpu->format = RTL8365MB_CPU_FORMAT_8BYTES;
		cpu->position = RTL8365MB_CPU_POS_AFTER_SA;
		break;
	case DSA_TAG_PROTO_RTL8_4T:
		cpu->format = RTL8365MB_CPU_FORMAT_8BYTES;
		cpu->position = RTL8365MB_CPU_POS_BEFORE_CRC;
		break;
	/* The switch also supports a 4-byte format, similar to rtl4a but with
	 * the same 0x04 8-bit version and probably 8-bit port source/dest.
	 * There is no public doc about it. Not supported yet and it will probably
	 * never be.
	 */
	default:
		return -EPROTONOSUPPORT;
	}

	return rtl8365mb_cpu_config(priv);
}

static bool rtl8365mb_is_sdk_8367c_common(struct rtl8365mb *mb)
{
	switch (mb->detected_chip_id) {
	case 0x0276:
	case 0x0597:
	case 0x6367:
		return true;
	default:
		return false;
	}
}

static bool rtl8365mb_is_sdk_836x_sparse(struct rtl8365mb *mb)
{
	return mb->detected_chip_id == 0x0801 ||
	       mb->detected_chip_id == 0x6511;
}

static int rtl8365mb_sdk_8367c_common_init(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	static const struct rtl8365mb_jam_tbl_entry tail[] = {
		{ 0x13eb, 0x15bb },
		{ 0x1303, 0x06d6 },
		{ 0x1304, 0x0700 },
		{ 0x13e2, 0x003f },
		{ 0x13f9, 0x0090 },
		{ 0x121e, 0x03ca },
		{ 0x1233, 0x0352 },
		{ 0x1237, 0x00a0 },
		{ 0x123a, 0x0030 },
		{ 0x1239, 0x0084 },
		{ 0x0301, 0x1000 },
		{ 0x1349, 0x001f },
	};
	u16 data;
	int port;
	int ret;
	unsigned int i;

	/* Exact _rtk_switch_init_8367c() UTP loop. */
	for (port = 0; port <= 4; port++) {
		ret = regmap_update_bits(priv->map, 0x0018 + 0x20 * port,
					 0x0f00, 0x0f00);
		if (ret)
			return ret;

		ret = rtl8365mb_phy_ocp_read(priv, port, 0xa428, &data);
		if (ret)
			return ret;
		data &= ~0x0200;
		ret = rtl8365mb_phy_ocp_write(priv, port, 0xa428, data);
		if (ret)
			return ret;

		if ((mb->detected_chip_ver & 0x00f0) == 0x00a0) {
			ret = rtl8365mb_phy_ocp_read(priv, port, 0xa5d0, &data);
			if (ret)
				return ret;
			data |= 0x0006;
			ret = rtl8365mb_phy_ocp_write(priv, port, 0xa5d0,
						      data);
			if (ret)
				return ret;
		}
	}

	for (i = 0; i < ARRAY_SIZE(tail); i++) {
		ret = regmap_write(priv->map, tail[i].reg, tail[i].val);
		if (ret)
			return ret;
	}

	ret = regmap_update_bits(priv->map, 0x18e0, BIT(0), 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(priv->map, 0x122b, BIT(14), BIT(14));
	if (ret)
		return ret;

	return regmap_update_bits(priv->map, 0x1305, 0xc000, 0xc000);
}

static int rtl8365mb_sdk_836x_sparse_init(struct realtek_priv *priv)
{
	int ret;

	/* Exact _rtk_switch_init_8364b/_8363sc_vb sequence. */
	ret = rtl8365mb_phy_ocp_write(priv, 1, 0xa5d0, 0x0006);
	if (ret)
		return ret;
	ret = rtl8365mb_phy_ocp_write(priv, 3, 0xa5d0, 0x0006);
	if (ret)
		return ret;
	ret = regmap_update_bits(priv->map, 0x0038, 0x0300, 0x0300);
	if (ret)
		return ret;

	return regmap_update_bits(priv->map, 0x0078, 0x0300, 0x0300);
}

/* MW5 OEM Linux 3.10.90 RTL83XX_init(), 0x801d8ca0..0x801d8cfc.
 * The recovered calls go through rtl8367c_setAsicReg -> smi_write.
 * These are external switch page thresholds, not RTL8197F switchCore values.
 * Apply only to the MW5 silicon identity verified in the supplied live log.
 */
static int rtl8365mb_mw5_oem_flowctrl_init(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	static const struct rtl8365mb_jam_tbl_entry thresholds[] = {
		{ 0x121f, 0x01d0 }, /* system ON */
		{ 0x1220, 0x01ac }, /* system OFF */
		{ 0x1221, 0x019e }, /* shared ON */
		{ 0x1222, 0x017a }, /* shared OFF */
		{ 0x1223, 0x01d0 }, /* FCOFF system ON */
		{ 0x1224, 0x01ac }, /* FCOFF system OFF */
		{ 0x1225, 0x019e }, /* FCOFF shared ON */
		{ 0x1226, 0x017a }, /* FCOFF shared OFF */
	};
	unsigned int i;
	int ret;

	if (!of_property_read_bool(priv->dev->of_node,
				   "realtek,rtl8197f-mw5-oem-init") ||
	    mb->detected_chip_id != 0x6367 || mb->detected_chip_ver != 0x0060)
		return 0;

	for (i = 0; i < ARRAY_SIZE(thresholds); i++) {
		ret = regmap_write(priv->map, thresholds[i].reg, thresholds[i].val);
		if (ret)
			return ret;
	}

	dev_info(priv->dev, "restored MW5 OEM external flow-control thresholds (6367/0060)\n");
	return 0;
}

static int rtl8365mb_mw5_board_init(struct realtek_priv *priv)
{
	static const struct rtl8365mb_jam_tbl_entry mw5[] = {
		{ 0x13c3, 0x0000 },
		{ 0x13c4, 0x0000 },
		{ 0x1d53, 0x0001 },
		{ 0x1d55, 0x000f },
		{ 0x1d54, 0x05fa },
		{ 0x1d52, 0x2473 },
		{ 0x1d5a, 0x0001 },
		{ 0x1d5c, 0x000f },
		{ 0x1d5b, 0x05fa },
		{ 0x1d59, 0x2473 },
	};
	int ret;
	unsigned int i;

	/* Preserve the OEM order: RGMII setting, thresholds, then SSC. */
	ret = regmap_write(priv->map, 0x1b03, 0x0936);
	if (ret)
		return ret;
	ret = rtl8365mb_mw5_oem_flowctrl_init(priv);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(mw5); i++) {
		ret = regmap_write(priv->map, mw5[i].reg, mw5[i].val);
		if (ret)
			return ret;
	}

	dev_info(priv->dev,
		 "applied Tenda MW5 verified board/SSC sequence\n");
	return 0;
}

static int rtl8365mb_sdk_post_jam_init(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	int ret = 0;

	if (rtl8365mb_is_sdk_8367c_common(mb))
		ret = rtl8365mb_sdk_8367c_common_init(priv);
	else if (rtl8365mb_is_sdk_836x_sparse(mb)) {
		dev_warn(priv->dev,
			 "RTL8363NB class: exact cold-start jam table unavailable; applying SDK sparse sequence only\n");
		ret = rtl8365mb_sdk_836x_sparse_init(priv);
	}
	if (ret)
		return ret;

	if (of_property_read_bool(priv->dev->of_node,
				  "realtek,rtl8197f-mw5-oem-init"))
		return rtl8365mb_mw5_board_init(priv);

	return 0;
}

static int rtl8365mb_switch_init(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	const struct rtl8365mb_chip_info *ci;
	int ret;
	int i;

	ci = mb->chip_info;

	/* The RTL8367D GPL DAL switch_init() is empty. The RTL8365MB/RTL8367C
	 * jam tables are not register-compatible with RTL8367D, so keep DSA setup
	 * deterministic and do not run the MB common jam on this chip.
	 */
	if (ci->rtl8367d)
		return 0;

	/* Do any chip-specific init jam before getting to the common stuff */
	if (ci->jam_table) {
		for (i = 0; i < ci->jam_size; i++) {
			ret = regmap_write(priv->map, ci->jam_table[i].reg,
					   ci->jam_table[i].val);
			if (ret)
				return ret;
		}
	}

	/* Common init jam */
	for (i = 0; i < ARRAY_SIZE(rtl8365mb_init_jam_common); i++) {
		ret = regmap_write(priv->map, rtl8365mb_init_jam_common[i].reg,
				   rtl8365mb_init_jam_common[i].val);
		if (ret)
			return ret;
	}

	ret = rtl8365mb_sdk_post_jam_init(priv);
	if (ret) {
		dev_err(priv->dev, "SDK-family post-init failed: %d\n", ret);
		return ret;
	}

	return 0;
}

static DEFINE_MUTEX(rtl8367d_rd05_runtime_lock);
static struct realtek_priv *rtl8367d_rd05_runtime_priv;
static int rtl8367d_rd05_portmap_mode = 1;
static int rtl8367d_rd05_extcpu_mode;
static int rtl8367d_rd05_ingress_cpu_mode;
static u32 rtl8367d_rd05_base_cpu_mask;
static u32 rtl8367d_rd05_base_trap_port = RTL8365MB_MAX_NUM_PORTS;

static const char *rtl8367d_rd05_portmap_mode_name(int mode)
{
	switch (mode) {
	case 0:
		return "broad-split-flood";
	case 1:
		return "broad-full-flood";
	case 2:
		return "all-open-phy0-7";
	case 3:
		return "focus-utp0";
	case 4:
		return "focus-utp1";
	case 5:
		return "focus-utp2";
	case 6:
		return "focus-utp3";
	case 7:
		return "focus-utp4";
	case 8:
		return "stock-l2-vid8-vid9";
	default:
		return "unknown";
	}
}

static const char *rtl8367d_rd05_extcpu_mode_name(int mode)
{
	switch (mode) {
	case 0:
		return "sdk-toall-after-sa-8b-rx64-ssc-rx5";
	case 1:
		return "tonone-after-sa-8b-rx64-delay0";
	case 2:
		return "totrap-after-sa-8b-rx64-delay0";
	case 3:
		return "toall-before-crc-8b-rx64-delay0";
	case 4:
		return "toall-after-sa-4b-rx64-delay0";
	case 5:
		return "toall-after-sa-8b-rx72-delay0";
	case 6:
		return "toall-after-sa-8b-rx64-delay1";
	case 7:
		return "toall-after-sa-8b-rx64-delay3";
	case 8:
		return "toall-after-sa-8b-rx64-delay5";
	case 9:
		return "toall-after-sa-8b-rx64-delay7";
	case 10:
		return "sdk-toall-rx5-cpu7";
	case 11:
		return "sdk-none-rx5-cpu7";
	case 12:
		return "sdk-trap-rx5-cpu7";
	case 13:
		return "sdk-none-rx5-4b-cpu7";
	case 14:
		return "sdk-none-rx5-cpumask6";
	case 15:
		return "sdk-none-rx5-cpumask7";
	case 16:
		return "sdk-toall-rx5-cpumask6";
	case 17:
		return "sdk-toall-rx5-cpumask7";
	default:
		return "unknown";
	}
}

static const char *rtl8367d_rd05_ingress_cpu_mode_name(int mode)
{
	switch (mode) {
	case 0:
		return "off";
	case 1:
		return "mirror-utp1-rx-cpu7";
	case 2:
		return "mirror-utp1-rx-cpu7-leaky";
	case 3:
		return "mirror-utp1-rx-cpu6-leaky";
	case 4:
		return "force-flood-cpu";
	case 5:
		return "force-utp1-cpu-only";
	case 6:
		return "mirror-all-users-rx-cpu7-leaky";
	case 7:
		return "mirror-utp1-rxtx-cpu7-leaky";
	default:
		return "unknown";
	}
}

static void rtl8367d_rd05_extcpu_apply(struct rtl8365mb_cpu *cpu, int mode,
				       u32 *tx_delay, u32 *rx_delay)
{
	/* Always reconstruct from the DSA-discovered CPU base before applying a
	 * diagnostic mode.  Some v27 rows intentionally program CPU mask/trap port
	 * 6; without this reset, later rows would inherit that hypothesis.
	 */
	if (!rtl8367d_rd05_base_cpu_mask)
		rtl8367d_rd05_base_cpu_mask = cpu->mask ? cpu->mask : BIT(7);
	if (rtl8367d_rd05_base_trap_port == RTL8365MB_MAX_NUM_PORTS)
		rtl8367d_rd05_base_trap_port = cpu->trap_port;

	cpu->mask = rtl8367d_rd05_base_cpu_mask;
	cpu->trap_port = rtl8367d_rd05_base_trap_port;
	cpu->enable = true;
	cpu->insert = RTL8365MB_CPU_INSERT_TO_ALL;
	cpu->position = RTL8365MB_CPU_POS_AFTER_SA;
	cpu->rx_length = RTL8365MB_CPU_RXLEN_64BYTES;
	cpu->format = RTL8365MB_CPU_FORMAT_8BYTES;
	*tx_delay = min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_tx_delay), 1);
	*rx_delay = min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_rx_delay), 7);

	switch (mode) {
	case 1:
		cpu->insert = RTL8365MB_CPU_INSERT_TO_NONE;
		*rx_delay = 0;
		break;
	case 2:
		cpu->insert = RTL8365MB_CPU_INSERT_TO_TRAPPING;
		*rx_delay = 0;
		break;
	case 3:
		/* Stock-compatible tail tag.  Keep the stock EXT1 RGMII RX
		 * delay tap (5) instead of forcing 0: tap 0 is outside the
		 * vendor timing point and makes the P0<->EXT1 phase latch
		 * marginal on RD05.
		 */
		cpu->position = RTL8365MB_CPU_POS_BEFORE_CRC;
		break;
	case 4:
		cpu->format = RTL8365MB_CPU_FORMAT_4BYTES;
		*rx_delay = 0;
		break;
	case 5:
		cpu->rx_length = RTL8365MB_CPU_RXLEN_72BYTES;
		*rx_delay = 0;
		break;
	case 6:
		*rx_delay = 1;
		break;
	case 7:
		*rx_delay = 3;
		break;
	case 8:
		*rx_delay = 5;
		break;
	case 9:
		*rx_delay = 7;
		break;
	case 10:
		/* SDK-relevant 8197F/8367 compatibility case: TO_ALL with
		 * RGMII txDelay=0/rxDelay=5 on the default CPU port.
		 */
		*rx_delay = 5;
		break;
	case 11:
		/* Seen in Realtek SDK board code for RTL8197F host links. */
		cpu->insert = RTL8365MB_CPU_INSERT_TO_NONE;
		*rx_delay = 5;
		break;
	case 12:
		cpu->insert = RTL8365MB_CPU_INSERT_TO_TRAPPING;
		*rx_delay = 5;
		break;
	case 13:
		cpu->insert = RTL8365MB_CPU_INSERT_TO_NONE;
		cpu->format = RTL8365MB_CPU_FORMAT_4BYTES;
		*rx_delay = 5;
		break;
	case 14:
		cpu->mask = BIT(6);
		cpu->trap_port = 6;
		cpu->insert = RTL8365MB_CPU_INSERT_TO_NONE;
		*rx_delay = 5;
		break;
	case 15:
		cpu->mask = BIT(7);
		cpu->trap_port = 7;
		cpu->insert = RTL8365MB_CPU_INSERT_TO_NONE;
		*rx_delay = 5;
		break;
	case 16:
		cpu->mask = BIT(6);
		cpu->trap_port = 6;
		*rx_delay = 5;
		break;
	case 17:
		cpu->mask = BIT(7);
		cpu->trap_port = 7;
		*rx_delay = 5;
		break;
	default:
		break;
	}
}

static void rtl8367d_rd05_portmap_masks(u32 cpu_mask, u32 user_mask, int mode,
					u32 *vlan_mask, u32 *flood_mask,
					u32 *iso_mask, u32 *src_permit,
					int *focus_port)
{
	u32 wide = cpu_mask | user_mask;
	u32 focus;

	*focus_port = -1;
	*vlan_mask = wide & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
	*flood_mask = wide & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
	*iso_mask = wide & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
	*src_permit = RTL8365MB_RTL8367D_PHY_PORTS_MASK;

	switch (mode) {
	case 1:
		/* Re-test OEM-like full flooding with CPU still in VID9. */
		*flood_mask = wide & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	case 2:
		/* Open every physical bitmap bit the RTL8367D exposes. */
		*vlan_mask = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*iso_mask = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*src_permit = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	case 3 ... 7:
		*focus_port = mode - 3;
		focus = BIT(*focus_port);
		*vlan_mask = (cpu_mask | focus) & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*flood_mask = (cpu_mask | focus) & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*iso_mask = (cpu_mask | focus) & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	case 8:
		/* Stock L2 switch mode: VID 8 (WAN) and VID 9 (LAN) with stock port isolation */
		*vlan_mask = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*flood_mask = wide & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		*iso_mask = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	default:
		break;
	}
}

static int rtl8367d_cvlan_wait_ready(struct realtek_priv *priv)
{
	u32 val = 0;
	int i, ret;

	for (i = 0; i < 100; i++) {
		ret = regmap_read(priv->map, 0x0502, &val);
		if (ret)
			return ret;
		if (!(val & BIT(13)))
			return 0;
		udelay(10);
	}
	return 0;
}

static int rtl8367d_rd05_program_vid9(struct realtek_priv *priv, u32 member_mask)
{
	u32 mask = member_mask & RTL8365MB_RTL8367D_PHY_PORTS_MASK;
	int ret;
	int port;

	if (!mask)
		return 0;

	if (READ_ONCE(rtl8367d_rd05_portmap_mode) == 8) {
		static const u16 stock_vids[] = { 1, 2, 8, 9 };
		int v;

		for (v = 0; v < ARRAY_SIZE(stock_vids); v++) {
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA0_REG,
					   0x9f | (0x9f << 8));
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA1_REG, 0);
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_ADDR_REG,
					   stock_vids[v]);
			if (ret)
				return ret;
			/* Must use regmap_write (not regmap_update_bits): 0x0500
			 * retains 0x000b after the first command, so update_bits
			 * skips writes for all subsequent VIDs (2, 8, 9)!
			 */
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_CTRL_REG,
					   RTL8367D_TABLE_ACCESS_CVLAN_WRITE);
			if (ret)
				return ret;
			rtl8367d_cvlan_wait_ready(priv);
		}

		for (port = 0; port < 8; port++) {
			u32 pvid = 1;
			if (port == 0 || port == 1 || port == 3 || port == 4)
				pvid = 9;
			else if (port == 2)
				pvid = 8;

			ret = regmap_update_bits(priv->map,
						 RTL8367D_VLAN_PVID_CTRL_REG(port),
						 RTL8367D_VLAN_PVID_CTRL_MASK,
						 pvid);
			if (ret)
				return ret;

			ret = regmap_update_bits(priv->map,
						 RTL8365MB_MW5_PORT_MISC_CFG_REG(port),
						 RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK, 0);
			if (ret)
				return ret;
		}
	} else {
		/* RD05 HW-NAT experiment: the RTL865x L3 engine classifies by
		 * VLAN-based netif (VID9 = LAN, VID8 = WAN).  Make the CPU port
		 * (7) a TAGGED member of both domains and move the WAN port (2)
		 * into VLAN 8, so CPU-bound frames carry the classification tag.
		 */
		/* LAN ports (0,1,3,4) plus port 2 (WAN) stay members of VID 9 so
		 * that CPU-originated frames can still egress to WAN; only the
		 * PVID differs, which is what classifies ingress traffic.
		 * The CPU port (7) is a TAGGED member: it must NOT appear in the
		 * untag mask, otherwise no 802.1Q tag is inserted and the RTL865x
		 * L3 cannot classify LAN vs WAN by VID. */
		u32 lan_mask = mask;
		u32 phy_mask = mask & ~BIT(7);
		u32 wan_mask = mask & BIT(2);
		u32 pvid_lan = mask & ~BIT(2);

		if (lan_mask) {
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA0_REG,
					   lan_mask | (phy_mask << 8));
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA1_REG, 0);
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_ADDR_REG,
					   RTL8367D_RD05_OEM_VID);
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_CTRL_REG,
					   RTL8367D_TABLE_ACCESS_CVLAN_WRITE);
			if (ret)
				return ret;
			rtl8367d_cvlan_wait_ready(priv);
		}

		if (wan_mask) {
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA0_REG,
					   (wan_mask | BIT(7)) | (wan_mask << 8));
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_WRITE_DATA1_REG, 0);
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_ADDR_REG, 8);
			if (ret)
				return ret;
			ret = regmap_write(priv->map,
					   RTL8367D_TABLE_ACCESS_CTRL_REG,
					   RTL8367D_TABLE_ACCESS_CVLAN_WRITE);
			if (ret)
				return ret;
			rtl8367d_cvlan_wait_ready(priv);
		}

		for (port = 0; port < 8; port++) {
			u32 pvid;

			if (pvid_lan & BIT(port))
				pvid = RTL8367D_RD05_OEM_VID;
			else if (wan_mask & BIT(port))
				pvid = 8;
			else
				continue;

			ret = regmap_update_bits(priv->map,
						 RTL8367D_VLAN_PVID_CTRL_REG(port),
						 RTL8367D_VLAN_PVID_CTRL_MASK,
						 pvid);
			if (ret)
				return ret;
		}

		/* Activate the tagging: per-port egress tag mode = ORIGINAL (0),
		 * the only mode in which the CVLAN untag masks are honoured.
		 * Must happen before the network comes up (the WAN DHCP on
		 * wan.8 needs tagged frames from the first packet). */
		for (port = 0; port < 8; port++) {
			ret = regmap_update_bits(priv->map,
						 RTL8365MB_MW5_PORT_MISC_CFG_REG(port),
						 RTL8365MB_MW5_VLAN_EGRESS_MODE_MASK, 0);
			if (ret)
				return ret;
		}
	}

	ret = regmap_write(priv->map, RTL8367D_VLAN_ACCEPT_CTRL0_REG, 0);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8367D_VLAN_INGRESS_REG, mask);
	if (ret)
		return ret;

	return regmap_update_bits(priv->map, RTL8367D_VLAN_CTRL_REG,
				  BIT(0), BIT(0));
}

static int
rtl8367d_rd05_apply_ingress_cpu_mode(struct realtek_priv *priv,
				     int ingress_mode, u32 cpu_mask,
				     u32 user_mask, u32 *vlan_mask,
				     u32 *flood_mask, u32 *iso_mask,
				     u32 *src_permit)
{
	u32 src_port = 1; /* RD05 observed PC link: lan2 / UTP1 */
	u32 monitor_port = 7;
	u32 mirror_src_mask = 0;
	u32 mirror_ctrl = 0;
	u32 mirror_ctrl2 = 0;
	u32 mirror_ctrl3 = 0;
	u32 utp1 = BIT(1);
	int ret;

	/* Start each re-apply from mirror disabled so matrix rows do not inherit
	 * stale monitor state.  The register writes are deliberately kept in the
	 * same function that reprograms VLAN/flood/isolation, making the sysfs
	 * parameter a complete and reversible diagnostic mode.
	 */
	switch (ingress_mode) {
	case 1:
		mirror_src_mask = utp1;
		mirror_ctrl = FIELD_PREP(RTL8367D_MIRROR_SOURCE_PORT_MASK, src_port) |
			      FIELD_PREP(RTL8367D_MIRROR_MONITOR_PORT_MASK, monitor_port) |
			      RTL8367D_MIRROR_RX_EN;
		break;
	case 2:
		mirror_src_mask = utp1;
		mirror_ctrl = FIELD_PREP(RTL8367D_MIRROR_SOURCE_PORT_MASK, src_port) |
			      FIELD_PREP(RTL8367D_MIRROR_MONITOR_PORT_MASK, monitor_port) |
			      RTL8367D_MIRROR_RX_EN | RTL8367D_MIRROR_ISO_EN;
		mirror_ctrl2 = RTL8367D_MIRROR_RX_VLAN_LEAKY |
			       RTL8367D_MIRROR_RX_ISO_LEAKY;
		mirror_ctrl3 = RTL8367D_MIRROR_RX_OVERRIDE_EN;
		*vlan_mask |= cpu_mask | utp1;
		*flood_mask |= cpu_mask | utp1;
		*iso_mask |= cpu_mask | utp1;
		*src_permit |= cpu_mask | utp1;
		break;
	case 3:
		monitor_port = 6;
		mirror_src_mask = utp1;
		mirror_ctrl = FIELD_PREP(RTL8367D_MIRROR_SOURCE_PORT_MASK, src_port) |
			      FIELD_PREP(RTL8367D_MIRROR_MONITOR_PORT_MASK, monitor_port) |
			      RTL8367D_MIRROR_RX_EN | RTL8367D_MIRROR_ISO_EN;
		mirror_ctrl2 = RTL8367D_MIRROR_RX_VLAN_LEAKY |
			       RTL8367D_MIRROR_RX_ISO_LEAKY;
		mirror_ctrl3 = RTL8367D_MIRROR_RX_OVERRIDE_EN;
		*vlan_mask |= BIT(6) | utp1;
		*flood_mask |= BIT(6) | utp1;
		*iso_mask |= BIT(6) | utp1;
		*src_permit |= BIT(6) | utp1;
		break;
	case 4:
		/* Force the broadest normal switching ingress-to-CPU path without
		 * enabling mirroring.  This isolates pure flood/VLAN/isolation bugs.
		 */
		*vlan_mask |= cpu_mask | user_mask;
		*flood_mask |= cpu_mask | user_mask;
		*iso_mask |= cpu_mask | user_mask;
		*src_permit = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	case 5:
		/* Minimal UTP1<->CPU domain.  If this hits while broad modes do not,
		 * another physical port or WAN/LAN domain is stealing the frame.
		 */
		*vlan_mask = cpu_mask | utp1;
		*flood_mask = cpu_mask | utp1;
		*iso_mask = cpu_mask | utp1;
		*src_permit = cpu_mask | utp1;
		break;
	case 6:
		mirror_src_mask = user_mask;
		mirror_ctrl = FIELD_PREP(RTL8367D_MIRROR_SOURCE_PORT_MASK, src_port) |
			      FIELD_PREP(RTL8367D_MIRROR_MONITOR_PORT_MASK, monitor_port) |
			      RTL8367D_MIRROR_RX_EN | RTL8367D_MIRROR_ISO_EN;
		mirror_ctrl2 = RTL8367D_MIRROR_RX_VLAN_LEAKY |
			       RTL8367D_MIRROR_RX_ISO_LEAKY;
		mirror_ctrl3 = RTL8367D_MIRROR_RX_OVERRIDE_EN;
		*vlan_mask |= cpu_mask | user_mask;
		*flood_mask |= cpu_mask | user_mask;
		*iso_mask |= cpu_mask | user_mask;
		*src_permit = RTL8365MB_RTL8367D_PHY_PORTS_MASK;
		break;
	case 7:
		mirror_src_mask = utp1;
		mirror_ctrl = FIELD_PREP(RTL8367D_MIRROR_SOURCE_PORT_MASK, src_port) |
			      FIELD_PREP(RTL8367D_MIRROR_MONITOR_PORT_MASK, monitor_port) |
			      RTL8367D_MIRROR_RX_EN | RTL8367D_MIRROR_TX_EN |
			      RTL8367D_MIRROR_ISO_EN;
		mirror_ctrl2 = RTL8367D_MIRROR_RX_VLAN_LEAKY |
			       RTL8367D_MIRROR_RX_ISO_LEAKY;
		mirror_ctrl3 = RTL8367D_MIRROR_RX_OVERRIDE_EN;
		*vlan_mask |= cpu_mask | utp1;
		*flood_mask |= cpu_mask | utp1;
		*iso_mask |= cpu_mask | utp1;
		*src_permit |= cpu_mask | utp1;
		break;
	default:
		break;
	}

	ret = regmap_write(priv->map, RTL8367D_MIRROR_CTRL3_REG, mirror_ctrl3);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_MIRROR_CTRL2_REG, mirror_ctrl2);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_MIRROR_SRC_PMSK_REG,
			   mirror_src_mask & RTL8367D_MIRROR_SRC_PMSK_MASK);
	if (ret)
		return ret;
	return regmap_write(priv->map, RTL8367D_MIRROR_CTRL_REG, mirror_ctrl);
}

static int rtl8367d_rd05_force_dsa_cpu_path(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_cpu *cpu = &mb->cpu;
	u32 cpu_mask = cpu->mask;
	u32 user_mask = 0;
	u32 wide_mask;
	u32 vlan_mask;
	u32 flood_mask;
	u32 iso_mask;
	u32 src_permit;
	u32 reg_cpu_mask = 0, reg_cpu_ctrl = 0, reg_msti = 0;
	u32 reg_flood_b = 0, reg_flood_u = 0, reg_flood_m = 0;
	u32 reg_vlan_ctrl = 0, reg_vlan_ingress = 0;
	u32 reg_iso0 = 0, reg_iso1 = 0, reg_iso2 = 0;
	u32 reg_iso3 = 0, reg_iso4 = 0, reg_iso7 = 0;
	u32 reg_pvid0 = 0, reg_pvid1 = 0, reg_pvid2 = 0;
	u32 reg_pvid3 = 0, reg_pvid4 = 0, reg_pvid7 = 0;
	u32 reg_txc_dly = 0, reg_sync_fifo = 0, reg_port7_misc = 0;
	u32 reg_bypass = 0;
	u32 reg_ssc_ctrl = 0, reg_ssc_seed = 0;
	u32 reg_ssc_poly = 0, reg_ssc_div = 0;
	u32 reg_rg_mxf = 0, reg_debug0 = 0, reg_debug1 = 0;
	u32 reg_topcon0 = 0, reg_sds1 = 0;
	u32 reg_mac6 = 0, reg_mac7 = 0, reg_macen6 = 0, reg_macen7 = 0;
	u32 reg_mirror_ctrl = 0, reg_mirror_src = 0;
	u32 reg_mirror_ctrl2 = 0, reg_mirror_ctrl3 = 0;
	u32 tx_delay, rx_delay;
	int focus_port;
	int mode = READ_ONCE(rtl8367d_rd05_portmap_mode);
	int extcpu_mode = READ_ONCE(rtl8367d_rd05_extcpu_mode);
	int ingress_mode = READ_ONCE(rtl8367d_rd05_ingress_cpu_mode);
	int ret;
	int i;

	if (!mb->chip_info->rtl8367d)
		return 0;

	for (i = 0; i < priv->num_ports; i++) {
		if (dsa_is_unused_port(priv->ds, i) || dsa_is_cpu_port(priv->ds, i))
			continue;
		user_mask |= BIT(i);
	}

	if (!cpu_mask || !user_mask)
		return 0;

	/* RD05: UTP0..4 plus CPU7/EXT1/MAC7, wired to RTL8197F P0, share one
	 * untagged VID9 switching domain.  netifd/DSA still decides which Linux
	 * slave belongs to br-lan or wan; this only prevents hardware ingress VLAN
	 * drops before frames can reach the DSA CPU port.
	 */
	rtl8367d_rd05_extcpu_apply(cpu, extcpu_mode, &tx_delay, &rx_delay);

	if (mode == 8) {
		/* Match Stock RTL83XX_cpu_tag(1): INSERT_TO_ALL + 4-byte tag (0x02b9)
		 * so RTL8197F SwitchCore P0_ROUTER_MODE parses exact spa on every frame.
		 */
		cpu->insert = RTL8365MB_CPU_INSERT_TO_ALL;
		if (READ_ONCE(rtl8367d_rd05_cputag_stock_len))
			cpu->format = RTL8365MB_CPU_FORMAT_4BYTES;
		tx_delay = 0;
		rx_delay = 5;

		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_EN_REG, 0x001f);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(0), 2);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(1), 2);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(2), 1);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(3), 2);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(4), 2);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(6), 0);
		regmap_write(priv->map, RTL8367D_PORT_BASED_FID_REG(7), 0);

		rtl8365mb_port_set_isolation(priv, 0, 0x009b);
		rtl8365mb_port_set_isolation(priv, 1, 0x009b);
		rtl8365mb_port_set_isolation(priv, 2, 0x0080);
		rtl8365mb_port_set_isolation(priv, 3, 0x009b);
		rtl8365mb_port_set_isolation(priv, 4, 0x009b);
		rtl8365mb_port_set_isolation(priv, 6, 0x00df);
		rtl8365mb_port_set_isolation(priv, 7, 0x00df);

		for (i = 0; i < 8; i++) {
			rtl8365mb_port_stp_state_set(priv->ds, i, BR_STATE_FORWARDING);
			rtl8365mb_port_set_learning(priv, i, true);
		}
	}

	cpu_mask = cpu->mask;
	wide_mask = cpu_mask | user_mask;
	rtl8367d_rd05_portmap_masks(cpu_mask, user_mask, mode, &vlan_mask,
				    &flood_mask, &iso_mask, &src_permit,
				    &focus_port);

	ret = rtl8367d_rd05_apply_ingress_cpu_mode(priv, ingress_mode, cpu_mask,
						   user_mask, &vlan_mask, &flood_mask,
						   &iso_mask, &src_permit);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8367D_BYPASS_LINE_RATE_REG,
				 RTL8367D_BYPASS_EXT1_BIT, 0);
	if (ret)
		return ret;

	ret = rtl8367d_ext1_set_ssc(priv, READ_ONCE(rtl8367d_rd05_ext1_ssc));
	if (ret)
		return ret;

	ret = rtl8365mb_cpu_config(priv);
	if (ret)
		return ret;

	/* Apply the family-D fine TX-clock tap as well as the coarse 0x1307
	 * delay.  This controls RTL8367D -> RTL8197F timing independently of the
	 * reverse direction and is therefore part of the runtime calibration.
	 */
	ret = regmap_update_bits(priv->map, RTL8367D_EXT_TXC_DLY_REG,
				 RTL8367D_EXT1_RGMII_TX_DLY_MASK,
				 FIELD_PREP(RTL8367D_EXT1_RGMII_TX_DLY_MASK,
					    min_t(u32, READ_ONCE(rtl8367d_rd05_ext1_txc_tap), 7)));
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->map, RTL8365MB_EXT_RGMXF_REG(1),
				 RTL8365MB_EXT_RGMXF_TXDELAY_MASK |
				 RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_TXDELAY_MASK,
					    tx_delay ? 1 : 0) |
				 FIELD_PREP(RTL8365MB_EXT_RGMXF_RXDELAY_MASK,
					    rx_delay));
	if (ret)
		return ret;

	/* RD05 diagnostics keep the port/VLAN/isolation controls available,
	 * but make
	 * the RTL8367D EXT1/CPU-port path SDK-exact and runtime-selectable. v24/v25
	 * showed that UTP0..4 targeting and generic TXDESC changes do not make the
	 * PC see router frames, so v27 probes CPU tag insert mode, hardware-tested
	 * RGMII tx=0/rx=5, and CPU mask/trap-port 6-vs-7.
	 */
	ret = regmap_write(priv->map, RTL8365MB_CPU_PORT_MASK_REG, cpu_mask);
	if (ret)
		return ret;

	ret = rtl8367d_rd05_program_vid9(priv, vlan_mask);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8365MB_SOURCE_PORT_PERMIT_REG, src_permit);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8365MB_UNDA_FLOODING_PMSK_REG, flood_mask);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_UNMCAST_FLOODING_PMSK_REG, flood_mask);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_BCAST_FLOODING_PMSK_REG, flood_mask);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8365MB_UNKNOWN_UCAST_DA_PORT_BEHAVE_REG, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_UNKNOWN_L2_MULTICAST_CTRL0_REG, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_UNKNOWN_IPV4_MULTICAST_CTRL0_REG, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_UNKNOWN_IPV6_MULTICAST_CTRL0_REG, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8365MB_LOOKUP_HIT_ISO_ACT_REG, 0);
	if (ret)
		return ret;

	if (mode != 8) {
		for (i = 0; i < priv->num_ports; i++) {
			u32 port_mask;

			if (dsa_is_unused_port(priv->ds, i))
				continue;

			/* Bootstrap each user port toward the CPU only. The CPU may reach all
			 * users; normal DSA bridge callbacks can widen this later.
			 */
			port_mask = dsa_is_cpu_port(priv->ds, i) ? user_mask : cpu_mask;
			if (mode > 1 || ingress_mode)
				port_mask = iso_mask;

			ret = rtl8365mb_port_set_isolation(priv, i, port_mask);
			if (ret)
				return ret;
		}
	}

	/* DSA owns STP state. Do not globally force all ports forwarding here;
	 * doing so can bypass bridge/WAN isolation during netifd setup.
	 */

	regmap_read(priv->map, RTL8365MB_CPU_PORT_MASK_REG, &reg_cpu_mask);
	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &reg_cpu_ctrl);
	regmap_read(priv->map, RTL8365MB_BCAST_FLOODING_PMSK_REG, &reg_flood_b);
	regmap_read(priv->map, RTL8365MB_UNDA_FLOODING_PMSK_REG, &reg_flood_u);
	regmap_read(priv->map, RTL8365MB_UNMCAST_FLOODING_PMSK_REG, &reg_flood_m);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(0), &reg_iso0);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(1), &reg_iso1);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(2), &reg_iso2);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(3), &reg_iso3);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(4), &reg_iso4);
	regmap_read(priv->map, RTL8365MB_PORT_ISOLATION_REG(7), &reg_iso7);
	regmap_read(priv->map, RTL8365MB_MSTI_CTRL_REG(0, 0), &reg_msti);
	regmap_read(priv->map, RTL8367D_VLAN_CTRL_REG, &reg_vlan_ctrl);
	regmap_read(priv->map, RTL8367D_VLAN_INGRESS_REG, &reg_vlan_ingress);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(0), &reg_pvid0);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(1), &reg_pvid1);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(2), &reg_pvid2);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(3), &reg_pvid3);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(4), &reg_pvid4);
	regmap_read(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(7), &reg_pvid7);
	regmap_read(priv->map, RTL8367D_EXT_TXC_DLY_REG, &reg_txc_dly);
	regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &reg_sync_fifo);
	regmap_read(priv->map, RTL8367D_PORT7_MISC_CFG_REG, &reg_port7_misc);
	regmap_read(priv->map, RTL8367D_BYPASS_LINE_RATE_REG, &reg_bypass);
	regmap_read(priv->map, RTL8367D_EXT1_SSC_CTRL_REG, &reg_ssc_ctrl);
	regmap_read(priv->map, RTL8367D_EXT1_SSC_SEED_REG, &reg_ssc_seed);
	regmap_read(priv->map, RTL8367D_EXT1_SSC_POLY_REG, &reg_ssc_poly);
	regmap_read(priv->map, RTL8367D_EXT1_SSC_DIV_REG, &reg_ssc_div);
	regmap_read(priv->map, RTL8365MB_EXT_RGMXF_REG(1), &reg_rg_mxf);
	regmap_read(priv->map, RTL8367D_CHIP_DEBUG0_REG, &reg_debug0);
	regmap_read(priv->map, RTL8367D_CHIP_DEBUG1_REG, &reg_debug1);
	regmap_read(priv->map, RTL8367D_TOP_CON0_REG, &reg_topcon0);
	regmap_read(priv->map, RTL8367D_SDS1_MISC0_REG, &reg_sds1);
	regmap_read(priv->map, RTL8367D_MAC_FORCE_REG(6), &reg_mac6);
	regmap_read(priv->map, RTL8367D_MAC_FORCE_REG(7), &reg_mac7);
	regmap_read(priv->map, RTL8367D_MAC_FORCE_EN_REG(6), &reg_macen6);
	regmap_read(priv->map, RTL8367D_MAC_FORCE_EN_REG(7), &reg_macen7);
	regmap_read(priv->map, RTL8367D_MIRROR_CTRL_REG, &reg_mirror_ctrl);
	regmap_read(priv->map, RTL8367D_MIRROR_SRC_PMSK_REG, &reg_mirror_src);
	regmap_read(priv->map, RTL8367D_MIRROR_CTRL2_REG, &reg_mirror_ctrl2);
	regmap_read(priv->map, RTL8367D_MIRROR_CTRL3_REG, &reg_mirror_ctrl3);

	dev_dbg(priv->dev,
		 "RTL8367D RD05 DSA CPU path: portmap=%d/%s focus=%d extcpu=%d/%s ingress=%d/%s txdelay=%u txc_tap=%u rxdelay=%u ssc_en=%u cpu=0x%x trap=%u users=0x%x wide=0x%x vid=9 vlanmask=0x%x srcpermit=0x%x cpu_mask_reg=0x%x cpu_ctrl=0x%x bypass=0x%x ext_txc_dly=0x%x syncfifo=0x%x/txerr=%u/rxerr=%u port7misc=0x%x/crcskip=%u ssc=0x%x/0x%x/0x%x/0x%x ext1_rgmxf=0x%x dbg0/1=0x%x/0x%x topcon0=0x%x sds1=0x%x mac6/7=0x%x/0x%x macen6/7=0x%x/0x%x mirror=0x%x src=0x%x ctrl2=0x%x ctrl3=0x%x flood u/m/b=0x%x/0x%x/0x%x iso0-4/7=0x%x/0x%x/0x%x/0x%x/0x%x/0x%x msti0=0x%x vlan ctrl/ing/pvid0-4/7=0x%x/0x%x/0x%x/0x%x/0x%x/0x%x/0x%x/0x%x dsa-tag=rtl8_4/8byte/cpu7-ext1-sdk-baseline-calibratable-v38\n",
		 mode, rtl8367d_rd05_portmap_mode_name(mode), focus_port,
		 extcpu_mode, rtl8367d_rd05_extcpu_mode_name(extcpu_mode),
		 ingress_mode, rtl8367d_rd05_ingress_cpu_mode_name(ingress_mode),
		 tx_delay, READ_ONCE(rtl8367d_rd05_ext1_txc_tap), rx_delay,
		 READ_ONCE(rtl8367d_rd05_ext1_ssc), cpu_mask, cpu->trap_port,
		 user_mask, wide_mask, vlan_mask, src_permit, reg_cpu_mask,
		 reg_cpu_ctrl, reg_bypass, reg_txc_dly, reg_sync_fifo,
		 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK,
					 reg_sync_fifo),
		 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK,
					 reg_sync_fifo),
		 reg_port7_misc, !!(reg_port7_misc & RTL8367D_PORT7_CRC_SKIP),
		 reg_ssc_ctrl, reg_ssc_seed, reg_ssc_poly, reg_ssc_div, reg_rg_mxf,
		 reg_debug0, reg_debug1, reg_topcon0, reg_sds1, reg_mac6, reg_mac7,
		 reg_macen6, reg_macen7, reg_mirror_ctrl, reg_mirror_src,
		 reg_mirror_ctrl2, reg_mirror_ctrl3, reg_flood_u, reg_flood_m,
		 reg_flood_b,
		 reg_iso0, reg_iso1, reg_iso2, reg_iso3, reg_iso4, reg_iso7,
		 reg_msti, reg_vlan_ctrl, reg_vlan_ingress, reg_pvid0, reg_pvid1,
		 reg_pvid2, reg_pvid3, reg_pvid4, reg_pvid7);

	return 0;
}

/* OEM tail of RTL83XX_init(): CPU tag + FC thresholds. */
static int rtl8367d_rd05_cpu_tag_stock(struct realtek_priv *priv)
{
	u32 cpu_ctrl;
	unsigned int i;
	int ret;

	/* rtk_cpu_enable_set(1) then rtk_cpu_tagPort_set(EXT1, TO_ALL). */
	ret = rtl8365mb_cpu_config(priv);
	if (ret)
		return ret;

	/* CPU tag format: RTL8367D 0x121A bit9 selects the OEM 4-byte tag
	 * (tagLength(1)) while our DSA tagger uses the 8-byte rtl8_4t tag, so
	 * bit9 must be 0 for the DSA tag.  The OEM writes bit9=1; both variants
	 * stay selectable and replayable via rd05_cputag_stock_len + an overlay
	 * replay (write any rd05_ext1_* attribute).
	 */
	/* 0x121A bit9 = 4-byte OEM tag (stock_len=1) / 0 for our 8-byte rtl8_4
	 * tag; bit7 = acceptLength/RXBYTECOUNT (required by rtl8_4, keep 1).
	 * In DSA mode this yields the known-working 0x00F9.
	 */
	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &cpu_ctrl);
	cpu_ctrl &= ~(RTL8365MB_CPU_CTRL_TAG_FORMAT_MASK |
		      RTL8365MB_CPU_CTRL_RXBYTECOUNT_MASK);
	if (READ_ONCE(rtl8367d_rd05_cputag_stock_len))
		cpu_ctrl |= RTL8365MB_CPU_CTRL_TAG_FORMAT_MASK;
	if (READ_ONCE(rtl8367d_rd05_cputag_bit7))
		cpu_ctrl |= RTL8365MB_CPU_CTRL_RXBYTECOUNT_MASK;
	ret = regmap_write(priv->map, RTL8365MB_CPU_CTRL_REG, cpu_ctrl);
	if (ret)
		return ret;
	regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &cpu_ctrl);
	dev_dbg(priv->dev,
		 "RD05 CPU tag format: stock_len=%d bit7=%d 0x121A=0x%x\n",
		 (int)READ_ONCE(rtl8367d_rd05_cputag_stock_len),
		 (int)READ_ONCE(rtl8367d_rd05_cputag_bit7), cpu_ctrl);

	for (i = 0; i < ARRAY_SIZE(rtl8367d_rd05_fc_thresholds); i++) {
		ret = regmap_write(priv->map, rtl8367d_rd05_fc_thresholds[i].reg,
				   rtl8367d_rd05_fc_thresholds[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

/* Replay the OEM EXT1 overlay in OEM order:
 *   mux/trim -> TX0/RX2 -> SSC on -> TX0/RX5 -> force 1000/full/UP -> CPU tag
 * -> FC thresholds.  Idempotent; keeps EXT1 link up (never deasserted).
 *
 * The OEM enables/latches the 8367D EXT1 only after init_8197f_p0() made the
 * SoC P0 RGMII clock live; rtl8197f_rtk_hw_start() calls the exported wrapper
 * right after P0 init, reproducing that ordering.
 */
static int rtl8367d_rd05_ext1_overlay_locked(struct realtek_priv *priv)
{
	u32 rgmxf = 0, ssc = 0, ctrl = 0;
	int ret;

	ret = rtl8367d_ext1_config_rgmii(priv);	/* mux/trim + RX2 + SSC + RX5 */
	if (!ret)
		ret = rtl8367d_rd05_cpu_tag_stock(priv);
	if (!ret && READ_ONCE(rtl8367d_rd05_ext1_force_link))
		ret = rtl8367d_ext_config_forcemode(priv, 7, true, SPEED_1000,
						    DUPLEX_FULL, true, true);
	if (!ret) {
		regmap_read(priv->map, RTL8365MB_EXT_RGMXF_REG(1), &rgmxf);
		regmap_read(priv->map, RTL8367D_EXT1_SSC_CTRL_REG, &ssc);
		regmap_read(priv->map, RTL8365MB_CPU_CTRL_REG, &ctrl);
		dev_dbg(priv->dev,
			 "RD05 stock EXT1 overlay #%d: rgmxf=0x%x ssc_ctrl=0x%x cpu_ctrl=0x%x force_link=%d\n",
			 atomic_inc_return(&rtl8367d_rd05_overlay_seq),
			 rgmxf, ssc, ctrl,
			 (int)READ_ONCE(rtl8367d_rd05_ext1_force_link));
		WRITE_ONCE(rtl8367d_rd05_overlay_alive, true);
	}
	return ret;
}

/* Explicit replay (sysfs A/B): no one-shot guard. */
int rtl8367d_rd05_ext1_overlay_replay(void)
{
	struct realtek_priv *priv = READ_ONCE(rtl8367d_rd05_runtime_priv);
	int ret;

	if (!priv || !of_machine_is_compatible("xiaomi,r4-rd05"))
		return -ENODEV;

	dev_dbg(priv->dev, "RD05 EXT1 overlay attempt: source=sysfs-replay\n");
	mutex_lock(&rtl8367d_rd05_runtime_lock);
	ret = rtl8367d_rd05_ext1_overlay_locked(priv);
	mutex_unlock(&rtl8367d_rd05_runtime_lock);
	return ret;
}

/* Boot path (called by rtknet after SoC P0 init): exactly once per boot. */
int rtl8367d_rd05_ext1_overlay(void)
{
	struct realtek_priv *priv = READ_ONCE(rtl8367d_rd05_runtime_priv);

	if (!priv || !of_machine_is_compatible("xiaomi,r4-rd05"))
		return -ENODEV;
	dev_dbg(priv->dev, "RD05 EXT1 overlay attempt: source=rtknet-boot applied=%d\n",
		 atomic_read(&rtl8367d_rd05_overlay_once));
	if (atomic_cmpxchg(&rtl8367d_rd05_overlay_once, 0, 1) != 0)
		return 0;	/* already latched in this boot */
	return rtl8367d_rd05_ext1_overlay_replay();
}
EXPORT_SYMBOL_GPL(rtl8367d_rd05_ext1_overlay);

typedef void (*rtl8367d_rd05_probe_fn_t)(void);
static rtl8367d_rd05_probe_fn_t rtl8367d_rd05_probe_fn;
static DEFINE_MUTEX(rtl8367d_rd05_heal_lock);

void rtl8367d_rd05_register_probe_fn(rtl8367d_rd05_probe_fn_t fn)
{
	WRITE_ONCE(rtl8367d_rd05_probe_fn, fn);
}
EXPORT_SYMBOL_GPL(rtl8367d_rd05_register_probe_fn);

void rtl8367d_rd05_register_p0_ops(rtl8367d_rd05_get_p0_crc_fn_t get_p0_crc_fn,
				   rtl8367d_rd05_p0_resync_fn_t p0_resync_fn)
{
	WRITE_ONCE(rtl8367d_rd05_get_p0_crc_fn, get_p0_crc_fn);
	WRITE_ONCE(rtl8367d_rd05_p0_resync_fn, p0_resync_fn);
}
EXPORT_SYMBOL_GPL(rtl8367d_rd05_register_p0_ops);

static int rtl8367d_rd05_read_p7_fcs(struct realtek_priv *priv, u64 *fcs)
{
	struct rtl8365mb *mb = priv->chip_data;
	struct rtl8365mb_mib_counter *c =
		&rtl8365mb_mib_counters[RTL8365MB_MIB_dot3StatsFCSErrors];
	int ret;

	mutex_lock(&mb->mib_lock);
	ret = rtl8365mb_mib_counter_read(priv, 7, c->offset, c->length, fcs);
	mutex_unlock(&mb->mib_lock);
	return ret;
}

int rtl8367d_rd05_ext1_verify_and_heal(const char *reason,
				       bool force_relatch_first)
{
	struct realtek_priv *priv = READ_ONCE(rtl8367d_rd05_runtime_priv);
	struct rtl8365mb *mb;
	rtl8367d_rd05_probe_fn_t probe_fn;
	u64 fcs_before = 0, fcs_after = 0, fcs_delta = 0;
	u32 sync = 0;
	bool sync_err;
	int attempt, ret = 0;

	if (!priv || !of_machine_is_compatible("xiaomi,r4-rd05"))
		return 0;
	mb = priv->chip_data;
	if (!mb || !mb->chip_info->rtl8367d)
		return 0;

	mutex_lock(&rtl8367d_rd05_heal_lock);

	if (force_relatch_first) {
		rtl8367d_rd05_p0_resync_fn_t p0_resync =
			READ_ONCE(rtl8367d_rd05_p0_resync_fn);

		WRITE_ONCE(rtl8367d_rd05_ext1_ssc, false);
		if (p0_resync)
			p0_resync();
		rtl8367d_rd05_ext1_overlay_replay();
		msleep(20);
	}

	for (attempt = 0; attempt < 8; attempt++) {
		rtl8367d_rd05_get_p0_crc_fn_t get_p0_crc =
			READ_ONCE(rtl8367d_rd05_get_p0_crc_fn);
		rtl8367d_rd05_p0_resync_fn_t p0_resync =
			READ_ONCE(rtl8367d_rd05_p0_resync_fn);

		probe_fn = READ_ONCE(rtl8367d_rd05_probe_fn);
		if (rtl8367d_rd05_read_p7_fcs(priv, &fcs_before))
			fcs_before = 0;

		if (probe_fn)
			probe_fn();
		else
			msleep(20);

		if (rtl8367d_rd05_read_p7_fcs(priv, &fcs_after))
			fcs_after = fcs_before;

		sync = 0;
		regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &sync);
		sync_err = FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK, sync) ||
			   FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK, sync);
		fcs_delta = (fcs_after >= fcs_before) ? (fcs_after - fcs_before) : 0;

		if (fcs_delta == 0 && !sync_err) {
			rtl8367d_rd05_last_p7_fcs = fcs_after;
			rtl8367d_rd05_p7_fcs_init = true;
			if (get_p0_crc) {
				rtl8367d_rd05_last_p0_crc = get_p0_crc();
				rtl8367d_rd05_p0_crc_init = true;
			}
			if (attempt > 0 || force_relatch_first ||
			    !strcmp(reason, "boot-probe"))
				dev_info(priv->dev,
					 "RD05 EXT1 RGMII %s: verified GOOD (relatches=%d ssc=%u fcs_delta=0 sync=0x%04x)\n",
					 reason, attempt + (force_relatch_first ? 1 : 0),
					 (unsigned int)READ_ONCE(rtl8367d_rd05_ext1_ssc), sync);
			mutex_unlock(&rtl8367d_rd05_heal_lock);
			return 0;
		}

		dev_warn(priv->dev,
			 "RD05 EXT1 RGMII %s: BAD latch (attempt=%d/8 fcs_delta=%llu sync=0x%04x), re-latching\n",
			 reason, attempt + 1, (unsigned long long)fcs_delta, sync);
		WRITE_ONCE(rtl8367d_rd05_ext1_ssc, false);
		if (p0_resync)
			p0_resync();
		ret = rtl8367d_rd05_ext1_overlay_replay();
		msleep(15 + attempt * 5);
	}

	if (!rtl8367d_rd05_read_p7_fcs(priv, &fcs_after)) {
		rtl8367d_rd05_last_p7_fcs = fcs_after;
		rtl8367d_rd05_p7_fcs_init = true;
	}
	if (READ_ONCE(rtl8367d_rd05_get_p0_crc_fn)) {
		rtl8367d_rd05_last_p0_crc = READ_ONCE(rtl8367d_rd05_get_p0_crc_fn)();
		rtl8367d_rd05_p0_crc_init = true;
	}
	dev_err(priv->dev,
		"RD05 EXT1 RGMII %s: still degraded after 8 attempts (fcs_delta=%llu sync=0x%04x)\n",
		reason, (unsigned long long)fcs_delta, sync);
	mutex_unlock(&rtl8367d_rd05_heal_lock);
	return ret ? ret : -EIO;
}
EXPORT_SYMBOL_GPL(rtl8367d_rd05_ext1_verify_and_heal);

static void rtl8367d_rd05_relatch_work_fn(struct work_struct *work)
{
	struct realtek_priv *priv = READ_ONCE(rtl8367d_rd05_runtime_priv);
	u32 r1305 = 0, r1306 = 0, r1308 = 0, rgmxf = 0, txc = 0, sync = 0;
	int i;

	if (!priv)
		return;

	unsigned int rounds = READ_ONCE(rtl8367d_rd05_ext1_relatch_rounds);
	unsigned int period = READ_ONCE(rtl8367d_rd05_ext1_relatch_period_ms);
	int seq;

	if (rounds < 1)
		rounds = 1;
	if (rounds > 4)
		rounds = 4;
	seq = atomic_inc_return(&rtl8367d_rd05_relatch_seq);

	(void)i;
	(void)rounds;
	mutex_lock(&rtl8367d_rd05_runtime_lock);
	/* v39: the OEM never deasserts the EXT1 force-link and never re-latches
	 * on a timer.  Replay the idempotent overlay; the down/up bounce is an
	 * explicit hang-escalation only (rd05_ext1_relatch_bounce=1).
	 */
	if (READ_ONCE(rtl8367d_rd05_ext1_relatch_bounce)) {
		rtl8367d_ext_config_forcemode(priv, 7, false, 0, 0, false, false);
		msleep(20);
	}
	rtl8367d_rd05_ext1_overlay_locked(priv);
	regmap_read(priv->map, 0x1305, &r1305);
	regmap_read(priv->map, 0x1306, &r1306);
	regmap_read(priv->map, 0x1308, &r1308);
	regmap_read(priv->map, RTL8365MB_EXT_RGMXF_REG(1), &rgmxf);
	regmap_read(priv->map, RTL8367D_EXT_TXC_DLY_REG, &txc);
	regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &sync);
	dev_dbg(priv->dev,
		 "RTL8367D RD05 EXT1 relatch: seq=%d rounds=%u period_ms=%u tx=%u txc=%u rx=%u ssc=%u 1305=0x%x 1306=0x%x 1307=0x%x 1308=0x%x ext_txc=0x%x syncfifo=0x%x/txerr=%u/rxerr=%u\n",
		 seq, rounds, period,
		 READ_ONCE(rtl8367d_rd05_ext1_tx_delay),
		 READ_ONCE(rtl8367d_rd05_ext1_txc_tap),
		 READ_ONCE(rtl8367d_rd05_ext1_rx_delay),
		 READ_ONCE(rtl8367d_rd05_ext1_ssc),
		 r1305, r1306, rgmxf, r1308, txc, sync,
		 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK, sync),
		 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK, sync));
	mutex_unlock(&rtl8367d_rd05_runtime_lock);

	if (period > 0)
		schedule_delayed_work(&rtl8367d_rd05_relatch_work,
				      msecs_to_jiffies(period));
}

static int __maybe_unused rtl8367d_rd05_reapply_runtime(void)
{
	struct realtek_priv *priv;
	u32 rgmxf = 0, txc = 0, sync = 0;
	int ret = 0;

	/* Delay calibration must not replay VID9, flooding or isolation tables:
	 * those may already contain live Linux bridge/VLAN state.  Reapply only
	 * the exact EXT1 mux, bypass, SSC, 0x1307 coarse and 0x13f9 fine timing sequence, followed by
	 * the fixed CPU7 MAC force state.
	 */
	mutex_lock(&rtl8367d_rd05_runtime_lock);
	priv = rtl8367d_rd05_runtime_priv;
	if (priv) {
		ret = rtl8367d_ext1_config_rgmii(priv);
		if (!ret)
			ret = rtl8367d_ext_config_forcemode(priv, 7, true,
						       SPEED_1000, DUPLEX_FULL,
						       true, true);
		if (!ret) {
			regmap_read(priv->map, RTL8365MB_EXT_RGMXF_REG(1), &rgmxf);
			regmap_read(priv->map, RTL8367D_EXT_TXC_DLY_REG, &txc);
			regmap_read(priv->map, RTL8367D_SYNC_FIFO1_REG, &sync);
			dev_dbg(priv->dev,
				 "RTL8367D RD05 RGMII v38 reapply: tx=%u txc=%u rx=%u ssc=%u rgmxf=0x%x ext_txc=0x%x syncfifo=0x%x/txerr=%u/rxerr=%u\n",
				 READ_ONCE(rtl8367d_rd05_ext1_tx_delay),
				 READ_ONCE(rtl8367d_rd05_ext1_txc_tap),
				 READ_ONCE(rtl8367d_rd05_ext1_rx_delay),
				 READ_ONCE(rtl8367d_rd05_ext1_ssc), rgmxf, txc, sync,
				 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_TX_ERR_MASK,
						 sync),
				 (unsigned int)FIELD_GET(RTL8367D_SYNC_FIFO_RX_ERR_MASK,
						 sync));
		}
	}
	mutex_unlock(&rtl8367d_rd05_runtime_lock);
	return ret;
}

static int rtl8367d_rd05_ext1_tx_delay_set(const char *val,
					   const struct kernel_param *kp)
{
	unsigned int delay;
	int ret = kstrtouint(val, 0, &delay);

	if (ret)
		return ret;
	if (delay > 1)
		return -EINVAL;
	WRITE_ONCE(rtl8367d_rd05_ext1_tx_delay, delay);
	return rtl8367d_rd05_ext1_overlay_replay();
}

static int rtl8367d_rd05_ext1_txc_tap_set(const char *val,
					 const struct kernel_param *kp)
{
	unsigned int tap;
	int ret = kstrtouint(val, 0, &tap);

	if (ret)
		return ret;
	if (tap > 7)
		return -EINVAL;
	WRITE_ONCE(rtl8367d_rd05_ext1_txc_tap, tap);
	return rtl8367d_rd05_ext1_overlay_replay();
}

static int rtl8367d_rd05_ext1_rx_delay_set(const char *val,
					   const struct kernel_param *kp)
{
	unsigned int delay;
	int ret = kstrtouint(val, 0, &delay);

	if (ret)
		return ret;
	if (delay > 7)
		return -EINVAL;
	WRITE_ONCE(rtl8367d_rd05_ext1_rx_delay, delay);
	return rtl8367d_rd05_ext1_overlay_replay();
}

static int rtl8367d_rd05_ext1_ssc_set(const char *val,
				      const struct kernel_param *kp)
{
	bool enable;
	int ret = kstrtobool(val, &enable);

	if (ret)
		return ret;
	WRITE_ONCE(rtl8367d_rd05_ext1_ssc, enable);
	return rtl8367d_rd05_ext1_overlay_replay();
}

static const struct kernel_param_ops rtl8367d_rd05_ext1_tx_delay_ops = {
	.set = rtl8367d_rd05_ext1_tx_delay_set,
	.get = param_get_uint,
};
static const struct kernel_param_ops rtl8367d_rd05_ext1_txc_tap_ops = {
	.set = rtl8367d_rd05_ext1_txc_tap_set,
	.get = param_get_uint,
};
static const struct kernel_param_ops rtl8367d_rd05_ext1_rx_delay_ops = {
	.set = rtl8367d_rd05_ext1_rx_delay_set,
	.get = param_get_uint,
};
static const struct kernel_param_ops rtl8367d_rd05_ext1_ssc_ops = {
	.set = rtl8367d_rd05_ext1_ssc_set,
	.get = param_get_bool,
};

module_param_cb(rd05_ext1_tx_delay, &rtl8367d_rd05_ext1_tx_delay_ops,
		&rtl8367d_rd05_ext1_tx_delay, 0644);
MODULE_PARM_DESC(rd05_ext1_tx_delay,
		 "RD05 RTL8367D EXT1 RGMII TX delay: 0 or 1");
module_param_cb(rd05_ext1_txc_tap, &rtl8367d_rd05_ext1_txc_tap_ops,
		&rtl8367d_rd05_ext1_txc_tap, 0644);
MODULE_PARM_DESC(rd05_ext1_txc_tap,
		 "RD05 RTL8367D EXT1 fine TX-clock delay tap in 0x13f9: 0..7");
module_param_cb(rd05_ext1_rx_delay, &rtl8367d_rd05_ext1_rx_delay_ops,
		&rtl8367d_rd05_ext1_rx_delay, 0644);
MODULE_PARM_DESC(rd05_ext1_rx_delay,
		 "RD05 RTL8367D EXT1 RGMII RX delay tap: 0..7");
module_param_cb(rd05_ext1_ssc, &rtl8367d_rd05_ext1_ssc_ops,
		&rtl8367d_rd05_ext1_ssc, 0644);
MODULE_PARM_DESC(rd05_ext1_ssc,
		 "RD05 RTL8367D EXT1 spread-spectrum clock: 0 off, 1 on");

static int rtl8367d_rd05_portmap_mode_set(const char *val,
					  const struct kernel_param *kp)
{
	struct realtek_priv *priv;
	int mode;
	int ret;

	ret = kstrtoint(val, 0, &mode);
	if (ret)
		return ret;

	if (mode < 0 || mode > 8)
		return -EINVAL;

	WRITE_ONCE(rtl8367d_rd05_portmap_mode, mode);

	mutex_lock(&rtl8367d_rd05_runtime_lock);
	priv = rtl8367d_rd05_runtime_priv;
	ret = priv ? rtl8367d_rd05_force_dsa_cpu_path(priv) : 0;
	mutex_unlock(&rtl8367d_rd05_runtime_lock);

	return ret;
}

static const struct kernel_param_ops rtl8367d_rd05_portmap_mode_ops = {
	.set = rtl8367d_rd05_portmap_mode_set,
	.get = NULL,
};

module_param_cb(rd05_portmap_mode, &rtl8367d_rd05_portmap_mode_ops,
		&rtl8367d_rd05_portmap_mode, 0644);
MODULE_PARM_DESC(rd05_portmap_mode,
		 "RD05 diagnostic port/VLAN/isolation mode; 1 is stable");

static int
rtl8367d_rd05_ingress_cpu_mode_set(const char *val,
				   const struct kernel_param *kp)
{
	struct realtek_priv *priv;
	int mode;
	int ret;

	ret = kstrtoint(val, 0, &mode);
	if (ret)
		return ret;

	if (mode < 0 || mode > 7)
		return -EINVAL;

	WRITE_ONCE(rtl8367d_rd05_ingress_cpu_mode, mode);

	mutex_lock(&rtl8367d_rd05_runtime_lock);
	priv = rtl8367d_rd05_runtime_priv;
	ret = priv ? rtl8367d_rd05_force_dsa_cpu_path(priv) : 0;
	mutex_unlock(&rtl8367d_rd05_runtime_lock);

	return ret;
}

static const struct kernel_param_ops rtl8367d_rd05_ingress_cpu_mode_ops = {
	.set = rtl8367d_rd05_ingress_cpu_mode_set,
	.get = NULL,
};

module_param_cb(rd05_ingress_cpu_mode,
		&rtl8367d_rd05_ingress_cpu_mode_ops,
		&rtl8367d_rd05_ingress_cpu_mode, 0644);
MODULE_PARM_DESC(rd05_ingress_cpu_mode,
		 "RD05 v29 RTL8367D ingress-to-CPU diagnostic: 0 off, 1 mirror UTP1 rx CPU7, 2 mirror UTP1 rx CPU7 leaky, 3 mirror UTP1 rx CPU6 leaky, 4 force flood CPU, 5 UTP1 CPU-only, 6 mirror all users rx CPU7, 7 mirror UTP1 rx/tx CPU7");

static int rtl8367d_rd05_extcpu_mode_set(const char *val,
					 const struct kernel_param *kp)
{
	struct realtek_priv *priv;
	int mode;
	int ret;

	ret = kstrtoint(val, 0, &mode);
	if (ret)
		return ret;

	if (mode < 0 || mode > 17)
		return -EINVAL;

	WRITE_ONCE(rtl8367d_rd05_extcpu_mode, mode);

	mutex_lock(&rtl8367d_rd05_runtime_lock);
	priv = rtl8367d_rd05_runtime_priv;
	ret = priv ? rtl8367d_rd05_force_dsa_cpu_path(priv) : 0;
	mutex_unlock(&rtl8367d_rd05_runtime_lock);

	return ret;
}

static const struct kernel_param_ops rtl8367d_rd05_extcpu_mode_ops = {
	.set = rtl8367d_rd05_extcpu_mode_set,
	.get = NULL,
};

/* RD05 HW-NAT bring-up: runtime single-register poke for the RTL8367D.
 * Format: "<reg-hex>:<value-hex>".  Used only by the manual bring-up path. */
static int rtl8367d_rd05_dbg_write_set(const char *val,
				       const struct kernel_param *kp)
{
	struct realtek_priv *priv;
	unsigned int reg, value;
	int ret;

	if (sscanf(val, "%x:%x", &reg, &value) != 2)
		return -EINVAL;

	mutex_lock(&rtl8367d_rd05_runtime_lock);
	priv = rtl8367d_rd05_runtime_priv;
	ret = priv ? regmap_write(priv->map, reg, value) : -ENODEV;
	mutex_unlock(&rtl8367d_rd05_runtime_lock);

	if (!ret)
		pr_info("rtl8365mb: rd05_dbg_write reg=0x%04x val=0x%08x\n",
			reg, value);
	return ret;
}

static const struct kernel_param_ops rtl8367d_rd05_dbg_write_ops = {
	.set = rtl8367d_rd05_dbg_write_set,
	.get = NULL,
};

module_param_cb(rd05_dbg_write, &rtl8367d_rd05_dbg_write_ops, NULL, 0644);
MODULE_PARM_DESC(rd05_dbg_write, "RD05 HW-NAT debug: echo \"<reg>:<val>\" (hex)");

module_param_cb(rd05_extcpu_mode, &rtl8367d_rd05_extcpu_mode_ops,
		&rtl8367d_rd05_extcpu_mode, 0644);
MODULE_PARM_DESC(rd05_extcpu_mode,
		 "RD05 diagnostic EXT1/CPU mode; 0 is stable CPU7/rtl8_4");

static int rtl8365mb_reset_chip(struct realtek_priv *priv)
{
	u32 val;

	priv->write_reg_noack(priv, RTL8365MB_CHIP_RESET_REG,
			      FIELD_PREP(RTL8365MB_CHIP_RESET_HW_MASK, 1));

	/* Realtek documentation says the chip needs 1 second to reset. Sleep
	 * for 100 ms before accessing any registers to prevent ACK timeouts.
	 */
	msleep(100);
	return regmap_read_poll_timeout(priv->map, RTL8365MB_CHIP_RESET_REG, val,
					!(val & RTL8365MB_CHIP_RESET_HW_MASK),
					20000, 1e6);
}

static int rtl8365mb_setup(struct dsa_switch *ds)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb_cpu *cpu;
	struct dsa_port *cpu_dp;
	struct rtl8365mb *mb;
	int ret;
	int i;

	mb = priv->chip_data;
	cpu = &mb->cpu;

	/* RD05 P0 was already initialised by realtek-smi before the EXT1
	 * reset pulse.  Re-running it here asserts PCRP0 MAC_SW_RESET a few
	 * milliseconds before the first 0x1307/SSC write, so EXT1 would latch
	 * its RGMII RX delay while P0 TXC is still settling.  Stock performs
	 * init_8197f_p0() -> EXT1 reset -> RTL83XX_init exactly once; keep the
	 * single pre-reset P0 init and do not touch P0 again here.
	 */

	/* RTL8367D reset is handled by the realtek-smi reset-gpios path. Its
	 * software reset semantics are different from RTL8365MB and can leave
	 * EXT/MAC force state inaccessible on RD05.
	 */
	if (!mb->chip_info->rtl8367d) {
		ret = rtl8365mb_reset_chip(priv);
		if (ret) {
			dev_err(priv->dev, "failed to reset chip: %d\n", ret);
			goto out_error;
		}
	}

	/* Configure switch to vendor-defined initial state */
	ret = rtl8365mb_switch_init(priv);
	if (ret) {
		dev_err(priv->dev, "failed to initialize switch: %d\n", ret);
		goto out_error;
	}

	/* Set up cascading IRQs */
	ret = rtl8365mb_irq_setup(priv);
	if (ret == -EPROBE_DEFER)
		return ret;
	else if (ret)
		dev_info(priv->dev, "no interrupt support\n");

	/* Configure CPU tagging */
	dsa_switch_for_each_cpu_port(cpu_dp, priv->ds) {
		cpu->mask |= BIT(cpu_dp->index);

		if (cpu->trap_port == RTL8365MB_MAX_NUM_PORTS)
			cpu->trap_port = cpu_dp->index;
	}
	cpu->enable = cpu->mask > 0;
	ret = rtl8365mb_cpu_config(priv);
	if (ret)
		goto out_teardown_irq;

	/* Configure ports */
	for (i = 0; i < priv->num_ports; i++) {
		struct rtl8365mb_port *p = &mb->ports[i];

		if (dsa_is_unused_port(priv->ds, i))
			continue;

		/* Forward only to the CPU */
		ret = rtl8365mb_port_set_isolation(priv, i, cpu->mask);
		if (ret)
			goto out_teardown_irq;

		/* Disable learning */
		ret = rtl8365mb_port_set_learning(priv, i, false);
		if (ret)
			goto out_teardown_irq;

		/* Set the initial STP state of all ports to DISABLED, otherwise
		 * ports will still forward frames to the CPU despite being
		 * administratively down by default.
		 */
		rtl8365mb_port_stp_state_set(priv->ds, i, BR_STATE_DISABLED);

		/* Set up per-port private data */
		p->priv = priv;
		p->index = i;
	}

	ret = rtl8365mb_mw5_fix_cpu_egress_isolation(priv);
	if (ret) {
		dev_err(priv->dev, "failed to configure MW5 CPU egress isolation: %d\n", ret);
		goto out_teardown_irq;
	}

	ret = rtl8365mb_port_change_mtu(ds, cpu->trap_port, ETH_DATA_LEN);
	if (ret)
		goto out_teardown_irq;

	if (priv->setup_interface) {
		ret = priv->setup_interface(ds);
		if (ret) {
			dev_err(priv->dev, "could not set up MDIO bus\n");
			goto out_teardown_irq;
		}
	}

	if (mb->chip_info && mb->chip_info->rtl8367d) {
		/* RD05: allow the CPU-tag position (rtl8_4 vs rtl8_4t) to be
		 * selected from DT so the switch core L3 parser can see the real
		 * EtherType when the tag sits before the CRC. */
		u32 dt_mode;

		if (!of_property_read_u32(priv->dev->of_node,
					  "realtek,rd05-extcpu-mode", &dt_mode) &&
		    dt_mode <= 17)
			WRITE_ONCE(rtl8367d_rd05_extcpu_mode, (int)dt_mode);

		if (of_machine_is_compatible("xiaomi,r4-rd05") &&
		    READ_ONCE(rtl8367d_rd05_extcpu_mode) == 10) {
			/* Stock P0_ROUTER_MODE + 4-byte CPU tag + untagged VID8/VID9 */
			WRITE_ONCE(rtl8367d_rd05_portmap_mode, 8);
			WRITE_ONCE(rtl8367d_rd05_cputag_stock_len, true);
			dev_info(priv->dev,
				 "RD05: Stock L2 VID8/VID9 + 4-byte CPU tag (0x02b9) enabled at boot\n");
		}

		if (of_property_read_bool(priv->dev->of_node, "realtek,rd05-stock-model")) {
			WRITE_ONCE(rtl8367d_rd05_portmap_mode, 8);
			WRITE_ONCE(rtl8367d_rd05_extcpu_mode, 11);
			dev_info(priv->dev, "RD05: stock network model enabled at boot (DTS)\n");
		}
	}

	ret = rtl8367d_rd05_force_dsa_cpu_path(priv);
	if (ret) {
		dev_err(priv->dev, "failed to configure RTL8367D RD05 DSA CPU path: %d\n", ret);
		goto out_teardown_irq;
	}
	/* The latched EXT1 part (0x1307/SSC/force-link) is deliberately not
	 * trusted here: the OEM latches it only after init_8197f_p0() made the
	 * SoC P0 RGMII clock live.  rtknet replays the OEM overlay from
	 * rtl8197f_rtk_hw_start() after P0 init.
	 */
	dev_dbg(priv->dev,
		 "RD05: EXT1 RGMII latch deferred until rtknet post-P0 overlay\n");

	if (mb->chip_info && mb->chip_info->rtl8367d) {
		mutex_lock(&rtl8367d_rd05_runtime_lock);
		rtl8367d_rd05_runtime_priv = priv;
		atomic_set(&rtl8367d_rd05_relatch_done, 0);
		if (!rtl8367d_rd05_relatch_ready) {
			INIT_DELAYED_WORK(&rtl8367d_rd05_relatch_work,
					  rtl8367d_rd05_relatch_work_fn);
			rtl8367d_rd05_relatch_ready = true;
		}
		mutex_unlock(&rtl8367d_rd05_runtime_lock);
	}

	/* Start statistics counter polling */
	rtl8365mb_stats_setup(priv);
	rtl8365mb_mw5_diag_create(priv);

	return 0;

out_teardown_irq:
	rtl8365mb_irq_teardown(priv);

out_error:
	return ret;
}

static void rtl8365mb_teardown(struct dsa_switch *ds)
{
	struct realtek_priv *priv = ds->priv;
	struct rtl8365mb *mb = priv->chip_data;

	if (mb->chip_info && mb->chip_info->rtl8367d) {
		WRITE_ONCE(rtl8367d_rd05_ext1_relatch_period_ms, 0);
		atomic_set(&rtl8367d_rd05_overlay_once, 0);
		cancel_delayed_work_sync(&rtl8367d_rd05_relatch_work);
		mutex_lock(&rtl8367d_rd05_runtime_lock);
		if (rtl8367d_rd05_runtime_priv == priv)
			rtl8367d_rd05_runtime_priv = NULL;
		mutex_unlock(&rtl8367d_rd05_runtime_lock);
	}

	rtl8365mb_mw5_diag_remove(priv);
	rtl8365mb_stats_teardown(priv);
	rtl8365mb_irq_teardown(priv);
}

static int rtl8365mb_get_chip_id_and_ver(struct regmap *map, u32 *id, u32 *ver)
{
	int ret;

	/* For some reason we have to write a magic value to an arbitrary
	 * register whenever accessing the chip ID/version registers.
	 */
	ret = regmap_write(map, RTL8365MB_MAGIC_REG, RTL8365MB_MAGIC_VALUE);
	if (ret)
		return ret;

	ret = regmap_read(map, RTL8365MB_CHIP_ID_REG, id);
	if (ret)
		return ret;

	ret = regmap_read(map, RTL8365MB_CHIP_VER_REG, ver);
	if (ret)
		return ret;

	/* Reset magic register */
	ret = regmap_write(map, RTL8365MB_MAGIC_REG, 0);
	if (ret)
		return ret;

	return 0;
}

static int rtl8365mb_detect(struct realtek_priv *priv)
{
	struct rtl8365mb *mb = priv->chip_data;
	u32 chip_id;
	u32 chip_ver;
	int ret;
	int i;

	dev_dbg(priv->dev, "RD05 bootstage v38.2: RTL8367 detect enter\n");
	ret = rtl8365mb_get_chip_id_and_ver(priv->map, &chip_id, &chip_ver);
	if (ret) {
		dev_err(priv->dev, "failed to read chip id and version: %d\n",
			ret);
		return ret;
	}
	dev_dbg(priv->dev,
		 "RD05 bootstage v38.2: RTL8367 id=0x%04x ver=0x%04x\n",
		 chip_id, chip_ver);
	mb->detected_chip_id = chip_id;
	mb->detected_chip_ver = chip_ver;

	for (i = 0; i < ARRAY_SIZE(rtl8365mb_chip_infos); i++) {
		const struct rtl8365mb_chip_info *ci = &rtl8365mb_chip_infos[i];
		u32 mask = ci->chip_ver_mask ? ci->chip_ver_mask : 0xffff;

		if (ci->chip_id == chip_id &&
		    (ci->chip_ver_any ||
		     (chip_ver & mask) == ci->chip_ver)) {
			mb->chip_info = ci;
			break;
		}
	}

	if (!mb->chip_info) {
		dev_err(priv->dev,
			"unrecognized switch (id=0x%04x, ver=0x%04x)", chip_id,
			chip_ver);
		return -ENODEV;
	}

	dev_info(priv->dev, "found an %s switch\n", mb->chip_info->name);

	priv->num_ports = mb->chip_info->num_ports ?
			  mb->chip_info->num_ports : RTL8365MB_MAX_NUM_PORTS;
	mb->priv = priv;
	mb->cpu.trap_port = RTL8365MB_MAX_NUM_PORTS;
	mb->cpu.insert = RTL8365MB_CPU_INSERT_TO_ALL;
	mb->cpu.position = RTL8365MB_CPU_POS_AFTER_SA;
	mb->cpu.rx_length = RTL8365MB_CPU_RXLEN_64BYTES;
	mb->cpu.format = RTL8365MB_CPU_FORMAT_8BYTES;
	if (of_property_read_bool(priv->dev->of_node,
				  "realtek,cpu-tag-4bytes-proto9")) {
		mb->cpu.format = RTL8365MB_CPU_FORMAT_4BYTES;
		dev_info(priv->dev,
			 "MW5 CPU tag: 4-byte A/B-capable tagger after source MAC\n");
	}

	return 0;
}


/* ---- Standard DSA VLAN support (vendor RTL8367C SDK model) ----------------
 * The RTL8367D keeps VLAN membership in the CVLAN 4K table:
 *   word0[7:0]  = member port mask
 *   word0[15:8] = untag port mask  (ports NOT in this mask get a tag)
 * A port that is not in the untag mask receives 802.1Q tagged frames, which is
 * what DSA needs on the CPU port and what the RTL865x L3 uses for VID based
 * netif classification.
 */
#define RTL8367D_TABLE_READ_DATA0_REG		0x0520
#define RTL8367D_TABLE_READ_DATA1_REG		0x0521
#define RTL8367D_TABLE_ACCESS_BUSY_REG		0x0502
#define RTL8367D_TABLE_ACCESS_CVLAN_READ	0x0003

static int rtl8367d_cvlan_read(struct realtek_priv *priv, u16 vid,
			       u16 *mbr, u16 *untag)
{
	u32 val;
	int ret;
	int i;

	ret = regmap_write(priv->map, RTL8367D_TABLE_ACCESS_ADDR_REG, vid);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8367D_TABLE_ACCESS_CTRL_REG,
			   RTL8367D_TABLE_ACCESS_CVLAN_READ);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = regmap_read(priv->map, RTL8367D_TABLE_ACCESS_BUSY_REG, &val);
		if (ret)
			return ret;
		if (!(val & BIT(13)))
			break;
		udelay(10);
	}

	ret = regmap_read(priv->map, RTL8367D_TABLE_READ_DATA0_REG, &val);
	if (ret)
		return ret;

	*mbr = val & 0xff;
	*untag = (val >> 8) & 0xff;
	return 0;
}

static int rtl8367d_cvlan_write(struct realtek_priv *priv, u16 vid,
				u16 mbr, u16 untag)
{
	int ret;

	ret = regmap_write(priv->map, RTL8367D_TABLE_WRITE_DATA0_REG,
			   (mbr & 0xff) | ((untag & 0xff) << 8));
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_TABLE_WRITE_DATA1_REG, 0);
	if (ret)
		return ret;
	ret = regmap_write(priv->map, RTL8367D_TABLE_ACCESS_ADDR_REG, vid);
	if (ret)
		return ret;

	ret = regmap_write(priv->map, RTL8367D_TABLE_ACCESS_CTRL_REG,
			   RTL8367D_TABLE_ACCESS_CVLAN_WRITE);
	if (ret)
		return ret;
	return rtl8367d_cvlan_wait_ready(priv);
}

static int rtl8367d_vlan_set_pvid(struct realtek_priv *priv, int port, u16 vid)
{
	return regmap_update_bits(priv->map, RTL8367D_VLAN_PVID_CTRL_REG(port),
				  RTL8367D_VLAN_PVID_CTRL_MASK, vid);
}

static u8 rtl8365mb_cpu_port_mask(struct dsa_switch *ds)
{
	int port;

	for (port = 0; port < ds->num_ports && port < 8; port++)
		if (dsa_is_cpu_port(ds, port))
			return BIT(port);

	return 0;
}

static int rtl8365mb_port_vlan_add(struct dsa_switch *ds, int port,
				   const struct switchdev_obj_port_vlan *vlan,
				   struct netlink_ext_ack *extack)
{
	struct realtek_priv *priv = ds->priv;
	u8 cpu_mask = rtl8365mb_cpu_port_mask(ds);
	bool pvid = !!(vlan->flags & BRIDGE_VLAN_INFO_PVID);
	bool tagged = !(vlan->flags & BRIDGE_VLAN_INFO_UNTAGGED);
	u16 mbr, untag;
	int ret;

	/* RD05 Stock L2 mode (portmap_mode=8) keeps CPU7 untagged across
	 * CVLAN 1/2/8/9 with fixed PVID 9 (LAN) / 8 (WAN) so RTL8197F
	 * SwitchCore P0_ROUTER_MODE sees raw untagged IPv4 frames.
	 */
	if (of_machine_is_compatible("xiaomi,r4-rd05") &&
	    READ_ONCE(rtl8367d_rd05_portmap_mode) == 8)
		return 0;

	ret = rtl8367d_cvlan_read(priv, vlan->vid, &mbr, &untag);
	if (ret)
		return ret;

	mbr |= BIT(port) | cpu_mask;
	if (tagged)
		untag &= ~(BIT(port) | cpu_mask);
	else
		untag = (untag | BIT(port)) & ~cpu_mask;

	ret = rtl8367d_cvlan_write(priv, vlan->vid, mbr, untag);
	if (ret)
		return ret;

	if (pvid)
		return rtl8367d_vlan_set_pvid(priv, port, vlan->vid);

	return 0;
}

static int rtl8365mb_port_vlan_del(struct dsa_switch *ds, int port,
				   const struct switchdev_obj_port_vlan *vlan)
{
	struct realtek_priv *priv = ds->priv;
	u8 cpu_mask = rtl8365mb_cpu_port_mask(ds);
	u16 mbr, untag;
	int ret;

	if (of_machine_is_compatible("xiaomi,r4-rd05") &&
	    READ_ONCE(rtl8367d_rd05_portmap_mode) == 8)
		return 0;

	ret = rtl8367d_cvlan_read(priv, vlan->vid, &mbr, &untag);
	if (ret)
		return ret;

	mbr &= ~BIT(port);
	untag &= ~BIT(port);
	if (mbr & ~cpu_mask)
		return rtl8367d_cvlan_write(priv, vlan->vid, mbr, untag);

	/* last user port removed: drop the whole entry, keep the PVID sane */
	mbr = 0;
	untag = 0;
	return rtl8367d_cvlan_write(priv, vlan->vid, mbr, untag);
}


/* ---- Standard DSA bridge / VLAN-filtering ops (mainline API) -------------
 * The RTL8367D forwards between its physical ports in hardware by default, so
 * bridge membership needs no register programming (the switch's VLAN table is
 * managed through port_vlan_add/del).  VLAN filtering is the vendor SDK's
 * global + per-port ingress filter.
 */
static int rtl8365mb_port_bridge_join(struct dsa_switch *ds, int port,
				      struct dsa_bridge bridge,
				      bool *tx_fwd_offload,
				      struct netlink_ext_ack *extack)
{
	return 0;
}

static void rtl8365mb_port_bridge_leave(struct dsa_switch *ds, int port,
					struct dsa_bridge bridge)
{
}

static int rtl8365mb_port_vlan_filtering(struct dsa_switch *ds, int port,
					 bool vlan_filtering,
					 struct netlink_ext_ack *extack)
{
	struct realtek_priv *priv = ds->priv;
	int ret;

	if (of_machine_is_compatible("xiaomi,r4-rd05") &&
	    READ_ONCE(rtl8367d_rd05_portmap_mode) == 8)
		return 0;

	/* rtl8367c_setAsicVlanIngressFilter(port) + setAsicVlanFilter() */
	ret = regmap_update_bits(priv->map, RTL8367D_VLAN_INGRESS_REG,
				 BIT(port),
				 vlan_filtering ? BIT(port) : 0);
	if (ret)
		return ret;

	return regmap_update_bits(priv->map, RTL8367D_VLAN_CTRL_REG,
				  BIT(0), vlan_filtering ? BIT(0) : 0);
}

static const struct dsa_switch_ops rtl8365mb_switch_ops_smi = {
	.get_tag_protocol = rtl8365mb_get_tag_protocol,
	.change_tag_protocol = rtl8365mb_change_tag_protocol,
	.setup = rtl8365mb_setup,
	.teardown = rtl8365mb_teardown,
	.phylink_get_caps = rtl8365mb_phylink_get_caps,
	.phylink_mac_config = rtl8365mb_phylink_mac_config,
	.phylink_mac_link_down = rtl8365mb_phylink_mac_link_down,
	.phylink_mac_link_up = rtl8365mb_phylink_mac_link_up,
	.port_stp_state_set = rtl8365mb_port_stp_state_set,
	.port_bridge_join = rtl8365mb_port_bridge_join,
	.port_bridge_leave = rtl8365mb_port_bridge_leave,
	.port_vlan_filtering = rtl8365mb_port_vlan_filtering,
	.port_vlan_add = rtl8365mb_port_vlan_add,
	.port_vlan_del = rtl8365mb_port_vlan_del,
	.get_strings = rtl8365mb_get_strings,
	.get_ethtool_stats = rtl8365mb_get_ethtool_stats,
	.get_sset_count = rtl8365mb_get_sset_count,
	.get_eth_phy_stats = rtl8365mb_get_phy_stats,
	.get_eth_mac_stats = rtl8365mb_get_mac_stats,
	.get_eth_ctrl_stats = rtl8365mb_get_ctrl_stats,
	.get_stats64 = rtl8365mb_get_stats64,
	.port_change_mtu = rtl8365mb_port_change_mtu,
	.port_max_mtu = rtl8365mb_port_max_mtu,
};

static const struct dsa_switch_ops rtl8365mb_switch_ops_mdio = {
	.get_tag_protocol = rtl8365mb_get_tag_protocol,
	.change_tag_protocol = rtl8365mb_change_tag_protocol,
	.setup = rtl8365mb_setup,
	.teardown = rtl8365mb_teardown,
	.phylink_get_caps = rtl8365mb_phylink_get_caps,
	.phylink_mac_config = rtl8365mb_phylink_mac_config,
	.phylink_mac_link_down = rtl8365mb_phylink_mac_link_down,
	.phylink_mac_link_up = rtl8365mb_phylink_mac_link_up,
	.phy_read = rtl8365mb_dsa_phy_read,
	.phy_write = rtl8365mb_dsa_phy_write,
	.port_stp_state_set = rtl8365mb_port_stp_state_set,
	.port_bridge_join = rtl8365mb_port_bridge_join,
	.port_bridge_leave = rtl8365mb_port_bridge_leave,
	.port_vlan_filtering = rtl8365mb_port_vlan_filtering,
	.port_vlan_add = rtl8365mb_port_vlan_add,
	.port_vlan_del = rtl8365mb_port_vlan_del,
	.get_strings = rtl8365mb_get_strings,
	.get_ethtool_stats = rtl8365mb_get_ethtool_stats,
	.get_sset_count = rtl8365mb_get_sset_count,
	.get_eth_phy_stats = rtl8365mb_get_phy_stats,
	.get_eth_mac_stats = rtl8365mb_get_mac_stats,
	.get_eth_ctrl_stats = rtl8365mb_get_ctrl_stats,
	.get_stats64 = rtl8365mb_get_stats64,
	.port_change_mtu = rtl8365mb_port_change_mtu,
	.port_max_mtu = rtl8365mb_port_max_mtu,
};

static const struct realtek_ops rtl8365mb_ops = {
	.detect = rtl8365mb_detect,
	.phy_read = rtl8365mb_phy_read,
	.phy_write = rtl8365mb_phy_write,
};

const struct realtek_variant rtl8365mb_variant = {
	.ds_ops_smi = &rtl8365mb_switch_ops_smi,
	.ds_ops_mdio = &rtl8365mb_switch_ops_mdio,
	.ops = &rtl8365mb_ops,
	.clk_delay = 10,
	.cmd_read = 0xb9,
	.cmd_write = 0xb8,
	.chip_data_sz = sizeof(struct rtl8365mb),
};
EXPORT_SYMBOL_GPL(rtl8365mb_variant);

MODULE_AUTHOR("Alvin Šipraga <alsi@bang-olufsen.dk>");
MODULE_DESCRIPTION("Driver for RTL8365MB-VC ethernet switch");
MODULE_LICENSE("GPL");
