# RD05 Engineering & Silicon Debugging Notes

Summary of architectural findings, hardware register behavior, and fixes implemented on top of [`tobyw121/Openwrt_RTL@890a150`](https://github.com/tobyw121/Openwrt_RTL).

---

## 1. SoC <-> RTL8367D Ethernet, RGMII & Hardware NAT (`rtl8197f_rtknet.c`, `rtl8365mb.c`, `rtl8197f_rd05_oem_switch_preinit.c`)

- **Pinmux & CPU Port Forwarding:**
  - `rtl8197f_rd05_oem_switch_preinit.c` configures SoC RGMII pinmux so GMAC P0 receives frames cleanly from external RTL8367D EXT1/Port 7.
  - Internal SwitchCore CPU Port 8 is set to STP Forwarding (`0x31`) and included in the host port mask so ingress frames reach the CPU DMA ring.
- **RGMII Clocking & Stability (`SSC=0` + Bidirectional Watchdog):**
  - Enabling spread-spectrum clocking (`EXT1 SSC=1`) on RTL8367D EXT1 caused delayed mid-runtime clock-phase slips (presenting as 64B frames passing while >90B frames fail FCS).
  - `SSC` is disabled by default both in kernel (`rtl8367d_rd05_ext1_ssc = false` in `rtl8365mb.c`) and in `/etc/rd05-rgmii.conf` (`SSC=0`).
  - `rtl8365mb_stats_poll()` monitors RGMII health in both directions every 3s:
    - SoC P0 TX -> Switch RX: RTL8367D P7 `dot3StatsFCSErrors` + a periodic 15s 1420-byte `0x88b5` probe sent out P0 toward unused RTL8367D port 4.
    - Switch TX -> SoC P0 RX: SoC SwitchCore P0 `CRCAlignErr` (`swcore + 0x114c`) and `SYNC_FIFO1` (`0x13f7`).
    - On error, `rtl8197f_rtk_rd05_p0_resync()` (`PCRP0 MAC_SW_RESET` + `P0GMIICR CONF_DONE`) runs followed by `rtl8367d_rd05_ext1_overlay_replay()` (`TX0/RX5`, `ssc=false`).
- **Non-Destructive `eth0` TX Recovery:**
  - Resetting the entire SwitchCore / RX ring on a TX stall desyncs `rx_head` from hardware `CPURPDCR0` and drops `eth0` until reboot. On RD05, `rtl8197f_rtk_tx_timeout()` / `rtl8197f_rtk_rd05_tx_hang()` perform TX-only soft recovery (reclaim + `TXFD`/`TRXRDY` + NAPI schedule) without disturbing the RX DMA ring.
- **Delayed HW-NAT Auto-Seeding for DPI / `nfqws` Compatibility:**
  - `rtl8197f_rd05_auto_seed_flow()` seeds SwitchCore NAPT Table 9 only after `rd05_hw_nat_delay_pkts` (default `12`, sysfs tunable) so TCP handshakes, `TLS ClientHello`, and initial UDP packets pass through Linux `nf_tables` / `nfqws` queues before offloading to silicon (`rd05_flow_cache` = 256 entries).
  - `rtl8197f_rtk_rd05_learn_wan_gw()` validates `inet_addr_type(&init_net, saddr) == RTN_LOCAL` so transit/external packet sources cannot overwrite the learned WAN IP.
- **RTL8367D Hardware Carrier Detection:**
  - `rtl8365mb_phy_read()` translates hardware port status register `RTL8367D_PORT_STATUS_REG(phy)` (`0x12d0 + port`) into standard Clause 22 `MII_BMCR`/`BMSR`/`LPA`/`STAT1000` values for Linux `phylib`.

---

## 2. Flash Layout, `rootfs_data` Expansion & `small_flash` Kernel

- **16 MB SPI NOR Layout (`rtl8197f_xiaomi_r4-rd05.dts`):**
  - `0x000000..0x060000` (`boot`, `nvram`, `bdata`, `factory`, `crash`): strictly `read-only` (protected by both fixed-partitions and `spirom0` writable-window bounds).
  - `0x060000..0x350000` (`kernel`, 2.93 MiB): `cs6c` U-Boot header + LZMA loader (`0x80cf0000`).
  - `0x350000..0x880000` (`rootfs`, 5.18 MiB): SquashFS.
  - `0x880000..0x1000000` (`rootfs_data`, 7.50 MiB): JFFS2 overlay (expanded from 1.63 MiB by moving offset from `0x00e60000` to `0x00880000`).
- **Stale Stock SquashFS Overlap Guard (`79_rd05_clean_overlay`):**
  - Stock Xiaomi firmware places a larger `rootfs` overlapping `0x880000`. If an upgrade/flash does not erase `0x880000`, `preinit` detects a non-JFFS2 / non-`0xffffffff` header on `mtd8` before `80_mount_root` and erases `rootfs_data` cleanly.
- **Kernel Size Trim (`target/linux/realtek/rtl8197f/config-6.6`):**
  - Non-router subsystems (sound/multimedia/HID/BT/DRM/virtualization/debug bloat) were disabled so `vmlinux` stays comfortably below `0x80cf0000` (~1.83 MB compressed `kernel-cs6c.bin`) while leaving optional kmods (`wireguard`, `nft-queue`, `tun`, `nft-tproxy`) buildable as `.ipk` modules with identical `.vermagic`.

---

## 3. Wi-Fi (`rtl8192cd` Linux 6.6 + `wpad-basic-mbedtls` + `rtl8197f-wireless.sh`)

- **2.4 GHz Channels 1..4 and 10..13 Flag Bug (`rtl8192cd_net80211_compat.h`):**
  - In Linux 6.6 `<net/cfg80211.h>`, `IEEE80211_CHAN_NO_HT40PLUS`, `IEEE80211_CHAN_NO_HT40MINUS`, and `IEEE80211_CHAN_NO_OFDM` are `enum` constants (`1<<4`, `1<<5`, `1<<6`), not preprocessor macros.
  - The legacy `#ifndef IEEE80211_CHAN_NO_HT40*` compatibility block always evaluated true and shadowed them with `BIT(0)` (`IEEE80211_CHAN_DISABLED`), `BIT(1)` (`IEEE80211_CHAN_NO_IR`), and `BIT(2)`, causing `hostapd` to reject channels `1..4` (`NO-IR`) and `10..13` (`DISABLED`).
  - Removing those shadowed defines restored all 2.4 GHz channels (`1..13`), and `RTL819x_2GHZ_CH01_11` in `8192cd_cfg80211.h` was updated from 20 to 40 MHz max bandwidth.
- **LuCI Compatibility & Client/STA Mode (`rtl8197f-wireless.sh` & `rtl8197f.mk`):**
  - Replaced `hostapd-mini` with `wpad-basic-mbedtls` (`hostapd` + `wpa_supplicant`) while keeping the `999-mw5-monitor-bridge-vlan-ifaces.patch` EAPOL bridge-VLAN fix.
  - Added `mode='sta'` support (`wpa_supplicant` via `-s`, without `-f` since `CONFIG_DEBUG_FILE` is disabled in OpenWrt's wpad config) so one radio can act as a WPA/WPA2/WPA3-SAE Wi-Fi client (`wwan`) while the other acts as an AP (`br-lan`).
  - Relaxed strict netifd rejections so unsupported LuCI defaults (`txpower`, `channel=auto`, `ieee80211w`, fallback `htmode`) log a warning and apply a safe default instead of failing radio setup.
- **Persistent Wireless Settings Fix (`usr/sbin/mw5-wifi` & `etc/init.d/mw5-wifi`):**
  - Fixed a bug inherited from upstream where `rd05_migrate_wireless()` checked `uci -q show wireless | grep -q "='wifi-device'$"`. OpenWrt `uci show` prints section types unquoted (`=wifi-device`), so the guard always failed at `S98mw5-wifi` on every reboot and overwrote user-edited SSIDs/passwords back to `Openwrt_5GHz` / `Openwrt_2,4GHz`. Matched both unquoted/quoted `wifi-device` and `wifi-iface`, and skipped `wifi reload` at `S98` when sections already exist.
