# OpenWrt 24.10-SNAPSHOT Source Overlay for Xiaomi Mi Router 4A Gigabit Edition (RD05)

Source tree, Device Tree (`DTS`/`DTSI`), kernel drivers, target patches, custom packages, and build configuration for the **Xiaomi Mi Router 4A Gigabit Edition — hardware revision RD05** (Realtek `RTL8197FH-VG` MIPS 24Kc SoC, 128 MB RAM, 16 MB SPI NOR, external `RTL8367D` gigabit switch, `RTL8197G` 2.4 GHz + `RTL8812FE` 5 GHz Wi-Fi).

---

## Credits & Upstream Base

- **Base port & target author:** **[tobyw121](https://github.com/tobyw121)** — [`tobyw121/Openwrt_RTL`](https://github.com/tobyw121/Openwrt_RTL) (branched from commit `890a150`), who created the OpenWrt 24.10 / Linux 6.6 `realtek/rtl8197f` target, RD05 Device Tree, SPI auto-map MTD driver, SwitchCore Ethernet base, and Linux 6.6 `rtl8192cd` port.
- **OpenWrt Project:** OpenWrt 24.10-SNAPSHOT (`Linux 6.6.114`).
- **This overlay:** Hardware NAT completion, bidirectional RGMII link stabilization & watchdog, 7.5 MB JFFS2 overlay expansion, `small_flash` kernel cleanup, 2.4 GHz channel-flag bugfix, and `wpad-basic-mbedtls` Client/STA Wi-Fi support on top of `890a150`.

The complete line-by-line diff against `tobyw121/Openwrt_RTL@890a150` is included in [`patches/rd05-over-upstream-890a150.patch`](patches/rd05-over-upstream-890a150.patch).

---

## Where to Find Key Files (Device Tree, Drivers, Configs)

| Component | Path |
|---|---|
| **Board Device Tree (DTS)** — flash partitions, LEDs, RTL8367D switch, PCIe/WMAC Wi-Fi, Ethernet | [`target/linux/realtek/dts/rtl8197f_xiaomi_r4-rd05.dts`](target/linux/realtek/dts/rtl8197f_xiaomi_r4-rd05.dts) |
| **SoC Device Tree (DTSI)** | [`target/linux/realtek/dts/rtl8197f.dtsi`](target/linux/realtek/dts/rtl8197f.dtsi) |
| **Kernel configuration (`6.6.114`)** | [`target/linux/realtek/rtl8197f/config-6.6`](target/linux/realtek/rtl8197f/config-6.6) |
| **Image recipe (`cs6c` kernel, `rootfs`, `sysupgrade`, packages)** | [`target/linux/realtek/image/rtl8197f.mk`](target/linux/realtek/image/rtl8197f.mk) |
| **SoC SwitchCore / Ethernet / HW-NAT driver** | [`target/linux/realtek/files-6.6/drivers/net/ethernet/rtl8197f_rtknet.c`](target/linux/realtek/files-6.6/drivers/net/ethernet/rtl8197f_rtknet.c) |
| **RD05 OEM Switch / Pinmux Preinit** | [`target/linux/realtek/files-6.6/drivers/net/ethernet/rtl8197f_rd05_oem_switch_preinit.c`](target/linux/realtek/files-6.6/drivers/net/ethernet/rtl8197f_rd05_oem_switch_preinit.c) |
| **External Switch DSA driver (`RTL8367D` / `RTL8365MB`)** | [`target/linux/realtek/files-6.6/drivers/net/dsa/realtek/rtl8365mb.c`](target/linux/realtek/files-6.6/drivers/net/dsa/realtek/rtl8365mb.c) |
| **SPI-NOR auto-map MTD driver** | [`target/linux/realtek/files-6.6/drivers/mtd/maps/rtl8197f-spirom.c`](target/linux/realtek/files-6.6/drivers/mtd/maps/rtl8197f-spirom.c) |
| **First-boot stale overlay cleanup hook** | [`target/linux/realtek/base-files/lib/preinit/79_rd05_clean_overlay`](target/linux/realtek/base-files/lib/preinit/79_rd05_clean_overlay) |
| **Wi-Fi kernel driver (`rtl8192cd` Linux 6.6 port)** | [`package/kernel/rtl8192cd-rtl8197f/`](package/kernel/rtl8192cd-rtl8197f/) |
| **Wi-Fi netifd / LuCI adapter (AP + Client/STA)** | [`package/network/config/rtl8197f-rd05-base/files/lib/netifd/rtl8197f-wireless.sh`](package/network/config/rtl8197f-rd05-base/files/lib/netifd/rtl8197f-wireless.sh) |
| **RGMII runtime tuning config (`SSC=0`)** | [`package/network/config/rtl8367d-compat/files/rd05-rgmii.conf`](package/network/config/rtl8367d-compat/files/rd05-rgmii.conf) |
| **OpenWrt build `diffconfig` & package manifest** | [`configs/rd05.diffconfig`](configs/rd05.diffconfig), [`configs/rd05-packages.manifest`](configs/rd05-packages.manifest) |
| **Engineering & silicon debugging notes** | [`NOTES.md`](NOTES.md) |

---

## How to Build from Scratch

1. Clone the upstream base repository at commit `890a150`:
   ```bash
   git clone https://github.com/tobyw121/Openwrt_RTL.git
   cd Openwrt_RTL
   git checkout 890a150
   ```
2. Update and install OpenWrt feeds:
   ```bash
   ./scripts/feeds update -a
   ./scripts/feeds install -a
   ```
3. Apply this RD05 source overlay (either via the unified patch or by copying this directory over the tree):
   ```bash
   git apply /path/to/OpenWRT_RD05_Source/patches/rd05-over-upstream-890a150.patch
   ```
   *(Note: if overlaying directories directly instead of `git apply`, remember to remove the deleted legacy `325`/`327`/`328`/`330`–`334`/`336` DSA patches in `target/linux/realtek/patches-6.6/`, since `rtl8365mb.c` and `realtek-smi.c` are provided directly in `files-6.6/`.)*
4. Apply the build config and compile:
   ```bash
   cp /path/to/OpenWRT_RD05_Source/configs/rd05.diffconfig .config
   make defconfig
   make -j$(nproc)
   ```
5. Built images will appear in `bin/targets/realtek/rtl8197f/`:
   - `openwrt-realtek-rtl8197f-xiaomi_r4_rd05-squashfs-kernel-cs6c.bin`
   - `openwrt-realtek-rtl8197f-xiaomi_r4_rd05-squashfs-rootfs.bin`
   - `openwrt-realtek-rtl8197f-xiaomi_r4_rd05-squashfs-sysupgrade.bin`

> **Memory / Load Address Constraint:** The stock `bootmiwifi` bootloader loads the compressed kernel payload at `RTL8197F_LOADADDR = 0x80cf0000`. Keep the uncompressed `vmlinux.elf` LOAD end strictly below `0x80cf0000` (check with `readelf -l build_dir/.../vmlinux`), otherwise the self-extracting LZMA loader will overwrite itself before jumping to the kernel.
