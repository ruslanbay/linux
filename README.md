# 2026-12-30 01:08 CET — [ruslanbay/linux](https://github.com/ruslanbay/linux) — Galaxy S9 (starlte) kernel

Mainline-based Linux 7.2.15 kernel for the Samsung Galaxy S9 (SM-G960F).

## 2026-12-30 01:08 CET — [ruslanbay/linux](https://github.com/ruslanbay/linux) — Baseline and provenance

1. **Initial kernel baseline:** [Linux 7.2.14](https://github.com/ruslanbay/linux/commit/e09610b541f2725a6382137c168e4efe208917c3).
2. **S9 port reference:** [pulpoff/linux-starlte](https://github.com/pulpoff/linux-starlte). The current branch history runs from [f90aba6](https://github.com/ruslanbay/linux/commit/f90aba6ab57ca339b88d7274fab13c6e375a772a) to [93b7d16](https://github.com/ruslanbay/linux/commit/93b7d16801d21d0a3bcd7f6bf916d3f8d77eebcd).

Note: f90aba6 imports the Exynos990 / Galaxy S20 FE baseline from `pulpoff/linux-r8s`; the Galaxy S9-specific changes follow it.

## 2026-12-30 01:08 CET — [SheroAbi/galaxy-s9plus-mainline-linux](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux) — S9+ comparison

Compared the S9+ mainline port and `star2lte` DTS against this S9 tree.

- **SRAM bounds handling:** `sram_u8()` and `sram_u16()` assign from `w` even when `sram_u32()` returns an error, so they can read an uninitialized local. Return on error before assigning the output. [S9 commit](https://github.com/ruslanbay/linux/commit/4a135b1db1410a48bf161115e35d46f12683a3f5) · [source lines 641–668](https://github.com/ruslanbay/linux/blob/4a135b1db1410a48bf161115e35d46f12683a3f5/drivers/cpufreq/exynos9810-cpufreq.c#L641-L668).

- **Charge-behaviour control:** consider exposing `POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR` (`AUTO` / `INHIBIT_CHARGE`) for userspace charge limiting. Track the userspace inhibit state separately and combine it with the existing hot/cold battery stops; `AUTO` must never re-enable charging while a thermal stop is active. [Current S9 charger](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/power/supply/max77705_charger.c) · [S9+ reference commit](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux/commit/7bf33135849df9d757e380b0ffdf43d4b6c1b3ec) · [reference implementation](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux/blob/7bf33135849df9d757e380b0ffdf43d4b6c1b3ec/src/soc/max77705_charger.c#L415-L496).

## 2026-12-30 01:08 CET — [dotcomdomain/crownlte-linux-6.12](https://github.com/dotcomdomain/crownlte-linux-6.12) — CrownLTE Exynos9810 comparison

Compared the imported CrownLTE drivers with the active S9 drivers and DTS. Follow-ups:

- **ADC:** port the Exynos9810-specific 12-channel, per-conversion reset/setup/teardown path from [Crown's ADC driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/dotcomdomain/crownlte-linux-6.12/drivers/iio/adc/exynos_adc.c), then bind the S9 CMGP ADC as `samsung,exynos9810-adc` instead of `samsung,exynos990-adc`. Keep S9 thermistor channels 4/3/1 and the existing NTC tables; validate battery, charger and USB thermal zones.

- **SysMMU:** audit the Exynos9810 legacy-v7 path for PTE encoding, CFG/EAP, range TLB invalidation and fault decoding. If confirmed on S9, add the 9810-specific handling and bind MFC0/MFC1/AUD accordingly. Do not copy Crown's ABOX-only fault sink/hold/recovery code. [Crown reference](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/dotcomdomain/crownlte-linux-6.12/drivers/iommu/exynos-iommu.c).

- **PCIe DMA:** the S9 BCM4361 host has no PCIe IOMMU or `dma-ranges` and currently sets no downstream DMA ceiling. Review [Crown's PCI fixup](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/dotcomdomain/crownlte-linux-6.12/drivers/pci/controller/dwc/pcie-exynos9810.c); if the S9's 4.9 constraints match, set `bus_dma_limit = DMA_BIT_MASK(32)` and disable async suspend for devices below this host. Validate Wi-Fi DMA and system suspend/resume on starlte before enabling.

- **C2/MCT:** keep Crown's staged C2 implementation out of the S9 baseline until per-core PSCI entry, MCT broadcast wakeups and recovery have been validated on starlte hardware.

## 2026-12-30 01:08 CET — [exynos-linux/samsung-gtactive3](https://github.com/exynos-linux/samsung-gtactive3) — GT Active3 Exynos9810 comparison

Compared the imported 178-file snapshot with the active S9 kernel. The tablet tree is a reference implementation, not a drop-in replacement. Prioritize shared SoC code and preserve S9-specific DTS, clocks, PMIC mappings, thermal policy and driver quirks.

- **HSI2C controller support — port and validate:** our S9 DTS describes several Exynos9810 HSI2C controllers as `samsung,exynosautov9-hsi2c`. The [Exynos9810 HSI2C patch](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0021-i2c-exynos5-Add-Exynos9810-support.patch) adds the correct FIFO variant, Exynos9810 timing calculation and USI reset release at probe/resume. Port the controller variant into [our active driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/i2c/busses/i2c-exynos5.c), add its binding, then switch only verified S9 HSI2C nodes in [the S9 DTS](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/arch/arm64/boot/dts/exynos/exynos9810-starlte.dts). Check which USI wrappers are controlled by a separate USI node before releasing reset from the HSI2C driver. Test PMIC, touch, camera and sensor buses at their existing S9 rates, including system resume.

- **Panfrost AArch64 page tables — small, high-value candidate:** [patch 0151](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0151-drm-panfrost-Use-AArch64-page-tables-on-the-Exynos98.patch) sets `GPU_QUIRK_FORCE_AARCH64_PGTABLE` for Exynos9810 Mali-G72. Merge that quirk into [our existing Exynos9810 Panfrost match data](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/gpu/drm/panfrost/panfrost_drv.c#L1087-L1095), **without removing** the S9's existing `panfrost_gpu_exynos9810_quirk` vendor quirk or changing its power-domain/supply configuration. Validate GPU page faults, rendering and suspend/resume. [Patch 0150](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0150-drm-panfrost-Unmask-the-MMU-interrupts-at-init.patch), which unmasks MMU interrupts in `panfrost_mmu_init()`, is conditional: investigate only if the target configuration can run without runtime PM; do not apply it blindly to the normal mobile PM configuration.

- **Exynos9810 clock controller — strategic, incremental port:** the snapshot adds [`clk-exynos9810.c`](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/exynos-linux/samsung-gtactive3/drivers/clk/samsung/clk-exynos9810.c), [clock IDs](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/exynos-linux/samsung-gtactive3/include/dt-bindings/clock/samsung,exynos9810.h) and a [DT binding](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/exynos-linux/samsung-gtactive3/Documentation/devicetree/bindings/clock/samsung,exynos9810-clock.yaml). Our S9 DTS currently documents several fixed-clock stubs and the private `s9p,clock-gates` workaround as temporary substitutes for a 9810 CMU driver. Port the CCF driver and bindings, then migrate one S9 consumer at a time and remove only the now-redundant workaround registers. Keep CMU_TOP and CMU_APM untouched because ACPM relies on them; leave manual leaf gates disabled until each consumer and suspend/resume path is verified. This is a staged infrastructure project, not a wholesale replacement of the S9 clock setup.

- **Exynos9810 PMU / CPU idle / hotplug — investigate before enabling:** our [PMU driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/soc/samsung/exynos-pmu.c) has no explicit `samsung,exynos9810-pmu` match data today; the S9 PMU node therefore falls back to the Exynos7 match. The imported [9810 PMU implementation](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/exynos-linux/samsung-gtactive3/drivers/soc/samsung/exynos-pmu.c) adds Exynos9810 interrupt-bit mapping, ACPM event handling, retention setup and late Mongoose-cluster offline sequencing. Determine which of these are required on starlte before adding an explicit 9810 data path. When adapting the shared callbacks, retain patch 0145's correction to write `GS101_CPU_INFORM(cpu)` using the callback's target CPU rather than `smp_processor_id()`. Preserve our [existing S9 CPUCL1 early-init helper](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/soc/samsung/exynos9810-cpucl1.c); do not copy the imported 774-line experimental CPUCL1 bring-up/debug module. Test CPU4–CPU7 bring-up, C2 entry/exit, hotplug, warm reboot and suspend/resume on S9 hardware before enabling any new power sequence. [Patch 0145](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0145-fixup-soc-samsung-exynos-pmu-CPU-idle-and-hotplug-hi.patch).

- **UFS host and PHY — reference only for now:** [patch 0004](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0004-phy-samsung-ufs-Add-Exynos9810-UFS-PHY-support-WIP.patch) adds Exynos9810 PMA calibration and CDR lock handling; [patch 0005](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0005-scsi-ufs-exynos-Add-Exynos9810-support-WIP.patch) adds host-controller quirks and link/power sequences. These are marked WIP and include bring-up parameters and register dumps. Compare the calibrated settings with the S9 UFS controller/PHY revision, then port only verified constants and required sequencing. Validate cold boot, link startup, HS-G3, hibernation, runtime/system resume and storage I/O before using any of it.

- **MAX17042 / MAX77705 charging — do not transplant tablet policy:** our [MAX17042 driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/power/supply/max17042_battery.c) already has host-temperature reporting from the S9 battery thermal zone; patch 0147 is not a missing feature to copy. Patch [0146](https://github.com/exynos-linux/samsung-gtactive3/blob/main/patches/linux/0146-power-supply-max77705-Limit-charging-by-battery-temp.patch) uses GT Active3 battery temperature thresholds, float voltage and current limits. Do not copy those values or replace our [S9 MAX77705 charger/AICL implementation](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/power/supply/max77705_charger.c). Keep the separate S9 charge-behaviour API proposal above as the relevant userspace feature.

- **TMU — retain the S9 implementation:** our [Exynos9810 TMU driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/thermal/samsung/exynos9810-tmu.c) implements the S9 sensor groups, Mongoose balance policy and cpufreq QoS limits. The imported [GT Active3 TMU driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/exynos-linux/samsung-gtactive3/drivers/thermal/samsung/exynos9810_tmu.c) is a different, simpler implementation. Do not replace the S9 driver with it; reuse only a clearly isolated low-level fix if a specific defect is found.

- **Do not import tablet board support:** leave the GT Active3 DTS/overlays, RAM reservations, touchscreen/panel/Wacom, BCM4775 sensor hub, camera sensors, RT5665/RT5510 audio, pogo/OTG and battery topology in the reference directory. Those are board-specific and must not displace S9 memory layout, panel, camera, audio, connector, PMIC or thermal configuration.

## 2026-12-30 — [9810-linux/linux-exynos9810](https://github.com/9810-linux/linux-exynos9810) — Actionable improvements for starlte

- **Exynos9810 UART support and early console — worthwhile shared-code port:** R7 adds an Exynos9810 serial profile based on the existing Exynos common UART data, an OF match for `samsung,exynos9810-uart`, a platform ID, and an `OF_EARLYCON_DECLARE` using the Samsung Exynos UART register layout. It also adds the compatible to the [Samsung UART binding](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/9810-linux/linux-exynos9810/Documentation/devicetree/bindings/serial/samsung_uart.yaml#L24-L34). Our active [Samsung serial driver](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/tty/serial/samsung_tty.c) does not currently have this Exynos9810 match or earlycon declaration. Port the small driver-data / OF-match / earlycon additions and the binding entry. Add a starlte UART node only after confirming its base address, interrupt, clock wiring and pin route from the S9 stock DTB. R7's `gpp3-2/gpp3-3` `uart0_bus` pin group is board-derived; do not copy it without S9 confirmation. Earlycon can be brought up independently for boot diagnostics, but normal TTY operation still needs a valid clock source. [R7 serial-driver additions](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/9810-linux/linux-exynos9810/drivers/tty/serial/samsung_tty.c#L2490-L2535) · [R7 OF match and earlycon](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/9810-linux/linux-exynos9810/drivers/tty/serial/samsung_tty.c#L2620-L2665) · [R7 pinctrl addition](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/9810-linux/linux-exynos9810/arch/arm64/boot/dts/exynos/exynos9810-pinctrl.dtsi).

- **Exynos9810 watchdog DT binding — direct, low-risk schema fix:** R7 adds `samsung,exynos9810-wdt` to the [Samsung watchdog binding](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/9810-linux/linux-exynos9810/Documentation/devicetree/bindings/watchdog/samsung-wdt.yaml#L18-L31). The active [S9 DTS already uses this compatible](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/arch/arm64/boot/dts/exynos/exynos9810-starlte.dts#L930-L938), and the [S9 watchdog driver already has the Exynos9810-specific match data](https://github.com/ruslanbay/linux/blob/v7.2.15-starlte/drivers/watchdog/s3c2410_wdt.c#L390-L430). Add the compatible to the active schema only; keep the S9 driver implementation and its cluster-0 PMU bit-24 handling unchanged. Do not copy R7's mapping to the generic Exynos7 watchdog data. Validate with `dt_binding_check` and `dtbs_check`, then confirm both S9 watchdog nodes and the cluster-0 sleep-guard path.


## 2026-12-30 — Cross-project Galaxy S9 hardware support matrix

This comparison is an evidence summary of the five reference projects. The hardware rows name the **Galaxy S9 starlte (SM-G960F)** components. Status in each column describes evidence for that repository's own target device; it is not automatically evidence of S9 compatibility.

### Kernel versions and targets

| Kernel repository | Kernel version | Actual target |
|---|---:|---|
| [pulpoff/linux-starlte](https://github.com/pulpoff/linux-starlte) | **7.2.15** | Galaxy S9, SM-G960F (starlte) |
| [SheroAbi/galaxy-s9plus-mainline-linux](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux) | **7.1.0** | Galaxy S9+, SM-G965F (star2lte) |
| [dotcomdomain/crownlte-linux-6.12](https://github.com/dotcomdomain/crownlte-linux-6.12) | **6.12.93** | Galaxy Note9, SM-N960F (crownlte) |
| [exynos-linux/samsung-gtactive3](https://github.com/exynos-linux/samsung-gtactive3) | **7.3.0 base** (f47d223) + project patch series | Galaxy Tab Active3, SM-T570 Wi-Fi; the SM-T575 LTE variant is not validated |
| [9810-linux/linux-exynos9810](https://github.com/9810-linux/linux-exynos9810) | **7.2.0-rc4** | General Exynos9810 kernel with a minimal starlte device tree |

The versions are taken from the projects' README or kernel Makefile. GT Active3's base commit is [upstream Linux f47d223](https://github.com/torvalds/linux/commit/f47d223), whose [Makefile](https://github.com/torvalds/linux/blob/f47d223/Makefile) identifies Linux 7.3.0.

### Hardware support matrix

| Galaxy S9 hardware / component | [pulpoff 7.2.15](https://github.com/pulpoff/linux-starlte) | [Shero 7.1.0](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux) | [Crown 6.12.93](https://github.com/dotcomdomain/crownlte-linux-6.12) | [GT Active3 7.3.0](https://github.com/exynos-linux/samsung-gtactive3) | [9810-linux 7.2-rc4](https://github.com/9810-linux/linux-exynos9810) |
|---|:---:|:---:|:---:|:---:|:---:|
| Exynos9810 CPU topology — 4× M3 + 4× A55 | ✅ | ✅ | ◇ | ✅ | ◇ |
| CPU frequency scaling / DVFS | ? | ✅ | ◇ | ✅ | — |
| Mali-G72 MP18 GPU / Panfrost | ✅* | ✅ | ◇ | ✅ | — |
| DECON / DSI display controller | ✅ | ✅ | ◇ | ◐ | — |
| S6E3HA8 AMOLED panel / brightness | ✅ | ? | ◇ | ≠ | — |
| S6SY761 touchscreen | ✅ | ✅ | ◇ | ≠ | — |
| UFS 2.1 internal storage | ✅ | ✅ | ◇ | ✅ | — |
| microSD controller / card slot | — | ? | ◇ | ◐ | — |
| BCM4361 PCIe Wi-Fi | ✅ | ✅ | ? | ≠ | — |
| BCM4361 Bluetooth over UART | ◐ | — | ? | ≠ | — |
| Rear S5K2L3 camera | ✅ | — | ? | ≠ | — |
| Front S5K3H1 camera | ✅ | — | ? | ≠ | — |
| BCM4775 sensor hub / accelerometer / gyro | ✅ | ? | ◇ | ◐ | — |
| A-Box audio / MAX98512 amplifiers | ◐ | — | ◇ | ≠ | — |
| S3NRN82 NFC | ◐ | ? | ? | ≠ | — |
| MFC hardware video decode / encode | ✅ | ? | ? | ? | — |
| Shannon modem / LTE registration | ✅ | — | ? | — | — |
| Mobile data | ◐ | — | ? | — | — |
| GNSS / GPS | — | ? | ? | ≠ | — |
| USB-C device mode / USB gadget | ✅ | ✅ | ◇ | ◐ | — |
| USB-C host / OTG | — | ? | ◇ | ◐ | — |
| DisplayPort Alt Mode / HDMI output | ✅ | ? | ? | ? | — |
| MAX77705 charger + MAX17042 fuel gauge | ✅ | ✅ | ◇ | ◐ | — |
| Thermal management / TMU | ✅ | ✅ | ◇ | ◐ | — |
| RTC / alarm wake-up | ✅ | ? | ? | ✅ | — |
| Exynos watchdog | ✅ | ✅ | ◇ | ? | — |
| Light sleep / suspend-to-idle | ✅ | — | ◇ | ◐ | — |
| Deep sleep / suspend-to-RAM | ◐ | — | ◇ | — | — |
| Hardware keys / GPIO buttons | ✅ | ? | ◇ | ◐ | ◇ |
| Vibrator / haptic feedback | ✅ | ? | ◇ | ◐ | — |
| Flash LED / torch | ✅ | ? | ◇ | ◇ | — |
| Always-on display / panel low-power mode | ✅ | ? | ◇ | ≠ | — |
| Fingerprint reader | — | ? | ? | — | — |

### Legend

- **✅** — Tested and working on that repository's target device.
- **◐** — Partially working or has documented limitations.
- **◇** — Driver or device-tree implementation exists, but hardware operation is not established.
- **≠** — The repository's target uses a different physical component from the Galaxy S9 component named in that row.
- **—** — Explicitly absent, not implemented, or reported not working.
- **?** — Insufficient evidence to classify.
- **\*** — The GPU has known rendering artefacts or occasional faults.

**Interpretation and limitations:**

- Only the **pulpoff** column is a direct Galaxy S9 starlte result. A check mark in the Shero or GT Active3 column means tested on the S9+ or tablet, respectively; it does not prove S9 operation.
- The GT Active3 uses several different peripherals: its 8-inch TFT/Himax touchscreen, BCM4375 wireless chip, camera sensors, RT5665/RT5510 audio parts and S3FWRN5 NFC are not the S9 components. Its SoC-level results remain useful references.
- CrownLTE's current [integration-16 status](https://github.com/dotcomdomain/crownlte-linux-6.12/blob/main/Documentation/crownlte/integration-16.md) explicitly says **build only; nothing here has run on the phone**. Its ◇ marks therefore describe code/device-tree presence, not working hardware.
- The [9810-linux S9 DTS](https://github.com/9810-linux/linux-exynos9810/blob/master/arch/arm64/boot/dts/exynos/exynos9810-starlte.dts) contains CPU topology inherited from the SoC description, a simple bootloader framebuffer and GPIO keys. It does not configure the S9 DECON/DSI controller or AMOLED panel; the framebuffer is not a native display-driver implementation.
- The Pulpo feature list documents the CPU cores running at stock frequencies and the APM's busy-core limits, but does not explicitly establish CPU DVFS as a tested feature; that cell is therefore ?. Its separate partial states include Bluetooth scanning without pairing validation, NFC chip operation without tag reads, and deep sleep whose full-system resume remains in progress.

Evidence: [Pulpo S9 feature status](https://github.com/pulpoff/linux-starlte/blob/main/README.md#features) · [Shero S9+ feature status](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux#-what-works) and [known issues](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux/blob/main/docs/06-known-issues.md) · [CrownLTE integration 16](https://github.com/dotcomdomain/crownlte-linux-6.12/blob/main/Documentation/crownlte/integration-16.md) · [GT Active3 hardware status](https://github.com/exynos-linux/samsung-gtactive3/blob/main/docs/STATUS.md) and [hardware inventory](https://github.com/exynos-linux/samsung-gtactive3/blob/main/HARDWARE.md) · [9810-linux kernel Makefile](https://github.com/9810-linux/linux-exynos9810/blob/master/Makefile).
