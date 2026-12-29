Linux 7.2.15 for the Samsung Galaxy S9 (starlte, SM-G960F)
==========================================================

Mainline Linux for the Samsung Galaxy S9 (SM-G960F, codename starlte, Exynos 9810). It runs the phone on
**[VibeOS](https://github.com/pulpoff/vibeos)** (Debian with VibeOS's GNOME Shell), booted by U-Boot from the
phone's own storage, with TWRP kept in the recovery partition. Most of the phone works: the display at FHD+, the
GPU, all eight cores at stock speed with stock's thermal limits, Wi-Fi, Bluetooth, the sensors, the cameras, sound,
charging, hardware video, HDMI over USB-C, the always-on display, NFC's chip, the RTC and light sleep; deep sleep
is in progress. Calls have no audio yet, mobile data is not reliable, and there is no GPS. See "Features" below, and read
"Installing it" before you try it.

The tree is stable **v7.2.15** (the first commit, the same one as in
[pulpoff/linux-r8s](https://github.com/pulpoff/linux-r8s)), then the Galaxy S20 FE (r8s, Exynos 990) tree as
VibeOS 0.2.5 ships it, as one commit, and then the Galaxy S9 changes, one commit per change or feature. Many of
the S9's drivers are SheroAbi's, from the Galaxy S9+ port [galaxy-s9plus-mainline-linux](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux)
(GPL-2.0), with their notes and authors kept; the A-Box audio driver is the Galaxy Tab Active3 port's; the panel
code is written from Samsung's own Galaxy S9 kernel; others come from the Galaxy S10e's and S20 FE's trees. The
device tree is `arch/arm64/boot/dts/exynos/exynos9810-starlte.dts` in this tree: the kernel boots with it, inside
the boot image's FIT.

7.2.15 is the last 7.2 stable release, and this tree stays on it, as the S10e and S20 FE trees do. Use the
`main` branch; updates are commits on it. `mobian/` holds the rest: U-Boot, the boot image tools, the initramfs,
the kernel configuration and the root file system settings (see `mobian/` below).

Releases
========

VibeOS 0.3.1 (vibeos-0.3.1-starlte.zip, with vibeos-device-starlte 0.3.1+2): its boot image is built from tag
`s9-0.3.1-2`, the kernel code of stage 4i12o with Night Light and panfrost's Exynos 9810 coherency quirk, and the
release's initramfs, configuration and boot image tools in `mobian/release-0.3.1/` (see its README). Tag
`s9-0.3.1` is the first published zip's (0.3.1+1, stage 4i12o).

New in this version
===================

Night Light and the GPU's coherency (2026-12-28), after 4i12o:

* **Night Light**, from Samsung's own tables: the panel's mDNIe in night mode, as stock's blue light filter. The
  panel's CRTC takes GNOME's GAMMA_LUT and picks stock's nearest level (4900 K to 2500 K); a level is sent between
  frames, and only when it changes.
* **The GPU's coherency and bus settings as stock's kbase sets them** (COHERENCY_ENABLE to none, L2_MMU_CONFIG's
  external read and write limits off), after every reset and power-up. The short bursts of doubled or torn
  pictures while scrolling are still being worked on.

Stage 4i12o (2026-12-28), after 4i12 (2026-12-26):

* **The GPU on this chip's own voltages.** Each GPU step runs on the voltage of the APM firmware's own table
  (725 mV at 572 MHz, 687.5 at 455, 618.75 at 260), where every step ran on 950 mV, at which the GPU's PLL failed
  to lock now and then and the GPU faulted (artefacts on the screen). Panfrost powers the GPU off as Samsung's
  kbase driver does: the caches cleaned first, then a wait for each block to be off.
* **The display:** a page flip's event goes out only once the flip has latched, so the compositor no longer draws
  into the buffer the panel is still being sent; DECON is put at rest for system sleep, as stock does.
* **Deep sleep, in progress:** what SYS_SLEEP takes with it put back (the PERIC dividers, the pins' power-down
  state, the Bluetooth UART's latched interrupt, the PCIe link to Wi-Fi), the cluster-0 watchdog as an optional
  sleep guard, stock's TMU switch-off and pmucal_lpm_init rows behind parameters, and logs at the SYS_SLEEP call.

Stage 4i12 (2026-12-26), after 4i10e (2026-12-25):

* **Deep sleep, in progress.** Suspend to RAM through Samsung's own system power mode, SYS_SLEEP (the firmware
  has no PSCI SYSTEM_SUSPEND): the steps of Samsung's flexpmu tables, the RTC as a wake-up source, MIF kept up,
  and what the sleep takes with it put back after it (the TOP domain's pins, the watchdog, the boot's clock
  gates). UFS goes link-off for it, and a cluster's last core hints its cluster down as Samsung's kernel does.
  Verified from a minimal system (the rescue shell): 6 of 6 hands-off cycles, woken by the RTC. The full
  system's resume is still work in progress.
* **Cameras:** autofocus (the AK7374 and AK7372 lenses) and the rear camera's colours (it is GRBG, as stock says).
* **Call audio, in progress:** the A-Box starts in the identity domain so that media bypasses its SysMMU, the
  Calliope DSP's clock (dvfs_aud) and gears through the APM, its registers put back after it, a handset call's
  routing, and the earpiece's own level in a call.
* The codec's LDO33 and LDO34 through ACPM, so that it comes back after a hard restart.

The earlier version (stage 4i10e) brought all eight cores, stock's thermal limits, sound, Bluetooth, the sensors,
the cameras, NFC, the RTC, charging with USB PD, the modem, hardware video, HDMI over USB-C, the always-on
display, light sleep, kernel modules, and the panel code written from Samsung's own Galaxy S9 kernel.

Features
========

**works** (tested on the test phone), **partial** (some of it works, see the note), **not yet**.

| Part | State | Notes |
| --- | --- | --- |
| Display | works | the 1440x2960 S6E3HA8 AMOLED at FHD+ by default: 1080x2220, scaled up by the panel itself as stock's "Screen resolution" (`s9p_decon.fhd=0` keeps 1440x2960). Up to 60 flips a second, the brightness as a backlight device |
| Night Light | works | the panel's own night mode (its mDNIe, Samsung's tables), set from GNOME's Night Light: seven of stock's levels, 4900 K to 2500 K |
| Touchscreen | works | S6SY761 |
| GPU | works | Mali-G72 MP18 through Panfrost: OpenGL 3.1 and OpenGL ES 3.1 (Mesa), 260 to 572 MHz. Mesa's AFBC is off (`mobian/rootfs/etc/environment`). No Vulkan. An occasional job fault in the launcher and the terminal |
| CPUs | works | all eight cores at stock speed: four Cortex-A55s up to 1794 MHz and four Mongoose M3s up to 2704 MHz under stock's busy-core limit (2704 MHz with one busy core, 2314 with two, 1794 with three or four), from the APM firmware's own table. CPU hotplug |
| Thermal | works | stock's zones and trips for the M3s, the A55s and the GPU; the M3 zone as Samsung's APM plugin reads it, power_allocator with the ECT's PID constants |
| Wi-Fi | works | BCM4361 on PCIe (brcmfmac), the firmware from the phone's own `/vendor` |
| Bluetooth | works | the BCM4361's Bluetooth on UART_BT; the phone's own address is set from its EFS by userspace, and a scan sees devices. Pairing not tried yet |
| Sensors | works | the BCM4775 hub on its own SPI controller: accelerometer, ambient light, proximity and compass (iio-sensor-proxy), the gyroscope and the barometer as IIO devices |
| Cameras | works | the rear S5K2L3 (12 MP) and the front S5K3H1 (8 MP) in VibeOS's Camera app through libcamera's software ISP, about 30 fps, previews upright, with autofocus (the AK7374 and AK7372 lenses). The rear uses Samsung's own colour matrices; the front's colours are not calibrated yet |
| Torch | works | the rear flash LED (white:flash), on and off from the shade |
| Vibrator | works | the MAX77705's haptic driver |
| Keys | works | power, volume, and Bixby as VibeOS's side key |
| Charging | works | the MAX77705's charger and fuel gauge: USB PD at 9 V at stock's 15 W (5 V while the charger is hot), BC1.2 and Type-C currents at stock's values, the battery level shown as stock shows it, temperature stops. Samsung AFC and QC fast charging are off |
| Video | works | the MFC (v12.0): decoding and encoding in hardware through GStreamer's v4l2 elements; H.264, HEVC, VP9 and VP8 decode bit-exact. The firmware is the phone's own |
| HDMI | works | the picture over USB-C (DisplayPort alternate mode, a second display pipe on DECON2): the desktop on a TV at 1080p60 |
| HDMI audio | partial | the DisplayPort's own test tone plays on the TV; its sound card is not in this tree yet |
| Always-on display | works | the panel's low power mode at 2, 10, 30 or 60 nits through an `lpm` file, as VibeOS's shell uses it on the Galaxy S10e (it needs a udev rule giving `lpm` to the video group) |
| Media audio | partial | the loudspeaker and the earpiece (both MAX98512 amplifiers) at Samsung's media levels and both microphones work, through the A-Box's direct path; headphone playback is not checked yet (the jack's detection works) |
| Calls | partial | the modem registers, and calls ring, answer and hang up. Call audio is in progress: the A-Box's voice firmware (Calliope) boots for a call from debugfs, with its clock set through the APM, and a call stayed up with it; the earpiece and microphone routing is written but not finished |
| Mobile data | partial | the LTE session comes up and DNS works, but traffic stalls after the first exchange (under investigation) |
| Modem | works | the Shannon CP boots by itself at boot and registers on LTE (the `exynos9810-cp` module, booted by VibeOS's modem service, which is not in this repository) |
| NFC | works (the chip) | the S3NRN82 powers up and down as `nfc0`; no tag read yet |
| RTC | works | keeps UTC across reboots; its alarm wakes the phone from sleep |
| Light sleep (s2idle) | works | woken by the RTC; Wi-Fi is taken down around it by userspace. Battery drain not measured yet |
| Deep sleep (suspend to RAM) | partial | through Samsung's SYS_SLEEP (the AP only, MIF kept up): verified from a minimal system (the rescue shell), 6 of 6 hands-off cycles woken by the RTC; the full system's resume is work in progress. Battery drain not measured yet |
| GNSS | not yet | the engine runs, but hears no satellites (suspected hardware) |
| Fingerprint | not yet | runs in TrustZone only on stock |
| USB | works | device mode (DWC3): USB networking and a serial port from the initramfs on. USB host mode not yet |
| Storage | works | UFS 2.1 (HS-G3, 2 lanes, all five LUs) |
| Watchdog | works | cluster 1's watchdog, armed (60 s) early in the kernel's boot and fed by systemd every 30 s: a hung phone resets by itself, into TWRP |
| Crash logs | works | the kernel log of a panic survives in pstore (ramoops in Samsung's debug-snapshot area) |
| Reboot | works | normal, TWRP and Download mode through the PMU's reboot reason register |
| Logo | works | the VibeOS logo at power-on (`mobian/tools/make-logo-starlte.py`) |

Not done besides: the microSD slot, SMS and USSD, the heart-rate sensor (its driver is in, not checked against a
reading), the cover's hall sensors, wireless charging and the iris scanner. There is no 9810 clock driver: the
kernel keeps the clocks and power domains as S-Boot set them (`clk_ignore_unused pd_ignore_unused`), a few gates
are opened by a `clock-gates` node, and idle blocks are not clock-gated.

Known issues
============

* **A white bar at the bottom of the screen during boot,** 2 to 3 s after S-Boot's logo, until the shell's first
  frame.
* **When the phone sleeps is VibeOS's choice, not systemd's:** `mobian/rootfs/` masks systemd's sleep targets and
  has logind ignore the keys that would suspend (the first boots came back from suspend with UFS dead), so the
  phone sleeps only when VibeOS's sleep daemon or `rtcwake` asks. With the screen off and awake it draws about
  400 mA.
* **The initramfs is a bring-up one.** While it runs (a few seconds at every boot, and for good when it cannot
  start the root), it serves root shells over USB without a password: telnet and SSH on 10.66.9.1 and a shell on
  the USB serial port. U-Boot passes `starlte.debug`, which makes the initramfs reset into TWRP if the root has
  not touched `/run/starlte-stay` within 15 minutes; `starlte-reached.service` (`mobian/rootfs/`) does that once
  the graphical session is up. Leave the service out and the phone goes back to TWRP after 15 minutes.

Installing it
=============

**Read this first.** Unlocking erases the phone and trips Samsung's Knox warranty fuse for good (Samsung Pay,
Secure Folder and some banking apps stop working, even after relocking). The split below erases Android's data
and internal storage. The `EFS` partition holds the phone's IMEI and radio calibration: lose it and the phone
has no mobile network, which is why the backups come first. A broken boot image is not a brick: Download mode
and TWRP stay reachable by keys, and the stock firmware in Odin (with its PIT) puts everything back. The steps
are the ones the test phone went through; there is no install zip for the S9 yet.

1. **Unlock.** In Android: Settings, Developer options, OEM unlocking. Then Download mode (power off, then hold
   Volume Down + Bixby + Power with USB plugged in), and a long press of Volume Up unlocks (this erases the
   phone). Set Android up once, online, so KnoxGuard leaves its "Prenormal" state; until then Download mode
   refuses unofficial images.
2. **TWRP** (3.7.0 for starlte) into the recovery partition with [heimdall](https://glassechidna.com.au/heimdall/)
   from Download mode: `heimdall flash --RECOVERY twrp-3.7.0_9-0-starlte.img --no-reboot`. Then hold Volume Down
   + Power until the screen goes off, and at once switch to Volume Up + Bixby + Power, so the phone starts TWRP
   before Android can put its own recovery back. The S9 has no vbmeta to disable. Before Android boots again:
   Format Data in TWRP and flash multidisabler-samsung (it stops the stock recovery restore, RMM/vaultkeeper and
   forced encryption).
3. **Back up, in TWRP, before anything else is written:** `EFS`, `PERSISTENT`, `CPEFS` and `PARAM` above all, and
   also `BOOT` (needed to build the boot image and to undo it), `UP_PARAM` (the power-on pictures), `DTB`, `DTBO`,
   and the first and last 64 blocks of `sda` (the GPT and its backup copy):

       for p in EFS PERSISTENT CPEFS PARAM BOOT UP_PARAM DTB DTBO; do
         adb shell "dd if=/dev/block/by-name/$p of=/tmp/$p.img bs=1048576" && adb pull /tmp/$p.img backup/ &&
         adb shell "rm /tmp/$p.img"
       done
       adb shell "dd if=/dev/block/sda of=/tmp/sda-gpt-head.bin bs=4096 count=64" && adb pull /tmp/sda-gpt-head.bin backup/
       adb shell "dd if=/dev/block/sda of=/tmp/sda-gpt-tail.bin bs=4096 skip=15615936 count=64" && adb pull /tmp/sda-gpt-tail.bin backup/

   (15615936 is for the 64 GB SM-G960F: `sda` has 15616000 blocks of 4096 bytes.) Compare `adb shell sha256sum
   /dev/block/by-name/EFS` and so on with your copies, and keep them off the phone, in more than one place.
4. **Split USERDATA** for a 20 GiB `linux` partition at its end: `mobian/tools/split-userdata.sh` (from the PC, the
   phone in TWRP, `/data` unmounted). Build VibeOS's partition tool with `s10e-part-data-option.diff` first (the
   header of that file says how). Then `check` (read only), `apply GPT-WRITE`, `format WIPE-ANDROID` (TWRP's
   Format Data: Android's data is gone), `adb reboot recovery` and `verify`. On the test phone S-Boot and TWRP
   were fine with the 26th partition. `undo GPT-RESTORE` puts the stock table back. An Odin flash of
   `userdata.img`, or one that re-partitions, removes `linux`.
5. **Write the root file system** to `linux` (sda26) from TWRP with dd over adb, for example
   `adb exec-in "dd of=/dev/block/sda26 bs=4194304" < rootfs.img`, and read it back to compare its sha256. The
   test phone runs VibeOS's generic system image (ext4). Any Debian arm64 root with systemd boots the same way:
   the initramfs only needs an ext4 file system with `/lib/systemd/systemd` on the partition named `linux`. Then
   give it the S9's settings with `mobian/tools/rootfs-nosleep.sh` (from TWRP): suspend masked, UFS kept out of
   its low power states, systemd's watchdog, Mesa without AFBC, input-boost's floors and `starlte-reached.service`.
   Put the kernel's modules (see Build) in its `/lib/modules`.
6. **The phone's own firmware** goes into the root's `/lib/firmware`, copied from its own partitions; none of it
   is in this repository, and none may be published: the sensor hub's RAM patch from the stock `BOOT` image's
   kernel (`brcm/bcm4775-shub-starlte.patch`), the MFC's `/vendor/firmware/mfc_fw.bin` as
   `s5p-mfc-v12-exynos9810.fw`, and Bluetooth's patch from `/vendor` as `brcm/BCM.samsung,starlte.hcd`. The
   modem's firmware and NV data stay on the phone, read by VibeOS's modem service. The Wi-Fi firmware goes into
   the initramfs (see below). For the screen's rotation, a udev rule gives the hub's accelerometer
   `ACCEL_MOUNT_MATRIX "-1, 0, 0; 0, -1, 0; 0, 0, 1"` (it is turned 180 degrees in the screen's plane). The
   cameras need VibeOS's shared libcamera build (0.7.2-1+surya21+fajita14+nabu2 or later, as the Galaxy S10e and
   the Xiaomi Pad 5 use; not published yet), which knows the S9's receivers and its sensors.
7. **Write BOOT** (see Build for making the image): `mobian/tools/flash-boot.sh boot.img "what it is"` from TWRP
   checks the size and that `BOOT` is `sda10`, pushes the image, writes it, reads it back and only then reboots.
   From a running VibeOS, `mobian/tools/flash-boot-ssh.sh` does the same over SSH. To go back to Android, write
   your stock `BOOT.img` back the same way (or `heimdall flash --BOOT BOOT.img` in Download mode).
8. **The logo** (optional): `mobian/tools/make-logo-starlte.py` makes `logo.jpg` from VibeOS's
   [vibeos-logo.svg](https://github.com/pulpoff/vibeos/blob/8c95765064a4860aa687bac1d371dcd50eb17b3a/image/splash/vibeos/vibeos-logo.svg)
   and the stock `logo.jpg` from your `UP_PARAM` backup (a tar archive), and VibeOS's
   [s10e-logo](https://github.com/pulpoff/vibeos/blob/92f7bc5a4d046eb775604fecb9ce30275e5a9933/image/src/s10e-logo.c)
   (`check`, then `apply`) puts it into `UP_PARAM`, keeping every other member. Your `UP_PARAM.img` backup is the undo.

The Wi-Fi firmware is Samsung's and Broadcom's. The initramfs carries it (the driver is built in and probes
before the root is mounted): pass `FIRMWARE=DIR` to `build-initramfs.sh`, where `DIR/brcm/` has the files from the
phone's `/vendor/etc/wifi`: `bcmdhd_sta.bin_b2` as `brcmfmac4361-pcie.bin`, `nvram.txt_r02a_b2` (carriage returns
removed) as `brcmfmac4361-pcie.txt` and `bcmdhd_clm.blob` as `brcmfmac4361-pcie.clm_blob`, and
`DIR/regulatory.db` and `.p7s` from wireless-regdb. Which of the NVRAM files matches the phone's Wi-Fi module is
not known yet; `r02a_b2` is the S9+ port's choice, and it works.

Booting it
==========

S-Boot starts what is in `BOOT`: an Android boot image (header v0, Samsung's DT table, the stock one kept) whose
kernel slot holds `mobian/uboot/starlte-ubshim.S`, U-Boot behind it, and 4 MiB in, the FIT with the kernel
(`Image.gz`) and its device tree. S-Boot runs that slot wherever it read it, so the shim finds the FIT next to
itself and leaves its address for U-Boot. The shim also sets the display's trigger so S-Boot's picture reaches the
panel, keeps S-Boot from choosing charge-only mode on the next start, stops the watchdogs S-Boot or TWRP may have
left running, and sets the reboot reason to recovery; U-Boot sets it to recovery again just before it starts the
kernel, so that a panic or a watchdog reset anywhere in the kernel's boot lands in TWRP, where the last kernel log
can be read. A clean reboot from Linux writes "normal" first.

U-Boot boots VibeOS straight away. **Hold Volume Down** for its menu: VibeOS, TWRP, VibeOS with the kernel log on
the screen, VibeOS on the A55 cores only, Download mode, Restart, Power off, and U-Boot's console. If the boot
fails, U-Boot shows what it found and the menu, which **goes to TWRP by itself after 30 s**, so a failed test
kernel needs no keys. TWRP stays in the recovery partition: from a powered-off phone, Volume Up + Bixby + Power.

The kernel arguments are in U-Boot's environment (`exynos9810-starlte.env` in the patch): clocks and power domains
as S-Boot left them, `panic=10`, a quiet boot without Plymouth (Plymouth's exit switched to the first VT, where
GDM then started a second login screen), and `starlte.debug` (see Known issues). The initramfs
(`mobian/initramfs/init`) brings up USB networking (the phone is 10.66.9.1 and gives the PC 10.66.9.2 by DHCP)
and the serial port, makes every block device read-only, then makes only `linux` and its disk writable, runs
`e2fsck -fy` if the root does not mount (read-only as the last resort), grows it to the partition and switches to
systemd. `starlte.root=NAME` picks another partition (lower case names only, never an Android one);
`starlte.stay`, or a `/starlte-stay` file on the root, keeps the initramfs shell. When the initramfs stays and no
USB host shows up within 360 s, it resets into TWRP. Android stays bootable by hand: write the stock `BOOT.img`
back from TWRP.

Build
=====

Everything the boot needs is built in, the initramfs too (S-Boot's boot image has room for one FIT); the sensor
hub, sound, the modem, the cameras, the torch and a few more are modules, as their firmware lives on the root.
`kernel.config`'s `CONFIG_INITRAMFS_SOURCE` is `initramfs/root initramfs/extra.list`, relative to the build
directory (`O=`), as in the S20 FE tree.

    # DEBS: Debian trixie arm64 .debs of busybox-static, dropbear-bin, kexec-tools, e2fsprogs and their libraries
    FIRMWARE=wifi SSH_PUBKEY=~/.ssh/id_ed25519.pub sh mobian/initramfs/build-initramfs.sh $DEBS out/initramfs
    cp mobian/kernel.config out/.config
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out olddefconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out -j$(nproc) Image modules exynos/exynos9810-starlte.dtb
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out INSTALL_MOD_PATH=$PWD/mods modules_install
    sh mobian/uboot/build.sh ub
    KB=out UB=ub/build STOCK_BOOT=backup/BOOT.img sh mobian/uboot/make-boot.sh boot.img

`FIRMWARE` and `SSH_PUBKEY` are optional. A boot image built with your SSH key or the phone's firmware in it is
yours: don't publish it. Built in a git checkout, as the test phone's kernel was, the release is
`7.2.15-starlte+`; from an exported tree, or with `LOCALVERSION=`, it is `7.2.15-starlte`. Copy
`mods/lib/modules/<release>` into the root's `/lib/modules`. `make-boot.sh` takes the header and Samsung's DT table
from your stock `BOOT.img` and checks the image id formula S-Boot verifies against it.

mobian/
=======

| Path | What it is |
| --- | --- |
| `kernel.config` | the configuration of the test phone's kernel (stage 4i12), with the initramfs path made relative |
| `uboot/u-boot-starlte.patch`, `uboot/build.sh` | U-Boot: [chiffathefox/u-boot](https://github.com/chiffathefox/u-boot) (branch exynos9820) at `dec4927b4ad5`, the Galaxy S10e's base too, with the S20 FE's board and then the S9's on top; `build.sh` fetches, patches and builds it (`exynos9810_defconfig`) |
| `uboot/starlte-ubshim.S`, `uboot/build-ubshim.sh` | the shim in front of U-Boot (see Booting it) |
| `uboot/starlte-fit.its`, `uboot/make-boot.sh`, `uboot/mkboot-starlte.py` | the FIT and the BOOT image |
| `initramfs/init`, `initramfs/build-initramfs.sh` | the initramfs and its builder |
| `release-0.3.1/` | VibeOS 0.3.1's boot image for the S9: its initramfs (`init`), configuration, shim and image tools, with how to build it |
| `rootfs/` | the files the root needs on the S9, where they go: suspend off, UFS power states, systemd's watchdog, Mesa's AFBC off, input-boost's floors, `starlte-reached.service` |
| `tools/split-userdata.sh`, `tools/gptcheck.py`, `tools/s10e-part-data-option.diff` | the `linux` partition, from TWRP |
| `tools/flash-boot.sh`, `tools/flash-boot-ssh.sh` | writing BOOT from TWRP or from VibeOS, with a log of each write and its undo |
| `tools/rootfs-nosleep.sh` | the root's S9 settings, from TWRP |
| `tools/make-logo-starlte.py` | the power-on logo |

The scripts were written for the test phone and one PC. They check what they can (the partition names, sizes,
read-backs) and refuse otherwise, but read them before you run them.

Credits
=======

* **SheroAbi**, [galaxy-s9plus-mainline-linux](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux) (GPL-2.0),
  the Galaxy S9+ mainline port: the USB PHY, clock gate, MAX77705 USB switch, UFS host, APM mailbox, PCIe, DECON
  KMS and G3D drivers, brcmfmac's BCM4361 support, the device tree nodes they need, the CPU clusters' and the
  TMU's register facts, and many notes on the 9810 (TWRP's warm reboot, the watchdog, Mesa's AFBC, the M3 cluster's
  PMU writes). Each file says which commit it came from.
* **dixonSolutions**, the Galaxy Tab Active3 port ([exynos-linux/samsung-gtactive3wifi](https://github.com/exynos-linux/samsung-gtactive3wifi),
  GPL-2.0): the A-Box driver (`sound/soc/samsung/exynos9810-abox.c`), and a reference for the 9810's blocks.
* **Markuss Broks and Maksym Holovach**: mainline's Exynos 9810 support (`exynos9810.dtsi`, `exynos9810-starlte.dts`,
  the pin controller tables, which U-Boot's 9810 pinctrl follows too).
* **Samsung's open-source kernel** for the Galaxy S9 (GPL-2.0, the Exynos9810-LTS universal9810 tree): the UFS
  calibration (`ufs-cal-9810`, unchanged), the panel's command, brightness, DSU and low power mode sequences and
  the DSIM and DECON programming the panel code follows, the SYS_SLEEP steps of its flexpmu tables
  (`drivers/soc/samsung/exynos9810-pm-tables.h`, made by `scripts/exynos9810-pm-tables.py`), and facts: the reboot
  reasons, the clock gates, the PMU's CPU, cluster and power domain sequences, the modem's IPC, the cameras' and the heart-rate sensor's settings, the
  amplifiers' init, the charger's, the gauge's and the thermal limits, S-Boot's memory carve-outs.
* **Cirrus Logic**'s extcon-madera (GPL-2.0): the headset detection's reference.
* The **Scion project**'s [starlte documentation](https://github.com/Scion-Project/scion-starlte) (MIT-0): facts only.
* **ztOS**, another Galaxy S9 port: its kernel drivers marked GPL-2.0 were references for the A-Box's Calliope
  boot and IPC (`snd-zrn-abox.c`) and the sensor hub's SPI settings (`zrn_bbd_board.c`). Nothing from its
  GPL-3.0 parts is in this tree.
* **ivoszbg**'s [uniLoader](https://github.com/ivoszbg/uniLoader): its starlte board was the reference for the display
  trigger and for the image header S-Boot wants. uniLoader itself is not used.
* **chiffathefox**: the Exynos 9820 U-Boot this U-Boot is built on.
* The Galaxy S10e ([linux-beyond0lte](https://github.com/pulpoff/linux-beyond0lte)) and S20 FE
  ([linux-r8s](https://github.com/pulpoff/linux-r8s)) trees: the base, the initramfs, U-Boot's menu, the partition
  tool, and the S2MPB02/S2MPB03, flash LED, MFC, modem, camera sensor, DisplayPort and Type-C alternate mode drivers
  the S9 shares.
* [TWRP](https://twrp.me) and [heimdall](https://glassechidna.com.au/heimdall/).

Licence
=======

GPL-2.0, as Linux (`COPYING`). Files in `mobian/` carry their SPDX lines; the U-Boot patch is under U-Boot's
GPL-2.0+.
