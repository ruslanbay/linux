Linux 7.2.15 for the Samsung Galaxy S9 (starlte, SM-G960F)
==========================================================

Mainline Linux for the Samsung Galaxy S9 (SM-G960F, codename starlte, Exynos 9810). It runs the phone on
**[VibeOS](https://github.com/pulpoff/vibeos)** (Debian with VibeOS's GNOME Shell), booted by U-Boot from the
phone's own storage, with TWRP kept in the recovery partition. This is early work: the phone boots to the shell
with its display, GPU, touchscreen, Wi-Fi and USB working, but it has no sound, no modem, no battery level and no
suspend yet. Read "Not done" and "Installing it" before you try it.

The tree is stable **v7.2.15** (the first commit, the same one as in
[pulpoff/linux-r8s](https://github.com/pulpoff/linux-r8s)), then the Galaxy S20 FE (r8s, Exynos 990) tree as
VibeOS 0.2.5 ships it, as one commit, and then the Galaxy S9 changes, one commit each. Most of the S9's drivers
are SheroAbi's, from the Galaxy S9+ port [galaxy-s9plus-mainline-linux](https://github.com/SheroAbi/galaxy-s9plus-mainline-linux)
(GPL-2.0), with their notes and authors kept. The device tree is `arch/arm64/boot/dts/exynos/exynos9810-starlte.dts`
in this tree: the kernel boots with it, inside the boot image's FIT.

7.2.15 is the last 7.2 stable release, and this tree stays on it, as the S10e and S20 FE trees do. Use the
`main` branch; updates are commits on it, one per change. `mobian/` holds the rest: U-Boot, the boot image
tools, the initramfs, the kernel configuration and the root file system settings (see `mobian/` below).

Releases
========

None yet: VibeOS has no Galaxy S9 release. `main` is the state the test phone runs (its boot image "stage 4c",
2026-12-23).

New in this version
===================

The first version (2026-12-23). The last two changes, tested on the phone that day:

* **60 frames a second.** The display driver sent each page flip's event one frame late, so the shell drew
  every other frame (30 fps on the 60 Hz panel). A flip that has latched now sends its event at once: 50 to 62
  flips a second while scrolling.
* **The CMA pool no longer covers the kernel.** The S9+ port's fixed pool at 0x98000000 overlapped this kernel at
  0xa0000000 (where U-Boot loads it), and the pool handed out the kernel's own pages: the phone panicked in
  Settings' wallpaper picker. The pool (288 MiB) is now placed by the kernel, at 0xce000000.

What works
==========

| Part | State |
| --- | --- |
| Boot | S-Boot starts a small shim and U-Boot from the BOOT partition; U-Boot boots the kernel and its device tree from a FIT in the same partition. The initramfs (built into the kernel) finds the partition named `linux`, checks and grows its ext4 file system, and switches to it. About 3.8 s of kernel and 15 s of userspace to the shell |
| Display | the 1440x2960 S6E3HA8 AMOLED as a DRM/KMS device on the pipeline S-Boot leaves running (DECON0, DSIM0, command mode): page flips at up to 60 fps, vblank events, screen off and on through the panel's display-off and sleep commands. The panel size (64 x 132 mm) is known, so the shell picks its scale by itself |
| GPU | Mali-G72 MP18 (r0p1) through Panfrost: OpenGL 3.1 and OpenGL ES 3.1 (Mesa 26.2.6), 260 to 572 MHz (devfreq). Buffers stay below 4 GB, as the display needs. Mesa's AFBC compression is switched off (`mobian/rootfs/etc/environment`): with it, icons got dashes and text lost glyphs. No Vulkan |
| Touchscreen | S6SY761 on I2C, its power rails switched through the APM firmware |
| Wi-Fi | BCM4361 on PCIe (Gen1 x1) through brcmfmac, with the firmware from the phone's own `/vendor`: scans and connects; tested on 5 GHz at a 702 Mbit/s link rate |
| USB | device mode (DWC3, the 9810's USB 2.0 PHY, the MAX77705's D+/D- switch): USB networking and a serial port, set up by the initramfs and kept after the switch to the root |
| Storage | UFS 2.1 (HS-G3, 2 lanes, all five LUs) through the S9+ port's host driver and Samsung's own UFS calibration; Debian boots from its own partition. Its low power link states stay off (`mobian/rootfs/`) |
| Watchdog | cluster 1's hardware watchdog, armed (60 s) early in the kernel's boot and fed by systemd every 30 s: a hung phone resets by itself, into TWRP |
| Crash logs | the kernel log of a panic survives in pstore (ramoops in Samsung's debug-snapshot area), readable from TWRP or the next boot |
| Reboot | normal, TWRP and Download mode through the PMU's reboot reason register |
| CPUs | the four Cortex-A55 little cores, at the clocks S-Boot left |
| Logo | the VibeOS logo at power-on (S-Boot's picture in `UP_PARAM`, see `mobian/tools/make-logo-starlte.py`), in the same place as the shell's first frame |

Not done
========

Sound (ABOX, the CS47L93 codec, the MAX98512 amps), the modem (Shannon 360: no calls, SMS or mobile data),
thermal (nothing reads the SoC's temperatures or slows it down), CPU frequency scaling, the four big Mongoose M3
cores, the display's brightness (it stays where S-Boot left it), suspend (masked on purpose, see below), the
battery and charger (no battery level in VibeOS), Bluetooth, the cameras, the sensors (accelerometer, light,
proximity: the BCM4773 hub), GPS, NFC, the fingerprint and iris sensors, the vibrator, the notification LED, USB
host mode, and the power, volume and Bixby keys under Linux (they are in the device tree; U-Boot uses Volume Down,
Linux's handling is not checked yet). There is no 9810 clock driver: the kernel keeps the clocks and power
domains as S-Boot set them (`clk_ignore_unused pd_ignore_unused`), and a few bus clocks are fixed values.

Known issues
============

* **A white bar at the bottom of the screen during boot,** 2 to 3 s after S-Boot's logo, until the shell's first
  frame. Not looked into yet.
* **One "[CRTC:38:crtc-0] vblank wait timed out" warning** in the kernel log, about 54 s into each boot: a commit
  that waits for a vblank while no flip starts a frame (command mode). Harmless so far; a fix is being tested.
* **Suspend is off.** The first boots suspended within a minute and came back with UFS dead. Until suspend has a
  stage of its own, the sleep targets are masked and logind ignores the keys that would suspend
  (`mobian/rootfs/`, `mobian/tools/rootfs-nosleep.sh`). The screen still blanks.
* **No thermal protection and no battery level:** don't leave the phone under heavy GPU load unattended, and keep
  an eye on the battery yourself: nothing warns you before it runs empty.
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
   test phone runs VibeOS 0.2.5's generic system image (ext4). Any Debian arm64 root with systemd boots the same way: the
   initramfs only needs an ext4 file system with `/lib/systemd/systemd` on the partition named `linux`. Then give
   it the S9's settings with `mobian/tools/rootfs-nosleep.sh` (from TWRP): suspend masked, UFS kept out of its
   low power states, systemd's watchdog, Mesa without AFBC, and `starlte-reached.service`.
6. **Write BOOT** (see Build for making the image): `mobian/tools/flash-boot.sh boot.img "what it is"` from TWRP
   checks the size and that `BOOT` is `sda10`, pushes the image, writes it, reads it back and only then reboots.
   From a running VibeOS, `mobian/tools/flash-boot-ssh.sh` does the same over SSH. To go back to Android, write
   your stock `BOOT.img` back the same way (or `heimdall flash --BOOT BOOT.img` in Download mode).
7. **The logo** (optional): `mobian/tools/make-logo-starlte.py` makes `logo.jpg` from VibeOS's
   [vibeos-logo.svg](https://github.com/pulpoff/vibeos/blob/8c95765064a4860aa687bac1d371dcd50eb17b3a/image/splash/vibeos/vibeos-logo.svg)
   and the stock `logo.jpg` from your `UP_PARAM` backup (a tar archive), and VibeOS's
   [s10e-logo](https://github.com/pulpoff/vibeos/blob/92f7bc5a4d046eb775604fecb9ce30275e5a9933/image/src/s10e-logo.c)
   (`check`, then `apply`) puts it into `UP_PARAM`, keeping every other member. Your `UP_PARAM.img` backup is the undo.

The Wi-Fi firmware is not in this repository: it is Samsung's and Broadcom's. The initramfs carries it (the
driver is built in and probes before the root is mounted): pass `FIRMWARE=DIR` to `build-initramfs.sh`, where
`DIR/brcm/` has the files from the phone's `/vendor/etc/wifi`: `bcmdhd_sta.bin_b2` as `brcmfmac4361-pcie.bin`,
`nvram.txt_r02a_b2` (carriage returns removed) as `brcmfmac4361-pcie.txt` and `bcmdhd_clm.blob` as
`brcmfmac4361-pcie.clm_blob`, and `DIR/regulatory.db` and `.p7s` from wireless-regdb. Which of the NVRAM files
matches the phone's Wi-Fi module is not known yet; `r02a_b2` is the S9+ port's choice, and it works.

Booting it
==========

S-Boot starts what is in `BOOT`: an Android boot image (header v0, Samsung's DT table, the stock one kept) whose
kernel slot holds `mobian/uboot/starlte-ubshim.S`, U-Boot behind it, and 4 MiB in, the FIT with the kernel
(`Image.gz`) and its device tree. S-Boot runs that slot wherever it read it, so the shim finds the FIT next to
itself and leaves its address for U-Boot. The shim also sets the display's trigger so S-Boot's picture reaches the
panel, keeps S-Boot from choosing charge-only mode on the next start, stops the watchdogs S-Boot or TWRP may have
left running, and sets the reboot reason to recovery, so that a panic or a watchdog reset lands in TWRP, where the
last kernel log can be read. A clean reboot from Linux writes "normal" first.

U-Boot boots VibeOS straight away. **Hold Volume Down** for its menu: VibeOS, TWRP, VibeOS with the kernel log on
the screen, Download mode, Restart, Power off, and U-Boot's console. If the boot fails, U-Boot shows what it found
and the menu, which **goes to TWRP by itself after 30 s**, so a failed test kernel needs no keys. TWRP stays in the
recovery partition: from a powered-off phone, Volume Up + Bixby + Power.

The kernel arguments are in U-Boot's environment (`exynos9810-starlte.env` in the patch): the four little cores
(`nr_cpus=4`), clocks and power domains as S-Boot left them, `panic=10`, a quiet boot without Plymouth (Plymouth's
exit switched to the first VT, where GDM then started a second login screen), and `starlte.debug` (see Known
issues). The initramfs (`mobian/initramfs/init`) brings up USB networking (the phone is 10.66.9.1 and gives the PC
10.66.9.2 by DHCP) and the serial port, makes every block device read-only, then makes only `linux` and its disk
writable, runs `e2fsck -fy` if the root does not mount (read-only as the last resort), grows it to the partition
and switches to systemd. `starlte.root=NAME` picks another partition (lower case names only, never an Android one);
`starlte.stay` keeps the initramfs shell. When the initramfs stays and no USB host shows up within 360 s, it resets
into TWRP. Android stays bootable by hand: write the stock `BOOT.img` back from TWRP.

Build
=====

The kernel has no modules: everything is built in, the initramfs too (S-Boot's boot image has room for one
FIT). `kernel.config`'s `CONFIG_INITRAMFS_SOURCE` is `initramfs/root initramfs/extra.list`, relative to the
build directory (`O=`), as in the S20 FE tree.

    # DEBS: Debian trixie arm64 .debs of busybox-static, dropbear-bin, kexec-tools, e2fsprogs and their libraries
    FIRMWARE=wifi SSH_PUBKEY=~/.ssh/id_ed25519.pub sh mobian/initramfs/build-initramfs.sh $DEBS out/initramfs
    cp mobian/kernel.config out/.config
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out olddefconfig
    make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=out LOCALVERSION= -j$(nproc) Image exynos/exynos9810-starlte.dtb
    sh mobian/uboot/build.sh ub
    KB=out UB=ub/build STOCK_BOOT=backup/BOOT.img sh mobian/uboot/make-boot.sh boot.img

`FIRMWARE` and `SSH_PUBKEY` are optional. A boot image built with your SSH key or the phone's firmware in it is
yours: don't publish it. The kernel release is `7.2.15-starlte`; without `LOCALVERSION=` it gains a `+`, as the
test phone's build did. `make-boot.sh` takes the header and Samsung's DT table from your stock `BOOT.img` and
checks the image id formula S-Boot verifies against it.

mobian/
=======

| Path | What it is |
| --- | --- |
| `kernel.config` | the configuration of the test phone's kernel (stage 4c), with the initramfs path made relative |
| `uboot/u-boot-starlte.patch`, `uboot/build.sh` | U-Boot: [chiffathefox/u-boot](https://github.com/chiffathefox/u-boot) (branch exynos9820) at `dec4927b4ad5`, the Galaxy S10e's base too, with the S20 FE's board and then the S9's on top; `build.sh` fetches, patches and builds it (`exynos9810_defconfig`) |
| `uboot/starlte-ubshim.S`, `uboot/build-ubshim.sh` | the shim in front of U-Boot (see Booting it) |
| `uboot/starlte-fit.its`, `uboot/make-boot.sh`, `uboot/mkboot-starlte.py` | the FIT and the BOOT image |
| `initramfs/init`, `initramfs/build-initramfs.sh` | the initramfs and its builder |
| `rootfs/` | the files the root needs on the S9, where they go: suspend off, UFS power states, systemd's watchdog, Mesa's AFBC off, `starlte-reached.service` |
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
  KMS and G3D drivers, brcmfmac's BCM4361 support, the device tree nodes they need, and many notes on the 9810
  (TWRP's warm reboot, the watchdog, Mesa's AFBC). Each file says which commit it came from.
* **Markuss Broks and Maksym Holovach**: mainline's Exynos 9810 support (`exynos9810.dtsi`, `exynos9810-starlte.dts`,
  the pin controller tables, which U-Boot's 9810 pinctrl follows too).
* **Samsung's open-source kernel** for the Exynos 9810 (GPL-2.0): the UFS calibration (`ufs-cal-9810`, unchanged),
  and facts from it: the reboot reasons, the clock gates, DECON's update handshake, S-Boot's memory carve-outs.
* **exynos-linux**, [samsung-gtactive3wifi](https://github.com/exynos-linux/samsung-gtactive3wifi) (Galaxy Tab
  Active3, GPL-2.0): a reference for the 9810's blocks.
* The **Scion project**'s [starlte documentation](https://github.com/Scion-Project/scion-starlte) (MIT-0): facts only,
  no code from it.
* **ivoszbg**'s [uniLoader](https://github.com/ivoszbg/uniLoader): its starlte board was the reference for the display
  trigger and for the image header S-Boot wants. uniLoader itself is not used.
* **chiffathefox**: the Exynos 9820 U-Boot this U-Boot is built on.
* The Galaxy S10e ([linux-beyond0lte](https://github.com/pulpoff/linux-beyond0lte)) and S20 FE
  ([linux-r8s](https://github.com/pulpoff/linux-r8s)) trees: the base, the initramfs, U-Boot's menu and the
  partition tool.
* [TWRP](https://twrp.me) and [heimdall](https://glassechidna.com.au/heimdall/).

Licence
=======

GPL-2.0, as Linux (`COPYING`). Files in `mobian/` carry their SPDX lines; the U-Boot patch is under U-Boot's
GPL-2.0+.
