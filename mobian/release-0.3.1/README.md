# The Galaxy S9's boot image in VibeOS 0.3.1 (vibeos-0.3.1-starlte.zip, with vibeos-device-starlte 0.3.1+2)

The zip's `boot.img` (written to BOOT, sha256 `f97642b33abff247a4372b6be7b272c02336845ef65ee225343e7745cc0f838c`)
is built from the sources below. This directory holds the parts that differ from the bring-up files in `mobian/`.

| Part | Source |
|---|---|
| Linux kernel | This repository at tag `s9-0.3.1-2`, whose kernel code is the bring-up's stage 4i12o with Night Light, its wake fix and panfrost's Exynos 9810 coherency quirk (commit `f1c6d2626d85`): the zip was built from a tree with that code, in which only the READMEs, `mobian/` and one maintainer line in a binding's YAML differ. Tag `s9-0.3.1` is the first published zip's (stage 4i12o alone). |
| Kernel configuration | `kernel.config` here: `mobian/kernel.config` with the release initramfs built in (`CONFIG_INITRAMFS_SOURCE`, root uid/gid squashed). |
| Initramfs (built into the kernel) | `init` and `build-initramfs.sh` here (from VibeOS, `image/starlte`, GPL-3.0-or-later). `initramfs/` lists its files (`files.txt`, `extra.list`) and the Debian 13 (trixie) arm64 packages they come from (`debs.sha256`: busybox-static, e2fsprogs, libext2fs2t64, libcom-err2, libblkid1, libuuid1, libc6), plus wireless-regdb's upstream-signed `regulatory.db` and `.p7s`. Their sources are Debian's, at those versions. |
| U-Boot | `mobian/uboot`: `u-boot-starlte.patch` on chiffathefox/u-boot `dec4927b4ad5` (branch exynos9820), built with `build.sh` (exynos9810_defconfig). The zip's `u-boot.bin` has sha256 `635f3d3d6e7aec95d4eb3021e80cca0d6191c989765c42329b79ccec604adc9b`. |
| The shim and the image's layout | `boot/` here: `starlte-ubshim.S` and `build-ubshim.sh` (the shim that S-Boot starts, which runs U-Boot), `starlte-fit.its` (the FIT: Image.gz, the DTB `exynos9810-starlte.dtb`), `mkboot-starlte.py` and `make-boot.sh` (the Android boot header), and `check-boot.py` (the checks of the result). |

The boot header and the DT table come from Samsung's stock BOOT (G960FXXUHFVG4), as S-Boot needs them. Samsung
publishes their source in its kernel source release for the SM-G960F (opensource.samsung.com).

## Building it

1. The kernel: check out tag `s9-0.3.1`, copy `mobian/release-0.3.1/kernel.config` to `O/.config`, build the
   initramfs tree with `build-initramfs.sh O/../initramfs` (`STARLTE_INITRAMFS_DEBS=` a directory with the Debian
   packages in `debs.sha256`, `REGDB_DIR=` or `REGDB_FROM=` for regulatory.db), then
   `make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- O=O Image dtbs`.
2. U-Boot: `mobian/uboot/build.sh`.
3. The image: `boot/make-boot.sh boot.img` with `STARLTE_KBUILD=O`, `STARLTE_UBOOT=` the u-boot.bin, `MKIMAGE=`
   U-Boot's mkimage, `STARLTE_STOCK_BOOT=` the phone's stock BOOT image and `STARLTE_TWRP=` TWRP's image (its
   header is checked against); `boot/check-boot.py` then checks the result.
