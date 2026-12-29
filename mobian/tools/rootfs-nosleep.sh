#!/bin/sh
# SPDX-License-Identifier: GPL-2.0
# rootfs-nosleep.sh: from TWRP (adb), check the S9's VibeOS root on linux (sda26) with e2fsck and give it the
# settings this kernel needs (../rootfs/): the sleep targets masked, the logind drop-in, the udev rule keeping UFS
# out of hibern8, systemd's watchdog, the Panfrost environment, starlte-reached.service and input-boost's floors
# for this phone. Logged with the undo in LOG (default ./WRITES.log). ADB_SERIAL required.
set -eu
K=$(cd "$(dirname "$0")" && pwd)
F=$K/../rootfs/etc
A="adb -s ${ADB_SERIAL:?ADB_SERIAL}"
LOG=${LOG:-./WRITES.log}
[ "$($A get-state 2>/dev/null)" = recovery ] || { echo "not in TWRP" >&2; exit 1; }
L=$($A shell readlink -f /dev/block/platform/11120000.ufs/by-name/linux | tr -d '\r')
[ "$L" = /dev/block/sda26 ] || { echo "linux is $L" >&2; exit 1; }
echo "$(date -Iseconds) EDIT the VibeOS root on linux (sda26) from TWRP, after e2fsck -fy: sleep/suspend/hibernate/hybrid-sleep/suspend-then-hibernate.target masked (/etc/systemd/system -> /dev/null), /etc/systemd/logind.conf.d/90-starlte-nosleep.conf, /etc/udev/rules.d/60-starlte-ufs-nopm.rules, /etc/systemd/system.conf.d/60-starlte-watchdog.conf, /etc/systemd/system/starlte-reached.service (enabled), /etc/systemd/system/input-boost.service.d/device.conf, /etc/environment (the old one kept as /etc/environment.starlte-orig) | undo: rm those five symlinks, the five files and the graphical.target.wants link; mv /etc/environment.starlte-orig /etc/environment" >> "$LOG"
$A push "$F/systemd/logind.conf.d/90-starlte-nosleep.conf" /tmp/90-starlte-nosleep.conf >/dev/null
$A push "$F/udev/rules.d/60-starlte-ufs-nopm.rules" /tmp/60-starlte-ufs-nopm.rules >/dev/null
$A push "$F/systemd/system.conf.d/60-starlte-watchdog.conf" /tmp/60-starlte-watchdog.conf >/dev/null
$A push "$F/systemd/system/starlte-reached.service" /tmp/starlte-reached.service >/dev/null
$A push "$F/environment" /tmp/starlte-environment >/dev/null
$A push "$F/systemd/system/input-boost.service.d/device.conf" /tmp/starlte-input-boost.conf >/dev/null
$A shell 'e2fsck -fy /dev/block/sda26 2>&1 | tail -4; echo "e2fsck rc $?"
set -e; mkdir -p /mnt/lx; mount -t ext4 /dev/block/sda26 /mnt/lx; R=/mnt/lx
for t in sleep suspend hibernate hybrid-sleep suspend-then-hibernate; do ln -sfn /dev/null $R/etc/systemd/system/$t.target; done
mkdir -p $R/etc/systemd/logind.conf.d $R/etc/udev/rules.d $R/etc/systemd/system.conf.d $R/etc/systemd/system/graphical.target.wants
mkdir -p $R/etc/systemd/system/input-boost.service.d
cp /tmp/90-starlte-nosleep.conf $R/etc/systemd/logind.conf.d/; cp /tmp/60-starlte-ufs-nopm.rules $R/etc/udev/rules.d/
cp /tmp/60-starlte-watchdog.conf $R/etc/systemd/system.conf.d/; cp /tmp/starlte-reached.service $R/etc/systemd/system/
ln -sfn ../starlte-reached.service $R/etc/systemd/system/graphical.target.wants/starlte-reached.service
[ -e $R/etc/environment.starlte-orig ] || cp -p $R/etc/environment $R/etc/environment.starlte-orig
cp /tmp/starlte-environment $R/etc/environment
cp /tmp/starlte-input-boost.conf $R/etc/systemd/system/input-boost.service.d/device.conf
chmod 644 $R/etc/systemd/logind.conf.d/90-starlte-nosleep.conf $R/etc/udev/rules.d/60-starlte-ufs-nopm.rules \
	$R/etc/systemd/system.conf.d/60-starlte-watchdog.conf $R/etc/systemd/system/starlte-reached.service $R/etc/environment \
	$R/etc/systemd/system/input-boost.service.d/device.conf
ls -l $R/etc/systemd/system/*.target | grep dev/null; ls -l $R/etc/systemd/logind.conf.d $R/etc/udev/rules.d $R/etc/systemd/system.conf.d
sync; umount /mnt/lx; e2fsck -fn /dev/block/sda26 2>&1 | tail -1' | tr -d '\r'
echo "$(date -Iseconds) the root on sda26 edited as above, e2fsck clean after" >> "$LOG"
