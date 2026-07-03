#!/usr/bin/env bash
#
# Rebuild after a source change, refresh the DKMS-installed copy (so the fix
# survives reboots), and reload the running module.
#
set -euo pipefail

NAME="snd-usb-us122mkii"
VER="1.0"
SRC="/usr/src/${NAME}-${VER}"
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

echo "==> Building..."
make clean >/dev/null 2>&1 || true
make

echo "==> Refreshing DKMS copy ($NAME/$VER)..."
sudo dkms remove -m "$NAME" -v "$VER" --all 2>/dev/null || true
sudo rm -rf "$SRC"
sudo mkdir -p "$SRC"
sudo cp "$HERE/us122mkii.c" "$HERE/Makefile" "$HERE/dkms.conf" "$SRC/"
sudo dkms add    -m "$NAME" -v "$VER"
sudo dkms build  -m "$NAME" -v "$VER"
sudo dkms install --force -m "$NAME" -v "$VER"

echo "==> Reloading module..."
if sudo modprobe -r "$NAME" 2>/dev/null; then
	sudo modprobe "$NAME"
	echo "==> Reloaded."
else
	echo
	echo "!! Module is busy (something has the card open, e.g. PipeWire)."
	echo "   Easiest fix: UNPLUG the USB cable now, then run:"
	echo "       sudo modprobe -r $NAME && sudo modprobe $NAME"
	echo "   ...and plug the device back in. The new module will bind on replug."
	exit 1
fi

echo
echo "==> Now test MIDI IN:  amidi -p hw:1,0 -d   (then play keys)"
