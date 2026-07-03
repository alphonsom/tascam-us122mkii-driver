#!/usr/bin/env bash
#
# Build and install the snd-usb-us122mkii kernel module.
# Run the whole thing with sudo, or it will prompt for it at the install step.
#
set -euo pipefail

KVER="$(uname -r)"
MODNAME="snd-usb-us122mkii"
SRCDIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SRCDIR"

echo "==> Kernel: $KVER"

# 1. Ensure kernel headers are present for the *running* kernel.
if [[ ! -d "/lib/modules/$KVER/build" ]]; then
	echo "==> Kernel headers for $KVER not found. Installing..."
	sudo apt-get update
	sudo apt-get install -y "linux-headers-$KVER" build-essential
fi

# 2. Build.
echo "==> Building module..."
make clean >/dev/null 2>&1 || true
make

# 3. Load it now (unload any prior copy first).
if lsmod | grep -q "^${MODNAME//-/_}"; then
	echo "==> Unloading existing module..."
	sudo rmmod "$MODNAME" || true
fi
# insmod does not resolve dependencies; pull in the ALSA modules we reference.
echo "==> Ensuring ALSA dependencies (snd-pcm, snd-rawmidi) are loaded..."
sudo modprobe snd-pcm
sudo modprobe snd-rawmidi
echo "==> Loading module..."
sudo insmod "./$MODNAME.ko"

# 4. Install for automatic loading on boot.
echo "==> Installing for boot..."
sudo mkdir -p "/lib/modules/$KVER/extra/us122mkii"
sudo cp "./$MODNAME.ko" "/lib/modules/$KVER/extra/us122mkii/"
sudo depmod -a

echo
echo "==> Done. Verify with:"
echo "    lsmod | grep ${MODNAME//-/_}"
echo "    aplay -l && arecord -l"
echo "    amidi -l"
