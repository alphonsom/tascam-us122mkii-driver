#!/usr/bin/env bash
#
# Install the snd-usb-us122mkii module via DKMS so it is rebuilt automatically
# for every future kernel. Run with sudo (or it will prompt).
#
set -euo pipefail

NAME="snd-usb-us122mkii"
VER="1.0"
SRC="/usr/src/${NAME}-${VER}"
HERE="$(cd "$(dirname "$0")" && pwd)"

# 1. Ensure dkms + headers + toolchain are present.
if ! command -v dkms >/dev/null; then
	echo "==> Installing dkms and build prerequisites..."
	sudo apt-get update
	sudo apt-get install -y dkms build-essential "linux-headers-$(uname -r)"
fi

# 2. Remove any previous DKMS copy of this version.
if dkms status "${NAME}/${VER}" 2>/dev/null | grep -q "${NAME}"; then
	echo "==> Removing previous DKMS registration..."
	sudo dkms remove -m "$NAME" -v "$VER" --all || true
fi

# 3. Stage the source under /usr/src.
echo "==> Staging source to ${SRC}..."
sudo rm -rf "$SRC"
sudo mkdir -p "$SRC"
sudo cp "$HERE/us122mkii.c" "$HERE/Makefile" "$HERE/dkms.conf" "$SRC/"

# 4. Register, build, install.
echo "==> dkms add / build / install..."
sudo dkms add    -m "$NAME" -v "$VER"
sudo dkms build  -m "$NAME" -v "$VER"
sudo dkms install -m "$NAME" -v "$VER"

# 5. Load now (deps first, since the module needs snd-rawmidi/snd-pcm).
sudo modprobe snd-pcm
sudo modprobe snd-rawmidi
sudo modprobe "$NAME" || true

echo
echo "==> DKMS status:"
# dkms lives in /usr/sbin, which may not be in a normal user's PATH.
sudo dkms status "$NAME"
echo "==> Done. The module will now rebuild automatically on kernel upgrades."
