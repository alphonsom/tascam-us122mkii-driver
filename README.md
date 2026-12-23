# TASCAM US-122MKII driver for Linux

An out-of-tree ALSA kernel module for the **TASCAM US-122MKII** USB audio/MIDI
interface (USB ID `0644:8021`). Provides:

- **Audio playback** — 2ch, 24-bit, 44.1 / 48 / 88.2 / 96 kHz
- **Audio capture** — 2ch, 24-bit, same rates
- **MIDI IN / OUT** — via ALSA rawmidi

Presented to userspace as a normal ALSA sound card, so it works with
PipeWire/PulseAudio/JACK and any ALSA MIDI client.

## Credits

Audio streaming is based on the GPL-2.0 driver by Šerif Rami
(<https://github.com/serifpersia/us144mkii>, `us122mkii` branch). MIDI support
is adapted from the same author's US-144MKII driver — the US-122MKII uses the
same bulk MIDI endpoints (`0x83` in / `0x04` out) and 9-byte packet framing.

## Requirements

- A Debian/Ubuntu-based distro (adjust the header package name otherwise)
- Kernel headers for your **running** kernel:
  `linux-headers-$(uname -r)`
- `build-essential` (gcc, make)

The device is vendor-class, so the stock `snd-usb-audio` driver ignores it.
Mainline has no USB driver for TASCAM devices (its TASCAM support is
firewire-only), so no blacklisting is needed.

## Build & install (one step)

```bash
./build_and_install.sh
```

This installs headers if missing, builds the module, loads it, and installs it
under `/lib/modules/$(uname -r)/extra/` so it auto-loads on boot.

## Manual build

```bash
sudo apt install build-essential linux-headers-$(uname -r)
make
sudo insmod snd-usb-us122mkii.ko
```

## Verify

```bash
lsmod | grep snd_usb_us122mkii     # module loaded
aplay -l                           # playback device present
arecord -l                         # capture device present
amidi -l                           # MIDI ports present
```

Quick playback test (replace `hw:X` with the card number from `aplay -l`):

```bash
speaker-test -D hw:CARD=US122MKII -c 2 -r 48000 -F S32_LE -t sine
```

## Configuration (`us122ctl`)

The interface's gain, 48V phantom power and monitor mix are **physical**
controls on the unit — there are no software mixer controls to expose. What
*is* configurable in software is the sample rate and the buffer/latency, both
handled at the PipeWire level. `us122ctl` is a small interactive menu for that:

```bash
./us122ctl
```

```
  TASCAM US-122MKII  —  configuration
  ────────────────────────────────────────
  Device      : connected
  Sample rate : 48000 Hz
  Latency     : 512 frames  (10.7 ms/period)
  Default dev : yes
  Persisted   : yes
  ────────────────────────────────────────
   [S] sample rate   [L] latency   [D] set default
   [R] reset to auto [Q] quit
```

- **Sample rate** — 44100 / 48000 / 88200 / 96000 Hz
- **Latency** — buffer size in frames per period
- **Default device** — make the TASCAM the default sink + source
- **Reset** — return to automatic behaviour

Changes apply live (via `pw-metadata`/`wpctl`) and are persisted in
`~/.config/pipewire/pipewire.conf.d/99-us122mkii.conf`, so they survive a
PipeWire restart or reboot. No root required. Requires PipeWire + WirePlumber.

**Note:** PipeWire's `default.clock.*` and `clock.force-*` settings are
graph-wide. The rate and quantum set here apply to every PipeWire audio
device, not only the TASCAM.

## Unload / uninstall

```bash
sudo rmmod snd-usb-us122mkii
# if installed with build_and_install.sh:
sudo rm -rf /lib/modules/$(uname -r)/extra/us122mkii
# if installed with DKMS (dkms-install.sh / update-reload.sh):
sudo dkms remove -m snd-usb-us122mkii -v 1.0 --all 2>/dev/null || true
sudo rm -f /lib/modules/$(uname -r)/updates/dkms/snd-usb-us122mkii.ko*
sudo depmod -a
```

On Debian, DKMS installs to `updates/dkms/` regardless of
`DEST_MODULE_LOCATION` in `dkms.conf`.

## Protocol notes

- Interface 1, alt setting 1 exposes all four endpoints.
- Audio frame = 6 bytes = 2 channels x 3 bytes (24-bit), little-endian.
  ALSA sees it as `S32_LE` (samples left-shifted by 8).
- Sample rate is set with a UAC `SET_CUR` control transfer to the capture
  endpoint (3-byte little-endian rate code).
- MIDI: 9-byte bulk transfers; bytes 0..7 are MIDI data padded with `0xFD`,
  byte 8 is a marker (`0xE0` on output).
