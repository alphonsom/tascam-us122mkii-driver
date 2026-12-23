# Handoff — TASCAM US-122MKII ALSA driver

Working directory: `/home/gibsons/tascam-us122mkii-driver` (git repo, branch `main`)
Single driver source: `us122mkii.c`. Tooling: `us122ctl` (bash TUI),
`build_and_install.sh`, `dkms-install.sh`, `update-reload.sh`, `Makefile`, `dkms.conf`.

## 1. State of play (2026-12-23)

**All code work from the §5 review checklist is committed and pushed
(`origin/main` up to date), and the §7 live verification passed on the real
machine (device attached, KASAN kernel): 0 KASAN reports and 0 oops across
UAF stress, hot-unplug mid-stream, sleep/resume, MIDI matrix and rate
switching. L6 (MIDI-IN 0xFD padding) was the last open item and is now
verified on hardware via the MIDI loopback (see §5 L6 / §7.2) — the
checklist is fully closed. The xhci WARN-flood fix is in, and the fixed
source is what DKMS now builds for every boot (see §7.3 for the
stock-kernel run after the 2026-12-19 reboot).

A later code review (2026-12-23) found and fixed six more issues in
`412bf68`, then addressed the remaining review items in `e1a55c4` (playback
underrun silence, period floor, DKMS install paths, `us122ctl` parsing/UI,
0xFD comment); see §8 for details and hardware results. Two MIDI interfaces
are attached and cross-connected (MIDI OUT of each to MIDI IN of the other)
for two-interface testing. The only remaining review item (clock-drift
compensation, §8.4) needs a long-duration test.**

Commits (oldest → newest, all pushed to `origin/main`):

| Commit | Content |
|---|---|
| `546486e` | UAF family fix (was the uncommitted #1 fix; see §2) |
| `c4efa10` | Probe robustness: H1 (alloc NULL checks) + H2 (MIDI partial-failure cleanup) + M1 (set_interface/set_rate error handling, alt-0 restore) |
| `65c0dcb` | **Critical:** trigger() atomicity fix + H3 (suspend/resume/reset_resume) + M2 (resubmit-failure teardown) + MIDI open/close mutex restructure + set_rate locking |
| `a36197d` | M3 (READ_ONCE), M4 (/extra install path), L1–L9 nits |
| `f5e4c50` | Live-test fix: set `transfer_buffer_length` on the ISO URBs (kills the xhci mismatch WARN flood); HANDOFF.md added |
| `4532066` | L6: verified MIDI-IN padding on hardware; code comment updated to "verified" |
| `412bf68` | Review fixes (2026-12-23): `pcm_close` substream-pointer clear, MIDI-IN transient-error resubmit, MIDI-OUT URB kill on close, heap SET_CUR payload + rate serialization, probe alt-0 restore on any post-switch failure, capture u32 casts (see §8) |
| `e1a55c4` | Review follow-ups (2026-12-23): playback underrun zero-fill, period floor 768 B, DKMS install path/README, `us122ctl` hardening/labels, 0xFD comment (see §8.3) |

- `make` is clean (zero warnings) on `6.12.121+deb13-amd64`,
  `6.12.122-kasan-kasan` and stock `6.12.122+deb13-amd64`; `e1a55c4`
  verified clean on stock `6.12.122+deb13-amd64`.
- §7 live verification complete on 2026-12-18/19 (see §7.1/§7.2);
  stock-kernel smoke test 2026-12-19 (see §7.3); `412bf68` hardware test
  2026-12-23 (see §8.2), `e1a55c4` hardware test 2026-12-23 (see §8.3).
- All pushed; `origin/main` is up to date at `e1a55c4` plus this HANDOFF
  update.

Kernels / DKMS state:

- §7 ran on `6.12.122-kasan-kasan` (KASAN on). The machine later rebooted
  into stock `6.12.122+deb13-amd64` (GRUB default).
- DKMS has the fixed driver installed for **both** kernels (stock
  `6.12.122+deb13-amd64` and `6.12.122-kasan-kasan`), `--force`-rebuilt from
  the fixed source on 2026-12-19. Every boot path auto-loads the fixed
  module.
- `modinfo`/`srcversion` are unusable for fingerprinting the loaded module on
  either kernel (not exposed in /sys, no srcversion section in the .ko);
  fingerprint via the lowercase `TASCAM: rate set to NNNNN Hz` log style, or
  behaviourally: the pre-xhci-fix build floods xhci "transfer length
  mismatch" WARNs while streaming, the fixed build is silent.

## 2. What the #1 (UAF) fix did — design invariants (don't break)

The bug was three interrelated defects: (a) ALSA frees the PCM DMA buffer in
`do_hw_free()` *before* `ops->close()`, but the shared USB stream kept running →
UAF; (b) the USB core unanchors URBs *before* the completion callback and never
re-anchors on resubmit, so after the first round-trip the pump/capture URBs
escaped their anchors and all `usb_kill_anchored_urbs()` calls were no-ops
(incl. in `disconnect` → `usb_free_urb` on in-flight URBs on hot-unplug);
(c) a concurrent arm could land inside the disarm→kill window of a release.

Invariants in the current code:

- `pump_armed` / `capture_armed` (bool, under `tascam->lock`) — per-direction URB
  state; completion handlers gate on their own direction and **re-anchor the URB
  under `tascam->lock` before resubmitting**; unanchor + disarm + rate-limited log
  on resubmit failure (M2).
- `.hw_free = pcm_hw_free`: under `stream_mutex`, clears the substream pointer +
  `is_running`, disarms the direction, kills its anchor — *before* the core frees
  the buffer.
- `pcm_close`: if the stream must continue (other direction / MIDI hold) it
  re-arms its own direction as a silent **ghost** (substream pointer NULL → never
  touches the freed runtime); if nothing needs it, stops the stream.
- `stream_mutex` is process-context only — completions never take it. **It is
  never taken from `pcm_trigger()`** (see §3.1 — the ALSA core calls trigger()
  with the substream spinlock held).
- `tascam_disconnect`: sets `disconnected` + disarms first, kills are then true
  barriers before URB free; mutex deliberately NOT held across
  `snd_card_disconnect()` (its close handlers take it → self-deadlock otherwise).

## 3. Verified kernel semantics (don't re-derive; 6.12 source)

Source: `/usr/src/linux-source-6.12.tar.xz` (extract on demand, paths prefixed
`linux-source-6.12/`); pruned extract already in `/tmp/opencode/linux-source-6.12/`.

### 3.1 `ops->trigger()` runs with the substream spinlock held (CRITICAL)

`snd_pcm_start_lock_irq()` → `snd_pcm_action_lock_irq()` → `guard(pcm_stream_lock_irq)`
(sound/core/pcm.c). For classic (non-ASoC) drivers `pcm->nonatomic` is false, so
that lock is a `spin_lock_irq`. Consequences (all now implemented):

- `trigger(START/STOP/SUSPEND/RESUME)` must be fully atomic: no mutex, no
  `usb_kill_anchored_urbs()` (may sleep), only `GFP_ATOMIC` submits.
- The arm path is split: `__tascam_arm_direction()` (atomic core; on partial
  submit failure it disarms the direction again — no kill — so the next arm
  retries; already-submitted URBs die at their next giveback via the armed gate)
  vs `__tascam_start_direction()` (process-context wrapper, caller holds
  `stream_mutex`, additionally reaps the anchor on failure).
- A URB submitted by a racing trigger-arm after a `stream_mutex` user's kill is
  harmless: the completion gates on the armed flag and on the substream pointer,
  both of which are cleared under `tascam->lock` before the buffer is freed.

### 3.2 ALSA core system-suspend/resume behaviour for classic drivers

- PM ordering is bottom-up suspend / top-down resume
  (docs `driver-api/pm/devices.rst`).
- The ALSA core **automatically** calls `snd_pcm_suspend_all()` via the PCM
  device's pm ops (`pcm_dev_type` in sound/core/pcm.c ~593–613) *before* the
  usb_driver `.suspend` runs; it only suspends RUNNING/DRAINING/XRUN substreams
  (OPEN/SETUP → -EBUSY, skipped).
- On resume the core does **nothing** — "material resumption is left to user
  space or the driver's resume callback". `snd_pcm_pre_resume()` returns -ENOSYS
  unless `SNDRV_PCM_INFO_RESUME` is advertised (uapi/sound/asound.h, 0x00040000),
  which is why `pcm_open` now sets it and `trigger(RESUME)` is handled like START.
- `do_resume()` requires `suspended_state == RUNNING` (or DRAINING playback)
  before calling `trigger(RESUME)`.
- Implementation in this driver: `trigger(SUSPEND)` = atomic flag clear only
  (URBs die via HCD unlink; completions gate on the armed flags); `.suspend` =
  mutex + idempotent disarm + kill all anchors (covers a MIDI-only-held stream);
  `.resume` = clear stale flags (URBs submitted during the power transition were
  unlinked with -ESHUTDOWN and never resubmitted), re-arm if
  `midi_hold > 0 || playback_is_running || capture_is_running` (a racing
  user-space START sets those), re-submit `midi_in_urb` if `midi_input != NULL`;
  `.reset_resume` = restore alt 1 + rate first (the reset drops the altsetting).

### 3.3 USB core

- `usb_kill_urb()` waits for `urb->use_count == 0`, decremented in
  `__usb_hcd_giveback_urb()` **after** `urb->complete()` returns → on return all
  completions have finished. Resubmits during a kill fail with `-EPERM`
  (`drivers/usb/core/urb.c` ~699, `hcd.c` ~1622).
- Giveback calls `usb_unanchor_urb()` (sets `urb->anchor = NULL`) **before** the
  completion; `usb_submit_urb()` does **not** re-anchor → drivers re-anchor
  explicitly (this driver does, under `tascam->lock`).
- `usb_unanchor_urb()` is double-unanchor-safe (re-checks under the anchor lock).
- `usb_kill_anchored_urbs()` loops until the anchor is surely empty — a true
  barrier given the re-anchor invariant.

### 3.4 ALSA core (PCM / rawmidi / card)

- `snd_pcm_release_substream()` (sound/core/pcm_native.c ~2762):
  `snd_pcm_drop()` → `do_hw_free()` (→ `snd_pcm_lib_free_pages()`, frees the DMA
  buffer) → `ops->close()` → `snd_pcm_detach_substream()` (frees the runtime).
  `hw_opened` is set in `ops->open`, so `ops->close` always runs for an opened
  substream; `do_hw_free` runs iff state != OPEN (i.e. hw_params happened).
- `pcm->open_mutex` serializes `snd_pcm_open_file()` vs `snd_pcm_release()` → no
  open/release race on the same direction.
- open/close/hw_params/hw_free/prepare run **without** the substream spinlock
  (mutex use there is fine); `snd_pcm_period_elapsed()` takes it — completions
  call it after releasing `tascam->lock`, no deadlock.
- rawmidi core (sound/core/rawmidi.c ~1579): `snd_rawmidi_kernel_write1()` calls
  `trigger(up=1)` after every write with pending data → the "stop URB chain when
  the ring buffer is empty" pattern in `tascam_midi_out_complete()` is **not** a
  bug on 6.12. Don't "fix" it.
- `snd_rawmidi_new()`'s own error path frees with `snd_rawmidi_free()`;
  `snd_device_free(card, dev)` is the list-aware wrapper. `snd_card_free()` →
  `snd_card_do_free()` → `snd_device_free_all()` releases every registered
  device, so probe cleanup must not double-free a rawmidi the create function
  already removed (it sets `tascam->rmidi = NULL` and frees only non-NULL
  URBs/buffers).
- **modpost license check (6.12, `include/linux/license.h`,
  `license_is_gpl_compatible()`)**: only the exact strings `"GPL"`, `"GPL v2"`,
  `"GPL and additional rights"`, `"Dual BSD/GPL"`, `"Dual MIT/GPL"`,
  `"Dual MPL/GPL"` count as GPL-compatible. The SPDX form `"GPL-2.0-only"` is
  **rejected** → build fails on every GPL-only symbol. So `MODULE_LICENSE("GPL")`
  stays (documented in the source); the SPDX header line is the version pin.
  (L2 as originally written is not implementable on 6.12.)

## 4. How to build / what's installed here

- `make` (KVER defaults to `uname -r`; clean against `6.12.121+deb13-amd64`,
  `6.12.122-kasan-kasan` and stock `6.12.122+deb13-amd64` — the tree `.ko`
  is currently the stock build).
- `dkms` **is** installed; DKMS auto-builds the source at boot for each
  installed kernel (see §1 / §7.3).
- Devices (`0644:8021`) currently attached: one at `1-2` and one at
  `3-1.3.1` (both on separate xHCI controllers; card numbers follow probe
  order and change across reboots/replugs). EPs: 0x81 IN / 0x02 OUT iso
  (wMaxPacketSize 78, bInterval 1), 0x83 IN / 0x04 OUT bulk MIDI.
- **Install-path note (2026-12-23):** on this machine the DKMS-built module
  lives at `/lib/modules/$(uname -r)/updates/dkms/snd-usb-us122mkii.ko.xz`;
  Debian's `dkms` overrides `DEST_MODULE_LOCATION` to `/updates/dkms`, and
  `dkms.conf` now declares that path. The manual `build_and_install.sh` copy
  remains under `extra/us122mkii/`; `README.md` covers uninstalling both.
  Verify the loaded build with `ls -l` on the `updates/dkms` path (or
  `dkms status`) after a reload.
- **Reload script ownership note:** run `./update-reload.sh` as the normal
  user, not under `sudo`; the script invokes `sudo` itself. Running the whole
  script with `sudo` runs `make` as root and leaves root-owned build
  artifacts in the repo (a subsequent user `make` fails on them; `make
  clean` as the directory owner removes them).
- `pw-metadata`, `wpctl`, `amidi` installed; PipeWire drop-in
  `~/.config/pipewire/pipewire.conf.d/99-us122mkii.conf` currently pins
  **96000 Hz / 1024 quantum** (set by us122ctl).
- checkpatch available at `/tmp/opencode/linux-source-6.12/scripts/checkpatch.pl`
  (extract from the tarball if /tmp was cleared).

## 5. Review checklist — final status

### High — all done

- ~~**H1.** probe: no NULL checks on URB/buffer allocations~~ → **done** (`c4efa10`):
  every alloc checked, `goto cleanup` with `-ENOMEM`; cleanup frees partial
  URBs/buffers then `snd_card_free()`.
- ~~**H2.** `tascam_create_midi()` partial failure leaves broken-but-registered
  MIDI device~~ → **done** (`c4efa10`): per-alloc checks; on failure
  `snd_device_free(card, rmidi)` + free URBs/buffers + `tascam->rmidi = NULL`;
  probe continues without a MIDI port.
- ~~**H3.** No `.suspend` / `.resume`~~ → **done** (`65c0dcb`): see §3.2. Note the
  design differs from the original suggestion: ALSA auto-suspends running
  substreams before our `.suspend`, and resume is user-space-driven (RESUME
  ioctl, now advertised + handled); `.resume` only restores what no trigger
  will (MIDI-held stream, MIDI-IN URB chain).

### Medium

- ~~**M1.** Probe ignores `usb_set_interface()` / `tascam_set_rate()` errors~~ →
  **done** (`c4efa10`): log + abort; restore alt 0 if the interface was changed.
- ~~**M2.** Silent URB-chain death on resubmit failure~~ → **done** (`65c0dcb`):
  pump/capture completions now disarm the direction under `tascam->lock` +
  `dev_err_ratelimited` on resubmit failure (next START retries cleanly);
  MIDI-IN resubmit failure logged too.
- ~~**M3.** `pcm_pointer()` torn 64-bit reads~~ → **done** (`a36197d`):
  `READ_ONCE()`.
- ~~**M4.** Inconsistent install locations~~ → **done** (`a36197d`): `dkms.conf`
  now `DEST_MODULE_LOCATION[0]="/extra"`, matching `build_and_install.sh`.
- ~~**M5. `update-reload.sh`: `dkms install --force`**~~ → **done/verified**:
  `dkms install --help` on this box confirms `--force` exists, and the
  skip-without-`--force` behaviour was observed live 2026-12-19 (dkms exits 0
  with "already built/installed, skip" on stale state — §7.3).

### Low / nits — done except the documented remainders

- **L1** printks → `dev_*` → **done** (across `65c0dcb` + `a36197d`).
- **L2** `MODULE_LICENSE("GPL-2.0-only")` → **not implementable**: 6.12 modpost
  rejects the SPDX string (see §3.4). Kept `"GPL"` + explanatory comment in
  source.
- **L3** `strcpy`/`sprintf` → `strscpy`/`scnprintf` → **done** (`a36197d`).
- **L4** unused `PACKET_SIZE_BASE` deleted → **done** (`a36197d`).
- **L5** misleading `SNDRV_RAWMIDI_INFO_DUPLEX` removed → **done** (`a36197d`).
- **L6** MIDI-IN 0xFD padding assumption → **verified on hardware**
  (2026-12-19, MIDI loopback + temporary USB-level packet trace): the
  device pads data with 0xFD (the UAC1 "unused data byte"), always sends
  full 9-byte bulk packets (byte 8 = 0x00 marker), so the driver's
  `actual_length == 9` gate and first-FD scan are correct and no padding
  ever leaks. The documented limitation stands and is inherent to UAC1:
  a legitimate 0xFD as first data byte drops the packet, a 0xFD inside
  the payload truncates the message (observed: `F0 43 12 FD 0F F7` →
  `F0 43 12`). Not fixable in the driver. Code comment updated to
  "verified".
- **L7** us122ctl → **partially done** (`a36197d`): `[D]` label now says
  "set default" (was "toggle default" but only ever set). Remaining, left as-is:
  `write_conf()` pins `default.clock.rate/allowed-rates/quantum` **globally**
  (affects every PipeWire device, by design of the tool); the `sed` parsing of
  `pw-metadata` output works with the installed version but is not a stable
  API; `wpctl set-default` errors are swallowed. Change only with the device
  available to retest.
- **L8** README blacklist note for non-existent `snd_usb_us122l` → **done**
  (`a36197d`): section removed, replaced with the accurate statement that
  mainline has no USB driver for TASCAM devices.
- **L9** `opencode.json` (LAN IP) → **done** (`a36197d`): in `.gitignore`.

## 6. Suggested order — status

1. ~~Commit the #1 fix~~ → `546486e`
2. ~~H1 + H2 (+ M1)~~ → `c4efa10`
3. ~~H3 (+ trigger-atomicity fix, M2)~~ → `65c0dcb`
4. ~~M3–M5, L-nits~~ → `a36197d` (M5: documented, untestable here)
5. ~~**Run the §7 checklist with the device connected**~~ → **done**
   (2026-12-18/19, KASAN kernel, device attached): all items pass, L6
   included (loopback verification, see §7.2).

## 7. Verification checklist (needs the US-122MKII plugged in)

### 7.1 Findings from live testing (2026-12-18)

**xhci "URB req 0 and actual N transfer length mismatch" flood — root cause
found, fix in `us122mkii.c` probe (committed in `f5e4c50`, pushed).**
Whenever the ISO URBs delivered data, xhci flooded the ring buffer (~300–500
lines/s, journal rotated in ~5 s). Root cause: `transfer_buffer_length` was
never set on the ISO URBs (stayed 0). 6.12 `xhci_td_cleanup()`
(`drivers/usb/host/xhci-ring.c:834–855`) checks `urb->actual_length >
urb->transfer_buffer_length` **per TD (per slot)**, warns, then zeroes the
cumulative length. The observed actuals (36 B @48k, 72 B @96k = 6/12 S24
frames per 125 µs slot) are exactly the device's full-rate per-slot payload —
the wire format was correct, only the URB field was missing. Fix: set
`transfer_buffer_length = ISO_PACKETS_PER_URB * MAX_PACKET_SIZE` (624) on the
pump + capture URBs in probe. Verified: zero WARNs after the fix; usbcore
never overwrites the field (`validate_urb` uses it only for control URBs);
no DMA impact (`URB_NO_TRANSFER_DMA_MAP` + coherent DMA); per-slot
`iso_frame_desc[].actual_length` (which capture uses) is unaffected by the
URB-level zeroing. Note: the WARN spam did **not** starve the URB chain
(measured completion cadence 1 ms, status 0) — but it obliterated the
journal, so the fix is still required.

**speaker-test "Time per period" is mislabeled — not a driver bug.**
In speaker-test 1.2.14 each "Time per period" line covers
`rate*3/period_size` = **12 periods per channel**, both channels sequential
(`write_loop(handle, channel, (rate*3)/period_size, frames)` inside the
channel loop). With 48k / period 12000 / buffer 48000 a **healthy** stream
prints **5.0 s** for the first line (24 periods − 1 s initial empty-buffer
headroom) and **6.0 s** per line thereafter; a SIGTERM-truncated final line
is shorter. A 6.0 s line is normal, *not* "1/20 speed". To measure the real
rate, sample `/proc/asound/cardN/pcmXp/sub0/status` (`hw_ptr`/`appl_ptr`)
while the stream runs — a healthy 48k stream advances both by 48000 frames/s
(verified on this device: both at 48000/s while speaker-test "slogged" along).

**Capture WAV size under `timeout`** — *confirmed*: SIGTERM kills arecord and
discards whatever was still unread in the PCM buffer (up to one buffer of
frames), so `size < rate × N` is expected. Measure delivery rate from live
`hw_ptr` samples during the run, not from the final WAV size (a clean
`arecord -d N` run with no timeout delivers exactly `rate × N` frames —
verified 2026-12-19, §7.3).

### 7.2 Checklist

- [x] `make && sudo insmod snd-usb-us122mkii.ko`; `aplay -l`, `arecord -l`,
      `amidi -l` — card 1 US122MKII (pcm0p/pcm0c) + `midiC1D0` → `hw:1,0`.
- [x] `speaker-test -D hw:CARD=US122MKII -c 2 -r 48000 -F S32_LE -t sine` —
      healthy per §7.1 (5.0/6.0 s lines; `hw_ptr`/`appl_ptr` at 48000/s;
      zero KASAN reports in the full-boot journal).
- [x] **Original UAF trigger** — 20× open→hw_params→START→play→STOP→close
      cycles of playback against a live 20 s capture (KASAN kernel): capture
      ran at full rate (19.875 s of audio), zero errors, zero KASAN.
- [x] Close one PCM direction while the other is streaming (both orders) —
      surviving stream stayed RUNNING with advancing pointers and completed
      its full duration in both orders; zero KASAN.
- [x] MIDI: `amidi -p hw:1,0 -d` while (a) nothing else open, (b) playback
      open, (c) both open; PCMs closed while MIDI held, MIDI closed last —
      all clean, zero KASAN. MIDI OUT (`--send-hex`) also exercised.
- [x] Rapid open/close loop — 50× 0.15 s playback cycles, 0 failures, no
      stuck state (followed by hw_params at all four rates).
- [x] Hot-unplug mid-stream — deauthorize during live capture: `USB
      disconnect` + in-flight resubmit rejected with -ENODEV (the expected M2
      path), clean re-enumeration/re-probe, fresh streams work after; zero
      KASAN. (Also verified idle deauth/reauth.)
- [x] **System sleep/resume mid-stream** — both directions RUNNING across
      `systemctl suspend`: resume re-applied the rate (reset drops the
      altsetting), alsa-lib RESUME ioctls re-armed the URBs via
      `trigger(RESUME)`, both substreams back to RUNNING, capture accounted
      for the sleep gap; zero KASAN.
- [x] Rate switch 44100/48000/88200/96000 — all four accepted (rate-set log)
      and capture delivery verified at each rate via live `hw_ptr` deltas.
- [x] `sudo rmmod` + reload cycle — clean deregister/register/re-probe,
      zero KASAN. (`update-reload.sh` itself not re-run; the `dkms install
      --force` flag it uses is verified to exist.)
- [x] (New) verify MIDI-IN padding assumption (L6) — **verified** via MIDI
      loopback + temporary per-packet USB trace: 0xFD padding confirmed on
      every packet, full 9-byte packets always (byte 8 = 0x00 marker), no
      short-packet loss, truncation-at-0xFD behaviour observed on real
      data (see §5 L6). The loopback itself was lossy at the physical
      layer (~40–50 % of bytes, random) — a cable/device-margin artifact,
      invisible to the driver, which delivered exactly what the device put
      on the wire.
- [x] (New, on a dkms box) `dkms install --help` — `--force` exists (M5);
      skip-without-`--force` observed live 2026-12-19 (§7.3)

**Result: 0 KASAN reports across the entire session** (full-boot journal
checked plus every dmesg sweep); the only non-rate driver messages in ~2 h of
abuse testing were the two expected `-EPERM` close-race resubmit failures
(documented in §2/§5 M2).

### 7.3 Post-reboot stock-kernel run (2026-12-19)

The machine rebooted into **stock** `6.12.122+deb13-amd64` (GRUB default),
not the KASAN kernel. Getting the fixed driver running there:

- The stock kernel initially had no headers, no DKMS build and no alias DB
  entry, so udev never auto-loaded the module after the reboot (the device
  itself enumerated fine — "no lights" on the unit was a red herring; it
  had full USB power).
- After `apt install linux-headers-6.12.122+deb13-amd64`, the kernel
  package's DKMS hook auto-built — from the **stale** pre-xhci-fix source in
  `/usr/src/snd-usb-us122mkii-1.0/`.
- **dkms silently skips**: `dkms build`/`dkms install` exit 0 with "already
  built/installed, skip" whenever their state says so, even if the source
  changed (a half-finished `dkms remove` had left the state inconsistent).
  This is exactly why `update-reload.sh` uses `--force` (M5). Note: this
  dkms 3.2.2 only accepts the short `-k` flag — `--kernel` is an error.
- Fixed source synced to `/usr/src/snd-usb-us122mkii-1.0/`, then
  `dkms build -m snd-usb-us122mkii -v 1.0 -k 6.12.122+deb13-amd64 --force`
  + `dkms install … --force` → fresh `.ko` in
  `/lib/modules/…/updates/dkms/`, alias DB repopulated → the module now
  auto-loads on future boots.
- Smoke test on stock: 2 s aplay + 2 s arecord @48k stereo S32_LE (the
  device exposes only S32_LE — it's a 24-bit ADC/DAC) — full delivery
  (exactly 96000 capture frames), zero WARN/xhci lines in dmesg (the
  pre-fix build floods WARNs in this exact scenario), capture content is
  preamp noise floor only (peak ≈ −46 dBFS), no oops/BUG.
- `make` in the tree is clean against the stock headers; PipeWire
  re-selected the TASCAM pro nodes as default sink/source on card
  appearance.

## 8. Review fixes and two-interface bench (2026-12-23, `412bf68` + `e1a55c4`)

Two US-122MKIIs attached (`1-2` and `3-1.3.1`), MIDI OUT of each wired to
the MIDI IN of the other. Kernel `6.12.122+deb13-amd64`, module reloaded
via `update-reload.sh` (DKMS copy at `updates/dkms/`).

### 8.1 Fixes in `412bf68`

- **`pcm_close()` substream-pointer leak:** clear the direction's substream
  pointer under `tascam->lock` in close as well as in `hw_free()`. A
  substream opened but never configured skipped `hw_free()`, leaving the
  pointer set, which kept `__stream_should_stop_locked()` from ever stopping
  the stream and blocked rate changes with `-EBUSY`.
- **MIDI-IN silent death:** `tascam_midi_in_complete()` now ends the chain
  only on teardown errors (`-ENOENT`, `-ECONNRESET`, `-ESHUTDOWN`); other
  statuses are logged (`dev_err_ratelimited`) and the URB is resubmitted,
  with the failed packet discarded. Previously any non-zero status returned
  without resubmitting or logging, ending MIDI input until close/reopen.
- **MIDI-OUT close race:** `tascam_midi_close()` now clears `midi_output`
  and kills `midi_out_urb` on output close, so a reopen cannot find an
  in-flight URB and lose the bytes already taken from rawmidi.
- **Rate path:** `tascam_set_rate()` heap-allocates the 3-byte SET_CUR
  payload (stack is not a USB transfer buffer) and takes `stream_mutex`, so
  concurrent `hw_params` calls cannot interleave rate changes. All three
  callers (`pcm_hw_params`, `tascam_reset_resume`, probe) call it outside
  `stream_mutex`.
- **Probe cleanup:** restores alternate setting 0 on any failure after the
  alt-1 switch, not only a rate failure.
- **Capture casts:** byte assembly casts to `u32` before shifting.

### 8.2 Hardware results

- Audio (48 kHz, 24-bit stereo, S32_LE): 3 s captures on both cards full
  length (1,152,044-byte WAV each); 3 s silent playback on card 0 clean;
  both PCM streams returned to `closed` afterwards.
- MIDI, **no audio stream** running (the fix's main behavioural result —
  previously MIDI did not flow in this state after reload/replug; note a
  MIDI open still arms the driver's silent ghost stream via `midi_hold`):

  | Test | Direction | Received | Loss | Median latency |
  |---|---|---|---|---|
  | Idle, 1 msg / 50 ms (200) | 0→1 | 199/200 | 0.5% | 2.9 ms |
  | Idle, 1 msg / 50 ms (200) | 1→0 | 200/200 | 0% | 1.5 ms |
  | Paced ~3 kB/s (3000) | 0→1 | 2999/3000 | 0.03% | 3.4 ms |
  | Paced ~3 kB/s (3000) | 1→0 | 2999/3000 | 0.03% | 4.1 ms |
  | Burst, back-to-back (2000) | 0→1 | 500/2000 | 75% | 555 ms (queue) |
  | Burst, back-to-back (2000) | 1→0 | 501/2000 | 75% | 558 ms (queue) |

  The occasional single dropped message (~1 per 200–3000) is usually the
  first of a run. A few leading `00` bytes were seen at the receiver when
  playback started; harmless. Burst loss (75%, i.e. the receiver gets about
  half the bytes at wire saturation) is unchanged by the fix and looks
  device-side; the driver still has only one MIDI-IN URB in flight.
- Bench script: `/tmp/opencode/midi_bench.py` (`latency`, `paced`, `burst`
  modes; device nodes `midiC0D0` / `midiC1D0`). `/tmp` is cleared by
  reboots — recreate it if missing.

### 8.3 Remaining review items — fixes and results (`e1a55c4`)

- **Multi-URB MIDI-IN (tested, reverted):** tried 4 in-flight bulk-IN
  URBs. On card0→card1 the bench improved from ~75% to ~46.6% loss, but
  the opposite direction stayed at 75%, and parsing showed apparent
  duplicates/reordering caused by byte loss across packet boundaries. A raw
  byte trace at 400 and 2000 messages showed the received stream is an
  in-order subsequence of what was sent (2000-message test: 3003/3000 bytes
  delivered in each direction, every delivered byte in order). Four URBs
  therefore do not fix the device/wire burst limit and add complexity, so
  the single-URB implementation was restored. Final single-URB bench: idle
  200/200 and 199/200; paced 3000/3000 and 2998/3000; burst 501/2000 each
  direction (75%, unchanged), no duplicates/reordering.
- **Playback underrun zero-fill:** `playback_complete()` caps each packet
  copy to frames the application has actually supplied, comparing
  `runtime->control->appl_ptr` with the current driver position derived
  from `status->hw_ptr` plus the frames already consumed in the URB loop;
  the remainder of the URB buffer stays zero from the existing `memset()`.
  Hardware check: wrote 300 frames then starved for 400 ms at 44.1/48/96 kHz;
  ALSA reported `XRUN`, and `prepare` → `write` → `start` → `drain` recovered
  cleanly at all three rates. Audible/loopback verification of the silence
  itself was not possible: the two cards' audio I/O are not patched together
  (1 kHz full-scale playback on card0, capture on both cards showed only
  low-level input noise, peak <1% FS).
- **Period floor:** `period_bytes_min = 96 * 8 = 768` bytes (one 1 ms/96 kHz
  URB in ALSA's 8-byte S32_LE stereo frame). `aplay`/`arecord` requests of
  16/64/72 frames at 48 kHz were granted 96-frame periods; 128 stayed 128.
- **DKMS install path:** `dkms.conf` now declares
  `DEST_MODULE_LOCATION[0]="/updates/dkms"` (what Debian's DKMS actually
  uses); `README.md` documents uninstalling both the manual `extra/us122mkii`
  and DKMS `updates/dkms` copies and notes the graph-wide effect of
  PipeWire's `default.clock.*`/`clock.force-*`.
- **`us122ctl`:** metadata lookup matches the key literally before
  extracting the value (no regex dots), status labels rate/latency as
  PipeWire-global, and failure of `wpctl set-default` is reported. Script
  syntax checked.
- **MIDI-IN 0xFD comment:** corrected to state that 0xFD is a reserved
  MIDI real-time status and data bytes are <0x80, so scanning stops only
  if a stream actually carries 0xFD (dropping/truncating that packet);
  still inherent to the UAC1 padding choice.

### 8.4 Open item

- **Clock drift:** playback uses a nominal-rate accumulator, capture uses
  device data; no feedback/drift compensation. Needs a long-duration test.
