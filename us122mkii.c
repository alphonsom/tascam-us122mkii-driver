// SPDX-License-Identifier: GPL-2.0-only
/*
 * ALSA driver for the TASCAM US-122MKII USB audio/MIDI interface
 *
 * Audio (isochronous playback + capture) is based on the reference driver
 * by Šerif Rami (https://github.com/serifpersia/us144mkii, us122mkii branch),
 * GPL-2.0. MIDI support (bulk endpoints) is adapted from the same author's
 * US-144MKII driver, whose bulk MIDI endpoints and packet framing are
 * identical to the US-122MKII.
 *
 * Device layout (interface 1, alt setting 1):
 *   EP 0x81 IN  isochronous  - audio capture   (6 bytes/frame, 24-bit stereo)
 *   EP 0x02 OUT isochronous  - audio playback  (6 bytes/frame, 24-bit stereo)
 *   EP 0x83 IN  bulk         - MIDI in         (9-byte framed packets)
 *   EP 0x04 OUT bulk         - MIDI out        (9-byte framed packets)
 */

#include <linux/module.h>
#include <linux/usb.h>
#include <linux/slab.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/rawmidi.h>
#include <sound/initval.h>

MODULE_AUTHOR("Serif Rami; US-122MKII adaptation");
MODULE_DESCRIPTION("TASCAM US-122MKII audio/MIDI driver");
/*
 * "GPL" (not the SPDX "GPL-2.0-only") on purpose: 6.12's modpost
 * (license_is_gpl_compatible(), include/linux/license.h) only accepts
 * the legacy strings "GPL", "GPL v2" and the "Dual BSD/GPL" family,
 * and would reject the SPDX form, breaking the build.  The exact
 * version is pinned by the SPDX-License-Identifier line above.
 */
MODULE_LICENSE("GPL");

#define USB_VID_TASCAM          0x0644
#define USB_PID_US122MKII       0x8021

#define EP_CAPTURE              0x81
#define EP_PLAYBACK             0x02
#define EP_MIDI_IN              0x83
#define EP_MIDI_OUT             0x04

#define BYTES_PER_FRAME         6
#define MAX_PACKET_SIZE         78

#define NUM_URBS                4
#define ISO_PACKETS_PER_URB     8

#define MIDI_PACKET_SIZE        9
#define MIDI_DATA_BYTES         8
#define MIDI_PAD_BYTE           0xFD
#define MIDI_MARKER_BYTE        0xE0

#define RT_H2D_CLASS_EP         (USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_ENDPOINT)
#define UAC_SET_CUR             0x01
#define UAC_SAMPLING_FREQ_CONTROL 0x0100

struct tascam_us122mkii {
	struct usb_device *dev;
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct snd_rawmidi *rmidi;

	struct snd_pcm_substream *capture_substream;
	struct snd_pcm_substream *playback_substream;

	struct urb *pump_urbs[NUM_URBS];
	struct urb *capture_urbs[NUM_URBS];

	struct usb_anchor pump_anchor;
	struct usb_anchor capture_anchor;

	spinlock_t lock;

	int usb_stream_running;
	int capture_is_running;
	int playback_is_running;
	int midi_hold;

	/*
	 * Per-direction URB state (guarded by tascam->lock).
	 *  pump_armed    - playback EP URBs are submitted / will be resubmitted
	 *  capture_armed - capture EP URBs are submitted / will be resubmitted
	 * A direction may be armed without its substream running (a silent
	 * "ghost" stream, kept alive for the other direction or for MIDI).
	 * usb_stream_running is 1 while either direction is armed.
	 */
	bool pump_armed;
	bool capture_armed;

	/*
	 * Set in disconnect() before the URBs are killed; once set,
	 * __tascam_arm_direction() refuses to (re)arm anything, so no URB can
	 * outlive the disconnect cleanup.
	 */
	bool disconnected;

	/*
	 * Serializes the process-context arm/disarm paths against each
	 * other: pcm_hw_free, pcm_close, the MIDI open/close callbacks and
	 * the suspend/resume/reset_resume callbacks take it, and it covers
	 * the anchor kills (which may sleep).  NOT taken from
	 * pcm_trigger(): that runs with the ALSA substream spinlock held
	 * and arms through the atomic __tascam_arm_direction() instead.
	 * URB completion handlers never take it.
	 */
	struct mutex stream_mutex;

	unsigned int current_rate;
	unsigned int accum;

	snd_pcm_uframes_t capture_hw_ptr;
	snd_pcm_uframes_t playback_hw_ptr;

	/* MIDI */
	struct snd_rawmidi_substream *midi_input;
	struct snd_rawmidi_substream *midi_output;
	struct urb *midi_in_urb;
	struct urb *midi_out_urb;
	u8 *midi_in_buf;
	u8 *midi_out_buf;
	struct usb_anchor midi_anchor;
	spinlock_t midi_lock;
	bool midi_out_active;
};

/*
 * Process context only: takes stream_mutex so two concurrent hw_params
 * calls cannot interleave their SET_CUR transfers.  The payload is a heap
 * buffer because USB transfers must not use the stack.
 */
static int tascam_set_rate(struct tascam_us122mkii *tascam, unsigned int rate)
{
	int err = 0;
	u8 *payload;

	payload = kzalloc(3, GFP_KERNEL);
	if (!payload)
		return -ENOMEM;

	mutex_lock(&tascam->stream_mutex);

	spin_lock_irq(&tascam->lock);
	if (tascam->usb_stream_running) {
		bool same = tascam->current_rate == rate;

		spin_unlock_irq(&tascam->lock);
		if (same)
			goto out;
		dev_warn(&tascam->dev->dev,
			 "TASCAM: rate change to %u Hz while running, ignored\n", rate);
		err = -EBUSY;
		goto out;
	}
	spin_unlock_irq(&tascam->lock);

	switch (rate) {
		case 44100:
			payload[0] = 0x44; payload[1] = 0xAC; payload[2] = 0x00;
			break;
		case 48000:
			payload[0] = 0x80; payload[1] = 0xBB; payload[2] = 0x00;
			break;
		case 88200:
			payload[0] = 0x88; payload[1] = 0x58; payload[2] = 0x01;
			break;
		case 96000:
			payload[0] = 0x00; payload[1] = 0x77; payload[2] = 0x01;
			break;
		default:
			err = -EINVAL;
			goto out;
	}

	err = usb_control_msg(tascam->dev, usb_sndctrlpipe(tascam->dev, 0),
						  UAC_SET_CUR, RT_H2D_CLASS_EP, UAC_SAMPLING_FREQ_CONTROL,
						  EP_CAPTURE, payload, 3, 1000);
	if (err < 0) {
		dev_err(&tascam->dev->dev, "TASCAM: failed to set rate %u Hz (%d)\n",
			rate, err);
		goto out;
	}

	dev_info(&tascam->dev->dev, "TASCAM: rate set to %u Hz\n", rate);
	spin_lock_irq(&tascam->lock);
	tascam->current_rate = rate;
	tascam->accum = 0;
	spin_unlock_irq(&tascam->lock);
	err = 0;

out:
	mutex_unlock(&tascam->stream_mutex);
	kfree(payload);
	return err;
}

static void playback_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	int i, f, err;
	u8 *dst;
	u32 *src;
	unsigned int frames, bytes;

	if (urb->status == -ENOENT || urb->status == -ECONNRESET ||
		urb->status == -ESHUTDOWN)
		return;

	spin_lock_irqsave(&tascam->lock, flags);

	if (!tascam->pump_armed) {
		spin_unlock_irqrestore(&tascam->lock, flags);
		return;
	}

	substream = tascam->playback_substream;
	runtime = (substream) ? substream->runtime : NULL;

	for (i = 0; i < ISO_PACKETS_PER_URB; i++) {

		tascam->accum += tascam->current_rate;
		frames = tascam->accum / 8000;
		tascam->accum %= 8000;

		bytes = frames * BYTES_PER_FRAME;

		urb->iso_frame_desc[i].offset = i * MAX_PACKET_SIZE;
		urb->iso_frame_desc[i].length = bytes;
		urb->iso_frame_desc[i].status = 0;

		dst = urb->transfer_buffer + urb->iso_frame_desc[i].offset;

		memset(dst, 0, bytes);

		if (tascam->playback_is_running && runtime) {
			snd_pcm_uframes_t hw_mod =
				runtime->status->hw_ptr % runtime->buffer_size;
			snd_pcm_uframes_t hw_delta = tascam->playback_hw_ptr;
			snd_pcm_sframes_t avail;
			int copy_frames = frames;

			if (hw_delta < hw_mod)
				hw_delta += runtime->buffer_size;
			hw_delta -= hw_mod;

			/*
			 * Only copy what the application has actually supplied;
			 * the rest of the packet stays zero (memset above), so an
			 * underrun outputs silence instead of stale ring data.
			 * status->hw_ptr still points at the last reported
			 * period boundary, so add the frames already consumed
			 * in this URB loop to get the current position.  Both
			 * pointers are in ALSA's extended frame domain; a
			 * negative result means the application is behind
			 * (underrun).
			 */
			avail = (snd_pcm_sframes_t)
				(READ_ONCE(runtime->control->appl_ptr) -
				 (runtime->status->hw_ptr + hw_delta));
			if (avail < 0)
				avail = 0;
			if (avail > runtime->buffer_size)
				avail = runtime->buffer_size;
			if (copy_frames > avail)
				copy_frames = (int)avail;

			if (copy_frames > 0) {
				int pos_bytes = frames_to_bytes(runtime, tascam->playback_hw_ptr);
				int chunk_bytes = frames_to_bytes(runtime, copy_frames);

				src = (u32 *)(runtime->dma_area + pos_bytes);

				if (pos_bytes + chunk_bytes > frames_to_bytes(runtime, runtime->buffer_size))
					chunk_bytes = frames_to_bytes(runtime, runtime->buffer_size) - pos_bytes;

				int frames1 = bytes_to_frames(runtime, chunk_bytes);
				for (f = 0; f < frames1; f++) {
					dst[0] = (src[0] >> 8); dst[1] = (src[0] >> 16); dst[2] = (src[0] >> 24);
					dst[3] = (src[1] >> 8); dst[4] = (src[1] >> 16); dst[5] = (src[1] >> 24);
					dst += BYTES_PER_FRAME; src += 2;
				}

				if (chunk_bytes < frames_to_bytes(runtime, copy_frames)) {
					src = (u32 *)runtime->dma_area;
					int frames2 = copy_frames - frames1;
					for (f = 0; f < frames2; f++) {
						dst[0] = (src[0] >> 8); dst[1] = (src[0] >> 16); dst[2] = (src[0] >> 24);
						dst[3] = (src[1] >> 8); dst[4] = (src[1] >> 16); dst[5] = (src[1] >> 24);
						dst += BYTES_PER_FRAME; src += 2;
					}
				}
			}

			tascam->playback_hw_ptr += frames;
			if (tascam->playback_hw_ptr >= runtime->buffer_size)
				tascam->playback_hw_ptr -= runtime->buffer_size;
		}
	}

	/*
	 * Re-anchor while still holding the lock: giveback unanchors the URB
	 * before this callback runs, and usb_submit_urb() alone does not put
	 * it back into the anchor.  Being in the anchor (and visible under
	 * tascam->lock, which the disarming side takes first) guarantees that
	 * a concurrent usb_kill_anchored_urbs() sees this URB, waits for this
	 * callback to finish, and rejects the resubmit below with -EPERM -
	 * so the PCM buffer cannot be freed while we still reference it.
	 */
	usb_anchor_urb(urb, &tascam->pump_anchor);

	spin_unlock_irqrestore(&tascam->lock, flags);

	if (tascam->playback_is_running && substream)
		snd_pcm_period_elapsed(substream);

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err < 0) {
		usb_unanchor_urb(urb);
		/*
		 * The URB chain is broken (device going away, memory
		 * pressure, ...).  Disarm the direction so the remaining
		 * in-flight URBs stop resubmitting; the next trigger START
		 * can then retry from scratch.  Atomic context: no kill.
		 */
		spin_lock_irq(&tascam->lock);
		tascam->pump_armed = false;
		tascam->usb_stream_running = tascam->pump_armed ||
					     tascam->capture_armed;
		spin_unlock_irq(&tascam->lock);
		dev_err_ratelimited(&tascam->dev->dev,
				    "TASCAM: playback URB resubmit failed (%d)\n",
				    err);
	}
}

static void capture_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	int i, f, err;
	u8 *src;
	u32 *dst;

	if (urb->status == -ENOENT || urb->status == -ECONNRESET ||
		urb->status == -ESHUTDOWN)
		return;

	spin_lock_irqsave(&tascam->lock, flags);

	if (!tascam->capture_armed) {
		spin_unlock_irqrestore(&tascam->lock, flags);
		return;
	}

	substream = tascam->capture_substream;

	if (tascam->capture_is_running && substream) {
		runtime = substream->runtime;

		for (i = 0; i < ISO_PACKETS_PER_URB; i++) {
			int len = urb->iso_frame_desc[i].actual_length;
			if (len < BYTES_PER_FRAME) continue;

			int frames = len / BYTES_PER_FRAME;
			int bytes = frames_to_bytes(runtime, frames);
			int pos_bytes = frames_to_bytes(runtime, tascam->capture_hw_ptr);

			src = urb->transfer_buffer + urb->iso_frame_desc[i].offset;
			dst = (u32 *)(runtime->dma_area + pos_bytes);

			int chunk = bytes;
			if (pos_bytes + chunk > frames_to_bytes(runtime, runtime->buffer_size))
				chunk = frames_to_bytes(runtime, runtime->buffer_size) - pos_bytes;

			int frames1 = bytes_to_frames(runtime, chunk);
			for (f = 0; f < frames1; f++) {
				dst[0] = ((u32)src[2] << 24) | ((u32)src[1] << 16) | ((u32)src[0] << 8);
				dst[1] = ((u32)src[5] << 24) | ((u32)src[4] << 16) | ((u32)src[3] << 8);
				src += BYTES_PER_FRAME; dst += 2;
			}

			if (chunk < bytes) {
				dst = (u32 *)runtime->dma_area;
				int frames2 = frames - frames1;
				for (f = 0; f < frames2; f++) {
					dst[0] = ((u32)src[2] << 24) | ((u32)src[1] << 16) | ((u32)src[0] << 8);
					dst[1] = ((u32)src[5] << 24) | ((u32)src[4] << 16) | ((u32)src[3] << 8);
					src += BYTES_PER_FRAME; dst += 2;
				}
			}

			tascam->capture_hw_ptr += frames;
			if (tascam->capture_hw_ptr >= runtime->buffer_size)
				tascam->capture_hw_ptr -= runtime->buffer_size;
		}
	}

	for (i = 0; i < ISO_PACKETS_PER_URB; i++) {
		urb->iso_frame_desc[i].offset = i * MAX_PACKET_SIZE;
		urb->iso_frame_desc[i].length = MAX_PACKET_SIZE;
		urb->iso_frame_desc[i].status = 0;
	}

	/* Re-anchor before resubmitting; see the note in playback_complete(). */
	usb_anchor_urb(urb, &tascam->capture_anchor);

	spin_unlock_irqrestore(&tascam->lock, flags);

	if (tascam->capture_is_running && substream)
		snd_pcm_period_elapsed(substream);

	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err < 0) {
		usb_unanchor_urb(urb);
		/* See the note in playback_complete(). */
		spin_lock_irq(&tascam->lock);
		tascam->capture_armed = false;
		tascam->usb_stream_running = tascam->pump_armed ||
					     tascam->capture_armed;
		spin_unlock_irq(&tascam->lock);
		dev_err_ratelimited(&tascam->dev->dev,
				    "TASCAM: capture URB resubmit failed (%d)\n",
				    err);
	}
}

/*
 * Arm and submit one direction's URBs (idempotent).
 *
 * The device expects the full isochronous stream (both endpoints) even when
 * only one direction is actively streaming, so callers normally arm both
 * directions; an unarmed direction carries silence (pump) or discards data
 * (capture) while it is not running.  The device only emits data on its
 * MIDI-IN bulk endpoint while this stream is running, so MIDI open arms it
 * too and holds it via midi_hold.
 */

/*
 * Atomic core of the arming path.  Must not sleep: pcm_trigger() runs with
 * the ALSA substream spinlock held (the core calls trigger() from
 * snd_pcm_action_lock_irq()), so the trigger path uses this variant; the
 * process-context callers use __tascam_start_direction() instead.
 *
 * On a partial submit failure the direction is disarmed again so the next
 * arm can retry from scratch: the URBs already submitted in this call are
 * not resubmitted (the completion handlers gate on the armed flag) and die
 * after their next giveback.
 */
static int __tascam_arm_direction(struct tascam_us122mkii *tascam,
				  struct urb *urbs[NUM_URBS],
				  struct usb_anchor *anchor, bool *armed)
{
	int i, err = 0;

	if (tascam->disconnected)
		return 0;

	spin_lock_irq(&tascam->lock);
	if (*armed) {
		spin_unlock_irq(&tascam->lock);
		return 0;
	}
	*armed = true;
	tascam->usb_stream_running = 1;
	spin_unlock_irq(&tascam->lock);

	for (i = 0; i < NUM_URBS; i++) {
		usb_anchor_urb(urbs[i], anchor);
		err = usb_submit_urb(urbs[i], GFP_ATOMIC);
		if (err < 0) {
			usb_unanchor_urb(urbs[i]);
			break;
		}
	}

	if (err < 0) {
		spin_lock_irq(&tascam->lock);
		*armed = false;
		tascam->usb_stream_running = tascam->pump_armed ||
					     tascam->capture_armed;
		spin_unlock_irq(&tascam->lock);
		dev_err(&tascam->dev->dev,
			"TASCAM: failed to submit URBs (%d)\n", err);
	}
	return err;
}

/*
 * Process-context arm with failure cleanup.  Caller must hold
 * tascam->stream_mutex.  Unlike the atomic core, this reaps the anchor on a
 * partial submit failure (usb_kill_anchored_urbs() may sleep), so no URB
 * submitted in this call can survive a failed arm.
 */
static int __tascam_start_direction(struct tascam_us122mkii *tascam,
				    struct urb *urbs[NUM_URBS],
				    struct usb_anchor *anchor, bool *armed)
{
	int err;

	err = __tascam_arm_direction(tascam, urbs, anchor, armed);
	if (err < 0)
		usb_kill_anchored_urbs(anchor);
	return err;
}

/*
 * Decide whether the stream may be torn down: only when no PCM substream and
 * no MIDI user still needs it. Caller must hold tascam->lock. If this returns
 * true, the caller must kill both URB anchors WITHOUT the lock held (killing
 * anchored URBs can sleep).
 */
static bool __stream_should_stop_locked(struct tascam_us122mkii *tascam)
{
	if (!tascam->usb_stream_running)
		return false;
	if (tascam->capture_substream || tascam->playback_substream)
		return false;
	if (tascam->midi_hold > 0)
		return false;

	tascam->pump_armed = false;
	tascam->capture_armed = false;
	tascam->usb_stream_running = 0;
	return true;
}

/*
 * Process-context helper: stop the stream if nothing needs it anymore.
 * Caller must hold tascam->stream_mutex, which makes the disarm+kill
 * atomic against a concurrent __tascam_start_direction().
 */
static void __tascam_stop_stream_if_idle(struct tascam_us122mkii *tascam)
{
	unsigned long flags;
	bool kill;

	spin_lock_irqsave(&tascam->lock, flags);
	kill = __stream_should_stop_locked(tascam);
	spin_unlock_irqrestore(&tascam->lock, flags);

	if (kill) {
		usb_kill_anchored_urbs(&tascam->pump_anchor);
		usb_kill_anchored_urbs(&tascam->capture_anchor);
	}
}

static int pcm_open(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);

	static const struct snd_pcm_hardware hw = {
		/*
		 * RESUME: user space may restart a suspended stream with
		 * the RESUME ioctl (trigger RESUME re-arms the URBs).
		 */
		.info = (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_RESUME),
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
		.rates = (SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
		SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000),
		.rate_min = 44100, .rate_max = 96000,
		.channels_min = 2, .channels_max = 2,
		.buffer_bytes_max = 1024 * 1024,
		/*
		 * One URB is 8 iso packets = 1 ms = 96 frames at 96 kHz.
		 * ALSA S32_LE stereo is 8 bytes/frame (not the 6-byte wire
		 * frame), so the floor is 96 * 8 = 768 bytes.  Periods
		 * shorter than that cannot be serviced by the completion
		 * cadence and only add wakeups.
		 */
		.period_bytes_min = 96 * 8,
		.period_bytes_max = 1024 * 1024,
		.periods_min = 2, .periods_max = 1024,
	};

	substream->runtime->hw = hw;

	spin_lock_irq(&tascam->lock);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		tascam->capture_substream = substream;
	else
		tascam->playback_substream = substream;
	spin_unlock_irq(&tascam->lock);

	return 0;
}

/*
 * The ALSA core frees this stream's DMA buffer right after this callback
 * returns (snd_pcm_release_substream(): do_hw_free() ->
 * snd_pcm_lib_free_pages(), and only then ops->close()), while URBs of the
 * other direction may still be in flight - the stream is shared.  So by the
 * time we return, no URB completion may reference this substream's runtime
 * any more.
 *
 * Clear this direction's substream pointer, disarm the direction and
 * synchronously kill its URBs, all under stream_mutex.  A completion that
 * already passed the armed check re-anchors the URB under tascam->lock
 * before returning, so the kill sees it, waits for the callback to finish,
 * and rejects its resubmit with -EPERM; the buffer free is therefore safe.
 *
 * The substream pointer is cleared here (before the kill returns, not only
 * in close()) so that a foreign caller - e.g. the other direction's
 * trigger(START) or a MIDI open, which arms a silent "ghost" stream - can
 * only ever re-arm this direction as a ghost that sees a NULL substream and
 * never touches the freed runtime.
 */
static int pcm_hw_free(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	struct usb_anchor *anchor;
	bool kill;

	mutex_lock(&tascam->stream_mutex);

	spin_lock_irq(&tascam->lock);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		kill = tascam->capture_armed;
		tascam->capture_substream = NULL;
		tascam->capture_is_running = 0;
		tascam->capture_armed = false;
		anchor = &tascam->capture_anchor;
	} else {
		kill = tascam->pump_armed;
		tascam->playback_substream = NULL;
		tascam->playback_is_running = 0;
		tascam->pump_armed = false;
		anchor = &tascam->pump_anchor;
	}
	tascam->usb_stream_running = tascam->pump_armed ||
				     tascam->capture_armed;
	spin_unlock_irq(&tascam->lock);

	if (kill)
		usb_kill_anchored_urbs(anchor);

	mutex_unlock(&tascam->stream_mutex);
	return 0;
}

static int pcm_close(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	bool capture = (substream->stream == SNDRV_PCM_STREAM_CAPTURE);
	bool running, kill;

	/*
	 * hw_free() (which the core runs before this callback, but only if
	 * hw_params was done) already stopped this direction's URBs while
	 * the buffer was still valid.  Clear the substream pointer here too:
	 * for a substream that was opened but never configured hw_free()
	 * does not run, and a stale pointer would keep the stream alive.
	 */
	mutex_lock(&tascam->stream_mutex);

	spin_lock_irq(&tascam->lock);
	if (capture)
		tascam->capture_substream = NULL;
	else
		tascam->playback_substream = NULL;
	running = tascam->usb_stream_running;
	kill = __stream_should_stop_locked(tascam);
	spin_unlock_irq(&tascam->lock);

	if (kill) {
		usb_kill_anchored_urbs(&tascam->pump_anchor);
		usb_kill_anchored_urbs(&tascam->capture_anchor);
		mutex_unlock(&tascam->stream_mutex);
		return 0;
	}

	if (!running) {
		/* Never streamed: nothing to tear down, nothing to keep up. */
		mutex_unlock(&tascam->stream_mutex);
		return 0;
	}

	/*
	 * The stream must keep running for another consumer (the other PCM
	 * direction or a held-open MIDI port).  Bring this direction back as
	 * a silent ghost so the device sees the full isochronous stream
	 * again.  The substream pointer is NULL now, so the ghost
	 * completions only send silence / discard data and never touch the
	 * (already freed) runtime.
	 */
	if (capture)
		__tascam_start_direction(tascam, tascam->capture_urbs,
					 &tascam->capture_anchor,
					 &tascam->capture_armed);
	else
		__tascam_start_direction(tascam, tascam->pump_urbs,
					 &tascam->pump_anchor,
					 &tascam->pump_armed);
	mutex_unlock(&tascam->stream_mutex);
	return 0;
}

static int pcm_hw_params(struct snd_pcm_substream *substream, struct snd_pcm_hw_params *params)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	return tascam_set_rate(tascam, params_rate(params));
}

static int pcm_prepare(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	spin_lock_irq(&tascam->lock);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		/*
		 * Re-claim the substream: hw_free() clears the pointer, which
		 * is what makes the post-release ghost re-arm safe - but a
		 * userspace HW_FREE ioctl on a still-open substream must not
		 * leave it disowned.  prepare() always precedes
		 * trigger(START), so by the time the URBs are armed the
		 * pointer is valid again.
		 */
		tascam->capture_substream = substream;
		tascam->capture_hw_ptr = 0;
	} else {
		tascam->playback_substream = substream;
		tascam->playback_hw_ptr = 0;
		if (!tascam->usb_stream_running) tascam->accum = 0;
	}
	spin_unlock_irq(&tascam->lock);
	return 0;
}

static int pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	bool capture = (substream->stream == SNDRV_PCM_STREAM_CAPTURE);
	int err = 0;

	/*
	 * The ALSA core calls trigger() with the substream spinlock held
	 * (snd_pcm_action_lock_irq(); the lock is a spinlock for classic
	 * drivers), so every path here must be atomic: no mutex, no anchor
	 * kill.  URB submission is atomic (GFP_ATOMIC); a broken URB chain
	 * is torn down in the completion handlers, and the stream_mutex
	 * users (hw_free, close, MIDI, suspend/resume) serialize with this
	 * path through the armed flags under tascam->lock.
	 */
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		spin_lock_irq(&tascam->lock);
		if (capture)
			tascam->capture_is_running = 1;
		else
			tascam->playback_is_running = 1;
		spin_unlock_irq(&tascam->lock);

		/* Arm both directions (the device wants the full stream). */
		err = __tascam_arm_direction(tascam, tascam->pump_urbs,
					     &tascam->pump_anchor,
					     &tascam->pump_armed);
		if (!err)
			err = __tascam_arm_direction(tascam,
						     tascam->capture_urbs,
						     &tascam->capture_anchor,
						     &tascam->capture_armed);
		if (err < 0) {
			spin_lock_irq(&tascam->lock);
			if (capture)
				tascam->capture_is_running = 0;
			else
				tascam->playback_is_running = 0;
			spin_unlock_irq(&tascam->lock);
		}
		return err;

	case SNDRV_PCM_TRIGGER_STOP:
		spin_lock_irq(&tascam->lock);
		if (capture)
			tascam->capture_is_running = 0;
		else
			tascam->playback_is_running = 0;
		spin_unlock_irq(&tascam->lock);
		return 0;

	case SNDRV_PCM_TRIGGER_SUSPEND:
		/*
		 * System suspend: the ALSA core (the PCM device's pm ops)
		 * calls this for each running substream, before the HCD
		 * suspend unlinks the URBs.  Mark the whole shared stream
		 * down: the in-flight URBs are not resubmitted (the armed
		 * flags gate the completions); tascam_suspend() then kills
		 * the anchors to synchronize with the completions.
		 * RESUME (or re-prepare + START) from user space brings a
		 * direction back up again.
		 */
		spin_lock_irq(&tascam->lock);
		if (capture)
			tascam->capture_is_running = 0;
		else
			tascam->playback_is_running = 0;
		tascam->pump_armed = false;
		tascam->capture_armed = false;
		tascam->usb_stream_running = 0;
		spin_unlock_irq(&tascam->lock);
		return 0;

	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t pcm_pointer(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);

	/*
	 * The completion handlers update the hw pointers without taking
	 * tascam->lock; keep this lockless read single-shot.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return READ_ONCE(tascam->capture_hw_ptr);
	return READ_ONCE(tascam->playback_hw_ptr);
}

static const struct snd_pcm_ops pcm_ops = {
	.open = pcm_open,
	.close = pcm_close,
	.ioctl = snd_pcm_lib_ioctl,
	.hw_params = pcm_hw_params,
	.hw_free = pcm_hw_free,
	.prepare = pcm_prepare,
	.trigger = pcm_trigger,
	.pointer = pcm_pointer,
};

/* ---------------------------------------------------------------------------
 * MIDI (bulk endpoints 0x83 IN / 0x04 OUT)
 *
 * Framing: each bulk transfer is 9 bytes. Bytes 0..7 carry up to 8 MIDI bytes,
 * unused trailing slots padded with 0xFD; byte 8 is a marker (0xE0 on OUT).
 * ------------------------------------------------------------------------- */

static void tascam_midi_out_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_rawmidi_substream *sub;
	unsigned long flags;
	int count;

	spin_lock_irqsave(&tascam->midi_lock, flags);
	sub = tascam->midi_output;

	if (urb->status || !sub || !tascam->midi_out_active) {
		tascam->midi_out_active = false;
		spin_unlock_irqrestore(&tascam->midi_lock, flags);
		return;
	}

	count = snd_rawmidi_transmit(sub, tascam->midi_out_buf, MIDI_DATA_BYTES);
	if (count > 0) {
		if (count < MIDI_DATA_BYTES)
			memset(tascam->midi_out_buf + count, MIDI_PAD_BYTE, MIDI_DATA_BYTES - count);

		tascam->midi_out_buf[MIDI_DATA_BYTES] = MIDI_MARKER_BYTE;
		urb->transfer_buffer_length = MIDI_PACKET_SIZE;

		usb_anchor_urb(urb, &tascam->midi_anchor);
		if (usb_submit_urb(urb, GFP_ATOMIC) < 0) {
			usb_unanchor_urb(urb);
			tascam->midi_out_active = false;
		}
	} else {
		tascam->midi_out_active = false;
	}

	spin_unlock_irqrestore(&tascam->midi_lock, flags);
}

static void tascam_midi_output_trigger(struct snd_rawmidi_substream *sub, int up)
{
	struct tascam_us122mkii *tascam = sub->rmidi->private_data;
	unsigned long flags;
	int count;

	spin_lock_irqsave(&tascam->midi_lock, flags);
	if (up) {
		tascam->midi_output = sub;
		if (!tascam->midi_out_active) {
			tascam->midi_out_active = true;
			count = snd_rawmidi_transmit(sub, tascam->midi_out_buf, MIDI_DATA_BYTES);
			if (count > 0) {
				if (count < MIDI_DATA_BYTES)
					memset(tascam->midi_out_buf + count, MIDI_PAD_BYTE, MIDI_DATA_BYTES - count);

				tascam->midi_out_buf[MIDI_DATA_BYTES] = MIDI_MARKER_BYTE;
				tascam->midi_out_urb->transfer_buffer_length = MIDI_PACKET_SIZE;

				usb_anchor_urb(tascam->midi_out_urb, &tascam->midi_anchor);
				if (usb_submit_urb(tascam->midi_out_urb, GFP_ATOMIC) < 0) {
					usb_unanchor_urb(tascam->midi_out_urb);
					tascam->midi_out_active = false;
				}
			} else {
				tascam->midi_out_active = false;
			}
		}
	} else {
		tascam->midi_output = NULL;
	}
	spin_unlock_irqrestore(&tascam->midi_lock, flags);
}

static void tascam_midi_in_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_rawmidi_substream *sub;
	unsigned long flags;
	int len = 0, err;

	switch (urb->status) {
	case 0:
		break;
	case -ENOENT:
	case -ECONNRESET:
	case -ESHUTDOWN:
		/* Killed or unplugged: the chain ends here by design. */
		return;
	default:
		/*
		 * Transient bulk error: drop this packet but keep the chain
		 * alive.  Returning here would silently end MIDI input until
		 * the port is closed and reopened.
		 */
		dev_err_ratelimited(&tascam->dev->dev,
				    "TASCAM: MIDI IN transfer error (%d)\n",
				    urb->status);
		break;
	}

	spin_lock_irqsave(&tascam->midi_lock, flags);
	sub = tascam->midi_input;
	spin_unlock_irqrestore(&tascam->midi_lock, flags);

	if (!urb->status && urb->actual_length == MIDI_PACKET_SIZE && sub) {
		/*
		 * The device pads the data bytes with 0xFD (the UAC1
		 * "unused data byte") and always sends full 9-byte
		 * packets, byte 8 being a 0x00 marker - verified against
		 * hardware via the MIDI loopback.  Scanning for the first
		 * 0xFD strips the padding.  MIDI data bytes are < 0x80
		 * and 0xFD is a reserved real-time status, so this only
		 * misbehaves if a stream actually carries 0xFD: the packet
		 * is then dropped or truncated at that byte.  That is
		 * inherent to UAC1's 0xFD padding choice and not fixable in
		 * the driver.
		 */
		while (len < MIDI_DATA_BYTES && ((u8 *)urb->transfer_buffer)[len] != MIDI_PAD_BYTE)
			len++;
		if (len > 0)
			snd_rawmidi_receive(sub, urb->transfer_buffer, len);
	}

	usb_anchor_urb(urb, &tascam->midi_anchor);
	err = usb_submit_urb(urb, GFP_ATOMIC);
	if (err < 0) {
		usb_unanchor_urb(urb);
		/*
		 * The MIDI-IN chain is dead (the port stays open but
		 * receives nothing until it is closed and reopened, or
		 * the system resume path re-submits it).
		 */
		dev_err_ratelimited(&tascam->dev->dev,
				    "TASCAM: MIDI IN URB resubmit failed (%d)\n",
				    err);
	}
}

static void tascam_midi_input_trigger(struct snd_rawmidi_substream *sub, int up)
{
	struct tascam_us122mkii *tascam = sub->rmidi->private_data;
	unsigned long flags;

	spin_lock_irqsave(&tascam->midi_lock, flags);
	tascam->midi_input = up ? sub : NULL;
	spin_unlock_irqrestore(&tascam->midi_lock, flags);
}

static int tascam_midi_open(struct snd_rawmidi_substream *substream)
{
	struct tascam_us122mkii *tascam = substream->rmidi->private_data;
	int err;

	/*
	 * The device only clocks its MIDI endpoints while the isochronous audio
	 * stream is running, so hold that stream open for the life of the MIDI
	 * port (a silent "ghost" stream if no PCM is active).
	 *
	 * stream_mutex is held across the whole operation so the MIDI-IN URB
	 * submit is serialized against tascam_midi_close() (kill) and
	 * tascam_resume() (re-submit).
	 */
	mutex_lock(&tascam->stream_mutex);
	spin_lock_irq(&tascam->lock);
	tascam->midi_hold++;
	spin_unlock_irq(&tascam->lock);

	err = __tascam_start_direction(tascam, tascam->pump_urbs,
				       &tascam->pump_anchor,
				       &tascam->pump_armed);
	if (!err)
		err = __tascam_start_direction(tascam, tascam->capture_urbs,
					       &tascam->capture_anchor,
					       &tascam->capture_armed);
	if (err < 0)
		goto unhold;

	if (substream->stream == SNDRV_RAWMIDI_STREAM_OUTPUT) {
		spin_lock_irq(&tascam->midi_lock);
		tascam->midi_out_active = false;
		spin_unlock_irq(&tascam->midi_lock);
	} else {
		usb_anchor_urb(tascam->midi_in_urb, &tascam->midi_anchor);
		err = usb_submit_urb(tascam->midi_in_urb, GFP_KERNEL);
		if (err < 0) {
			usb_unanchor_urb(tascam->midi_in_urb);
			err = -EIO;
			goto unhold;
		}
	}
	mutex_unlock(&tascam->stream_mutex);
	return 0;

unhold:
	spin_lock_irq(&tascam->lock);
	if (tascam->midi_hold > 0)
		tascam->midi_hold--;
	spin_unlock_irq(&tascam->lock);
	__tascam_stop_stream_if_idle(tascam);
	mutex_unlock(&tascam->stream_mutex);
	return err;
}

static int tascam_midi_close(struct snd_rawmidi_substream *substream)
{
	struct tascam_us122mkii *tascam = substream->rmidi->private_data;

	/* See tascam_midi_open(): stream_mutex held across the whole op. */
	mutex_lock(&tascam->stream_mutex);
	if (substream->stream == SNDRV_RAWMIDI_STREAM_INPUT) {
		usb_kill_urb(tascam->midi_in_urb);
	} else {
		/*
		 * Output: the completion stops once midi_output is cleared
		 * (trigger(0) ran before close), but an OUT URB may still be
		 * in flight.  Kill it so a reopen cannot find it busy.
		 */
		spin_lock_irq(&tascam->midi_lock);
		tascam->midi_output = NULL;
		spin_unlock_irq(&tascam->midi_lock);
		usb_kill_urb(tascam->midi_out_urb);
	}
	spin_lock_irq(&tascam->lock);
	if (tascam->midi_hold > 0)
		tascam->midi_hold--;
	spin_unlock_irq(&tascam->lock);
	__tascam_stop_stream_if_idle(tascam);
	mutex_unlock(&tascam->stream_mutex);
	return 0;
}

static const struct snd_rawmidi_ops midi_out_ops = {
	.open = tascam_midi_open,
	.close = tascam_midi_close,
	.trigger = tascam_midi_output_trigger,
};

static const struct snd_rawmidi_ops midi_in_ops = {
	.open = tascam_midi_open,
	.close = tascam_midi_close,
	.trigger = tascam_midi_input_trigger,
};

static int tascam_create_midi(struct tascam_us122mkii *tascam)
{
	struct snd_rawmidi *rmidi;
	int err;

	err = snd_rawmidi_new(tascam->card, "US122MKII MIDI", 0, 1, 1, &rmidi);
	if (err < 0)
		return err;

	rmidi->private_data = tascam;
	strscpy(rmidi->name, "TASCAM US-122MKII MIDI", sizeof(rmidi->name));

	snd_rawmidi_set_ops(rmidi, SNDRV_RAWMIDI_STREAM_OUTPUT, &midi_out_ops);
	snd_rawmidi_set_ops(rmidi, SNDRV_RAWMIDI_STREAM_INPUT, &midi_in_ops);

	/*
	 * No SNDRV_RAWMIDI_INFO_DUPLEX: the in and out substreams are
	 * independent (separate endpoints), not a bidirectional pair on
	 * one substream.
	 */
	rmidi->info_flags = SNDRV_RAWMIDI_INFO_OUTPUT |
		SNDRV_RAWMIDI_INFO_INPUT;
	tascam->rmidi = rmidi;

	tascam->midi_out_urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!tascam->midi_out_urb)
		goto fail;
	tascam->midi_in_urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!tascam->midi_in_urb)
		goto fail;

	tascam->midi_out_buf = usb_alloc_coherent(tascam->dev, MIDI_PACKET_SIZE,
						  GFP_KERNEL, &tascam->midi_out_urb->transfer_dma);
	if (!tascam->midi_out_buf)
		goto fail;
	tascam->midi_in_buf = usb_alloc_coherent(tascam->dev, MIDI_PACKET_SIZE,
						 GFP_KERNEL, &tascam->midi_in_urb->transfer_dma);
	if (!tascam->midi_in_buf)
		goto fail;

	usb_fill_bulk_urb(tascam->midi_out_urb, tascam->dev,
			  usb_sndbulkpipe(tascam->dev, EP_MIDI_OUT),
			  tascam->midi_out_buf, MIDI_PACKET_SIZE,
			  tascam_midi_out_complete, tascam);
	tascam->midi_out_urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

	usb_fill_bulk_urb(tascam->midi_in_urb, tascam->dev,
			  usb_rcvbulkpipe(tascam->dev, EP_MIDI_IN),
			  tascam->midi_in_buf, MIDI_PACKET_SIZE,
			  tascam_midi_in_complete, tascam);
	tascam->midi_in_urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

	return 0;

fail:
	/*
	 * A partially created rawmidi device must not be left registered
	 * with the card: the port would be exposed and opening it would
	 * oops in tascam_midi_open() on the missing URBs.  Remove it from
	 * the card's device list (this also frees the rawmidi itself); if
	 * the probe continues, the MIDI port simply does not exist.
	 */
	dev_err(&tascam->dev->dev, "TASCAM: MIDI allocation failed, no MIDI port\n");
	snd_device_free(tascam->card, rmidi);
	tascam->rmidi = NULL;
	if (tascam->midi_out_buf)
		usb_free_coherent(tascam->dev, MIDI_PACKET_SIZE,
				  tascam->midi_out_buf, tascam->midi_out_urb->transfer_dma);
	if (tascam->midi_in_buf)
		usb_free_coherent(tascam->dev, MIDI_PACKET_SIZE,
				  tascam->midi_in_buf, tascam->midi_in_urb->transfer_dma);
	if (tascam->midi_out_urb)
		usb_free_urb(tascam->midi_out_urb);
	if (tascam->midi_in_urb)
		usb_free_urb(tascam->midi_in_urb);
	tascam->midi_out_urb = NULL;
	tascam->midi_in_urb = NULL;
	tascam->midi_out_buf = NULL;
	tascam->midi_in_buf = NULL;
	return -ENOMEM;
}

static int tascam_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *dev = interface_to_usbdev(intf);
	struct snd_card *card;
	struct tascam_us122mkii *tascam;
	int err, i, j, alloc_size;
	bool alt_set = false;

	if (intf->cur_altsetting->desc.bInterfaceNumber != 1) return -ENODEV;

	err = snd_card_new(&intf->dev, -1, "US122MKII", THIS_MODULE, sizeof(*tascam), &card);
	if (err < 0) return err;

	tascam = card->private_data;
	tascam->dev = dev;
	tascam->card = card;
	spin_lock_init(&tascam->lock);
	spin_lock_init(&tascam->midi_lock);
	mutex_init(&tascam->stream_mutex);
	tascam->usb_stream_running = 0;
	tascam->pump_armed = false;
	tascam->capture_armed = false;
	tascam->disconnected = false;
	tascam->current_rate = 0;

	init_usb_anchor(&tascam->pump_anchor);
	init_usb_anchor(&tascam->capture_anchor);
	init_usb_anchor(&tascam->midi_anchor);

	strscpy(card->driver, "us122mkii");
	strscpy(card->shortname, "TASCAM US-122MKII");
	scnprintf(card->longname, sizeof(card->longname),
		  "%s at bus %d device %d", card->shortname, dev->bus->busnum, dev->devnum);

	alloc_size = ISO_PACKETS_PER_URB * MAX_PACKET_SIZE;

	err = usb_set_interface(dev, 1, 1);
	if (err < 0) {
		dev_err(&dev->dev, "TASCAM: failed to select interface 1 alt 1 (%d)\n",
			err);
		goto cleanup;
	}
	alt_set = true;

	err = tascam_set_rate(tascam, 48000);
	if (err < 0) {
		dev_err(&dev->dev, "TASCAM: failed to set initial rate (%d)\n", err);
		goto cleanup;
	}

	for (i = 0; i < NUM_URBS; i++) {
		tascam->pump_urbs[i] = usb_alloc_urb(ISO_PACKETS_PER_URB, GFP_KERNEL);
		if (!tascam->pump_urbs[i]) {
			err = -ENOMEM;
			goto cleanup;
		}
		tascam->pump_urbs[i]->transfer_buffer = usb_alloc_coherent(dev, alloc_size, GFP_KERNEL, &tascam->pump_urbs[i]->transfer_dma);
		if (!tascam->pump_urbs[i]->transfer_buffer) {
			err = -ENOMEM;
			goto cleanup;
		}
		memset(tascam->pump_urbs[i]->transfer_buffer, 0, alloc_size);

		tascam->pump_urbs[i]->dev = dev;
		tascam->pump_urbs[i]->context = tascam;
		tascam->pump_urbs[i]->pipe = usb_sndisocpipe(dev, EP_PLAYBACK);
		tascam->pump_urbs[i]->transfer_flags = URB_ISO_ASAP | URB_NO_TRANSFER_DMA_MAP;
		tascam->pump_urbs[i]->interval = 1;
		tascam->pump_urbs[i]->complete = playback_complete;
		tascam->pump_urbs[i]->number_of_packets = ISO_PACKETS_PER_URB;
		/*
		 * xhci warns "URB req 0 and actual N transfer length
		 * mismatch" on every isoc slot whose cumulative actual
		 * length exceeds urb->transfer_buffer_length (which would
		 * be 0), then zeroes it.  With full-rate device data this
		 * floods the kernel log (hundreds of lines/s, rotating the
		 * dmesg ring buffer in seconds).  The field is the URB data
		 * buffer length; the largest possible payload silences it.
		 * usbcore only consults the field for control URBs, and the
		 * per-slot iso_frame_desc[] lengths (used by the capture
		 * completion) are unaffected by xhci's URB-level reset.
		 */
		tascam->pump_urbs[i]->transfer_buffer_length = alloc_size;

		for (j = 0; j < ISO_PACKETS_PER_URB; j++) {
			tascam->pump_urbs[i]->iso_frame_desc[j].offset = j * MAX_PACKET_SIZE;
			tascam->pump_urbs[i]->iso_frame_desc[j].length = 0;
		}

		tascam->capture_urbs[i] = usb_alloc_urb(ISO_PACKETS_PER_URB, GFP_KERNEL);
		if (!tascam->capture_urbs[i]) {
			err = -ENOMEM;
			goto cleanup;
		}
		tascam->capture_urbs[i]->transfer_buffer = usb_alloc_coherent(dev, alloc_size, GFP_KERNEL, &tascam->capture_urbs[i]->transfer_dma);
		if (!tascam->capture_urbs[i]->transfer_buffer) {
			err = -ENOMEM;
			goto cleanup;
		}

		tascam->capture_urbs[i]->dev = dev;
		tascam->capture_urbs[i]->context = tascam;
		tascam->capture_urbs[i]->pipe = usb_rcvisocpipe(dev, EP_CAPTURE);
		tascam->capture_urbs[i]->transfer_flags = URB_ISO_ASAP | URB_NO_TRANSFER_DMA_MAP;
		tascam->capture_urbs[i]->interval = 1;
		tascam->capture_urbs[i]->complete = capture_complete;
		tascam->capture_urbs[i]->number_of_packets = ISO_PACKETS_PER_URB;
		/* See the note on the pump URBs above. */
		tascam->capture_urbs[i]->transfer_buffer_length = alloc_size;

		for (j = 0; j < ISO_PACKETS_PER_URB; j++) {
			tascam->capture_urbs[i]->iso_frame_desc[j].offset = j * MAX_PACKET_SIZE;
			tascam->capture_urbs[i]->iso_frame_desc[j].length = MAX_PACKET_SIZE;
		}
	}

	err = snd_pcm_new(card, "US122MKII", 0, 1, 1, &tascam->pcm);
	if (err < 0) goto cleanup;

	tascam->pcm->private_data = tascam;
	snd_pcm_set_ops(tascam->pcm, SNDRV_PCM_STREAM_PLAYBACK, &pcm_ops);
	snd_pcm_set_ops(tascam->pcm, SNDRV_PCM_STREAM_CAPTURE, &pcm_ops);
	snd_pcm_set_managed_buffer_all(tascam->pcm, SNDRV_DMA_TYPE_VMALLOC, NULL, 0, 0);

	err = tascam_create_midi(tascam);
	if (err < 0) {
		dev_warn(&dev->dev, "TASCAM: MIDI init failed (%d), continuing without MIDI\n",
			 err);
		tascam->rmidi = NULL;
	}

	err = snd_card_register(card);
	if (err < 0) goto cleanup;

	usb_set_intfdata(intf, card);
	return 0;

	cleanup:
	/*
	 * Free whatever was allocated so far.  The URBs were never
	 * submitted (that only happens after a successful probe), so no
	 * anchor kill is needed.  snd_card_free() releases the card's
	 * registered devices (pcm, and rawmidi if tascam_create_midi()
	 * completed); tascam_create_midi() already removed a failed
	 * rawmidi device from the list, so it cannot be freed twice.
	 */
	for (i = 0; i < NUM_URBS; i++) {
		if (tascam->pump_urbs[i]) {
			if (tascam->pump_urbs[i]->transfer_buffer)
				usb_free_coherent(dev, alloc_size,
						  tascam->pump_urbs[i]->transfer_buffer,
						  tascam->pump_urbs[i]->transfer_dma);
			usb_free_urb(tascam->pump_urbs[i]);
		}
		if (tascam->capture_urbs[i]) {
			if (tascam->capture_urbs[i]->transfer_buffer)
				usb_free_coherent(dev, alloc_size,
						  tascam->capture_urbs[i]->transfer_buffer,
						  tascam->capture_urbs[i]->transfer_dma);
			usb_free_urb(tascam->capture_urbs[i]);
		}
	}
	if (tascam->midi_out_urb) {
		if (tascam->midi_out_buf)
			usb_free_coherent(dev, MIDI_PACKET_SIZE,
					  tascam->midi_out_buf,
					  tascam->midi_out_urb->transfer_dma);
		usb_free_urb(tascam->midi_out_urb);
	}
	if (tascam->midi_in_urb) {
		if (tascam->midi_in_buf)
			usb_free_coherent(dev, MIDI_PACKET_SIZE,
					  tascam->midi_in_buf,
					  tascam->midi_in_urb->transfer_dma);
		usb_free_urb(tascam->midi_in_urb);
	}
	/* Give the interface back in its original state if we switched it. */
	if (alt_set)
		usb_set_interface(dev, 1, 0);
	snd_card_free(card);
	return err;
}

static void tascam_disconnect(struct usb_interface *intf)
{
	struct snd_card *card = usb_get_intfdata(intf);
	struct tascam_us122mkii *tascam;
	int i;

	if (!card) return;
	tascam = card->private_data;

	/*
	 * Disarm first so in-flight completions neither touch the runtimes
	 * nor resubmit; the anchor kills below then synchronously wait for
	 * every completion to finish before the URBs are freed.  The
	 * "disconnected" flag stops any close() running inside
	 * snd_card_disconnect() below from re-arming a ghost stream, which
	 * would race the URB free.
	 *
	 * stream_mutex is deliberately NOT held across snd_card_disconnect():
	 * that call runs the close handlers, which take it.
	 */
	mutex_lock(&tascam->stream_mutex);
	spin_lock_irq(&tascam->lock);
	tascam->disconnected = true;
	tascam->usb_stream_running = 0;
	tascam->pump_armed = false;
	tascam->capture_armed = false;
	spin_unlock_irq(&tascam->lock);
	mutex_unlock(&tascam->stream_mutex);

	usb_kill_anchored_urbs(&tascam->pump_anchor);
	usb_kill_anchored_urbs(&tascam->capture_anchor);
	usb_kill_anchored_urbs(&tascam->midi_anchor);

	snd_card_disconnect(card);

	for (i = 0; i < NUM_URBS; i++) {
		if (tascam->pump_urbs[i]) {
			usb_free_coherent(tascam->dev, ISO_PACKETS_PER_URB * MAX_PACKET_SIZE, tascam->pump_urbs[i]->transfer_buffer, tascam->pump_urbs[i]->transfer_dma);
			usb_free_urb(tascam->pump_urbs[i]);
		}
		if (tascam->capture_urbs[i]) {
			usb_free_coherent(tascam->dev, ISO_PACKETS_PER_URB * MAX_PACKET_SIZE, tascam->capture_urbs[i]->transfer_buffer, tascam->capture_urbs[i]->transfer_dma);
			usb_free_urb(tascam->capture_urbs[i]);
		}
	}

	if (tascam->midi_out_urb) {
		if (tascam->midi_out_buf)
			usb_free_coherent(tascam->dev, MIDI_PACKET_SIZE, tascam->midi_out_buf, tascam->midi_out_urb->transfer_dma);
		usb_free_urb(tascam->midi_out_urb);
	}
	if (tascam->midi_in_urb) {
		if (tascam->midi_in_buf)
			usb_free_coherent(tascam->dev, MIDI_PACKET_SIZE, tascam->midi_in_buf, tascam->midi_in_urb->transfer_dma);
		usb_free_urb(tascam->midi_in_urb);
	}

	snd_card_free(card);
}

/*
 * System suspend: tear down the shared stream.
 *
 * PM order is bottom-up, so by the time this runs the ALSA core has already
 * parked the running substreams (their trigger SUSPEND cleared the armed
 * flags); this covers what it does not: a stream held open by a MIDI port
 * alone.  The kills synchronize with the in-flight completions before the
 * HCD suspend unlinks everything.
 */
static int tascam_suspend(struct usb_interface *intf, pm_message_t state)
{
	struct snd_card *card = usb_get_intfdata(intf);
	struct tascam_us122mkii *tascam;

	if (!card)
		return 0;
	tascam = card->private_data;

	mutex_lock(&tascam->stream_mutex);
	spin_lock_irq(&tascam->lock);
	tascam->usb_stream_running = 0;
	tascam->pump_armed = false;
	tascam->capture_armed = false;
	spin_unlock_irq(&tascam->lock);

	usb_kill_anchored_urbs(&tascam->pump_anchor);
	usb_kill_anchored_urbs(&tascam->capture_anchor);
	usb_kill_anchored_urbs(&tascam->midi_anchor);
	mutex_unlock(&tascam->stream_mutex);
	return 0;
}

/*
 * System resume: restore what no trigger will restore.
 *
 * URBs submitted during the power transition (e.g. by a racing user-space
 * START) were unlinked by the HCD suspend with -ESHUTDOWN and their
 * completions did not resubmit them, so the armed flags may be stale: clean
 * up first, then re-arm if a consumer needs the stream.  Suspended PCM
 * substreams are resumed by user space (RESUME ioctl or re-prepare +
 * START), which re-arms via trigger; restore here the stream for a
 * held-open MIDI port and the MIDI-IN URB chain.
 */
static int tascam_resume(struct usb_interface *intf)
{
	struct snd_card *card = usb_get_intfdata(intf);
	struct tascam_us122mkii *tascam;
	bool rearm, resubmit;

	if (!card)
		return 0;
	tascam = card->private_data;

	mutex_lock(&tascam->stream_mutex);
	spin_lock_irq(&tascam->lock);
	tascam->usb_stream_running = 0;
	tascam->pump_armed = false;
	tascam->capture_armed = false;
	/*
	 * is_running is set again by a racing/late user-space START or
	 * RESUME, so a non-zero value here means the app already brought a
	 * direction back up and its URBs must be (re)submitted.
	 */
	rearm = tascam->midi_hold > 0 ||
		tascam->playback_is_running ||
		tascam->capture_is_running;
	spin_unlock_irq(&tascam->lock);

	usb_kill_anchored_urbs(&tascam->pump_anchor);
	usb_kill_anchored_urbs(&tascam->capture_anchor);

	if (rearm) {
		__tascam_start_direction(tascam, tascam->pump_urbs,
					 &tascam->pump_anchor,
					 &tascam->pump_armed);
		__tascam_start_direction(tascam, tascam->capture_urbs,
					 &tascam->capture_anchor,
					 &tascam->capture_armed);
	}

	/* Re-submit the MIDI-IN URB if the input port is still open. */
	spin_lock_irq(&tascam->midi_lock);
	resubmit = tascam->midi_input;
	spin_unlock_irq(&tascam->midi_lock);
	if (resubmit) {
		usb_anchor_urb(tascam->midi_in_urb, &tascam->midi_anchor);
		if (usb_submit_urb(tascam->midi_in_urb, GFP_KERNEL) < 0)
			usb_unanchor_urb(tascam->midi_in_urb);
	}
	mutex_unlock(&tascam->stream_mutex);
	return 0;
}

/*
 * The device was fully reset (bus reset, ...): all interface state,
 * including the altsetting, is gone.  Restore it, then resume as usual.
 */
static int tascam_reset_resume(struct usb_interface *intf)
{
	struct usb_device *dev = interface_to_usbdev(intf);
	struct snd_card *card = usb_get_intfdata(intf);
	struct tascam_us122mkii *tascam;
	int err;

	if (!card)
		return 0;
	tascam = card->private_data;

	/*
	 * The URBs are gone (the reset unlinked them), so the armed/running
	 * flags are stale: clear them so tascam_set_rate() does not refuse
	 * to run while "running".
	 */
	spin_lock_irq(&tascam->lock);
	tascam->usb_stream_running = 0;
	tascam->pump_armed = false;
	tascam->capture_armed = false;
	spin_unlock_irq(&tascam->lock);

	err = usb_set_interface(dev, 1, 1);
	if (err < 0)
		dev_err(&dev->dev, "TASCAM: reset: failed to select interface 1 alt 1 (%d)\n",
			err);
	if (tascam->current_rate)
		tascam_set_rate(tascam, tascam->current_rate);

	return tascam_resume(intf);
}

static const struct usb_device_id tascam_ids[] = {
	{ USB_DEVICE(USB_VID_TASCAM, USB_PID_US122MKII) },
	{}
};
MODULE_DEVICE_TABLE(usb, tascam_ids);

static struct usb_driver tascam_driver = {
	.name = "snd-usb-us122mkii",
	.probe = tascam_probe,
	.disconnect = tascam_disconnect,
	.suspend = tascam_suspend,
	.resume = tascam_resume,
	.reset_resume = tascam_reset_resume,
	.id_table = tascam_ids,
};

module_usb_driver(tascam_driver);
