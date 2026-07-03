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
MODULE_LICENSE("GPL");

#define USB_VID_TASCAM          0x0644
#define USB_PID_US122MKII       0x8021

#define EP_CAPTURE              0x81
#define EP_PLAYBACK             0x02
#define EP_MIDI_IN              0x83
#define EP_MIDI_OUT             0x04

#define BYTES_PER_FRAME         6
#define MAX_PACKET_SIZE         78
#define PACKET_SIZE_BASE        36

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

static int tascam_set_rate(struct tascam_us122mkii *tascam, unsigned int rate)
{
	int err;
	u8 payload[3];

	if (tascam->usb_stream_running) {
		if (tascam->current_rate == rate) return 0;
		printk(KERN_WARNING "TASCAM: Attempt to change rate to %d while running! Ignored.\n", rate);
		return -EBUSY;
	}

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
			return -EINVAL;
	}

	err = usb_control_msg(tascam->dev, usb_sndctrlpipe(tascam->dev, 0),
						  UAC_SET_CUR, RT_H2D_CLASS_EP, UAC_SAMPLING_FREQ_CONTROL,
						  EP_CAPTURE, payload, 3, 1000);

	if (err < 0) {
		printk(KERN_ERR "TASCAM: Failed to set rate %d (Err %d)\n", rate, err);
		return err;
	}

	printk(KERN_INFO "TASCAM: Rate set to %d Hz\n", rate);
	tascam->current_rate = rate;
	tascam->accum = 0;
	return 0;
}

static void playback_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	int i, f;
	u8 *dst;
	u32 *src;
	unsigned int frames, bytes;

	if (urb->status == -ENOENT || urb->status == -ECONNRESET ||
		urb->status == -ESHUTDOWN)
		return;

	spin_lock_irqsave(&tascam->lock, flags);

	if (!tascam->usb_stream_running) {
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
			int pos_bytes = frames_to_bytes(runtime, tascam->playback_hw_ptr);
			int chunk_bytes = frames_to_bytes(runtime, frames);

			src = (u32 *)(runtime->dma_area + pos_bytes);

			if (pos_bytes + chunk_bytes > frames_to_bytes(runtime, runtime->buffer_size))
				chunk_bytes = frames_to_bytes(runtime, runtime->buffer_size) - pos_bytes;

			int frames1 = bytes_to_frames(runtime, chunk_bytes);
			for (f = 0; f < frames1; f++) {
				dst[0] = (src[0] >> 8); dst[1] = (src[0] >> 16); dst[2] = (src[0] >> 24);
				dst[3] = (src[1] >> 8); dst[4] = (src[1] >> 16); dst[5] = (src[1] >> 24);
				dst += BYTES_PER_FRAME; src += 2;
			}

			if (chunk_bytes < frames_to_bytes(runtime, frames)) {
				src = (u32 *)runtime->dma_area;
				int frames2 = frames - frames1;
				for (f = 0; f < frames2; f++) {
					dst[0] = (src[0] >> 8); dst[1] = (src[0] >> 16); dst[2] = (src[0] >> 24);
					dst[3] = (src[1] >> 8); dst[4] = (src[1] >> 16); dst[5] = (src[1] >> 24);
					dst += BYTES_PER_FRAME; src += 2;
				}
			}

			tascam->playback_hw_ptr += frames;
			if (tascam->playback_hw_ptr >= runtime->buffer_size)
				tascam->playback_hw_ptr -= runtime->buffer_size;
		}
	}

	spin_unlock_irqrestore(&tascam->lock, flags);

	if (tascam->playback_is_running && substream)
		snd_pcm_period_elapsed(substream);

	usb_submit_urb(urb, GFP_ATOMIC);
}

static void capture_complete(struct urb *urb)
{
	struct tascam_us122mkii *tascam = urb->context;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	int i, f;
	u8 *src;
	u32 *dst;

	if (urb->status == -ENOENT || urb->status == -ECONNRESET ||
		urb->status == -ESHUTDOWN)
		return;

	spin_lock_irqsave(&tascam->lock, flags);

	if (!tascam->usb_stream_running) {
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
				dst[0] = (src[2] << 24) | (src[1] << 16) | (src[0] << 8);
				dst[1] = (src[5] << 24) | (src[4] << 16) | (src[3] << 8);
				src += BYTES_PER_FRAME; dst += 2;
			}

			if (chunk < bytes) {
				dst = (u32 *)runtime->dma_area;
				int frames2 = frames - frames1;
				for (f = 0; f < frames2; f++) {
					dst[0] = (src[2] << 24) | (src[1] << 16) | (src[0] << 8);
					dst[1] = (src[5] << 24) | (src[4] << 16) | (src[3] << 8);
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

	spin_unlock_irqrestore(&tascam->lock, flags);

	if (tascam->capture_is_running && substream)
		snd_pcm_period_elapsed(substream);

	usb_submit_urb(urb, GFP_ATOMIC);
}

/*
 * Start the isochronous audio stream (idempotent). Caller must hold
 * tascam->lock. The device only emits data on its MIDI-IN bulk endpoint while
 * this stream is running, so MIDI open holds it too via midi_hold.
 */
static int __start_usb_stream_locked(struct tascam_us122mkii *tascam)
{
	int i, err;

	if (tascam->usb_stream_running)
		return 0;

	tascam->usb_stream_running = 1;
	for (i = 0; i < NUM_URBS; i++) {
		usb_anchor_urb(tascam->pump_urbs[i], &tascam->pump_anchor);
		err = usb_submit_urb(tascam->pump_urbs[i], GFP_ATOMIC);
		if (err < 0) {
			tascam->usb_stream_running = 0;
			return err;
		}
		usb_anchor_urb(tascam->capture_urbs[i], &tascam->capture_anchor);
		err = usb_submit_urb(tascam->capture_urbs[i], GFP_ATOMIC);
		if (err < 0) {
			tascam->usb_stream_running = 0;
			return err;
		}
	}
	return 0;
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

	tascam->usb_stream_running = 0;
	return true;
}

/* Process-context helper: stop the stream if nothing needs it anymore. */
static void tascam_stop_stream_if_idle(struct tascam_us122mkii *tascam)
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
		.info = (SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER | SNDRV_PCM_INFO_MMAP_VALID),
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
		.rates = (SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
		SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000),
		.rate_min = 44100, .rate_max = 96000,
		.channels_min = 2, .channels_max = 2,
		.buffer_bytes_max = 1024 * 1024,
		.period_bytes_min = 64,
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

static int pcm_close(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);

	spin_lock_irq(&tascam->lock);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		tascam->capture_substream = NULL;
		tascam->capture_is_running = 0;
	} else {
		tascam->playback_substream = NULL;
		tascam->playback_is_running = 0;
	}

	{
		bool kill = __stream_should_stop_locked(tascam);
		spin_unlock_irq(&tascam->lock);
		if (kill) {
			usb_kill_anchored_urbs(&tascam->pump_anchor);
			usb_kill_anchored_urbs(&tascam->capture_anchor);
		}
	}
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
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		tascam->capture_hw_ptr = 0;
	else {
		tascam->playback_hw_ptr = 0;
		if (!tascam->usb_stream_running) tascam->accum = 0;
	}
	spin_unlock_irq(&tascam->lock);
	return 0;
}

static int pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	int err = 0;

	spin_lock(&tascam->lock);

	switch (cmd) {
		case SNDRV_PCM_TRIGGER_START:
			if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
				tascam->capture_is_running = 1;
		else
			tascam->playback_is_running = 1;

		err = __start_usb_stream_locked(tascam);
		if (err < 0) {
			spin_unlock(&tascam->lock);
			return err;
		}
		break;

		case SNDRV_PCM_TRIGGER_STOP:
			if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
				tascam->capture_is_running = 0;
		else
			tascam->playback_is_running = 0;
		break;

		default:
			spin_unlock(&tascam->lock);
			return -EINVAL;
	}

	spin_unlock(&tascam->lock);
	return 0;
}

static snd_pcm_uframes_t pcm_pointer(struct snd_pcm_substream *substream)
{
	struct tascam_us122mkii *tascam = snd_pcm_substream_chip(substream);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return tascam->capture_hw_ptr;
	else
		return tascam->playback_hw_ptr;
}

static const struct snd_pcm_ops pcm_ops = {
	.open = pcm_open,
	.close = pcm_close,
	.ioctl = snd_pcm_lib_ioctl,
	.hw_params = pcm_hw_params,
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
	int len = 0;

	if (urb->status)
		return;

	spin_lock_irqsave(&tascam->midi_lock, flags);
	sub = tascam->midi_input;
	spin_unlock_irqrestore(&tascam->midi_lock, flags);

	if (urb->actual_length == MIDI_PACKET_SIZE && sub) {
		while (len < MIDI_DATA_BYTES && ((u8 *)urb->transfer_buffer)[len] != MIDI_PAD_BYTE)
			len++;
		if (len > 0)
			snd_rawmidi_receive(sub, urb->transfer_buffer, len);
	}

	usb_anchor_urb(urb, &tascam->midi_anchor);
	if (usb_submit_urb(urb, GFP_ATOMIC) < 0)
		usb_unanchor_urb(urb);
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
	unsigned long flags;
	int err;

	/*
	 * The device only clocks its MIDI endpoints while the isochronous audio
	 * stream is running, so hold that stream open for the life of the MIDI
	 * port (a silent "ghost" stream if no PCM is active).
	 */
	spin_lock_irqsave(&tascam->lock, flags);
	tascam->midi_hold++;
	err = __start_usb_stream_locked(tascam);
	spin_unlock_irqrestore(&tascam->lock, flags);
	if (err < 0)
		goto unhold;

	if (substream->stream == SNDRV_RAWMIDI_STREAM_OUTPUT) {
		spin_lock_irqsave(&tascam->midi_lock, flags);
		tascam->midi_out_active = false;
		spin_unlock_irqrestore(&tascam->midi_lock, flags);
	} else {
		usb_anchor_urb(tascam->midi_in_urb, &tascam->midi_anchor);
		if (usb_submit_urb(tascam->midi_in_urb, GFP_KERNEL) < 0) {
			usb_unanchor_urb(tascam->midi_in_urb);
			err = -EIO;
			goto unhold;
		}
	}

	return 0;

unhold:
	spin_lock_irqsave(&tascam->lock, flags);
	if (tascam->midi_hold > 0)
		tascam->midi_hold--;
	spin_unlock_irqrestore(&tascam->lock, flags);
	tascam_stop_stream_if_idle(tascam);
	return err;
}

static int tascam_midi_close(struct snd_rawmidi_substream *substream)
{
	struct tascam_us122mkii *tascam = substream->rmidi->private_data;
	unsigned long flags;

	if (substream->stream == SNDRV_RAWMIDI_STREAM_INPUT)
		usb_kill_urb(tascam->midi_in_urb);

	spin_lock_irqsave(&tascam->lock, flags);
	if (tascam->midi_hold > 0)
		tascam->midi_hold--;
	spin_unlock_irqrestore(&tascam->lock, flags);

	tascam_stop_stream_if_idle(tascam);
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

	rmidi->info_flags = SNDRV_RAWMIDI_INFO_OUTPUT |
		SNDRV_RAWMIDI_INFO_INPUT |
		SNDRV_RAWMIDI_INFO_DUPLEX;
	tascam->rmidi = rmidi;

	tascam->midi_out_urb = usb_alloc_urb(0, GFP_KERNEL);
	tascam->midi_in_urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!tascam->midi_out_urb || !tascam->midi_in_urb)
		return -ENOMEM;

	tascam->midi_out_buf = usb_alloc_coherent(tascam->dev, MIDI_PACKET_SIZE,
						  GFP_KERNEL, &tascam->midi_out_urb->transfer_dma);
	tascam->midi_in_buf = usb_alloc_coherent(tascam->dev, MIDI_PACKET_SIZE,
						 GFP_KERNEL, &tascam->midi_in_urb->transfer_dma);
	if (!tascam->midi_out_buf || !tascam->midi_in_buf)
		return -ENOMEM;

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
}

static int tascam_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *dev = interface_to_usbdev(intf);
	struct snd_card *card;
	struct tascam_us122mkii *tascam;
	int err, i, j, alloc_size;

	if (intf->cur_altsetting->desc.bInterfaceNumber != 1) return -ENODEV;

	err = snd_card_new(&intf->dev, -1, "US122MKII", THIS_MODULE, sizeof(*tascam), &card);
	if (err < 0) return err;

	tascam = card->private_data;
	tascam->dev = dev;
	tascam->card = card;
	spin_lock_init(&tascam->lock);
	spin_lock_init(&tascam->midi_lock);
	tascam->usb_stream_running = 0;
	tascam->current_rate = 0;

	init_usb_anchor(&tascam->pump_anchor);
	init_usb_anchor(&tascam->capture_anchor);
	init_usb_anchor(&tascam->midi_anchor);

	strcpy(card->driver, "us122mkii");
	strcpy(card->shortname, "TASCAM US-122MKII");
	sprintf(card->longname, "%s at bus %d device %d", card->shortname, dev->bus->busnum, dev->devnum);

	usb_set_interface(dev, 1, 1);
	tascam_set_rate(tascam, 48000);

	alloc_size = ISO_PACKETS_PER_URB * MAX_PACKET_SIZE;

	for (i = 0; i < NUM_URBS; i++) {
		tascam->pump_urbs[i] = usb_alloc_urb(ISO_PACKETS_PER_URB, GFP_KERNEL);
		tascam->pump_urbs[i]->transfer_buffer = usb_alloc_coherent(dev, alloc_size, GFP_KERNEL, &tascam->pump_urbs[i]->transfer_dma);
		memset(tascam->pump_urbs[i]->transfer_buffer, 0, alloc_size);

		tascam->pump_urbs[i]->dev = dev;
		tascam->pump_urbs[i]->context = tascam;
		tascam->pump_urbs[i]->pipe = usb_sndisocpipe(dev, EP_PLAYBACK);
		tascam->pump_urbs[i]->transfer_flags = URB_ISO_ASAP | URB_NO_TRANSFER_DMA_MAP;
		tascam->pump_urbs[i]->interval = 1;
		tascam->pump_urbs[i]->complete = playback_complete;
		tascam->pump_urbs[i]->number_of_packets = ISO_PACKETS_PER_URB;

		for (j = 0; j < ISO_PACKETS_PER_URB; j++) {
			tascam->pump_urbs[i]->iso_frame_desc[j].offset = j * MAX_PACKET_SIZE;
			tascam->pump_urbs[i]->iso_frame_desc[j].length = 0;
		}

		tascam->capture_urbs[i] = usb_alloc_urb(ISO_PACKETS_PER_URB, GFP_KERNEL);
		tascam->capture_urbs[i]->transfer_buffer = usb_alloc_coherent(dev, alloc_size, GFP_KERNEL, &tascam->capture_urbs[i]->transfer_dma);

		tascam->capture_urbs[i]->dev = dev;
		tascam->capture_urbs[i]->context = tascam;
		tascam->capture_urbs[i]->pipe = usb_rcvisocpipe(dev, EP_CAPTURE);
		tascam->capture_urbs[i]->transfer_flags = URB_ISO_ASAP | URB_NO_TRANSFER_DMA_MAP;
		tascam->capture_urbs[i]->interval = 1;
		tascam->capture_urbs[i]->complete = capture_complete;
		tascam->capture_urbs[i]->number_of_packets = ISO_PACKETS_PER_URB;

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
		printk(KERN_WARNING "TASCAM: MIDI init failed (%d), continuing without MIDI\n", err);
		tascam->rmidi = NULL;
	}

	err = snd_card_register(card);
	if (err < 0) goto cleanup;

	usb_set_intfdata(intf, card);
	return 0;

	cleanup:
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

	spin_lock_irq(&tascam->lock);
	tascam->usb_stream_running = 0;
	spin_unlock_irq(&tascam->lock);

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

static const struct usb_device_id tascam_ids[] = {
	{ USB_DEVICE(USB_VID_TASCAM, USB_PID_US122MKII) },
	{}
};
MODULE_DEVICE_TABLE(usb, tascam_ids);

static struct usb_driver tascam_driver = {
	.name = "snd-usb-us122mkii",
	.probe = tascam_probe,
	.disconnect = tascam_disconnect,
	.id_table = tascam_ids,
};

module_usb_driver(tascam_driver);
