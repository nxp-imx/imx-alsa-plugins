// SPDX-License-Identifier: BSD-3-Clause
// Copyright 2026 NXP

#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>

#include <alsa/asoundlib.h>
#include <alsa/pcm_external.h>
#include <alsa/global.h>

#define PLUG_NAME                             dcFilter

#define str(x)                                #x
#define ARRAY_SIZE(ary)                       (sizeof(ary)/sizeof(ary[0]))

#define MAX_PCM_CHANNELS                      8
#define MIN_PCM_CHANNELS                      1
#define DIV_BY_8(x)                           ((x) >> 3)
#define MAX_PERIODS                           8

typedef struct {
	int32_t R_fixed;       // R coefficient in fixed-point
	int32_t x_prev;        // Previous input x[n-1]
	int64_t y_prev;        // Previous output y[n-1] (64-bit for precision)
	uint8_t R_shift;       // Bit shift for R
	uint8_t y_shift;       // Bit shift for y accumulator
} DCRemover_IIR_Int32;

/**
 * Saturating addition for int64
 */
static int64_t sat_add_i64(int64_t a, int64_t b)
{
	// Check for overflow
	if (a > 0 && b > 0 && a > (9223372036854775807LL - b))
		return 9223372036854775807LL;
	if (a < 0 && b < 0 && a < (-9223372036854775807LL - 1LL - b))
		return -9223372036854775807LL - 1LL;
	return a + b;
}

/**
 * Fixed-point multiplication: a * b >> shift
 */
static int64_t mul_fixed_i32(int32_t a, int64_t b, uint8_t shift)
{
	int64_t result = ((int64_t)a * b) >> shift;
	return result;
}

/**
 * Calculate R from cutoff frequency
 * R = exp(-2*pi*fc/fs) ≈ 1 - 2*pi*fc/fs for small fc/fs
 */
static int32_t calculate_R_from_cutoff(int32_t cutoff_hz, int32_t sample_rate,
				       uint8_t shift_bits)
{
	/* Approximation: R ≈ 1 - 2*pi*fc/fs
	 * For better accuracy with integer math:
	 * R = 1 - (6283 * fc) / (1000 * fs)  where 6283 ≈ 2*pi*1000
	 */
	int64_t scale = 1LL << shift_bits;
	int64_t numerator = 6283LL * (int64_t)cutoff_hz;
	int64_t denominator = 1000LL * (int64_t)sample_rate;
	int64_t R_term = (numerator * scale) / denominator;

	int64_t R = scale - R_term;

	/* Clamp to valid range */
	if (R > scale - 1)
		R = scale - 1;
	if (R < (scale * 9) / 10)
		R = (scale * 9) / 10;  // Min R = 0.9

	return (int32_t)R;
}

/**
 * Initialize with cutoff frequency
 */
static void dc_remover_iir_int32_init_cutoff(DCRemover_IIR_Int32 *remover,
					     int32_t cutoff_hz,
					     int32_t sample_rate)
{
	remover->R_shift = 15;
	remover->y_shift = 16;
	remover->R_fixed = calculate_R_from_cutoff(cutoff_hz, sample_rate,
						   remover->R_shift);
	remover->x_prev = 0;
	remover->y_prev = 0;
}

/**
 * Process single sample
 * y[n] = x[n] - x[n-1] + R * y[n-1]
 */
static int32_t dc_remover_iir_int32_process(DCRemover_IIR_Int32 *remover, int32_t input)
{
	// Calculate x[n] - x[n-1]
	int64_t diff = (int64_t)input - (int64_t)remover->x_prev;

	// Scale diff to match y_prev precision
	diff = diff << remover->y_shift;

	// Calculate R * y[n-1]
	int64_t feedback = mul_fixed_i32(remover->R_fixed, remover->y_prev, remover->R_shift);

	// Calculate output: diff + feedback
	int64_t output_scaled = sat_add_i64(diff, feedback);

	// Update state
	remover->x_prev = input;
	remover->y_prev = output_scaled;

	// Convert back to int32 with rounding
	int64_t output = (output_scaled + (1LL << (remover->y_shift - 1))) >> remover->y_shift;

	// Saturate
	if (output > 2147483647LL)
		output = 2147483647LL;
	if (output < -2147483648LL)
		output = -2147483648LL;

	return (int32_t)output;
}

typedef struct snd_pcm_dc_filter {
	/* internal plug elements */
	snd_pcm_ioplug_t io;
	snd_pcm_t *slave;
	snd_pcm_hw_params_t *slave_params;
	snd_pcm_format_t slave_format;

	DCRemover_IIR_Int32 dc_iir[MAX_PCM_CHANNELS];

	void *inputbuffer;
	void *outputbuffer;
	int cutoff_freq;

} snd_pcm_dc_filter_t;

static int dc_start(snd_pcm_ioplug_t *io);
static int dc_stop(snd_pcm_ioplug_t *io);
static snd_pcm_sframes_t dc_pointer(snd_pcm_ioplug_t *io);
static snd_pcm_sframes_t dc_transfer(snd_pcm_ioplug_t *io, const snd_pcm_channel_area_t *areas,
				     snd_pcm_uframes_t offset, snd_pcm_uframes_t size);
static int dc_close(snd_pcm_ioplug_t *io);
static int dc_hw(snd_pcm_ioplug_t *io, snd_pcm_hw_params_t *params);
static int dc_hw_free(snd_pcm_ioplug_t *io);
static int dc_sw(snd_pcm_ioplug_t *io, snd_pcm_sw_params_t *params);
static int dc_prepare(snd_pcm_ioplug_t *io);
static int dc_poll_descriptors_count(snd_pcm_ioplug_t *io);
static int dc_poll_descriptors(snd_pcm_ioplug_t *io, struct pollfd *pfd, unsigned int space);
static int dc_poll_revents(snd_pcm_ioplug_t *io, struct pollfd *pfd, unsigned int nfds, unsigned short *revents);
static void dc_dump(snd_pcm_ioplug_t *io, snd_output_t *out);
static inline int parse_struct(snd_config_t **conf, const char **devname, snd_pcm_dc_filter_t *dc);
static void destroy(snd_pcm_dc_filter_t **dc);
static int constrains(snd_pcm_ioplug_t *io);

static const snd_pcm_ioplug_callback_t dc_funcs  = {
	.start = dc_start,
	.stop = dc_stop,
	.pointer = dc_pointer,
	.transfer = dc_transfer,
	.close = dc_close,
	.hw_params = dc_hw,
	.hw_free = dc_hw_free,
	.sw_params = dc_sw,
	.prepare = dc_prepare,
	.poll_descriptors_count = dc_poll_descriptors_count,
	.poll_descriptors = dc_poll_descriptors,
	.poll_revents = dc_poll_revents,
	.dump = dc_dump
};

static int dc_start(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	if (snd_pcm_state(dc->slave) == SND_PCM_STATE_RUNNING)
		return 0;

	return snd_pcm_start(dc->slave);
}

static int dc_stop(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	snd_pcm_drop(dc->slave);
	return 0;
}

static snd_pcm_sframes_t dc_pointer(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	return snd_pcm_avail(dc->slave);
}

static snd_pcm_sframes_t dc_transfer(snd_pcm_ioplug_t *io, const snd_pcm_channel_area_t *areas,
				     snd_pcm_uframes_t offset, snd_pcm_uframes_t size)
{
	snd_pcm_dc_filter_t *dc = io->private_data;
	snd_pcm_sframes_t slave_frames;
	unsigned int *pcm_samples;
	int out;

	/* PCM output */
	pcm_samples = (unsigned int *)(areas->addr + DIV_BY_8(areas->first));
	pcm_samples = (void *)pcm_samples + offset * DIV_BY_8(areas->step);

	slave_frames = snd_pcm_mmap_readi(dc->slave, dc->inputbuffer, io->period_size);
	if (slave_frames < 0)
		return slave_frames;

	if (dc->slave_format == SND_PCM_FORMAT_S32_LE && io->format == SND_PCM_FORMAT_S32_LE) {
		int *in_data = dc->inputbuffer;
		int *out_data = (int *)pcm_samples;

		for (int i = 0; i < slave_frames; i++) {
			for (int j = 0; j < io->channels; j++) {
				out = dc_remover_iir_int32_process(&dc->dc_iir[j], in_data[i * io->channels + j]);
				out_data[i * io->channels + j] = out;
			}
		}
	} else if (dc->slave_format == SND_PCM_FORMAT_S16_LE && io->format == SND_PCM_FORMAT_S16_LE) {
		short *in_data = dc->inputbuffer;
		short *out_data = (short *)pcm_samples;

		for (int i = 0; i < slave_frames; i++) {
			for (int j = 0; j < io->channels; j++) {
				out = dc_remover_iir_int32_process(&dc->dc_iir[j], (int)in_data[i * io->channels + j] << 16);
				out_data[i * io->channels + j] = (out >> 16);
			}
		}
	}

	return size;
}

static int dc_close(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	destroy(&dc);
	return 0;
}

static int dc_hw(snd_pcm_ioplug_t *io, snd_pcm_hw_params_t *params)
{
	snd_pcm_dc_filter_t *dc = io->private_data;
	int err;
	int i;

	for (i = 0; i < io->channels; i++)
		dc_remover_iir_int32_init_cutoff(&dc->dc_iir[i], dc->cutoff_freq, io->rate);

	dc->inputbuffer = malloc(io->period_size * io->channels * 4);
	if (!dc->inputbuffer)
		return -ENOMEM;

	if (dc->slave_params == NULL) {
		err = snd_pcm_hw_params_malloc(&dc->slave_params);
		if (err < 0)
			return err;
	}

	err = snd_pcm_hw_params_any(dc->slave, dc->slave_params);
	if (err < 0) {
		SNDERR("Broken configuration for capture: no configurations available: %s\n", snd_strerror(err));
		return err;
	}

	/* set the interleaved read/write format */
	err = snd_pcm_hw_params_set_access(dc->slave, dc->slave_params, SND_PCM_ACCESS_MMAP_INTERLEAVED);
	if (err < 0) {
		SNDERR("Access type not available for capture: %s\n", snd_strerror(err));
		return err;
	}

	/* set channels */
	err = snd_pcm_hw_params_set_channels(dc->slave, dc->slave_params, io->channels);
	if (err < 0) {
		SNDERR("Unable to set numbers of channels: %s\n", snd_strerror(err));
		return err;
	}

	err = snd_pcm_hw_params_set_rate(dc->slave, dc->slave_params, io->rate, 0);
	if (err < 0) {
		SNDERR("Unable to set rate: %s\n", snd_strerror(err));
		return err;
	}

	/* set the sample format */
	err = snd_pcm_hw_params_set_format(dc->slave, dc->slave_params, dc->slave_format);
	if (err < 0) {
		SNDERR("Sample format not available for capture: %s\n", snd_strerror(err));
		return err;
	}

	/* set period size */
	err = snd_pcm_hw_params_set_period_size(dc->slave, dc->slave_params, io->period_size, 0);
	if (err < 0) {
		SNDERR("Unable to set period time\n");
		return err;
	}

	err = snd_pcm_hw_params_set_buffer_size(dc->slave, dc->slave_params, io->buffer_size);
	if (err < 0) {
		SNDERR("Unable to set buffer size.\n");
		return err;
	}

	err = snd_pcm_hw_params(dc->slave, dc->slave_params);
	if (err < 0) {
		SNDERR("Couldnt set hw params\n");
		return err;
	}

	return err;
}

static int dc_hw_free(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	free(dc->slave_params);
	dc->slave_params = NULL;
	snd_pcm_hw_free(dc->slave);
	dc->slave = NULL;

	free(dc->inputbuffer);
	dc->inputbuffer = NULL;

	return 0;
}

static int dc_sw(snd_pcm_ioplug_t *io, snd_pcm_sw_params_t *params)
{
	return 0;
}

static int dc_prepare(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	return snd_pcm_prepare(dc->slave);
}

static int dc_poll_descriptors_count(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	return snd_pcm_poll_descriptors_count(dc->slave);
}

static int dc_poll_descriptors(snd_pcm_ioplug_t *io, struct pollfd *pfd, unsigned int space)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	return snd_pcm_poll_descriptors(dc->slave, pfd, space);
}

static int dc_poll_revents(snd_pcm_ioplug_t *io, struct pollfd *pfd, unsigned int nfds, unsigned short *revents)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	return snd_pcm_poll_descriptors_revents(dc->slave, pfd, nfds, revents);
}

void dc_dump(snd_pcm_ioplug_t *io, snd_output_t *out)
{
	snd_pcm_dc_filter_t *dc = io->private_data;

	snd_output_printf(out, "%s\n", io->name);
	snd_output_printf(out, "Its setup is:\n");
	snd_pcm_dump_setup(io->pcm, out);
	snd_output_printf(out, "Slave: ");
	snd_pcm_dump(dc->slave, out);
}

static void destroy(snd_pcm_dc_filter_t **dc)
{
	if (*dc != NULL) {
		if ((*dc)->slave != NULL) {
			snd_pcm_close((*dc)->slave);
			(*dc)->slave = NULL;
		}
		free(*dc);
		*dc = NULL;
	}
}

static int constrains(snd_pcm_ioplug_t *io)
{
	snd_pcm_dc_filter_t *dc = io->private_data;
	unsigned int format;
	int err;

	static unsigned int accesses[] = {
		SND_PCM_ACCESS_RW_INTERLEAVED
	};

	static unsigned int rates[] = {
		8000, 11025, 16000, 22050, 24000,
		32000, 44100, 48000,
	};

	static unsigned int channels[] = {
		1, 2, 4, 8
	};

	static unsigned int period_bytes[] = {
		512, 1024, 2048, 4096, 8192
	};

	err = snd_pcm_ioplug_set_param_list(io, SND_PCM_IOPLUG_HW_ACCESS, ARRAY_SIZE(accesses), accesses);
	if (err < 0) {
		SNDERR("ioplug cannot set hw access mode");
		return err;
	}

	err = snd_pcm_hw_params_malloc(&dc->slave_params);
	if (err < 0)
		return err;

	err = snd_pcm_hw_params_any(dc->slave, dc->slave_params);
	if (err < 0) {
		SNDERR("Broken configuration for capture: no configurations available: %s\n", snd_strerror(err));
		return err;
	}

	err = snd_pcm_hw_params_test_format(dc->slave, dc->slave_params, SND_PCM_FORMAT_S32_LE);
	if (err < 0) {
		err = snd_pcm_hw_params_test_format(dc->slave, dc->slave_params, SND_PCM_FORMAT_S16_LE);
		if (err < 0) {
			SNDERR("Unsupported format S32_LE or S16_LE\n");
			return -EINVAL;
		} else {
			dc->slave_format = SND_PCM_FORMAT_S16_LE;
		}
	} else {
		dc->slave_format = SND_PCM_FORMAT_S32_LE;
	}

	snd_pcm_hw_params_free(dc->slave_params);
	dc->slave_params = NULL;

	format = dc->slave_format;
	err = snd_pcm_ioplug_set_param_list(io, SND_PCM_IOPLUG_HW_FORMAT, 1, &format);
	if (err < 0) {
		SNDERR("ioplug cannot set hw format");
		return err;
	}

	err = snd_pcm_ioplug_set_param_list(io, SND_PCM_IOPLUG_HW_CHANNELS, ARRAY_SIZE(channels), channels);
	if (err < 0) {
		SNDERR("ioplug cannot set hw channels");
		return err;
	}

	err = snd_pcm_ioplug_set_param_list(io, SND_PCM_IOPLUG_HW_RATE, ARRAY_SIZE(rates), rates);
	if (err < 0) {
		SNDERR("ioplug cannot set hw rates");
		return err;
	}

	err = snd_pcm_ioplug_set_param_list(io, SND_PCM_IOPLUG_HW_PERIOD_BYTES, ARRAY_SIZE(period_bytes), period_bytes);
	if (err < 0) {
		SNDERR("ioplug cannot set hw period bytes");
		return err;
	}

	err = snd_pcm_ioplug_set_param_minmax(io, SND_PCM_IOPLUG_HW_PERIODS, 2, MAX_PERIODS);
	if (err < 0) {
		SNDERR("ioplug cannot set periods");
		return err;
	}

	return err;
}

static inline int parse_struct(snd_config_t **conf, const char **str, snd_pcm_dc_filter_t *dc)
{
	snd_config_iterator_t i, next;
	snd_config_t *n;
	const char *id;
	long val;
	int err = 1;

	snd_config_for_each(i, next, *conf) {
		n = snd_config_iterator_entry(i);

		if (snd_config_get_id(n, &id) < 0)
			continue;

		if ((strcmp(id, "comment") == 0) || (strcmp(id, "type") == 0))
			continue;

		if (strcmp(id, "slave") == 0) {
			if (snd_config_get_string(n, str) < 0) {
				SNDERR("slave must be a string");
				err = -EINVAL;
				break;
			}
			continue;
		}

		if (strcmp(id, "cutoff") == 0) {
			if (snd_config_get_integer(n, &val) < 0) {
				SNDERR("'cutoff' must be a int");
				err = -EINVAL;
				break;
			}
			if (val >= 10 && val <= 100)
				dc->cutoff_freq = (unsigned int)val;
			else {
				SNDERR("'cutoff' must be in range of: [10, 100].");
				err = -EINVAL;
				break;
			}
			continue;
		}

		SNDERR("Unknow field %s", id);
		err = -EINVAL;
		break;
	}

	if (err > 0)
		err = 0;

	return err;
}

SND_PCM_PLUGIN_DEFINE_FUNC(PLUG_NAME) {
	snd_pcm_dc_filter_t *dc;
	const char *devname;
	int err;

	if (stream != SND_PCM_STREAM_CAPTURE)
		SNDERR("dcFilter is only for capture");

	dc = calloc(1, sizeof(*dc));
	if (dc == NULL) {
		SNDERR("Cannot allocate");
		return -ENOMEM;
	}

	dc->cutoff_freq = 10;

	err = parse_struct(&conf, &devname, dc);
	if (err != 0) {
		destroy(&dc);
		return err;
	}

	err = snd_pcm_open(&dc->slave, devname, stream, mode);
	if (err < 0) {
		SNDERR("Cant open slave");
		destroy(&dc);
		return err;
	}

	dc->io.version = SND_PCM_IOPLUG_VERSION;
	dc->io.name = "DC Filter";
	dc->io.mmap_rw = 0; /*still having doubts on this field.*/
	dc->io.callback = &dc_funcs;
	dc->io.private_data = dc;
	dc->io.flags = SND_PCM_IOPLUG_FLAG_BOUNDARY_WA;

	err = snd_pcm_ioplug_create(&dc->io, name, stream, mode);
	if (err < 0) {
		destroy(&dc);
		return err;
	}

	err = constrains(&dc->io);
	if (err < 0) {
		destroy(&dc);
		return err;
	}

	*pcmp = dc->io.pcm;

	return 0;
}

SND_PCM_PLUGIN_SYMBOL(PLUG_NAME);
