/*
 * Battery voltage measurement for Zephyr (plain C). See battery.h.
 */
#include "battery.h"

#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(battery, LOG_LEVEL_INF);

/* SAADC/ADC gain as a fraction g_num/g_den (e.g. ADC_GAIN_1_4 -> 1/4). */
static int gain_fraction(enum adc_gain gain, int32_t *g_num, int32_t *g_den)
{
	switch (gain) {
	case ADC_GAIN_1_6: *g_num = 1;  *g_den = 6;  break;
	case ADC_GAIN_1_5: *g_num = 1;  *g_den = 5;  break;
	case ADC_GAIN_1_4: *g_num = 1;  *g_den = 4;  break;
	case ADC_GAIN_1_3: *g_num = 1;  *g_den = 3;  break;
	case ADC_GAIN_2_5: *g_num = 2;  *g_den = 5;  break;
	case ADC_GAIN_1_2: *g_num = 1;  *g_den = 2;  break;
	case ADC_GAIN_2_3: *g_num = 2;  *g_den = 3;  break;
	case ADC_GAIN_4_5: *g_num = 4;  *g_den = 5;  break;
	case ADC_GAIN_1:   *g_num = 1;  *g_den = 1;  break;
	case ADC_GAIN_2:   *g_num = 2;  *g_den = 1;  break;
	case ADC_GAIN_3:   *g_num = 3;  *g_den = 1;  break;
	case ADC_GAIN_4:   *g_num = 4;  *g_den = 1;  break;
	case ADC_GAIN_6:   *g_num = 6;  *g_den = 1;  break;
	case ADC_GAIN_8:   *g_num = 8;  *g_den = 1;  break;
	case ADC_GAIN_12:  *g_num = 12; *g_den = 1;  break;
	case ADC_GAIN_16:  *g_num = 16; *g_den = 1;  break;
	case ADC_GAIN_24:  *g_num = 24; *g_den = 1;  break;
	case ADC_GAIN_32:  *g_num = 32; *g_den = 1;  break;
	case ADC_GAIN_64:  *g_num = 64; *g_den = 1;  break;
	case ADC_GAIN_128: *g_num = 128; *g_den = 1; break;
	default:
		LOG_ERR("unsupported ADC gain %d", (int)gain);
		return -EINVAL;
	}
	return 0;
}

int battery_init(struct battery *d)
{
	int ret;

	if (d->vref_uv <= 0) {
		LOG_ERR("invalid reference %d uV", d->vref_uv);
		return -EINVAL;
	}

	if (d->div_den == 0U || d->div_num == 0U) {
		LOG_ERR("invalid divider %u/%u", d->div_num, d->div_den);
		return -EINVAL;
	}

	if (!device_is_ready(d->adc_dev)) {
		LOG_ERR("ADC controller %s not ready", d->adc_dev->name);
		return -ENODEV;
	}

	/* Same call as the working adc.c: config straight from the DT channel node. */
	ret = adc_channel_setup(d->adc_dev, &d->cfg);
	if (ret < 0) {
		LOG_ERR("adc_channel_setup failed: %d", ret);
		return ret;
	}

	d->seq = (struct adc_sequence){
		.buffer = &d->buf,
		.buffer_size = sizeof(d->buf),
		.resolution = d->resolution,
		.channels = BIT(d->cfg.channel_id),
	};

	d->last_mv = -1;
	return 0;
}

int battery_read_mv(struct battery *d, int32_t *mv)
{
	int32_t sum = 0;
	int32_t pin_mv;
	int32_t g_num, g_den;
	int ret;

	/* Blocking read: the conversion takes microseconds, so it is fine in a task. */
	for (int i = 0; i < BATTERY_NUM_SAMPLES; i++) {
		d->seq.calibrate = (i == 0);   /* calibrate once per measurement, not per sample */
		ret = adc_read(d->adc_dev, &d->seq);
		if (ret < 0) {
			return ret;
		}
		sum += d->buf;
	}

	/*
	 * raw -> mV at the pin, using our own (measured) reference.
	 * SAADC: raw = Vin * gain / Vref * 2^bits  =>  Vin = raw * Vref / gain / 2^bits
	 * bits = resolution (single-ended) or resolution - 1 (differential).
	 * With gain = g_num/g_den and sum = N * raw_avg:
	 *   Vpin[mV] = sum * vref_uv * g_den / (N * 1000 * g_num * 2^bits)
	 * (the 1000 converts uV to mV). Integer math only, no helper from the ADC API.
	 */
	ret = gain_fraction(d->cfg.gain, &g_num, &g_den);
	if (ret != 0) {
		return ret;
	}

	int bits = d->resolution - (d->cfg.differential ? 1 : 0);
	int64_t num = (int64_t)sum * d->vref_uv * g_den;
	int64_t den = ((int64_t)BATTERY_NUM_SAMPLES * 1000 * g_num) << bits;

	pin_mv = (int32_t)((num + den / 2) / den);    /* round to nearest mV */

	if (pin_mv < 0) {
		pin_mv = 0;  /* single-ended noise around 0 V can read slightly negative */
	}

	*mv = (int32_t)((int64_t)pin_mv * d->div_num / d->div_den);
	d->last_mv = *mv;
	return 0;
}

int32_t battery_get_last_mv(const struct battery *d)
{
	return d->last_mv;
}

// /*
//  * Battery voltage measurement for Zephyr (plain C). See battery.h.
//  */
// #include "battery.h"

// #include <errno.h>
// #include <zephyr/logging/log.h>

// LOG_MODULE_REGISTER(battery, LOG_LEVEL_INF);

// int battery_init(struct battery *d)
// {
// 	int ret;

// 	if (d->vref_uv <= 0) {
// 		LOG_ERR("invalid reference %d uV", d->vref_uv);
// 		return -EINVAL;
// 	}

// 	if (d->div_den == 0U || d->div_num == 0U) {
// 		LOG_ERR("invalid divider %u/%u", d->div_num, d->div_den);
// 		return -EINVAL;
// 	}

// 	if (!adc_is_ready_dt(&d->adc)) {
// 		LOG_ERR("ADC device not ready");
// 		return -ENODEV;
// 	}

// 	/* Applies gain / reference / acquisition time / input pin from the DT channel node. */
// 	ret = adc_channel_setup_dt(&d->adc);
// 	if (ret != 0) {
// 		LOG_ERR("adc_channel_setup_dt failed: %d", ret);
// 		return ret;
// 	}

// 	d->seq = (struct adc_sequence){
// 		.buffer = &d->buf,
// 		.buffer_size = sizeof(d->buf),
// 	};

// 	/* Fills channels mask, resolution and oversampling from the DT spec. */
// 	ret = adc_sequence_init_dt(&d->adc, &d->seq);
// 	if (ret != 0) {
// 		LOG_ERR("adc_sequence_init_dt failed: %d", ret);
// 		return ret;
// 	}

// 	d->last_mv = -1;
// 	return 0;
// }

// /* SAADC/ADC gain as a fraction g_num/g_den (e.g. ADC_GAIN_1_4 -> 1/4). */
// static int gain_fraction(enum adc_gain gain, int32_t *g_num, int32_t *g_den)
// {
// 	switch (gain) {
// 	case ADC_GAIN_1_6: *g_num = 1;  *g_den = 6;  break;
// 	case ADC_GAIN_1_5: *g_num = 1;  *g_den = 5;  break;
// 	case ADC_GAIN_1_4: *g_num = 1;  *g_den = 4;  break;
// 	case ADC_GAIN_1_3: *g_num = 1;  *g_den = 3;  break;
// 	case ADC_GAIN_2_5: *g_num = 2;  *g_den = 5;  break;
// 	case ADC_GAIN_1_2: *g_num = 1;  *g_den = 2;  break;
// 	case ADC_GAIN_2_3: *g_num = 2;  *g_den = 3;  break;
// 	case ADC_GAIN_4_5: *g_num = 4;  *g_den = 5;  break;
// 	case ADC_GAIN_1:   *g_num = 1;  *g_den = 1;  break;
// 	case ADC_GAIN_2:   *g_num = 2;  *g_den = 1;  break;
// 	case ADC_GAIN_3:   *g_num = 3;  *g_den = 1;  break;
// 	case ADC_GAIN_4:   *g_num = 4;  *g_den = 1;  break;
// 	case ADC_GAIN_6:   *g_num = 6;  *g_den = 1;  break;
// 	case ADC_GAIN_8:   *g_num = 8;  *g_den = 1;  break;
// 	case ADC_GAIN_12:  *g_num = 12; *g_den = 1;  break;
// 	case ADC_GAIN_16:  *g_num = 16; *g_den = 1;  break;
// 	case ADC_GAIN_24:  *g_num = 24; *g_den = 1;  break;
// 	case ADC_GAIN_32:  *g_num = 32; *g_den = 1;  break;
// 	case ADC_GAIN_64:  *g_num = 64; *g_den = 1;  break;
// 	case ADC_GAIN_128: *g_num = 128; *g_den = 1; break;
// 	default:
// 		LOG_ERR("unsupported ADC gain %d", (int)gain);
// 		return -EINVAL;
// 	}
// 	return 0;
// }

// int battery_read_mv(struct battery *d, int32_t *mv)
// {
// 	int32_t sum = 0;
// 	int32_t pin_mv;
// 	int32_t g_num, g_den;
// 	int ret;

// 	/* Blocking read: the conversion takes microseconds, so it is fine in a task. */
// 	for (int i = 0; i < BATTERY_NUM_SAMPLES; i++) {
// 		ret = adc_read_dt(&d->adc, &d->seq);
// 		if (ret != 0) {
// 			return ret;
// 		}
// 		sum += d->buf;
// 	}

// 	/*
// 	 * raw -> mV at the pin, using our own (measured) reference.
// 	 * SAADC: raw = Vin * gain / Vref * 2^bits  =>  Vin = raw * Vref / gain / 2^bits
// 	 * bits = resolution (single-ended) or resolution - 1 (differential).
// 	 * With gain = g_num/g_den and sum = N * raw_avg:
// 	 *   Vpin[mV] = sum * vref_uv * g_den / (N * 1000 * g_num * 2^bits)
// 	 * (the 1000 converts uV to mV). Integer math only, no helper from the ADC API.
// 	 */
// 	ret = gain_fraction(d->adc.channel_cfg.gain, &g_num, &g_den);
// 	if (ret != 0) {
// 		return ret;
// 	}

// 	int bits = d->adc.resolution - (d->adc.channel_cfg.differential ? 1 : 0);
// 	int64_t num = (int64_t)sum * d->vref_uv * g_den;
// 	int64_t den = ((int64_t)BATTERY_NUM_SAMPLES * 1000 * g_num) << bits;

// 	pin_mv = (int32_t)((num + den / 2) / den);    /* round to nearest mV */

// 	if (pin_mv < 0) {
// 		pin_mv = 0;  /* single-ended noise around 0 V can read slightly negative */
// 	}

// 	*mv = (int32_t)((int64_t)pin_mv * d->div_num / d->div_den);
// 	d->last_mv = *mv;
// 	return 0;
// }

// int32_t battery_get_last_mv(const struct battery *d)
// {
// 	return d->last_mv;
// }