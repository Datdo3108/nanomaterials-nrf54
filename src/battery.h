/*
 * Battery voltage measurement for Zephyr (plain C), on top of the Zephyr ADC API.
 * Same structure as the working adc.c example: device from the &adc node,
 * channel config from the DT channel node via ADC_CHANNEL_CFG_DT, and
 * adc_channel_setup() / adc_read() (not the *_dt spec helpers).
 *
 * Devicetree (your existing overlay, nothing else needed):
 *
 *   &adc {
 *       channel@0 { ... zephyr,input-positive = <NRF_SAADC_AIN7>; zephyr,resolution = <12>; ... };
 *   };
 *
 * Usage:
 *   static struct battery batt =
 *       BATTERY_DT_SPEC_GET(DT_CHILD(DT_NODELABEL(adc), channel_0), 800000, 1, 1);
 *   battery_init(&batt);
 *   battery_read_mv(&batt, &mv);
 */
#ifndef BATTERY_H
#define BATTERY_H

#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>

/* Readings averaged per measurement (each is a separate ADC conversion). */
#ifndef BATTERY_NUM_SAMPLES
#define BATTERY_NUM_SAMPLES 8
#endif

struct battery {
	const struct device *adc_dev;
	struct adc_channel_cfg cfg;  /* gain / reference / acq time / input from DT */
	uint8_t resolution;          /* bits, from zephyr,resolution (default 12) */
	int32_t vref_uv;             /* measured reference, in microvolts */
	uint16_t div_num;            /* Vbat = Vpin * div_num / div_den */
	uint16_t div_den;            /* use 1/1 if the pin is wired straight to the cell */
	struct adc_sequence seq;
	int16_t buf;                 /* target for one conversion */
	int32_t last_mv;             /* last good result, -1 until the first one */
};

/*
 * Static initializer from the ADC *channel* node (child of &adc).
 *   ch_node : e.g. DT_CHILD(DT_NODELABEL(adc), channel_0)  (node channel@0)
 *   vref_uv : measured reference in microvolts (800000 = 0.8 V); NOT taken from DT
 *   num/den : external resistor divider ratio (1/1 = none)
 */
#define BATTERY_DT_SPEC_GET(ch_node, vref_uv_, num, den)                 \
	{                                                                \
		.adc_dev = DEVICE_DT_GET(DT_PARENT(ch_node)),            \
		.cfg = ADC_CHANNEL_CFG_DT(ch_node),                      \
		.resolution = DT_PROP_OR(ch_node, zephyr_resolution, 12), \
		.vref_uv = (vref_uv_),                                   \
		.div_num = (num),                                        \
		.div_den = (den),                                        \
		.last_mv = -1,                                           \
	}

/* -ENODEV if the ADC is not ready, -EINVAL on a bad reference/divider. */
int battery_init(struct battery *dev);

/* Battery voltage in mV (after the divider), averaged over BATTERY_NUM_SAMPLES. */
int battery_read_mv(struct battery *dev, int32_t *mv);

/* Last successful reading in mV, or -1 if none yet. */
int32_t battery_get_last_mv(const struct battery *dev);

#endif /* BATTERY_H */

#if(0)
// /*
//  * Battery voltage measurement for Zephyr (plain C), on top of the Zephyr ADC API.
//  * Written in the same style as ads1220.h: a device struct, a devicetree
//  * initializer macro, and functions that return 0 or a negative errno.
//  *
//  * Devicetree (see the ADC channel node in your board overlay):
//  *
//  *   &adc {
//  *       channel@0 { ... zephyr,input-positive = <NRF_SAADC_AIN7>; ... };
//  *   };
//  *   / {
//  *       zephyr,user {
//  *           io-channels = <&adc 0>;
//  *           io-channel-names = "battery";
//  *       };
//  *   };
//  *
//  * Usage:
//  *   static struct battery batt = BATTERY_DT_SPEC_GET(DT_PATH(zephyr_user), 800000, 1, 1);
//  *   battery_init(&batt);
//  *   battery_read_mv(&batt, &mv);
//  */
// #ifndef BATTERY_H
// #define BATTERY_H

// #include <stdint.h>
// #include <zephyr/kernel.h>
// #include <zephyr/drivers/adc.h>

// /* Readings averaged per measurement (each is a separate ADC conversion). */
// #ifndef BATTERY_NUM_SAMPLES
// #define BATTERY_NUM_SAMPLES 8
// #endif

// struct battery {
// 	struct adc_dt_spec adc;
// 	int32_t vref_uv;             /* measured external reference, in microvolts */
// 	uint16_t div_num;            /* Vbat = Vpin * div_num / div_den */
// 	uint16_t div_den;            /* use 1/1 if the pin is wired straight to the cell */
// 	struct adc_sequence seq;
// 	int16_t buf;                 /* DMA target for one conversion */
// 	int32_t last_mv;             /* last good result, -1 until the first one */
// };

// /*
//  * Static initializer from a devicetree node that has io-channels and
//  * io-channel-names = "battery", e.g.
//  *   static struct battery batt = BATTERY_DT_SPEC_GET(DT_PATH(zephyr_user), 800000, 2, 1);
//  * vref_uv: the external reference as measured, in microvolts (800000 = 0.8 V).
//  * The driver does NOT use zephyr,vref-mv from devicetree.
//  * div_num/div_den describe an external resistor divider (2/1 = equal divider).
//  */
// #define BATTERY_DT_SPEC_GET(node_id, vref_uv_, num, den)            \
// 	{                                                           \
// 		.adc = ADC_DT_SPEC_GET_BY_NAME(node_id, battery),   \
// 		.vref_uv = (vref_uv_),                              \
// 		.div_num = (num),                                   \
// 		.div_den = (den),                                   \
// 		.last_mv = -1,                                      \
// 	}

// /* -ENODEV if the ADC is not ready, -EINVAL on a bad divider. */
// int battery_init(struct battery *dev);

// /* Battery voltage in mV (after the divider), averaged over BATTERY_NUM_SAMPLES. */
// int battery_read_mv(struct battery *dev, int32_t *mv);

// /* Last successful reading in mV, or -1 if none yet. */
// int32_t battery_get_last_mv(const struct battery *dev);

// #endif /* BATTERY_H */
#endif