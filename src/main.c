#if(1)
/*
 * OS-style main: kernel timers only raise "task ready" events; a tiny
 * scheduler in main() checks which tasks are ready and runs them.
 * No k_sleep / k_msleep / delay anywhere.
 *
 *   adc_timer (20 ms)  -> EVT_ADC -> task_adc(): read ADS1220, pack, BLE notify
 *   led_timer (500 ms) -> EVT_LED -> task_led(): toggle led_00
 *   batt_timer (10 s)  -> EVT_BATT -> task_batt(): measure battery voltage
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>

#include "ads1220.h"
#include "ble.h"
#include "battery.h"
#include "battery_ble.h"

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

/* ---------------------------------------------------------------- */
/* Config                                                           */
/* ---------------------------------------------------------------- */

#define ADC_PERIOD_MS    2000
#define LED_PERIOD_MS    500
#define BATT_PERIOD_MS   2000
#define DEBUG_PRINT_EVERY (1000 / ADC_PERIOD_MS)   /* print once per second */

#define EVT_ADC          BIT(0)
#define EVT_LED          BIT(1)
#define EVT_BATT         BIT(2)
#define EVT_ALL          (EVT_ADC | EVT_LED | EVT_BATT)

#define LED00_NODE       DT_NODELABEL(led_00)
#define LED01_NODE       DT_NODELABEL(led_01)

static const struct gpio_dt_spec led_00_spec = GPIO_DT_SPEC_GET(LED00_NODE, gpios);
static const struct gpio_dt_spec led_01_spec = GPIO_DT_SPEC_GET(LED01_NODE, gpios);

static struct ads1220 adc = ADS1220_DT_SPEC_GET(DT_NODELABEL(ads1220));

/* Battery on the SAADC channel; 1/1 = pin wired directly (set num/den for a resistor divider) */
static struct battery batt = BATTERY_DT_SPEC_GET(DT_CHILD(DT_NODELABEL(adc), channel_0), 800000, 1, 1);
static bool batt_ok;

/* ---------------------------------------------------------------- */
/* Timers: expiry runs in ISR context, so it only posts an event.   */
/* The SPI transfer / BLE notify must run in thread context.        */
/* ---------------------------------------------------------------- */

K_EVENT_DEFINE(sched_evt);

static void adc_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_ADC);
}

static void led_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_LED);
}

static void batt_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_BATT);
}

K_TIMER_DEFINE(adc_timer, adc_timer_expiry, NULL);
K_TIMER_DEFINE(led_timer, led_timer_expiry, NULL);
K_TIMER_DEFINE(batt_timer, batt_timer_expiry, NULL);

/* ---------------------------------------------------------------- */
/* Tasks                                                            */
/* ---------------------------------------------------------------- */

static uint32_t adc_print_cnt;

static void task_adc(void)
{
	int32_t raw;
	int ret;
	int64_t ts_ms = k_uptime_get();   /* packet timestamp (ms since boot), taken at the start of the slot */

	/*
	 * Status check first: the ADC runs in continuous mode, DRDY (active
	 * low in DT) tells us a result is waiting. If not, skip this slot
	 * rather than block the scheduler.
	 */
	if (gpio_pin_get_dt(&adc.drdy) <= 0) {
		return;
	}

	ret = ads1220_get_raw_data(&adc, &raw);   /* non-blocking: just clocks out 3 bytes */
	if (ret != 0) {
		gpio_pin_toggle_dt(&led_01_spec);     /* led_01 = error indicator */
		LOG_ERR("ADC read error: %d", ret);
		return;
	}

	/*
	 * Pack notify payload (18 bytes, BIG endian, matches the Python decoder):
	 *   [0:2] ch1  [2:4] ch2  [4:6] ch3   int16
	 *   [6:10]  sample period (ms)        uint32
	 *   [10:18] timestamp (ms since boot) uint64 -> Python: data[10:18] / 1000
	 * Only one ADC input exists so far: it goes in the ch2 slot, in mV.
	 */
	float mv = ((float)raw / ADS1220_RANGE) * ads1220_get_vref_v(&adc) * 1000.0f /
		   (float)ads1220_get_gain_factor(&adc);
	int32_t mv_i = (int32_t)(mv + (mv >= 0.0f ? 0.5f : -0.5f));   /* round to nearest mV */

	memset(BLE_PACKET.ntf_data, 0, sizeof(BLE_PACKET.ntf_data));
	sys_put_be16((uint16_t)(int16_t)CLAMP(mv_i, INT16_MIN, INT16_MAX), &BLE_PACKET.ntf_data[2]);
	sys_put_be32(ADC_PERIOD_MS,                                        &BLE_PACKET.ntf_data[6]);
	sys_put_be64((uint64_t)ts_ms,                                      &BLE_PACKET.ntf_data[10]);

	send_notify_data();   /* returns silently if no BLE connection */

	if (++adc_print_cnt >= DEBUG_PRINT_EVERY) {
		adc_print_cnt = 0;
		LOG_INF("raw: %d  t: %lld ms", raw, (long long)ts_ms);
	}
}

static void task_led(void)
{
	gpio_pin_toggle_dt(&led_00_spec);
}

static void task_batt(void)
{
	int32_t mv;
	int ret;

	if (!batt_ok) {
		ret = battery_init(&batt);
		if (ret != 0) {
			LOG_WRN("battery init failed: %d", ret);
			return;
		}
		batt_ok = true;
	}

	ret = battery_read_mv(&batt, &mv);
	if (ret != 0) {
		LOG_ERR("battery read error: %d", ret);
		return;
	}
	LOG_INF("battery: %d mV", (int)mv);
	battery_ble_update((uint16_t)CLAMP(mv, 0, UINT16_MAX));
}

/* Task table: order = priority when several are ready in the same pass. */
struct task {
	uint32_t evt;
	void (*run)(void);
};

static const struct task tasks[] = {
	{ EVT_ADC, task_adc },
	{ EVT_LED, task_led },
	{ EVT_BATT, task_batt },
};

/* ---------------------------------------------------------------- */
/* Init                                                             */
/* ---------------------------------------------------------------- */

#define TRY(expr)                                                   \
	do {                                                        \
		int _r = (expr);                                    \
		if (_r != 0) {                                      \
			LOG_ERR("%s failed: %d", #expr, _r);        \
			return _r;                                  \
		}                                                   \
	} while (0)

static int adc_setup(void)
{
	TRY(ads1220_init(&adc));

	TRY(ads1220_set_compare_channels(&adc, ADS1220_MUX_0_1));   /* AIN0 - AIN1 */
	TRY(ads1220_set_gain(&adc, ADS1220_GAIN_1));
	/* 90 SPS (normal mode): faster than the 20 ms read period, so a fresh result is always waiting */
	TRY(ads1220_set_data_rate(&adc, ADS1220_DR_LVL_2));
	TRY(ads1220_set_conversion_mode(&adc, ADS1220_CONTINUOUS));
	ads1220_set_non_blocking_mode(&adc, true);                  /* reads never wait / never START */
	TRY(ads1220_start(&adc));                                   /* kick off free-running conversions */
	return 0;
}

/* ---------------------------------------------------------------- */
/* Scheduler                                                        */
/* ---------------------------------------------------------------- */

int main(void)
{
	if (!gpio_is_ready_dt(&led_00_spec) || !gpio_is_ready_dt(&led_01_spec)) {
		return 0;
	}
	gpio_pin_configure_dt(&led_00_spec, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure_dt(&led_01_spec, GPIO_OUTPUT_INACTIVE);

	if (adc_setup() != 0) {
		return 0;
	}

	/* Battery is non-critical: if it fails to init, keep running without it */
	batt_ok = (battery_init(&batt) == 0);
	if (!batt_ok) {
		LOG_WRN("battery init failed, battery task disabled");
	}

	ble_init();

	/* Start periodic timers (drift-free: period is relative to the previous expiry) */
	k_timer_start(&adc_timer, K_MSEC(ADC_PERIOD_MS), K_MSEC(ADC_PERIOD_MS));
	k_timer_start(&led_timer, K_MSEC(LED_PERIOD_MS), K_MSEC(LED_PERIOD_MS));
	k_timer_start(&batt_timer, K_MSEC(BATT_PERIOD_MS), K_MSEC(BATT_PERIOD_MS));

	// task_batt();   /* first reading now instead of after 10 s */

	for (;;) {
		/*
		 * Block until at least one task is ready. k_event_wait() does not
		 * clear anything (reset=false only means "don't clear before
		 * waiting"), so we clear exactly the bits we are about to serve.
		 */
		uint32_t ev = k_event_wait(&sched_evt, EVT_ALL, false, K_FOREVER);

		k_event_clear(&sched_evt, ev);

		for (size_t i = 0; i < ARRAY_SIZE(tasks); i++) {
			if (ev & tasks[i].evt) {
				tasks[i].run();
			}
		}
	}

	return 0;
}
#endif

#if(0)
/*
 * OS-style main: kernel timers only raise "task ready" events; a tiny
 * scheduler in main() checks which tasks are ready and runs them.
 * No k_sleep / k_msleep / delay anywhere.
 *
 *   adc_timer (20 ms)  -> EVT_ADC -> task_adc(): read ADS1220, pack, BLE notify
 *   led_timer (500 ms) -> EVT_LED -> task_led(): toggle led_00
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>

#include "ads1220.h"
#include "ble.h"

/* ---------------------------------------------------------------- */
/* Config                                                           */
/* ---------------------------------------------------------------- */

#define ADC_PERIOD_MS    100
#define LED_PERIOD_MS    500
#define DEBUG_PRINT_EVERY (1000 / ADC_PERIOD_MS)   /* print once per second */

#define EVT_ADC          BIT(0)
#define EVT_LED          BIT(1)
#define EVT_ALL          (EVT_ADC | EVT_LED)

#define LED00_NODE       DT_NODELABEL(led_00)
#define LED01_NODE       DT_NODELABEL(led_01)

static const struct gpio_dt_spec led_00_spec = GPIO_DT_SPEC_GET(LED00_NODE, gpios);
static const struct gpio_dt_spec led_01_spec = GPIO_DT_SPEC_GET(LED01_NODE, gpios);

static struct ads1220 adc = ADS1220_DT_SPEC_GET(DT_NODELABEL(ads1220));

/* ---------------------------------------------------------------- */
/* Timers: expiry runs in ISR context, so it only posts an event.   */
/* The SPI transfer / BLE notify must run in thread context.        */
/* ---------------------------------------------------------------- */

K_EVENT_DEFINE(sched_evt);

static void adc_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_ADC);
}

static void led_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_LED);
}

K_TIMER_DEFINE(adc_timer, adc_timer_expiry, NULL);
K_TIMER_DEFINE(led_timer, led_timer_expiry, NULL);

/* ---------------------------------------------------------------- */
/* Tasks                                                            */
/* ---------------------------------------------------------------- */

static uint32_t adc_print_cnt;

static void task_adc(void)
{
	int32_t raw;
	int ret;
	int64_t ts_ms = k_uptime_get();   /* packet timestamp (ms since boot), taken at the start of the slot */

	/*
	 * Status check first: the ADC runs in continuous mode, DRDY (active
	 * low in DT) tells us a result is waiting. If not, skip this slot
	 * rather than block the scheduler.
	 */
	if (gpio_pin_get_dt(&adc.drdy) <= 0) {
		return;
	}

	ret = ads1220_get_raw_data(&adc, &raw);   /* non-blocking: just clocks out 3 bytes */
	if (ret != 0) {
		gpio_pin_toggle_dt(&led_01_spec);     /* led_01 = error indicator */
		printf("read error: %d\n", ret);
		return;
	}

	/*
	 * Pack notify payload (18 bytes, BIG endian, matches the Python decoder):
	 *   [0:2] ch1  [2:4] ch2  [4:6] ch3   int16
	 *   [6:10]  sample period (ms)        uint32
	 *   [10:18] timestamp (ms since boot) uint64 -> Python: data[10:18] / 1000
	 * Only one ADC input exists so far: it goes in the ch2 slot, in mV.
	 */
	float mv = ((float)raw / ADS1220_RANGE) * ads1220_get_vref_v(&adc) * 1000.0f /
		   (float)ads1220_get_gain_factor(&adc);
	int32_t mv_i = (int32_t)(mv + (mv >= 0.0f ? 0.5f : -0.5f));   /* round to nearest mV */

	memset(BLE_PACKET.ntf_data, 0, sizeof(BLE_PACKET.ntf_data));
	sys_put_be16((uint16_t)(int16_t)CLAMP(mv_i, INT16_MIN, INT16_MAX), &BLE_PACKET.ntf_data[2]);
	sys_put_be32(ADC_PERIOD_MS,                                        &BLE_PACKET.ntf_data[6]);
	sys_put_be64((uint64_t)ts_ms,                                      &BLE_PACKET.ntf_data[10]);

	send_notify_data();   /* returns silently if no BLE connection */

	if (++adc_print_cnt >= DEBUG_PRINT_EVERY) {
		adc_print_cnt = 0;
		printf("raw: %d  t: %lld ms\n", raw, (long long)ts_ms);
	}
}

static void task_led(void)
{
	gpio_pin_toggle_dt(&led_00_spec);
}

/* Task table: order = priority when several are ready in the same pass. */
struct task {
	uint32_t evt;
	void (*run)(void);
};

static const struct task tasks[] = {
	{ EVT_ADC, task_adc },
	{ EVT_LED, task_led },
};

/* ---------------------------------------------------------------- */
/* Init                                                             */
/* ---------------------------------------------------------------- */

#define TRY(expr)                                                   \
	do {                                                        \
		int _r = (expr);                                    \
		if (_r != 0) {                                      \
			printf("%s failed: %d\n", #expr, _r);       \
			return _r;                                  \
		}                                                   \
	} while (0)

static int adc_setup(void)
{
	TRY(ads1220_init(&adc));

	TRY(ads1220_set_compare_channels(&adc, ADS1220_MUX_0_1));   /* AIN0 - AIN1 */
	TRY(ads1220_set_gain(&adc, ADS1220_GAIN_1));
	/* 90 SPS (normal mode): faster than the 20 ms read period, so a fresh result is always waiting */
	TRY(ads1220_set_data_rate(&adc, ADS1220_DR_LVL_2));
	TRY(ads1220_set_conversion_mode(&adc, ADS1220_CONTINUOUS));
	ads1220_set_non_blocking_mode(&adc, true);                  /* reads never wait / never START */
	TRY(ads1220_start(&adc));                                   /* kick off free-running conversions */
	return 0;
}

/* ---------------------------------------------------------------- */
/* Scheduler                                                        */
/* ---------------------------------------------------------------- */

int main(void)
{
	if (!gpio_is_ready_dt(&led_00_spec) || !gpio_is_ready_dt(&led_01_spec)) {
		return 0;
	}
	gpio_pin_configure_dt(&led_00_spec, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure_dt(&led_01_spec, GPIO_OUTPUT_INACTIVE);

	if (adc_setup() != 0) {
		return 0;
	}

	ble_init();

	/* Start periodic timers (drift-free: period is relative to the previous expiry) */
	k_timer_start(&adc_timer, K_MSEC(ADC_PERIOD_MS), K_MSEC(ADC_PERIOD_MS));
	k_timer_start(&led_timer, K_MSEC(LED_PERIOD_MS), K_MSEC(LED_PERIOD_MS));

	for (;;) {
		/*
		 * Block until at least one task is ready. k_event_wait() does not
		 * clear anything (reset=false only means "don't clear before
		 * waiting"), so we clear exactly the bits we are about to serve.
		 */
		uint32_t ev = k_event_wait(&sched_evt, EVT_ALL, false, K_FOREVER);

		k_event_clear(&sched_evt, ev);

		for (size_t i = 0; i < ARRAY_SIZE(tasks); i++) {
			if (ev & tasks[i].evt) {
				tasks[i].run();
			}
		}
	}

	return 0;
}
#endif

#if(0)
/*
 * OS-style main: kernel timers only raise "task ready" events; a tiny
 * scheduler in main() checks which tasks are ready and runs them.
 * No k_sleep / k_msleep / delay anywhere.
 *
 *   adc_timer (20 ms)  -> EVT_ADC -> task_adc(): read ADS1220, pack, BLE notify
 *   led_timer (500 ms) -> EVT_LED -> task_led(): toggle led_00
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/byteorder.h>

#include "ads1220.h"
#include "ble.h"

/* ---------------------------------------------------------------- */
/* Config                                                           */
/* ---------------------------------------------------------------- */

#define ADC_PERIOD_MS    500
#define LED_PERIOD_MS    500
#define DEBUG_PRINT_EVERY (1000 / ADC_PERIOD_MS)   /* print once per second */

#define EVT_ADC          BIT(0)
#define EVT_LED          BIT(1)
#define EVT_ALL          (EVT_ADC | EVT_LED)

#define LED00_NODE       DT_NODELABEL(led_00)
#define LED01_NODE       DT_NODELABEL(led_01)

static const struct gpio_dt_spec led_00_spec = GPIO_DT_SPEC_GET(LED00_NODE, gpios);
static const struct gpio_dt_spec led_01_spec = GPIO_DT_SPEC_GET(LED01_NODE, gpios);

static struct ads1220 adc = ADS1220_DT_SPEC_GET(DT_NODELABEL(ads1220));

/* ---------------------------------------------------------------- */
/* Timers: expiry runs in ISR context, so it only posts an event.   */
/* The SPI transfer / BLE notify must run in thread context.        */
/* ---------------------------------------------------------------- */

K_EVENT_DEFINE(sched_evt);

static void adc_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_ADC);
}

static void led_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	k_event_post(&sched_evt, EVT_LED);
}

K_TIMER_DEFINE(adc_timer, adc_timer_expiry, NULL);
K_TIMER_DEFINE(led_timer, led_timer_expiry, NULL);

/* ---------------------------------------------------------------- */
/* Tasks                                                            */
/* ---------------------------------------------------------------- */

static uint32_t adc_print_cnt;

static void task_adc(void)
{
	int32_t raw;
	int ret;

	/*
	 * Status check first: the ADC runs in continuous mode, DRDY (active
	 * low in DT) tells us a result is waiting. If not, skip this slot
	 * rather than block the scheduler.
	 */
	if (gpio_pin_get_dt(&adc.drdy) <= 0) {
		return;
	}

	ret = ads1220_get_raw_data(&adc, &raw);   /* non-blocking: just clocks out 3 bytes */
	if (ret != 0) {
		gpio_pin_toggle_dt(&led_01_spec);     /* led_01 = error indicator */
		printf("read error: %d\n", ret);
		return;
	}

	/* Pack notify payload (18 bytes, little endian) */
	BLE_PACKET.sample_rate_period = ADC_PERIOD_MS;
	BLE_PACKET.sample_counter++;

	sys_put_le32((uint32_t)raw,                     &BLE_PACKET.ntf_data[0]);  /* raw 24-bit, sign-extended */
	sys_put_le32(BLE_PACKET.sample_rate_period,     &BLE_PACKET.ntf_data[4]);  /* ms */
	sys_put_le64(BLE_PACKET.sample_counter,         &BLE_PACKET.ntf_data[8]);
	/* ntf_data[16..17] unused */

	send_notify_data();   /* returns silently if no BLE connection */

	if (++adc_print_cnt >= DEBUG_PRINT_EVERY) {
		adc_print_cnt = 0;
		printf("raw: %d  cnt: %llu\n", raw,
		       (unsigned long long)BLE_PACKET.sample_counter);
	}
}

static void task_led(void)
{
	gpio_pin_toggle_dt(&led_00_spec);
}

/* Task table: order = priority when several are ready in the same pass. */
struct task {
	uint32_t evt;
	void (*run)(void);
};

static const struct task tasks[] = {
	{ EVT_ADC, task_adc },
	{ EVT_LED, task_led },
};

/* ---------------------------------------------------------------- */
/* Init                                                             */
/* ---------------------------------------------------------------- */

#define TRY(expr)                                                   \
	do {                                                        \
		int _r = (expr);                                    \
		if (_r != 0) {                                      \
			printf("%s failed: %d\n", #expr, _r);       \
			return _r;                                  \
		}                                                   \
	} while (0)

static int adc_setup(void)
{
	TRY(ads1220_init(&adc));

	TRY(ads1220_set_compare_channels(&adc, ADS1220_MUX_0_1));   /* AIN0 - AIN1 */
	TRY(ads1220_set_gain(&adc, ADS1220_GAIN_1));
	/* 90 SPS (normal mode): faster than the 20 ms read period, so a fresh result is always waiting */
	TRY(ads1220_set_data_rate(&adc, ADS1220_DR_LVL_2));
	TRY(ads1220_set_conversion_mode(&adc, ADS1220_CONTINUOUS));
	ads1220_set_non_blocking_mode(&adc, true);                  /* reads never wait / never START */
	TRY(ads1220_start(&adc));                                   /* kick off free-running conversions */
	return 0;
}

/* ---------------------------------------------------------------- */
/* Scheduler                                                        */
/* ---------------------------------------------------------------- */

int main(void)
{
	if (!gpio_is_ready_dt(&led_00_spec) || !gpio_is_ready_dt(&led_01_spec)) {
		return 0;
	}
	gpio_pin_configure_dt(&led_00_spec, GPIO_OUTPUT_ACTIVE);
	gpio_pin_configure_dt(&led_01_spec, GPIO_OUTPUT_INACTIVE);

	if (adc_setup() != 0) {
		return 0;
	}

	ble_init();

	/* Start periodic timers (drift-free: period is relative to the previous expiry) */
	k_timer_start(&adc_timer, K_MSEC(ADC_PERIOD_MS), K_MSEC(ADC_PERIOD_MS));
	k_timer_start(&led_timer, K_MSEC(LED_PERIOD_MS), K_MSEC(LED_PERIOD_MS));

	for (;;) {
		/*
		 * Block until at least one task is ready. k_event_wait() does not
		 * clear anything (reset=false only means "don't clear before
		 * waiting"), so we clear exactly the bits we are about to serve.
		 */
		uint32_t ev = k_event_wait(&sched_evt, EVT_ALL, false, K_FOREVER);

		k_event_clear(&sched_evt, ev);

		for (size_t i = 0; i < ARRAY_SIZE(tasks); i++) {
			if (ev & tasks[i].evt) {
				tasks[i].run();
			}
		}
	}

	return 0;
}
#endif

#if(0)
/*
 * Copyright (c) 2016 Intel Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include "ads1220.h"

/* 1000 msec = 1 sec */
#define SLEEP_TIME_MS   1000

/* The devicetree node identifier for the "led0" alias. */
#define LED00_NODE        DT_NODELABEL(led_00)
#define LED01_NODE        DT_NODELABEL(led_01)

static const struct gpio_dt_spec led_00_spec = GPIO_DT_SPEC_GET(LED00_NODE, gpios);
static const struct gpio_dt_spec led_01_spec = GPIO_DT_SPEC_GET(LED01_NODE, gpios);

static struct ads1220 adc = ADS1220_DT_SPEC_GET(DT_NODELABEL(ads1220));

// static struct spi_dt_spec spispec = SPI_DT_SPEC_GET(DT_NODELABEL(ads1220), ADS1220_SPI_OPERATION, 0);
// uint8_t ctrl;

// uint8_t tx_buffer[3] = {0x00, 0x00, 0x00};
// uint8_t rx_buffer[3];

// void spi_readback_register(uint8_t address){
//     struct spi_buf tx_spi_buf		= {.buf = tx_buffer, .len = 3};
//     struct spi_buf_set tx_spi_buf_set 	= {.buffers = &tx_spi_buf, .count = 1};
//     struct spi_buf rx_spi_bufs 		= {.buf = rx_buffer, .len = 3};
//     struct spi_buf_set rx_spi_buf_set	= {.buffers = &rx_spi_bufs, .count = 1};
    
//     tx_buffer[0] = address;
//     tx_buffer[1] = 0x00;
//     tx_buffer[2] = 0x00;

//     int err;

//     printk("--------");
//     printk("Start reading back address: 0x%02X\n", address);

//     err = spi_write_dt(&spispec, &tx_spi_buf_set);
//     err = spi_read_dt(&spispec, &rx_spi_buf_set);
//     printk("SPI transmitted! Received: 0x%02X\t0x%02X\t0x%02X\n", rx_buffer[0], rx_buffer[1], rx_buffer[2]);
// }

int main(void)
{
        int ret;
        bool led_state = true;

        if (!gpio_is_ready_dt(&led_00_spec)) {
                return 0;
        }
        
        if (!gpio_is_ready_dt(&led_01_spec)) {
                return 0;
        }

        gpio_pin_configure_dt(&led_00_spec, GPIO_OUTPUT_ACTIVE);
        gpio_pin_configure_dt(&led_01_spec, GPIO_OUTPUT_ACTIVE);
        gpio_pin_set_dt(&led_01_spec, 0);
        

        ret = ads1220_init(&adc);
 
	if (ret != 0) {
		printf("ADS1220 init failed: %d\n", ret);
		return 0;
	}

        ads1220_set_compare_channels(&adc, ADS1220_MUX_0_1);  /* AIN0 - AIN1 */
	ads1220_set_gain(&adc, ADS1220_GAIN_1);
	ads1220_set_data_rate(&adc, ADS1220_DR_LVL_0);        /* 20 SPS in normal mode */

        while (1) {
                // ret = ads1220_init(&adc);
                // k_msleep(SLEEP_TIME_MS);

                int32_t raw;
		float mv;

                ret = ads1220_get_raw_data(&adc, &raw);
		if (ret == 0) {
			ret = ads1220_get_voltage_mv(&adc, &mv);
		}
 
		if (ret == 0) {
                        // gpio_pin_toggle_dt(&led_01_spec);
			printf("raw: %d  voltage: %.4f mV\n", raw, (double)mv);
		} else {
                        gpio_pin_toggle_dt(&led_01_spec);
			printf("read error: %d\n", ret);
		}

                // read_reg(&adc, ADS1220_REG_1, &ctrl);
                // printf("Read register data: 0x%02X\t\t", ctrl);

                ret = gpio_pin_toggle_dt(&led_00_spec);
                if (ret < 0) {
                        return 0;
                }

                led_state = !led_state;
                printf("LED state: %s\n", led_state ? "ON" : "OFF");

                k_msleep(SLEEP_TIME_MS);
        }
        return 0;
}

#endif