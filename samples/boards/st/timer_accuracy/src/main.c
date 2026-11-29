/* main.c - Application main entry point */

/*
 * Copyright (c) STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#define SECOND_THREAD_STACK_SIZE 1024
#define SECOND_THREAD_PRIORITY   5

/* Programmable sleep duration in milliseconds for the second thread */
static atomic_t second_sleep_ms = ATOMIC_INIT(200);

/* Helper to update the second thread sleep period safely from any context */
void set_second_thread_sleep_ms(int32_t sleep_ms)
{
	if (sleep_ms < 0) {
		sleep_ms = 0;
	}
	atomic_set(&second_sleep_ms, sleep_ms);
}

static void second_thread_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		int32_t delay_ms = atomic_get(&second_sleep_ms);

		if (delay_ms > 0) {
			k_msleep(delay_ms);
		} else {
			/* Yield so lower-priority threads and idle still run if set to 0 */
			k_yield();
		}

		// printk("[second thread] iter=%u slept=%d ms\n", count++, delay_ms);
	}
}

K_THREAD_DEFINE(second_tid, SECOND_THREAD_STACK_SIZE,
                second_thread_entry, NULL, NULL, NULL,
                SECOND_THREAD_PRIORITY, 0, 0);

int main(void)
{
	int err;

	err = bt_enable(NULL);
	if (err) {
		printk("Bluetooth init failed (err %d)\n", err);
		return 0;
	}

	printk("Bluetooth initialized\n");

	int counter = 0;
	extern uint32_t os_timer_get_current_time(void);
	uint32_t radio_timer_start = os_timer_get_current_time()/32;
	uint32_t sys_clock_start = k_uptime_get_32();
	uint32_t radio_timer_last = radio_timer_start;
	uint32_t sys_clock_last = sys_clock_start;
	int error_count = 0;
	printk("Loop #, instant delta, instant delta r, cum delta, cum_delta r, diff, ppm, errors\n");
	while (1) {
		k_sleep(K_SECONDS(1));

		uint32_t radio_timer_now = os_timer_get_current_time()/32;
		uint32_t sys_clock_now = k_uptime_get_32();
		int32_t delta_radio_timer = radio_timer_now-radio_timer_start;
		int32_t delta_sys_clock = sys_clock_now-sys_clock_start;
		int32_t delta_last_radio_timer = radio_timer_now-radio_timer_last;
		int32_t delta_last_sys_clock = sys_clock_now-sys_clock_last;
		int32_t ppm = ((delta_sys_clock - delta_radio_timer) * (int64_t) 1000000)/delta_radio_timer;
		bool error = abs(delta_last_radio_timer-delta_last_sys_clock) > 5;
		if (error) {
		  error_count++;
		}
		sys_trace_named_event("Loop", counter, sys_clock_now-sys_clock_start);
		extern uint32_t wakeup_cnt;
		printk("Loop: %d, d: %d, dr: %d, c: %d, cr: %d, cdr: %d, ppm: %d, err: %d, wkup: %d, %s\n",
		       counter++,
		       delta_last_sys_clock,
		       delta_last_radio_timer,
		       delta_sys_clock,
		       delta_radio_timer,
		       delta_sys_clock - delta_radio_timer,
		       ppm,
		       error_count,
		       wakeup_cnt,
		       error ? ", ****": ""
		       );
		sys_clock_last = sys_clock_now;
		radio_timer_last = radio_timer_now;
		if (counter > 15) {
		  // k_panic();
		}
	}

	return 0;
}
