/* main.c - Application main entry point */

/*
 * Copyright (c) STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/console/console.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/state.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/drivers/uart.h>

#define SECOND_THREAD_STACK_SIZE 1024
#define SECOND_THREAD_PRIORITY   5
#define STARTUP_CFG_TIMEOUT_MS   3000
/* Programmable sleep duration in milliseconds for the second thread */
static atomic_t second_sleep_ms = ATOMIC_INIT(50);

/* Helper to update the second thread sleep period safely from any context */
void set_second_thread_sleep_ms(int32_t sleep_ms)
{
	if (sleep_ms < 0) {
		sleep_ms = 0;
	}
	atomic_set(&second_sleep_ms, sleep_ms);
}

static void configure_sleep_from_console(uint32_t timeout_ms)
{
	char buf[32];
	size_t idx = 0;
	bool typing_started = false;
	int64_t deadline = k_uptime_get() + (int64_t)timeout_ms;

#if defined(CONFIG_PM)
	bool pm_locked = false;

	pm_policy_state_all_lock_get();
	pm_locked = true;
#endif

	printk("\nSET_SLEEP_MS (enter ms within %u ms, default %ld): ",
	       timeout_ms, (long)atomic_get(&second_sleep_ms));

	/* Use a short RX timeout so console_getchar() does not block forever */
	console_set_rx_timeout(K_MSEC(10));

	while (true) {
		/* Only enforce the startup timeout before the user starts typing */
		if (!typing_started && k_uptime_get() >= deadline) {
			console_write(NULL, "\r\n", 2);
			//console_putchar('\n');
			break;
		}

		int c = console_getchar();

		if (c < 0) {
			continue;
		}

		if (c == '\r' || c == '\n') {
			console_write(NULL, "\r\n", 2);
			//console_putchar('\n');
			if (idx > 0) {
				break;
			}
			continue;
		}

		/* Handle Backspace (0x08) and DEL (0x7f) */
		if (c == '\b' || c == 0x7f) {
			if (idx > 0) {
				idx--;
				console_write(NULL, "\b \b", 3);
			}
			if (idx == 0) {
				typing_started = false;
				deadline = k_uptime_get() + (int64_t)timeout_ms;
			}
			continue;
		}

		/* Echo printable characters and disable timeout once typing begins */
		if (c >= 0x20 && c < 0x7f && idx < sizeof(buf) - 1) {
			typing_started = true;
			buf[idx++] = (char)c;
			console_putchar(c);
		}
	}

	/* Restore default blocking console timeout */
	console_set_rx_timeout(K_FOREVER);

#if defined(CONFIG_PM)
	if (pm_locked) {
		pm_policy_state_all_lock_put();
		pm_locked = false;
	}
#endif

	buf[idx] = '\0';

	if (idx == 0) {
		printk("No value entered; keeping second_sleep_ms = %ld\n",
		       (long)atomic_get(&second_sleep_ms));
		return;
	}

	/* Allow optional "sleep=" or "second_sleep_ms=" prefix */
	char *p = buf;
	char *eq = strchr(buf, '=');
	if (eq != NULL) {
		p = eq + 1;
	}
	while (*p && isspace((unsigned char)*p)) {
		p++;
	}

	if (*p != '\0') {
		char *endptr = NULL;
		long val = strtol(p, &endptr, 10);
		if (endptr != p && val >= 0 && val <= INT32_MAX) {
			set_second_thread_sleep_ms((int32_t)val);
			printk("Updated second_sleep_ms = %ld\n",
			       (long)atomic_get(&second_sleep_ms));
			return;
		}
	}

	printk("Invalid sleep input '%s'; keeping %ld\n",
	       buf, (long)atomic_get(&second_sleep_ms));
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

	console_init();
	err = bt_enable(NULL);
	if (err) {
		printk("Bluetooth init failed (err %d)\n", err);
		return 0;
	}

	printk("Bluetooth initialized\n");
	configure_sleep_from_console(STARTUP_CFG_TIMEOUT_MS);
	int counter = 0;
	extern uint32_t os_timer_get_current_time(void);
	uint32_t radio_timer_start = os_timer_get_current_time()/32;
	uint32_t sys_clock_start = k_uptime_get_32();
	uint32_t radio_timer_last = radio_timer_start;
	uint32_t sys_clock_last = sys_clock_start;
	int error_count = 0;
	int skip = 200;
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
		if (skip > 0) {
			skip--;
			radio_timer_start = os_timer_get_current_time()/32;
			sys_clock_start = k_uptime_get_32();
			radio_timer_last = radio_timer_start;
			sys_clock_last = sys_clock_start;
			continue;
		}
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
	}

	return 0;
}
