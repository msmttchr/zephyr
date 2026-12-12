#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#ifndef USE_GPIO_TOGGLE
#define USE_GPIO_TOGGLE 0
#endif

#define DEFAULT_SLEEP_MS 1000
#define DEFAULT_WAKER_MS 10

#define WAKER_STACK_SIZE 512
#define WAKER_PRIORITY   7

static atomic_t waker_count = ATOMIC_INIT(0);

static void waker_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_msleep(DEFAULT_WAKER_MS);
		atomic_inc(&waker_count);
	}
}

K_THREAD_DEFINE(waker_tid, WAKER_STACK_SIZE,
		waker_thread_fn, NULL, NULL, NULL,
		WAKER_PRIORITY, 0, 0);

int main(void)
{
	uint32_t total_n = 0;
	uint32_t prev_cyc32 = 0;
	uint64_t total_cyc64 = 0;
	bool have_prev_cyc = false;

#if USE_GPIO_TOGGLE
	if (!gpio_is_ready_dt(&pulse_pin)) {
		printk("WARN_GPIO_NOT_READY\n");
	} else {
		gpio_pin_configure_dt(&pulse_pin, GPIO_OUTPUT_INACTIVE);
	}
#endif

	printk("STREAM_START SLEEP_MS=%u GPIO=%d HW_HZ=%u WAKER_MS=%u\n",
	       DEFAULT_SLEEP_MS,
	       USE_GPIO_TOGGLE,
	       sys_clock_hw_cycles_per_sec(),
	       DEFAULT_WAKER_MS);

	while (true) {
		atomic_val_t wakes_before = atomic_get(&waker_count);
		k_sleep(K_MSEC(DEFAULT_SLEEP_MS));
		atomic_val_t wakes_after = atomic_get(&waker_count);
		atomic_val_t sleep_wakes = wakes_after - wakes_before;

		total_n++;

#if USE_GPIO_TOGGLE
		if (gpio_is_ready_dt(&pulse_pin)) {
			gpio_pin_toggle_dt(&pulse_pin);
		}
#endif

		uint32_t cyc32 = k_cycle_get_32();
		if (!have_prev_cyc) {
			prev_cyc32 = cyc32;
			have_prev_cyc = true;
		} else {
			total_cyc64 += (uint32_t)(cyc32 - prev_cyc32);
			prev_cyc32 = cyc32;
		}

		int64_t ms = k_uptime_get();
		int64_t ticks = k_uptime_ticks();

		printk("WAKE N=%u MS=%lld TICKS=%lld CYC32=%u CYC64=%llu SLEEP_WAKES=%ld\n",
		       total_n,
		       (long long)ms,
		       (long long)ticks,
		       cyc32,
		       (unsigned long long)total_cyc64,
		       (long)sleep_wakes);
	}
}
