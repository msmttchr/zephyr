#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/console/console.h>
#include <zephyr/pm/policy.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/atomic.h>

#ifndef USE_GPIO_TOGGLE
#define USE_GPIO_TOGGLE 0
#endif

#define DEFAULT_SLEEP_MS      1000
#define DEFAULT_WAKER_MS      50    /* Must exceed s2ram min-residency-us */
#define DEFAULT_PHASE_SAMPLES 180   /* 180 * 1s = 180s per phase */
#define DEFAULT_MAX_PHASES    0     /* 0 = endless, >0 = reboot after N phases */

#define WAKER_STACK_SIZE      512
#define WAKER_PRIORITY        7
#define CFG_LINE_MAX          128

struct run_config {
	uint32_t sleep_ms;
	uint32_t waker_ms;
	uint32_t phase_samples;
	uint32_t max_phases;
};

static atomic_t waker_count = ATOMIC_INIT(0);
static atomic_t runtime_waker_ms = ATOMIC_INIT(DEFAULT_WAKER_MS);

static void waker_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		int32_t period = atomic_get(&runtime_waker_ms);
		if (period <= 0) {
			period = DEFAULT_WAKER_MS;
		}
		k_msleep(period);
		atomic_inc(&waker_count);
	}
}

K_THREAD_DEFINE(waker_tid, WAKER_STACK_SIZE,
		waker_thread_fn, NULL, NULL, NULL,
		WAKER_PRIORITY, 0, 0);

static void set_s2ram_locked(bool locked)
{
	static bool s2ram_is_locked;

	if (locked && !s2ram_is_locked) {
		pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
		s2ram_is_locked = true;
	} else if (!locked && s2ram_is_locked) {
		pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
		s2ram_is_locked = false;
	}
}

static void print_cfg_values(const char *prefix, const struct run_config *cfg)
{
	printk("%s SLEEP_MS=%u WAKER_MS=%u PHASE_SAMPLES=%u MAX_PHASES=%u\n",
	       prefix,
	       cfg->sleep_ms,
	       cfg->waker_ms,
	       cfg->phase_samples,
	       cfg->max_phases);
}

static void print_config_prompt(uint32_t phase, bool locked, const struct run_config *cfg)
{
	printk("CONFIG_WAIT PHASE=%u S2RAM_LOCKED=%d SLEEP_MS=%u GPIO=%d HW_HZ=%u "
	       "WAKER_MS=%u PHASE_SAMPLES=%u MAX_PHASES=%u "
	       "PRESS_ESC_TO_CFG_OR_ANY_KEY_TO_RUN\n",
	       phase,
	       locked ? 1 : 0,
	       cfg->sleep_ms,
	       USE_GPIO_TOGGLE,
	       sys_clock_hw_cycles_per_sec(),
	       cfg->waker_ms,
	       cfg->phase_samples,
	       cfg->max_phases);
}

static void handle_cfg_command(char *line, struct run_config *cfg, bool *should_run)
{
	char *p = line;
	while (*p && isspace((unsigned char)*p)) {
		p++;
	}
	if (*p == '\0') {
		return;
	}

	/* Normalize to lowercase for forgiving input (e.g. SET SLEEP_MS 500 or set sleep_ms 500) */
	for (char *s = p; *s; s++) {
		*s = (char)tolower((unsigned char)*s);
	}

	if (strcmp(p, "run") == 0 || strcmp(p, "start") == 0) {
		*should_run = true;
		return;
	}

	if (strcmp(p, "show") == 0 || strcmp(p, "status") == 0) {
		print_cfg_values("CFG_CURRENT", cfg);
		return;
	}

	if (strcmp(p, "help") == 0 || strcmp(p, "?") == 0) {
		printk("CFG_HELP commands: set <sleep_ms|waker_ms|phase_samples|max_phases> <val> | show | run\n");
		return;
	}

	if (strncmp(p, "set ", 4) == 0) {
		char *arg = p + 4;
		while (*arg && isspace((unsigned char)*arg)) {
			arg++;
		}

		/* Support both "set sleep_ms 500" and "set sleep_ms=500" */
		char *sep = arg;
		while (*sep && !isspace((unsigned char)*sep) && *sep != '=') {
			sep++;
		}
		if (*sep == '\0') {
			printk("CFG_ERR usage: set <param> <value>\n");
			return;
		}
		*sep = '\0';
		char *val_str = sep + 1;
		while (*val_str && (isspace((unsigned char)*val_str) || *val_str == '=')) {
			val_str++;
		}

		char *endptr = NULL;
		unsigned long val = strtoul(val_str, &endptr, 10);
		if (*val_str == '\0' || endptr == val_str) {
			printk("CFG_ERR invalid number '%s'\n", val_str);
			return;
		}

		if (strcmp(arg, "sleep_ms") == 0 && val > 0) {
			cfg->sleep_ms = (uint32_t)val;
			print_cfg_values("CFG_UPDATED", cfg);
		} else if (strcmp(arg, "waker_ms") == 0 && val > 0) {
			cfg->waker_ms = (uint32_t)val;
			atomic_set(&runtime_waker_ms, (atomic_val_t)cfg->waker_ms);
			print_cfg_values("CFG_UPDATED", cfg);
		} else if (strcmp(arg, "phase_samples") == 0 && val > 0) {
			cfg->phase_samples = (uint32_t)val;
			print_cfg_values("CFG_UPDATED", cfg);
		} else if (strcmp(arg, "max_phases") == 0) {
			cfg->max_phases = (uint32_t)val;
			print_cfg_values("CFG_UPDATED", cfg);
		} else {
			printk("CFG_ERR unknown param or invalid value for '%s'\n", arg);
		}
		return;
	}

	printk("CFG_ERR unknown command '%s' (type 'help', 'show', or 'run')\n", p);
}

static void run_interactive_cfg_shell(struct run_config *cfg)
{
	char line[CFG_LINE_MAX];
	size_t len = 0;
	bool should_run = false;

	printk("\n=== CFG MODE (ESC pressed) ===\n");
	printk("Type: set sleep_ms <ms> | set waker_ms <ms> | set phase_samples <n> | set max_phases <n|0> | show | run\n");
	print_cfg_values("CFG_CURRENT", cfg);

	while (!should_run) {
		int ch;
		bool got_any = false;

		while ((ch = console_getchar()) >= 0) {
			got_any = true;

			if (ch == '\r' || ch == '\n') {
				if (len > 0) {
					printk("\n");
					line[len] = '\0';
					handle_cfg_command(line, cfg, &should_run);
					len = 0;
					if (should_run) {
						break;
					}
				}
			} else if (ch == '\b' || ch == 0x7f) {
				if (len > 0) {
					len--;
					printk("\b \b");
				}
			} else if (ch == 0x1b) {
				/* Ignore stray ESC sequences while inside config mode */
			} else if (len + 1 < sizeof(line) && isprint((unsigned char)ch)) {
				line[len++] = (char)ch;
				printk("%c", ch);
			}
		}

		if (!should_run && !got_any) {
			k_msleep(10);
		}
	}

	printk("CFG_DONE STARTING\n");
}

static void wait_for_start_or_esc_cfg(uint32_t phase, bool locked, struct run_config *cfg)
{
	console_set_rx_timeout(K_NO_WAIT);
	while (console_getchar() >= 0) {
		/* discard stale bytes */
	}

	while (true) {
		print_config_prompt(phase, locked, cfg);

		for (int elapsed = 0; elapsed < 1000; elapsed += 20) {
			int ch = console_getchar();
			while (ch >= 0) {
				if (ch == 0x1b) {
					run_interactive_cfg_shell(cfg);
					printk("START_ACK CFG_MODE\n");
					return;
				}
				if (ch != '\r' && ch != '\n') {
					printk("START_ACK KEY=%d DEFAULT_CFG\n", ch);
					return;
				}
				ch = console_getchar();
			}
			k_msleep(20);
		}
	}
}

int main(void)
{
	struct run_config cfg = {
		.sleep_ms = DEFAULT_SLEEP_MS,
		.waker_ms = DEFAULT_WAKER_MS,
		.phase_samples = DEFAULT_PHASE_SAMPLES,
		.max_phases = DEFAULT_MAX_PHASES,
	};

	uint32_t phase = 0;
	uint32_t sample_in_phase = 0;
	uint32_t total_n = 0;
	bool locked = true;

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

	console_init();

	pm_policy_state_all_lock_get();
	wait_for_start_or_esc_cfg(phase, locked, &cfg);
	pm_policy_state_all_lock_put();

	atomic_set(&runtime_waker_ms, (atomic_val_t)cfg.waker_ms);
	set_s2ram_locked(locked);

	printk("PHASE_START PHASE=%u S2RAM_LOCKED=%d SLEEP_MS=%u GPIO=%d HW_HZ=%u "
	       "WAKER_MS=%u PHASE_SAMPLES=%u MAX_PHASES=%u\n",
	       phase,
	       locked ? 1 : 0,
	       cfg.sleep_ms,
	       USE_GPIO_TOGGLE,
	       sys_clock_hw_cycles_per_sec(),
	       cfg.waker_ms,
	       cfg.phase_samples,
	       cfg.max_phases);

	while (true) {
		atomic_val_t wakes_before = atomic_get(&waker_count);
		k_sleep(K_MSEC(cfg.sleep_ms));
		atomic_val_t wakes_after = atomic_get(&waker_count);
		atomic_val_t sleep_wakes = wakes_after - wakes_before;

		total_n++;
		sample_in_phase++;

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
			uint32_t delta32 = cyc32 - prev_cyc32;
			prev_cyc32 = cyc32;
			total_cyc64 += delta32;
		}

		int64_t ms = k_uptime_get();
		int64_t ticks = k_uptime_ticks();

		printk("WAKE PHASE=%u LOCKED=%d N=%u MS=%lld TICKS=%lld CYC32=%u CYC64=%llu SLEEP_WAKES=%ld\n",
		       phase,
		       locked ? 1 : 0,
		       total_n,
		       (long long)ms,
		       (long long)ticks,
		       cyc32,
		       (unsigned long long)total_cyc64,
		       (long)sleep_wakes);

		if (sample_in_phase >= cfg.phase_samples) {
			/* Release lock before advancing phase */
			set_s2ram_locked(false);

			phase++;
			sample_in_phase = 0;

			if (cfg.max_phases > 0 && phase >= cfg.max_phases) {
				printk("RUN_COMPLETE PHASES=%u REBOOTING\n", phase);
				k_msleep(50);
				sys_reboot(SYS_REBOOT_COLD);
			}

			locked = !locked;
			set_s2ram_locked(locked);

			printk("PHASE_START PHASE=%u S2RAM_LOCKED=%d SLEEP_MS=%u GPIO=%d "
			       "WAKER_MS=%u PHASE_SAMPLES=%u MAX_PHASES=%u\n",
			       phase,
			       locked ? 1 : 0,
			       cfg.sleep_ms,
			       USE_GPIO_TOGGLE,
			       cfg.waker_ms,
			       cfg.phase_samples,
			       cfg.max_phases);
		}
	}
}
