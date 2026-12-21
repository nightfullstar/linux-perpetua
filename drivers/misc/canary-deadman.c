// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bring-up aid: a kernel timer that reports every ten seconds that the
 * kernel still runs and panics after a set time, whatever init does.
 * With panic=N on the command line the panic then restarts the device,
 * so a boot that stalls before or after init still ends in a reset.
 */

#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/panic.h>
#include <linux/printk.h>
#include <linux/timer.h>

#define CANARY_TICK_SECONDS	10

static struct timer_list canary_deadman_timer;
static unsigned int canary_deadman_elapsed;

/* /sys/module/canary_deadman/parameters/disarm: write 1 to stop the panic. */
static bool disarm;
module_param(disarm, bool, 0644);
MODULE_PARM_DESC(disarm, "stop the deadman (the alive messages stop too)");

static void canary_deadman_tick(struct timer_list *t)
{
	canary_deadman_elapsed += CANARY_TICK_SECONDS;
	if (READ_ONCE(disarm)) {
		pr_emerg("canary deadman: disarmed at %u s\n", canary_deadman_elapsed);
		return;
	}
	if (canary_deadman_elapsed >= CONFIG_CANARY_DEADMAN_SECONDS)
		panic("canary deadman: %u s since the timer started",
		      canary_deadman_elapsed);

	pr_emerg("canary deadman: kernel alive, %u s, panic at %u s\n",
		 canary_deadman_elapsed, CONFIG_CANARY_DEADMAN_SECONDS);
	mod_timer(&canary_deadman_timer,
		  jiffies + secs_to_jiffies(CANARY_TICK_SECONDS));
}

static int __init canary_deadman_init(void)
{
	timer_setup(&canary_deadman_timer, canary_deadman_tick, 0);
	mod_timer(&canary_deadman_timer,
		  jiffies + secs_to_jiffies(CANARY_TICK_SECONDS));
	pr_emerg("canary deadman: armed, panic at %u s\n",
		 CONFIG_CANARY_DEADMAN_SECONDS);
	return 0;
}
core_initcall(canary_deadman_init);
