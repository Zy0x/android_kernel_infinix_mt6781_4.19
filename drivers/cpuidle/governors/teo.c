// SPDX-License-Identifier: GPL-2.0
/*
 * Timer events oriented CPU idle governor
 *
 * Copyright (C) 2018 - 2021 Intel Corporation
 * Author: Rafael J. Wysocki <rafael.j.wysocki@intel.com>
 *
 * Backported to Linux 4.19 (MT6781 Helio G96 / Virtues R1.115) with
 * MediaTek MCDI next_timer_us synchronization.
 */

#include <linux/cpuidle.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/sched/clock.h>
#include <linux/tick.h>

#include "mtk_menu.h"

/*
 * The PULSE value is added to metrics when they grow and the DECAY_SHIFT value
 * is used for decreasing metrics on a regular basis.
 */
#define PULSE		1024
#define DECAY_SHIFT	3

/*
 * Number of the most recent idle intervals to track for intercept detection.
 */
#define INTERVALS	8

/**
 * struct teo_bin - Metrics used by the TEO cpuidle governor.
 * @intercepts: The "intercepts" metric (non-timer wakeups in this bin).
 * @hits: The "hits" metric (idle duration matched the bin).
 */
struct teo_bin {
	unsigned int intercepts;
	unsigned int hits;
};

/**
 * struct teo_cpu - CPU data used by the TEO cpuidle governor.
 * @time_span_us: Time between idle state selection and post-wakeup update.
 * @sleep_length_us: Time till the closest timer event (at the selection time).
 * @state_bins: Idle state data bins for this CPU.
 * @total: Grand total of the "intercepts" and "hits" metrics for all bins.
 * @next_recent_idx: Index of the next @recent_intervals entry to update.
 * @recent_intervals: Most recent non-timer idle intervals (us).
 */
struct teo_cpu {
	s64 time_span_us;
	int last_state_idx;
	s64 sleep_length_us;
	struct teo_bin state_bins[CPUIDLE_STATE_MAX];
	unsigned int total;
	int next_recent_idx;
	unsigned int recent_intervals[INTERVALS];
};

static DEFINE_PER_CPU(struct teo_cpu, teo_cpus);

/**
 * teo_update - Update CPU metrics after wakeup.
 * @drv: cpuidle driver containing state data.
 * @dev: Target CPU.
 */
static void teo_update(struct cpuidle_driver *drv, struct cpuidle_device *dev)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	int i, idx_hit = -1, idx_timer = -1;
	u64 measured_us;

	if (cpu_data->time_span_us >= cpu_data->sleep_length_us) {
		/*
		 * One of the safety nets has triggered or the wakeup was close
		 * enough to the closest timer event expected at selection time
		 * to be classified as a timer event.
		 */
		measured_us = U64_MAX;
	} else {
		u64 lat_us = drv->states[cpu_data->last_state_idx].exit_latency;

		/*
		 * The computations below are to determine whether or not the
		 * (saved) time till the next timer event and the measured idle
		 * duration fall into the same "bin", so use last_residency for
		 * that instead of time_span_us which includes the cpuidle
		 * overhead.
		 */
		measured_us = cpuidle_get_last_residency(dev);
		/*
		 * The delay between the wakeup and the first instruction
		 * executed by the CPU is not likely to be worst-case every
		 * time, so take 1/2 of the exit latency as a very rough
		 * approximation of the average of it.
		 */
		if (measured_us >= lat_us)
			measured_us -= lat_us / 2;
		else
			measured_us /= 2;
	}

	cpu_data->total = 0;

	/*
	 * Decay the "hits" and "intercepts" metrics for all of the bins and
	 * find the bins that the sleep length and the measured idle duration
	 * fall into.
	 */
	for (i = 0; i < drv->state_count; i++) {
		unsigned int bin_residency = drv->states[i].target_residency;
		struct teo_bin *bin = &cpu_data->state_bins[i];

		bin->hits -= bin->hits >> DECAY_SHIFT;
		bin->intercepts -= bin->intercepts >> DECAY_SHIFT;
		cpu_data->total += bin->hits + bin->intercepts;

		if (bin_residency <= cpu_data->sleep_length_us) {
			idx_timer = i;
			if (bin_residency <= measured_us)
				idx_hit = i;
		}
	}

	/*
	 * If the measured idle duration falls into the same bin as the sleep
	 * length, this is a "hit", so update the "hits" metric for that bin.
	 * Otherwise, update the "intercepts" metric for the bin fallen into by
	 * the measured idle duration.
	 */
	if (idx_hit >= 0) {
		if (idx_hit == idx_timer) {
			cpu_data->state_bins[idx_hit].hits += PULSE;
		} else {
			cpu_data->state_bins[idx_hit].intercepts += PULSE;
			cpu_data->recent_intervals[cpu_data->next_recent_idx] =
				min_t(u64, measured_us, UINT_MAX);
			if (++cpu_data->next_recent_idx >= INTERVALS)
				cpu_data->next_recent_idx = 0;
		}
		cpu_data->total += PULSE;
	}
}

static bool teo_time_ok(u64 interval_us)
{
	return !tick_nohz_tick_stopped() || interval_us >= TICK_USEC;
}

/**
 * teo_select - Selects the next idle state to enter.
 * @drv: cpuidle driver containing state data.
 * @dev: Target CPU.
 * @stop_tick: Indication on whether or not to stop the scheduler tick.
 */
static int teo_select(struct cpuidle_driver *drv, struct cpuidle_device *dev,
		      bool *stop_tick)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	int latency_req = cpuidle_governor_latency_req(dev->cpu);
	ktime_t delta_tick = TICK_NSEC / 2;
	unsigned int tick_intercept_sum = 0;
	unsigned int idx_intercept_sum = 0;
	unsigned int intercept_sum = 0;
	unsigned int idx_hit_sum = 0;
	unsigned int hit_sum = 0;
	int constraint_idx = 0;
	int idx0 = 0, idx = -1;
	s64 duration_us;
	int i;

	if (cpu_data->last_state_idx >= 0) {
		teo_update(drv, dev);
		cpu_data->last_state_idx = -1;
	}

	cpu_data->time_span_us = local_clock() / NSEC_PER_USEC;

	/*
	 * Set the expected sleep length to infinity in case of an early
	 * return.
	 */
	cpu_data->sleep_length_us = S64_MAX;

	/* Check if there is any choice in the first place. */
	if (drv->state_count < 2) {
		idx = 0;
		goto end;
	}

	if (!dev->states_usage[0].disable && !drv->states[0].disabled)
		idx = 0;

	/* Compute the time till the closest timer event. */
	duration_us = ktime_to_us(tick_nohz_get_sleep_length(&delta_tick));
	cpu_data->sleep_length_us = duration_us;
	mtk_cpuidle_set_next_timer_us(duration_us > 0 ?
		(unsigned int)min_t(s64, duration_us, UINT_MAX) : 0);

	/*
	 * Find the deepest idle state whose target residency does not exceed
	 * the current sleep length and whose exit latency is within the PM QoS
	 * latency constraint.
	 */
	for (i = 0; i < drv->state_count; i++) {
		struct cpuidle_state *s = &drv->states[i];

		if (s->disabled || dev->states_usage[i].disable) {
			/*
			 * If the "early" state is disabled, its metrics are
			 * accounted for in the sums for shallower states.
			 */
			if (idx < 0 && idx0 == i)
				idx0 = i + 1;

			continue;
		}

		if (idx < 0)
			idx = i; /* first enabled state */

		if (s->target_residency > duration_us)
			break;

		if (s->exit_latency > latency_req)
			break;

		idx = i;
		constraint_idx = i;

		if (s->target_residency < TICK_USEC)
			tick_intercept_sum += cpu_data->state_bins[i].intercepts;
	}

	/*
	 * Avoid unnecessary overhead when only one state is available or
	 * the deepest candidate is already the shallowest enabled state.
	 */
	if (idx <= idx0)
		goto end;

	/*
	 * Accumulate the "hits" and "intercepts" metrics for states shallower
	 * than the candidate state (idx) and the "hits" for states >= idx.
	 */
	for (i = 0; i < drv->state_count; i++) {
		struct teo_bin *bin = &cpu_data->state_bins[i];

		if (i < idx) {
			intercept_sum += bin->intercepts;
			idx_intercept_sum += bin->intercepts;
			idx_hit_sum += bin->hits;
		} else {
			hit_sum += bin->hits;
		}
	}

	/*
	 * If the sum of the intercepts metric for all of the idle states
	 * shallower than the current candidate one (idx) is greater than the
	 * sum of the intercepts and hits metrics for the candidate state and
	 * all of the deeper states a shallower idle state is likely to be a
	 * better choice.
	 *
	 * During active gaming / 120Hz rendering, non-timer wakeups (GPU Mali,
	 * Touch SPI, VSYNC, IPI) push intercept_sum above hit_sum, keeping
	 * the CPU in shallow low-latency WFI (1 us) to prevent micro-stutter.
	 */
	if (2 * idx_intercept_sum > cpu_data->total - idx_hit_sum) {
		int first_suitable_idx = idx;

		/*
		 * Look for the deepest idle state whose target residency had
		 * not been exceeded by the majority of the recent non-timer
		 * wakeups.
		 */
		for (i = idx - 1; i >= idx0; i--) {
			struct cpuidle_state *s = &drv->states[i];

			if (s->disabled || dev->states_usage[i].disable)
				continue;

			first_suitable_idx = i;
			intercept_sum -= cpu_data->state_bins[i].intercepts;

			if (2 * intercept_sum <= idx_intercept_sum) {
				/*
				 * Use the current state unless it is too
				 * shallow or disabled, in which case take the
				 * first enabled state that is deep enough.
				 */
				if (teo_time_ok(s->target_residency)) {
					idx = i;
					break;
				}
			}
		}

		if (idx == constraint_idx && first_suitable_idx < idx) {
			/*
			 * If the loop above did not select a shallower state
			 * because the tick is stopped and shallow target
			 * residencies are below TICK_USEC, check if a majority
			 * of recent non-timer wakeups were very short anyway.
			 */
			unsigned int avg_us = 0;
			int j, count = 0;

			for (j = 0; j < INTERVALS; j++) {
				if (cpu_data->recent_intervals[j] <
				    drv->states[idx].target_residency) {
					avg_us += cpu_data->recent_intervals[j];
					count++;
				}
			}
			if (count > INTERVALS / 2) {
				avg_us /= count;
				for (i = idx - 1; i >= idx0; i--) {
					if (drv->states[i].disabled ||
					    dev->states_usage[i].disable)
						continue;
					if (drv->states[i].target_residency <= avg_us) {
						idx = i;
						break;
					}
				}
			}
		}
	}

	/*
	 * Don't stop the tick if the selected state is a polling one or if the
	 * expected idle duration is shorter than the tick period length.
	 */
	if (((drv->states[idx].flags & CPUIDLE_FLAG_POLLING) ||
	     drv->states[idx].target_residency < TICK_USEC) &&
	    !tick_nohz_tick_stopped()) {
		unsigned int delta_tick_us = ktime_to_us(delta_tick);

		/*
		 * Keep the tick running if shallow intercepts dominate or
		 * if the candidate state is shallower than one tick period.
		 */
		if (2 * tick_intercept_sum > cpu_data->total ||
		    duration_us < TICK_USEC ||
		    drv->states[idx].target_residency < TICK_USEC) {
			*stop_tick = false;

			/*
			 * Make sure the selected state's target residency fits
			 * within the time till the next tick.
			 */
			if (idx > idx0 &&
			    drv->states[idx].target_residency > delta_tick_us) {
				for (i = idx - 1; i >= idx0; i--) {
					if (drv->states[i].disabled ||
					    dev->states_usage[i].disable)
						continue;
					idx = i;
					if (drv->states[i].target_residency <=
					    delta_tick_us)
						break;
				}
			}
		}
	}

end:
	if (idx < 0)
		idx = 0;

	return idx;
}

/**
 * teo_reflect - Note that governor data for the CPU need to be updated.
 * @dev: Target CPU.
 * @state: Entered state.
 */
static void teo_reflect(struct cpuidle_device *dev, int state)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);

	cpu_data->last_state_idx = state;
	/*
	 * Evaluate the time span between idle state selection and the return
	 * from the idle state (in microseconds).
	 */
	cpu_data->time_span_us =
		(local_clock() / NSEC_PER_USEC) - cpu_data->time_span_us;
}

/**
 * teo_enable_device - Initialize the governor's data for the target CPU.
 * @drv: cpuidle driver (not used).
 * @dev: Target CPU.
 */
static int teo_enable_device(struct cpuidle_driver *drv,
			     struct cpuidle_device *dev)
{
	struct teo_cpu *cpu_data = per_cpu_ptr(&teo_cpus, dev->cpu);
	unsigned long max_res = drv->state_count > 0 ?
		drv->states[drv->state_count - 1].target_residency : 0;
	int i;

	memset(cpu_data, 0, sizeof(*cpu_data));
	cpu_data->last_state_idx = -1;
	for (i = 0; i < INTERVALS; i++)
		cpu_data->recent_intervals[i] = max_res;

	return 0;
}

static struct cpuidle_governor teo_governor = {
	.name =		"teo",
	.rating =	105,	/* Higher than mtk_menu (100) and menu (20) */
	.enable =	teo_enable_device,
	.select =	teo_select,
	.reflect =	teo_reflect,
};

static int __init teo_governor_init(void)
{
	return cpuidle_register_governor(&teo_governor);
}

postcore_initcall(teo_governor_init);
