// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * Wave6 series multi-standard codec IP - per-core utilization accounting
 *
 * Copyright (C) 2026 CHIPS&MEDIA INC
 */

#include <linux/cleanup.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/spinlock.h>
#include "wave6-vpu.h"

void wave6_vpu_util_init(struct vpu_device *dev)
{
	struct wave6_core_util *util = &dev->util;

	spin_lock_init(&util->lock);
}

void wave6_vpu_util_account(struct vpu_device *dev,
			    const struct report_cycle *cycle,
			    u32 cycle_per_tick,
			    u32 inst_id, u32 frame_size, u32 average_qp)
{
	struct wave6_core_util *util = &dev->util;
	u32 window_ms = wave6_vpu_util_window_ms();
	u64 window_ns = (u64)window_ms * NSEC_PER_MSEC;
	u32 frame_ticks, proc_ticks, eff_frame_ticks, eff_proc_ticks;
	u32 frame_start, proc_start;
	u64 frame_ns = 0, proc_ns = 0;
	struct wave6_util_event *ev;
	unsigned long clk_rate;
	bool degraded = false;
	bool overlapped = false;
	u64 now_ns;
	u32 idx;

	if (!cycle->vpu_e || !cycle->vpu_s)
		return;

	if ((s32)(cycle->vpu_e - cycle->vpu_s) < 0)
		goto drop;

	frame_ticks = cycle->vpu_e - cycle->vpu_s;
	proc_ticks = cycle->proc_e - cycle->proc_s;
	if (proc_ticks > frame_ticks)
		degraded = true;

	clk_rate = wave6_vpu_get_clk_rate(dev);
	if (!clk_rate) {
		degraded = true;
	} else {
		u64 raw_ns = mul_u64_u64_div_u64((u64)frame_ticks * cycle_per_tick,
						 NSEC_PER_SEC, clk_rate);

		if (raw_ns > min_t(u64, NSEC_PER_SEC, window_ns))
			goto drop;
	}

	now_ns = ktime_to_ns(ktime_get_raw());

	scoped_guard(spinlock, &util->lock) {
		frame_start = cycle->vpu_s;
		proc_start = cycle->proc_s;
		if (util->has_prev) {
			if ((s32)(frame_start - util->prev_frame_end) < 0) {
				frame_start = util->prev_frame_end;
				overlapped = true;
			}
			if ((s32)(proc_start - util->prev_proc_end) < 0)
				proc_start = util->prev_proc_end;
		}
		eff_frame_ticks = ((s32)(cycle->vpu_e - frame_start) > 0) ?
				  (cycle->vpu_e - frame_start) : 0;
		eff_proc_ticks = ((s32)(cycle->proc_e - proc_start) > 0) ?
				 (cycle->proc_e - proc_start) : 0;
		if (eff_proc_ticks > eff_frame_ticks)
			eff_proc_ticks = eff_frame_ticks;

		util->prev_frame_end = cycle->vpu_e;
		util->prev_proc_end = cycle->proc_e;
		util->has_prev = true;

		if (clk_rate) {
			frame_ns = mul_u64_u64_div_u64((u64)eff_frame_ticks * cycle_per_tick,
						       NSEC_PER_SEC, clk_rate);
			proc_ns = mul_u64_u64_div_u64((u64)eff_proc_ticks * cycle_per_tick,
						      NSEC_PER_SEC, clk_rate);
		}

		idx = util->head & (WAVE6_UTIL_EVENTS - 1);
		util->head++;
		ev = &util->events[idx];
		ev->ts = now_ns;
		ev->frame_busy_ns = frame_ns;
		ev->proc_busy_ns = proc_ns;
		ev->frame_size = frame_size;
		ev->average_qp = average_qp;
		ev->inst_id = inst_id;

		util->total_frame_busy_ns += frame_ns;
		util->total_proc_busy_ns += proc_ns;
		util->total_cmds++;
		if (degraded)
			util->dropped++;
		if (overlapped)
			util->overlaps++;
	}
	return;

drop:
	scoped_guard(spinlock, &util->lock)
		util->dropped++;
}

void wave6_vpu_util_reset_cursor(struct vpu_device *dev)
{
	struct wave6_core_util *util = &dev->util;

	guard(spinlock)(&util->lock);
	util->has_prev = false;
	util->prev_frame_end = 0;
	util->prev_proc_end = 0;
}

void wave6_vpu_util_inst_max(struct vpu_device *dev, u32 inst_id,
			     u64 *max_frame_ns, u64 *max_proc_ns)
{
	struct wave6_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)wave6_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 mf = 0, mp = 0;
	u64 avail, start, i;

	guard(spinlock)(&util->lock);

	avail = min_t(u64, util->total_cmds, WAVE6_UTIL_EVENTS);
	start = util->head - avail;

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (WAVE6_UTIL_EVENTS - 1);
		struct wave6_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;
		if (ev->inst_id != inst_id)
			continue;
		if (ev->frame_busy_ns > mf)
			mf = ev->frame_busy_ns;
		if (ev->proc_busy_ns > mp)
			mp = ev->proc_busy_ns;
	}

	if (max_frame_ns)
		*max_frame_ns = mf;
	if (max_proc_ns)
		*max_proc_ns = mp;
}

void wave6_vpu_util_get(struct vpu_device *dev, struct wave6_util_snapshot *out)
{
	struct wave6_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)wave6_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 first_ts = 0, last_ts = 0, busy_frame = 0, busy_proc = 0;
	u64 nr_valid = 0, oldest_frame = 0, oldest_proc = 0;
	u64 max_frame = 0, max_proc = 0;
	u64 avail, start, i;

	memset(out, 0, sizeof(*out));
	out->now_ns = now_ns;
	out->window_ms = wave6_vpu_util_window_ms();

	guard(spinlock)(&util->lock);

	out->total_cmds = util->total_cmds;
	out->dropped = util->dropped;
	out->overlaps = util->overlaps;

	avail = min_t(u64, util->total_cmds, WAVE6_UTIL_EVENTS);
	start = util->head - avail;

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (WAVE6_UTIL_EVENTS - 1);
		struct wave6_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;

		if (!nr_valid) {
			first_ts = ev->ts;
			oldest_frame = ev->frame_busy_ns;
			oldest_proc = ev->proc_busy_ns;
		}
		last_ts = ev->ts;
		busy_frame += ev->frame_busy_ns;
		busy_proc += ev->proc_busy_ns;
		if (ev->frame_busy_ns > max_frame)
			max_frame = ev->frame_busy_ns;
		if (ev->proc_busy_ns > max_proc)
			max_proc = ev->proc_busy_ns;
		nr_valid++;
	}

	if (nr_valid >= 2) {
		out->win_frames = nr_valid;
		out->win_frame_busy_ns = busy_frame - oldest_frame;
		out->win_proc_busy_ns = busy_proc - oldest_proc;
		out->max_frame_busy_ns = max_frame;
		out->max_proc_busy_ns = max_proc;
		out->span_ns = last_ts - first_ts;
	}

	if (out->span_ns) {
		out->frame_permille =
			min_t(u64, div64_u64(out->win_frame_busy_ns * 1000,
					     out->span_ns), 1000);
		out->proc_permille =
			min_t(u64, div64_u64(out->win_proc_busy_ns * 1000,
					     out->span_ns), 1000);
	}

	if (avail) {
		u64 n = min_t(u64, avail, WAVE6_UTIL_RECENT);

		for (i = 0; i < n; i++) {
			u32 idx = (util->head - 1 - i) & (WAVE6_UTIL_EVENTS - 1);
			struct wave6_util_event *ev = &util->events[idx];
			struct wave6_util_frame *f = &out->recent[i];

			f->ts = ev->ts;
			f->frame_busy_ns = ev->frame_busy_ns;
			f->proc_busy_ns = ev->proc_busy_ns;
			f->frame_size = ev->frame_size;
			f->average_qp = ev->average_qp;
			f->inst_id = ev->inst_id;
		}
		out->nr_recent = n;
	}
}
