// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * Wave5 series multi-standard codec IP - per-core utilization accounting
 *
 * Copyright (C) 2026 CHIPS&MEDIA INC
 */

#include <linux/cleanup.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/spinlock.h>
#include "wave5-vpuapi.h"
#include "wave5-vpu.h"

void wave5_vpu_util_init(struct vpu_device *dev)
{
	struct wave5_core_util *util = &dev->util;

	spin_lock_init(&util->lock);
}

static u32 wave5_util_phase_ticks(u32 start, u32 end)
{
	if (!start || !end)
		return 0;
	if ((s32)(end - start) <= 0)
		return 0;
	return end - start;
}

static u32 wave5_util_union_ticks(struct wave5_util_cursor *c, u32 start, u32 end,
				  u64 *overlaps)
{
	if (!start || !end)
		return 0;
	if ((s32)(end - start) <= 0)
		return 0;
	if (!c->has_prev)
		goto out;
	if ((s32)(end - c->prev_end) <= 0) {
		if (overlaps)
			(*overlaps)++;
		return 0;
	}
	if ((s32)(start - c->prev_end) < 0) {
		start = c->prev_end;
		if (overlaps)
			(*overlaps)++;
	}
out:
	c->prev_end = end;
	c->has_prev = true;
	return end - start;
}

void wave5_vpu_util_account(struct vpu_device *dev, const struct dec_output_info *info,
			    u32 cycle_per_tick, u32 inst_id)
{
	struct wave5_core_util *util = &dev->util;
	u32 window_ms = wave5_vpu_util_window_ms();
	u64 window_ns = (u64)window_ms * NSEC_PER_MSEC;
	u32 host_cmd = info->dec_host_cmd_tick;
	u32 decode_end = info->dec_decode_end_tick;
	u32 work_ticks, eng_ticks;
	u32 seek_us = 0, parse_us = 0;
	u64 work_ns = 0, eng_ns = 0;
	u32 frame_size = 0;
	struct wave5_util_event *ev;
	unsigned long clk_rate;
	bool degraded = false;
	u64 now_ns;
	u32 idx;

	if (!host_cmd || !decode_end)
		return;

	if ((s32)(decode_end - host_cmd) < 0)
		goto drop;

	if (info->byte_pos_frame_end >= info->byte_pos_frame_start)
		frame_size = info->byte_pos_frame_end - info->byte_pos_frame_start;

	clk_rate = wave5_vpu_get_clk_rate(dev);
	if (!clk_rate) {
		degraded = true;
	} else {
		u32 span_ticks = decode_end - host_cmd;
		u64 raw_ns = mul_u64_u64_div_u64((u64)span_ticks * cycle_per_tick,
						 NSEC_PER_SEC, clk_rate);

		if (raw_ns > min_t(u64, NSEC_PER_SEC, window_ns))
			goto drop;
	}

	now_ns = ktime_to_ns(ktime_get_raw());

	scoped_guard(spinlock, &util->lock) {
		u32 seek_ticks = wave5_util_phase_ticks(info->dec_seek_start_tick,
							info->dec_seek_end_tick);
		u32 parse_ticks = wave5_util_phase_ticks(info->dec_parse_start_tick,
							 info->dec_parse_end_tick);
		u32 work_start = info->dec_seek_start_tick;

		if (!work_start)
			work_start = info->dec_parse_start_tick;
		if (!work_start)
			work_start = info->dec_decode_start_tick;

		work_ticks = wave5_util_union_ticks(&util->work_cur,
						    work_start, decode_end,
						    &util->overlaps);
		eng_ticks = wave5_util_union_ticks(&util->eng_cur,
						   info->dec_decode_start_tick,
						   info->dec_decode_end_tick,
						   NULL);

		if (clk_rate) {
			work_ns = mul_u64_u64_div_u64((u64)work_ticks * cycle_per_tick,
						      NSEC_PER_SEC, clk_rate);
			eng_ns = mul_u64_u64_div_u64((u64)eng_ticks * cycle_per_tick,
						     NSEC_PER_SEC, clk_rate);
			if (eng_ns > work_ns)
				eng_ns = work_ns;
			seek_us = div64_u64(mul_u64_u64_div_u64((u64)seek_ticks * cycle_per_tick,
								NSEC_PER_SEC, clk_rate),
					    NSEC_PER_USEC);
			parse_us = div64_u64(mul_u64_u64_div_u64((u64)parse_ticks * cycle_per_tick,
								 NSEC_PER_SEC, clk_rate),
					     NSEC_PER_USEC);
		}

		idx = util->head & (WAVE5_UTIL_EVENTS - 1);
		util->head++;
		ev = &util->events[idx];
		ev->ts = now_ns;
		ev->work_busy_ns = work_ns;
		ev->eng_busy_ns = eng_ns;
		ev->seek_us = seek_us;
		ev->parse_us = parse_us;
		ev->frame_size = frame_size;
		ev->inst_id = inst_id;

		util->total_work_busy_ns += work_ns;
		util->total_eng_busy_ns += eng_ns;
		util->total_cmds++;
		if (degraded)
			util->dropped++;
	}
	return;

drop:
	scoped_guard(spinlock, &util->lock)
		util->dropped++;
}

void wave5_vpu_util_reset_cursor(struct vpu_device *dev)
{
	struct wave5_core_util *util = &dev->util;

	guard(spinlock)(&util->lock);
	util->work_cur.has_prev = false;
	util->work_cur.prev_end = 0;
	util->eng_cur.has_prev = false;
	util->eng_cur.prev_end = 0;
}

void wave5_vpu_util_inst_max(struct vpu_device *dev, u32 inst_id,
			     u64 *max_work_ns, u64 *max_eng_ns)
{
	struct wave5_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)wave5_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 mw = 0, me = 0;
	u64 avail, start, i;

	guard(spinlock)(&util->lock);

	avail = min_t(u64, util->total_cmds, WAVE5_UTIL_EVENTS);
	start = util->head - avail;

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (WAVE5_UTIL_EVENTS - 1);
		struct wave5_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;
		if (ev->inst_id != inst_id)
			continue;
		if (ev->work_busy_ns > mw)
			mw = ev->work_busy_ns;
		if (ev->eng_busy_ns > me)
			me = ev->eng_busy_ns;
	}

	if (max_work_ns)
		*max_work_ns = mw;
	if (max_eng_ns)
		*max_eng_ns = me;
}

void wave5_vpu_util_get(struct vpu_device *dev, struct wave5_util_snapshot *out)
{
	struct wave5_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)wave5_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 first_ts = 0, last_ts = 0, busy_work = 0, busy_eng = 0;
	u64 nr_valid = 0, oldest_work = 0, oldest_eng = 0;
	u64 max_work = 0, max_eng = 0;
	u64 avail, start, i;

	memset(out, 0, sizeof(*out));
	out->now_ns = now_ns;
	out->window_ms = wave5_vpu_util_window_ms();

	guard(spinlock)(&util->lock);

	out->total_cmds = util->total_cmds;
	out->dropped = util->dropped;
	out->overlaps = util->overlaps;

	avail = min_t(u64, util->total_cmds, WAVE5_UTIL_EVENTS);
	start = util->head - avail;

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (WAVE5_UTIL_EVENTS - 1);
		struct wave5_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;

		if (!nr_valid) {
			first_ts = ev->ts;
			oldest_work = ev->work_busy_ns;
			oldest_eng = ev->eng_busy_ns;
		}
		last_ts = ev->ts;
		busy_work += ev->work_busy_ns;
		busy_eng += ev->eng_busy_ns;
		if (ev->work_busy_ns > max_work)
			max_work = ev->work_busy_ns;
		if (ev->eng_busy_ns > max_eng)
			max_eng = ev->eng_busy_ns;
		nr_valid++;
	}

	if (nr_valid >= 2) {
		out->win_frames = nr_valid;
		out->win_work_busy_ns = busy_work - oldest_work;
		out->win_eng_busy_ns = busy_eng - oldest_eng;
		out->max_work_busy_ns = max_work;
		out->max_eng_busy_ns = max_eng;
		out->span_ns = last_ts - first_ts;
	}

	if (out->span_ns) {
		out->work_permille =
			min_t(u64, div64_u64(out->win_work_busy_ns * 1000,
					     out->span_ns), 1000);
		out->eng_permille =
			min_t(u64, div64_u64(out->win_eng_busy_ns * 1000,
					     out->span_ns), 1000);
	}

	if (avail) {
		u64 n = min_t(u64, avail, WAVE5_UTIL_RECENT);

		for (i = 0; i < n; i++) {
			u32 idx = (util->head - 1 - i) & (WAVE5_UTIL_EVENTS - 1);
			struct wave5_util_event *ev = &util->events[idx];
			struct wave5_util_frame *f = &out->recent[i];

			f->ts = ev->ts;
			f->work_busy_ns = ev->work_busy_ns;
			f->eng_busy_ns = ev->eng_busy_ns;
			f->seek_us = ev->seek_us;
			f->parse_us = ev->parse_us;
			f->frame_size = ev->frame_size;
			f->inst_id = ev->inst_id;
		}
		out->nr_recent = n;
	}
}
