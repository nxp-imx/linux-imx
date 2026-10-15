// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * Coda980 multi-standard codec IP - per-core utilization accounting
 *
 * Copyright (C) 2026 CHIPS&MEDIA INC
 */

#include <linux/cleanup.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/spinlock.h>
#include "coda-vpuapi.h"
#include "coda-vpu.h"

void coda_vpu_util_init(struct vpu_device *dev)
{
	struct coda_core_util *util = &dev->util;

	spin_lock_init(&util->lock);
}

/*
 * Fold one completed encode command into the per-core ring. coda980 reports
 * only BIT_FRAME_CYCLE, with no firmware run/done ticks, so only one metric is
 * meaningful, reported as "vpu engine". v4l2-m2m serializes commands, so busy
 * times never overlap and are simply summed. Runs in the threaded IRQ under
 * dev->hw_lock; coda_vpu_get_clk_rate() may sleep, so resolve it before
 * util->lock.
 */
void coda_vpu_util_account(struct vpu_device *dev, const struct coda_enc_output_info *info,
			   u32 inst_id)
{
	struct coda_core_util *util = &dev->util;
	u32 window_ms = coda_vpu_util_window_ms();
	u64 window_ns = (u64)window_ms * NSEC_PER_MSEC;
	u64 eng_ns = 0;
	struct coda_util_event *ev;
	unsigned long clk_rate;
	bool degraded = false;
	u64 now_ns;
	u32 idx;

	/* No cycle count reported: no real command. */
	if (info->frame_cycle <= 0)
		return;

	clk_rate = coda_vpu_get_clk_rate(dev);
	if (!clk_rate) {
		/* Xen DomU or pre-boot: keep counting commands, ns stays 0. */
		degraded = true;
	} else {
		/* A single frame busier than the whole window is bogus. */
		eng_ns = coda_vpu_cycle_to_ns(dev, (u32)info->frame_cycle);
		if (eng_ns > min_t(u64, NSEC_PER_SEC, window_ns))
			goto drop;
	}

	now_ns = ktime_to_ns(ktime_get_raw());

	scoped_guard(spinlock, &util->lock) {
		idx = util->head & (CODA_UTIL_EVENTS - 1);
		util->head++;
		ev = &util->events[idx];
		ev->ts = now_ns;
		ev->eng_busy_ns = eng_ns;
		ev->frame_size = info->bitstream_buf_size;
		ev->average_qp = info->avg_ctu_qp;
		ev->inst_id = inst_id;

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

void coda_vpu_util_inst_max(struct vpu_device *dev, u32 inst_id, u64 *max_eng_ns)
{
	struct coda_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)coda_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 me = 0;
	u64 avail, start, i;

	guard(spinlock)(&util->lock);

	avail = min_t(u64, util->total_cmds, CODA_UTIL_EVENTS);
	start = util->head - avail;

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (CODA_UTIL_EVENTS - 1);
		struct coda_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;
		if (ev->inst_id != inst_id)
			continue;
		if (ev->eng_busy_ns > me)
			me = ev->eng_busy_ns;
	}

	if (max_eng_ns)
		*max_eng_ns = me;
}

/*
 * Derive the window utilization and recent per-frame detail from the ring.
 * `now` only evicts entries older than the window; the denominator is the span
 * between the oldest and newest survivors, so the value steps at real events
 * rather than on a sliding grid. Takes util->lock for the whole walk.
 */
void coda_vpu_util_get(struct vpu_device *dev, struct coda_util_snapshot *out)
{
	struct coda_core_util *util = &dev->util;
	u64 now_ns = ktime_to_ns(ktime_get_raw());
	u64 window_ns = (u64)coda_vpu_util_window_ms() * NSEC_PER_MSEC;
	u64 first_ts = 0, last_ts = 0, busy_eng = 0;
	u64 nr_valid = 0, oldest_eng = 0;
	u64 max_eng = 0;
	u64 avail, start, i;

	memset(out, 0, sizeof(*out));
	out->now_ns = now_ns;
	out->window_ms = coda_vpu_util_window_ms();

	guard(spinlock)(&util->lock);

	out->total_cmds = util->total_cmds;
	out->dropped = util->dropped;

	avail = min_t(u64, util->total_cmds, CODA_UTIL_EVENTS);
	start = util->head - avail; /* head is monotonic; wraps handled by idx */

	for (i = 0; i < avail; i++) {
		u32 idx = (start + i) & (CODA_UTIL_EVENTS - 1);
		struct coda_util_event *ev = &util->events[idx];

		if (now_ns - ev->ts > window_ns)
			continue;

		if (!nr_valid) {
			first_ts = ev->ts;
			oldest_eng = ev->eng_busy_ns;
		}
		last_ts = ev->ts;
		busy_eng += ev->eng_busy_ns;
		if (ev->eng_busy_ns > max_eng)
			max_eng = ev->eng_busy_ns;
		nr_valid++;
	}

	/* Fencepost: the oldest survivor completed before the span, so drop it. */
	if (nr_valid >= 2) {
		out->win_frames = nr_valid;
		out->win_eng_busy_ns = busy_eng - oldest_eng;
		out->max_eng_busy_ns = max_eng;
		out->span_ns = last_ts - first_ts;
	}

	if (out->span_ns)
		out->eng_permille =
			min_t(u64, div64_u64(out->win_eng_busy_ns * 1000,
					     out->span_ns), 1000);

	/* Copy the newest entries, newest first. */
	if (avail) {
		u64 n = min_t(u64, avail, CODA_UTIL_RECENT);

		for (i = 0; i < n; i++) {
			u32 idx = (util->head - 1 - i) & (CODA_UTIL_EVENTS - 1);
			struct coda_util_event *ev = &util->events[idx];
			struct coda_util_frame *f = &out->recent[i];

			f->ts = ev->ts;
			f->eng_busy_ns = ev->eng_busy_ns;
			f->frame_size = ev->frame_size;
			f->average_qp = ev->average_qp;
			f->inst_id = ev->inst_id;
		}
		out->nr_recent = n;
	}
}
