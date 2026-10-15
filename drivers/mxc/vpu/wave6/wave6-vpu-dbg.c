// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * Wave6 series multi-standard codec IP - debug interface
 *
 * Copyright (C) 2025 CHIPS&MEDIA INC
 */

#include <linux/types.h>
#include <linux/debugfs.h>
#include <linux/math64.h>
#include "wave6-vpu.h"
#include "wave6-vpu-dbg.h"

static const char *wave6_enc_profile_to_str(enum codec_std std, u32 profile)
{
	if (std == W_AVC_ENC) {
		switch (profile) {
		case H264_PROFILE_BP:
			return "baseline";
		case H264_PROFILE_MP:
			return "main";
		case H264_PROFILE_EXTENDED:
			return "extended";
		case H264_PROFILE_HP:
			return "high";
		default:
			return "unknown";
		}
	}

	switch (profile) {
	case HEVC_PROFILE_MAIN:
		return "main";
	case HEVC_PROFILE_MAIN10:
		return "main10";
	case HEVC_PROFILE_STILLPICTURE:
		return "still_picture";
	default:
		return "unknown";
	}
}

static void wave6_enc_level_to_str(enum codec_std std, u32 level, char *buf, size_t size)
{
	u32 idc = (std == W_AVC_ENC) ? level : level / 3;

	if (idc == 9)
		scnprintf(buf, size, "1b");
	else
		scnprintf(buf, size, "%u.%u", idc / 10, idc % 10);
}

static const char *wave6_enc_tier_to_str(u32 tier)
{
	return tier ? "high" : "main";
}

static const char *wave6_enc_rc_mode_to_str(u32 mode)
{
	switch (mode) {
	case V4L2_MPEG_VIDEO_BITRATE_MODE_VBR:
		return "vbr";
	case V4L2_MPEG_VIDEO_BITRATE_MODE_CBR:
		return "cbr";
	case V4L2_MPEG_VIDEO_BITRATE_MODE_CQ:
		return "cq";
	default:
		return "unknown";
	}
}

static const char *wave6_enc_refresh_type_to_str(u32 type)
{
	switch (type) {
	case DEC_REFRESH_TYPE_NON_IRAP:
		return "non_irap";
	case DEC_REFRESH_TYPE_IDR:
		return "idr";
	default:
		return "unknown";
	}
}

static const char *wave6_enc_intra_refresh_to_str(u32 mode)
{
	switch (mode) {
	case INTRA_REFRESH_NONE:
		return "none";
	case INTRA_REFRESH_ROW:
		return "row";
	case INTRA_REFRESH_COLUMN:
		return "column";
	default:
		return "unknown";
	}
}

static const char *wave6_h264_profile_to_str(u32 profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
		return "baseline";
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		return "constrained_baseline";
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return "main";
	case V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED:
		return "extended";
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		return "high";
	default:
		return "unknown";
	}
}

static const char *wave6_h264_level_to_str(u32 level)
{
	static const char * const names[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_0] = "1.0",
		[V4L2_MPEG_VIDEO_H264_LEVEL_1B]  = "1b",
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = "1.1",
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_2] = "1.2",
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = "1.3",
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_0] = "2.0",
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_1] = "2.1",
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_2] = "2.2",
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = "3.0",
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = "3.1",
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = "3.2",
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = "4.0",
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = "4.1",
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = "4.2",
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_0] = "5.0",
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_1] = "5.1",
		[V4L2_MPEG_VIDEO_H264_LEVEL_5_2] = "5.2",
	};

	if (level < ARRAY_SIZE(names) && names[level])
		return names[level];

	return "unknown";
}

static const char *wave6_hevc_profile_to_str(u32 profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN:
		return "main";
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE:
		return "main_still_picture";
	case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10:
		return "main10";
	default:
		return "unknown";
	}
}

static const char *wave6_hevc_level_to_str(u32 level)
{
	static const char * const names[] = {
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_1]   = "1.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_2]   = "2.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_2_1] = "2.1",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_3]   = "3.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1] = "3.1",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_4]   = "4.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1] = "4.1",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_5]   = "5.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1] = "5.1",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_5_2] = "5.2",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_6]   = "6.0",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_6_1] = "6.1",
		[V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2] = "6.2",
	};

	if (level < ARRAY_SIZE(names) && names[level])
		return names[level];

	return "unknown";
}

static const char *wave6_h264_deblock_to_str(u32 mode)
{
	switch (mode) {
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED:
		return "enabled";
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED:
		return "disabled";
	case V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY:
		return "disabled_at_slice_boundary";
	default:
		return "unknown";
	}
}

static const char *wave6_hevc_deblock_to_str(u32 mode)
{
	switch (mode) {
	case V4L2_MPEG_VIDEO_HEVC_LOOP_FILTER_MODE_DISABLED:
		return "disabled";
	case V4L2_MPEG_VIDEO_HEVC_LOOP_FILTER_MODE_ENABLED:
		return "enabled";
	case V4L2_MPEG_VIDEO_HEVC_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY:
		return "disabled_at_slice_boundary";
	default:
		return "unknown";
	}
}

static const char *wave6_hevc_refresh_type_to_str(u32 type)
{
	switch (type) {
	case V4L2_MPEG_VIDEO_HEVC_REFRESH_NONE:
		return "none";
	case V4L2_MPEG_VIDEO_HEVC_REFRESH_CRA:
		return "cra";
	case V4L2_MPEG_VIDEO_HEVC_REFRESH_IDR:
		return "idr";
	default:
		return "unknown";
	}
}

static void wave6_vpu_dbg_usage(struct seq_file *s, struct vpu_instance *inst)
{
	struct wave6_util_snapshot util;

	wave6_vpu_util_get(inst->dev, &util);

	seq_printf(s, "vpu usage [%s] window %u ms\n",
		   dev_name(inst->dev->dev), util.window_ms);
	seq_printf(s, "  vpu: %u.%u %%   vpu engine: %u.%u %%\n",
		   util.frame_permille / 10, util.frame_permille % 10,
		   util.proc_permille / 10, util.proc_permille % 10);
	seq_printf(s, "  max frame time %llu us, max engine time %llu us\n",
		   div64_u64(util.max_frame_busy_ns, NSEC_PER_USEC),
		   div64_u64(util.max_proc_busy_ns, NSEC_PER_USEC));
	seq_printf(s, "  window frames %u, span %llu ms, cmds %llu, dropped %llu, overlaps %llu\n",
		   util.win_frames, div64_u64(util.span_ns, NSEC_PER_MSEC),
		   util.total_cmds, util.dropped, util.overlaps);

	if (!util.nr_recent)
		return;

	seq_puts(s, "  recent frames (newest first):\n");
	seq_printf(s, "    %11s %4s %9s %9s %8s %4s\n",
		   "ms_ago", "inst", "frame_us", "proc_us", "size", "qp");

	for (u32 i = 0; i < util.nr_recent; i++) {
		struct wave6_util_frame *f = &util.recent[i];
		u64 ago_us = div64_u64(util.now_ns - f->ts, NSEC_PER_USEC);
		char ago[16];

		scnprintf(ago, sizeof(ago), "-%llu.%03u",
			  ago_us / 1000, (u32)(ago_us % 1000));

		seq_printf(s, "    %11s %4u %9llu %9llu %8u %4u\n",
			   ago, f->inst_id,
			   div64_u64(f->frame_busy_ns, NSEC_PER_USEC),
			   div64_u64(f->proc_busy_ns, NSEC_PER_USEC),
			   f->frame_size, f->average_qp);
	}
}

static int wave6_vpu_dbg_instance(struct seq_file *s, void *data)
{
	struct vpu_instance *inst = s->private;
	struct vpu_performance_info *perf = &inst->performance;
	struct vb2_queue *vq;
	u64 inst_max_frame = 0;
	char str[128];
	int num;
	s64 tmp;
	s64 fps;

	if (!inst->v4l2_fh.m2m_ctx)
		return 0;

	num = scnprintf(str, sizeof(str), "[%s]\n",
			inst->type == VPU_INST_TYPE_DEC ? "Decoder" : "Encoder");
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str), "%s : product 0x%x, fw_ver %d.%d.%d(r%d), hw_ver 0x%x\n",
			dev_name(inst->dev->dev), inst->dev->product_code,
			(inst->dev->fw_version >> 24) & 0xFF,
			(inst->dev->fw_version >> 16) & 0xFF,
			(inst->dev->fw_version >> 0) & 0xFFFF,
			inst->dev->fw_revision, inst->dev->hw_version);
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str), "state = %s\n",
			wave6_vpu_instance_state_name(inst->state));
	if (seq_write(s, str, num))
		return 0;

	vq = v4l2_m2m_get_src_vq(inst->v4l2_fh.m2m_ctx);
	num = scnprintf(str, sizeof(str),
			"output (%2d, %2d): fmt = %c%c%c%c %d x %d, %d;\n",
			vb2_is_streaming(vq),
			vb2_get_num_buffers(vq),
			inst->src_fmt.pixelformat,
			inst->src_fmt.pixelformat >> 8,
			inst->src_fmt.pixelformat >> 16,
			inst->src_fmt.pixelformat >> 24,
			inst->src_fmt.width,
			inst->src_fmt.height,
			vq->last_buffer_dequeued);
	if (seq_write(s, str, num))
		return 0;

	vq = v4l2_m2m_get_dst_vq(inst->v4l2_fh.m2m_ctx);
	num = scnprintf(str, sizeof(str),
			"capture(%2d, %2d): fmt = %c%c%c%c %d x %d, %d;\n",
			vb2_is_streaming(vq),
			vb2_get_num_buffers(vq),
			inst->dst_fmt.pixelformat,
			inst->dst_fmt.pixelformat >> 8,
			inst->dst_fmt.pixelformat >> 16,
			inst->dst_fmt.pixelformat >> 24,
			inst->dst_fmt.width,
			inst->dst_fmt.height,
			vq->last_buffer_dequeued);
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str),
			"capture queued %d, consumed %d, used %d\n",
			v4l2_m2m_num_dst_bufs_ready(inst->v4l2_fh.m2m_ctx),
			wave6_vpu_get_consumed_fb_num(inst),
			wave6_vpu_get_used_fb_num(inst));
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str),
			"fbc(allocated/registered) : %d, %d\n",
			inst->allocated_fb_num,
			inst->registered_fb_num);
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str), "crop: (%d, %d) %d x %d\n",
			inst->crop.left,
			inst->crop.top,
			inst->crop.width,
			inst->crop.height);
	if (seq_write(s, str, num))
		return 0;

	if (inst->scaler_info.enable) {
		num = scnprintf(str, sizeof(str), "scale: %d x %d\n",
				inst->scaler_info.width, inst->scaler_info.height);
		if (seq_write(s, str, num))
			return 0;
	}

	num = scnprintf(str, sizeof(str),
			"queued src %d, dst %d, process %d, sequence %d, error %d, drain %d:%d\n",
			inst->queued_src_buf_num,
			inst->queued_dst_buf_num,
			inst->processed_buf_num,
			inst->sequence,
			inst->error_buf_num,
			inst->v4l2_fh.m2m_ctx->out_q_ctx.buffered,
			inst->eos);
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str), "fps");
	if (seq_write(s, str, num))
		return 0;
	tmp = MSEC_PER_SEC * inst->processed_buf_num;
	if (perf->ts_last > perf->ts_first + NSEC_PER_MSEC) {
		fps = DIV_ROUND_CLOSEST(tmp, (perf->ts_last - perf->ts_first) / NSEC_PER_MSEC);
		num = scnprintf(str, sizeof(str), " actual: %lld;", fps);
		if (seq_write(s, str, num))
			return 0;
	}
	if (perf->total_sw_time) {
		fps = DIV_ROUND_CLOSEST(tmp, perf->total_sw_time / NSEC_PER_MSEC);
		num = scnprintf(str, sizeof(str), " sw: %lld;", fps);
		if (seq_write(s, str, num))
			return 0;
	}
	if (perf->total_hw_time) {
		fps = DIV_ROUND_CLOSEST(tmp, perf->total_hw_time / NSEC_PER_MSEC);
		num = scnprintf(str, sizeof(str), " hw: %lld", fps);
		if (seq_write(s, str, num))
			return 0;
	}
	num = scnprintf(str, sizeof(str), "\n");
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str),
			"latency(ms) first: %llu.%06llu, max %llu.%06llu, setup %llu.%06llu\n",
			perf->latency_first / NSEC_PER_MSEC,
			perf->latency_first % NSEC_PER_MSEC,
			perf->latency_max / NSEC_PER_MSEC,
			perf->latency_max % NSEC_PER_MSEC,
			(perf->ts_first - perf->ts_start) / NSEC_PER_MSEC,
			(perf->ts_first - perf->ts_start) % NSEC_PER_MSEC);
	if (seq_write(s, str, num))
		return 0;

	num = scnprintf(str, sizeof(str),
			"process frame time(ms) min: %llu.%06llu, max %llu.%06llu\n",
			perf->min_process_time / NSEC_PER_MSEC,
			perf->min_process_time % NSEC_PER_MSEC,
			perf->max_process_time / NSEC_PER_MSEC,
			perf->max_process_time % NSEC_PER_MSEC);
	if (seq_write(s, str, num))
		return 0;

	wave6_vpu_util_inst_max(inst->dev, inst->id, &inst_max_frame, NULL);
	num = scnprintf(str, sizeof(str),
			"recent max frame time %llu us\n",
			div64_u64(inst_max_frame, NSEC_PER_USEC));
	if (seq_write(s, str, num))
		return 0;

	if (inst->type != VPU_INST_TYPE_DEC && inst->processed_buf_num) {
		u32 qp_avg = div64_ul(inst->qp_sum, inst->processed_buf_num);

		num = scnprintf(str, sizeof(str), "avg_qp avg: %u, min: %u, max: %u\n",
				qp_avg, inst->qp_min, inst->qp_max);
		if (seq_write(s, str, num))
			return 0;
	}

	num = scnprintf(str, sizeof(str), "memory usage : %lu\n",
			imx_mur_long_read(inst->recorder));
	if (seq_write(s, str, num))
		return 0;

	if (inst->type == VPU_INST_TYPE_DEC) {
		num = scnprintf(str, sizeof(str), "%s order\n",
				inst->disp_mode == DISP_MODE_DISP_ORDER ? "display" : "decode");
		if (seq_write(s, str, num))
			return 0;
	} else {
		struct enc_controls *ctrls = &inst->enc_ctrls;
		bool is_h264 = (inst->std == W_AVC_ENC);

		if (is_h264)
			seq_printf(s, "profile %s, level %s\n",
				   wave6_h264_profile_to_str(ctrls->h264.profile),
				   wave6_h264_level_to_str(ctrls->h264.level));
		else
			seq_printf(s, "profile %s, level %s\n",
				   wave6_hevc_profile_to_str(ctrls->hevc.profile),
				   wave6_hevc_level_to_str(ctrls->hevc.level));

		seq_printf(s, "framerate %d, gop_size %d\n",
			   inst->frame_rate, ctrls->gop_size);

		seq_printf(s, "bitrate %d kbps", ctrls->bitrate / 1000);
		if (inst->processed_buf_num) {
			u64 avg_frame_bits = div64_ul(inst->total_frame_size * 8,
						      inst->processed_buf_num);
			u64 actual_kbps = avg_frame_bits * inst->frame_rate / 1000;

			seq_printf(s, " (actual %llu kbps)", actual_kbps);
		}
		seq_puts(s, "\n");

		seq_printf(s, "rc: frame_rc %d, mb_rc %d, mode %s\n",
			   ctrls->frame_rc_enable, ctrls->mb_rc_enable,
			   wave6_enc_rc_mode_to_str(ctrls->bitrate_mode));

		if (is_h264)
			seq_printf(s, "qp: i_frame %d, p_frame %d, b_frame %d, min %d, max %d\n",
				   ctrls->h264.i_frame_qp, ctrls->h264.p_frame_qp,
				   ctrls->h264.b_frame_qp, ctrls->h264.min_qp,
				   ctrls->h264.max_qp);
		else
			seq_printf(s, "qp: i_frame %d, p_frame %d, b_frame %d, min %d, max %d\n",
				   ctrls->hevc.i_frame_qp, ctrls->hevc.p_frame_qp,
				   ctrls->hevc.b_frame_qp, ctrls->hevc.min_qp,
				   ctrls->hevc.max_qp);

		if (is_h264) {
			seq_printf(s, "entropy %s, 8x8_transform %d\n",
				   (ctrls->h264.profile >= V4L2_MPEG_VIDEO_H264_PROFILE_MAIN &&
				    ctrls->h264.entropy_mode ==
				    V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC) ?
				   "CABAC" : "CAVLC",
				   ctrls->h264.profile >= V4L2_MPEG_VIDEO_H264_PROFILE_HIGH ?
				   ctrls->h264._8x8_transform : 0);
			seq_printf(s, "constrained_intra_pred %d, chroma_qp_offset %d\n",
				   ctrls->h264.constrained_intra_prediction,
				   ctrls->h264.chroma_qp_index_offset);
			seq_printf(s, "deblock: mode %s",
				   wave6_h264_deblock_to_str(ctrls->h264.loop_filter_mode));
			if (ctrls->h264.loop_filter_mode !=
			    V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED)
				seq_printf(s, ", alpha %d, beta %d",
					   ctrls->h264.loop_filter_alpha,
					   ctrls->h264.loop_filter_beta);
			seq_puts(s, "\n");
		} else {
			seq_printf(s, "loop_filter: mode %s",
				   wave6_hevc_deblock_to_str(ctrls->hevc.loop_filter_mode));
			if (ctrls->hevc.loop_filter_mode !=
			    V4L2_MPEG_VIDEO_HEVC_LOOP_FILTER_MODE_DISABLED)
				seq_printf(s, ", beta_offset_div2 %d, tc_offset_div2 %d",
					   ctrls->hevc.lf_beta_offset_div2,
					   ctrls->hevc.lf_tc_offset_div2);
			seq_puts(s, "\n");
			seq_printf(s, "const_intra_pred %d, strong_smoothing %d, tmv_prediction %d\n",
				   ctrls->hevc.const_intra_pred,
				   ctrls->hevc.strong_smoothing,
				   ctrls->hevc.tmv_prediction);
			seq_printf(s, "refresh: type %s, period %d\n",
				   wave6_hevc_refresh_type_to_str(ctrls->hevc.refresh_type),
				   ctrls->hevc.refresh_period);
		}

		seq_printf(s, "cpb_size %d, frame_skip %d\n",
			   ctrls->h264.cpb_size, ctrls->frame_skip_mode);

		seq_printf(s, "slice: mode %d", ctrls->slice_mode);
		if (ctrls->slice_mode != V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE)
			seq_printf(s, ", max_mb %d", ctrls->slice_max_mb);
		seq_puts(s, "\n");

		seq_printf(s, "intra_refresh: period %d\n", ctrls->intra_refresh_period);
		seq_printf(s, "flip %d, rotate %d\n",
			   ctrls->mirror_direction, ctrls->rot_angle);

		seq_printf(s, "sar: enable %d", ctrls->h264.vui_sar_enable);
		if (ctrls->h264.vui_sar_enable)
			seq_printf(s, ", idc %d, ext %dx%d",
				   ctrls->h264.vui_sar_idc,
				   ctrls->h264.vui_ext_sar_width,
				   ctrls->h264.vui_ext_sar_height);
		seq_puts(s, "\n");

		if (is_h264)
			seq_printf(s, "i_period %d\n", ctrls->h264.i_period);
		seq_printf(s, "prepend_spspps_to_idr %d\n",
			   ctrls->prepend_spspps_to_idr);

		if (inst->codec_info) {
			struct enc_codec_param *param =
				&inst->codec_info->enc_info.open_param.codec_param;
			char level_str[8];

			wave6_enc_level_to_str(inst->std, param->level,
					       level_str, sizeof(level_str));
			seq_puts(s, "firmware open_param:\n");
			seq_printf(s, "  profile %s, level %s, tier %s\n",
				   wave6_enc_profile_to_str(inst->std, param->profile),
				   level_str, wave6_enc_tier_to_str(param->tier));
			seq_printf(s, "  idr_period %d, intra_period %d, cpb_size %d ms\n",
				   param->idr_period, param->intra_period,
				   param->cpb_size);
			seq_printf(s, "  qp %d, i_qp [%d, %d], p_qp [%d, %d], b_qp [%d, %d]\n",
				   param->qp, param->min_qp_i, param->max_qp_i,
				   param->min_qp_p, param->max_qp_p,
				   param->min_qp_b, param->max_qp_b);
			seq_printf(s, "  en_dbk %d, en_sao %d, en_lf_cross_slice %d, tc_offset_div2 %d, beta_offset_div2 %d\n",
				   param->en_dbk, param->en_sao,
				   param->en_lf_cross_slice_boundary,
				   param->tc_offset_div2, param->beta_offset_div2);
			seq_printf(s, "  en_cabac %d, en_transform8x8 %d, cb_qp_offset %d, cr_qp_offset %d\n",
				   param->en_cabac, param->en_transform8x8,
				   param->cb_qp_offset, param->cr_qp_offset);
			seq_printf(s, "  slice: mode %d, arg %d; intra_refresh: mode %s, arg %d\n",
				   param->slice_mode, param->slice_arg,
				   wave6_enc_intra_refresh_to_str(param->intra_refresh_mode),
				   param->intra_refresh_arg);
			seq_printf(s, "  refresh_type %s, vbv_overflow_drop_frame %d, forced_idr_header %d\n",
				   wave6_enc_refresh_type_to_str(param->decoding_refresh_type),
				   param->en_vbv_overflow_drop_frame,
				   param->forced_idr_header);
			seq_printf(s, "  max_intra_pic_bit %d, max_inter_pic_bit %d\n",
				   param->max_intra_pic_bit, param->max_inter_pic_bit);
		}
	}

	wave6_vpu_dbg_usage(s, inst);

	return 0;
}

static int wave6_vpu_dbg_open(struct inode *inode, struct file *filp)
{
	return single_open(filp, wave6_vpu_dbg_instance, inode->i_private);
}

static const struct file_operations wave6_vpu_dbg_fops = {
	.owner = THIS_MODULE,
	.open = wave6_vpu_dbg_open,
	.release = single_release,
	.read = seq_read,
};

int wave6_vpu_create_dbgfs_file(struct vpu_instance *inst)
{
	char name[64];

	if (!inst || !inst->dev || IS_ERR_OR_NULL(inst->dev->debugfs))
		return -EINVAL;

	scnprintf(name, sizeof(name), "instance.%d", inst->id);
	inst->debugfs = debugfs_create_file((const char *)name,
					    VERIFY_OCTAL_PERMISSIONS(0444),
					    inst->dev->debugfs,
					    inst,
					    &wave6_vpu_dbg_fops);

	return 0;
}

void wave6_vpu_remove_dbgfs_file(struct vpu_instance *inst)
{
	if (!inst || !inst->debugfs)
		return;

	debugfs_remove(inst->debugfs);
	inst->debugfs = NULL;
}
