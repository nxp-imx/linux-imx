// SPDX-License-Identifier: (GPL-2.0 OR BSD-3-Clause)
/*
 * Wave5 series multi-standard codec IP - helper functions
 *
 * Copyright (C) 2026 CHIPS&MEDIA INC
 */

#include <linux/bug.h>
#include <linux/delay.h>
#include "wave5-vpuapi.h"
#include "wave5-regdefine.h"
#include "wave5-hw.h"
#include "wave5-helper.h"

#define DECODE_ALL_TEMPORAL_LAYERS 0
#define DECODE_ALL_SPATIAL_LAYERS 0

int wave5_vpu_flush_instance(struct vpu_instance *inst)
{
	int ret = 0;
	int retry = 0;

	guard(mutex)(&inst->dev->hw_lock);

	do {
		/*
		 * Repeat the FLUSH command until the firmware reports that the
		 * VPU isn't running anymore
		 */
		ret = wave5_vpu_hw_flush_instance(inst);
		if (ret == -EBUSY) {
			if (retry++ >= MAX_FIRMWARE_CALL_RETRY) {
				dev_warn(inst->dev->dev, "Flush of %s instance with id: %d timed out!\n",
					 inst->type == VPU_INST_TYPE_DEC ? "DECODER" : "",
					 inst->id);
				return -ETIMEDOUT;
			}
			/*
			 * Wait for the firmware to finish processing the current decoding command,
			 * especially the virt command.
			 */
			usleep_range(VPU_RETRY_DELAY_US, VPU_RETRY_DELAY_US_MAX);
		} else if (ret < 0) {
			dev_warn(inst->dev->dev, "Flush of %s instance with id: %d fail: %d\n",
				 inst->type == VPU_INST_TYPE_DEC ? "DECODER" : "", inst->id,
				 ret);
			return ret;
		}
	} while (ret != 0);

	return ret;
}

int wave5_vpu_get_version_info(struct device *dev, u32 *revision, unsigned int *product_id)
{
	int ret;
	struct vpu_device *vpu_dev = dev_get_drvdata(dev);

	guard(mutex)(&vpu_dev->hw_lock);

	if (!wave5_vpu_is_init(vpu_dev))
		return -EINVAL;

	if (product_id)
		*product_id = vpu_dev->product;
	ret = wave5_vpu_get_version(vpu_dev, revision);

	return ret;
}

static int wave5_check_dec_open_param(struct vpu_instance *inst, struct dec_open_param *param)
{
	if (!param->bitstream_buffer)
		return 0;

	if (param->bitstream_buffer % 8) {
		dev_err(inst->dev->dev,
			"Bitstream buffer must be aligned to a multiple of 8\n");
		return -EINVAL;
	}

	if (param->bitstream_buffer_size % 1024 ||
	    param->bitstream_buffer_size < MIN_BITSTREAM_BUFFER_SIZE) {
		dev_err(inst->dev->dev,
			"Bitstream buffer size must be aligned to a multiple of 1024 and have a minimum size of %d\n",
			MIN_BITSTREAM_BUFFER_SIZE);
		return -EINVAL;
	}

	return 0;
}

int wave5_vpu_dec_open(struct vpu_instance *inst, struct dec_open_param *open_param)
{
	struct dec_info *p_dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	ret = wave5_check_dec_open_param(inst, open_param);
	if (ret)
		return ret;

	guard(mutex)(&vpu_dev->hw_lock);

	if (!wave5_vpu_is_init(vpu_dev))
		return -ENODEV;

	p_dec_info = &inst->codec_info->dec_info;
	memcpy(&p_dec_info->open_param, open_param, sizeof(struct dec_open_param));

	p_dec_info->reorder_enable = open_param->reorder_enable;
	p_dec_info->temp_id_select_mode = TEMPORAL_ID_MODE_ABSOLUTE;
	p_dec_info->target_temp_id = DECODE_ALL_TEMPORAL_LAYERS;
	p_dec_info->target_spatial_id = DECODE_ALL_SPATIAL_LAYERS;

	ret = wave5_vpu_build_up_dec_param(inst, open_param);
	if (!ret) {
		scoped_guard(spinlock_irqsave, &inst->dev->inst_lock)
			list_add_tail(&inst->list, &inst->dev->instances);
	}

	return ret;
}

static int reset_auxiliary_buffers(struct vpu_instance *inst, unsigned int index)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;

	if (index >= WAVE5_MAX_FBS)
		return 1;

	if (p_dec_info->vb_mv[index].size == 0 && p_dec_info->vb_fbc_y_tbl[index].size == 0 &&
	    p_dec_info->vb_fbc_c_tbl[index].size == 0)
		return 1;

	if (inst->secure_mode) {
		wave5_free_secure_dma_memory(&p_dec_info->vb_mv[index]);
		wave5_free_secure_dma_memory(&p_dec_info->vb_fbc_y_tbl[index]);
		wave5_free_secure_dma_memory(&p_dec_info->vb_fbc_c_tbl[index]);
	} else {
		wave5_vdi_free_dma_memory(&p_dec_info->vb_mv[index]);
		wave5_vdi_free_dma_memory(&p_dec_info->vb_fbc_y_tbl[index]);
		wave5_vdi_free_dma_memory(&p_dec_info->vb_fbc_c_tbl[index]);
	}
	return 0;
}

int wave5_vpu_dec_close(struct vpu_instance *inst, u32 *fail_res)
{
	struct dec_info *p_dec_info;
	int ret;
	int retry = 0;
	struct vpu_device *vpu_dev = inst->dev;

	*fail_res = 0;
	if (!inst->codec_info)
		return -EINVAL;

	guard(mutex)(&vpu_dev->hw_lock);

	p_dec_info = &inst->codec_info->dec_info;

	do {
		ret = wave5_vpu_dec_finish_seq(inst, fail_res);
		if (ret < 0 && *fail_res != WAVE5_SYSERR_VPU_STILL_RUNNING) {
			dev_warn(inst->dev->dev, "dec_finish_seq timed out\n");
			return ret;
		}

		if (*fail_res == WAVE5_SYSERR_VPU_STILL_RUNNING &&
		    retry++ >= MAX_FIRMWARE_CALL_RETRY) {
			return -ETIMEDOUT;
		}
		usleep_range(VPU_RETRY_DELAY_US, VPU_RETRY_DELAY_US_MAX);
	} while (ret != 0);

	dev_dbg(inst->dev->dev, "[%d]: dec_finish_seq complete\n", inst->id);

	scoped_guard(spinlock_irqsave, &inst->dev->inst_lock)
		list_del_init(&inst->list);

	p_dec_info->initial_info_obtained = false;
	wave5_vpu_dec_give_command(inst, DEC_RESET_FRAMEBUF_INFO, NULL);

	return ret;
}

int wave5_vpu_dec_issue_seq_init(struct vpu_instance *inst)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	if (!inst->next_frame)
		return -EINVAL;

	guard(mutex)(&vpu_dev->hw_lock);

	p_dec_info->stream_rd_ptr = wave5_get_plane_dma_addr(&inst->next_frame->vb2_buf, 0);
	p_dec_info->stream_wr_ptr = p_dec_info->stream_rd_ptr +
				    wave5_get_plane_payload(&inst->next_frame->vb2_buf, 0);

	ret = wave5_vpu_dec_init_seq(inst);

	return ret;
}

int wave5_vpu_dec_complete_seq_init(struct vpu_instance *inst, struct dec_initial_info *info)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	guard(mutex)(&vpu_dev->hw_lock);

	ret = wave5_vpu_dec_get_seq_info(inst, info);
	if (!ret)
		p_dec_info->initial_info_obtained = true;

	info->rd_ptr = wave5_dec_get_rd_ptr(inst);
	info->wr_ptr = p_dec_info->stream_wr_ptr;

	p_dec_info->initial_info = *info;

	return ret;
}

int wave5_vpu_dec_allocate_fbc_buffer(struct vpu_instance *inst, int index)
{
	struct frame_buffer *frame;
	struct vpu_buf *vframe;
	int fb_stride = 0, fb_height = 0;
	int luma_size, chroma_size;
	u32 bitdepth;
	int ret;

	if (!inst || !inst->codec_info)
		return -EINVAL;
	if (index >= WAVE5_MAX_FBS)
		return -EINVAL;

	bitdepth  = inst->codec_info->dec_info.initial_info.luma_bitdepth;

	frame = &inst->frame_buf[index];
	vframe = &inst->frame_vbuf[index];

	fb_stride = ALIGN(inst->dst_fmt.width * bitdepth / 8, 32);
	fb_height = ALIGN(inst->dst_fmt.height, 32);
	luma_size = fb_stride * fb_height;
	chroma_size = ALIGN(fb_stride / 2, 16) * fb_height;

	if (vframe->size == (luma_size + chroma_size))
		return 0;

	if (vframe->size)
		wave5_vpu_dec_reset_framebuffer(inst, index);

	vframe->size = luma_size + chroma_size;
	vframe->recorder = inst->recorder;
	vframe->label = "fbc";
	if (inst->secure_mode)
		ret = wave5_allocate_secure_dma_memory(inst->dev->dev, vframe);
	else
		ret = wave5_vdi_allocate_dma_memory(inst->dev->dev, vframe);
	if (ret) {
		dev_dbg(inst->dev->dev,
			"%s: Allocating FBC buf of size %zu, fail: %d\n",
			__func__, vframe->size, ret);
		return ret;
	}

	frame->buf_y = vframe->daddr;
	frame->buf_cb = vframe->daddr + luma_size;
	frame->buf_cr = (dma_addr_t)-1;
	frame->size = vframe->size;
	frame->width = inst->src_fmt.width;
	frame->stride = fb_stride;
	frame->map_type = COMPRESSED_FRAME_MAP;
	frame->update_fb_info = true;

	return 0;
}

int wave5_vpu_dec_allocate_aux_buffer(struct vpu_instance *inst, int index)
{
	struct dec_info *p_dec_info;
	struct dec_initial_info *init_info;
	u32 mv_col_size = 0, fbc_y_tbl_size = 0, fbc_c_tbl_size = 0;
	u32 frame_width, frame_height;
	struct vpu_buf vb_buf;
	size_t size;
	int ret;

	if (!inst || !inst->codec_info)
		return -EINVAL;
	if (index >= WAVE5_MAX_FBS)
		return -EINVAL;

	p_dec_info = &inst->codec_info->dec_info;
	init_info = &p_dec_info->initial_info;

	switch (inst->std) {
	case W_HEVC_DEC:
		mv_col_size = WAVE5_DEC_HEVC_BUF_SIZE(init_info->pic_width,
						      init_info->pic_height);
		break;
	case W_AVC_DEC:
		mv_col_size = WAVE5_DEC_AVC_BUF_SIZE(init_info->pic_width,
						     init_info->pic_height);
		break;
	default:
		return -EINVAL;
	}

	size = ALIGN(ALIGN(mv_col_size, 16), BUFFER_MARGIN) + BUFFER_MARGIN;
	p_dec_info->vb_mv[index].size = size;
	p_dec_info->vb_mv[index].recorder = inst->recorder;
	p_dec_info->vb_mv[index].label = "mv";
	if (inst->secure_mode)
		ret = wave5_allocate_secure_dma_memory(inst->dev->dev, &p_dec_info->vb_mv[index]);
	else
		ret = wave5_vdi_allocate_dma_memory(inst->dev->dev, &p_dec_info->vb_mv[index]);
	if (ret)
		return ret;

	frame_width = init_info->pic_width;
	frame_height = init_info->pic_height;
	fbc_y_tbl_size = ALIGN(WAVE5_FBC_LUMA_TABLE_SIZE(frame_width, frame_height), 16);
	fbc_c_tbl_size = ALIGN(WAVE5_FBC_CHROMA_TABLE_SIZE(frame_width, frame_height), 16);

	size = ALIGN(fbc_y_tbl_size, BUFFER_MARGIN) + BUFFER_MARGIN;
	p_dec_info->vb_fbc_y_tbl[index].size = size;
	p_dec_info->vb_fbc_y_tbl[index].recorder = inst->recorder;
	p_dec_info->vb_fbc_y_tbl[index].label = "y_tbl";
	if (inst->secure_mode)
		ret = wave5_allocate_secure_dma_memory(inst->dev->dev, &p_dec_info->vb_fbc_y_tbl[index]);
	else
		ret = wave5_vdi_allocate_dma_memory(inst->dev->dev, &p_dec_info->vb_fbc_y_tbl[index]);
	if (ret)
		goto free_mv_buffer;

	size = ALIGN(fbc_c_tbl_size, BUFFER_MARGIN) + BUFFER_MARGIN;
	p_dec_info->vb_fbc_c_tbl[index].size = size;
	p_dec_info->vb_fbc_c_tbl[index].recorder = inst->recorder;
	p_dec_info->vb_fbc_c_tbl[index].label = "c_tbl";
	if (inst->secure_mode)
		ret = wave5_allocate_secure_dma_memory(inst->dev->dev, &p_dec_info->vb_fbc_c_tbl[index]);
	else
		ret = wave5_vdi_allocate_dma_memory(inst->dev->dev, &p_dec_info->vb_fbc_c_tbl[index]);
	if (ret)
		goto free_fbc_y_tbl_buffer;

	if (inst->dev->product_code != WAVE515_CODE && !index) {
		vb_buf.size = wave5_vpu_dec_calc_task_buf_size(inst);
		vb_buf.daddr = 0;

		if (vb_buf.size != p_dec_info->vb_task.size) {
			if (inst->secure_mode) {
				wave5_free_secure_dma_memory(&p_dec_info->vb_task);
				vb_buf.recorder = inst->recorder;
				vb_buf.label = "task_buf";
				ret = wave5_allocate_secure_dma_memory(inst->dev->dev, &vb_buf);
			} else {
				wave5_vdi_free_dma_memory(&p_dec_info->vb_task);
				vb_buf.recorder = inst->recorder;
				vb_buf.label = "task_buf";
				ret = wave5_vdi_allocate_dma_memory(inst->dev->dev, &vb_buf);
			}
			if (ret)
				goto free_fbc_c_tbl_buffer;

			p_dec_info->vb_task = vb_buf;
		}
	}

	return 0;

free_fbc_c_tbl_buffer:
	if (inst->secure_mode)
		wave5_free_secure_dma_memory(&p_dec_info->vb_fbc_c_tbl[index]);
	else
		wave5_vdi_free_dma_memory(&p_dec_info->vb_fbc_c_tbl[index]);
free_fbc_y_tbl_buffer:
	if (inst->secure_mode)
		wave5_free_secure_dma_memory(&p_dec_info->vb_fbc_y_tbl[index]);
	else
		wave5_vdi_free_dma_memory(&p_dec_info->vb_fbc_y_tbl[index]);
free_mv_buffer:
	if (inst->secure_mode)
		wave5_free_secure_dma_memory(&p_dec_info->vb_mv[index]);
	else
		wave5_vdi_free_dma_memory(&p_dec_info->vb_mv[index]);
	return ret;
}

void wave5_vpu_dec_fill_linear_frame(struct vpu_instance *inst,
				     struct frame_buffer *frame, struct vb2_buffer *vb)
{
	dma_addr_t buf_addr_y = 0;
	dma_addr_t buf_addr_cb = 0;
	dma_addr_t buf_addr_cr = 0;
	u32 buf_size = 0;
	u32 fb_stride;
	u32 luma_size;
	u32 chroma_size;

	fb_stride = inst->dst_fmt.plane_fmt[0].bytesperline;
	luma_size = fb_stride * inst->dst_fmt.height;
	if (inst->output_format == FORMAT_422 ||
	    inst->output_format == FORMAT_422_P10_16BIT_MSB ||
	    inst->output_format == FORMAT_422_P10_16BIT_LSB ||
	    inst->output_format == FORMAT_422_P10_32BIT_MSB ||
	    inst->output_format == FORMAT_422_P10_32BIT_LSB)
		chroma_size = fb_stride * inst->dst_fmt.height / 2;
	else
		chroma_size = fb_stride * inst->dst_fmt.height / 4;

	if (inst->dst_fmt.num_planes == 1) {
		buf_size = vb2_plane_size(vb, 0);
		buf_addr_y = wave5_get_plane_dma_addr(vb, 0);
		buf_addr_cb = buf_addr_y + luma_size;
		buf_addr_cr = buf_addr_cb + chroma_size;
	} else if (inst->dst_fmt.num_planes == 2) {
		buf_size = vb2_plane_size(vb, 0) + vb2_plane_size(vb, 1);
		buf_addr_y = wave5_get_plane_dma_addr(vb, 0);
		buf_addr_cb = wave5_get_plane_dma_addr(vb, 1);
		buf_addr_cr = buf_addr_cb + chroma_size;
	} else if (inst->dst_fmt.num_planes == 3) {
		buf_size = vb2_plane_size(vb, 0) + vb2_plane_size(vb, 1) + vb2_plane_size(vb, 2);
		buf_addr_y = wave5_get_plane_dma_addr(vb, 0);
		buf_addr_cb = wave5_get_plane_dma_addr(vb, 1);
		buf_addr_cr = wave5_get_plane_dma_addr(vb, 2);
	}

	frame->buf_y = buf_addr_y;
	frame->buf_cb = buf_addr_cb;
	frame->buf_cr = buf_addr_cr;
	frame->size = buf_size;
	frame->width = inst->src_fmt.width;
	frame->stride = fb_stride;
	frame->map_type = LINEAR_FRAME_MAP;
	frame->index = vb->index;
	frame->update_fb_info = true;
}

int wave5_vpu_dec_register_frame_buffer_ex(struct vpu_instance *inst, int num_of_decoding_fbs,
					   int stride, int height)
{
	struct dec_info *p_dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;
	struct frame_buffer *fb;

	if (num_of_decoding_fbs >= WAVE5_MAX_FBS || !num_of_decoding_fbs)
		return -EINVAL;

	p_dec_info = &inst->codec_info->dec_info;
	p_dec_info->num_of_decoding_fbs = num_of_decoding_fbs;
	p_dec_info->stride = stride;

	if (!p_dec_info->initial_info_obtained)
		return -EINVAL;

	if (stride < p_dec_info->initial_info.pic_width || (stride % 8 != 0) ||
	    height < p_dec_info->initial_info.pic_height)
		return -EINVAL;

	scoped_guard(mutex, &vpu_dev->hw_lock) {
		fb = inst->frame_buf;
		ret = wave5_vpu_dec_register_framebuffer(inst, &fb[0], num_of_decoding_fbs);
	}

	return ret;
}

int wave5_vpu_dec_register_display_buffer_ex(struct vpu_instance *inst,
					     struct frame_buffer *frame)
{
	struct dec_info *p_dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	if (!frame || frame->index >= WAVE5_MAX_FBS)
		return -EINVAL;

	p_dec_info = &inst->codec_info->dec_info;

	if (!p_dec_info->initial_info_obtained)
		return -EINVAL;

	scoped_guard(mutex, &vpu_dev->hw_lock)
		ret = wave5_vpu_dec_register_displaybuffer(inst, frame);

	return ret;
}

int wave5_vpu_dec_start_one_frame(struct vpu_instance *inst, u32 *res_fail)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	if (p_dec_info->stride == 0) /* this means frame buffers have not been registered. */
		return -EINVAL;

	guard(mutex)(&vpu_dev->hw_lock);

	if (inst->next_frame) {
		p_dec_info->stream_endflag = false;
		p_dec_info->stream_rd_ptr = wave5_get_plane_dma_addr(&inst->next_frame->vb2_buf, 0);
		p_dec_info->stream_wr_ptr = p_dec_info->stream_rd_ptr +
					    wave5_get_plane_payload(&inst->next_frame->vb2_buf, 0);
	} else {
		p_dec_info->stream_endflag = true;
		p_dec_info->stream_rd_ptr = p_dec_info->stream_wr_ptr;
	}

	ret = wave5_vpu_decode(inst, res_fail);

	return ret;
}

int wave5_vpu_dec_get_output_info(struct vpu_instance *inst, struct dec_output_info *info)
{
	struct dec_info *p_dec_info;
	int ret;
	struct vpu_rect rect_info;
	u32 decoded_index;
	u32 disp_idx;
	u32 max_dec_index;
	struct vpu_device *vpu_dev = inst->dev;
	struct dec_output_info *disp_info;

	if (!info)
		return -EINVAL;

	p_dec_info = &inst->codec_info->dec_info;

	memset(info, 0, sizeof(*info));

	guard(mutex)(&vpu_dev->hw_lock);

	ret = wave5_vpu_dec_get_result(inst, info);
	if (ret) {
		info->rd_ptr = p_dec_info->stream_rd_ptr;
		info->wr_ptr = p_dec_info->stream_wr_ptr;
		return ret;
	}

	wave5_vpu_util_account(vpu_dev, info, p_dec_info->cycle_per_tick, inst->id);

	decoded_index = info->index_frame_decoded;

	/* calculate display frame region */
	rect_info.left = 0;
	rect_info.right = 0;
	rect_info.top = 0;
	rect_info.bottom = 0;

	if (decoded_index < WAVE5_MAX_FBS) {
		if (inst->std == W_HEVC_DEC || inst->std == W_AVC_DEC)
			rect_info = p_dec_info->initial_info.pic_crop_rect;

		if (inst->std == W_HEVC_DEC)
			p_dec_info->dec_out_info[decoded_index].decoded_poc = info->decoded_poc;

		p_dec_info->dec_out_info[decoded_index].rc_decoded = rect_info;
	}
	info->rc_decoded = rect_info;

	disp_idx = info->index_frame_display;
	if (info->index_frame_display >= 0 && info->index_frame_display < WAVE5_MAX_FBS) {
		disp_info = &p_dec_info->dec_out_info[disp_idx];
		if (info->index_frame_display != info->index_frame_decoded) {
			/*
			 * when index_frame_decoded < 0, and index_frame_display >= 0
			 * info->dec_pic_width and info->dec_pic_height are still valid
			 * but those of p_dec_info->dec_out_info[disp_idx] are invalid in VP9
			 */
			info->disp_pic_width = disp_info->dec_pic_width;
			info->disp_pic_height = disp_info->dec_pic_height;
		} else {
			info->disp_pic_width = info->dec_pic_width;
			info->disp_pic_height = info->dec_pic_height;
		}

		info->rc_display = disp_info->rc_decoded;

	} else {
		info->rc_display.left = 0;
		info->rc_display.right = 0;
		info->rc_display.top = 0;
		info->rc_display.bottom = 0;
		info->disp_pic_width = 0;
		info->disp_pic_height = 0;
	}

	p_dec_info->stream_rd_ptr = wave5_dec_get_rd_ptr(inst);
	p_dec_info->frame_display_flag = vpu_read_reg(vpu_dev, W5_RET_DEC_DISP_IDC);

	max_dec_index = (p_dec_info->num_of_decoding_fbs > p_dec_info->num_of_display_fbs) ?
		p_dec_info->num_of_decoding_fbs : p_dec_info->num_of_display_fbs;
	max_dec_index = MIN(max_dec_index, WAVE5_MAX_FBS);

	if (info->index_frame_display >= 0 &&
	    info->index_frame_display < (int)max_dec_index)
		info->disp_frame = p_dec_info->disp_buf[info->index_frame_display];

	info->rd_ptr = p_dec_info->stream_rd_ptr;
	info->wr_ptr = p_dec_info->stream_wr_ptr;
	info->frame_display_flag = p_dec_info->frame_display_flag;

	info->sequence_no = p_dec_info->initial_info.sequence_no;
	if (decoded_index < WAVE5_MAX_FBS)
		p_dec_info->dec_out_info[decoded_index] = *info;

	if (disp_idx < WAVE5_MAX_FBS)
		info->disp_frame.sequence_no = info->sequence_no;

	if (info->sequence_changed) {
		memcpy((void *)&p_dec_info->initial_info, (void *)&p_dec_info->new_seq_info,
		       sizeof(struct dec_initial_info));
		p_dec_info->initial_info.sequence_no++;
	}

	return ret;
}

int wave5_vpu_dec_clr_disp_flag(struct vpu_instance *inst, int index)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret;
	struct vpu_device *vpu_dev = inst->dev;

	if (index >= p_dec_info->num_of_display_fbs)
		return -EINVAL;

	scoped_guard(mutex, &vpu_dev->hw_lock)
		ret = wave5_dec_clr_disp_flag(inst, index);

	return ret;
}

int wave5_vpu_dec_set_disp_flag(struct vpu_instance *inst, int index)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret = 0;
	struct vpu_device *vpu_dev = inst->dev;

	if (index >= p_dec_info->num_of_display_fbs)
		return -EINVAL;

	scoped_guard(mutex, &vpu_dev->hw_lock)
		ret = wave5_dec_set_disp_flag(inst, index);

	return ret;
}

int wave5_vpu_dec_reset_framebuffer(struct vpu_instance *inst, unsigned int index)
{
	if (index >= WAVE5_MAX_FBS)
		return -EINVAL;

	if (inst->frame_vbuf[index].size == 0)
		return -EINVAL;

	if (inst->secure_mode)
		wave5_free_secure_dma_memory(&inst->frame_vbuf[index]);
	else
		wave5_vdi_free_dma_memory(&inst->frame_vbuf[index]);

	memset(&inst->frame_buf[index], 0, sizeof(struct frame_buffer));

	return 0;
}

void wave5_vpu_dec_reset_disp_buf(struct vpu_instance *inst)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;

	dev_dbg(inst->dev->dev, "clear disp buf\n");

	p_dec_info->num_of_display_fbs = 0;

	for (int i = 0; i < WAVE5_MAX_FBS; i++)
		memset(&p_dec_info->disp_buf[i], 0, sizeof(struct frame_buffer));
}

int wave5_vpu_dec_give_command(struct vpu_instance *inst, enum codec_command cmd, void *parameter)
{
	struct dec_info *p_dec_info = &inst->codec_info->dec_info;
	int ret = 0;

	switch (cmd) {
	case DEC_GET_QUEUE_STATUS: {
		struct queue_status_info *queue_info = parameter;

		queue_info->instance_queue_count = p_dec_info->instance_queue_count;
		queue_info->report_queue_count = p_dec_info->report_queue_count;
		break;
	}
	case DEC_RESET_FRAMEBUF_INFO: {
		int i;

		for (i = 0; i < WAVE5_MAX_FBS; i++) {
			ret = wave5_vpu_dec_reset_framebuffer(inst, i);
			if (ret)
				break;
		}

		for (i = 0; i < WAVE5_MAX_FBS; i++) {
			ret = reset_auxiliary_buffers(inst, i);
			if (ret)
				break;
		}
		if (inst->secure_mode)
			wave5_free_secure_dma_memory(&p_dec_info->vb_task);
		else
			wave5_vdi_free_dma_memory(&p_dec_info->vb_task);
		break;
	}
	case DEC_GET_SEQ_INFO: {
		struct dec_initial_info *seq_info = parameter;

		*seq_info = p_dec_info->initial_info;
		break;
	}

	default:
		return -EINVAL;
	}

	return ret;
}

bool wave5_vpu_dec_is_cq_done(struct vpu_instance *inst)
{
	if (inst->dynamic_source_change)
		return true;

	return atomic_read(&inst->queued_dec_cmd) ? false : true;
}
