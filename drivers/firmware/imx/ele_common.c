// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright 2024-2025 NXP
 */

#include <linux/firmware/imx/se_api.h>
#include <uapi/linux/se_ioctl.h>

#include "ele_base_msg.h"
#include "ele_bbsm.h"
#include "ele_common.h"
#include "ele_fw_api.h"
#include "v2x_base_msg.h"

u32 se_add_msg_crc(u32 *msg, u32 msg_len)
{
	u32 nb_words = msg_len / (u32)sizeof(u32);
	u32 crc = 0;
	u32 i;

	for (i = 0; i < nb_words - 1; i++)
		crc ^= *(msg + i);

	return crc;
}

int ele_msg_rcv(struct se_if_device_ctx *dev_ctx,
		struct se_clbk_handle *se_clbk_hdl)
{
	struct se_if_priv *priv = dev_ctx->priv;
	unsigned long deadline_jiffies = 0;
	bool wait_timeout_enabled;
	bool wait_killable = false;
	unsigned long remaining;
	unsigned long flags;
	unsigned long now;
	int err;

	/*
	 * Bound the wait for a response to a command sent by
	 * ele_msg_send_rcv(), and only that wait. FW commands to the command
	 * receiver arrive whenever FW needs storage, so that wait has no
	 * limit. Select on the handle rather than on the caller: the command
	 * receiver also sends commands of its own, and FW must answer those
	 * in a finite time like any other. Take the deadline once, so that
	 * it covers the whole call, and read the timeout here rather than
	 * using a value cached when the context was created, so that a sysfs
	 * change applies from the next command.
	 */
	wait_timeout_enabled = (se_clbk_hdl == &priv->waiting_rsp_clbk_hdl);
	if (wait_timeout_enabled)
		deadline_jiffies = jiffies +
			msecs_to_jiffies(se_get_rcv_msg_timeout(dev_ctx));

	do {
		if (!wait_timeout_enabled) {
			/* For NVM-D that are slaves of SE-FW, are waiting indefinitly
			 * to receive the command from SE-FW.
			 */

			/* If callback is executed before entrying to wait state,
			 * it will immediately come out after entering the wait state,
			 * but completion_done(&se_clbk_hdl->done), will return false
			 * after exiting the wait state, with err = 0.
			 */
			err = wait_for_completion_interruptible(&se_clbk_hdl->done);
		} else {
			/*
			 * FW must send the message response to application in a
			 * finite time. Wait only for what is left of the deadline,
			 * so a wait that keeps returning early cannot extend the
			 * total. Once the deadline has passed, take a response
			 * that has already arrived, and otherwise report a
			 * timeout.
			 */
			now = jiffies;
			remaining = time_after_eq(now, deadline_jiffies) ?
					0 : deadline_jiffies - now;
			if (!remaining)
				err = try_wait_for_completion(&se_clbk_hdl->done) ? 1 : 0;
			else if (wait_killable)
				err = wait_for_completion_killable_timeout(
						&se_clbk_hdl->done, remaining);
			else
				err = wait_for_completion_interruptible_timeout(
						&se_clbk_hdl->done, remaining);
		}
		if (err == -ERESTARTSYS) {
			/*
			 * First, non-fatal signal while waiting for a response:
			 * note it and keep waiting, now only killably. The
			 * command is already in flight, so it can neither be
			 * abandoned nor re-sent, and ele_msg_send_rcv() reports
			 * the interruption once the response has been collected.
			 * Waiting killably rather than uninterruptibly is what
			 * keeps a fatal signal able to end the wait.
			 */
			if (wait_timeout_enabled && !wait_killable) {
				se_clbk_hdl->signal_rcvd = true;
				wait_killable = true;
				continue;
			}

			/*
			 * Command-receiver wait, or a fatal signal on the
			 * killable wait above. The task is going away, but FW
			 * may still write into the response buffer, which the
			 * caller is about to free. Under clbk_rx_lock, drop
			 * rx_msg and arm the circuit breaker so a late callback
			 * cannot write to freed memory. If a response was
			 * already delivered, report its size instead.
			 */
			if (wait_timeout_enabled) {
				spin_lock_irqsave(&priv->clbk_rx_lock, flags);
				if (se_clbk_hdl->rx_delivered) {
					err = se_clbk_hdl->rx_msg_sz;
					spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);
					break;
				}
				se_clbk_hdl->rx_msg = NULL;
				se_mark_fw_busy(priv, dev_ctx);
				spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);
				/*
				 * Counted apart from timeout_count: the
				 * breaker is open either way, but firmware
				 * was given no chance to miss its deadline
				 * here, so calling this a timeout would
				 * misreport it. Logged because otherwise the
				 * breaker is found open with nothing in the
				 * log to say what opened it.
				 */
				atomic_inc(&priv->abandon_count);
				dev_warn(priv->dev,
					 "%s: command abandoned on a fatal signal (abandon #%d), ELE still owes a response.\n",
					 dev_ctx->devname,
					 atomic_read(&priv->abandon_count));
			}
			err = -EINTR;
			break;
		}
		if (err == 0) {
			if (wait_timeout_enabled) {
				/*
				 * Take the lock so that a concurrently-running
				 * se_if_rx_callback() that already snapshot a
				 * valid rx_msg finishes its memcpy before we
				 * return and the caller frees the buffer.
				 */
				spin_lock_irqsave(&priv->clbk_rx_lock, flags);
				/*
				 * rx_delivered is only set by se_if_rx_callback()
				 * after a real response has been copied in full,
				 * under this same lock, before the completion was
				 * signalled. So the response raced the deadline
				 * and is already in the caller's buffer: report
				 * it rather than discarding a valid exchange.
				 * rx_msg is left in place for the dump below, as
				 * on the normal success path.
				 */
				if (se_clbk_hdl->rx_delivered) {
					err = se_clbk_hdl->rx_msg_sz;
					spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);
					break;
				}
				se_clbk_hdl->rx_msg = NULL;
				/*
				 * Open circuit breaker: reject future commands
				 * until ELE responds, and park what this
				 * command may have stranded in firmware.
				 */
				se_mark_fw_busy(priv, dev_ctx);
				spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);
				/*
				 * Increment timeout counter for telemetry.
				 */
				atomic_inc(&priv->timeout_count);
				err = -ETIMEDOUT;
				dev_err(priv->dev,
					"Could be fatal error: SE interface: %s%d, hung (timeout #%d).\n",
					get_se_if_name(priv->if_defs->se_if_type),
					priv->if_defs->se_instance_id,
					atomic_read(&priv->timeout_count));
			}
			break;
		}
	} while (err < 0);

	if (err >= 0) {
#ifndef CONFIG_IMX_GKI_FIX
		se_dump_to_logfl(dev_ctx,
				 SE_DUMP_MU_RCV_BUFS,
				 se_clbk_hdl->rx_msg_sz,
				 (u8 *)se_clbk_hdl->rx_msg);
#endif
		err = se_clbk_hdl->rx_msg_sz;
	}

	return err;
}

/*
 * Callback called by the mailbox core once the MU has sent a message. Frees
 * the copy that ele_msg_send() handed over. Atomic context.
 */
void se_if_tx_done(struct mbox_client *mbox_cl, void *msg, int r)
{
	kfree(msg);
}

int ele_msg_send(struct se_if_device_ctx *dev_ctx,
		 void *tx_msg,
		 int tx_msg_sz)
{
	struct se_if_priv *priv = dev_ctx->priv;
	struct se_msg_hdr *header;
	void *mbox_msg;
	int err;

	header = tx_msg;

	/*
	 * Check that the size passed as argument matches the size
	 * carried in the message.
	 */
	if (header->size << 2 != tx_msg_sz) {
		dev_err(priv->dev,
			"%s: User buf hdr: 0x%x, sz mismatced with input-sz (%d != %d).",
			dev_ctx->devname,
			*(u32 *)header,
			header->size << 2, tx_msg_sz);
		return -EINVAL;
	}

	/*
	 * The MU writes a message as fast as the ELE reads it, and the ELE
	 * serves one MU at a time, so a message can take minutes to go out
	 * while the ELE runs a long command for another MU. Until it has, the
	 * mailbox core keeps the pointer it was given, either as the message
	 * being sent or queued behind it. Hand it a copy that
	 * se_if_tx_done() frees once the MU is done with it, so that the
	 * caller's buffer can be freed on return, including when the caller
	 * stops waiting for the response.
	 */
	mbox_msg = kmemdup(tx_msg, tx_msg_sz, GFP_KERNEL);
	if (!mbox_msg)
		return -ENOMEM;

	err = mbox_send_message(priv->tx_chan, mbox_msg);
	if (err < 0) {
		kfree(mbox_msg);
		dev_err(priv->dev,
			"%s: Error: mbox_send_message failure.",
			dev_ctx->devname);
		return err;
	}
	err = tx_msg_sz;
#ifndef CONFIG_IMX_GKI_FIX
	se_dump_to_logfl(dev_ctx, SE_DUMP_MU_SND_BUFS, tx_msg_sz, tx_msg);
#endif

	return err;
}

/* API used for send/receive blocking call. */
int ele_msg_send_rcv(struct se_if_device_ctx *dev_ctx,
		     void *tx_msg,
		     int tx_msg_sz,
		     void *rx_msg,
		     int exp_rx_msg_sz)
{
	struct se_if_priv *priv = dev_ctx->priv;
	struct task_struct *msg_excl_owner;
	bool breaker_waited = false;
	int err;

	/*
	 * A user-space context runs with the long receive timeout, so the
	 * current holder of this lock can legitimately own it for that whole
	 * period while it waits for firmware. mutex_lock() would wait in
	 * TASK_UNINTERRUPTIBLE, which keeps a task that is being killed in D
	 * state for the holder's entire deadline, delays service shutdown and
	 * reboot, and is reported by the hung-task watchdog. Wait killably
	 * instead: only a fatal signal aborts the acquisition, so the power
	 * management freezer's fake signals still cannot abort firmware
	 * authentication or the IMEM swap, and the driver's internal context
	 * only ever holds the lock for the short default timeout anyway.
	 */
	err = mutex_lock_killable(&priv->se_if_cmd_lock);
	if (err)
		return err;

	/*
	 * Two conditions must hold, with se_if_cmd_lock held, before a command
	 * may be sent:
	 *
	 *  - No other task holds a reservation. A flow that reserved the
	 *    interface via se_reserve_msg_if() owns it until it releases it,
	 *    because firmware must see that flow's messages with nothing in
	 *    between. Wait for the release rather than failing the command:
	 *    the reserving flows are short, do not wait on any user-space
	 *    task, and run on the internal context with its short deadline,
	 *    so waiting here cannot close a cycle with firmware.
	 *
	 *  - The circuit breaker is closed. When it is open, a previous
	 *    command gave up before firmware answered it, so firmware still
	 *    owes a response. It cannot be told to forget it, and a response
	 *    carries no transaction identifier, only the command id that
	 *    se_val_rsp_hdr_n_status() checks, so sending now risks that stale
	 *    response being accepted as the answer to this command. Wait for
	 *    the late response to close the breaker, which in practice it
	 *    does shortly afterwards.
	 *
	 * Only se_clear_fw_busy() is exempt from the breaker, and only while
	 * it runs: that is how the close of a handle firmware granted to a
	 * caller that has gone reaches firmware while the breaker it is
	 * recovering from still refuses everyone else. The test is on that
	 * task and not on the reservation, because the other reserving flows
	 * -- a voltage change and a suspend -- must keep waiting. Firmware
	 * still owes the timed-out response, and se_if_rx_callback() matches
	 * a response to a waiter by nothing but rx_msg being set, so a
	 * command admitted here would be handed the stale answer and fail
	 * its own header check while its real answer arrived orphaned.
	 *
	 * Every wait drops the lock, so either condition can change while this
	 * task sleeps: a reservation can be published while it waits for the
	 * breaker, and the breaker can open again while it waits for a
	 * reservation. Test both again after every wait, never only the one
	 * that was waited for.
	 *
	 * The breaker is waited for once per command, bounded by the internal
	 * context's response deadline whoever the caller is. A late response
	 * arrives within that time if firmware is merely slow; if it has not
	 * arrived by then, firmware is unresponsive and the command is refused
	 * with -EBUSY rather than held for the caller's own deadline, which
	 * for a user-space context is the long timeout. A single wait also
	 * cannot be extended by breakers that other timing-out commands keep
	 * rearming.
	 *
	 * Both waits are killable, so a task being killed leaves promptly.
	 */
	for (;;) {
		msg_excl_owner = READ_ONCE(priv->msg_excl_flow.msg_excl_owner);
		if (msg_excl_owner && msg_excl_owner != current) {
			mutex_unlock(&priv->se_if_cmd_lock);
			dev_dbg(priv->dev,
				"%s: SE interface reserved by another flow, waiting\n",
				dev_ctx->devname);

			if (wait_event_killable(priv->msg_excl_flow.msg_excl_wq,
						!READ_ONCE(priv->msg_excl_flow.msg_excl_owner)))
				return -EINTR;
		} else if (atomic_read(&priv->fw_busy) &&
			   READ_ONCE(priv->fw_busy_info.recovery_task) != current) {
			long breaker_wait;

			if (breaker_waited) {
				dev_dbg(priv->dev,
					"%s: ELE still unresponsive, rejecting command\n",
					dev_ctx->devname);
				err = -EBUSY;
				goto unlock;
			}
			breaker_waited = true;

			/*
			 * Bound the wait by the internal context's deadline,
			 * not the caller's. priv_dev_ctx is ch_id 0, which
			 * never carries the long user-space timeout, so a
			 * client is refused in bounded time instead of being
			 * held for its own much longer deadline.
			 */
			breaker_wait =
			  msecs_to_jiffies(se_get_rcv_msg_timeout(priv->priv_dev_ctx));

			mutex_unlock(&priv->se_if_cmd_lock);
			dev_dbg(priv->dev,
				"%s: ELE unresponsive, waiting for the circuit breaker to close\n",
				dev_ctx->devname);

			if (wait_event_killable_timeout(priv->fw_busy_wq,
							!atomic_read(&priv->fw_busy),
							breaker_wait) < 0)
				return -EINTR;
		} else {
			break;
		}

		err = mutex_lock_killable(&priv->se_if_cmd_lock);
		if (err)
			return err;
	}

	/* Capture request timer */
	ktime_get_raw_ts64(&dev_ctx->time_frame.t_start);

	reinit_completion(&priv->waiting_rsp_clbk_hdl.done);
	/*
	 * Arm a fresh transaction. Clear rx_delivered before rx_msg is
	 * published, so a stale value from the previous response cannot be
	 * mistaken for this one.
	 */
	priv->waiting_rsp_clbk_hdl.rx_delivered = false;

	priv->waiting_rsp_clbk_hdl.dev_ctx = dev_ctx;
	priv->waiting_rsp_clbk_hdl.rx_msg_sz = exp_rx_msg_sz;

	priv->waiting_rsp_clbk_hdl.rx_msg = rx_msg;

	err = ele_msg_send(dev_ctx, tx_msg, tx_msg_sz);
	if (err < 0)
		goto exit;

	err = ele_msg_rcv(dev_ctx, &priv->waiting_rsp_clbk_hdl);

	if (priv->waiting_rsp_clbk_hdl.signal_rcvd) {
		priv->waiting_rsp_clbk_hdl.signal_rcvd = false;
		/*
		 * The crypto engine stages its descriptors in the buffer
		 * region before asking firmware to take them, so reporting an
		 * exchange as interrupted would leave them there with nothing
		 * to retire them. A signal that arrived while waiting is
		 * noted and dropped: the response was still received, and a
		 * firmware that never answers is caught by the timeout.
		 */
		if (priv->if_defs->se_if_type != SE_TYPE_ID_PFCE) {
			err = -EINTR;
			dev_err(priv->dev,
				"%s: Err[0x%x]:Interrupted by signal.\n",
				dev_ctx->devname, err);
		}
	}

	/* Capture response timer */
	ktime_get_raw_ts64(&dev_ctx->time_frame.t_end);
exit:
	priv->waiting_rsp_clbk_hdl.rx_msg = NULL;
	priv->waiting_rsp_clbk_hdl.dev_ctx = NULL;

unlock:
	mutex_unlock(&priv->se_if_cmd_lock);

	return err;
}

static bool exception_for_size(struct se_if_priv *priv,
				struct se_msg_hdr *header)
{
	/* List of API(s) that can be accepte variable length
	 * response buffer.
	 */
	if (((priv->if_defs->se_if_type == SE_TYPE_ID_HSM &&
	      header->command == ELE_DEBUG_DUMP_REQ) ||
	     (priv->if_defs->se_if_type == SE_TYPE_ID_V2X_DBG &&
	      header->command == V2X_DBG_DUMP_REQ)) &&
		header->ver == priv->if_defs->base_api_ver &&
		header->size >= 2 &&
		header->size <= ELE_DEBUG_DUMP_RSP_SZ)
		return true;

	return false;
}

/*
 * Callback called by mailbox FW, when data is received.
 */
void se_if_rx_callback(struct mbox_client *mbox_cl, void *msg)
{
	struct se_clbk_handle *se_clbk_hdl;
	struct device *dev = mbox_cl->dev;
	bool cmd_truncated = false;
	struct se_msg_hdr *header;
	struct se_if_priv *priv;
	char devname_snap[32];
	unsigned long flags;
	u32 rx_msg_sz;

	priv = dev_get_drvdata(dev);
	if (!priv)
		return;

	/* The function can be called with NULL msg */
	if (IS_ERR_OR_NULL(msg)) {
		dev_err(dev, "Message is invalid\n");
		return;
	}
#ifndef CONFIG_IMX_GKI_FIX
	if ((((uint32_t *)msg)[1] & 0xFFFF) == ELE_ABORT_ERR_CODE)
		se_dump_to_logfl(priv->priv_dev_ctx,
				 SE_DUMP_KDEBUG_BUFS, 0,
				 "Rx-Msg(0x%x): Fatal abort received  by %s.\n",
				 ((uint32_t *)msg)[0], priv->priv_dev_ctx->devname);
#endif
	header = msg;
	rx_msg_sz = header->size << 2;

	if (priv->if_defs->se_if_type == SE_TYPE_ID_V2X_DBG &&
			header->tag == V2X_DBG_MU_MSG_RSP_TAG) {
		header->tag = priv->if_defs->rsp_tag;
		header->ver = priv->if_defs->base_api_ver;
	}

	/* Incoming command: wake up the receiver if any. */
	if (header->tag == priv->if_defs->cmd_tag) {
		se_clbk_hdl = &priv->cmd_receiver_clbk_hdl;

		/*
		 * The command receiver installs rx_msg and dev_ctx from
		 * SE_IOCTL_ENABLE_CMD_RCV. FW can send a storage command
		 * before that happens, for example while nvm_daemon is still
		 * starting up and has sent STORAGE_OPEN but not yet registered.
		 * Test both fields under clbk_rx_lock and drop the command if
		 * no receiver is registered, rather than copying into a NULL
		 * buffer from interrupt context.
		 */
		spin_lock_irqsave(&priv->clbk_rx_lock, flags);
		if (!se_clbk_hdl->dev_ctx || !se_clbk_hdl->rx_msg) {
			spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);
			dev_warn_ratelimited(dev,
					     "No command receiver registered for message: %.8x\n",
					     *((u32 *)header));
			return;
		}

		dev_dbg(dev,
			"Selecting cmd receiver:%s for mesg header:0x%x.",
			se_clbk_hdl->dev_ctx->devname,
			*(u32 *) header);

		/*
		 * The receiver buffer is pre-allocated at MAX_NVM_MSG_LEN by
		 * SE_IOCTL_ENABLE_CMD_RCV, because NVM commands are initiated
		 * by FW and their size is only known here. The header size
		 * field can describe up to 1020 bytes, so clamp the copy to
		 * the buffer. Snapshot devname under the lock so the error can
		 * be reported after it is dropped.
		 */
		if (rx_msg_sz > MAX_NVM_MSG_LEN) {
			cmd_truncated = true;
			strscpy(devname_snap, se_clbk_hdl->dev_ctx->devname,
				sizeof(devname_snap));
		}
		se_clbk_hdl->rx_msg_sz = min(rx_msg_sz, MAX_NVM_MSG_LEN);
		memcpy(se_clbk_hdl->rx_msg, msg, se_clbk_hdl->rx_msg_sz);
		complete(&se_clbk_hdl->done);
		spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

		if (cmd_truncated)
			dev_err(dev,
				"%s: CMD-RCVER NVM: hdr(0x%x) sz %u exceeds buffer sz %d, truncated.\n",
				devname_snap, *(u32 *)header,
				rx_msg_sz, MAX_NVM_MSG_LEN);
	} else if (header->tag == priv->if_defs->rsp_tag) {
		/* Size mismatch expected. */
		bool sz_mismatch = exception_for_size(priv, header);
		u32 exp_rx_msg_sz = 0;

		se_clbk_hdl = &priv->waiting_rsp_clbk_hdl;
		spin_lock_irqsave(&priv->clbk_rx_lock, flags);
		if (!se_clbk_hdl->rx_msg) {
			/*
			 * Nobody is waiting for this: the command was
			 * abandoned and the breaker is open. Keep the
			 * response so the recovery can close a handle
			 * firmware granted to a caller that has gone, and
			 * let the worker close the breaker once it has.
			 */
			se_snapshot_late_rsp(priv, msg, rx_msg_sz);
			spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

			/*
			 * The breaker is closed by se_clear_fw_busy(), once it
			 * has recovered anything this response shows was left
			 * open in firmware. That sends a command, so it cannot
			 * run here in the MU interrupt handler; the worker
			 * wakes the waiters and retries the deferred closes.
			 */
			dev_info(dev, "ELE responded (late), recovering\n");
			se_queue_fw_busy_recovery(priv);
			return;
		}

		dev_dbg(dev,
			"Selecting resp waiter:%s for mesg header:0x%x.",
			se_clbk_hdl->dev_ctx->devname,
			*(u32 *) header);

		if (rx_msg_sz != se_clbk_hdl->rx_msg_sz && !sz_mismatch) {
			/* Printing size mismatch error message out of spin-lock */
			sz_mismatch = true;
			exp_rx_msg_sz = se_clbk_hdl->rx_msg_sz;

			se_clbk_hdl->rx_msg_sz = min(rx_msg_sz, se_clbk_hdl->rx_msg_sz);
		}
		memcpy(se_clbk_hdl->rx_msg, msg, se_clbk_hdl->rx_msg_sz);
		se_clbk_hdl->rx_delivered = true;
		complete(&se_clbk_hdl->done);
		spin_unlock_irqrestore(&priv->clbk_rx_lock, flags);

		if (sz_mismatch && exp_rx_msg_sz)
			dev_err(dev,
				"%s: Rsp to CMD: hdr(0x%x) with different sz(%d != %d).\n",
				se_clbk_hdl->dev_ctx->devname,
				*(u32 *) header,
				rx_msg_sz, exp_rx_msg_sz);
	} else {
		dev_err(dev, "Failed to select a device for message: %.8x\n",
			*((u32 *) header));
	}
}

int se_val_rsp_hdr_n_status(struct se_if_priv *priv,
			    struct se_api_msg *msg,
			    uint8_t msg_id,
			    uint8_t sz,
			    bool is_base_api)
{
	u32 status;
	struct se_msg_hdr *header = &msg->header;

	if (header->tag != priv->if_defs->rsp_tag) {
		dev_err(priv->dev,
			"MSG[0x%x] Hdr: Resp tag mismatch. (0x%x != 0x%x)",
			msg_id, header->tag, priv->if_defs->rsp_tag);
		return -EINVAL;
	}

	if (header->command != msg_id) {
		dev_err(priv->dev,
			"MSG Header: Cmd id mismatch. (0x%x != 0x%x)",
			header->command, msg_id);
		return -EINVAL;
	}

	if (header->size != (sz >> 2) && !exception_for_size(priv, header)) {
		dev_err(priv->dev,
			"MSG[0x%x] Hdr: Cmd size mismatch. (0x%x != 0x%x)",
			msg_id, header->size, (sz >> 2));
		return -EINVAL;
	}

	if (is_base_api && (header->ver != priv->if_defs->base_api_ver)) {
		dev_err(priv->dev,
			"MSG[0x%x] Hdr: Base API Vers mismatch. (0x%x != 0x%x)",
			msg_id, header->ver, priv->if_defs->base_api_ver);
		return -EINVAL;
	} else if (!is_base_api && header->ver != priv->if_defs->fw_api_ver) {
		dev_err(priv->dev,
			"MSG[0x%x] Hdr: FW API Vers mismatch. (0x%x != 0x%x)",
			msg_id, header->ver, priv->if_defs->fw_api_ver);
		return -EINVAL;
	}

	status = RES_STATUS(msg->data[0]);
	if (status != priv->if_defs->success_tag) {
		dev_err(priv->dev, "Command Id[%x], Response Failure = 0x%x",
			header->command, status);
		return -EPERM;
	}

	return 0;
}

int ele_late_init(struct se_if_priv *priv)
{
	int ret = 0;

	if (get_se_soc_id(priv) == SOC_ID_OF_IMX93) {
		/* Register BBSM Tamper IRQ handlers */
		ret = ele_bbsm_irq_register(priv);
		if (ret) {
			dev_err(priv->dev, "Failed to register Tamper IRQ handlers");
			return ret;
		}

		/* Check if any tamper event has been reported */
		if (ele_bbsm_get_tamper_status(priv))
			dev_err(priv->dev, "BBSM Tamper event has been reported.");
	}

	/* Initialize ELE HSM services */
	if (ele_init_fw(priv))
		dev_err(priv->dev, "Failed to initialize ELE HSM services.");

	return ret;
}

int se_save_imem_state(struct se_if_priv *priv, struct se_imem_buf *imem)
{
	struct ele_dev_info s_info = {0};
	int ret;

	ret = ele_get_info(priv, &s_info);
	if (ret) {
		dev_err(priv->dev, "Failed to get info from ELE.\n");
		return ret;
	}

	/* Do not save the IMEM buffer, if the current IMEM state is BAD. */
	if (s_info.d_addn_info.imem_state == ELE_IMEM_STATE_BAD)
		return ret;

	/* EXPORT command will save encrypted IMEM to given address,
	 * so later in resume, IMEM can be restored from the given
	 * address.
	 *
	 * Size must be at least 64 kB.
	 */
	ret = ele_service_swap(priv,
			       imem->phyaddr,
			       ELE_IMEM_SIZE,
			       ELE_IMEM_EXPORT);
	if (ret < 0) {
		dev_err(priv->dev, "Failed to export IMEM\n");
		imem->size = 0;
	} else {
		dev_info(priv->dev,
			 "Exported %d bytes of encrypted IMEM\n",
			 ret);
		imem->size = ret;
	}

	return ret > 0 ? 0 : -1;
}

int se_restore_imem_state(struct se_if_priv *priv, struct se_imem_buf *imem)
{
	struct ele_dev_info s_info;
	int ret;

	/* get info from ELE */
	ret = ele_get_info(priv, &s_info);
	if (ret) {
		dev_err(priv->dev, "Failed to get info from ELE.\n");
		return ret;
	}
	imem->state = s_info.d_addn_info.imem_state;

	/* Get IMEM state, if 0xFE then import IMEM */
	if (s_info.d_addn_info.imem_state == ELE_IMEM_STATE_BAD && imem->size) {
		/* IMPORT command will restore IMEM from the given
		 * address, here size is the actual size returned by ELE
		 * during the export operation
		 */
		ret = ele_service_swap(priv,
				       imem->phyaddr,
				       imem->size,
				       ELE_IMEM_IMPORT);
		if (ret) {
			dev_err(priv->dev, "Failed to import IMEM\n");
			goto exit;
		}
	} else
		goto exit;

	/* After importing IMEM, check if IMEM state is equal to 0xCA
	 * to ensure IMEM is fully loaded and
	 * ELE functionality can be used.
	 */
	ret = ele_get_info(priv, &s_info);
	if (ret) {
		dev_err(priv->dev, "Failed to get info from ELE.\n");
		goto exit;
	}
	imem->state = s_info.d_addn_info.imem_state;

	if (s_info.d_addn_info.imem_state == ELE_IMEM_STATE_OK)
		dev_info(priv->dev, "Successfully restored IMEM\n");
	else
		dev_err(priv->dev, "Failed to restore IMEM\n");

exit:
	return ret;
}
