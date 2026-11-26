/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright 2024-2025 NXP
 */

#ifndef SE_MU_H
#define SE_MU_H

#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/semaphore.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/mailbox_client.h>
#include <uapi/linux/se_ioctl.h>


#define MAX_FW_LOAD_RETRIES		50

#define RES_STATUS(x)			FIELD_GET(0x000000ff, x)
#define MAX_DATA_SIZE_PER_USER		(128 * 1024)
#define MAX_NVM_MSG_LEN			(256)
/*
 * Upper bound on a firmware response snapshot taken for recovery. Only the
 * header and the first data words are parsed, so this does not have to hold
 * the largest possible reply.
 */
#define MAX_LATE_RSP_SZ			(32)
#define MAX_DEVNAME_SZ			(64)
#define MESSAGING_VERSION_2		0x2
#define MESSAGING_VERSION_6		0x6
#define MESSAGING_VERSION_7		0x7
#define NODE_NAME			"secure-enclave"

#define GET_ASCII_TO_U8(diff, tens_chr, ones_chr) \
		((diff > 2) ? (((tens_chr - '0') * 10) + (ones_chr - '0')) :\
		(tens_chr - '0'))

#define GET_IDX_FROM_DEV_NODE_NAME(dev_of_node) \
		((strlen(dev_of_node->full_name) > strlen(NODE_NAME)) ?\
		GET_ASCII_TO_U8((strlen(dev_of_node->full_name) - strlen(NODE_NAME)),\
				dev_of_node->full_name[strlen(NODE_NAME) + 1], \
				dev_of_node->full_name[strlen(NODE_NAME) + 2]) : 0)

struct se_clbk_handle {
	struct completion done;
	bool signal_rcvd;
	/*
	 * Set under clbk_rx_lock once a real response has been copied into
	 * rx_msg, and cleared when a new transaction is armed. Lets
	 * ele_msg_rcv() tell a genuine response apart from a wakeup that
	 * delivered no data.
	 */
	bool rx_delivered;
	struct se_if_device_ctx *dev_ctx;
	u32 rx_msg_sz;
	/* Assignment of the rx_msg buffer to held till the
	 * received content as part callback function, is copied.
	 */
	struct se_api_msg *rx_msg;
};

/*
 * A firmware session whose owner was released where it could not wait for
 * the interface, queued to be closed by se_deferred_close_work().
 */
struct se_deferred_close {
	struct list_head link;
	u32 sess_hdl;
	/* Firmware storage service opened on the session, closed first. */
	u32 strg_hdl;
};

/*
 * State for the circuit breaker and the recovery of what a timed-out
 * command left behind in firmware. See se_mark_fw_busy() and
 * se_clear_fw_busy().
 *
 * All of it is protected by priv->clbk_rx_lock, which the timeout path and
 * the mailbox callback already hold where they publish this state. Using
 * that one lock is what serialises a task giving up on a command against
 * the interrupt that delivers its response.
 */
struct fw_busy_info {
	/*
	 * Context whose command timed out, parked so the recovery can tell
	 * whether a handle was left open and on whose behalf.
	 */
	struct se_if_device_ctx *dev_ctx;

	/* Copy of dev_ctx->devname: the context may be freed before this runs. */
	char devname[MAX_DEVNAME_SZ];

	/*
	 * The late response, snapshot by the interrupt handler before the
	 * breaker is closed, so the recovery can parse it in task context.
	 * Valid only while have_rsp is set.
	 */
	u8 late_rsp[MAX_LATE_RSP_SZ];
	bool have_rsp;

	/*
	 * The shared buffer of the stranded context, handed over rather than
	 * freed by the task that gave up: firmware may still be reading the
	 * input staged in it. Released once the response has arrived, by
	 * which point firmware is done with it. See cleanup_se_shared_mem().
	 */
	void *buf_ptr;
	dma_addr_t buf_dma_addr;

	/*
	 * The task running se_clear_fw_busy(), while it is running. It is the
	 * only caller allowed through an open breaker, so that the close it
	 * sends reaches firmware while every other command is still refused.
	 */
	struct task_struct *recovery_task;

	/* Runs se_clear_fw_busy(), queued when the late response arrives. */
	struct work_struct work;
};

struct se_imem_buf {
	u8 *buf;
	phys_addr_t phyaddr;
	u32 size;
	u32 state;
};

struct se_buf_desc {
	u8 *shared_buf_ptr;
	void __user *usr_buf_ptr;
	u32 size;
	struct list_head link;
};

struct se_shared_mem {
	dma_addr_t dma_addr;
	u32 size;
	u32 pos;
	u8 *ptr;
};

struct se_shared_mem_mgmt_info {
	struct list_head pending_in;
	struct list_head pending_out;

	struct se_shared_mem secure_mem;
	struct se_shared_mem non_secure_mem;
};

/* Private struct for each char device instance. */
struct se_if_device_ctx {
	struct se_if_priv *priv;
	struct miscdevice *miscdev;
	const char *devname;
	u32 sess_hdl;
	/*
	 * Storage handle returned by a successful storage open sent on this
	 * context. Set and cleared in manage_strg_hdl(). A context holding a
	 * storage handle is the command receiver, see
	 * set_dev_ctx_as_command_receiver().
	 */
	u32 strg_hdl;

	struct mutex fops_lock;

	/*
	 * Which class of response deadline applies to commands sent on this
	 * context: the long one for a user-space context, the settable
	 * default for the driver's internal context. Set once when the
	 * context is created, so the in-kernel users of priv_dev_ctx can read
	 * it without fops_lock. The deadline itself is resolved per wait by
	 * se_get_rcv_msg_timeout(), so a sysfs write is picked up by the next
	 * command rather than only by contexts created afterwards.
	 */
	bool use_long_rcv_timeout;

	struct se_shared_mem_mgmt_info se_shared_mem_mgmt;
	struct list_head link;

	struct se_time_frame time_frame;
};

/* Header of the messages exchange with the EdgeLock Enclave */
struct se_msg_hdr {
	u8 ver;
	u8 size;
	u8 command;
	u8 tag;
}  __packed;

#define SE_MU_HDR_SZ	4

struct se_api_msg {
	struct se_msg_hdr header;
	u32 data[];
};

struct se_if_defines {
	const u8 se_if_type;
	const u8 se_instance_id;
	u8 cmd_tag;
	u8 rsp_tag;
	u8 success_tag;
	u8 base_api_ver;
	u8 fw_api_ver;
};

struct se_lg_fl_info {
	loff_t offset;
	struct file *lg_file;
	struct path root;
};

struct mu_mem_info {
	struct se_shared_mem shared_mem;
	/* protects exclusive access to mu_mem */
	struct mutex owner_lock;
	/* current exclusive owner of mu_mem, or NULL */
	struct se_if_device_ctx *owner_dev_ctx;
};

struct se_if_priv {
	struct list_head priv_data;
	struct device *dev;

	struct se_clbk_handle cmd_receiver_clbk_hdl;
	/* Update to the waiting_rsp_dev, to be protected
	 * under se_if_cmd_lock.
	 */
	struct se_clbk_handle waiting_rsp_clbk_hdl;
	/*
	 * Serialise the timeout path in ele_msg_rcv() against
	 * se_if_rx_callback() so that the callback can never
	 * memcpy into a buffer that the timeout path has already
	 * freed.
	 */
	spinlock_t clbk_rx_lock;
	/*
	 * prevent new command to be sent on the se interface while previous
	 * command is still processing. (response is awaited)
	 */
	struct mutex se_if_cmd_lock;
	/*
	 * Serialises the command-receiver state across contexts:
	 * set_dev_ctx_as_command_receiver(), unset_dev_ctx_as_command_receiver()
	 * and check_cmd_rcvr_status(). The receiver fields themselves are
	 * also written under clbk_rx_lock, which se_if_rx_callback() takes.
	 */
	struct mutex cmd_rcvr_lock;
	/*
	 * Circuit breaker: set on timeout, cleared when ELE responds.
	 * Prevents hammering ELE when it's overloaded (OP-TEE contention).
	 * Accessed from both process and ISR context, use atomic ops.
	 */
	atomic_t fw_busy;
	/* Woken when the circuit breaker closes. */
	wait_queue_head_t fw_busy_wq;

	/* What a timed-out command left in firmware, and its recovery. */
	struct fw_busy_info fw_busy_info;
	/*
	 * Reservation for a multi-message flow that must not be
	 * interleaved with other commands, such as the voltage change.
	 * msg_excl_owner names the task holding it, published under
	 * msg_excl_lock and read locklessly by ele_msg_send_rcv().
	 * msg_excl_flow_lock serialises the flows themselves.
	 */
	struct {
		struct mutex msg_excl_flow_lock;
		spinlock_t msg_excl_lock;
		struct task_struct *msg_excl_owner;
		/* Woken when a reservation is released. */
		wait_queue_head_t msg_excl_wq;
	} msg_excl_flow;

	/*
	 * Sessions left open by a released context that could not close them
	 * itself, see se_if_fops_close(). work sends the closes.
	 */
	struct {
		/* Protects the fields below; taken from interrupt context. */
		spinlock_t lock;
		struct list_head list;
		struct work_struct work;
		/* Set once at teardown: no close is queued or sent after it. */
		bool dying;
	} deferred_close;

	struct mbox_client se_mb_cl;
	struct mbox_chan *tx_chan, *rx_chan;

	uint32_t flags;
	struct mu_mem_info mu_mem;
	struct gen_pool *mem_pool;
	const struct se_if_defines *if_defs;
	struct se_lg_fl_info lg_fl_info;

	struct imx_sc_ipc *ipc_scu;
	u8 part_owner;
	struct se_if_device_ctx *priv_dev_ctx;
	struct list_head dev_ctx_list;
	u32 active_devctx_count;
	u32 dev_ctx_mono_count;

	/*
	 * Telemetry: track timeout and recovery events.
	 * timeout_count: incremented each time a command times out
	 * abandon_count: incremented each time a command is abandoned on a
	 *                fatal signal, which opens the breaker just as a
	 *                timeout does but is not a timeout
	 * recovery_count: incremented each time circuit breaker closes
	 * Accessed from both process and ISR context → use atomic_t
	 */
	atomic_t timeout_count;
	atomic_t abandon_count;
	atomic_t recovery_count;
};

#define SE_DUMP_IOCTL_BUFS	0
#define SE_DUMP_MU_SND_BUFS	1
#define SE_DUMP_MU_RCV_BUFS	2
#define SE_DUMP_KDEBUG_BUFS	3

uint32_t get_se_soc_id(struct se_if_priv *priv);
int se_dump_to_logfl(struct se_if_device_ctx *dev_ctx,
		     u8 caller_type, int buf_size,
		     const char *buf, ...);
char *get_se_if_name(u8 se_if_id);
int get_shared_mem_slot(struct se_if_device_ctx *dev_ctx, u32 flags,
			u32 length, dma_addr_t *ele_dma_addr, void **ptr);
void se_dev_ctx_shared_mem_cleanup(struct se_if_device_ctx *dev_ctx);
int se_reserve_msg_if(struct se_if_priv *priv);
void se_release_msg_if(struct se_if_priv *priv);
void se_kick_deferred_close(struct se_if_priv *priv);
int set_dev_ctx_as_command_receiver(struct se_if_device_ctx *dev_ctx);
void unset_dev_ctx_as_command_receiver(struct se_if_device_ctx *dev_ctx);
int check_cmd_rcvr_status(struct se_if_device_ctx *dev_ctx);
void se_mark_fw_busy(struct se_if_priv *priv, struct se_if_device_ctx *dev_ctx);
void se_snapshot_late_rsp(struct se_if_priv *priv, void *msg, u32 msg_sz);
void se_queue_fw_busy_recovery(struct se_if_priv *priv);
u32 se_get_rcv_msg_timeout(struct se_if_device_ctx *dev_ctx);
#endif
