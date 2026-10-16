// SPDX-License-Identifier: GPL-2.0
/*
 * NXP PFCE (ELA(PRIME) Fast Crypto Engine) crypto driver
 *
 * PFCE is the symmetric-crypto accelerator in the Edgelock Accelerator (Prime)
 * subsystem of the i.MX94 onwards family. It is not memory mapped to the host:
 * the driver reaches it through a Messaging Unit, where control commands are
 * exchanged as messages and request descriptors are written into the shared
 * MU message buffer.
 *
 * Copyright 2026 NXP
 */

#include <crypto/aes.h>
#include <crypto/engine.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <linux/array_size.h>
#include <linux/bitmap.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/ktime.h>
#include <linux/log2.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <linux/firmware/imx/se_api.h>

#include "pfce_msg.h"
#include "pfce_mu.h"

/*
 * Priority of the offloaded algorithm. Above the generic software
 * implementations so it is selected by default, while leaving room for an
 * accelerator that is closer to the CPU.
 */
#define PFCE_CRYPT_PRIORITY	400

/*
 * Crypto Engine's maximum queue length for Prime-FCE.
 */
#define CRYPTO_ENGINE_MAX_QLEN	10

/*
 * Largest payload handed to the engine in one request. Requests above this are
 * run on the software fallback instead.
 */
#define PFCE_MAX_BUFFER_SIZE	(16 * 1024)

/*
 * Depth of the software request ring. Deep enough to absorb a burst from a
 * producer like dm-crypt without pushing back on it.
 */
#define PFCE_SW_FIFO_DEPTH	512

/*
 * How long to wait for the engine to drain before giving up on suspending.
 * Requests are short, so anything beyond this means it is not making progress.
 */
#define PFCE_DRAIN_TIMEOUT_MS	100

/*
 * Requests between completion doorbells. The engine keeps a running count of
 * what it has finished, so a doorbell is only needed often enough to bound how
 * long a finished request waits to be noticed, not once per request.
 */
#define PFCE_IRQ_COALESCE	252

/*
 * A descriptor carries 32-bit addresses, so anything at or above this cannot be
 * named to the engine directly.
 */
#define PFCE_4G_BOUNDARY	0x100000000ULL

/*
 * Credit cap to use when firmware does not report a usable FIFO depth.
 */
#define PFCE_HW_FIFO_DEPTH	256

/*
 * Slots of the engine FIFO left unused. Firmware reports the total depth, but
 * driving it right to the edge leaves no room for the requests it accepts
 * between the moment credit is computed and the moment the push lands, so keep
 * a few in reserve.
 */
#define PFCE_HW_FIFO_HEADROOM	4

/*
 * Free credit below which a new batch is not started. Credit comes back in
 * lumps when a reap runs, but is spent one request at a time, so the tail of a
 * lump is only enough for a short batch. Waiting for the next reap instead
 * trades a few idle engine slots for deeper pushes, which is the trade that
 * matters: a push is a synchronous round-trip, so its cost is the same whether
 * it carries one request or a full batch.
 *
 * Set to 1 to disable, which makes the gate unreachable: the credit check it
 * sits behind has already returned by then.
 */
#define PFCE_PUSH_MIN_DEPTH	PFCE_BATCH_SIZE

/*
 * Buckets in the push round-trip histogram. Bucket n holds the round-trips
 * that took 2^(n-1) to 2^n microseconds, so 24 buckets reach about 8 seconds
 * and nothing realistic lands in the overflow bucket.
 */
#define PFCE_LAT_BUCKETS	24

struct pfce_skcipher_alg;

/*
 * Why a request was not offloaded. Counted per reason, because the total
 * alone does not say what to do about it: a length that is not block
 * aligned is inherent to the caller, while an absent key or a stopped
 * engine is a condition of this driver.
 */
enum pfce_fb_reason {
	PFCE_FB_NO_KEY = 0,	/* no key installed in the engine */
	PFCE_FB_UNALIGNED,	/* not a whole number of AES blocks */
	PFCE_FB_TOO_BIG,	/* larger than one descriptor can describe */
	PFCE_FB_STOPPED,	/* engine stopped while the system suspends */
	PFCE_FB_REASONS
};

static const char * const pfce_fb_reason_name[PFCE_FB_REASONS] = {
	[PFCE_FB_NO_KEY]	= "no_key",
	[PFCE_FB_UNALIGNED]	= "unaligned",
	[PFCE_FB_TOO_BIG]	= "too_big",
	[PFCE_FB_STOPPED]	= "stopped",
};

/* State of a software ring slot. */
enum pfce_sr_state {
	SR_FREE = 0,	/* unused */
	SR_QUEUED,	/* mapped and waiting to be pushed */
	SR_INFLIGHT,	/* pushed, waiting for the engine to finish it */
};

/**
 * struct pfce_sw_req - one request in the software ring
 * @req: request being served
 * @state: where the request is in the pipeline
 * @encrypt: direction of the request
 * @chain_mode: chaining mode of the request
 * @key_slot: engine key slot to use
 * @req_id: identifier firmware gave this request when it was pushed
 * @src_dma: DMA address of the input buffer
 * @dst_dma: DMA address of the output buffer
 * @src_nents: segment count returned when mapping the input
 * @dst_nents: segment count returned when mapping the output
 * @inplace: true when the request encrypts in place, so one mapping covers
 *	     both directions and only one unmap is owed
 * @bounced: true when the payload was copied through the bounce buffers
 * @bounce_src: contiguous input buffer used when bouncing
 * @bounce_dst: contiguous output buffer used when bouncing
 * @bounce_src_dma: DMA address of @bounce_src
 * @bounce_dst_dma: DMA address of @bounce_dst
 * @status_buf: status buffer firmware writes on failure
 * @status_buf_dma: DMA address of @status_buf
 *
 * Each slot owns its status buffer, so slots do not have to be recycled in
 * lockstep with the engine.
 */
struct pfce_sw_req {
	struct skcipher_request *req;
	enum pfce_sr_state state;
	bool encrypt;
	enum pfce_aes_chain_mode chain_mode;
	u8 key_slot;

	u32 req_id;

	dma_addr_t src_dma;
	dma_addr_t dst_dma;
	int src_nents;
	int dst_nents;

	bool inplace;
	bool bounced;
	void *bounce_src;
	void *bounce_dst;
	dma_addr_t bounce_src_dma;
	dma_addr_t bounce_dst_dma;

	struct pfce_status_buf *status_buf;
	dma_addr_t status_buf_dma;
};

/**
 * struct pfce_stats - counters describing how well the engine is kept loaded
 * @push_depth: how many pushes carried 1..PFCE_BATCH_SIZE descriptors
 * @pushes: batches handed to the engine
 * @irqs: completion doorbells taken
 * @reaped: requests completed from the watermark
 * @enospc: times the producer found the ring full and asked for a retry
 * @slot_busy: times the producer found its slot still in use
 * @no_key_slot: transforms that found every engine key slot taken
 * @fallback: requests served in software, counted per pfce_fb_reason
 * @push_rt: successful round-trips per bucket, bucketed by pfce_lat_bucket()
 *
 * @fallback says how much of the traffic the engine never saw, and the
 * breakdown says whether that is worth acting on: "unaligned" and "too_big"
 * are properties of what the caller submits, while "no_key" points at the
 * eight key slots and "stopped" only moves across a suspend.
 *
 * @push_rt is what says whether the transport is worth attention. Measured on
 * dm-crypt at a 4 KB sector, the round-trip is around 11 us and the pushes
 * account for roughly a tenth of the elapsed time, so the engine itself and
 * the layers above the driver dominate. A distribution rather than a mean,
 * because an average cannot distinguish a uniformly slow transport from a
 * fast one that stalls occasionally, and those call for different fixes.
 *
 * Throughput is set by how many requests each push carries, because a push is a
 * synchronous round-trip to firmware. @push_depth is therefore the counter that
 * matters: a distribution weighted towards 1 means the engine is being fed one
 * request at a time and most of the batching is being wasted.
 *
 * @slot_busy should stay at zero: the occupancy bound is supposed to make that
 * case impossible, and the warning that goes with it only fires once, so this
 * is what says whether it happened again. Anything other than zero means the
 * ring accounting is wrong and the report should not be trusted.
 *
 * Everything except @enospc and @slot_busy is only ever touched by the
 * consumer, which is single-threaded, so those need no locking. The two
 * producer-side counters are incremented from any CPU.
 */
struct pfce_stats {
	u64 push_depth[PFCE_BATCH_SIZE + 1];
	u64 push_rt[PFCE_LAT_BUCKETS];
	u64 pushes;
	u64 irqs;
	u64 reaped;
	atomic64_t enospc;
	atomic64_t slot_busy;
	atomic64_t no_key_slot;
	atomic64_t fallback[PFCE_FB_REASONS];
};

/**
 * struct pfce_dev - per-device state
 * @dev: backing platform device
 * @engine: crypto engine serialising requests
 * @transport: MU transport and firmware protocol contexts
 * @hw_fifo_depth: depth of the engine internal request FIFO
 * @sw_ring: software request ring
 * @batch: descriptors staged in the MU packing area, not yet pushed
 * @since_irq: requests staged since one last asked for a doorbell
 * @inflight: requests handed to the engine, awaiting completion
 * @min_push_depth: free credit below which a new batch is not started
 * @consumer: single-threaded worker draining the ring
 * @key_slots: engine key slots currently held by a transform
 * @key_slots_dirty: slots holding a key that could not be erased
 * @key_slot_len: length of the key loaded in each slot
 * @stats: counters for the debugfs report
 * @debugfs: this device's debugfs directory
 * @tfms: transforms holding a key slot, so they can be reloaded after resume
 * @tfms_lock: protects @tfms
 * @lock: protects the ring indices and @key_slots
 */
struct pfce_dev {
	struct device *dev;
	struct crypto_engine *engine;

	struct {
		struct pfce_mu_ctx mu;

		/*
		 * Secure-enclave interface carrying the control messages.
		 * The engine shares its message unit with that interface,
		 * which owns the transmit and receive channels.
		 */
		void *se;
	} transport;

	u32 hw_fifo_depth;

	struct {
		struct pfce_sw_req *slot;
		u32 head;	/* where the producer adds */
		u32 tail;	/* where the consumer takes */

		/*
		 * A slot passes through five stages, and the two counters
		 * below cover different spans of that lifetime:
		 *
		 *   claim    map      stage     push      reap/unmap
		 *     |       |         |         |            |
		 *     |<--- @count ---->|         |            |
		 *     |<------------- @occupancy ------------->|
		 *
		 * @count is the backlog between the producer and the consumer:
		 * slots claimed but not yet staged into the packing area. It
		 * is raised at claim, before the descriptor is published, so
		 * it spans both the mapping window and the SR_QUEUED wait. The
		 * consumer uses it to decide whether anything might be ready
		 * to stage, and whether a burst has run out.
		 *
		 * @occupancy is how much of the ring is unavailable: every
		 * slot the producer has claimed that the reaper has not yet
		 * released. It stays raised while a request is staged, in
		 * flight, and being unmapped -- none of which @count covers.
		 * Admission must therefore test @occupancy; testing @count
		 * would read a near-empty backlog as a near-empty ring.
		 */
		u32 count;
		u32 occupancy;
	} sw_ring;

	/*
	 * Only the consumer touches this, so it needs no lock.
	 */
	struct {
		u32 slot;	/* next packing slot to fill */
		u32 mask;	/* slots filled so far */
		bool has_irq;	/* one of them asks for a doorbell */
		struct pfce_sw_req *sr[PFCE_BATCH_SIZE];
	} batch;

	/*
	 * Runs across batches, so it is not part of the staging state: the point
	 * is to space doorbells out over the request stream as a whole.
	 */
	u32 since_irq;

	/*
	 * Requests the engine has been given but has not finished. The ring is
	 * in push order, which is also completion order, so the reaper can walk
	 * it from the tail. It holds one more entry than the credit cap allows
	 * in flight, so a full ring never looks empty.
	 */
	struct {
		struct pfce_sw_req **ring;
		u32 ring_size;
		u32 head;	/* where the consumer appends */
		u32 tail;	/* where the reaper takes */
		u32 count;	/* handed over, not yet reaped */
		u32 credit;	/* how many may be in flight at once */
		u32 last_reaped_id;
	} inflight;

	/*
	 * Clamped to the credit at probe: a cap larger than the credit could
	 * never be met, and the gate it drives would then never let anything
	 * through.
	 */
	u32 min_push_depth;

	struct {
		struct workqueue_struct *wq;
		struct work_struct work;
	} consumer;

	/*
	 * The engine has a small fixed number of key slots, so they are
	 * tracked rather than handed out from a cursor: a transform that is
	 * freed gives its slot back, and the next one to set a key takes it.
	 *
	 * A slot whose key could not be erased stays set in @key_slots and is
	 * also recorded in @key_slots_dirty: the key is still in it, so it
	 * must not be handed out, but no transform owns it any more, so a
	 * later erase retries it. @key_slot_len is the length loaded in each
	 * slot, kept because the owning transform is gone by the time a retry
	 * needs to describe the slot to firmware; zero means the slot holds no
	 * key.
	 */
	DECLARE_BITMAP(key_slots, PFCE_MAX_KEY_SLOTS);
	DECLARE_BITMAP(key_slots_dirty, PFCE_MAX_KEY_SLOTS);
	u8 key_slot_len[PFCE_MAX_KEY_SLOTS];

	struct pfce_stats stats;
	struct dentry *debugfs;

	struct list_head tfms;
	struct mutex tfms_lock;	/* protects tfms */

	spinlock_t lock;	/* protects sw_ring indices and key_slots */
};

/**
 * struct pfce_cipher_ctx - per-transform state
 * @pfce: device the transform is bound to
 * @fallback: software skcipher used for requests the engine cannot take
 * @chain_mode: chaining mode this transform implements
 * @key_slot: engine key slot holding this transform's key
 * @slot_owned: true once @key_slot has been claimed and this transform linked
 *		into the device list
 * @key_valid: true while @key_slot holds exactly @key
 * @key: key material, kept so the slot can be reloaded after resume
 * @keylen: length of @key in bytes
 * @list: links this transform into the device's list
 *
 * @slot_owned and @key_valid are separate because they answer different
 * questions and do not fail together. @slot_owned says the slot belongs to
 * this transform and must be erased and returned when it is freed; it is set
 * once and cleared only at teardown. @key_valid says the engine copy of the
 * key can be trusted, and a failed load clears it while the slot stays owned.
 * Keeping teardown keyed to ownership rather than to key state is what stops a
 * failed load from stranding the transform on the device list or leaking its
 * slot.
 */
struct pfce_cipher_ctx {
	struct pfce_dev *pfce;
	struct crypto_skcipher *fallback;
	enum pfce_aes_chain_mode chain_mode;
	u8 key_slot;
	bool slot_owned;
	bool key_valid;

	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;

	struct list_head list;
};

/**
 * struct pfce_cipher_req_ctx - per-request state
 * @fallback_req: request used when running on @fallback
 * @use_fallback: true when this request must not be offloaded
 * @fb_reason: why it must not, valid only when @use_fallback is set
 * @encrypt: direction of the request
 *
 * @fallback_req must stay last: the transform reserves extra room behind it for
 * the fallback's own request context.
 */
struct pfce_cipher_req_ctx {
	bool use_fallback;
	enum pfce_fb_reason fb_reason;
	bool encrypt;
	struct skcipher_request fallback_req;
};

/**
 * struct pfce_skcipher_alg - one skcipher this driver can offer
 * @skcipher: algorithm handed to the crypto engine
 * @chain_mode: chaining mode its descriptors are built in
 * @pfce: device the algorithm runs on
 * @registered: true once the algorithm is live in /proc/crypto
 *
 * A transform reaches both @chain_mode and @pfce through the algorithm it was
 * created from, so neither has to be recovered from the algorithm name.
 *
 * @registered is what teardown walks, so an algorithm the device could not
 * offer is skipped rather than unregistered. It is per entry rather than a
 * count because the entries are filtered independently: a gap in the middle
 * of the table is normal.
 */
struct pfce_skcipher_alg {
	struct skcipher_engine_alg skcipher;
	enum pfce_aes_chain_mode chain_mode;
	struct pfce_dev *pfce;
	bool registered;
};

/*
 * True when request id a is newer than b. Ids advance in fixed steps across the
 * whole 32-bit range and wrap; the number in flight is tiny next to the 2^31
 * half-window, so a signed difference gives the right answer across a wrap.
 */
static bool pfce_id_after(u32 a, u32 b)
{
	return (s32)(a - b) > 0;
}

/*
 * Bucket a duration by the power of two microseconds it falls in, so bucket n
 * holds everything from 2^(n-1) to 2^n microseconds. Anything under a
 * microsecond lands in bucket 0.
 */
static u32 pfce_lat_bucket(u64 ns)
{
	u64 us = ns / NSEC_PER_USEC;

	if (!us)
		return 0;

	return umin(order_base_2(us + 1), PFCE_LAT_BUCKETS - 1);
}

/* Finalise a request from the crypto engine thread. */
static void pfce_finalize(struct crypto_engine *engine,
			  struct skcipher_request *req, int err)
{
	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, err);
	local_bh_enable();
}

/*
 * Completion doorbell, raised once the engine has finished a request that asked
 * for it. Runs in hard interrupt context.
 */
static void pfce_doorbell(void *data)
{
	struct pfce_dev *pfce = data;

	pfce->stats.irqs++;
	queue_work(pfce->consumer.wq, &pfce->consumer.work);
}

/*
 * Claim a key slot. Returns PFCE_MAX_KEY_SLOTS when the engine has none
 * left, which is not an error: the transform falls back to software.
 */
static u32 pfce_claim_key_slot(struct pfce_dev *pfce)
{
	u32 slot;

	guard(spinlock)(&pfce->lock);

	slot = find_first_zero_bit(pfce->key_slots, PFCE_MAX_KEY_SLOTS);
	if (slot < PFCE_MAX_KEY_SLOTS)
		__set_bit(slot, pfce->key_slots);

	return slot;
}

static void pfce_free_key_slot(struct pfce_dev *pfce, u32 slot)
{
	guard(spinlock)(&pfce->lock);

	__clear_bit(slot, pfce->key_slots);
}

static int pfce_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			   unsigned int keylen)
{
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct pfce_dev *pfce = ctx->pfce;
	bool claimed = false;
	u32 slot;
	int ret;

	if (keylen != AES_KEYSIZE_128 && keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;

	/*
	 * Keep the fallback usable whatever happens to the engine key, so a
	 * request can always be served.
	 */
	crypto_skcipher_clear_flags(ctx->fallback, CRYPTO_TFM_REQ_MASK);
	crypto_skcipher_set_flags(ctx->fallback,
				  crypto_skcipher_get_flags(tfm) &
				  CRYPTO_TFM_REQ_MASK);
	ret = crypto_skcipher_setkey(ctx->fallback, key, keylen);
	if (ret)
		return ret;

	/*
	 * A transform keeps its slot for its whole lifetime, so only claim one
	 * the first time a key is set; a re-key overwrites the slot in place.
	 */
	if (ctx->slot_owned) {
		slot = ctx->key_slot;
	} else {
		slot = pfce_claim_key_slot(pfce);
		if (slot >= PFCE_MAX_KEY_SLOTS) {
			/*
			 * Out of slots: the fallback is already keyed, so the
			 * transform still works, just without offload. Counted
			 * because it is silent otherwise, and it caps how many
			 * transforms can be offloaded at once.
			 */
			atomic64_inc(&pfce->stats.no_key_slot);
			dev_dbg(pfce->dev, "no free key slot, using fallback\n");
			return 0;
		}
		claimed = true;
	}

	ret = pfce_msg_load_key(pfce->transport.se, slot, key, keylen);
	if (ret) {
		/*
		 * Give a slot claimed above straight back: nothing was written
		 * to it, and holding it would lose it for the lifetime of the
		 * device. A re-key that fails keeps its slot, because the key
		 * already in it is still the one this transform owns.
		 *
		 * Either way the engine no longer holds a key this transform
		 * can use, so only the validity is dropped. The ownership is
		 * left exactly as it was: clearing it for a re-key would strand
		 * the transform on the device list with a slot nothing returns.
		 */
		if (claimed)
			pfce_free_key_slot(pfce, slot);
		ctx->key_valid = false;
		return ret;
	}

	/*
	 * The engine loses its key slots when it is powered down, and firmware
	 * offers no way to read one back, so keep the material here to reload it
	 * on resume. Without it a transform would come back pointing at an empty
	 * slot and quietly produce wrong results.
	 */
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;

	ctx->key_slot = slot;

	/*
	 * Recorded per slot as well as per transform: an erase that has to be
	 * retried happens after the owning transform is gone, and the retry
	 * still has to tell firmware how long the key in the slot is.
	 */
	pfce->key_slot_len[slot] = keylen;

	/*
	 * Linked once, when the slot is first claimed. Keyed to ownership
	 * rather than to key validity, so a re-key after a failed load does
	 * not add an already-linked transform a second time.
	 */
	if (!ctx->slot_owned) {
		ctx->slot_owned = true;

		guard(mutex)(&pfce->tfms_lock);
		list_add_tail(&ctx->list, &pfce->tfms);
	}

	ctx->key_valid = true;

	return 0;
}

/*
 * Describe the payload to the engine. A descriptor names one input and one
 * output buffer, so a scatterlist that does not map to a single segment is
 * copied through the per-slot bounce buffers instead.
 */
/* True when the engine can name this buffer in a descriptor. */
static bool pfce_addressable(dma_addr_t addr, u32 len)
{
	return (u64)addr + len <= PFCE_4G_BOUNDARY;
}

static int pfce_map_request(struct pfce_dev *pfce, struct pfce_sw_req *sr,
			    struct skcipher_request *req)
{
	int src_nents, dst_nents;

	/*
	 * An in-place request hands the same scatterlist in as both source and
	 * destination. Mapping it twice would hand out two bounce allocations
	 * for one buffer while only one of them is ever named in the descriptor
	 * and only one is ever unmapped, so map it once, bidirectionally, and
	 * remember that a single unmap settles it.
	 */
	sr->inplace = req->src == req->dst;

	if (sr->inplace) {
		src_nents = dma_map_sg(pfce->dev, req->src, sg_nents(req->src),
				       DMA_BIDIRECTIONAL);
		if (!src_nents)
			return -ENOMEM;

		dst_nents = src_nents;
	} else {
		src_nents = dma_map_sg(pfce->dev, req->src, sg_nents(req->src),
				       DMA_TO_DEVICE);
		if (!src_nents)
			return -ENOMEM;

		dst_nents = dma_map_sg(pfce->dev, req->dst, sg_nents(req->dst),
				       DMA_FROM_DEVICE);
		if (!dst_nents) {
			dma_unmap_sg(pfce->dev, req->src, src_nents,
				     DMA_TO_DEVICE);
			return -ENOMEM;
		}
	}

	if (src_nents == 1 && dst_nents == 1 &&
	    pfce_addressable(sg_dma_address(req->src), req->cryptlen) &&
	    pfce_addressable(sg_dma_address(req->dst), req->cryptlen)) {
		sr->src_nents = src_nents;
		sr->dst_nents = dst_nents;
		sr->src_dma = sg_dma_address(req->src);
		sr->dst_dma = sg_dma_address(req->dst);

		return 0;
	}

	/*
	 * Either fragmented or out of the engine's reach, so the mappings are of
	 * no use. Drop them and gather the payload into the buffers that are
	 * already mapped, contiguous and known to be addressable.
	 */
	if (sr->inplace) {
		dma_unmap_sg(pfce->dev, req->src, src_nents, DMA_BIDIRECTIONAL);
	} else {
		dma_unmap_sg(pfce->dev, req->dst, dst_nents, DMA_FROM_DEVICE);
		dma_unmap_sg(pfce->dev, req->src, src_nents, DMA_TO_DEVICE);
	}

	scatterwalk_map_and_copy(sr->bounce_src, req->src, 0, req->cryptlen, 0);
	dma_sync_single_for_device(pfce->dev, sr->bounce_src_dma,
				   req->cryptlen, DMA_TO_DEVICE);

	sr->src_dma = sr->bounce_src_dma;
	sr->dst_dma = sr->bounce_dst_dma;
	sr->bounced = true;

	return 0;
}

/*
 * Advance the counter block a finished CTR request leaves behind, so the next
 * request on the same transform carries on where this one stopped.
 *
 * Firmware takes the initial counter block and never reports the one it ended
 * on, so it is recomputed here: the engine steps the counter once per block,
 * and the payload is a whole number of blocks because anything else is sent to
 * the fallback. The whole 128-bit block is treated as one big-endian integer,
 * which is what the crypto API expects of ctr(aes) and what the generic
 * implementation does.
 *
 * Only for a request that succeeded. A failed one has no defined end state,
 * and leaving the counter alone keeps a caller that ignores the error from
 * encrypting the next payload under a counter the engine may already have
 * used.
 */
static void pfce_ctr_advance_iv(struct skcipher_request *req)
{
	u64 carry = req->cryptlen / AES_BLOCK_SIZE;
	u8 *ctr = req->iv;
	int i;

	for (i = AES_BLOCK_SIZE - 1; i >= 0 && carry; i--) {
		carry += ctr[i];
		ctr[i] = carry;
		carry >>= 8;
	}
}

/* Release the mappings a slot holds and return it to the ring. */
static void pfce_release_slot(struct pfce_dev *pfce, struct pfce_sw_req *sr)
{
	if (sr->bounced) {
		dma_sync_single_for_cpu(pfce->dev, sr->bounce_dst_dma,
					sr->req->cryptlen, DMA_FROM_DEVICE);
		scatterwalk_map_and_copy(sr->bounce_dst, sr->req->dst, 0,
					 sr->req->cryptlen, 1);
		sr->bounced = false;
	} else if (sr->inplace) {
		/*
		 * One bidirectional mapping covers both directions, so it is
		 * released once. Unmapping it twice would return the same
		 * bounce slots to the allocator twice.
		 */
		dma_unmap_sg(pfce->dev, sr->req->src, sr->src_nents,
			     DMA_BIDIRECTIONAL);
	} else {
		dma_unmap_sg(pfce->dev, sr->req->dst, sr->dst_nents,
			     DMA_FROM_DEVICE);
		dma_unmap_sg(pfce->dev, sr->req->src, sr->src_nents,
			     DMA_TO_DEVICE);
	}

	/*
	 * Marking the slot free is what allows the producer to claim it again,
	 * so it has to happen under the lock the producer inspects it under, and
	 * only once the mappings are gone. Dropping the occupancy here rather
	 * than when the descriptor left the in-flight ring is what keeps the
	 * producer from reclaiming a slot that is still being unmapped.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		sr->req = NULL;
		sr->state = SR_FREE;
		pfce->sw_ring.occupancy--;
	}
}

/*
 * Take the request at the ring tail and stage its descriptor in the next
 * packing slot. Returns false when there is nothing ready to stage.
 */
static bool pfce_stage_one(struct pfce_dev *pfce)
{
	struct pfce_sw_req *sr;
	u8 flag;

	scoped_guard(spinlock_irqsave, &pfce->lock) {
		if (!pfce->sw_ring.count)
			return false;

		/*
		 * Requests already staged are not in flight yet but will be once
		 * the batch is pushed, so they have to be counted against the
		 * credit too. Without that a full batch could overshoot the cap
		 * and overrun the in-flight ring.
		 */
		if (pfce->inflight.count + pfce->batch.slot >=
		    pfce->inflight.credit)
			return false;

		/*
		 * Credit is released in lumps when a reap runs, and consumed one
		 * request at a time. Staging into the last few free slots therefore
		 * produces a batch that is short for no reason: waiting for the next
		 * reap costs nothing, because it is already guaranteed to run while
		 * anything is in flight, and it frees a whole lump at once.
		 *
		 * Only applies before anything is staged. A batch that has
		 * already started is never held back here, so no request is
		 * left sitting in the packing area.
		 */
		if (!pfce->batch.slot &&
		    pfce->inflight.credit - pfce->inflight.count <
		    pfce->min_push_depth)
			return false;

		sr = &pfce->sw_ring.slot[pfce->sw_ring.tail];

		/*
		 * The producer publishes a slot only once it is fully set up, so
		 * a tail that is not queued yet means there is nothing to do.
		 */
		if (sr->state != SR_QUEUED)
			return false;

		sr->state = SR_INFLIGHT;
		pfce->sw_ring.tail = (pfce->sw_ring.tail + 1) %
				     PFCE_SW_FIFO_DEPTH;
		pfce->sw_ring.count--;
	}

	/*
	 * Space doorbells out across the request stream. Correctness does not
	 * depend on where they land, because completion is decided by the id
	 * firmware publishes, so this only trades how promptly a finished
	 * request is noticed against how often the engine interrupts.
	 */
	if (pfce->since_irq >= PFCE_IRQ_COALESCE) {
		flag = PFCE_FLAG_POP_IRQ;
		pfce->batch.has_irq = true;
		pfce->since_irq = 0;
	} else {
		flag = PFCE_FLAG_POP;
		pfce->since_irq++;
	}

	pfce_msg_aes_pack(&pfce->transport.mu, sr->chain_mode, sr->encrypt,
			  sr->key_slot, sr->req->iv, sr->src_dma, sr->dst_dma,
			  sr->req->cryptlen, pfce->batch.slot, flag, sr->status_buf,
			  sr->status_buf_dma);

	pfce->batch.sr[pfce->batch.slot] = sr;
	pfce->batch.mask |= BIT(pfce->batch.slot);
	pfce->batch.slot++;

	return true;
}

/* Submit the staged descriptors and complete them once the engine is done. */
static void pfce_flush_batch(struct pfce_dev *pfce)
{
	u32 last = pfce->batch.slot - 1;
	bool tail_of_burst;
	ktime_t start;
	u32 last_id;
	u32 i;
	int ret;

	if (!pfce->batch.slot)
		return;

	/*
	 * With doorbells spaced out, a batch may carry none at all. That is fine
	 * while more requests are coming, since a later one will ask for it, but
	 * the last batch of a burst would have nothing left to prompt the engine
	 * and its requests would sit unnoticed. Force one onto the final
	 * descriptor when nothing else is waiting to be staged.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock)
		tail_of_burst = !pfce->batch.has_irq && !pfce->sw_ring.count;

	/*
	 * A request queued just after this reads the count will queue the worker
	 * itself, so the doorbell it needs is still arranged either way.
	 */
	if (tail_of_burst) {
		pfce_msg_set_irq(&pfce->transport.mu, last);
		pfce->since_irq = 0;
	}

	/*
	 * Timed because the batch depth has a ceiling, so the round-trip is
	 * the only part of a push that can still be reduced. Measured here
	 * rather than inside the transport to keep the statistics in one
	 * place; the few register reads that follow the wait are far below one
	 * bucket width.
	 */
	start = ktime_get();

	ret = pfce_msg_push(pfce->transport.se, pfce->batch.mask, &last_id);

	if (ret) {
		/* Never reached the engine: fail the batch here. */
		for (i = 0; i < pfce->batch.slot; i++) {
			struct pfce_sw_req *sr = pfce->batch.sr[i];
			struct skcipher_request *req = sr->req;

			pfce_release_slot(pfce, sr);
			pfce_finalize(pfce->engine, req, ret);
		}
		goto done;
	}

	/*
	 * Only timed for a push that landed, so the histogram and @pushes
	 * describe the same set and the shares below add up.
	 */
	pfce->stats.push_rt[pfce_lat_bucket(ktime_to_ns(ktime_sub(ktime_get(),
								 start)))]++;
	pfce->stats.pushes++;
	pfce->stats.push_depth[pfce->batch.slot]++;

	/*
	 * Firmware reports the id of the last request in the batch. Ids advance
	 * by a fixed step in push order, so the rest follow by stepping back.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		for (i = 0; i < pfce->batch.slot; i++) {
			struct pfce_sw_req *sr = pfce->batch.sr[i];

			sr->req_id = last_id - (pfce->batch.slot - 1 - i) *
					       PFCE_REQID_STEP;

			pfce->inflight.ring[pfce->inflight.head] = sr;
			pfce->inflight.head = (pfce->inflight.head + 1) %
					      pfce->inflight.ring_size;
			pfce->inflight.count++;
		}
	}

done:
	pfce->batch.slot = 0;
	pfce->batch.mask = 0;
	pfce->batch.has_irq = false;
}

/*
 * Complete every request the engine has finished. Firmware publishes the id of
 * the last one it completed, and it completes them in push order, so everything
 * in the in-flight ring up to that id is done.
 */
static void pfce_reap(struct pfce_dev *pfce)
{
	u32 done_id = pfce_msg_done_id(&pfce->transport.mu);

	for (;;) {
		struct skcipher_request *req;
		struct pfce_sw_req *sr;
		int err = 0;

		scoped_guard(spinlock_irqsave, &pfce->lock) {
			if (!pfce->inflight.count)
				return;

			sr = pfce->inflight.ring[pfce->inflight.tail];

			/* Reached one the engine has not finished yet. */
			if (pfce_id_after(sr->req_id, done_id))
				return;

			pfce->inflight.tail = (pfce->inflight.tail + 1) %
					      pfce->inflight.ring_size;
			pfce->inflight.count--;
			pfce->inflight.last_reaped_id = sr->req_id;
		}

		/*
		 * Firmware writes a status buffer only when that request fails,
		 * so anything other than the preset success value is an error.
		 * Each request carries its own, so one failure does not taint
		 * the requests around it.
		 */
		if (sr->status_buf->status_code != PFCE_PACK_MSG_STATUS_SUCCESS) {
			dev_err(pfce->dev,
				"request failed: status 0x%x, error info 0x%x\n",
				sr->status_buf->status_code,
				sr->status_buf->error_info);
			err = -EIO;
		}

		pfce->stats.reaped++;

		/*
		 * The counter block is part of the caller's state for a stream
		 * mode, so it has to be moved on before the request is handed
		 * back. Done only on success, and only once the status has been
		 * read, so a failed request leaves it untouched.
		 */
		if (!err && sr->chain_mode == PFCE_AES_CHAIN_CTR)
			pfce_ctr_advance_iv(sr->req);

		req = sr->req;
		pfce_release_slot(pfce, sr);
		pfce_finalize(pfce->engine, req, err);
	}
}

/*
 * Drain the ring, pushing up to PFCE_BATCH_SIZE requests at a time. Runs on an
 * ordered workqueue, so there is only ever one instance of it, which makes it
 * the sole consumer of the ring tail and of the MU packing area.
 */
static void pfce_consumer_work(struct work_struct *work)
{
	struct pfce_dev *pfce = container_of(work, struct pfce_dev,
					     consumer.work);

	/* Reap first: it frees the credit the staging below needs. */
	pfce_reap(pfce);

	while (pfce_stage_one(pfce)) {
		if (pfce->batch.slot == PFCE_BATCH_SIZE)
			pfce_flush_batch(pfce);
	}

	/* Nothing left to stage: submit whatever is still held back. */
	pfce_flush_batch(pfce);

	/*
	 * A doorbell that arrived while this was running did not queue the work
	 * again, because an ordered workqueue does not re-run an executing item.
	 * Re-read the finished id and requeue if the engine moved on, so a
	 * completion is never left stranded.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		if (!pfce->inflight.count)
			return;
	}

	if (pfce_id_after(pfce_msg_done_id(&pfce->transport.mu),
			  pfce->inflight.last_reaped_id))
		queue_work(pfce->consumer.wq, &pfce->consumer.work);
}

/*
 * Run a request on the software fallback. The fallback is a synchronous
 * implementation, so the request is done by the time this returns.
 */
static int pfce_fallback_crypt(struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct pfce_cipher_req_ctx *rctx = skcipher_request_ctx(req);

	atomic64_inc(&ctx->pfce->stats.fallback[rctx->fb_reason]);

	skcipher_request_set_tfm(&rctx->fallback_req, ctx->fallback);
	skcipher_request_set_callback(&rctx->fallback_req, req->base.flags,
				      NULL, NULL);
	skcipher_request_set_crypt(&rctx->fallback_req, req->src, req->dst,
				   req->cryptlen, req->iv);

	return rctx->encrypt ?
	       crypto_skcipher_encrypt(&rctx->fallback_req) :
	       crypto_skcipher_decrypt(&rctx->fallback_req);
}

/*
 * Hand a request to the consumer. Runs in the crypto engine thread; it maps the
 * request, puts it in the ring and returns without waiting for the engine.
 */
static int pfce_skcipher_do_one_req(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = skcipher_request_cast(areq);
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct pfce_cipher_req_ctx *rctx = skcipher_request_ctx(req);
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct pfce_dev *pfce = ctx->pfce;
	struct pfce_sw_req *sr;
	int ret;

	if (rctx->use_fallback) {
		pfce_finalize(engine, req, pfce_fallback_crypt(req));
		return 0;
	}

	/* Claim a slot. */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		sr = &pfce->sw_ring.slot[pfce->sw_ring.head];

		/*
		 * Admit against how much of the ring is in use, not against how
		 * far ahead the producer has run. A slot stays in use from here
		 * until the reaper has unmapped it, so the occupancy is what
		 * says whether there is room; the queued count has already
		 * dropped the staged and in-flight ones.
		 */
		if (pfce->sw_ring.occupancy >= PFCE_SW_FIFO_DEPTH) {
			/*
			 * Ring full. Returning -ENOSPC makes the crypto engine
			 * put the request back at the head of its queue and
			 * retry it, which preserves order. Kick the consumer as
			 * well, so progress does not depend on another request
			 * arriving.
			 */
			atomic64_inc(&pfce->stats.enospc);
			queue_work(pfce->consumer.wq, &pfce->consumer.work);
			return -ENOSPC;
		}

		/*
		 * With the occupancy counted for a slot's whole lifetime, the
		 * head cannot land on a slot that is still in use. If it does,
		 * the accounting is wrong somewhere: say so, and back off
		 * rather than overwrite a live descriptor, which would leave
		 * the reaper unmapping a scatterlist this request has replaced.
		 */
		if (WARN_ONCE(sr->state != SR_FREE,
			      "pfce: slot %u in state %d, occupancy %u\n",
			      pfce->sw_ring.head, sr->state,
			      pfce->sw_ring.occupancy)) {
			/*
			 * Counted separately from the ring-full case: that one
			 * is ordinary backpressure, this one is a bug. The
			 * warning above only fires once, so the counter is
			 * what shows whether it kept happening.
			 */
			atomic64_inc(&pfce->stats.slot_busy);
			queue_work(pfce->consumer.wq, &pfce->consumer.work);
			return -ENOSPC;
		}

		sr->req = req;
		sr->encrypt = rctx->encrypt;
		sr->chain_mode = ctx->chain_mode;
		sr->key_slot = ctx->key_slot;

		pfce->sw_ring.head = (pfce->sw_ring.head + 1) %
				     PFCE_SW_FIFO_DEPTH;
		pfce->sw_ring.count++;
		pfce->sw_ring.occupancy++;
	}

	ret = pfce_map_request(pfce, sr, req);
	if (ret)
		goto err_drop_slot;

	/*
	 * Publish the slot only now that it is fully described, so the consumer
	 * never sees a half-built descriptor.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock)
		sr->state = SR_QUEUED;

	queue_work(pfce->consumer.wq, &pfce->consumer.work);

	return 0;

err_drop_slot:
	/*
	 * The slot was never published, and this is still the most recently
	 * claimed one, so it can simply be given back.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		pfce->sw_ring.head = (pfce->sw_ring.head + PFCE_SW_FIFO_DEPTH - 1) %
				     PFCE_SW_FIFO_DEPTH;
		pfce->sw_ring.count--;
		pfce->sw_ring.occupancy--;
		sr->req = NULL;
		sr->state = SR_FREE;
	}

	pfce_finalize(engine, req, ret);

	return 0;
}

static int pfce_skcipher_crypt(struct skcipher_request *req, bool encrypt)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct pfce_cipher_req_ctx *rctx = skcipher_request_ctx(req);
	int ret;

	rctx->encrypt = encrypt;

	/*
	 * Fall back when the engine cannot serve the request: no key installed,
	 * a length that is not a whole number of blocks, or a payload beyond
	 * what one descriptor can describe. The reason is recorded so the
	 * report can say which of them is costing the offload.
	 *
	 * The block-alignment gate applies to a stream mode too, even though
	 * its caller is free to submit any length: the engine only ever
	 * processes whole blocks, and a CTR request with a short final block
	 * would have to be split into an offloaded head and a software tail
	 * that share a counter. Sending the whole request to the fallback
	 * keeps the counter in one place, at the cost of offloading nothing
	 * when the length is not a multiple of the block size.
	 *
	 * An empty request is handed to the fallback as well. There is nothing
	 * for the engine to do, and a descriptor declaring a zero-length
	 * payload is not something firmware is specified to accept.
	 */
	rctx->use_fallback = true;
	if (!ctx->key_valid)
		rctx->fb_reason = PFCE_FB_NO_KEY;
	else if (!req->cryptlen || !IS_ALIGNED(req->cryptlen, AES_BLOCK_SIZE))
		rctx->fb_reason = PFCE_FB_UNALIGNED;
	else if (req->cryptlen > PFCE_MAX_BUFFER_SIZE)
		rctx->fb_reason = PFCE_FB_TOO_BIG;
	else
		rctx->use_fallback = false;

	ret = crypto_transfer_skcipher_request_to_engine(ctx->pfce->engine, req);

	/*
	 * The engine is stopped while the system is suspended, and says so by
	 * refusing the request. Serve it from the fallback, which is what keeps
	 * the algorithm usable while the hardware is not there.
	 */
	if (ret == -ESHUTDOWN) {
		rctx->fb_reason = PFCE_FB_STOPPED;
		return pfce_fallback_crypt(req);
	}

	return ret;
}

static int pfce_skcipher_encrypt(struct skcipher_request *req)
{
	return pfce_skcipher_crypt(req, true);
}

static int pfce_skcipher_decrypt(struct skcipher_request *req)
{
	return pfce_skcipher_crypt(req, false);
}

static int pfce_cra_init(struct crypto_skcipher *tfm)
{
	struct skcipher_alg *alg = crypto_skcipher_alg(tfm);
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	const char *name = crypto_tfm_alg_name(&tfm->base);
	struct pfce_skcipher_alg *p_skc_alg;
	struct skcipher_engine_alg *ealg;

	ealg = container_of(alg, struct skcipher_engine_alg, base);
	p_skc_alg = container_of(ealg, struct pfce_skcipher_alg, skcipher);
	ctx->pfce = p_skc_alg->pfce;
	ctx->chain_mode = p_skc_alg->chain_mode;

	ctx->fallback = crypto_alloc_skcipher(name, 0, CRYPTO_ALG_ASYNC |
					      CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(ctx->fallback))
		return dev_err_probe(ctx->pfce->dev, PTR_ERR(ctx->fallback),
				     "failed to allocate %s fallback\n", name);

	crypto_skcipher_set_reqsize(tfm, sizeof(struct pfce_cipher_req_ctx) +
				    crypto_skcipher_reqsize(ctx->fallback));

	return 0;
}

/*
 * Overwrite a key slot with an all-zero key. Firmware offers no delete
 * command, so overwriting is how a slot is retired: a slot released without
 * it would keep live key material in engine RAM for whoever claims it next.
 */
static int pfce_wipe_key_slot(struct pfce_dev *pfce, u32 slot)
{
	u8 zeros[AES_MAX_KEY_SIZE] = {};
	int ret;

	ret = pfce_msg_load_key(pfce->transport.se, slot, zeros,
				pfce->key_slot_len[slot]);
	if (ret)
		return ret;

	/*
	 * The slot holds zeros now, so there is no length left to remember.
	 * Cleared only on success: a wipe that failed has to be retried, and
	 * the retry still needs the length to describe the slot.
	 */
	pfce->key_slot_len[slot] = 0;

	return 0;
}

/*
 * Retry the slots an earlier erase could not clear. Called once an erase has
 * succeeded, which says firmware is answering again, so the slots that failed
 * before are worth another attempt. One that fails again simply stays dirty
 * for the next time.
 *
 * The dirty set is sampled under the lock and the messages are sent outside
 * it, because sending one sleeps.
 */
static void pfce_retry_dirty_slots(struct pfce_dev *pfce)
{
	DECLARE_BITMAP(dirty, PFCE_MAX_KEY_SLOTS);
	u32 slot;

	scoped_guard(spinlock, &pfce->lock)
		bitmap_copy(dirty, pfce->key_slots_dirty, PFCE_MAX_KEY_SLOTS);

	for_each_set_bit(slot, dirty, PFCE_MAX_KEY_SLOTS) {
		if (pfce_wipe_key_slot(pfce, slot))
			continue;

		dev_dbg(pfce->dev, "recovered key slot %u\n", slot);

		scoped_guard(spinlock, &pfce->lock) {
			__clear_bit(slot, pfce->key_slots_dirty);
			__clear_bit(slot, pfce->key_slots);
		}
	}
}

/* Erase a key slot and give it back. */
static void pfce_erase_key_slot(struct pfce_dev *pfce, u32 slot)
{
	int ret;

	ret = pfce_wipe_key_slot(pfce, slot);
	if (ret) {
		/*
		 * The key is still in the slot, so it must not be handed out.
		 * Leave it marked busy and record it as dirty: no transform
		 * owns it any more, so the next erase and the next resume both
		 * retry it. There is no caller to report this to, so say so
		 * here.
		 */
		scoped_guard(spinlock, &pfce->lock)
			__set_bit(slot, pfce->key_slots_dirty);

		dev_err(pfce->dev, "failed to erase key slot %u: %d\n",
			slot, ret);
		return;
	}

	pfce_free_key_slot(pfce, slot);

	/* Firmware is answering, so sweep up anything left behind earlier. */
	pfce_retry_dirty_slots(pfce);
}

static void pfce_cra_exit(struct crypto_skcipher *tfm)
{
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);

	/*
	 * Reached only once the crypto API has dropped the last reference to
	 * this transform, so nothing of ours can still be in flight for it and
	 * the slot is free to erase. Unlinking first keeps a concurrent resume
	 * from reloading a key that is about to be wiped.
	 *
	 * Gated on ownership, not on key validity: a slot whose key failed to
	 * load is still owned, and still holds whatever was in it, so it has
	 * to be erased and returned here like any other.
	 */
	if (ctx->slot_owned) {
		scoped_guard(mutex, &ctx->pfce->tfms_lock)
			list_del(&ctx->list);

		pfce_erase_key_slot(ctx->pfce, ctx->key_slot);
	}

	memzero_explicit(ctx->key, sizeof(ctx->key));
	crypto_free_skcipher(ctx->fallback);
}

/*
 * Algorithms this driver can offer. Only what distinguishes one entry from
 * another is spelled out here; everything the entries share is filled in by
 * pfce_skcipher_alg_init() at probe, so an entry cannot drift from the rest
 * by forgetting a field.
 *
 * ECB declares no ivsize, which is what stops the crypto API from handing
 * those transforms an IV and what keeps the generic tests from expecting one
 * back.
 *
 * CTR declares a block size of one, because it is a stream mode: a caller may
 * submit any length, and only the engine insists on whole blocks. An entry
 * that leaves cra_blocksize at zero gets the AES block size instead, so the
 * block modes do not have to repeat it.
 */
static struct pfce_skcipher_alg pfce_driver_algs[] = {
	{
		.skcipher.base = {
			.base = {
				.cra_name = "ecb(aes)",
				.cra_driver_name = "ecb-aes-pfce",
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
		},
		.chain_mode = PFCE_AES_CHAIN_ECB,
	},
	{
		.skcipher.base = {
			.base = {
				.cra_name = "cbc(aes)",
				.cra_driver_name = "cbc-aes-pfce",
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
		},
		.chain_mode = PFCE_AES_CHAIN_CBC,
	},
	{
		.skcipher.base = {
			.base = {
				.cra_name = "ctr(aes)",
				.cra_driver_name = "ctr-aes-pfce",
				.cra_blocksize = 1,
			},
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
			.chunksize = AES_BLOCK_SIZE,
		},
		.chain_mode = PFCE_AES_CHAIN_CTR,
	},
};

/*
 * Fill in the parts of an algorithm that are the same for every entry. Split
 * out from the table so the table says only what is specific to each
 * algorithm, and so a new entry picks all of this up by construction.
 */
static void pfce_skcipher_alg_init(struct pfce_skcipher_alg *t_alg)
{
	struct skcipher_alg *alg = &t_alg->skcipher.base;

	alg->base.cra_module = THIS_MODULE;
	alg->base.cra_priority = PFCE_CRYPT_PRIORITY;

	/*
	 * Only defaulted, not forced: a stream mode declares its own block
	 * size of one in the table and must keep it.
	 */
	if (!alg->base.cra_blocksize)
		alg->base.cra_blocksize = AES_BLOCK_SIZE;

	alg->base.cra_ctxsize = sizeof(struct pfce_cipher_ctx);
	alg->base.cra_flags |= CRYPTO_ALG_ASYNC | CRYPTO_ALG_NEED_FALLBACK;

	alg->setkey = pfce_aes_setkey;
	alg->encrypt = pfce_skcipher_encrypt;
	alg->decrypt = pfce_skcipher_decrypt;
	alg->init = pfce_cra_init;
	alg->exit = pfce_cra_exit;

	t_alg->skcipher.op.do_one_request = pfce_skcipher_do_one_req;
}

/*
 * Report how well the engine is being kept loaded. The depth distribution is
 * the useful part: a push is a synchronous round-trip, so the average number of
 * requests per push is what bounds throughput.
 */
static int pfce_stats_show(struct seq_file *sf, void *data)
{
	struct pfce_dev *pfce = sf->private;
	u64 pushes = pfce->stats.pushes;
	u64 requests = 0;
	u64 fallback = 0;
	u32 used, dirty;
	u32 i;

	seq_printf(sf, "credit\t\t%u\n", pfce->inflight.credit);
	seq_printf(sf, "min_depth\t%u\n", pfce->min_push_depth);
	seq_printf(sf, "pushes\t\t%llu\n", pushes);
	seq_printf(sf, "irqs\t\t%llu\n", pfce->stats.irqs);
	seq_printf(sf, "reaped\t\t%llu\n", pfce->stats.reaped);
	seq_printf(sf, "enospc\t\t%lld\n", atomic64_read(&pfce->stats.enospc));
	seq_printf(sf, "slot_busy\t%lld\n",
		   atomic64_read(&pfce->stats.slot_busy));

	/*
	 * Derived from the allocator rather than counted alongside it, so the
	 * two cannot disagree. @no_key_slot is the one worth watching: it says
	 * a transform was denied offload because all eight were taken.
	 */
	scoped_guard(spinlock, &pfce->lock) {
		used = bitmap_weight(pfce->key_slots, PFCE_MAX_KEY_SLOTS);
		dirty = bitmap_weight(pfce->key_slots_dirty,
				      PFCE_MAX_KEY_SLOTS);
	}

	seq_printf(sf, "key_slots\t%u free of %u\n",
		   PFCE_MAX_KEY_SLOTS - used, PFCE_MAX_KEY_SLOTS);
	if (dirty)
		seq_printf(sf, "  leaked\t%u\n", dirty);
	seq_printf(sf, "no_key_slot\t%lld\n",
		   atomic64_read(&pfce->stats.no_key_slot));

	for (i = 0; i < PFCE_FB_REASONS; i++)
		fallback += atomic64_read(&pfce->stats.fallback[i]);

	seq_printf(sf, "fallback\t%llu\n", fallback);

	/*
	 * Broken down because the total says only how much the engine never
	 * saw, not whether anything can be done about it. Empty reasons are
	 * skipped so the ones that are actually firing stand out.
	 */
	for (i = 0; i < PFCE_FB_REASONS; i++) {
		u64 n = atomic64_read(&pfce->stats.fallback[i]);

		if (!n)
			continue;

		seq_printf(sf, "  %-9s\t%llu\t%llu%%\n",
			   pfce_fb_reason_name[i], n, n * 100 / fallback);
	}

	for (i = 1; i <= PFCE_BATCH_SIZE; i++)
		requests += i * pfce->stats.push_depth[i];

	seq_puts(sf, "push_depth\n");
	for (i = 1; i <= PFCE_BATCH_SIZE; i++) {
		u64 n = pfce->stats.push_depth[i];

		seq_printf(sf, "  d%u\t\t%llu\t%llu%%\n", i, n,
			   pushes ? n * 100 / pushes : 0);
	}

	/*
	 * Printed in hundredths rather than as a fraction: the batch size is the
	 * ceiling, so the distance from it says how much of each round-trip is
	 * being wasted.
	 */
	seq_printf(sf, "avg_depth\t%llu.%02llu of %u\n",
		   pushes ? requests / pushes : 0,
		   pushes ? requests * 100 / pushes % 100 : 0,
		   PFCE_BATCH_SIZE);

	/*
	 * Printed as a distribution rather than a mean: an average cannot tell
	 * a transport that is uniformly slow from one that is fast but stalls
	 * now and then, and the two want different fixes. Empty buckets are
	 * skipped so the useful range stands out.
	 */
	seq_puts(sf, "push_rt\n");
	for (i = 0; i < PFCE_LAT_BUCKETS; i++) {
		u64 n = pfce->stats.push_rt[i];

		if (!n)
			continue;

		if (i)
			seq_printf(sf, "  %lu-%luus\t%llu\t%llu%%\n", 1UL << (i - 1),
				   1UL << i, n, pushes ? n * 100 / pushes : 0);
		else
			seq_printf(sf, "  <1us\t\t%llu\t%llu%%\n", n,
				   pushes ? n * 100 / pushes : 0);
	}

	return 0;
}

static int pfce_stats_open(struct inode *inode, struct file *file)
{
	return single_open(file, pfce_stats_show, inode->i_private);
}

/*
 * Clear the counters, so a measurement can be taken over a chosen interval
 * rather than over the whole lifetime of the device. Any write does it; what
 * was written is not inspected.
 *
 * The counters are only ever read for reporting, and a torn count would at
 * worst misreport one sample, so this does not serialise against the consumer
 * updating them.
 */
static ssize_t pfce_stats_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct seq_file *sf = file->private_data;
	struct pfce_dev *pfce = sf->private;
	u32 i;

	memset(pfce->stats.push_depth, 0, sizeof(pfce->stats.push_depth));
	memset(pfce->stats.push_rt, 0, sizeof(pfce->stats.push_rt));
	pfce->stats.pushes = 0;
	pfce->stats.irqs = 0;
	pfce->stats.reaped = 0;
	atomic64_set(&pfce->stats.enospc, 0);
	atomic64_set(&pfce->stats.slot_busy, 0);
	atomic64_set(&pfce->stats.no_key_slot, 0);

	for (i = 0; i < PFCE_FB_REASONS; i++)
		atomic64_set(&pfce->stats.fallback[i], 0);

	return count;
}

static const struct file_operations pfce_stats_fops = {
	.owner = THIS_MODULE,
	.open = pfce_stats_open,
	.read = seq_read,
	.write = pfce_stats_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void pfce_debugfs_init(struct pfce_dev *pfce)
{
	if (!IS_ENABLED(CONFIG_DEBUG_FS))
		return;

	pfce->debugfs = debugfs_create_dir(dev_name(pfce->dev), NULL);
	debugfs_create_file("stats", 0644, pfce->debugfs, pfce,
			    &pfce_stats_fops);
}

/*
 * Allocate the ring and give every slot its own status buffer, so a slot can be
 * reused as soon as its request is finished.
 */
static int pfce_alloc_sw_ring(struct pfce_dev *pfce)
{
	struct pfce_status_buf *status_buf;
	dma_addr_t status_buf_dma;
	u32 i;

	pfce->sw_ring.slot = devm_kcalloc(pfce->dev, PFCE_SW_FIFO_DEPTH,
					  sizeof(*pfce->sw_ring.slot),
					  GFP_KERNEL);
	if (!pfce->sw_ring.slot)
		return -ENOMEM;

	/*
	 * One coherent allocation carved up across the slots: the buffers are
	 * tiny, so allocating each one separately would waste a page apiece.
	 */
	status_buf = dmam_alloc_coherent(pfce->dev,
					 PFCE_SW_FIFO_DEPTH *
					 sizeof(*status_buf),
					 &status_buf_dma, GFP_KERNEL);
	if (!status_buf)
		return -ENOMEM;

	for (i = 0; i < PFCE_SW_FIFO_DEPTH; i++) {
		struct pfce_sw_req *sr = &pfce->sw_ring.slot[i];

		sr->status_buf = &status_buf[i];
		sr->status_buf_dma = status_buf_dma + i * sizeof(*status_buf);

		/*
		 * Bounce buffers are mapped once and kept for the lifetime of
		 * the device: a request that needs one is already paying for a
		 * copy, so it should not also pay to set up a mapping.
		 */
		sr->bounce_src = dmam_alloc_coherent(pfce->dev,
						     PFCE_MAX_BUFFER_SIZE,
						     &sr->bounce_src_dma,
						     GFP_KERNEL);
		if (!sr->bounce_src)
			return -ENOMEM;

		sr->bounce_dst = dmam_alloc_coherent(pfce->dev,
						     PFCE_MAX_BUFFER_SIZE,
						     &sr->bounce_dst_dma,
						     GFP_KERNEL);
		if (!sr->bounce_dst)
			return -ENOMEM;
	}

	return 0;
}

/*
 * Size the in-flight credit from what firmware reports and allocate the ring
 * that tracks the requests it is holding.
 */
static int pfce_alloc_inflight_ring(struct pfce_dev *pfce)
{
	u32 depth = pfce->hw_fifo_depth;

	/*
	 * Fall back to a known-good depth if firmware reports something
	 * unusable, so a bad value cannot stall the driver outright.
	 */
	if (depth <= PFCE_HW_FIFO_HEADROOM || depth > PFCE_HW_FIFO_DEPTH) {
		dev_warn(pfce->dev, "firmware reports FIFO depth %u, using %u\n",
			 depth, PFCE_HW_FIFO_DEPTH);
		depth = PFCE_HW_FIFO_DEPTH;
	}

	pfce->inflight.credit = depth - PFCE_HW_FIFO_HEADROOM;

	/*
	 * A cap above the credit could never be met, and the gate it drives
	 * would then hold every batch back waiting for a reap that frees
	 * nothing more, which would stall the driver outright.
	 */
	pfce->min_push_depth = umin(PFCE_PUSH_MIN_DEPTH, pfce->inflight.credit);

	/*
	 * One entry more than the credit allows in flight: a head/tail ring can
	 * only tell full from empty if it never fills completely.
	 */
	pfce->inflight.ring_size = pfce->inflight.credit + 1;

	pfce->inflight.ring = devm_kcalloc(pfce->dev, pfce->inflight.ring_size,
					   sizeof(*pfce->inflight.ring),
					   GFP_KERNEL);
	if (!pfce->inflight.ring)
		return -ENOMEM;

	return 0;
}

/*
 * Index of the crypto service in the secure-enclave interface table of each
 * SoC. The table is per SoC and the entry is picked by position, so the
 * position has to be named here.
 */
struct pfce_se_location {
	u32 soc_id;
	u32 idx;
};

static const struct pfce_se_location pfce_se_imx94 = {
	.soc_id = SOC_ID_OF_IMX94,
	.idx = 7,
};

/*
 * The i.MX95, i.MX937 and i.MX952 share one interface table, so one entry
 * serves all three.
 */
static const struct pfce_se_location pfce_se_imx95 = {
	.soc_id = SOC_ID_OF_IMX95,
	.idx = 6,
};

/*
 * Resolve the secure-enclave interface the control messages travel through.
 * The interface is a separate device, so it may not have probed yet.
 */
static int pfce_resolve_se(struct pfce_dev *pfce)
{
	const struct pfce_se_location *loc;
	struct device *dev = pfce->dev;
	void *se;

	if (of_machine_is_compatible("fsl,imx94"))
		loc = &pfce_se_imx94;
	else if (of_machine_is_compatible("fsl,imx95") ||
		 of_machine_is_compatible("fsl,imx937") ||
		 of_machine_is_compatible("fsl,imx952"))
		loc = &pfce_se_imx95;
	else
		return dev_err_probe(dev, -ENODEV,
				     "no crypto service on this SoC\n");

	se = imx_get_se_data_info(loc->soc_id, loc->idx);
	if (!se)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "secure-enclave interface not ready\n");

	pfce->transport.se = se;

	return 0;
}

/*
 * Unregister everything that was registered. Driven by the per-entry flag
 * rather than by a count, so an entry the device could not offer is skipped
 * instead of being unregistered.
 */
static void pfce_unregister_algs(void)
{
	u32 i;

	for (i = 0; i < ARRAY_SIZE(pfce_driver_algs); i++) {
		struct pfce_skcipher_alg *t_alg = &pfce_driver_algs[i];

		if (!t_alg->registered)
			continue;

		crypto_engine_unregister_skcipher(&t_alg->skcipher);
		t_alg->registered = false;
	}
}

/*
 * Offer every algorithm in the driver table that this device can serve.
 *
 * A single entry failing to register is not fatal: the rest are still worth
 * offering, and the caller only fails the probe if nothing registered at all.
 * That is what keeps one unsupported algorithm from costing the device its
 * whole crypto service.
 */
static int pfce_register_algs(struct pfce_dev *pfce)
{
	bool registered = false;
	int ret = 0;
	u32 i;

	for (i = 0; i < ARRAY_SIZE(pfce_driver_algs); i++) {
		struct pfce_skcipher_alg *t_alg = &pfce_driver_algs[i];

		t_alg->pfce = pfce;

		pfce_skcipher_alg_init(t_alg);

		ret = crypto_engine_register_skcipher(&t_alg->skcipher);
		if (ret) {
			dev_warn(pfce->dev, "%s registration failed: %d\n",
				 t_alg->skcipher.base.base.cra_driver_name,
				 ret);
			continue;
		}

		t_alg->registered = true;
		registered = true;
	}

	/*
	 * Nothing to offer means the device is of no use, so fail rather than
	 * probing successfully with an empty service. @ret holds the last
	 * registration failure, but it is zero if the loop never ran, so it
	 * cannot be returned on its own.
	 */
	if (!registered) {
		pfce_unregister_algs();
		return dev_err_probe(pfce->dev, ret ? : -ENODEV,
				     "no algorithm could be registered\n");
	}

	return 0;
}

static int pfce_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pfce_fw_info fw_info;
	struct pfce_dev *pfce;
	int ret;

	pfce = devm_kzalloc(dev, sizeof(*pfce), GFP_KERNEL);
	if (!pfce)
		return -ENOMEM;

	pfce->dev = dev;
	spin_lock_init(&pfce->lock);
	mutex_init(&pfce->tfms_lock);
	INIT_LIST_HEAD(&pfce->tfms);
	INIT_WORK(&pfce->consumer.work, pfce_consumer_work);
	platform_set_drvdata(pdev, pfce);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	ret = pfce_alloc_sw_ring(pfce);
	if (ret)
		return ret;

	/*
	 * Ordered so that exactly one instance runs at a time: that alone makes
	 * the worker the only consumer of the ring and of the MU packing area,
	 * with no further serialisation needed.
	 */
	pfce->consumer.wq = alloc_ordered_workqueue("pfce", WQ_MEM_RECLAIM);
	if (!pfce->consumer.wq)
		return -ENOMEM;

	ret = pfce_resolve_se(pfce);
	if (ret)
		goto err_destroy_wq;

	ret = pfce_mu_init(dev, &pfce->transport.mu);
	if (ret)
		goto err_destroy_wq;

	ret = pfce_msg_service_open(pfce->transport.se);
	if (ret)
		goto err_mu_cleanup;

	ret = pfce_msg_get_info(pfce->transport.se, &fw_info);
	if (ret)
		goto err_msg_cleanup;

	pfce->hw_fifo_depth = fw_info.fifo_entries;

	ret = pfce_alloc_inflight_ring(pfce);
	if (ret)
		goto err_msg_cleanup;

	pfce_mu_set_doorbell(&pfce->transport.mu, pfce_doorbell, pfce);

	pfce->engine = crypto_engine_alloc_init_and_set(dev, true, true,
							CRYPTO_ENGINE_MAX_QLEN);
	if (!pfce->engine) {
		ret = -ENOMEM;
		goto err_msg_cleanup;
	}

	ret = crypto_engine_start(pfce->engine);
	if (ret)
		goto err_engine_exit;

	ret = pfce_register_algs(pfce);
	if (ret)
		goto err_engine_stop;

	pfce_debugfs_init(pfce);

	dev_info(dev, "firmware %u.%u.%u, in-flight credit %u\n",
		 fw_info.version_major, fw_info.version_minor,
		 fw_info.version_patch, pfce->inflight.credit);

	return 0;

err_engine_stop:
	crypto_engine_stop(pfce->engine);
err_engine_exit:
	crypto_engine_exit(pfce->engine);
err_msg_cleanup:
	pfce_msg_service_close(pfce->transport.se);
err_mu_cleanup:
	pfce_mu_cleanup(&pfce->transport.mu);
err_destroy_wq:
	destroy_workqueue(pfce->consumer.wq);

	return ret;
}

static void pfce_remove(struct platform_device *pdev)
{
	struct pfce_dev *pfce = platform_get_drvdata(pdev);

	crypto_engine_stop(pfce->engine);
	crypto_engine_exit(pfce->engine);

	/*
	 * Unregister first so no new requests arrive, then stop the engine and
	 * let the worker finish what it already has before the ring goes away.
	 */
	pfce_unregister_algs();
	debugfs_remove_recursive(pfce->debugfs);

	/*
	 * Requests may still be in flight, and only the worker can complete
	 * them, so let it run to the end rather than cancelling it.
	 */
	flush_work(&pfce->consumer.work);
	destroy_workqueue(pfce->consumer.wq);

	pfce_msg_service_close(pfce->transport.se);
	pfce_mu_cleanup(&pfce->transport.mu);
}

/*
 * True once nothing is queued, staged or in flight. The occupancy covers all
 * three, and stays raised until the reaper has released each slot, so it also
 * rules out a request whose mappings are still being torn down.
 */
static bool pfce_idle(struct pfce_dev *pfce)
{
	guard(spinlock_irqsave)(&pfce->lock);

	return !pfce->sw_ring.occupancy && !pfce->batch.slot;
}

/*
 * The engine sits in a power domain that is turned off when the system
 * suspends, and it keeps nothing across that: key slots are cleared and the
 * count of finished requests restarts from zero.
 *
 * Nothing can be left in flight, because the ids of those requests could not be
 * matched against a count that has restarted. Stop taking new work, wait for
 * what is already there to finish, and refuse to suspend if it will not.
 */
static int pfce_suspend(struct device *dev)
{
	struct pfce_dev *pfce = dev_get_drvdata(dev);
	bool idle;
	int ret;

	/*
	 * Stop taking new work. Requests arriving from now on are refused by the
	 * engine and served by the fallback instead.
	 */
	ret = crypto_engine_stop(pfce->engine);
	if (ret)
		return ret;

	/* Then let the worker finish what it is already holding. */
	ret = read_poll_timeout(pfce_idle, idle, idle, 1000,
				PFCE_DRAIN_TIMEOUT_MS * USEC_PER_MSEC, false,
				pfce);
	if (ret) {
		dev_err(dev, "engine did not drain, refusing to suspend\n");
		crypto_engine_start(pfce->engine);
		return -EBUSY;
	}

	flush_work(&pfce->consumer.work);

	pfce_msg_service_close(pfce->transport.se);

	return 0;
}

static int pfce_resume(struct device *dev)
{
	struct pfce_dev *pfce = dev_get_drvdata(dev);
	struct pfce_cipher_ctx *ctx;
	int ret;

	ret = pfce_msg_service_open(pfce->transport.se);
	if (ret)
		return ret;

	/*
	 * Retry the slots an erase failed to clear, before anything is
	 * reloaded: the service has just been reopened, so firmware is
	 * answering, and a slot recovered here is free for the next
	 * transform rather than lost until the device is unbound.
	 */
	pfce_retry_dirty_slots(pfce);

	if (!pfce_msg_done_id(&pfce->transport.mu)) {
		/*
		 * The key slots came back empty, so put the keys back. Reloaded
		 * unconditionally because firmware offers no way to read a slot back:
		 * the driver cannot tell a slot that survived from one that did not,
		 * so it assumes the worst rather than risk offloading to an empty one.
		 */
		scoped_guard(mutex, &pfce->tfms_lock) {
			list_for_each_entry(ctx, &pfce->tfms, list) {
				ret = pfce_msg_load_key(pfce->transport.se,
							ctx->key_slot, ctx->key,
							ctx->keylen);

				/*
				 * Set either way: a transform downgraded by an earlier
				 * failure is offloading again once its key is back, and
				 * one that fails here must not offload to a slot whose
				 * contents are unknown. The slot stays owned in both
				 * cases, so teardown still erases and returns it.
				 */
				ctx->key_valid = !ret;

				if (ret)
					dev_err(dev, "failed to restore key slot %u: %d\n",
						ctx->key_slot, ret);
			}
		}
	}

	return crypto_engine_start(pfce->engine);
}

static DEFINE_SIMPLE_DEV_PM_OPS(pfce_pm_ops, pfce_suspend, pfce_resume);

static const struct of_device_id pfce_dt_ids[] = {
	{ .compatible = "nxp,pfce-crypto" },
	{ }
};
MODULE_DEVICE_TABLE(of, pfce_dt_ids);

static struct platform_driver pfce_driver = {
	.probe = pfce_probe,
	.remove = pfce_remove,
	.driver = {
		.name = "pfce-crypto",
		.of_match_table = pfce_dt_ids,
		.pm = pm_sleep_ptr(&pfce_pm_ops),
	},
};
module_platform_driver(pfce_driver);

MODULE_DESCRIPTION("NXP PFCE (PRIME Fast Crypto Engine) crypto driver");
MODULE_AUTHOR("NXP");
MODULE_LICENSE("GPL");
