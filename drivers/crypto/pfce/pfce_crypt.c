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
#include <crypto/gcm.h>
#include <crypto/internal/aead.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/sha2.h>
#include <crypto/scatterwalk.h>
#include <linux/array_size.h>
#include <linux/bitmap.h>
#include <linux/build_bug.h>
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
 * Largest associated data staged for one GCM request. Staged through a
 * per-slot buffer, so this is a straight cost in memory across the ring;
 * requests above it are run on the software fallback. A page is far above what
 * the usual users of GCM attach.
 */
#define PFCE_MAX_AAD_SIZE	4096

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
 *
 * An upper bound, not the effective value: the interval is clamped against the
 * in-flight credit at probe, see pfce_alloc_inflight_ring().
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
	PFCE_FB_LAYOUT,		/* buffer layout the descriptor cannot name */
	PFCE_FB_REASONS
};

static const char * const pfce_fb_reason_name[PFCE_FB_REASONS] = {
	[PFCE_FB_NO_KEY]	= "no_key",
	[PFCE_FB_UNALIGNED]	= "unaligned",
	[PFCE_FB_TOO_BIG]	= "too_big",
	[PFCE_FB_STOPPED]	= "stopped",
	[PFCE_FB_LAYOUT]	= "layout",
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
 * @key_token: token bound to @key_slot, presented alongside it
 * @req_id: identifier firmware gave this request when it was pushed
 * @cryptlen: payload length handed to the engine
 * @src_sg: scatterlist the payload was taken from
 * @dst_sg: scatterlist the result belongs in
 * @src_dma: DMA address of the input buffer
 * @dst_dma: DMA address of the output buffer
 * @src_nents: segment count returned when mapping the input
 * @dst_nents: segment count returned when mapping the output
 * @inplace: true when the request encrypts in place, so one mapping covers
 *	     both directions and only one unmap is owed
 * @bounced: true when the payload was copied through the bounce buffers
 * @bounce_src: contiguous input buffer used when bouncing, CPU-cached
 * @bounce_dst: contiguous output buffer used when bouncing, CPU-cached
 * @bounce_src_dma: DMA address of @bounce_src
 * @bounce_dst_dma: DMA address of @bounce_dst
 * @aad: staging buffer holding the associated data of a GCM request
 * @aad_dma: DMA address of @aad
 * @aadlen: length of the associated data at @aad
 * @tag: staging buffer holding the authentication tag of a GCM request
 * @tag_dma: DMA address of @tag
 * @taglen: length of the tag at @tag
 * @hash_algo: digest an HMAC request asks for, one of PFCE_HASH_*
 * @digest: staging buffer holding the digest of an HMAC request
 * @digest_dma: DMA address of @digest
 * @digestlen: length of the digest at @digest
 * @status_buf: status buffer firmware writes on failure
 * @status_buf_dma: DMA address of @status_buf
 * @irq: true when the descriptor asks for a completion doorbell
 *
 * Each slot owns its status buffer, so slots do not have to be recycled in
 * lockstep with the engine.
 *
 * @req is untyped because the ring carries both skciphers and AEADs, and the
 * two request structures have nothing in common beyond the embedded
 * crypto_async_request. @chain_mode says which one it is: everything other
 * than GCM is a skcipher request.
 *
 * @cryptlen is held here rather than read back from @req, so the consumer and
 * the reaper do not each have to know which request type they are looking at
 * to find the length. @src_sg and @dst_sg are held for the same reason: a GCM
 * request describes its payload as an entry inside a scatterlist that also
 * carries the associated data and the tag, so the entry cannot be recovered
 * from the request without knowing its type.
 */
struct pfce_sw_req {
	void *req;
	enum pfce_sr_state state;
	bool encrypt;
	enum pfce_aes_chain_mode chain_mode;
	u8 key_slot;
	u32 key_token;

	u32 req_id;
	u32 cryptlen;
	bool irq;

	struct scatterlist *src_sg;
	struct scatterlist *dst_sg;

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

	void *aad;
	dma_addr_t aad_dma;
	u32 aadlen;

	void *tag;
	dma_addr_t tag_dma;
	u32 taglen;

	u32 hash_algo;
	void *digest;
	dma_addr_t digest_dma;
	u32 digestlen;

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
 * @direct: requests whose payload the engine was pointed at directly
 * @bounce_frag: requests copied through the bounce buffers because the
 *	source or destination mapped to more than one DMA segment
 * @bounce_addr: requests copied through the bounce buffers because a single
 *	segment lies beyond the engine's 4 GB reach
 * @bounce_bytes: payload bytes copied into the bounce buffers
 * @push_rt: successful round-trips per bucket, bucketed by pfce_lat_bucket()
 * @exit_wait_irq: consumer exits that left a flagged request in flight
 * @exit_blocked: consumer exits with a request ready in the ring that is
 *	held back because less than @min_push_depth credit is free, and nothing
 *	flagged in flight
 * @exit_empty: consumer exits with the ring empty and nothing flagged in
 *	flight
 * @exit_no_irq: consumer exits with nothing flagged in flight while the
 *	producer is still publishing a slot, or has published one after staging
 *	stopped with credit to spare
 * @stall_warned: a stalled exit has already been reported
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
 * The exit counters say whether a completion is still on its way each time
 * the consumer goes idle with requests in flight. Once the producer has
 * stopped, only a doorbell brings the consumer back, so @exit_blocked and
 * @exit_empty should stay at zero: either means the engine will finish
 * requests that are never reaped. A ready request only counts as
 * @exit_blocked when the consumer is held back by credit; with credit to
 * spare it was published after staging stopped, and is @exit_no_irq.
 * @exit_no_irq is benign, because publishing the slot kicks the consumer.
 *
 * The first stalled exit is also reported to the log, once, so the failure
 * is not silent. @stall_warned is what makes it one-shot, and is cleared
 * when the counters are reset so a later run can report again.
 *
 * @direct, @bounce_frag and @bounce_addr together count every request that
 * pfce_map_request() mapped successfully, so their ratio says how much of the
 * traffic pays for a CPU copy in and, for a cipher, another one out. A request
 * whose dma_map_sg() fails is not counted. A payload that spans pages, such
 * as tcrypt above 4 KB, shows up as @bounce_frag.
 *
 * Everything except @enospc, @slot_busy and the mapping counters is only ever
 * touched by the consumer, which is single-threaded, so those need no
 * locking. The producer-side counters are incremented from any CPU.
 */
struct pfce_stats {
	u64 push_depth[PFCE_BATCH_SIZE + 1];
	u64 push_rt[PFCE_LAT_BUCKETS];
	u64 pushes;
	u64 irqs;
	u64 reaped;
	u64 exit_wait_irq;
	u64 exit_blocked;
	u64 exit_empty;
	u64 exit_no_irq;
	bool stall_warned;
	atomic64_t enospc;
	atomic64_t slot_busy;
	atomic64_t no_key_slot;
	atomic64_t fallback[PFCE_FB_REASONS];
	atomic64_t direct;
	atomic64_t bounce_frag;
	atomic64_t bounce_addr;
	atomic64_t bounce_bytes;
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
 * @irq_coalesce: requests staged between periodic doorbells, clamped at probe
 * @inflight: requests handed to the engine, awaiting completion
 * @min_push_depth: free credit below which a new batch is not started
 * @consumer: single-threaded worker draining the ring
 * @key_slots_dirty: slots holding a key that could not be unloaded
 * @key_slots_hmac: which of @key_slots_dirty belong to the HMAC cache
 * @stats: counters for the debugfs report
 * @debugfs: this device's debugfs directory
 * @tfms: transforms holding a key slot, so they can be reloaded after resume
 * @tfms_lock: protects @tfms
 * @lock: protects the ring indices and the dirty slot set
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
		struct pfce_sw_req *sr[PFCE_BATCH_SIZE];
	} batch;

	/*
	 * Runs across batches, so it is not part of the staging state: the point
	 * is to space doorbells out over the request stream as a whole.
	 */
	u32 since_irq;
	u32 irq_coalesce;	/* staged requests between periodic doorbells */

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
		u32 irq_count;	/* of those, how many ask for a doorbell */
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
	 * Slots are allocated by firmware, not here: a load reports which slot
	 * it took and the token minted for it. The same caches are also fed by
	 * the enclave pushing a key from its own key store, so the driver
	 * cannot know which slots are free and does not try to track them.
	 *
	 * A slot whose key could not be wiped is recorded in @key_slots_dirty
	 * so a later teardown retries it, together with the cache it belongs
	 * to in @key_slots_hmac: an unload names both, and the owning transform
	 * is gone by the time a retry runs. The set is bounded by the number of
	 * slots either cache has, because a slot can only be dirty while no
	 * transform owns it.
	 */
	DECLARE_BITMAP(key_slots_dirty, PFCE_MAX_KEY_SLOTS);
	DECLARE_BITMAP(key_slots_hmac, PFCE_MAX_KEY_SLOTS);

	struct pfce_stats stats;
	struct dentry *debugfs;

	struct list_head tfms;
	struct mutex tfms_lock;	/* protects tfms */

	spinlock_t lock;	/* protects sw_ring indices and dirty slots */
};

/**
 * struct pfce_cipher_ctx - per-transform state
 * @pfce: device the transform is bound to
 * @fallback: software skcipher used for requests the engine cannot take
 * @fallback_aead: software AEAD used instead for a GCM transform
 * @fallback_ahash: software hash used instead for an HMAC transform
 * @chain_mode: chaining mode this transform implements
 * @key_ref: engine key slot holding this transform's key, and its token
 * @hash_algo: hash an HMAC transform computes, one of PFCE_HASH_*
 * @digestlen: digest length of an HMAC transform, in bytes
 * @slot_owned: true once @key_ref has been filled in and this transform linked
 *		into the device list
 * @key_valid: true while the slot named by @key_ref holds exactly @key
 * @key: key material, kept so the slot can be reloaded after resume
 * @keylen: length of @key in bytes
 * @list: links this transform into the device's list
 *
 * @slot_owned and @key_valid are separate because they answer different
 * questions and do not fail together. @slot_owned says the slot belongs to
 * this transform and must be unloaded when it is freed; it is set once and
 * cleared only at teardown. @key_valid says the engine copy of the key can be
 * trusted, and a failed load clears it while the slot stays owned. Keeping
 * teardown keyed to ownership rather than to key state is what stops a failed
 * load from stranding the transform on the device list or leaking its slot.
 *
 * Exactly one of @fallback and @fallback_aead is set, chosen by @chain_mode:
 * a GCM transform needs an AEAD to fall back to, because the request it has to
 * serve carries associated data and a tag that a skcipher cannot express.
 * An HMAC transform uses @fallback_ahash for the same reason.
 *
 * The slot in @key_ref indexes the AES key cache for a cipher transform and
 * the HMAC one for a hash transform. The two caches are independent banks, so
 * the number only means something together with @chain_mode.
 *
 * @key is sized for the longest key either cache takes, which is the HMAC one:
 * a cipher key is at most 32 bytes, but an HMAC key may be as long as the
 * block size of its hash.
 */
struct pfce_cipher_ctx {
	struct pfce_dev *pfce;
	struct crypto_skcipher *fallback;
	struct crypto_aead *fallback_aead;
	struct crypto_ahash *fallback_ahash;
	enum pfce_aes_chain_mode chain_mode;
	struct pfce_key_ref key_ref;
	u32 hash_algo;
	u32 digestlen;
	bool slot_owned;
	bool key_valid;

	u8 key[PFCE_HMAC_KEY_MAX];
	unsigned int keylen;

	struct list_head list;
};

static_assert(PFCE_HMAC_KEY_MAX >= AES_MAX_KEY_SIZE,
	      "key buffer must hold the longest key of either cache");

/**
 * struct pfce_cipher_req_ctx - per-request state of a skcipher
 * @use_fallback: true when this request must not be offloaded
 * @fb_reason: why it must not, valid only when @use_fallback is set
 * @encrypt: direction of the request
 * @fallback_req: request used when running on the fallback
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
 * struct pfce_aead_req_ctx - per-request state of an AEAD
 * @use_fallback: true when this request must not be offloaded
 * @fb_reason: why it must not, valid only when @use_fallback is set
 * @encrypt: direction of the request
 * @fallback_req: request used when running on the fallback
 *
 * Separate from the skcipher context because the fallback request at the end
 * is of a different type and a different size; the two are never both in use
 * for one request.
 *
 * @fallback_req must stay last, for the same reason as in the skcipher case.
 */
struct pfce_aead_req_ctx {
	bool use_fallback;
	enum pfce_fb_reason fb_reason;
	bool encrypt;
	struct aead_request fallback_req;
};

/**
 * struct pfce_ahash_req_ctx - per-request state of a hash
 * @use_fallback: true when this request must not be offloaded
 * @fb_reason: why it must not, valid only when @use_fallback is set
 * @fallback_req: request used when running on the fallback
 *
 * A hash request has no direction, so there is no @encrypt here: the driver
 * only ever asks the engine to generate a digest. The verify command exists,
 * but the hash API has no operation that would use it; a caller compares the
 * digest itself.
 *
 * @fallback_req must stay last, for the same reason as in the other two cases.
 */
struct pfce_ahash_req_ctx {
	bool use_fallback;
	enum pfce_fb_reason fb_reason;
	struct ahash_request fallback_req;
};

/**
 * struct pfce_skcipher_alg - one algorithm this driver can offer
 * @skcipher: algorithm handed to the crypto engine, for a chaining mode
 * @aead: algorithm handed to the crypto engine instead, for GCM
 * @ahash: algorithm handed to the crypto engine instead, for HMAC
 * @chain_mode: chaining mode its descriptors are built in
 * @pfce: device the algorithm runs on
 * @registered: true once the algorithm is live in /proc/crypto
 *
 * A transform reaches both @chain_mode and @pfce through the algorithm it was
 * created from, so neither has to be recovered from the algorithm name.
 *
 * @skcipher and @aead share storage: an entry is one or the other, never both,
 * and @chain_mode says which. GCM is the only AEAD, so that is the only entry
 * whose @aead is the live member; likewise @ahash for the HMAC entries.
 *
 * @registered is what teardown walks, so an algorithm the device could not
 * offer is skipped rather than unregistered. It is per entry rather than a
 * count because the entries are filtered independently: a gap in the middle
 * of the table is normal.
 */
struct pfce_skcipher_alg {
	union {
		struct skcipher_engine_alg skcipher;
		struct aead_engine_alg aead;
		struct ahash_engine_alg ahash;
	};
	enum pfce_aes_chain_mode chain_mode;
	struct pfce_dev *pfce;
	bool registered;
};

/* True when an algorithm entry, or a transform, is the AEAD one. */
static bool pfce_is_aead(enum pfce_aes_chain_mode chain_mode)
{
	return chain_mode == PFCE_AES_CHAIN_GCM;
}

/* True when it is a hash rather than a cipher of either kind. */
static bool pfce_is_ahash(enum pfce_aes_chain_mode chain_mode)
{
	return chain_mode == PFCE_AES_CHAIN_HMAC ||
	       chain_mode == PFCE_AES_CHAIN_HASH;
}

/*
 * True when it is the unkeyed hash. Distinguished from the HMAC one because
 * such a transform draws on neither key cache: it has no setkey, claims no
 * slot and is offloaded from the moment it is created.
 */
static bool pfce_is_plain_hash(enum pfce_aes_chain_mode chain_mode)
{
	return chain_mode == PFCE_AES_CHAIN_HASH;
}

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

/*
 * Finalise a request from the crypto engine thread. The ring carries both
 * request types, so @chain_mode decides which of the two the crypto engine has
 * to be told about.
 */
static void pfce_finalize(struct crypto_engine *engine,
			  enum pfce_aes_chain_mode chain_mode, void *req,
			  int err)
{
	local_bh_disable();
	if (pfce_is_ahash(chain_mode))
		crypto_finalize_hash_request(engine, req, err);
	else if (pfce_is_aead(chain_mode))
		crypto_finalize_aead_request(engine, req, err);
	else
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
 * Retry the slots an earlier unload could not wipe. Called once an unload has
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
	DECLARE_BITMAP(hmac, PFCE_MAX_KEY_SLOTS);
	u32 slot;

	scoped_guard(spinlock, &pfce->lock) {
		bitmap_copy(dirty, pfce->key_slots_dirty, PFCE_MAX_KEY_SLOTS);
		bitmap_copy(hmac, pfce->key_slots_hmac, PFCE_MAX_KEY_SLOTS);
	}

	for_each_set_bit(slot, dirty, PFCE_MAX_KEY_SLOTS) {
		u32 type = test_bit(slot, hmac) ? PFCE_KEY_TYPE_HMAC :
						  PFCE_KEY_TYPE_AES;

		if (pfce_msg_unload_key(pfce->transport.se, slot, type))
			continue;

		dev_dbg(pfce->dev, "recovered key slot %u\n", slot);

		scoped_guard(spinlock, &pfce->lock) {
			__clear_bit(slot, pfce->key_slots_dirty);
			__clear_bit(slot, pfce->key_slots_hmac);
		}
	}
}

/*
 * Give a key slot back to the engine. This is the only way a slot is freed: a
 * key stays loaded across a close of the service, so a slot that is not
 * unloaded is lost until the engine is reset.
 *
 * No token is presented, which is deliberate in the protocol: a slot can be
 * wiped by number alone. That is what lets this run from a teardown path with
 * nothing to report a failure to.
 *
 * @hmac says which cache @ref came from. A failure leaves the key in the slot,
 * so the slot is recorded as dirty, along with its cache, and a later unload
 * retries it.
 */
static void pfce_unload_key_slot(struct pfce_dev *pfce,
				 const struct pfce_key_ref *ref, bool hmac)
{
	u32 type = hmac ? PFCE_KEY_TYPE_HMAC : PFCE_KEY_TYPE_AES;
	int ret;

	ret = pfce_msg_unload_key(pfce->transport.se, ref->slot, type);
	if (ret) {
		/*
		 * The key is still in the slot and no transform owns it any
		 * more, so remember it: the next unload and the next resume
		 * both retry it. There is no caller to report this to, so say
		 * so here.
		 */
		scoped_guard(spinlock, &pfce->lock) {
			__set_bit(ref->slot, pfce->key_slots_dirty);
			__assign_bit(ref->slot, pfce->key_slots_hmac, hmac);
		}

		dev_err(pfce->dev, "failed to unload key slot %u: %d\n",
			ref->slot, ret);
		return;
	}

	/* Firmware is answering, so sweep up anything left behind earlier. */
	pfce_retry_dirty_slots(pfce);
}

/*
 * True when a slot number is one the engine could have handed out. Firmware
 * allocates the slots, so this only guards against a response that cannot be
 * acted on: a slot outside the caches has no bit in the dirty set and could
 * not be unloaded, so a transform is better off on the fallback than holding
 * a reference it can never release.
 */
static bool pfce_slot_in_range(struct pfce_dev *pfce, u32 slot)
{
	if (slot < PFCE_MAX_KEY_SLOTS)
		return true;

	dev_warn_once(pfce->dev, "firmware returned key slot %u, out of range\n",
		      slot);

	return false;
}

/*
 * Install a key in the engine. Called once the transform's own fallback has
 * been keyed, so this is only about the engine copy and is the same whichever
 * transform type asked for it.
 */
static int pfce_install_key(struct pfce_cipher_ctx *ctx, const u8 *key,
			    unsigned int keylen)
{
	struct pfce_dev *pfce = ctx->pfce;
	struct pfce_key_ref ref;
	int ret;

	/*
	 * A re-key allocates a fresh slot rather than overwriting the one this
	 * transform holds: firmware chooses where a key lands and offers no way
	 * to name a destination. The old slot is therefore unloaded afterwards,
	 * once the new one is known to be good, so a failed re-key leaves the
	 * transform on the key it already had.
	 */
	ret = pfce_msg_load_key(pfce->transport.se, key, keylen, &ref);
	if (ret) {
		/*
		 * Out of slots is not a device failure: the fallback is already
		 * keyed, so the transform still works, just without offload.
		 * Counted because it is otherwise silent, and it is what caps
		 * how many transforms can be offloaded at once. The caches are
		 * shared with the enclave, so this can happen with no other
		 * transform of this driver holding a slot.
		 */
		if (ret == -ENOSPC) {
			atomic64_inc(&pfce->stats.no_key_slot);
			dev_dbg(pfce->dev, "no free key slot, using fallback\n");
			ctx->key_valid = false;
			return 0;
		}

		/*
		 * The engine no longer holds a key this transform can use, so
		 * only the validity is dropped. The ownership is left exactly
		 * as it was: clearing it for a re-key would strand the
		 * transform on the device list with a slot nothing unloads.
		 */
		ctx->key_valid = false;
		return ret;
	}

	if (!pfce_slot_in_range(pfce, ref.slot)) {
		ctx->key_valid = false;
		return 0;
	}

	/*
	 * The engine loses its key slots when it is powered down, and firmware
	 * offers no way to read one back, so keep the material here to reload it
	 * on resume. Without it a transform would come back pointing at an empty
	 * slot and quietly produce wrong results.
	 */
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;

	/*
	 * Retire the slot the transform was using before this one. Done only
	 * after the new key is in, so the transform is never without a usable
	 * slot, and reported rather than propagated: the re-key itself
	 * succeeded, and a slot that cannot be unloaded is recorded for a
	 * later retry.
	 */
	if (ctx->slot_owned)
		pfce_unload_key_slot(pfce, &ctx->key_ref,
				     pfce_is_ahash(ctx->chain_mode));

	ctx->key_ref = ref;

	/*
	 * Linked once, when the first slot is taken. Keyed to ownership rather
	 * than to key validity, so a re-key after a failed load does not add an
	 * already-linked transform a second time.
	 */
	if (!ctx->slot_owned) {
		ctx->slot_owned = true;

		guard(mutex)(&pfce->tfms_lock);
		list_add_tail(&ctx->list, &pfce->tfms);
	}

	ctx->key_valid = true;

	return 0;
}

static int pfce_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			   unsigned int keylen)
{
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);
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

	return pfce_install_key(ctx, key, keylen);
}

static int pfce_gcm_setkey(struct crypto_aead *tfm, const u8 *key,
			   unsigned int keylen)
{
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	int ret;

	if (keylen != AES_KEYSIZE_128 && keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;

	/* Keyed first, for the same reason as in the skcipher case. */
	crypto_aead_clear_flags(ctx->fallback_aead, CRYPTO_TFM_REQ_MASK);
	crypto_aead_set_flags(ctx->fallback_aead,
			      crypto_aead_get_flags(tfm) &
			      CRYPTO_TFM_REQ_MASK);
	ret = crypto_aead_setkey(ctx->fallback_aead, key, keylen);
	if (ret)
		return ret;

	return pfce_install_key(ctx, key, keylen);
}

/*
 * GCM allows a truncated tag, and firmware is told the length in the
 * descriptor, so anything the generic definition permits can be offloaded.
 * The fallback is told as well, since it may end up serving the request.
 */
static int pfce_gcm_setauthsize(struct crypto_aead *tfm, unsigned int authsize)
{
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	int ret;

	ret = crypto_gcm_check_authsize(authsize);
	if (ret)
		return ret;

	return crypto_aead_setauthsize(ctx->fallback_aead, authsize);
}

/*
 * Install an HMAC key. The engine holds these in a cache of its own, so this
 * claims from that bank rather than the cipher one, and the load names the
 * hash because the engine derives the padding from it.
 *
 * HMAC accepts a key of any length, but the engine takes at most one block.
 * A longer key would have to be hashed down first, exactly as HMAC
 * prescribes; rather than carry a second hash transform to do that, such a
 * key is left to the fallback, which already handles it. The slot is released
 * if one was held, so it is not tied up by a transform that will not offload.
 */
static int pfce_hmac_setkey(struct crypto_ahash *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_dev *pfce = ctx->pfce;
	struct pfce_key_ref ref;
	int ret;

	/* Keyed first, so a request can always be served. */
	crypto_ahash_clear_flags(ctx->fallback_ahash, CRYPTO_TFM_REQ_MASK);
	crypto_ahash_set_flags(ctx->fallback_ahash,
			       crypto_ahash_get_flags(tfm) &
			       CRYPTO_TFM_REQ_MASK);
	ret = crypto_ahash_setkey(ctx->fallback_ahash, key, keylen);
	if (ret)
		return ret;

	/*
	 * Too long for the engine cache. The fallback is keyed, so the
	 * transform works; it simply will not be offloaded.
	 */
	if (keylen > PFCE_HMAC_KEY_MAX) {
		ctx->key_valid = false;
		dev_dbg(pfce->dev, "HMAC key of %u bytes, using fallback\n",
			keylen);
		return 0;
	}

	/*
	 * As for a cipher: firmware chooses the slot, so a re-key lands in a
	 * fresh one and the old one is unloaded once the new key is in.
	 */
	ret = pfce_msg_load_hmac_key(pfce->transport.se, ctx->hash_algo, key,
				     keylen, &ref);
	if (ret) {
		if (ret == -ENOSPC) {
			atomic64_inc(&pfce->stats.no_key_slot);
			dev_dbg(pfce->dev,
				"no free HMAC key slot, using fallback\n");
			ctx->key_valid = false;
			return 0;
		}

		ctx->key_valid = false;
		return ret;
	}

	if (!pfce_slot_in_range(pfce, ref.slot)) {
		ctx->key_valid = false;
		return 0;
	}

	/* Kept so the slot can be reloaded after a resume, as for a cipher. */
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;

	if (ctx->slot_owned)
		pfce_unload_key_slot(pfce, &ctx->key_ref, true);

	ctx->key_ref = ref;

	if (!ctx->slot_owned) {
		ctx->slot_owned = true;

		scoped_guard(mutex, &pfce->tfms_lock)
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

/*
 * Describe the payload to the engine. The buffers come from the slot rather
 * than from the request, so one implementation serves both request types.
 *
 * A GCM request is offered to this only once its payload has been checked to
 * start at the front of a scatterlist of its own, so the mapping below still
 * describes exactly the bytes the descriptor names.
 */
static int pfce_map_request(struct pfce_dev *pfce, struct pfce_sw_req *sr)
{
	struct scatterlist *src = sr->src_sg;
	struct scatterlist *dst = sr->dst_sg;
	u32 len = sr->cryptlen;
	int src_nents, dst_nents;

	/*
	 * An in-place request hands the same scatterlist in as both source and
	 * destination. Mapping it twice would hand out two bounce allocations
	 * for one buffer while only one of them is ever named in the descriptor
	 * and only one is ever unmapped, so map it once, bidirectionally, and
	 * remember that a single unmap settles it.
	 */
	sr->inplace = src == dst;

	if (sr->inplace) {
		src_nents = dma_map_sg(pfce->dev, src, sg_nents(src),
				       DMA_BIDIRECTIONAL);
		if (!src_nents)
			return -ENOMEM;

		dst_nents = src_nents;
	} else {
		src_nents = dma_map_sg(pfce->dev, src, sg_nents(src),
				       DMA_TO_DEVICE);
		if (!src_nents)
			return -ENOMEM;

		dst_nents = dma_map_sg(pfce->dev, dst, sg_nents(dst),
				       DMA_FROM_DEVICE);
		if (!dst_nents) {
			dma_unmap_sg(pfce->dev, src, src_nents,
				     DMA_TO_DEVICE);
			return -ENOMEM;
		}
	}

	if (src_nents == 1 && dst_nents == 1 &&
	    pfce_addressable(sg_dma_address(src), len) &&
	    pfce_addressable(sg_dma_address(dst), len)) {
		sr->src_nents = src_nents;
		sr->dst_nents = dst_nents;
		sr->src_dma = sg_dma_address(src);
		sr->dst_dma = sg_dma_address(dst);

		atomic64_inc(&pfce->stats.direct);

		return 0;
	}

	if (src_nents > 1 || dst_nents > 1)
		atomic64_inc(&pfce->stats.bounce_frag);
	else
		atomic64_inc(&pfce->stats.bounce_addr);
	atomic64_add(len, &pfce->stats.bounce_bytes);

	/*
	 * Either fragmented or out of the engine's reach, so the mappings are of
	 * no use. Drop them and gather the payload into the buffers that are
	 * already mapped, contiguous and known to be addressable.
	 */
	if (sr->inplace) {
		dma_unmap_sg(pfce->dev, src, src_nents, DMA_BIDIRECTIONAL);
	} else {
		dma_unmap_sg(pfce->dev, dst, dst_nents, DMA_FROM_DEVICE);
		dma_unmap_sg(pfce->dev, src, src_nents, DMA_TO_DEVICE);
	}

	/*
	 * The bounce buffers are cached, so ownership has to move explicitly:
	 * the input is cleaned out to memory for the engine to read, and the
	 * output is handed over before the engine writes it, so no cache line
	 * the CPU holds for it can be written back over the result.
	 */
	scatterwalk_map_and_copy(sr->bounce_src, src, 0, len, 0);
	dma_sync_single_for_device(pfce->dev, sr->bounce_src_dma,
				   len, DMA_TO_DEVICE);
	if (!pfce_is_ahash(sr->chain_mode))
		dma_sync_single_for_device(pfce->dev, sr->bounce_dst_dma,
					   len, DMA_FROM_DEVICE);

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
static void pfce_ctr_advance_iv(struct pfce_sw_req *sr)
{
	struct skcipher_request *req = sr->req;
	u64 carry = sr->cryptlen / AES_BLOCK_SIZE;
	u8 *ctr = req->iv;
	int i;

	for (i = AES_BLOCK_SIZE - 1; i >= 0 && carry; i--) {
		carry += ctr[i];
		ctr[i] = carry;
		carry >>= 8;
	}
}

/*
 * Copy the authentication tag firmware produced into the tail of the caller's
 * destination scatterlist, which is where the AEAD convention puts it.
 */
static void pfce_gcm_copy_out_tag(struct pfce_dev *pfce,
				  struct pfce_sw_req *sr)
{
	struct aead_request *req = sr->req;

	dma_sync_single_for_cpu(pfce->dev, sr->tag_dma, sr->taglen,
				DMA_FROM_DEVICE);
	scatterwalk_map_and_copy(sr->tag, req->dst,
				 req->assoclen + sr->cryptlen, sr->taglen, 1);
}

static void pfce_hmac_copy_out_digest(struct pfce_dev *pfce, struct pfce_sw_req *sr);

/* Release the mappings a slot holds and return it to the ring. */
static void pfce_release_slot(struct pfce_dev *pfce, struct pfce_sw_req *sr)
{
	if (sr->bounced) {
		/*
		 * A hash produces no ciphertext, so there is nothing to bring
		 * back: its result goes to the digest buffer instead. Copying
		 * here would write the bounce output over the caller's input,
		 * which for a hash is the same list.
		 */
		if (!pfce_is_ahash(sr->chain_mode)) {
			dma_sync_single_for_cpu(pfce->dev, sr->bounce_dst_dma,
						sr->cryptlen, DMA_FROM_DEVICE);
			scatterwalk_map_and_copy(sr->bounce_dst, sr->dst_sg, 0,
						 sr->cryptlen, 1);
		}

		sr->bounced = false;
	} else if (sr->inplace) {
		/*
		 * One bidirectional mapping covers both directions, so it is
		 * released once. Unmapping it twice would return the same
		 * bounce slots to the allocator twice.
		 */
		dma_unmap_sg(pfce->dev, sr->src_sg, sr->src_nents,
			     DMA_BIDIRECTIONAL);
	} else {
		dma_unmap_sg(pfce->dev, sr->dst_sg, sr->dst_nents,
			     DMA_FROM_DEVICE);
		dma_unmap_sg(pfce->dev, sr->src_sg, sr->src_nents,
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
	if (pfce->since_irq >= pfce->irq_coalesce) {
		flag = PFCE_FLAG_POP_IRQ;
		pfce->since_irq = 0;
	} else {
		flag = PFCE_FLAG_POP;
		pfce->since_irq++;
	}
	sr->irq = flag == PFCE_FLAG_POP_IRQ;

	if (pfce_is_plain_hash(sr->chain_mode)) {
		pfce_msg_hash_pack(&pfce->transport.mu, sr->hash_algo,
				   sr->src_dma, sr->cryptlen, sr->digest_dma,
				   pfce->batch.slot, flag, sr->status_buf,
				   sr->status_buf_dma);
	} else if (pfce_is_ahash(sr->chain_mode)) {
		pfce_msg_hmac_pack(&pfce->transport.mu, true, sr->key_slot,
				   sr->key_token, sr->hash_algo, sr->src_dma,
				   sr->cryptlen, sr->digest_dma,
				   pfce->batch.slot, flag, sr->status_buf,
				   sr->status_buf_dma);
	} else if (pfce_is_aead(sr->chain_mode)) {
		struct aead_request *req = sr->req;

		pfce_msg_gcm_pack(&pfce->transport.mu, sr->encrypt,
				  sr->key_slot, sr->key_token, req->iv,
				  GCM_AES_IV_SIZE, sr->src_dma, sr->dst_dma,
				  sr->cryptlen, sr->tag_dma, sr->taglen,
				  sr->aad_dma, sr->aadlen, pfce->batch.slot,
				  flag, sr->status_buf, sr->status_buf_dma);
	} else {
		struct skcipher_request *req = sr->req;

		pfce_msg_aes_pack(&pfce->transport.mu, sr->chain_mode,
				  sr->encrypt, sr->key_slot, sr->key_token,
				  req->iv, sr->src_dma, sr->dst_dma,
				  sr->cryptlen, pfce->batch.slot, flag,
				  sr->status_buf, sr->status_buf_dma);
	}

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
		tail_of_burst = !pfce->sw_ring.count;

	/*
	 * A request queued just after this reads the count will queue the worker
	 * itself, so the doorbell it needs is still arranged either way.
	 */
	if (tail_of_burst) {
		pfce_msg_set_irq(&pfce->transport.mu, last);
		pfce->batch.sr[last]->irq = true;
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
			enum pfce_aes_chain_mode mode = sr->chain_mode;
			void *req = sr->req;

			pfce_release_slot(pfce, sr);
			pfce_finalize(pfce->engine, mode, req, ret);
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
			if (sr->irq)
				pfce->inflight.irq_count++;
		}
	}

done:
	pfce->batch.slot = 0;
	pfce->batch.mask = 0;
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
		enum pfce_aes_chain_mode mode;
		struct pfce_sw_req *sr;
		void *req;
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
			if (sr->irq)
				pfce->inflight.irq_count--;
			pfce->inflight.last_reaped_id = sr->req_id;
		}

		/*
		 * Firmware writes a status buffer only when that request fails,
		 * so anything other than the preset success value is an error.
		 * Each request carries its own, so one failure does not taint
		 * the requests around it.
		 *
		 * A GCM decrypt whose tag does not verify reports itself the
		 * same way, but it is not a device failure: it is the answer
		 * the caller asked for. Report it as -EBADMSG and without a
		 * message, so a stream of forged packets cannot flood the log.
		 */
		if (sr->status_buf->status_code != PFCE_PACK_MSG_STATUS_SUCCESS) {
			if (pfce_is_aead(sr->chain_mode) && !sr->encrypt &&
			    sr->status_buf->error_info ==
			    PFCE_EINFO_VERIFY_FAILED) {
				err = -EBADMSG;
			} else if (sr->status_buf->error_info ==
				   PFCE_EINFO_TOKEN_MISMATCH) {
				/*
				 * The slot this request named is no longer the
				 * one the key was loaded into, or the key has
				 * been wiped out from under it. Said once per
				 * device: the transform cannot recover on its
				 * own, and every later request of it would
				 * repeat the message.
				 */
				dev_warn_once(pfce->dev,
					      "key slot %u rejected the token; offload is lost for this key\n",
					      sr->key_slot);
				err = -EIO;
			} else {
				dev_err(pfce->dev,
					"request failed: status 0x%x, error info 0x%x\n",
					sr->status_buf->status_code,
					sr->status_buf->error_info);
				err = -EIO;
			}
		}

		pfce->stats.reaped++;

		/*
		 * The counter block is part of the caller's state for a stream
		 * mode, so it has to be moved on before the request is handed
		 * back. Done only on success, and only once the status has been
		 * read, so a failed request leaves it untouched.
		 */
		if (!err && sr->chain_mode == PFCE_AES_CHAIN_CTR)
			pfce_ctr_advance_iv(sr);

		/*
		 * The tag firmware produced for an encrypt lives in the staging
		 * buffer, and belongs at the end of the caller's destination
		 * scatterlist. Copied before the slot is released, because that
		 * is what hands the buffer to the next request.
		 */
		if (!err && pfce_is_aead(sr->chain_mode) && sr->encrypt)
			pfce_gcm_copy_out_tag(pfce, sr);

		/*
		 * Likewise the digest of a hash, which firmware leaves in the
		 * staging buffer. Copied before the slot is released, for the
		 * same reason.
		 */
		if (!err && pfce_is_ahash(sr->chain_mode))
			pfce_hmac_copy_out_digest(pfce, sr);

		mode = sr->chain_mode;
		req = sr->req;
		pfce_release_slot(pfce, sr);
		pfce_finalize(pfce->engine, mode, req, err);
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
	u32 inflight = 0, queued = 0, last_reaped_id = 0;
	bool stalled = false;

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
			  pfce->inflight.last_reaped_id)) {
		queue_work(pfce->consumer.wq, &pfce->consumer.work);
		return;
	}

	/*
	 * Nothing flagged in flight, with either a request held back because
	 * less than min_push_depth credit is free or an empty ring, means no
	 * doorbell is coming and these requests will not be reaped. A ready
	 * request with credit to spare is not a stall: it was published after
	 * staging stopped, and publishing it kicks the consumer.
	 *
	 * The doorbell interval is clamped below the longest run the consumer
	 * can stop on and the tail of a burst is always flagged, so neither
	 * stall is reachable unless that reasoning is wrong. Say so once,
	 * because the alternative is a silent hang of the caller.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		struct pfce_sw_req *t = &pfce->sw_ring.slot[pfce->sw_ring.tail];

		if (pfce->inflight.irq_count) {
			pfce->stats.exit_wait_irq++;
		} else if (pfce->sw_ring.count && t->state == SR_QUEUED &&
			   pfce->inflight.credit - pfce->inflight.count <
			   pfce->min_push_depth) {
			pfce->stats.exit_blocked++;
			stalled = true;
		} else if (!pfce->sw_ring.count) {
			pfce->stats.exit_empty++;
			stalled = true;
		} else {
			pfce->stats.exit_no_irq++;
		}

		/* Report the first one only, but keep counting all of them. */
		if (stalled) {
			stalled = !pfce->stats.stall_warned;
			pfce->stats.stall_warned = true;
			inflight = pfce->inflight.count;
			queued = pfce->sw_ring.count;
			last_reaped_id = pfce->inflight.last_reaped_id;
		}
	}

	/*
	 * Outside the lock: a stalled exit is a driver bug rather than corrupt
	 * accounting, so it is reported without a splat, which would trip
	 * panic_on_warn for a condition the counters already record.
	 */
	if (stalled)
		dev_warn(pfce->dev,
			 "consumer idle with %u in flight, %u queued and no doorbell armed, done_id 0x%08x, last reaped 0x%08x\n",
			 inflight, queued, pfce_msg_done_id(&pfce->transport.mu),
			 last_reaped_id);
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
/*
 * Claim the next ring slot for a request. Returns the slot, or NULL when the
 * ring cannot take the request and it should be retried; the caller turns that
 * into -ENOSPC. Shared by both request types, so it records only what does not
 * depend on which one this is.
 */
static struct pfce_sw_req *pfce_claim_slot(struct pfce_dev *pfce, void *req,
					   enum pfce_aes_chain_mode chain_mode,
					   bool encrypt,
					   const struct pfce_key_ref *key_ref)
{
	struct pfce_sw_req *sr;

	guard(spinlock_irqsave)(&pfce->lock);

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
		 * Ring full. The caller returns -ENOSPC, which makes the
		 * crypto engine put the request back at the head of its queue
		 * and retry it, preserving order. Kick the consumer as well, so
		 * progress does not depend on another request arriving.
		 */
		atomic64_inc(&pfce->stats.enospc);
		queue_work(pfce->consumer.wq, &pfce->consumer.work);
		return NULL;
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
		return NULL;
	}

	sr->req = req;
	sr->encrypt = encrypt;
	sr->chain_mode = chain_mode;
	sr->key_slot = key_ref->slot;
	sr->key_token = key_ref->token;

	pfce->sw_ring.head = (pfce->sw_ring.head + 1) % PFCE_SW_FIFO_DEPTH;
	pfce->sw_ring.count++;
	pfce->sw_ring.occupancy++;

	return sr;
}

/*
 * Give back a slot that was claimed but never published. It is still the most
 * recently claimed one, so the head can simply step back over it.
 */
static void pfce_drop_slot(struct pfce_dev *pfce, struct pfce_sw_req *sr)
{
	guard(spinlock_irqsave)(&pfce->lock);

	pfce->sw_ring.head = (pfce->sw_ring.head + PFCE_SW_FIFO_DEPTH - 1) %
			     PFCE_SW_FIFO_DEPTH;
	pfce->sw_ring.count--;
	pfce->sw_ring.occupancy--;
	sr->req = NULL;
	sr->state = SR_FREE;
}

/* Publish a fully described slot and prompt the consumer to stage it. */
static void pfce_publish_slot(struct pfce_dev *pfce, struct pfce_sw_req *sr)
{
	/*
	 * Published only now that the slot is fully described, so the consumer
	 * never sees a half-built descriptor.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock)
		sr->state = SR_QUEUED;

	queue_work(pfce->consumer.wq, &pfce->consumer.work);
}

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
		pfce_finalize(engine, ctx->chain_mode, req,
			      pfce_fallback_crypt(req));
		return 0;
	}

	sr = pfce_claim_slot(pfce, req, ctx->chain_mode, rctx->encrypt,
			     &ctx->key_ref);
	if (!sr)
		return -ENOSPC;

	sr->cryptlen = req->cryptlen;
	sr->src_sg = req->src;
	sr->dst_sg = req->dst;

	ret = pfce_map_request(pfce, sr);
	if (ret) {
		pfce_drop_slot(pfce, sr);
		pfce_finalize(engine, ctx->chain_mode, req, ret);
		return 0;
	}

	pfce_publish_slot(pfce, sr);

	return 0;
}

/*
 * Run a request on the software AEAD fallback. Synchronous like the skcipher
 * one, so the request is done by the time this returns.
 */
static int pfce_fallback_aead_crypt(struct aead_request *req)
{
	struct crypto_aead *tfm = crypto_aead_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	struct pfce_aead_req_ctx *rctx = aead_request_ctx(req);

	atomic64_inc(&ctx->pfce->stats.fallback[rctx->fb_reason]);

	aead_request_set_tfm(&rctx->fallback_req, ctx->fallback_aead);
	aead_request_set_callback(&rctx->fallback_req, req->base.flags,
				  NULL, NULL);
	aead_request_set_crypt(&rctx->fallback_req, req->src, req->dst,
			       req->cryptlen, req->iv);
	aead_request_set_ad(&rctx->fallback_req, req->assoclen);

	return rctx->encrypt ?
	       crypto_aead_encrypt(&rctx->fallback_req) :
	       crypto_aead_decrypt(&rctx->fallback_req);
}

/*
 * Gather the parts of a GCM request the descriptor names separately from the
 * payload: the associated data, and on a decrypt the tag to verify against.
 *
 * Both are copied into per-slot staging buffers rather than mapped in place.
 * They are small and they sit in the same scatterlist as the payload, so
 * naming them to the engine directly would need two more mappings of a list
 * that may well be fragmented, for a handful of bytes.
 */
static void pfce_gcm_stage_aad_and_tag(struct pfce_dev *pfce,
				       struct pfce_sw_req *sr)
{
	struct aead_request *req = sr->req;

	if (sr->aadlen) {
		scatterwalk_map_and_copy(sr->aad, req->src, 0, sr->aadlen, 0);
		dma_sync_single_for_device(pfce->dev, sr->aad_dma, sr->aadlen,
					   DMA_TO_DEVICE);
	}

	/*
	 * On an encrypt the tag buffer is an output, so there is nothing to
	 * seed it with. On a decrypt it carries the tag the caller expects,
	 * which sits just past the payload in the source list.
	 */
	if (!sr->encrypt) {
		scatterwalk_map_and_copy(sr->tag, req->src,
					 sr->aadlen + sr->cryptlen,
					 sr->taglen, 0);
		dma_sync_single_for_device(pfce->dev, sr->tag_dma, sr->taglen,
					   DMA_TO_DEVICE);
	}
}

/*
 * True when the payload occupies a scatterlist entry of its own, with the
 * associated data ending exactly where that entry starts and the entry holding
 * exactly @payload_len bytes.
 *
 * The descriptor names the payload by address and length, so it cannot
 * describe a payload that shares an entry with the associated data before it
 * or the tag after it. Checking the layout here is what lets the mapping path
 * stay the one the chaining modes use. On a decrypt the source tag must
 * therefore sit in a following entry, not in the payload one.
 */
static bool pfce_gcm_payload_is_separate(struct scatterlist *sg, u32 assoclen,
					 u32 payload_len,
					 struct scatterlist **payload)
{
	unsigned int skipped = 0;

	/* Walk whole entries until the associated data has been accounted for. */
	while (sg && skipped < assoclen) {
		skipped += sg->length;
		sg = sg_next(sg);
	}

	if (skipped != assoclen || !sg)
		return false;

	if (sg->length != payload_len)
		return false;

	*payload = sg;

	return true;
}

static int pfce_aead_do_one_req(struct crypto_engine *engine, void *areq)
{
	struct aead_request *req = aead_request_cast(areq);
	struct crypto_aead *tfm = crypto_aead_reqtfm(req);
	struct pfce_aead_req_ctx *rctx = aead_request_ctx(req);
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	struct scatterlist *src_payload, *dst_payload;
	struct pfce_dev *pfce = ctx->pfce;
	struct pfce_sw_req *sr;
	int ret;

	if (rctx->use_fallback) {
		pfce_finalize(engine, ctx->chain_mode, req,
			      pfce_fallback_aead_crypt(req));
		return 0;
	}

	sr = pfce_claim_slot(pfce, req, ctx->chain_mode, rctx->encrypt,
			     &ctx->key_ref);
	if (!sr)
		return -ENOSPC;

	/*
	 * The payload of a decrypt is what is left once the tag at the end is
	 * set aside; for an encrypt the tag is not there yet.
	 */
	sr->taglen = crypto_aead_authsize(tfm);
	sr->aadlen = req->assoclen;
	sr->cryptlen = rctx->encrypt ? req->cryptlen
				     : req->cryptlen - sr->taglen;

	/*
	 * Checked once the lengths are known, because the payload entry is
	 * found by walking past the associated data. A layout the descriptor
	 * cannot name is served in software instead.
	 *
	 * The source and destination are walked separately and against
	 * different lengths: on a decrypt the source carries the tag after the
	 * payload while the destination does not, and on an encrypt it is the
	 * other way round. An in-place request has one list, so the two walks
	 * would disagree about the entry length; it is given the source walk
	 * only, which is the list the engine both reads and writes.
	 */
	if (req->src == req->dst) {
		if (!pfce_gcm_payload_is_separate(req->src, sr->aadlen,
						  sr->cryptlen, &src_payload))
			goto fallback_layout;

		dst_payload = src_payload;
	} else {
		if (!pfce_gcm_payload_is_separate(req->src, sr->aadlen,
						  sr->cryptlen, &src_payload))
			goto fallback_layout;

		if (!pfce_gcm_payload_is_separate(req->dst, sr->aadlen,
						  sr->cryptlen, &dst_payload))
			goto fallback_layout;
	}

	sr->src_sg = src_payload;
	sr->dst_sg = dst_payload;

	ret = pfce_map_request(pfce, sr);
	if (ret) {
		pfce_drop_slot(pfce, sr);
		pfce_finalize(engine, ctx->chain_mode, req, ret);
		return 0;
	}

	pfce_gcm_stage_aad_and_tag(pfce, sr);

	pfce_publish_slot(pfce, sr);

	return 0;

fallback_layout:
	pfce_drop_slot(pfce, sr);
	rctx->fb_reason = PFCE_FB_LAYOUT;
	pfce_finalize(engine, ctx->chain_mode, req,
		      pfce_fallback_aead_crypt(req));

	return 0;
}

/*
 * Run a request on the software hash fallback. Synchronous like the other two,
 * so the digest is in place by the time this returns.
 */
static int pfce_fallback_ahash_digest(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	atomic64_inc(&ctx->pfce->stats.fallback[rctx->fb_reason]);

	ahash_request_set_tfm(&rctx->fallback_req, ctx->fallback_ahash);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   NULL, NULL);
	ahash_request_set_crypt(&rctx->fallback_req, req->src, req->result,
				req->nbytes);

	return crypto_ahash_digest(&rctx->fallback_req);
}

/*
 * Copy the digest firmware produced into the caller's result buffer. The
 * buffer is plain kernel memory rather than a scatterlist, so this is a
 * straight copy once the staging buffer has been synced. Shared by the keyed
 * and unkeyed hashes, which deliver their result the same way.
 */
static void pfce_hmac_copy_out_digest(struct pfce_dev *pfce,
				      struct pfce_sw_req *sr)
{
	struct ahash_request *req = sr->req;

	dma_sync_single_for_cpu(pfce->dev, sr->digest_dma, sr->digestlen,
				DMA_FROM_DEVICE);
	memcpy(req->result, sr->digest, sr->digestlen);
}

static int pfce_ahash_do_one_req(struct crypto_engine *engine, void *areq)
{
	struct ahash_request *req = ahash_request_cast(areq);
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_dev *pfce = ctx->pfce;
	struct pfce_sw_req *sr;
	int ret;

	if (rctx->use_fallback) {
		pfce_finalize(engine, ctx->chain_mode, req,
			      pfce_fallback_ahash_digest(req));
		return 0;
	}

	sr = pfce_claim_slot(pfce, req, ctx->chain_mode, true,
			     &ctx->key_ref);
	if (!sr)
		return -ENOSPC;

	sr->cryptlen = req->nbytes;
	sr->hash_algo = ctx->hash_algo;
	sr->digestlen = ctx->digestlen;

	/*
	 * A hash reads its input and writes its digest to a buffer of its own,
	 * so there is no destination scatterlist. The mapping path wants one,
	 * and naming the source for both directions would make it look like an
	 * in-place request and map it bidirectionally, which is exactly right:
	 * the engine only reads this list.
	 */
	sr->src_sg = req->src;
	sr->dst_sg = req->src;

	ret = pfce_map_request(pfce, sr);
	if (ret) {
		pfce_drop_slot(pfce, sr);
		pfce_finalize(engine, ctx->chain_mode, req, ret);
		return 0;
	}

	pfce_publish_slot(pfce, sr);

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

static int pfce_aead_crypt(struct aead_request *req, bool encrypt)
{
	struct crypto_aead *tfm = crypto_aead_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	struct pfce_aead_req_ctx *rctx = aead_request_ctx(req);
	unsigned int taglen = crypto_aead_authsize(tfm);
	unsigned int payload = req->cryptlen;
	int ret;

	rctx->encrypt = encrypt;

	/*
	 * The tag is part of the ciphertext, so on a decrypt it is included in
	 * cryptlen and has to come off before the payload is judged.
	 */
	if (!encrypt) {
		if (req->cryptlen < taglen)
			return -EINVAL;

		payload = req->cryptlen - taglen;
	}

	/*
	 * Gated as the chaining modes are, for the same reasons: the engine
	 * needs a key, works a whole block at a time and cannot describe a
	 * payload beyond one descriptor.
	 *
	 * GCM is a stream mode, so a caller may legitimately submit a payload
	 * that is not a whole number of blocks, and an empty one is valid as
	 * well -- it still produces a tag over the associated data. Both go to
	 * the fallback rather than being split, which keeps the single counter
	 * and the single tag in one implementation.
	 *
	 * The associated data is bounded too, because it is staged through a
	 * buffer of its own.
	 */
	rctx->use_fallback = true;
	if (!ctx->key_valid)
		rctx->fb_reason = PFCE_FB_NO_KEY;
	else if (!payload || !IS_ALIGNED(payload, AES_BLOCK_SIZE))
		rctx->fb_reason = PFCE_FB_UNALIGNED;
	else if (payload > PFCE_MAX_BUFFER_SIZE ||
		 req->assoclen > PFCE_MAX_AAD_SIZE)
		rctx->fb_reason = PFCE_FB_TOO_BIG;
	else
		rctx->use_fallback = false;

	ret = crypto_transfer_aead_request_to_engine(ctx->pfce->engine, req);

	/* Stopped across a suspend, exactly as for a skcipher. */
	if (ret == -ESHUTDOWN) {
		rctx->fb_reason = PFCE_FB_STOPPED;
		return pfce_fallback_aead_crypt(req);
	}

	return ret;
}

static int pfce_aead_encrypt(struct aead_request *req)
{
	return pfce_aead_crypt(req, true);
}

static int pfce_aead_decrypt(struct aead_request *req)
{
	return pfce_aead_crypt(req, false);
}

/*
 * The engine computes a digest in one shot: it is given the whole message and
 * returns the result, with no way to hand it a partial state or to read one
 * back. A multi-part request therefore cannot be offloaded at all, and only
 * the one-shot digest below goes to the engine; the staged entry points hand
 * everything to the fallback.
 *
 * The algorithm still has to offer them, because the hash API requires the
 * full set and a caller may use either style.
 */
static int pfce_ahash_init(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_tfm(&rctx->fallback_req, ctx->fallback_ahash);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);

	return crypto_ahash_init(&rctx->fallback_req);
}

static int pfce_ahash_update(struct ahash_request *req)
{
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_crypt(&rctx->fallback_req, req->src, NULL,
				req->nbytes);

	return crypto_ahash_update(&rctx->fallback_req);
}

static int pfce_ahash_final(struct ahash_request *req)
{
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_crypt(&rctx->fallback_req, NULL, req->result, 0);

	return crypto_ahash_final(&rctx->fallback_req);
}

static int pfce_ahash_finup(struct ahash_request *req)
{
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_crypt(&rctx->fallback_req, req->src, req->result,
				req->nbytes);

	return crypto_ahash_finup(&rctx->fallback_req);
}

static int pfce_ahash_export(struct ahash_request *req, void *out)
{
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	return crypto_ahash_export(&rctx->fallback_req, out);
}

static int pfce_ahash_import(struct ahash_request *req, const void *in)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);

	ahash_request_set_tfm(&rctx->fallback_req, ctx->fallback_ahash);
	ahash_request_set_callback(&rctx->fallback_req, req->base.flags,
				   req->base.complete, req->base.data);

	return crypto_ahash_import(&rctx->fallback_req, in);
}

static int pfce_ahash_digest(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct pfce_ahash_req_ctx *rctx = ahash_request_ctx(req);
	int ret;

	/*
	 * Gated as the ciphers are, less the block alignment: a hash takes a
	 * message of any length, and the engine pads it itself. An empty
	 * message is still left to the fallback, since a descriptor declaring
	 * a zero-length payload is not something firmware is specified to
	 * accept.
	 */
	rctx->use_fallback = true;
	if (!ctx->key_valid)
		rctx->fb_reason = PFCE_FB_NO_KEY;
	else if (!req->nbytes)
		rctx->fb_reason = PFCE_FB_UNALIGNED;
	else if (req->nbytes > PFCE_MAX_BUFFER_SIZE)
		rctx->fb_reason = PFCE_FB_TOO_BIG;
	else
		rctx->use_fallback = false;

	ret = crypto_transfer_hash_request_to_engine(ctx->pfce->engine, req);

	/* Stopped across a suspend, exactly as for the ciphers. */
	if (ret == -ESHUTDOWN) {
		rctx->fb_reason = PFCE_FB_STOPPED;
		return pfce_fallback_ahash_digest(req);
	}

	return ret;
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

static int pfce_aead_cra_init(struct crypto_aead *tfm)
{
	struct aead_alg *alg = crypto_aead_alg(tfm);
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);
	const char *name = crypto_tfm_alg_name(&tfm->base);
	struct pfce_skcipher_alg *p_alg;
	struct aead_engine_alg *ealg;

	ealg = container_of(alg, struct aead_engine_alg, base);
	p_alg = container_of(ealg, struct pfce_skcipher_alg, aead);
	ctx->pfce = p_alg->pfce;
	ctx->chain_mode = p_alg->chain_mode;

	ctx->fallback_aead = crypto_alloc_aead(name, 0, CRYPTO_ALG_ASYNC |
					       CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(ctx->fallback_aead))
		return dev_err_probe(ctx->pfce->dev, PTR_ERR(ctx->fallback_aead),
				     "failed to allocate %s fallback\n", name);

	crypto_aead_set_reqsize(tfm, sizeof(struct pfce_aead_req_ctx) +
				crypto_aead_reqsize(ctx->fallback_aead));

	return 0;
}

/*
 * Release the engine key slot a transform holds. Shared by both transform
 * types, because the slot is engine state and has nothing to do with which
 * kind of transform claimed it.
 */
static void pfce_release_key(struct pfce_cipher_ctx *ctx)
{
	/*
	 * Reached only once the crypto API has dropped the last reference to
	 * this transform, so nothing of ours can still be in flight for it and
	 * the slot is free to unload. Unlinking first keeps a concurrent resume
	 * from reloading a key that is about to be wiped.
	 *
	 * Gated on ownership, not on key validity: a slot whose key failed to
	 * load is still owned, and still holds whatever was in it, so it has
	 * to be unloaded here like any other. Unloading is also the only way
	 * the slot comes back: it would otherwise stay loaded until the engine
	 * is reset, whatever this driver does afterwards.
	 */
	if (ctx->slot_owned) {
		scoped_guard(mutex, &ctx->pfce->tfms_lock)
			list_del(&ctx->list);

		pfce_unload_key_slot(ctx->pfce, &ctx->key_ref,
				     pfce_is_ahash(ctx->chain_mode));
	}

	memzero_explicit(ctx->key, sizeof(ctx->key));
}

static void pfce_cra_exit(struct crypto_skcipher *tfm)
{
	struct pfce_cipher_ctx *ctx = crypto_skcipher_ctx(tfm);

	pfce_release_key(ctx);
	crypto_free_skcipher(ctx->fallback);
}

static void pfce_aead_cra_exit(struct crypto_aead *tfm)
{
	struct pfce_cipher_ctx *ctx = crypto_aead_ctx(tfm);

	pfce_release_key(ctx);
	crypto_free_aead(ctx->fallback_aead);
}

static int pfce_ahash_cra_init(struct crypto_ahash *tfm)
{
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);
	struct ahash_alg *alg = crypto_ahash_alg(tfm);
	const char *name = crypto_tfm_alg_name(crypto_ahash_tfm(tfm));
	struct pfce_skcipher_alg *p_alg;
	struct ahash_engine_alg *ealg;

	ealg = container_of(alg, struct ahash_engine_alg, base);
	p_alg = container_of(ealg, struct pfce_skcipher_alg, ahash);
	ctx->pfce = p_alg->pfce;
	ctx->chain_mode = p_alg->chain_mode;
	ctx->digestlen = crypto_ahash_digestsize(tfm);

	/*
	 * Which digest the engine should compute. Derived from the length
	 * rather than the name, because the length is what the algorithm
	 * already declares and the three the engine supports are distinct in
	 * it.
	 */
	switch (ctx->digestlen) {
	case SHA256_DIGEST_SIZE:
		ctx->hash_algo = PFCE_HASH_SHA256;
		break;
	case SHA384_DIGEST_SIZE:
		ctx->hash_algo = PFCE_HASH_SHA384;
		break;
	case SHA512_DIGEST_SIZE:
		ctx->hash_algo = PFCE_HASH_SHA512;
		break;
	default:
		return -EINVAL;
	}

	/*
	 * An unkeyed hash has no key to install, so there is nothing for a
	 * setkey to make valid and the request path's key gate would never
	 * open. Declare it satisfied here: such a transform is offloadable
	 * from the moment it is created, and it owns no slot, so the teardown
	 * path leaves it alone.
	 */
	if (pfce_is_plain_hash(ctx->chain_mode))
		ctx->key_valid = true;

	ctx->fallback_ahash = crypto_alloc_ahash(name, 0, CRYPTO_ALG_ASYNC |
						 CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(ctx->fallback_ahash))
		return dev_err_probe(ctx->pfce->dev,
				     PTR_ERR(ctx->fallback_ahash),
				     "failed to allocate %s fallback\n", name);

	crypto_ahash_set_reqsize(tfm, sizeof(struct pfce_ahash_req_ctx) +
				 crypto_ahash_reqsize(ctx->fallback_ahash));

	return 0;
}

static void pfce_ahash_cra_exit(struct crypto_ahash *tfm)
{
	struct pfce_cipher_ctx *ctx = crypto_ahash_ctx(tfm);

	pfce_release_key(ctx);
	crypto_free_ahash(ctx->fallback_ahash);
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
 *
 * GCM is the one AEAD entry, so it names no keysizes: an AEAD declares what it
 * accepts through its setkey rather than in the algorithm. It is a stream mode
 * as well, hence the block size of one.
 *
 * The HMAC entries are hashes, and declare the block size of the hash they are
 * built on rather than an AES one, because that is what the API reports to a
 * caller staging a message. They differ only in the digest they produce, which
 * is also what selects the hash in the descriptor.
 *
 * The plain hash entries are the same again without a key: the engine computes
 * an unkeyed digest with a descriptor of its own, so they name no setkey and
 * are told apart from the HMAC ones by their chaining mode alone.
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
	{
		.aead.base = {
			.base = {
				.cra_name = "gcm(aes)",
				.cra_driver_name = "gcm-aes-pfce",
				.cra_blocksize = 1,
			},
			.ivsize = GCM_AES_IV_SIZE,
			.maxauthsize = AES_BLOCK_SIZE,
		},
		.chain_mode = PFCE_AES_CHAIN_GCM,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "hmac(sha256)",
					.cra_driver_name = "hmac-sha256-pfce",
					.cra_blocksize = SHA256_BLOCK_SIZE,
				},
				.digestsize = SHA256_DIGEST_SIZE,
				.statesize = sizeof(struct sha256_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HMAC,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "hmac(sha384)",
					.cra_driver_name = "hmac-sha384-pfce",
					.cra_blocksize = SHA512_BLOCK_SIZE,
				},
				.digestsize = SHA384_DIGEST_SIZE,
				.statesize = sizeof(struct sha512_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HMAC,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "hmac(sha512)",
					.cra_driver_name = "hmac-sha512-pfce",
					.cra_blocksize = SHA512_BLOCK_SIZE,
				},
				.digestsize = SHA512_DIGEST_SIZE,
				.statesize = sizeof(struct sha512_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HMAC,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "sha256",
					.cra_driver_name = "sha256-pfce",
					.cra_blocksize = SHA256_BLOCK_SIZE,
				},
				.digestsize = SHA256_DIGEST_SIZE,
				.statesize = sizeof(struct sha256_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HASH,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "sha384",
					.cra_driver_name = "sha384-pfce",
					.cra_blocksize = SHA512_BLOCK_SIZE,
				},
				.digestsize = SHA384_DIGEST_SIZE,
				.statesize = sizeof(struct sha512_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HASH,
	},
	{
		.ahash.base = {
			.halg = {
				.base = {
					.cra_name = "sha512",
					.cra_driver_name = "sha512-pfce",
					.cra_blocksize = SHA512_BLOCK_SIZE,
				},
				.digestsize = SHA512_DIGEST_SIZE,
				.statesize = sizeof(struct sha512_state),
			},
		},
		.chain_mode = PFCE_AES_CHAIN_HASH,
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

/* The same, for the AEAD entry. */
static void pfce_aead_alg_init(struct pfce_skcipher_alg *t_alg)
{
	struct aead_alg *alg = &t_alg->aead.base;

	alg->base.cra_module = THIS_MODULE;
	alg->base.cra_priority = PFCE_CRYPT_PRIORITY;
	alg->base.cra_ctxsize = sizeof(struct pfce_cipher_ctx);
	alg->base.cra_flags |= CRYPTO_ALG_ASYNC | CRYPTO_ALG_NEED_FALLBACK;

	alg->setkey = pfce_gcm_setkey;
	alg->setauthsize = pfce_gcm_setauthsize;
	alg->encrypt = pfce_aead_encrypt;
	alg->decrypt = pfce_aead_decrypt;
	alg->init = pfce_aead_cra_init;
	alg->exit = pfce_aead_cra_exit;

	t_alg->aead.op.do_one_request = pfce_aead_do_one_req;
}

/* The same, for a hash entry. */
static void pfce_ahash_alg_init(struct pfce_skcipher_alg *t_alg)
{
	struct ahash_alg *alg = &t_alg->ahash.base;
	struct crypto_alg *base = &alg->halg.base;

	base->cra_module = THIS_MODULE;
	base->cra_priority = PFCE_CRYPT_PRIORITY;
	base->cra_ctxsize = sizeof(struct pfce_cipher_ctx);
	base->cra_flags |= CRYPTO_ALG_ASYNC | CRYPTO_ALG_NEED_FALLBACK;

	alg->init_tfm = pfce_ahash_cra_init;
	alg->exit_tfm = pfce_ahash_cra_exit;

	alg->init = pfce_ahash_init;
	alg->update = pfce_ahash_update;
	alg->final = pfce_ahash_final;
	alg->finup = pfce_ahash_finup;
	alg->digest = pfce_ahash_digest;
	alg->export = pfce_ahash_export;
	alg->import = pfce_ahash_import;

	/*
	 * Only the keyed entries take a key. Leaving this NULL for an unkeyed
	 * hash is what makes the crypto API report it as such, and what keeps
	 * a caller from keying a transform that has no slot to put a key in.
	 */
	if (!pfce_is_plain_hash(t_alg->chain_mode))
		alg->setkey = pfce_hmac_setkey;

	t_alg->ahash.op.do_one_request = pfce_ahash_do_one_req;
}

/*
 * Report which path the mapped requests took. Anything other than "direct"
 * was copied by the CPU on the way in and, for a cipher, again on the way out.
 */
static void pfce_stats_show_paths(struct seq_file *sf, struct pfce_dev *pfce)
{
	u64 direct = atomic64_read(&pfce->stats.direct);
	u64 frag = atomic64_read(&pfce->stats.bounce_frag);
	u64 addr = atomic64_read(&pfce->stats.bounce_addr);
	u64 bytes = atomic64_read(&pfce->stats.bounce_bytes);
	u64 mapped = direct + frag + addr;

	seq_printf(sf, "direct\t\t%llu\t%llu%%\n", direct,
		   mapped ? direct * 100 / mapped : 0);
	seq_printf(sf, "bounce\t\t%llu\t%llu%%\n", frag + addr,
		   mapped ? (frag + addr) * 100 / mapped : 0);
	seq_printf(sf, "  frag\t\t%llu\n", frag);
	seq_printf(sf, "  addr\t\t%llu\n", addr);
	seq_printf(sf, "bounce_bytes\t%llu\n", bytes);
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
	u32 inflight, irq_inflight, queued, done_unreaped = 0;
	u32 done_id, last_reaped_id;
	u32 dirty;
	u32 i;

	seq_printf(sf, "credit\t\t%u\n", pfce->inflight.credit);
	seq_printf(sf, "min_depth\t%u\n", pfce->min_push_depth);
	seq_printf(sf, "pushes\t\t%llu\n", pushes);
	seq_printf(sf, "irqs\t\t%llu\n", pfce->stats.irqs);
	seq_printf(sf, "reaped\t\t%llu\n", pfce->stats.reaped);
	seq_printf(sf, "enospc\t\t%lld\n", atomic64_read(&pfce->stats.enospc));
	seq_printf(sf, "slot_busy\t%lld\n",
		   atomic64_read(&pfce->stats.slot_busy));
	seq_printf(sf, "exit_wait_irq\t%llu\n", pfce->stats.exit_wait_irq);
	seq_printf(sf, "exit_blocked\t%llu\n", pfce->stats.exit_blocked);
	seq_printf(sf, "exit_empty\t%llu\n", pfce->stats.exit_empty);
	seq_printf(sf, "exit_no_irq\t%llu\n", pfce->stats.exit_no_irq);

	/*
	 * Read the finished id under the lock, so it cannot go stale against
	 * the tail the walk below starts from: a reap landing in between would
	 * advance the tail past requests this id still covers, and the count
	 * would come out low in exactly the stalled case it is meant to show.
	 *
	 * The walk stops at the first request the engine has not finished, so
	 * it normally ends at once. A stall is the case where it does not, and
	 * there it runs the length of the in-flight ring, bounded by the
	 * credit. That is a few hundred integer comparisons on a debugfs read,
	 * which is not worth restructuring the lock for.
	 */
	scoped_guard(spinlock_irqsave, &pfce->lock) {
		done_id = pfce_msg_done_id(&pfce->transport.mu);
		inflight = pfce->inflight.count;
		irq_inflight = pfce->inflight.irq_count;
		queued = pfce->sw_ring.count;
		last_reaped_id = pfce->inflight.last_reaped_id;
		for (i = 0; i < inflight; i++) {
			u32 idx = (pfce->inflight.tail + i) % pfce->inflight.ring_size;
			struct pfce_sw_req *sr = pfce->inflight.ring[idx];

			if (pfce_id_after(sr->req_id, done_id))
				break;
			done_unreaped++;
		}
	}

	seq_printf(sf, "inflight\t%u\n", inflight);
	seq_printf(sf, "irq_inflight\t%u\n", irq_inflight);
	seq_printf(sf, "done_unreaped\t%u\n", done_unreaped);
	seq_printf(sf, "queued\t\t%u\n", queued);
	seq_printf(sf, "done_id\t\t0x%08x\n", done_id);
	seq_printf(sf, "last_reaped_id\t0x%08x\n", last_reaped_id);

	/*
	 * Firmware owns the caches, so there is no free count to report: the
	 * enclave draws on the same slots and the driver is not told when it
	 * does. @no_key_slot is what is left to watch, and it is the useful
	 * number anyway: it says a transform was denied offload because the
	 * cache it needed was full.
	 */
	scoped_guard(spinlock, &pfce->lock)
		dirty = bitmap_weight(pfce->key_slots_dirty,
				      PFCE_MAX_KEY_SLOTS);

	if (dirty)
		seq_printf(sf, "key_slots\t%u not unloaded\n", dirty);
	seq_printf(sf, "no_key_slot\t%lld\n",
		   atomic64_read(&pfce->stats.no_key_slot));

	for (i = 0; i < PFCE_FB_REASONS; i++)
		fallback += atomic64_read(&pfce->stats.fallback[i]);

	seq_printf(sf, "fallback\t%llu\n", fallback);

	pfce_stats_show_paths(sf, pfce);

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
	pfce->stats.exit_wait_irq = 0;
	pfce->stats.exit_blocked = 0;
	pfce->stats.exit_empty = 0;
	pfce->stats.exit_no_irq = 0;
	pfce->stats.stall_warned = false;
	atomic64_set(&pfce->stats.enospc, 0);
	atomic64_set(&pfce->stats.slot_busy, 0);
	atomic64_set(&pfce->stats.no_key_slot, 0);
	atomic64_set(&pfce->stats.direct, 0);
	atomic64_set(&pfce->stats.bounce_frag, 0);
	atomic64_set(&pfce->stats.bounce_addr, 0);
	atomic64_set(&pfce->stats.bounce_bytes, 0);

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
 * Release the bounce buffers. There is no managed variant of a non-coherent
 * allocation, so this runs as a devres action instead.
 */
static void pfce_free_bounce(void *data)
{
	struct pfce_dev *pfce = data;
	u32 i;

	for (i = 0; i < PFCE_SW_FIFO_DEPTH; i++) {
		struct pfce_sw_req *sr = &pfce->sw_ring.slot[i];

		if (sr->bounce_src)
			dma_free_noncoherent(pfce->dev, PFCE_MAX_BUFFER_SIZE,
					     sr->bounce_src, sr->bounce_src_dma,
					     DMA_TO_DEVICE);
		if (sr->bounce_dst)
			dma_free_noncoherent(pfce->dev, PFCE_MAX_BUFFER_SIZE,
					     sr->bounce_dst, sr->bounce_dst_dma,
					     DMA_FROM_DEVICE);
	}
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
	int ret;

	pfce->sw_ring.slot = devm_kcalloc(pfce->dev, PFCE_SW_FIFO_DEPTH,
					  sizeof(*pfce->sw_ring.slot),
					  GFP_KERNEL);
	if (!pfce->sw_ring.slot)
		return -ENOMEM;

	/*
	 * Registered before anything is allocated, so a failure part way
	 * through the loop below releases whatever it already got. Released
	 * before the slot array itself, which was allocated first.
	 */
	ret = devm_add_action_or_reset(pfce->dev, pfce_free_bounce, pfce);
	if (ret)
		return ret;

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
		 *
		 * Allocated non-coherent, i.e. CPU-cached. The device is not
		 * cache-coherent, so a coherent allocation would be mapped
		 * uncached and every copy through it, the copy of the result
		 * back to the caller in pfce_release_slot() above all, would
		 * run at uncached speed. That copy is what bounds throughput
		 * once a payload spans pages. The cost is explicit syncs:
		 *  - pfce_map_request(): for_device on @bounce_src
		 *    (DMA_TO_DEVICE) and on @bounce_dst (DMA_FROM_DEVICE)
		 *  - pfce_release_slot(): for_cpu on @bounce_dst
		 *    (DMA_FROM_DEVICE)
		 */
		sr->bounce_src = dma_alloc_noncoherent(pfce->dev,
						       PFCE_MAX_BUFFER_SIZE,
						       &sr->bounce_src_dma,
						       DMA_TO_DEVICE,
						       GFP_KERNEL);
		if (!sr->bounce_src)
			return -ENOMEM;

		sr->bounce_dst = dma_alloc_noncoherent(pfce->dev,
						       PFCE_MAX_BUFFER_SIZE,
						       &sr->bounce_dst_dma,
						       DMA_FROM_DEVICE,
						       GFP_KERNEL);
		if (!sr->bounce_dst)
			return -ENOMEM;

		/*
		 * Staging buffers for the parts of a GCM request that are not
		 * the payload. Allocated for every slot, because any slot may
		 * serve a GCM request, and kept for the lifetime of the device
		 * like the bounce buffers above.
		 */
		sr->aad = dmam_alloc_coherent(pfce->dev, PFCE_MAX_AAD_SIZE,
					      &sr->aad_dma, GFP_KERNEL);
		if (!sr->aad)
			return -ENOMEM;

		sr->tag = dmam_alloc_coherent(pfce->dev, AES_BLOCK_SIZE,
					      &sr->tag_dma, GFP_KERNEL);
		if (!sr->tag)
			return -ENOMEM;

		/*
		 * Digest buffer of a hash request, keyed or not. Sized for the
		 * largest digest the engine can produce, so one allocation
		 * serves every hash it supports.
		 */
		sr->digest = dmam_alloc_coherent(pfce->dev, SHA512_DIGEST_SIZE,
						 &sr->digest_dma, GFP_KERNEL);
		if (!sr->digest)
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
	 * The consumer can stop with as many as credit - min_push_depth + 1
	 * requests in flight, and once it does only a doorbell brings it back,
	 * so a run that long has to contain a flagged request. Clamping the
	 * interval to credit - min_push_depth guarantees that.
	 *
	 * At the usual credit this costs almost nothing, 248 requests between
	 * doorbells instead of 252. On a part whose FIFO is barely deeper than
	 * a batch the clamp reaches zero and every descriptor asks for one,
	 * which is the intended trade: correctness over interrupt count.
	 */
	pfce->irq_coalesce = umin(PFCE_IRQ_COALESCE,
				  pfce->inflight.credit - pfce->min_push_depth);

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

		if (pfce_is_ahash(t_alg->chain_mode))
			crypto_engine_unregister_ahash(&t_alg->ahash);
		else if (pfce_is_aead(t_alg->chain_mode))
			crypto_engine_unregister_aead(&t_alg->aead);
		else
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
		const char *name;

		t_alg->pfce = pfce;

		if (pfce_is_ahash(t_alg->chain_mode)) {
			pfce_ahash_alg_init(t_alg);
			name = t_alg->ahash.base.halg.base.cra_driver_name;
			ret = crypto_engine_register_ahash(&t_alg->ahash);
		} else if (pfce_is_aead(t_alg->chain_mode)) {
			pfce_aead_alg_init(t_alg);
			name = t_alg->aead.base.base.cra_driver_name;
			ret = crypto_engine_register_aead(&t_alg->aead);
		} else {
			pfce_skcipher_alg_init(t_alg);
			name = t_alg->skcipher.base.base.cra_driver_name;
			ret = crypto_engine_register_skcipher(&t_alg->skcipher);
		}

		if (ret) {
			dev_warn(pfce->dev, "%s registration failed: %d\n",
				 name, ret);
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
	 * Retry the slots an unload failed to wipe, before anything is
	 * reloaded: the service has just been reopened, so firmware is
	 * answering, and a slot recovered here is free for the next
	 * transform rather than lost until the engine is reset.
	 */
	pfce_retry_dirty_slots(pfce);

	if (!pfce_msg_done_id(&pfce->transport.mu)) {
		/*
		 * The key slots came back empty, so put the keys back. Reloaded
		 * unconditionally because firmware offers no way to read a slot back:
		 * the driver cannot tell a slot that survived from one that did not,
		 * so it assumes the worst rather than risk offloading to an empty one.
		 *
		 * A reload does not restore the slot the transform had: firmware
		 * allocates afresh and mints a new token, so what comes back has
		 * to be adopted. The old reference is simply dropped rather than
		 * unloaded, because the cache it named is gone with the power
		 * cycle that emptied it.
		 */
		scoped_guard(mutex, &pfce->tfms_lock) {
			list_for_each_entry(ctx, &pfce->tfms, list) {
				struct pfce_key_ref ref;

				if (pfce_is_ahash(ctx->chain_mode))
					ret = pfce_msg_load_hmac_key(pfce->transport.se,
								     ctx->hash_algo,
								     ctx->key,
								     ctx->keylen,
								     &ref);
				else
					ret = pfce_msg_load_key(pfce->transport.se,
								ctx->key, ctx->keylen,
								&ref);

				if (!ret && !pfce_slot_in_range(pfce, ref.slot))
					ret = -ERANGE;

				/*
				 * Set either way: a transform downgraded by an earlier
				 * failure is offloading again once its key is back, and
				 * one that fails here must not offload to a slot whose
				 * contents are unknown. The slot stays owned in both
				 * cases, so teardown still unloads it.
				 */
				ctx->key_valid = !ret;

				if (ret) {
					dev_err(dev,
						"failed to restore key slot %u: %d\n",
						ctx->key_ref.slot, ret);
					continue;
				}

				ctx->key_ref = ref;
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
