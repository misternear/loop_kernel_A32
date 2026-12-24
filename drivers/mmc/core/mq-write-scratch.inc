/* SPDX-License-Identifier: GPL-2.0 */
/*
 * One private, unregistered 512-byte scratch disk on the existing selected
 * read-only SD queue. No new dev_t or writable userspace block interface.
 * The only submitted write is a kernel-owned, immutable one-shot bio;
 * normal blk-mq allocation, scheduler insertion, dispatch, tag timeout
 * and terminal completion are exercised. Never retry after dispatch.
 */
#include <linux/blk-cgroup.h>

#define A32_SCRATCH_OPF (REQ_OP_WRITE | REQ_SYNC | REQ_NOMERGE | REQ_NOWAIT)

enum scratch_state {
	SCRATCH_UNARMED, SCRATCH_ARMING, SCRATCH_SUBMITTED,
	SCRATCH_VERIFIED, SCRATCH_FAILED, SCRATCH_QUARANTINED,
};

struct mmc_a32_scratch {
	struct gendisk *disk; /* never device_add_disk() */
	spinlock_t lock;
	wait_queue_head_t wait;
	bool blocked, active, arm_registered, status_registered;
	bool bio_done, claimed, started, retained, committed, cancelled;
	u64 epoch;
	atomic_t dispatched;
	enum scratch_state state;
	blk_status_t bio_status;
	int error;
	/* Persist across lost connection or an uncertified hardware retirement. */
	struct page *page;
	struct bio *bio;
	struct shash_desc *desc;
	struct crypto_shash *tfm;
	u8 original[32], guard[32], pattern[32];
};

/*
 * One physical pilot and one arm per boot. No PM-notifier dereference of
 * a card, sysfs job or struct mmc_a32_pilot. For the selected slot these
 * writes serialize under the physical mmc_host lock. A waiter holds no
 * driver lock and the waitqueue outlives card detach and sysfs callbacks.
 */
static DECLARE_WAIT_QUEUE_HEAD(a32_scratch_pm_wq);
static u64 a32_scratch_pm_epoch;
static struct mmc_host *a32_scratch_pm_host;
static u64 a32_scratch_pm_token;
enum { RECEIPT_NONE, RECEIPT_WAIT, RECEIPT_DONE, RECEIPT_UNCERTAIN };
static unsigned int a32_scratch_receipt;

void mmc_a32_scratch_close_epoch_locked(struct mmc_host *h)
{
	lockdep_assert_held(&h->lock);
	/* No previously armed bio may issue after a suspend/resume cycle,
	 * even if throttled before our queue_rq and then dispatched late.
	 */
	WRITE_ONCE(a32_scratch_pm_epoch, a32_scratch_pm_epoch + 1);
}

static unsigned int scratch_receipt_for(struct mmc_host *h)
{
	unsigned long f;
	unsigned int r;

	spin_lock_irqsave(&h->lock, f);
	r = READ_ONCE(a32_scratch_pm_host) == h ?
		READ_ONCE(a32_scratch_receipt) : RECEIPT_NONE;
	spin_unlock_irqrestore(&h->lock, f);
	return r;
}

int mmc_a32_scratch_pm_wait(struct mmc_host *h, bool shutdown)
{
	unsigned int r;

	/* No sysfs task or bio_endio dependency. A void shutdown callback
	 * cannot veto power loss: quarantine deliberately does not return.
	 */
	wait_event(a32_scratch_pm_wq,
		   (r = scratch_receipt_for(h)) != RECEIPT_WAIT &&
		   (!shutdown || r != RECEIPT_UNCERTAIN));
	return r == RECEIPT_UNCERTAIN ? -EBUSY : 0;
}

static struct mmc_a32_scratch *pilot_scratch(struct mmc_a32_pilot *p)
{
	return smp_load_acquire(&p->scratch);
}

static void pilot_scratch_wake_fence(struct mmc_a32_pilot *p)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);
	struct mmc_host *h = p->mq->card->host;
	unsigned long f;

	if (!s)
		return;
	spin_lock_irqsave(&h->lock, f);
	WRITE_ONCE(a32_scratch_pm_host, h);
	WRITE_ONCE(a32_scratch_receipt, RECEIPT_UNCERTAIN);
	spin_unlock_irqrestore(&h->lock, f);
	wake_up_all(&a32_scratch_pm_wq);
	wake_up_all(&s->wait);
}

/* A matching successful claim-release notification is after the original
 * terminal's actual blk_mq_end_request and both card+parent runtime puts.
 * An error keeps the pinned state quarantined; later results can't heal it.
 */
static void pilot_scratch_released(void *data, u64 token, int error)
{
	struct mmc_a32_pilot *p = data;
	struct mmc_host *h = p->mq->card->host;
	unsigned long f;

	spin_lock_irqsave(&h->lock, f);
	if (READ_ONCE(a32_scratch_pm_host) == h &&
	    a32_scratch_pm_token == token &&
	    READ_ONCE(a32_scratch_receipt) == RECEIPT_WAIT)
		WRITE_ONCE(a32_scratch_receipt, error ? RECEIPT_UNCERTAIN :
						 RECEIPT_DONE);
	spin_unlock_irqrestore(&h->lock, f);
	if (error)
		pilot_fence(p);
	wake_up_all(&a32_scratch_pm_wq);
}

/* Deny any normal read admission while the parent is exclusively held for
 * the private write. Already accepted RO requests can drain on their own
 * claim; the scratch attempt fails rather than replaying on contention.
 */
static bool pilot_scratch_blocks_read(struct mmc_a32_pilot *p,
				      struct request *rq)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);

	return s && (READ_ONCE(s->active) || rq->rq_disk == s->disk);
}

static bool pilot_scratch_gate(struct mmc_a32_pilot *p,
			       struct mmc_a32_scratch *s)
{
	return READ_ONCE(s->active) && !READ_ONCE(s->blocked) &&
		!READ_ONCE(s->cancelled) &&
		READ_ONCE(s->epoch) == READ_ONCE(a32_scratch_pm_epoch) &&
		pilot_admission(p) == GATE_READY &&
		!mmc_card_suspended(p->mq->card);
}

/* Linearization point for one actual CMD24. The host already checked
 * identity, geometry, GPIO/WP, PIO/FIFO and its never-reset boot latch
 * in its sleepable mutex. Final block ownership, PM/stop epoch and
 * terminal identity are checked together; no sleeping callback here.
 */
bool mmc_a32_write_commit(struct mmc_card *card, u32 sector,
			  void (*issue)(void *), void *arg)
{
	struct mmc_a32_pilot *p = smp_load_acquire(&a32_write_owner);
	struct mmc_a32_scratch *s;
	struct mmc_host *h;
	struct request *rq;
	unsigned long f;
	u64 token;
	bool ok = false;

	if (!p || !issue || READ_ONCE(a32_write_task) != current ||
	    p->mq->card != card || !pilot_write_lba_ok(sector))
		return false;
	h = card->host;
	s = pilot_scratch(p);
	rq = READ_ONCE(a32_write_rq);
	token = READ_ONCE(a32_write_token);
	if (!s || !rq || !token)
		return false;
	spin_lock_irqsave(&h->lock, f);
	if (!mmc_a32_write_ctx_locked(h, &p->claim.ctx) ||
	    READ_ONCE(h->card) != card || mmc_card_removed(card) ||
	    READ_ONCE(h->rescan_disable) || READ_ONCE(h->detect_change) ||
	    READ_ONCE(h->trigger_card_event) || !mmc_a32_pilot_host_selected(h))
		goto out_host;
	spin_lock(&s->lock);
	spin_lock(&p->term.lock);
	if (s->active && !s->blocked && !s->cancelled && !s->committed &&
	    READ_ONCE(a32_scratch_receipt) == RECEIPT_NONE &&
	    s->epoch == a32_scratch_pm_epoch && s->started &&
	    READ_ONCE(p->mode) == PILOT_OPEN && !READ_ONCE(p->quarantined) &&
	    !READ_ONCE(p->media_failed) && !mmc_card_suspended(card) &&
	    p->term.rq == rq && p->term.token == token &&
	    p->term.state == MMC_TERM_LIVE &&
	    blk_mq_a32_write_window(rq)) {
		WRITE_ONCE(s->committed, true);
		WRITE_ONCE(a32_scratch_pm_host, h);
		a32_scratch_pm_token = token;
		WRITE_ONCE(a32_scratch_receipt, RECEIPT_WAIT);
		issue(arg); /* boot latch and ARG/CMD writes before unlocking */
		ok = true;
	}
	spin_unlock(&p->term.lock);
	spin_unlock(&s->lock);
out_host:
	spin_unlock_irqrestore(&h->lock, f);
	return ok;
}

/* Only the exact original private bio can dispatch. No clones, splits,
 * merges, mixed ranges, extra payload, encrypted data, FUA or flush.
 * The immutable page is exclusively kernel-owned until its bio endio.
 */
static bool pilot_scratch_request_ok(struct mmc_a32_pilot *p,
				     struct mmc_a32_scratch *s,
				     struct request *rq, u8 *copy)
{
	struct bio *bio = smp_load_acquire(&s->bio);
	struct bio_vec v;
	struct req_iterator it;
	unsigned int i, segments = 0;

	if (!bio || !READ_ONCE(s->active) || rq->q != p->mq->queue ||
	    rq->rq_disk != s->disk || rq->bio != bio || rq->biotail != bio ||
	    bio->bi_disk != s->disk || bio->bi_partno || bio->bi_next ||
	    (s->disk->flags & GENHD_FL_UP) || disk_devt(s->disk) ||
	    get_capacity(s->disk) != 1 || rq->cmd_flags != A32_SCRATCH_OPF ||
	    bio->bi_opf != A32_SCRATCH_OPF || blk_rq_pos(rq) ||
	    bio->bi_iter.bi_sector || blk_rq_bytes(rq) != 512 ||
	    bio->bi_iter.bi_size != 512 || bio_integrity(bio))
		return false;
#ifdef CONFIG_BLK_INLINE_ENCRYPTION
	if (bio->bi_crypt_context)
		return false;
#endif
#ifdef CONFIG_MTK_HW_FDE
	if (bio->bi_hw_fde)
		return false;
#endif
	rq_for_each_segment(v, rq, it) {
		u8 *base;
		bool same = true;

		if (segments++ || v.bv_page != s->page ||
		    v.bv_offset || v.bv_len != 512)
			return false;
		base = kmap_atomic(v.bv_page);
		for (i = 0; i < 512; i += A32_WRITE_PATTERN_BYTES)
			if (memcmp(base + i, s->pattern, A32_WRITE_PATTERN_BYTES)) {
				same = false;
				break;
			}
		if (same && copy)
			memcpy(copy, base, 512);
		kunmap_atomic(base);
		if (!same)
			return false;
	}
	return segments == 1;
}

/* Actual blk_mq_ops.queue_rq WRITE branch; never BLK_STS_RESOURCE.
 * Before acceptance a closed PM/stop/claim gate fails the one shot.
 * Once started, the original request timeout is never restarted, even
 * if it wins while card programming is still active.
 */
static blk_status_t pilot_scratch_queue_rq(struct mmc_a32_pilot *p,
					   struct request *rq)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);
	u64 token;
	int ret;
	bool retained = false;

	if (!s || !pilot_scratch_request_ok(p, s, rq, NULL) ||
	    atomic_cmpxchg(&s->dispatched, 0, 1))
		return BLK_STS_IOERR;
	if (!pilot_scratch_gate(p, s) || !pilot_write_identity(p->mq->card))
		return BLK_STS_IOERR;

	ret = mmc_mq_claim_begin(&p->claim, &token);
	if (ret)
		return BLK_STS_IOERR;
	WRITE_ONCE(s->claimed, true);
	/* Stage the real request's payload, not reconstructed config bytes,
	 * under its exclusive typed claim. Recheck all admission and data.
	 */
	if (!pilot_scratch_gate(p, s) ||
	    !pilot_scratch_request_ok(p, s, rq, p->stage + 512)) {
		if (WARN_ON_ONCE(mmc_mq_claim_end(&p->claim, token)))
			pilot_fence(p);
		return BLK_STS_IOERR;
	}
	if (WARN_ON_ONCE(mmc_mq_terminal_arm(&p->term, rq, token))) {
		pilot_fence(p);
		return BLK_STS_IOERR;
	}
	WRITE_ONCE(*(u64 *)blk_mq_rq_to_pdu(rq), token);
	WRITE_ONCE(s->started, true);
	blk_mq_start_request(rq);
	dev_info(&p->mq->card->dev,
		 "SD MQ private WRITE started: logical 0 physical %u tag=%d internal_tag=%d\n",
		 (u32)CONFIG_MMC_A32_SD_WRITE_LBA, rq->tag, rq->internal_tag);

	ret = pilot_write_transaction(p, s->desc, s->original, s->guard,
				      s->pattern, rq, token, &retained);
	if (retained) {
		/* Do not return the tag, bio, stage or claim on uncertain
		 * controller/media programming. Wake only quarantine observer.
		 */
		pilot_fence(p);
		return BLK_STS_OK;
	}
	if (WARN_ON_ONCE(mmc_mq_terminal_retire(&p->term, rq, token,
					       ret ? BLK_STS_IOERR : BLK_STS_OK,
					       ret ? 0 : 512)))
		pilot_fence(p);
	return BLK_STS_OK; /* no request/stage deref after terminal retirement */
}

static void pilot_scratch_endio(struct bio *bio)
{
	struct mmc_a32_scratch *s = bio->bi_private;

	WRITE_ONCE(s->bio_status, bio->bi_status);
	smp_store_release(&s->bio_done, true);
	wake_up_all(&s->wait);
}

/* No user can open this deliberately unpublished scratch disk even if a
 * future accidental lookup were attempted. Never assign major/minor/devt.
 */
static int pilot_scratch_noopen(struct block_device *bdev, fmode_t mode)
{
	return -EPERM;
}

static const struct block_device_operations scratch_bdops = {
	.owner = THIS_MODULE,
	.open = pilot_scratch_noopen,
};

/* Run the real kernel bio submission from the sysfs caller's process
 * context. The parent whole-device mutex is already held, with no
 * openers/mount or partitions, and never needed by scratch dispatch.
 * Unlike submit_bio_wait(), the endio context isn't a returning stack
 * completion: uncertainty retains the page/bio/hash state and tag.
 */
static int pilot_scratch_submit(struct mmc_a32_pilot *p,
				struct mmc_a32_scratch *s)
{
	struct page *page;
	struct bio *bio;
	u8 *buf;
	unsigned int i;
	int ret;

	if (!pilot_scratch_gate(p, s) || !pilot_write_identity(p->mq->card))
		return -EBUSY;
	if (WARN_ON_ONCE((s->disk->flags & GENHD_FL_UP) || disk_devt(s->disk) ||
			 get_capacity(s->disk) != 1 || s->disk->queue != p->mq->queue))
		return -EINVAL;
	s->tfm = crypto_alloc_shash("sha256", 0, 0);
	if (IS_ERR(s->tfm)) {
		ret = PTR_ERR(s->tfm);
		s->tfm = NULL;
		return ret;
	}
	if (crypto_shash_digestsize(s->tfm) != 32)
		return -EINVAL;
	s->desc = kzalloc(sizeof(*s->desc) + crypto_shash_descsize(s->tfm), GFP_KERNEL);
	if (!s->desc)
		return -ENOMEM;
	s->desc->tfm = s->tfm;
	page = alloc_page(GFP_KERNEL);
	if (!page)
		return -ENOMEM;
	s->page = page;
	buf = kmap_atomic(page);
	for (i = 0; i < 512; i += A32_WRITE_PATTERN_BYTES)
		memcpy(buf + i, s->pattern, A32_WRITE_PATTERN_BYTES);
	kunmap_atomic(buf);
	bio = bio_alloc(GFP_KERNEL, 1);
	if (!bio)
		return -ENOMEM;
	/* Unregistered gendisk + existing registered parent queue is
	 * sufficient in this exact 4.14 bi_disk block layer.
	 */
	bio->bi_disk = s->disk;
	bio->bi_partno = 0;
	bio->bi_iter.bi_sector = 0;
	bio->bi_opf = A32_SCRATCH_OPF;
	bio->bi_private = s;
	bio->bi_end_io = pilot_scratch_endio;
	if (bio_add_page(bio, page, 512, 0) != 512) {
		bio_put(bio);
		return -EINVAL;
	}
#ifdef CONFIG_BLK_CGROUP
	/* A kernel maintenance bio, not inherited userspace I/O throttle. */
	ret = bio_associate_blkcg(bio, blkcg_root_css);
	if (ret) {
		bio_put(bio);
		return ret;
	}
#endif
	if (!pilot_scratch_gate(p, s)) {
		bio_put(bio);
		return -EBUSY;
	}
	smp_store_release(&s->bio, bio);
	WRITE_ONCE(s->state, SCRATCH_SUBMITTED);
	submit_bio(bio);
	wait_event(s->wait, smp_load_acquire(&s->bio_done) ||
			    READ_ONCE(p->quarantined));
	if (READ_ONCE(p->quarantined)) {
		WRITE_ONCE(s->retained, true);
		return -EIO;
	}
	ret = blk_status_to_errno(READ_ONCE(s->bio_status));
	/* BIO endio precedes request accounting/tag free and term/claim
	 * release. Scratch disk persists through parent queue cleanup.
	 * For a started request, ensure the terminal worker and deferred
	 * PM claim release finished before reporting success.
	 */
	if (READ_ONCE(s->started))
		flush_work(&p->term.finish);
	if (READ_ONCE(s->claimed))
		flush_work(&p->claim.release);
	if (READ_ONCE(p->term.state) == MMC_TERM_FAILED ||
	    READ_ONCE(p->quarantined) ||
	    READ_ONCE(p->claim.state) == MMC_MQ_FAILED) {
		WRITE_ONCE(s->retained, true);
		pilot_fence(p);
		return -EIO;
	}
	/* A successful bio is meaningful only after one recognized actual
	 * queue_rq invocation and the original terminal had been started.
	 */
	if (!ret && (!atomic_read(&s->dispatched) || !READ_ONCE(s->started) ||
		     !READ_ONCE(s->committed) ||
		     scratch_receipt_for(p->mq->card->host) != RECEIPT_DONE)) {
		pilot_fence(p);
		WRITE_ONCE(s->retained, true);
		return -EIO;
	}
	return ret;
}

static void pilot_scratch_free_job(struct mmc_a32_scratch *s)
{
	if (WARN_ON_ONCE(READ_ONCE(s->retained)))
		return;
	if (s->bio)
		bio_put(s->bio);
	if (s->page)
		__free_page(s->page);
	kfree(s->desc);
	if (s->tfm)
		crypto_free_shash(s->tfm);
	s->bio = NULL;
	s->page = NULL;
	s->desc = NULL;
	s->tfm = NULL;
}

static const char * const scratch_state_name[] = {
	[SCRATCH_UNARMED] = "unarmed",
	[SCRATCH_ARMING] = "arming",
	[SCRATCH_SUBMITTED] = "submitted",
	[SCRATCH_VERIFIED] = "verified",
	[SCRATCH_FAILED] = "failed-no-retry",
	[SCRATCH_QUARANTINED] = "quarantined-no-retry",
};

static ssize_t mq_scratch_status_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct gendisk *disk = dev_to_disk(dev);
	struct mmc_a32_scratch *s = pilot_scratch(pilot_of(disk->queue));
	enum scratch_state state = READ_ONCE(s->state);

	return scnprintf(buf, PAGE_SIZE, "%s errno=%d dispatch=%d started=%d committed=%d bio_done=%d\n",
			scratch_state_name[state], READ_ONCE(s->error),
			atomic_read(&s->dispatched), READ_ONCE(s->started),
			READ_ONCE(s->committed), READ_ONCE(s->bio_done));
}

static ssize_t mq_scratch_write_once_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct gendisk *disk = dev_to_disk(dev);
	struct mmc_a32_pilot *p = pilot_of(disk->queue);
	struct mmc_a32_scratch *s = pilot_scratch(p);
	struct block_device *bdev = NULL;
	struct mmc_host *h = p->mq->card->host;
	u8 original[32], guard[32], pattern[32];
	unsigned long flags;
	bool locked = false;
	int ret = -EBUSY;

	if (!capable(CAP_SYS_RAWIO) || !capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!s || !pilot_write_identity(p->mq->card) ||
	    !pilot_write_config(original, guard, pattern) ||
	    !pilot_write_arm_matches(buf, count))
		return -EINVAL;
	if (atomic_cmpxchg(&a32_write_attempted, 0, 1))
		return -EALREADY;

	spin_lock_irqsave(&h->lock, flags);
	spin_lock(&s->lock);
	if (s->blocked || h->rescan_disable || h->detect_change ||
	    h->trigger_card_event || READ_ONCE(p->mode) != PILOT_OPEN) {
		spin_unlock(&s->lock);
		spin_unlock_irqrestore(&h->lock, flags);
		WRITE_ONCE(s->error, ret);
		WRITE_ONCE(s->state, SCRATCH_FAILED);
		return ret;
	}
	WRITE_ONCE(s->active, true);
	WRITE_ONCE(s->state, SCRATCH_ARMING);
	WRITE_ONCE(s->epoch, a32_scratch_pm_epoch);
	spin_unlock(&s->lock);
	spin_unlock_irqrestore(&h->lock, flags);

	memcpy(s->original, original, 32);
	memcpy(s->guard, guard, 32);
	memcpy(s->pattern, pattern, 32);
	bdev = bdget_disk(disk, 0);
	if (!bdev) {
		ret = -ENODEV;
		goto out;
	}
	locked = mutex_trylock(&bdev->bd_mutex);
	if (!locked || !pilot_write_exclusive(disk, bdev) ||
	    !pilot_scratch_gate(p, s))
		goto out;
	ret = pilot_scratch_submit(p, s);
	/* No old cached bytes may survive the overlapping physical write. */
	invalidate_bdev(bdev);
	if (READ_ONCE(bdev->bd_inode->i_mapping->nrpages)) {
		WRITE_ONCE(p->media_failed, true);
		if (!ret)
			ret = -EIO;
	}
out:
	if (!READ_ONCE(s->retained))
		pilot_scratch_free_job(s);
	if (locked)
		mutex_unlock(&bdev->bd_mutex);
	if (bdev)
		bdput(bdev);
	WRITE_ONCE(s->error, ret);
	WRITE_ONCE(s->state, READ_ONCE(s->retained) ? SCRATCH_QUARANTINED :
		   ret ? SCRATCH_FAILED : SCRATCH_VERIFIED);
	spin_lock_irqsave(&s->lock, flags);
	WRITE_ONCE(s->active, false);
	spin_unlock_irqrestore(&s->lock, flags);
	wake_up_all(&s->wait);
	if (ret) {
		dev_err(dev, "SD MQ private WRITE consumed: errno %d; no retry\n", ret);
		return ret;
	}
	dev_info(dev, "SD MQ private WRITE verified: original tag completed, one sector and 23 guards checked\n");
	return count;
}

static DEVICE_ATTR(mq_scratch_write_once, 0200, NULL, mq_scratch_write_once_store);
static DEVICE_ATTR(mq_scratch_status, 0400, mq_scratch_status_show, NULL);

void mmc_pilot_write_register(struct mmc_queue *mq, struct gendisk *disk)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);
	struct mmc_a32_scratch *s;
	u8 original[32], guard[32], pattern[32];

	if (!pilot_write_config(original, guard, pattern) ||
	    !pilot_write_identity(mq->card) ||
	    !get_disk_ro(disk) || get_capacity(disk) != A32_WRITE_SECTORS)
		return;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return;
	spin_lock_init(&s->lock);
	init_waitqueue_head(&s->wait);
	atomic_set(&s->dispatched, 0);
	s->disk = alloc_disk(1);
	if (!s->disk) {
		kfree(s);
		return;
	}
	if (!blk_get_queue(mq->queue)) {
		put_disk(s->disk); /* queue still NULL */
		kfree(s);
		return;
	}
	s->disk->queue = mq->queue;
	s->disk->fops = &scratch_bdops;
	strlcpy(s->disk->disk_name, "a32mq-scratch", DISK_NAME_LEN);
	s->disk->flags = GENHD_FL_NO_PART_SCAN | GENHD_FL_SUPPRESS_PARTITION_INFO;
	s->disk->part0.policy = 1; /* private unpublished disk, no uevent */
	set_capacity(s->disk, 1);

	/* Publish only fully initialized state; keep it until queue cleanup
	 * even if an attribute creation fails, as live RO dispatch may read it.
	 */
	smp_store_release(&p->scratch, s);
	if (device_create_file(disk_to_dev(disk), &dev_attr_mq_scratch_status))
		return;
	s->status_registered = true;
	if (!device_create_file(disk_to_dev(disk), &dev_attr_mq_scratch_write_once))
		s->arm_registered = true;
}

/* Extension of the early notifier gate for ordinary DPM or shutdown.
 * A not-yet-issued arm is cancelled, even if queueing resumes later.
 * A committed one waits for hardware/terminal and the actual PM puts;
 * it never waits for an uncommitted, possibly frozen sysfs task.
 */
static int pilot_scratch_pause(struct mmc_a32_pilot *p)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);
	unsigned long flags;
	if (!s)
		return 0;
	spin_lock_irqsave(&s->lock, flags);
	WRITE_ONCE(s->blocked, true);
	if (s->active && !s->committed)
		WRITE_ONCE(s->cancelled, true);
	spin_unlock_irqrestore(&s->lock, flags);
	return mmc_a32_scratch_pm_wait(p->mq->card->host, false);
}

static void pilot_scratch_resume(struct mmc_a32_pilot *p)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);
	unsigned long flags;

	if (!s)
		return;
	spin_lock_irqsave(&s->lock, flags);
	WRITE_ONCE(s->blocked, false);
	spin_unlock_irqrestore(&s->lock, flags);
}

static void pilot_write_unregister(struct mmc_a32_pilot *p, struct gendisk *disk)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);
	unsigned long flags;

	if (!s)
		return;
	spin_lock_irqsave(&s->lock, flags);
	WRITE_ONCE(s->blocked, true);
	spin_unlock_irqrestore(&s->lock, flags);
	/* Remove already published DYING and stopped new claims. A prior
	 * pause may have left a timerless bio in a quiesced scheduler.
	 * Let queue_rq reject that original bio before kernfs waits on the
	 * submitting writer. Never substitute endio or free its page here.
	 */
	if (s->arm_registered) {
		blk_mq_unquiesce_queue(p->mq->queue);
		device_remove_file(disk_to_dev(disk), &dev_attr_mq_scratch_write_once);
	}
	if (s->status_registered)
		device_remove_file(disk_to_dev(disk), &dev_attr_mq_scratch_status);
	if (READ_ONCE(s->retained) || READ_ONCE(s->active)) {
		pilot_fence(p);
		wait_event(p->claim.drain, !READ_ONCE(p->quarantined));
	}
}

static void pilot_scratch_cleanup(struct mmc_a32_pilot *p)
{
	struct mmc_a32_scratch *s = pilot_scratch(p);

	if (!s)
		return;
	/* All requests have finished accounting and all queue contexts
	 * drained by blk_cleanup_queue. Its own queue ref balances exactly
	 * here via the unregistered disk's ordinary release.
	 */
	WARN_ON_ONCE(s->bio || s->page || s->active || s->retained);
	put_disk(s->disk);
	kfree(s);
}
