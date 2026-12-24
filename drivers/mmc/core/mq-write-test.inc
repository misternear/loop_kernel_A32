/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private one-shot write-programming probe, NOT a block-MQ write queue.
 * Included only by mq-pilot.c, so the existing read endpoint remains RO.
 */
#include <crypto/hash.h>
#include <linux/capability.h>
#include <linux/pagemap.h>

#define A32_WRITE_BYTES 512U
#define A32_WRITE_PATTERN_BYTES 32U
#define A32_WRITE_SECTORS 3862528U
#define A32_WRITE_GUARD 2048U
#define A32_GUARD_BEFORE 8U
#define A32_GUARD_SECTORS 24U

/* One successful authorization attempt per boot, even across rebind.
 * The actual protected host also has its own one-command latch.
 */
static atomic_t a32_write_attempted = ATOMIC_INIT(0);
static struct task_struct *a32_write_task;
static struct mmc_a32_pilot *a32_write_owner;
static u64 a32_write_token;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
static struct request *a32_write_rq;
#define A32_WRITE_ARM_VERB "MQ-WRITE-ONCE"
#else
#define A32_WRITE_ARM_VERB "WRITE-ONCE"
#endif

/* This first probe targets the exact already-qualified SDSC card only.
 * No extension/cache enable command is present in this SD3.0 negotiation.
 * Do not extend this identity to other cards based on capacity alone.
 */
static bool pilot_write_identity(struct mmc_card *card)
{
	char cid[33];

	if (!card || !card->host || mmc_pilot_select(card) != 1 ||
	    mmc_card_readonly(card) || mmc_card_blockaddr(card) ||
	    !mmc_card_a32_pilot(card) ||
	    READ_ONCE(card->host->card) != card)
		return false;
	snprintf(cid, sizeof(cid), "%08x%08x%08x%08x", card->raw_cid[0],
		 card->raw_cid[1], card->raw_cid[2], card->raw_cid[3]);
	return strlen(CONFIG_MMC_A32_MQ_PILOT_CID) == 32 &&
		!strcasecmp(cid, CONFIG_MMC_A32_MQ_PILOT_CID) &&
		card->csd.read_blkbits == 10 && card->csd.write_blkbits == 10 &&
		card->csd.capacity == A32_WRITE_SECTORS / 2 &&
		card->raw_csd[0] == 0x00260032 &&
		card->raw_csd[1] == 0x5f5a83ae &&
		card->raw_csd[2] == 0xfefbcfff &&
		card->raw_csd[3] == 0x928040df &&
		card->raw_scr[0] == 0x02258000 && !card->raw_scr[1];
}

static bool pilot_write_lba_ok(u32 sector)
{
	/* Keep away from the ends and require center-page alignment, not
	 * because this proves reservation but because the backup is 3 pages.
	 */
	return CONFIG_MMC_A32_SD_WRITE_LBA >= (int)A32_WRITE_GUARD &&
		CONFIG_MMC_A32_SD_WRITE_LBA < (int)(A32_WRITE_SECTORS - A32_WRITE_GUARD) &&
		sector == (u32)CONFIG_MMC_A32_SD_WRITE_LBA && !(sector & 7);
}

static bool pilot_write_config(u8 *original, u8 *guard, u8 *pattern)
{
	if (!pilot_write_lba_ok(CONFIG_MMC_A32_SD_WRITE_LBA) ||
	    strlen(CONFIG_MMC_A32_SD_WRITE_ORIGINAL_SHA256) != 64 ||
	    strlen(CONFIG_MMC_A32_SD_WRITE_GUARD_SHA256) != 64 ||
	    strlen(CONFIG_MMC_A32_SD_WRITE_PATTERN) != 64)
		return false;
	if (hex2bin(original, CONFIG_MMC_A32_SD_WRITE_ORIGINAL_SHA256, 32) ||
	    hex2bin(guard, CONFIG_MMC_A32_SD_WRITE_GUARD_SHA256, 32) ||
	    hex2bin(pattern, CONFIG_MMC_A32_SD_WRITE_PATTERN, 32))
		return false;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	/* An independently approved restoration may specify all-zero bytes.
	 * Immutable preimage and whole guard must still match; no no-op.
	 */
	return true;
#else
	return memchr_inv(pattern, 0, 32);
#endif
}

static bool pilot_write_arm_matches(const char *buf, size_t count)
{
	char expected[320];
	size_t n;

	n = scnprintf(expected, sizeof(expected),
		      A32_WRITE_ARM_VERB " %s %d %s %s %s\n",
		      CONFIG_MMC_A32_MQ_PILOT_CID, CONFIG_MMC_A32_SD_WRITE_LBA,
		      CONFIG_MMC_A32_SD_WRITE_ORIGINAL_SHA256,
		      CONFIG_MMC_A32_SD_WRITE_GUARD_SHA256,
		      CONFIG_MMC_A32_SD_WRITE_PATTERN);
	/* No prefix, NUL-truncation, extra payload or second sector accepted. */
	return count == n && !memcmp(buf, expected, n);
}

/* Called by the host immediately before CMD24. This cannot authorize
 * a second task, an arbitrary LBA, an unselected card, or a new issue
 * after the stop/PREPARE gate closed. The host keeps the claim until
 * programming retirement even if this preissue predicate becomes false.
 */
static bool pilot_write_owner(struct mmc_card *card, u32 sector, bool preissue)
{
	struct mmc_a32_pilot *p;
	unsigned long flags;
	bool owned;

	if (READ_ONCE(a32_write_task) != current)
		return false;
	p = smp_load_acquire(&a32_write_owner);
	if (!p || p->mq->card != card || !pilot_write_lba_ok(sector) ||
	    !pilot_write_identity(card) || mmc_card_suspended(card) ||
	    READ_ONCE(p->quarantined) || READ_ONCE(p->media_failed) ||
	    (preissue && pilot_admission(p) != GATE_READY))
		return false;
	spin_lock_irqsave(&p->claim.lock, flags);
	owned = p->claim.state == MMC_MQ_ACTIVE &&
		(!preissue || !p->claim.stopping) &&
		p->claim.token == READ_ONCE(a32_write_token);
	spin_unlock_irqrestore(&p->claim.lock, flags);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	if (!owned)
		return false;
	/* PRE-issue permission requires the original live started MQ tag.
	 * POST-issue ownership must persist if its original timeout wins.
	 * No timer reset, requeue or new command is allowed.
	 */
	spin_lock_irqsave(&p->term.lock, flags);
	owned = p->term.rq && p->term.rq == READ_ONCE(a32_write_rq) &&
		p->term.token == READ_ONCE(a32_write_token) &&
		(p->term.state == MMC_TERM_LIVE ||
		 (!preissue && p->term.state == MMC_TERM_TIMER_OWNED));
	spin_unlock_irqrestore(&p->term.lock, flags);
#endif
	return owned && mmc_a32_ctx_claimed(card);
}

bool mmc_a32_write_sector_allowed(struct mmc_card *card, u32 sector)
{
	return pilot_write_owner(card, sector, true);
}

/* Once the host committed CMD24, stopping new admission must not abandon
 * a still-present card halfway through its programming. The active claim
 * (and callback lifetime) persists through stop/drain. The host checks
 * actual GPIO, detection/event, card WP, tuning and controller status.
 * This predicate cannot authorize starting any new CMD24.
 */
bool mmc_a32_write_sector_owned(struct mmc_card *card, u32 sector)
{
	return pilot_write_owner(card, sector, false);
}

/* No mounted filesystem, partition, existing reader/holder, or stale
 * cache may overlap this raw private write. The whole bdev open/close
 * mutex is held across the transaction, excluding new opens. It is safe
 * to dereference the disk until device_remove_file() drains this store.
 */
static bool pilot_write_exclusive(struct gendisk *disk, struct block_device *bdev)
{
	struct disk_part_iter iter;
	bool has_parts;

	if (!(disk->flags & GENHD_FL_UP) ||
	    !(disk->flags & GENHD_FL_NO_PART_SCAN) || !get_disk_ro(disk) ||
	    get_capacity(disk) != A32_WRITE_SECTORS ||
	    bdev->bd_openers || READ_ONCE(bdev->bd_super) ||
	    READ_ONCE(bdev->bd_holders) || READ_ONCE(bdev->bd_holder) ||
	    READ_ONCE(bdev->bd_claiming))
		return false;
	disk_part_iter_init(&iter, disk, DISK_PITER_INCL_EMPTY);
	has_parts = disk_part_iter_next(&iter) != NULL;
	disk_part_iter_exit(&iter);
	if (has_parts ||
	    mapping_tagged(bdev->bd_inode->i_mapping, PAGECACHE_TAG_DIRTY) ||
	    mapping_tagged(bdev->bd_inode->i_mapping, PAGECACHE_TAG_WRITEBACK))
		return false;
	invalidate_bdev(bdev);
	return !READ_ONCE(bdev->bd_inode->i_mapping->nrpages);
}

static int pilot_write_read(struct mmc_a32_pilot *p, u32 lba, u8 *buf,
			    bool *retained)
{
	bool retired = false;
	int ret;

	if (READ_ONCE(p->mode) == PILOT_DYING || mmc_card_removed(p->mq->card))
		return -ENOMEDIUM;
	ret = msdc_mq_pio_read(p->mq->card, lba, buf, &retired);
	if (!retired) {
		*retained = true;
		pilot_fence(p);
		return ret ? ret : -EIO;
	}
	if (ret && ret != -EAGAIN && ret != -ESTALE)
		WRITE_ONCE(p->media_failed, true);
	return ret;
}

/* Verify the whole saved 12KiB interval. For after-write, substitute the
 * separately verified original target into the streamed guard hash, so all
 * 23 other sectors must be identical to the independent external backup.
 * No controller retry; check the whole-operation deadline between sectors.
 * Before writing, a PM stop or pending scan aborts cleanly, no CMD24.
 * After positive programming retirement, ordinary PM_PREPARE may drain
 * readback under the same claim; real remove/rescan/fault remains fatal.
 */
static int pilot_write_guard(struct mmc_a32_pilot *p, struct shash_desc *desc,
			     const u8 *before, const u8 *guard, u8 *scratch,
			     bool after_write, bool *retained)
{
	const u32 lba = CONFIG_MMC_A32_SD_WRITE_LBA;
	unsigned long deadline = jiffies + msecs_to_jiffies(7000);
	u8 digest[32];
	unsigned int i;
	int ret = crypto_shash_init(desc);

	if (ret)
		return ret;
	for (i = 0; i < A32_GUARD_SECTORS; i++) {
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
		if (!after_write && READ_ONCE(p->term.state) != MMC_TERM_LIVE)
			return -ETIMEDOUT;
#endif
		if (READ_ONCE(p->mode) == PILOT_DYING ||
		    (!after_write && pilot_admission(p) != GATE_READY))
			return -EBUSY;
		if (i == A32_GUARD_BEFORE) {
			ret = crypto_shash_update(desc, before, 512);
		} else {
			ret = pilot_write_read(p, lba - A32_GUARD_BEFORE + i,
					      scratch, retained);
			if (!ret)
				ret = crypto_shash_update(desc, scratch, 512);
		}
		if (ret)
			return ret;
	}
	ret = crypto_shash_final(desc, digest);
	return ret ? ret : memcmp(digest, guard, 32) ? -ESTALE : 0;
}

/* Run under one existing queue claim and both runtime-PM pins.
 * Not a blk-mq tag or ordinary REQ_OP_WRITE. The same claim drain protects
 * this synchronous action through suspend/remove even outside queue SRCU.
 * All 3 buffers are within the single private staging page and stay pinned
 * on uncertain hardware ownership. The guard does not prove power-loss
 * atomicity or lack of corruption outside the backed-up 12 KiB range.
 */
static int pilot_write_transaction(struct mmc_a32_pilot *p,
				   struct shash_desc *desc, const u8 *original,
				   const u8 *guard, const u8 *pattern,
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
				   struct request *rq,
#endif
				   u64 token, bool *retained)
{
	const u32 lba = CONFIG_MMC_A32_SD_WRITE_LBA;
	struct mmc_card *card = p->mq->card;
	u8 *before = p->stage, *payload = before + 512, *after = payload + 512;
	u8 digest[32];
	bool retired = false;
#ifndef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	unsigned int i;
#endif
	int ret;

	BUILD_BUG_ON(PAGE_SIZE < 3 * A32_WRITE_BYTES);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	/* The real validated MQ request payload was copied into staging
	 * by the dispatch owner. Never synthesize it in the write handler.
	 */
	if (!rq || READ_ONCE(p->term.state) != MMC_TERM_LIVE)
		return -ETIMEDOUT;
#endif
	if (pilot_admission(p) != GATE_READY || mmc_card_suspended(card) ||
	    !pilot_write_identity(card) || !pilot_write_lba_ok(lba))
		return -EBUSY;
	ret = pilot_write_read(p, lba, before, retained);
	if (ret)
		return ret;
	ret = crypto_shash_digest(desc, before, 512, digest);
	if (ret || memcmp(digest, original, 32))
		return ret ? ret : -ESTALE;
	ret = pilot_write_guard(p, desc, before, guard, after, false, retained);
	if (ret)
		return ret;
#ifndef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	for (i = 0; i < A32_WRITE_BYTES; i += A32_WRITE_PATTERN_BYTES)
		memcpy(payload + i, pattern, A32_WRITE_PATTERN_BYTES);
#endif
	if (!memcmp(before, payload, A32_WRITE_BYTES))
		return -EINVAL;

	/* Authorization is visible only during the single synchronous host
	 * call and consumed globally before acquisition. No automatic replay
	 * of a sent command or recovery write of the original sector.
	 */
	WRITE_ONCE(a32_write_task, current);
	WRITE_ONCE(a32_write_token, token);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	WRITE_ONCE(a32_write_rq, rq);
#endif
	smp_store_release(&a32_write_owner, p);
	if (!mmc_a32_write_sector_allowed(card, lba)) {
		ret = -EBUSY;
		goto unpublish;
	}
	ret = msdc_mq_pio_write(card, lba, payload, &retired);
	if (!retired) {
		*retained = true;
		pilot_fence(p);
		if (!ret)
			ret = -EIO;
	}
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	/* The serialized final gate declined before touching ARG/CMD. For
	 * this exact rejection with certified idle hardware, the medium has
	 * not failed. The immutable arm is still consumed; no replay.
	 */
	if (ret && !(ret == -ECANCELED && retired))
#else
	if (ret)
#endif
		WRITE_ONCE(p->media_failed, true);
unpublish:
	smp_store_release(&a32_write_owner, NULL);
	WRITE_ONCE(a32_write_task, NULL);
	WRITE_ONCE(a32_write_token, 0);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	WRITE_ONCE(a32_write_rq, NULL);
#endif
	if (ret)
		return ret;

	/* Programming was positively retired. Don't reissue even if a later
	 * readback fails; report failure and keep the selected medium closed.
	 */
	ret = pilot_write_read(p, lba, after, retained);
	if (!ret && memcmp(payload, after, 512))
		ret = -EIO;
	if (!ret)
		ret = pilot_write_guard(p, desc, before, guard, after, true, retained);
	if (ret)
		WRITE_ONCE(p->media_failed, true);
	return ret;
}

#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
#include "mq-write-scratch.inc"
#else

static ssize_t mq_write_once_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct gendisk *disk = dev_to_disk(dev);
	struct mmc_a32_pilot *p = pilot_of(disk->queue);
	struct block_device *bdev;
	struct crypto_shash *tfm;
	struct shash_desc *desc;
	u8 original[32], guard[32], pattern[32];
	u64 token;
	bool retained = false;
	int ret;

	if (!capable(CAP_SYS_RAWIO) || !capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!pilot_write_identity(p->mq->card) ||
	    !pilot_write_config(original, guard, pattern) ||
	    !pilot_write_arm_matches(buf, count))
		return -EINVAL;
	/* Valid explicit invocation consumes the arm even if this specific
	 * attempt later fails before CMD24. Never retry by another sysfs write.
	 */
	if (atomic_cmpxchg(&a32_write_attempted, 0, 1))
		return -EALREADY;
	tfm = crypto_alloc_shash("sha256", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);
	if (crypto_shash_digestsize(tfm) != 32) {
		ret = -EINVAL;
		goto free_tfm;
	}
	desc = kzalloc(sizeof(*desc) + crypto_shash_descsize(tfm), GFP_KERNEL);
	if (!desc) {
		ret = -ENOMEM;
		goto free_tfm;
	}
	desc->tfm = tfm;
	bdev = bdget_disk(disk, 0);
	if (!bdev) {
		ret = -ENODEV;
		goto free_desc;
	}
	/* Avoid waiting for any ongoing open/close or mount operation. */
	if (!mutex_trylock(&bdev->bd_mutex)) {
		ret = -EBUSY;
		goto put_bdev;
	}
	if (!pilot_write_exclusive(disk, bdev) || pilot_admission(p) != GATE_READY) {
		ret = -EBUSY;
		goto unlock_bdev;
	}
	ret = mmc_mq_claim_begin(&p->claim, &token);
	if (ret)
		goto unlock_bdev;
	ret = pilot_write_transaction(p, desc, original, guard, pattern, token, &retained);
	/* Invalidate clean prior-read cache only; any unexpected page fails
	 * closed. Release the claim only with certified controller retirement.
	 */
	invalidate_bdev(bdev);
	if (READ_ONCE(bdev->bd_inode->i_mapping->nrpages)) {
		WRITE_ONCE(p->media_failed, true);
		if (!ret)
			ret = -EIO;
	}
	if (!retained) {
		if (WARN_ON_ONCE(mmc_mq_claim_end(&p->claim, token))) {
			pilot_fence(p);
			ret = -EIO;
		} else {
			/* No open bdev can submit new I/O while its mutex is held.
			 * Confirm the deferred claim/PM release before success.
			 */
			flush_work(&p->claim.release);
			if (READ_ONCE(p->claim.state) == MMC_MQ_FAILED) {
				pilot_fence(p);
				ret = -EIO;
			}
		}
	}
	if (ret)
		dev_err(dev, "RO MQ private SD write-once consumed: errno %d; no retry\n", ret);
	else
		dev_info(dev, "RO MQ private SD write-once: one sector verified, all 23 guard sectors unchanged\n");
unlock_bdev:
	mutex_unlock(&bdev->bd_mutex);
put_bdev:
	bdput(bdev);
free_desc:
	kfree(desc);
free_tfm:
	crypto_free_shash(tfm);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR(mq_write_once, 0200, NULL, mq_write_once_store);

void mmc_pilot_write_register(struct mmc_queue *mq, struct gendisk *disk)
{
	struct mmc_a32_pilot *p = pilot_of(mq->queue);
	u8 original[32], guard[32], pattern[32];

	if (!pilot_write_config(original, guard, pattern) ||
	    !pilot_write_identity(mq->card) ||
	    !get_disk_ro(disk) || get_capacity(disk) != A32_WRITE_SECTORS)
		return;
	if (!device_create_file(disk_to_dev(disk), &dev_attr_mq_write_once))
		p->write_registered = true;
}

static void pilot_write_unregister(struct mmc_a32_pilot *p, struct gendisk *disk)
{
	if (p->write_registered)
		device_remove_file(disk_to_dev(disk), &dev_attr_mq_write_once);
}

#endif /* CONFIG_MMC_A32_SD_MQ_WRITE_PILOT */
