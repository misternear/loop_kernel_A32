/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6768 ComboA data-task adapter for a future blk-mq CQE owner.
 * Based on the SM-A145R cqhci_prep_task_desc(), retaining A32 write policy.
 * No queue, DMA, keyslot, slot publication, doorbell or completion side effects.
 */
#ifndef _A32_MQ_CQE_TASK_H
#define _A32_MQ_CQE_TASK_H

#if defined(CONFIG_MMC_MQ_CONTEXT) && defined(CONFIG_MTK_EMMC_HW_CQ)
#include <linux/blkdev.h>
#include <linux/errno.h>
#include <linux/mmc/host.h>
#include "../../cmdq_hci.h"

/* Preserve the existing A32 card-depth reserve; physical slot 31 is DCMD. */
static inline int a32_mq_cqe_data_depth(unsigned int card_depth)
{
	if (card_depth < 3 || card_depth > 32)
		return -EINVAL;
	return card_depth - 1;
}

/*
 * Build the LOW data-task word only, into private scratch, not a live slot.
 * Caller has selected the main eMMC area, a single CQ owner and validated
 * the SG, transfer length, cache flush ordering, FUA support and keyslot.
 * Supply the card's decoded EXT_CSD depth, not the last valid tag. For a
 * partial request, rq must begin at the first sector of this transfer.
 * Only msdc_can_apply_cache() may authorize write-back caching on A32.
 */
static inline int a32_mq_cqe_data_task(struct request *rq,
		const struct mmc_request *mrq, unsigned int card_depth,
		int (*can_cache)(unsigned long long, unsigned int), __le64 *out)
{
	const struct mmc_data *d;
	unsigned int direction, flags;
	int depth = a32_mq_cqe_data_depth(card_depth);
	bool read, force, prio, rel, meta, barrier;
	u64 first, desc;

	if (!out || !rq || !mrq || !mrq->data || mrq->cmd || depth < 0)
		return -EINVAL;
	if (rq->tag < 0 || rq->tag >= depth || mrq->tag != rq->tag)
		return -EINVAL;
	if (req_op(rq) != REQ_OP_READ && req_op(rq) != REQ_OP_WRITE)
		return -EOPNOTSUPP;

	d = mrq->data;
	flags = d->flags;
	read = req_op(rq) == REQ_OP_READ;
	direction = flags & (MMC_DATA_READ | MMC_DATA_WRITE);
	if (direction != (read ? MMC_DATA_READ : MMC_DATA_WRITE) ||
	    d->blksz != 512 || !d->blocks || d->blocks > U16_MAX ||
	    d->blocks > blk_rq_sectors(rq))
		return -EINVAL;

	first = blk_rq_pos(rq);
	if (first > U32_MAX || (d->blocks - 1) > U32_MAX - first)
		return -ERANGE;
	if (d->blk_addr != first)
		return -EINVAL;

	rel = !!(flags & MMC_DATA_REL_WR);
	meta = !!(flags & MMC_DATA_DAT_TAG);
	force = !!(flags & MMC_DATA_FORCED_PRG);
	if ((read && (rel || meta || force || (rq->cmd_flags & REQ_FUA))) ||
	    (!read && (rq->cmd_flags & REQ_FUA) && !rel))
		return -EINVAL;

	if (!read && !force)
		force = !can_cache || can_cache(first, d->blocks) != 1;
	prio = read || (flags & MMC_DATA_PRIO) || (rq->cmd_flags & REQ_SYNC);
	barrier = !!(flags & MMC_DATA_QBR);
	/* A32's context ID is zero; the donor has no nonzero context here. */
	desc = VALID(1) | END(1) | INT(1) | ACT(0x5) |
	       FORCED_PROG(force) | DATA_TAG(meta) | DATA_DIR(read) |
	       PRIORITY(prio) | QBAR(barrier) | REL_WRITE(rel) |
	       BLK_COUNT(d->blocks) | BLK_ADDR(first);
	*out = cpu_to_le64(desc);
	return 0;
}
#endif
#endif
