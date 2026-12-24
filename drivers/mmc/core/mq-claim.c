// SPDX-License-Identifier: GPL-2.0
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include "mq-claim.h"

#ifdef CONFIG_MMC_MQ_CONTEXT
static void mmc_mq_claim_release_work(struct work_struct *work)
{
	struct mmc_mq_claim *claim =
		container_of(work, struct mmc_mq_claim, release);
	unsigned long flags;
	bool kick;
	int ret = mmc_put_card_ctx(&claim->ctx);

	spin_lock_irqsave(&claim->lock, flags);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	/* No next token while RELEASING. This receipt cannot precede either
	 * of the original card/parent PM puts in mmc_put_card_ctx().
	 */
	if (claim->released) {
		u64 token = claim->token;

		spin_unlock_irqrestore(&claim->lock, flags);
		claim->released(claim->data, token, ret);
		spin_lock_irqsave(&claim->lock, flags);
	}
#endif
	claim->error = ret;
	claim->state = ret ? MMC_MQ_FAILED : MMC_MQ_IDLE;
	kick = !claim->stopping;
	spin_unlock_irqrestore(&claim->lock, flags);
	wake_up_all(&claim->drain);

	/* Queue and callback lifetime extend through drain/flush_work. */
	if (kick)
		claim->kick(claim->data);
}

int mmc_mq_claim_init(struct mmc_mq_claim *claim, struct mmc_card *card,
		      bool disposable_sd, void (*kick)(void *), void *data)
{
	/* This gate must not be used for internal storage or encrypted data. */
	if (!claim || !card || !kick || !disposable_sd || !mmc_card_sd(card) ||
	    (card->host->caps & MMC_CAP_NONREMOVABLE) ||
	    (card->host->caps2 & (MMC_CAP2_CQE | MMC_CAP2_CQE_DCMD)))
		return -EOPNOTSUPP;

	spin_lock_init(&claim->lock);
	init_waitqueue_head(&claim->drain);
	mmc_claim_ctx_init(&claim->ctx, card);
	INIT_WORK(&claim->release, mmc_mq_claim_release_work);
	atomic_set(&claim->abort, 0);
	claim->state = MMC_MQ_IDLE;
	claim->stopping = false;
	claim->token = 0;
	claim->error = 0;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	claim->released = NULL;
#endif
	claim->kick = kick;
	claim->data = data;
	return 0;
}

/* Sleepable dispatch path.  No request is accepted before the PM pin. */
int mmc_mq_claim_begin(struct mmc_mq_claim *claim, u64 *token)
{
	unsigned long flags;
	bool kick = false;
	int ret;

	spin_lock_irqsave(&claim->lock, flags);
	if (claim->stopping) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (claim->state == MMC_MQ_FAILED) {
		ret = claim->error;
		goto out;
	}
	if (claim->state != MMC_MQ_IDLE) {
		ret = -EAGAIN;
		goto out;
	}

	claim->state = MMC_MQ_CLAIMING;
	spin_unlock_irqrestore(&claim->lock, flags);
	ret = mmc_get_card_ctx(&claim->ctx, &claim->abort);
	spin_lock_irqsave(&claim->lock, flags);
	if (ret) {
		/* Reserve -EAGAIN solely for another active issue/claim.
		 * PM may return -EAGAIN; do not requeue it indefinitely. */
		if (ret == -EAGAIN)
			ret = -EIO;
		/* EBUSY is inconsistent with an idle claim; fail closed. */
		claim->state = ret == -EBUSY ? MMC_MQ_FAILED : MMC_MQ_IDLE;
		claim->error = ret;
		kick = !claim->stopping;
		goto out;
	}
	if (claim->stopping) {
		claim->state = MMC_MQ_RELEASING;
		schedule_work(&claim->release);
		ret = -ESHUTDOWN;
		goto out;
	}
	claim->state = MMC_MQ_ACTIVE;
	if (++claim->token == 0)
		claim->token++;
	*token = claim->token;
out:
	spin_unlock_irqrestore(&claim->lock, flags);
	wake_up_all(&claim->drain);
	if (kick)
		claim->kick(claim->data);
	return ret;
}

/*
 * Call exactly once after the accepted request has finished using the
 * host, including DMA retirement. IRQ safe; release itself may sleep.
 */
int mmc_mq_claim_end(struct mmc_mq_claim *claim, u64 token)
{
	unsigned long flags;
	int ret = -EINVAL;

	spin_lock_irqsave(&claim->lock, flags);
	if (claim->state == MMC_MQ_ACTIVE && token == claim->token) {
		claim->state = MMC_MQ_RELEASING;
		schedule_work(&claim->release);
		ret = 0;
	}
	spin_unlock_irqrestore(&claim->lock, flags);
	return ret;
}

/* Stop gate before attempting to quiesce a sleepable dispatch callback. */
void mmc_mq_claim_stop_begin(struct mmc_mq_claim *claim)
{
	unsigned long flags;

	spin_lock_irqsave(&claim->lock, flags);
	claim->stopping = true;
	atomic_set(&claim->abort, 1);
	spin_unlock_irqrestore(&claim->lock, flags);
	wake_up_all(&claim->ctx.card->host->wq);
}

/*
 * Only after stop_begin, dispatch quiesce and hardware drain. Complete
 * accepted begin/end pairs first. Failed put means owner state is not
 * proven idle, so do not destroy the queue or context on error.
 */
int mmc_mq_claim_drain(struct mmc_mq_claim *claim)
{
	unsigned long flags;
	int ret;

	if (!READ_ONCE(claim->stopping))
		return -EINVAL;
	wait_event(claim->drain,
		   READ_ONCE(claim->state) == MMC_MQ_IDLE ||
		   READ_ONCE(claim->state) == MMC_MQ_FAILED);
	flush_work(&claim->release);
	spin_lock_irqsave(&claim->lock, flags);
	ret = claim->state == MMC_MQ_IDLE ? 0 : claim->error;
	spin_unlock_irqrestore(&claim->lock, flags);
	return ret;
}

/* Resume only after drain returned success and the caller is ready. */
int mmc_mq_claim_restart(struct mmc_mq_claim *claim)
{
	unsigned long flags;
	int ret = -EBUSY;

	spin_lock_irqsave(&claim->lock, flags);
	if (claim->stopping && claim->state == MMC_MQ_IDLE) {
		atomic_set(&claim->abort, 0);
		claim->stopping = false;
		ret = 0;
	}
	spin_unlock_irqrestore(&claim->lock, flags);
	return ret;
}
#endif
