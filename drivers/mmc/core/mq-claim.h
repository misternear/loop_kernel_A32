// SPDX-License-Identifier: GPL-2.0
#ifndef _MMC_MQ_CLAIM_H
#define _MMC_MQ_CLAIM_H

#include <linux/wait.h>
#include <linux/workqueue.h>
#include "core.h"

#ifdef CONFIG_MMC_MQ_CONTEXT
enum mmc_mq_claim_state {
	MMC_MQ_IDLE,
	MMC_MQ_CLAIMING,
	MMC_MQ_ACTIVE,
	MMC_MQ_RELEASING,
	MMC_MQ_FAILED,
};

/*
 * Non-CQE pilot: own precisely one issued request. A generation token
 * identifies the accepted begin/end pair, not a block-layer rq tag.
 * The caller owns the card and queue until stop/drain succeeds.
 */
struct mmc_mq_claim {
	spinlock_t lock;
	wait_queue_head_t drain;
	struct mmc_claim_ctx ctx;
	struct work_struct release;
	atomic_t abort;
	enum mmc_mq_claim_state state;
	bool stopping;
	u64 token;
	int error;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	void (*released)(void *data, u64 token, int error);
#endif
	void (*kick)(void *data);
	void *data;
};

int mmc_mq_claim_init(struct mmc_mq_claim *claim, struct mmc_card *card,
		      bool disposable_sd, void (*kick)(void *), void *data);
int mmc_mq_claim_begin(struct mmc_mq_claim *claim, u64 *token);
int mmc_mq_claim_end(struct mmc_mq_claim *claim, u64 token);
void mmc_mq_claim_stop_begin(struct mmc_mq_claim *claim);
int mmc_mq_claim_drain(struct mmc_mq_claim *claim);
int mmc_mq_claim_restart(struct mmc_mq_claim *claim);
#endif
#endif
