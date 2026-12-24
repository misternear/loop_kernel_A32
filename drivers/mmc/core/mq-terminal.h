// SPDX-License-Identifier: GPL-2.0
#ifndef _MMC_MQ_TERMINAL_H
#define _MMC_MQ_TERMINAL_H

#include <linux/blkdev.h>
#include <linux/blk-mq.h>
#include "mq-claim.h"

#ifdef CONFIG_MMC_MQ_CONTEXT
enum mmc_mq_terminal_state {
	MMC_TERM_IDLE,
	MMC_TERM_LIVE,
	MMC_TERM_TIMER_OWNED,
	MMC_TERM_RETIRED,
	MMC_TERM_TIMER_HANDLED,
	MMC_TERM_RETIRED_TIMEOUT,
	MMC_TERM_COMPLETING,
	MMC_TERM_FAILED,
};

struct mmc_mq_terminal {
	spinlock_t lock;
	struct work_struct finish;
	struct mmc_mq_claim *claim;
	/* Optional data publication after the terminal status is final. */
	void (*publish)(struct request *rq);
	struct request *rq;
	u64 token;
	atomic64_t completion_gate;
	blk_status_t status;
	enum mmc_mq_terminal_state state;
};

void mmc_mq_terminal_init(struct mmc_mq_terminal *term,
			  struct mmc_mq_claim *claim);
int mmc_mq_terminal_arm(struct mmc_mq_terminal *term, struct request *rq,
			u64 token);
enum blk_eh_timer_return mmc_mq_terminal_timeout(struct mmc_mq_terminal *term,
			struct request *rq, u64 token);
int mmc_mq_terminal_retire(struct mmc_mq_terminal *term, struct request *rq,
			   u64 token, blk_status_t status, unsigned int bytes);
void mmc_mq_terminal_complete(struct mmc_mq_terminal *term, struct request *rq,
			      u64 token);
int mmc_mq_terminal_drain(struct mmc_mq_terminal *term);
#endif
#endif
