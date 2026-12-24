// SPDX-License-Identifier: GPL-2.0
#include "mq-terminal.h"

#ifdef CONFIG_MMC_MQ_CONTEXT
static void mmc_mq_terminal_work(struct work_struct *work)
{
	struct mmc_mq_terminal *term =
		container_of(work, struct mmc_mq_terminal, finish);
	struct request *rq;
	unsigned long flags;
	blk_status_t status;
	u64 token;

	spin_lock_irqsave(&term->lock, flags);
	if (!term->rq || atomic64_read(&term->completion_gate) != 0 ||
	    (term->state != MMC_TERM_RETIRED &&
	     term->state != MMC_TERM_TIMER_HANDLED &&
	     term->state != MMC_TERM_RETIRED_TIMEOUT)) {
		spin_unlock_irqrestore(&term->lock, flags);
		return;
	}
	term->state = MMC_TERM_COMPLETING;
	rq = term->rq;
	token = term->token;
	status = term->status;
	spin_unlock_irqrestore(&term->lock, flags);

	/* A timeout that won completion must never expose staged read data. */
	if (status == BLK_STS_OK && term->publish)
		term->publish(rq);
	/* No request dereference after this call; tag may now be reused. */
	blk_mq_end_request(rq, status);

	spin_lock_irqsave(&term->lock, flags);
	term->rq = NULL;
	term->state = MMC_TERM_IDLE;
	spin_unlock_irqrestore(&term->lock, flags);
	/*
	 * The old claim stays ACTIVE until this call; dispatch cannot
	 * acquire a new token while the terminal worker clears its state.
	 */
	if (WARN_ON_ONCE(mmc_mq_claim_end(term->claim, token))) {
		spin_lock_irqsave(&term->lock, flags);
		term->state = MMC_TERM_FAILED;
		spin_unlock_irqrestore(&term->lock, flags);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
		if (term->claim->released)
			term->claim->released(term->claim->data, token, -EIO);
#endif
	}
}

void mmc_mq_terminal_init(struct mmc_mq_terminal *term,
			  struct mmc_mq_claim *claim)
{
	spin_lock_init(&term->lock);
	INIT_WORK(&term->finish, mmc_mq_terminal_work);
	term->claim = claim;
	term->publish = NULL;
	term->rq = NULL;
	term->token = 0;
	atomic64_set(&term->completion_gate, 0);
	term->status = BLK_STS_IOERR;
	term->state = MMC_TERM_IDLE;
}

/* Arm after accepting a claim token, but before blk_mq_start_request. */
int mmc_mq_terminal_arm(struct mmc_mq_terminal *term, struct request *rq,
			u64 token)
{
	unsigned long flags;
	int ret = -EBUSY;

	if (!rq || !token)
		return -EINVAL;
	spin_lock_irqsave(&term->lock, flags);
	if (term->state == MMC_TERM_IDLE) {
		term->rq = rq;
		term->token = token;
		atomic64_set(&term->completion_gate, (s64)token);
		term->status = BLK_STS_IOERR;
		term->state = MMC_TERM_LIVE;
		ret = 0;
	}
	spin_unlock_irqrestore(&term->lock, flags);
	return ret;
}

/*
 * Old blk-mq timer already owns REQ_ATOM_COMPLETE. Never RESET_TIMER:
 * concurrent normal completion would be dropped while the bit is set.
 */
enum blk_eh_timer_return mmc_mq_terminal_timeout(struct mmc_mq_terminal *term,
			struct request *rq, u64 token)
{
	unsigned long flags;
	enum blk_eh_timer_return ret = BLK_EH_NOT_HANDLED;

	spin_lock_irqsave(&term->lock, flags);
	if (WARN_ON_ONCE(term->rq != rq || term->token != token))
		goto out;
	if (term->state == MMC_TERM_LIVE) {
		term->state = MMC_TERM_TIMER_OWNED;
	} else if (term->state == MMC_TERM_RETIRED) {
		term->state = MMC_TERM_TIMER_HANDLED;
		ret = BLK_EH_HANDLED;
	}
out:
	spin_unlock_irqrestore(&term->lock, flags);
	return ret;
}

/*
 * Caller must prove controller and DMA retirement. Partial data completion
 * is not supported in this pilot; never claim success for incomplete bytes.
 * This is not a host fence or a substitute for watchdog/reset recovery.
 */
int mmc_mq_terminal_retire(struct mmc_mq_terminal *term, struct request *rq,
			   u64 token, blk_status_t status, unsigned int bytes)
{
	unsigned long flags;
	int ret = -EINVAL;

	spin_lock_irqsave(&term->lock, flags);
	if (term->rq != rq || term->token != token)
		goto out;
	if (term->state != MMC_TERM_LIVE &&
	    term->state != MMC_TERM_TIMER_OWNED)
		goto out;

	if (status == BLK_STS_OK && bytes != blk_rq_bytes(rq))
		status = BLK_STS_IOERR;
	if (term->state == MMC_TERM_TIMER_OWNED) {
		term->state = MMC_TERM_RETIRED_TIMEOUT;
		term->status = BLK_STS_TIMEOUT;
		if (!blk_mq_complete_request_owned(rq)) {
			term->state = MMC_TERM_FAILED;
			ret = -EIO;
			goto out;
		}
	} else {
		term->state = MMC_TERM_RETIRED;
		term->status = status;
		blk_mq_complete_request(rq);
	}
	/* Completion callback can run inline. It only schedules work. */
	ret = 0;
out:
	spin_unlock_irqrestore(&term->lock, flags);
	return ret;
}

/* Actual block completion callback: no terminal lock and no sleeping. */
void mmc_mq_terminal_complete(struct mmc_mq_terminal *term, struct request *rq,
			      u64 token)
{
	enum mmc_mq_terminal_state state = READ_ONCE(term->state);

	if (WARN_ON_ONCE(READ_ONCE(term->rq) != rq ||
			 READ_ONCE(term->token) != token ||
			 (state != MMC_TERM_RETIRED &&
			  state != MMC_TERM_TIMER_HANDLED &&
			  state != MMC_TERM_RETIRED_TIMEOUT)))
		return;
	if (atomic64_cmpxchg(&term->completion_gate, (s64)token, 0) == (s64)token)
		schedule_work(&term->finish);
}

/* After quiesce and hardware drain, before claim drain and teardown. */
int mmc_mq_terminal_drain(struct mmc_mq_terminal *term)
{
	unsigned long flags;
	int ret;

	flush_work(&term->finish);
	spin_lock_irqsave(&term->lock, flags);
	ret = term->state == MMC_TERM_IDLE ? 0 : -EBUSY;
	spin_unlock_irqrestore(&term->lock, flags);
	return ret;
}
#endif
