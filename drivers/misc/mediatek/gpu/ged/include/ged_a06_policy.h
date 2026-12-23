/* SPDX-License-Identifier: GPL-2.0 */
#ifndef GED_A06_POLICY_H
#define GED_A06_POLICY_H
#include <linux/types.h>
#include <linux/math64.h>

struct ged_a06_snapshot {
	u64 id, queue, oldest, target;
	unsigned int pending;
	bool valid;
};

/* Pure helpers shared with host regression tests. All times are ns. */
static inline u64 ged_a06_expiry(u64 target)
{
	u64 expiry = target * 4;

	return expiry < 50000000ULL ? 50000000ULL :
		(expiry > 250000000ULL ? 250000000ULL : expiry);
}
static inline bool ged_a06_fresh(u64 stamp, u64 now, u64 target)
{
	return target >= 1000000ULL && target <= 100000000ULL &&
		stamp && now >= stamp && now - stamp <= ged_a06_expiry(target);
}
static inline u64 ged_a06_timeout(const struct ged_a06_snapshot *s, u64 now)
{
	u64 timeout;

	if (!s->valid || !ged_a06_fresh(s->queue, now, s->target))
		return 50000000ULL;
	timeout = s->target + div64_u64(s->target * 30, 100);
	return timeout < 8000000ULL ? 8000000ULL :
		(timeout > 50000000ULL ? 50000000ULL : timeout);
}
struct ged_a06_fallback {
	u64 id, start;
	bool entered;
};
static inline bool ged_a06_hold_down(struct ged_a06_fallback *state,
	const struct ged_a06_snapshot *s, u64 now)
{
	bool overdue = s->valid && s->pending &&
		ged_a06_fresh(s->queue, now, s->target) &&
		ged_a06_fresh(s->oldest, now, s->target) &&
		now - s->oldest >= ged_a06_timeout(s, now);

	if (!overdue || (state->entered && state->id != s->id)) {
		state->entered = false;
		state->start = 0;
	}
	if (!overdue)
		return false;
	if (!state->entered) {
		state->entered = true;
		state->id = s->id;
		state->start = now;
	}
	/* Expired continuous episodes cannot re-arm until recovery. */
	return now >= state->start && now - state->start < 50000000ULL;
}
#ifdef MTK_GED_KPI
bool ged_a06_get_snapshot(struct ged_a06_snapshot *snapshot);
#else
static inline bool ged_a06_get_snapshot(struct ged_a06_snapshot *snapshot)
{
	return false;
}
#endif
#endif
