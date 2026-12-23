/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include <linux/rcupdate.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <mali_kbase.h>
#include <platform/mtk_platform_common.h>
#include <backend/gpu/mali_kbase_pm_internal.h>
#include <backend/gpu/mali_kbase_pm_defs.h>
#include "mtk_gpu_dvfs.h"

static unsigned int current_util_active;
static unsigned int current_util_3d;
static unsigned int current_util_ta;
static unsigned int current_util_compute;

#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
void mtk_common_ged_dvfs_commit(unsigned long ui32NewFreqID,
                                GED_DVFS_COMMIT_TYPE eCommitType,
                                int *pbCommited)
{
	int ret = mtk_common_gpufreq_commit(ui32NewFreqID);
	if (pbCommited) {
		*pbCommited = (ret == 0) ? true : false;
	}
}
#endif

#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
int mtk_common_get_util_active(void)
{
	return current_util_active;
}

int mtk_common_get_util_3d(void)
{
	return current_util_3d;
}

int mtk_common_get_util_ta(void)
{
	return current_util_ta;
}

int mtk_common_get_util_compute(void)
{
	return current_util_compute;
}

/* Private sample API; the vendor/legacy four-field ABI is unchanged. */
/* Internal callback payload only, identical four-field layout when supplied.
 * Scalar GED callers pass NULL; do not depend on its legacy loading-mode flag.
 */
struct mtk_gpu_sample_util {
    unsigned int util_active, util_3d, util_ta, util_compute;
};
static DEFINE_SPINLOCK(mtk_sample_lock);
static struct kbasep_pm_metrics mtk_sample_last;
static bool mtk_sample_valid;
static u64 mtk_sample_stamp;
static bool a06_sample_diag;
static unsigned long a06_sample_ok, a06_sample_prime, a06_sample_zero;
static unsigned long a06_sample_gap, a06_sample_discontinuity;
module_param(a06_sample_diag, bool, 0644);
module_param(a06_sample_ok, ulong, 0444);
module_param(a06_sample_prime, ulong, 0444);
module_param(a06_sample_zero, ulong, 0444);
module_param(a06_sample_gap, ulong, 0444);
module_param(a06_sample_discontinuity, ulong, 0444);

void mtk_common_gpu_sample_reset(void)
{
    unsigned long flags;
    spin_lock_irqsave(&mtk_sample_lock, flags);
    memset(&mtk_sample_last, 0, sizeof(mtk_sample_last));
    mtk_sample_valid = false;
    mtk_sample_stamp = 0;
    spin_unlock_irqrestore(&mtk_sample_lock, flags);
}

bool mtk_common_cal_gpu_sample(unsigned int *loading, unsigned int *block,
        unsigned int *idle, void *sample, u64 *duration_ns)
{
    struct kbase_device *kbdev;
    struct kbasep_pm_metrics diff;
    struct mtk_gpu_sample_util fallback, *util = sample;
    unsigned long flags;
    u64 total, now, elapsed;
    bool valid, priming, rejected;
    unsigned int reason;

    if (!loading || !block || !idle || !duration_ns)
        return false;
    if (!util)
        util = &fallback;
    *duration_ns = 0;
    rcu_read_lock();
    kbdev = mtk_common_get_kbdev();
    if (!kbdev) {
        rcu_read_unlock();
        return false;
    }
    /* Independent baseline: legacy readers cannot steal this interval.
     * Lock order: sample_lock -> metrics.lock. No reverse-taking path.
     */
    spin_lock_irqsave(&mtk_sample_lock, flags);
    kbase_pm_get_dvfs_metrics_sample(kbdev, &mtk_sample_last, &diff, &now);
    elapsed = now - mtk_sample_stamp;
    total = (u64)diff.time_busy + diff.time_idle;
    priming = !mtk_sample_valid;
    /* Both endpoints now belong to the same-lock metrics snapshots.
     * Modular u32 differences are unambiguous over <=1s; reset jumps
     * exceeding elapsed are rejected, without silently preserving stale load.
     */
    reason = priming ? 1 :
        (now < mtk_sample_stamp || elapsed > NSEC_PER_SEC) ? 3 :
        ((total << 8) > elapsed) ? 4 : !total ? 2 : 0;
    valid = reason == 0;
    rejected = reason >= 3;
    mtk_sample_valid = true;
    mtk_sample_stamp = now;
    if (READ_ONCE(a06_sample_diag)) {
        if (!reason) a06_sample_ok++;
        else if (reason == 1) a06_sample_prime++;
        else if (reason == 2) a06_sample_zero++;
        else if (reason == 3) a06_sample_gap++;
        else a06_sample_discontinuity++;
    }
    spin_unlock_irqrestore(&mtk_sample_lock, flags);
    if (valid) {
        util->util_active = div64_u64(100ULL * diff.time_busy, total);
        util->util_3d = div64_u64(100ULL * diff.busy_gl_plus[0], total);
        util->util_ta = div64_u64(100ULL * ((u64)diff.busy_gl_plus[1] +
                diff.busy_gl_plus[2]), total);
        util->util_compute = div64_u64(100ULL * ((u64)diff.busy_cl[0] +
                diff.busy_cl[1]), total);
        *loading = util->util_active;
        *block = 0;
        *idle = 100 - *loading;
        *duration_ns = total << 8;
        WRITE_ONCE(current_util_active, util->util_active);
        WRITE_ONCE(current_util_3d, util->util_3d);
        WRITE_ONCE(current_util_ta, util->util_ta);
        WRITE_ONCE(current_util_compute, util->util_compute);
    }
    rcu_read_unlock();
    /* Prime/zero preserve outputs; rejected intervals use independent legacy
     * sampling rather than leaving stale telemetry indefinitely.
     */
    return !rejected;
}

#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
void mtk_common_cal_gpu_utilization_ex(unsigned int *pui32Loading,
                                       unsigned int *pui32Block,
                                       unsigned int *pui32Idle,
                                       void *Util_Ex)
#else
void mtk_common_cal_gpu_utilization(unsigned int *pui32Loading,
                                    unsigned int *pui32Block,
                                    unsigned int *pui32Idle)
#endif
{
	struct kbase_device *kbdev;
	int utilisation, util_gl_share;
	int util_cl_share[2];
	u64 busy;
	struct kbasep_pm_metrics sample_diff;
	struct kbasep_pm_metrics *diff = &sample_diff;
#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
	struct GpuUtilization_Ex *util_ex = (struct GpuUtilization_Ex *) Util_Ex;
#endif

	rcu_read_lock();
	kbdev = mtk_common_get_kbdev();
	if (!kbdev) {
		rcu_read_unlock();
		if (pui32Loading)
			*pui32Loading = 0;
		if (pui32Block)
			*pui32Block = 0;
		if (pui32Idle)
			*pui32Idle = 100;
#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
		if (util_ex)
			memset(util_ex, 0, sizeof(*util_ex));
#endif
		return;
	}


	kbase_pm_get_dvfs_metrics(kbdev, &kbdev->pm.backend.metrics.dvfs_last, diff);

	utilisation = (100ULL * diff->time_busy) /
			max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);

	busy = max_t(u64, (u64)diff->busy_gl + diff->busy_cl[0] + diff->busy_cl[1], 1);

	util_gl_share = (100ULL * diff->busy_gl) / busy;
	util_cl_share[0] = (100ULL * diff->busy_cl[0]) / busy;
	util_cl_share[1] = (100ULL * diff->busy_cl[1]) / busy;

#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
	util_ex->util_active = utilisation;
	util_ex->util_3d = (100ULL * diff->busy_gl_plus[0]) /
			max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
	util_ex->util_ta = (100ULL * ((u64)diff->busy_gl_plus[1]+diff->busy_gl_plus[2])) /
			max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
	util_ex->util_compute = (100ULL * ((u64)diff->busy_cl[0]+diff->busy_cl[1])) /
			max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
#endif

	if (pui32Loading)
		*pui32Loading = utilisation;

	if (pui32Idle)
		*pui32Idle = 100 - utilisation;

	if (utilisation < 0 || util_gl_share < 0 ||
	    util_cl_share[0] < 0 || util_cl_share[1] < 0) {
		utilisation = 0;
		util_gl_share = 0;
		util_cl_share[0] = 0;
		util_cl_share[1] = 0;
	} else {
		current_util_active = utilisation;
		current_util_3d = (100ULL * diff->busy_gl_plus[0]) /
				max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
		current_util_ta = (100ULL * ((u64)diff->busy_gl_plus[1]+diff->busy_gl_plus[2])) /
				max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
		current_util_compute = (100ULL * ((u64)diff->busy_cl[0]+diff->busy_cl[1])) /
				max_t(u64, (u64)diff->time_busy + diff->time_idle, 1);
	}
	rcu_read_unlock();
}
#endif
