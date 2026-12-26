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
#include <mali_kbase.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <platform/mtk_platform_common.h>
#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
#include "mtk_gpu_dvfs.h"
#endif
#include <mtk_gpufreq.h>
#include <ged_dvfs.h>
#if IS_ENABLED(CONFIG_PROC_FS)
#include <linux/proc_fs.h>
#include <device/mali_kbase_device.h>
#endif

static bool mfg_powered;
/* Pending OPP index requested while MFG was off; -1 = none pending */
static int mfg_pending_opp_idx = -1;
static DEFINE_MUTEX(mfg_pm_lock);
static struct kbase_device __rcu *mali_kbdev;
#if IS_ENABLED(CONFIG_PROC_FS)
static struct proc_dir_entry *mtk_mali_root;
#endif

struct kbase_device *mtk_common_get_kbdev(void)
{
	return rcu_dereference(mali_kbdev);
}

bool mtk_common_pm_is_mfg_active(void)
{
	return mfg_powered;
}

void mtk_common_pm_mfg_active(int resume_opp_idx)
{
	mutex_lock(&mfg_pm_lock);
	mfg_powered = true;
	/* A newer off-state request takes priority over the saved resume OPP.
	 * Select and apply once while serialized against new GED commits.
	 */
	if (mfg_pending_opp_idx < 0)
		mfg_pending_opp_idx = resume_opp_idx;
	if (mfg_pending_opp_idx >= 0) {
#if defined(CONFIG_MACH_MT6768)
		mt_gpufreq_target(mfg_pending_opp_idx, true);
#else
		mt_gpufreq_target(mfg_pending_opp_idx, KIR_POLICY);
#endif
		mfg_pending_opp_idx = -1;
	}
	mutex_unlock(&mfg_pm_lock);
}

void mtk_common_pm_mfg_idle(void)
{
	mutex_lock(&mfg_pm_lock);
	mfg_powered = false;
	mutex_unlock(&mfg_pm_lock);
}

int mtk_common_gpufreq_commit(int opp_idx)
{
	int ret = -1;

	mutex_lock(&mfg_pm_lock);
	if (opp_idx >= 0 && mtk_common_pm_is_mfg_active()) {
	#if defined(CONFIG_MACH_MT6768)
		ret = mt_gpufreq_target(opp_idx, false);
	#else
		ret = mt_gpufreq_target(opp_idx, KIR_POLICY);
        #endif
	} else if (opp_idx >= 0) {
		/* MFG is currently off.  Record the target OPP so it is
		 * applied in mtk_common_pm_mfg_active() when the GPU comes
		 * back on.  Without this, the gpufreq OPP and GED's cached
		 * cur-freq-index diverge, causing the GPU freq to appear
		 * stuck at a random value across power cycles. */
		mfg_pending_opp_idx = opp_idx;
#if defined(CONFIG_MACH_MT6768)
		/* Keep a real index across changes to the visible OPP range. */
		mfg_pending_opp_idx += mt_gpufreq_get_seg_max_opp_index();
#endif
		ret = 0;
	}
	mutex_unlock(&mfg_pm_lock);

	return ret;
}

int mtk_common_ged_dvfs_get_last_commit_idx(void)
{
#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
	return (int)ged_dvfs_get_last_commit_idx();
#else
	return -1;
#endif
}

#if IS_ENABLED(CONFIG_PROC_FS)
static int mtk_common_gpu_utilization_show(struct seq_file *m, void *v)
{
#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
	unsigned int util_active, util_3d, util_ta, util_compute, cur_opp_idx;

	cur_opp_idx = mt_gpufreq_get_cur_freq_index();

	util_active = mtk_common_get_util_active();
	util_3d = mtk_common_get_util_3d();
	util_ta = mtk_common_get_util_ta();
	util_compute = mtk_common_get_util_compute();

	seq_printf(m, "ACTIVE=%u 3D/TA/COMPUTE=%u/%u/%u OPP_IDX=%u MFG_PWR=%d\n",
	           util_active, util_3d, util_ta, util_compute, cur_opp_idx, mfg_powered);
#else
	seq_puts(m, "GPU DVFS doesn't be enabled\n");
#endif

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_common_gpu_utilization);

static int mtk_common_gpu_memory_show(struct seq_file *m, void *v)
{
	struct list_head *entry;
	const struct list_head *kbdev_list;

	kbdev_list = kbase_device_get_list();
	list_for_each(entry, kbdev_list) {
		struct kbase_device *kbdev = NULL;
		struct kbase_context *kctx;

		kbdev = list_entry(entry, struct kbase_device, entry);
		/* output the total memory usage and cap for this device */
		seq_printf(m, "%-16s  %10u\n",
				kbdev->devname,
				atomic_read(&(kbdev->memdev.used_pages)));
		mutex_lock(&kbdev->kctx_list_lock);
		list_for_each_entry(kctx, &kbdev->kctx_list, kctx_list_link) {
			/* output the memory usage and cap for each kctx
			* opened on this device
			*/
			seq_printf(m, "  %s-0x%p %10u %10u\n",
				"kctx",
				kctx,
				atomic_read(&(kctx->used_pages)),
				kctx->tgid);
		}
		mutex_unlock(&kbdev->kctx_list_lock);
	}
	kbase_device_put_list(kbdev_list);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_common_gpu_memory);

void mtk_common_procfs_init(void)
{
  	mtk_mali_root = proc_mkdir("mtk_mali", NULL);
  	if (!mtk_mali_root) {
  		pr_info("cannot create /proc/%s\n", "mtk_mali");
  		return;
  	}
	proc_create("utilization", 0444, mtk_mali_root, &mtk_common_gpu_utilization_fops);
	proc_create("gpu_memory", 0444, mtk_mali_root, &mtk_common_gpu_memory_fops);
}

void mtk_common_procfs_exit(void)
{
	proc_remove(mtk_mali_root);
	mtk_mali_root = NULL;
}
#endif

static unsigned int mtk_common_report_gpu_memory_usage(void)
{
	struct kbase_device *kbdev;
	u64 bytes = 0;

	rcu_read_lock();
	kbdev = mtk_common_get_kbdev();
	if (kbdev)
		bytes = (u64)atomic_read(&kbdev->memdev.used_pages) << PAGE_SHIFT;
	rcu_read_unlock();

	return (unsigned int)min_t(u64, bytes, UINT_MAX);
}

int mtk_common_device_init(struct kbase_device *kbdev)
{
	if (!kbdev) {
		pr_info("@%s: kbdev is NULL\n", __func__);
		return -1;
	}

#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
    mtk_common_gpu_sample_reset();
#endif
    rcu_assign_pointer(mali_kbdev, kbdev);

#if IS_ENABLED(CONFIG_MTK_IOMMU_V2)
	if (g_ion_device) {
		kbdev->client = ion_client_create(g_ion_device, "mali_kbase");
	}

	if (kbdev->client == NULL) {
		pr_info("@%s: create ion client failed!\n", __func__);
	}
#endif

#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
	WRITE_ONCE(ged_dvfs_cal_gpu_sample_fp, mtk_common_cal_gpu_sample);
#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
	WRITE_ONCE(ged_dvfs_cal_gpu_utilization_ex_fp, mtk_common_cal_gpu_utilization_ex);
#else
	WRITE_ONCE(ged_dvfs_cal_gpu_utilization_fp, mtk_common_cal_gpu_utilization);
#endif
	WRITE_ONCE(ged_dvfs_gpu_freq_commit_fp, mtk_common_ged_dvfs_commit);
#endif

	WRITE_ONCE(mtk_get_gpu_memory_usage_fp, mtk_common_report_gpu_memory_usage);

	mtk_mfg_counter_init();

	return 0;
}

void mtk_common_device_term(struct kbase_device *kbdev)
{
	if (!kbdev) {
		pr_info("@%s: kbdev is NULL\n", __func__);
		return;
	}

#if IS_ENABLED(CONFIG_MTK_IOMMU_V2)
	if (kbdev->client != NULL) {
		ion_client_destroy(kbdev->client);
	}
#endif

#if IS_ENABLED(CONFIG_MTK_GPU_COMMON_DVFS)
	WRITE_ONCE(ged_dvfs_cal_gpu_sample_fp, NULL);
#if IS_ENABLED(GED_ENABLE_DVFS_LOADING_MODE)
	WRITE_ONCE(ged_dvfs_cal_gpu_utilization_ex_fp, NULL);
#else
	WRITE_ONCE(ged_dvfs_cal_gpu_utilization_fp, NULL);
#endif
	WRITE_ONCE(ged_dvfs_gpu_freq_commit_fp, NULL);
#endif

	WRITE_ONCE(mtk_get_gpu_memory_usage_fp, NULL);

	rcu_assign_pointer(mali_kbdev, NULL);
	synchronize_rcu();
	mtk_mfg_counter_destroy();
}

#ifdef SHADER_PWR_CTL_WA
void mtk_set_mt_gpufreq_clock_parking_lock(unsigned long *pFlags)
{
	mt_gpufreq_clock_parking_lock(pFlags);
}

void mtk_set_mt_gpufreq_clock_parking_unlock(unsigned long *pFlags)
{
	mt_gpufreq_clock_parking_unlock(pFlags);
}

int mtk_set_mt_gpufreq_clock_parking(int clksrc)
{
	/*
	 * This function will be called under the Interrupt-Handler,
	 * so can't implement any mutex-lock behaviors
	 * (that will result the sleep/schedule operations).
	 */

	int ret = 0;

	if (mtk_common_pm_is_mfg_active())
		ret = mt_gpufreq_clock_parking(clksrc);
	else
		pr_info("MALI: set clock parking at power off\n");

	return ret;
}
#endif
