// SPDX-License-Identifier: GPL-2.0
/*
 * Boot-time EEM / GPU voltage and frequency offsets from the kernel
 * command line.
 *
 * The parameters are built-in module parameters (prefix
 * "loop_cmdline_offset." = KBUILD_MODNAME), parsed in start_kernel().
 * That is far too early to poke the EEM detectors (eem_init() is a
 * late_initcall) or the gpufreq OPP table (built in the platform
 * driver probe), so the parse handler only range-checks and queues the
 * value. The queue is flushed from late_initcall_sync(), i.e. after
 * eem_init() has run.
 *
 * Example cmdline:
 *
 *   loop_cmdline_offset.eem_l=-4 loop_cmdline_offset.eem_b=-6
 *   loop_cmdline_offset.eem_cci=-2
 *   loop_cmdline_offset.gpu_undervolt_mv=-30 loop_cmdline_offset.gpu_freq_mhz=0
 *   loop_cmdline_offset.gpu_undervolt_taper=1.6
 *   loop_cmdline_offset.gpu_overvolt_mv=0 loop_cmdline_offset.gpu_overvolt_taper=2.0
 *   loop_cmdline_offset.gpu_vsram_mv=-10
 *
 * eem_*   : PMIC steps (6.25 mV), -32..0. eem_det_set_offset() enforces
 *           the same range itself but returns void, so it is checked
 *           here too so that a bad value is reported.
 * gpu_undervolt_taper and gpu_overvolt_taper set the stock and OC
 * exponents independently, from 1.0 to 3.0 in 0.1 steps.
 * Other GPU parameters use mV / MHz via gpufreq_set_{volt,overvolt,freq,vsram}_offset() in
 *           mtk_gpufreq_core.c. Those queue the value until the gpufreq
 *           probe has built the OPP table. Without the core patch, drop
 *           the LOOP_GPUFREQ_SETTERS define and the params are accepted
 *           and ignored.
 *
 * Applied values are readable in
 * /sys/module/loop_cmdline_offset/parameters/.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_MTK_PTPOD)
#include "mtk_eem.h"
/* defined and exported in eem_v2/mt6768/mtk_eem.c, not in the header */
extern void eem_det_set_offset(int det_id, int offset);
#endif

/* provided by mtk_gpufreq_core.c (gpufreq-boot-offset-setters.patch) */
#define LOOP_GPUFREQ_SETTERS
#ifdef LOOP_GPUFREQ_SETTERS
extern int gpufreq_set_volt_offset(int mv);
extern int gpufreq_set_overvolt_offset(int mv);
extern int gpufreq_set_freq_offset(int mhz);
extern int gpufreq_set_vsram_offset(int mv);
extern const struct kernel_param_ops gpufreq_taper_ops;
extern int gpufreq_undervolt_taper;
extern int gpufreq_overvolt_taper;
module_param_cb(gpu_undervolt_taper, &gpufreq_taper_ops,
		&gpufreq_undervolt_taper, 0444);
module_param_cb(gpu_overvolt_taper, &gpufreq_taper_ops,
		&gpufreq_overvolt_taper, 0444);
#endif

#undef pr_fmt
#define pr_fmt(fmt) "loop_offset: " fmt

#define LOOP_EEM_MIN_STEPS	(-32)	/* matches eem_det_set_offset() */
#define LOOP_GPU_VOLT_MIN_MV	(-150)	/* matches GPU_VOLT_OFFSET_MIN_MV */
#define LOOP_GPU_VOLT_MAX_MV	(50)	/* matches GPU_VOLT_OFFSET_MAX_MV */

typedef int (*loop_apply_fn)(int value);

struct loop_param {
	const char *name;
	loop_apply_fn apply;
	int min, max;
	int value;
	bool pending;
};

static int loop_param_set(const char *val, const struct kernel_param *kp)
{
	struct loop_param *p = kp->arg;
	int v, ret;

	ret = kstrtoint(val, 0, &v);
	if (ret)
		return ret;

	if (v < p->min || v > p->max) {
		pr_err("%s=%d rejected, allowed [%d, %d]\n",
		       kp->name, v, p->min, p->max);
		return -EINVAL;
	}

	p->value = v;
	p->pending = true;
	pr_info("%s=%d queued\n", kp->name, v);
	return 0;
}

static int loop_param_get(char *buf, const struct kernel_param *kp)
{
	struct loop_param *p = kp->arg;

	return scnprintf(buf, PAGE_SIZE, "%d\n", p->value);
}

static const struct kernel_param_ops loop_param_ops = {
	.set = loop_param_set,
	.get = loop_param_get,
};

#define LOOP_PARAM(_name, _apply, _min, _max)				\
	static struct loop_param loop_##_name = {			\
		.name = #_name,						\
		.apply = (_apply),					\
		.min = (_min),						\
		.max = (_max),						\
	};								\
	module_param_cb(_name, &loop_param_ops, &loop_##_name, 0444)

#ifdef LOOP_GPUFREQ_SETTERS
LOOP_PARAM(gpu_undervolt_mv, gpufreq_set_volt_offset,
	   LOOP_GPU_VOLT_MIN_MV, LOOP_GPU_VOLT_MAX_MV);
LOOP_PARAM(gpu_overvolt_mv, gpufreq_set_overvolt_offset,
	   LOOP_GPU_VOLT_MIN_MV, LOOP_GPU_VOLT_MAX_MV);
LOOP_PARAM(gpu_freq_mhz, gpufreq_set_freq_offset, INT_MIN, INT_MAX);
/* range is enforced by the core (VSRAM_OFFSET_MIN_MV / _MAX_MV) */
LOOP_PARAM(gpu_vsram_mv, gpufreq_set_vsram_offset, INT_MIN, INT_MAX);
#else
/* accepted so a cmdline written by anykernel.sh does not trip on them */
static int loop_apply_nop(int value)
{
	return 0;
}

LOOP_PARAM(gpu_undervolt_mv, loop_apply_nop,
	   LOOP_GPU_VOLT_MIN_MV, LOOP_GPU_VOLT_MAX_MV);
LOOP_PARAM(gpu_overvolt_mv, loop_apply_nop,
	   LOOP_GPU_VOLT_MIN_MV, LOOP_GPU_VOLT_MAX_MV);
LOOP_PARAM(gpu_freq_mhz, loop_apply_nop, INT_MIN, INT_MAX);
LOOP_PARAM(gpu_vsram_mv, loop_apply_nop, INT_MIN, INT_MAX);
#endif

#if IS_ENABLED(CONFIG_MTK_PTPOD)
/* eem_det_set_offset() takes the detector id and returns void */
#define LOOP_EEM_PARAM(_name, _id)					\
	static int loop_apply_##_name(int value)			\
	{								\
		eem_det_set_offset(_id, value);				\
		return 0;						\
	}								\
	LOOP_PARAM(_name, loop_apply_##_name, LOOP_EEM_MIN_STEPS, 0)

LOOP_EEM_PARAM(eem_l, EEM_DET_L);
LOOP_EEM_PARAM(eem_b, EEM_DET_B);
LOOP_EEM_PARAM(eem_cci, EEM_DET_CCI);
#endif

static struct loop_param *const loop_params[] = {
	&loop_gpu_undervolt_mv,
	&loop_gpu_overvolt_mv,
	&loop_gpu_freq_mhz,
	&loop_gpu_vsram_mv,
#if IS_ENABLED(CONFIG_MTK_PTPOD)
	&loop_eem_l,
	&loop_eem_b,
	&loop_eem_cci,
#endif
};

/* runs after eem_init() (late_initcall) and the gpufreq platform probe */
static int __init loop_cmdline_offset_apply(void)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(loop_params); i++) {
		struct loop_param *p = loop_params[i];

		if (!p->pending)
			continue;

		ret = p->apply(p->value);
		if (ret)
			pr_err("%s=%d apply failed (%d)\n",
			       p->name, p->value, ret);
		else
			pr_info("%s=%d applied\n", p->name, p->value);
		p->pending = false;
	}

	return 0;
}
late_initcall_sync(loop_cmdline_offset_apply);

MODULE_DESCRIPTION("Boot-time EEM/GPU offsets from the kernel command line");
MODULE_LICENSE("GPL");
