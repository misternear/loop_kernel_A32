// SPDX-License-Identifier: GPL-2.0
/*
 * Boot-time EEM / CPU VSRAM / GPU voltage and frequency offsets from the kernel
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
 *   loop_cmdline_offset.cpu_vsram_b_offset=0 loop_cmdline_offset.cpu_vsram_l_offset=0
 *   loop_cmdline_offset.gpu_undervolt_mv=-30 loop_cmdline_offset.gpu_freq_mhz=0
 *   loop_cmdline_offset.gpu_undervolt_taper=1.6
 *   loop_cmdline_offset.gpu_overvolt_mv=0 loop_cmdline_offset.gpu_overvolt_taper=2.0
 *   loop_cmdline_offset.gpu_vsram_mv=-10
 *
 * eem_*   : PMIC steps (6.25 mV), -32..0. eem_det_set_offset() enforces
 *           the same range itself but returns void, so it is checked
 *           here too so that a bad value is reported.
 * CPU VSRAM offsets use 6.25 mV steps from 0 to -50 mV. Both are also
 * writable at runtime. Little and CCI share the same tracking register.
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
#include <linux/string.h>

#if IS_ENABLED(CONFIG_MTK_PMIC_CHIP_MT6358) && IS_ENABLED(CONFIG_MTK_PMIC_COMMON)
#include <mt-plat/upmu_common.h>
#endif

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

#if IS_ENABLED(CONFIG_MTK_PMIC_CHIP_MT6358) && IS_ENABLED(CONFIG_MTK_PMIC_COMMON)
/*
 * SSPM controls VPROC. Leave DVFS sequencing, sleep and the voltage bounds
 * to the PMIC. On A32 the active tracking margin is 16 x 6.25 mV.
 * The array index is the number of steps removed from that stock margin.
 */
#define VSRAM_STOCK_STEPS	16
#define VSRAM_OFFSET_MASK	PMIC_RG_LDO_VSRAM_PROC11_VOSEL_OFFSET_MASK
#define VSRAM_OFFSET_SHIFT	PMIC_RG_LDO_VSRAM_PROC11_VOSEL_OFFSET_SHIFT

static const char * const vsram_mv[] = {
	"0", "-6.25", "-12.5", "-18.75", "-25",
	"-31.25", "-37.5", "-43.75", "-50",
};

struct vsram_rail {
	const char *name;
	unsigned int control, offset, bounds;
	int boot_steps;
};

static struct vsram_rail vsram_big = {
	.name = "Big",
	.boot_steps = -1,
	.control = MT6358_LDO_VSRAM_PROC11_TRACKING_CON0,
	.offset = MT6358_LDO_VSRAM_PROC11_TRACKING_CON1,
	.bounds = MT6358_LDO_VSRAM_PROC11_TRACKING_CON2,
};

static struct vsram_rail vsram_little = {
	.name = "Little/CCI",
	.boot_steps = -1,
	.control = MT6358_LDO_VSRAM_PROC12_TRACKING_CON0,
	.offset = MT6358_LDO_VSRAM_PROC12_TRACKING_CON1,
	.bounds = MT6358_LDO_VSRAM_PROC12_TRACKING_CON2,
};

static bool vsram_ready;

static int vsram_read_steps(const struct vsram_rail *rail)
{
	unsigned int control, bounds, offset;
	int steps;

	if (pmic_read_interface(rail->control, &control, 0x7, 0) ||
	    pmic_read_interface(rail->bounds, &bounds, 0x7f7f, 0) ||
	    pmic_read_interface(rail->offset, &offset, 0x7f7f, 0))
		return -EIO;

	/*
	 * Active tracking only, zero delta, 850..1118.75 mV bounds.
	 * Selectors start at 500 mV, so the low/high codes are 56/99.
	 */
	if (control != 0x6 || bounds != ((99 << 8) | 56) || (offset & 0x7f))
		return -EOPNOTSUPP;

	steps = VSRAM_STOCK_STEPS - (int)(offset >> VSRAM_OFFSET_SHIFT);
	if (steps < 0 || steps >= ARRAY_SIZE(vsram_mv))
		return -ERANGE;
	return steps;
}

static int vsram_write_steps(const struct vsram_rail *rail, int steps)
{
	if (pmic_config_interface(rail->offset, VSRAM_STOCK_STEPS - steps,
				  VSRAM_OFFSET_MASK, VSRAM_OFFSET_SHIFT))
		return -EIO;
	return vsram_read_steps(rail) == steps ? 0 : -EIO;
}

/* The module parameter lock serializes both boot and runtime changes. */
static int vsram_apply(const struct vsram_rail *rail, int steps)
{
	int old = vsram_read_steps(rail);

	if (old < 0)
		return old;
	if (old == steps)
		return 0;

	/* Never stack a cut on an unknown bootloader setting. */
	if (!vsram_ready && old && steps)
		return -EOPNOTSUPP;

	if (vsram_write_steps(rail, steps)) {
		if (vsram_write_steps(rail, old))
			pr_err("%s VSRAM rollback failed\n", rail->name);
		return -EIO;
	}
	pr_info("%s VSRAM offset %s mV\n", rail->name, vsram_mv[steps]);
	return 0;
}

static int vsram_set(const char *val, const struct kernel_param *kp)
{
	struct vsram_rail *rail = kp->arg;
	int steps = sysfs_match_string(vsram_mv, val);

	if (steps < 0)
		return -EINVAL;
	if (vsram_ready)
		return vsram_apply(rail, steps);

	rail->boot_steps = steps;
	return 0;
}

static int vsram_get(char *buf, const struct kernel_param *kp)
{
	int steps;

	if (!vsram_ready)
		return -EAGAIN;
	steps = vsram_read_steps(kp->arg);
	if (steps < 0)
		return steps;
	return scnprintf(buf, PAGE_SIZE, "%s\n", vsram_mv[steps]);
}

static const struct kernel_param_ops vsram_ops = {
	.set = vsram_set,
	.get = vsram_get,
};

module_param_cb(cpu_vsram_b_offset, &vsram_ops, &vsram_big, 0644);
module_param_cb(cpu_vsram_l_offset, &vsram_ops, &vsram_little, 0644);

static void __init vsram_init(void)
{
	struct vsram_rail *rails[] = { &vsram_big, &vsram_little };
	int i, ret;

	kernel_param_lock(THIS_MODULE);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		struct vsram_rail *rail = rails[i];

		if (rail->boot_steps < 0)
			continue;
		ret = vsram_apply(rail, rail->boot_steps);
		if (ret)
			pr_err("%s VSRAM offset rejected (%d)\n", rail->name, ret);
	}
	vsram_ready = true;
	kernel_param_unlock(THIS_MODULE);
}
#else
static inline void vsram_init(void) {}
#endif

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

	vsram_init();
	return 0;
}
late_initcall_sync(loop_cmdline_offset_apply);

MODULE_DESCRIPTION("EEM, CPU VSRAM and GPU offsets");
MODULE_LICENSE("GPL");
