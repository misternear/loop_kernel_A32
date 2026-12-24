/* SPDX-License-Identifier: GPL-2.0 */
/*
 * One explicitly authorized sector on the qualified A32 SDSC only.
 * Separate from RO data path. No DMA, retries, writes to protection
 * registers, writes outside the configured test sector, or blockdev writes.
 */
#define WP_CSD0 0x00260032U
#define WP_CSD1 0x5f5a83aeU
#define WP_CSD2 0xfefbcfffU
#define WP_CSD3 0x928040dfU
#define WP_SCR0 0x02258000U
#define WP_SCR1 0U
#define WP_CAPACITY 3862528U
#define WP_GROUP_SECTORS 8192U
#define WP_ALIEN (PILOT_ALIEN | MSDC_INT_ACMDRDY | MSDC_INT_DMAQ_EMPTY | \
		  MSDC_INT_DXFER_DONE | MSDC_INT_ACMD19_DONE | \
		  MSDC_INT_GEAR_OUT_BOUND | MSDC_INT_ACMD53_DONE | \
		  MSDC_INT_ACMD53_FAIL)
#define WP_TIMEOUT_MS 1000U
#define WP_DAT0 BIT(16)

/* Never reset on probe/remove; a new build/boot is needed for another arm. */
static bool a32_pio_write_issued;
static bool a32_pio_clk_failed, a32_pio_clk_irq_off;
static bool a32_pio_pm_managed_latched;

/* Platform host lifetime, not card lifetime. A bound pilot can be
 * suspended before its first I/O or detached while IRQ is held. Never
 * dereference a raw card pointer in a runtime PM callback.
 */
static bool a32_write_pm_managed(struct msdc_host *host)
{
	return a32_pio_slot(host) &&
		(READ_ONCE(a32_pio_pm_managed_latched) ||
		 READ_ONCE(a32_pio_used) || READ_ONCE(a32_pio_clk_irq_off) ||
		 READ_ONCE(a32_pio_clk_failed) ||
		 mmc_a32_pilot_host_selected(host->mmc));
}

static void a32_write_latch_selected(struct msdc_host *host)
{
	if (a32_pio_slot(host))
		WRITE_ONCE(a32_pio_pm_managed_latched, true);
}

/* Core calls at selected disk bind, before published I/O can start.
 * Retain the latch across card unbind/rebind until platform teardown.
 */
void msdc_mq_pio_note_selected(struct mmc_host *mmc)
{
	if (mmc && mmc->ops == &mt_msdc_ops)
		a32_write_latch_selected(mmc_priv(mmc));
}

/* Consulted by legacy host callbacks when the managed slot is unpowered.
 * This never gates an unrelated controller or a default-off build.
 */
static bool a32_write_pm_blocked(struct msdc_host *host)
{
	return a32_write_pm_managed(host) &&
		(READ_ONCE(a32_pio_clk_failed) || READ_ONCE(a32_pio_pm_off));
}

/* Under a32_pio_lock, parent runtime-PM is serialized. Hold the dedicated
 * IRQ while clocks are off; finish any handler BEFORE gating clocks.
 * A failed resume keeps it held. Only proven powered resume releases it.
 */
static void a32_write_hold_irq(struct msdc_host *host)
{
	if (!a32_pio_clk_irq_off) {
		disable_irq(host->irq);
		a32_pio_clk_irq_off = true;
	}
}

static void a32_write_release_irq(struct msdc_host *host)
{
	if (a32_pio_clk_irq_off) {
		a32_pio_clk_irq_off = false;
		enable_irq(host->irq);
	}
}

/*
 * SDA Physical Layer v7.10 §4.3.4: even max write length 1k/2k
 * with partial disabled supports 512-byte aligned writes.
 * CSD v1.0: WP group=(127+1)*(31+1)*1024 = 4 MiB.
 * The exact SD3.0 SCR does not support SD6 optional enabled-cache mode;
 * don't assume the eMMC-only mmc_flush_cache() flushes SD.
 */
static int a32_write_geometry(struct mmc_card *card, u32 sector,
			      u32 *arg, u32 *group)
{
	if (mmc_card_blockaddr(card) || mmc_card_readonly(card) ||
	    card->raw_csd[0] != WP_CSD0 || card->raw_csd[1] != WP_CSD1 ||
	    card->raw_csd[2] != WP_CSD2 || card->raw_csd[3] != WP_CSD3 ||
	    card->raw_scr[0] != WP_SCR0 || card->raw_scr[1] != WP_SCR1 ||
	    (card->raw_csd[3] & (BIT(13) | BIT(12))) ||
	    !(card->csd.cmdclass & CCC_BLOCK_WRITE) ||
	    !(card->csd.cmdclass & CCC_WRITE_PROT) ||
	    card->csd.read_blkbits != 10 || card->csd.write_blkbits != 10 ||
	    card->csd.capacity != WP_CAPACITY / 2 ||
	    sector >= WP_CAPACITY || a32_pio_arg(card, sector, arg))
		return -EROFS;
	*group = (sector - sector % WP_GROUP_SECTORS) << 9;
	return 0;
}

static bool a32_write_mode(void __iomem *base)
{
	u32 cfg = readl(MSDC_CFG);

	return (cfg & (MSDC_CFG_CKSTB | MSDC_CFG_PIO)) ==
		(MSDC_CFG_CKSTB | MSDC_CFG_PIO) &&
		!(cfg & MSDC_CFG_RST) &&
		!(readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS);
}

/* Tolerate the DAT bus being busy for CMD13 only (ComboA & A145R).
 * Don't consume a stale response or foreign IRQ.
 */
static int a32_write_status(void __iomem *base, u16 rca, u32 *r1)
{
	unsigned long expires = jiffies + msecs_to_jiffies(250);
	bool ready = false;

	if (!rca || !a32_write_mode(base) || readl(SDC_STS) & SDC_STS_CMDBUSY ||
	    readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN))
		return -EIO;
	sdc_send_cmd(MMC_SEND_STATUS | BIT(7), (u32)rca << 16);
	for (;;) {
		u32 flags = readl(MSDC_INT);

		if (!a32_write_mode(base) ||
		    flags & (PILOT_ERRORS | WP_ALIEN | MSDC_INT_XFER_COMPL))
			return -EIO;
		if (flags & MSDC_INT_CMDRDY) {
			if (ready)
				return -EIO;
			*r1 = readl(SDC_RESP0);
			MSDC_WRITE32(MSDC_INT, MSDC_INT_CMDRDY);
			ready = true;
		}
		if (ready && !(readl(SDC_STS) & SDC_STS_CMDBUSY) &&
		    !(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN)))
			return 0;
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		cond_resched();
		cpu_relax();
	}
}

static bool a32_write_r1_good(u32 r1)
{
	/* Also reject unexpected R1 bits outside ordinary state/ready. */
	return !(r1 & ~(0x1e00U | R1_READY_FOR_DATA)) &&
		R1_CURRENT_STATE(r1) == R1_STATE_TRAN &&
		(r1 & R1_READY_FOR_DATA);
}

/* CMD30 (not 28/29) returns fixed 32-bit group protection map.
 * Conservatively require every reported bit zero, avoiding endianness
 * dependency and rejecting unknown/protected groups without modifying WP.
 */
static int a32_write_wp_map(void __iomem *base, u32 group)
{
	unsigned long expires = jiffies + msecs_to_jiffies(250);
	u32 seen = 0, map = 0;
	bool got = false;

	if (!a32_pio_hw_idle(base) || !a32_write_mode(base) ||
	    readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN))
		return -EIO;
	sdc_send_cmd(MMC_SEND_WRITE_PROT | BIT(7) | BIT(11) | (4U << 16),
		     group);
	for (;;) {
		u32 flags = readl(MSDC_INT);
		u32 rx = readl(MSDC_FIFOCS) & MSDC_FIFOCS_RXCNT;

		if (!a32_write_mode(base) || flags & (PILOT_ERRORS | WP_ALIEN) ||
		    (flags & MSDC_INT_CMDRDY && !a32_write_r1_good(readl(SDC_RESP0))) ||
		    rx > 4 || (got && rx))
			return -EIO;
		seen |= flags & (MSDC_INT_CMDRDY | MSDC_INT_XFER_COMPL);
		MSDC_WRITE32(MSDC_INT, flags & PILOT_STATUS);
		if (rx == 4) {
			map = readl(MSDC_RXDATA);
			got = true;
		}
		if (got && seen == (MSDC_INT_CMDRDY | MSDC_INT_XFER_COMPL) &&
		    a32_pio_hw_idle(base) &&
		    !(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN)))
			return map ? -EROFS : 0;
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		cond_resched();
		cpu_relax();
	}
}

/* Check raw physical media and immutable owner again before each data burst.
 * An already-started command may drain during normal PM_PREPARE only;
 * any actual rescan, GPIO/card event, removal, WP or owner change stops.
 */
static bool a32_write_media(struct mmc_card *card, struct msdc_host *host,
			    int cd, u32 sector, bool preissue)
{
	if (a32_pio_presence_status(card, host, cd, false) ||
	    (preissue && READ_ONCE(card->host->rescan_disable)) ||
	    mmc_card_readonly(card) || msdc_ops_get_ro(card->host) ||
	    !(preissue ? mmc_a32_write_sector_allowed(card, sector) :
			 mmc_a32_write_sector_owned(card, sector)))
		return false;
	return true;
}

#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
struct a32_cmd24_issue {
	void __iomem *regs;
	u32 arg;
};

static void a32_cmd24_issue_now(void *cookie)
{
	struct a32_cmd24_issue *cmd = cookie;
	void __iomem *base = cmd->regs;

	a32_pio_write_issued = true;
	sdc_send_cmd(MMC_WRITE_BLOCK | BIT(7) | BIT(11) | BIT(13) |
		     (PILOT_SECTOR << 16), cmd->arg);
}
#endif

/* Exactly one freshly accepted CMD24, exactly 128 little-endian u32 PIO
 * data words, never more than the empty 128-byte FIFO can accept. Don't
 * feed any payload until a fresh successful R1 response was observed.
 * XFER_COMPL is not card programming completion.
 */
static int a32_write_cmd24(void __iomem *base, struct mmc_card *card,
			  struct msdc_host *host, int cd, u32 sector,
			  u32 arg, const u32 *buf, bool *safe_reject)
{
	unsigned long expires = jiffies + msecs_to_jiffies(WP_TIMEOUT_MS);
	unsigned int words = 0, i;
	u32 checked_arg, checked_group;
	bool ready = false, done = false;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	struct a32_cmd24_issue cmd = { .regs = base, .arg = arg };
#endif

	*safe_reject = false;
	if (a32_write_geometry(card, sector, &checked_arg, &checked_group) ||
	    checked_arg != arg)
		return -ERANGE;
	if (!a32_pio_hw_idle(base) || !a32_write_mode(base) ||
	    readl(SDC_BLK_NUM) != 1 || !(readl(MSDC_PS) & WP_DAT0) ||
	    readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN) ||
	    !a32_write_media(card, host, cd, sector, true))
		return -EIO;
	if (a32_pio_write_issued)
		return -EPERM;
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
	if (!mmc_a32_write_commit(card, sector, a32_cmd24_issue_now, &cmd))
		return -ECANCELED; /* no CMD24, no latch, no data */
#else
	a32_pio_write_issued = true;
	sdc_send_cmd(MMC_WRITE_BLOCK | BIT(7) | BIT(11) | BIT(13) |
		     (PILOT_SECTOR << 16), arg);
#endif
	for (;;) {
		u32 flags = readl(MSDC_INT);
		u32 fifo = readl(MSDC_FIFOCS);
		u32 tx = (fifo & MSDC_FIFOCS_TXCNT) >> 16;

		if (!a32_write_mode(base) ||
		    flags & (PILOT_ERRORS | WP_ALIEN) ||
		    fifo & (MSDC_FIFOCS_RXCNT | MSDC_FIFOCS_CLR) ||
		    tx > MSDC_FIFO_SZ || tx > words * sizeof(*buf))
			return -EIO;
		if (flags & MSDC_INT_CMDRDY) {
			u32 r1 = readl(SDC_RESP0);

			if (ready)
				return -EIO;
			if (!a32_write_r1_good(r1)) {
				/* An explicit rejection before any data can be
				 * retired only if the controller is positively
				 * idle now, then a fresh CMD13 proves TRAN.
				 */
				MSDC_WRITE32(MSDC_INT, MSDC_INT_CMDRDY);
				*safe_reject = !words &&
					(r1 & (R1_WP_VIOLATION | R1_ILLEGAL_COMMAND |
					       R1_ADDRESS_ERROR | R1_BLOCK_LEN_ERROR |
					       BIT(31) | R1_CARD_IS_LOCKED)) &&
					a32_pio_hw_idle(base) &&
					(readl(MSDC_PS) & WP_DAT0) &&
					!(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN));
				return -EIO;
			}
			ready = true;
		}
		if (flags & MSDC_INT_XFER_COMPL) {
			if (!ready || done || words != PILOT_SECTOR / sizeof(*buf))
				return -EIO;
			done = true;
		}
		MSDC_WRITE32(MSDC_INT, flags & PILOT_STATUS);
		if (!a32_write_media(card, host, cd, sector, false))
			return -ENOMEDIUM;
		if (done && !tx && !(readl(SDC_STS) & SDC_STS_CMDBUSY) &&
		    !(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN)))
			return 0; /* Still need fresh CMD13 + DAT0 proof. */
		if (!done && ready && !tx && words < PILOT_SECTOR / sizeof(*buf)) {
			for (i = 0; i < MSDC_FIFO_SZ / sizeof(*buf); i++) {
				if (!a32_write_mode(base) ||
				    readl(MSDC_INT) & (PILOT_ERRORS | WP_ALIEN |
						       MSDC_INT_XFER_COMPL) ||
				    words >= PILOT_SECTOR / sizeof(*buf))
					return -EIO;
				MSDC_WRITE32(MSDC_TXDATA, buf[words++]);
			}
		}
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		cond_resched();
		cpu_relax();
	}
}

/*
 * SDA §4.4 notes DAT0 may remain low without a clock edge. Both
 * MTK host drivers permit CMD13 while DATBUSY (but never CMDBUSY).
 * A response error does not prove card programming ended. Only
 * positive TRAN/READY, DAT0 high and controller idle allow release.
 * On failure no retry of CMD24/reset/power-off is permitted.
 */
static int a32_write_wait_program(void __iomem *base, struct mmc_card *card,
				  struct msdc_host *host, int cd, u32 sector,
				  bool *program_retired)
{
	unsigned long expires = jiffies + msecs_to_jiffies(WP_TIMEOUT_MS);
	u32 r1;
	int ret;

	*program_retired = false;
	for (;;) {
		if (!a32_write_media(card, host, cd, sector, false))
			return -ENOMEDIUM;
		ret = a32_write_status(base, card->rca, &r1);
		if (ret)
			return ret;
		if (R1_CURRENT_STATE(r1) == R1_STATE_TRAN &&
		    (r1 & R1_READY_FOR_DATA) && (readl(MSDC_PS) & WP_DAT0) &&
		    a32_pio_hw_idle(base) &&
		    !(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN))) {
			*program_retired = true;
			return a32_write_r1_good(r1) ? 0 : -EIO;
		}
		if (r1 & ~(0x1e00U | R1_READY_FOR_DATA))
			return -EIO;
		if (R1_CURRENT_STATE(r1) != R1_STATE_PRG &&
		    R1_CURRENT_STATE(r1) != R1_STATE_TRAN)
			return -EIO;
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		usleep_range(500, 1000);
	}
}

/* The core holds the same terminal/claim used by RO dispatch; this
 * private entrypoint has no block writable or arbitrary-command API.
 */
int msdc_mq_pio_write(struct mmc_card *card, u32 sector, const void *buf,
		      bool *retired)
{
	struct mmc_host *mmc;
	struct msdc_host *host;
	void __iomem *base;
	u32 arg, group, raw, saved_nr, saved_pio, r1;
	int cd, ret = -EPERM;
	bool nonwrite_unresolved = false, program_retired = false;
	bool safe_reject = false, clean = false;

	if (!retired)
		return -EINVAL;
	*retired = true;
	if (!buf || !IS_ALIGNED((unsigned long)buf, sizeof(u32)) ||
	    !msdc_mq_pio_eligible(card) || !mmc_a32_ctx_claimed(card) ||
	    !mmc_a32_write_sector_allowed(card, sector))
		return -EPERM;
	ret = a32_write_geometry(card, sector, &arg, &group);
	if (ret)
		return ret;
	mmc = card->host;
	host = mmc_priv(mmc);
	base = host->base;
	mutex_lock(&a32_pio_lock);
	ret = -EIO;
	if (!a32_pio_used || a32_pio_clk_failed || a32_pio_pm_off ||
	    a32_pio_write_issued || !msdc_mq_pio_eligible(card) ||
	    pm_runtime_suspended(mmc_dev(mmc)) || mmc_card_suspended(card) ||
	    host->power_mode != MMC_POWER_ON || !host->sclk ||
	    host->need_tune || host->tuning_in_progress || mmc->need_retune ||
	    mmc->doing_retune || mmc->retune_paused)
		goto unlock;
	cd = of_get_named_gpio(mmc_dev(mmc)->of_node, "cd-gpios", 0);
	if (!gpio_is_valid(cd) ||
	    !a32_write_media(card, host, cd, sector, true))
		goto unlock;
	if (!a32_pio_sw_idle(host) ||
	    work_busy(&host->data_timeout_work.work) & WORK_BUSY_RUNNING)
		goto unlock;
	cancel_delayed_work_sync(&host->data_timeout_work);
	disable_irq(host->irq);
	if (!a32_pio_sw_idle(host) || !a32_pio_hw_idle(base) ||
	    !(readl(MSDC_PS) & WP_DAT0) ||
	    readl(MSDC_INT) & WP_ALIEN)
		goto irq_on;
	raw = readl(MSDC_INT);
	MSDC_WRITE32(MSDC_INT, raw & PILOT_STATUS);
	if (readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN))
		goto irq_on;
	saved_nr = readl(SDC_BLK_NUM);
	saved_pio = readl(MSDC_CFG) & MSDC_CFG_PIO;
	MSDC_SET_BIT32(MSDC_CFG, MSDC_CFG_PIO);
	MSDC_WRITE32(SDC_BLK_NUM, 1);
	if (!a32_write_mode(base) || !a32_pio_hw_idle(base) ||
	    readl(SDC_BLK_NUM) != 1)
		goto restore;
	nonwrite_unresolved = true;
	ret = a32_write_wp_map(base, group);
	if (ret) {
		nonwrite_unresolved = ret != -EROFS;
		goto finish;
	}
	if (!a32_write_media(card, host, cd, sector, true)) {
		nonwrite_unresolved = false;
		ret = -ENOMEDIUM;
		goto finish;
	}
	ret = a32_pio_set512(base);
	if (ret)
		goto finish;
	nonwrite_unresolved = false;
	if (!a32_write_media(card, host, cd, sector, true)) {
		ret = -ENOMEDIUM;
		goto finish;
	}
	nonwrite_unresolved = true;
	ret = a32_write_status(base, card->rca, &r1);
	if (ret)
		goto finish;
	nonwrite_unresolved = false;
	if (!a32_write_r1_good(r1) || !(readl(MSDC_PS) & WP_DAT0)) {
		ret = -EIO;
		goto finish;
	}
	ret = a32_write_cmd24(base, card, host, cd, sector, arg, buf,
			      &safe_reject);
	if (!ret)
		ret = a32_write_wait_program(base, card, host, cd, sector,
					     &program_retired);
	else if (safe_reject)
		(void)a32_write_wait_program(base, card, host, cd, sector,
					     &program_retired); /* keep original error */
finish:
	/* No speculative reset after any CMD24. On ambiguous program/host
	 * state, leave clocks/card claim/buffer and disabled IRQ owned.
	 */
	clean = a32_pio_sw_idle(host) && a32_pio_hw_idle(base) &&
		a32_write_mode(base) && (readl(MSDC_PS) & WP_DAT0) &&
		!(readl(MSDC_INT) & (PILOT_STATUS | WP_ALIEN));
	if (a32_pio_write_issued)
		clean = clean && program_retired;
	else
		clean = clean && !nonwrite_unresolved;
	/* Only failed non-programming prechecks may follow the already
	 * reviewed RO bounded controller reset path. Never reset after
	 * issuing CMD24, even if no payload was accepted.
	 */
	if (!clean && !a32_pio_write_issued &&
	    a32_pio_sw_idle(host) && !(readl(MSDC_INT) & WP_ALIEN))
		clean = a32_pio_reset(base) && (readl(MSDC_PS) & WP_DAT0);
	if (a32_pio_write_issued && ret)
		WRITE_ONCE(a32_pio_fenced, true);
	if (!clean) {
		WRITE_ONCE(a32_pio_fenced, true);
		a32_pio_unretired = true;
		*retired = false;
		if (!ret)
			ret = -EIO;
		pr_err("MQ SD write: quarantined lba=%u rc=%d cmd24=%d cfg=%08x int=%08x sts=%08x fifo=%08x dma=%08x\n",
		       sector, ret, a32_pio_write_issued, readl(MSDC_CFG),
		       readl(MSDC_INT), readl(SDC_STS), readl(MSDC_FIFOCS),
		       readl(MSDC_DMA_CFG));
		goto unlock;
	}
restore:
	MSDC_WRITE32(SDC_BLK_NUM, saved_nr);
	if (!saved_pio)
		MSDC_CLR_BIT32(MSDC_CFG, MSDC_CFG_PIO);
	if (readl(SDC_BLK_NUM) != saved_nr ||
	    (readl(MSDC_CFG) & MSDC_CFG_PIO) != saved_pio) {
		WRITE_ONCE(a32_pio_fenced, true);
		ret = -EIO;
	}
irq_on:
	enable_irq(host->irq);
unlock:
	mutex_unlock(&a32_pio_lock);
	return ret;
}

/* Selected, previously exercised pilot slot only. Clock order matches
 * legacy resume; failure unwinds only successful enables, in reverse.
 * No CPU busy-spin forever on CKSTB and no access after clocks unwind.
 */
static int a32_write_resume_clocks(struct msdc_host *host)
{
	struct clk *clks[] = { host->new_rx_clk_ctl, host->src_hclk_ctl,
		host->pclk_ctl, host->axi_clk_ctl, host->ahb2axi_brg_clk_ctl,
		host->clk_ctl, host->aes_clk_ctl, host->hclk_ctl };
	void __iomem *base = host->base;
	unsigned long expires;
	unsigned int i;
	int ret;

	if (IS_ERR_OR_NULL(host->clk_ctl))
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		if (!clks[i])
			continue;
		if (IS_ERR(clks[i])) {
			ret = PTR_ERR(clks[i]);
			goto unwind;
		}
		ret = clk_prepare_enable(clks[i]);
		if (ret)
			goto unwind;
	}
	expires = jiffies + msecs_to_jiffies(20);
	while (!(readl(MSDC_CFG) & MSDC_CFG_CKSTB)) {
		if (time_after_eq(jiffies, expires)) {
			ret = -ETIMEDOUT;
			goto unwind;
		}
		usleep_range(100, 200);
	}
	return 0;
unwind:
	while (i) {
		--i;
		if (clks[i])
			clk_disable_unprepare(clks[i]);
	}
	return ret;
}
