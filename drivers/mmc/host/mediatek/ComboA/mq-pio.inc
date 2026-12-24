/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Experimental MT6768 external SD controller only. Included by sd.c so the
 * physical controller and its exact mmc_host_ops can be checked. Never give
 * a DMA engine, the legacy IRQ or a watchdog a pointer to the MQ request.
 */
#include <linux/mmc/mtk-mq-pio.h>
#include <linux/of_gpio.h>

#define PILOT_SECTOR 512U
#define PILOT_STATUS (MSDC_INT_CMDRDY | MSDC_INT_CMDTMO | MSDC_INT_RSPCRCERR | \
		      MSDC_INT_XFER_COMPL | MSDC_INT_DATTMO | MSDC_INT_DATCRCERR)
#define PILOT_ERRORS (MSDC_INT_CMDTMO | MSDC_INT_RSPCRCERR | \
		      MSDC_INT_DATTMO | MSDC_INT_DATCRCERR)
#define PILOT_ALIEN (MSDC_INT_GPDCSERR | MSDC_INT_BDCSERR | MSDC_INT_DMAPRO | \
		     MSDC_INT_AXI_RESP_ERR | MSDC_INT_CMDQ | MSDC_INT_ACMDCRCERR | \
		     MSDC_INT_ACMDTMO)
#define PILOT_BUSY (SDC_STS_SDCBUSY | SDC_STS_CMDBUSY)
#define PILOT_FIFO (MSDC_FIFOCS_RXCNT | MSDC_FIFOCS_TXCNT | MSDC_FIFOCS_CLR)

/* State belongs to unique physical msdc1, never the legacy host ABI. */
static DEFINE_MUTEX(a32_pio_lock);
static bool a32_pio_used, a32_pio_unretired, a32_pio_pm_off;
static bool a32_pio_fenced, a32_pio_removing;

static bool a32_pio_slot(struct msdc_host *host)
{
	struct resource *res;
	struct device_node *np;

	if (!host || !host->hw || !host->mmc || !mmc_dev(host->mmc) ||
	    mmc_dev(host->mmc)->bus != &platform_bus_type || host->id != 1 ||
	    host->hw->host_function != MSDC_SD || host->irq <= 0 ||
	    host->hw->flags & (MSDC_SDIO_IRQ | MSDC_EXT_SDIO_IRQ))
		return false;
	np = mmc_dev(host->mmc)->of_node;
	res = platform_get_resource(to_platform_device(mmc_dev(host->mmc)),
				    IORESOURCE_MEM, 0);
	return res && res->start == 0x11240000 && resource_size(res) >= 0x1000 &&
		of_device_is_compatible(np, "mediatek,msdc") &&
		of_property_read_bool(np, "no-mmc") &&
		of_property_read_bool(np, "no-sdio");
}

/*
 * sd.c decodes csd.capacity in native read blocks. CMD17 takes sectors
 * for SDHC/SDXC, bytes for SDSC. Refuse inconsistent parsed CSD/state
 * or a card whose final complete sector cannot be represented.
 */
static int a32_pio_arg(struct mmc_card *card, u32 sector, u32 *arg)
{
	unsigned int bits = card->csd.read_blkbits;
	u32 structure = card->raw_csd[0] >> 30;
	bool block = !!mmc_card_blockaddr(card);
	u64 sectors, limit;

	if (!card->csd.capacity || bits < 9 || bits > 11 ||
	    (block && (structure != 1 || bits != 9)) ||
	    (!block && (structure != 0 || (bits > 9 && !card->csd.read_partial))))
		return -EINVAL;
	sectors = (u64)card->csd.capacity << (bits - 9);
	limit = block ? (u64)U32_MAX + 1 : ((u64)U32_MAX >> 9) + 1;
	if (sectors > limit || sector >= sectors)
		return -ERANGE;
	*arg = block ? sector : (u32)((u64)sector << 9);
	return 0;
}

/* Pure identity/admission check, no MMIO, GPIO access or host claim. */
bool msdc_mq_pio_eligible(struct mmc_card *card)
{
	struct mmc_host *mmc;
	struct msdc_host *host;
	u32 arg;

	if (!card || !(mmc = card->host) || mmc->ops != &mt_msdc_ops ||
	    !mmc_card_sd(card) || a32_pio_arg(card, 0, &arg) ||
	    mmc_card_removed(card) || mmc_card_cmdq(card) ||
	    mmc->caps & MMC_CAP_NONREMOVABLE ||
	    mmc->caps2 & (MMC_CAP2_CQE | MMC_CAP2_CQE_DCMD | MMC_CAP2_CRYPTO))
		return false;
	host = mmc_priv(mmc);
	return a32_pio_slot(host) && host->mmc == mmc &&
		!READ_ONCE(a32_pio_removing) &&
		!READ_ONCE(a32_pio_fenced);
}

static bool a32_pio_sw_idle(struct msdc_host *host)
{
	return !READ_ONCE(host->cmd) && !READ_ONCE(host->data) &&
		!READ_ONCE(host->mrq) && !READ_ONCE(host->mmc->ongoing_mrq) &&
		!READ_ONCE(host->dma_xfer) && !atomic_read(&host->dma_status);
}

static bool a32_pio_hw_idle(void __iomem *base)
{
	u32 cfg = readl(MSDC_CFG);

	return cfg & MSDC_CFG_CKSTB && !(cfg & MSDC_CFG_RST) &&
		!(readl(SDC_STS) & PILOT_BUSY) &&
		!(readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS) &&
		!(readl(MSDC_FIFOCS) & PILOT_FIFO);
}

/* SDSC transaction state can be lost on a card reset/resume. Explicitly
 * select 512 bytes every time. CMD16 is R1, command-only (no payload,
 * erase, write or retry); no CMD17 unless TRAN/ready and controller idle.
 */
static int a32_pio_set512(void __iomem *base)
{
	const unsigned long expires = jiffies + msecs_to_jiffies(250);
	bool ready = false;

	sdc_send_cmd(MMC_SET_BLOCKLEN | BIT(7), PILOT_SECTOR);
	for (;;) {
		u32 sts = readl(MSDC_INT);

		if (sts & (PILOT_ERRORS | PILOT_ALIEN | MSDC_INT_XFER_COMPL) ||
		    !(readl(MSDC_CFG) & MSDC_CFG_PIO) ||
		    (readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS))
			return -EIO;
		if (sts & MSDC_INT_CMDRDY) {
			u32 r1 = readl(SDC_RESP0);

			if (R1_STATUS(r1) || !(r1 & R1_READY_FOR_DATA) ||
			    R1_CURRENT_STATE(r1) != R1_STATE_TRAN)
				return -EIO;
			MSDC_WRITE32(MSDC_INT, MSDC_INT_CMDRDY);
			ready = true;
		}
		if (ready && a32_pio_hw_idle(base) &&
		    !(readl(MSDC_INT) & (PILOT_STATUS | PILOT_ALIEN)))
			return 0;
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		cond_resched();
		cpu_relax();
	}
}

/*
 * Synchronously consume exactly one sector through the FIFO. The only
 * command this function can issue is CMD17 (R1, single block, READ; no
 * STOP, autocmd, retry, DMA or SG). Keep sampling both status and FIFO:
 * XFER_COMPL can precede the last FIFO read. Error bits always win.
 */
static int a32_pio_cmd17(void __iomem *base, u32 arg, u32 *buf)
{
	const u32 cmd = MMC_READ_SINGLE_BLOCK | BIT(7) | BIT(11) |
			(PILOT_SECTOR << 16);
	const unsigned long expires = jiffies + msecs_to_jiffies(250);
	unsigned int bytes = 0;
	u32 seen = 0;

	sdc_send_cmd(cmd, arg);
	for (;;) {
		u32 sts = readl(MSDC_INT);
		u32 rx = readl(MSDC_FIFOCS) & MSDC_FIFOCS_RXCNT;

		if (sts & (PILOT_ERRORS | PILOT_ALIEN))
			return -EIO;
		if (!(readl(MSDC_CFG) & MSDC_CFG_PIO) ||
		    (readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS))
			return -EIO;
		if ((sts & MSDC_INT_CMDRDY) && R1_STATUS(readl(SDC_RESP0)))
			return -EIO;
		seen |= sts & (MSDC_INT_CMDRDY | MSDC_INT_XFER_COMPL);
		if (sts & PILOT_STATUS)
			MSDC_WRITE32(MSDC_INT, sts & PILOT_STATUS);
		if (rx > MSDC_FIFO_SZ || rx > PILOT_SECTOR - bytes)
			return -EIO;
		while (rx >= sizeof(*buf)) {
			*buf++ = readl(MSDC_RXDATA);
			bytes += sizeof(*buf);
			rx -= sizeof(*buf);
		}
		if (bytes == PILOT_SECTOR &&
		    seen == (MSDC_INT_CMDRDY | MSDC_INT_XFER_COMPL) &&
		    a32_pio_hw_idle(base) &&
		    !(readl(MSDC_INT) & (PILOT_ERRORS | PILOT_ALIEN)))
			return 0;
		if (time_after_eq(jiffies, expires))
			return -ETIMEDOUT;
		cond_resched();
		cpu_relax();
	}
}

/*
 * Bound recovery to msdc1 and only an established idle DMA + PIO session.
 * Unlike msdc_reset_hw, do NOT report successful retirement after timeout
 * or clear interrupts belonging to somebody else. A reset can lose tuning
 * and card state: the pilot stays fenced even when reset succeeds.
 */
static bool a32_pio_reset(void __iomem *base)
{
	u32 i;

	if (!(readl(MSDC_CFG) & MSDC_CFG_PIO) ||
	    (readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS))
		return false;
	MSDC_SET_BIT32(MSDC_CFG, MSDC_CFG_RST);
	for (i = 0; i < 1000 && (readl(MSDC_CFG) & MSDC_CFG_RST); i++)
		udelay(1);
	if ((readl(MSDC_CFG) & MSDC_CFG_RST) ||
	    (readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS))
		return false;
	MSDC_SET_BIT32(MSDC_FIFOCS, MSDC_FIFOCS_CLR);
	for (i = 0; i < 1000 && (readl(MSDC_FIFOCS) & MSDC_FIFOCS_CLR); i++)
		udelay(1);
	MSDC_WRITE32(MSDC_INT, readl(MSDC_INT) & PILOT_STATUS);
	for (i = 0; i < 10000; i++) {
		if ((readl(MSDC_DMA_CFG) & MSDC_DMA_CFG_STS) ||
		    (readl(MSDC_INT) & PILOT_ALIEN))
			return false;
		if (a32_pio_hw_idle(base) && !(readl(MSDC_INT) & PILOT_STATUS))
			return true;
		udelay(1);
	}
	return false;
}

/*
 * PM_POST_SUSPEND sets detect_change even for a still present card.
 * That rescan needs the normal host claim, so fail preissue without
 * holding a claim and waiting for it. A GPIO event, actual detach or
 * bad-card state is different and must not be retried as resume work.
 */
static int a32_pio_presence_status(struct mmc_card *card,
				  struct msdc_host *host, int cd,
				  bool preissue)
{
	if (gpio_get_value_cansleep(cd) != host->hw->cd_level ||
	    mmc_card_removed(card) ||
	    READ_ONCE(card->host->card) != card ||
	    READ_ONCE(host->block_bad_card) ||
	    READ_ONCE(card->host->trigger_card_event))
		return -ENOMEDIUM;
	/* Even the next sector of an accepted page can drain during an
	 * ordinary PM_PREPARE. The queue and both PM pins remain owned.
	 * Stop, actual scan pending and card events are not drain permission.
	 */
	if (READ_ONCE(card->host->detect_change))
		return -EAGAIN;
	if (preissue && READ_ONCE(card->host->rescan_disable)) {
		if (!mmc_a32_pilot_prepare_drain(card))
			return -EAGAIN;
		pr_info_once("MQ PIO: accepted RO page draining in PM_PREPARE\n");
	}
	return 0;
}

/* Distinguish losing the medium before issue, between two fully retired
 * commands, and a genuinely unfinished command. Only the last needs reset.
 */
static int a32_pio_transfer(void __iomem *base, struct mmc_card *card,
			    struct msdc_host *host, int cd, u32 arg, u32 *buf,
			    bool *issued, bool *unresolved)
{
	int ret;

	*issued = false;
	*unresolved = false;
	ret = a32_pio_presence_status(card, host, cd, true);
	if (ret)
		return ret; /* Only this preissue result may be retried. */
	if (!mmc_card_blockaddr(card)) {
		*issued = *unresolved = true;
		ret = a32_pio_set512(base);
		if (ret)
			return ret;
		*unresolved = false;
	}
	ret = a32_pio_presence_status(card, host, cd, !*issued);
	if (ret)
		/* CMD16, if issued, has already succeeded. Never replay. */
		return *issued && ret == -EAGAIN ? -ESTALE : ret;
	*issued = *unresolved = true;
	ret = a32_pio_cmd17(base, arg, buf);
	if (ret)
		return ret;
	*unresolved = false;
	ret = a32_pio_presence_status(card, host, cd, false);
	/* A successful transfer may not be published while a rescan is
	 * pending. ESTALE is deliberately distinct from preissue EAGAIN.
	 */
	return ret == -EAGAIN ? -ESTALE : ret;
}

static int a32_pio_final_error(int ret, bool clean)
{
	/* A later reset may recover ownership, but cannot turn an
	 * uncertain hardware completion into an ordinary rescan result.
	 */
	if (!clean && (!ret || ret == -ESTALE || ret == -EAGAIN))
		return -EIO;
	return ret;
}

int msdc_mq_pio_read(struct mmc_card *card, u32 sector, void *buf,
		     bool *retired)
{
	struct msdc_host *host;
	struct mmc_host *mmc;
	void __iomem *base;
	u32 saved_nr, saved_pio, raw, arg;
	int cd, ret = -ENODEV;
	const char *stage = "state";
	bool clean, issued = false, unresolved = false;

	if (!retired)
		return -EINVAL;
	*retired = true; /* no HW op before the issue below */
	if (!buf || !IS_ALIGNED((unsigned long)buf, sizeof(u32)))
		return -EINVAL;
	if (!msdc_mq_pio_eligible(card) || a32_pio_arg(card, sector, &arg))
		return -ENODEV;
	mmc = card->host;
	host = mmc_priv(mmc);
	base = host->base;
	if (!mmc_a32_ctx_claimed(card))
		return -EPERM;

	mutex_lock(&a32_pio_lock);
	if (!msdc_mq_pio_eligible(card) || a32_pio_pm_off ||
	    pm_runtime_suspended(mmc_dev(mmc)) ||
	    READ_ONCE(mmc->card) != card || READ_ONCE(host->block_bad_card) ||
	    mmc_card_suspended(card) ||
	    host->power_mode != MMC_POWER_ON || !host->sclk ||
	    host->need_tune || host->tuning_in_progress || mmc->need_retune ||
	    mmc->doing_retune || mmc->retune_paused)
		goto unlock;
	/* Do not trust ComboA's global cd_gpio (another probe can replace it). */
	stage = "presence";
	cd = of_get_named_gpio(mmc_dev(mmc)->of_node, "cd-gpios", 0);
	if (!gpio_is_valid(cd))
		goto unlock;
	ret = a32_pio_presence_status(card, host, cd, true);
	if (ret)
		goto unlock;
	stage = "legacy-owner";
	/* No synchronous cancellation while a legacy owner is executing.
	 * Once idle under our exclusive claim no one can schedule a new DMA
	 * watchdog; a pending stale job is cancelled with interrupts live.
	 */
	if (!a32_pio_sw_idle(host) ||
	    work_busy(&host->data_timeout_work.work) & WORK_BUSY_RUNNING) {
		ret = -EBUSY;
		goto unlock;
	}
	cancel_delayed_work_sync(&host->data_timeout_work);
	disable_irq(host->irq); /* dedicated, drains handler; no spinlock held */
	stage = "controller-idle";
	if (!a32_pio_sw_idle(host) || !a32_pio_hw_idle(base)) {
		ret = -EBUSY;
		goto irq_on;
	}
	stage = "stale-status";
	raw = readl(MSDC_INT);
	if (raw & PILOT_ALIEN) {
		ret = -EIO;
		goto irq_on;
	}
	MSDC_WRITE32(MSDC_INT, raw & PILOT_STATUS);
	/* A level or stale completion that did not clear is not ours. */
	if (readl(MSDC_INT) & (PILOT_STATUS | PILOT_ALIEN)) {
		ret = -EIO;
		goto irq_on;
	}
	stage = "pio-config";
	saved_nr = readl(SDC_BLK_NUM);
	saved_pio = readl(MSDC_CFG) & MSDC_CFG_PIO;
	MSDC_SET_BIT32(MSDC_CFG, MSDC_CFG_PIO);
	MSDC_WRITE32(SDC_BLK_NUM, 1);
	if (!(readl(MSDC_CFG) & MSDC_CFG_PIO) || readl(SDC_BLK_NUM) != 1 ||
	    !a32_pio_hw_idle(base)) {
		ret = -EIO;
		goto restore;
	}
	stage = "transfer";
	ret = a32_pio_transfer(base, card, host, cd, arg, buf, &issued,
			       &unresolved);
	if (!issued) {
		if (ret == -EAGAIN)
			ret = a32_pio_final_error(ret, a32_pio_sw_idle(host) &&
				a32_pio_hw_idle(base) &&
				(readl(MSDC_CFG) & MSDC_CFG_PIO) &&
				!(readl(MSDC_INT) & (PILOT_STATUS | PILOT_ALIEN)));
		goto restore;
	}
	a32_pio_used = true;
	clean = !unresolved && a32_pio_sw_idle(host) && a32_pio_hw_idle(base) &&
		(readl(MSDC_CFG) & MSDC_CFG_PIO) &&
		!(readl(MSDC_INT) & (PILOT_STATUS | PILOT_ALIEN));
	if (ret || !clean) {
		/* Capture first failure before recovery clears physical status. */
		pr_warn_ratelimited("MQ PIO transfer lba=%u rc=%d pending=%d cfg=%08x int=%08x sts=%08x fifo=%08x dma=%08x resp=%08x\n",
				    sector, ret, unresolved, readl(MSDC_CFG),
				    readl(MSDC_INT), readl(SDC_STS), readl(MSDC_FIFOCS),
				    readl(MSDC_DMA_CFG), readl(SDC_RESP0));
		/* No reuse of the medium after a hardware/protocol failure.
		 * Don't reset a DMA owner or an unexpected foreign status.
		 */
		ret = a32_pio_final_error(ret, clean);
		if (!clean && a32_pio_sw_idle(host) &&
		    !(readl(MSDC_INT) & PILOT_ALIEN))
			clean = a32_pio_reset(base);
	}
	/* The queue fences this card instance on error. Keep the host
	 * fenced across reinsertions only if retirement is indeterminate.
	 */
	if (!clean)
		WRITE_ONCE(a32_pio_fenced, true);
	a32_pio_unretired = !clean;
	*retired = clean;
	if (!clean)
		goto irq_on; /* leave PIO set; no potentially unsafe restoration */
restore:
	MSDC_WRITE32(SDC_BLK_NUM, saved_nr);
	if (!saved_pio)
		MSDC_CLR_BIT32(MSDC_CFG, MSDC_CFG_PIO);
	if (readl(SDC_BLK_NUM) != saved_nr ||
	    (readl(MSDC_CFG) & MSDC_CFG_PIO) != saved_pio) {
		WRITE_ONCE(a32_pio_fenced, true);
		stage = "restore";
		ret = -EIO;
	}
irq_on:
	if (ret && ret != -EAGAIN && !issued)
		pr_warn_ratelimited("MQ PIO preissue stage=%s lba=%u rc=%d cfg=%08x int=%08x sts=%08x fifo=%08x dma=%08x\n",
				    stage, sector, ret, readl(MSDC_CFG),
				    readl(MSDC_INT), readl(SDC_STS),
				    readl(MSDC_FIFOCS), readl(MSDC_DMA_CFG));
	enable_irq(host->irq);
unlock:
	if (ret)
		pr_warn_ratelimited("MQ PIO stage=%s lba=%u rc=%d issued=%d retired=%d detect=%d event=%d scan_off=%d removed=%d suspended=%d pm_off=%d power=%u sclk=%u need_tune=%u retune=%u/%u/%u\n",
				    stage, sector, ret, issued, *retired,
				    READ_ONCE(mmc->detect_change),
				    READ_ONCE(mmc->trigger_card_event),
				    READ_ONCE(mmc->rescan_disable),
				    !!mmc_card_removed(card), !!mmc_card_suspended(card),
				    a32_pio_pm_off, host->power_mode, host->sclk,
				    host->need_tune, mmc->need_retune, mmc->doing_retune,
				    mmc->retune_paused);
	mutex_unlock(&a32_pio_lock);
	return ret;
}
