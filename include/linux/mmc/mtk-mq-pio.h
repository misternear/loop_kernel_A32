/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_MMC_MTK_MQ_PIO_H
#define _LINUX_MMC_MTK_MQ_PIO_H
#include <linux/types.h>
struct mmc_card;
struct mmc_host;
#ifdef CONFIG_MMC_A32_MQ_PILOT
bool mmc_a32_ctx_claimed(struct mmc_card *card);
/* Only a started, still-owned RO request may drain in ordinary PM_PREPARE. */
bool mmc_a32_pilot_prepare_drain(struct mmc_card *card);
bool msdc_mq_pio_eligible(struct mmc_card *card);
/* Process context with exclusive card/PM claim. buf is an aligned 512-byte
 * kernel bounce buffer. On !retired, keep all pins and fence the queue.
 */
int msdc_mq_pio_read(struct mmc_card *card, u32 sector, void *buf,
		     bool *retired);
#ifdef CONFIG_MMC_A32_SD_WRITE_PILOT
/* Lifetime-bound host selection, never a lockless card dereference. */
bool mmc_a32_pilot_host_selected(struct mmc_host *host);
/* Latch the selected physical host at bind, no register or PM access. */
void msdc_mq_pio_note_selected(struct mmc_host *host);
/* Only the consumed core-private, exact task/card/sector/token may issue. */
bool mmc_a32_write_sector_allowed(struct mmc_card *card, u32 sector);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
/* issue() may only latch this one command and write its ARG/CMD MMIO.
 * Never sleep, take another lock, rescan or access GPIO in the callback.
 */
bool mmc_a32_write_commit(struct mmc_card *card, u32 sector,
			  void (*issue)(void *), void *arg);
#endif
/* Post-CMD24 ownership is not revoked by ordinary PM/stop admission. */
bool mmc_a32_write_sector_owned(struct mmc_card *card, u32 sector);
/* On !retired the caller must retain claim, staging and PM pins. */
int msdc_mq_pio_write(struct mmc_card *card, u32 sector, const void *buf,
		      bool *retired);
#endif
#endif
#endif
