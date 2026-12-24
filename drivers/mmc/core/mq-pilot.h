/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MMC_MQ_PILOT_H
#define _MMC_MQ_PILOT_H
#include "queue.h"

#ifdef CONFIG_MMC_A32_MQ_PILOT
int mmc_pilot_select(struct mmc_card *card);
int mmc_pilot_init(struct mmc_queue *mq);
int mmc_pilot_pause(struct mmc_queue *mq);
#ifdef CONFIG_MMC_A32_SD_MQ_WRITE_PILOT
void mmc_pilot_shutdown(struct mmc_queue *mq);
#endif
void mmc_pilot_resume(struct mmc_queue *mq);
void mmc_pilot_remove(struct mmc_queue *mq, struct gendisk *disk);
bool mmc_pilot_disk(struct mmc_queue *mq);
#ifdef CONFIG_MMC_A32_SD_WRITE_PILOT
void mmc_pilot_write_register(struct mmc_queue *mq, struct gendisk *disk);
#else
static inline void mmc_pilot_write_register(struct mmc_queue *mq,
					    struct gendisk *disk) { }
#endif
#else
static inline int mmc_pilot_select(struct mmc_card *card) { return 0; }
static inline int mmc_pilot_init(struct mmc_queue *mq) { return -EOPNOTSUPP; }
static inline int mmc_pilot_pause(struct mmc_queue *mq) { return 0; }
static inline void mmc_pilot_resume(struct mmc_queue *mq) { }
static inline void mmc_pilot_remove(struct mmc_queue *mq, struct gendisk *disk) { }
static inline bool mmc_pilot_disk(struct mmc_queue *mq) { return false; }
static inline void mmc_pilot_write_register(struct mmc_queue *mq,
					    struct gendisk *disk) { }
#endif
#endif
