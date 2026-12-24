#!/usr/bin/env python3
"""Test production MQ admission/dispatch/copy source against a fake SD host.

No MMC device, MMIO, timing emulation, kernel-loading or storage access.
"""
import os
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sdsrc = (ROOT/'drivers/mmc/core/sd.c').read_text()
coresrc = (ROOT/'drivers/mmc/core/core.c').read_text()
src = (ROOT / 'drivers/mmc/core/mq-pilot.c').read_text()

def func(marker):
    a = src.index(marker)
    return src[a:src.index('\n}', a)+2]

stubs = r'''
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <limits.h>
typedef uint8_t u8; typedef uint32_t u32; typedef uint64_t u64;
typedef uint64_t sector_t; typedef int blk_status_t;
#define U32_MAX UINT32_MAX
#define CONFIG_MMC_A32_MQ_PILOT_CID ""
#define BUILD_BUG_ON(v) _Static_assert(!(v),"invalid test CID length")
#define PAGE_SIZE 4096
#define READ_ONCE(v) (v)
#define WRITE_ONCE(v,x) ((v)=(x))
#define __maybe_unused
#define spin_lock_irqsave(p,f) do{assert(!*(p));*(p)=1;(f)=0;}while(0)
#define spin_unlock_irqrestore(p,f) do{assert(*(p)==1 && !(f));*(p)=0;}while(0)
static int warn_n;
static int do_warn(int v){if(v)warn_n++;return v;}
#define WARN_ON_ONCE(v) do_warn(!!(v))
#define unlikely(v) (v)
#define REQ_OP_READ 0
#define REQ_OP_WRITE 1
#define REQ_PREFLUSH 256
#define REQ_FUA 512
#define BLK_STS_OK 0
#define BLK_STS_RESOURCE 1
#define BLK_STS_IOERR 2
#define BLK_STS_AGAIN 3
#define CONFIG_PM 1
#define IS_ENABLED(x) (x)
#define mmc_card_suspended(c) ((c)->suspended)
#define mmc_card_a32_pilot(c) ((c)->strict)
#define mmc_card_clr_suspended(c) ((c)->suspended=false)
#define mmc_dev(h) (&(h)->dev)
#define pm_runtime_enabled(d) ((d)->enabled)
#define msecs_to_jiffies(ms) ((unsigned long)(ms))
#define time_after_eq(a,b) ((long)((a)-(b))>=0)
#define dev_warn_ratelimited(...) ((void)0)
#define dev_err(...) ((void)0)
#define time_before(a,b) ((long)((a)-(b))<0)
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p,v) do{assert(host->detect_change);*(p)=(v);}while(0)
#define mmc_card_set_a32_pilot(c) ((c)->strict=true)
#define pr_err(...) ((void)0)
#define MMC_TERM_LIVE 1
#define MMC_TERM_TIMER_OWNED 2
#define MMC_CAP_NONREMOVABLE 8
#define CONFIG_MTK_HW_FDE 1
#define CONFIG_BLK_INLINE_ENCRYPTION 1
#define mmc_card_sd(c) ((c)->sd)
#define mmc_card_removed(c) ((c)->removed)
#define mmc_card_blockaddr(c) ((c)->blockaddr)
#define msdc_mq_pio_eligible(c) ((c)->eligible)
#define blk_rq_bytes(r) ((r)->bytes)
#define get_capacity(d) ((d)->capacity)
#define blk_rq_pos(r) ((r)->lba)
#define req_op(r) ((r)->op)
#define bio_op(b) ((b)->op)
#define bio_integrity(b) ((b)->integrity)
#define __rq_for_each_bio(b,r) for((b)=(r)->bio; (b); (b)=(b)->next)
#define rq_for_each_segment(v,r,it) for((it).bio=(r)->bio;(it).bio;(it).bio=(it).bio->next) \
    for((it).i=0;(it).i<(it).bio->n && ((v)=(it).bio->vec[(it).i], true); (it).i++)
#define kmap_atomic(p) (p)
#define kunmap_atomic(p) ((void)(p))
#define flush_dcache_page(p) ((void)(p))
#define pr_err_ratelimited(...) ((void)0)
struct disk { sector_t capacity; };
struct device { bool enabled; };
struct mmc_card;
struct mmc_host { unsigned caps; struct mmc_card *card; struct device dev;
                  bool trigger_card_event, detect_change,rescan_disable; int lock; };
struct mmc_card {struct mmc_host *host; u32 raw_cid[4]; bool sd,eligible,blockaddr,removed,suspended,strict;
                 unsigned ocr; struct device dev;};
struct bio_vec { u8 *bv_page; unsigned bv_len,bv_offset; };
struct bio { struct bio *next; struct bio_vec vec[3]; unsigned n; int op,integrity,bi_crypt_context,bi_hw_fde; };
struct req_iterator {struct bio *bio; unsigned i;};
struct request_queue; struct mmc_a32_pilot;
struct request {struct request_queue *q; struct disk *rq_disk; struct bio *bio; int op,cmd_flags; unsigned bytes; sector_t lba; u64 pdu;};
struct blk_mq_queue_data {struct request *rq;};
struct set {void *driver_data;}; struct request_queue {void *queuedata; struct set *tag_set;}; struct blk_mq_hw_ctx {struct request_queue *queue;};
struct mmc_queue { struct mmc_card *card; };
struct mmc_mq_terminal {int state;}; struct mmc_mq_claim {int dummy;};
struct mmc_a32_pilot {struct mmc_queue *mq; u8 *stage; int mode; bool quarantined,media_failed;
                       struct mmc_mq_terminal term; struct mmc_mq_claim claim;};
enum pilot_mode {PILOT_OPEN,PILOT_PAUSING,PILOT_DYING};
static char sd_pilot_cid[33];
static int rc_claim,rc_arm,starts,claims,stops,retires,reads,fail_at,unsafe_at,expire_after;
static struct mmc_a32_pilot p;
static struct mmc_host *a32_pilot_pm_host,*a32_pilot_prepare_host;
static int prepare_at,pause_at,dying_at,published;
static void mmc_a32_pilot_prepare_sleep(struct mmc_host *host);
bool mmc_a32_pilot_prepare_drain(struct mmc_card *card);
void mmc_a32_pilot_stop_scan(struct mmc_host *host);
static struct mmc_host *cmpxchg(struct mmc_host **p,struct mmc_host *old,struct mmc_host *new) {
    struct mmc_host *got=*p; if(got==old)*p=new;return got;
}
static unsigned long jiffies;
static int tick,after,act,on_claim,pending_release,owned,ends,retry_at,stale_at;
static int pm_claim,rc_init,inits,powerups;
static bool mmc_a32_ctx_claimed(struct mmc_card *card){return owned && p.mq->card==card;}
int mmc_a32_pilot_pm_bind(struct mmc_card *card);
enum { CLEAR=1, PAUSE, REMOVE, BADIRQ };
static void msleep(unsigned ms) {
    assert(ms>0 && ms<=20 && (!owned||pending_release));
    if (pending_release) pending_release=owned=0;
    jiffies+=ms; tick++;
    if (tick!=after) return;
    struct mmc_card *c=p.mq->card;
    if(act==CLEAR) {
        c->host->detect_change=c->host->rescan_disable=false;
        c->dev.enabled=c->host->dev.enabled=true;
    } else if(act==PAUSE)p.mode=PILOT_PAUSING;
    else if(act==REMOVE)c->removed=true;
    else if(act==BADIRQ)c->host->trigger_card_event=true;
}
static void mmc_claim_host(struct mmc_host *h){assert(!pm_claim);pm_claim=1;}
static void mmc_release_host(struct mmc_host *h){assert(pm_claim);pm_claim=0;}
static void mmc_power_up(struct mmc_host *h,unsigned ocr){assert(pm_claim);powerups++;}
static int mmc_sd_init_card(struct mmc_host *h,unsigned ocr,struct mmc_card *c){assert(pm_claim&&h->card==c);inits++;return rc_init;}
static unsigned reported_bytes; static int reported_status;
static u64 lbas[16];
#define blk_mq_rq_to_pdu(r) (&(r)->pdu)
static int mmc_mq_claim_begin(struct mmc_mq_claim *c,u64 *t) {
    assert(!owned);claims++;*t=42;
    if(on_claim && claims==1) {
        if(on_claim==1)p.mq->card->host->detect_change=true;
        else if(on_claim==2)p.mode=PILOT_PAUSING;
        else if(on_claim==3)p.mq->card->removed=true;
        else if(on_claim==4) {p.mq->card->dev.enabled=false; return -EACCES;}
        else if(on_claim==5) return -EACCES; /* PM enabled again before recheck */
    }
    if(!rc_claim)owned=1;
    return rc_claim;
}
static int mmc_mq_claim_end(struct mmc_mq_claim *c,u64 t) {
    assert(owned && t==42 && !pending_release); pending_release=1;ends++;return 0;
}
static int mmc_mq_terminal_arm(struct mmc_mq_terminal *t,struct request *r,u64 tok) {assert(tok==42); t->state=MMC_TERM_LIVE;return rc_arm;}
static void blk_mq_start_request(struct request *r) {assert(r->pdu==42);starts++;}
static void mmc_mq_claim_stop_begin(struct mmc_mq_claim *c) {stops++;}
static int msdc_mq_pio_read(struct mmc_card *c,u32 lba,void*buf,bool *safe) {
    lbas[reads++]=lba; assert(reads<=8);
    assert(owned && starts==1);
    if (reads==prepare_at) {
        assert(!c->host->lock);c->host->lock=1;
        mmc_a32_pilot_prepare_sleep(c->host);c->host->rescan_disable=true;c->host->lock=0;
    }
    if (reads==pause_at)p.mode=PILOT_PAUSING;
    if (reads==dying_at)p.mode=PILOT_DYING;
    if (c->host->rescan_disable && !mmc_a32_pilot_prepare_drain(c)) {
        *safe=true; return -EAGAIN;
    }
    *safe=reads!=unsafe_at;
    if (reads==expire_after)p.term.state=MMC_TERM_TIMER_OWNED;
    memset(buf,(lba%251)+1,512);  /* even a failed request poisons private stage */
    return reads==retry_at && *safe ? -EAGAIN : (reads==stale_at && *safe ? -ESTALE : (reads==fail_at || !*safe ? -EIO : 0));
}
static void pilot_publish(struct request *rq);
static int mmc_mq_terminal_retire(struct mmc_mq_terminal *t,struct request *r,u64 token,int status,unsigned bytes) {
    assert(r->pdu==token);retires++;reported_bytes=bytes;reported_status=status;
    if (t->state == MMC_TERM_TIMER_OWNED) reported_status = BLK_STS_IOERR;
    if (reported_status==BLK_STS_OK && bytes==r->bytes) {published++;pilot_publish(r);}
    return 0;
}
'''
main = r'''
static u8 a[PAGE_SIZE], b[PAGE_SIZE], stage[PAGE_SIZE];
static struct mmc_host host;
static struct mmc_card card;
static struct mmc_queue mq={.card=&card}; static struct set tags={.driver_data=&p};
static struct disk disk; static struct bio bio, tail;
static struct request rq; static struct request_queue q={.queuedata=&mq,.tag_set=&tags};
static struct blk_mq_hw_ctx hc={.queue=&q}; static struct blk_mq_queue_data bd={.rq=&rq};
static void reset(void) {
    memset(a,0x6d,sizeof(a));memset(b,0x6d,sizeof(b));memset(stage,0,sizeof(stage));
    memset(&card,0,sizeof(card));memset(&host,0,sizeof(host));
    card.host=&host;host.card=&card;card.dev.enabled=host.dev.enabled=true;card.sd=card.eligible=card.blockaddr=true;
    card.raw_cid[0]=0xab;card.raw_cid[3]=0x12cdef;
    memset(&bio,0,sizeof(bio));memset(&tail,0,sizeof(tail));
    disk.capacity=128;bio.n=1;bio.vec[0]=(struct bio_vec){a,512,11};
    rq=(struct request){.q=&q,.rq_disk=&disk,.bio=&bio,.bytes=512,.lba=7};
    p=(struct mmc_a32_pilot){.mq=&mq,.stage=stage};
    claims=starts=stops=retires=reads=fail_at=unsafe_at=expire_after=rc_claim=rc_arm=0;
    reported_status=-1;reported_bytes=99;
    jiffies=0; tick=after=act=on_claim=pending_release=owned=ends=retry_at=stale_at=0;a32_pilot_pm_host=a32_pilot_prepare_host=NULL;prepare_at=pause_at=dying_at=published=0;warn_n=0;pm_claim=rc_init=inits=powerups=0;
}
static void denied(void) {assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR);assert(!claims&&!starts&&!reads&&!retires);}
int main(void) {
    reset();assert(!mmc_pilot_select(&card));
    memset(sd_pilot_cid,'1',sizeof(sd_pilot_cid));assert(!mmc_pilot_select(&card));
    strcpy(sd_pilot_cid,"000000AB00000000000000000012CDEF"); assert(mmc_pilot_select(&card)==1);
    card.blockaddr=false;assert(mmc_pilot_select(&card)==1);card.blockaddr=true;
    card.eligible=false;assert(mmc_pilot_select(&card)==-EOPNOTSUPP);card.eligible=true;
    host.caps=MMC_CAP_NONREMOVABLE;assert(!mmc_pilot_select(&card));host.caps=0;
    card.sd=false;assert(!mmc_pilot_select(&card));card.sd=true;
    sd_pilot_cid[31]='0';assert(!mmc_pilot_select(&card));
    reset();assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK);
    assert(claims==1&&starts==1&&retires==1&&reads==1&&reported_status==BLK_STS_OK&&reported_bytes==512);
    assert(a[10]==0x6d&&a[11]==8&&a[522]==8&&a[523]==0x6d);
    reset();rq.bytes=4096;bio.vec[0].bv_len=1793;bio.next=&tail;tail.n=1;tail.vec[0]=(struct bio_vec){b,2303,1};
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK);
    assert(reads==8&&reported_bytes==4096&&retires==1);
    for(int i=0;i<8;i++)assert(lbas[i]==7u+(unsigned)i);
    for(int i=0;i<4096;i++) assert((i<1793 ? a[11+i] : b[1+i-1793])==8+i/512);
    reset();rq.op=REQ_OP_WRITE;denied();reset();bio.bi_crypt_context=1;denied();
    reset();bio.bi_hw_fde=1;denied();reset();bio.integrity=1;denied();
    reset();rq.cmd_flags=REQ_FUA;denied();reset();rq.cmd_flags=REQ_PREFLUSH;denied();
    reset();rq.bytes=0;denied();reset();rq.bytes=513;denied();reset();rq.bytes=4608;denied();
    reset();bio.vec[0].bv_offset=4000;denied();reset();bio.vec[0].bv_page=NULL;denied();
    reset();bio.vec[0].bv_len=511;denied();reset();bio.vec[0].bv_len=513;denied();
    reset();bio.next=&tail;tail.bi_crypt_context=1;denied();
    reset();rq.lba=128;denied();reset();rq.lba=127;rq.bytes=1024;denied();
    reset();disk.capacity=(u64)UINT32_MAX+8;rq.lba=UINT32_MAX;rq.bytes=1024;denied();
    reset();disk.capacity=(u64)UINT32_MAX+1;rq.lba=UINT32_MAX;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK);

    /* Whole SDSC range must fit a 32-bit byte address before any sector. */
    reset();card.blockaddr=false;disk.capacity=(u64)UINT32_MAX;rq.lba=(UINT32_MAX>>9);rq.bytes=1024;bio.vec[0].bv_len=1024;denied();
    reset();card.blockaddr=false;disk.capacity=(u64)UINT32_MAX;rq.lba=1+(u64)(UINT32_MAX>>9);denied();
    reset();card.blockaddr=false;disk.capacity=(1+(u64)(UINT32_MAX>>9));rq.lba=(UINT32_MAX>>9);
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&lbas[0]==(UINT32_MAX>>9)&&reads==1);
    reset();card.blockaddr=false;disk.capacity=3862528;rq.lba=3862527;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==1);
    reset();card.blockaddr=false;disk.capacity=3862528;rq.lba=3862527;rq.bytes=1024;bio.vec[0].bv_len=1024;denied();
    reset();fail_at=2;rq.bytes=1024;bio.vec[0].bv_len=1024;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==2&&retires==1&&reported_bytes==0);
    assert(reported_status==BLK_STS_IOERR&&p.media_failed&&!p.quarantined);
    for(int i=0;i<PAGE_SIZE;i++)assert(a[i]==0x6d);
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&starts==1);
    reset();unsafe_at=1;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&p.quarantined&&stops==1&&!retires);
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&reads==1);
    reset();rc_claim=-EAGAIN;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_RESOURCE&&!reads&&!starts);
    reset();rc_claim=-EIO;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&!reads&&!starts);
    reset();p.mode=PILOT_PAUSING;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_RESOURCE&&!claims);
    reset();p.mode=PILOT_DYING;denied();
    reset();card.removed=true;denied();
    reset();host.card=NULL;denied();
    reset();host.detect_change=host.trigger_card_event=true;denied();

    /* Any ordinary rescan/PM gate can clear before acceptance. Fake time
       exercises all 15 flag combinations plus finite/persistent delays. */
    for(int bits=1;bits<16;bits++)for(int delay=1;delay<=155;delay++) {
        reset();host.detect_change=!!(bits&1);host.rescan_disable=!!(bits&2);
        card.dev.enabled=!(bits&4);host.dev.enabled=!(bits&8);after=delay;act=CLEAR;
        int st=pilot_queue_rq(&hc,&bd);
        if(delay<=150){assert(st==BLK_STS_OK && reads==1 && starts==1 && claims==1);}
        else {assert(st==BLK_STS_IOERR && !reads && !claims && !p.media_failed);}
    }
    reset();host.detect_change=true;jiffies=(unsigned long)-80;after=5;act=CLEAR;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==1);
    reset();host.detect_change=true;after=2;act=PAUSE;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_RESOURCE&&!claims&&!reads&&!owned);
    reset();host.detect_change=true;after=2;act=REMOVE;denied();
    reset();host.detect_change=true;after=2;act=BADIRQ;denied();
    reset();on_claim=1;after=2;act=CLEAR;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&claims==2&&ends==1&&starts==1&&reads==1);
    reset();on_claim=2;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_RESOURCE&&ends==1&&!starts&&!reads);
    reset();on_claim=3;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&ends==1&&!starts&&!reads);
    reset();on_claim=4;after=2;act=CLEAR;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&claims==2&&!ends&&starts==1&&reads==1);
    reset();on_claim=5;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&claims==2&&!ends&&starts==1&&reads==1&&tick==1);
    reset();rc_claim=-EACCES;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&jiffies==3000&&!starts&&!reads&&!p.media_failed);
    reset();rc_claim=-EIO;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&claims==1&&!tick&&!reads);
    reset();card.suspended=true;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_IOERR&&ends==1&&!starts&&!reads);
    for(int issued=0;issued<=1;issued++)for(int i=1;i<=8;i++){
        reset();if(issued)stale_at=i;else retry_at=i;rq.bytes=4096;bio.vec[0].bv_len=4096;bio.vec[0].bv_offset=0;
        assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==i&&retires==1&&reported_status==BLK_STS_AGAIN);
        assert(!p.media_failed && !p.quarantined && reported_bytes==0);
        for(int j=0;j<PAGE_SIZE;j++)assert(a[j]==0x6d);
    }
    reset();struct mmc_host other={.rescan_disable=true};
    assert(!mmc_a32_pilot_post_sleep(&host)&&!host.detect_change);
    assert(mmc_a32_pilot_pm_bind(&card)==0&&card.strict&&a32_pilot_pm_host==&host);
    assert(mmc_a32_pilot_pm_bind(&card)==-EBUSY);
    assert(!mmc_a32_pilot_post_sleep(&other) && other.rescan_disable && !other.detect_change);
    mmc_a32_pilot_prepare_sleep(&host);host.rescan_disable=true;
    assert(!mmc_a32_pilot_prepare_drain(&card)); /* no active typed claim */
    owned=1;assert(mmc_a32_pilot_prepare_drain(&card));
    assert(mmc_a32_pilot_post_sleep(&host));
    assert(!a32_pilot_prepare_host&&!mmc_a32_pilot_prepare_drain(&card));
    assert(!host.rescan_disable&&host.detect_change&&!warn_n);
    mmc_a32_pilot_pm_unbind(&card);
    assert(!a32_pilot_pm_host&&!warn_n);
    /* Stop/shutdown revokes prepare permission under the same host lock.
       Unbinding and rebinding cannot inherit a previous prepare window. */
    reset();assert(!mmc_a32_pilot_pm_bind(&card));
    mmc_a32_pilot_prepare_sleep(&host); host.rescan_disable=true; owned=1;
    assert(mmc_a32_pilot_prepare_drain(&card));
    mmc_a32_pilot_stop_scan(&host);
    assert(!a32_pilot_prepare_host && !mmc_a32_pilot_prepare_drain(&card));
    mmc_a32_pilot_prepare_sleep(&host); /* no override of existing gate */
    assert(!a32_pilot_prepare_host);
    host.rescan_disable=false;
    mmc_a32_pilot_prepare_sleep(&host);host.rescan_disable=true;
    mmc_a32_pilot_pm_unbind(&card);
    assert(!a32_pilot_prepare_host && !a32_pilot_pm_host);
    assert(!mmc_a32_pilot_pm_bind(&card) && !mmc_a32_pilot_prepare_drain(&card));
    /* First/second/final sector + suspend callback racing accepted request.
       Original token starts/ends once and staging is exposed once only
       when the real terminal result is good. Never re-enter admission. */
    for(int at=1;at<=8;at++)for(int hazard=0;hazard<=4;hazard++)
    for(int n=at;n<=8;n++){
        reset();assert(!mmc_a32_pilot_pm_bind(&card));
        rq.bytes=PAGE_SIZE;bio.vec[0].bv_len=PAGE_SIZE;bio.vec[0].bv_offset=0;
        prepare_at=at;pause_at=at;
        if(hazard==1)expire_after=n;
        if(hazard==2)dying_at=n;
        if(hazard==3)retry_at=n;
        if(hazard==4)unsafe_at=n;
        assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK);
        assert(claims==1&&starts==1&&!ends&&!tick);
        if(!hazard) {
            assert(reads==8&&retires==1&&published==1&&reported_bytes==PAGE_SIZE);
            for(unsigned i=0;i<PAGE_SIZE;i++)assert(a[i]==8+i/512);
        } else {
            assert(reads==n&&published==0);
            if(hazard==4)assert(!retires&&p.quarantined);
            else assert(retires==1&&reported_status!=BLK_STS_OK);
            for(unsigned i=0;i<PAGE_SIZE;i++)assert(a[i]==0x6d);
        }
    }
    reset();assert(!mmc_a32_pilot_pm_bind(&card));
    mmc_a32_pilot_prepare_sleep(&host);host.rescan_disable=true;
    after=1;act=PAUSE;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_RESOURCE&&!claims&&!starts&&!reads);
    /* Directly execute vendor SD runtime callback with fake PM/card I/O.
       A failed reidentification on the selected pilot never clears suspended.
       Unselected/legacy cards retain the pre-existing return semantics. */
    const int er[] = {0,-ENOENT,-ETIMEDOUT,-EIO,-ENOMEDIUM,-EACCES};
    for(int strict=0;strict<2;strict++)for(int suspended=0;suspended<2;suspended++)
    for(unsigned i=0;i<sizeof(er)/sizeof(er[0]);i++){
        reset();card.strict=strict;card.suspended=suspended;rc_init=er[i];
        assert(mmc_sd_runtime_resume(&host)==(strict&&suspended?rc_init:0));
        assert(inits==suspended&&powerups==suspended&&!pm_claim);
        assert(card.suspended==!!(strict&&suspended&&rc_init));
    }
    reset();expire_after=1;rq.bytes=1024;bio.vec[0].bv_len=1024;
    assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==1&&retires==1&&reported_status==BLK_STS_IOERR);
    assert(a[11]==0x6d);
    reset();expire_after=1;assert(pilot_queue_rq(&hc,&bd)==BLK_STS_OK&&reads==1&&retires==1&&reported_status==BLK_STS_IOERR);
    assert(a[11]==0x6d); /* timer takes final sector: no data published */
    puts("PASS: exact-CID admission, one/page reads and scatter, reject/abort/fence timeout, 2325 PM/rescan delays, post-claim races, strict/legacy resume paths, 180 prepare/drain/timeout/remove/fault cases");
}
'''
code = '\n'.join(func(m) for m in ['int mmc_pilot_select(', 'static bool pilot_request_ok(',
    'static void pilot_copy_read(', 'static struct mmc_a32_pilot *pilot_of(', 'static void pilot_publish(', 'static void pilot_fence(', 'static enum pilot_gate pilot_admission(', 'static blk_status_t pilot_queue_rq('])
with tempfile.TemporaryDirectory(prefix='a32-mq-pilot-') as d:
    c = Path(d)/'model.c'
    enum_ = src[src.index('enum pilot_gate {'):src.index(';',src.index('enum pilot_gate {'))+1]
    cpucode=[]
    for sig in ['int mmc_a32_pilot_pm_bind(', 'void mmc_a32_pilot_pm_unbind(', 'static bool mmc_a32_pilot_post_sleep(', 'static void __maybe_unused mmc_a32_pilot_prepare_sleep(', 'void mmc_a32_pilot_stop_scan(', 'bool mmc_a32_pilot_prepare_drain(']:
        a=coresrc.index(sig);cpucode.append(coresrc[a:coresrc.index('\n}',a)+2])
    sdcode = []
    for sig in ['static int _mmc_sd_resume(', 'static int mmc_sd_runtime_resume(']:
        a=sdsrc.index(sig); sdcode.append(sdsrc[a:sdsrc.index('\n}',a)+2])
    c.write_text(stubs+'\n'+enum_+'\n'+code+'\n'+'\n'.join(sdcode+cpucode)+'\n'+main)
    exe = Path(d)/'model'
    subprocess.run([os.environ.get('CC','cc'), '-std=c11', '-Wall', '-Wextra','-Werror',
        '-Wno-unused-parameter','-fsanitize=undefined',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
