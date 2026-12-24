#!/usr/bin/env python3
"""Extract and exercise actual queue pin lifecycle and host claim routines.

Workqueue, waitqueue, IRQ and PM are modeled with deterministic hooks.
No kernel compile, host-controller completion, or device I/O.
"""
from pathlib import Path
import subprocess
import tempfile
import sys

sys.dont_write_bytecode = True
from a32_claim_model import ROOT, STUBS, body, ctx

hdr = (ROOT / "drivers/mmc/core/mq-claim.h").read_text()
types = hdr[hdr.index("enum mmc_mq_claim_state {"):hdr.rindex("#endif\n#endif")]
src = (ROOT / "drivers/mmc/core/mq-claim.c").read_text()
code = src[src.index("static void mmc_mq_claim_release_work("):src.rindex("#endif")]

MORE_STUBS = r"""
#include <stdint.h>
#include <stddef.h>
typedef uint64_t u64;
typedef pthread_mutex_t spinlock_t;
typedef int wait_queue_head_t;
#define atomic_set(x,y) (*(x)=(y))
#define spin_lock_init(x) assert(!pthread_mutex_init(x,NULL))
#define init_waitqueue_head(x) (*(x)=0)
#define wake_up_all(x) ((void)(x))
#define READ_ONCE(x) (x)
#define wait_event(q,cond) do { (void)(q); while (!(cond)) schedule(); } while (0)
#define MMC_CAP_NONREMOVABLE (1U<<8)
#define MMC_CAP2_CQE (1U<<23)
#define MMC_CAP2_CQE_DCMD (1U<<24)
#define mmc_card_sd(c) ((c)->type==1)
#define container_of(p,type,member) ((type *)((char *)(p)-offsetof(type,member)))
struct work_struct { void (*fn)(struct work_struct *); bool pending; };
#define INIT_WORK(w,f) do { (w)->fn=(f); (w)->pending=false; } while(0)
static bool schedule_work(struct work_struct *w) {
    if (w->pending) return false;
    w->pending=true;
    return true;
}
static bool flush_work(struct work_struct *w) {
    bool pending=w->pending;
    while (w->pending) {
        w->pending=false;
        w->fn(w);
    }
    return pending;
}
"""

TESTS = r"""
static struct mmc_host h;
static struct mmc_card c;
static struct mmc_mq_claim q;
static int kicks;
static void kick(void *data) { assert(data==&q); kicks++; }
static void do_release(void) { flush_work(&q.release); }
static void stop_wait(void) { mmc_mq_claim_stop_begin(&q); }
static void stop_in_resume(struct device *d) {
    if (d==&h.dev) { pm_hook=NULL; mmc_mq_claim_stop_begin(&q); }
}
static void idle(void) {
    assert(q.state==MMC_MQ_IDLE && !q.ctx.active);
    assert(!h.claimed && !mmc_ctx_owner && !h.claimer);
    assert(!h.dev.refs && !c.dev.refs);
}
int main(void) {
    u64 old=0, t=0;
    assert(!pthread_mutex_init(&h.lock,NULL));
    c.host=&h;
    c.type=2;
    assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==-EOPNOTSUPP);
    c.type=1;
    h.caps=MMC_CAP_NONREMOVABLE;
    assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==-EOPNOTSUPP);
    h.caps=0;
    h.caps2=MMC_CAP2_CQE;
    assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==-EOPNOTSUPP);
    h.caps2=0;
    assert(mmc_mq_claim_init(&q,&c,false,kick,&q)==-EOPNOTSUPP);
    assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==0);
    idle();
    /* A token may only be accepted after both PM pins are held. */
    assert(mmc_mq_claim_begin(&q,&old)==0 && old);
    assert(q.state==MMC_MQ_ACTIVE && q.ctx.active);
    assert(h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_mq_claim_begin(&q,&t)==-EAGAIN);
    /* Final completion can occur in a different submitter context. */
    current=&task2;
    assert(mmc_mq_claim_end(&q,old)==0);
    assert(mmc_mq_claim_end(&q,old)==-EINVAL);
    assert(q.state==MMC_MQ_RELEASING && h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_mq_claim_begin(&q,&t)==-EAGAIN);
    do_release(); idle(); assert(kicks==1);
    assert(mmc_mq_claim_begin(&q,&t)==0 && t!=old);
    assert(mmc_mq_claim_end(&q,old)==-EINVAL);
    assert(q.state==MMC_MQ_ACTIVE);
    mmc_mq_claim_stop_begin(&q);
    assert(mmc_mq_claim_begin(&q,&old)==-ESHUTDOWN);
    assert(mmc_mq_claim_restart(&q)==-EBUSY);
    assert(mmc_mq_claim_end(&q,t)==0);
    schedule_hook=do_release;
    assert(mmc_mq_claim_drain(&q)==0); idle();
    assert(kicks==1);
    assert(mmc_mq_claim_restart(&q)==0);
    /* Stop races with blocked legacy claim. */
    current=&task1; mmc_get_card(&c); current=&task2;
    schedule_hook=stop_wait;
    assert(mmc_mq_claim_begin(&q,&t)==-EINTR);
    assert(h.claimer==&task1 && c.dev.refs==1 && h.dev.refs==1);
    mmc_put_card(&c);
    assert(mmc_mq_claim_drain(&q)==0); idle();
    assert(mmc_mq_claim_restart(&q)==0);
    /* Stop after context PM acquisition but before issue must release. */
    pm_hook=stop_in_resume;
    assert(mmc_mq_claim_begin(&q,&t)==-ESHUTDOWN);
    assert(q.state==MMC_MQ_RELEASING && q.ctx.active);
    schedule_hook=do_release;
    assert(mmc_mq_claim_drain(&q)==0); idle();
    assert(mmc_mq_claim_restart(&q)==0 && kicks==1);
    /* Failed resume retires both refs and wakes dispatch. */
    h.dev.fail_next=1;
    assert(mmc_mq_claim_begin(&q,&t)==-EIO); idle(); assert(kicks==2);
    /* PM's -EAGAIN is not tag contention and must not be requeued. */
    h.dev.fail_next=-EAGAIN;
    assert(mmc_mq_claim_begin(&q,&t)==-EIO); idle(); assert(kicks==3);
    /* Failed put is not a successful drain; context must not be freed. */
    assert(mmc_mq_claim_begin(&q,&t)==0);
    assert(mmc_mq_claim_end(&q,t)==0);
    mmc_ctx_owner=NULL; /* model injected owner-corruption fault */
    do_release();
    assert(q.state==MMC_MQ_FAILED && q.ctx.active);
    assert(h.dev.refs==1 && c.dev.refs==1);
    mmc_mq_claim_stop_begin(&q);
    assert(mmc_mq_claim_drain(&q)==-EINVAL);
    assert(mmc_mq_claim_restart(&q)==-EBUSY);
    /* Repair model state only, to verify preserved refs can be released. */
    mmc_ctx_owner=&q.ctx;
    assert(mmc_put_card_ctx(&q.ctx)==0);
    assert(h.dev.refs==0 && c.dev.refs==0);
    puts("SD eligibility, deferred release, stale tokens, stop/drain, PM failure: PASS");
    return 0;
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="a32-mq-lifecycle-") as d:
        p=Path(d)/"life.c"
        p.write_text(STUBS+"\n"+ctx+"\n"+body+"\n"+MORE_STUBS+"\n"+types+"\n"+code+"\n"+TESTS)
        exe=Path(d)/"life"
        subprocess.run(["cc","-std=c11","-pthread","-Wall","-Wextra","-Werror",
                        "-Wno-unused-parameter","-fsanitize=undefined",
                        "-DCONFIG_MMC_MQ_CONTEXT=1",str(p),"-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
