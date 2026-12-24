#!/usr/bin/env python3
"""Host-only test of actual A32 MMC claim helpers with deterministic stubs.

No kernel/board execution. PM refs, owner transitions, and contention are
modeled; hardware callbacks, real waitqueue races and suspend aren't.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[4]
src = (ROOT / "drivers/mmc/core/core.c").read_text()
hdr = (ROOT / "drivers/mmc/core/core.h").read_text()
body = src[src.index("/* One physical SD pilot."):
           src.index("/*\n * Internal function that does the actual ios call")]
ctx = hdr[hdr.index("struct mmc_claim_ctx {"):
          hdr.index("int mmc_get_card_ctx(")]

STUBS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <pthread.h>
typedef int atomic_t;
struct task_struct { int id; };
static struct task_struct task1, task2;
static struct task_struct *current = &task1;
struct device { int refs, fail_next; };
struct mmc_claim_ctx;
struct mmc_host {
    unsigned int caps, caps2;
    bool claimed;
    struct task_struct *claimer;
    int claim_cnt, wq;
    pthread_mutex_t lock;
    struct device dev;
};
struct mmc_card { struct mmc_host *host; struct device dev; int type; };
struct mutex { pthread_mutex_t m; };
#define mutex_init(x) assert(!pthread_mutex_init(&(x)->m, NULL))
#define mutex_lock(x) assert(!pthread_mutex_lock(&(x)->m))
#define mutex_unlock(x) assert(!pthread_mutex_unlock(&(x)->m))
#define DEFINE_SPINLOCK(name) pthread_mutex_t name = PTHREAD_MUTEX_INITIALIZER
#define spin_lock(x) assert(!pthread_mutex_lock(x))
#define spin_unlock(x) assert(!pthread_mutex_unlock(x))
#define spin_lock_irqsave(x,f) do { (f)=0; assert(!pthread_mutex_lock(x)); } while(0)
#define spin_unlock_irqrestore(x,f) do { (void)(f); assert(!pthread_mutex_unlock(x)); } while(0)
#define DECLARE_WAITQUEUE(w,t) int w = 0
#define add_wait_queue(a,b) ((void)(a),(void)(b))
#define remove_wait_queue(a,b) ((void)(a),(void)(b))
#define TASK_UNINTERRUPTIBLE 0
#define TASK_RUNNING 1
#define set_current_state(state) ((void)(state))
#define might_sleep() ((void)0)
#define wake_up(x) ((void)(x))
#define mmc_delay(x) ((void)(x))
#define atomic_read(x) (*(x))
#define mmc_dev(h) (&(h)->dev)
#define EXPORT_SYMBOL(x)
#define EXPORT_SYMBOL_GPL(x)
static int warnings;
#define WARN_ON(x) ((x) ? (++warnings, true) : false)
#define WARN_ON_ONCE(x) WARN_ON(x)
static void (*schedule_hook)(void);
static void schedule(void) {
    void (*hook)(void)=schedule_hook;
    assert(hook);
    schedule_hook=NULL;
    hook();
}
static void (*pm_hook)(struct device *);
static int pm_runtime_get_sync(struct device *d) {
    d->refs++;
    if (pm_hook) pm_hook(d);
    if (d->fail_next) { int err=d->fail_next; d->fail_next=0; return err<0 ? err : -EIO; }
    return 0;
}
static void pm_runtime_put_noidle(struct device *d) {
    assert(d->refs>0);
    d->refs--;
}
static void pm_runtime_mark_last_busy(struct device *d) { (void)d; }
static void pm_runtime_put_autosuspend(struct device *d) { pm_runtime_put_noidle(d); }
int __mmc_claim_host(struct mmc_host *, atomic_t *);
static void mmc_claim_host(struct mmc_host *h) {
    assert(!__mmc_claim_host(h,NULL));
}
"""

TESTS = r"""
static struct mmc_host h;
static struct mmc_card c;
static atomic_t aborted;
static void abort_wait(void) { aborted=1; }
#ifdef CONFIG_MMC_MQ_CONTEXT
static void release_legacy(void) {
    struct task_struct *saved=current;
    current=&task1;
    mmc_put_card(&c);
    current=saved;
}
#endif
static void idle(void) {
    assert(!h.claimed && !h.claimer && h.claim_cnt==0);
#ifdef CONFIG_MMC_MQ_CONTEXT
    assert(!mmc_ctx_owner);
#endif
    assert(h.dev.refs==0 && c.dev.refs==0);
}
int main(void) {
    assert(!pthread_mutex_init(&h.lock,NULL));
    c.host=&h;
    /* Legacy nesting and try-claim remain valid. */
    mmc_get_card(&c); mmc_get_card(&c);
    assert(h.claim_cnt==2 && h.claimer==&task1);
    assert(h.dev.refs==1 && c.dev.refs==2);
    assert(mmc_try_claim_host(&h,0)==1);
    mmc_release_host(&h);
    current=&task2;
    assert(mmc_try_claim_host(&h,0)==0);
    aborted=0; schedule_hook=abort_wait;
    assert(__mmc_claim_host(&h,&aborted)==1 && h.claim_cnt==2);
    mmc_put_card(&c); mmc_put_card(&c); idle();
    /* Original legacy behavior on failed PM get is retained. */
    h.dev.fail_next=1;
    mmc_get_card(&c);
    assert(h.claimed && h.dev.refs==1);
    mmc_put_card(&c); idle();

#ifdef CONFIG_MMC_MQ_CONTEXT
    struct mmc_claim_ctx a,b;
    mmc_claim_ctx_init(&a,&c); mmc_claim_ctx_init(&b,&c);
    aborted=0;
    assert(mmc_get_card_ctx(&a,&aborted)==0);
    assert(a.active && mmc_ctx_owner==&a && !h.claimer && mmc_a32_ctx_claimed(&c));
    assert(h.claim_cnt==1 && h.dev.refs==1 && c.dev.refs==1);
    /* Pins retain both devices until last completion. */
    assert(mmc_get_card_ctx(&a,NULL)==-EBUSY);
    current=&task1;
    assert(mmc_try_claim_host(&h,0)==0);
    int old_warnings=warnings;
    mmc_put_card(&c);
    assert(warnings>old_warnings && h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_put_card_ctx(&b)==-EINVAL);
    /* Context is independent of submitter identity. */
    assert(mmc_put_card_ctx(&a)==0 && !a.active);
    assert(mmc_put_card_ctx(&a)==-EINVAL); idle();
    /* PM get failure on either card or host unwinds exactly once. */
    c.dev.fail_next=1;
    assert(mmc_get_card_ctx(&a,NULL)==-EIO && !a.active); idle();
    h.dev.fail_next=1;
    assert(mmc_get_card_ctx(&a,NULL)==-EIO && !a.active); idle();
    aborted=1;
    assert(mmc_get_card_ctx(&a,&aborted)==-EINTR); idle();
    /* Contention abort leaves task owner/pins intact. */
    mmc_get_card(&c); current=&task2;
    aborted=0; schedule_hook=abort_wait;
    assert(mmc_get_card_ctx(&b,&aborted)==-EINTR);
    assert(!b.active && h.claimer==&task1 && h.claim_cnt==1);
    assert(h.dev.refs==1 && c.dev.refs==1);
    /* Handoff after task owner releases, no stale context/task owner. */
    aborted=0; schedule_hook=release_legacy;
    assert(mmc_get_card_ctx(&b,&aborted)==0);
    assert(b.active && mmc_ctx_owner==&b && h.dev.refs==1 && c.dev.refs==1);
    current=&task1;
    assert(mmc_put_card_ctx(&b)==0); idle();
    assert(mmc_try_claim_host(&h,0)==1);
    mmc_release_host(&h); idle();
    /* Cross-context contention must not steal the first pin. */
    assert(mmc_get_card_ctx(&a,NULL)==0);
    aborted=0; schedule_hook=abort_wait;
    assert(mmc_get_card_ctx(&b,&aborted)==-EINTR);
    assert(mmc_ctx_owner==&a && a.active && !b.active);
    struct mmc_host h2 = {0}; struct mmc_card c2={.host=&h2}; struct mmc_claim_ctx c2ctx;
    assert(!pthread_mutex_init(&h2.lock,NULL)); mmc_claim_ctx_init(&c2ctx,&c2);
    assert(!mmc_a32_ctx_claimed(&c2) && mmc_a32_ctx_claimed(&c));
    assert(mmc_get_card_ctx(&c2ctx,NULL)==-EBUSY && !h2.claimed && !h2.dev.refs && !c2.dev.refs);
    mmc_get_card(&c2); assert(h2.claimed && h2.claimer==current && !mmc_a32_ctx_claimed(&c2));
    mmc_put_card(&c2); assert(!h2.claimed && mmc_ctx_owner==&a);
    assert(h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_put_card_ctx(&a)==0); idle();
    puts("context ownership, contention, abort, PM unwind: PASS");
#else
    puts("legacy nesting, contention, abort, PM refs: PASS");
#endif
    return 0;
}
"""
if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="a32-mmc-host-model-") as d:
        for use_ctx in (False, True):
            p=Path(d)/"claim.c"
            p.write_text(STUBS + "\n" + (ctx if use_ctx else "") + "\n" + body + TESTS)
            exe=Path(d)/"claim"
            args=["cc","-std=c11","-pthread","-Wall","-Wextra","-Werror",
                  "-Wno-unused-parameter","-fsanitize=undefined"]
            if use_ctx:
                args+=["-DCONFIG_MMC_MQ_CONTEXT=1"]
            subprocess.run(args+[str(p),"-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
