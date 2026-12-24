#!/usr/bin/env python3
"""Model 4.14 timer and completion ownership with actual gated source.

Uses deterministic interleavings and stubs, not kernel IRQ/timeout tests.
"""
from pathlib import Path
import subprocess
import tempfile
import sys

sys.dont_write_bytecode = True
from a32_claim_model import ROOT, STUBS, body, ctx
from a32_mq_lifecycle_model import MORE_STUBS, types, code

hdr = (ROOT / "drivers/mmc/core/mq-terminal.h").read_text()
term_types = hdr[hdr.index("enum mmc_mq_terminal_state {"):hdr.rindex("#endif\n#endif")]
src = (ROOT / "drivers/mmc/core/mq-terminal.c").read_text()
term_code = src[src.index("static void mmc_mq_terminal_work("):src.rindex("#endif")]
blk = (ROOT / "block/blk-mq.c").read_text()
blk_code = blk[blk.index("void blk_mq_complete_request(struct request *rq)"):
               blk.index("int blk_mq_request_started(struct request *rq)")]

TERMINAL_STUBS = r"""
typedef int64_t s64;
typedef int64_t atomic64_t;
#define atomic64_read(x) (*(x))
#define atomic64_set(x,y) (*(x)=(y))
static int64_t atomic64_cmpxchg(atomic64_t *v,int64_t from,int64_t to) {
    int64_t prev=*v;
    if (prev==from) *v=to;
    return prev;
}
typedef int blk_status_t;
#define BLK_STS_OK 0
#define BLK_STS_TIMEOUT 2
#define BLK_STS_IOERR 10
enum blk_eh_timer_return { BLK_EH_HANDLED, BLK_EH_RESET_TIMER, BLK_EH_NOT_HANDLED };
enum { REQ_ATOM_STARTED, REQ_ATOM_COMPLETE };
#define unlikely(x) (x)
#define test_bit(n,p) (!!(*(p)&(1UL<<(n))))
struct request_queue { bool fake_timeout; };
struct request {
    struct request_queue *q;
    unsigned long atomic_flags;
    unsigned int bytes;
    bool ended;
    unsigned int accounted;
    blk_status_t result;
    u64 token;
};
static bool blk_should_fake_timeout(struct request_queue *q) { return q->fake_timeout; }
static bool blk_mark_rq_complete(struct request *rq) {
    bool old=test_bit(REQ_ATOM_COMPLETE,&rq->atomic_flags);
    rq->atomic_flags|=1UL<<REQ_ATOM_COMPLETE;
    return old;
}
static unsigned int blk_rq_bytes(struct request *rq) {
    assert(!rq->ended);
    return rq->bytes;
}
static void blk_mq_end_request(struct request *rq,blk_status_t status) {
    assert(!rq->ended && rq->accounted==1);
    rq->ended=true; rq->result=status;
    rq->atomic_flags=0;
}
"""
BLOCK_STUB = r"""
static struct mmc_mq_terminal term;
static void __blk_mq_complete_request(struct request *rq) {
    assert(!rq->ended && rq->accounted==0);
    rq->accounted++;
    mmc_mq_terminal_complete(&term,rq,rq->token);
}
"""
TESTS = r"""
static struct mmc_host h;
static struct mmc_card c;
static struct mmc_mq_claim claim;
static struct request_queue bq;
static struct request rq;
static int kicks, pubs;
static void publish(struct request *r) { assert(r == &rq && !r->ended && claim.state == MMC_MQ_ACTIVE); pubs++; }
static void kick(void *x) { (void)x; kicks++; }
static u64 start(void) {
    u64 t;
    pubs=0;
    assert(mmc_mq_claim_begin(&claim,&t)==0);
    rq=(struct request){.q=&bq,.bytes=512,.token=t};
    assert(mmc_mq_terminal_arm(&term,&rq,t)==0);
    rq.atomic_flags=1UL<<REQ_ATOM_STARTED;
    return t;
}
static bool timer_mark(void) {
    return test_bit(REQ_ATOM_STARTED,&rq.atomic_flags) &&
           !blk_mark_rq_complete(&rq);
}
static void timer_callback(enum blk_eh_timer_return expected) {
    enum blk_eh_timer_return r=mmc_mq_terminal_timeout(&term,&rq,rq.token);
    assert(r==expected);
    if(r==BLK_EH_HANDLED) __blk_mq_complete_request(&rq);
    else assert(r==BLK_EH_NOT_HANDLED);
}
static void finish(blk_status_t status) {
    flush_work(&term.finish);
    assert(rq.ended && rq.accounted==1 && rq.result==status);
    assert(pubs == (status == BLK_STS_OK));
    assert(term.state==MMC_TERM_IDLE && claim.state==MMC_MQ_RELEASING);
    flush_work(&claim.release);
    assert(claim.state==MMC_MQ_IDLE && !h.claimed);
    assert(!h.dev.refs && !c.dev.refs);
}
int main(void) {
    u64 t,old;
    assert(!pthread_mutex_init(&h.lock,NULL));
    c.host=&h; c.type=1;
    assert(mmc_mq_claim_init(&claim,&c,true,kick,NULL)==0);
    mmc_mq_terminal_init(&term,&claim);
    term.publish = publish;

    /* Normal completion wins atomic marking; timer must not run. */
    t=start();
    mmc_mq_terminal_complete(&term,&rq,t); /* invalid early callback */
    assert(atomic64_read(&term.completion_gate)==(s64)t && !term.finish.pending);
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==0);
    assert(!timer_mark());
    mmc_mq_terminal_complete(&term,&rq,t); /* duplicate callback coalesces */
    finish(BLK_STS_OK); old=t;

    /* Timer marked first, retirement precedes timeout callback. */
    t=start(); assert(t!=old && timer_mark());
    current=&task2;
    /* An old callback paused after pointer/token checks must not steal
     * the new generation's completion gate. */
    assert(atomic64_cmpxchg(&term.completion_gate,(s64)old,0)==(s64)t);
    assert(atomic64_read(&term.completion_gate)==(s64)t);
    assert(mmc_mq_terminal_retire(&term,&rq,old,BLK_STS_OK,512)==-EINVAL);
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==0);
    assert(!rq.accounted && !rq.ended && !term.finish.pending);
    timer_callback(BLK_EH_HANDLED);
    finish(BLK_STS_OK);

    /* Callback wins terminal ownership; no end until real retirement. */
    t=start(); assert(timer_mark());
    timer_callback(BLK_EH_NOT_HANDLED);
    assert(term.state==MMC_TERM_TIMER_OWNED && !rq.ended);
    assert(!term.finish.pending && h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_mq_terminal_drain(&term)==-EBUSY);
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==0);
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==-EINVAL);
    finish(BLK_STS_TIMEOUT);

    /* Fake timeout suppresses normal completion only; timer handles retired. */
    bq.fake_timeout=true;
    t=start();
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==0);
    assert(!rq.accounted && timer_mark());
    timer_callback(BLK_EH_HANDLED);
    finish(BLK_STS_OK);
    t=start(); assert(timer_mark()); timer_callback(BLK_EH_NOT_HANDLED);
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_IOERR,0)==0);
    finish(BLK_STS_TIMEOUT);
    bq.fake_timeout=false;

    /* No false success for short transfers. */
    t=start();
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,256)==0);
    finish(BLK_STS_IOERR);

    /* Missing timer ownership flags fail closed, retaining old claim. */
    t=start(); assert(timer_mark()); timer_callback(BLK_EH_NOT_HANDLED);
    rq.atomic_flags=1UL<<REQ_ATOM_STARTED; /* model injects invalid mark */
    assert(mmc_mq_terminal_retire(&term,&rq,t,BLK_STS_OK,512)==-EIO);
    assert(term.state==MMC_TERM_FAILED && !rq.ended && !rq.accounted);
    assert(h.dev.refs==1 && c.dev.refs==1);
    assert(mmc_mq_terminal_drain(&term)==-EBUSY);
    /* Model-only cleanup, real failed queue must remain quarantined. */
    assert(mmc_mq_claim_end(&claim,t)==0);
    flush_work(&claim.release);
    assert(!h.dev.refs && !c.dev.refs);
    puts("normal/timer ownership, fake timeout, short transfer, quarantine: PASS");
    return 0;
}
"""
with tempfile.TemporaryDirectory(prefix="a32-mq-terminal-") as d:
    p=Path(d)/"term.c"
    p.write_text(STUBS+"\n"+ctx+"\n"+body+"\n"+MORE_STUBS+"\n"+types+"\n"+code+
                 "\n"+TERMINAL_STUBS+"\n"+term_types+"\n"+BLOCK_STUB+"\n"+blk_code+
                 "\n"+term_code+"\n"+TESTS)
    exe=Path(d)/"term"
    subprocess.run(["cc","-std=c11","-pthread","-Wall","-Wextra","-Werror",
                    "-Wno-unused-parameter","-fsanitize=undefined",
                    "-DCONFIG_MMC_MQ_CONTEXT=1",str(p),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
