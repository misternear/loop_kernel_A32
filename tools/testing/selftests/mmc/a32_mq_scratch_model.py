#!/usr/bin/env python3
"""Execute #18's real final WRITE gate, MQ timer checks, PRE/POST notifier
and original claim-release callback with deterministic synthetic inputs.
No card, kernel execution, physical CMD24, or hardware validation."""
import os, subprocess, sys, tempfile
from pathlib import Path
sys.dont_write_bytecode = True
from a32_mq_lifecycle_model import STUBS, ctx, body, MORE_STUBS, types, code, TESTS

root = Path(__file__).resolve().parents[4]
def read(rel):
    return (root/rel).read_text()
def fn(src, sig):
    a = src.index(sig)
    return src[a:src.index('\n}', a)+2]
def compile_run(src, name, flags=()):
    with tempfile.TemporaryDirectory(prefix='a32-mq18-model-') as d:
        p = Path(d)/'m.c'; p.write_text(src)
        exe = Path(d)/name
        subprocess.run([os.environ.get('CC','cc'), '-std=gnu11', '-pthread',
            '-Wall','-Wextra','-Werror','-Wno-unused-parameter',
            '-Wno-unused-function','-fsanitize=undefined','-fno-sanitize-recover=all',
            *flags,str(p),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)

# Extend the existing real get/put and claim release worker test. A
# successful callback can observe neither PM reference. On failed release
# both remain and the next-generation token cannot be substituted.
rtests = TESTS.replace('static int kicks;', """
static int receipt_ok,receipt_failed;
static void got_release(void *p,u64 token,int err) {
    assert(p==&q && q.state==MMC_MQ_RELEASING && token==q.token);
    if(err) { assert(q.ctx.active && c.dev.refs==1 && h.dev.refs==1); receipt_failed++; }
    else { assert(!q.ctx.active && !c.dev.refs && !h.dev.refs); receipt_ok++; }
}
static int kicks;""").replace('assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==0);',
    'assert(mmc_mq_claim_init(&q,&c,true,kick,&q)==0); q.released=got_release;'
).replace('puts("SD eligibility', 'assert(receipt_ok>=3 && receipt_failed==1); puts("post-actual-put receipt success/failure, SD eligibility')
compile_run('#define lockdep_assert_held(x) ((void)(x))\n'+STUBS+'\n'+ctx+'\n'+body+'\n'+MORE_STUBS+'\n'+types+'\n'+code+'\n'+rtests, 'pins',
            ['-DCONFIG_MMC_MQ_CONTEXT=1','-DCONFIG_MMC_A32_SD_MQ_WRITE_PILOT=1'])

scratch=read('drivers/mmc/core/mq-write-scratch.inc')
core=read('drivers/mmc/core/core.c')
mq=read('block/blk-mq.c')
host=read('drivers/mmc/host/mediatek/ComboA/mq-pio-write.inc')
# Static integration complements executable extracted branches below.
assert 'if (!mmc_a32_write_commit(card, sector, a32_cmd24_issue_now, &cmd))' in fn(host,'static int a32_write_cmd24(')
issue_body=fn(host,'static void a32_cmd24_issue_now(')
assert issue_body.index('a32_pio_write_issued = true') < issue_body.index('sdc_send_cmd(')
assert not any(x in issue_body for x in ('mutex_', 'spin_lock', 'gpio_', 'msleep', 'schedule'))
dispatch=fn(scratch,'static blk_status_t pilot_scratch_queue_rq(')
assert dispatch.index('mmc_mq_terminal_arm(') < dispatch.index('blk_mq_start_request(') < dispatch.index('pilot_write_transaction(')
submit=fn(scratch,'static int pilot_scratch_submit(')
assert submit.index('submit_bio(bio)') < submit.index('wait_event(')
assert 'device_add_disk(' not in fn(scratch,'void mmc_pilot_write_register(')

stub=r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define CONFIG_MMC_A32_SD_MQ_WRITE_PILOT 1
#define CONFIG_MMC_A32_MQ_PILOT 1
#define CONFIG_PM_SLEEP 1
#define __maybe_unused
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p,v) (*(p)=(v))
#define BIT(n) (1UL<<(n))
#define REQ_ATOM_STARTED 0
#define REQ_ATOM_COMPLETE 1
#define time_before(a,b) ((long)((a)-(b))<0)
#define container_of(p,t,f) ((t*)((char*)(p)-offsetof(t,f)))
#define DECLARE_WAIT_QUEUE_HEAD(n) int n=0
#define notifier_from_errno(x) (x)
#define dev_warn(...) ((void)0)
typedef uint64_t u64;
typedef uint32_t u32;
typedef unsigned char u8;
struct lock {int level;};
static struct lock *stack[4];static int depth;
static void take(struct lock *l){assert(depth<3 && (!depth||stack[depth-1]->level<l->level));stack[depth++]=l;}
static void drop(struct lock *l){assert(depth>0 && stack[depth-1]==l);depth--;}
#define spin_lock take
#define spin_unlock drop
#define spin_lock_irqsave(l,f) do{(f)=depth;take(l);}while(0)
#define spin_unlock_irqrestore(l,f) do{drop(l);assert((f)==(unsigned)depth);}while(0)
#define lockdep_assert_held(l) assert(depth && stack[depth-1]==(l))
static void (*drain_hook)(void);
static int wakes,waits,detects,cancelled,fences;
#define wake_up_all(q) do{(void)(q);wakes++;}while(0)
#define wait_event(q,c) do{(void)(q);while(!(c)){assert(!depth && drain_hook);void(*f)(void)=drain_hook;drain_hook=NULL;waits++;f();}}while(0)
enum {PM_HIBERNATION_PREPARE=1,PM_SUSPEND_PREPARE,PM_RESTORE_PREPARE,PM_POST_SUSPEND,PM_POST_HIBERNATION,PM_POST_RESTORE};
struct mmc_host; struct notifier_block{int dummy;}; struct bus{int (*pre_suspend)(struct mmc_host*);void (*remove)(struct mmc_host*);};
struct mmc_card{bool suspended,removed;};
struct mmc_host{struct lock lock;struct mmc_card*card;bool rescan_disable,detect_change,trigger_card_event;struct notifier_block pm_notify;int detect,pm_flags;struct bus*bus_ops;};
struct request{unsigned long atomic_flags,deadline;};
struct claim{int ctx;};
struct term{struct lock lock;struct request*rq;int state;u64 token;};
struct mmc_a32_scratch{struct lock lock;bool active,blocked,cancelled,committed,started;u64 epoch;int wait;};
struct queue{struct mmc_card*card;};
struct mmc_a32_pilot{struct queue*mq;struct claim claim;struct term term;int mode;bool quarantined,media_failed;struct mmc_a32_scratch*scratch;};
static struct mmc_card card;
static struct mmc_host h,other;
static struct mmc_a32_scratch s;
static struct mmc_a32_pilot p; static struct queue q; static struct request rq;
static int task,alien, *current=&task,*a32_write_task;
static struct mmc_a32_pilot *a32_write_owner;
static struct request *a32_write_rq;
static u64 a32_write_token;
static int typedctx,mmio;
static unsigned long jiffies;
static struct mmc_host *a32_pilot_pm_host,*a32_pilot_prepare_host;
static struct mmc_host *cardhost; /* test-only copy of the synthetic card.host */
#define mmc_card_removed(c) ((c)->removed)
#define mmc_card_suspended(c) ((c)->suspended)
enum{PILOT_OPEN,PILOT_PAUSING,PILOT_DYING,MMC_TERM_LIVE,MMC_TERM_TIMER_OWNED};
static int pilot_write_lba_ok(u32 n){return n==4096;}
static int mmc_a32_write_ctx_locked(struct mmc_host*mh,int*ctx){lockdep_assert_held(&mh->lock);return ctx==&p.claim.ctx && typedctx;}
static int mmc_a32_pilot_host_selected(struct mmc_host*mh){return mh==a32_pilot_pm_host;}
static struct mmc_a32_scratch *pilot_scratch(struct mmc_a32_pilot*pp){return pp->scratch;}
static void pilot_fence(struct mmc_a32_pilot*pp);
static void cancel_delayed_work_sync(int *x){cancelled++;}
static int mmc_card_is_removable(struct mmc_host*x){return 1;}
static void mmc_claim_host(struct mmc_host*x){assert(0);}
static void mmc_detach_bus(struct mmc_host*x){assert(0);}
static void mmc_power_off(struct mmc_host*x){assert(0);}
static void mmc_release_host(struct mmc_host*x){assert(0);}
static void mmc_schedule_delayed_work(int *d,int delay){assert(!depth);detects++;}
static void _mmc_detect_change(struct mmc_host*mh,int d,bool w){detects++;mh->detect_change=true;}
"""
stub=stub.replace('struct mmc_card{bool', 'struct mmc_card{struct mmc_host*host;bool').replace('static struct mmc_host *cardhost; /* test-only copy of the synthetic card.host */','')
# Actual source code only (no substitutions in the functions under test).
parts=[stub, scratch[scratch.index('static DECLARE_WAIT_QUEUE_HEAD('):scratch.index('void mmc_a32_scratch_close_epoch_locked(')],
       fn(mq,'bool blk_mq_a32_write_window(')]
for sig in ['void mmc_a32_scratch_close_epoch_locked(', 'static unsigned int scratch_receipt_for(',
            'int mmc_a32_scratch_pm_wait(', 'static void pilot_scratch_wake_fence(',
            'static void pilot_scratch_released(', 'bool mmc_a32_write_commit(']:
    parts.append(fn(scratch,sig))
for sig in ['static void __maybe_unused mmc_a32_pilot_prepare_sleep(', 'static bool mmc_a32_pilot_post_sleep(',
            'static int mmc_pm_notify(']:
    parts.append(fn(core,sig))
parts.append(r"""
static void pilot_fence(struct mmc_a32_pilot*pp){pp->quarantined=true;fences++;pilot_scratch_wake_fence(pp);}
static void reset(void){
 assert(!depth);memset(&p,0,sizeof(p));memset(&s,0,sizeof(s));memset(&h,0,sizeof(h));memset(&other,0,sizeof(other));
 memset(&card,0,sizeof(card));h.lock.level=other.lock.level=1;s.lock.level=2;p.term.lock.level=3;
 p.mq=&q;q.card=&card;card.host=&h;h.card=&card;p.scratch=&s;
 p.mode=PILOT_OPEN;p.term.rq=a32_write_rq=&rq;p.term.token=a32_write_token=41;p.term.state=MMC_TERM_LIVE;
 s.started=s.active=true;rq.atomic_flags=BIT(REQ_ATOM_STARTED);jiffies=90;rq.deadline=91;
 a32_scratch_pm_epoch=s.epoch=1;a32_pilot_pm_host=&h;a32_pilot_prepare_host=NULL;a32_scratch_pm_host=NULL;
 a32_scratch_receipt=RECEIPT_NONE;a32_scratch_pm_token=0;typedctx=1;
 a32_write_owner=&p;a32_write_task=current=&task;mmio=waits=wakes=detects=cancelled=fences=0;drain_hook=NULL;
}
static void issue(void *arg){
 assert(arg==&s && depth==3 && stack[0]==&h.lock && stack[1]==&s.lock && stack[2]==&p.term.lock);
 assert(s.committed && a32_scratch_receipt==RECEIPT_WAIT && a32_scratch_pm_host==&h);mmio++;
}
static bool gate(void){return mmc_a32_write_commit(&card,4096,issue,&s);}
static void complete(void){assert(!depth);pilot_scratch_released(&p,41,0);}
static void lose(void){assert(!depth);pilot_scratch_released(&p,41,-EIO);}
static void hostfail(void){assert(!depth);pilot_fence(&p);}
int main(void){
 for(int i=0;i<24;i++){reset();switch(i){
 case 0:a32_write_owner=NULL;break;case 1:current=&alien;break;case 2:q.card=NULL;break;
 case 3:p.scratch=NULL;break;case 4:a32_write_rq=NULL;break;case 5:a32_write_token=0;break;
 case 6:typedctx=0;break;case 7:h.card=NULL;break;case 8:card.removed=true;break;
 case 9:h.rescan_disable=true;break;case 10:h.detect_change=true;break;case 11:h.trigger_card_event=true;break;
 case 12:a32_pilot_pm_host=&other;break;case 13:s.active=false;break;case 14:s.blocked=true;break;
 case 15:s.cancelled=true;break;case 16:s.epoch--;break;case 17:s.started=false;break;
 case 18:p.mode=PILOT_PAUSING;break;case 19:p.quarantined=true;break;case 20:p.media_failed=true;break;
 case 21:card.suspended=true;break;case 22:p.term.rq=NULL;break;case 23:p.term.token++;break;}
 assert(!gate()&&!mmio&&!s.committed&&a32_scratch_receipt==RECEIPT_NONE);}
 for(int fl=0;fl<4;fl++)for(int tm=0;tm<2;tm++)for(int dt=-2;dt<=2;dt++)for(int wrap=0;wrap<2;wrap++){
  reset();rq.atomic_flags=fl;p.term.state=tm?MMC_TERM_TIMER_OWNED:MMC_TERM_LIVE;
  rq.deadline=wrap?0:100;jiffies=rq.deadline+(unsigned long)dt;
  bool ok=(fl==BIT(REQ_ATOM_STARTED)&&!tm&&dt<0);
  assert(gate()==ok && mmio==ok && s.committed==ok);
  assert(rq.atomic_flags==(unsigned long)fl && rq.deadline==(unsigned long)(wrap?0:100));
  assert(!mmio||!gate());}
 reset();assert(!mmc_a32_write_commit(&card,4097,issue,&s) && !mmc_a32_write_commit(&card,4096,NULL,&s));
 assert(gate()&&!gate()&&mmio==1);pilot_scratch_released(&p,40,0);assert(a32_scratch_receipt==RECEIPT_WAIT);
 assert(!mmc_a32_scratch_pm_wait(&other,false));drain_hook=complete;
 assert(!mmc_pm_notify(&h.pm_notify,PM_SUSPEND_PREPARE,NULL));assert(waits==1&&cancelled==1&&!detects&&h.rescan_disable);
 assert(a32_scratch_receipt==RECEIPT_DONE&&!gate());assert(!mmc_pm_notify(&h.pm_notify,PM_POST_SUSPEND,NULL));
 assert(detects==1&&!h.rescan_disable);
 reset();assert(gate());drain_hook=lose;assert(mmc_pm_notify(&h.pm_notify,PM_RESTORE_PREPARE,NULL)==-EBUSY);
 assert(a32_scratch_receipt==RECEIPT_UNCERTAIN&&fences&&!detects&&h.rescan_disable);
 complete();assert(a32_scratch_receipt==RECEIPT_UNCERTAIN);
 assert(!mmc_pm_notify(&h.pm_notify,PM_POST_RESTORE,NULL)&&!detects&&h.rescan_disable);
 reset();assert(gate());drain_hook=complete;assert(!mmc_pm_notify(&h.pm_notify,PM_POST_SUSPEND,NULL));
 assert(waits==1&&detects==1&&h.detect_change&&a32_scratch_receipt==RECEIPT_DONE);
 reset();assert(gate());drain_hook=hostfail;assert(!mmc_pm_notify(&h.pm_notify,PM_POST_HIBERNATION,NULL));
 assert(waits==1&&!detects&&h.rescan_disable&&a32_scratch_receipt==RECEIPT_UNCERTAIN);
 reset();assert(!mmc_pm_notify(&h.pm_notify,PM_HIBERNATION_PREPARE,NULL));assert(!gate()&&!mmio);
 assert(!mmc_pm_notify(&h.pm_notify,PM_POST_HIBERNATION,NULL)); h.detect_change=false;
 assert(!gate()&&!s.committed); /* stale queued bio stays invalid after a later normal scan */
 reset();assert(gate());drain_hook=complete;assert(!mmc_a32_scratch_pm_wait(&h,true)&&waits==1);
 puts("PASS: extracted final CMD24 commit, 24 admission denials, 80 real-flag/deadline/wrap cases, pre-freezer/POST/epoch/quarantine/shutdown and original post-PM release receipts");
}
""")
compile_run('\n'.join(parts),'commit')

# Exercise exact queue_rq request/bio/disk/vector matching. This harness
# invokes the production queue_rq in process context with the modeled block
# lifecycle. Production ARM objects supply the actual implementation; no
# physical media or real scheduler or PM execution is asserted here.
stub2=r"""
#include <assert.h>
#include <stdbool.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define CONFIG_BLK_INLINE_ENCRYPTION 1
#define CONFIG_MTK_HW_FDE 1
typedef uint64_t u64; typedef unsigned char u8; typedef int blk_status_t;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define smp_load_acquire(p) (*(p))
#define WARN_ON_ONCE(x) (x)
#define GENHD_FL_UP 0x20
#define A32_WRITE_PATTERN_BYTES 32
#define A32_SCRATCH_OPF 0x953
#define CONFIG_MMC_A32_SD_WRITE_LBA 4096
#define BLK_STS_IOERR 1
#define BLK_STS_OK 0
#define dev_info(...) ((void)0)
struct disk{unsigned flags;int devt,cap;};
struct page{unsigned char bytes[512];};
struct bio_vec{struct page*bv_page;int bv_offset,bv_len;};
struct req_iterator{int i;};
struct bio{struct disk*bi_disk;int bi_partno;struct bio*bi_next;int bi_opf;struct{int bi_sector,bi_size;}bi_iter;int integrity,bi_crypt_context,bi_hw_fde;};
struct request{void*q;struct disk*rq_disk;struct bio*bio,*biotail;int cmd_flags,pos,bytes,n;struct bio_vec v[2];u64 pdu;};
#define disk_devt(d) ((d)->devt)
#define get_capacity(d) ((d)->cap)
#define blk_rq_pos(r) ((r)->pos)
#define blk_rq_bytes(r) ((r)->bytes)
#define bio_integrity(b) ((b)->integrity)
#define rq_for_each_segment(vv,r,i) for((i).i=0;(i).i<(r)->n && ((vv)=(r)->v[(i).i],1);(i).i++)
#define kmap_atomic(p) ((p)->bytes)
#define kunmap_atomic(p) ((void)(p))
#define blk_mq_rq_to_pdu(r) (&(r)->pdu)
struct mmc_a32_scratch{struct disk*disk;bool active,claimed,started;struct bio*bio;struct page*page;int dispatched;u8 original[32],guard[32],pattern[32];int*desc;};
struct mq{int*queue,*card;};
struct mmc_a32_pilot{struct mmc_a32_scratch*scratch;struct mq*mq;int claim,term;u8 stage[4096];};
static int *c;static struct mmc_a32_pilot p;static struct mq q;static struct mmc_a32_scratch s;
static struct request rq;static struct disk d,other;static struct bio bio,clone;static struct page pg;
static int gates,at,identity,begins,ends,arms,starts,work,retired,quarantines,berr,aerr,hold,terr,failgate,efail,rfail,st,bytecount;
static struct mmc_a32_scratch *pilot_scratch(struct mmc_a32_pilot*x){return x->scratch;}
static bool pilot_scratch_gate(struct mmc_a32_pilot*x,struct mmc_a32_scratch*y){return ++at!=failgate && gates;}
static bool pilot_write_identity(int*x){return identity;}
static int atomic_cmpxchg(int*x,int o,int n){int prev=*x;if(prev==o)*x=n;return prev;}
static int mmc_mq_claim_begin(int*x,u64*t){begins++;*t=15;return berr;}
static int mmc_mq_claim_end(int*x,u64 t){assert(t==15);ends++;return efail;}
static int mmc_mq_terminal_arm(int*x,struct request*r,u64 t){assert(begins==1 && r==&rq && t==15);arms++;return aerr;}
static void blk_mq_start_request(struct request*r){assert(r->pdu==15&&s.started&&arms==1);starts++;}
static int pilot_write_transaction(struct mmc_a32_pilot*x,int*desc,u8*a,u8*b,u8*z,struct request*r,u64 t,bool*retain){
 assert(starts==1 && r==&rq && t==15&&!memcmp(x->stage+512,pg.bytes,512));work++;*retain=hold;return terr;}
static void pilot_fence(struct mmc_a32_pilot*x){quarantines++;}
static int mmc_mq_terminal_retire(int*x,struct request*r,u64 t,int status,int n){assert(work&&t==15&&r==&rq);retired++;st=status;bytecount=n;return rfail;}
"""
stub2=stub2.replace('#define rq_for_each_segment(vv,r,i) for((i).i=0;(i).i<(r)->n && ((vv)=(r)->v[(i).i],1);(i).i++)',
                    '#define rq_for_each_segment(vv,r,it) for((it).i=0;(it).i<(r)->n && ((vv)=(r)->v[(it).i],1);(it).i++)')
tests2=r"""
static void reset2(void){
 static int queue,card;
 memset(&s,0,sizeof(s));memset(&p,0,sizeof(p));memset(&d,0,sizeof(d));memset(&rq,0,sizeof(rq));memset(&bio,0,sizeof(bio));memset(&clone,0,sizeof(clone));
 c=&card;q.card=c;q.queue=&queue;p.mq=&q;p.scratch=&s;s.disk=&d;s.bio=&bio;s.page=&pg;s.active=true;d.cap=1;
 rq.q=&queue;rq.rq_disk=&d;rq.bio=rq.biotail=&bio;rq.cmd_flags=bio.bi_opf=A32_SCRATCH_OPF;rq.bytes=bio.bi_iter.bi_size=512;
 bio.bi_disk=&d;rq.n=1;rq.v[0]=(struct bio_vec){&pg,0,512};
 for(int i=0;i<32;i++)s.pattern[i]=(unsigned char)(i+11);for(int i=0;i<512;i++)pg.bytes[i]=s.pattern[i%32];
 gates=identity=1;at=begins=ends=arms=starts=work=retired=quarantines=berr=aerr=hold=terr=failgate=efail=rfail=st=bytecount=0;
}
int main(void){
 for(int i=0;i<26;i++){reset2();switch(i){
 case 0:p.scratch=NULL;break;case 1:s.bio=NULL;break;case 2:s.active=false;break;case 3:rq.q=NULL;break;
 case 4:rq.rq_disk=&other;break;case 5:rq.bio=&clone;break;case 6:rq.biotail=&clone;break;case 7:bio.bi_disk=&other;break;
 case 8:bio.bi_partno=1;break;case 9:bio.bi_next=&clone;break;case 10:d.flags=GENHD_FL_UP;break;case 11:d.devt=1;break;
 case 12:d.cap=2;break;case 13:rq.cmd_flags^=1;break;case 14:bio.bi_opf^=1;break;case 15:rq.pos=1;break;
 case 16:bio.bi_iter.bi_sector=1;break;case 17:rq.bytes=511;break;case 18:bio.bi_iter.bi_size=511;break;
 case 19:bio.integrity=1;break;case 20:bio.bi_crypt_context=1;break;case 21:bio.bi_hw_fde=1;break;
 case 22:rq.v[0].bv_page=NULL;break;case 23:rq.v[0].bv_offset=1;break;case 24:rq.v[0].bv_len=511;break;
 case 25:rq.n=0;break;}
 assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&!begins&&!work&&!s.dispatched);}
 reset2();rq.n=2;rq.v[1]=rq.v[0];assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&!s.dispatched);
 for(int i=0;i<512;i++){reset2();pg.bytes[i]^=1;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&!s.dispatched&&!work);}
 reset2();assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_OK&&work==1&&retired==1&&st==0&&bytecount==512);
 assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&work==1); /* no second write */
 reset2();identity=0;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&!begins&&!starts);
 reset2();berr=-EAGAIN;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&!starts&&!arms&&!ends);
 reset2();failgate=2;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&begins==1&&ends==1&&!starts);
 reset2();failgate=2;efail=1;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&quarantines&&!starts);
 reset2();aerr=1;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_IOERR&&quarantines&&!starts);
 reset2();hold=1;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_OK&&work&&quarantines&&!retired&&!ends);
 reset2();terr=-EIO;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_OK&&retired&&st==BLK_STS_IOERR&&bytecount==0);
 reset2();rfail=1;assert(pilot_scratch_queue_rq(&p,&rq)==BLK_STS_OK&&retired&&quarantines);
 puts("PASS: extracted private queue_rq, 27 invalid request/bio/vector/target shapes, all 512 changed bytes refused, single dispatch, no retry, failed arm/release/retirement and quarantine");
}
"""
compile_run(stub2+fn(scratch,'static bool pilot_scratch_request_ok(')+'\n'+
            fn(scratch,'static blk_status_t pilot_scratch_queue_rq(')+tests2, 'dispatch', ['-Wno-misleading-indentation'])
