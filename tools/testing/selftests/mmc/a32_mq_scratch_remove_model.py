#!/usr/bin/env python3
"""Exercise the driver's real scratch unregister and the old blk-mq
unquiesce ordering against an offline kernfs/queue scheduler shim. Without
the fix, a submitted but not-started bio on an already quiesced queue blocks
the same remover which would unquiesce it. Not a device or hotplug test."""
from pathlib import Path
import argparse, os, subprocess, tempfile
ap=argparse.ArgumentParser()
ap.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[4])
ap.add_argument('--overlay',type=Path,default=None)
ap.add_argument('--expect-old-deadlock',action='store_true')
a=ap.parse_args()
def src(name):
    if a.overlay and (a.overlay/name).exists(): return (a.overlay/name).read_text()
    return (a.root/name).read_text()
def fn(code,decl):
    x=code.index(decl);return code[x:code.index('\n}',x)+2]
pilot=src('drivers/mmc/core/mq-pilot.c')
rem=fn(pilot,'void mmc_pilot_remove(')
assert rem.index('WRITE_ONCE(p->mode, PILOT_DYING)')<rem.index('mmc_mq_claim_stop_begin(')<rem.index('pilot_write_unregister(')<rem.index('blk_mq_quiesce_queue(')
assert rem.index('blk_cleanup_queue(')<rem.index('pilot_scratch_cleanup(')
scratch=src('drivers/mmc/core/mq-write-scratch.inc')
assert 'pilot_admission(p) == GATE_READY' in fn(scratch,'static bool pilot_scratch_gate(')
assert 'ret = mmc_mq_claim_begin(' in fn(scratch,'static blk_status_t pilot_scratch_queue_rq(')
assert 'PILOT_DYING' in fn(pilot,'static enum pilot_gate pilot_admission(')
blk=src('block/blk-mq.c')
assert 'blk_mq_end_request(rq, BLK_STS_IOERR)' in fn(blk,'bool blk_mq_dispatch_rq_list(')
assert 'wait_event' in fn(src('fs/kernfs/dir.c'),'static void kernfs_drain(')
assert 'blk_mq_hctx_stopped(hctx) || blk_queue_quiesced(q)' in src('block/blk-mq-sched.c')
stub=r"""
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
enum { IDLE, ARMING, QUEUED, RUNNING, ENDED, RETAINED };
enum { ALL_DONE=0, SYSFS_CYCLE=1, INTENTIONAL_FENCE=2 };
enum { QUEUE_FLAG_QUIESCED=1 };
struct request_queue { int quiesced; int lock; int *queue_lock; };
struct gendisk { int dev; };
struct mmc_a32_scratch { int lock, blocked, arm_registered, status_registered, retained,active; };
struct mmc_a32_pilot { int quarantined; struct {int drain;} claim; struct mmc_queue {struct request_queue*queue;}*mq; };
static struct request_queue q;
static struct mmc_queue mq;
static struct gendisk disk;
static struct mmc_a32_scratch scratch;
static struct mmc_a32_pilot pilot;
static int state,stopping,dying,issued,failio,registered,opportunities,closes,stale_seen,tags;
static jmp_buf wait_result;
static int dev_attr_mq_scratch_write_once,dev_attr_mq_scratch_status;
#define WRITE_ONCE(a,b) ((a)=(b))
#define READ_ONCE(a) (a)
#define spin_lock_irqsave(l,f) do {(f)=0;assert(!*(l));*(l)=1;}while(0)
#define spin_unlock_irqrestore(l,f) do {(void)(f);assert(*(l));*(l)=0;}while(0)
#define spin_lock_irq(l) do{assert(!*(l));*(l)=1;}while(0)
#define spin_unlock_irq(l) do{assert(*(l));*(l)=0;}while(0)
#define wait_event(w,c) do{(void)(w);assert(!(c)&&pilot.quarantined);longjmp(wait_result,INTENTIONAL_FENCE);}while(0)
static void queue_flag_clear(int flag,struct request_queue *qq){assert(qq==&q&&flag==QUEUE_FLAG_QUIESCED&&q.lock);q.quiesced=0;}
static void blk_mq_run_hw_queues(struct request_queue *qq,bool async){assert(qq==&q&&async&&!q.lock);opportunities++;}
static int *disk_to_dev(struct gendisk *d){assert(d==&disk);return &d->dev;}
static struct mmc_a32_scratch *pilot_scratch(struct mmc_a32_pilot *p){return registered?&scratch:NULL;}
static void pilot_fence(struct mmc_a32_pilot *p){p->quarantined=1;}
static void device_remove_file(int *dev,int *what){
 assert(dev==&disk.dev&&!scratch.lock&&scratch.blocked&&dying&&stopping);closes++;
 if(what!=&dev_attr_mq_scratch_write_once)return;
 if(state==ARMING){/* The last admission or claim stops this task before MMIO. */failio++;}
 if(state==QUEUED){
    if(q.quiesced) {stale_seen++; longjmp(wait_result,SYSFS_CYCLE);}
    /* The real driver sees blocked + DYING + stopping. Block error/endio
     * belongs to normal dispatch; do not fake a completion in removal. */
    if (!dying && !stopping && !scratch.blocked) issued++;else failio++;state=ENDED;
 }
 if(state==RUNNING){/* Original completion owns the tag and remains pinned. */assert(tags==1);tags--;state=ENDED;}
 if(state==RETAINED){scratch.retained=1;}
 scratch.active=0;
}
"""
end=r"""
int main(void) {
 int old=EXPECT_OLD,cycles=0,retains=0,normal=0;
 for(int st=IDLE;st<=RETAINED;st++)for(int qd=0;qd<2;qd++)for(int av=0;av<3;av++){
   if(st!=IDLE&&av!=2)continue;
   memset(&scratch,0,sizeof(scratch));memset(&q,0,sizeof(q));memset(&pilot,0,sizeof(pilot));
   q.queue_lock=&q.lock;q.quiesced=qd;mq.queue=&q;pilot.mq=&mq;
   registered=av!=0;scratch.status_registered=registered;scratch.arm_registered=av==2;
   scratch.active=st!=IDLE&&st!=ENDED;state=st;dying=stopping=1;issued=failio=opportunities=closes=stale_seen=0;tags=st==RUNNING?1:0;
   int outcome=setjmp(wait_result);
   if(!outcome)pilot_write_unregister(&pilot,&disk);
   if(st==RETAINED){assert(outcome==INTENTIONAL_FENCE&&pilot.quarantined);retains++;}
   else if(old&&st==QUEUED&&qd){assert(outcome==SYSFS_CYCLE&&stale_seen);cycles++;}
   else{assert(outcome==ALL_DONE&&!tags);assert(closes==av);normal++;}
   assert(!issued);
   if(av==2&&!old)assert(opportunities==1&&!q.quiesced);
   if(st==QUEUED && !(old&&qd))assert(failio==1&&state==ENDED);
 }
 assert(cycles==old&&retains==2);
 printf("source teardown: %d ordinary paths exit; %d deliberate quarantine paths; %d unintended pending-bio drain cycle(s); no new issue\n",normal,retains,cycles);return 0;
}
"""
program=stub+'\n'+fn(blk,'void blk_mq_unquiesce_queue(')+'\n'+fn(scratch,'static void pilot_write_unregister(')+'\n'+end
with tempfile.TemporaryDirectory(prefix='a32-mq-remove-') as d:
    pc=Path(d)/'remove.c'; pc.write_text(program)
    exe=Path(d)/'remove'
    subprocess.run([os.environ.get('CC','cc'),'-std=gnu11','-Werror','-Wall','-Wextra','-Wno-unused-parameter','-Wno-unused-function','-fsanitize=undefined','-fno-sanitize-recover=all',f'-DEXPECT_OLD={int(a.expect_old_deadlock)}',str(pc),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
