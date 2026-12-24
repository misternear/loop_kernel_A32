#!/usr/bin/env python3
"""Exercise the A32 read-only pilot's publication rollback, PM and detach.

Extracts its real 4.14 C branches. The stubs model the local genhd reference
contract (extra queue reference only after registration), not physical media.
"""
import os
import subprocess
import tempfile
from pathlib import Path

R = Path(__file__).resolve().parents[4]
blk = (R / 'drivers/mmc/core/block.c').read_text()
pilot = (R / 'drivers/mmc/core/mq-pilot.c').read_text()


def function(src, sig):
    a = src.index(sig)
    return src[a:src.index('\n}', a) + 2]


def selected_branch(src, sig):
    body = function(src, sig)
    i = body.index('\tif (', body.index('mmc_pilot_disk') - 20)
    return body[i:body.index('\n\t}', i) + 3]


# Keep UAPI, device PM, queue, disk and tag set ownership distinct. In
# real code the queue has a kobject ref beyond cleanup when disk is open.
stubs = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <stdlib.h>
#include <stdio.h>
typedef unsigned char u8;
#define GENHD_FL_UP 2
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define WARN_ON_ONCE(x) (x)
#define wait_event(q,c) do { assert(0 && "unexpected IRQ-quarantine cleanup"); } while(0)
enum { PILOT_OPEN,PILOT_PAUSING,PILOT_DYING };
struct mmc_claim { int stopping,active; };
struct mmc_term { int active; };
struct set {int released; void *driver_data;};
struct request_queue {int refs,quiesced,dying; struct set *tag_set; const void *mq_ops;};
static int pilot_ops;
struct mmc_a32_pilot { struct mmc_claim claim; struct mmc_term term;
        struct set set; u8 *stage; int mode; bool quarantined; };
struct device { void *data; int enabled,active,delay; };
struct mmc_card {struct device dev; bool strict;};
static int mmc_a32_pilot_pm_bind(struct mmc_card *c){assert(!c->strict);c->strict=true;return 0;}
static void mmc_a32_pilot_pm_unbind(struct mmc_card *c){assert(c->strict&&!c->dev.enabled);c->strict=false;}
struct gendisk {struct request_queue *queue; unsigned flags; int open;};
struct mmc_queue {struct request_queue *queue; struct mmc_card *card;};
struct mmc_blk_data {struct mmc_queue queue; struct gendisk *disk; struct device *parent; };
static struct mmc_card card; static struct mmc_blk_data md;
static struct gendisk disk; static struct request_queue q; static struct mmc_a32_pilot pp;
static int pm_err,card_drain,term_drain,cleanups,detach,pubs,disk_drops,free_stage,free_p,stop,kicks,rest;
bool mmc_pilot_disk(struct mmc_queue *mq);
static void mmc_mq_claim_stop_begin(struct mmc_claim *c) { c->stopping=1; stop++; }
static int mmc_mq_claim_drain(struct mmc_claim *c) {
    assert(c->stopping && q.quiesced); c->active=0; card_drain++; return 0;
}
static int mmc_mq_terminal_drain(struct mmc_term *t) {
    assert(!pp.claim.active && q.quiesced); t->active=0;term_drain++;return 0;
}
static int mmc_mq_claim_restart(struct mmc_claim *c) {
    assert(q.quiesced && c->stopping && !c->active && !pp.term.active);c->stopping=0;rest++;return 0;
}
static void blk_mq_quiesce_queue(struct request_queue *b) {assert(pp.claim.stopping);b->quiesced=1;}
static void blk_mq_unquiesce_queue(struct request_queue *b) {assert(b->quiesced);b->quiesced=0;kicks++;}
static void blk_set_queue_dying(struct request_queue *b) {assert(b->quiesced && pp.mode==PILOT_DYING);b->dying=1;}
static void pilot_fence(struct mmc_a32_pilot *p) {p->quarantined=true;}
static void del_gendisk(struct gendisk *d) {
    assert(d->flags & GENHD_FL_UP);assert(q.refs==2 && q.dying && !q.quiesced);
    d->flags &= ~GENHD_FL_UP;detach++;
}
static void blk_cleanup_queue(struct request_queue *b) {
    assert(!pp.claim.active && !pp.term.active && b->dying && !b->quiesced && b->refs>0);
    assert(!(disk.flags & GENHD_FL_UP)); b->refs--;cleanups++;
}
static void blk_mq_free_tag_set(struct set *s) {assert(cleanups==1);s->released++;}
static void free_page(unsigned long p) {assert(p && pp.set.released);free_stage++;}
static void kfree(struct mmc_a32_pilot *p) {assert(free_stage==1);free_p++;}
static void pm_runtime_set_autosuspend_delay(struct device *d,int t){d->delay=t;}
static void pm_runtime_use_autosuspend(struct device *d){assert(d->delay==3000);}
static int pm_runtime_set_active(struct device *d){if (!pm_err)d->active=1;return pm_err;}
static void pm_runtime_enable(struct device *d){assert(d->active);d->enabled=1;}
static void pm_runtime_disable(struct device *d){assert(!md.queue.queue && d->enabled);d->enabled=0;}
static void dev_set_drvdata(struct device *d,void *v){d->data=v;}
static void device_add_disk(struct device *parent,struct gendisk *d){
    assert(md.queue.card->strict && md.queue.card->dev.enabled && md.queue.card->dev.data==&md && d->queue->refs==1);
    d->queue->refs++;d->flags|=GENHD_FL_UP;pubs++;
}
static void mmc_pilot_write_register(struct mmc_queue *mq, struct gendisk *d) {
    assert(d->flags & GENHD_FL_UP && mq==&md.queue && md.queue.card->dev.enabled);
}
static void pilot_write_unregister(struct mmc_a32_pilot *p, struct gendisk *d) {
    assert(p->mode==PILOT_DYING && p->claim.stopping);
}
static void disk_put(struct gendisk *d) {
    assert(!(d->flags&GENHD_FL_UP));if(d->queue){assert(d->queue->refs>0);d->queue->refs--;}disk_drops++;
}
static void mmc_blk_put(struct mmc_blk_data *m){if (!m->disk->open) disk_put(m->disk);}
'''
tests = r'''
static void reset(void) {
    q=(struct request_queue){.refs=1,.tag_set=&pp.set,.mq_ops=&pilot_ops};disk=(struct gendisk){.queue=&q};
    pp=(struct mmc_a32_pilot){.stage=(u8*)(uintptr_t)1,.set={.driver_data=&pp}};
    card=(struct mmc_card){0};
    md=(struct mmc_blk_data){.disk=&disk,.queue={.queue=&q,.card=&card}};
    pm_err=card_drain=term_drain=cleanups=detach=pubs=disk_drops=free_stage=free_p=stop=kicks=rest=0;
}
int main(void) {
    reset();pm_err=-EACCES;
    assert(probe(&card,&md)==-EACCES && disk_drops==1 && !disk.queue && !q.refs && cleanups==1);
    assert(!pubs&&!detach && !card.dev.enabled && !card.dev.data && !md.queue.queue);
    reset();assert(!probe(&card,&md) && pubs==1 && q.refs==2 && card.dev.enabled);
    pp.claim.active=pp.term.active=1;
    assert(!mmc_pilot_pause(&md.queue) && pp.mode==PILOT_PAUSING && q.quiesced && stop==1);
    assert(!mmc_pilot_pause(&md.queue) && stop==1 && card_drain==1 && term_drain==1);
    mmc_pilot_resume(&md.queue);assert(!q.quiesced && pp.mode==PILOT_OPEN && rest==1);
    disk.open=1; remove_card(&card,&md);assert(!md.queue.card && !md.queue.queue && !card.dev.enabled);
    assert(detach==1 && cleanups==1 && q.refs==1 && !disk_drops && !card.dev.data);
    disk.open=0;disk_put(&disk);assert(!q.refs && disk_drops==1);
    reset();assert(!probe(&card,&md));remove_card(&card,&md);assert(!q.refs&&disk_drops==1);
    reset();pp.quarantined=true;assert(mmc_pilot_pause(&md.queue)==-EIO && !card_drain && !cleanups);
    puts("PASS: unpublished PM rollback, queue refs, suspend/resume, detach with outstanding open");
}
'''
a = '\n'.join(function(pilot, sig) for sig in ['static struct mmc_a32_pilot *pilot_of(', 'bool mmc_pilot_disk(', 'int mmc_pilot_pause(', 'void mmc_pilot_resume(', 'void mmc_pilot_remove('])
b = 'static int probe(struct mmc_card *card, struct mmc_blk_data *md){\n' + selected_branch(blk,'static int mmc_blk_probe(') + '\nreturn -EINVAL;\n}'
c = 'static void remove_card(struct mmc_card *card, struct mmc_blk_data *md){\n' + selected_branch(blk,'static void mmc_blk_remove(') + '\n}'
with tempfile.TemporaryDirectory(prefix='a32-mq-lifetime-') as d:
    src = Path(d) / 'lifetime.c'
    src.write_text('\n'.join([stubs, a, b, c, tests]))
    out = Path(d) / 'lifetime'
    subprocess.run([os.environ.get('CC','cc'), '-std=c11','-Wall','-Wextra','-Werror',
                    '-Wno-unused-parameter','-fsanitize=undefined',str(src),'-o',str(out)],check=True)
    subprocess.run([str(out)],check=True)
