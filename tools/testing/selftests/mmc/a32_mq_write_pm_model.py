#!/usr/bin/env python3
"""Execute selected-SD checked parent PM paths extracted from production sd.c."""
from pathlib import Path
import os,subprocess,tempfile
R=Path(__file__).resolve().parents[4]
src=(R/'drivers/mmc/core/sd.c').read_text()
coresrc=(R/'drivers/mmc/core/core.c').read_text()
def fn(sig):
    a=src.index(sig)
    return src[a:src.index('\n}',a)+2]
def corefn(sig):
    a=coresrc.index(sig)
    return coresrc[a:coresrc.index('\n}',a)+2]
binding='\n'.join(corefn(s) for s in (
 'bool mmc_a32_pilot_host_selected(', 'int mmc_a32_pilot_pm_bind(', 'void mmc_a32_pilot_pm_unbind('))
real='\n'.join(fn(s) for s in (
 'static int mmc_sd_write_parent_get(', 'static void mmc_sd_write_parent_put(',
 'static void mmc_sd_detect(', 'static int _mmc_sd_suspend(', 'static int _mmc_sd_resume(',
 'static int mmc_sd_runtime_resume(', 'static int mmc_sd_reset('))
stub=r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <errno.h>
#include <stdint.h>
#define CONFIG_MMC_A32_SD_WRITE_PILOT 1
#define pr_err(...) ((void)0)
#define printk(...) ((void)0)
#define KERN_ERR ""
#define udelay(n) ((void)(n))
#define mdelay(n) ((void)(n))
struct device{int refs,err,gets,puts;};
struct mmc_host;
struct mmc_card{struct device dev;struct mmc_host*host;bool strict,suspended;unsigned ocr;};
struct mmc_host{struct device dev;struct mmc_card*card;bool selected;int lock;};
static struct mmc_card c;static struct mmc_host h;
static int claims,releases,claimed,up,off,init,status,remove_calls,detach_calls,reset_calls,deselects,try_fail,init_err,status_err,deselect_err;
#define mmc_dev(h) (&(h)->dev)
static struct mmc_host *a32_pilot_pm_host,*a32_pilot_prepare_host;
static int latch_calls;
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
#define WARN_ON_ONCE(x) assert(!(x))
#define spin_lock_irqsave(p,f) do{assert(!*(p));*(p)=1;(f)=0;}while(0)
#define spin_unlock_irqrestore(p,f) do{assert(*(p)==1&&!(f));*(p)=0;}while(0)
#define mmc_card_set_a32_pilot(c) ((c)->strict=true)
static struct mmc_host*cmpxchg(struct mmc_host**p,struct mmc_host*old,struct mmc_host*n){struct mmc_host*v=*p;if(v==old)*p=n;return v;}
static void msdc_mq_pio_note_selected(struct mmc_host*host){assert(a32_pilot_pm_host==host);latch_calls++;}
bool mmc_a32_pilot_host_selected(struct mmc_host*);
#define mmc_card_a32_pilot(c) ((c)->strict)
#define mmc_card_suspended(c) ((c)->suspended)
#define mmc_card_set_suspended(c) ((c)->suspended=true)
#define mmc_card_clr_suspended(c) ((c)->suspended=false)
#define mmc_host_is_spi(h) false
#define mmc_hostname(h) "fake"
static int pm_runtime_get_sync(struct device*d){d->refs++;d->gets++;return d->err;}
static void pm_runtime_put_noidle(struct device*d){assert(d->refs>0);d->refs--;d->puts++;}
static void pm_runtime_mark_last_busy(struct device*d){assert(d->refs>0);}
static void pm_runtime_put_autosuspend(struct device*d){pm_runtime_put_noidle(d);}
static void mmc_claim_host(struct mmc_host*host){
 assert(!claimed);if(host->selected)assert(host->dev.refs>0&&!host->dev.err);
 claims++;claimed=1;host->dev.refs++;}
static void mmc_release_host(struct mmc_host*host){assert(claimed&&host->dev.refs>0);claimed=0;releases++;host->dev.refs--;}
static bool mmc_try_claim_host(struct mmc_host*host,int timeout){assert(timeout==2000);if(try_fail)return false;mmc_claim_host(host);return true;}
static void mmc_put_card(struct mmc_card*card){assert(card==&c);mmc_release_host(&h);pm_runtime_put_autosuspend(&card->dev);}
static void io_check(struct mmc_host*host){assert(claimed);if(host->selected)assert(host->dev.refs>=2&&!host->dev.err);}
static void mmc_power_up(struct mmc_host*host,unsigned ocr){io_check(host);up++;}
static void mmc_power_off(struct mmc_host*host){io_check(host);off++;}
static int mmc_sd_init_card(struct mmc_host*host,unsigned ocr,struct mmc_card*card){io_check(host);assert(card==&c);init++;return init_err;}
static int mmc_deselect_cards(struct mmc_host*host){io_check(host);deselects++;return deselect_err;}
static int _mmc_detect_card_removed(struct mmc_host*host){io_check(host);status++;return status_err;}
static int mmc_send_status(struct mmc_card*card,void*ignored){assert(card==&c);return _mmc_detect_card_removed(&h);}
static void mmc_sd_remove(struct mmc_host*host){assert(!claimed);if(host->selected)assert(host->dev.refs==1);remove_calls++;host->card=NULL;}
static void mmc_detach_bus(struct mmc_host*host){io_check(host);detach_calls++;}
static void mmc_power_cycle(struct mmc_host*host,unsigned ocr){reset_calls++;}
'''
tests=r'''
static void clear(bool selected){
 c=(struct mmc_card){.strict=selected,.suspended=true,.host=&h};h=(struct mmc_host){.card=&c,.selected=selected};
 a32_pilot_pm_host=selected?&h:NULL;a32_pilot_prepare_host=NULL;latch_calls=0;
 claims=releases=claimed=up=off=init=status=remove_calls=detach_calls=reset_calls=deselects=try_fail=init_err=status_err=deselect_err=0;}
static void balanced(void){assert(!claimed&&!h.dev.refs&&!c.dev.refs&&claims==releases&&h.dev.gets==h.dev.puts&&c.dev.gets==c.dev.puts);}
int main(void){
 int faults[]={-EIO,-ETIMEDOUT,-EACCES,-ENODEV};bool strict;
 clear(false);assert(!mmc_a32_pilot_host_selected(&h)&&!mmc_a32_pilot_pm_bind(&c));
 assert(mmc_a32_pilot_host_selected(&h)&&latch_calls==1&&c.strict);
 assert(mmc_a32_pilot_pm_bind(&c)==-EBUSY&&latch_calls==1);
 mmc_a32_pilot_pm_unbind(&c);assert(!mmc_a32_pilot_host_selected(&h)&&latch_calls==1);
 /* Actual host latch survives unbind (callback tested at bind-before-read). */

 for(unsigned i=0;i<sizeof(faults)/sizeof(faults[0]);i++){
  clear(true);h.dev.err=faults[i];assert(mmc_sd_runtime_resume(&h)==faults[i]);balanced();assert(!claims&&!up&&!init&&c.suspended);
  clear(true);h.dev.err=faults[i];assert(_mmc_sd_suspend(&h)==faults[i]);balanced();assert(!claims&&!deselects&&!off);
  clear(true);h.dev.err=faults[i];mmc_sd_detect(&h);balanced();assert(!claims&&!status&&!off&&!remove_calls);
  clear(true);c.dev.err=faults[i];mmc_sd_detect(&h);balanced();assert(!claims&&!status&&!off&&!remove_calls);
 }
 for(int selected=0;selected<2;selected++)for(int fail=0;fail<2;fail++){
  clear(selected);init_err=fail?-ENOENT:0;
  assert(mmc_sd_runtime_resume(&h)==(selected?init_err:0));balanced();assert(up==1&&init>0&&c.suspended==!!(selected&&fail));
  clear(selected);c.suspended=false;deselect_err=fail?-EIO:0;
  assert(_mmc_sd_suspend(&h)==deselect_err);balanced();assert(deselects==1&&off==!fail&&c.suspended==!fail);
  clear(selected);try_fail=fail;mmc_sd_detect(&h);balanced();assert(status==!fail&&!remove_calls&&!off);
  clear(selected);status_err=-ENOMEDIUM;mmc_sd_detect(&h);balanced();assert(status>0&&remove_calls==1&&detach_calls==1&&off==1);
 }
 clear(true);h.card=NULL;assert(_mmc_sd_resume(&h,&strict)==-ENOMEDIUM&&strict);balanced();assert(!up&&!init);
 clear(true);assert(mmc_sd_reset(&h)==-EOPNOTSUPP&&!reset_calls);
 puts("PASS: checked parent+child PM failures unwind, no unpowered SD commands, legacy resume policy preserved, balanced refs, bind-before-read latch, detect/remove and reset guard");
}
'''
with tempfile.TemporaryDirectory(prefix='a32-mq-write-pm-') as d:
 c=Path(d)/'model.c';c.write_text(stub+'\n'+binding+'\n'+real+'\n'+tests)
 exe=Path(d)/'model'
 for opts in ([],['-DCONFIG_MMC_PARANOID_SD_INIT']):
    subprocess.run([os.environ.get('CC','cc'),'-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-parameter','-Wno-unused-function','-fsanitize=undefined',*opts,str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
