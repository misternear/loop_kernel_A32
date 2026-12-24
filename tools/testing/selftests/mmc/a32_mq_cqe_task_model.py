#!/usr/bin/env python3
"""Exercise the real gated data-task helper and legacy/donor low-word packers.

No block device, DMA mapping, encryption keys, kernel queue or MMIO is used.
Pass --donor-root for the actual SM-A145R comparison as well.
"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[4]
P = "drivers/mmc/host/"
ap = argparse.ArgumentParser()
ap.add_argument("--donor-root", type=Path)
a = ap.parse_args()

def function(text, signature):
    i = text.index(signature)
    j = text.index("{", i)
    level = 1
    for z in range(j + 1, len(text)):
        level += (text[z] == "{") - (text[z] == "}")
        if not level:
            return text[i:z + 1]
    raise ValueError(signature)

def macroset(text, names):
    result = []
    for key in names.split():
        lines = [line for line in text.splitlines()
                 if line.startswith("#define ") and
                 line.split()[1].split("(")[0] == key]
        assert len(lines) == 1, key
        result.extend(lines)
    return "\n".join(result)

STUB = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>
#include <stdio.h>
typedef uint64_t u64, __le64;
typedef uint32_t u32;
#define U32_MAX UINT32_MAX
#define U16_MAX UINT16_MAX
#define BIT(n) (1U << (n))
#define REQ_OP_READ 0U
#define REQ_OP_WRITE 1U
#define REQ_FUA (1U << 10)
#define REQ_SYNC (1U << 12)
#define req_op(rq) ((rq)->op)
#define blk_rq_sectors(rq) ((rq)->sectors)
#define blk_rq_pos(rq) ((rq)->pos)
/* Target and the build machines are little endian. */
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "test requires a little-endian host"
#endif
#define cpu_to_le64(v) ((u64)(v))
#define pr_debug(...) do {} while (0)
#define CMDQ_QUIRK_PRIO_READ 4
struct mmc_data { unsigned int flags, blocks, blk_addr, blksz; };
struct request { int tag; u32 op, cmd_flags, sectors; u64 pos; };
struct mmc_cmdq_req {
    unsigned int cmdq_req_flags, ctx_id, blk_addr, tag;
    struct mmc_data data;
};
struct cmdq_host { unsigned int quirks; };
struct mmc_host { struct cmdq_host cq; };
#define mmc_cmdq_private(mmc) (&(mmc)->cq)
struct mmc_request {
    struct mmc_host *host;
    struct mmc_data *data;
    void *cmd;
    int tag;
    struct mmc_cmdq_req *cmdq_req;
};
static int cache_result, calls;
static unsigned long long last_start;
static unsigned int last_size;
static int msdc_can_apply_cache(unsigned long long start, unsigned int n)
{
    calls++;
    last_start = start;
    last_size = n;
    return cache_result;
}
"""
TEST = r"""
static struct mmc_host h;
static struct mmc_cmdq_req lr;
static struct mmc_data d;
static struct mmc_request mr = {.host=&h, .data=&d, .cmdq_req=&lr};
static struct request rq;
static unsigned int compared;
#define BADVAL 0xf0f0f0f0f0f0f0f0ULL

static void reset_req(void)
{
    rq=(struct request){.op=REQ_OP_WRITE, .sectors=8, .pos=0x12345678};
    d=(struct mmc_data){.flags=MMC_DATA_WRITE, .blocks=8,
                         .blk_addr=(u32)rq.pos,.blksz=512};
    mr.data=&d; mr.cmd=0; mr.tag=rq.tag;
    calls=0; cache_result=1;
}

static void invalid(unsigned int depth, int status)
{
    __le64 out=BADVAL;
    int before=calls;
    assert(a32_mq_cqe_data_task(&rq,&mr,depth,msdc_can_apply_cache,&out)==status);
    assert(out==BADVAL && calls==before);
}

static void equivalent(void)
{
    unsigned int dir,sync,meta,rel,qbr,forced,prio,cache,b;
    static const unsigned int blocks[]={1,8,127,512,32768,65535};
    for (dir=0; dir!=2; dir++)
    for (sync=0; sync!=2; sync++)
    for (meta=0; meta!=(dir?1U:2U); meta++)
    for (rel=0; rel!=(dir?1U:2U); rel++)
    for (qbr=0; qbr!=2; qbr++)
    for (forced=0; forced!=(dir?1U:2U); forced++)
    for (prio=0; prio!=2; prio++)
    for (cache=0; cache!=2; cache++)
    for (b=0; b<sizeof(blocks)/sizeof(*blocks); b++) {
        bool hp=dir || sync || prio;
        __le64 got=0; u64 expected=0;
        reset_req(); rq.op=dir?REQ_OP_READ:REQ_OP_WRITE;
        rq.cmd_flags=(sync?REQ_SYNC:0)|(rel?REQ_FUA:0);
        rq.sectors=d.blocks=blocks[b]; cache_result=(int)cache;
        d.flags=(dir?MMC_DATA_READ:MMC_DATA_WRITE) |
            (meta?MMC_DATA_DAT_TAG:0) | (rel?MMC_DATA_REL_WR:0) |
            (qbr?MMC_DATA_QBR:0) | (forced?MMC_DATA_FORCED_PRG:0) |
            (prio?MMC_DATA_PRIO:0);
        assert(!a32_mq_cqe_data_task(&rq,&mr,32,msdc_can_apply_cache,&got));
        assert(calls==(!dir && !forced));
        if (calls) assert(last_start==rq.pos && last_size==d.blocks);
        lr.data=d; lr.blk_addr=d.blk_addr; lr.ctx_id=0;
        lr.cmdq_req_flags=(dir?DIR:0)|(hp?PRIO:0)|
            (meta?DAT_TAG:0)|(rel?REL_WR:0)|(forced?FORCED_PRG:0);
        cmdq_prep_task_desc(&mr,&expected,true,qbr);
        assert(got==expected);
#ifdef CHECK_DONOR
        if (hp) d.flags |= MMC_DATA_PRIO;
        /* A32-specific cache policy is absent from donor packer. */
        if (!dir && !cache) d.flags |= MMC_DATA_FORCED_PRG;
        cqhci_prep_task_desc(&mr,&expected,true);
        assert(got==expected);
#endif
        compared++;
    }
}

int main(void)
{
    unsigned int n,t;
    __le64 v=BADVAL;
    equivalent();
    reset_req();
    assert(!a32_mq_cqe_data_task(&rq,&mr,32,msdc_can_apply_cache,&v));
    assert(v==0x123456780008002fULL);
    d.flags=MMC_DATA_READ; rq.op=REQ_OP_READ;
    assert(!a32_mq_cqe_data_task(&rq,&mr,32,NULL,&v));
    assert(v==0x123456780008302fULL);
    for (n=3;n<=32;n++) {
        assert(a32_mq_cqe_data_depth(n)==(int)n-1);
        for (t=0;t<n-1;t++) {
            rq.tag=mr.tag=(int)t;
            assert(!a32_mq_cqe_data_task(&rq,&mr,n,NULL,&v));
        }
        rq.tag=mr.tag=(int)n-1;
        invalid(n,-EINVAL);
    }
    assert(a32_mq_cqe_data_depth(2)==-EINVAL);
    assert(a32_mq_cqe_data_depth(33)==-EINVAL);
    reset_req(); invalid(0,-EINVAL); invalid(33,-EINVAL);
    rq.tag=-1; invalid(32,-EINVAL);
    rq.tag=31; mr.tag=31; invalid(32,-EINVAL);
    rq.tag=0; mr.tag=1; invalid(32,-EINVAL);
    reset_req(); rq.op=8; invalid(32,-EOPNOTSUPP);
    reset_req(); mr.cmd=&rq; invalid(32,-EINVAL);
    reset_req(); mr.data=NULL; invalid(32,-EINVAL);
    reset_req(); d.flags|=MMC_DATA_READ; invalid(32,-EINVAL);
    reset_req(); d.flags=0; invalid(32,-EINVAL);
    reset_req(); d.blksz=4096; invalid(32,-EINVAL);
    reset_req(); d.blocks=0; invalid(32,-EINVAL);
    reset_req(); d.blocks=9; invalid(32,-EINVAL);
    reset_req(); rq.sectors=d.blocks=65536; invalid(32,-EINVAL);
    reset_req(); rq.pos=1ULL<<32; invalid(32,-ERANGE);
    reset_req(); rq.pos=d.blk_addr=U32_MAX; invalid(32,-ERANGE);
    d.blocks=1; assert(!a32_mq_cqe_data_task(&rq,&mr,32,NULL,&v));
    reset_req(); d.blk_addr++; invalid(32,-EINVAL);
    reset_req(); rq.cmd_flags=REQ_FUA; invalid(32,-EINVAL);
    reset_req(); rq.op=REQ_OP_READ; d.flags=MMC_DATA_READ|MMC_DATA_REL_WR;
    invalid(32,-EINVAL);
    reset_req(); cache_result=-EIO;
    assert(!a32_mq_cqe_data_task(&rq,&mr,32,msdc_can_apply_cache,&v));
    assert((v & 0x40U)!=0);
    reset_req(); assert(!a32_mq_cqe_data_task(&rq,&mr,32,NULL,&v));
    assert((v & 0x40U)!=0);
    printf("PASS %u data-task words; tag/depth, boundaries, error atomicity.\n",
           compared);
    return 0;
}
"""

oldsrc=(ROOT / (P+"cmdq_hci.c")).read_text()
oldh=(ROOT / (P+"cmdq_hci.h")).read_text()
fields="VALID END INT ACT FORCED_PROG CONTEXT DATA_TAG DATA_DIR PRIORITY QBAR REL_WRITE BLK_COUNT BLK_ADDR"
dataflags="MMC_DATA_READ MMC_DATA_WRITE MMC_DATA_DAT_TAG MMC_DATA_REL_WR MMC_DATA_PRIO MMC_DATA_QBR MMC_DATA_FORCED_PRG"
h=(ROOT / (P+"mediatek/ComboA/mq-cqe-task.h")).read_text()
units=[STUB, macroset((ROOT / "include/linux/mmc/core.h").read_text(),dataflags),
       macroset((ROOT / "include/linux/mmc/host.h").read_text(),
                "DIR PRIO DAT_TAG REL_WR FORCED_PRG"), macroset(oldh,fields),
       function(oldsrc,"static void cmdq_prep_task_desc("),
       function(h,"static inline int a32_mq_cqe_data_depth("),
       function(h,"static inline int a32_mq_cqe_data_task(")]
if a.donor_root:
    d=a.donor_root / P
    units.extend(["#define CHECK_DONOR 1",
                  macroset((d / "cqhci.h").read_text(),
                           " ".join("CQHCI_"+v for v in fields.split())),
                  function((d / "cqhci.c").read_text(),
                           "static void cqhci_prep_task_desc(")])
units.append(TEST)
with tempfile.TemporaryDirectory() as tmp:
    src=Path(tmp) / "pack.c"
    exe=Path(tmp) / "pack"
    src.write_text("\n".join(units))
    subprocess.run([os.environ.get("CC","cc"),"-std=c11","-O1","-Wall",
                    "-Wextra","-Werror","-fsanitize=undefined",
                    "-fno-sanitize-recover=all",str(src),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print("Compared actual A32" + (" and A145R packers." if a.donor_root else
                              " packer. No A145R tree supplied."))
