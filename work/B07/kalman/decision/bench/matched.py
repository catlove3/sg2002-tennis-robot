"""Four controllers on the very same successful starts, or blocks of starts.
Read completed Slurm jobs without changing their contents. Validate all totals
against the earlier two-controller reports before doing four-way comparisons.
"""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import csv
import gzip
import hashlib
import json
import math
import os
import re
import statistics
import sys
from integrity import sha

V2 = "surveyplan-twin5-lane145-horizon220-pose25"
MODES = ["survey85", V2, V2+"-skip10-resume65-outer570", "release-survey-twin5-rimedge"]
COLS = ("land","boot","drive","rotate","watch","arm","brakes","retakes","aligns","pivots",
        "moving_views","still_views","seen_early","edge_early","scouting")
SIZES = (1,2,4,8,16)
FAMILIES = ("nominal","drift")


def starts(directory, mode, meta):
    def archive(name):
        src = directory / name
        assert sha(src) == meta["files"][name]
        return src
    summary = json.loads(archive(mode+".json").read_text())
    name = mode+".csv"
    table = archive(name+".gz")
    raw = {k:v for v,k in (line.split() for line in archive("raw.sha256").read_text().splitlines())}
    assert sha(table,True)==raw[name]
    key = hashlib.sha256()
    times = defaultdict(list)
    with gzip.open(table,"rt") as f:
        rows = csv.reader(f)
        header = next(rows)
        idx = [header.index(c) for c in COLS]
        check = [header.index(c) for c in ("elapsed","grips","detached","checks","disagree")]
        for row in rows:
            if row[3] not in FAMILIES:
                continue
            key.update((",".join(row[:8])+"\n").encode())
            sequence = times[int(row[2]),row[3]]
            assert row[2]==row[4] and row[check[4]]=="0"
            if row[9]!="none":
                assert row[8]!="0"
                sequence.append(None)
                continue
            assert row[8]=="0" and row[13]=="0" and float(row[12])==float(row[22])>0
            assert row[check[1]]==row[check[2]]=="1" and int(row[check[3]])>0
            v = tuple(float(row[j]) for j in idx)
            assert abs(sum(v[1:6])-float(row[check[0]])) < 1e-5
            sequence.append(v)
    return key.hexdigest(),times,summary["fastest"]


def compare(blocks, cols, extra=()):
    # The denominator for each metric is the number of jointly valid blocks.
    rows = [r for block in blocks for r in block]
    result = {"common":len(rows),"means":[],"gains":[]}
    for j in range(4):
        averages = {c:statistics.fmean(r[j][k] for r in rows) for k,c in enumerate(cols)}
        result["means"].append(averages)
    for i,j in [(0,1),(0,2),(0,3),(1,3),(2,3),*extra]:
        stats = [(sum(r[i][0]-r[j][0] for r in block),len(block)) for block in blocks]
        avg = math.fsum(x for x,n in stats)/len(rows)
        err = 1.96*statistics.stdev(x-n*avg for x,n in stats)*len(stats)**.5/len(rows)
        result["gains"].append(dict(pair=[i,j],saved=avg,ci=[avg-err,avg+err],
              faster=sum(r[j][0]<r[i][0] for r in rows),tie=sum(r[j][0]==r[i][0] for r in rows)))
    return result


def process(job):
    assert re.fullmatch(r"decision-[0-9]{8}-[0-9]{6}-(onesight|onelane|onefusion)",job)
    p = Path("..") / job / "out"
    assert (p/"status").read_text().strip()=="0"
    meta = json.loads((p/"manifest.json").read_text())
    assert meta["raw_verified"]==10
    for name in ("invocation.json","layouts.json"):
        assert sha(p/name)==meta["files"][name]
    name,batch,count,lag,*_ = json.loads((p/"invocation.json").read_text())
    n = int(count)
    assert lag in ("lag0","lag20","lag65")
    layouts = json.loads((p/"layouts.json").read_text())
    source = [starts(p,m,meta) for m in MODES]
    assert len({key for key,_,_ in source})==1
    sites = [t["id"] for t in layouts]
    assert all(len(t)==2*len(sites) and all(len(v)==n for v in t.values()) for _,t,_ in source)
    output = dict(name=name,batch=batch,lag=int(lag[3:]),sites=len(sites),draws=2*n,
                  core=meta["core"],identity=source[0][0],manifest=sha(p/"manifest.json"),blocks={})
    for size in SIZES:
        blocks = []
        counts = [0]*4
        both = [0]*4
        saved = [0.]*4
        for family in FAMILIES:
            for start in range(0,n,size):
                block = []
                for site in sites:
                    row = [min((r for r in col[site,family][start:start+size] if r),
                               default=None,key=lambda r:r[0]) for _,col,_ in source]
                    for j,v in enumerate(row):
                        if v:
                            counts[j]+=1
                            if row[0]:
                                both[j]+=1
                                saved[j]+=row[0][0]-v[0]
                    if all(row):
                        block.append(row)
                blocks.append(block)
        for j,(_,_,fastest) in enumerate(source):
            expect = fastest[str(size)]
            assert counts[j]==expect["after"] and both[j]==expect["both"]
            assert abs(saved[j]/both[j]-expect["saved"])<1e-8
        item = compare(blocks,COLS if size==1 else COLS[:1])
        item.update(independent=len(blocks),valid=counts,n=len(blocks)*len(sites))
        output["blocks"][size]=item
    print("VERIFIED",job,output["blocks"][1]["common"],flush=True)
    return output


if __name__=="__main__":
    jobs=sys.argv[1:]
    with ProcessPoolExecutor(max_workers=min(8,int(os.environ["SLURM_CPUS_PER_TASK"]))) as pool:
        results=list(pool.map(process,jobs))
    assert len(jobs)==9 and len({t["core"] for t in results})==1
    assert len({(t["name"],t["lag"]) for t in results})==9
    for case in results[::3]:
        assert {t["identity"] for t in results if t["name"]==case["name"]}=={case["identity"]}
    out=Path("out")
    (out/"matched.json").write_text(json.dumps(dict(modes=MODES,rows=results),indent=2)+"\n")
    checked=dict(core=results[0]["core"],files={p.name:sha(p) for p in out.iterdir() if p.is_file()})
    (out/"manifest.json").write_text(json.dumps(checked,indent=2)+"\n")
