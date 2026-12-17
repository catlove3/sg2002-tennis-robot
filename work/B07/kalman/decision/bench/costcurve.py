"""Paired best-of-16 tournaments at each measured delay. Slurm postprocessing."""
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import hashlib
import json
import math
import os
import re
import statistics
import sys
from bestof import series,summary,sha

source=Path("out/source.sha256").read_text().splitlines(True)
core=hashlib.sha256("".join(s for s in source if s.split()[1].startswith("core/")).encode()).hexdigest()
costs=[5,25,40,45,50,55,60,65]
candidates=["release-survey-twin"+str(v)+"-rimedge" for v in costs]
modes=["survey85",*candidates]
size=16
data=defaultdict(list)
sources={}
inputs=set()
covered=set()
schema=None


def ingest(job,pool):
    global schema
    assert re.fullmatch(r"decision-[0-9]{8}-[0-9]{6}-onelane",job)
    out=Path("..")/job/"out"
    assert (out/"status").read_text().strip()=="0"
    info=json.loads((out/"manifest.json").read_text())
    assert info["core"]==core
    assert info["raw_verified"]==info["modes"]==10
    for key in ("invocation.json","layouts.json"):
        assert sha(out/key)==info["files"][key]
    inv=json.loads((out/"invocation.json").read_text())
    layouts=json.loads((out/"layouts.json").read_text())
    assert inv[0]=="onelane" and inv[2:]==["2048",*candidates] and len(layouts)==35
    if schema is None:schema=layouts
    assert layouts==schema and info["input_sha256"] not in inputs
    assert int(inv[1]) not in covered
    inputs.add(info["input_sha256"])
    covered.add(int(inv[1]))
    digests=set()
    rows={}
    for future in [pool.submit(series,job,m) for m in modes]:
        mode,key,row=future.result()
        digests.add(key)
        assert len(row)==70 and all(len(seq)==2048 for seq in row.values())
        rows[mode]=row
    assert len(digests)==1
    for m in modes:
        assert sha(out/(m+".json"))==info["files"][m+".json"]
        r=json.loads((out/(m+".json")).read_text())
        values=rows[m]
        assert r["metre"]["completed"]==sum(math.isfinite(t) for seq in values.values() for t in seq)
        grouped=[]
        for family in ("nominal","drift"):
            for k in range(0,2048,size):
                grouped.append([min(values[site["id"],family][k:k+size]) for site in layouts])
        assert len(grouped)*35==r["fastest"]["16"]["n"]
        assert sum(math.isfinite(t) for group in grouped for t in group)==r["fastest"]["16"]["after"]
        data[m].extend(grouped)
    sources[job]=dict(manifest=sha(out/"manifest.json"),input_hash=info["input_sha256"],key=digests.pop())
    print("VERIFIED",job,flush=True)


def paired(a,b):
    coords=[]
    group_stats=[]
    for old,new in zip(data[a],data[b],strict=True):
        local=list(zip(old,new,strict=True))
        coords.extend(local)
        values=[x-y for x,y in local if math.isfinite(x) and math.isfinite(y)]
        group_stats.append((sum(values),len(values)))
    s=summary(coords)
    mean=s["saved"]["mean"]
    err=1.96*statistics.stdev(x-n*mean for x,n in group_stats)*len(group_stats)**.5/s["both"]
    s.update(independent_blocks=len(group_stats),interval=[mean-err,mean+err])
    return s


if __name__=="__main__":
    with ProcessPoolExecutor(max_workers=min(8,int(os.environ["SLURM_CPUS_PER_TASK"]))) as pool:
        for path in sys.argv[1:]:
            ingest(path,pool)
    assert covered==set(range(73008,73012))
    rows={}
    for cost,name in zip(costs,candidates):
        rows[cost]=dict(vs_after_pick=paired("survey85",name),vs_five=paired(candidates[0],name))
        z=rows[cost]["vs_after_pick"]
        print("DELAY",cost,z["n"],z["both"],z["faster"],z["saved"]["mean"],z["interval"],flush=True)
    Path("out/curve.json").write_text(json.dumps(dict(core=core,jobs=sources,rows=rows),indent=2)+"\n")
