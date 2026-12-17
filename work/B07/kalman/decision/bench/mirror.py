"""Reverse only the first blank-view sweep. Compare on identical scenes.
The location labels and true coordinates remain confined to postprocessing.
"""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import json
import os
import re
import sys
from matched import starts, sha, compare, COLS, FAMILIES

SWEEP = ("surveyplan-twin5-lane145-horizon220-pose25-stage660-wrap340-exit100-room350-"
         "skip10-resume65-outer570-rimedge-late-peek2-sample235")
MODES = ["survey85","survey85-right","release-survey-twin5-rimedge",SWEEP+"-right"]


def process(job):
    assert re.fullmatch(r"decision-[0-9]{8}-[0-9]{6}-(onesight|onefusion)",job)
    p = Path("..")/job/"out"
    assert (p/"status").read_text().strip()=="0"
    meta = json.loads((p/"manifest.json").read_text())
    assert meta["raw_verified"]==6
    for name in ("invocation.json","layouts.json"):
        assert sha(p/name)==meta["files"][name]
    kind,batch,count,lag,*_ = json.loads((p/"invocation.json").read_text())
    assert lag=="lag0"
    ref = {k:v for v,k in (line.split() for line in (p/"raw.sha256").read_text().splitlines())}
    assert ref[MODES[2]+".csv"]==ref[SWEEP+".csv"]
    layouts = json.loads((p/"layouts.json").read_text())
    n = int(count)
    source = [starts(p,m,meta) for m in MODES]
    assert len({key for key,_,_ in source})==1
    assert all(len(t)==2*len(layouts) and all(len(v)==n for v in t.values()) for _,t,_ in source)
    out = dict(core=meta["core"],kind=kind,manifest=sha(p/"manifest.json"),
               identity=source[0][0],sweep=ref[SWEEP+".csv"],sections={})
    for name,fn in [("all",lambda a:True),("right",lambda a:a<0),
                    ("left",lambda a:a>0),("front",lambda a:a==0)]:
        sites=[s["id"] for s in layouts if fn(s["angle"])]
        if not sites:
            continue
        blocks=[]
        valid=[0]*4
        for family in FAMILIES:
            for i in range(n):
                block=[]
                for k in sites:
                    row=[t[k,family][i] for _,t,_ in source]
                    for j,v in enumerate(row):
                        valid[j]+=v is not None
                    if all(row):
                        block.append(row)
                blocks.append(block)
        r=compare(blocks,COLS,extra=[(1,2)])
        r.update(n=len(blocks)*len(sites),independent=len(blocks),valid=valid)
        out["sections"][name]=r
    for j,(_,_,prior) in enumerate(source):
        assert prior["1"]["after"]==out["sections"]["all"]["valid"][j]
    assert sum(t["common"] for name,t in out["sections"].items() if name!="all")==out["sections"]["all"]["common"]
    print("VERIFIED",job,out["sections"]["all"]["common"],flush=True)
    return out


if __name__=="__main__":
    assert len(sys.argv)==3
    with ProcessPoolExecutor(max_workers=min(2,int(os.environ["SLURM_CPUS_PER_TASK"]))) as pool:
        results=list(pool.map(process,sys.argv[1:]))
    assert len({t["core"] for t in results})==1
    out=Path("out")
    (out/"mirror.json").write_text(json.dumps(dict(modes=MODES,rows=results),indent=2)+"\n")
    checked=dict(core=results[0]["core"],files={p.name:sha(p) for p in out.iterdir() if p.is_file()})
    (out/"manifest.json").write_text(json.dumps(checked,indent=2)+"\n")
