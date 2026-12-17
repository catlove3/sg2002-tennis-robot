"""Best successful landing across disjoint starts at the same bin and noise family.
Group repeated experiments on Slurm only. Do not change the source jobs."""
import csv
import gzip
import hashlib
import json
import math
import os
import re
import statistics
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from integrity import sha

dual="release-survey-twin5"
pairs=[("survey85",dual),("survey85","release-survey"),("off","release"),("surveyplan-twin5",dual)]
modes=sorted(set(sum(pairs,())))
families=("nominal","drift")
blocks=(1,2,4,8,16)


def series(job,mode):
    parent=Path("..")/job/"out"
    info=json.loads((parent/"manifest.json").read_text())
    path=parent/(mode+".csv.gz")
    assert sha(path)==info["files"][path.name]
    assert sha(parent/"raw.sha256")==info["files"]["raw.sha256"]
    ref={k:v for v,k in (line.split() for line in (parent/"raw.sha256").read_text().splitlines())}
    assert sha(path,True)==ref[mode+".csv"]
    signature=hashlib.sha256()
    values=defaultdict(list)
    with gzip.open(path,"rt") as f:
        reader=csv.reader(f)
        names=next(reader)
        js=[names.index(k) for k in ("episode","field","group","seed","heavy","route","disagree","code","outcome","land","hit1","contact","grips","detached","checks")]
        for row in reader:
            episode,field,group,seed,heavy,route,dis,code,why,land,hit,hitbody,grip,detached,checks=(row[j] for j in js)
            assert field==route and dis=="0"
            signature.update(f"{episode},{field},{group},{seed},{heavy}\n".encode())
            if group not in families:
                continue
            ok=why=="none"
            if ok:
                assert int(hitbody)==0 and code=="0" and float(land)>0 and float(land)==float(hit)
                assert grip==detached=="1" and int(checks)>0
            values[(int(field),group)].append(float(land) if ok else math.inf)
    return mode,signature.hexdigest(),dict(values)


def summary(tuples):
    both=[(x,y) for x,y in tuples if math.isfinite(x) and math.isfinite(y)]
    def dist(seq):
        if not seq:
            return None
        seq=sorted(seq)
        return dict(mean=statistics.fmean(seq),median=statistics.median(seq),
                    p10=seq[math.floor(.10*(len(seq)-1))],p90=seq[math.ceil(.90*(len(seq)-1))])
    return dict(n=len(tuples),before=sum(x<math.inf for x,y in tuples),after=sum(y<math.inf for x,y in tuples),
                both=len(both),under13_a=sum(x<13 for x,y in tuples),under13_b=sum(y<13 for x,y in tuples),
                faster=sum(y<x for x,y in both),same=sum(y==x for x,y in both),
                paired_before=dist([x for x,y in both]),paired_after=dist([y for x,y in both]),
                saved=dist([x-y for x,y in both]))


def analyse(job,pool):
    assert re.fullmatch(r"decision-[0-9]{8}-[0-9]{6}-[a-z]+",job)
    out=Path("..")/job/"out"
    assert (out/"status").read_text().strip()=="0"
    info=json.loads((out/"manifest.json").read_text())
    assert info["core"]==core
    assert info["raw_verified"]==info["modes"] and info["modes"]>=len(modes)
    for key in ("invocation.json","layouts.json"):
        assert sha(out/key)==info["files"][key]
    invocation=json.loads((out/"invocation.json").read_text())
    layouts=json.loads((out/"layouts.json").read_text())
    count=int(invocation[2])
    assert count%max(blocks)==0
    rows={}
    keys=set()
    for future in [pool.submit(series,job,mode) for mode in modes]:
        mode,key,data=future.result()
        assert len(data)==len(families)*len(layouts)
        assert all(len(seq)==count for seq in data.values())
        keys.add(key)
        rows[mode]=data
    assert len(keys)==1
    result=dict(input=info["input_sha256"],keys=keys.pop(),manifest=sha(out/"manifest.json"),
                invocation=invocation,core=core,layouts=len(layouts),families=families,comparisons=[])
    for a,b in pairs:
        table={}
        for n in blocks:
            paired=defaultdict(list)
            for key,x in rows[a].items():
                y=rows[b][key]
                layout=layouts[key[0]-1]
                assert layout["id"]==key[0]
                r=layout["distance"]
                zone="near" if r<.385 else "middle" if r<=.925 else "far"
                values=list(zip([min(x[j:j+n]) for j in range(0,count,n)],
                                [min(y[j:j+n]) for j in range(0,count,n)]))
                for tag in ("all",key[1],layout["lane"],zone):
                    paired[tag].extend(values)
            table[n]={k:summary(v) for k,v in paired.items()}
            if n==1:
                for mode,direction in [(a,"before"),(b,"after")]:
                    ref=json.loads((out/(mode+".json")).read_text())["metre"]
                    assert table[n]["all"][direction]==ref["completed"]
                    assert table[n]["all"]["n"]==ref["n"]
                    assert table[n]["all"]["under13_"+("a" if mode==a else "b")]==ref["under13"]
            now=table[n]["all"]
            print("BEST",job,a,b,n,now["before"],now["after"],now["n"],now["saved"]["mean"],flush=True)
        result["comparisons"].append({"before":a,"after":b,"trials":table})
    return result


if __name__=="__main__":
    source=Path("out/source.sha256").read_text().splitlines(True)
    core=hashlib.sha256("".join(s for s in source if s.split()[1].startswith("core/")).encode()).hexdigest()
    with ProcessPoolExecutor(max_workers=min(len(modes),int(os.environ["SLURM_CPUS_PER_TASK"]))) as pool:
        for job in sys.argv[1:]:
            result=analyse(job,pool)
            Path("out",job+".json").write_text(json.dumps(result,indent=2)+"\n")
