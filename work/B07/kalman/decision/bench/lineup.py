"""Estimate marginal time contributions using a single set of joint successes.

No controller sees this retrospective analysis. All starts, losses and
contacts remain in the individual reports. Verify per-row match keys again.
"""
from collections import defaultdict
from contextlib import ExitStack
import csv
import gzip
import json
from pathlib import Path
import statistics

out=Path("out")
red=(out/"layouts.json").exists()
if red:
    layouts=json.loads((out/"layouts.json").read_text())
    names=["off","release","survey85","release-survey","release-survey-twin5","poll10-release-survey-twin5"]
else:
    names=["stock","pace","release","race-off","race","poll10-race"]
paths={name:out/(name+".csv.gz") for name in names if (out/(name+".csv.gz")).exists()}
if len(paths)<2:
    raise SystemExit(0)
end="land" if red else "ten"
physical=[end,"boot","drive","rotate","watch","arm","elapsed","frames","straight_m"]
if red:
    physical+=["survey","brakes","retakes","aligns","pivots","arm_reads","moving_views","still_views",
               "seen_early","edge_early","scouting"]
check=["episode","field","group","seed","heavy","side"]
counts=defaultdict(int)
shared=defaultdict(int)
table=defaultdict(lambda:{name:[0.]*len(physical) for name in paths})
times=defaultdict(lambda:{name:[] for name in paths})
clusters=defaultdict(lambda:defaultdict(lambda:[0.]+[0.]*len(paths)))
with ExitStack() as stack:
    streams=[csv.reader(stack.enter_context(gzip.open(p,"rt"))) for p in paths.values()]
    headers=[next(stream) for stream in streams]
    h=headers[0]
    assert all(k==h for k in headers)
    indices=[h.index(name) for name in check]
    values=[h.index(name) for name in physical]
    code=h.index("outcome")
    for rows in zip(*streams,strict=True):
        first=rows[0]
        assert all(all(r[i]==first[i] for i in indices) for r in rows[1:])
        _,ep,field,group=first[:4]
        keys=["all"]
        if red:
            if group in ("nominal","drift"):
                keys+=["metre","metre/"+layouts[int(field)-1]["lane"]]
            elif group in ("rows","combined"):
                keys.append("placement")
        elif "." not in group:
            keys.append("combined" if group=="combined" else "ordinary")
        for key in keys:
            counts[key]+=1
        if any(float(r[values[0]])<=0. or r[code]!="none" for r in rows):
            continue
        cols=[[float(r[i]) for i in values] for r in rows]
        for key in keys:
            shared[key]+=1
            s=clusters[key][ep]
            s[0]+=1
            for j,name in enumerate(paths):
                vals=cols[j]
                s[j+1]+=vals[0]
                times[key][name].append(vals[0])
                acc=table[key][name]
                for i,x in enumerate(vals):
                    acc[i]+=x

report={}
for key,n in counts.items():
    m=shared[key]
    rows={}
    pairs={}
    group=clusters[key]
    if m:
        for j,name in enumerate(paths):
            vals=dict(zip(physical,[v/m for v in table[key][name]]))
            vals["median"]=statistics.median(times[key][name])
            vals["post_landing"]=vals["elapsed"]-vals[end]
            rows[name]=vals
            for i,other in enumerate(paths):
                if i==j:continue
                mean=(table[key][name][0]-table[key][other][0])/m
                res=[s[j+1]-s[i+1]-mean*s[0] for s in group.values()]
                width=1.96*statistics.stdev(res)*len(res)**.5/m if len(res)>1 else 0.
                pairs[name+" minus "+other]=[mean,mean-width,mean+width]
    report[key]=dict(n=n,all_succeeded=m,means=rows,delta_s=pairs)
(out/"common.json").write_text(json.dumps(report,indent=2,sort_keys=True)+"\n")
print("SHARED",list(paths),dict(shared),flush=True)
