"""Paired rare-contact replication. Do not change the locked controller.

For each noise draw, visit all 44 placements. Store a vector per draw to
estimate clustered uncertainty. Save every failure with contact and its
matching outcome. Raw input and all output hashes permit exact reruns.
"""
import csv, gzip, hashlib, json, os, random, subprocess, sys
from collections import Counter, defaultdict
from pathlib import Path
from base.generate import HEADER
from policy import write_config
from scenes import draw

d,first,count,repeats,*modes=sys.argv[1:]
n=int(count)
first=int(first)
repeats=int(repeats)
domain,base_part=divmod(first,1000)
assert base_part>=8 and base_part+repeats<=128 and domain<2**32 and 2*n<2**23
base=["off","release","survey85","release-survey","release-survey-twin5"]
rolling=["survey85","surveyplan-twin5-lane145-horizon220-pose25","release-survey-twin5"]
combined=rolling[:2]+[rolling[1]+"-skip10-resume65-outer570","release-survey-twin5-rimedge"]
assert modes in (base,base+["surveyplan-twin5"],rolling,combined)
work=Path("scratch").resolve()
out=Path("out")
(out/"invocation.json").write_text(json.dumps(["rare"]+sys.argv[2:])+"\n")
cfg=work/"config"
stock=json.loads(Path("bench/Stock-B.json").read_text())
write_config(cfg,stock["config"])
layouts=json.loads((out/"layouts.json").read_text())
size=len(layouts)
assert size==44
cases=work/"input.csv"
columns=["n","a","b","ca","cb","both","time_a","time_b","sum_a","sum_b","gain","loss",
         "only_a_contact","only_b_contact","under13_a","under13_b","faster"]
match=[(0,1),(2,3),(2,4),(3,4)]
if len(modes)>5:match.extend([(5,4),(2,5)])
if modes==rolling:match=[(0,1),(1,2),(0,2)]
if modes==combined:match=[(0,1),(1,2),(0,2),(2,3),(1,3),(0,3)]
totals=defaultdict(Counter)
by_site=defaultdict(Counter)
issues=defaultdict(Counter)
raw={}


def sha(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()


def execute(batch,mode):
    tag="release" if mode.startswith("release") else "play"
    target=work/(mode+".csv")
    env=os.environ|{"CTRL":mode if tag=="play" else "off"}
    env.pop("RED_MS",None)
    env.pop("RIM_EDGES",None)
    env.pop("LOOK_FOR_RED",None)
    env.pop("SPHERE_FILTER",None)
    if "rimedge" in mode:
        env["RIM_EDGES"]="1"
    if "survey" in mode:
        env["LOOK_FOR_RED"]="1"
    if "twin5" in mode:
        env["RED_MS"]="5"
    subprocess.run([work/tag,cases,target,cfg],env=env,cwd=d,check=True)
    raw[f"{batch}/{mode}.csv"]=sha(target)
    return target


def slim(f,identities):
    reader=csv.reader(f)
    h=next(reader)
    assert h[9]=="outcome" and h[12]=="land" and h[13]=="contact"
    valid=h.index("disagree")
    for i,r in enumerate(reader):
        assert r[1]==identities[i//size][0] and int(r[2])==i%size+1 and r[6]==identities[i//size][1]
        assert r[valid]=="0" and r[4]==r[2]
        ok=r[9]=="none"
        assert ok==(r[8]=="0")
        if ok:
            assert float(r[12])>0. and r[12]==r[22] and r[13]=="0"
        yield (float(r[12]) if ok else 0.,int(r[13])>0,r[9],r[10],r[-2],r[-1])
    assert i+1==len(identities)*size


def vector(a,b):
    x,ca=a[:2]
    y,cb=b[:2]
    both=x>0 and y>0
    return [1,x>0,y>0,ca,cb,both,x*both,y*both,x,y,y>0==x,x>0==y,
            ca and not cb,cb and not ca,0<x<13.,0<y<13.,both and y<x]


def go(batch,clusters,contacts):
    rng=random.Random("redbin-full-20261215-"+str(batch))
    obs=[]
    with cases.open("w") as f:
        f.write(",".join(HEADER)+"\n")
        for j,family in enumerate(("nominal","drift")):
            for i in range(n):
                row=draw(rng,"one",batch%1000,j*n+i,1,family,namespace=domain)
                obs.append((str(row[0]),str(row[4]),family))
                for layout in layouts:
                    row[1]=layout["id"]
                    f.write(",".join(map(str,row))+"\n")
    raw[f"{batch}/input.csv"]=sha(cases)
    paths=[execute(batch,m) for m in modes]
    handles=[p.open() for p in paths]
    streams=[slim(h,obs) for h in handles]
    for ep,(key,seed,group) in enumerate(obs):
        sums=[[0]*len(columns) for _ in match]
        for j in range(size):
            row=[next(s) for s in streams]
            if any(r[1] for r in row):
                contacts.writerow([batch,key,seed,group,j+1,*[json.dumps(r,separators=(",",":")) for r in row]])
            for m,r in zip(modes,row):
                if not r[0]:issues[m][r[2]+"/"+r[3]]+=1
            for k,(i,l) in enumerate(match):
                v=vector(row[i],row[l])
                s=sums[k]
                for c,t in enumerate(v):s[c]+=t
                by_site[f"{k}/{j+1}"].update(dict(zip(columns,v)))
        for k,s in enumerate(sums):
            totals[str(k)].update(dict(zip(columns,s)))
            clusters.writerow([batch,key,group,k,*s])
    for x in streams:assert next(x,None) is None
    for h in handles:h.close()
    print("PAIRED",batch,totals["2"],flush=True)


with gzip.open(out/"clusters.csv.gz","wt") as c,gzip.open(out/"contacts.csv.gz","wt") as h:
    s=csv.writer(c)
    z=csv.writer(h)
    s.writerow(["batch","episode","group","pair",*columns])
    z.writerow(["batch","episode","seed","group","site",*modes])
    for i in range(first,first+repeats):
        go(i,s,z)
result=dict(modes=modes,comparisons=match,totals=totals,sites=by_site,failures=issues,raw=raw)
(out/"rare.json").write_text(json.dumps(result,indent=2)+"\n")
code=hashlib.sha256()
for row in (out/"source.sha256").read_text().splitlines():
    if row.split()[1].startswith("core/"):code.update((row+"\n").encode())
audit=dict(core=code.hexdigest(),files={p.name:sha(p) for p in out.iterdir() if p.is_file()})
(out/"manifest.json").write_text(json.dumps(audit,indent=2)+"\n")
