"""One ball, one red bin. Matched noise across placements and controllers."""
import csv, gzip, hashlib, json, os, random, statistics, subprocess, sys
from collections import Counter, defaultdict
from pathlib import Path

from base.generate import HEADER
from policy import write_config
from scenes import draw, FAMILIES

d, phase, batch, count, *modes = sys.argv[1:]
work = Path("scratch").resolve()
out = Path("out")
(out / "invocation.json").write_text(json.dumps(sys.argv[2:]) + "\n")
stock = json.loads(Path("bench/Stock-B.json").read_text())
if modes and modes[0]=="fine":
    stock["config"]["fine"]=1
    modes.pop(0)
if modes and modes[0].startswith("wire"):
    wire=int(modes.pop(0)[4:])
    assert 0<=wire<=10
    stock["config"]["wire"]=wire*0.001
if modes and modes[0].startswith("lag"):
    ms=int(modes.pop(0)[3:])
    assert 0<=ms<=120
    stock["config"]["extra_frame"]=ms*0.001
cfg = work / "config"
write_config(cfg, stock["config"])
layouts = json.loads((out / "layouts.json").read_text())
rng = random.Random("redbin-full-20261215-" + batch)
lines = [",".join(HEADER)]
n = int(count)
pressure=phase in ("pressone","severe")
# The 10-ball layout disturbance moves balls 5..9, all absent here.
families=([f"{name}.{level}" for name in FAMILIES if name!="layout" for level in (1,2,3)]
          if pressure else ["nominal","drift","rows","combined"])
namespace,part=divmod(int(batch),1000)
assert 8<=part<128 and 0<=namespace<2**32 and n*len(families)<2**23
for j,family in enumerate(families):
    for i in range(n):
        row = draw(rng,"one",part,j*n+i,1,family,namespace=namespace)
        for layout in layouts:
            row[1] = layout["id"]
            lines.append(",".join(map(str,row)))
inputs = work / "input.csv"
inputs.write_text("\n".join(lines) + "\n")


def archive(path):
    with gzip.open(out/(path.name+".gz"),"wb",compresslevel=2) as f:
        f.write(path.read_bytes())


archive(inputs)
commands=("brakes","retakes","aligns","pivots","arm_reads","moving_views","still_views","seen_early","edge_early","scouting")


def play(mode):
    path = work / (mode+".csv")
    opt=cfg
    poll,_,rest=mode.partition("-")
    ctrl=mode
    if poll.startswith("poll"):
        opt=work/poll
        write_config(opt,stock["config"]|{"poll_ms":int(poll[4:])})
        ctrl=rest
    ctrl,marker,channel=ctrl.partition("-with-")
    env=os.environ|{"CTRL":ctrl}
    env.pop("LOOK_FOR_RED",None)
    env.pop("RED_MS",None)
    env.pop("RIM_EDGES",None)
    channels=dict(miss="MISS_BALL",noise="PIXEL_SD",narrow="WIDTH_BIAS",wide="WIDTH_BIAS",
                  echo="ECHO_RATE",left="OFFSET_X",right="OFFSET_X",tall="HEIGHT_BIAS",
                  short="HEIGHT_BIAS",up="OFFSET_Y",down="OFFSET_Y")
    env.pop("SPHERE_FILTER",None)
    for k in channels.values():
        env.pop(k,None)
    if marker or phase in ("sensor","sensorcircle"):
        import re
        if marker:
            assert phase in ("floor","sensor","sensorcircle") and channel
            items=channel.split("-")
        else:
            assert mode.startswith("release-survey-twin")
            items=mode.split("-")[3:]
        for item in items:
            if item in ("raw","fit","aspect","ground","both","cut","bias2","bias8","refwidth","refbox","refcut","joint"):
                env["SPHERE_FILTER"]=item
                continue
            found=re.fullmatch(r"(miss|noise|narrow|wide|echo|left|right|delay|tall|short|up|down)([0-9]+)",item)
            assert found, item
            name,x=found.groups()
            v=int(x)
            if name=="delay":
                opt=work/("config-"+mode)
                write_config(opt,stock["config"]|{"extra_frame":v*.001})
            else:
                size={"miss":.001,"echo":.001,"noise":.1,"left":-1,"right":1,"narrow":-.01,"wide":.01,
                      "up":-1,"down":1,"tall":.01,"short":-.01}
                env[channels[name]]=str(v*size[name])
    if "rays" in mode or "rimedge" in mode:
        env["RIM_EDGES"]="1"
    for x in mode.split("-"):
        if x.startswith("twin"):
            assert phase in ("floor","sensor","sensorcircle","junction","colour","fusion","onefusion","tapes","centre","onelane","pressone","severe","onesight","cues","closeup")
            env["RED_MS"]=str(int(x[4:]))
    if "survey" in mode:
        env["LOOK_FOR_RED"]="1"
    program=work/("release" if ctrl.split("-")[0]=="release" else "play")
    subprocess.run([program, inputs, path, opt], cwd=d, env=env, check=True)
    with (out/"raw.sha256").open("a") as f:
        f.write(hashlib.sha256(path.read_bytes()).hexdigest()+"  "+path.name+"\n")
    if phase in ("floor","sensor","sensorcircle","oneproof","oneval","frontier","onefusion","tapes","onelane","severe","onesight"):
        archive(path)
    rows = []
    with path.open() as f:
        for i,r in enumerate(csv.DictReader(f)):
            trial, field, group, heavy, seed = lines[1+i].split(",",5)[:5]
            assert (trial,field,group,heavy,seed)==tuple(r[j] for j in ("episode","field","group","heavy","seed"))
            assert int(r["disagree"])==0 and r["field"]==r["route"]
            land = float(r["land"])
            if land>0 and r["outcome"]!="none":
                assert r["code"]!="0" and float(r["hit1"])==land
                with (out/"post_land.jsonl").open("a") as log:
                    log.write(json.dumps([mode,trial,field,land,r["elapsed"],r["outcome"]])+"\n")
                land=-1.
            if land>0:
                assert abs(float(r["hit1"])-land)<1e-8 and r["outcome"]=="none" and r["code"]=="0"
                assert r["grips"]==r["detached"]=="1" and int(r["checks"])>=1 and not int(r["contact"])
                assert abs(float(r["elapsed"])-sum(float(r[k]) for k in ("boot","drive","rotate","watch","arm")))<1e-5
            else:
                assert r["outcome"]!="none"
            rows.append((trial,int(field),group,r["outcome"],land,int(r["contact"])>0,
                         *[float(r[k]) for k in ("boot","drive","rotate","watch","arm","frames")],
                         *[int(r[k]) for k in ("stage","survey","located","partial","empty","full","red_checks","last_cmd",*commands)]))
    assert len(rows)==n*len(families)*len(layouts)
    path.unlink()
    return rows


def stats(pairs):
    k=len(pairs)
    both=[]
    under13=under14=faster=0
    times=[]
    dif=defaultdict(lambda:[0,0,0.,0,0])
    before=after=prior_touch=touch=gain=loss=0
    reasons=Counter()
    unconfirmed=Counter()
    collisions=Counter()
    for a,b in pairs:
        ok1,ok2 = a[4]>0,b[4]>0
        before+=ok1
        after+=ok2
        if ok2:
            under13+=b[4]<13.
            under14+=b[4]<14.
            times.append(b[4])
        prior_touch+=a[5]
        touch+=b[5]
        gain+=ok2 and not ok1
        loss+=ok1 and not ok2
        g=dif[a[0]]
        g[0]+=ok2-ok1
        g[1]+=1
        g[4]+=b[5]-a[5]
        if ok1 and ok2:
            both.append((a,b))
            faster+=b[4]<a[4]
            g[2]+=b[4]-a[4]
            g[3]+=1
        if not ok2:
            reasons[b[3]]+=1
            if b[5]:
                collisions[str(b[12])+"/"+b[3]]+=1
            if b[3]=="unconfirmed":
                if b[12]!=1:
                    unconfirmed["pickup"]+=1
                elif b[13]>0 and not b[14]:
                    unconfirmed["before_fix"]+=1
                elif b[18]:
                    unconfirmed["red_inspection"]+=1
                else:
                    unconfirmed["red_approach"]+=1
    def interval(val,den):
        n=sum(g[den] for g in dif.values())
        if not n:
            return None
        m=sum(g[val] for g in dif.values())/n
        s=[g[val]-g[den]*m for g in dif.values()]
        err=1.96*statistics.stdev(s)*len(s)**.5/n if len(s)>1 else 0.
        return [m,m-err,m+err]
    def avg(which):
        return {name:sum(ab[which][j] for ab in both)/len(both)
                for name,j in zip(("land","boot","drive","rotate","watch","arm","terminal_frames","search_frames","clipped","empty","full",*commands),
                                  (4,6,7,8,9,10,11,13,15,16,17,*range(20,20+len(commands))))}
    return dict(n=k,prior=before,completed=after,prior_contact=prior_touch,contacts=touch,gained=gain,lost=loss,
                hits_by_stage=collisions,under13=under13,under14=under14,faster=faster,mean_land=statistics.mean(times) if times else None,
                median=statistics.median(times) if times else None,unconfirmed=unconfirmed,both=len(both),delta_s=interval(2,3),delta_success=interval(0,1),delta_contact=interval(4,1),
                previous=avg(0) if both else None,current=avg(1) if both else None,faults=reasons)


if modes and modes[0]=="space":
    from search import latin
    m = "arc1200-view100-pp180"
    modes = ["closed","serial","serial-closed",m,m+"-roll600-ready620",m+"-shot60"]
    for sync in ["sync0","sync15","sync30"]:
        for s in ["", "-shot60", "-shot60-shbin100", "-shot60-shbin80-ext2000", "-shot60-shbin80-pace100"]:
            modes.append(m+"-roll600-"+sync+s)
    rows=latin("one-joint-"+batch,300,[(200,2400),(60,125),(80,290),(18,98),(15,150),
                                       (0,20),(10,1100),(15,26),(10,28),(0,200),(120,790)])
    for a,v,p,x,y,z,r,k,g,b,duration in rows:
        modes.append(f"arc{a}-view{v}-pp{p}-shot{x}-shbin{y}-sync{z}-roll{r}-reach{k}-rim{g}-pace{b}-dur{duration}")
    (out/"modes.txt").write_text("\n".join(modes)+"\n")
def best_land(pairs, size):
    # Within one layout and one perturbation family, take the best valid
    # time in disjoint blocks. An empty block has no eligible time.
    groups=defaultdict(list)
    for a,b in pairs:
        if a[2] in ("nominal","drift"):
            groups[a[1:3]].append((a[4],b[4]))
    blocks=[]
    for values in groups.values():
        assert len(values)%size==0
        for start in range(0,len(values),size):
            block=values[start:start+size]
            blocks.append(tuple(min((v for v in view if v>0),default=None) for view in zip(*block)))
    both=[(a,b) for a,b in blocks if a is not None and b is not None]
    return dict(n=len(blocks),before=sum(a is not None for a,b in blocks),after=sum(b is not None for a,b in blocks),
                both=len(both),faster=sum(b<a for a,b in both),
                mean=statistics.mean(b for _,b in both) if both else None,
                saved=statistics.mean(a-b for a,b in both) if both else None,
                median=statistics.median(a-b for a,b in both) if both else None)


def graph(mode, baseline, source, cur):
    groups=defaultdict(list)
    for a,b in zip(source,cur,strict=True):
        assert a[:3]==b[:3]
        layout=layouts[a[1]-1]
        tag = "layout"+str(a[1])
        if pressure:
            kind,level=a[2].split(".")
            groups["level"+level].append((a,b))
            kind="stress/"+kind
        else:
            kind = "metre" if a[2] in ("nominal","drift") else "placement"
        lane=layout["lane"]
        if phase=="floor":
            r=layout["distance"]
            zone="near" if r<.385 else "middle" if r<=.925 else "far"
            groups[kind+"/"+zone].append((a,b))
            groups[kind+"/"+zone+"/"+lane].append((a,b))
        for key in ["all",kind,a[2],tag,kind+"/"+tag,lane,kind+"/"+lane,
                    "r"+str(round(layout["distance"],2)),"a"+str(round(layout["angle"],2))]:
            groups[key].append((a,b))
    report={k:stats(v) for k,v in groups.items()}
    if phase in ("onelane","onesight","onefusion","floor") and n%16==0:
        report["fastest"]={k:best_land(groups["metre"],k) for k in (1,2,4,8,16)}
        assert report["fastest"][1]["after"]==report["metre"]["completed"]
    report["baseline"]=baseline
    (out/(mode+".json")).write_text(json.dumps(report,indent=2)+"\n")
    for key in (["all","level1","level2","level3"] if pressure
                else ["all","metre","placement","metre/free"]):
        r=report[key]
        print("RESULT",mode,key,r["n"],r["completed"],r["prior"],r["contacts"],r["prior_contact"],
              round((r.get("delta_s") or [999])[0],5),r["current"] and round(r["current"]["land"],5),flush=True)
    del groups

if modes and modes[0]=="matrix":
    assert phase in ("floor","sensor","sensorcircle")
    assert Path("core/src/anchor.rs").exists() and Path("core/src/pickup.rs").exists()
    reference="release-survey-twin5"
    split=modes.index("versus")
    treatments=modes[1:split]
    variants=modes[split+1:]
    assert treatments and variants
    # All variants draw identical frame noise for a given exposure key.
    for t in treatments:
        name=reference+"-with-"+t
        raw=play(name)
        graph(name,name,raw,raw)
        for method in variants:
            controller,_,lens=method.partition(".")
            key=controller+"-with-"+t+("-"+lens if lens else "")
            assert key!=name
            candidate=play(key)
            graph(key,name,raw,candidate)
            del candidate
        del raw
    raise SystemExit(0)

if phase in ("sensor","sensorcircle") and modes and modes[0]=="compare":
    variants=modes[1].split(".")
    assert set(variants)<=set(["fit","aspect","ground","both","cut","bias2","bias8","refwidth","refbox","refcut","joint"])
    assert Path("core/src/scale.rs").exists()
    for treatment in modes[2:]:
        name="release-survey-twin5"+("" if treatment=="raw" else "-"+treatment)
        raw=play(name)
        graph(name,name,raw,raw)
        for method in variants:
            key=name+"-"+method
            corrected=play(key)
            graph(key,name,raw,corrected)
            del corrected
        del raw
    raise SystemExit(0)

if phase in ("sensor","sensorcircle") or (modes and modes[0]=="paired"):
    if modes[0]=="paired":
        modes.pop(0)
    assert modes[0] in ("release-survey-twin5","surveyplan-twin5-lane145-horizon220-pose25")
    ref=play(modes[0])
    graph(modes[0],modes[0],ref,ref)
    for mode in modes[1:]:
        candidate=play(mode)
        graph(mode,modes[0],ref,candidate)
        del candidate
    raise SystemExit(0)

ref = play("off")
# Match on information available at launch. Unsurveyed controls must
# themselves find the red bin. A known bin is a separate comparison.
unknown = "survey85"
blind = play(unknown) if any("survey" in m for m in modes) else None
v2="surveyplan-twin5-lane145-horizon220-pose25"
compare_v2=v2 in modes and "release-survey-twin5" in modes
compare = "surveyplan-twin5" in modes and "release-survey-twin5" in modes
retained = {}
for mode in dict.fromkeys(["off",*([unknown] if blind else []),*modes]):
    cur = ref if mode=="off" else blind if mode==unknown else play(mode)
    baseline = unknown if "survey" in mode else "off"
    graph(mode,baseline,blind if baseline==unknown else ref,cur)
    if compare_v2 and mode in (v2,"release-survey-twin5"):
        retained[mode]=cur
    if compare and mode in ("surveyplan-twin5","release-survey-twin5"):
        retained[mode]=cur
    del cur
if compare_v2:
    graph("v2pair",v2,retained[v2],retained["release-survey-twin5"])
if compare:
    graph("revision","surveyplan-twin5",retained["surveyplan-twin5"],retained["release-survey-twin5"])
