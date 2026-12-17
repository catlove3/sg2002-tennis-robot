"""Read-only trace extraction from completed jobs. No controller can read truth.

Connect the simulator's existing event logger for one case at a time. Require
byte-for-byte equality of the full CSV row including motion and encoder hashes.
"""
import csv, gzip, hashlib, json, os, re, subprocess, sys
from pathlib import Path
from contextlib import ExitStack
from events import BUS, WHEEL, unpack

frozen, previous, *jobs=sys.argv[1:]
d=Path(frozen)
here=Path.cwd()
work=here/"scratch"
emit=here/"out"
temp=work/"one.csv"
report=work/"once.csv"
libs=["-ldl","-lpthread","-lm","-l:libzstd.so.1","-l:libcrypto.so.3"]
path_label=json.loads(Path("bench/Decision.json").read_text())["choice"]
os.environ["OMP_NUM_THREADS"]="1"


def run(cmd):
    subprocess.run(cmd,cwd=work,check=True)


detail = "CORNERS" in os.environ
revised = "COMPARE_TURNS" in os.environ


def instrument():
    # Only the diagnostic copy in scratch. The backend's hashes are rechecked.
    path=work/"core/src/control.rs"
    s=path.read_text()
    for anchor, msg in [
        ("self.en_route.observe(self.state.pose(), red);",
         'eprintln!("observe {} {:?} {:?} {:?}",key,self.state.pose(),self.plant.red_edges(frame.serial),red.points());'),
        ("let finish = aim - Point::polar(crate::GRIP, (aim - pose.p).arg());",
         'eprintln!("bin {:?} pose {:?} ball {:?} clearance {}",bin,pose,aim,bin.to_segment(pose.p,finish));'),
        ("let from = self.model.stopped_pose(self.state.pose());\n            self.face((p - from.p).arg(), 4210 + j as u32)?;",
         'eprintln!("corner {:?} from {:?} pivot {:?} predicted {:?}",p,from,self.state.pose(),self.model.stopped_pose(self.state.pose()));'),
        ("self.pulse(cmd, false, 4220 + j as u32, 0.10)?;",
         'eprintln!("arrive {:?}",self.state.pose());'),
    ]:
        assert s.count(anchor)==1
        s=s.replace(anchor,anchor+"\n            "+msg)
    path.write_text(s)


if detail:
    instrument()


def build(job,one):
    sim=job/"scratch" if one else d/"src"
    # bridge.rs embeds the red bin positions even for an unsurveyed course.
    # Use the bridge from the specific run to maintain whole-row equivalence.
    if one:
        run(["rustc","--edition","2021","-C","opt-level=3","--cfg",'feature="sweep"',
             "--crate-type=rlib","--crate-name","tennis_route","core/src/lib.rs","-o","libtennis_route.rlib"])
        run(["rustc","--edition","2021","-C","opt-level=3","--extern","tennis_route=libtennis_route.rlib",
             "--crate-type=staticlib",sim/"sim/bridge.rs","-o","prior.a"])
    cpp=(sim/"replay.cpp").read_text()
    old="    Host host(in,true_chart,p,r.seed);"
    assert cpp.count(old)==1
    cpp=cpp.replace(old,r'''    ofstream trace(string(getenv("SIM_TRACE"))+"/walk.csv");
    trace<<setprecision(17);
    ofstream objects(string(getenv("SIM_TRACE"))+"/layout.csv");
    objects<<setprecision(17);
    for(auto q:truth.ball)objects<<"ball,"<<q.real()<<','<<q.imag()<<'\n';
    for(auto q:truth.bin)objects<<"bin,"<<q.real()<<','<<q.imag()<<'\n';
    Host host(in,true_chart,p,r.seed,&trace);''')
    (work/"observe.cpp").write_text(cpp)
    run(["g++","-std=c++17","-O3","-ffp-contract=off","-fopenmp","-I"+str(sim/"sim"),"-I"+str(d/"src"),
         "-c","observe.cpp","-o","observe.o"])
    after=job/"scratch/librust_replay.a"
    if detail:
        assert one
        run(["rustc","--edition","2021","-C","opt-level=3","--crate-type=rlib",
             "--crate-name","tennis_route","core/src/lib.rs","-o","libtennis_route.rlib"])
        after=work/"logged.a"
        run(["rustc","--edition","2021","-C","opt-level=3","--extern","tennis_route=libtennis_route.rlib",
             "--crate-type=staticlib",sim/"sim/bridge.rs","-o",after])
    for mode,l in [("before",work/"prior.a" if one else Path(previous)/"scratch/pace/librust_replay.a"),
                   ("after",after)]:
        run(["g++","-fopenmp","observe.o",l,*libs,"-o",mode])


def examples(source,one,layouts):
    first="surveyplan-twin5" if revised else "survey85"
    modes=[first,"release-survey-twin5"] if one else ["pace","race"]
    pool={}
    # First case per declared situation, in original generated order. Actual
    # times are not used to select the fastest demonstration.
    with ExitStack() as stack:
        readers=[csv.DictReader(stack.enter_context(gzip.open(source/(m+".csv.gz"),"rt"))) for m in modes]
        for i,(a,b) in enumerate(zip(*readers,strict=True)):
            if a["group"] not in ("nominal","drift","rows","combined"):
                continue
            ok=a["outcome"]=="none"
            done=b["outcome"]=="none"
            kind=None
            field=int(a["field"])
            if one:
                loc=layouts[field-1]
                if not a["group"] in ("nominal","drift"):
                    continue
                if revised:
                    if int(a["contact"]) and done:
                        kind="recovered"
                    elif int(b["contact"]) and ok:
                        kind="added"
                    elif ok and not done:
                        kind="lost"
                    elif not ok and done:
                        kind="saved"
                    elif done and ok and loc["lane"]=="blocked" and a["wheel_sha256"]!=b["wheel_sha256"]:
                        kind="curve"
                    elif done and ok and loc["lane"]=="blocked" and int(a["brakes"])!=int(b["brakes"]):
                        kind="curve"
                elif detail:
                    if int(b["contact"])>0 and b["stage"]=="0":
                        kind="touch-"+str(field)
                    elif done and abs(loc["angle"])>=130 and loc["distance"]<=.67:
                        kind="clear-"+str(field)
                elif loc["lane"]=="blocked" and done and not ok:
                    kind="bypass"
                elif ok and done and abs(loc["angle"])<1e-6:
                    if abs(loc["distance"]-.48)<1e-6 or abs(loc["distance"]-.55)<1e-6:
                        kind="front"
                elif ok and done and 85.<loc["angle"]<95. and loc["distance"]>.55:
                    kind="side"
                elif ok and done and int(b["partial"])>0 and int(b["survey"])>2:
                    kind="clipped"
                elif ok and not done:
                    kind="lost"
                elif not ok and done and loc["lane"]=="free":
                    kind="saved"
            elif ok and done and a["group"]=="nominal" and a["side"]=="0":
                kind="map"+str(field)
            elif ok and not done:
                kind="lost"
            elif not ok and done:
                kind="saved"
            elif ok and done and a["group"]=="combined" and a["side"]=="1":
                kind="compound"
            if kind and kind not in pool:
                pool[kind]=(i if one else i//4,a,b)
    return pool


def trace(job,row,before,one):
    env=os.environ|{"SIM_TRACE":str(work),"CTRL":"survey85" if one else "off"}
    env.pop("RIM_EDGES",None)
    if one:
        env["LOOK_FOR_RED"]="1"
        if revised:env["CTRL"]="surveyplan-twin5"
        if not before or revised:
            env["RED_MS"]="5"
    name="before" if before else "after"
    cfg=job/"scratch"/("config" if before or one else path_label)
    # The frozen ten-ball formatter omits both hashes on successes under
    # 60 s. Re-run the original, uninstrumented binary in extract mode first.
    if not row["bus_sha256"]:
        assert not row["wheel_sha256"] and one and 0.<float(row["land"])<60.
        plain=job/"scratch"/("play" if before else "release")
        subprocess.run([plain,temp,report,cfg,row["side"]],cwd=d,env=env,
                       check=True,stdout=subprocess.DEVNULL)
        with report.open() as f:
            original,=csv.DictReader(f)
        restored=original | {"bus_sha256":"","wheel_sha256":""}
        assert restored==row
        row=original
        unpack(work/"once.csv.bus.zst",row["bus_sha256"],BUS.size)
        unpack(work/"once.csv.wheel.zst",row["wheel_sha256"],WHEEL.size)
    log=subprocess.run([work/name,temp,report,cfg,row["side"]],cwd=d,env=env,
                       check=True,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE if detail else None)
    with report.open() as f:
        got,=csv.DictReader(f)
        assert got==row,[(k,v,got[k]) for k,v in row.items() if v!=got[k]]
    bus=unpack(work/"once.csv.bus.zst",row["bus_sha256"],BUS.size)
    unpack(work/"once.csv.wheel.zst",row["wheel_sha256"],WHEEL.size)
    events=[]
    with (work/"walk.csv").open() as f:
        for e in csv.DictReader(f):
            events.append([int(e["stage"]),float(e["t_s"]),e["action"],
                           float(e["x"]),float(e["y"]),float(e["yaw"])])
    frames=[i for i,e in enumerate(events) if e[2] in ("image","no_obs")]
    estimates=[]
    index=0
    for rec in BUS.iter_unpack(bus):
        if rec[0] in (6,10):
            index+=1
        if rec[0]==7:
            assert 0<index<=len(frames)
            estimates.append([frames[index-1],*rec[4:9]])
    assert abs(index-len(frames))<=1
    points={"ball":[],"bin":[]}
    with (work/"layout.csv").open() as f:
        for k,x,y in csv.reader(f):
            if not one or not points[k]:
                points[k].append([float(x),float(y)])
    return dict(**({"internal":log.stderr.decode().splitlines()} if detail else {}),points=points,frames=events,estimates=estimates,bus=row["bus_sha256"],
                wheels=row["wheel_sha256"],outcome=row["outcome"],route=row["route"],
                time=float(row["land" if one else "ten"]),elapsed=float(row["elapsed"]))


for label in jobs:
    assert re.fullmatch(r"decision-\d{8}-\d{6}-(?:final|onesight|onefusion|onelane|tapes)",label)
    job=here.parent/label
    source=job/"out"
    assert (source/"status").read_text().strip()=="0"
    for line in (source/"source.sha256").read_text().splitlines():
        digest,name=line.split()
        if name.startswith("core/"):
            assert hashlib.sha256((here/name).read_bytes()).hexdigest()==digest,name
    one=(source/"layouts.json").exists()
    layouts=json.loads((source/"layouts.json").read_text()) if one else None
    build(job,one)
    pool=examples(source,one,layouts)
    demo=[]
    with gzip.open(source/"input.csv.gz","rt") as f:
        header=next(f)
        select={t[0] for t in pool.values()}
        inputs={i:line for i,line in enumerate(f) if i in select}
    for kind,(index,a,b) in pool.items():
        temp.write_text(header+inputs[index])
        left=trace(job,a,True,one)
        right=trace(job,b,False,one)
        assert left["points"]==right["points"]
        demo.append(dict(name=kind,episode=a["episode"],field=a["field"],group=a["group"],side=a["side"],
                         one=one,before=left,after=right))
        print("MATCH",label,kind,a["episode"],a["field"],a["side"],len(left["frames"]),len(right["frames"]),flush=True)
    assert demo or revised
    (emit/(label+".json")).write_text(json.dumps(demo,separators=(",",":"))+"\n")
