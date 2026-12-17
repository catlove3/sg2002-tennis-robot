"""Derive a one-ball replay in scratch. Never write the reference tree.

The stock runner has fixed arrays, ten deliveries and four rules. Retain the
motor, camera, gripper, flight, cross-check and contact computations. Change the
fixture and the required number of successful deliveries. Pass the same public
mount dimensions and nominal red-bin position to Rust and the scene loader.
"""
import difflib
import hashlib
import json
import math
from pathlib import Path
import random
import sys

src = Path(sys.argv[1]) / "src"
work = Path("scratch")
diff = []
rewritten = set()


def edit(name, changes):
    before = ((work if name in rewritten else src) / name).read_text()
    rewritten.add(name)
    after = before
    for a, b, n in changes:
        assert after.count(a) == n, (name, a, after.count(a))
        after = after.replace(a, b)
    diff.extend(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
                                     "ten/" + name, "one/" + name))
    (work / name).write_text(after)


start = (1.2, 2.07)
front = 0.110
standoff = 0.210
pickup = (start[0], start[1] - 1.0 - front + standoff)
angles = (0,30,-30,60,-60,90,-90,120,-120,135,-135)
bins = []
phase,batch=sys.argv[2:4]
layout_rng=random.Random("calibration-red-mount-"+batch)
def placement_grid():
    if phase == "floor":
        # Uniform area on the whole modeled floor. Reject only a bucket
        # crossing a wall or intersecting the nominal ball or initial body.
        # No rejection on lane clearance, camera coverage or deliverability.
        accepted=0
        while accepted<768:
            x=layout_rng.uniform(.110,2.290)
            y=layout_rng.uniform(.110,2.290)
            if math.hypot(x-start[0],y-(start[1]-1.-front)) <= .110+.0335:
                continue
            # Rounded body in cases.hpp. Axle points towards -Y.
            a=max(0.,abs(x-start[0])-(.105-.015))
            b=max(0.,abs(y-start[1])-(.110-.015))
            if math.hypot(a,b) <= .110+.015:
                continue
            u=x-pickup[0]
            v=pickup[1]-y
            yield math.hypot(u,v),math.degrees(math.atan2(u,v))
            accepted+=1
    elif phase == "junction":
        # Tight turns, the gripper arc, and bins near the initial axle.
        # Keep both sides and all outcomes. This grid is diagnostic only.
        for d in (.390,.410,.450,.515,.575,.60,.625,.645,.665):
            for a in (126,132,135,138,143,148,152,156,158,160,162,165,170,175,179):
                if math.hypot(d*math.sin(math.radians(a)),.9+d*math.cos(math.radians(a)))>.256:
                    yield d,a
                    yield d,-a
        for d in (.385,.390,.400,.410):
            for a in (0,5,-5,10,-10,14,-14,17,-17):
                yield d,a
    elif phase in ("centre","onelane"):
        # Placement is a control variable only if the official layout allows it.
        for j in range(42,55,2):
            for k in (0, -2, 2, -5, 5):
                yield j*.01,k
    elif phase in ("pressone","severe"):
        for d in (.48,.65,.85):
            for a in (0,30,-30,90,-90,135,-135):
                yield d,a
    elif phase in ("geometry","frontier","closeup"):
        # No horizontal displacement is suppressed in the sweep around straight ahead.
        for j in range(38,71,2):
            for k in (0,2,-2,4,-4,8,-8,12,-12,20,-20,30,-30):
                yield j*0.01,k
    elif phase in ("sensorcircle","randomone","newred","oneval","colour","fusion","onefusion","tapes"):
        # Stratify the full circle. Only exclude poses physically overlapping
        # the initial stationary chassis. Keep obstructed lanes for diagnosis.
        for j in range(48):
            while True:
                d=layout_rng.uniform(.385,.925)
                k=layout_rng.uniform(180*j/48,180*(j+1)/48)
                if math.hypot(d*math.sin(math.radians(k)),.9+d*math.cos(math.radians(k)))>.256:
                    break
            yield d,k
            yield d,-k
    else:
        for d in (.41,.55,.70,.85):
            for a in angles:
                yield d,a

for distance,angle in placement_grid():
        phi = math.radians(angle)
        e = math.sin(phi), -math.cos(phi)
        p = [round(pickup[i]+distance*e[i], 12) for i in range(2)]
        assert all(.11 < a < 2.29 for a in p)
        # Geometric distance to the nominal straight approach. The expanded
        # chassis half-width and bin radius give a side collision at 0.215 m.
        near_y=min(max(p[1],pickup[1]),start[1])
        gap=math.hypot(p[0]-pickup[0],p[1]-near_y)
        bins.append(dict(id=len(bins)+1,distance=distance,angle=angle,xy=p,
                         lane="blocked" if gap<=0.215 else "free",minimum_m=gap))
Path("out/layouts.json").write_text(json.dumps(bins,indent=2)+"\n")
coords = ",".join("{"+str(x)+","+str(y)+"}" for x,y in (b["xy"] for b in bins))
n = len(bins)
# The unused fixed array entry for a bin is far outside the field in C++.
# It is not rendered, and no second bin participates in Rust association.
edit("sim/world.hpp",[
    ("int floor_mask=1023", "int floor_mask=1",1),
    ("for(int i=0;i<2;i++){\n                if(missing(80+i))",
     "for(int i=0;i<1;i++){\n                if(missing(80+i))",1),
])
edit("sim/judge.inc",[("delivered==10","delivered==1",3)])
edit("sim/bridge.rs",[
    ("    if id >= 1000 {return bank(id);}", f"""    if id >= 1 && id <= {n} {{
        static SINGLE: [OnceLock<Result<Course, Fault>>; {n}] = [const {{ OnceLock::new() }}; {n}];
        if std::env::var_os("LOOK_FOR_RED").is_some() {{
            static UNSURVEYED: OnceLock<Result<Course,Fault>>=OnceLock::new();
            return UNSURVEYED.get_or_init(||Course::find_red(
                Pose{{p:Point::new({start[0]},{start[1]}),yaw:-std::f64::consts::FRAC_PI_2}},
                {front})).as_ref().map_err(|e|*e);
        }}
        let bins: [[f64;2];{n}] = [{coords.replace("{","[").replace("}","]")}];
        let i=(id-1) as usize;
        let [x,y]=bins[i];
        return SINGLE[i].get_or_init(||Course::one_ball(
            Pose{{p:Point::new({start[0]},{start[1]}),yaw:-std::f64::consts::FRAC_PI_2}},
            {front},Point::new(x,y))).as_ref().map_err(|e|*e);
    }}
    if id >= 1000 {{return bank(id);}}""",1),
    ("        let detections = self.decode(kind, &rep)?;\n        Ok(Frame {", """        let mut detections = self.decode(kind, &rep)?;
        if kind==Kind::Bin && tennis_route::single::survey_key(key) && rep.n==1 &&
           detections.points().is_empty() && tennis_route::preview::strategy().coarse {
            let sensor=self.policy.ok_or(Fault::Calibration)?.0;
            detections=tennis_route::single::coarse_red(sensor,self.mount,rep.z[0],rep.z[1])?;
        }
        Ok(Frame {""",1),
    ("report.completed_actions != 20","report.completed_actions != 2",1),
])
cpp = (src/"replay.cpp").read_text()
between = lambda a,b:cpp[cpp.index(a):cpp.index(b,cpp.index(a))]
edit("replay.cpp",[
    ("auto in=make_input(route,rig,cal);",
     'auto in=make_input(getenv("LOOK_FOR_RED")?1:route,rig,cal);',1),
    ('    if(code || g.ten<=0.',r'''    int stage=0,looks=0,red_found=0,clipped=0,blank=0,seen=0,inspect=0,last_cmd=0;
    int brakes=0,retakes=0,aligns=0,pivots=0,arm_reads=0,moving_views=0,still_views=0;
    int seen_early=0,edge_early=0,scouting=0;
    bool moving=false;
    auto stride=sizeof(BusEvent)+sizeof(Reply)+4;
    assert(tape::events.size()%stride==0);
    for(size_t pos=0;pos<tape::events.size();pos+=stride){
        BusEvent e{};Reply z{};
        memcpy(&e,tape::events.data()+pos,sizeof(e));
        memcpy(&z,tape::events.data()+pos+sizeof(e),sizeof(z));
        if(e.tag==1)stage=e.key;
        if(e.tag==2&&e.y){
            pivots++;
            if(e.key<64 && e.key%32==22)aligns++;
        }
        if(e.tag==3)moving=true;
        if(e.tag==4){brakes++;moving=false;}
        if(e.tag==13)arm_reads++;
        if(e.tag==6){
            retakes+=e.key>=2020;
            moving_views+=moving;
            still_views+=!moving;
            if(stage==0 && z.z[12]==1.){
                seen_early+=z.z[14]>0.;
                edge_early+=z.v[13]>z.v[12] && !z.z[14];
                scouting+=e.key>=1789&&e.key<1800;
            }
        }
        if(stage!=1)continue;
        if(e.tag==6 && ((e.key>=1200&&e.key<1500)||(e.key>=1520&&e.key<1700)||(e.key>=1800&&e.key<2020))){
            looks++;
            clipped+=z.hint!=0;
            blank+=z.hint==0 && z.n==0;
            seen+=z.n>0;
        }
        if(e.tag==7 && looks)red_found=1;
        if(e.tag==10)inspect++;
        if(e.tag!=9 && e.tag!=11)last_cmd=e.tag;
    }
    s<<','<<looks<<','<<red_found<<','<<clipped<<','<<blank<<','<<seen<<','<<inspect<<','<<last_cmd;
    s<<','<<brakes<<','<<retakes<<','<<aligns<<','<<pivots<<','<<arm_reads<<','<<moving_views<<','<<still_views
     <<','<<seen_early<<','<<edge_early<<','<<scouting;
    if(code || g.ten<=0.''',1),
    (',bus_sha256,wheel_sha256',',survey,located,partial,empty,full,red_checks,last_cmd,brakes,retakes,aligns,pivots,arm_reads,moving_views,still_views,seen_early,edge_early,scouting,bus_sha256,wheel_sha256',1),
    ("(r.field==1||r.field==2)",f"(r.field>=1&&r.field<={n})",1),
    ("    disturb(r,truth,p);","""    disturb(r,truth,p);
    if(r.group=="nominal" || r.group=="drift")
        truth.ball[0]=truth.start.p+1.110*unit(truth.start.th);""",1),
    ('assert(points==g.score && (g.ten>0.)==(g.failure=="none"));',
     """assert(points==g.score);
    assert((g.ten>0.)==(host.plant.arrivals[0]>0.));
    assert(g.ten<=0. || (g.ten==host.plant.arrivals[0] && cross.held==1 && cross.scored==1));
    assert((g.failure=="none")==(code==0));
    if(g.failure=="none")assert(g.ten>0.);""",1),
    ("cross.held==10 && cross.scored==10","cross.held==1 && cross.scored==1",1),
    (between('    const string charts=','    const auto& idx=rows;'),f"""
    const Point bins[]={{{coords}}};
    vector<Plan> plans;
    for(auto red:bins){{
        Plan p{{}};
        p.room.start={{Point({start[0]},{start[1]}),-pi/2}};
        p.room.bin[0]=red;
        p.room.bin[1]=Point(100.,100.);
        p.room.ball[0]=p.room.start.p+1.110*unit(p.room.start.th);
        p.path.push_back(Ref{{1,0,false,false,{{}},0.,0.,2.2}});
        p.path.push_back(Ref{{1,0,true,false,{{}},0.,0.,1.3}});
        plans.push_back(p);
    }}
""",1),
    ("idx.size()*4","idx.size()",1),
    ("idx[job/4]","idx[job]",1),
    ("int side=extract?side_only:job%4;","int side=0;",1),
    ("int table=(scene.field-1)*4+side;","int table=scene.field-1;",1),
    ("opt=map_rule_policy_v4.at(table)","opt=map_rule_policy_v4.at(0)",1),
    ("ids[table],side,car","table+1,side,car",1),
    ('score,ten,contact','score,land,contact',1),
])
if phase in ("floor","sensor","sensorcircle","junction","colour","fusion","onefusion","tapes","rare","centre","onelane","pressone","severe","onesight","cues","closeup"):
    from colour import apply
    apply(edit)
integrated = Path("core/src/anchor.rs").is_file() and Path("core/src/pickup.rs").is_file()
if phase in ("sensor","sensorcircle") or (integrated and phase=="floor"):
    # Only change the simulated ball detections between projection and
    # decoding. The independent geometry and scoring continue unchanged.
    edit("sim/world.hpp",[
        ("            sort(frame.bounds.begin(),frame.bounds.end());",
         Path("bench/pixels.inc").read_text()+"\n            sort(frame.bounds.begin(),frame.bounds.end());",1),
    ])
if Path("core/src/scale.rs").is_file():
    # Independent filter per run, shared between the travelling and terminal
    # cameras. Never expose a corruption parameter or correctness label to Rust.
    edit("sim/bridge.rs",[
        ("    ready:usize,", "    ready:usize,\n    width:tennis_route::sphere::scale::WidthFilter,",2),
        ("            ready:0,", "            ready:0,\n            width:Default::default(),",2),
        ("fn decode(&self, kind: Kind,", "fn decode(&mut self, kind: Kind,",1),
        ("                camera.balls(&list[..rep.n as usize], policy)?", """                use tennis_route::sphere::scale::Method;
                let name=std::env::var("SPHERE_FILTER").unwrap_or_else(|_|"raw".to_owned());
                let (method,prior)=match name.as_str(){
                    "raw" => (Method::Raw,0.04),
                    "fit" => (Method::Reprojection,0.04),
                    "aspect" => (Method::Aspect,0.04),
                    "ground" => (Method::Ground,0.04),
                    "both" => (Method::Combined,0.04),
                    "cut" => (Method::WithCut,0.04),
                    "bias2" => (Method::WithCut,0.02),
                    "bias8" => (Method::WithCut,0.08),
                    _ => panic!("unknown filter"),
                };
                self.width.decode(camera,&list[..rep.n as usize],policy,method,prior)?""",1),
    ])
if Path("core/src/anchor.rs").is_file():
    edit("sim/bridge.rs",[
        ("    ready:usize,", "    ready:usize,\n    register:tennis_route::sphere::anchor::Registration,\n    start_exposure:bool,",2),
        ("            ready:0,", "            ready:0,\n            register:Default::default(),\n            start_exposure:false,",2),
        ("        self.simultaneous=None;", """        self.start_exposure=kind==Kind::Ball && (key==1790 || key==1789);
        self.simultaneous=None;""",1),
        ("        let detections = self.decode(kind, &rep)?;","""        self.start_exposure=false;
        let detections = self.decode(kind, &rep)?;""",1),
        ("                let (method,prior)=match name.as_str(){","""                use tennis_route::sphere::anchor::Correction;
                let how=match name.as_str(){
                    "refwidth"=>Some(Correction::Width),
                    "refbox"=>Some(Correction::Box),
                    "joint"=>Some(Correction::Combined),
                    "refcut"=>Some(Correction::Tangents),
                    _=>None,
                };
                if let Some(correction)=how {
                    let boxes=&list[..rep.n as usize];
                    if self.start_exposure {
                        self.register.stationary(camera,self.mount,
                            tennis_route::geom::Polar{range:1.0+0.110,bearing:0.},boxes)?;
                    }
                    self.register.decode(camera,boxes,correction)?
                } else {
                let (method,prior)=match name.as_str(){""",1),
        ("                self.width.decode(camera,&list[..rep.n as usize],policy,method,prior)?",
         "                self.width.decode(camera,&list[..rep.n as usize],policy,method,prior)?\n                }",1)
    ])
if integrated:
    # The second view may now be moving. Never use a rolling exposure as
    # the static one-metre reference, even if the first frame was blank.
    edit("sim/bridge.rs",[
        ("self.start_exposure=kind==Kind::Ball && (key==1790 || key==1789);",
         """let motion = tennis_route::preview::strategy();
        self.start_exposure=kind==Kind::Ball && motion.rolling_first==0 &&
            (key==1790 || (key==1789 && motion.rolling_second==0));""",1),
    ])
if phase=="tapes":
    edit("replay.cpp",[
        ("if(code || g.ten<=0. || g.ten>=60. || extract) {",
         "if(true) { // Also retain the two tape digests on successful sub-minute deliveries.",1),
    ])
Path("out/single.diff").write_text("".join(diff))
for path in ["sim/world.hpp","sim/bridge.rs","sim/judge.inc","replay.cpp"]:
    print(path,hashlib.sha256((work/path).read_bytes()).hexdigest())
