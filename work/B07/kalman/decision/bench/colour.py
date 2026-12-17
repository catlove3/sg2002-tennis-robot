"""Optional second detector on the very same exposure, with extra latency.

No additional render time in the physics other than the delay passed through
RED_MS. Do not expose a second image on the terminal/verification channel.
"""
def apply(edit):
    edit("sim/world.hpp",[
        ("    Frame camera(bool bin,int eid){", """    Frame simultaneous{};
    double left_red=0.,right_red=0.;
    bool red_requested=false,report_rim=false;
    Frame camera(bool bin,int eid){""",1),
        ("        Frame frame{};\n        Pose optical=now;", """        left_red=right_red=0.;
        auto frame=render(bin,eid);
        if(red_requested&&!bin)simultaneous=render(true,eid);
        if(frame.clipped)out.clip++;
        if(frame.points.empty())out.missing++;
        event(frame.points.empty()?"no_obs":"image");
        if(!moving_shot)evolve(last_wait);
        return frame;
    }
    Frame render(bool bin,int eid){
        Frame frame{};
        Pose optical=now;""",1),
        ("""        if(frame.clipped)out.clip++;
        if(frame.points.empty())out.missing++;
        event(frame.points.empty()?"no_obs":"image");
        if(!moving_shot)evolve(last_wait);
        return frame;
    }
    // Nonblocking""","""        return frame;
    }
    // Nonblocking""",1),
        ("                if(eid>=60000&&l<r){", """                if((red_requested||report_rim)&&l<r) {
                    left_red=clamp(l,0,640);right_red=clamp(r,0,640);
                }
                if(eid>=60000&&l<r){""",1),
        ("    bool pause_run(string name)", """    void processing(double dt){
        if(dt<=0. || !ok())return;
        if(rolling)out.drive+=dt;else out.observe+=dt;
        out.elapsed+=dt;last_wait+=dt;evolve(dt);
    }
    bool pause_run(string name)""",1),
    ])
    edit("sim/adapter.hpp",[
        ("            auto frame=plant.capture(cmd.x!=0,j);", """            const char *dual=getenv("RED_MS");
            plant.red_requested=(cmd.x==0&&cmd.tag==6&&dual!=nullptr);
            const double extra=plant.red_requested?.001*atoi(dual):0.;
            plant.report_rim=(cmd.x!=0&&cmd.tag==6&&getenv("RIM_EDGES")!=nullptr);
            auto frame=plant.capture(cmd.x!=0,j);
            if(plant.report_rim&&plant.ok()){
                reply.z[12]=2.;
                reply.v[12]=plant.left_red;
                reply.v[13]=plant.right_red;
            }
            if(plant.red_requested && plant.ok()){
                const auto &red=plant.simultaneous;
                assert(frame.raw.size()<=6 && red.raw.size()<=1);
                reply.z[12]=1.;
                reply.v[12]=plant.left_red;
                reply.v[13]=plant.right_red;
                reply.z[13]=red.hint;
                reply.z[14]=red.raw.size();
                if(!red.raw.empty()){
                    reply.z[15]=red.raw.front().first;
                    reply.z[16]=red.raw.front().second;
                    reply.v[16]=red.top;
                    reply.v[17]=red.bottom;
                }
                plant.processing(extra);
            }""",1),
        ("reply.after=DYN.frame-reply.before;", "reply.after=DYN.frame-reply.before+extra;",1),
    ])
    edit("sim/bridge.rs",[
        ("    ready:usize,", "    ready:usize,\n    simultaneous:Option<(u64,Detections,[f64;2])>,",2),
        ("            ready:0,", "            ready:0,\n            simultaneous:None,",2),
        ("    fn capture(&mut self, kind: Kind, key: u32)", """    fn simultaneous_red(&self)->bool{
        std::env::var_os("RED_MS").is_some()
    }
    fn red_edges(&self,serial:u64)->Option<[f64;2]>{
        self.simultaneous.filter(|p|p.0==serial&&p.2[1]>p.2[0]).map(|p|p.2)
    }
    fn red_on_ball(&self,serial:u64)->Option<Detections>{
        self.simultaneous.filter(|p|p.0==serial).map(|p|p.1)
    }
    fn capture(&mut self, kind: Kind, key: u32)""",1),
        ("        let mut detections = self.decode(kind, &rep)?;", """        self.simultaneous=None;
        if kind==Kind::Bin && rep.z[12]==2. {
            self.simultaneous=Some((rep.serial,Detections::default(),[rep.v[12],rep.v[13]]));
        }
        if kind==Kind::Ball && rep.z[12]==1. {
            let mut r=Reply{hint:rep.z[13] as i32,n:rep.z[14] as i32,..Default::default()};
            r.z[0]=rep.z[15];r.z[1]=rep.z[16];r.v[0]=rep.v[16];r.v[1]=rep.v[17];
            let mut red=self.decode(Kind::Bin,&r)?;
            if r.n==1 && red.points().is_empty() && tennis_route::preview::strategy().coarse {
                let sensor=self.policy.ok_or(Fault::Calibration)?.0;
                red=tennis_route::single::coarse_red(sensor,self.mount,r.z[0],r.z[1])?;
            }
            self.simultaneous=Some((rep.serial,red,[rep.v[12],rep.v[13]]));
        }
        let mut detections = self.decode(kind, &rep)?;""",1),
    ])
