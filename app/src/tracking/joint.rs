//! Origin at the midpoint of two fixed bucket centers. +X points from the left to the right bucket,
//! +Y into the court, positive angle clockwise in the supplied plan.
//! The bucket is a constant, never a state that can drift. Only anchors
//! and wheel feedback may correct ego. Ball updates are Schmidt updates:
//! preserve cross covariance with ego, but give ego exactly zero gain.
//! No actuator API. All timestamps are monotonic microseconds.
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub const BALLS: usize = 10;
const GAP: u64 = 250_000;
const TTL: u64 = 1_200_000;
const GATE: f64 = 9.21034;
type Mat<const N: usize, const M: usize> = [[f64; M]; N];
type Pair = [f64; 2];

fn mm<const N: usize, const M: usize, const K: usize>(
    a: &Mat<N,M>, b: &Mat<M,K>
) -> Mat<N,K> {
    std::array::from_fn(|i|std::array::from_fn(|j|(0..M).map(|k|a[i][k]*b[k][j]).sum()))
}
fn tr<const N:usize,const M:usize>(a:&Mat<N,M>)->Mat<M,N> {
    std::array::from_fn(|j|std::array::from_fn(|i|a[i][j]))
}
fn diag<const N:usize>(v:[f64;N])->Mat<N,N>{
    std::array::from_fn(|i|std::array::from_fn(|j| if i==j {v[i]} else {0.}))
}
fn sub<const N:usize,const M:usize>(a:Mat<N,M>,b:Mat<N,M>)->Mat<N,M>{
    std::array::from_fn(|i|std::array::from_fn(|j|a[i][j]-b[i][j]))
}
fn cov<const N:usize,const M:usize>(f:&Mat<N,M>,p:&Mat<M,M>)->Mat<N,N>{
    mm(&mm(f,p),&tr(f))
}
fn norm(a:f64)->f64 { (a+PI).rem_euclid(TAU)-PI }
fn sq(x:f64)->f64{x*x}
fn inverse(s:Mat<2,2>)->Option<Mat<2,2>>{
    let det=s[0][0]*s[1][1]-s[0][1]*s[1][0];
    (s[0][0]>0. && det>1e-16 && det.is_finite()).then(||
        [[s[1][1]/det,-s[0][1]/det],[-s[1][0]/det,s[0][0]/det]])
}
fn add_gain<const N:usize>(x:&mut [f64;N],gain:&Mat<N,2>,z:Pair){
    for i in 0..N {x[i]+=gain[i][0]*z[0]+gain[i][1]*z[1];}
}
fn nis(z:Pair,inv:&Mat<2,2>)->f64{mm(&mm(&[z],inv),&tr(&[z]))[0][0]}

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Origin { Midpoint, Single }
#[derive(Clone,Copy,Debug)]
pub struct Geometry {
    pub origin: Origin,
    pub baseline_m:f64,
    pub start_depth_m:f64, // relative to anchor line
    pub fx_640:f64,
    pub camera_forward_m:f64,
    pub camera_yaw_rad:f64,
    pub bucket_width_m:f64,
    pub wheel_diameter_m:f64,
    pub track_m:f64,
}
impl Geometry {
    pub fn nominal(origin:Origin)->Self{
        Self {origin,baseline_m:2.10,start_depth_m:0.03,fx_640:753.8727570636008,
            camera_forward_m:0.,camera_yaw_rad:0.,bucket_width_m:0.22,
            wheel_diameter_m:0.062,track_m:0.175}
    }
    pub fn anchors(&self)->[Option<Pair>;2]{
        match self.origin {
            Origin::Midpoint=>[Some([-0.5*self.baseline_m,0.]),Some([0.5*self.baseline_m,0.])],
            Origin::Single=>[Some([0.,0.]),None],
        }
    }
    fn check(&self)->bool{
        (0.2..=4.).contains(&self.baseline_m) && self.start_depth_m.abs()<3.
        && (100.0..=3000.).contains(&self.fx_640) && self.camera_forward_m.abs()<0.5
        && self.camera_yaw_rad.abs()<=PI && (0.05..=0.6).contains(&self.bucket_width_m)
        && (0.01..=0.3).contains(&self.wheel_diameter_m) && (0.05..=0.6).contains(&self.track_m)
    }
}
#[derive(Clone,Copy,Debug)]
pub struct BoxObs {
    pub bucket:bool, pub cx:f64,pub cy:f64,pub width:f64,pub height:f64,pub score:f64,
}
#[derive(Clone,Copy)]
struct Ray {range:f64, angle:f64, noise:Pair}
impl BoxObs {
    // Horizontal width is a proxy for depth until calibration is available.
    fn ray(self,g:&Geometry,w:f64,h:f64)->Option<Ray>{
        if !(self.width>=4. && self.height>=4. && self.cx-self.width*0.5>1.
            && self.cx+self.width*0.5<w-1. && self.cy-self.height*0.5>1.
            && self.cy+self.height*0.5<h-1. && (0.5..=1.).contains(&self.score)
            && (0.38..=2.4).contains(&(self.height/self.width))) {return None;}
        let fx=g.fx_640*w/640.;
        let bearing=((self.cx-w*0.5)/fx).atan();
        let diameter=if self.bucket {g.bucket_width_m} else {0.067};
        let range=diameter*fx/(self.width*bearing.cos());
        if !(0.055..=4.5).contains(&range) {return None;}
        let spread=1.+2.*(1.-self.score);
        let sigma=if self.bucket {0.13} else {0.065};
        Some(Ray{range,angle:bearing+g.camera_yaw_rad,
            noise:[sq(spread*range*(sigma+1.5/self.width)),sq(spread*(0.008+2./fx))]})
    }
}
#[derive(Clone,Copy,Debug)]
pub struct Ball {
    pub id:u64,
    pub state:[f64;4], // x y vx vy
    pub last_us:u64,
    pub hits:u32,
    pub index:Option<usize>,
    pub nis:f64,
    pub pixel_y:f64,
    pub size:f64,
    p:Mat<4,4>,
    cross:Mat<4,7>,
}
impl Ball {
    pub fn sigma_m(&self)->Pair{[self.p[0][0].sqrt(),self.p[1][1].sqrt()]}
    fn predict(&mut self,dt:f64,f:&Mat<7,7>){
        let mut b=diag([1.;4]);
        let fade=(-dt/0.55).exp();
        for i in 0..2{
            b[i][i+2]=0.55*(1.-fade);
            b[i+2][i+2]=fade;
            self.state[i]+=b[i][i+2]*self.state[i+2];
            self.state[i+2]*=fade;
        }
        self.p=cov(&b,&self.p);
        self.cross=mm(&mm(&b,&self.cross),&tr(f));
        for i in 0..2{
            self.p[i][i]+=0.0004*dt;
            self.p[i+2][i+2]+=0.14*dt;
        }
    }
}
#[derive(Clone,Copy)]
struct Measurement {
    xy:Pair, j:Mat<2,7>, r:Mat<2,2>,
}
#[derive(Clone,Copy,Default,Debug)]
pub struct Review {
    pub anchors:u8, // bits correspond to physical left/right, not target choice
    pub matched:u8, pub rejected:usize, pub created:u8, pub stale:bool,
}
pub struct Joint {
    g:Geometry,
    // x, y, heading, forward speed, yaw rate, forward acceleration, angular acceleration
    x:[f64;7],p:Mat<7,7>,
    balls:[Option<Ball>;BALLS],
    ts:Option<u64>, last_frame:Option<u64>, next_id:u64,
    target:Option<Pair>, pending:Option<(u64,Pair)>,
    last_anchor:Option<u64>, last_rpm:Option<u64>,
    candidate:[Option<(u64,Pair)>;2],
    uncertain_until:u64,
}
impl Joint {
    pub fn new(g:Geometry)->Option<Self>{
        if !g.check(){return None;}
        let x=0.;
        let y=if g.origin==Origin::Single {0.}else{g.start_depth_m};
        Some(Self{g,x:[x,y,FRAC_PI_2,0.,0.,0.,0.],
            p:diag([0.06,0.06,0.10,0.06,0.25,1.,5.].map(sq)),
            balls:[None;BALLS], ts:None,last_frame:None,next_id:1,
            target:None,pending:None,last_anchor:None,last_rpm:None,candidate:[None;2],uncertain_until:0})
    }
    pub fn state(&self)->[f64;7]{self.x}
    pub fn sigma(&self)->[f64;7]{std::array::from_fn(|i|self.p[i][i].sqrt())}
    pub fn last_anchor_us(&self)->Option<u64>{self.last_anchor}
    pub fn last_rpm_us(&self)->Option<u64>{self.last_rpm}
    pub fn balls(&self)->impl Iterator<Item=&Ball>{self.balls.iter().flatten()}
    pub fn invalidate_near_gripper(&mut self){
        for b in &mut self.balls {
            if b.is_some_and(|b|(b.state[0]-self.x[0]).hypot(b.state[1]-self.x[1])<0.48){*b=None;}
        }
    }
    pub fn discontinuity(&mut self){
        self.balls.fill(None);
        self.candidate.fill(None);
        self.target=None; self.pending=None;
        self.last_rpm=None;
        self.x[3..].fill(0.);
        for (i,q) in [0.12,0.12,0.22,0.24,1.5,1.,6.].into_iter().enumerate(){
            self.p[i][i]+=sq(q);
        }
    }
    // A command is a delayed process input. It is never used as an RPM sample.
    pub fn command(&mut self,t:u64,mut requested_rpm:Pair)->bool{
        if !requested_rpm.iter().all(|v|v.is_finite()) || !self.advance(t){return false;}
        for rpm in &mut requested_rpm{*rpm=rpm.clamp(-120.,120.);}
        let u=self.twist(requested_rpm);
        if self.pending.map(|x|x.1).or(self.target)==Some(u){return true;}
        self.pending=Some((t.saturating_add(25_000),u));
        true
    }
    fn twist(&self,rpm:Pair)->Pair{
        let k=PI*self.g.wheel_diameter_m/60.;
        [k*(rpm[0]+rpm[1])*0.5,k*(rpm[0]-rpm[1])/self.g.track_m]
    }
    fn advance(&mut self,t:u64)->bool{
        let mut now=self.ts.unwrap_or(t);
        if now>t{return false;}
        if t-now>GAP{
            self.discontinuity();
            now=t;
        }
        while now<t{
            if let Some((at,u))=self.pending{
                if at<=now{
                    self.target=Some(u);self.pending=None;
                }
            }
            let end=t.min(now.saturating_add(20_000)).min(self.pending.map_or(t,|p|p.0));
            self.step((end-now) as f64*1e-6,now<self.uncertain_until);
            now=end;
        }
        self.ts=Some(t);
        for b in &mut self.balls{
            if b.is_some_and(|b|t-b.last_us>TTL){*b=None;}
        }
        true
    }
    fn step(&mut self,dt:f64,uncertain:bool){
        let mut f=diag([1.;7]);
        let old=self.x;
        let mut reversing=false;
        for i in 0..2{
            let v=3+i; let a=5+i;
            let (d,force,goal)=if let Some(u)=self.target{
                reversing|=old[v]*u[i]< -0.002;
                let tau=if u[i].abs()<0.001{0.15}else{0.105};
                let d=(-dt/0.045).exp();
                (d,(1.-d)/tau,u[i])
            }else{((-dt/0.18).exp(),0.,0.)};
            self.x[a]=d*old[a]+force*(goal-old[v]);
            self.x[v]+=0.5*dt*(old[a]+self.x[a]);
            f[a][v]=-force;f[a][a]=d;
            f[v][v]-=0.5*dt*force;f[v][a]=0.5*dt*(1.+d);
        }
        let ds=0.5*dt*(old[3]+self.x[3]);
        let turn=0.5*dt*(old[4]+self.x[4]);
        let (s,c)=(old[2]+turn*0.5).sin_cos();
        self.x[0]+=ds*c; self.x[1]+=ds*s; self.x[2]=norm(old[2]+turn);
        for k in 2..7{
            let dd=0.5*dt*(f[3][k]+(k==3) as u8 as f64);
            let da=0.5*dt*(f[4][k]+(k==4) as u8 as f64);
            let mid=(k==2) as u8 as f64+da*0.5;
            f[0][k]=c*dd-ds*s*mid;f[1][k]=s*dd+ds*c*mid;f[2][k]+=da;
        }
        self.p=cov(&f,&self.p);
        let extra=if reversing||uncertain {4.}else{1.};
        for (i,q) in [0.012,0.012,0.052,0.075,0.4,1.7,9.].into_iter().enumerate(){
            self.p[i][i]+=dt*sq(q)*extra;
        }
        for b in self.balls.iter_mut().flatten(){b.predict(dt,&f);}
    }
    // All marginals use the same pre-update covariance. P_be makes a pose
    // correction move old ball estimates consistently in the fixed frame.
    fn correct(&mut self,h:&Mat<2,7>,z:Pair,inv:&Mat<2,2>){
        let hp=mm(h,&self.p);let k=mm(&tr(&hp),inv);
        add_gain(&mut self.x,&k,z);
        self.x[2]=norm(self.x[2]);
        self.p=sub(self.p,mm(&k,&hp));
        for b in self.balls.iter_mut().flatten(){
            let bh=mm(&b.cross,&tr(h));let kb=mm(&bh,inv);
            add_gain(&mut b.state,&kb,z);
            b.p=sub(b.p,mm(&kb,&tr(&bh)));
            b.cross=sub(b.cross,mm(&kb,&hp));
        }
    }
    pub fn wheels(&mut self,t:u64,rpm:[i16;2])->bool{
        if rpm.iter().any(|v|v.unsigned_abs()>200)||self.last_rpm.is_some_and(|s|s>=t)||!self.advance(t){return false;}
        let u=self.twist(rpm.map(f64::from));
        let z=[u[0]-self.x[3],u[1]-self.x[4]];
        let mut h=[[0.;7];2];h[0][3]=1.;h[1][4]=1.;
        let mut s=cov(&h,&self.p);
        s[0][0]+=sq(0.029);s[1][1]+=sq(0.18);
        let Some(inv)=inverse(s) else{return false};
        if nis(z,&inv)>GATE {self.uncertain_until=t.saturating_add(200_000);}
        self.correct(&h,z,&inv);
        self.last_rpm=Some(t);
        true
    }
    fn measurement(&self,ray:Ray)->Measurement{
        let (s,c)=self.x[2].sin_cos();
        let (sa,ca)=(self.x[2]+ray.angle).sin_cos();
        let dx=ray.range*ca+self.g.camera_forward_m*c;
        let dy=ray.range*sa+self.g.camera_forward_m*s;
        let mut j=[[0.;7];2];
        j[0][0]=1.;j[1][1]=1.;j[0][2]=-dy;j[1][2]=dx;
        let r=cov(&[[ca,-ray.range*sa],[sa,ray.range*ca]],&diag(ray.noise));
        Measurement{xy:[self.x[0]+dx,self.x[1]+dy],j,r}
    }
