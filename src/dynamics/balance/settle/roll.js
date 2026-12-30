// Pressure objectives only. Never advance a limb or set a contact force.
// At a new strike, use the part of the sole bearing weight and allow the
// opposite end to finish travelling. Feedback is from a completed tick.
const rise=.012, release=.034
function smooth(x){x=Math.min(1,Math.max(0,x));return x*x*(3-2*x)}
function flight(leg,fore){
  let t=Infinity,bearing=0
  for(const p of leg.pads){
    if(fore?p.p[2]<=leg.ankle.p[2]:p.p[2]>=leg.ankle.p[2]){
      bearing+=p.force[1]
      continue
    }
    if(p.p[1]<=0||p.force[1]>0)return 0
    const down=Math.max(0,-p.v[1])
    t=Math.min(t,2*p.p[1]/(down+Math.sqrt(down*down+2*9.81*p.p[1])))
  }
  return (!fore||bearing>0)&&Number.isFinite(t)?t:0
}
export function blend({s}){
  const ext=s.brain.adjust,{after}=ext
  let i,age=0,duration=0,gain=0,offset=0,fore=false
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    if(r.recovery){gain=0;return}
    if(q&&!q.front&&!q.lateral&&((r.steps===1&&!q.moving)||(r.steps>1&&q.rolling))){
       i=q.i;age=0;fore=r.steps>1
       const leg=b.legs[i],time=flight(leg,fore)
       gain=smooth(time/rise)
       if(gain&&fore){
         let w=0,m=0
         for(const p of leg.pads){w+=p.force[1];m+=p.force[1]*p.p[2]}
         offset=m/w-leg.ankle.p[2]
       }
       duration=fore?Math.min(release,time+rise):Math.min(time,release)+release
    }
    if(!gain)return
    const f=r.task.feet[i],alpha=gain*(1-smooth(age/duration))
    if(fore){
      // A rolling transfer on the heel has no front support moment yet.
      f.p[2]+=alpha*(b.legs[i].ankle.p[2]+offset-f.p[2])
      f.depth*=1-alpha
    }else{
      // On the initial backward step keep weight on the previous sole
      // while the heel descends; leave both feet's pressure goals free.
      f.share*=1-alpha
      r.task.feet[1-i].share=1-f.share
    }
    age+=h
    if(age>=duration)gain=0
  }
}

// Only a request to the bounded ankle/trunk predictor in bilateral stance.
// Existing controller owns voluntary lowering, load, transfers and recovery.
const arm=.052,g=9.81,margin=.08
export function rocker({s}){
 const ext=s.brain.adjust,{before,after}=ext
 let X=s.brain.centerX,Z=s.brain.centerZ,x=0,z=0,v=0,tilt,rock=0
 ext.before=(b,r,h)=>{
  const decay=Math.exp(-h/Math.sqrt(b.com[1]/g))
  const dx=Math.abs(r.centerX-X)
  v+=-Math.expm1(-h/rise)*(dx/h-v)
  x=decay*x+dx;z=decay*z+Math.abs(r.centerZ-Z)
  before(b,r,h)
 }
 ext.after=(b,r,h,q)=>{
  after(b,r,h,q)
  X=r.centerX;Z=r.centerZ
  const t=r.task,w=b.fit.sides[0].width
  if(!r.goal&&!q&&!r.recovery&&!r.steps&&tilt!==undefined){
   // Don't spend the same pressure reserve in two directions; the
   // rolling ankle is needed for any developing lateral transfer.
   const busy=(x+v*release)/w+Math.abs(t.feet[0].share-.5)
   const gain=smooth(4*z/w-1)*smooth(1-busy/margin)
   let y=Infinity,rear=1
   for(const [i,l] of b.legs.entries()){
    const p=l.pads
    y=Math.min(y,p[2].p[1],p[3].p[1])
    rear=Math.min(rear,smooth((l.ankle.p[2]-t.feet[i].p[2])/(.78*l.t.heel)))
   }
   // An abrupt trunk reversal about a loaded heel demands a jump in
   // shear. Ease that pair, preserving the planner's sagittal moment.
   const band=g*h/(arm*8*release),jump=tilt-t.tilt[0]
   if(jump>band&&gain&&rear){
    const d=gain*rear*(jump-band*(1+Math.tanh(jump/band-1)))
    t.tilt[0]+=d
    t.fz-=b.total*arm*d
   }
   // Actual bilateral loss of the metatarsal patch, not a clamped
   // pressure request, is evidence for a heel rocker. Decay on contact.
   const lifted=smooth(8*y/(g*rise*rise))
   rock+=-Math.expm1(-h/(lifted>rock?rise:release))*(lifted-rock)
   if(rock&&gain)for(const [i,f] of t.feet.entries()){
    const p=b.legs[i].pads
    const heel=.5*(p[0].p[2]+p[1].p[2]),ball=.5*(p[2].p[2]+p[3].p[2])
    const m=margin*(ball-heel),gap=f.p[2]-heel
    if(m<=0||gap>=2*m)continue
    const d=gain*rock*(gap<=0?m-gap:(2*m-gap)**2/(4*m))
    f.p[2]+=d
    t.fz-=t.load*f.share*d/b.com[1]
   }
  }
  tilt=t.tilt[0]
 }
}
