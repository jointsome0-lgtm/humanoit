const g=9.81
export function chooseSide(sim){
  const ext=sim.s.brain.adjust
  // A second-step request is not permission to remove the only viable
  // support. Estimate minimum capture reach after one airborne phase:
  // even if the pivot sits at the best edge throughout, the unsupported
  // part of the divergent mode grows exponentially.
  const before=ext.before
  ext.before=(b,r,h)=>{
    const double=r.steps&&!r.recovery
    before(b,r,h)
    const q=r.recovery
    if(!double||!q||q.rolling||q.off)return
    const i=q.i,j=1-i,feet=r.task.feet
    if(feet[i].normal<=feet[j].normal||feet[i].normal<.55*b.total*g)return
    const tau=Math.sqrt(b.com[1]/g),growth=Math.exp(.17/tau)
    const reach=k=>{
      const a=b.legs[1-k].ankle.p,sole=b.fit.sides[1-k]
      const x=b.com[0]+tau*b.velocity[0]-a[0]
      const z=b.com[2]+tau*b.velocity[2]-a[2]-.047
      const fore=z>0?sole.toe-.047:.047+.78*sole.heel
      return growth*Math.hypot(Math.max(0,Math.abs(x)-sole.width),Math.max(0,Math.abs(z)-fore))
    }
    const limit=.42*b.fit.leg/.81
    if(reach(i)>limit&&reach(j)<limit){
      q.i=j
      sim.tracker.events.push({type:'reselect',t:b.time,from:i,i:j})
    }
  }
}

// Supplemental recovery requests after an actual landing. The preceding
// feedback law still owns the first step, contact decision and exercise.
const neutral=.047
const clamp=(x,m)=>Math.max(-m,Math.min(m,x))

export function recapture(sim){
  const {s,tracker}=sim,ext=s.brain.adjust,{before,after}=ext
  ext.before=(b,r,h)=>{
    before(b,r,h)
    if(!r.steps||r.noStep||r.recovery)return
    const tau=Math.sqrt(b.com[1]/g),feet=r.task.feet,W=b.total*g
    const i=feet[0].normal>feet[1].normal?0:1,j=1-i,side=1-2*i
    if(feet[i].normal<.55*W||feet[j].normal>.08*W)return
    // Divergent mode about the ankle projection, adding centroidal
    // momentum in each plane. Constant-height, fixed-pivot approximation.
    const a=b.legs[i].ankle.p,d=b.legs[j].ankle.p,sole=b.fit.sides[i]
    const w=sole.width,hips=2*b.fit.halfHip
    const x=b.com[0]-a[0]+tau*(b.velocity[0]-b.H[2]/(b.total*b.com[1]))
    const z=b.com[2]-a[2]-neutral+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))
    const outer=side*x>w && side*b.velocity[0]>0
    const near=Math.abs(d[0]-a[0])<hips+2*w && d[1]<b.fit.sides[j].sole+w
    // If the next foot has already reached past an end of this foot,
    // do not ask it to keep stepping in place while this leg trails.
    // Allow an inward weight shift to finish unless the miss is severe.
    const edge=z>0?sole.distal-neutral:neutral+.78*sole.heel
    const gain=Math.abs(z)-Math.abs(z-d[2]+a[2])
    const advance=near && gain>edge && Math.abs(x)<2*w && z*b.velocity[2]>0 &&
                  (side*b.velocity[0]>0||Math.abs(z)>sole.distal)
    if(!outer&&!advance)return
    const span=Math.hypot(a[0]-d[0],a[2]-d[2])
    const front=z>sole.toe-neutral
    if(!advance&&(span>hips+2*w||d[1]>b.fit.sides[j].sole+w)){
      // Collect the distant unloaded foot first. Use the longer swing
      // when even an ideal symmetric accel/brake at 42 m/s² falls short.
      const age=.030*(1-2*feet[j].normal/W)
      r.recovery={i:j,rolling:true,age,off:false,lateral:false,front:front||span-hips>42*.17**2/4}
      tracker.events.push({type:'gather',i:j,t:b.time,x,z})
    }else{
      // The close foot is available. Request a full unloading phase
      // from the leading foot; a request does not count as a landing.
      r.recovery={i,recapture:true,age:0,off:false,lateral:true,front}
      tracker.events.push({type:advance?'advance':'recapture',i,t:b.time,x,z})
    }
    tracker.wait=true;tracker.armed=false;tracker.quiet=0;tracker.exposure=0
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(!step?.recapture||!r.recovery||step.age-h<.030)return
    const {i}=step,{point:{p,v},acc}=r.task.feet[i],side=1-2*i
    const a=b.legs[1-i].ankle.p,tau=Math.sqrt(b.com[1]/g)
    // Use the actual duration of the requested swing profile: 230 or
    // 170 ms plus unloading. Recompute the target every command tick.
    const remaining=Math.max(0,(step.front?.26:.20)-step.age+h)
    const t=Math.max(.09,remaining),growth=Math.exp(remaining/tau)
    const x=b.com[0]-a[0]+tau*(b.velocity[0]-b.H[2]/(b.total*b.com[1]))
    const span=side*x*growth+b.fit.sides[i].width,hips=2*b.fit.halfHip
    const tx=a[0]+side*Math.max(hips,Math.min(hips+.5*b.fit.leg,span))
    acc[0]=clamp((6*(tx-p[0])/t-4*v[0])/t,42)
    if(step.front){
      const pivot=a[2]+neutral
      const z=b.com[2]-pivot+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))
      const tz=pivot+z*growth
      acc[2]=clamp((6*(tz-p[2])/t-4*v[2])/t,32)
    }
  }
}

// A request to step is not evidence the foot has left the floor.
// If both feet carry us beyond the unloading window and the divergent
// motion is back between the contacts, restore double support. Never
// cancel a step that actually lifted or reset the count of landings.
export function retract({s,tracker}){
 const weight=.15,delay=.11
 const ext=s.brain.adjust,{before}=ext
 ext.before=(b,r,h)=>{
   const q=r.recovery
   if(q&&!q.off&&!q.moving&&!r.noStep&&!r.steps&&!r.goal&&q.age>delay&&
      r.task.feet.every(f=>f.normal>weight*b.total*9.81)){
     const tau=Math.sqrt(b.com[1]/9.81)
     const x=b.com[0]+tau*b.velocity[0]-r.centerX
     const z=b.com[2]+tau*b.velocity[2]-r.centerZ-.047
     if(Math.abs(x)<b.fit.halfHip&&Math.abs(z)<b.fit.sides[0].heel+.047){
       r.recovery=null
       tracker.events.push({type:'retract',t:b.time,age:q.age,x,z})
     }
   }
   before(b,r,h)
 }
}

// When a protective step leaves the feet too far apart to stand,
// collect the trailing foot while the new one already carries the body.
// The native step monitor, muscle set and landing decision remain active.
const bound=(x,l,u)=>Math.max(l,Math.min(u,x))
const gravity=9.81
export function gather({s,tracker},recent){
  const reserve=.11,limit=.065
  const ext=s.brain.adjust,{before,after}=ext
  ext.before=(b,r,h)=>{
    const command=r.goal
    before(b,r,h)
    if(!recent())return
    // Keep the issued bend through the gathering step if the support
    // carries the body and is still comfortably inside the capture range.
    if(command&&command.drop>r.goal.drop&&r.steps&&!r.noStep&&tracker.wait){
      const weight=b.total*gravity,feet=r.task.feet
      const i=feet[0].normal>feet[1].normal?0:1,l=b.legs[i].ankle.p
      const tau=Math.sqrt(b.com[1]/gravity),w=b.fit.sides[i].width
      const x=b.com[0]+tau*b.velocity[0]-l[0]
      const z=b.com[2]+tau*b.velocity[2]-l[2]-.047
      if(feet[i].normal>.50*weight&&Math.hypot(x,z)<1.75*w)r.goal=command
    }
    if(!r.steps||r.noStep||r.recovery)return
    const t=r.task,W=b.total*gravity
    const i=t.feet[0].normal<t.feet[1].normal?0:1,j=1-i
    const left=t.feet[i].normal/W,right=t.feet[j].normal/W
    if(right<.71||left>limit)return
    const hip=b.fit.halfHip,side=1-2*i,l=b.legs[i].ankle.p,d=b.legs[j].ankle.p
    const gap=side*(l[0]-d[0]),dz=l[2]-d[2],w=b.fit.sides[j].width
    const plane=Math.hypot(.5*gap-hip,.5*dz)
    if(plane<reserve*b.fit.leg||gap<2*hip)return
    const tau=Math.sqrt(b.com[1]/gravity),inertia=b.total*b.com[1]
    const ex=b.com[0]-d[0]+tau*(b.velocity[0]-b.H[2]/inertia)-.065*b.q[4]
    const ez=b.com[2]-d[2]-.047+tau*(b.velocity[2]+b.H[0]/inertia)+.052*(b.q[5]-r.g.tilt)
    if(side*ex< -w || side*ex>2.4*hip||Math.abs(ez)>2*b.fit.sides[j].toe)return
    r.recovery={i,rolling:true,age:.03,off:false,lateral:true,front:ez>0,sweep:true}
    tracker.wait=true;tracker.armed=false;tracker.quiet=0;tracker.exposure=0
    tracker.events.push({type:'fold',t:b.time,i,ex,ez,plane})
  }
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    if(!q?.sweep||!r.recovery)return
    const tau=Math.sqrt(b.com[1]/gravity),inertia=b.total*b.com[1]
    const i=q.i,j=1-i,side=1-2*i,d=b.legs[j].ankle.p
    const t=r.task,f=t.feet[i],anchor=t.feet[j],hip=b.fit.halfHip,sole=b.fit.sides[j]
    const ex=b.com[0]-d[0]+tau*(b.velocity[0]-b.H[2]/inertia)-.065*b.q[4]
    const tilt=r.g.tilt+(r.goal?bound(.42*(.5*(b.q[9]+b.q[17])-r.intent.stanceFlexion),0,.76):0)
    const ez=b.com[2]-d[2]-.047+tau*(b.velocity[2]+b.H[0]/inertia)+.052*(b.q[5]-tilt)
    const u=bound(1.5*(ex-side*hip),-.8*sole.width,.8*sole.width)
    const v=bound(1.6*ez,-.047-.75*sole.heel,sole.toe-.047)
    anchor.p[0]=d[0]+u;anchor.p[2]=d[2]+.047+v
    anchor.width=anchor.depth=.002
    const horizon=Math.max(0,.20-q.age+h),ratio=Math.exp(horizon/tau)
    const X=u+(ex-u)*ratio,Z=v+(ez-v)*ratio
    const tx=d[0]+side*bound(side*X+hip,1.85*hip,3.7*hip)
    const tz=d[2]+.047+bound(1.5*Z,-2.6*hip,2.6*hip)
    const time=Math.max(.09,horizon),p=f.point.p,w=f.point.v
    f.acc[0]=bound((6*(tx-p[0])/time-4*w[0])/time,-48,48)
    f.acc[2]=bound((6*(tz-p[2])/time-4*w[2])/time,-42,42)
    if(!r.goal)return
    const Y=r.intent.level-r.intent.depth*b.fit.leg
    t.load=b.total*bound(gravity+17*(17*(Y-b.q[1])-1.7*(b.v[1]+r.intent.rate*b.fit.leg)),4,20)
  }
}
