// After a controller-registered landing only. Leave any earlier or pending recovery in
// charge. All changes are requests to the stock bounded muscle controller.
const g=9.81,clamp=(v,l,u)=>Math.min(u,Math.max(l,v))
const sagittal=(b,r,tau)=>b.com[2]+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))+.052*(b.q[5]-r.g.tilt)
const lateral=(b,tau)=>b.com[0]+tau*(b.velocity[0]-b.H[2]/(b.total*b.com[1]))-.065*b.q[4]
function span({s,tracker}){
 const ext=s.brain.adjust,{before,after}=ext
 ext.before=(b,r,h)=>{
   before(b,r,h)
   if(!r.steps||r.recovery||r.goal||r.noStep)return
   const [l,d]=b.legs,[a,c]=r.task.feet,W=g*b.total
   const tau=Math.sqrt(b.com[1]/g),width=l.ankle.p[0]-d.ankle.p[0],span=l.ankle.p[2]-d.ankle.p[2]
   // A wide split has much less fore/aft support than its bounding box.
   // Locate the pressure line at the projected lateral coordinate.
   const x=lateral(b,tau),z=sagittal(b,r,tau)
   const t=clamp((x-d.ankle.p[0])/Math.max(.02,width),0,1)
   const sole=b.fit.sides[0],err=z-(d.ankle.p[2]+t*span+.047)
   const limit=err>0?sole.toe-.047:.047+.78*sole.heel
   const room=b.fit.leg*Math.sin(.5*r.task.knee.limit)
   // Require both exhausted lateral room and pitch into the escape.
   // Height times pitch is a small-angle length proxy, not a measured COP.
   if(width/2-b.fit.halfHip<room||Math.min(a.normal,c.normal)<.06*W)return
   if(Math.abs(err)<limit||Math.sign(err)*b.q[5]*b.com[1]<sole.heel)return
   // Keep the closer pivot, favouring the leg which already carries load.
   const i=(x-.5*(d.ankle.p[0]+l.ankle.p[0]))+b.fit.halfHip*(a.normal-c.normal)/W<0?0:1
   r.recovery={i,age:0,off:false,front:err>0,lateral:false,span:true}
   tracker.events.push({type:'span',i,t:b.time,x,z})
 }
 ext.after=(b,r,h,q)=>{
   after(b,r,h,q)
   if(q?.span&&r.recovery)stride(b,r,h,q)
   if(!q&&r.steps&&!r.recovery&&!r.goal&&tracker.wait)balance(b,r)
 }
}
function stride(b,r,h,q){
   const i=q.i,side=i?-1:1,anchor=b.legs[1-i].ankle.p
   const f=r.task.feet[i],base=r.task.feet[1-i]
   const tau=Math.sqrt(b.com[1]/g),x=lateral(b,tau),z=sagittal(b,r,tau)
   const sole=b.fit.sides[1-i]
   const px=anchor[0]+side*.8*sole.width,pz=anchor[2]+(q.front?sole.toe:-.78*sole.heel)
   base.p[0]=px;base.p[2]=pz;base.width=base.depth=.002
   const elapsed=q.age-h-.030
   if(elapsed<0)return
   // Divergent motion around the retained edge over the remaining swing.
   const remain=Math.max(0,(q.front?.19:.17)-elapsed),reach=Math.max(.09,remain),growth=Math.exp(remain/tau)
   const tx=anchor[0]+side*clamp(side*(px+(x-px)*growth-anchor[0])+.06,2*b.fit.halfHip,.62*b.fit.leg)
   const tz=pz+(z-pz)*growth+(q.front?.05:-.05)
   f.acc[0]=clamp((6*(tx-f.point.p[0])/reach-4*f.point.v[0])/reach,-50,50)
   f.acc[2]=clamp((6*(tz-f.point.p[2])/reach-4*f.point.v[2])/reach,-56,56)
}
function balance(b,r){
   const [l,d]=b.legs,[a,c]=r.task.feet,W=g*b.total
   const dz=l.ankle.p[2]-d.ankle.p[2],Z=d.ankle.p[2]+.5*dz+.047
   const z=sagittal(b,r,Math.sqrt(b.com[1]/g))-Z
   const sole=b.fit.sides[0],rear=.047+.78*sole.heel
   // With staggered heels, do not rely on the trailing foot until it
   // is loaded; parallel soles can use the loaded heel immediately.
   if(Math.abs(dz)>rear?Math.min(a.normal,c.normal)<.08*W:Math.max(a.normal,c.normal)<.55*W)return
   // A rearward deficit must be shared by the two references: midpoint
   // and load-weighted ankle line. Only use the smaller deficit.
   const delta=z-Math.min(0,.5*dz*(a.normal-c.normal)/(a.normal+c.normal))
   const gain=clamp(-2*delta/rear-1,0,1)
   if(!gain)return
   for(const [i,f]of r.task.feet.entries()){
     const leg=b.legs[i],w=leg.foot.w
     const p=leg.ankle.p[2]-.75*sole.heel
     f.p[2]+=gain*(p-f.p[2])
     f.depth+=gain*(.002-f.depth)
     f.turn[0]-=gain*(600*f.pitch+25*w[0])
   }
}

const clip=(x,l,u)=>Math.max(l,Math.min(u,x))

export function handoff(sim,sustain){
  // Use the same measured sustained-travel decision,
  // so pulses, reversals and stationary recoveries keep their planner.
  const side=sim.s.body.fit.sides[0]
  const r=sim.s.brain,ext=r.adjust
  const {before,after}=ext
  span(sim)
  const {before:split,after:post}=ext
  let X=r.centerX,Z=r.centerZ,vx=0,vz=0,mixed=false

  ext.before=(b,r,h)=>{
    // Only transport of the shared support patch since the previous
    // AFTER hook. A step changing the reference is not ground motion.
    const a=-Math.expm1(-h/.012),tau=Math.sqrt(b.com[1]/9.81)
    vx+=a*((r.centerX-X)/h-vx)
    vz+=a*((r.centerZ-Z)/h-vz)
    const free=!r.goal&&!r.noStep&&r.stage==='idle'
    const open=free&&!r.recovery&&!r.steps
    // A stationary-frame span catch is useful again once the remaining
    // transport over one COM time is smaller than the sole margin.
    if(!free||open||(mixed&&r.steps&&!r.recovery&&
       tau*Math.hypot(vx,vz)<side.width))mixed=false

    // Don't issue a stationary-frame retry or move its pressure target
    // underneath a two-axis transfer. Latch only on a real first request.
    if(mixed)before(b,r,h)
    else split(b,r,h)
    if(open&&r.recovery)
      mixed=sustain()&&tau*Math.min(Math.abs(vx),Math.abs(vz))>.25*b.fit.sides[0].width
  }
  ext.after=(b,r,h,q)=>{
    if(mixed)after(b,r,h,q)
    else post(b,r,h,q)
    X=r.centerX;Z=r.centerZ
    if(!mixed||!q||!r.recovery)return
    const elapsed=q.age-h-.03
    if(elapsed<0)return
    const tau=Math.sqrt(b.com[1]/9.81),f=r.task.feet[q.i],sole=b.fit.sides[q.i]
    // Same swing horizons and acceleration budgets as m-side/diagonal.
    // Convert target offsets into bounded changes of muscle objectives;
    // never change contact locations, joint state, or landing decisions.
    if(q.lateral){
      // The lateral planner normally aligns the soles. Split the
      // unaccounted AP capture offset between stride and ankle strategy.
      const hold=Math.max(.111,.18-elapsed)
      f.acc[2]=clip(f.acc[2]-.5*6*tau*vz/hold**2,-35,35)
    }else if(q.front){
      // A forward catch loaded near the outer end of the split can
      // overshoot in pitch. Reserve up to 3/4 of a usable heel of AP reach
      // as lateral transport consumes the remaining hip + sole margin.
      const hip=b.fit.halfHip,hold=Math.max(.084,.17-elapsed)
      const share=clip((tau*Math.abs(vx)-hip)/(hip+sole.width),0,1)*.75
      f.acc[2]=clip(f.acc[2]-.78*6*sole.heel*share/hold**2,-56,56)
    }else{
      // When the swing crosses a toe length before leaving the lateral
      // hip margin, blend in the ordinary AP ankle brake. Counter the
      // rearward foot roll rather than dragging the toe into landing.
      const lever=Math.max(.001,Math.abs(vz))*(b.fit.halfHip-sole.width)
      const blend=clip(1-Math.abs(vx)*sole.toe/lever,0,1)
      f.turn[0]-=blend*clip(680*f.pitch+19*b.legs[q.i].foot.w[0],-74,91)
    }
  }
}

// Release the overloaded diagonal stance into
// native lateral recovery. A pressure objective cannot stand in for the
// loaded area when pitch and roll draw on the same torso reserve.
const gravity=9.81
export function reversal({s,tracker}){
 const r=s.brain,ext=r.adjust
 if(!ext||r.noStep||typeof ext.touch!=='function')return
 const {before,after}=ext
 let X=r.centerX,Z=r.centerZ,vx=0,vz=0
 ext.before=(b,r,h)=>{
    // Measure only transport of the previous patch (exclude landing resets).
    const a=-Math.expm1(-h/.012)
    vx+=a*((r.centerX-X)/h-vx)
    vz+=a*((r.centerZ-Z)/h-vz)
    const tau=Math.sqrt(b.com[1]/gravity)
    if(!r.goal&&!r.recovery&&!r.steps&&!r.noStep&&r.stage==='idle'&&
       Math.hypot(b.q[4],b.q[5]-r.g.tilt)>.55&&
       tau*Math.min(Math.abs(vx),Math.abs(vz))>b.fit.halfHip){
       const inertia=b.total*b.com[1],sole=b.fit.sides[0]
       const ex=b.com[0]+tau*(b.velocity[0]-vx-b.H[2]/inertia)-.065*b.q[4]-r.centerX
       const ez=b.com[2]+tau*(b.velocity[2]-vz+b.H[0]/inertia)+.052*(b.q[5]-r.g.tilt)-r.centerZ-.047
       // Deliberately require overrun in BOTH axes, including the
       // nominal angular allowances of the foot pair, with lean into the fall.
       // These are demand proxies, not the measured support polygon.
       const limit=ez>0?sole.distal-.047+.052*.50:.047+sole.heel+.052*.72
       const margin=b.fit.halfHip+sole.width+.065*.55
       if(Math.abs(ez)>limit&&Math.abs(ex)>margin&&ex*b.q[4]<0&&ez*(b.q[5]-r.g.tilt)>0){
          const i=ex<0?1:0
          r.recovery={i,age:0,off:false,crossVx:vx,crossVz:vz,lateral:true,front:ez>0}
          r.task.knee={ahead:.058,limit:.32,brake:.36,weight:.18}
          tracker?.events?.push({type:'release',t:b.time,i,vx,vz,ex,ez})
       }
    }
    before(b,r,h)
 }
 ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    X=r.centerX;Z=r.centerZ
    if(q?.crossVx!==undefined&&r.recovery&&q.age-h>=.03){
       // Only the common reversed fraction of launch transport counts:
       // a bend reversing one axis is not a reversal along the old line.
       // Both launch components are nonzero by the drift test above.
       const v=Math.hypot(q.crossVx,q.crossVz)
       const turn=Math.min(0,Math.max(vx/q.crossVx,vz/q.crossVz))*v
       const f=r.task.feet[q.i],hold=Math.max(.084,.20-q.age+h)
       if(turn===0)return
       // Dampen predicted swing velocity error opposite that motion.
       // Acceleration requests only, preserving the ordinary swing height.
       const k=4/hold
       f.acc[0]=Math.max(-56,Math.min(56,f.acc[0]-k*turn*q.crossVx/v))
       f.acc[2]=Math.max(-56,Math.min(56,f.acc[2]-k*turn*q.crossVz/v))
    }
 }
}
