import {reflex} from '../plant/muscle-control.js'

// Responsive stance and step requests for the isolated free-body experiment.
// Same two activation time constants as plant/muscle-motors.js (seconds).
const riseTime=.012,releaseTime=.034
// Couple two proprioceptive corrections. First swing uses
// lateral velocity even on a stationary support. Lateral drift can then
// extend this request or recover the outer portion of the support patch.
// Both corrections request bounded muscle actions, never set pose/force.
function anticipate(b,r,h,step){
  if(!step || !r.recovery || step.age<.030+h || r.steps)return
  const i=step.i,side=i?-1:1,f=r.task.feet[i],{p,v}=f.point
  const t=Math.max(0,.2-step.age+h),reach=Math.max(.09,t)
  const anchor=b.legs[1-i].ankle.p[0]
  const shifted=b.com[0]+(t+Math.sqrt(b.com[1]/9.81))*b.velocity[0]
  const tx=anchor+side*Math.max(2*b.fit.halfHip+.03,side*(shifted-anchor)+b.fit.sides[i].width)
  f.acc[0]=limit((6*(tx-p[0])/reach-4*v[0])/reach)
}
const limit=x=>Math.max(-42,Math.min(42,x))
const sat=x=>Math.min(1,Math.max(0,x))
const blend=x=>x*x*(3-2*x)
function support(sim) {
  const r=sim.s.brain,ext=r.adjust,{before,after}=ext
  // centerX is carried by the pressure shared between old and new contacts.
  // Exclude the plan's discontinuous reset on each landing. Recent support
  // motion fades over two pendulum times; there is no trial-long offset.
  let previous=r.centerX,drift=0,velocity=0
  ext.before=(b,r,h)=>{
    const dx=r.centerX-previous,tau=Math.sqrt(b.com[1]/9.81)
    velocity=dx/h
    drift=drift*Math.exp(-h/(2*tau))+dx
    before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    anticipate(b,r,h,step)
    previous=r.centerX
    const tau=Math.sqrt(b.com[1]/9.81),feet=r.task.feet
    if(step&&r.recovery&&step.off&&step.age>=h+.03){
      const i=step.i,side=i?-1:1,f=feet[i],width=b.fit.sides[i].width
      // Keep the foot from following the anchor inwards. For a moving
      // base restore lateral capture clearance during the remaining swing.
      const inward=side*(b.velocity[0]-b.legs[1-i].ankle.v[0])-width/tau
      if(inward<=0)return
      const t=Math.max(0,(step.front?.26:.20)-step.age+h)
      const reach=Math.max(.09,t),lat=b.com[0]+(t+tau)*b.velocity[0]
      const span=Math.min(.16*b.fit.leg,inward*tau*.5)
      const tx=side*lat+width+span,{p,v}=f.point
      // Use the remaining clearance time only for the part of the
      // incoming sweep not already covered by abduction relative to COM.
      // At sufficient outward speed retain the ordinary braking horizon.
      const opening=side*(v[0]-b.velocity[0])
      const need=blend(sat(1-opening/inward))
      // Braking has to release the antagonist. Avoid treating a tiny
      // estimated time to contact as a motor time constant.
      const free=v[1]<0 ? reach-need*Math.max(0,reach-Math.max(releaseTime,h,-p[1]/v[1])) : reach
      const ax=limit((6*(tx-side*p[0])/free-4*side*v[0])/free)
      const gain=blend(sat((Math.hypot(drift,tau*velocity))/width-.25))
      f.acc[0]+=side*gain*Math.max(0,ax-side*f.acc[0])
    }else if(r.steps&&!step&&!r.recovery){
      const weight=b.total*9.81
      for(const [i,f]of feet.entries()){
        if(feet[1-i].normal<.55*weight)continue
        const hip=b.legs[i].hip,side=i?-1:1
        const dx=side*(f.point.p[0]-hip.p[0]),dv=side*(f.point.v[0]-hip.v[0])
        const w=b.fit.sides[i].width,t=tau/2
        // Between transfers arrest an uncommanded outward flight of the
        // free foot; do not constrain deliberate changes of stance width.
        const gain=blend(sat(Math.abs(drift)/w-.25))
        // If the measured lateral sweep threatens to carry the loaded
        // sole past the capture point within half a pendulum time, use
        // its measured outer edge as soon as the load plan saturates.
        // This also works during handover; only remove the inner
        // foot from the estimate once it is actually unloaded.
        // The contact solve sees only muscle commands.
        const base=feet[1-i],{cs,sn}=base.basis
        const X=b.com[0]+tau*b.velocity[0]-base.p[0]
        const Z=b.com[2]+tau*b.velocity[2]-base.p[2]
        const sweep=-side*(b.velocity[0]-base.point.v[0])
        if(gain && side*(cs*X-sn*Z)<Math.max(0,sweep)*tau/2){
          let edge=base.width
          for(const pad of b.legs[1-i].pads)if(pad.force[1]>0)
            edge=Math.max(edge,-side*(cs*(pad.p[0]-base.p[0])-sn*(pad.p[2]-base.p[2])))
          // A genuinely unloaded foot cannot supply the predictor's
          // residual 2% of body weight. Its artificial share also costs
          // a few millimetres of lateral support precisely at the edge.
          if(f.share<=.02+1e-12){
            if(f.normal<=.04*weight){f.share=0;base.share=1}
            // Restore the outside edge of the measured patch without
            // extending the inside edge. A fading motion signal is not
            // evidence of a narrower contact patch.
            const extension=(edge-base.width)/2
            base.p[0]-=side*cs*extension
            base.p[2]+=side*sn*extension
            base.width+=extension
            // The predicted centre of pressure can lie outside the
            // loaded foot. Borrow trunk angular momentum toward that
            // residual, using the ordinary postural stiffness.
            const px=b.com[0]-b.com[1]*r.task.fx/weight
            const pz=b.com[2]-b.com[1]*r.task.fz/weight
            const out=-side*(cs*(px-base.p[0])-sn*(pz-base.p[2]))-base.width
            // The torso link carries its mass halfway to the shoulders.
            const length=(b.markers.shoulders.p[1]-b.q[1])/2
            const lean=gain*Math.atan2(Math.max(0,out),length)
            r.task.tilt[2]+=side*cs*169*lean
            r.task.tilt[0]+=side*sn*144*lean
          }else if(f.normal<=.04*weight)base.width+=gain*(edge-base.width)
        }
        if(f.normal>.04*weight||!gain||dx+dv*t<=2*w||dv<=0)continue
        const ax=limit((6*Math.max(0,dx-2*w)/t+4*dv)/t)
        f.acc[0]+=gain*(-side*ax-f.acc[0])
      }
    }
  }
}

// Protective step relative to moving support. No direct platform input.
// All changes are planning requests passed to the normal motor law.
const clamp=(x,l,u)=>Math.min(u,Math.max(l,x))
const g=9.81
function strategy({s,tracker}) {
 const ordinary=s.brain.adjust.after
 support({s,tracker})
 const brain=s.brain, ext=brain.adjust
 // Leave intentionally inactive/no-step controls and their native tests alone.
 if(!ext||brain.noStep||typeof ext.touch!=='function')return
 const {before,after,touch}=ext
 // Can current motion carry a whole stance in a pendulum time?
 const period=Math.sqrt(s.body.com[1]/g)
 const W=2*Math.max(1,Math.round(s.commandHz*period/36))
 const mx=new Float64Array(W*4+1),mz=mx.slice()
 mx.fill(brain.centerX);mz.fill(brain.centerZ)
 let at=0,sail=false,reserve=0,caught=false
 function span(x,z,h,tau){
   const n=mx.length,dt=W*h
   mx[at]=x;mz[at]=z
   const v=(q,k)=>(q[(at+n-k*W)%n]-q[(at+n-(k+1)*W)%n])/dt
   const dx=v(mx,0),dz=v(mz,0)
   let a=0
   for(let j=1;j<4;j++)a=Math.max(a,Math.hypot(v(mx,j)-v(mx,j-1),v(mz,j)-v(mz,j-1))/dt)
   at=(at+1)%n
   return tau*(Math.hypot(dx,dz)-.5*tau*a)
 }
 let x0=brain.centerX,z0=brain.centerZ,vx=0,vz=0
 // The impulse accumulator may remember a scuff on a now rising foot.
 ext.touch=step=>{
   const leg=s.body.legs[step.i]
   if(sail&&leg.ankle.v[1]>0&&leg.pads.every(p=>p.force[1]===0))return false
   return touch(step)
 }
 ext.before=(b,r,h)=>{
   // The core transports center by shared loaded pad displacements. Sample
   // before planning and reset the origin after planning: a handover is not
   // motion of the ground. Low-pass over 1/8 local pendulum time.
   const tau=Math.sqrt(b.com[1]/g),dt=tau/8,decay=Math.exp(-h/dt)
   vx=vx*decay+(1-decay)*(r.centerX-x0)/h
   vz=vz*decay+(1-decay)*(r.centerZ-z0)/h
   before(b,r,h)
   if(r.noStep||r.recovery||r.steps)return
   if(caught){mx.fill(r.centerX);mz.fill(r.centerZ);caught=false}
   const persistent=span(r.centerX,r.centerZ,h,tau)
   // Extrapolated COM relative to the translating contact patch. The
   // nominal pressure origin is 47 mm ahead of the standing ankle.
   const x=b.com[0]-r.centerX+tau*(b.velocity[0]-vx)
   const z=b.com[2]-r.centerZ+tau*(b.velocity[2]-vz)-.047
   const lat=b.fit.halfHip+b.fit.sides[0].width
   const long=z>0?b.fit.sides[0].distal-.047:.047+b.fit.sides[0].heel
   if(Math.max(Math.abs(x)/lat,Math.abs(z)/long)<=1)return
   if(persistent<=lat)return
   sail=true
   // Open the leg toward the projected fall rather than crossing the
   // stance leg. Micrometre tie-break and protective knee reflex.
   const i=x< -1e-6?1:0
   r.recovery={i,age:0,off:false,lateral:Math.abs(x)>lat,front:z>0}
   // Flexion reserve in the protective reflex, not a prescribed pose.
   // In the two-link approximation shortening is L*angle²/8. Budget
   // half of the support travel over a muscle rise time as additional
   // shortening. This is a heuristic, not an anatomical limit.
   const limit=Math.sqrt(.3**2+4*riseTime*Math.hypot(vx,vz)/b.fit.leg)
   r.task.knee={ahead:.058,limit,brake:limit+.04,weight:.18}
   reserve=limit-.30
   r.stage='idle'
 }
 ext.after=(b,r,h,step)=>{
   if(sail)ordinary(b,r,h,step);else after(b,r,h,step)
   x0=r.centerX;z0=r.centerZ
   // Travel of the feet during a catch is not travel of the ground.
   if(r.steps)caught=true
   if(!sail)return
   // Ease the reserve back after touchdown over a pendulum time.
   if(r.steps&&!r.recovery&&reserve){
     reserve*=Math.exp(-h/Math.sqrt(b.com[1]/g))
     const k=r.task.knee
     k.limit=.30+reserve
     k.brake=.34+reserve
   }
   if(r.steps&&!step&&!r.recovery)balance(b,r)
   if(r.steps||!step||!r.recovery||step.age<h+.03)return
   const tau=Math.sqrt(b.com[1]/g)
   const i=step.i,side=i?-1:1,sole=b.fit.sides[i],f=r.task.feet[i]
   const elapsed=step.age-h-.03
   const duration=.23,t=Math.max(0,duration-elapsed),reach=Math.max(.09,t)
   // Keep the forward clearance. Give reverse and lateral transfers the
   // same time for release, lift and braking, scaled by the sole.
   if(!step.front){
     const u=clamp(elapsed/duration,0,1),rise=sole.width
     const height=4*u*(1-u)*rise,speed=clamp(4*(1-2*u)*rise/duration,-.46,1.2)
     const acc=-8*rise/duration**2+33*(33*(height-f.point.p[1])-1.8*(f.point.v[1]-speed))
     f.acc[1]=clamp(acc,-36,36)
     if(u>.47)f.acc[1]=Math.max(f.acc[1],Math.min(38,100*(-Math.sqrt(.055**2+13*Math.max(0,f.point.p[1]))-f.point.v[1])))
   }
   const {p,v}=f.point,a=b.legs[1-i].ankle.p
   // Predicted capture position at touchdown. A forward step reserves
   // the ankle-to-pressure-centre offset for forward rolling; a backward
   // step needs heel clearance instead. Avoid crossing the other foot.
   const x=b.com[0]+(t+tau)*b.velocity[0]-tau*vx
   const z=b.com[2]+(t+tau)*b.velocity[2]-tau*vz-(step.front?.047:0)
   const dx=Math.max(0,side*(x-a[0]-vx*t)+sole.width-2*b.fit.halfHip)
   const dz=z-a[2]-vz*t+(step.front?.01:-.01)
   // Plan within a disk of radius half a leg about the normal stance.
   // This limits the requested excursion, NOT the realised trajectory.
   const scale=1/Math.max(1,Math.hypot(dx,dz)/(.5*b.fit.leg))
   const tx=a[0]+vx*t+side*(2*b.fit.halfHip+scale*dx)
   const tz=a[2]+vz*t+scale*dz
   // Initial acceleration of a cubic ending at measured support speed.
   // When time becomes short, continue transporting the target over
   // the entire braking horizon rather than aiming at an old position.
   f.acc[0]=clamp((6*(tx+(reach-t)*vx-p[0])/reach-4*v[0]-2*vx)/reach,-42,42)
   f.acc[2]=clamp((6*(tz+(reach-t)*vz-p[2])/reach-4*v[2]-2*vz)/reach,-44,44)
 }
}
// Project the requested pressure onto the current stance segment,
// weighting errors by each axis's planned pressure lever (wide).
function balance(b,r) {
  const feet=r.task.feet, weight=9.81*b.total
  const [l,d]=feet
  const x=b.com[0]-b.com[1]*r.task.fx/weight
  const z=b.com[2]-b.com[1]*r.task.fz/weight
  const w=(l.depth+d.depth)/(l.width+d.width)
  const dx=w*(l.p[0]-d.p[0]),dz=l.p[2]-d.p[2]
  const least=(w*(x-d.p[0])*dx+(z-d.p[2])*dz)/Math.max(.001,dx*dx+dz*dz)
  l.share=clamp(least,0,1);d.share=1-l.share
  // During split stance a rising heel is not a rise of the support
  // plane. Remove this positive feedback on the target pelvis height.
  const [a,c]=b.legs
  const raised=(leg,i)=>Math.max(0,leg.ankle.p[1]-b.fit.sides[i].sole)
  const loss=0.5*(raised(a,0)+raised(c,1))
  // A fast weight transfer can legitimately roll either ankle.
  // Correct only the quasi-static target, as in the spindle pathway.
  const speed=Math.hypot(b.velocity[0],b.velocity[2])
  const pursuit=speed*Math.sqrt(b.com[1]/g)/b.fit.sides[0].width
  const dual=4*l.share*d.share/(1+pursuit*pursuit)
  r.task.load=clamp(r.task.load-b.total*21*21*dual*loss,2*b.total,20*b.total)
}

// Measured spindle response persists briefly after the muscle lengthens.
// Reduce during unilateral support and intended motion. Compare vertical
// travel over a pendulum time to the sole half width, not a test signal.
const reflexLatency=.125

const install=({s},sensitivity=.75,latency=reflexLatency,memory=.08,limit=.12)=>{
  if(s.operator||s.commandHz!==240)throw Error('Expected a single 240 Hz control loop')
  const rate=s.commandHz,period=s.substeps*120/rate,h=1/rate
  if(!Number.isInteger(period)) throw Error('command schedule')
  const {body:b,brain:r}=s,command=r.n.u.slice()
  const delay=Math.round(latency*rate),decay=Math.exp(-h/memory)
  const pool=b.muscles.filter(m=>m.ankle&&m.r>0||m.name==='iliopsoas')
       .map(m=>({m,gain:sensitivity,history:new Float64Array(delay),stretch:0}))
  let cursor=0
  s.operator=k=>{
    if(k%period)return command
    // Replicate native motor(): the same zero-order hold of the same controller.
    command.set(s.count||k ? reflex(b,r,h) : r.n.u)
    const [a,d]=b.legs.map(l=>l.pads.reduce((n,p)=>n+p.force[1],0)/(b.total*9.81))
    const speedRatio=r.intent.rate*b.fit.leg*Math.sqrt(b.com[1]/9.81)/b.fit.sides[0].width
    const tau=Math.sqrt(b.com[1]/9.81)
    const pursuit=Math.max(Math.hypot(b.velocity[0],b.velocity[2])*tau/b.fit.sides[0].width,Math.abs(speedRatio))
    const common=Math.min(1,4*Math.min(a,d))/(1+pursuit*pursuit)
    for(const cell of pool){
      const {m,history,gain}=cell
      const gate=common
      const response=history[cursor]
      // Measured lengthening of the muscle-tendon unit / instantaneous sagittal moment arm.
      cell.stretch=decay*cell.stretch+(1-decay)*Math.max(0,m.rate/m.arm)
      history[cursor]=gate*cell.stretch
      command[m.index]=Math.min(1,command[m.index]+gate*Math.min(limit,gain*response))
    }
    cursor=(cursor+1)%delay
    return command
  }
}

// The forefoot lever must be built on the pads that are already loaded.
// Estimate the outer reachable pressure in the sagittal plane, using
// the current moment arms and full toe-flexor capacity at this state.
function foreSupport(b,r,tau,availability){
  let moment=0,load=0,top=0
  for(const [i,leg] of b.legs.entries()){
    let N=0
    for(const p of leg.pads){
      const y=p.force[1]
      N+=y
      moment+=y*(p.p[2]-r.centerZ)
    }
    if(N<=0)continue
    const lever=leg.toe.p[2]-r.centerZ
    let T=b.passive[leg.toe.id]
    for(const m of b.units[i])
      if(m.i===leg.toe.id&&m.arm>0)T+=m.arm*m.gain
    top+=Math.min(leg.t.distal*N,lever*N+Math.max(0,T))
    load+=N
  }
  if(!load)return b.fit.sides[0].toe
  const achieved=moment/load,limit=top/load
  // A first-order pressure response from the last centre to the
  // available edge. Exponential weighting uses the same horizon
  // as the stopping-distance forecast.
  const lag=reflexLatency+(riseTime-reflexLatency)*availability
  return limit-Math.max(0,limit-achieved)*lag/(lag+tau)
}

function stance(sim){
  strategy(sim);install(sim)
  const r=sim.s.brain,adj=r.adjust,{before,after}=adj
  let lastX=r.centerX,lastZ=r.centerZ,ux=0,uz=0,response=0,urgent=false,heelGain=1,rise=0,absorb=0
  const availability=r=>r.goal||r.stage!=='idle'?0:heelGain*blend(sat((response-.25)/.5))
  adj.before=(b,r,h)=>{
    // Slow lateral load transfer (tau/4); sagittal response on the
    // 12 ms activation timescale of the model, before losing heel margin.
    // Only the motion of shared loaded contacts since the previous command.
    // Follow the loaded feet while they move and keep damping through
    // deceleration. Release on a local pendulum time, not a permanent latch.
    const tau=Math.sqrt(b.com[1]/9.81),k=-Math.expm1(-h/riseTime)
    ux+=-Math.expm1(-h/(tau*.25))*((r.centerX-lastX)/h-ux)
    // On increasing rearward fall, respond to actual loaded-contact
    // motion immediately. Keep muscle-scale filtering for deceleration.
    const observed=(r.centerZ-lastZ)/h
    const prior=uz
    uz=observed>uz&&observed>0 ? observed : uz+k*(observed-uz)
    // Follow slow translations of both loaded soles. If even half of
    // the pendulum horizon would pass the heel, reserve control authority
    // for the step; stay in the protective mode through deceleration.
    const sole=b.fit.sides[0]
    rise+=k*((uz-prior)/h-rise)
    const fore=uz<0
    const sweep=tau*Math.abs(uz)
    const span=b.fit.halfHip+sole.width
    if(!fore&&sweep>span)urgent=true
    // De-recruit the stance command at the same rate as activation.
    if(urgent)heelGain*=1-k
    // Forward fall: ankle braking can handle capture up to the toe hinge.
    // Recruit transport damping on the excess only. Behind the heel
    // there is no toe roll: retain immediate rearward response.
    const margin=sole.toe-(b.com[2]-r.centerZ+tau*b.velocity[2])
    // The divergent mode grows exp(t/tau). Discount usable support by
    // the time needed for the delayed spindle pathway to contribute.
    const usable=Math.max(0,margin)*Math.exp(-reflexLatency/tau)
    // Uncertainty in the velocity forecast over one reflex interval.
    // The part that can still be absorbed within the discounted ankle
    // lever does not require an extra anticipatory trunk command.
    const debt=.5*reflexLatency*Math.abs(rise)*tau
    // A receding dynamic capture point cannot grant ankle leverage
    // beyond the static projection of the body over the foot.
    const overhang=Math.max(0,sole.toe-b.com[2]+r.centerZ)
    absorb=Math.min(tau*Math.max(0,-uz),usable,debt,overhang)
    const sensed=uz<0?Math.min(0,uz+usable/tau):uz
    response=Math.max(response*Math.exp(-h/tau),Math.hypot(ux,sensed)*tau/sole.width)
    before(b,r,h)
    if(!r.noStep&&!r.recovery&&!r.steps && sweep>span && -Math.sign(uz)*rise*tau*tau>sole.width){
      // The shared support is slowing. Under constant braking until
      // rest, the horizontal motion of the support contributes
      // integral_0^tStop exp(-t/tau) (u + a*t) dt to capture,
      // not a further full u*tau. Use only observations up to now.
      const brake=Math.abs(rise),speed=Math.abs(uz)
      const stopped=tau*(speed+brake*tau*Math.expm1(-speed/(brake*tau)))
      const travel=fore?-stopped:tau*uz
      const inFlight=b.com[2]-r.centerZ-.047+tau*b.velocity[2]-travel
      const edge=fore?foreSupport(b,r,tau,availability(r)):0
      const excess=fore?inFlight-(edge-.047):-inFlight-(.047+sole.heel)
      if(excess>0){
        const x=b.com[0]-r.centerX+tau*b.velocity[0]
        r.recovery={i:x>1e-6?1:0,age:0,off:false,lateral:false,front:fore}
        r.task.knee={ahead:.058,limit:.30,brake:.34,weight:.18}
        r.stage='idle'
      }
    }
  }
  adj.after=(b,r,h,step)=>{
    after(b,r,h,step)
    lastX=r.centerX;lastZ=r.centerZ
    if(response<=.25||r.noStep||step||r.recovery||r.steps||r.goal||r.stage!=='idle')return
    // Critically damped COM request in the moving support frame.
    // Only task-space requests enter the bounded muscle forecast.
    const tau=Math.sqrt(b.com[1]/9.81),feet=r.task.feet
    const {total,com,velocity:v}=b
    const x=com[0]-r.centerX,z=com[2]-r.centerZ
    const C=total/(tau*tau)
    const w=availability(r)
    const move=(a,b)=>a+w*(b-a)
    r.task.fx=move(r.task.fx,-C*(x+2*tau*(v[0]-ux)))
    r.task.fz=move(r.task.fz,-C*(z-.047+2*tau*(v[2]-uz)))
    // In shared stance the vertical-force prior is the projection
    // of weight. The longitudinal and lateral requests still enter
    // the bounded muscle solve. Do not allocate the *requested*
    // horizontal wrench between the legs as if already achieved.
    const cop=com[0]
    feet[0].share=move(feet[0].share,clamp((cop-feet[1].p[0])/(feet[0].p[0]-feet[1].p[0]),.13,.87))
    feet[1].share=1-feet[0].share
    // A flat foot can also shift pressure sideways. Inscribe a
    // symmetric interval in the two pairs attached to the rigid
    // foot, in its current axes. The distal pair rolls separately.
    for(let j=0;j<feet.length;j++){
      const f=feet[j]
      if(!f.share||f.forefoot)continue
      const {cs,sn}=f.basis,pads=b.legs[j].pads
      let radius=Infinity
      for(let k=0;k<4;k++){
        const p=pads[k].p
        const dx=cs*(p[0]-f.p[0])-sn*(p[2]-f.p[2])
        radius=Math.min(radius,(k&1)?dx:-dx)
      }
      f.width=move(f.width,Math.max(f.width,radius))
    }
    // Estimate only the reachable rear extension of each loaded sole.
    // The real pad forces, friction, scoring and native stepping law stay untouched.
    for(const [i,f] of feet.entries()){
      const {cs,sn}=f.basis
      const fallingBack=sn*(x+tau*(v[0]-ux))+cs*(z-.047+tau*(v[2]-uz))<0
      if(!fallingBack||!f.share||f.forefoot)continue
      let rear=f.depth
      for(const a of b.legs[i].pads)if(a.force[1]>0)
        rear=Math.max(rear,sn*(f.p[0]-a.p[0])+cs*(f.p[2]-a.p[2]))
      const add=w*(rear-f.depth)/2
      f.depth+=add
      f.p[0]-=sn*add;f.p[2]-=cs*add
    }
    // Anticipate forward flexion. Allow half the demand behind, with extension
    // limited to half a forefoot excursion.
    const ez=z-.047+tau*(v[2]-uz)-absorb
    const arm=b.markers.shoulders.p[1]-b.q[1]
    r.task.tilt[0]+=w*144*(ez>0?ez:Math.max(ez,-b.fit.sides[0].toe)/2)/arm
    // Same second-order shortening and gains as still() for the sagittal
    // axis, now applied to the missing frontal-plane term as well.
    let loss=0,rate=0
    for(const f of b.legs){
      const dx=f.hip.p[0]-f.ankle.p[0]
      loss+=.25*dx*dx/b.fit.leg
      rate+=.5*dx*(f.hip.v[0]-f.ankle.v[0])/b.fit.leg
    }
    // Shorter-leg constraint in the instantaneous support geometry.
    const [l,d]=b.legs
    const reach=f=>f.ankle.p[1]-.5*((f.hip.p[0]-f.ankle.p[0])**2+(f.hip.p[2]-f.ankle.p[2])**2)/b.fit.leg
    loss+=.5*Math.abs(reach(l)-reach(d))/1.13
    r.task.load=clamp(r.task.load-w*total*21*(21*1.13*loss+1.65*rate),2*total,20*total)
  }
}

function stepPlan(sim){
  stance(sim)
  const r0=sim.s.brain,ext=r0.adjust,{after}=ext
  let ax=r0.centerX,az=r0.centerZ,travel=0
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(r.steps){ax=r.centerX;az=r.centerZ;travel=0}
    if(r.steps||r.noStep)return
    // Until the first landing, center follows *shared loaded* pad motion.
    // Fold back to the existing moving-base law if that path is sizeable.
    const tau=Math.sqrt(b.com[1]/9.81)
    travel=travel*Math.exp(-h/tau)+Math.hypot(r.centerX-ax,r.centerZ-az)
    ax=r.centerX;az=r.centerZ
    // The core can begin a fore/aft rescue while the capture point
    // already overlaps one foot laterally. At the first (equal-share)
    // release command, send that foot toward the fall instead of
    // stepping to the other side. Retain the moving-base policy when
    // shared contact motion has consumed the lateral capture allowance.
    if(!step&&r.recovery&&!r.recovery.lateral){
      const x=b.com[0]-r.centerX+tau*b.velocity[0]
      const i=x<0?1:0,width=b.fit.sides[i].width
      if(Math.abs(x)>b.fit.halfHip-width&&travel<width){
        r.recovery.i=i;r.recovery.lateral=true
      }
    }
    if(!step?.lateral||!r.recovery||step.age<h+.03)return
    const i=step.i,side=i?-1:1,width=b.fit.sides[i].width
    const u=clamp((1-travel/width)/.75,0,1)
    if(!u)return
    // About the opposite ankle's ground projection A:
    // H_Az/m = H_Cz/m + (x-A) vy - y vx. In the frozen-height
    // pendulum approximation project d - tau H_Az/(m y) to touchdown.
    const anchor=b.legs[1-i].ankle.p[0],d=b.com[0]-anchor
    const [vx,vy]=b.velocity
    const cp=d+tau*(vx-(d*vy+b.H[2]/b.total)/b.com[1])
    const t=Math.max(0,.20-step.age+h),reach=Math.max(.09,t)
    // Reserve the pressure planner’s usable lateral half-patch, not
    // the full geometric half-width. Extra separation costs vertical reach.
    const span=side*cp*Math.exp(t/tau)+r.task.feet[i].width
    const hips=2*b.fit.halfHip
    const goal=anchor+side*clamp(span,hips+.03,hips+.5*b.fit.leg)
    // Preserve the cubic trajectory and acceleration limit.
    const f=r.task.feet[i],{p,v}=f.point
    const desired=clamp((6*(goal-p[0])/reach-4*v[0])/reach,-42,42)
    const w=u*u*(3-2*u)
    f.acc[0]=(1-w)*f.acc[0]+w*desired
  }
}
export function prepare(sim){
  stepPlan(sim)
  const ext=sim.s.brain.adjust,{after}=ext
  let catchFoot=null,unloading=false
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    // Reduce downward tracking only in the actual transfer corridor.
    // Same normalized capture ellipse and .85 edge as rebalance/transfer.js;
    // begin release one deactivation time ahead at pendulum growth rate.
    if(r.steps&&!step&&!r.recovery){
      const feet=r.task.feet,W=b.total*g,i=feet[0].share<feet[1].share?0:1,f=feet[i]
      if(f.acc[1]<0&&f.normal<.04*W&&f.share<.04&&feet[1-i].normal>.55*W){
        const [a,d]=b.legs,ax=a.ankle.p[0],az=a.ankle.p[2],dx=d.ankle.p[0]-ax,dz=d.ankle.p[2]-az
        const tau=Math.sqrt(b.com[1]/g)
        const x=b.com[0]+tau*b.velocity[0]-ax,z=b.com[2]+tau*b.velocity[2]-az-.047
        const w=b.fit.sides[0].width,l=.047+.78*b.fit.sides[0].heel,m=(l/w)**2
        const t=sat((m*x*dx+z*dz)/Math.max(.001,m*dx*dx+dz*dz))
        const ux=(x-t*dx)/w,uz=(z-t*dz)/l
        const discounted=.85*Math.exp(-releaseTime/tau)
        const edge=blend(sat((Math.hypot(ux,uz)-discounted)/(.85-discounted)))
        const free=blend(sat(1-f.normal/(.04*W)))*blend(sat((.04-f.share)/.02))*blend(sat((feet[1-i].normal/W-.55)/.45))
        f.acc[1]*=1-free*edge
      }
    }
    // The non-stepping leg trails a forward recovery, but leads a
    // straight backward recovery. Do not oppose the leading heel roll.
    if(step&&(step.front||step.lateral)&&!r.recovery){
      catchFoot=step.i
      unloading=false
      return
    }
    if(catchFoot===null)return
    if(r.recovery){catchFoot=null;return}
    const stance=r.task.feet[catchFoot],free=r.task.feet[1-catchFoot]
    const W=b.total*9.81
    // At touchdown the trailing sole may still bear most of the load.
    // A high load is reloading only after the first actual transfer.
    if(unloading&&free.share>.08&&free.normal>.08*W){catchFoot=null;return}
    if(free.share>.02+1e-12||free.normal>.04*W||stance.normal<.55*W)return
    unloading=true
    if(free.acc[0]||free.acc[2])return
    // Shed relative horizontal speed over the driver's release time.
    // No placement target, additional friction or artificial force.
    for(const k of [0,2])
      free.acc[k]=limit((stance.point.v[k]-free.point.v[k])/releaseTime)
  }
}
