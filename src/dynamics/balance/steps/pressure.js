// Double-support release into a single AP catch. A retry from one foot
// is not a double-support handover; leave the native recovery in charge.
const clip=(x,l,u)=>Math.max(l,Math.min(u,x))
export function rollover({s}){
 const ext=s.brain.adjust,{after}=ext
 let landing,age=0
 ext.after=(b,r,h,q)=>{
   after(b,r,h,q)
   if(r.recovery){landing=null;return}
   if(q?.moving&&!q.lateral&&r.steps===1){landing=q;age=0}
   if(!landing)return
   const i=landing.i,f=r.task.feet[i],a=r.task.feet[1-i]
   if(landing.front){
     // Forecast the transfer over one activation + release time.
     const z=Math.min(1,age/.046)
     f.share*=.5+.5*z*z*(3-2*z)
     a.share=1-f.share
     age+=h
     if(age>=.046)landing=null
   }else{
     if(f.pitch<.002){landing=null;return}
     // First let the pre-contact activation decay. The angular rate
     // just after a toe strike is a poor forecast of the heel descent.
     age+=h
     if(age-h<.034)return
     // Braking-distance speed bound, including motor rise time.
     // Change only the predicted angular acceleration objective.
     const omega=b.legs[i].foot.w[0],reserve=Math.max(0,f.pitch+.012*omega-.005)
     const rate=Math.sqrt(.20**2+97*reserve)
     f.turn[0]=Math.max(f.turn[0],clip(75*(-rate-omega),-100,146))
   }
 }
}

// Only adjusts the muscle predictor's desired CoP and total support.
// All impulses and contact forces in the plant remain emergent.
const sat=x=>Math.max(0,Math.min(1,x))
// A rigid swing about the hip gives velocity ratios r_segment/r_ankle.
// Sum mass times this ratio using the same link layout and .433 COM
// fractions as articulatedBody. Approximation, not a contact solve.
function movingMass(b,i){
  const a=b.fit.links,s=b.fit.sides[i],j=5+6*i,d=s.femur+s.shin
  const share=(a[j].fraction*.433*s.femur+a[j+1].fraction*(s.femur+.433*s.shin))/d+a[j+2].fraction
  return b.mass*share
}
export function taper({s}){
  const ext=s.brain.adjust,{after}=ext
  let age=Infinity,landing
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(r.recovery){age=Infinity;return}
    // The ordinary detector owns the transition; the previous step
    // survives as the fourth argument only on this control tick.
    if(step){
      if(!step.lateral||!step.moving||!r.steps){age=Infinity;return}
      landing=step.i
      age=0
    }
    if(age>=.085)return
    const t=r.task,f=t.feet[landing],weight=b.total*9.81
    const fade=sat((.085-age)/.040)
    age+=h

    // Do not ask the ankle to apply a vertical wrench out on the
    // unsupported side of a tilted sole. Trust the pad centroid as
    // pressure builds up. This is a request, not a new foot location.
    let total=0,moment=0
    for(const p of b.legs[landing].pads){
      total+=p.force[1]
      moment+=p.force[1]*p.p[0]
    }
    if(total>1)f.p[0]+=fade*sat(total/(.25*weight))*(moment/total-f.p[0])

    // Unloading the muscles is not instantaneous. Leave room for
    // stopping the moving leg and for the sole rolling onto its face.
    // Only the foot's descent relative to COM counts, not common fall.
    // Average heel/ball half-width (.72+.98)/2. Use the estimated
    // height still to roll down over a muscle relaxation time.
    const closing=Math.max(0,b.velocity[1]-f.point.v[1])
    const tip=.85*b.legs[landing].t.width*Math.abs(Math.sin(f.roll))
    const impulse=movingMass(b,landing)*(closing+tip/.034)
    // One control interval + rise time. Never *increase* a low request.
    const allowance=impulse/(.012+h)
    t.load-=fade*f.share*Math.min(Math.max(0,t.load-.32*weight),allowance)
  }
}

export function forePressure({s}){
  const r=s.brain,ext=r.adjust
  if(!ext||r.noStep)return
  const {before,after}=ext
  let Z=r.centerZ,u=0,saved,gain=0
  ext.before=(b,r,h)=>{
    if(saved){r.task.knee=saved;saved=null}
    // Track the same support patch across the physical interval; exclude
    // resets performed by the planner. Same estimator as m-fore.
    u+=-Math.expm1(-h/.012)*((r.centerZ-Z)/h-u)
    before(b,r,h)
  }
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    Z=r.centerZ
    if(!q?.moving||q.lateral||r.steps||!r.recovery)return

    // Forward: raise the priority of the existing knee brake continuously
    // as the stance knee is forecast to exhaust its flexion reserve.
    if(q.front){
      const j=b.legs[1-q.i].knee.id
      saved=r.task.knee
      const need=Math.min(1,Math.max(0,(saved.limit-b.q[j]-b.v[j]*saved.ahead)/saved.limit))
      r.task.knee={...saved,weight:saved.weight+need*(.27-saved.weight)}
      return
    }
    // Backward: a fast toe-first catch needs flexion reserve. Blend
    // over a heel length centred at one projected footprint of drift.
    const {distal,heel}=b.fit.sides[1-q.i],tau=Math.sqrt(b.com[1]/9.81)
    const t=Math.min(1,Math.max(0,(u*tau-distal)/heel-.5))
    gain=Math.max(gain,t*t*(3-2*t))
    if(!gain)return
    saved=r.task.knee
    // Prioritise the existing predictive flexion brake, leaving
    // joint limits, requested range and motor capacities untouched.
    r.task.knee={...saved,weight:saved.weight+(.58-saved.weight)*gain}
    const pitch=169*.10*gain
    // Preserve m-fore's coupling of pitch acceleration and shear.
    r.task.tilt[0]+=pitch
    r.task.fz-=b.total*.052*pitch
  }
}

// All writes below are objectives for the original bounded muscle predictor.
const bound=(x,l,u)=>Math.max(l,Math.min(u,x))
const smooth=x=>{x=bound(x,0,1);return x*x*(3-2*x)}

const mix=(a,b,k)=>(1-k)*a+k*b
function swing(b,t,step,h,u,gain){
  const i=step.i,side=i?-1:1,f=t.feet[i],base=t.feet[1-i]
  const {p,v}=f.point,omega=b.legs[i].foot.w
  // Smaller lateral lean and less insistence on loading the departing foot.
  t.tilt[2]=mix(t.tilt[2],169*(-side*.17-b.q[4])-23.4*b.v[4],gain)
  f.share=mix(f.share,.25*(1-smooth(step.age/.030)),gain)
  base.share=1-f.share
  const elapsed=step.age-h-.030 // native motor release, not stimulus time
  if(elapsed<0)return

  // Limit the split and brake the incoming foot relative to the moving base.
  const dt=Math.max(.080,.18-elapsed)
  // The necessary excursion in a fast catch is a transport distance,
  // not a fixed fraction of stature. Keep a separate leg reach limit.
  const x=base.point.p[0]+side*(2*b.fit.halfHip+Math.min(.377,.52*b.fit.leg))
  f.acc[0]=mix(f.acc[0],bound((6*(x-p[0])/dt-4*(v[0]-u))/dt,-58,58),gain)
  f.turn[0]-=gain*(1000*f.pitch+24*omega[0])
  f.turn[1]-=gain*21*omega[1]
  if(elapsed>.08){
    // A descending foot needs a braking distance; keep its toes from
    // hitting at high speed. Do not scale the *actual* vertical force.
    t.load=mix(t.load,Math.min(t.load,b.total*9.81*1.6),gain)
    const gap=Math.max(0,p[1]-.005)
    const lower=(-Math.sqrt(.16**2+12*gap)-v[1])*85
    f.acc[1]=mix(f.acc[1],Math.max(f.acc[1],Math.min(30,lower)),gain)
  }
}

export function sidePressure({s},load){
  const r=s.brain,ext=r.adjust,{before,after}=ext
  let z=r.centerZ,w=0,handoff=0,sense=0
  let anchor=r.centerX,u=0,gain=0,leading=-1,age=0,open=false,contact=0
  ext.before=(b,r,h)=>{
    // Common loaded pads transport the reference before this hook.
    // The anchor is recorded AFTER the previous planning/reset phase.
    u+=-Math.expm1(-h/.016)*((r.centerX-anchor)/h-u)
    w+=-Math.expm1(-h/.016)*((r.centerZ-z)/h-w)
    before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    anchor=r.centerX;z=r.centerZ
    // Respect voluntary actions, body impulses, reversal of the loaded
    // patch, and subsequent non-ML recovery. No access to support schedule.
    const tau=Math.sqrt(b.com[1]/9.81),width=b.fit.sides[0].width
    const pushed=tau*Math.hypot(load.x,load.z)>width/3
    const turned=sense&&(u*sense<-.055||Math.abs(w)*tau>width)
    if(r.goal||r.noStep||pushed||turned||(r.recovery&&r.steps)){
      leading=-1;gain=sense=handoff=0;return
    }
    if(r.recovery){
      leading=-1
      if(step?.moving&&step.lateral&&!r.steps){
        if(step.age<=h){
          // A flatter wide swing takes time. Allocate it only in proportion
          // to the absolute capture margin still available at release.
          // Outside the ankle, use the original urgent catch instead.
          const D=b.com[0]-r.centerX+tau*(b.velocity[0]-b.H[2]/(b.total*b.com[1]))-.065*b.q[4]
          // The planar swing has only millimetres of clearance. Send
          // appreciable AP transport to the unmodified coupled planner.
          const planar=Math.abs(w)*tau<.005&&Math.abs(u)*tau>width
          gain=planar?smooth((b.fit.halfHip-Math.abs(D))/b.fit.sides[step.i].width):0
          sense=gain?Math.sign(u):0
        }
        if(gain)swing(b,r.task,step,h,u,gain)
      }
      return
    }
    // The native detector has accepted touchdown. The original support
    // may roll up and actually leave; never request a second lift.
    if(gain&&step?.moving&&step.lateral&&r.steps===1){
      leading=step.i;age=contact=0;open=false
    }
    if(handoff&&r.steps===1){
      const t=r.task,[a,d]=t.feet,W=b.total*9.81
      const low=Math.min(a.normal,d.normal)/W
      if(low>.2&&Math.hypot(u,w,...b.velocity)<.045){handoff=sense=gain=0;return}
      // m-side settles about the instantaneous midpoint; stand aims
      // about the stance reference recorded at touchdown. Correct the
      // pressure command as the second foot accepts weight, before the
      // switch to stand. For aim = 2.1 D - 1.1 mid, add 1.1(mid - ref).
      const weight=gain*smooth((low-.04)/.08)*smooth(1-Math.abs(u)*tau/width)
      if(weight){
        const span=a.point.p[0]-d.point.p[0]
        if(span<=width)return
        const delta=1.1*((a.point.p[0]+d.point.p[0])/2-r.centerX)
        const move=bound(weight*delta/span,.005-a.share,.995-a.share)
        a.share+=move;d.share=1-a.share
        t.fx-=b.total*move*span/(tau*tau)
      }
    }
    if(leading<0)return
    const i=1-leading,side=i?-1:1,t=r.task,f=t.feet[i],base=t.feet[leading],W=b.total*9.81
    const {p,v}=f.point
    age+=h
    if(age<.04)return
    if(!open){
      if(f.normal>.07*W||p[1]<.003)return
      open=true
    }
    contact=f.normal>.04*W?contact+h:0
    // Return the free leg inwards while it descends. Hand back to
    // normal pressure allocation as measured contact becomes sustained.
    const free=gain*(1-smooth(contact/.035))
    const dx=base.point.p[0]+side*(2*b.fit.halfHip+.225)-p[0]
    f.acc[0]+=free*(bound(144*dx-21.6*(v[0]-u),-26,26)-f.acc[0])
    f.acc[1]+=free*(bound(-484*Math.max(0,p[1])-3-44*v[1],-20,20)-f.acc[1])
    f.turn[2]-=free*(550*f.roll+24*b.legs[i].foot.w[2])
    f.share+=free*(Math.min(f.share,.024)-f.share)
    base.share=1-f.share
    if(!free){leading=-1;handoff=1}
  }
}
