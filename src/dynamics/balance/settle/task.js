// When a crouch has been interrupted, the stance planner may exhaust its
// side-to-side weight split. Command the residual pressure excursion in
// the working sole instead of waiting for the next swing.
export function engage({s,tracker}){
  const ext=s.brain.adjust,{after}=ext
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    if(q||r.recovery||!tracker.wait||!r.goal||!r.steps||r.noStep)return
    const t=r.task,[l,d]=t.feet
    const i=l.share>d.share?0:1,f=t.feet[i],leg=b.legs[i]
    if(Math.max(Math.hypot(...b.velocity),...b.legs.map(l=>Math.hypot(...l.ankle.v)))*Math.sqrt(b.com[1]/9.81)>leg.t.width/2)return
    if(f.share<.9||f.normal<.5*b.total*9.81)return
    const x=b.com[0]-b.com[1]*t.fx/(b.total*9.81)
    const gap=(x-l.share*l.p[0]-d.share*d.p[0])/f.share
    if(Math.abs(gap)<f.width)return
    const {cs,sn}=f.basis,dir=Math.sign(gap)
    let edge=f.width
    for(const pad of leg.pads)if(pad.force[1]>0){
      edge=Math.max(edge,dir*(cs*(pad.p[0]-f.p[0])-sn*(pad.p[2]-f.p[2])))
    }
    const shift=dir*Math.min(edge,Math.abs(gap))
    f.p[0]+=cs*shift;f.p[2]-=sn*shift
    f.width=.001
  }
}

// Delay the velocity term while the knee flexors take up the load.
// A new command changes intent, never the body's height or momentum.
// The vertical PD scale mirrors the standing task (21 s⁻¹, ratio 1.65).

const release=.034
export function soften({s}){
  const ext=s.brain.adjust,{after}=ext
  let speed=0
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    const target=r.intent.rate*b.fit.leg
    speed+=-Math.expm1(-h/release)*(target-speed)
    if(!q&&!r.recovery&&!r.steps&&target>0&&target>speed){
      const t=r.task,w=b.total*9.81
      t.load+=Math.min(b.total*21*1.65*(target-speed),Math.max(0,w-t.load))
    }
  }
}

// Command life cycle. A neutral request is not the same as a
// perpetual crouch; a paused descent need not extend the planted leg.
// The native servo advances the intent; leave body, gains and drive alone.

const gravity=9.81
function transferring(b,r){
  if(r.recovery)return true
  const [l,d]=r.task.feet
  // Reuse support monitor's double support threshold. Avoid acquiring
  // a new reference while projected drift exceeds a foot width.
  const drift=Math.hypot(...b.velocity)*Math.sqrt(b.com[1]/gravity)
  return Math.min(l.normal,d.normal)<.08*b.total*gravity ||
         drift>Math.min(b.fit.sides[0].width,b.fit.sides[1].width)
}
export function command({s},incoming){
  const ext=s.brain.adjust,{before}=ext
  // No crouch is outstanding in the initial stance.
  let neutral=true
  ext.before=(b,r,h)=>{
    const g=r.goal
    if(!g||g.wristZ||r.noStep)return before(b,r,h)
    const a=r.intent,L=b.fit.leg
    if(g.drop>0){
      neutral=false
      if(incoming())return before(b,r,h)
      if(a.level==null&&transferring(b,r))r.goal=null
    }else if(g.drop===0){
      // Return symmetric stance to the normal planner when the
      // residual travel fits within one motor release's free-fall
      // head. A split stance still needs its standing-height target.
      // send(0) may be repeated by the caller. End by intent, not
      // by JS object identity. Clear the reference, never the body.
      if(!neutral&&!r.steps&&!r.recovery&&!incoming()&&
        L*(a.depth+release*Math.abs(a.rate))<.5*gravity*release**2){
        neutral=true
        a.depth=0;a.rate=0
        a.level=a.stanceFlexion=a.pivot=undefined
      }
      if(neutral)r.goal=null
    }
    const asked=r.goal
    before(b,r,h)
    if(!incoming()&&asked&&r.goal&&r.goal.drop<asked.drop&&a.depth>0){
      // A protective step interrupts *progress*, not the depth
      // the body has already acquired. Cancellation still wins.
      // Only defend a squat that has time to settle within the
      // remaining release interval. A descent in transit can yield.
      const gap=asked.drop-L*(a.depth+release*a.rate)
      if(gap<=.5*gravity*release**2)r.goal={...asked,drop:Math.min(asked.drop,L*a.depth)}
    }
  }
}
