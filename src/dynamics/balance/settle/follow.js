// Heel braking for recovery. The original planner owns release,
// touchdown, pressure centre and balance. These outputs are requests to
// its bounded muscle predictor, never applied forces or state changes.

const g=9.81, rise=.012, release=.034
const smooth=x=>{x=Math.max(0,Math.min(1,x));return x*x*(3-2*x)}
const sagittal=q=>q&&!q.moving&&!q.lateral

function brake(leg,foot,airborne){
  // The standard pivot uses the same two heel and two ball pads.
  const pads=leg.pads
  const heel=pads[0].p[1]<pads[1].p[1]?pads[0]:pads[1]
  const y=heel.p[1],v=-heel.v[1]
  if(y<=0||v<=0)return

  // Delay-compensated stopping distance. A heel still moving at the
  // terminal 95 mm/s carries less than half a millimetre of free-fall
  // head. Leave the native brake in charge if already decelerating harder.
  const room=y-rise*v
  const allowed=Math.sqrt(.095**2+2*g*Math.max(0,room))
  const accel=Math.min(30,(v-allowed)/rise)
  if(airborne){
    // Do not hold up a toe-first approach. As the projected heel leads
    // the forefoot by one activation travel, brake the whole pivot.
    let fore=Infinity
    for(let k=2;k<pads.length;k++){
      const p=pads[k]
      fore=Math.min(fore,p.p[1]+rise*p.v[1])
    }
    const gain=smooth((fore-room)/(rise*v))
    foot.acc[1]+=gain*Math.max(0,accel-foot.acc[1])
    // A toe-first landing can leave the heel well above the floor
    // while it builds up a large angular closing speed. Split a heel
    // braking request between elevation and rotation about the ball.
    const ball=(pads[2].p[2]+pads[3].p[2])/2,arm=ball-heel.p[2]
    if(accel<=0||arm<=leg.t.width)return
    const pivot=foot.point.p[2]-heel.p[2]
    const lacking=Math.max(0,accel-foot.acc[1]-pivot*foot.turn[0])
    const correction=(1-gain)*lacking/arm
    foot.acc[1]+=(arm-pivot)*correction
    foot.turn[0]+=correction
  }else if(accel>0){
    // With the ball as pivot, turn = aHeel / lever and the same
    // rotation gives a smaller vertical acceleration at the task point.
    // Reject an ill-conditioned AP projection (e.g. a sideways foot).
    const ball=(pads[2].p[2]+pads[3].p[2])/2,lever=ball-heel.p[2]
    if(lever<=leg.t.width)return
    foot.acc[1]=Math.max(foot.acc[1],accel*(ball-foot.point.p[2])/lever)
    // adjust the vertical trajectory alone
  }
}

// If the foot is still skimming the ground a relaxation time after
// release, the ankle moment is more useful at the front of the sole.
function clearanceRequest(q,h,f,leg){
  if(f.acc[1]<=0||q.age-h<.030+release)return
  // Only during the outbound leg while the planner is still lifting.
  if(q.age-h>.030+.17/2)return
  // The response travels through activation and momentum. Look ahead
  // two activation constants: if the forefoot is predicted below the
  // heel, level it only until it clears its own ballistic head. A common
  // upward translation cancels out of that predicted height difference.
  const T=2*rise
  const future=p=>p.p[1]+T*p.v[1]
  const heel=Math.min(future(leg.pads[0]),future(leg.pads[1]))
  const toe=Math.min(...leg.pads.slice(2).map(future))
  const missing=Math.min(.5*g*T*T,heel)-toe
  const lever=leg.t.toe+.78*leg.t.heel
  f.turn[0]-=Math.min(2*g,Math.max(0,2*missing/(T*T)))/lever
}

export function heel({s},recent){
  const ext=s.brain.adjust,{after}=ext
  let age=Infinity,i
  ext.after=(b,r,h,q)=>{
    after(b,r,h,q)
    // A fresh impulse not supplied by the sole consumes the stopping
    // margin. Prioritise the catch over extending the deceleration.
    // The shared observer releases that override only after stable
    // double support, not when a new step is requested.
    if(recent()){age=Infinity;return}
    if(r.recovery){
      age=Infinity
      if(sagittal(q)&&q.off){
        const f=r.task.feet[q.i],leg=b.legs[q.i]
        brake(leg,f,true)
        if(!q.front)clearanceRequest(q,h,f,leg)
      }
      return
    }
    // A follow-up step can be diagonal while collecting the feet.
    // Preserve the native pressure transfer on the first lateral catch:
    // that foot must accept weight immediately to arrest lateral drift.
    if(q&&!q.moving&&(!q.lateral||r.steps>1)){i=q.i;age=0}
    if(age>=Math.sqrt(b.com[1]/g)/2)return
    const feet=r.task.feet,f=feet[i]
    brake(b.legs[i],f,false)
    // Only cap the incoming share: a more conservative prior request
    // still wins. After muscle release keep the heel brake available
    // for a delayed roll-down, not a sustained stance correction.
    f.share=Math.min(f.share,smooth(age/release))
    feet[1-i].share=1-f.share
    age+=h
  }
}

// Counter the heel corner that is predicted to land first.
// Estimate the remaining vertical work capacity from the measured support.
// Flexed transfers only. The ball can already be supporting weight,
// and the lower heel corner now need not be the lower one at activation.
export function transfer(b,r){
  if(!r.goal||!r.steps||r.recovery||r.noStep)return
  for(let i=0;i<2;i++){
    const f=r.task.feet[i],leg=b.legs[i]
    if(!f.share)continue
    const [a,d]=leg.pads
    const heel=a.p[1]+rise*a.v[1]<d.p[1]+rise*d.v[1]?a:d
    const y=heel.p[1],v=-heel.v[1]
    if(y<=0||v<=0)continue
    // Allow a free-fall head of half the sole-width scale. Loosen it
    // with measured support: every quarter BW adds another such head.
    // This is an acceptance heuristic, not the effective mass of a leg.
    const reserve=leg.t.width*(1+4*f.normal/(b.total*g))
    const allowed=Math.sqrt(g*(reserve+2*Math.max(0,y-rise*v)))
    if(v>allowed)f.acc[1]=Math.max(f.acc[1],Math.min(36,(v-allowed)/rise))
  }
}
