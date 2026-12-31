// Protective reflexes can temporarily override a voluntary request.
// No access to platform timing, pose clips, the score or a future body state.

const g=9.81
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x))
const pd=(e,v,w,d=1.8)=>w*(w*e-d*v)
const verticalLoad=leg=>leg.pads.reduce((n,p)=>n+p.force[1],0)

const fraction=v=>clamp(v,0,1)
const relativeLoad=(b,leg)=>verticalLoad(leg)/(g*b.total)

function risk(b){
  const [a,d]=b.legs
  const ax=a.ankle.p[0],az=a.ankle.p[2],dx=d.ankle.p[0]-ax,dz=d.ankle.p[2]-az
  const tau=Math.sqrt(b.com[1]/9.81)
  const x=b.com[0]+tau*b.velocity[0]-ax,z=b.com[2]+tau*b.velocity[2]-az-.047
  const w=b.fit.sides[0].width,l=.047+.78*b.fit.sides[0].heel
  // Find the closest point on the line of support in footprint units.
  const m=(l/w)**2
  const t=fraction((m*x*dx+z*dz)/Math.max(.001,m*dx*dx+dz*dz))
  const ux=(x-t*dx)/w,uz=(z-t*dz)/l
  return {dist:Math.hypot(ux,uz),speed:ux*b.velocity[0]/w+uz*b.velocity[2]/l}
}

// Emergency support: the catch foot may already have left while the prior
// step is taking weight. Never require a return to quiet double support.
function watchEdge(state,edge,b,r,h){
  if(!r.steps||r.recovery||state.armed){edge.elapsed=0;return}
  const {dist,speed}=risk(b)
  const left=relativeLoad(b,b.legs[0]),right=relativeLoad(b,b.legs[1])
  const i=left>right?1:0
  const anchor=i?left:right,other=i?right:left
  if(edge.last!==i){edge.last=i;edge.elapsed=0}
  const threatened=anchor>.55&&other<.40&&dist>.70&&speed>0
  edge.elapsed=threatened?edge.elapsed+h:0
  if(edge.elapsed<.025)return
  const tau=Math.sqrt(b.com[1]/g)
  const z=b.com[2]+tau*b.velocity[2]-r.centerZ-.047
  const x=b.com[0]+tau*b.velocity[0]-r.centerX
  if(Math.abs(z)<.06*b.fit.leg/.81||z*(b.legs[i].ankle.p[2]-b.legs[1-i].ankle.p[2])>0)return
  r.recovery={i,age:.03*(1-fraction(2*other)),rolling:true,off:false,front:z>0,lateral:false}
  state.events.push({type:'edge',t:b.time,i,x,z,left,right,dist,speed,requested:r.goal?.drop??0})
  state.wait=true;state.armed=false;state.quiet=0;edge.elapsed=0
}

function monitor(state,b,r,h){
  if(!r.steps||r.recovery)return
  const t=Math.sqrt(b.com[1]/g),scale=b.fit.leg/.81
  const x=b.com[0]-r.centerX+t*b.velocity[0]
  const z=b.com[2]-r.centerZ+t*b.velocity[2]-.047
  const [a,c]=b.legs
  const left=relativeLoad(b,a),right=relativeLoad(b,c)
  // First touch is not a new stance. Hysteresis is in support space,
  // not a cooldown measured from the last perturbation.
  const double=Math.min(left,right)>.08
  const safe=double&&Math.abs(x)<.043*scale&&Math.abs(z)<.045*scale
  state.quiet=safe?state.quiet+h:0
  if(state.quiet>.10)state.armed=true
  if(state.wait&&state.quiet>.22&&Math.hypot(...b.velocity)<.09){
    state.wait=false
    state.events.push({t:b.time,type:'released',requested:r.goal?.drop??0})
  }
  if(!state.armed||Math.max(Math.abs(x),Math.abs(z))<.06*scale)return
  // Move the trailing foot in the direction of the projected imbalance.
  const side=z*(a.ankle.p[2]-c.ankle.p[2])
  const i=side>0?1:0
  r.recovery={i,age:0,off:false,lateral:false,front:z>0}
  state.events.push({t:b.time,type:'retry',i,x,z,left,right,requested:r.goal?.drop??0})
  state.wait=true;state.armed=false;state.quiet=0
}

// Model-based swing target only. The anchor is a point on the loaded
// foot. Estimate how the extrapolated CoM moves around it until touchdown.
// The command goes through force prediction and bounded muscle recruitment.
function place(b,r,h,step){
  const {task,intent}=r
  if(r.goal){
    // Keep the crouch's flexion reference; do not spring up to full leg
    // length as if the recovery had been initiated in quiet standing.
    const bend=clamp((.5*(b.q[9]+b.q[17])-intent.stanceFlexion)*.42,0,.76)
    task.tilt[0]=pd(r.g.tilt+bend-b.q[5],b.v[5],12)
    if(step){
      const gap=intent.level-b.q[1]-intent.depth*b.fit.leg
      const load=g+pd(gap,b.v[1]+intent.rate*b.fit.leg,17,1.7)
      task.load=b.total*clamp(load,4,20)
    }
  }
  if(!step||!r.recovery||step.age-h<.030)return
  const {i}=step,side=i?-1:1
  const f=task.feet[i],anchor=b.legs[1-i].ankle.p
  const remaining=Math.max(0,.20-step.age+h)
  const tau=Math.sqrt(b.com[1]/g),scale=b.fit.leg/.81
  const x=b.com[0]+tau*b.velocity[0],z=b.com[2]+tau*b.velocity[2]
  const width=clamp(side*(x-anchor[0])+.07*scale,.16*scale,.42*scale)
  const tx=anchor[0]+side*width
  const tz=z+(z-anchor[2]-.047)*(Math.exp(remaining/tau)-1)
  const reach=Math.max(.098,remaining)
  const {p,v}=f.point
  f.acc[0]=clamp((6*(tx-p[0])/reach-4*v[0])/reach,-42,42)
  f.acc[2]=clamp((6*(tz-p[2])/reach-4*v[2])/reach,-44,44)
}

function shiftPressure(b,r){
  const [left,right]=r.task.feet
  const a=b.legs[0].ankle.p,d=b.legs[1].ankle.p
  const x=b.com[0]-b.com[1]*r.task.fx/(b.total*9.81)
  const z=b.com[2]-b.com[1]*r.task.fz/(b.total*9.81)-.047
  // Minimise the pressure offset with inverse footprint spans: a
  // lateral miss uses more of a narrow foot than the same lengthwise miss.
  const w=Math.sqrt(left.depth/left.width)
  const dx=w*(a[0]-d[0]),dz=a[2]-d[2]
  const share=(w*(x-d[0])*dx+(z-d[2])*dz)/Math.max(.001,dx*dx+dz*dz)
  left.share=Math.max(.02,Math.min(.98,share))
  right.share=1-left.share
}

function limitHeight(b,r){
  // An upright stance still has to reach the feet. Use their current span,
  // not a shorter goal or a change of pelvis coordinates, to bound the load.
  const a=b.legs[0].ankle.p,d=b.legs[1].ankle.p,leg=b.fit.leg
  const x=.5*(a[0]-d[0])-b.fit.halfHip,z=.5*(a[2]-d[2])
  const relaxedLength=leg*Math.cos(.2/2) // keep a small, bilateral extension reserve on landing
  const height=.5*(a[1]+d[1])+Math.sqrt(Math.max(0,relaxedLength**2-x*x-z*z))
  const target=r.intent.level-r.intent.depth*leg
  if(target<=height)return
  const vy=b.v[1]+Math.max(0,r.intent.rate*leg)
  const load=9.81+17*(17*(height-b.q[1])-1.7*vy)
  r.task.load=b.total*Math.max(3,Math.min(20,load))
}

function rollingStep(b,r,h,step){
  if(!step?.rolling||!r.recovery||step.age-h<.030)return
  // Lateral acceleration rotates the loaded leg. Keep the swing foot under
  // its own hip rather than bringing both ankles together while airborne.
  const {i}=step,side=i?-1:1,anchor=b.legs[1-i].ankle.p
  const f=r.task.feet[i],{p,v}=f.point
  // Extra clearance is 3% of sole width, not 30 mm as in the first swing.
  const span=b.fit.halfHip+.03*b.fit.sides[i].width
  const x=b.com[0]+Math.sqrt(b.com[1]/9.81)*b.velocity[0]
  const width=Math.min(.42*b.fit.leg/.81,Math.max(2*span,side*(x-anchor[0])+span))
  const reach=Math.max(.098,.20-step.age+h)
  const tx=anchor[0]+side*width
  f.acc[0]=Math.min(42,Math.max(-42,(6*(tx-p[0])/reach-4*v[0])/reach))
}

// Predict the area of the sole that can carry the next change of load.
// At rest plan between heel and metatarsals. The front of the support can
// reach the toe pads when the extrapolated centre moves toward the ball.
function footprint(b,r){
  const projected=b.com[2]+Math.sqrt(b.com[1]/9.81)*b.velocity[2]
  for(let i=0;i<2;i++){
    const f=r.task.feet[i]
    if(!f.share||f.forefoot)continue
    const leg=b.legs[i],t=b.fit.sides[i],rear=.78*t.heel
    const progress=(projected-leg.ankle.p[2]) / t.toe
    const s0=1-(t.distal-t.toe)/t.toe
    const u=Math.min(1,Math.max(0,(progress-s0)/(t.distal/t.toe-s0)))
    const alpha=u*u*(3-2*u)
    const allowance=alpha*(t.distal-t.toe)
    f.p[2]=f.point.p[2]+.5*allowance
    f.depth=.5*(t.toe+rear+allowance)
    f.width=t.width*(.72+.26*alpha)
  }
}

export function install(s){
  const state={events:[],wait:false,armed:false,quiet:0}
  const edge={elapsed:0,last:-1}
  // ~24 N for one 240 Hz control interval on a 70 kg body.
  // Integrate every physical substep; scale by body weight, not by clock rate.
  const threshold=.00015
  let current=null,impulse=0,last=0,peak=0,air=0
  s.brain.adjust={
    before(b,r,h){
      watchEdge(state,edge,b,r,h)
      // The command has an origin, even when both feet are still planted.
      if(r.goal)r.intent.level??=b.q[1]
      if(!r.steps&&r.goal&&r.recovery&&!state.wait){
        state.wait=true
        state.events.push({type:'interrupted',t:b.time,requested:r.goal.drop})
      }
      monitor(state,b,r,h)
    },
    after(b,r,h,step){
      if(state.wait)place(b,r,h,step)
      if(!step&&r.steps){
        shiftPressure(b,r)
        if(r.goal)limitHeight(b,r)
      }
      rollingStep(b,r,h,step)
      footprint(b,r)
    },
    sample(b,dt){
      const step=s.brain.recovery
      if(!step||!step.off)return
      if(step!==current){current=step;impulse=last=peak=air=0}
      const foot=b.legs[step.i]
      const f=relativeLoad(b,foot)
      let y=Infinity
      for(const p of foot.pads)y=Math.min(y,p.p[1])
      air=Math.max(air,y)
      if(f>0)last=b.time
      else if(b.time-last>.008)impulse=0
      impulse+=dt*f
      peak=Math.max(peak,f)
    },
    touch(r){
      if(current!==r||impulse<threshold||s.body.time-last>.005)return false
      state.events.push({type:'land',t:s.body.time,i:current.i,impulse,peak,air})
      return true
    }
  }
  return state
}
