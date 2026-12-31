import {size,sides,vector} from './muscle-body.js'
import {clamp} from '../../../math/mesh.js'
import {nerve,activate} from './muscle-feedback.js'

const pd=(x,v,k,d=1.8)=>k*(k*x-d*v)
const gravity=9.81
const relaxed=.14

// Extension protection is a force objective, not an angular stop.
// Angles in radians. Keep extra margin when absorbing a step.
export function stanceBrain(b){
  const feet=b.legs.map(()=>({
    p:vector(),J:vector(3*size),point:{p:vector(),v:vector(),b:vector()},acc:vector(),turn:vector(),
    weights:[.14,.12,.14],weight:1,share:0
  }))
  const knee={ahead:.040,limit:relaxed,brake:relaxed,weight:.18}
  const task={feet,knee,weights:[.58,.19,.58],
    tilt:vector(),fx:0,fz:0,load:0}
  return {intent:{depth:0,rate:0},task,g:{tilt:.065},n:nerve(b),stage:'idle',steps:0,landings:0,centerX:0,centerZ:0,recovery:null}
}

function orient(leg,t){
  const [x,y,z]=leg.foot.axes
  t.pitch=Math.atan2(-z[1],y[1]);t.yaw=Math.atan2(-x[2],x[0]);t.roll=Math.asin(x[1])
  t.normal=0
  for(const p of leg.pads)t.normal+=p.force[1]
}
function orientFoot(leg,t,acceleration){
  const w=leg.foot.w
  t.turn[0]=acceleration
  t.turn[1]=pd(-t.yaw,w[1],11)
  t.turn[2]=pd(-t.roll,w[2],20)
}

function pivot(t,leg,a){
  const [l,r,f,g]=leg.pads
  const pair=(x,y,u,v)=>.5*((1-a)*(x+y)+a*(u+v))
  for(let k=0;k<3;k++){
    t.point.p[k]=pair(l.p[k],r.p[k],f.p[k],g.p[k])
    t.point.b[k]=pair(l.b[k],r.b[k],f.b[k],g.b[k])
    t.point.v[k]=pair(l.v[k],r.v[k],f.v[k],g.v[k])
  }
  for(let k=0;k<3*size;k++)t.J[k]=pair(l.J[k],r.J[k],f.J[k],g.J[k])
}
function posture(b,s,pitch,roll=0){
  const {q,v}=b
  const {tilt}=s.task
  tilt[0]=pd(pitch-q[5],v[5],12)
  tilt[1]=pd(-q[3],v[3],9)
  tilt[2]=pd(roll-q[4],v[4],13)
}

export function neutral(b,pitch,knee=relaxed){
  const {q,fit}=b
  q[5]=pitch
  for(const i of sides){
    q[i+2]=pitch+.49*knee;q[i+3]=knee;q[i+4]=-.51*knee
    q[i+7]=-.14
  }
  q[1]=fit.sides[0].sole+fit.sides[0].femur*Math.cos(.49*knee)+fit.sides[0].shin*Math.cos(.51*knee)
}
// Rate limit the agent's height request, not the physical hip. The only
// path back into the body is through activate() → bounded motor commands.
// No duration, support-motion hint, reference joint trajectory or position servo.
function voluntary(b,s,h){
  const {goal}=s
  if(!goal)return
  const {intent}=s,leg=b.fit.leg
  const speed=6
  const ref=clamp(goal.drop/leg,0,.22)
  intent.rate+=h*pd(ref-intent.depth,intent.rate,speed,2)
  intent.depth+=h*intent.rate
  // The height loss sets a leverage scale. Penalise more trunk
  // extension as the shin takes up most of the dorsiflexion margin.
  const current=.5*(b.q[9]+b.q[17]);const crouch=current-(intent.stanceFlexion??=(s.steps?current:relaxed))
  const lean=clamp(.42*crouch,0,.76)
  return {height:intent.depth*leg,velocity:intent.rate*leg,lean}
}
function reachAcceleration(b,i,s){
  const limb=b.legs[i],j=limb.arm.id
  let target=-.14
  if(s.goal){
    const pelvis=b.q[2]-s.centerZ
    const ref=s.intent.pivot??={pelvis,pitch:b.q[5]}
    const length=.5*(limb.t.upper+limb.t.lower)
    target+=b.q[5]-ref.pitch+Math.atan2(ref.pelvis-pelvis,length)
  }
  return pd(target-b.q[j],b.v[j],12)
}

function still(b,s,h){
  const action=voluntary(b,s,h)
  const {com:c,velocity:v,q,fit,total}=b
  const {task,g}=s
  const {feet}=task
  const toe=fit.sides[0].toe
  const x=s.centerX,z=s.centerZ
  const aim=.047,pitch=0
  const mean=(feet[0].pitch+feet[1].pitch)*.5
  const margin=(c[2]-z-.047)
  const correction=action&&s.steps?-Math.atan2(margin+Math.sqrt(c[1]/gravity)*v[2],b.markers.shoulders.p[1]-q[1]):1.5*margin
  const desiredTilt=g.tilt+correction+(action?.lean??0)
  posture(b,s,desiredTilt)
  const ax=pd(x-c[0],v[0],3,1.57)
  const az=pd(z+aim-c[2],v[2],3,2.45)
  // Leaning to load the forefoot shortens the effective vertical leg.
  // Include the measured shortening rate in the vertical force reflex
  // instead of keeping the knees bent throughout the lift.
  let travel=0,shortening=0
  for(const l of b.legs){
    const d=l.hip.p[2]-l.ankle.p[2]
    travel+=.25*d*d/fit.leg
    shortening+=.5*d*(l.hip.v[2]-l.ankle.v[2])/fit.leg
  }
  const height=.5*(b.legs[0].ankle.p[1]+b.legs[1].ankle.p[1])+fit.leg-.10*relaxed**2-1.13*travel-(action?.height??0)
  const rate=toe*clamp(5*(pitch-mean),-.65,.65)
  const ay=pd(height-q[1],v[1]-rate+shortening+(action?.velocity??0),21,1.65)
  task.load=total*clamp(gravity+ay,2,20)
  task.fx=total*ax;task.fz=total*az
  const cop=c[0]-c[1]*ax/gravity
  const left=b.legs[0].ankle.p[0],right=b.legs[1].ankle.p[0]
  const share=clamp((cop-right)/(left-right),.13,.87)
  for(let i=0;i<2;i++){
    const foot=feet[i],leg=b.legs[i]
    foot.share=i?1-share:share
    pivot(foot,leg,.5)
    foot.p.set(foot.point.p)
    foot.p[2]+=.010
    foot.width=.030;foot.depth=.094;foot.yaw=.038
    foot.acc.fill(0)
    foot.forefoot=false
    foot.toe=-pd(pitch-foot.pitch,leg.foot.w[0],10.5)-12*leg.toe.w[0]
    foot.arm=reachAcceleration(b,i,s)
    orientFoot(leg,foot,pd(pitch-foot.pitch,leg.foot.w[0],10.5))
  }
}

const smooth=u=>{u=clamp(u,0,1);return u*u*(3-2*u)}

// A single protective step from a planted stance. The moving leg
// has to unload, lift and actually touch down before we change support.
// If this is not enough the trial can fall; never reseat the foot.
function recover(b,s,h){
  const {com:c,velocity:v,q,fit}=b
  const {task}=s,{feet}=task
  const scale=fit.leg/.81
  const x=c[0]-s.centerX,z=c[2]-s.centerZ
  const horizon=Math.sqrt(c[1]/gravity)
  const X=x+v[0]*horizon,Z=z+v[2]*horizon
  if(!s.recovery&&!s.steps){
    const lateral=Math.abs(X)>fit.halfHip+.024*scale
    const onward=Z>(s.foreEdge??fit.sides[0].distal-.017*scale),back=Z<-.016*scale
    if(!lateral&&!onward&&!back)return
    const i=lateral?(X>0?0:1):X>(s.stancePreference??0)?1:0
    // Absorb the recovery step with the larger margin used for impact.
    task.knee={ahead:.058,limit:.30,brake:.34,weight:.18}
    s.recovery={i,age:0,off:false,lateral,front:onward}
    s.stage='idle'
  }
  const r=s.recovery
  const l=b.legs
  const px=c[0]-c[1]*task.fx/b.total/gravity,pz=c[2]-c[1]*task.fz/b.total/gravity-.047
  const a=l[0].ankle.p,d=l[1].ankle.p
  const dx=a[0]-d[0],dz=a[2]-d[2]
  if(!r){
    // After touchdown the two ankles need not be level in Z.
    const share=clamp(((px-d[0])*dx+(pz-d[2])*dz)/Math.max(.001,dx*dx+dz*dz),.02,.98)
    feet[0].share=share;feet[1].share=1-share
    const reach=j=>(j.hip.p[0]-j.ankle.p[0])**2+(j.hip.p[2]-j.ankle.p[2])**2
    const unloaded=fit.leg+fit.sides[0].sole-.025-.38*Math.max(reach(l[0]),reach(l[1]))/fit.leg; const aim=s.goal?(s.intent.level??=q[1]):unloaded
    task.load=b.total*clamp(gravity+pd(aim-q[1]-s.intent.depth*fit.leg,b.v[1]+s.intent.rate*fit.leg,17,1.7),3,20)
    for(const t of feet)if(t.normal<45)t.acc[1]=pd(-Math.max(t.point.p[1],0),t.point.v[1],14)
    return
  }
  const {i,lateral}=r,leg=l[i],f=feet[i],anchor=l[1-i],base=feet[1-i]
  const sign=i?-1:1
  const t=r.age,release=.030,step=.170
  r.age+=h
  const weight=1-smooth(t/release)
  f.share=.5*weight;base.share=1-f.share
  task.fx=-b.total*4*v[0]
  task.fz=-b.total*4*v[2]
  if(base.pitch>.035){
    pivot(base,anchor,1);base.p.set(base.point.p)
    base.forefoot=true;base.depth=.02;base.p[2]+=.016
    orientFoot(anchor,base,pd(-base.pitch,anchor.foot.w[0],13))
  }
  const gap=(anchor.hip.p[0]-anchor.ankle.p[0])**2+(anchor.hip.p[2]-anchor.ankle.p[2])**2
  const y=fit.leg+fit.sides[0].sole+Math.max(0,anchor.ankle.p[1]-fit.sides[0].sole)*.5-.021-.6*gap/fit.leg
  task.load=b.total*clamp(gravity+pd(y-q[1],b.v[1],20),4,20)
  if(t<release)return
  if(f.normal<10)r.off=true
  const part=clamp((t-release)/step,0,1),w=1-part
  if(r.off&&part>.55&&(s.adjust?.touch ? s.adjust.touch(r) : f.normal>24)){
    s.centerX=.5*(a[0]+d[0]);s.centerZ=.5*(a[2]+d[2])
    // A new stance restarts the step strategy, not the recorded landing count.
    s.steps++;s.landings++
    s.recovery=null;return
  }
  pivot(f,leg,.5)
  f.forefoot=false
  const {p,v:u}=f.point
  const time=step*w,reach=Math.max(.074,time)
  const rx=c[0]+(time+.50)*v[0]+sign*.010
  const rz=c[2]+(time+.50)*v[2]+(r.front?1:-1)*.010
  const tx=lateral?anchor.ankle.p[0]+sign*clamp(sign*(rx-anchor.ankle.p[0]),.20,.55):s.centerX+sign*(fit.halfHip+.05)
  const tz=lateral?c[2]+(time+.30)*v[2]:s.centerZ+clamp(rz-s.centerZ,-.42,.52)
  const height=.038
  f.acc[0]=clamp((6*(tx-p[0])/reach-4*u[0])/reach,-42,42)
  f.acc[2]=clamp((6*(tz-p[2])/reach-4*u[2])/reach,-44,44)
  const rise=4*part*w*height
  f.acc[1]=clamp(-8*height/step**2+pd(rise-p[1],u[1]-clamp(4*(w-part)*height/step,-.46,1),31),-36,36)
  if(part>.48)f.acc[1]=Math.max(f.acc[1],clamp((-Math.sqrt(.12**2+22*Math.max(0,p[1]))-u[1])*90,-32,38))
  orientFoot(leg,f,pd(-f.pitch,leg.foot.w[0],21))
  f.toe=pd(-q[leg.toe.id],b.v[leg.toe.id],19)
}

// Transport the reference point using only pads loaded at both instants.
// The ankle is not a ground marker: its horizontal position changes under
// foot rotation. Do not reset the stance when the pressure shifts.
function followSupport(b,s){
  // Track the same point even if the collision query reorders its output.
  const history=s.contacts??=b.padSlots.map(()=>({x:0,z:0,F:0}))
  let w=0,dx=0,dz=0
  for(let i=0;i<b.padSlots.length;i++){
    const {p,force}=b.padSlots[i],prev=history[i]
    const shared=Math.min(force[1],prev.F)
    w+=shared
    dx+=shared*(p[0]-prev.x)
    dz+=shared*(p[2]-prev.z)
    prev.x=p[0];prev.z=p[2];prev.F=force[1]
  }
  if(w>0){s.centerX+=dx/w;s.centerZ+=dz/w}
}

export function reflex(b,s,h){
  if(s.adjust)followSupport(b,s)
  for(let i=0;i<2;i++)orient(b.legs[i],s.task.feet[i])
  // The initial tonic command precedes the support tracker.
  if(!s.adjust){still(b,s,h);recover(b,s,h)}
  else {
    const goal=s.goal
    s.adjust.before(b,s,h)
    still(b,s,h)
    const active=s.recovery
    if(!s.noStep)recover(b,s,h)
    s.adjust.after(b,s,h,active)
    s.goal=goal
  }
  return activate(s.n,s.task,h)
}
