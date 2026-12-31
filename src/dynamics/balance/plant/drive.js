import {clamp} from '../../../math/mesh.js'
import {vector} from './muscle-body.js'
import {createPlant,sense,propagate} from './muscle-plant.js'
import {stanceBrain,neutral,reflex} from './muscle-control.js'

// Forward, muscle-driven preview. One instance owns its mutable buffers;
// copy a time sample before advancing if history is needed.

const balanceStep=1/120

// Forward kinematics only. Nothing below this boundary feeds the controller.
// Share joint positions with the plant rather than solving a second skeleton.
function bindFrame(b){
  const legs=b.legs.map(l=>({
    knee:l.knee.p,ankle:l.ankle.p,ball:l.toe.p,
    upper:l.hip.axes,lower:l.knee.axes,foot:l.foot.axes,toes:l.toe.axes
  }))
  const arms=b.legs.map(l=>({shoulder:l.arm.p,elbow:l.elbow.p,hand:l.wrist.p}))
  const figure={hip:b.base.p,head:b.markers.head.p,legs,arms,axes:b.trunk.axes}
  const feet=b.legs.map(()=>({force:vector()}))
  return {body:b,figure,task:{feet:[{},{}]},support:{feet,force:vector(),cop:vector()}}
}

function readout(s){
  for(let i=0;i<2;i++){
    const l=s.body.legs[i],foot=s.task.feet[i]
    foot.pitch=Math.atan2(-l.foot.axes[2][1],l.foot.axes[1][1])
    foot.lift=Infinity
    for(const p of l.pads)foot.lift=Math.min(foot.lift,Math.max(0,p.p[1]))
  }
  s.steps=s.brain.landings
  return s
}

export function startBalance(fit,{mass,friction,substeps}){
  if(![mass,friction,substeps].every(Number.isFinite))throw RangeError('Invalid balance settings')
  mass=clamp(mass,35,140)
  friction=clamp(friction,0,1.5)
  substeps=clamp(Math.round(substeps),2,8)
  const dt=balanceStep/substeps
  const body=createPlant(fit,mass,friction)
  const brain=stanceBrain(body)
  neutral(body,brain.g.tilt)
  sense(body)
  // Initialise tonic activity once. Later only the activation ODE changes it.
  const first=reflex(body,brain,dt)
  for(const m of body.muscles)m.activity=first[m.index]=brain.n.goal[m.index]
  return readout({...bindFrame(body),brain,substeps,dt,commandHz:240,count:0,time:0})
}

// Controllers can add feedback to this clocked reflex. Without one,
// hold the previous excitation between consecutive command samples.
function motor(s,k){
  if(s.operator)return s.operator(k)
  const {body:b,brain,commandHz}=s
  const every=120*s.substeps/commandHz
  if(!Number.isInteger(every)||every<1)throw Error('noninteger motor step')
  if(k%every===0&&(s.count||k))return reflex(b,brain,1/commandHz)
  return brain.n.u
}

export function balanceTick(s){
  if(s.failed)return s
  const {body:b,brain,support,dt,substeps}=s
  const {force,cop,feet}=support
  force.fill(0);cop.fill(0)
  for(const foot of feet)foot.force.fill(0)
  for(let k=0;k<substeps;k++){
    propagate(b,motor(s,k),dt)
    b.meter?.(b,dt)
    brain.adjust.sample(b,dt)
    // Report the mean reaction over the entire display tick. A sample
    // at only the final instant would miss short touchdown impulses.
    for(let i=0;i<2;i++)for(const pad of b.legs[i].pads){
      const load=pad.force[1]/substeps
      for(let j=0;j<3;j++){
        const f=pad.force[j]/substeps
        force[j]+=f;feet[i].force[j]+=f
        cop[j]+=load*pad.location[j]
      }
    }
  }
  if(force[1])for(let k=0;k<3;k++)cop[k]/=force[1]
  s.time=++s.count*balanceStep
  const {q}=b
  if(!(q[1]>b.fit.leg*.58))s.failed='height'
  else if(Math.abs(q[4])>.88||Math.abs(q[5])>1||Math.abs(q[3])>1.35)s.failed='tilt'
  return readout(s)
}
