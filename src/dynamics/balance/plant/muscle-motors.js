import {series} from './muscle-series.js'
import {clamp} from '../../../math/mesh.js'
import {ankleUnits} from '../../ankle-mechanics.js'
import {size,sides,vector} from './muscle-body.js'

// Group actuators, not isolated fascicles. Numbers are nominal force (N),
// effective optimal length (m), and signed pulley radii (m). A two-joint
// muscle has ONE activation and force. Both moments follow from -dL/dq.
const groups=[
  ['outRot',1700,.095,0,.036],['inRot',1700,.095,0,-.036],
  ['abduct',3200,.12,1,.055],['adduct',3000,.14,1,-.053],
  ['iliopsoas',2800,.13,2,.049],['gluteus',4250,.15,2,-.060],
  ['vasti',6750,.106,3,-.043],['bicepsShort',1950,.118,3,.035],
  ['rectus',1900,.116,2,.039,3,-.038],['hamstrings',3500,.135,2,-.051,3,.037],
  ['toeFlexors',1550,.060,6,.014],['toeExtensors',620,.071,6,-.014],
  ['invert',1450,.077,5,.032],['evert',1450,.077,5,-.032],
  ['anteriorShoulder',1400,.128,7,.040],['posteriorShoulder',1400,.128,7,-.040]
]
const rest=[0,0,.31,.64,-.08,0,0,-.25]
// Neutral ranges, ligament stiffness and viscosity, and small joint drag.
// The metatarsal hinge has passive resistance, no position motor.
const limits=[
  [-.56,.56,320,5,.65],[-.58,.58,500,8,1.3],[-.75,2.15,550,9,1.4],
  [.025,2.47,3200,28,1.1],[-.62,.98,450,5,.48],[-.38,.38,165,2,.29],
  [-1.15,.38,80,.9,.17],[-1.7,2.40,110,4,.65]
]
export const riseTime=.012,releaseTime=.034
export function installMotors(body){
  const muscles=[],units=[],scale=body.fit.leg/.82
  for(let i=0;i<2;i++){
    const g=sides[i],s=i?-1:1
    const calf=ankleUnits(body.fit.sides[i].shin)
    const list=[]
    function add(name,max,l0,ix,r,iy=ix,b=0,ankle=false){
      const flip=(ix===0||ix===1||ix===5)?s:1
      const u={name,side:i,index:muscles.length,i:g+ix,j:g+iy,r:flip*r*scale,s:b*scale,
        max,l0:l0*scale,ankle,activity:0,force:0,drive:0}
      muscles.push(u);list.push(u)
    }
    for(const a of groups)add(...a)
    for(const t of calf){
      add(t.name,t.max,t.l0/scale,4,t.posterior?.048:-.033,
        t.biarticular?3:4,t.biarticular?.019:0,true)
      Object.assign(list.at(-1),{width:t.width,tendon:t.tendon,extension:0,trial:{}})
    }
    units.push(list)
  }
  Object.assign(body,{muscles,units,passive:vector(size),elastic:vector(size),damping:vector(size),
    torque:vector(size)})
}

export function muscleState(body){
  const {q,v,muscles,passive,elastic,damping}=body
  for(const start of sides)for(let k=0;k<8;k++){
    const i=start+k,[lo,hi,stiff,damp,drag]=limits[k]
    const outside=q[i]-clamp(q[i],lo,hi)
    const end=outside?stiff:0,mtp=k===6?11:0
    elastic[i]=end+mtp
    damping[i]=drag+(outside&&outside*v[i]>0?damp:0)
    passive[i]=-end*outside-mtp*q[i]-damping[i]*v[i]
  }
  for(const m of muscles){
    const {i,j,r,s,max,l0}=m
    const x=q[i]-rest[(i-6)%8],y=q[j]-rest[(j-6)%8]
    // Smoothly varying leverage; the calf wraps behind the knee.
    const curvature=m.ankle?(r>0?.26:-.09):0
    m.arm=r*(1+curvature*x)
    m.knee=s*(m.ankle?Math.cos(.60*y):1)
    const len=l0-r*x*(1+.5*curvature*x)-s*(m.ankle?Math.sin(.6*y)/.6:y)
    const lengthening=-(m.arm*v[i]+m.knee*v[j])
    const ratio=len/l0,z=(ratio-1)/.70,e=Math.max(0,ratio-1.16)
    const fl=1/((1+z*z)*(1+z*z))
    const speed=lengthening/(11*l0)
    const den=speed<0?1-2.0*speed:1+6*speed
    const fv=speed<=-1?0:speed<0?(1+speed)/den:1+3*speed/den
    m.length=len;m.rate=lengthening
    if(m.ankle){
      m.projection=len-l0+Math.sqrt((1.09*l0)**2-m.width**2)
      m.length=m.tendon+m.projection
      m.fibre=Math.sqrt(Math.max(0,m.projection-m.extension)**2+m.width**2)
    }
    m.gain=max*fl*fv
    m.drag=speed<=-1?0:3*max*fl/(den*den*11*l0)
    m.tension=max*.38*e*e
    if(m.ankle)continue
    passive[i]+=m.tension*m.arm;passive[j]+=m.tension*m.knee
  }
}

// Excitation is the sole active input. Activation changes exactly once
// even if a tendon goes slack and the impulse solve needs another pass.
export function actuate(body,excitation,dt){
  const up=-Math.expm1(-dt/riseTime),down=-Math.expm1(-dt/releaseTime)
  for(const m of body.muscles){
    const u=excitation[m.index]
    m.activity+=(u-m.activity)*(u>m.activity?up:down)
    if(m.ankle){
      series(m,dt,m.activity,m.rate,m.trial)
      m.pull=m.trial.force;m.slope=m.trial.damping
    }else{
      m.pull=m.gain*m.activity;m.slope=m.drag*m.activity
    }
  }
}

export function assemble(body,dt,A){
  const {muscles,damping,elastic,torque}=body
  for(let k=6;k<size;k++)A[k*size+k]+=dt*(damping[k]+dt*elastic[k])
  torque.fill(0)
  for(const {i,j,arm:r,knee:s,pull,slope} of muscles){
    torque[i]+=pull*r;torque[j]+=pull*s
    const h=dt*slope
    A[i*size+i]+=h*r*r
    if(s){
      A[i*size+j]+=h*r*s;A[j*size+i]+=h*r*s;A[j*size+j]+=h*s*s
    }
  }
}

// End-point forces, including the implicit velocity response. If a
// linearised actuator would push instead of pull, drop that contribution
// and re-solve. Every retry deactivates at least one additional slope.
export function settle({muscles,v,torque},dt){
  let accepted=true
  for(const m of muscles){
    const rate=-m.arm*v[m.i]-m.knee*v[m.j]
    const force=m.pull+m.slope*(rate-m.rate)
    if(force<0){
      m.pull=m.slope=0
      accepted=false
    }
    m.drive=force
    m.force=m.ankle?force:force+m.tension
    m.watts=-force*rate
  }
  if(!accepted)return false
  torque.fill(0)
  for(const m of muscles){
    if(m.ankle){
      const change=-m.arm*v[m.i]-m.knee*v[m.j]-m.rate
      m.extension=m.drive>0?Math.max(0,m.trial.e+dt*m.trial.derivative*change):0
    }
    torque[m.i]+=m.drive*m.arm
    torque[m.j]+=m.drive*m.knee
  }
  return true
}
