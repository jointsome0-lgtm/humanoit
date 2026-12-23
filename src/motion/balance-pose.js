// The autonomous solver owns the root. This adapter only converts its
// articulated state to the local channels of a particular fitted rig.
import {Vector3,Quaternion,Euler} from 'three'
import {createPoser} from '../posing/index.js'
import {applyLowerLeg,finishKnees} from '../extremities/lower-leg.js'
import {balanceTransforms} from './balance-transforms.js'
import {bindSoles} from './balance-sole.js'

export function balancePose(body,model,settings){
  const {rest}=model
  const pose=createPoser({...body,...model.skin,poseSkin:null})
  const joint=Object.fromEntries(body.jointNames.map((id,i)=>[id,i]))
  const at=name=>new Vector3().fromArray(rest.joints,3*joint[name])
  const bind=name=>new Quaternion().fromArray(rest.rotations,4*joint[name]).normalize()
  const channels=new Float64Array(body.jointNames.length*9)
  const euler=new Euler(0,0,0,'ZYX')
  function store(name,parent,world){
    const b=bind(name)
    const q=b.clone().conjugate().multiply(parent.clone().conjugate()).multiply(world).multiply(b)
    euler.setFromQuaternion(q,'ZYX')
    const k=joint[name]*9
    channels[k+3]=euler.x;channels[k+4]=euler.y;channels[k+5]=euler.z
  }
  const transform=balanceTransforms(at,bind,store)
  const digits=settings.digits??{}
  const finishSoles=bindSoles(rest.positions)
  return function sample(state){
    transform(state).toArray(channels)
    const frame=pose(rest,'a',{channels,clearance:false,ground:false,
      correctives:settings.correctives,detail:settings.custom?settings.detail:null})
    const forces=state.support?.feet.map(foot=>foot.force[1]/(state.body.mass*4.905))
    const motion={muscleDrive:(i,drive)=>fibreDrive(drive,state.motors[i].fibres)}
    applyLowerLeg(body,rest,frame,digits,forces,undefined,motion)
    finishKnees(body,rest,frame,digits)
    finishSoles(frame.positions,state.task.feet)
    return frame
  }
}

// Only the display uses these bounded blends. Do not drive the forward
// motors with new torque estimates inferred from an already solved pose.
const unit=x=>Math.max(0,Math.min(1,x))
export function fibreDrive(pose,fibres){
  const [inner,outer,deep,front]=fibres
  // Balance supplies muscle activity but no transverse inertia history.
  const drive={out:0,front:0,...pose}
  function effort(f,cue,range){
    const tension=unit(f.strain/.02),active=Math.sqrt(f.activation)
    const contraction=unit((1-f.ratio)/range)
    return .16*cue+.84*unit(contraction*(.42+.35*tension+.23*active)+.26*active+.08*tension)
  }
  drive.medial=effort(inner,pose.gastro,.36)
  drive.lateralHead=effort(outer,pose.gastro,.36)
  drive.gastro=.5*(drive.medial+drive.lateralHead)
  drive.soleus=effort(deep,pose.soleus,.32)
  drive.tibialis=unit(front.activation/.48)
  drive.anterior=.22*pose.anterior+.78*drive.tibialis
  drive.lateral=.5*(pose.lateral+drive.lateralHead)
  drive.achilles=Math.tanh((inner.strain+outer.strain+deep.strain)/.05)
  return drive
}
