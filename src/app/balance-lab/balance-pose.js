// The autonomous solver owns the root. This adapter only converts its
// articulated state to the local channels of a particular fitted rig.
import {Vector3,Quaternion,Euler} from 'three'
import {createPoser} from '../../posing/index.js'
import {applyLowerLeg,finishKnees} from '../../extremities/lower-leg.js'
import {balanceTransforms} from './balance-transforms.js'
import {bindSoles} from './balance-sole.js'
import {normals} from '../../math/mesh.js'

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
  const digits=Object.fromEntries(['left','right'].map(side=>[side,
    {...settings.digits?.[side],legKinetics:0}]))
  const finishSoles=bindSoles(rest.positions)
  const shading=new Float32Array(rest.positions.length)
  return function sample(state){
    transform(state).toArray(channels)
    const frame=pose(rest,'a',{channels,clearance:false,ground:false,
      correctives:settings.correctives,detail:settings.custom?settings.detail:null})
    applyLowerLeg(body,rest,frame,digits,state.loads)
    finishKnees(body,rest,frame,digits)
    finishSoles(frame.positions,state.task.feet)
    // Replacing just the posed positions would leave the neutral A-pose
    // normals under the Studio skin and in the pressure reconstruction.
    frame.normals=normals(frame.positions,body.triangles,shading)
    return frame
  }
}
