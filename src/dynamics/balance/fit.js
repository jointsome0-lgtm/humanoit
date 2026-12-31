import {bindBody,sub} from '../body-momentum.js'
import {clamp} from '../../math/mesh.js'

const norm=a=>Math.hypot(a[0],a[1],a[2])
const offset=(p,v,s)=>[p[0]+v[0]*s,p[1]+v[1]*s,p[2]+v[2]*s]
const diff=(p,q)=>[p[0]-q[0],p[1]-q[1],p[2]-q[2]]

export function balanceFit(body,rest){
  const sample=bindBody(body,rest)?.(rest.joints)
  if(!sample)throw Error('Balance needs a complete fitted skeleton.')
  const at=name=>{
    const k=3*body.jointNames.indexOf(name)
    return Array.from(rest.joints.slice(k,k+3))
  }
  const distance=(a,b)=>norm(sub(a,b))
  const shoulder=offset(sample.hip,sample.up,distance(sample.hip,sample.links[0].p)*2)
  const spineBase=body.jointNames.includes('spine_01')?at('spine_01'):sample.hip
  // The low lumbar joint is carried by the pelvis. The neck does not
  // lie on the line through the two shoulder joints on a fitted rig.
  const local=p=>[sample.left,sample.up,sample.front].map(a=>a.reduce((s,x,i)=>s+x*p[i],0))
  const sides=['l','r'].map(s=>{
    const p=k=>at(k+'_'+s)
    const length=(a,b)=>distance(p(a),p(b))
    const foot=p('foot'),ball=p('ball')
    const toe=Math.hypot(foot[0]-ball[0],foot[2]-ball[2])
    // A raised heel still has the toe pads in front of the ball. Use
    // the fitted sole, not a support boundary at the metatarsal joint.
    const mesh=rest.positions
    let tip=0
    for(let k=0;k<mesh?.length;k+=3){
      if(mesh[k]*foot[0]<=0||mesh[k+1]>.15*toe)continue
      const x=mesh[k]-foot[0],z=mesh[k+2]-foot[2]
      tip=Math.max(tip,(x*(ball[0]-foot[0])+z*(ball[2]-foot[2]))/toe)
    }
    const distal=tip?clamp(.95*tip,1.06*toe,1.55*toe):1.42*toe
    return {femur:length('thigh','calf'),shin:length('calf','foot'),
      upper:length('upperarm','lowerarm'),lower:length('lowerarm','hand'),hand:length('hand','middle_01'),
      toe,distal,sole:foot[1],base:ball[1],heel:toe*.34,width:toe*.285}
  })
  const leg=Math.min(...sides.map(t=>t.femur+t.shin))
  if(!(leg>.2&&sides.every(t=>t.toe>.02&&t.sole>t.base&&t.base>=-.01)))throw Error('Unusable foot landmarks.')
  return {sides,leg,halfHip:distance(at('thigh_l'),at('thigh_r'))*.5,
    shoulder:sample.width*.5,radius:sample.radius,base:diff(spineBase,sample.hip),
    spine:local(diff(shoulder,spineBase)),neck:local(diff(at('neck_01'),shoulder)),
    head:diff(at('head'),at('neck_01')),
    links:sample.links.map(({fraction,r})=>({fraction,r}))}
}
