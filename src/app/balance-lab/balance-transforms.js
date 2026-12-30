import {Vector3,Quaternion,Matrix4} from 'three'

const vector=p=>new Vector3().fromArray(p)
const xAxis=new Vector3(1,0,0),yAxis=new Vector3(0,1,0)
const frame=axes=>basis(vector(axes[0]),vector(axes[1]))
const rotation=(axis,q)=>new Quaternion().setFromAxisAngle(axis,q)
function basis(v,guide){
  const x=v.clone().normalize(),z=new Vector3().crossVectors(x,guide).normalize()
  return new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(x,new Vector3().crossVectors(z,x),z))
}

// World rotation deltas for the major segments. Independent of the mesh,
// skin weights and corrective system. The reference is read only at bind.
export function balanceTransforms(at,bind,store){
  const mid=name=>at(name+'_l').lerp(at(name+'_r'),.5)
  const pelvis=at('pelvis'),base=mid('thigh').sub(pelvis)
  const trunk=basis(xAxis,mid('upperarm').sub(mid('thigh'))).conjugate()
  const chains=['_l','_r'].map((suffix,i)=>{
    const name=id=>id+suffix
    const point=id=>at(name(id))
    const segment=(a,b)=>point(b).sub(point(a))
    const toe=segment('foot','ball'),straight=rotation(yAxis,-Math.atan2(toe.x,toe.z))
    const upper=segment('upperarm','lowerarm'),lower=segment('lowerarm','hand')
    const arm=[basis(upper,lower).conjugate(),basis(lower,upper).conjugate()]
    const bend=id=>new Vector3(0,i?1:-1,0).applyQuaternion(bind(name(id)))
    const thigh=basis(segment('thigh','calf'),bend('thigh')).conjugate()
    const shin=basis(segment('calf','foot'),bend('calf')).conjugate()
    const down=basis(new Vector3(0,-1,0),new Vector3(0,0,1))
    return (state,belt,chest)=>{
      const {figure}=state
      const a=figure.arms[i],l=figure.legs[i]
      const u=vector(a.elbow).sub(vector(a.shoulder)),v=vector(a.hand).sub(vector(a.elbow))
      const biceps=basis(u,v).multiply(arm[0]),forearm=basis(v,u).multiply(arm[1])
      store(name('upperarm'),chest,biceps)
      store(name('lowerarm'),biceps,forearm)

      // The muscle plant already supplies the full world frames,
      // including axial rotation, inversion and a separate toe hinge.
      const upper=frame(l.upper).multiply(down).multiply(thigh)
      const lower=frame(l.lower).multiply(down).multiply(shin)
      const foot=frame(l.foot).multiply(straight)
      store(name('thigh'),belt,upper)
      store(name('calf'),upper,lower)
      store(name('foot'),lower,foot)
      store(name('ball'),foot,frame(l.toes).multiply(straight))
    }
  })
  return function transform(state){
    const {figure:f}=state
    const belt=frame(f.axes)
    const chest=basis(vector(f.left),vector(f.up)).multiply(trunk)
    const neck=basis(vector(f.gaze.left),vector(f.gaze.up))
    store('pelvis',new Quaternion(),belt)
    store('spine_01',belt,chest)
    store('neck_01',chest,neck)
    for(const run of chains)run(state,belt,chest)
    return vector(f.hip).sub(pelvis).sub(base.clone().applyQuaternion(belt))
  }
}
