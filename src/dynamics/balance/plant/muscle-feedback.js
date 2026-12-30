import {size,sides,vector} from './muscle-body.js'
import {factor,solve} from './muscle-plant.js'
import {clamp} from '../../../math/mesh.js'
import {recruit,recruitment,estimate} from './muscle-recruit.js'

// Short-horizon force predictor. Inputs are local accelerometer goals,
// desired support and measured state. Decision variables are the 16
// independent muscle moments and FIVE corrections to an estimated wrench
// (shear, shift in pressure and yaw). None of these enter the plant. The
// physical contact solve knows only the resulting neural excitations.
const n=21
const ids=[6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21]
const dot=(a,b)=>{
  let s=0
  for(let i=0;i<size;i++)s+=a[i]*b[i]
  return s
}
export function nerve(b){
  const system={b,A:vector(size*size),G:vector(n*n),solution:vector(n),
    probe:vector(size),linear:vector(n),rhs:vector(size),request:vector(size),
    columns:Array.from({length:5},()=>vector(size)),limits:vector(5),dual:vector(n*5),fixed:[],
    error:vector(size),...recruitment(b)}
  return system
}

// B = sensor * inverse(inertia). A response to forces, not a kinematic
// inverse: no angles, root coordinates or velocity increments are emitted.
function observe(s,goal,weight){
  const {A,G,solution:y,probe,linear:r,columns,rhs}=s
  solve(A,probe)
  const target=(goal-dot(probe,rhs))*weight
  for(let k=0;k<16;k++)r[k]=probe[ids[k]]*weight
  for(let k=0;k<5;k++)r[k+16]=dot(probe,columns[k])*weight
  for(let i=0;i<n;i++){
    const a=r[i]
    y[i]+=a*target
    for(let j=0;j<=i;j++)G[i*n+j]+=a*r[j]
  }
}
function turn(s,frame,goal,weights){
  for(let i=0;i<3;i++){
    s.probe.fill(0)
    for(const j of frame.path)s.probe[j.id]=j.n[i]
    observe(s,goal[i]-frame.a[i],weights[i])
  }
}
function begin(s,task){
  const {b,A,rhs,columns:W,G,solution:y,limits}=s
  A.set(b.M);factor(A)
  G.fill(0);y.fill(0);limits.fill(0)
  for(const w of W)w.fill(0)
  for(let i=0;i<size;i++)rhs[i]=b.rhs[i]+b.passive[i]+s.support[i]
  const {load,fx,fz}=task
  for(let i=0;i<2;i++){
    const t=task.feet[i],leg=b.legs[i],a=t.share
    if(!a)continue
    const {p}=t
    W[0][0]+=a;W[1][2]+=a;rhs[1]+=a*load
    for(const j of leg.foot.path){
      const {id,n}=j,x=p[0]-j.p[0],z=p[2]-j.p[2],h=-j.p[1]
      W[0][id]+=a*(n[1]*z-n[2]*h)
      W[1][id]+=a*(n[0]*h-n[1]*x)
      rhs[id]+=a*load*(n[2]*x-n[0]*z)
      if(t.basis){
        const {cs,sn}=t.basis
        W[2][id]+=a*(cs*n[0]-sn*n[2])
        W[3][id]+=a*n[1]
        W[4][id]+=a*(sn*n[0]+cs*n[2])
      }else for(let k=0;k<3;k++)W[2+k][id]+=a*n[k]
    }
    if(t.forefoot){
      W[2][leg.toe.id]+=a
      rhs[leg.toe.id]-=(p[2]-leg.toe.p[2])*a*load
    }
    limits[2]+=t.depth*a*load
    limits[3]+=t.yaw*a*load
    limits[4]+=t.width*a*load
  }
  for(let i=0;i<size;i++)rhs[i]+=W[0][i]*fx+W[1][i]*fz
  limits[0]=limits[1]=b.friction*load
}

function bound(s,task){
  const {G,solution:y,limits,dual,fixed}=s
  // Clamp an infeasible pressure moment and re-solve for shear/muscles
  // in its nullspace. Rank-one updates keep the factorization reusable.
  fixed.length=0
  for(let pass=0;pass<5;pass++){
    let idx=-1,excess=1e-7,delta=0
    for(let i=0;i<5;i++){
      if(fixed.includes(i))continue
      const w=y[16+i]+(i===0?task.fx:i===1?task.fz:0)
      const r=clamp(w,-limits[i],limits[i])-w
      if(Math.abs(r)>excess){idx=i;delta=r;excess=Math.abs(r)}
    }
    if(idx<0)return
    const offset=idx*n
    dual.fill(0,offset,offset+n)
    dual[offset+16+idx]=1
    solve(G,dual,n,offset)
    for(const i of fixed){
      const u=dual[offset+16+i]
      for(let j=0;j<n;j++)dual[offset+j]-=u*dual[n*i+j]
    }
    const scale=1/dual[offset+16+idx]
    for(let j=0;j<n;j++){
      dual[offset+j]*=scale
      y[j]+=dual[offset+j]*delta
    }
    fixed.push(idx)
  }
}

function predict(s,task){
  const {b,G,solution:y,probe,request}=s
  begin(s,task)
  turn(s,b.trunk,task.tilt,task.weights)
  for(let i=0;i<2;i++){
    const t=task.feet[i],leg=b.legs[i]
    const {point,J}=t
    for(let k=0;k<3;k++){
      for(let j=0;j<size;j++)probe[j]=J[size*k+j]
      observe(s,t.acc[k]-point.b[k],t.weight)
    }
    turn(s,leg.foot,t.turn,t.weights)
    probe.fill(0);probe[sides[i]+6]=1
    observe(s,t.toe,.04)
    probe.fill(0);probe[sides[i]+7]=1
    observe(s,t.arm,.105)
    // Predict extension risk and request flexor braking only as needed.
    const k=sides[i]+3,{knee}=task
    const reserve=b.q[k]+knee.ahead*b.v[k]<knee.limit
    const brake=360*(knee.brake-b.q[k])-32*b.v[k]
    probe.fill(0);probe[k]=1
    observe(s,reserve?clamp(brake,0,225):0,reserve?knee.weight:.011)
  }
  // Residual cost for effort resolves near-straight knees without
  // sending an unbounded command through an almost singular lever.
  for(let k=0;k<n;k++){
    const d=k<16?.0014:k<18?.006:k===19?.015:.0009
    G[k*n+k]+=d*d
  }
  factor(G,n);solve(G,y,n)
  if(task.load)bound(s,task)
  for(let k=0;k<16;k++)request[ids[k]]=y[k]
}

export function activate(s,task,h){
  estimate(s,h)
  predict(s,task)
  recruit(s,h)
  return s.u
}
