import {sampleLoads} from '../impact.js'
import {solvePads} from '../contact/pad.js'
import {articulatedBody,evaluate,size,vector,applyWrench,shapeMomentum,rootRates} from './muscle-body.js'
import {installMotors,muscleState,actuate,assemble,settle} from './muscle-motors.js'

// In-place Cholesky, reciprocals on the diagonal. One factorization for
// inertia, passive joint damping and all contact response columns.
export function factor(A,n=size){
  for(let i=0;i<n;i++){
    const row=i*n
    for(let j=0;j<=i;j++){
      const col=j*n
      let d=A[row+j]
      for(let k=0;k<j;k++)d-=A[row+k]*A[col+k]
      A[row+j]=i===j?1/Math.sqrt(d):d*A[col+j]
    }
  }
}
export function solve(A,v,n=size,offset=0){
  for(let i=0;i<n;i++){
    const row=i*n
    let x=v[offset+i]
    for(let k=0;k<i;k++)x-=A[row+k]*v[offset+k]
    v[offset+i]=x*A[row+i]
  }
  for(let i=n-1;i>=0;i--){
    let x=v[offset+i]
    for(let k=i+1;k<n;k++)x-=A[k*n+i]*v[offset+k]
    v[offset+i]=x*A[i*n+i]
  }
}
export function createPlant(fit,mass,friction){
  const b=articulatedBody(fit,mass)
  installMotors(b)
  const padSlots=[]
  for(const l of b.legs)for(const p of l.pads){
    padSlots.push(Object.assign(p,{touching:false,K:vector(3*size),lambda:vector(),location:vector()}))
  }
  return Object.assign(b,{padSlots,active:[],friction,ground:0,
    balance:vector(9),before:vector(size),A:vector(size*size),dv:vector(size),freeMatrix:vector(size*size),time:0,work:0})
}
function sample(b){
  evaluate(b)
  muscleState(b)
}

// Initialise the momentum state from q and v once.
export function sense(b){
  sample(b)
  b.balance.set(b.com);b.balance.set(b.velocity,3);b.balance.set(b.H,6)
}

// Integrate the free base in momentum coordinates. In particular there
// is no source of angular momentum from changing the shape in flight.
// The only samples on this side of the boundary are actual pad impulses
// (not the support forecast), actual applied loads, gravity and the incoming state.
function momentum(b,h,loads){
  const impulses=loads.length?[...b.active,...loads]:b.active
  const {balance:t,total}=b
  let x=0,y=0,z=0
  for(const r of impulses){
    const {lambda:L}=r
    x+=L[0];y+=L[1];z+=L[2]
  }
  const dx=x/total,dy=y/total-9.81*h,dz=z/total
  const u=t[0]+h*(t[3]/2+dx/6),v=t[1]+h*(t[4]/2+dy/6),w=t[2]+h*(t[5]/2+dz/6)
  t[0]+=h*(t[3]+dx/2);t[1]+=h*(t[4]+dy/2);t[2]+=h*(t[5]+dz/2)
  t[3]+=dx;t[4]+=dy;t[5]+=dz
  for(const r of impulses){
    const {lambda:L,location:p}=r
    t[6]+=(p[1]-v)*L[2]-(p[2]-w)*L[1]
    t[7]+=(p[2]-w)*L[0]-(p[0]-u)*L[2]
    t[8]+=(p[0]-u)*L[1]-(p[1]-v)*L[0]
  }
}

// H = I_locked · omega + H_shape. This is not feedback: there is no
// provisional pelvis velocity to correct, just a 3x3 inertia solve.
function freeBase(b){
  const {balance:t,A,dv}=b
  shapeMomentum(b,A,dv)
  for(let i=0;i<3;i++)dv[i]=t[i+6]-dv[i]
  factor(A,3);solve(A,dv,3)
  rootRates(b,dv)
}

function checkExcitation(b,u){
  if(u?.length!==b.muscles.length)throw RangeError('Invalid excitation count')
  for(let i=0;i<u.length;i++){
    if(!Number.isFinite(u[i])||u[i]<0||u[i]>1)throw RangeError('Invalid muscle excitation')
  }
}

// Free evolution. No controller or plans, including during contact.
// Call sense after initialising q, v; all subsequent steps refresh it.
export function propagate(b,u,dt){
  const {A,q,v,M,rhs,torque,passive,dv}=b
  checkExcitation(b,u)
  if(!Number.isFinite(dt)||!(dt>0&&dt<=1/60))throw RangeError('Invalid simulation interval')
  const loads=sampleLoads(b,dt)
  b.before.set(v)
  actuate(b,u,dt)
  const Q=loads.length?vector(size):null
  for(const {frame,location,force} of loads)applyWrench(frame,location,force,Q)
  do{
    A.set(M)
    assemble(b,dt,A)
    for(let i=0;i<size;i++)dv[i]=dt*((Q?rhs[i]+Q[i]:rhs[i])+passive[i]+torque[i]-dt*b.elastic[i]*b.before[i])
    b.freeMatrix.set(A)
    factor(A);solve(A,dv)
    for(let i=0;i<size;i++)v[i]=b.before[i]+dv[i]
    solvePads(b,dt,factor,solve)
  }while(!settle(b,dt))
  momentum(b,dt,loads)
  for(let i=3;i<size;i++){
    q[i]+=dt*v[i]
    b.work+=dt*torque[i]*v[i]
  }
  b.time+=dt
  freeBase(b)
  sample(b)
}
