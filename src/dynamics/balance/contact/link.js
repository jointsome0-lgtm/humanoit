import {constraint} from './pair.js'

// Contralateral leg cores: geometric check, not a skin-thickness or muscle model.
// Radii are effective mass radii from the plant. Tapers join at each knee.
// No orientation or phase rule; solve the same velocity problem as the pads.
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const delta=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]]
const add=(p,d,x)=>[p[0]+d[0]*x,p[1]+d[1]*x,p[2]+d[2]*x]
const norm2=(a)=>dot(a,a)
const bound=x=>Math.max(0,Math.min(1,x))

// Minimize norm(p + u*s - q - v*t) - (R + dr*s + dl*t) over the unit square.
// The minimizer lies on a boundary or has the prescribed two normal projections.
// No iterative closest-point solver. Never use a prior step's contact as evidence.
function nearest(A,B){
 const {p,u,r,dr}=A,{p:q,u:v,r:l,dr:dl}=B
 const w=delta(p,q),a=norm2(u),b=dot(u,v),c=norm2(v),d=dot(u,w),e=dot(v,w)
 if(!(a>dr*dr&&c>dl*dl))throw Error('Taper contains a segment')
 let best=Infinity,S,T
 function take(s,t){
  const x=w[0]+s*u[0]-t*v[0],y=w[1]+s*u[1]-t*v[1],z=w[2]+s*u[2]-t*v[2]
  const g=Math.sqrt(x*x+y*y+z*z)-(r+l+dr*s+dl*t)
  if(g<best){best=g;S=s;T=t}
 }
 for(let h=0;h<2;h++){
  const t=(e+b*h)/c,s=(b*h-d)/a
  const W=norm2(w)
  const dt=dl*Math.sqrt(Math.max(0,W+2*h*d+h*h*a-c*t*t)/(c*(c-dl*dl)))
  const ds=dr*Math.sqrt(Math.max(0,W-2*h*e+h*h*c-a*s*s)/(a*(a-dr*dr)))
  take(h,bound(t+dt));take(bound(s+ds),h)
 }
 const det=a*c-b*b
 if(det>1e-13*a*c){
  const s0=(b*e-c*d)/det,t0=(a*e-b*d)/det
  const ks=(c*dr+b*dl)/det,kt=(a*dl+b*dr)/det
  const z=1-dr*ks-dl*kt
  if(z>0){
   const depth=Math.sqrt(norm2(add(add(w,u,s0),v,-t0))/z)
   const s=s0+ks*depth,t=t0+kt*depth
   if(s>=0&&s<=1&&t>=0&&t<=1)take(s,t)
  }
 }
 const P=add(p,u,S),Q=add(q,v,T),m=delta(P,Q),len=Math.sqrt(norm2(m))
 if(!(len>1e-10))throw Error('Unresolvable leg-axis contact')
 const n=m.map(x=>x/len),point=add(P,n,-(r+dr*S+best*.5))
 return {gap:best,point,n,S,T}
}

function radii(b,i){
 // muscle-body.js uses I_long = .12 m r² for hip and knee links.
 // Distance of an equivalent mass ring from the segment axis = sqrt(I_long/m).
 const hip=b.fit.links[5+6*i].r*Math.sqrt(.12)
 const knee=b.fit.links[6+6*i].r*Math.sqrt(.12)
 const ankle=Math.min(knee,b.legs[i].t.width)
 return [hip,knee,ankle]
}
function chain(b,i){
 const {hip,knee,ankle}=b.legs[i],R=radii(b,i)
 return [hip,knee].map((body,j)=>{
  const end=[knee,ankle][j]
  return {body,p:body.p,q:end.p,u:delta(end.p,body.p),r:R[j],dr:R[j+1]-R[j]}
 })
}
function far(a,b,h){
 const margin=Math.max(a.r,a.r+a.dr)+Math.max(b.r,b.r+b.dr)+12*h
 for(let i=0;i<3;i++){
  if(Math.min(a.p[i],a.q[i])-Math.max(b.p[i],b.q[i])>margin||
     Math.min(b.p[i],b.q[i])-Math.max(a.p[i],a.q[i])>margin)return true
 }
 return false
}
export function linkPairs(b,h,list){
 const L=chain(b,0),R=chain(b,1)
 let hit=null,left,right
 // A single extremum for the whole pair of chains. Shared knee caps do
 // not generate two to four coincident impulses, regardless of pose.
 for(const a of L)for(const d of R){
   if(far(a,d,h))continue
   const x=nearest(a,d)
   // Proximal-first on a shared cap. 1e-13 m matches independent
   // bisection's gap guard, not a collision margin or pose quantization.
   if(x.gap<=12*h&&(!hit||x.gap<hit.gap-1e-13)){hit=x;left=a.body;right=d.body}
 }
 if(hit){
   list.push(constraint(left,right,hit,h))
 }
 return list
}
