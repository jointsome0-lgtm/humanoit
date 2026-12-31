import {jacobian,size} from '../plant/muscle-body.js'

// Rigid support and hinged forepart, each a rounded convex polytope.
// These geoms never touch the ground, the ipsilateral foot, or the shins.
const skin=.003, stiffness=230000, damping=1200, mu=.25
const delta=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]]
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
const step=(a,s,b)=>[a[0]+s*b[0],a[1]+s*b[1],a[2]+s*b[2]]
const scaled=(a,s)=>[s*a[0],s*a[1],s*a[2]]
const unit=a=>scaled(a,1/Math.sqrt(dot(a,a)))
const clamp=x=>Math.min(1,Math.max(0,x))
const base=[[0,1,2],[1,3,2],[0,1,4],[0,4,2],[1,3,4]]
const core=[...base,[2,3,5],[2,4,5],[3,5,4]]
const tip=[...base,[2,3,4]]
const edges=[[0,1],[0,2],[1,3],[2,3],[0,4],[1,4],[2,4],[3,4]]
const rigidEdges=[...edges,[2,5],[3,5],[4,5]]

function proximal(leg,i){
  const {toe,pads}=leg
  return step(step(toe.p,pads[i].local[0],toe.axes[0]),pads[i].local[1]-toe.local[1],toe.axes[1])
}
function volumes(leg){
  const {foot,toe,pads:[a,b,c,d,e,f]}=leg
  return [
    {body:foot,P:[a.p,b.p,c.p,d.p,foot.p,toe.p],faces:core,edges:rigidEdges},
    {body:toe,P:[proximal(leg,2),proximal(leg,3),e.p,f.p,toe.p],faces:tip,edges}
  ]
}
// Closest pair: foot of vertex on opposite triangle, or two segments.
function nearest(A,B,P,Q){
  let best=Infinity,x,y
  function take(p,q){
    const r=delta(p,q),d=dot(r,r)
    if(d<best){best=d;x=p;y=q}
  }
  function vertices(U,V,faces,reverse){
    for(const [i,j,k] of faces){
      const o=V[i],a=delta(V[j],o),b=delta(V[k],o)
      const aa=dot(a,a),ab=dot(a,b),bb=dot(b,b),den=aa*bb-ab*ab
      for(const p of U){
        const r=delta(p,o),ra=dot(r,a),rb=dot(r,b)
        const s=(bb*ra-ab*rb)/den,t=(aa*rb-ab*ra)/den
        if(s>=0&&t>=0&&s+t<=1){
          const q=step(step(o,s,a),t,b)
          reverse?take(q,p):take(p,q)
        }
      }
    }
  }
  vertices(P,Q,B.faces,false);vertices(Q,P,A.faces,true)
  for(const [i,j] of A.edges)for(const [k,l] of B.edges){
    const p=P[i],q=Q[k],a=delta(P[j],p),b=delta(Q[l],q),r=delta(p,q)
    const aa=dot(a,a),ab=dot(a,b),bb=dot(b,b),ar=dot(a,r),br=dot(b,r)
    const den=aa*bb-ab*ab
    let s=den>1e-14*aa*bb?clamp((ab*br-ar*bb)/den):0
    const t=clamp((br+ab*s)/bb)
    if(t===0||t===1)s=clamp((t*ab-ar)/aa)
    take(step(p,s,a),step(q,t,b))
  }
  return {x,y,d:Math.sqrt(best)}
}
function contact(A,B,sweep){
  const P=A.P,Q=B.P,limit=2*skin+sweep
  let gap=-Infinity,n
  function scan(axis){
    const squared=dot(axis,axis)
    if(squared<1e-28)return true
    let lo=Infinity,hi=-Infinity,l=Infinity,r=-Infinity
    for(const p of P){const d=dot(p,axis);lo=Math.min(lo,d);hi=Math.max(hi,d)}
    for(const q of Q){const d=dot(q,axis);l=Math.min(l,d);r=Math.max(r,d)}
    const scale=1/Math.sqrt(squared),distance=Math.max(lo-r,l-hi)*scale
    if(distance>limit)return false
    if(distance>gap){gap=distance;n=scaled(axis,lo-r>l-hi?scale:-scale)}
    return true
  }
  if(!scan([1,0,0])||!scan([0,0,1])||!scan([0,1,0]))return
  for(const {P:X,faces} of [A,B])for(const [i,j,k] of faces)
    if(!scan(cross(delta(X[j],X[i]),delta(X[k],X[i]))))return
  for(const [i,j] of A.edges)for(const [k,l] of B.edges)
    if(!scan(cross(delta(P[j],P[i]),delta(Q[l],Q[k]))))return
  // SAT isolates the MTV inside. Restore a witness on each unshifted
  // body. Outside, the true Euclidean gap gives rounded corners.
  const correction=Math.min(gap,0)
  const {x,y,d}=nearest(A,B,correction?P.map(p=>step(p,-correction,n)):P,Q)
  if(d>limit)return
  if(correction&&d>1e-8)throw Error('degenerate foot witness')
  if(gap>0&&d>1e-10){n=scaled(delta(x,y),1/d);gap=d}
  const point=scaled(step(step(x,1,y),correction,n),.5)
  return {gap:gap-2*skin,n,point}
}
export function constraint(left,right,hit,h){
  const {gap,n,point:p}=hit
  // Both velocities at *the same* world location. Shared ancestors cancel.
  const L=new Float64Array(3*size),R=new Float64Array(3*size),K=new Float64Array(3*size)
  jacobian({p,parent:left},L);jacobian({p,parent:right},R)
  const u=unit(cross(n,Math.abs(n[1])<.8?[0,1,0]:[1,0,0]))
  const basis=[u,n,cross(u,n)]
  for(let i=0;i<size;i++){
    const r=[L[i]-R[i],L[i+size]-R[i+size],L[i+size*2]-R[i+size*2]]
    for(let k=0;k<3;k++)K[i+k*size]=dot(r,basis[k])
  }
  const rn=1/(h*(damping+h*stiffness))
  // A closing pair crossing the margin in this substep first sees
  // a unilateral normal impulse; positive gaps cannot brake sliding.
  const crossing=gap>0
  return {K,lambda:new Float64Array(3),bias:crossing?gap/h:gap*stiffness*h*rn,
    law:{mu:crossing?0:mu,rt:rn/30,rn,sx:0,sz:0}}
}
export function footPairs(b,h){
  const [L,R]=b.legs.map(volumes),pairs=[]
  for(const a of L)for(const d of R){
    // Speculative broad phase: cover relative closures up to 12 m/s.
    const hit=contact(a,d,12*h)
    if(hit)pairs.push(constraint(a.body,d.body,hit,h))
  }
  return pairs
}
