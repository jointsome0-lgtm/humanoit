import {linkPairs} from './link.js'
import {footPairs} from './pair.js'

// Compliant unilateral point contacts. Simultaneous primal solve in velocity
// space: minimise 1/2 (v-u)' A (v-u) + sum_i phi_i(J_i v + bias_i).
// phi(w) = max_{f in Coulomb cone} -w'f - f'Rf/2; f is an impulse.
// No pad sees an intermediate velocity from a neighbouring pad.
function evaluate(c,v,linearise){
  const {n,A,free,active,H,d}=c
  let energy=0
  if(linearise)H.set(A)
  for(let j=0;j<n;j++){
    const k=j*n
    let a=0
    for(let i=0;i<n;i++)a+=A[k+i]*(v[i]-free[i])
    energy+=a*(v[j]-free[j])
    if(linearise)d[j]=-a
  }
  for(const p of active){
    const {K:J,lambda:f}=p
    const {mu,rt,rn,sx,sz}=p.law??c
    let x=-sx,y=p.bias,z=-sz
    for(let j=0;j<n;j++){
      x+=v[j]*J[j];y+=v[j]*J[j+n];z+=v[j]*J[j+2*n]
    }
    const r=Math.sqrt(x*x+z*z)
    if(y>=mu*r){if(linearise)f.fill(0);continue}
    if(r*rn<=-mu*y*rt){
      energy+=(x*x+z*z)/rt+y*y/rn
      if(!linearise)continue
      f[0]=-x/rt;f[1]=-y/rn;f[2]=-z/rt
      for(let j=0;j<n;j++){
        const a=J[j]/rt,b=J[j+n]/rn,e=J[j+2*n]/rt
        if(!a&&!b&&!e)continue
        for(let i=0;i<=j;i++)H[j*n+i]+=a*J[i]+b*J[i+n]+e*J[i+2*n]
      }
    }else{
      const den=rn+mu*mu*rt,t=mu*r-y,h=t/den
      energy+=t*h
      if(!linearise)continue
      const i1=x/r,i2=z/r
      f[0]=-mu*h*i1;f[1]=h;f[2]=-mu*h*i2
      // Rank two, along the active cone generator and its azimuth.
      const {g,a}=c,s=mu*h/r
      for(let j=0;j<n;j++){
        g[j]=mu*(i1*J[j]+i2*J[j+2*n])-J[j+n]
        a[j]=i2*J[j]-i1*J[j+2*n]
        const gx=g[j]/den,ax=s*a[j]
        if(!gx&&!ax)continue
        for(let i=0;i<=j;i++)H[j*n+i]+=gx*g[i]+ax*a[i]
      }
    }
    for(let j=0;j<n;j++)d[j]+=J[j]*f[0]+J[j+n]*f[1]+J[j+2*n]*f[2]
  }
  return energy/2
}
function scratch(n){
  const vec=()=>new Float64Array(n)
  return {n,free:vec(),d:vec(),g:vec(),a:vec(),test:vec(),H:new Float64Array(n*n)}
}
function minimise(c,v,factor,solve){
  const {n,H,d,test}=c
  c.free.set(v)
  if(c.prior && evaluate(c,c.prior,false)<evaluate(c,v,false))v.set(c.prior)
  for(let pass=0;pass<64;pass++){
    const energy=evaluate(c,v,true)
    let err=0
    for(let j=0;j<n;j++)err=Math.max(err,Math.abs(d[j]))
    if(err<2e-10)return
    // Newton with an Armijo backtrack across changes of the active set.
    // Predicted descent is d' H^-1 d = ||L^-1 d||².
    c.a.set(d)
    factor(H,n);solve(H,d,n)
    let slope=0
    for(let j=0;j<n;j++)slope+=d[j]*c.a[j]
    let scale=1
    for(;;){
      for(let j=0;j<n;j++)test[j]=v[j]+scale*d[j]
      if(slope<1e-16||evaluate(c,test,false)<=energy-.01*scale*slope+2e-15*(1+energy))break
      scale*=.5
      if(scale<1e-12)throw Error('pad descent')
    }
    v.set(test)
  }
  throw Error('pad convergence')
}
export function solvePads(b,h,factor,solve){
  const {padSlots,active,v,friction:mu,ground}=b
  const n=v.length, c=b.sole??=scratch(n)
  const stiffness=230000,damping=1200,radius=.00001
  c.A=b.freeMatrix;c.active=active;c.mu=mu;c.prior=b.before
  c.rn=1/(h*(damping+h*stiffness));c.rt=c.rn/30
  c.sx=b.surfaceX??0;c.sz=b.surfaceZ??0
  active.length=0
  for(const p of padSlots){
    const {p:q,parent,location:w,K:J}=p
    const up=parent.axes[1],gap=q[1]-ground+radius*(up[1]-1)
    p.force.fill(0);p.lambda.fill(0)
    p.touching=gap<=0
    if(!p.touching)continue
    // Mid-plane between a small spherical sole marker and the surface.
    const x=radius*up[0],y=ground+gap*.5-q[1],z=radius*up[2]
    w[0]=q[0]+x;w[1]=q[1]+y;w[2]=q[2]+z
    J.set(p.J)
    for(const j of parent.path){
      const k=j.id,u=j.n
      J[k]+=u[1]*z-u[2]*y;J[k+n]+=u[2]*x-u[0]*z;J[k+2*n]+=u[0]*y-u[1]*x
    }
    p.bias=gap*stiffness*h*c.rn
  }
  // All twelve sole markers have been queried. Accumulate their coupled
  // contributions in anatomical order, independent of traversal or timing.
  for(const p of padSlots)if(p.touching)active.push(p)
  // The momentum balance and pressure sensors must see external pads ONLY.
  const pairs=linkPairs(b,h,footPairs(b,h))
  if(pairs.length)c.active=active.concat(pairs)
  if(!c.active.length)return
  minimise(c,v,factor,solve)
  for(const p of active){
    for(let j=0;j<3;j++)p.force[j]=p.lambda[j]/h
  }
}
