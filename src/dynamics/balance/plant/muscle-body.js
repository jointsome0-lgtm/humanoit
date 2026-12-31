// Floating-base articulated plant. X left, Y up, Z forward. All distances
// in m, all joint coordinates in rad (relative to the moving parent).
// Order: hip point XYZ, trunk yaw/roll/pitch, then eight joints per side.
// Angles and angular rates are states; no foot target or pose player here.
export const size=22
export const vector=(n=3)=>new Float64Array(n)
export const sides=[6,14]
const unit=[[1,0,0],[0,1,0],[0,0,1]]
const zero=[0,0,0]
const sum=(a,b)=>a.map((x,i)=>x+b[i])
const mul=(a,s)=>a.map(x=>x*s)
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
function addCross(out,u,v){
  out[0]+=u[1]*v[2]-u[2]*v[1]
  out[1]+=u[2]*v[0]-u[0]*v[2]
  out[2]+=u[0]*v[1]-u[1]*v[0]
}
function rotate(out,b,v){
  for(let i=0;i<3;i++)out[i]=b[0][i]*v[0]+b[1][i]*v[1]+b[2][i]*v[2]
}

// All the arrays used in the substep belong to one plant. Points carry
// their world position, velocity and curvature acceleration (Jdot * qdot).
function point(parent,local){
  return {parent,local,p:vector(),v:vector(),b:vector()}
}
function place(r){
  const {parent:f,p,v,b}=r
  rotate(p,f.axes,r.local)
  v.fill(0);addCross(v,f.w,p)
  b.set(f.b);addCross(b,f.a,p);addCross(b,f.w,v)
  for(let i=0;i<3;i++){p[i]+=f.p[i];v[i]+=f.v[i]}
}
function pivot(parent,id,axis,local=zero,sign=1){
  const j=point(parent,local)
  Object.assign(j,{id,axis,sign,w:vector(),a:vector(),n:vector(),axes:[vector(),vector(),vector()]})
  j.path=[...parent.path,j]
  return j
}
function turn(f,q,v){
  place(f)
  const {parent,axis:i,sign,id,n,axes,a,w}=f
  const j=(i+1)%3,k=(i+2)%3
  const e=parent.axes[i],u=parent.axes[j],b=parent.axes[k]
  const c=Math.cos(q[id]),s=sign*Math.sin(q[id])
  for(let m=0;m<3;m++){
    axes[i][m]=e[m];axes[j][m]=c*u[m]+s*b[m];axes[k][m]=c*b[m]-s*u[m]
    n[m]=e[m]*sign;w[m]=n[m]*v[id]
  }
  a.set(parent.a);addCross(a,parent.w,w)
  for(let m=0;m<3;m++)w[m]+=parent.w[m]
}

export function jacobian(r,J){
  J.fill(0);J[0]=J[size+1]=J[2*size+2]=1
  const {p,parent}=r
  for(const j of parent.path){
    const {id,n}=j,x=p[0]-j.p[0],y=p[1]-j.p[1],z=p[2]-j.p[2]
    J[id]=n[1]*z-n[2]*y
    J[size+id]=n[2]*x-n[0]*z
    J[2*size+id]=n[0]*y-n[1]*x
  }
}

// Symmetric inertia tensor I = R I_local R'. The entries of each rod's
// axial inertia are deliberately nonzero, including the foot and toes.
function inertia(y,f,d,x){
  y.fill(0)
  for(let i=0;i<3;i++){
    const e=f.axes[i],amount=d[i]*dot(x,e)
    y[0]+=amount*e[0];y[1]+=amount*e[1];y[2]+=amount*e[2]
  }
}
function accumulate(body,r){
  const {M,rhs,com,velocity,J,rot,spin,H}=body
  const {parent:f,p,v,b,m,d}=r
  jacobian(r,J)
  const fx=-m*b[0],fy=-m*(b[1]+9.81),fz=-m*b[2]
  rhs[0]+=fx;rhs[1]+=fy;rhs[2]+=fz
  for(let k=0;k<3;k++){com[k]+=m*p[k];velocity[k]+=m*v[k]}
  inertia(spin,f,d,f.w)
  for(let k=0;k<3;k++)H[k]+=spin[k]
  inertia(rot,f,d,f.a);addCross(rot,f.w,spin)
  for(const joint of f.path){
    const {id:i,n}=joint
    inertia(spin,f,d,n)
    const x=m*J[i],y=m*J[size+i],z=m*J[2*size+i],row=size*i
    M[row]+=x;M[row+1]+=y;M[row+2]+=z
    rhs[i]+=fx*J[i]+fy*J[size+i]+fz*J[2*size+i]-dot(n,rot)
    for(const j of f.path){
      const a=j.id
      if(a>i)break
      M[row+a]+=x*J[a]+y*J[size+a]+z*J[2*size+a]+dot(j.n,spin)
    }
  }
}

export function articulatedBody(fit,mass){
  const q=vector(size),v=vector(size),joints=[],parts=[]
  const base={p:q.subarray(0,3),v:v.subarray(0,3),b:zero,w:zero,a:zero,path:[],axes:unit}
  function joint(f,axis,offset,sign){
    const t=pivot(f,3+joints.length,axis,offset,sign)
    joints.push(t)
    return t
  }
  function segment(f,xyz,index,scale=1){
    const t=fit.links[index],m=t.fraction*mass*scale
    const r=point(f,xyz),I=m*t.r**2
    const d=index===0?[I,I*.2+mass*t.fraction*fit.radius**2,I+m*fit.radius**2]:
      index===1?[I,I*.8,I]:index===7||index===13?[I,I,.27*I]:[I,.12*I,I]
    parts.push({...r,d,m})
  }
  const trunk=joint(joint(joint(base,1),2),0)
  const top=sum(fit.base,fit.spine),neck=sum(top,fit.neck),head=sum(neck,fit.head)
  segment(trunk,mul(top,.5),0);segment(trunk,head,1)
  const markers={head:point(trunk,head),shoulders:point(trunk,top)}
  const legs=fit.sides.map((t,i)=>{
    const sign=i?-1:1,k=2+6*i
    const twist=joint(trunk,1,[sign*fit.halfHip,0,0]),side=joint(twist,2)
    const hip=joint(side,0,zero,-1)
    const knee=joint(hip,0,[0,-t.femur,0])
    const ankle=joint(knee,0,[0,-t.shin,0])
    const foot=joint(ankle,2)
    const toe=joint(foot,0,[0,t.base-t.sole,t.toe])
    segment(hip,[0,-.433*t.femur,0],k+3)
    segment(knee,[0,-.433*t.shin,0],k+4)
    segment(foot,mul(toe.local,.43),k+5,.90)
    segment(toe,[0,-t.base*.45,.45*(t.distal-t.toe)],k+5,.1)
    const arm=joint(trunk,0,sum(top,[fit.shoulder*sign,0,0]),-1)
    const elbowBend=.30
    const down=[.16*sign,-Math.sqrt(1-.16*.16),0]
    const hand=[-.04*sign,-Math.cos(elbowBend),Math.sin(elbowBend)]
    const upper=mul(down,t.upper),lower=mul(hand,t.lower/Math.hypot(...hand))
    const end=sum(upper,lower)
    segment(arm,mul(upper,.436),k)
    segment(arm,sum(upper,mul(lower,.430)),k+1)
    segment(arm,sum(end,mul(hand,.506*t.hand)),k+2)
    const elbow=point(arm,upper),wrist=point(arm,end)
    const pad=(link,y,z,width)=>[-1,1].map(d=>({
      ...point(link,[d*width*t.width,y,z]),J:vector(3*size),force:vector()
    }))
    const pads=[...pad(foot,-t.sole,-.78*t.heel,.72),
      ...pad(foot,-t.sole,t.toe,.98),...pad(toe,-t.base,t.distal-t.toe,.68)]
    return {t,sign,twist,side,hip,knee,ankle,foot,toe,arm,elbow,wrist,pads}
  })
  const body={q,v,base,joints,parts,legs,trunk,markers,fit,mass,total:mass,
    com:vector(),velocity:vector(),H:vector(),rot:vector(),spin:vector(),M:vector(size*size),
    J:vector(3*size),rhs:vector(size)}
  return body
}

// M a = rhs + muscle and passive torques + sum J_contact' f.
// Includes transport of inertia along moving axes and gravity.
export function evaluate(body){
  const {q,v,joints,parts,H,com,velocity,total,M,rhs}=body
  for(const j of joints)turn(j,q,v)
  for(const r of parts)place(r)
  place(body.markers.head);place(body.markers.shoulders)
  for(const leg of body.legs){
    place(leg.elbow);place(leg.wrist)
    for(const p of leg.pads){place(p);jacobian(p,p.J)}
  }
  com.fill(0);velocity.fill(0);H.fill(0);M.fill(0);rhs.fill(0)
  M[0]=M[size+1]=M[2*size+2]=total
  for(const r of parts)accumulate(body,r)
  for(let i=0;i<3;i++){com[i]/=total;velocity[i]/=total}
  for(const {p,v,m} of parts){
    const x=m*(p[0]-com[0]),y=m*(p[1]-com[1]),z=m*(p[2]-com[2])
    H[0]+=y*v[2]-z*v[1];H[1]+=z*v[0]-x*v[2];H[2]+=x*v[1]-y*v[0]
  }
  for(let i=0;i<size;i++)for(let j=0;j<i;j++)M[j*size+i]=M[i*size+j]
}

// Express the current articulated shape in the trunk frame (world
// orientation, stationary hip). Return the change of basis from total
// angular momentum to angular velocity: locked spatial inertia about
// the mass centre and the momentum of the moving limbs alone.
export function shapeMomentum(body,out,spin){
  const {joints,parts,q,v,com,velocity,total}=body
  q.fill(0,0,3);v.fill(0,0,6)
  for(const j of joints)turn(j,q,v)
  com.fill(0);velocity.fill(0)
  for(const r of parts){
    place(r)
    for(let k=0;k<3;k++){com[k]+=r.m*r.p[k];velocity[k]+=r.m*r.v[k]}
  }
  for(let k=0;k<3;k++){com[k]/=total;velocity[k]/=total}
  out.fill(0,0,9);spin.fill(0,0,3)
  for(const {m,d,p,v,parent:f} of parts){
    const x=p[0]-com[0],y=p[1]-com[1],z=p[2]-com[2]
    out[0]+=m*(y*y+z*z);out[4]+=m*(x*x+z*z);out[8]+=m*(x*x+y*y)
    out[3]-=m*x*y;out[6]-=m*x*z;out[7]-=m*y*z
    spin[0]+=m*(y*v[2]-z*v[1]);spin[1]+=m*(z*v[0]-x*v[2]);spin[2]+=m*(x*v[1]-y*v[0])
    for(let i=0;i<3;i++){
      const e=f.axes[i],u=d[i]*e[0],a=d[i]*e[1],b=d[i]*e[2]
      out[0]+=e[0]*u;out[4]+=e[1]*a;out[8]+=e[2]*b
      out[3]+=e[1]*u;out[6]+=e[2]*u;out[7]+=e[2]*a
      const w=dot(e,f.w)
      spin[0]+=w*u;spin[1]+=w*a;spin[2]+=w*b
    }
  }
}

// Recover world translation and angular rates from momentum, never a
// commanded root trajectory. The three moving axes are not orthogonal.
export function rootRates({q,v,com,velocity,trunk,balance:t},omega){
  const [yaw,roll,pitch]=trunk.path
  const a=dot(yaw.n,omega),p=dot(pitch.n,omega),g=dot(yaw.n,pitch.n)
  v[3]=(a-g*p)/(1-g*g)
  v[4]=dot(roll.n,omega)
  v[5]=p-g*v[3]
  addCross(velocity,omega,com)
  for(let i=0;i<3;i++){
    q[i]=t[i]-com[i]
    v[i]=t[i+3]-velocity[i]
  }
}

export function applyWrench(frame,location,force,out){
  for(let i=0;i<3;i++)out[i]+=force[i]
  for(const j of frame.path){
    const {p,n,id}=j
    const x=location[0]-p[0],y=location[1]-p[1],z=location[2]-p[2]
    out[id]+=n[0]*(y*force[2]-z*force[1])+n[1]*(z*force[0]-x*force[2])+n[2]*(x*force[1]-y*force[0])
  }
}
