// Shifts underfoot vs a horizontal load applied elsewhere: compare
// measured velocity change with integrated plantar shear. This observer
// sees the last *completed* substeps, not a force packet or world event.
// Filter output has units m/s. No access to ordering of contact pads.
export function observe({s}){
 const ext=s.brain.adjust,{before,sample}=ext,b=s.body
 let vx=b.velocity[0],vz=b.velocity[2],ax=0,az=0
 const state={x:0,z:0}
 ext.sample=(b,h)=>{
   sample?.(b,h)
   let x=0,z=0
   for(const l of b.legs)for(const p of l.pads){x+=p.force[0];z+=p.force[2]}
   ax+=h*x/b.total;az+=h*z/b.total
 }
 ext.before=(b,r,h)=>{
   const w=Math.exp(-h/Math.sqrt(b.com[1]/9.81))
   state.x=state.x*w+(b.velocity[0]-vx-ax)
   state.z=state.z*w+(b.velocity[2]-vz-az)
   vx=b.velocity[0];vz=b.velocity[2];ax=az=0
   before(b,r,h)
 }
 return state
}

// Signed travel of a moving pivot, discounted with the COM time scale.
// Observe the SAME loaded pads before steering and after the previous plan,
// so a landing's reference reset cannot masquerade as ground velocity.
// For a short curved pulse assume v'' = -w² v until the first stop. Its
// future velocity has a closed-form integral against exp(-dt/tau).
// If there is no evidence of curvature, use linear continuation to rest.
function preview(p,v,q,h,tau){
  if(v<=0)return 0
  const a=(q-p)/ (2*h),w2=(2*v-p-q)/(v*h*h)
  if(!(w2>0))return a>=0?tau*(v+tau*a):tau*(v+tau*a*(-Math.expm1(v/(tau*a))))
  const w=Math.sqrt(w2),t=Math.atan2(w*v,-a)/w
  const relief=Math.hypot(w*v,a)*Math.exp(-t/tau)
  return tau*(v+tau*(a+relief))/(1+tau*tau*w2)
}
// Re-estimate continuously instead of latching a negative result. Use three
// non-overlapping averages to avoid the duplicate 120 Hz velocity readings
// in consecutive controller samples. Keep only travel along current drift.
export function estimate({s}){
 const r=s.brain,adj=r.adjust,{before,after}=adj
 const side=s.body.fit.sides[0]
 const scale=1+side.width/side.distal,frames=4,noise=.003,settle=.30
 let X=r.centerX,Z=r.centerZ,n=0,vx=0,vz=0,quiet=0,mode=0,ax=0,az=0,px=0,pz=0
 adj.before=(b,r,h)=>{
   const x=(r.centerX-X)/h,z=(r.centerZ-Z)/h,V=Math.hypot(x,z)
   if(V<noise){
     quiet+=h
     if(quiet>=settle&&!r.recovery&&!r.steps){mode=0;n=0;vx=vz=0}
   }else quiet=0
   if(mode!==1&&mode!==-2&&!r.recovery&&!r.steps&&(V>noise||n)){
     ++n;vx+=x;vz+=z
     const tau=Math.sqrt(b.com[1]/9.81)
     if(n%frames===0){
       if(n>=3*frames){
         const v=Math.hypot(px,pz)
         if(v>=noise*frames){
           const p=(px*ax+pz*az)/v,q=(px*vx+pz*vz)/v
           const travel=preview(p,v,q,frames*h,tau)/frames
           const limit=scale*b.fit.sides[0].distal
           const committed=V*tau>b.fit.sides[0].sole
           const decision=q>p&&travel>limit?1:committed?-2:-1
           mode=decision
         }
       }
       ax=px;az=pz;px=vx;pz=vz;vx=vz=0
     }
   }
   before(b,r,h)
 }
 adj.after=(b,r,h,step)=>{
   after(b,r,h,step);X=r.centerX;Z=r.centerZ
 }
 return ()=>mode===1
}

// Retain an external impulse until stable shared support returns.
export function track(sim,load){
  const ext=sim.s.brain.adjust,{before}=ext
  let shock=false,settled=0
  ext.before=(b,r,h)=>{
    before(b,r,h)
    // A significant external impulse can arrive even if the support
    // has not moved. It is spent only when the COM no longer needs
    // a full width of stopping room and both feet share the weight.
    const tau=Math.sqrt(b.com[1]/9.81),w=b.fit.sides[0].width
    if(Math.hypot(load.x,load.z)*tau>w/3){
      shock=true;settled=0
    }else if(shock){
      if(r.recovery||Math.hypot(...b.velocity)*tau>w/2||
        r.task.feet.some(f=>f.normal<.12*9.81*b.total))settled=0
      else if((settled+=h)>tau)shock=false
    }
  }
  return ()=>shock
}
