// First catch following an unsupported change in whole-body momentum.
// No simulator packet, contact oracle or physical-substep callback.
const g=9.81,clamp=(v,l,h)=>Math.min(h,Math.max(l,v))
export function place({s},load){
 const ext=s.brain.adjust,{after}=ext
 let plan
 ext.after=(b,r,h,q)=>{
  after(b,r,h,q)
  if(!q||r.steps||!r.recovery||q.moving||r.noStep){plan=null;return}
  const tau=Math.sqrt(b.com[1]/g),l=b.fit.leg,hip=b.fit.halfHip,sole=b.fit.sides[0],w=sole.width
  const ax=load.x,az=load.z
  if(!plan&&!q.off&&q.age<.030+h){
   const side=Math.abs(ax)*tau>2*w,back=az*tau< -2*w
   // Keep the existing crouched side-step until the sagittal component
   // also exceeds the stance roll width. Preserve a straight forward step.
   const bent=b.q[b.legs[0].knee.id]+b.q[b.legs[1].knee.id]>2*r.task.knee.brake
   // In deep flexion during a backward fall the heel, not the hip, sets the margin.
   const rearEdge=bent&&back&&-az>2*Math.abs(ax)&&-az*tau>.047+sole.heel
   if(!rearEdge&&Math.hypot(ax,az)*tau<=hip+w)return
   if(!back&&(!side||bent&&az*tau<2*w))return
   plan={q,back,side,bent}
   // Before release, a diagonal rearward catch still requires the outer foot.
   if(back&&side){q.i=ax<0?1:0;q.lateral=true}
  }
  if(plan?.q!==q)return
  const i=q.i,j=1-i,side=i?-1:1,f=r.task.feet[i],a=r.task.feet[j],d=b.legs[j].ankle.p
  // Spend the lateral or heel margin of the stance foot while waiting.
  if(plan.back){a.p[2]=d[2]-.7*sole.heel;a.depth=.003}
  if(plan.side){a.p[0]=d[0]+side*.75*w;a.width=.002}
  if(q.age<.030+h)return
  const dx=b.com[0]+tau*(b.velocity[0]-b.H[2]/(b.total*b.com[1]))-d[0]
  const dz=b.com[2]+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))-d[2]-.047
  // Divergent component about the support ankle. Replan the bounded
  // acceleration of the swinging sole, keeping the native vertical aim.
  const remain=Math.max(0,(q.front?.26:.20)-q.age+h),time=Math.max(.092,remain)
  const {p,v}=f.point
  if(plan.side){
    const tx=d[0]+side*clamp(Math.exp(remain/tau)*side*dx+w,2*hip,2*hip+.52*l)
    f.acc[0]=clamp((6*(tx-p[0])/time-4*v[0])/time,-55,55)
  }
  if(plan.back){
    const tz=d[2]+.047+clamp(Math.exp(remain/tau)*dz-.5*w,-.55*l,.30*l)
    // Soften the straight rear drive when the knees already have travel.
    const cap=plan.bent&&!plan.side?48:58
    f.acc[2]=clamp((6*(tz-p[2])/time-4*v[2])/time,-cap,cap)
  }
 }
}

// The previous controller owns
// step initiation, stance geometry, contact detection and muscle limits.
export function standing({s},recent){
 const ext=s.brain.adjust,{before,after}=ext
 let saved,landing
 ext.before=(b,r,h)=>{
   if(saved){r.task.knee=saved;saved=null}
   before(b,r,h)
 }
 ext.after=(b,r,h,q)=>{
   after(b,r,h,q)
   if(r.goal||r.noStep||!recent()||r.recovery){landing=null;return}
   const t=r.task
   if(q&&!q.moving){
     const i=q.i,sole=b.fit.sides[i],pitch=t.feet[i].pitch
     const wide=Math.abs(b.legs[0].ankle.p[0]-b.legs[1].ankle.p[0])>2*(b.fit.halfHip+sole.width)
     // A toe strike leaves the heel substantially above the ground.
     // Estimate remaining ankle travel in fractions of the foot radius.
     const toe=sole.toe*Math.sin(pitch)>.4*sole.width
     landing={i,age:0,wide,toe}
   }
   if(!landing)return
   const {i,age,wide,toe}=landing
   const a=t.feet[i],d=t.feet[1-i]
   const span=toe?(wide?.085:.067):.034
   const gain=1-age/span
   landing.age+=h
   if(gain<=0){landing=null;return}
   // Flat: reduce overlapping vertical drives during muscle release.
   // High heel: keep the old support until the toe roll is under way.
   // A wide split cannot afford that delay. Support the falling COM
   // immediately and recruit flexion braking against knee extension.
   const reserve=toe?(wide?0:.78):.30
   const load=toe?(wide?1.20:.95):.75
   a.share*=1-reserve*gain
   d.share=1-a.share
   t.load+=gain*(load*b.total*g-t.load)
   if(wide&&toe){
     saved=t.knee
     t.knee={...saved,weight:saved.weight+gain*(.60-saved.weight)}
   }
 }
}

// A flexed knee permits a
// short pressure handover. Flatten an incoming foot during late swing,
// but preserve the urgent catch for a large lateral loss of balance.
export function flexed({s},recent,load){
 const ext=s.brain.adjust,{after}=ext
 let landing,urgent=false
 ext.after=(b,r,h,q)=>{
  after(b,r,h,q)
  if(!r.goal||r.noStep||!recent()){urgent=false;landing=null;return}
  const tau=Math.sqrt(b.com[1]/g),{x,z}=load
  const hip=b.fit.halfHip,w=b.fit.sides[0].width
  if(Math.abs(x)*tau>hip&&tau*Math.hypot(x,z)>hip+2*w)urgent=true
  const t=r.task
  if(r.recovery){
    landing=null
    if(!urgent&&q&&!q.moving&&q.off&&q.age>.09){
      const f=t.feet[q.i],omega=b.legs[q.i].foot.w[0]
      if(f.pitch>.05)f.turn[0]-=2*(600*(f.pitch-.05)+25*omega)
    }
    return
  }
  if(q&&!q.moving&&(!urgent||r.steps>1))landing={i:q.i,age:0}
  if(!landing)return
  const {i,age}=landing
  const k=1-age/.034
  if(k<=0){landing=null;return}
  landing.age+=h
  const f=t.feet[i]
  f.share*=1-.25*k
  t.feet[1-i].share=1-f.share
  t.load+=k*(.85*b.total*g-t.load)
 }
}
