// Additional first-step requests during a crouch. The step reflex owns release,
// contact, physical recruitment, the pending command and every later step.
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x))
export function preposition(sim,impulse){
 const ext=sim.s.brain.adjust,{before,after}=ext
 let pivot,leg,origin
 // A front release is decided before the recruiter distributes load.
 // Never change the stance side after its pressure/pivot have been built.
 ext.before=(b,r,h)=>{
   before(b,r,h)
   const q=r.recovery
   if(!q?.front||q.moving||q.off||q.age>.030||!r.goal||r.noStep||r.steps||impulse.z<=0)return
   const tau=Math.sqrt(b.com[1]/9.81),w=b.fit.sides[0].width
   if(r.intent.depth*b.fit.leg<w/2||Math.hypot(impulse.x,impulse.z)*tau<w/2)return
   const x=b.com[0]-r.centerX+tau*(b.velocity[0]-b.H[2]/b.total/b.com[1])-.065*b.q[4]
   if((2*q.i-1)*x>w){
     q.i=1-q.i
     q.lateral=true
   }
 }
 ext.after=(b,r,h,q)=>{
   after(b,r,h,q)
   if(!r.goal||r.noStep||r.steps||!r.recovery||!q||q.moving)return
   const tau=Math.sqrt(b.com[1]/9.81),{x,z}=impulse
   const hip=b.fit.halfHip,w=b.fit.sides[0].width
   if(r.intent.depth*b.fit.leg<w/2||Math.hypot(x,z)*tau<w/2)return
   const i=q.i,s=1-2*i,f=r.task.feet[i],base=r.task.feet[1-i]
   if(z<0&&!q.front&&!q.lateral&&q.off){
     // A rear toe can graze the ground and rebound before it takes weight.
     // Prime the trailing leg over the last centimetre of descent, but not
     // if weight is already rolling off the heel of the supporting leg.
     if(q.age>.135&&Math.abs(base.pitch)<.045){
       const gap=Math.min(...b.legs[i].pads.map(u=>u.p[1]))
       if(gap<.010){
         f.share=clamp(.22*(1-gap/.010),0,.22)
         base.share=1-f.share
       }
     }
     return
   }
   if(z<=0)return
   const dx=b.com[0]-r.centerX+tau*(b.velocity[0]-b.H[2]/b.total/b.com[1])-.065*b.q[4]
   if(!q.lateral)return
   const a=b.legs[1-i].ankle.p[0]
   if(leg!==i){leg=i;pivot=a;origin=b.legs[1-i].ankle.p[2]}
   if(q.age<.030+h)return
   // Receding support can pull the target inwards. On a long forward
   // swing allow one half-sole of drift. On a rapid, predominantly
   // lateral catch, keep the original pivot if it has slipped that far.
   let anchor=a
   if(q.front){
     // Limit drift in a support ellipse: half-width across the foot,
     // heel-to-ball distance along it. No jump when the ellipse binds.
     const travel=Math.hypot((pivot-a)/w,(origin-b.legs[1-i].ankle.p[2])/(b.fit.sides[1-i].toe+.78*b.fit.sides[1-i].heel))
     if(s*(pivot-a)>0&&travel>1)anchor=pivot+(a-pivot)/travel
   }else{
     if(Math.abs(x)<2*z||s*(pivot-a)<w)return
     anchor=pivot
   }
   // Use the same remaining time as the chosen toe-clearance request:
   // 230 ms for forward clearance versus 170 ms for a side step.
   const left=Math.max(0,(q.front?.26:.20)-q.age+h),t=Math.max(.09,left)
   const X=dx+r.centerX-anchor
   const tx=anchor+s*clamp(s*X*Math.exp(left/tau)+w,2*hip,2*hip+.52*b.fit.leg)
   const {p,v}=f.point
   f.acc[0]=clamp((6*(tx-p[0])/t-4*v[0])/t,-55,55)
 }
}

// A second-order request for a flexed catch. Uses the existing muscle
// recruitment path without deciding when the foot has made contact.
export function steer(sim,impulse){
 const ext=sim.s.brain.adjust,{after}=ext
 let active=false
 ext.after=(b,r,h,q)=>{
   after(b,r,h,q)
   if(!r.goal||r.noStep||q?.moving)return
   const tau=Math.sqrt(b.com[1]/9.81),{x,z}=impulse
   const hip=b.fit.halfHip,w=b.fit.sides[0].width
   if(!r.steps){
     if(!r.recovery||!q||r.intent.depth*b.fit.leg<w/2)return
     const load=Math.hypot(x,z)*tau
     if(load>w&&b.legs[0].ankle.p[0]-b.legs[1].ankle.p[0]>2*hip+.4*b.fit.leg)active=true
     if(!q.lateral||q.front||q.age<.030+h||load<w/2)return
     // Increase lateral reach only over the final sole-width of available
     // hip excursion. Retain any more urgent existing motor request.
     const i=q.i,s=1-2*i,f=r.task.feet[i],a=b.legs[1-i].ankle.p[0]
     const X=b.com[0]-a+tau*(b.velocity[0]-b.H[2]/b.total/b.com[1])-.065*b.q[4]
     const left=Math.max(0,.20-q.age+h),t=Math.max(.09,left)
     const span=s*X*Math.exp(left/tau)+w,max=2*hip+.52*b.fit.leg
     const rear=b.com[2]-b.legs[1-i].ankle.p[2]-.047+tau*(b.velocity[2]+b.H[0]/b.total/b.com[1])
     const gain=clamp((span-max+.02*b.fit.leg)/w,0,1)*clamp(2+2*rear/w,0,1)
     if(!gain)return
     const tx=a+s*Math.min(span,max+.5*w),{p,v}=f.point
     const target=clamp((6*(tx-p[0])/t-4*v[0])/t,-55,55)
     f.acc[0]+=s*gain*Math.max(0,s*(target-f.acc[0]))
     return
   }
   if(!active||r.steps>2)return
   // A skimming contact can occur while the trailing ankle is still
   // closing at several m/s. Leave room for deactivation + braking.
   const [l,d]=b.legs,feet=r.task.feet
   const close=d.ankle.v[0]-l.ankle.v[0]
   if(close<=0)return
   const spare=l.ankle.p[0]-d.ankle.p[0]-1.5*hip-.035*close
   const speed=Math.sqrt(2*30*Math.max(0,spare))
   const i=feet[0].normal<feet[1].normal?0:1,s=1-2*i,f=feet[i]
   if(close<=speed||f.normal>.3*b.total*9.81)return
   const X=b.com[0]+tau*(b.velocity[0]-b.H[2]/b.total/b.com[1])-.065*b.q[4]
   // An inward capture point leaves room for the trailing heel to
   // clear ahead of the support ankle. Blend the extra brake, never
   // the native request. The polygon clearance law still runs last.
   const margin=s*(X-b.legs[1-i].ankle.p[0])
   const sagittal=b.legs[i].ankle.p[2]-b.legs[1-i].ankle.p[2]
   const g=1-clamp((margin-.5*w)/w,0,1)*clamp((sagittal-.78*b.legs[i].t.heel)/w,0,1)
   const target=s*Math.max(s*f.acc[0],clamp(95*(close-speed),0,55))
   f.acc[0]=g===1?target:f.acc[0]+g*(target-f.acc[0])
 }
}

// Compare moving, oriented pad polygons in the XZ plane.
// Positive iff there is spare lateral room while keeping the current z.
// Equivalent to slicing the planar Minkowski difference at z=0. Each
// extremum is attained by a vertex on one side and a chord on the other.
function spare(L,R){
 let d=Infinity
 function vertex(A,B,s){
  for(const a of A)for(let i=0;i<B.length;i++)for(let j=0;j<i;j++){
   const b=B[i],c=B[j],dz=c[2]-b[2],z=a[2]-b[2]
   if((z<0&&z<dz)||(z>0&&z>dz))continue
   if(dz===0){d=Math.min(d,s*(a[0]-b[0]),s*(a[0]-c[0]));continue}
   d=Math.min(d,s*(a[0]-b[0]-(c[0]-b[0])*z/dz))
  }
 }
 vertex(L,R,1);vertex(R,L,-1)
 return d
}

// Add width to the return swing. In a staggered catch, a foot gathering
// from ahead can sweep its heel through the support forefoot.
export function avoid(sim){
 const ext=sim.s.brain.adjust,{after}=ext
 let staggered=false
 ext.after=(b,r,h,q)=>{
  after(b,r,h,q)
  if(!r.steps||r.noStep||q?.moving){staggered=false;return}
  const feet=r.task.feet,legs=b.legs
  if(q?.sweep){
   const swing=legs[q.i],support=legs[1-q.i]
   const span=(1-2*q.i)*(swing.ankle.p[0]-support.ankle.p[0])
   const rear=swing.ankle.p[2]-.78*swing.t.heel-support.ankle.p[2]-support.t.width
   if(span>2*b.fit.halfHip+.4*b.fit.leg&&rear>0)staggered=true
  }

  const close=legs[1].ankle.v[0]-legs[0].ankle.v[0]
  if(close<=0)return
  const flight=q?.off&&r.recovery
  const i=flight?q.i:(feet[0].normal<feet[1].normal?0:1)
  const s=1-2*i,f=feet[i],{v}=f.point
  const t=.09,w=legs[i].t.width
  const availability=flight?1:Math.max(0,1-f.normal/(.4*b.total*9.81))
  if(!availability)return
  const [l,d]=legs.map(a=>a.pads.map(p=>p.p))
  const gap=spare(l,d)
  // If the gathering heel started a half-width past support
  // leave approach space in flight. Otherwise use the projected polygon
  // only after a landing; a skim can leave an unloaded foot closing fast.
  const reserve=staggered?2:0
  const span=legs[0].ankle.p[0]-legs[1].ankle.p[0]
  const capture=staggered?1:flight?0:Math.max(0,Math.min(1,(2*b.fit.halfHip-span+.035*close)/w))
  const proximity=capture*Math.max(0,Math.min(1,reserve+(.035*close-gap)/w))
  if(!proximity)return
  // Invert the cubic swing command to its implied terminal gap;
  // blend only the deficit, never reduce an existing outward request.
  // Once down, ankle rotation can look like translation. Require the
  // support points to corroborate the approach used in the cubic.
  const acc=s*f.acc[0],speed=flight?s*v[0]:Math.max(-close,s*(v[0]-feet[1-i].point.v[0]))
  const margin=.75*w+.015*close
  const shift=Math.max(0,margin-(gap+t*(4*speed+acc*t)/6))
  const target=Math.min(42,acc+6*shift*(availability*proximity)/(t*t))
  if(target>acc)f.acc[0]=s*target
 }
}
