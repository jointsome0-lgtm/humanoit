import {riseTime,releaseTime} from '../plant/muscle-motors.js'
import {solve} from '../plant/muscle-plant.js'
import {recruit} from '../plant/muscle-recruit.js'

// Moving-base catch. No inputs from the motor platform or schedule.
// Coordinates: x left, z anterior. The measured pad displacement estimates
// *relative* velocity; the tangential speed for touchdown is not generally 0.

const g=9.81
const bound=(x,l,u)=>Math.min(u,Math.max(l,x))
const tauOf=b=>Math.sqrt(b.com[1]/g)
const ahead=(b,r,u,tau)=>b.com[2]+tau*(b.velocity[2]-u+b.H[0]/(b.total*b.com[1]))+.052*(b.q[5]-r.g.tilt)
const side=(b,w,tau)=>b.com[0]+tau*(b.velocity[0]-w-b.H[2]/(b.total*b.com[1]))-.065*b.q[4]
function stride(b,r,h,q,u,w,tau,vehicle,{whole,heels},adaptive){
 const {task:t}=r,{feet}=t,i=q.i,j=1-i,f=feet[i],base=feet[j],a=b.legs[j].ankle.p
 const sole=b.fit.sides[j],s=i?-1:1,d=q.front?1:-1,hip=b.fit.halfHip
 const Ez=ahead(b,r,vehicle,tau),Ex=side(b,w,tau)
 // A whole catch keeps the pressure law of `settle` on one foot. It
 // saturates at the same edge while the body escapes, but does not throw
 // a body that is already over this foot.
 const z=a[2]+(whole?bound(.047+2.25*(Ez-a[2]-.047),-.78*sole.heel,sole.toe):d>0?sole.toe:-.78*sole.heel)
 const x=a[0]+(whole?bound(2.3*(Ex-a[0]),-.70*sole.width,.70*sole.width):s*.70*sole.width)
 const pitch=(d>0 ? .20 : .05)
 t.tilt[0]=169*(r.g.tilt+pitch-b.q[5])-23.4*b.v[5]
 t.fz=b.total*((b.com[2]-z)/(tau*tau)-.052*t.tilt[0])
 t.tilt[2]=169*((d<0?s*.16:0)-b.q[4])-23.4*b.v[4]
 heels[i]=false
 base.p[0]=x;base.p[2]=z
 base.width=base.depth=.002
 for(const [k,a] of feet.entries()){
    const angle=-.14+(d>0?-.74:.38)
    const joint=b.legs[k].arm.id
    a.arm=144*(angle-b.q[joint])-21.6*b.v[joint]
 }
 const since=q.age-h-.03
 if(since<0)return
 // A collector was admitted on low load, not necessarily on clear air.
 // Urgent capture keeps its original simultaneous push-off and reach.
 if(q.free && q.swingAt===undefined){
   const pads=b.legs[i].pads,T=releaseTime
   const impulse=q.releaseImpulse
   q.releaseImpulse=0
   if(q.off && impulse===0 && f.normal===0 && pads.every(p=>p.p[1]>=b.ground)){
     q.swingAt=since
   }else{
     // Command a monotonically decreasing residual force, never more
     // than measured, through its actual line of action. Do not change
     // the support foot pressure law or the total load request.
     const force=Math.min(f.normal,(impulse??Infinity)/h,q.residual??Infinity)
     q.residual=force*Math.exp(-h/T)
     f.share=bound(q.residual/t.load,0,1)
     base.share=1-f.share
     if(f.share>0){
       for(const k of [0,2]){
         let m=0
         for(const p of pads)m+=p.force[1]*p.location[k]
         f.p[k]=m/f.normal
       }
     }
     // Match the deck rather than sweeping the loaded sole. Predict the
     // lowest marker at T with its own velocity. Seek a translation to
     // clear g*T^2/2 (one motor release time of free-fall distance).
     let low=Infinity
     for(const p of pads)low=Math.min(low,p.p[1]-b.ground+T*p.v[1])
     f.acc[0]=bound((w-f.point.v[0])/T,-42,42)
     f.acc[2]=bound((u-f.point.v[2])/T,-56,56)
     f.acc[1]=bound(g-2*low/(T*T),0,40)
     return
   }
 }
 const elapsed=since-(q.swingAt??0)
 if(d>0){
   // An early heel strike can roll the forefoot into the belt at
   // several radians per second. Align the sole *before* that collision.
   const ankle=b.legs[i].foot.w[0]
   f.turn[0]-=bound(680*f.pitch+19*ankle,-74,91)
 }
 // A foot that only follows a body already carried has time to be lifted.
 const horizon=q.free?tau:d>0?.17:.184,remain=Math.max(0,horizon-elapsed),reach=Math.max(.084,remain),growth=Math.exp(remain/tau)
 const Z=q.free?z+(Ez-z)*growth:z+(Ez-z)*growth+d*.045, X=x+(Ex-x)*growth+s*sole.width
 const excursion=Math.abs((Z-a[2])/b.fit.leg)
 const far=d<0?bound((0.415-excursion)/(.415-.34),0,1):0
 const tx=a[0]+s*bound(s*(X-a[0])+(whole?0:far*1.35*sole.width),1.5*hip,(2.4+far*.84)*hip)
 const tz=a[2]+bound(Z-a[2],-.52*b.fit.leg,.58*b.fit.leg)
 {
 const t=bound(elapsed/horizon,0,1),ht=.050
 f.acc[1]=bound(-8*ht/horizon**2+36*(36*(4*t*(1-t)*ht-f.point.p[1])-1.7*(f.point.v[1]-bound(4*(1-2*t)*ht/horizon,-.59,1.40))),-36,40)
 if(t>.54)f.acc[1]=Math.max(f.acc[1],bound(110*(-Math.sqrt(.14**2+22*Math.max(0,f.point.p[1]))-f.point.v[1]),-35,38))
 }
 f.acc[0]=bound((6*(tx-f.point.p[0])/reach-4*(f.point.v[0]-w))/reach,-42,42)
 // Match the protective knee acceleration cost in units of shortening.
 if(adaptive && q.off && !q.front && !q.free && f.acc[1]>0){
   const leg=b.legs[i],k=leg.knee.id,{knee}=t
   const {femur:a,shin:c}=leg.t
   const span=q=>Math.sqrt(a*a+c*c+2*a*c*Math.cos(q))
   // Positive flexion already in progress
   // shortens the leg; credit that motion before adding lift priority.
   {
     const angle=bound(b.q[k],0,Math.PI)
     const next=bound(angle+releaseTime*b.v[k],0,Math.PI)
     let gap=Infinity
     for(const p of leg.pads)gap=Math.min(gap,p.p[1]-b.ground)
     const loss=-releaseTime*b.v[1]-Math.max(0,gap)-(span(angle)-span(next))
     // One contraction rise time of free fall is the transition band.
     const d=bound(loss/(.5*g*riseTime*riseTime),0,1)
     // Continuous peak hold for this recovery. A later braking demand
     // can exhaust the gap even if lift-off was safe. Do not remove
     // clearance priority just because its own response opened the gap.
     q.liftRisk=Math.max(q.liftRisk??0,d*d*(3-2*d))
   }
   if(q.liftRisk>0 && b.q[k]+knee.ahead*b.v[k]<knee.limit){
     const lever=a*c*Math.sin(knee.limit)/span(knee.limit)
     f.weight=Math.hypot(f.weight,q.liftRisk*knee.weight/lever)
   }
 }
 f.acc[2]=bound((6*(tz-f.point.p[2])/reach-4*(f.point.v[2]-u))/reach,-56,56)
 if(d>0){
   // Bound speed by the remaining braking distance, not just the time.
   const v=f.point.v[2]-u
   const room=tz-f.point.p[2]-.012*v
   const ceiling=Math.sqrt(Math.max(0,2*36*room))
   f.acc[2]=Math.min(f.acc[2],bound(97*(ceiling-v),-56,56))
 }
}
function forecast(u,a,tau){
  if(u*a>=0)return u
  // An observed unloading ramp cannot keep moving at peak speed.
  // Integral of predicted platform speed times exp(-t/tau)/tau,
  // ending the extrapolation when velocity would reverse.
  return u+tau*a*(-Math.expm1(u/(tau*a)))
}
// Feet further from their normal stance than a forefoot lever cannot share
// an upright body. Neither law for two feet is made for such a stance.
function apart(b){
 const [l,d]=b.legs.map(l=>l.ankle.p)
 const wide=Math.max(0,Math.abs(l[0]-d[0])-2*b.fit.halfHip)
 return Math.hypot(wide,l[2]-d[2])>b.fit.sides[0].toe
}
function settle(b,r,u,w,tau,vehicle,active,h,quiet){
 const {whole,heels}=active
 const {task:t}=r,{feet}=t,[l,d]=feet,sole=b.fit.sides[0]
 const x=l.point.p[0]-d.point.p[0],z=l.point.p[2]-d.point.p[2]
 const X=d.point.p[0]+x*.5,Z=d.point.p[2]+z*.5
 const feed=(vehicle<0?0:1)*tau*vehicle
 const ex=side(b,w,tau)-X,ez=ahead(b,r,vehicle,tau)-Z+feed
 const px=X+2.3*ex,pz=Z-feed+2.25*ez
 const weight=4
 l.share=bound(.5+((px-X)*weight*x+(pz-Z)*z)/Math.max(.0001,weight*x*x+z*z),.015,.985)
 d.share=1-l.share
 const dx=bound(px-X-x*(l.share-.5),-.80*sole.width,.80*sole.width)
 const dz=bound(pz-Z-z*(l.share-.5),-.047-.75*sole.heel,sole.toe-.047)
 const pitch=bound(3*ez,-.24,.43),roll=bound(-3.8*ex,-.40,.40)
 t.tilt[0]=169*(r.g.tilt+pitch-b.q[5])-23.4*b.v[5]
 t.tilt[2]=169*(roll-b.q[4])-23.4*b.v[4]
 t.fx=b.total*((b.com[0]-px)/(tau*tau)+.065*t.tilt[2])
 t.fz=b.total*((b.com[2]-pz)/(tau*tau)-.052*t.tilt[0])
 for(const [i,f]of feet.entries()){
   const leg=b.legs[i],a=leg.ankle.p,omega=leg.foot.w
   f.p[0]=f.point.p[0]+dx
   f.p[2]=bound(f.point.p[2]+dz-bound(.72*f.pitch+.018*omega[0],-.04,.04),a[2]-.75*sole.heel,a[2]+sole.toe)
   // Wheel down from metatarsal contact. Pressure cannot act at the
   // descending end of a sole while that end is still in the air.
   // In a whole catch this ends once the landed heel has been down: with
   // the body on that ball, one degree of lift would only feed itself.
   if(leg.pads[0].force[1]+leg.pads[1].force[1]>0)heels[i]=true
   const slow=whole&&heels[i]?0:bound((f.pitch-.002)/.025,0,1)
   const toe=leg.toe.p[2]
   if(slow>0){
     f.p[2]+=slow*(toe+.004-f.p[2])
     f.turn[0]=bound(34*(-Math.sqrt(1.8+64*Math.max(0,f.pitch))-omega[0]),-100,146)
   }
   f.width=f.depth=.002
   if(!slow)f.turn[0]-=600*f.pitch+25*omega[0]
   f.forefoot=slow>.6
   const angle=-.14+(ez>0?-4.1:-8.2)*bound(ez,-.235,.235)
   f.arm=144*(angle-b.q[leg.arm.id])-21.6*b.v[leg.arm.id]
   f.acc[0]=bound(23*(w-f.point.v[0]),-30,30)
   f.acc[2]=bound(23*(u-f.point.v[2]),-30,30)
 }
 if(whole){
   // Share the intent to rise with the protective, loaded double support.
   // Only the vertical acceleration target changes. Ignore unloaded feet,
   // extrapolate neither deck schedule nor observations after this sample.
   const n=l.normal+d.normal,share=n>0?l.normal/n:0
   const dual=4*share*(1-share)
   const drift=tau*Math.hypot(b.velocity[0]-w,b.velocity[2]-u)
   const edge=ez>=0?sole.toe-.047:.047+.78*sole.heel
   const demand=(ex/sole.width)**2+(ez/edge)**2+(drift/sole.width)**2
   const ease=dual*Math.exp(-demand)
   active.response??=0
   const response=active.response+=-Math.expm1(-h/(.25*tau))*(ease-active.response)
   let top=Infinity
   for(const {hip,ankle,t:axis} of b.legs){
     const dx=hip.p[0]-ankle.p[0],dz=hip.p[2]-ankle.p[2]
     const leg=axis.shin+axis.femur
     const height=leg**2-2*axis.shin*axis.femur*(1-Math.cos(quiet.limit))
     const reach=Math.sqrt(Math.max(0,height-dx*dx-dz*dz))
     top=Math.min(top,b.q[1]+ankle.p[1]-hip.p[1]+reach)
   }
   const rise=b.total*bound(g+17*(17*(top-b.q[1])-1.7*b.v[1]),3,20)
   t.load+=response*(rise-t.load)
 }
}
// The unconstrained inverse-dynamics estimate often requires a hip moment
// larger than both flexors together. The requested opposite knee moment
// then pins the foot down. Project the unreachable part into the same
// task metric, keeping the existing pressure limits active. Request the
// revised moment through ordinary bounded 40-unit recruitment.
function feasible(sim,detect){
 const {s}=sim,{brain:r,operator}=s
 const period=120*s.substeps/s.commandHz
 const n=r.n,N=n.solution.length,h=1/s.commandHz
 const column=new Float64Array(N)
 s.operator=k=>{
   const feet=r.task.feet,w0=feet[0].weight,w1=feet[1].weight
   const u=operator(k),q=r.recovery
   // This priority belongs to the current inverse solve only.
   feet[0].weight=w0;feet[1].weight=w1
   if(k%period||!detect()||!q||!q.front||q.age<.025)return u
   const hip=n.legs[q.i].hip,deficit=n.error[hip]
   if(deficit<=1)return u
   const j=hip-6
   column.fill(0);column[j]=1
   solve(n.G,column,N)
   for(const i of n.fixed){
     const shift=column[i+16]
     for(let k=0;k<N;k++)column[k]-=n.dual[N*i+k]*shift
   }
   const x=deficit/column[j]
   for(let i=j;i<=j+2;i++)n.request[i+6]-=x*column[i]
   recruit(n,h)
   u.set(n.u)
   return u
 }
}
export function forward({s,tracker},enabled,external,supported){
 const r=s.brain,ext=r.adjust
 if(!ext||r.noStep||typeof ext.touch!=='function')return
 const {before,after}=ext,quiet=r.task.knee
 // A low last sample is not release. Keep the engine's touch detector
 // intact; integrate an independent normal impulse during collection.
 const sense=ext.sample
 ext.sample=function(b,dt){
   sense.call(this,b,dt)
   const q=s.brain.recovery
   if(q?.free && q.swingAt===undefined){
     let n=0
     for(const p of b.legs[q.i].pads)n+=p.force[1]
     q.releaseImpulse=(q.releaseImpulse??0)+dt*n
   }
 }
 let previousHeel,pivot,rest=0
 let slope=0,physical=0,shock=0,span=0
 let Ox=r.centerX,Oz=r.centerZ,u=0,w=0,active=null
 feasible({s},()=>active)
 const landed=ext.touch
 ext.touch=q=>{
   // A toe brushing a moving platform in early swing is an impact but
   // not a signal to put the whole body's weight on an ascending foot.
   if(active && (q.front||active.whole)) {
     const leg=s.body.legs[q.i],f=r.task.feet[q.i]
     if(leg.ankle.v[1]>.06&&f.normal<.50*s.body.total*g)return false
     if(f.normal===0&&leg.ankle.v[1]>0)return false
   }
   return landed(q)
 }
 ext.before=(b,r,h)=>{
   const tau=tauOf(b),a=-Math.expm1(-h/.012),prior=u
   u+=a*((r.centerZ-Oz)/h-u)
   slope+=-Math.expm1(-h/0.026)*((u-prior)/h-slope)
   const acc=(u-prior)/h
   span=span*Math.exp(-h/(2*tau))+u*h
   shock=Math.max(shock*Math.exp(-h/(3.4*tau)),Math.abs(acc))
   const growing=shock<g&&Math.sign(u)*acc>0.83*shock
   const sweeping=u*span>0&&Math.abs(span)>0.115*b.fit.leg
   // In a whole catch the deck may still be starting. A support that has
   // just started can stop as quickly; one that kept moving goes on.
   physical=u+0.8*(forecast(u,active?.whole?-Math.sign(u)*shock:slope,tau)-u)
   w+=a*((r.centerX-Ox)/h-w)
   if(r.goal||r.stage!=='idle')active=null
   // Rear margin of the divergent mode. Test two limits: ongoing
   // support motion, and a local extrapolation of the measured margin.
   // span is discounted travel of shared loaded pads, not an event clock.
   const heel=.78*b.fit.sides[0].heel
   const eta=b.com[2]-r.centerZ+heel+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))
   const rate=(eta-(previousHeel??eta))/h
   previousHeel=eta;pivot=r.centerZ
   const load=external?.()
   const lean=.052*(b.q[5]-r.g.tilt)
   const mixed=load&&load.z< -Math.max(.003,Math.abs(load.x))&&span>.047+heel&&
     eta-tau*u+lean<0&&eta+(.012+.034)*rate<0
   const alone=supported?.()
   const leaving=alone&&u>0&&rate<0&&eta+Math.min(ext.rebased()?lean:0,(.012+.034)*rate)<0
   const ride=enabled()&&Math.abs(u)>2*Math.abs(w)&&(growing||sweeping)
   if(!active&&(ride||mixed||leaving)&&!r.goal&&!r.recovery&&!r.steps&&!r.noStep&&r.stage==='idle'){
     const ez=ahead(b,r,u,tau)-r.centerZ-.047,sole=b.fit.sides[0]
     const limit=ez>0?sole.toe-.047:.047+.78*sole.heel
     const persistent=Math.abs(ez+tau*u)>.73*limit&&(u-prior)*Math.sign(u)>-.03*g*h
     if(mixed||leaving||(Math.abs(ez)>limit&&tau*Math.abs(u)>.53*limit&&(Math.abs(u)*tau>.186*b.fit.leg||persistent))){
       const i=side(b,w,tau)-r.centerX< -1e-6?1:0
       // Whoever asked for it, a rear step is one catch until the body
       // stands again. Pushes keep the ordinary monitors after landing.
       const whole=!!alone&&!mixed&&ez<=0
       active=r.recovery={moving:true,combined:!!mixed,whole,i,age:0,off:false,lateral:false,front:ez>0,heels:[false,false]}
       r.task.knee={ahead:.058,limit:.32,brake:.36,weight:.18}
       tracker.events.push({type:'translateZ',t:b.time,i,u,w})
     }
   }
   let calm=false
   if(active&&r.steps&&!r.recovery){
     const {feet}=r.task,{whole}=active,vehicle=whole?physical:u
     const Z=ahead(b,r,vehicle,tau),X=side(b,w,tau)
     // An offset CoP at the end of the contact region is available
     // only after activation. Project today using actual contact pressure.
     const front=Z>Math.max(...b.legs.map(l=>{
       if(!supported)return l.ankle.p[2]+b.fit.sides[0].distal
       let N=0,P=0
       for(const p of l.pads){N+=p.force[1];P+=p.force[1]*p.p[2]}
       const tip=Math.max(l.pads[4].p[2],l.pads[5].p[2])
       return N>0?tip-Math.max(0,tip-P/N)*releaseTime/(tau+releaseTime):tip
     }))
     const back=Z<Math.min(...b.legs.map(l=>l.ankle.p[2]-.70*b.fit.sides[0].heel))
     // Take a second step toward the escaped projection from the
     // *actual* supported end. The catching foot must already carry load.
     // In a whole catch the other foot also follows when the two are too
     // far apart, and an escaped body may release it while it still carries.
     const sole=b.fit.sides[0],a=b.legs[0].ankle.p,d1=b.legs[1].ankle.p
     const rear=Math.min(a[2],d1[2]),center=.5*(sole.toe-.78*sole.heel)
     const span=Math.abs(a[2]-d1[2])
     const project=ahead(b,r,0,tau)
     const separated=span>sole.distal+.78*sole.heel
     const follow=whole&&apart(b)&&(separated||project<=rear+center)
     const [l,d]=b.legs.map(l=>l.ankle.p),x=X-(l[0]+d[0])/2,z=Z-(l[2]+d[2])/2-.047
     if(front||back||follow){
       const i=(front?1:-1)*(l[2]-d[2])<0?0:1
       const bearing=feet[1-i].normal/(g*b.total)
       const free=bearing>.75&&feet[i].normal<.15*g*b.total
       if(free||whole&&(front||back)){
         r.recovery={moving:true,free:whole&&free&&!front&&!back,i,age:free?.03:0,off:false,lateral:false,front}
         tracker.events.push({type:'againZ',t:b.time,i,u,w})
       }
     }
     // Beyond the outer sole only a side step helps. With both feet
     // together that is an ordinary lateral loss, and has its own monitors.
     else if(whole&&Math.abs(x)>Math.abs(l[0]-d[0])/2+.70*b.fit.sides[0].width)active=null
     // The body stands when its capture point rests over the middle of
     // two loaded soles, measured in the frame of the deck.
     calm=whole&&!r.recovery&&!apart(b)&&Math.min(...feet.map(f=>f.normal))>.08*g*b.total&&
       Math.hypot(x,z)<b.fit.sides[0].width
   }
   rest=calm?rest+h:0
   if(!active||!r.steps)before(b,r,h)
   else if(supported)ext.transport(b,r,h)
 }
 ext.after=(b,r,h,step)=>{
   const tau=tauOf(b)
   // The feet are simply where the body now stands. Hand over between two
   // plans, before any observer stores its reference: the next wave meets
   // the first-stance law and its early request again.
   if(rest>tau/2){
     const [l,d]=b.legs.map(l=>l.ankle.p)
     r.centerX=(l[0]+d[0])/2;r.centerZ=(l[2]+d[2])/2
     ext.prepareBalance()
     r.steps=0;rest=0;r.task.knee=quiet;active=null
     tracker.wait=tracker.armed=false;tracker.quiet=0
     tracker.events.push({type:'stand',t:b.time})
   }
   after(b,r,h,step)
   // A new reference within the tick is a handover, not a lost margin.
   if(supported&&r.centerZ!==pivot)previousHeel=undefined
   Ox=r.centerX;Oz=r.centerZ
   if(!active)return
   if(step&&r.recovery){active.response=0;stride(b,r,h,step,u,w,tau,active.whole?physical:u,active,!!supported)}
   else if(r.steps)settle(b,r,u,w,tau,physical,active,h,quiet)
 }
}
