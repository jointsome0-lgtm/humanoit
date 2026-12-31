// Lateral catch for a translating support. Install after the stance controller.
// Only changes a step request and task-space objectives; the native muscle
// predictor, excitation holds, activation dynamics, contact and step detector
// are unchanged. All distances in metres. Gains are synthetic lab heuristics.
const g=9.81
const clip=(x,a,b)=>Math.max(a,Math.min(b,x))
const lateral=(b,tau,u)=>b.com[0]+tau*(b.velocity[0]-u-b.H[2]/(b.total*b.com[1]))-.065*b.q[4]
const foreAft=(b,r,tau)=>b.com[2]-r.centerZ-.047+
  tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))+.052*(b.q[5]-r.g.tilt)

function catchStep(b,r,h,step,tau,u,D){
  const {task:t}=r,i=step.i,side=i?-1:1,sole=b.fit.sides[i]
  const f=t.feet[i],other=t.feet[1-i],anchor=other.point.p[0]
  // Use the inner edge of the opposite foot while releasing the falling side.
  other.p[0]=anchor+side*sole.width*.75
  other.width=.002
  t.tilt[2]=169*(-side*.22-b.q[4])-23.4*b.v[4]

  // Native protective-step phase only. Forecast the divergent component
  // about the loaded pivot; both feet should eventually move at measured
  // support speed. Saturate the request, not the actual foot excursion.
  const elapsed=step.age-h-.030
  if(elapsed<0)return
  const remaining=Math.max(0,.18-elapsed),reach=Math.max(.111,remaining)
  const target=(D-other.p[0])*Math.exp(remaining/tau)+other.p[0]+side*sole.width
  const hips=2*b.fit.halfHip
  const x=anchor+side*clip(side*(target-anchor),hips+.03,hips+.5*b.fit.leg)
  f.acc[0]=clip((6*(x-f.point.p[0])/reach-4*(f.point.v[0]-u))/reach,-58,58)

  // Normally align the foot centres. If the supporting heel rises, its
  // controller changes pivot to the toes: matching that pivot as if it
  // were the centre can land the swing foot too far ahead of the body.
  const z=other.forefoot
    ? r.centerZ+clip(foreAft(b,r,tau),-.10,.10)+.5*(sole.toe-.78*sole.heel)
    : other.point.p[2]
  f.acc[2]=clip((6*(z-f.point.p[2])/reach-4*f.point.v[2])/reach,-35,35)
}

function settle(b,r,tau,u,D){
  const {task:t}=r,{feet}=t,[l,d]=feet
  const sole=b.fit.sides[0],W=b.total*g
  // Brake across the actual split stance. Move pressure inside a foot
  // only for the residual beyond the line between planted centres.
  const a=l.point.p[0],c=d.point.p[0],centre=.5*(a+c)
  const aim=centre+2.1*(D-centre),edge=sole.width*.75
  const offset=clip(aim-clip(aim,c,a),-edge,edge)
  l.share=clip((aim-c-offset)/Math.max(.001,a-c),.005,.995)
  d.share=1-l.share
  t.fx=b.total*(b.com[0]-aim)/(tau*tau)
  const mid=r.centerZ+.047,E=foreAft(b,r,tau)
  const pitch=clip(4*E,-.32,.32),pz=mid+clip(2.5*E,-.09,.106)
  t.tilt[0]=169*(r.g.tilt+pitch-b.q[5])-23.4*b.v[5]
  t.fz=b.total*((b.com[2]-pz)/(tau*tau)-.052*t.tilt[0])
  for(const [i,f] of feet.entries()){
    const leg=b.legs[i],w=leg.foot.w
    const brake=clip(.72*f.pitch+.018*w[0],-.04,.04)
    f.p[2]=clip(pz-brake,leg.ankle.p[2]-.75*sole.heel,leg.ankle.p[2]+sole.toe)
    f.p[0]=f.point.p[0]+offset
    f.width=f.depth=.002
    f.turn[0]-=600*f.pitch+25*w[0]
    const angle=-.14+(pitch>0?-1.9:-3.4)*pitch
    f.arm=144*(angle-b.q[leg.arm.id])-21.6*b.v[leg.arm.id]
    f.acc[0]=clip(25*(u-f.point.v[0]),-30,30)
    // A trailing foot can lift again during handover and drift far
    // behind. Bring it alongside while it is actually unloaded.
    const free=clip(1-f.normal/(.08*W),0,1)
    f.acc[2]=free*clip(360*(feet[1-i].point.p[2]-f.point.p[2])-34*f.point.v[2],-32,32)
  }
}

export function lateralStep({s},enabled){
  const r=s.brain,ext=r.adjust
  if(!ext||r.noStep||typeof ext.touch!=='function')return
  const {before,after}=ext
  let lastX=r.centerX,lastZ=r.centerZ,u=0,w=0,shock=0,active=false
  ext.before=(b,r,h)=>{
    // The core transports centre by shared loaded pads before this hook.
    // Subtract the position AFTER the previous plan, not a landing reset.
    const tau=Math.sqrt(b.com[1]/g),alpha=-Math.expm1(-h/.016),old=u
    u+=alpha*((r.centerX-lastX)/h-u)
    w+=alpha*((r.centerZ-lastZ)/h-w)
    shock=Math.max(shock*Math.exp(-h/tau),Math.abs(u-old)/h)
    if(r.goal||r.stage!=='idle')active=false
    // Return to the ordinary controller on a real two-foot settlement.
    if(active&&r.steps&&!r.recovery&&Math.hypot(u,w,...b.velocity)<.045&&
       r.task.feet.every(f=>f.normal>.2*g*b.total))active=false
    if(!active&&enabled()&&!r.goal&&!r.recovery&&!r.steps&&!r.noStep&&r.stage==='idle'&&
       Math.abs(u)>2*Math.abs(w)&&shock<g){
      const relative=lateral(b,tau,u)-r.centerX
      const margin=b.fit.halfHip+b.fit.sides[0].width
      const sweep=Math.abs(tau*u),debt=Math.abs(relative+tau*u)
      // Fast support: do not wait for the absolute capture point to
      // escape. Slower support: allow double support to absorb the motion
      // until meaningful debt accumulates, unless it is already slowing.
      const fast=sweep>Math.min(1.36*margin,.225*b.fit.leg)
      const sustained=debt>Math.min(.76*margin,.126*b.fit.leg)&&Math.sign(u)*(u-old)>-.025*g*h
      if(Math.abs(relative)>margin&&sweep>.45*margin&&(fast||sustained)){
        active=true
        r.recovery={moving:true,i:relative>0?0:1,age:0,off:false,lateral:true,front:false}
        r.task.knee={ahead:.058,limit:.30,brake:.34,weight:.18}
      }
    }
    // During split support use the moving-frame brake instead of
    // requesting a retry from the previous stationary-frame monitor.
    if(!active||!r.steps)before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    lastX=r.centerX;lastZ=r.centerZ
    if(!active)return
    const tau=Math.sqrt(b.com[1]/g),D=lateral(b,tau,u)
    if(step&&r.recovery)catchStep(b,r,h,step,tau,u,D)
    else if(r.steps)settle(b,r,tau,u,D)
  }
}
