// Diagonal support translation, attached after ordinary stance/AP/ML.
// x left, z anterior. Metres, seconds, radians. This plans a single
// protective step. It doesn't change the motor or landing detector.
const g=9.81
const bound=(x,l,u)=>Math.min(u,Math.max(l,x))

// Momentum-adjusted capture projections in a frame travelling at vx,vz.
// Passing zero gives the world-frame projection used after landing.
function projection(b,r,tau,vx,vz){
  const inertia=b.total*b.com[1]
  return {
    x:b.com[0]+tau*(b.velocity[0]-vx-b.H[2]/inertia)-.065*b.q[4],
    z:b.com[2]+tau*(b.velocity[2]-vz+b.H[0]/inertia)+.052*(b.q[5]-r.g.tilt)
  }
}

function swing(b,r,h,step,tau,vx,vz){
  const {task:t}=r,{feet}=t,i=step.i,j=1-i,f=feet[i],base=feet[j],a=b.legs[j].ankle.p
  const sole=b.fit.sides[j],s=i?-1:1,d=step.front?1:-1,hip=b.fit.halfHip
  const D=projection(b,r,tau,vx,vz)
  // Start from the inner edge of the loaded sole. Counter-swing the
  // arms: knee lift and abduction together can produce substantial yaw.
  const x=a[0]+s*.70*sole.width
  const z=a[2]+.047+bound(1.8*(D.z-a[2]-.047),-.047-.78*sole.heel,sole.toe-.047)
  const pitch=bound(1.5*(D.z-z),-.20,.20)
  t.tilt[0]=169*(r.g.tilt+pitch-b.q[5])-23.4*b.v[5]
  t.fz=b.total*((b.com[2]-z)/(tau*tau)-.052*t.tilt[0])
  t.tilt[2]=169*(-s*.16-b.q[4])-23.4*b.v[4]
  base.p[0]=x;base.p[2]=z
  base.width=base.depth=.002
  for(const [k,foot] of feet.entries()){
    const angle=-.14+(d>0?-.55:.35)+(k?-1:1)*d*(-s)*.90
    const joint=b.legs[k].arm.id
    foot.arm=144*(angle-b.q[joint])-21.6*b.v[joint]
  }

  const elapsed=step.age-h-.03 // native unloading interval
  if(elapsed<0)return
  const horizon=d>0?.17:.184,remain=Math.max(0,horizon-elapsed)
  // Forecast both components about the same loaded pivot. Bound the
  // REQUEST relative to the other ankle. Actual travel isn't clipped.
  const growth=Math.exp(remain/tau)
  const X=x+(D.x-x)*growth+s*sole.width,Z=z+(D.z-z)*growth+d*.045
  const tx=a[0]+s*bound(s*(X-a[0]),1.8*hip,2*hip+.5*b.fit.leg)
  const tz=a[2]+bound(Z-a[2],-.52*b.fit.leg,.58*b.fit.leg)
  const {p,v}=f.point,reach=Math.max(.084,remain)
  f.acc[0]=bound((6*(tx-p[0])/reach-4*(v[0]-vx))/reach,-58,58)
  f.acc[2]=bound((6*(tz-p[2])/reach-4*(v[2]-vz))/reach,-56,56)

  // Clearance followed by braking against the measured closing speed.
  const phase=bound(elapsed/horizon,0,1),height=.050
  const rise=4*phase*(1-phase)*height
  const speed=bound(4*(1-2*phase)*height/horizon,-.59,1.40)
  f.acc[1]=bound(-8*height/horizon**2+36*(36*(rise-p[1])-1.7*(v[1]-speed)),-36,40)
  if(phase>.54){
    const approach=Math.sqrt(.14**2+22*Math.max(0,p[1]))
    f.acc[1]=Math.max(f.acc[1],bound(110*(-approach-v[1]),-35,38))
  }
}

function settle(b,r,tau,vx,vz){
  const {task:t}=r,{feet}=t,[l,d]=feet,sole=b.fit.sides[0],W=b.total*g
  const x=l.point.p[0]-d.point.p[0],z=l.point.p[2]-d.point.p[2]
  const X=d.point.p[0]+x*.5,Z=d.point.p[2]+z*.5
  // D' ≈ (D - pressure)/tau. Track the stance midpoint in WORLD
  // coordinates with pressure feedforward -tau*supportVelocity. Don't
  // lean into the full relative-velocity error while the base brakes.
  const D=projection(b,r,tau,0,0),ex=D.x-X,ez=D.z-Z
  const px=X-tau*vx+2.3*ex,pz=Z-tau*vz+2.25*ez
  // Project once onto the measured stance line, favouring the narrower
  // lateral lever. Use the sole for the residual in both directions.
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

  const ap=bound(Math.abs(vz)/Math.max(.001,Math.abs(vx)),0,1)
  const carrying=bound(Math.min(l.normal,d.normal)/(.25*W),0,1)
  for(const [i,f] of feet.entries()){
    const leg=b.legs[i],a=leg.ankle.p,omega=leg.foot.w
    const brake=bound(.72*f.pitch+.018*omega[0],-.04,.04)
    f.p[0]=f.point.p[0]+dx
    f.p[2]=bound(f.point.p[2]+dz-brake,a[2]-.75*sole.heel,a[2]+sole.toe)
    f.width=f.depth=.002
    f.turn[0]=bound(-560*f.pitch-35*omega[0],-140,140)
    if(f.pitch<-.025)f.p[2]=a[2]-.70*sole.heel
    f.forefoot=false
    if(f.pitch>.025)f.p[2]=leg.toe.p[2]
    const angle=-.14+(ez>0?-4.1:-8.2)*bound(ez,-.235,.235)
    f.arm=144*(angle-b.q[leg.arm.id])-21.6*b.v[leg.arm.id]

    // A trailing foot that floats during transfer should not drift away.
    // Position feedback fades under load; the velocity target follows
    // the shared patch rather than freezing a foot in world space.
    const free=bound(1-f.normal/(.25*W),0,1)*bound(feet[1-i].normal/(.60*W),0,1)
    const s=i?-1:1,other=feet[1-i].point.p
    const tx=other[0]+s*(2*b.fit.halfHip+.06+tau*Math.abs(vx))
    const tz=other[2]+s*bound(vx/.09,-1,1)*1.8*tau*vz*ap
    const ax=bound(30*(vx-f.point.v[0])+free*240*(tx-f.point.p[0]),-37,37)
    const az=bound(30*(vz-f.point.v[2])+free*240*(tz-f.point.p[2]),-37,37)
    // Opposed tangential requests perpendicular to the stance line
    // counter residual yaw only while both feet actually carry weight.
    const twist=bound(35*(b.q[3]+.17*b.v[3]),-40,40)*carrying*s
    f.acc[2]=bound(az-twist*x,-40,40)
    f.acc[0]=bound(ax+twist*z,-40,40)
  }
}

export function oblique({s,tracker},enabled){
  const r=s.brain,ext=r.adjust
  if(!ext||r.noStep||typeof ext.touch!=='function')return
  const {before,after}=ext
  let lastX=r.centerX,lastZ=r.centerZ,vx=0,vz=0,active=false
  ext.before=(b,r,h)=>{
    // Native followSupport has already transported the centre by shared
    // loaded pads. Exclude the discontinuity of a landing reset.
    const tau=Math.sqrt(b.com[1]/g),a=-Math.expm1(-h/.012)
    vx+=a*((r.centerX-lastX)/h-vx)
    vz+=a*((r.centerZ-lastZ)/h-vz)
    if(r.goal||r.stage!=='idle')active=false
    if(active&&r.steps&&!r.recovery&&Math.hypot(vz,vx,...b.velocity)<.045&&
       Math.hypot(b.com[0]-r.centerX,b.com[2]-r.centerZ-.047)<.025&&
       r.task.feet.every(f=>f.normal>.2*g*b.total))active=false

    // Require both real transport components AND two-axis imbalance.
    // Leave weak, axial, commanded and ongoing recoveries alone.
    const speed=Math.hypot(vz,vx)
    if(!active&&enabled()&&!r.goal&&!r.recovery&&!r.steps&&!r.noStep&&r.stage==='idle'&&
       Math.min(Math.abs(vz),Math.abs(vx))>.08*speed&&tau*speed>.186*b.fit.leg){
      const D=projection(b,r,tau,vx,vz),sole=b.fit.sides[0]
      const ex=D.x-r.centerX,ez=D.z-r.centerZ-.047
      const limit=ez>0?sole.toe-.047:.047+.78*sole.heel
      const margin=b.fit.halfHip+sole.width
      if(Math.abs(ez)>.5*limit&&Math.abs(ex)>.45*sole.width&&
         Math.hypot(ex/margin,ez/limit)>1){
        active=true
        const i=ex<0?1:0
        r.recovery={i,age:0,off:false,lateral:false,front:ez>0}
        r.task.knee={ahead:.058,limit:.32,brake:.36,weight:.18}
        tracker?.events?.push({type:'oblique',t:b.time,i,vx,vz})
      }
    }
    // During handover, avoid issuing a competing stationary-frame retry.
    if(!active||!r.steps)before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    lastX=r.centerX;lastZ=r.centerZ
    if(!active)return
    const tau=Math.sqrt(b.com[1]/g)
    r.task.tilt[1]=-196*b.q[3]-23*b.v[3]
    if(step&&r.recovery)swing(b,r,h,step,tau,vx,vz)
    else if(r.steps)settle(b,r,tau,vx,vz)
  }
}
