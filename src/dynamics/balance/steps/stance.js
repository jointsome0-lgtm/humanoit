// Combine learned design rules in one double support response.
// External motion enters only through measured transport and the resulting mechanics.

import {riseTime as rise,releaseTime} from '../plant/muscle-motors.js'

const g=9.81
const bound=(x,a,b)=>Math.max(a,Math.min(b,x))

// Velocity of the common loaded patch; a second pole gives an acceleration
// estimate. Only patch displacements BETWEEN plans count, not a landing reset.
function observer(){
  let v=0,a=0,slow=0,fast=0
  return (travel,h)=>{
    const k=-Math.expm1(-h/rise)
    const change=k*(travel/h-v)
    v+=change
    a+=k*(change/h-a)
    slow+=-Math.expm1(-h/.050)*(travel/h-slow)
    fast+=-Math.expm1(-h/.006)*(travel/h-fast)
    return {v,a,slow,fast,instant:travel/h}
  }
}

const pitchInertia=.052,rollInertia=.065
function geometry(b,r,x,z,h,fresh){
  const tau=Math.sqrt(b.com[1]/g),sole=b.fit.sides[0],my=b.total*b.com[1]
  const dual=fresh?1/(1+(tau*Math.hypot(x.v,z.v)/sole.width)**2):0
  const center=(sole.toe+.50*(1+dual)*(sole.distal-sole.toe)-.78*sole.heel)*.5
  const X=b.com[0]-r.centerX,Z=b.com[2]-r.centerZ-center
  const dx=X+tau*(b.velocity[0]-b.H[2]/my)-rollInertia*b.q[4]
  const dz=Z+tau*(b.velocity[2]+b.H[0]/my)+pitchInertia*(b.q[5]-r.g.tilt)
  const rear=center+.78*sole.heel,fore=sole.toe-center
  const reachX=b.fit.halfHip*.90+.85*sole.width+rollInertia*.55
  const reachZ=fore+.65*(sole.distal-sole.toe)
  const lateral=dx-h*x.v,ap=dz-h*z.v
  if(Math.abs(lateral)>reachX||ap< -rear-pitchInertia*.72||ap>reachZ+pitchInertia*.50)return null
  return {x,z,X,Z,dx,dz,rear,fore,tau,center}
}
// Only while balancing on a pair of feet. If the leading leg unloads,
// it can outrun its support before pressure returns. Track the measured
// contact velocity and ease clearance towards zero over one release.
// A deliberate recovery step owns its own swing and never runs this law.
function follow(b,i,f,x,z){
  const low=bound(1-f.normal/(.24*(b.total*g)),0,1)
  if(!low)return
  const ankle=b.legs[i].ankle,other=b.legs[1-i].ankle
  const lead=ankle.p[2]-other.p[2],rate=ankle.v[2]-other.v[2]
  const projected=lead+releaseTime*rate
  const width=b.fit.sides[0].width
  const ahead=bound((projected-width*.5)/width,0,1)
  if(!ahead)return
  const gain=low*low*(3-2*low)*ahead*ahead*(3-2*ahead)
  const {p,v}=f.point
  f.acc[0]+=gain*bound((x.v-v[0])/rise,-42,42)
  f.acc[2]+=gain*bound((z.v-v[2])/rise,-42,42)
  const clearance=p[1]-b.ground+2*releaseTime*v[1]
  f.acc[1]+=gain*bound(-clearance/(releaseTime*releaseTime)-f.acc[1],-2*g,2*g)
}

function steer(b,r,state,motor,h){
  const {x,z,X,Z,dx,dz,tau,fore,rear,center}=state
  const t=r.task,[left,right]=t.feet,sole=b.fit.sides[0],L=b.fit.leg
  const px=2.6*dx-tau*(x.instant+(x.instant*x.a>0?.043*x.a:0))
  const w=motor.blend,transport=z.fast+w*(z.slow-z.fast)
  const pz=bound(2.4*(dz-(z.fast>0?.225:.16)*transport)-w*.014*z.a,-rear,1.4*fore)
  const pitch=bound((5.6-3.5*w)*(dz-(z.slow<0?.15:.24)*z.slow),-.72,.50)
  const shock=(x.a/g)**6
  const roll=bound(-4.25*(dx-.23*x.v),-.55,.55)/Math.sqrt(1+shock)
  const slow=(q,v,a,c)=>q+-Math.expm1(-h/(q*(v-q)<0?c:a))*(v-q)
  motor.pitch=slow(motor.pitch,pitch,.001,.16)
  motor.roll=slow(motor.roll,roll,.05,.15)
  const hipMargin=l=>b.q[l.hip.id]+.034*b.v[l.hip.id]+.685
  t.tilt[0]=169*(r.g.tilt+motor.pitch-b.q[5])-23.4*b.v[5]-220*Math.min(0,hipMargin(b.legs[0]),hipMargin(b.legs[1]))
  t.tilt[2]=169*(motor.roll-b.q[4])-23.4*b.v[4]

  const free=.076+Math.min(.17,.05*shock)+.07*Math.abs(x.a)/(Math.abs(x.a)+3)
  const floor=l=>free+.076*bound((l.hip.v[1]-b.v[1])/b.fit.halfHip,0,1.5)
  const base=right.point.p[0],span=left.point.p[0]-base
  const side=.90*sole.width,offset=bound(.55*px,-side,side)
  const share=bound((r.centerX+px-base-offset)/span,floor(b.legs[0]),1-floor(b.legs[1]))
  t.fx=b.total*((X-(base+span*share+offset-r.centerX))/(tau*tau)+rollInertia*t.tilt[2])
  t.fz=b.total*((Z-pz)/(tau*tau)-pitchInertia*t.tilt[0])

  let target=Infinity,speed=0
  for(let i=0;i<2;i++){
    const f=t.feet[i],l=b.legs[i],omega=l.foot.w
    f.share=i?1-share:share
    const arm=offset+.008*omega[2]+.30*(f.roll-bound(f.roll,-.016,.016))
    const tip=f.pitch-bound(f.pitch,-.005,.005)
    const brake=pz>fore&&tip<0?0:bound(.8*(tip+.035*omega[0]*Math.min(1,Math.abs(tip)/.005)),-.055,.055)
    f.p[0]=f.point.p[0]+bound(arm,-side,side)
    f.p[2]=r.centerZ+center+bound(pz-brake,-rear,sole.distal-center)
    f.width=.001
    f.depth=.001
    f.forefoot=f.p[2]>l.toe.p[2]
    f.turn[0]-=(600*f.pitch+25*omega[0])
    const angle=-.14+(motor.pitch>0?-1.9:-3.4)*motor.pitch
    f.arm=144*(angle-b.q[l.arm.id])-21.6*b.v[l.arm.id]
    f.acc[0]=x.a
    f.acc[2]=z.a
    if(motor.adaptive)follow(b,i,f,x,z)

    // If the pelvis rolls the high hip sets the bilateral reach limit.
    // Symmetric legs meet at the same limit; no correction to pose.
    const ax=l.hip.p[0]-l.ankle.p[0],az=l.hip.p[2]-l.ankle.p[2]
    const legY=Math.sqrt(Math.max(.05,L*L-ax*ax-az*az))
    const reach=legY+l.ankle.p[1]-(l.hip.p[1]-b.q[1])-.002
    if(reach<target){
       target=reach
       speed=l.hip.v[1]-b.v[1]+(ax*(l.hip.v[0]-l.ankle.v[0])+az*(l.hip.v[2]-l.ankle.v[2]))/legY
    }
  }
  const load=g+21*(21*(target-b.q[1])-1.65*(b.v[1]+speed))+w*Math.tanh(8.2*(z.fast-b.velocity[2])+0.18*z.a)
  // On resuming stance, avoid accelerating a bilateral rise twice.
  // Estimate leg extension from knee motion, not from pelvis height
  // during a toe pivot. One relaxed-knee reserve per pendulum time
  // suffices for the full blend. Either shortening leg releases it.
  if(motor.bias===undefined){
    let lead=1
    for(const {knee,t} of b.legs){
      const a=t.femur,c=t.shin,theta=b.q[knee.id]
      const L=Math.sqrt(a*a+c*c+2*a*c*Math.cos(theta))
      const v=-a*c*Math.sin(theta)*b.v[knee.id]/L
      const reserve=a+c-Math.sqrt(a*a+c*c+2*a*c*Math.cos(r.task.knee.limit))
      lead=reserve>0?Math.min(lead,v*tau/reserve):0
    }
    // Bias / 21² is a transient reference-height offset. Do not
    // filter the feedback, alter measured forces or prescribe velocity.
    motor.bias=Math.max(0,load-g)*Math.max(0,lead)
  }
  t.load=b.total*bound(load-motor.bias,2,20)
  // Reuse the stable double-support time scale of the catch.
  motor.bias*=Math.exp(-2*h/tau)
}

export function balance(sim,enabled,adaptive){
  const {s}=sim,r=s.brain,ext=r.adjust
  if(!ext||r.noStep||typeof ext.touch!=='function')return
  const motor={pitch:0,roll:0,bias:0,adaptive,blend:0}
  let fresh=false
  ext.prepareBalance=()=>{fresh=true;motor.bias=undefined}
  ext.rebased=()=>fresh
  const {operator}=s,{before,after}=ext,senseX=observer(),senseZ=observer()
  let anchorX=r.centerX,anchorZ=r.centerZ,active=null,gate
  s.operator=k=>{
    const u=operator(k)
    // Same held bounded recruitment. Do not add the older delayed stretch
    // response on top of this moving-base predictor (as in torque).
    return active?r.n.u:u
  }
  ext.transport=(b,r,h)=>{
    const x=senseX(r.centerX-anchorX,h),z=senseZ(r.centerZ-anchorZ,h)
    if(!adaptive)return {x,z}
    const foot=b.fit.sides[0],tau=Math.sqrt(b.com[1]/g)
    const demand=Math.abs(z.a)*tau*tau/(foot.distal+foot.heel)
    const cost=motor.effort=Math.max(demand,(motor.effort||0)*Math.exp(-h/0.11))
    const speed2=z.fast*z.fast
    const drive=speed2/(speed2+0.004**2)*Math.exp(-(cost**4))
    const tonic=motor.tonic||0
    motor.tonic=tonic-Math.expm1(-h/0.14)*(drive-tonic)
    const activation=bound((motor.tonic-0.1)/(0.55-0.1),0,1)
    motor.blend=activation*activation*(3-2*activation)
    return {x,z}
  }
  ext.before=(b,r,h)=>{
    const {x,z}=ext.transport(b,r,h)
    gate=r.noStep
    const quiet=enabled()&&!gate&&!r.steps&&!r.recovery&&!r.goal&&r.stage==='idle'
    if(!quiet)fresh=false
    active=quiet?geometry(b,r,x,z,h,fresh):null
    if(!active)motor.bias=0
    if(active)r.noStep=true
    before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    anchorX=r.centerX;anchorZ=r.centerZ
    if(!active){motor.pitch=b.q[5]-r.g.tilt;motor.roll=b.q[4];return}
    r.noStep=gate
    steer(b,r,active,motor,h)
  }
}
