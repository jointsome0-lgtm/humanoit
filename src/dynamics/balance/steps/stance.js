// Combine learned design rules in one double support response.
// External motion enters only through measured transport and the resulting mechanics.

const g=9.81, rise=.012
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
function geometry(b,r,x,z,h){
  const tau=Math.sqrt(b.com[1]/g),sole=b.fit.sides[0],my=b.total*b.com[1]
  const center=(sole.toe+.50*(sole.distal-sole.toe)-.78*sole.heel)*.5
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
function steer(b,r,state,motor,h){
  const {x,z,X,Z,dx,dz,tau,fore,rear,center}=state
  const t=r.task,[left,right]=t.feet,sole=b.fit.sides[0],L=b.fit.leg
  const px=2.6*dx-tau*(x.instant+(x.instant*x.a>0?.043*x.a:0))
  const pz=bound(2.4*(dz-(z.fast>0?.225:.16)*z.fast),-rear,1.4*fore)
  const pitch=bound(5.6*(dz-(z.slow<0?.15:.24)*z.slow),-.72,.50)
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
  const load=g+21*(21*(target-b.q[1])-1.65*(b.v[1]+speed))
  t.load=b.total*bound(load,2,20)
}

export function balance(sim,enabled){
  const {s}=sim,r=s.brain,ext=r.adjust
  if(!ext||r.noStep||typeof ext.touch!=='function')return
  const motor={pitch:0,roll:0}
  const {operator}=s,{before,after}=ext,senseX=observer(),senseZ=observer()
  let anchorX=r.centerX,anchorZ=r.centerZ,active=null,gate
  s.operator=k=>{
    const u=operator(k)
    // Same held bounded recruitment. Do not add the older delayed stretch
    // response on top of this moving-base predictor (as in torque).
    return active?r.n.u:u
  }
  ext.before=(b,r,h)=>{
    const x=senseX(r.centerX-anchorX,h),z=senseZ(r.centerZ-anchorZ,h)
    gate=r.noStep
    const quiet=enabled()&&!gate&&!r.steps&&!r.recovery&&!r.goal&&r.stage==='idle'
    active=quiet?geometry(b,r,x,z,h):null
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
