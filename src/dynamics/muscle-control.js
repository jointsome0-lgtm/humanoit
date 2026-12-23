import {size,sides,vector} from './muscle-body.js'
import {clamp} from '../math/mesh.js'
import {nerve,activate} from './muscle-feedback.js'

const pd=(x,v,k,d=1.8)=>k*(k*x-d*v)
const gravity=9.81
const relaxed=.14

// Extension protection is a force objective, not an angular stop.
// Angles in radians. Running needs a larger margin before impact.
function kneeReflex(mode){
  if(mode==='run')return {ahead:.055,limit:.28,brake:.32,weight:.18}
  if(mode==='walk')return {ahead:.044,limit:.19,brake:.23,weight:.36}
  return {ahead:.040,limit:relaxed,brake:relaxed,weight:.18}
}
export function stanceBrain(b,g){
  const feet=b.legs.map(()=>({
    p:vector(),J:vector(3*size),point:{p:vector(),v:vector(),b:vector()},acc:vector(),turn:vector(),
    weights:[.14,.12,.14],weight:1,share:0
  }))
  const task={feet,run:g.mode==='run',knee:kneeReflex(g.mode),weights:[.58,g.mode==='run'?.15:.19,.58],
    tilt:vector(),fx:0,fz:0,load:0}
  return {task,g,n:nerve(b),stage:g.mode==='raise'?'shift':'idle',elapsed:0,steps:0,centerX:0,centerZ:0,recovery:null}
}

function orient(leg,t){
  const [x,y,z]=leg.foot.axes
  t.pitch=Math.atan2(-z[1],y[1]);t.yaw=Math.atan2(-x[2],x[0]);t.roll=Math.asin(x[1])
  t.normal=0
  for(const p of leg.pads)t.normal+=p.force[1]
}
function orientFoot(leg,t,acceleration){
  const w=leg.foot.w
  t.turn[0]=acceleration
  t.turn[1]=pd(-t.yaw,w[1],11)
  t.turn[2]=pd(-t.roll,w[2],20)
}

function pivot(t,leg,a){
  const [l,r,f,g]=leg.pads
  const pair=(x,y,u,v)=>.5*((1-a)*(x+y)+a*(u+v))
  for(let k=0;k<3;k++){
    t.point.p[k]=pair(l.p[k],r.p[k],f.p[k],g.p[k])
    t.point.b[k]=pair(l.b[k],r.b[k],f.b[k],g.b[k])
    t.point.v[k]=pair(l.v[k],r.v[k],f.v[k],g.v[k])
  }
  for(let k=0;k<3*size;k++)t.J[k]=pair(l.J[k],r.J[k],f.J[k],g.J[k])
}
function posture(b,s,pitch,roll=0){
  const {q,v}=b
  const {tilt}=s.task
  tilt[0]=pd(pitch-q[5],v[5],12)
  tilt[1]=pd(-q[3],v[3],9)
  tilt[2]=pd(roll-q[4],v[4],13)
}

export function neutral(b,pitch,knee=relaxed){
  const {q,fit}=b
  q[5]=pitch
  for(const i of sides){
    q[i+2]=pitch+.49*knee;q[i+3]=knee;q[i+4]=-.51*knee
    q[i+7]=-.14
  }
  q[1]=fit.sides[0].sole+fit.sides[0].femur*Math.cos(.49*knee)+fit.sides[0].shin*Math.cos(.51*knee)
}
function still(b,s,h){
  const {com:c,velocity:v,q,fit,total}=b
  const {task,stage,g}=s
  const {feet}=task
  const {toe,distal}=fit.sides[0]
  const x=s.centerX,z=s.centerZ
  // Roll onto the ball before rising. On descent, unwind the pitch
  // sooner than the forward lean, keeping the load on the metatarsals
  // until both heels are close to the floor.
  const rising=stage==='rise',lowering=stage==='lower'
  const up=rising?smooth(s.elapsed/.24):stage==='hold'?1:0
  const down=smooth(s.elapsed/.36)
  // Transfer load gradually, even on a short foot. Leave at least
  // half the fitted ball-to-toe lever for balance corrections at the top.
  const target=toe+Math.min(.027,.45*(distal-toe))
  const shift=.047+smooth((s.elapsed+h)/.45)*(target-.047)
  const descent=target-(target-.5*toe)*smooth(s.elapsed/.55)
  const aim=stage==='idle'?.047:stage==='shift'?shift:lowering?descent:target
  const pitch=lowering?s.angle*(1-down)+.005*down:.36*up
  const mean=(feet[0].pitch+feet[1].pitch)*.5
  const desiredTilt=g.tilt+1.5*(c[2]-z-.047)
  posture(b,s,desiredTilt)
  s.elapsed+=h
  if(stage==='shift'&&c[2]-z>toe-.008&&Math.abs(v[2])<.08){s.stage='rise';s.elapsed=0}
  if(stage==='rise'&&mean>.31){s.stage='hold';s.elapsed=0}
  if(stage==='hold'&&s.elapsed>.80){s.stage='lower';s.elapsed=0;s.angle=mean}
  if(lowering&&mean<.006&&c[2]-z<toe-.021)s.stage='idle'
  const ax=pd(x-c[0],v[0],3,1.57)
  const az=pd(z+aim-c[2],v[2],3,2.45)
  // Leaning to load the forefoot shortens the effective vertical leg.
  // Include the measured shortening rate in the vertical force reflex
  // instead of keeping the knees bent throughout the lift.
  let travel=0,shortening=0
  for(const l of b.legs){
    const d=l.hip.p[2]-l.ankle.p[2]
    travel+=.25*d*d/fit.leg
    shortening+=.5*d*(l.hip.v[2]-l.ankle.v[2])/fit.leg
  }
  const height=.5*(b.legs[0].ankle.p[1]+b.legs[1].ankle.p[1])+fit.leg-.10*relaxed**2-1.13*travel
  const rate=toe*clamp(5*(pitch-mean),-.65,.65)
  const ay=pd(height-q[1],v[1]-rate+shortening,21,1.65)
  task.load=total*clamp(gravity+ay,2,20)
  task.fx=total*ax;task.fz=total*az
  const cop=c[0]-c[1]*ax/gravity
  const left=b.legs[0].ankle.p[0],right=b.legs[1].ankle.p[0]
  const share=clamp((cop-right)/(left-right),.13,.87)
  for(let i=0;i<2;i++){
    const foot=feet[i],leg=b.legs[i]
    foot.share=i?1-share:share
    const fore=lowering?mean>.020:up>0
    const w=lowering?smooth((mean-.012)/.05):rising?smooth(s.elapsed/.12):fore?1:0
    pivot(foot,leg,.5+.5*w)
    foot.p.set(foot.point.p)
    foot.p[2]+=.010+.012*w
    foot.width=.030;foot.depth=.094-.075*w;foot.yaw=.038
    // On the ball, pressure behind the metatarsal hinge cannot
    // maintain a loaded toe. Limit the predicted moment, not the foot.
    if(fore&&w>.9){
      const lever=foot.p[2]-leg.toe.p[2]
      foot.depth=Math.min(foot.depth,Math.max(.003,lever-.0006))
    }
    foot.acc.fill(0)
    foot.forefoot=fore
    foot.toe=-pd(pitch-foot.pitch,leg.foot.w[0],10.5)-12*leg.toe.w[0]
    const j=sides[i]+7
    foot.arm=pd(-.14-q[j],b.v[j],12)
    orientFoot(leg,foot,pd(pitch-foot.pitch,leg.foot.w[0],10.5))
  }
}

const smooth=u=>{u=clamp(u,0,1);return u*u*(3-2*u)}
export function movingStart(b,s){
  if(s.g.mode==='run')return runStart(b,s)
  const {g}=s,{q,v,fit}=b
  const speed=g.speed
  const t=fit.sides[0]
  q[0]=.02;q[5]=g.tilt
  v[2]=speed*.84;v[0]=-.02
  q[7]=-.051;q[8]=g.tilt+.24;q[9]=.57;q[10]=-.33
  q[13]=-.17
  v[8]=-speed/fit.leg;v[10]=v[8];v[13]=2.05
  q[15]=.04;q[16]=g.tilt+.46;q[17]=1.08;q[18]=-.41
  q[21]=-.17
  v[16]=2.55;v[17]=-2.4;v[18]=1.4;v[21]=-2.05
  q[1]=t.sole+t.femur*Math.cos(.24)*Math.cos(q[7])+t.shin*Math.cos(.33)*Math.cos(q[7])
  s.stance=0;s.age=.29
  s.last=0;s.bias=0;s.duration=g.period
  s.double=.10
}

function walkSupport(b,s,i,share){
  const {q,v}=b
  const leg=b.legs[i],f=s.task.feet[i],w=leg.foot.w
  const a=b.q[2]-leg.toe.p[2]+b.v[2]*.073
  const target=.82*smooth((a+.029)/.38)
  const front=f.pitch<-.024,fore=f.pitch>.035||target>.08
  pivot(f,leg,front?0:fore?1:.5)
  f.share=share
  f.p.set(f.point.p)
  f.p[2]+=front?.017:fore?.02:.008
  f.width=.023;f.depth=front?.005:fore?.012:.073;f.yaw=front||fore?.006:.014
  f.forefoot=fore
  f.acc.fill(0)
  // Resist the measured closing speed on landing. The pad still
  // has to carry a compressive load: this is not a contact impulse.
  if(f.point.v[1]<0)f.acc[1]=-45*Math.max(-.55,f.point.v[1])
  const drive=pd(target-f.pitch,w[0],19,2)
  orientFoot(leg,f,drive)
  const j=sides[i]+6
  f.toe=fore?-drive-11*leg.toe.w[0]:pd(-q[j],v[j],15)
}
function swing(b,s,i){
  const leg=b.legs[i],f=s.task.feet[i],g=s.g
  const {com:c,velocity:v}=b
  const sign=i?-1:1,aim=s.duration
  const time=Math.max(0,aim-s.age)
  const home=b.legs[1-i].ankle.p
  const rx=c[0]*1.05+(1.42*time+.48)*v[0]+sign*.050
  const x=home[0]+sign*clamp(sign*(rx-home[0]),.022,.45)
  const z=c[2]+v[2]*time+(.5*aim-.016)*g.speed+.27*Math.min(v[2]-g.speed,.14)+s.bias
  f.share=0;f.forefoot=false
  pivot(f,leg,.5)
  const {p,v:w}=f.point
  // Bring the foot through slightly earlier in the forward plane.
  // The lateral capture horizon still tracks the actual support exchange.
  const reach=Math.max(.085,time-.026),lateral=Math.max(.085,time-.019)
  f.acc[0]=clamp((6*(x-p[0])/lateral-4*w[0])/lateral,-32,32)
  f.acc[2]=clamp((6*(z-p[2])/reach-4*w[2])/reach,-60,60)
  const len=aim-s.double,part=clamp(1-time/len,0,1)
  const clearance=.044
  const e=4*part*(1-part),dz=clearance*4*(1-2*part)/len
  const target=.055*(1-part)+clearance*e+.003
  const vy=Math.max(-.40,dz-.055/len)
  f.acc[1]=clamp(-8*clearance/len**2+pd(target-p[1],w[1]-vy,23),-39,39)
  if(part>.6){
    const y=p[1]-Math.abs(f.pitch)*leg.t.toe*.62
    const landing=Math.sqrt(.115**2+16*Math.max(0,y))
    f.acc[1]=Math.max(f.acc[1],clamp((-landing-w[1])*85,-35,33))
  }
  const roll=1.03*(1-smooth((part-.1)/.67))-.26
  orientFoot(leg,f,pd(roll-f.pitch,leg.foot.w[0],22,1.55))
  const j=sides[i]+6
  f.toe=pd(-b.q[j],b.v[j],17)
}
function walk(b,s,h){
  const {q,com:c,velocity:v,fit,total}=b,{task,g}=s
  const {feet}=task
  if(s.age>.64*s.duration&&feet[1-s.stance].normal>35){
    const speed=(c[2]-s.last)/s.age
    if(s.steps>0)s.bias=clamp(s.bias+.02*(speed-g.speed),-.11,.11)
    s.last=c[2]
    s.stance=1-s.stance;s.age=0;s.steps++;s.double=.1
  }
  // One vertical oscillation per step, re-phased by actual touchdown.
  // Lowest near the middle of double support. Predict the acceleration
  // analytically; use the measured height and speed to correct the effort.
  const w=2*Math.PI/s.duration
  const a=.22*gravity/(w*w)
  const phase=w*(s.age-.058)
  // Leave knee travel for catching an unexpectedly fast landing.
  // Leave travel for load and longer or more tentative steps.
  const cushion=.11*Math.max(0,v[2]-g.speed-.05)
    +.032*b.cargo.kg/total+.012*Math.max(0,g.speed-1.10)+.055*Math.max(0,1.05-g.speed)
  const height=fit.leg+fit.sides[0].sole-.004-a*(1+Math.cos(phase))-cushion
  const rate=a*w*Math.sin(phase)
  const ay=a*w*w*Math.cos(phase)+pd(height-q[1],b.v[1]-rate,12,1.45)
  task.load=total*clamp(gravity+ay,3.5,12.5)
  task.fx=total*clamp(-6*c[0]-8*v[0],-4,4)
  task.fz=total*clamp(7*(g.speed-v[2]),-4,4)
  posture(b,s,g.tilt)
  for(let i=0;i<2;i++){
    const k=sides[i]+7
    const diff=b.legs[1-i].ankle.p[2]-b.legs[i].ankle.p[2]
    feet[i].arm=pd(-.23+.75*diff-q[k],b.v[k],15,1.45)
  }
  const k=sides[1-s.stance]+3
  if(s.age<s.double&&b.q[k]+b.v[k]*.058<.17)s.double=Math.max(.025,s.age)
  const mix=smooth((s.age+.022)/(s.double+.022))
  walkSupport(b,s,s.stance,mix)
  if(mix<1)walkSupport(b,s,1-s.stance,1-mix)
  else swing(b,s,1-s.stance)
  s.age+=h
}

// Plan once, not as a correction to the measured ground force. Approximate
// the knee lever by the distance to the hip–ankle line at the initial
// stance bend. Compare the peak of a half-sine carrying one step's weight
// impulse with nominal extensor moment. Allow up to 5% longer support;
// strength, cadence and the impulse budget are unchanged.
function runContact(b,period,bend){
  const nominal=.224,cap=1.05*nominal,impulse=b.total*gravity*period
  let duration=nominal
  for(let i=0;i<2;i++){
    const {knee,t:{femur,shin}}=b.legs[i]
    const span=Math.hypot(shin*Math.sin(bend),femur+shin*Math.cos(bend))
    const lever=femur*shin*Math.sin(bend)/span
    let moment=0
    for(const m of b.units[i]){
      const arm=(m.i===knee.id?m.r:0)+(m.j===knee.id?m.s:0)
      if(arm<0)moment-=arm*m.max
    }
    if(!moment)return cap
    duration=Math.max(duration,Math.PI*.5*impulse*lever/moment)
  }
  return Math.min(duration,cap)
}

function runStart(b,s){
  const {g}=s,{q,v,fit}=b
  const t=fit.sides[0],speed=g.speed
  q[0]=.012;q[5]=g.tilt
  v[2]=speed*.93;v[0]=-.028
  q[7]=-.065;q[8]=g.tilt+.36;q[9]=.89;q[10]=-.44
  q[13]=-.72
  v[8]=-speed/fit.leg;v[10]=-speed/fit.leg+1.4;v[13]=4.2
  q[15]=.07;q[16]=g.tilt+.58;q[17]=1.82;q[18]=-.45
  q[21]=-.72
  v[16]=5;v[17]=-2.7;v[18]=1.1;v[21]=-4.2
  q[1]=.012+t.sole+t.femur*Math.cos(.36)*Math.cos(q[7])+t.shin*Math.cos(.53)*Math.cos(q[7])
  s.contact=runContact(b,g.period,q[9])
  s.stance=0;s.age=.108;s.bias=0;s.last=0;s.duration=g.period;s.double=-.104
  s.air=false
}

function runSupport(b,s,i){
  const leg=b.legs[i],f=s.task.feet[i],w=leg.foot.w
  const a=b.q[2]-leg.toe.p[2]+b.v[2]*.045
  // Predict the current heel / whole-sole / forefoot lever. This is
  // independent of which pads actually make contact in the plant.
  const target=Math.max(.005,.89*smooth((a+.01)/.32))
  const heel=f.pitch<-.027,flat=f.pitch<.035&&target<=.05
  pivot(f,leg,heel?0:flat?.52:1)
  f.share=1
  f.p.set(f.point.p)
  f.p[2]+=heel?.01:.015
  f.width=.022;f.depth=heel?.009:flat?.075:.014;f.yaw=flat?.012:.008
  f.forefoot=!flat&&!heel
  f.acc.fill(0)
  const drive=pd(target-f.pitch,w[0],22,1.55)
  orientFoot(leg,f,drive)
  f.toe=flat||heel?pd(-b.q[leg.toe.id],b.v[leg.toe.id],14):-drive-11*leg.toe.w[0]
}

function running(b,s,h){
  const {q,com:c,velocity:v,total,fit}=b,{task,g}=s
  const {feet}=task
  if(s.age>.23&&feet[1-s.stance].normal>20){
    const speed=(c[2]-s.last)/s.age
    if(s.steps>0)s.bias=clamp(s.bias+.036*(speed-g.speed),-.10,.10)
    const previous=s.age
    s.last=c[2]
    s.stance=1-s.stance;s.age=0;s.steps++
    // In running the trailing foot has already left the ground. A
    // negative double-support interval is its estimated swing lead.
    s.double=-clamp(previous-s.duration+.098,.025,.18)
    s.duration=g.period;s.air=false
  }
  // A half-sine vertical impulse would replace the weight lost over
  // a step. Its first and second integrals give the speed and height
  // errors to feed back. Lead the activation delay by 24 ms.
  const contact=s.contact,now=s.age+.024
  // c already includes the payload. Solve the mass-weighted average
  // for c.y minus the unladen body's centre, not a fraction of it.
  const shift=(b.payload.p[1]-c[1])*b.cargo.kg/b.mass
  // On the first observation, measure the unladen centre relative to
  // the hips. Leave 3% leg travel rather than inferring torso height
  // from leg length. Only the payload offset changes on later steps.
  s.apex??=.97*fit.leg+fit.sides[0].sole+c[1]-q[1]-shift
  const apex=s.apex+shift
  const phase=clamp(now/contact,0,1)
  const load=(g.period*gravity/contact)*Math.PI*.5*Math.sin(Math.PI*phase)
  const vy=(g.period*gravity*.5)*(1-Math.cos(Math.PI*phase))-gravity*(now+.5*(g.period-contact))
  const desiredY=apex-gravity*.5*((g.period-contact)/2)**2+gravity*contact*g.period*.5*(phase-Math.sin(Math.PI*phase)/Math.PI)-.5*gravity*now*(now+g.period-contact)
  const drive=load+clamp(18*(vy-v[1])+195*(desiredY-c[1]),-6,6)
  if(s.age>=contact||s.age>.174&&drive<.5){
    if(!s.air)s.release=s.age
    s.air=true
  }
  task.load=s.air?0:total*clamp(drive,.1,35)
  const fx=clamp(-8*c[0]-3*v[0],-3,3),fz=clamp(7*(g.speed-v[2]),-4,4)
  task.fx=task.load*fx/gravity;task.fz=task.load*fz/gravity
  posture(b,s,g.tilt)
  for(let i=0;i<2;i++){
    const k=sides[i]+7
    const diff=b.legs[1-i].ankle.p[2]-b.legs[i].ankle.p[2]
    feet[i].arm=pd(-.68+1.07*diff-q[k],b.v[k],18,1.45)
  }
  if(!s.air)runSupport(b,s,s.stance)
  else runSwing(b,s,s.stance,s.duration+g.period,s.release)
  runSwing(b,s,1-s.stance,s.duration,s.double)
  s.age+=h
}
function runSwing(b,s,i,aim,origin){
  const leg=b.legs[i],f=s.task.feet[i],g=s.g
  const {com:c,velocity:v}=b
  const sign=i?-1:1
  const time=Math.max(0,aim-s.age),len=aim-origin
  const part=clamp(1-time/len,0,1)
  const rx=c[0]*1.11+time*v[0]+.36*v[0]+sign*.052
  const x=clamp(rx,c[0]+sign*.060-.23,c[0]+sign*.060+.23)
  const z=c[2]+v[2]*time+.08*g.speed+.24*(v[2]-g.speed)+s.bias
  f.share=0;f.forefoot=false
  pivot(f,leg,.5)
  const {p,v:w}=f.point
  const reach=Math.max(.083,time-.014),lateral=Math.max(.083,time)
  f.acc[0]=clamp((6*(x-p[0])/lateral-4*w[0])/lateral,-25,25)
  f.acc[2]=clamp((6*(z-p[2])/reach-4*w[2])/reach,-85,85)
  // Start the descent slightly in advance of impact. Do not
  // advance the lateral capture point or the touchdown detector.
  const clearance=.134
  const lead=.022*smooth((part-.3)*2)
  const phase=clamp(part+lead/len,0,1)
  const e=4*phase*(1-phase),dz=clearance*4*(1-2*phase)/len
  const target=.055*(1-phase)+clearance*e+.001
  const vy=Math.max(-.8,dz-.055/len)
  f.acc[1]=clamp(-8*clearance/len**2+pd(target-p[1],w[1]-vy,25),-64,64)
  // Brake against the measured distance of the descending forefoot.
  // In particular, don't carry the peak swing speed into the floor.
  if(part>.63){
    const y=p[1]-Math.abs(f.pitch)*leg.t.toe*.5
    // v² = v_contact² + 2ad. These are controller settings,
    // not constraints on the foot's actual speed or acceleration.
    const landing=Math.sqrt(.07**2+2*5.75*Math.max(0,y))
    f.acc[1]=Math.max(f.acc[1],clamp((-landing-w[1])*87,-48,45))
  }
  // At first favour toe clearance, then draw the foot up relative
  // to the moving shank. Do not lock the ankle in a world pose.
  const roll=.76*(1-smooth((part-.12)/.60))+.14
  const shank=leg.knee,lean=Math.atan2(shank.axes[1][2],shank.axes[1][1])
  const alpha=.9*smooth((part-.30)/.42)
  const pitch=lean+.22*(1-smooth((part-.36)/.43))-.13
  const drive=pd(roll-f.pitch,leg.foot.w[0],25,1.55)
  const free=pd(pitch-f.pitch,leg.foot.w[0]-.90*shank.w[0],23,1.7)
  orientFoot(leg,f,drive*(1-alpha)+alpha*free)
  const j=sides[i]+6
  f.toe=pd(-b.q[j],b.v[j],17)
}

// A single protective step from standing or tiptoe. The moving leg
// has to unload, lift and actually touch down before we change support.
// If this is not enough the trial can fall; never reseat the foot.
function recover(b,s,h){
  const {com:c,velocity:v,q,fit}=b
  const {task}=s,{feet}=task
  const scale=fit.leg/.81
  const x=c[0]-s.centerX,z=c[2]-s.centerZ
  const horizon=Math.sqrt(c[1]/gravity)
  const X=x+v[0]*horizon,Z=z+v[2]*horizon
  if(!s.recovery&&!s.steps){
    const high=s.stage==='rise'||s.stage==='hold'
    if(high&&Z<fit.sides[0].toe-.038*scale){
      s.stage='lower';s.elapsed=.25;s.angle=.32
    }
    const lateral=Math.abs(X)>fit.halfHip+.024*scale
    const onward=Z>fit.sides[0].distal-.017*scale,back=Z<-.016*scale
    if(!lateral&&!onward&&!back)return
    const i=lateral?(X>0?0:1):X>0?1:0
    // Absorb the recovery step with the larger margin used for impact.
    task.knee=kneeReflex('run')
    s.recovery={i,age:0,off:false,lateral,front:onward}
    s.stage='idle'
  }
  const r=s.recovery
  const l=b.legs
  const px=c[0]-c[1]*task.fx/b.total/gravity,pz=c[2]-c[1]*task.fz/b.total/gravity-.047
  const a=l[0].ankle.p,d=l[1].ankle.p
  const dx=a[0]-d[0],dz=a[2]-d[2]
  if(!r){
    // After touchdown the two ankles need not be level in Z.
    const share=clamp(((px-d[0])*dx+(pz-d[2])*dz)/Math.max(.001,dx*dx+dz*dz),.02,.98)
    feet[0].share=share;feet[1].share=1-share
    const reach=j=>(j.hip.p[0]-j.ankle.p[0])**2+(j.hip.p[2]-j.ankle.p[2])**2
    const aim=fit.leg+fit.sides[0].sole-.025-.38*Math.max(reach(l[0]),reach(l[1]))/fit.leg
    task.load=b.total*clamp(gravity+pd(aim-q[1],b.v[1],17,1.7),3,20)
    for(const t of feet)if(t.normal<45)t.acc[1]=pd(-Math.max(t.point.p[1],0),t.point.v[1],14)
    return
  }
  const {i,lateral}=r,leg=l[i],f=feet[i],anchor=l[1-i],base=feet[1-i]
  const sign=i?-1:1
  const t=r.age,release=.030,step=.170
  r.age+=h
  const weight=1-smooth(t/release)
  f.share=.5*weight;base.share=1-f.share
  task.fx=-b.total*4*v[0]
  task.fz=-b.total*4*v[2]
  if(base.pitch>.035){
    pivot(base,anchor,1);base.p.set(base.point.p)
    base.forefoot=true;base.depth=.02;base.p[2]+=.016
    orientFoot(anchor,base,pd(-base.pitch,anchor.foot.w[0],13))
  }
  const gap=(anchor.hip.p[0]-anchor.ankle.p[0])**2+(anchor.hip.p[2]-anchor.ankle.p[2])**2
  const y=fit.leg+fit.sides[0].sole+Math.max(0,anchor.ankle.p[1]-fit.sides[0].sole)*.5-.021-.6*gap/fit.leg
  task.load=b.total*clamp(gravity+pd(y-q[1],b.v[1],20),4,20)
  if(t<release)return
  if(f.normal<10)r.off=true
  const part=clamp((t-release)/step,0,1),w=1-part
  if(r.off&&part>.55&&f.normal>24){
    s.centerX=.5*(a[0]+d[0]);s.centerZ=.5*(a[2]+d[2]);s.steps++
    s.recovery=null;return
  }
  pivot(f,leg,.5)
  f.forefoot=false
  const {p,v:u}=f.point
  const time=step*w,reach=Math.max(.074,time)
  const rx=c[0]+(time+.50)*v[0]+sign*.010
  const rz=c[2]+(time+.50)*v[2]+(r.front?1:-1)*.010
  const tx=lateral?anchor.ankle.p[0]+sign*clamp(sign*(rx-anchor.ankle.p[0]),.20,.55):s.centerX+sign*(fit.halfHip+.05)
  const tz=lateral?c[2]+(time+.30)*v[2]:s.centerZ+clamp(rz-s.centerZ,-.42,.52)
  const height=.038
  f.acc[0]=clamp((6*(tx-p[0])/reach-4*u[0])/reach,-42,42)
  f.acc[2]=clamp((6*(tz-p[2])/reach-4*u[2])/reach,-44,44)
  const rise=4*part*w*height
  f.acc[1]=clamp(-8*height/step**2+pd(rise-p[1],u[1]-clamp(4*(w-part)*height/step,-.46,1),31),-36,36)
  if(part>.48)f.acc[1]=Math.max(f.acc[1],clamp((-Math.sqrt(.12**2+22*Math.max(0,p[1]))-u[1])*90,-32,38))
  orientFoot(leg,f,pd(-f.pitch,leg.foot.w[0],21))
  f.toe=pd(-q[leg.toe.id],b.v[leg.toe.id],19)
}

export function reflex(b,s,h){
  for(let i=0;i<2;i++)orient(b.legs[i],s.task.feet[i])
  if(s.g.mode==='run')running(b,s,h)
  else if(s.g.speed)walk(b,s,h)
  else {still(b,s,h);recover(b,s,h)}
  return activate(s.n,s.task,h)
}
