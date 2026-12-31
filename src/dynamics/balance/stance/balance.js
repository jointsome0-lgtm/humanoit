import {orientSupport} from './orientation.js'

// Closed-loop balance. Positions below are measured or desired positions
// of load application. The only control outputs are motor goals, never
// changes of q, prescribed impulses, or forces acting directly on the pelvis.
const clamp=(x,lo,hi)=>Math.max(lo,Math.min(hi,x))
const g=9.81

// A diagonal stagger is thin across the line joining the feet. Checking
// only the distance to its middle missed a slow sideways divergence before
// the original "settled" test could arm. Project the extrapolated centre of
// mass onto this line in units of the current figure's sole, not metres.
function testTransfer(b,r,tracker,h){
  const [a,d]=b.legs
  const ap=a.ankle.p,dp=d.ankle.p
  const tau=Math.sqrt(b.com[1]/g),dx=ap[0]-dp[0],dz=ap[2]-dp[2]
  const X=b.com[0]+tau*b.velocity[0]-dp[0]
  const Z=b.com[2]+tau*b.velocity[2]-dp[2]-.047
  const sole=b.fit.sides[0],w=sole.width,back=.047+.78*sole.heel
  const m=(back/w)**2
  const u=clamp((X*dx*m+Z*dz)/Math.max(.001,m*dx*dx+dz*dz),0,1)
  const px=X-u*dx,pz=Z-u*dz
  const dist=Math.hypot(px/w,pz/(pz>0?sole.distal-.047:back))
  const z=Z-.5*dz,x=X-.5*dx
  const left=r.task.feet[0].normal/(g*b.total),right=r.task.feet[1].normal/(g*b.total)
  // A brief load spike is not double support. The fast single-support
  // reflex from the previous round is still responsible during landing.
  tracker.exposure=Math.min(left,right)>.055&&dist>.82?tracker.exposure+h:0
  if(tracker.exposure<.075)return
  const i=Math.abs(x)>Math.abs(z)*1.4?(x>0?0:1):dz*z>0?1:0
  r.recovery={i,age:0,off:false,front:z>0,lateral:false}
  tracker.events.push({type:'offCentre',t:b.time,i,x,z,dist,left,right})
  tracker.wait=true;tracker.armed=false;tracker.quiet=0;tracker.exposure=0
}

// Feet release muscle tension before swinging. Don't ask the first swing
// to cover a second, hypothetical disturbance: aim ~one pendulum time ahead,
// maintain hip clearance, and leave the next foot free to take a new step.
function firstSwing(b,r,h,step){
  const i=step.i,sign=i?-1:1,foot=r.task.feet[i],{p,v}=foot.point
  const remaining=Math.max(0,.2-step.age+h),reach=Math.max(.09,remaining)
  const anchor=b.legs[1-i].ankle.p
  const tx=anchor[0]+sign*(2*b.fit.halfHip+.03)
  const tz=b.com[2]+(remaining+.35)*b.velocity[2]+(step.front?1:-1)*.01
  foot.acc[0]=clamp((6*(tx-p[0])/reach-4*v[0])/reach,-42,42)
  foot.acc[2]=clamp((6*(tz-p[2])/reach-4*v[2])/reach,-44,44)
}

export function attach(s,tracker){
  const r=s.brain,ext=r.adjust,{before,after}=ext
  // Do not wait until the very tip of a movable toe is the last support.
  r.foreEdge=s.body.fit.sides[0].toe+.005
  // Consistent unloaded side within a micrometre of perfect symmetry.
  r.stancePreference=1e-6
  tracker.exposure=0
  ext.before=(b,r,h)=>{
    if(r.steps&&!r.recovery&&!tracker.armed)testTransfer(b,r,tracker,h)
    else tracker.exposure=0
    const request=r.goal
    before(b,r,h)
    // Do not drive the knees to full extension when a protective step
    // interrupts a crouch. Retain some of the existing flexion, never ask
    // for extra squat depth. The original command remains pending.
    if(tracker.wait&&request){
      r.goal={drop:b.fit.leg*Math.min(0.074,r.intent.depth)}
    }
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(step&&r.recovery&&step.age>=.030+h&&!r.steps)firstSwing(b,r,h,step)
    orientSupport(b,r,h,step)
  }
}
