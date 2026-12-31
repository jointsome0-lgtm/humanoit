// A commanded rise can end before the next disturbance. After a
// combined impulse the protective step can leave the body in the
// impact posture. Preserve the standing reference, not a pose.
const g=9.81
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x))
const smooth=x=>x<=0?0:x>=1?1:x*x*(3-2*x)

export function recoverHeight({s,tracker},incoming){
  const adjust=s.brain.adjust,{before,after}=adjust
  const quiet=s.brain.task.knee
  let previous,target,requested=false,catching=false,blend=0,rear=false
  adjust.before=(b,r,h)=>{
    if(previous){r.task.knee=previous;previous=null}
    const cmd=r.goal
    requested=cmd?.drop===0&&!cmd.wristZ
    if(r.intent.level!=null)target=r.intent.level
    if(!requested)catching=rear=false
    const q=r.recovery
    if(catching&&q?.sweep&&!q.off&&q.age>=.030+.034&&
       r.task.feet.every(f=>f.normal>.08*b.total*g)){
      // A gathering step begins after the initial unload. If it has not
      // unloaded after a muscle release, plan again in double support.
      r.recovery=null
      tracker.events.push({type:'retract',t:b.time,i:q.i,age:q.age})
    }
    before(b,r,h)
  }
  adjust.after=(b,r,h,q)=>{
    after(b,r,h,q)
    if(q&&(q.combined||incoming()))catching=true
    if(q?.combined&&!q.front)rear=true
    if(!catching||!requested||r.goal||r.recovery||q||!r.steps||r.noStep||!(target>0)){
      blend=0
      return
    }
    const t=r.task,W=b.total*g
    const load=Math.min(t.feet[0].normal,t.feet[1].normal)/W
    const tau=Math.sqrt(b.com[1]/g),w=Math.min(b.fit.sides[0].width,b.fit.sides[1].width)
    const drift=Math.hypot(b.velocity[0],b.velocity[2])*tau
    const ready=smooth((load-.04)/.20)*smooth(1.5-drift/w)
    blend+=(-Math.expm1(-h/(tau*.25)))*(ready-blend)
    if(!blend)return
    if(blend>.001){
      previous=t.knee
      const knee=t.knee={...previous}
      for(const a of ['limit','brake','ahead'])knee[a]+=blend*(quiet[a]-knee[a])
    }
    // Estimate supported height in a split stance. Let the controller
    // seek a compromise with the intended height only after reloading.
    let reach=0
    for(const {hip,ankle,t:leg} of b.legs){
      const spread=(hip.p[0]-ankle.p[0])**2+(hip.p[2]-ankle.p[2])**2
      const length2=leg.femur**2+leg.shin**2+2*leg.femur*leg.shin*Math.cos(quiet.limit)
      reach+=.5*(b.q[1]-hip.p[1]+ankle.p[1]+Math.sqrt(Math.max(0,length2-spread)))
    }
    const goal=Math.min(target,reach+.5*Math.max(0,target-reach)*smooth(2*blend-1))
    const support=b.total*clamp(g+17*(17*(goal-b.q[1])-1.7*b.v[1]),3,20)
    t.load+=blend*Math.max(0,support-t.load)
    // As the stance settles, remove the emergency counter-lean.
    // Keep the desired pressure point invariant by adjusting shear.
    if(rear&&blend>.5){
      const change=smooth(2*blend-1)*(169*(r.g.tilt-b.q[5])-23.4*b.v[5]-t.tilt[0])
      t.tilt[0]+=change
      t.fz-=b.total*.052*change
    }
  }
}
