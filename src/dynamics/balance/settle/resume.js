// Return to double support during the actual rise request. Install after
// the stance/step law. No floor input, access to the cue or new actuator.
const clamp=(x,l,u)=>Math.max(l,Math.min(u,x)),g=9.81
export function rise({s,tracker},checkRear){
  const ext=s.brain.adjust,{before,after}=ext
  let rising=false,active=false,resuming=false
  ext.before=(b,r,h)=>{
    // Observe the issued command, not a transient hold during a step.
    rising=r.goal?.drop===0
    // The support monitor may release the pending rise inside before().
    resuming=checkRear&&tracker.wait
    before(b,r,h)
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(!rising||step||r.recovery||tracker.wait){active=false;return}
    const [l,d]=b.legs,[a,c]=r.task.feet,t=r.task,m=b.total,y=b.com[1],tau=Math.sqrt(y/g)
    const dx=l.ankle.p[0]-d.ankle.p[0],dz=l.ankle.p[2]-d.ankle.p[2]
    const X=d.ankle.p[0]+dx/2,Z=d.ankle.p[2]+dz/2+.047
    // Keep the native standing/crouch lean. Express the divergent
    // component relative to the actual staggered feet, not the old anchor.
    const lean=clamp(.42*(.5*(b.q[9]+b.q[17])-r.intent.stanceFlexion),0,.76)
    const tilt=r.g.tilt+lean
    const ez=b.com[2]-Z+tau*(b.velocity[2]+b.H[0]/(m*y))+.052*(b.q[5]-tilt)
    const ex=b.com[0]-X+tau*(b.velocity[0]-b.H[2]/(m*y))-.065*b.q[4]
    // A wide diagonal may not admit an upright stance. Compare the
    // horizontal offset from each hip with the shortening already
    // budgeted by protective knee flexion (two equal links). This is
    // only a test of a candidate posture; never change the hip goal.
    if(!active){
      const offset=Math.hypot(dx/2-b.fit.halfHip,dz/2)
      const room=b.fit.leg*Math.sin(.5*t.knee.limit)
      // With flat feet evaluate the remaining lever on the LEADING
      // foot; the midpoint is not the edge of a staggered stance.
      const fore=Math.max(dz/2+.80*(b.fit.sides[0].toe-.047),
                         -dz/2+.80*(b.fit.sides[1].toe-.047))
      // On reloading after a transfer the feet may already be flat,
      // but the pressure request below can reach beyond the rear heel.
      const rear=Math.max(dz/2+.80*(.047+.78*b.fit.sides[1].heel),
                          -dz/2+.80*(.047+.78*b.fit.sides[0].heel))
      active=offset<=room&&Math.min(a.normal,c.normal)>.08*m*g&&
        (Math.max(a.pitch,c.pitch)>.035||ez>fore||(resuming&&2.3*ez< -rear))
    }
    if(!active)return
    // Pressure first along the stance line (narrower lateral lever),
    // then within each sole. All quantities are motor-plan objectives.
    const px=2.3*ex,pz=2.3*ez
    a.share=clamp(.5+(4*px*dx+pz*dz)/Math.max(.0001,4*dx*dx+dz*dz),.10,.90)
    c.share=1-a.share
    t.tilt[0]=169*(tilt+clamp(3*ez,-.22,.33)-b.q[5])-23.4*b.v[5]
    t.tilt[2]=169*(clamp(-3*ex,-.24,.24)-b.q[4])-23.4*b.v[4]
    t.fx=m*((b.com[0]-X-px)/(tau*tau)+.065*t.tilt[2])
    t.fz=m*((b.com[2]-Z-pz)/(tau*tau)-.052*t.tilt[0])
    for(const [i,f]of t.feet.entries()){
      const leg=b.legs[i],sole=b.fit.sides[i],w=leg.foot.w
      f.p[0]=leg.ankle.p[0]+clamp(px-dx*(a.share-.5),-.75*sole.width,.75*sole.width)
      const brake=clamp(.72*f.pitch+.018*w[0],-.04,.04)
      f.p[2]=leg.ankle.p[2]+clamp(.047+pz-dz*(a.share-.5)-brake,-.75*sole.heel,sole.toe)
      f.width=f.depth=.002
      f.turn[0]-=600*f.pitch+25*w[0]
    }
  }
}

// Causal re-entry of voluntary flexion during deceleration. No modification
// of the command source, contact dynamics or the native reach constraint.
export function resume(sim,recent){
  const {s,tracker}=sim,ext=s.brain.adjust,{before,after}=ext
  const standing=s.brain.task.knee
  let saved=null
  ext.before=(b,r,h)=>{
    if(saved){r.task.knee=saved;saved=null}
    const command=r.goal
    before(b,r,h)
    // Never force a return to upright on a moving, half-loaded stance.
    // Permit a pending downward request to resume when capture lies in
    // the central support segment and both feet actually bear weight.
    if(!recent()||r.noStep||!command||!tracker.wait||!r.steps||r.recovery)return
    if(command.drop<=r.goal.drop)return
    if(Math.min(...r.task.feet.map(f=>f.normal))<.08*9.81*b.total)return
    const tau=Math.sqrt(b.com[1]/9.81)
    const l=b.legs[0].ankle.p,d=b.legs[1].ankle.p
    const dx=l[0]-d[0],dz=l[2]-d[2]
    const x=b.com[0]+tau*b.velocity[0]-d[0]
    const z=b.com[2]+tau*b.velocity[2]-d[2]-.047
    const share=(x*dx+z*dz)/Math.max(.001,dx*dx+dz*dz)
    if(share<.25||share>.75)return
    if(Math.hypot(x-share*dx,z-share*dz)<=Math.min(...b.fit.sides.map(f=>f.width)))r.goal=command
  }
  ext.after=(b,r,h,step)=>{
    after(b,r,h,step)
    if(!recent()||r.noStep||!r.goal||step||!r.steps||r.recovery||tracker.wait)return
    // The running knee reserve is for impacts, not permanent. Fade its
    // angular thresholds back toward the original standing law when
    // double support is quiet. Restore before the next planning cycle.
    const tau=Math.sqrt(b.com[1]/9.81)
    const width=Math.min(...b.fit.sides.map(x=>x.width))
    const load=Math.min(...r.task.feet.map(f=>f.normal))/(b.total*9.81)
    const gain=Math.max(0,Math.min(1,4*load)) * Math.max(0,1-tau*Math.hypot(...b.velocity)/width)
    if(!gain)return
    saved=r.task.knee
    const mix=k=>saved[k]+gain*(standing[k]-saved[k])
    r.task.knee={...saved,limit:mix('limit'),brake:mix('brake')}
  }
}

// The pressure ellipse extends further forwards than sideways. Recheck
// a paused descent after step selection, using current ankle positions.
const clip=(x,a,b)=>Math.max(a,Math.min(b,x))
export function continueTask({s,tracker},recent){
 const ext=s.brain.adjust,{before}=ext
 const relax=.08,allow=.85,min=.04
 ext.before=(b,r,h)=>{
   const prior=r.goal
   before(b,r,h)
   if(!prior||r.recovery||r.noStep||!r.steps||!recent())return
   const load=Math.min(...r.task.feet.map(f=>f.normal))/(b.total*g)
   if(prior.drop<=r.goal.drop||!tracker.wait||load<min)return
   const [l,d]=b.legs,tau=Math.sqrt(b.com[1]/g),sole=b.fit.sides[0]
   const dx=l.ankle.p[0]-d.ankle.p[0],dz=l.ankle.p[2]-d.ankle.p[2]
   const x=b.com[0]+tau*b.velocity[0]-d.ankle.p[0]
   const z=b.com[2]+tau*b.velocity[2]-d.ankle.p[2]-.047
   const a=clip((x*dx+z*dz)/Math.max(.001,dx*dx+dz*dz),relax,1-relax)
   const p=z-a*dz
   const margin=Math.hypot((x-a*dx)/sole.width,p/(p<0?.047+.78*sole.heel:sole.toe-.047))
   if(margin<allow&&Math.hypot(b.velocity[0],b.velocity[2])*tau<allow*sole.toe)r.goal=prior
 }
}
