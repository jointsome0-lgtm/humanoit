// Let the preferred stance recenter on actual loaded ankles. The pressure
// planner's reference is temporary; the measured base for transport, transfer
// decisions and ground motion remains exactly the one from the prior step.
const g=9.81
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x))
export function rebase({s}){
 const ext=s.brain.adjust,{before,after}=ext
 let gain=0,x=0,z=0,steered=false,carry=false
 ext.before=(b,r,h)=>{
  before(b,r,h)
  if(!r.goal){carry=false;gain=0;return}
  if(r.recovery){carry=r.intent.depth>.015;gain=0;return}
  if(!carry||!r.steps||r.noStep)return
  const [l,d]=b.legs,sole=b.fit.sides[0],tau=Math.sqrt(b.com[1]/g)
  const speed=Math.hypot(b.velocity[0],b.velocity[2])
  // During a toe pivot the ankle advances with no translation at the
  // contact. Use heel-to-ball height difference as a confidence signal;
  // the same one-to-two width fade applies to drift and to rocking.
  const roll=Math.max(...r.task.feet.map(t=>Math.abs(Math.sin(t.pitch))))*(sole.toe+.78*sole.heel)
  const drive=clamp(2-tau*speed/sole.width,0,1)*clamp(2-roll/sole.width,0,1)
  gain-=Math.expm1(-h/(tau*.25))*(drive-gain)
  if(gain===0)return
  x=r.centerX;z=r.centerZ;steered=true
  r.centerX+=gain*((l.ankle.p[0]+d.ankle.p[0])/2-x)
  r.centerZ+=gain*((l.ankle.p[2]+d.ankle.p[2])/2-z)
 }
 ext.after=(b,r,h,q)=>{
  if(steered){r.centerX=x;r.centerZ=z;steered=false}
  after(b,r,h,q)
 }
}

// Counter a late reversal of the unloading leg in a bent rear catch.
// The only writes are complementary pressure requests.

const unit=x=>Math.min(1,Math.max(0,x))
const smooth=x=>{x=unit(x);return x*x*(3-2*x)}
const rise=.012,release=.034

function heelTime(l){
  let t=Infinity
  for(const p of l.pads)if(p.p[2]<l.ankle.p[2]){
    const gap=Math.max(0,p.p[1]),down=Math.max(0,-p.v[1])
    if(!gap||p.force[1]>0)return 0
    t=Math.min(t,2*gap/(down+Math.sqrt(down*down+2*9.81*gap)))
  }
  return Number.isFinite(t)?t:0
}

export function shifting(sim){
  const ext=sim.s.brain.adjust,{after}=ext
  let redirected=false,leg,gain=0,age,duration
  ext.after=(b,r,h,q)=>{
    const incoming=q?.i
    after(b,r,h,q)
    if(!q&&!r.steps)redirected=false
    if(r.recovery){
      gain=0
      if(!r.goal||r.noStep||r.steps||!q||q.moving||q.off||q.front)return
      const i=q.i,f=r.task.feet[i],d=r.task.feet[1-i]
      if(q.lateral){
        if(incoming===i)return
        // Native planner reversed the leg *after* setting the shares.
        redirected=true
        if(f.share>d.share)[f.share,d.share]=[d.share,f.share]
      }else if(q.age<=.030+h){
        // Retain some double support when the pulse is still growing
        // against the initially selected stepping side.
        const s=1-2*i,tau=Math.sqrt(b.com[1]/9.81),w=b.fit.sides[i].width
        const reserve=unit(-s*tau*b.velocity[0]/w-1)*unit(-tau*b.velocity[2]/w-1)
        f.share+=reserve*(.5-f.share)
        d.share=1-f.share
      }
      return
    }
    if(q&&redirected&&r.goal&&!r.noStep&&r.steps===1&&!q.moving&&!q.front&&q.lateral){
      // Newly redirected foot can hit on the forefoot after abbreviated
      // unloading. Ease the transfer only for this disturbed release.
      leg=q.i;age=0
      const t=heelTime(b.legs[leg])
      gain=smooth(t/rise)*smooth(-b.velocity[2]*Math.sqrt(b.com[1]/9.81)/b.fit.sides[leg].toe)
      duration=release+Math.min(t,release)
    }
    if(!gain)return
    const f=r.task.feet[leg],d=r.task.feet[1-leg]
    f.share*=1-gain*(1-smooth(age/duration))
    d.share=1-f.share
    age+=h
    if(age>=duration)gain=0
  }
}
