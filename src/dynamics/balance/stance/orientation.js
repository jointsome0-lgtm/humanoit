// Every control cycle, derive the sole frame from kinematics, not f.yaw:
// in the old support planner that scalar doubles as the yaw moment arm (m).
const pd=(e,v,w)=>w*(w*e-1.8*v)
const clamp=(v,a,b)=>Math.max(a,Math.min(v,b))

// A forward recovery needs toe clearance. Plan in METRES above the ground,
// using current velocity, not a prescribed trajectory of the skeleton.
function forward(f,b,age){
  const duration=.23,rise=.037,{p,v}=f.point
  const t=clamp(age/duration,0,1),time=duration*(1-t)
  const dy=clamp(4*(1-2*t)*rise/duration,-.46,1.2)
  const height=4*t*(1-t)*rise
  f.acc[1]=clamp(-8*rise/duration**2+pd(height-p[1],v[1]-dy,33),-36,36)
  const horizon=Math.max(.09,time)
  const target=b.com[2]+(time+.35)*b.velocity[2]+.01
  f.acc[2]=clamp((6*(target-p[2])/horizon-4*v[2])/horizon,-32,32)
  return -.07*Math.sin(Math.PI*t)
}

export function orientSupport(b,r,h,step){
  for(const [i,f] of r.task.feet.entries()){
    const leg=b.legs[i].foot,w=leg.w,axis=leg.axes[0]
    const heading=Math.atan2(-axis[2],axis[0])
    const cs=Math.cos(heading),sn=Math.sin(heading)
    // Predicted pressure centre & limits in *sole* axes; these resolve
    // accelerations into muscle targets, never alter the contact law.
    f.basis={cs,sn}
    const dist=f.p[2]-f.point.p[2]
    f.p[0]=f.point.p[0]+sn*dist
    f.p[2]=f.point.p[2]+cs*dist
    f.depth*=.70
    f.width*=.60
    f.yaw*=.22
    const swinging=step?.front&&step.i===i&&step.age>=.03+h&&r.recovery
    const angle=swinging?forward(f,b,step.age-h-.03):0
    if(step&&r.recovery&&step.i===i){
      const elapsed=step.age-h-.030
      if(elapsed>.47*(step.front?.23:.17)){
        const {p,v}=f.point
        // Approach the floor with some knee/ankle braking reserve.
        // 6.5 m/s² stopping budget and a 55 mm/s nominal terminal speed.
        const brake=-Math.sqrt(.055**2+13*Math.max(0,p[1]))
        f.acc[1]=Math.max(f.acc[1],Math.min(38,(brake-v[1])*100))
      }
    }
    const pitch=pd(angle-f.pitch,cs*w[0]-sn*w[2],swinging?33:f.share?10.5:21)
    const roll=pd(-f.roll,sn*w[0]+cs*w[2],28)
    f.turn[0]=cs*pitch+sn*roll
    f.turn[1]=pd(-heading,w[1],11)
    f.turn[2]=cs*roll-sn*pitch
  }
}
