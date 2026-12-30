// Massless tendon and pennated fascicle in series (ankle units). Work
// in units of Fmax, and solve at the end of a substep. The zero-activation
// and unloaded limits do not require division by activity or fibre force.
export function series(m,h,activation,speed,out){
  const {projection,width,l0,max,tendon,fibre,extension}=m
  const length=projection+h*speed
  if(length<=0||!max){
    out.e=out.derivative=out.force=out.damping=out.error=0
    return
  }
  const compliance=.049*tendon
  const stiffness=1/(compliance*compliance)
  const k=1/(11*l0*h)
  let lo=0,hi=length,e=Math.min(length,extension)
  const limit=36
  for(let n=0;n<=limit;n++){
    const z=length-e,L=Math.sqrt(z*z+width*width),cos=z/L
    const x=L/l0,p=Math.max(x-1.16,0),a=(x-1)/.7
    const fl=1/(1+a*a)**2,v=(L-fibre)*k
    const den=v<0?1-2*v:1+6*v
    const fv=v<=-1?0:v<0?(1+v)/den:1+3*v/den
    const ce=activation*fl*fv,force=ce+.38*p*p
    const f=force*cos,t=e*e*stiffness
    const error=t-f
    const dt=2*stiffness*e
    const dL=.76*p/l0-4*ce*a/((1+a*a)*.7*l0)
    const dV=v<=-1?0:3*activation*fl*k/(den*den)
    const df=(dL+dV)*cos*cos+force*(1-cos*cos)/L
    if(Math.abs(error)<1e-7||n===limit){
      out.e=e;out.derivative=df>0?df/(dt+df):0
      out.force=max*t
      out.damping=h*max*dt*out.derivative
      out.error=Math.abs(error)*max
      break
    }
    if(error>0)hi=e
    else lo=e
    const next=e-error/(dt+df)
    e=next>lo&&next<hi&&n<12?next:(lo+hi)/2
  }
}
