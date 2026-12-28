import {smooth} from '../math/mesh.js'
import {legValue} from '../extremities/foot-response.js'

// In heel sitting the dorsum, not the plantar pads, faces the floor.
// Settle the suspended arch as the heel takes weight. This is a skin
// response only: it neither loads the toes nor changes the seat solve.
export function bindInstep(rest,leg,triangles,side){
  if(!leg)return
  const ankle=3*leg.ids.foot,ball=3*leg.ids.ball
  const {positions:p,joints:q}=rest
  const dx=q[ball]-q[ankle],dz=q[ball+2]-q[ankle+2],length=Math.hypot(dx,dz)
  let height=0
  for(const i of leg.map)height=Math.max(height,q[ankle+1]-p[3*i+1])
  if(!length||!height)return
  const points=[],ids=new Uint32Array(p.length/3),tri=[]
  for(const i of leg.map){
    const k=3*i
    const t=((p[k]-q[ankle])*dx+(p[k+2]-q[ankle+2])*dz)/(length*length)
    const h=(q[ankle+1]-p[k+1])/height
    // End before the ball and stay clear of the heel and sole.
    const band=smooth(.95,.76,t)*smooth(-.5,-.19,h)*smooth(.94,.62,h)
    const w=smooth(.24,.6,t)*band
    // The low shoulder next to the ankle takes up load sooner than
    // the arch walls. Both ramps start on the same material boundary.
    if(w)ids[i]=points.push({k,w,near:smooth(.24,.36,t)*band-w})
  }
  if(!points.length)return
  for(let i=0;i<triangles.length;i+=3){
    const a=triangles[i],b=triangles[i+1],c=triangles[i+2]
    const l=ids[a],m=ids[b],n=ids[c]
    if(l||m||n)tri.push(3*a,3*b,3*c,l,m,n)
  }
  const faces=Uint32Array.from(tri)
  // The zero entry stands for a fixed corner in a boundary triangle.
  const down=new Float64Array(points.length+1),draw=new Float64Array(points.length+1)
  return ({positions:p,joints,digits},load)=>{
    if(!load)return
    const response=.01*legValue(digits,side,'padResponse')
    if(!response)return
    const softness=digits?.[side]?.heelSoftness??digits?.heelSoftness
    const heel=Number.isFinite(softness)?Math.min(2,.01*softness):1
    if(heel<=0)return
    const x=joints[ankle],z=joints[ankle+2]
    const dx=joints[ball]-x,dz=joints[ball+2]-z,span=Math.hypot(dx,dz)
    if(!span)return
    const tx=-dz/span,tz=dx/span
    for(let i=0;i<points.length;i++){
      const {k,w,near}=points[i],y=Math.max(0,p[k+1]),h=y/height
      const across=((p[k]-x)*tx+(p[k+2]-z)*tz)/height
      const cover=w+near*smooth(.22,0,h)
      down[i+1]=cover*y*Math.max(0,1-(h/.55)**2)**2
      draw[i+1]=w*height*smooth(0,.42,h)*smooth(.85,.5,h)*(2*smooth(-.28,.28,across)-1)
    }
    // Balance signed swept volumes to first order. Each face contributes
    // its projected area times mean travel; common factors cancel.
    let used=0,available=0
    for(let i=0;i<faces.length;i+=6){
      const a=faces[i],b=faces[i+1],c=faces[i+2]
      const bx=p[b]-p[a],by=p[b+1]-p[a+1],bz=p[b+2]-p[a+2]
      const cx=p[c]-p[a],cy=p[c+1]-p[a+1],cz=p[c+2]-p[a+2]
      const l=faces[i+3],m=faces[i+4],n=faces[i+5]
      used+=(bx*cz-bz*cx)*(down[l]+down[m]+down[n])
      available+=((by*cz-bz*cy)*tx+(bx*cy-by*cx)*tz)*(draw[l]+draw[m]+draw[n])
    }
    if(used<=0||available<=0)return
    // Saturate both together, below the available gap and 7.5% of
    // ankle height on the walls. Scale the reference load with volume.
    const gain=.82*response*load/(load+94*(length/.14)**3/heel)
    const factor=gain/Math.hypot(available,used/.075)
    for(let i=0;i<points.length;i++){
      const {k}=points[i],shift=factor*used*draw[i+1]
      p[k]-=tx*shift;p[k+1]-=factor*available*down[i+1];p[k+2]-=tz*shift
    }
  }
}
