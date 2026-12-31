import {clamp,smooth} from './contact.js'

// The two rounded seat pads in Studio. No renderer in workers or headless.
export const cushion={yaw:.11,hip:.537,x:.365,y:.376,z:-.076,w:.726,h:.124,d:.52,r:.040}
const C=cushion,cos=Math.cos(C.yaw),sin=Math.sin(C.yaw),cache=new WeakMap()
// A pressure cue for the viewer, not a displacement or force limit.
const pressureDepth=.012
function slack(gap,reach){
  return gap>0&&gap<reach?gap*smooth(1-gap/reach):0
}

// Drop below the flat top of the nearest cushion, in sofa coordinates.
function drop(x,z){
  const dx=Math.max(0,Math.abs(Math.abs(x)-C.x)-C.w*.5+C.r)
  const dz=Math.max(0,Math.abs(z-C.z)-C.d*.5+C.r)
  return dx||dz?C.r-Math.sqrt(Math.max(0,C.r*C.r-dx*dx-dz*dz)):0
}

function patch(body){
  let points=cache.get(body)
  if(!points){
    const a=body.anchor
    points=[]
    // Material bounds of the gluteal sculpt and proximal thigh. Not hands,
    // shins or skirt samples that happen to pass through the same space.
    for(let k=0;k<a.length;k+=3)if(Math.abs(a[k])<.215&&a[k+1]>.64&&a[k+1]<1.07&&a[k+2]<.102)
      points.push(k)
    cache.set(body,points)
  }
  return points
}

export function undoSeat(p,undo){
  for(let i=0;i<undo.length;i+=2)p[undo[i]]+=undo[i+1]
}

// Displacement control, not a second source of body weight. Contact uses
// the actual cushion height under each sample, including the central seam.
// A displacement parallel to Y preserves the signed XZ area of each face:
// its exact swept volume is that area times mean corner displacement.
export function seatContact(body,frame,gain=1,pressure){
  if(!body.topology||!(gain>0))return
  const hip=3*body.jointNames.indexOf('thigh_l')
  if(hip<0)return
  const {joints:j,positions:p}=frame,scale=j[hip+1]/C.hip
  if(!(scale>0))return
  const top=(C.y+C.h*.5)*scale
  const radius=C.r*scale,reach=C.h*scale,limit=.5*radius*gain
  const {offsets,neighbors}=body.topology,undo=[],free=[]
  let left=0,right=0,roomL=0,roomR=0
  for(const k of patch(body)){
    const y=p[k+1],z=p[k+2]-j[hip+2]
    if(y>top+reach||y<top-2*radius)continue
    const x0=(cos*p[k]-sin*z)/scale,z0=(sin*p[k]+cos*z)/scale
    const a0=drop(x0,z0)
    const depth=top-a0*scale-y
    if(a0>=C.r&&y<=top||depth>=radius)continue
    const i=k/3,pressed=Math.max(0,depth),free0=slack(y-top,reach)
    let ax=0,area=0,az=0,edge=0,share=1
    for(let e=offsets[i];e<offsets[i+1];e+=2){
      const a=3*neighbors[e],b=3*neighbors[e+1]
      const x=p[a]-p[k],dy=p[a+1]-y,v=p[a+2]-p[k+2]
      const X=p[b]-p[k],Y=p[b+1]-y,V=p[b+2]-p[k+2]
      ax+=dy*V-v*Y;area+=x*V-X*v;az+=x*Y-dy*X
      // After endpoint projection, only correct edges that really cut
      // the curved seat. Equal travel minimises the squared corrections
      // needed to clear the midpoint; a high neighbour needs none.
      const u=(cos*x-sin*v)/scale,v0=(sin*x+cos*v)/scale
      const a1=drop(x0+u,z0+v0)
      if(!a0&&!a1)continue
      const am=drop(x0+.5*u,z0+.5*v0)
      if(am>=C.r)continue
      const other=a1>=C.r?0:top-a1*scale-p[a+1]
      const cut=top-am*scale-y-.5*(dy+pressed+Math.max(0,other))
      if(cut>0)edge=Math.max(edge,cut)
      else if(free0){
        // Spend only existing clearance on the return. At full travel
        // the two corners can lower this midpoint by at most "room".
        const room=.25*(free0+slack(p[a+1]-top,reach))
        share=Math.min(share,-cut/room)
      }
    }
    if(area<=0)continue
    const x=body.anchor[k],side=.5+.5*Math.sign(x)
    const w=smooth(2*area/Math.sqrt(ax*ax+area*area+az*az))
    if(pressed+edge>0){
      const contact=w*smooth(2*(1-depth/radius))*smooth(2*(1-a0/C.r))
      const d=contact*Math.min(pressed+edge,limit)
      left+=area*side*d;right+=area*(1-side)*d
      undo.push(k+1,d)
      if(pressure)pressure[i]=Math.max(pressure[i],clamp(d/pressureDepth))
    }else{
      // Independent volume budgets, even for disconnected lobes.
      // The medial attachment from the glute sculpt is immobile on
      // the free boundary, not an inlet to the opposite side.
      const border=Math.min(.215-Math.abs(x),.102-body.anchor[k+2],
        body.anchor[k+1]-.64,1.07-body.anchor[k+1])
      const room=w*free0*share*smooth(Math.abs(x)/.041)**2*smooth(border/C.r)
      roomL+=area*side*room;roomR+=area*(1-side)*room
      free.push(k+1,room,side)
    }
  }
  if(!undo.length)return
  // Minimum squared travel weighted by available compliance on each side.
  // Return volume in proportion to the actual clearance of the nearby
  // skin. Half the slack leaves room above the cushion, even at its rim.
  const l=clamp(left/Math.max(1e-12,roomL),0,.5)
  const r=clamp(right/Math.max(1e-12,roomR),0,.5)
  for(let i=0;i<free.length;i+=3){
    const d=free[i+1]*(r+(l-r)*free[i+2])
    if(d)undo.push(free[i],-d)
  }
  // Don't change a normal before its neighbours are sampled. Keep actual
  // float travel so Dynamics can undo the source before its own IK pass.
  for(let i=0;i<undo.length;i+=2){
    const k=undo[i],y=p[k]
    p[k]+=undo[i+1]
    undo[i+1]=y-p[k]
  }
  return undo
}
