// node compare-inertia.mjs /path/to/baseline /path/to/candidate > inertia.json
// Synthetic tapered tube. Each series reports posterior skin travel in mm
// along the rotating shin's outward axis, not world motion or a bone angle.
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'

const roots=process.argv.slice(2)
assert.equal(roots.length,2,'Usage: node compare-inertia.mjs <baseline> <candidate>')
const times=Array.from({length:16},(_,i)=>i/60)

function fixture(){
  const jointNames=['thigh_l','calf_l','foot_l','ball_l']
  const joints=Float32Array.of(.09,.87,0, .09,.48,0, .09,.08,0, .09,.04,.14)
  const rotations=Float32Array.from({length:16},(_,i)=>+(i%4===3))
  const points=[],faces=[],n=24
  for(let j=0;j<=54;j++){
    const r=.035+.02*Math.exp(-(((j-35)/13)**2))
    for(let i=0;i<n;i++){
      const angle=2*Math.PI*i/n,a=j*n+i,b=j*n+(i+1)%n
      points.push(.09+r*Math.cos(angle),.01*j,1.18*r*Math.sin(angle))
      if(j)faces.push(a-n,a,b-n,b-n,a,b)
    }
  }
  const positions=Float32Array.from(points)
  const body={jointNames,anchor:positions.slice(),triangles:Uint32Array.from(faces)}
  return {body,rest:{positions,joints,rotations}}
}

async function measure(root){
  const url=pathToFileURL(resolve(root,'src/extremities/lower-leg.js'))
  const {lowerLeg,applyLowerLeg}=await import(url.href)
  const {body,rest}=fixture()
  const leg=lowerLeg(body,rest,0),digits={left:{calfResponse:100}}
  const {k}=leg.points.find(p=>p.b<-.99&&Math.abs(p.t-.625)<.01)
  function trace({incoming=0,outgoing=0,pre=1/60,slide=0,accel=0,inertia=65}){
    const settings={calfVolume:true,gravity:0,inertia}
    const mm=[]
    let previous
    for(const time of [-pre,...times]){
      const f=structuredClone(rest),dx=slide*Math.min(time,0)+.5*accel*time*time
      const yaw=time*(time<0?incoming:outgoing),c=Math.cos(yaw),s=Math.sin(yaw)
      // Twist the shin about its shaft without turning the foot. For a
      // translation move every joint and the whole tube together.
      f.rotations.set([0,Math.sin(yaw/2),0,Math.cos(yaw/2)],4*leg.ids.calf)
      for(let i=0;i<f.joints.length;i+=3)f.joints[i]+=dx
      for(let i=0;i<f.positions.length;i+=3){
        const x=rest.positions[i]-leg.basis.ankle.x,z=rest.positions[i+2]
        f.positions[i]=leg.basis.ankle.x+dx+c*x+s*z
        f.positions[i+2]=-s*x+c*z
      }
      const x=f.positions[k],z=f.positions[k+2]
      previous=applyLowerLeg(body,rest,f,digits,[0,0],null,{time,previous,settings})
      assert.ok(previous[0].volume,'Fitted calf volume is required')
      const travel=1000*(c*(f.positions[k]-x)-s*(f.positions[k+2]-z))
      assert.ok(Number.isFinite(travel))
      if(time>=0)mm.push(travel)
    }
    return mm
  }

  // Reversal and hold use regular 60 Hz samples. For translation, vary
  // only the incoming interval: a parabola has constant acceleration,
  // whereas a sudden stop is under-resolved and depends on sampling.
  const reversal={plus3ToMinus3:trace({incoming:3,outgoing:-3}),minus3ToPlus3:trace({incoming:-3,outgoing:3})}
  const hold={plus6:trace({incoming:6}),minus6:trace({incoming:-6}),inertiaOff:trace({incoming:6,inertia:0})}
  const intervals=motion=>({
    pre120ms:trace({...motion,pre:.12}),pre60Hz:trace(motion),pre120Hz:trace({...motion,pre:1/120})
  })
  const smooth=intervals({accel:6}),stop=intervals({slide:.5})
  // Remove common static bias without rectifying or smoothing the rebound.
  const decay=hold.plus6.map((x,i)=>(x-hold.minus6[i])/2)
  const summary={
    reversalFirstMM:[reversal.plus3ToMinus3[1],reversal.minus3ToPlus3[1]],
    smoothFirstMM:Object.values(smooth).map(series=>series[1]),
    stopFirstMM:Object.values(stop).map(series=>series[1]),
    holdFirstMM:[hold.plus6[1],hold.minus6[1]],decayAt100msMM:decay[6],decayAt250msMM:decay[15]
  }
  return {summary,reversal,smooth,stop,hold,decay}
}

const output={timeMs:times.map(t=>1000*t),postHz:60,travelUnit:'mm',twistUnit:'rad/s',stopSpeedMps:.5,
  smoothAccelerationMps2:6,incomingMs:[120,1000/60,1000/120],
  baseline:await measure(roots[0]),candidate:await measure(roots[1])}
console.log(JSON.stringify(output,(_,x)=>typeof x==='number'?+x.toFixed(8):x,2))
