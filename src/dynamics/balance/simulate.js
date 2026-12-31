// Both runs share a contact law. Only the feedback policy changes.
// Neither controller is given the deck schedule or future commands.
import {simulation} from './world.js'
import {send} from './request.js'
import {prepare} from './controller.js'
import {probe} from './measure.js'
import {impact} from './impact.js'
import {cases,rate,ticks,stride,down,up,col} from './record.js'

const hz=720
export function record({fit,mass=70,mm=90,scenario='back',push=null,pair='base'},version,progress=()=>{}){
  if(!['base','mixed'].includes(pair)||!Object.hasOwn(cases,scenario)||!Number.isFinite(mm)||mm<0||mm>180||
    !Number.isFinite(mass)||mass<35||mass>140||!['before','after'].includes(version))
    throw RangeError('Invalid lab settings')
  const {at,lag,signs}=cases[scenario]
  const waves=signs.map((d,i)=>[(at+lag*i)/rate,mm*d,.25])
  const sim=simulation(structuredClone(fit),{mass,hz,friction:.7,waves})
  const {s,tracker}=sim,b=s.body,weight=b.total*9.81
  if(s.substeps*rate!==hz||s.commandHz!==240)throw Error('Unexpected solver rate')
  prepare({s,tracker},{
    baseline:pair==='base'&&version==='before',
    coupled:pair==='mixed'&&version==='after',
  })
  const pulse=push?impact(b,push,s.substeps):null
  const analysis=probe(b)
  const data=new Float64Array(stride*ticks)
  let peak=0,n=0,atPeak=0,startY=0,endSpeed=0,peak50=0
  let pitch=0,tilt=0,both=true,held=true
  const bounds={minX:0,maxX:0,minZ:0,maxZ:0,height:0}
  function include([x,y,z]){
    bounds.minX=Math.min(x,bounds.minX);bounds.maxX=Math.max(x,bounds.maxX)
    bounds.minZ=Math.min(z,bounds.minZ);bounds.maxZ=Math.max(z,bounds.maxZ)
    bounds.height=Math.max(y,bounds.height)
  }
  // A 50 ms rolling mean at simulation resolution, not the playback FPS.
  const window=new Float64Array(hz/20)
  let total=0,j=0,instant=0,mean=0
  b.meter=body=>{
    let normal=0
    for(const leg of body.legs)for(const p of leg.pads)normal+=p.force[1]
    const f=normal/weight
    instant=Math.max(instant,f)
    total+=f-window[j%window.length]
    window[j++%window.length]=f
    mean=total/Math.min(j,window.length)
    if(j>=window.length)peak50=Math.max(peak50,mean)
  }
  for(let k=1;k<=ticks&&!s.failed;k++){
    instant=0
    sim.tick()
    analysis.sample(s,k,sim.floor)
    const {force,feet}=s.support
    const r=data.subarray((k-1)*stride,k*stride)
    r[col.floor]=sim.floor
    r[col.vertical]=force[1]/weight
    r[col.left]=feet[0].force[1]/weight
    r[col.right]=feet[1].force[1]/weight
    r[col.peak]=instant
    r[col.speed]=Math.hypot(...b.velocity)
    r[col.steps]=s.steps
    r[col.wait]=tracker.wait?1:0
    r[col.hipY]=b.q[1]
    if(k===down)startY=b.q[1]
    r[col.depth]=k>=down?1000*(startY-b.q[1]):0
    r[col.vertical50]=mean
    r.set(b.com,col.comX)
    if(instant>peak){peak=instant;atPeak=k}
    // Same release/settling gates as the original R exercise.
    if(k>=79&&k<=102)pitch+=b.q[5]/24
    const loaded=Math.min(r[col.left],r[col.right])>.04
    if(k>ticks-48){
      endSpeed=Math.max(endSpeed,r[col.speed])
      tilt=Math.max(tilt,Math.hypot(b.q[5]-pitch,b.q[4])*180/Math.PI)
      both&&=loaded
    }
    if(k<=up&&k>=up-24&&(up-k)%6===0)held&&=loaded&&Math.abs(r[col.depth]-100)<=15
    let i=14
    function add(v){r.set(v,i);i+=3}
    function axes(m){add(m[0]);add(m[1])}
    const f=s.figure
    add(f.hip);axes(f.axes)
    include(f.head);include(f.hip)
    for(let a=0;a<2;a++){
      const arm=f.arms[a],l=f.legs[a],foot=s.task.feet[a]
      add(arm.shoulder);add(arm.elbow);add(arm.hand)
      include(l.ankle);include(l.ball);include(l.knee);include(arm.hand);include(arm.elbow)
      axes(l.upper);axes(l.lower);axes(l.foot);axes(l.toes)
      r[i++]=foot.pitch;r[i++]=foot.lift
    }
    if(i!==stride||!r.every(Number.isFinite))throw Error('Invalid simulation frame')
    n=k
    if((k===down||k===up)&&!s.failed)send(s,{lowerMM:k===down?100:0})
    if(k%96===0)progress(k/ticks)
  }
  const complete=n===ticks&&!s.failed
  const stable=complete&&endSpeed<.08&&tilt<8&&both
  const ok=stable&&held&&Math.abs(data[(ticks-1)*stride+col.depth])<=15
  return {version,data,weight,probe:analysis.data,events:analysis.events,n,pulse,peak,peak50,atPeak,hz,bounds,stable,ok,held:n>=up?held:null,
    endSpeed:complete?endSpeed:null,stop:s.failed||null}
}
