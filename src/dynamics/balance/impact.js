// The command goes only to the world. The policy gets no packet or cue.
// Each interval integrates the exact area of a raised cosine pulse.
import {ticks,rate} from './record.js'

// Owned by the physical plant. A controller can observe the response,
// not the time, magnitude or direction of a scheduled impulse.
const sources=new WeakMap()
const idle=[]
export function sampleLoads(body,dt){
  return sources.get(body)?.(dt)??idle
}

export const duration=16
export const axes={front:[0,0,1],back:[0,0,-1],left:[1,0,0],right:[-1,0,0]}
const area=x=>x-Math.sin(2*Math.PI*x)/(2*Math.PI)

export function impact(body,push,ratio){
  const {at,direction,ns}=push
  if(!Number.isSafeInteger(at)||at<1||at+duration>ticks||
     !Object.hasOwn(axes,direction)||!Number.isFinite(ns)||ns<=0||ns>48)
    throw RangeError('Invalid trunk impulse')
  const axis=axes[direction]
  const first=at*ratio,length=duration*ratio
  const history={at,axis,ns,direction,received:0,samples:[]}
  let index=0
  sources.set(body,h=>{
    const i=index++-first
    if(i<0||i>=length)return idle
    const w=(area((i+1)/length)-area(i/length))/h
    const force=axis.map(x=>w*(ns*x))
    const p=body.trunk.p,q=body.markers.shoulders.p
    const location=Array.from(p,(v,j)=>v+.72*(q[j]-v))
    const n=Math.floor(i/ratio)
    const sample=history.samples[n]??={location,meanN:0}
    const impulse=h*Math.hypot(...force)
    sample.meanN+=impulse*rate
    history.received+=impulse
    return [{location,frame:body.trunk,force,lambda:force.map(f=>f*h)}]
  })
  return history
}
