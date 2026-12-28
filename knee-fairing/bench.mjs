// node bench.mjs <base checkout> <candidate checkout> [reverse]
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
const [base,candidate,reverse]=process.argv.slice(2)
const load=(root,file)=>import(pathToFileURL(resolve(root,file)))
const {mannequin}=await load(base,'tests/fixtures/mannequin.mjs')
const {lowerLeg}=await load(base,'src/extremities/lower-leg.js')
const {body,rest}=mannequin()
const legs=[0,1].map(i=>lowerLeg(body,rest,i))
rest.calfPadding=[0,1]
const versions=[]
for(const root of reverse?[candidate,base]:[base,candidate]){
  const {kneeFold,seatedCrease}=await load(root,'src/extremities/knee-fold.js')
  const [left,right]=legs.map((leg,i)=>kneeFold(body,rest,leg,i))
  const crease=seatedCrease(body)
  versions.push({left,right,crease})
}
if(reverse)versions.reverse()
function pose(angle,kneel=true,footsie=false){
  const joints=rest.joints.slice(),r=angle*Math.PI/180
  for(const {ids:{foot,calf}} of legs){
    joints[3*foot+1]=joints[3*calf+1]-.4*Math.cos(r)
    joints[3*foot+2]=joints[3*calf+2]-.4*Math.sin(r)
  }
  return {joints,kneel:kneel?{angle}:null,footsie,positions:rest.positions.slice()}
}
function equal(a,b){
  if(!a||!b)return assert.equal(a,b)
  assert(Buffer.from(a.buffer,a.byteOffset,a.byteLength).equals(Buffer.from(b.buffer,b.byteOffset,b.byteLength)))
}
function verify(Type){
  let count=0
  for(const angle of [0,55,65,93,97,98,120,148,154,161,100,0]){
    for(const kneel of [true,false])for(const footsie of [true,false])for(const gain of [0,.37,1]){
      const input=pose(angle,kneel,footsie)
      input.positions=Type.from(rest.positions,(p,i)=>p+.001*Math.sin(i+angle))
      const frames=[structuredClone(input),structuredClone(input)]
      for(const key of kneel?['crease','left','right']:['left','right']){
        const before=frames[0].positions.slice()
        const [a,b]=versions.map((v,i)=>v[key](frames[i],gain))
        equal(a,b);equal(frames[0].positions,frames[1].positions)
        if(angle===148&&gain===1){
          assert(before.some((p,i)=>p!==frames[0].positions[i]),key+' inactive')
          if(key!=='crease')assert(footsie?a===null:a.length>0)
        }
      }
      count++
    }
  }
  console.log(Type.name,count,'cases: byte-identical positions and deltas')
}
const frame=pose(148),N=500
function batch({left,right,crease},seat){
  const start=process.threadCpuUsage()
  for(let i=0;i<N;i++){
    frame.positions.set(rest.positions)
    if(seat)crease(frame)
    else {left(frame,1);right(frame,1)}
  }
  const {user,system}=process.threadCpuUsage(start)
  return (user+system)/N
}
const median=a=>{const s=a.toSorted((x,y)=>x-y);return (s[3]+s[4])/2}
console.log(process.version,'vertices',body.anchor.length/3,'order',reverse?'BA':'AB','iterations',N)
verify(Float32Array)
for(const seat of [false,true]){
  const times=[[],[]]
  for(let k=-4;k<8;k++){
    for(const i of ((k&1)^Number(Boolean(reverse)))?[1,0]:[0,1]){
      const us=batch(versions[i],seat)
      if(k>=0)times[i].push(us)
    }
  }
  const [a,b]=times.map(median)
  console.log(seat?'seatedCrease':'kneeFold x2','us/call',JSON.stringify(times))
  console.log('medians',a.toFixed(2),b.toFixed(2),'reduction %',((1-b/a)*100).toFixed(1))
}
verify(Float64Array)
