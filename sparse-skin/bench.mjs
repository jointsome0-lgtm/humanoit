// node bench.mjs ./baseline/src/posing/deform.js ./candidate/src/posing/deform.js
// Synthetic skinning only; batch medians, not animation FPS.
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'

const n=54000
const joints=Array.from({length:340},(_,i)=>({elements:Array.from({length:16},(_,j)=>Math.sin(i+j))}))
const src=Float32Array.from({length:3*n},(_,i)=>Math.sin(i*.01))
const paths=process.argv.slice(2)
assert(paths.length===2,'Expected baseline and candidate module paths')
const runs=await Promise.all(paths.map(async p=>(await import(pathToFileURL(resolve(p)))).bindDeform(joints)))

function synthetic(cluster){
  const offsets=new Uint32Array(n+1),ids=[],factors=[]
  let seed=1234
  const random=()=>((seed=Math.imul(seed,1664525)+1013904223>>>0)/2**32)
  for(let i=0;i<n;i++){
    // Loose patches of rigid skin; the rest has two to twelve influences.
    const count=i%cluster<cluster/2?1:2+Math.floor(11*random()**3)
    const joint=Math.floor(i/13)
    let total=0
    for(let j=0;j<count;j++){
      ids.push((joint+j)%joints.length)
      const f=1/(1+j+random())
      factors.push(f);total+=f
    }
    for(let j=offsets[i];j<factors.length;j++)factors[j]/=total
    offsets[i+1]=ids.length
  }
  return {offsets,jointIds:Uint16Array.from(ids),weights:Float32Array.from(factors)}
}

const median=a=>a.toSorted((a,b)=>a-b)[a.length>>1].toFixed(3)
for(const cluster of [512,2]){
  const skin=synthetic(cluster),buffers=[src.slice(),src.slice()],times=[[],[]]
  for(let i=-6;i<21;i++){
    joints[0].elements[12]=i*.01
    for(const j of [i&1,1-(i&1)]){
      const run=runs[j],out=buffers[j],start=performance.now()
      for(let k=0;k<6;k++)run(skin,src,out)
      const elapsed=(performance.now()-start)/6
      if(i>=0)times[j].push(elapsed)
    }
    assert(Buffer.from(buffers[0].buffer).equals(Buffer.from(buffers[1].buffer)))
  }
  console.log(cluster===2?'alternating':'clustered',skin.weights.length,'entries; ms/pass',...times.map(median),
    'paired saving (ms)',median(times[0].map((v,i)=>v-times[1][i])))
}
