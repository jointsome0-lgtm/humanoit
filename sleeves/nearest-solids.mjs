// Local synthetic nearest-solid test. Static and refitted tree, ties,
// mirrored tibial frame, open sheet, tangent query, large/small scales,
// missing layer and the single-leaf root not seen in full fitted starters.
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'

const args=process.argv.slice(2)
if(args.includes('--help')||args.length!==2){
  console.log('node nearest-solids.mjs BASE_DIR NEW_DIR')
  console.log('Trusted Humanoit checkouts with dependencies installed. No packs required.')
  process.exit(args.includes('--help')?0:1)
}
const load=(root,path)=>import(pathToFileURL(resolve(root,path)).href)
const {Vector3}=await load(args[0],'node_modules/three/build/three.module.js')
const [before,after]=await Promise.all(args.map(root=>load(root,'src/extremities/leg-boundary.js')))
const vec=(...x)=>new Vector3(...x)
const results={queries:0,comps:0,hits:0,roots:0,refits:0,mirrors:0,ties:0,degenerate:0}
let seed=280022
function rand(){seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}
function grid(w,z,r,bend){
 const positions=[],indices=[]
 const delta=2*r/w,step=w+1
 for(let j=0;j<=w;j++)for(let i=0;i<=w;i++){
    positions.push(i*delta-r,j*delta-r,z+bend*r*Math.sin(3*i/w)*Math.sin(4*j/w))
    const k=j*step+i
    if(i*j)indices.push(k-step-1,k-step,k,k-step-1,k,k-1)
 }
 return {positions:new Float32Array(positions),indices:new Uint16Array(indices)}
}
const check=(a,b)=>{
 if(!(a.length===b.length&&a.every((v,i)=>Object.is(v,b[i]))))throw Error('query mismatch on '+results.queries)
 if(a.some(x=>!Number.isFinite(x)))throw Error('non-finite value '+results.queries)
 results.queries++;results.comps+=a.length;results.hits+=a.length/4
}
const callback=z=>(h,d)=>z.push(h,d.x,d.y,d.z)
for(const side of [1,-1])for(const scale of [.015625,.25,1,2,4,16]){
 const frame={ankle:vec(),out:vec(side,0,0),up:vec(0,1,0),front:vec(0,0,1),length:.38*scale}
 const make=(s,n,r,v)=>grid(s,n*scale,r*scale,v)
 for(const w of [1,3,9,18]){
  const outer=make(w,.016,.029,.013)
  const fixed=[{part:{id:'femur',kind:'bone',...make(w,.002,.023,0)}}]
  if(w>1){
    fixed.push({part:{id:'tibia',kind:'bone',...make(w,.005,.024,.18)}})
    fixed.push({part:{id:'soleus',layer:'deep',...make(w,.009,.027,.26)}})
    // First hit, tie and winner in separate leaves for one owner.
    const q=fixed[0].part
    q.indices=new Uint16Array([...q.indices,...q.indices.slice(0,12)])
    results.ties++
  }else results.roots++
  const build=lib=>lib.boundary(fixed,outer.indices,outer.positions,frame)
  const a=build(before),b=build(after)
  if(side<0)results.mirrors++
  for(let warp=0;warp<3;warp++){
    if(warp){
      for(const {part}of fixed)for(let i=2;i<part.positions.length;i+=3)part.positions[i]+=scale*(rand()-.5)*.0004
      a.update(outer.positions,frame);b.update(outer.positions,frame)
      results.refits++
    }
    for(let i=0;i<630;i++){
      const pt=i<60?vec((i%3-1)*scale*.023,(i%5-2)*scale*.0115,(i%7-1)*scale*.002):vec(scale*(rand()-.5)*.06,scale*(rand()-.5)*.06,scale*(rand()-.45)*.04)
      const reach=i<60?(i%4)*.002*scale:i%13===0?.000001:scale*rand()*.032
      const va=[],vb=[]
      a.clear(pt,reach,callback(va));b.clear(pt,reach,callback(vb))
      check(va,vb)
    }
  }
 }
}
// A deliberately collapsed first edge may give a NaN distance in Three.
// It must not replace the finite hit for that solid. A later call must
// not inherit the previous query's cuts.
{
 const frame={ankle:vec(),out:vec(1,0,0),up:vec(0,1,0),front:vec(0,0,1),length:.38}
 const sheet=grid(1,.004,.03,0)
 const vertices=new Float32Array([0,0,.001,0,0,.001,0,.04,.001,...sheet.positions])
 const fixed=[{part:{id:'femur',kind:'bone',indices:new Uint16Array([0,1,2,...sheet.indices.map(i=>i+3)]),positions:vertices}}]
 const outer=grid(2,.03,.03,0)
 const b=after.boundary(fixed,outer.indices,outer.positions,frame)
 for(let n=0;n<200;n++){
   const v=[]
   b.clear(vec(.003,n*.0001,0),.008,callback(v))
   assert.equal(v.length,4)
   assert(v.every(Number.isFinite))
   const none=[];b.clear(vec(0,0,-5),.008,callback(none));assert.equal(none.length,0)
   results.degenerate++
 }
}
console.log(JSON.stringify(results,null,2))
