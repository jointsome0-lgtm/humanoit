// Synthetic checks only. Usage: node edge-check.mjs BASE_TREE CANDIDATE_TREE
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
async function load(root){
  return (await import(pathToFileURL(resolve(root,'src/dynamics/contact.js')))).handContact
}
const oldFn=await load(process.argv[2]),newFn=await load(process.argv[3])
const names=['thumb','index','middle','ring','pinky']
const F=new Float32Array(1),B=new Uint32Array(F.buffer)
function neighbor(x,dir){F[0]=x;B[0]+=dir*(x<0?-1:1);return F[0]}
function setup(hand,axis,sign,offset,multi){
 const j=[],p=[],pressure=[],ids={side:[]}
 const r={arms:[],torso:[],hands:[],legs:[]}
 function pt(d){
   const xyz=[offset,offset,offset]
   xyz[axis]+=sign*d
   return xyz
 }
 function joint(n,d){ids[n]=j.length/3;j.push(...pt(d))}
 function push(group,d,who,initial=0){
   ids.side.push(who);r[group].push(p.length/3);p.push(...pt(d));pressure.push(initial)
 }
 const other=hand==='l'?'r':'l'
 for(const side of [hand,other]){
   const t=side===hand?0:multi ? .015 : 1.82
   joint('hand_'+side,t)
   for(let n=0;n<5;n++)for(const k of ['02','03'])
     joint(names[n]+'_'+k+'_'+side,t+[0,.016,.044,.077,.251][n])
 }
 // The thumb moves this sample into reach of the next pad.
 push('arms',.007,other)
 push('torso',.010,hand)
 // Inside the pinky sphere but outside the palm cutoff.
 push('legs',.249,hand)
 push('arms',.004,hand)
 push('hands',.009,other)
 push('hands',-.002,hand)
 push('hands',-.006,other,.92)
 // Sample at and either side of the bounds, response and palm cutoffs.
 for(const a of [-.011,.0245,.0855,.2595,-.022,.022,.033,.245]){
   for (const dir of [-1,0,1]){
     const d=(neighbor(offset+sign*a,dir)-offset)*sign
     push('torso',d,hand)
     push('hands',d,hand)
   }
 }
 return {frame:{positions:Float32Array.from(p),joints:Float32Array.from(j)},r,ids,pressure:Float32Array.from(pressure)}
}
let n=0
for(const hand of ['l','r'])for(const axis of [0,1,2])for(const sign of [-1,1])for(const offset of [0,-.42,.56789,4])for(const multi of [false,true])for (const gain of [0,.3,1,2]){
 const a=setup(hand,axis,sign,offset,multi),b=structuredClone(a),seed=a.frame.positions.slice()
 for(let step=0;step<5;step++){
   const old=oldFn(a.frame,a.r,a.ids,gain,a.pressure),next=newFn(b.frame,b.r,b.ids,gain,b.pressure)
   assert.deepEqual(a.frame.positions,b.frame.positions)
   assert.deepEqual(a.pressure,b.pressure)
   assert.deepEqual(old,next)
   if(!multi&&step===0&&gain===1){
      const q=sign*(a.frame.positions[axis]-seed[axis])
      assert(q>.0011&&q<.0014)
      assert.equal(a.frame.positions[6+axis],seed[6+axis])
      assert.equal(a.frame.positions[9+axis],seed[9+axis])
   }
   n++
 }
}
console.log('identical adversarial steps',n)
