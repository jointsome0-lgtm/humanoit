// node check-pads.mjs /path/to/base /path/to/patch
// Each checkout needs its normal dependencies, but no character packages.
import assert from 'node:assert/strict'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
async function load(root){
  return (await import(pathToFileURL(resolve(root,'src/dynamics/contact.js')))).handContact
}
assert.equal(process.argv.length,4,'usage: node check-pads.mjs BASE_TREE CANDIDATE_TREE')
const base=await load(process.argv[2]),patch=await load(process.argv[3])
const clock=()=>{const {system,user}=process.threadCpuUsage();return system+user}
const rand=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/4294967296)
const digits=['thumb','index','middle','ring','pinky']
// density is the probability of drawing a point around a pad, not
// the fraction in contact. At density 1 all points start inside pads.
function sample(n,density,seed,alike=false){
  const r=rand(seed),joints=[],ids={side:[]},regions={torso:[],arms:[],legs:[],hands:[]},pads=[]
  for(const side of ['l','r']){
    const sign=side==='l'?1:-1
    const x=(alike ? .008 : .205)*sign,y=1+.06*r(),z=.015*(r()-.5)
    function bone(name,...args){ids[name+'_'+side]=joints.length/3;joints.push(...args)}
    bone('hand',x,y,z)
    for(const [i,name] of digits.entries()){
      const u=x+(i-2)*(alike ? .007 : .018),v=y-.115+.009*r()
      bone(name+'_02',u,v+.02,z)
      bone(name+'_03',u,v,z+.006)
      pads.push([u,v-.0084,z+.00852,i ? .0085 : .011])
    }
  }
  const p=new Float32Array(3*n),pressure=new Float32Array(n),groups=['torso','arms','legs','hands']
  for(let i=0;i<n;i++){
    const [x,y,z,rad]=pads[i%10]
    const region=groups[i%17<9?0:i%17<12?1:i%17<16?2:3]
    regions[region].push(i)
    ids.side[i]=r()<.5?'l':'r'
    if(r()<density){
      const w=density===1 ? .8 : 9
      p.set([x+(r()-.5)*rad*w,y+(r()-.5)*rad*w,z+(r()-.5)*rad*w],3*i)
    }else p.set([(r()-.5)*.72,r()*1.84,(r()-.5)*.40],3*i)
    if(i%31===0)pressure[i]=r()
  }
  return {frame:{joints,positions:p.slice()},regions,ids,pressure:pressure.slice(),reset(out){out.frame.positions.set(p);out.pressure.set(pressure)}}
}
const bytes=a=>Buffer.from(a.buffer,a.byteOffset,a.byteLength)
function run(s,fn,soft=1){return fn(s.frame,s.regions,s.ids,soft,s.pressure)}
let checks=0,active=0
for(let seed=0;seed<1024;seed++){
 const density=[0,.04,.5,1][seed%4],soft=[0,.005,.5,1,1.7][seed%5]
 const a=sample((seed*53)%2048,density,seed,Boolean(seed&4)),b=structuredClone({...a,reset:undefined})
 for(let step=0;step<3;step++){
  const x=run(a,base,soft),y=run(b,patch,soft)
  assert.deepEqual(x,y)
  assert(bytes(a.frame.positions).equals(bytes(b.frame.positions)), 'positions '+seed)
  assert(bytes(a.pressure).equals(bytes(b.pressure)), 'pressure '+seed)
  checks++;active+=x.count>0
 }
}
console.log(JSON.stringify({checks,active}))
if(process.env.CORRECTNESS_ONLY==='1')process.exit(0)
for(const [name,n,density] of [['sparse',32000,0],['near',32000,.1],['dense',32000,.5],['inside',32000,1],['small',1024,.1]]){
 const cases=Array.from({length:6},(_,i)=>sample(n,density,8101+i))
 for(const a of cases){
   const b=structuredClone({...a,reset:undefined})
   assert.deepEqual(run(a,base),run(b,patch))
   assert(bytes(a.frame.positions).equals(bytes(b.frame.positions)))
   assert(bytes(a.pressure).equals(bytes(b.pressure)))
 }
 // Both times include identical input resets, exclude fixture construction
 // and validation, and alternate which implementation runs first.
 const batch=fn=>{
    let count=0
    const start=clock()
    for(let j=0;j<(n>2000?2:36);j++)for(const s of cases){
     s.reset(s)
     count+=run(s,fn).count
    }
    return [(clock()-start)/(cases.length*(n>2000?2:36)),count]
 }
 const measurements=[]
 for(let r=-10;r<24;r++){
   const p=r%2===0?[batch(base),batch(patch)]:[batch(patch),batch(base)].reverse()
   assert.equal(p[0][1],p[1][1])
   if(r>=0)measurements.push(p.map(x=>+x[0].toFixed(3)))
 }
 function median(L){const a=[...L].sort((a,b)=>a-b);return (a[11]+a[12])/2}
 const [oldUs,newUs]=[0,1].map(i=>median(measurements.map(p=>p[i])))
 console.log(JSON.stringify({name,n,oldUs,newUs,ratio:newUs/oldUs,wins:measurements.filter(x=>x[0]>x[1]).length,measurements}))
}
