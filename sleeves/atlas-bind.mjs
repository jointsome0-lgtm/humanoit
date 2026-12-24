// Node 24. Measures binding from local packs already in memory (not disk IO).
// A fresh child measures its first bind, or an alternating series of refits.
import assert from 'node:assert/strict'
import {fork} from 'node:child_process'
import {realpathSync} from 'node:fs'
import {join} from 'node:path'
import {fileURLToPath,pathToFileURL} from 'node:url'
import {setImmediate} from 'node:timers/promises'

const args=process.argv.slice(2)
if(args.includes('--help')||args.length<2){
  console.log('node atlas-bind.mjs BASE_DIR NEW_DIR [--passes=12] > report.json')
  console.log('Runs the two local Humanoit checkouts. Use trusted code only. Petite, both sides, 45-part atlas.')
  process.exit(args.includes('--help')?0:1)
}
const [a,b,opt]=args
assert.ok(args.length<=3&&(!opt||/^--passes=[1-9]\d?$/.test(opt)),'Invalid arguments')
const n=opt?+opt.slice(9):12
const roots=[realpathSync(a),realpathSync(b)]
const sides=['left','right']
const load=(j,file)=>import(pathToFileURL(join(roots[j],file)).href)

async function measure({first,side,fresh}){
  const {rig}=await load(first,'scripts/qa/shape.mjs')
  const {calculate}=await load(first,'src/app/models.js')
  const {stateFor}=await load(first,'src/app/runtime.js')
  const {legAtlas}=await load(first,'src/platform/leg-atlas.js')
  const body=await rig(),atlas=await legAtlas()
  const {rest}=calculate(body,stateFor('asian','epic'))
  assert.equal(atlas?.size,45,'Need the local 45-part lower-leg atlas')
  const make=[]
  for(const key of (fresh?[first]:[first,1-first]))
    make[key]=(await load(key,'src/extremities/leg-atlas.js')).bindLegAtlas
  async function memory(){
    for(let i=0;i<3;i++){await setImmediate();global.gc()}
    return process.memoryUsage()
  }
  async function bind(j){
    const before=fresh?null:await memory()
    const t=performance.now()
    const v=make[j](body,side,rest,atlas)
    const row={j,ms:performance.now()-t}
    assert.equal(v.parts.length,45)
    if(!fresh){
      const after=await memory()
      row.buffers=after.arrayBuffers-before.arrayBuffers
      row.heap=after.heapUsed-before.heapUsed
      v.update(rest)
      row.growth=(await memory()).arrayBuffers-after.arrayBuffers
    }
    assert.ok(v.parts.every(p=>p.positions?.length&&Number.isFinite(p.positions[0])))
    return row
  }
  if(fresh)return bind(first)
  const rows=[]
  for(let i=-2;i<n;i++){
    const j=(first+i+2)%2
    const order=[await bind(j),await bind(1-j)]
    if(i>=0)rows.push({side,order})
  }
  return rows
}
function child(spec){
  return new Promise((resolve,reject)=>{
    const p=fork(fileURLToPath(import.meta.url),args,{execArgv:['--expose-gc'],stdio:['ignore','ignore','inherit','ipc']})
    let result
    p.once('message',r=>{result=r})
    p.once('error',reject)
    p.once('exit',code=>code===0&&result?resolve(result):reject(new Error('Child failed')))
    p.send(spec)
  })
}
function stats(a){
  const values=a.slice().sort((x,y)=>x-y),size=values.length
  assert.ok(size&&values.every(Number.isFinite))
  const median=(values[Math.floor((size-1)/2)]+values[Math.floor(size/2)])/2
  return {n:size,median,p95:values[Math.ceil(.95*size)-1],max:values.at(-1)}
}
if(process.send){
  process.once('message',async opts=>process.send(await measure(opts),()=>process.disconnect()))
}else{
  const fresh=[],warm=[]
  for(let i=0;i<n;i++)for(let j=0;j<2;j++){
    const first=(i+j)%2,side=sides[(j+Math.floor(i/2))%2]
    const order=[]
    for(const k of [first,1-first])order.push(await child({first:k,side,fresh:true}))
    fresh.push({side,order})
    console.error('first',side,i,order.map(t=>t.ms.toFixed(1)).join(' / '),'ms',first?'B→A':'A→B')
  }
  for(const side of sides)for(const first of [0,1]){
    warm.push(...await child({first,side,fresh:false}))
    console.error('refit',side,first?'B first':'A first')
  }
  const summary={}
  for(const [kind,rows] of Object.entries({fresh,warm}))for(const side of [...sides,'both']){
    const picks=rows.filter(x=>side==='both'||x.side===side)
    const sample=(j,k)=>picks.map(x=>x.order.find(p=>p.j===j)[k])
    const [before,after]=[0,1].map(j=>stats(sample(j,'ms')))
    const diff=({order:[u,v]})=>(v.ms-u.ms)*(u.j?-1:1)
    const pairedDelta=stats(picks.map(diff))
    const byFirst=[0,1].map(j=>picks.filter(x=>x.order[0].j===j).map(diff)).map(v=>v.length?stats(v).median:null)
    const item={before,after,pairedDelta,byFirst}
    if(kind==='warm')for(const k of ['buffers','heap','growth'])item[k]=[0,1].map(j=>stats(sample(j,k)).median)
    summary[kind+'-'+side]=item
    console.error(kind,side,'n='+before.n,...[before,after].map(g=>g.median.toFixed(1)+' / '+g.p95.toFixed(1)),'ms')
  }
  console.log(JSON.stringify({node:process.version,unit:'ms',parts:45,passes:n,summary,fresh,warm},null,2))
}
