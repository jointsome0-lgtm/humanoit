// node check.mjs /path/to/dev /path/to/candidate > samples.csv
// Node 24 + npm ci in each checkout. Uses only synthetic wall samples.
// Counters show candidate work, not a frame rate. No instrumentation in the PR.
import assert from 'node:assert/strict'
import {registerHooks} from 'node:module'
import {readFileSync} from 'node:fs'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
const paths=process.argv.slice(2).map(p=>pathToFileURL(resolve(p,'src/extremities/foot-rig.js')).href)
assert.equal(new Set(paths).size,2,'pass two distinct paths to Humanoit')
const hooks=registerHooks({load(url,context,next){
  if(!paths.includes(url))return next(url,context)
  let source=readFileSync(new URL(url),'utf8')
  const start=source.indexOf('function separation(')
  const end=source.indexOf('return offsets',start)
  assert(start>=0&&end>start)
  const section=source.slice(start,end)
  assert(section.includes('const along=')&&section.includes('gaps.push(gap)'))
  source=source.slice(0,start)+section
    .replace('const along=','pairs++;const along=')
    .replace('gaps.push(gap)','trace.push(gap,nearest);gaps.push(gap)')+source.slice(end)
  source+='\nlet pairs,trace; export function run(...args){pairs=0;trace=[];const out=separation(...args);return {pairs,trace,out}}'
  return {format:'module',source,shortCircuit:true}
}})
const versions=await Promise.all(paths.map(path=>import(path)))
hooks.deregister()
let seed=74623
function rand(){seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}
function sample(n,space,angle,turn,shift,Type){
  const p=new Type(5*2*n*3),rays=[]
  const x=Math.cos(angle),y=Math.sin(angle),z=0
  let k=0
  for(let i=0;i<5;i++){
    const shaft=[[],[]]
    for(let s=0;s<2;s++)for(let j=0;j<n;j++){
      const t=rand()-.5
      const u=(i*(.016+space)+(2*s-1)*(.008-.008*t*t)+turn*t*(i-2)*.004)
      const v=(rand()-.5)*.015
      shaft[s].push(k)
      p[k++]=shift+x*u-y*v
      p[k++]=shift+y*u+x*v
      p[k++]=shift+.023*t+.002*i
    }
    rays.push({shaft,edges:shaft.map(row=>row.slice(n>>1))})
  }
  const shape={toeGapScale:100*rand()-50,toeGap12:0,toeGap23:0,toeGap34:0,toeGap45:0}
  const leg={shape,rays,convergence:turn,lane:new Float64Array(n)}
  return [p,leg,{x,y,z}]
}
function check(args){
  const [before,after]=versions.map(m=>m.run(...args))
  assert.deepStrictEqual(after.trace,before.trace)
  assert.deepStrictEqual(after.out,before.out)
  assert(after.pairs<=before.pairs)
  return [before.pairs,after.pairs]
}
console.log('case,poses,all_pairs,checked_pairs,skipped_pairs')
for(const [title,space,turn,gather] of [
  ['Spread',.004,0,0],['Neutral',.0005,0,0],['Gathered',-.001,0,1],
  ['Turned',.002,1,0],['Turned and gathered',-.001,1,.65],['Overlapping',-.005,1,1]
]){
  let all=0,tested=0
  for(let f=0;f<120;f++){
    const a=2*Math.PI*f/120
    const input=sample(96,space+.001*Math.sin(a),a,turn,.33,Float32Array)
    const [original,review]=check([...input,gather,!!turn])
    all+=original;tested+=review
  }
  console.log([title,120,all,tested,all-tested].join(','))
}
// Empty and tiny walls, different coordinate scales, all gap and gather states.
for(let f=0;f<5000;f++){
  const input=sample(f%30,.02*rand()-.007,rand()*6.28,rand(),
    [0,.2,50,1e4,1e10][f%5],f%2?Float64Array:Float32Array)
  check([...input,f%3?rand():0,!!(f%2)])
}
// Points either side of two axial cutoffs and the 5 mm normal cutoff.
// Also cover a rounded axis for which the computed squared offset can be negative.
let edges=0
for(const axial of [.01045,.01446])for(const scale of [1,1+Number.EPSILON,1+1e-6]){
  for(const u of [-1,0,1])for(const v of [-1,0,1])for(const t of [0,1]){
    const [p,leg]=sample(2,0,0,t,0,Float64Array)
    p.fill(0)
    for(const j of leg.rays[1].shaft[0]){
      p[j]=axial*(1+u*Number.EPSILON)/scale
      p[j+1]=.005*(1+v*Number.EPSILON)
    }
    check([p,leg,{x:scale,y:0,z:0},axial>.011?1:0,!!t])
    edges++
  }
}
console.error('Matched all four gaps, gather inputs and all five offsets in '+(5720+edges)+' cases.')
