// Standalone, local, Node 24. Send only scalar timings across processes.
// Use two trusted Humanoit checkouts with their dependencies and official packs.
import { strict as assert } from 'node:assert'
import { fork } from 'node:child_process'
import { pathToFileURL, fileURLToPath } from 'node:url'
import { realpathSync } from 'node:fs'
import { join } from 'node:path'

const args=process.argv.slice(2)
if(args.includes('--help')||args.length<2){
  console.log('node atlas-bench.mjs BASE_DIR NEW_DIR [--active] [--exact] [--passes=5] [--seek|--play] > report.json')
  console.log('Petite, left, 45 parts. --active: calf & knee controls at 100% where supported.')
  console.log('--exact: before timing, compare visible arrays & readouts. For performance-only changes.')
  console.log('Console table on stderr. Nothing is uploaded. Only run with trusted local checkouts.')
  process.exit(args.includes('--help')?0:1)
}
const [a,b,...flags]=args
assert.ok(flags.every(s=>/^(--(exact|active|seek|play)|--passes=[1-9]\d?)$/.test(s)),'Unknown argument')
assert.ok(!(flags.includes('--seek')&&flags.includes('--play')),'Use --seek OR --play; omit both to measure both')
const active=flags.includes('--active'), exact=flags.includes('--exact')
const passes=Number(flags.find(s=>s.startsWith('--passes='))?.slice(9)??5)
const modes=flags.includes('--seek')?['seek']:flags.includes('--play')?['play']:['seek','play']
const dirs=[realpathSync(a),realpathSync(b)]
const clips=['FootRaise','FootKneel']
const bytes=t=>Buffer.from(t.buffer,t.byteOffset,t.byteLength)
function check(u,v){
  assert.equal(u.length,v.length)
  u.forEach((p,i)=>{
    const q=v[i]
    assert.equal(p.id,q.id)
    for(const key of ['positions','indices','contact']){
      if(!p[key]||!q[key]){assert.ok(p[key]===q[key],p.id+' '+key+' missing');continue}
      assert.ok(p[key].constructor===q[key].constructor,p.id+' '+key+' storage differs')
      assert.ok(bytes(p[key]).equals(bytes(q[key])),p.id+' '+key+' differs')
    }
    for(const key of ['activation','ground','volumeRatio','thickness','slide','excursion'])
      assert.ok(Object.is(p[key],q[key]),p.id+' '+key+' differs')
  })
}
async function load(root){
  const imp=m=>import(pathToFileURL(join(root,m)).href)
  const {rig}=await imp('scripts/qa/shape.mjs'), {stateFor}=await imp('src/app/runtime.js')
  const {calculate}=await imp('src/app/models.js'), {legAtlas}=await imp('src/platform/leg-atlas.js')
  const {animateIdentity}=await imp('src/motion/frame.js'), {footTests}=await imp('src/motion/foot-tests.js')
  const {bindLegAtlas}=await imp('src/extremities/leg-atlas.js')
  const body=await rig(),atlas=await legAtlas(),s=stateFor('asian','epic')
  assert.equal(atlas?.size,45,'Need the local 45-part lower-leg atlas')
  if(active)for(const side of ['left','right'])Object.assign(s.digits[side],{calfResponse:100,kneeResponse:100})
  const model=calculate(body,s)
  return key=>{
    const player=animateIdentity(body,model,s,footTests[key],{ground:true,faceTrack:false})
    const view=bindLegAtlas(body,'left',model.rest,atlas)
    assert.equal(view.parts.length,45)
    return {view,player}
  }
}
// This pass is in its own process. The timed paths do no buffer comparisons.
function compareMovement(cases){
  let poses=0,interrupted=0
  for(const versions of cases){
    const views=versions.map(x=>x.view)
    const same=()=>check(views[0].parts,views[1].parts)
    const hasFit=!!views[0].settle
    assert.equal(hasFit,!!views[1].settle,'Settle API differs')
    function pose(i,seek){
      for(const {player,view} of versions)view.update(player.pose(i/12,seek))
      same();poses++
    }
    function refine(){
      const done=views.map(v=>v.settle())
      assert.equal(done[0],done[1],'Different number of fit steps')
      same()
      return done[0]
    }
    for(const seek of [true,false]){
      for(let i=0;i<=24;i++)pose(i,seek)
      if(hasFit){
        let n=0
        while(!refine())assert.ok(++n<=32,'Unbounded settle')
      }
    }
    if(hasFit){
      pose(24,true)
      if(!refine())interrupted++
      pose(8,true)
      pose(19,false)
      let n=0
      while(!refine())assert.ok(++n<=32,'Unbounded resumed settle')
    }
  }
  return {poses,interrupted}
}
async function measure({order,mode}){
  const setup=[],seek=mode!=='play',verify=mode==='verify'
  for(const j of [order,1-order])setup[j]=await load(dirs[j])
  const cases=clips.map(key=>setup.map(f=>f(key)))
  if(verify)return compareMovement(cases)
  const data=clips.map(()=>({move:[],pause:[]}))
  const now=()=>performance.now()
  for(let pass=-2;pass<passes;pass++){
    for(const [k,versions] of cases.entries()){
      for(let i=0;i<=24;i++){
        const first=(pass+i+order)&1,move=[],pause=[]
        for(const j of [first,1-first]){
          const {player,view}=versions[j]
          const frame=player.pose(i/12,seek),start=now()
          view.update(frame)
          move[j]=now()-start
          if(i===24&&seek&&view.settle){
            const t=now()
            let n=0
            while(!view.settle())assert.ok(++n<=32,'Unbounded settle')
            pause[j]=now()-t
          }else pause[j]=null
          if(i===24)assert.ok(Number.isFinite(view.parts.reduce((s,p)=>s+p.positions[12],0)))
        }
        if(i>=5&&pass>=0)data[k].move.push(move)
        if(i===24&&seek&&pass>=0)data[k].pause.push(pause)
      }
    }
  }
  return data
}
function run(spec){
  return new Promise((resolve,reject)=>{
    const p=fork(fileURLToPath(import.meta.url),args,{execArgv:[],stdio:['ignore','ignore','inherit','ipc']})
    let result
    p.on('message',v=>{result=v})
    p.once('error',reject)
    p.once('exit',code=>code===0&&result?resolve(result):reject(Error('Benchmark failed: '+spec.mode)))
    p.send(spec)
  })
}
function summary(arr){
  const v=arr.slice().sort((x,y)=>x-y),n=v.length
  if(!n)return null
  assert.ok(v.every(Number.isFinite))
  return {n,median:(v[Math.floor((n-1)/2)]+v[Math.floor(n/2)])/2,p95:v[Math.ceil(.95*n)-1],p99:v[Math.ceil(.99*n)-1],max:v.at(-1)}
}
const desc=s=>s.median.toFixed(2)+' / '+s.p95.toFixed(2)
if(process.send){
  process.once('message',async spec=>process.send(await measure(spec),()=>process.disconnect()))
}else{
  const report={node:process.version,body:'Petite',leg:'left',parts:45,active,passes,orders:2,warmup:2,exactSeek:exact,unit:'ms',rows:[]}
  if(exact)report.exact=await run({mode:'verify',order:0})
  console.error('Mode / clip       median / p95 ms, before → after   | paired median Δ by launch order')
  for(const mode of modes){
    const samples=[]
    for(const order of [0,1])samples.push(await run({mode,order}))
    for(const [k,clip]of clips.entries()){
      const runs=samples.map(x=>x[k].move)
      assert.ok(runs.every(x=>x.length===passes*20))
      const [before,after]=[0,1].map(j=>summary(runs.flat().map(r=>r[j])))
      const pairedDelta=runs.map(batch=>summary(batch.map(([a,b])=>b-a)).median)
      const settle=[0,1].map(j=>summary(samples.flatMap(s=>s[k].pause.map(r=>r[j])).filter(x=>x!=null)))
      const orders=runs.map((batch,j)=>({first:j?'after':'before',before:summary(batch.map(x=>x[0])),after:summary(batch.map(x=>x[1]))}))
      report.rows.push({mode,clip,before,after,pairedDelta,orders,settle})
      console.error(mode,clip,desc(before),'→',desc(after),' | ',pairedDelta.map(v=>v.toFixed(2)).join(', '))
    }
  }
  console.log(JSON.stringify(report,null,2))
}
