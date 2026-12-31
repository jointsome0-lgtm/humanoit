import {createElement,Activity,StepBack,StepForward,RotateCcw,X,Play,Pause} from 'lucide'
import {balanceFit} from '../../dynamics/balance/fit.js'
import {createView} from './view.js'
import {cases,rate,ticks,col,down,up,row} from '../../dynamics/balance/record.js'
import {duration} from '../../dynamics/balance/impact.js'
import {measurement} from '../../dynamics/balance/measure.js'
import {traces} from './plot.js'
import panel from './panel.html?raw'
import './lab.css'

const icons={Activity,StepBack,StepForward,RotateCcw,X}
const icon=type=>createElement(type,{width:17,height:17,'stroke-width':1.9,'aria-hidden':'true'})
const format=(x,d=2)=>Number.isFinite(x)?(Number(x.toFixed(d))||0).toFixed(d):'—'
const show=(el,value)=>{if(el.textContent!==value)el.textContent=value}
const $=id=>document.getElementById(id)

// Three checks typed arrays against this window's constructors. Materialize
// those buffers locally on first use. Eager traversal of the whole runtime
// would also evaluate unrelated lazy fitting and portrait networks.
function localArrays(value,copies=new WeakMap()){
  if(!value||typeof value!=='object')return value
  if(copies.has(value))return copies.get(value)
  if(ArrayBuffer.isView(value)){
    const copy=structuredClone(value)
    copies.set(value,copy)
    return copy
  }
  const arr=Array.isArray(value)
  if(!arr&&value.constructor&&value.constructor.name!=='Object')return value
  const result=arr?new Array(value.length):{}
  copies.set(value,result)
  if(arr){
    for(let i=0;i<value.length;i++)result[i]=localArrays(value[i],copies)
  }else for(const key of Object.keys(value)){
    const store=v=>Object.defineProperty(result,key,{enumerable:true,configurable:true,writable:true,value:v})
    Object.defineProperty(result,key,{enumerable:true,configurable:true,set:store,
      get(){const copy=localArrays(value[key],copies);store(copy);return copy}})
  }
  return result
}
// Independent of the squat command. A push before the end of the
// settling window makes this reference unavailable, not zero.
const stanceEnd=102
function stanceHeight(t){
  const last=stanceEnd,count=24
  if(t.n<last||t.pulse?.at<last)return
  let y=0
  for(let k=last-count+1;k<=last;k++)y+=row(t,k)[col.hipY]
  return y/count
}
export function startBalanceLab(input,close){
  const session=localArrays(input)
  const app=$('app')
  app.innerHTML=panel
  for(const el of document.querySelectorAll('[data-icon]'))el.append(icon(icons[el.dataset.icon]))
  const controls=[...app.querySelectorAll('button:not(#close),select,input')]
  const labels=[...document.querySelectorAll('#comparison .line:not(.captions)')].map(x=>[...x.querySelectorAll('b')])
  const speed=$('rate'),play=$('play'),seek=$('seek'),busy=$('busy')
  const toggle=[...app.querySelectorAll('button[data-track]')]
  let worker,fit,view,takes,stance,request,closed=false,track=1,raf=0,playing=false,desired=1,k=0,prevTime
  const mixedHash=location.hash==='#mixed'
  const initial=location.hash.slice(1)
  let layer=mixedHash?'support':['angles','muscles','support'].includes(initial)?initial:''
  let side=1,first=true,intervals=[],push=null
  const layers=[...app.querySelectorAll('[data-layer]')]
  const focus=$('focus')
  function overlay(){
    for(const b of layers)b.setAttribute('aria-pressed',String(b.dataset.layer===layer))
    $('side').hidden=layer!=='angles'&&layer!=='muscles'
    show($('side'),side?'Right':'Left')
    if(view){
      view.setLayer(layer,side)
      $('layer').hidden=!layer||k>takes[track].n
    }
  }
  for(const b of layers)b.onclick=()=>{layer=b.dataset.layer;overlay()}
  $('side').onclick=()=>{side=1-side;overlay()}
  function chapters(){
    const t=takes[track],entries=[[1,'Standing'],[down,'Lower hips'],[up,'Stand up']]
    const {at,lag}=cases[request.scenario]
    if(request.mm)entries.push([at+1,'Shift 1'],[at+lag+1,'Shift 2'])
    if(push)entries.push([push.at+1,'Push'])
    entries.push([t.atPeak,'Peak force'])
    for(const [i,step] of t.events.entries())entries.push([step.end,'Step '+(i+1)+(step.i?' · R':' · L')])
    entries.push([t.n,t.stop?'Stopped':'End'])
    focus.replaceChildren(new Option('Event…',''))
    for(const [frame,name] of entries.sort((a,b)=>a[0]-b[0])){
      if(frame<=t.n)focus.add(new Option(name+' · '+format(frame/rate)+' s',frame))
    }
  }
  focus.onchange=()=>{if(focus.value)scrub(+focus.value);focus.value=''}
  overlay()
  const manual=$('manual'),apply=$('push'),undo=$('undo-push')
  const names={front:'forward',back:'backward',left:'left',right:'right'}
  const mark=()=>push?.at??(request.mm?cases[request.scenario].at:down)
  function buttonState(){
    const tooLate=k+duration>ticks||takes.some(t=>k>=t.n)
    apply.disabled=tooLate
    show(apply,tooLate?'Pick an earlier frame':(push?'Replace':'Push')+' · '+format(k/rate)+' s')
  }
  function dispose(){
    if(closed)return
    closed=true
    cancelAnimationFrame(raf)
    worker?.terminate()
    view?.dispose()
    takes=null
    window.removeEventListener('keydown',shortcut)
    document.removeEventListener('visibilitychange',visibility)
  }
  function visibility(){
    if(document.hidden)pause()
  }
  function shortcut(e){
    if(e.key==='Escape'){e.preventDefault();close();return}
    if(!takes||e.target.matches('select')||e.metaKey||e.ctrlKey||e.altKey)return
    const key=e.key.toLowerCase()
    // Keep A/B shortcuts on the Russian keyboard layout.
    if(key==='a'||key==='\u0444')select(0)
    else if(key==='b'||key==='\u0438')select(1)
    else if(key==='arrowleft'||key==='arrowright')scrub(k+(key==='arrowleft'?-1:1))
    else if(key===' '&&!e.target.matches('button:focus-visible'))playPause()
    else return
    e.preventDefault()
  }
  $('close').onclick=close
  window.addEventListener('keydown',shortcut)
  document.addEventListener('visibilitychange',visibility)
  window.addEventListener('pagehide',dispose,{once:true})
  function lock(value){
    for(const c of controls)c.disabled=value
    busy.hidden=!value
  }
  function failure(error){
    if(closed)return
    pause()
    worker?.terminate()
    takes=null
    lock(true)
    busy.querySelector('strong').textContent='Couldn’t run the simulation'
    busy.querySelector('progress').hidden=true
    busy.querySelector('span').textContent='Check WebGL 2 support and the character’s skeleton. Your project is unchanged.'
    console.error('Balance lab:',error?.name||'Calculation',error?.stack?.split('\n').slice(1,4).join(' '))
  }
  function eventLabel(take,r){
    if(take.stop&&k===take.n)return 'Run stopped early'
    if(k===ticks&&push&&push.at+duration+48>ticks)return 'Too little time to assess'
    const hit=take.pulse?.samples[k-take.pulse.at-1]
    if(hit)return 'Push '+names[push.direction]+' · '+format(hit.meanN,0)+' N'
    if(k===ticks){
      if(!take.stable)return 'Didn’t settle'
      if(!take.ok)return 'Stable, target missed'
      if(stance[track]==null)return 'Task complete'
      const drop=stance[track]-r[col.hipY]
      if(Math.abs(drop)>.015)return drop>0?'Task met · lower stance':'Task met · higher stance'
      return 'Task complete'
    }
    const {at,lag}=cases[request.scenario]
    if(request.mm){
      if(k>at+lag&&k<=at+lag+30)return 'Second shift'
      if(k>at&&k<=at+30)return 'First shift'
    }
    if(r[col.wait])return 'Regaining footing'
    if(take.events.some(e=>k>=e.start&&k<e.end))return 'Stepping'
    if(k<=down)return 'Standing'
    const from=row(take,Math.max(k-9,down))
    const shift=r[col.depth]-from[col.depth]
    if(Math.abs(shift)>3)return shift>0?'Hips lowering':'Hips rising'
    if(k<=up)return Math.abs(r[col.depth]-100)<=15?'Holding squat depth':'Target: 10 cm squat'
    return Math.abs(r[col.depth])<=15?'Back at cue height':'Target: stand up'
  }
  function data(t,r,y){
    return [format(r?.[col.vertical]),format(r?.[col.speed],3),
      format(measurement(t,k)?.steps,0),k>=down&&r?format(.1*r[col.depth],1):'—',
      r&&k>=stanceEnd&&y!=null?format(100*(y-r[col.hipY]),1):'—',
      format(t.peak),format(t.peak50),format(t.endSpeed,3),format(row(t,t.n)[col.steps],0),format(t.events.length,0)]
  }
  function draw(frame,force=false){
    if(closed||!takes)return
    const n=Math.max(1,Math.min(ticks,Math.round(frame)))
    if(k===n&&!force)return
    k=n
    const take=takes[track],r=row(take,k)
    $('stage').style.visibility=r?'visible':'hidden'
    $('absent').hidden=!!r
    $('layer').hidden=!layer||!r
    $('contact').hidden=!r
    $('phase').parentElement.hidden=!r
    if(r){
      view.draw(take,k)
      $('phase').parentElement.classList.toggle('hit',!!take.pulse?.samples[k-take.pulse.at-1])
      show($('phase'),eventLabel(take,r))
      show($('deck'),!playing&&k===take.atPeak?'Peak: '+format(take.peak)+' × weight':'Platform: '+format(100*r[col.floor],1)+' cm')
      for(const [key,f] of [['l',r[col.left]],['r',r[col.right]]]){
        $(key).style.width=Math.min(100,100*f)+'%'
        show($(key+'v'),format(f))
      }
    }else{
      show($('absent').querySelector('span'),format(take.n/rate)+' s · '+stopReason(take.stop)+' · no further data')
    }
    if(manual.open)buttonState()
    seek.value=String(k)
    seek.setAttribute('aria-valuetext',format(k/rate,3)+' s')
    $('cursor').style.left=(100*(k-1)/(ticks-1))+'%'
    show($('time'),format(k/rate))
    for(const [i,t] of takes.entries()){
      const values=data(t,row(t,k),stance[i])
      for(let j=0;j<labels.length;j++)show(labels[j][i],values[j])
    }
  }
  function stopReason(why){return why==='tilt'?'tilt limit':why==='height'?'height loss':'model limit'}
  function tick(now){
    if(!playing||closed)return
    if(prevTime!==undefined){
      const dt=now-prevTime
      desired+=dt*.001*rate*Number(speed.value)
      intervals.push(dt)
      if(intervals.length>=18){
        const p95=intervals.sort((a,b)=>a-b)[Math.ceil(intervals.length*.95)-1]
        show($('perf'),'Frame p95: '+format(p95,0)+' ms')
        intervals=[]
      }
    }
    prevTime=now
    try{
      if(desired>=ticks){draw(ticks);pause();return}
      draw(desired)
    }catch(e){failure(e);return}
    if(playing&&!closed)raf=requestAnimationFrame(tick)
  }
  function pause(){
    playing=false
    cancelAnimationFrame(raf)
    prevTime=undefined
    play.replaceChildren(icon(Play));play.setAttribute('aria-label','Play')
  }
  function run(){
    if(!takes||closed||playing)return
    playing=true
    desired=k===ticks?1:k
    play.replaceChildren(icon(Pause));play.setAttribute('aria-label','Pause')
    raf=requestAnimationFrame(tick)
  }
  function playPause(){if(playing)pause();else run()}
  function select(i){
    if(track===i||!takes)return
    track=i
    for(const [a,btn] of toggle.entries())btn.setAttribute('aria-pressed',String(track===a))
    app.dataset.track=String(i)
    chapters()
    draw(k,true)
  }
  function scrub(t){pause();draw(t)}
  function start(){return Math.max(1,mark()-rate/2)}
  function setup(){
    pause()
    lock(true)
    $('perf').textContent=''
    intervals=[]
    takes=null
    request={fit,push,pair:$('pair').value,mm:Number($('strength').value),mass:Number($('mass').value),scenario:$('scenario').value}
    const {at,lag,signs}=cases[request.scenario]
    show($('choice'),request.pair==='mixed'?'Compare how each controller responds to shifts and restores standing height. You can adjust the push.':'Compare two ways to stay balanced and complete a squat.')
    const dir=sign=>sign<0?'backward':'forward'
    show($('description'),request.mm?format(at/rate)+' s — '+dir(signs[0])+'. '+format((at+lag)/rate)+' s — '+dir(signs[1])+'.':'Control run on a stationary platform.')
    $('deck-key').hidden=!request.mm
    $('push-key').hidden=undo.hidden=!push
    const label=push?'Go to push':request.mm?'Go to shift':'Go to squat'
    show($('jump'),label)
    $('event').title=label+' · start 0.5 s before the event'
    show($('impulse-mark'),push?'· '+format(push.at/rate)+' s':'')
    show($('push-note'),push?'At '+format(push.at/rate)+' s: '+push.ns+' N·s '+names[push.direction]+'. Each push lasts 0.133 s.':
      'Each push lasts 0.133 s. Choose “No shift” to keep the platform still.')
    const progress=busy.querySelector('progress')
    progress.value=0
    worker?.terminate()
    const engine=new Worker(new URL('./worker.js',import.meta.url),{type:'module',name:'balance-lab'})
    worker=engine
    return new Promise((resolve,reject)=>{
      engine.onmessage=({data})=>{
        if(closed||worker!==engine)return
        if(data.progress!=null){progress.value=data.progress;return}
        if(!data.results){reject(Error('No finite simulation result'));return}
        engine.terminate()
        worker=null
        resolve(data.results)
      }
      engine.onerror=e=>{if(worker===engine)reject(e)}
      engine.onmessageerror=reject
      engine.postMessage(request)
    })
  }
  async function load(){
    try{
      const pair=await setup()
      if(closed)return
      if(!view)view=await createView($('stage'),session)
      if(closed){view.dispose();return}
      takes=pair
      stance=pair.map(stanceHeight)
      view.prepare(takes)
      const top=traces($('curves'),takes,cases[request.scenario],request.mm)
      show($('scale'),'0–'+format(top,1)+' · dashed: 1')
      for(const [i,t] of takes.entries()){
        show(document.querySelectorAll('.captions b')[i],(i?'After':'Before')+(t.stop?' *':''))
      }
      show($('record-note'),takes.some(t=>t.stop)?' * Run stopped early. Peaks and steps cover only the recorded interval.':'')
      show($('source-note'),request.pair==='mixed'?'Clasp → Harbor':'V18 → Clasp')
      lock(false)
      chapters()
      const inspectHit=first&&mixedHash
      draw(inspectHit?push.at+12:first?1:start(),true)
      first=false
      overlay()
      if(!document.hidden&&!inspectHit)run()
    }catch(e){failure(e)}
  }
  function options(id,entries,initial){
    const el=$(id)
    for(const [v,name] of entries)el.add(new Option(name,v))
    el.value=initial
    // A user-selected impulse is independent of the platform and mass.
    // Only changing the comparison itself installs a new preset.
    el.onchange=load
  }
  options('scenario',Object.entries(cases).map(([key,c])=>[key,c.label]),'back')
  options('strength',[0,40,70,90,110,130,160].map(x=>[x,x?x/10+' cm':'No shift']),90)
  options('mass',[50,55,60,70,80,85,90,105].map(x=>[x,x+' kg']),70)
  function preset(pair){
    $('pair').value=pair
    $('scenario').value='back'
    $('mass').value='70'
    $('strength').value='90'
    $('direction').value=pair==='mixed'?'back':'front'
    $('strength-ns').value='18'
    push=pair==='mixed'?{at:cases.back.at+33,ns:18,direction:'back'}:null
  }
  $('pair').onchange=()=>{
    preset($('pair').value)
    if(window.innerWidth<=750)app.scrollIntoView({block:'start'})
    load()
  }
  if(mixedHash)preset('mixed')
  manual.ontoggle=()=>{
    if(manual.open&&takes){pause();buttonState()}
  }
  apply.onclick=()=>{
    if(!takes||apply.disabled)return
    push={at:k,direction:$('direction').value,ns:Number($('strength-ns').value)}
    if(window.innerWidth<=750)app.scrollIntoView({block:'start'})
    load()
  }
  undo.onclick=()=>{push=null;load()}
  play.onclick=playPause
  $('event').onclick=()=>{scrub(start());run()}
  $('prev').onclick=()=>scrub(k-1)
  $('next').onclick=()=>scrub(k+1)
  for(const [i,b] of toggle.entries())b.onclick=()=>select(i)
  for(const b of document.querySelectorAll('[data-view]'))b.onclick=()=>{
    if(b.dataset.view==='side')view.camera(0)
    else view.camera(25,b.dataset.view==='feet')
  }
  seek.oninput=()=>scrub(Number(seek.value))
  try{
    fit=balanceFit(session.body,session.model.rest)
    show($('shape'),'Leg '+format(fit.leg*100,1)+' cm · 720 Hz')
    load()
  }catch(e){failure(e)}
  return dispose
}
