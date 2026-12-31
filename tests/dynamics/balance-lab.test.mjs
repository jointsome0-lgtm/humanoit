import test from 'node:test'
import assert from 'node:assert/strict'
import {balanceFit} from '../../src/dynamics/balance/fit.js'
import {record} from '../../src/dynamics/balance/simulate.js'
import {row,poseAt,col,stride,ticks,rate,up} from '../../src/dynamics/balance/record.js'
import {stepReader,measurement} from '../../src/dynamics/balance/measure.js'

// Invented stick rig in metres, not a body pack or a captured pose.
function rig(){
  const joints={neck_01:[0,1.51,0],head:[0,1.64,0],spine_01:[0,1.01,0]}
  for(const [suffix,s] of [['_l',1],['_r',-1]]){
    const set=(id,x,y,z=0)=>{joints[id+suffix]=[s*x,y,z]}
    set('thigh',.09,.93)
    set('calf',.09,.49)
    set('foot',.09,.075)
    set('ball',.09,.025,.15)
    set('upperarm',.18,1.42)
    set('lowerarm',.18,1.13)
    set('hand',.18,.87)
    set('middle_01',.18,.79)
  }
  return balanceFit({jointNames:Object.keys(joints)},{joints:Object.values(joints).flat()})
}

test('the moving support and a torso impulse do not leak into earlier samples',()=>{
  const fit=rig(),at=818,ns=18
  const base={fit,pair:'mixed'}
  const request={...base,push:{at,direction:'back',ns}}
  const reference=record(base,'after')
  const hit=record(request,'after')
  const prior=record(request,'before')
  assert.equal(hit.n,ticks)
  assert(hit.ok&&hit.stable&&hit.events.length>0)
  assert(Math.abs(row(hit,up)[col.depth]-100)<15)
  assert(Math.abs(row(hit,ticks)[col.depth])<15)
  assert(hit.endSpeed<.08)
  assert(hit.peak50<prior.peak50)
  assert(Math.abs(row(hit,ticks)[col.floor]-.18)<1e-9)
  assert.deepEqual(hit.data.subarray(0,at*stride),reference.data.subarray(0,at*stride))
  assert.deepEqual(hit.data.subarray(0,at*stride),prior.data.subarray(0,at*stride))
  assert.equal(poseAt(hit,at).impact,null)
  assert(poseAt(hit,at+1).impact)
  assert(Math.abs(hit.pulse.received-ns)<1e-10)
  assert(Math.abs(hit.pulse.samples.reduce((v,s)=>v+s.meanN/rate,0)-ns)<1e-10)
  assert.notEqual(row(hit,at+4)[col.comZ],row(reference,at+4)[col.comZ])
  for(const t of [hit,prior]){
    assert(t.peak>=t.peak50&&t.peak50>0)
    assert.equal(t.peak,row(t,t.atPeak)[col.peak])
    assert.equal(measurement(t,t.n).steps,t.events.length)
    assert.equal(row(t,t.n+1),null)
    for(let k=1;k<=t.n;k++){
      const r=row(t,k)
      assert(r.every(Number.isFinite))
      assert(Math.abs(r[col.vertical]-r[col.left]-r[col.right])<1e-8)
    }
    if(t.stop)assert(!t.stable&&!t.ok&&t.endSpeed===null)
  }
})

test('moving support preserves the reference and counts landings across stance changes',()=>{
  const fit=rig()
  const reference=record({fit,scenario:'stand',mm:70},'before')
  // A small blend from the stepping policy used to move even the comparison
  // track by 6 mm here, while returning the same final success flag.
  const frame=row(reference,275)
  assert(Math.abs(frame[col.comZ]+.054024)<.0001)
  assert(Math.abs(frame[col.left]-.52154)<.001)

  const catchUp=record({fit,scenario:'back',mm:160},'after')
  assert(catchUp.ok)
  assert.equal(catchUp.events.length,2)
  let contacts=0
  for(let k=1;k<=ticks;k++){
    const n=row(catchUp,k)[col.steps]
    assert(n>=contacts)
    contacts=n
  }
  assert.equal(contacts,2)
})

test('count a transfer only after unloading, clearance, travel and reloading',()=>{
  const read=stepReader()
  assert.equal(read(1,.5,0,0,0),null)
  read(2,0,.008,0,.02)
  assert.equal(read(3,.2,.002,0,.05),null) // one sample is not a flight
  read(4,0,.01,.001,.05)
  read(5,0,.01,.002,.05)
  assert.equal(read(6,.2,0,.003,.05),null) // visible lift only
  read(7,.01,.02,.01,.05)
  read(8,.01,.02,.06,.05)
  const event=read(9,.25,0,.07,.05)
  assert.equal(event.start,7)
  assert.equal(event.end,9)
  assert(Math.abs(event.dx-.067)<1e-9)
  assert.equal(read(10,.5,0,.08,.05),null)
})
