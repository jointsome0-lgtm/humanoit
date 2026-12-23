import test from 'node:test'
import assert from 'node:assert/strict'
import {serialize} from 'node:v8'
import {balanceStep,startBalance,balanceTick,replayTick,legActivity,setLegCut} from '../../src/dynamics/muscle-drive.js'
import {createPlant,disturb,propagate,sense} from '../../src/dynamics/muscle-plant.js'
import {reflex} from '../../src/dynamics/muscle-control.js'
import {skeleton} from './balance-fixture.mjs'

const sub=(a,b)=>a.map((x,i)=>x-b[i])
const add=(a,b)=>a.map((x,i)=>x+b[i])
const mul=(a,k)=>a.map(x=>x*k)
const cross=([a,b,c],[x,y,z])=>[b*z-c*y,c*x-a*z,a*y-b*x]

const fit=skeleton()
const start=(mode,opts={})=>startBalance(fit,{mode,carriedMass:10,...opts})
const zero=[0,0,0]
const near=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<tol,a+' vs '+b)
const close=(x,y)=>x.forEach((v,i)=>near(v,y[i]))

test('a new physical plant reproduces the motion from excitations alone, including an external impulse',()=>{
  for(const mode of ['walk','run','raise']){
    const s=start(mode),body=s.body
    const b=createPlant(fit,70,body.cargo,{mode})
    b.q.set(body.q);b.v.set(body.v)
    for(const m of body.muscles)b.muscles[m.index].activity=m.activity
    sense(b)
    assert.equal(b.muscles.length,40)
    for(let i=0;i<300;i++){
      const hit=i===130?{impulse:[5,0,-3]}:null
      balanceTick(s,hit)
      if(hit)disturb(b,hit)
      for(const u of s.inputs)propagate(b,u,s.dt)
      assert.ifError(s.failed)
      assert.deepEqual(b.q,body.q)
      assert.deepEqual(b.v,body.v)
      assert.deepEqual(b.torque,body.torque)
    }
  }
})

test('feedback reads the plant, but does not write the state or supply contact impulses',()=>{
  const s=start('run')
  for(let i=0;i<84;i++)balanceTick(s)
  const prior=serialize(s.body)
  const u=reflex(s.body,s.brain,s.dt)
  assert.ok(prior.equals(serialize(s.body)))
  assert.ok(u.every(x=>x>=0&&x<=1))
})

test('floating base exchanges momentum only with gravity, real pads and an explicit kick',()=>{
  const {body:b,dt}=start('walk')
  const u=Float64Array.from(b.muscles,m=>m.activity)
  const point=add(b.com,[0,.31,.09]),j=[2,0,-1]
  const H=add(b.H,cross(sub(point,b.com),j)),v=add(b.velocity,mul(j,1/b.total))
  disturb(b,{point,impulse:j})
  close(b.velocity,v);close(b.H,H)
  let loaded=false
  for(let step=0;step<50;step++){
    if(step===18)b.ground=-Infinity
    const c=Array.from(b.com),v=Array.from(b.velocity),spin=Array.from(b.H)
    const q=b.q.slice(),arms=b.muscles.map(m=>[m.arm,m.knee])
    propagate(b,u,dt)
    let delta=[0,-9.81*dt,0]
    for(const {force:f} of b.contacts){
      assert.ok(f[1]>=0&&Math.hypot(f[0],f[2])<=f[1]*b.friction+1e-10)
      if(step>=18)close(f,zero)
      else if(f[1]>100)loaded=true
      delta=add(delta,mul(f,dt/b.total))
    }
    close(b.velocity,add(v,delta))
    close(b.com,add(c,mul(add(v,mul(delta,.5)),dt)))
    const centre=add(c,mul(add(mul(v,.5),mul(delta,1/6)),dt))
    let expected=spin
    for(const pad of b.contacts)expected=add(expected,mul(cross(sub(pad.location,centre),pad.force),dt))
    close(b.H,expected)
    const torque=new Float64Array(q.length)
    for(const m of b.muscles){
      assert.ok(m.drive>=0&&m.activity>=0&&m.activity<=1)
      torque[m.i]+=arms[m.index][0]*m.drive
      torque[m.j]+=arms[m.index][1]*m.drive
    }
    close(b.torque,torque)
    for(let k=6;k<q.length;k++)near(b.q[k]-q[k],b.v[k]*dt)
  }
  assert.ok(loaded)
})

test('multi-joint moment arms are derivatives of a single changing muscle path',()=>{
  const {body:b}=start('run')
  for(const m of b.muscles.filter(m=>m.s)){
    for(const i of [m.i,m.j]){
      const original=b.q[i],arm=m.i===i?m.arm:m.knee
      const length=d=>{b.q[i]=original+d;sense(b);return m.length}
      near((length(-1e-6)-length(1e-6))/2e-6,arm,1e-7)
      length(0)
    }
  }
})

test('loaded walking transfers support, running has true flight, heels lower after raising',()=>{
  for(const mode of ['walk','run','raise']){
    const s=start(mode)
    let flying=0,single=0,heel=0,loaded=0,impulse=0,energy=0
    const init=s.v[1]
    for(let i=0;i<600;i++){
      balanceTick(s)
      assert.ifError(s.failed)
      const [a,b]=s.support.feet.map(x=>x.force[1])
      if(!a&&!b)flying++
      if((a>100&&b<5)||(b>100&&a<5))single++
      impulse+=(a+b)*balanceStep
      if(Math.min(a,b)>100&&Math.min(...s.figure.legs.map(l=>l.heel))>.04)loaded++
      heel=Math.max(heel,...s.figure.legs.map(l=>l.heel))
      for(const side of s.motors)for(const f of side.fibres)energy=Math.max(energy,f.extension)
    }
    near(impulse,80*(s.v[1]-init+9.81*s.time),1e-6)
    assert.ok(energy>.0005)
    if(mode==='raise'){
      assert.ok(heel>.044&&loaded>30)
      assert.ok(s.figure.legs.every(l=>l.heel<.006))
      assert.equal(s.lift.stage,'idle')
      assert.equal(s.steps,0)
    }else{
      assert.ok(single>180&&s.steps>=7)
      assert.ok(Math.abs(s.c[2]/s.time-s.gait.speed)<.18)
      if(mode==='run')assert.ok(flying>25)
      else assert.ok(flying<5)
    }
  }
})

function checkRunner(scale,mass,carriedMass,proportions){
  const rig=skeleton(scale,proportions)
  const s=startBalance(rig,{mode:'run',mass,carriedMass})
  const reference=startBalance(rig,{mode:'run',mass:70})
  const limits=x=>x.body.muscles.map(m=>m.max)
  const initial=s.v[1]
  let flight=0,left=0,right=0,impulse=0
  for(let i=0;i<960;i++){
    balanceTick(s)
    assert.ifError(s.failed)
    const [a,b]=s.support.feet.map(f=>f.force[1])
    if(!a&&!b)flight++
    if(a>100&&!b)left++
    if(b>100&&!a)right++
    impulse+=(a+b)*balanceStep
  }
  assert.deepEqual(limits(s),limits(reference))
  assert.ok(flight>50&&left>200&&right>200&&s.steps>20)
  assert.ok(Math.abs(s.c[2]/s.time-s.gait.speed)<.18)
  near(impulse,(mass+carriedMass)*(s.v[1]-initial+9.81*s.time),1e-6)
}

test('a heavier runner keeps alternating support without increasing muscle capacity',()=>{
  checkRunner(1,100,0)
})

test('a shorter runner keeps alternating support with a load high on the trunk',()=>{
  checkRunner(.9,80,20)
})

test('shortening only the trunk preserves alternating support and flight',()=>{
  checkRunner(1,70,0,{trunk:.8})
})

test('a short forefoot supports a full heel raise and a return without stepping out',()=>{
  const s=startBalance(skeleton(1,{foot:.8}),{mode:'raise'})
  let held=0
  for(let i=0;i<960;i++){
    balanceTick(s)
    assert.ifError(s.failed)
    if(s.lift.stage==='hold'&&s.figure.legs.every(l=>l.heel>.04)&&s.support.feet.every(f=>f.force[1]>100))held++
  }
  assert.ok(held>45)
  assert.equal(s.steps,0)
  assert.equal(s.lift.stage,'idle')
  assert.ok(s.figure.legs.every(l=>Math.abs(l.heel)<.004))
})

test('cutting only leg excitations allows contraction to decay and loses height; shoulders remain live',()=>{
  for(const mode of ['walk','run','raise']){
    const s=start(mode)
    for(let i=0;i<180;i++)balanceTick(s)
    setLegCut(s,'legs')
    assert.equal(s.silent.length,36)
    const m=s.body.muscles.find(x=>x.i!==s.body.legs[x.side].arm.id&&x.activity>.01)
    const a=m.activity
    balanceTick(s)
    assert.ok(m.activity>0&&m.activity<a)
    let arm=false
    for(let i=0;i<120&&!s.failed;i++){
      for(const x of s.body.muscles){
        const u=s.inputs[0][x.index]
        if(x.i===s.body.legs[x.side].arm.id)arm||=u>0
        else assert.equal(u,0)
      }
      balanceTick(s)
    }
    assert.ok(arm&&s.failed)
    assert.ok(legActivity(s).flat().every(x=>x<.01))
  }
})

test('a unilateral block changes only the specified commands, never the pre-existing tension',()=>{
  const s=start('raise')
  for(let i=0;i<180;i++)balanceTick(s)
  const calf=s.body.units[1].filter(m=>m.ankle&&m.r>0)
  const force=calf.map(m=>m.force)
  assert.ok(Math.max(...force)>100)
  setLegCut(s,'calf')
  assert.deepEqual(s.silent,calf.map(m=>m.index))
  assert.deepEqual(force,calf.map(m=>m.force))
  balanceTick(s)
  for(const u of s.inputs)for(const m of calf)assert.equal(u[m.index],0)
  assert.ok(s.body.units[0].some(m=>m.ankle&&s.inputs[0][m.index]>0))
  setLegCut(s,'quads')
  assert.equal(s.silent.length,2)
  setLegCut(s,'shin')
  assert.equal(s.silent.length,1)
  setLegCut(s)
  assert.equal(s.silent.length,0)
})

test('replaying an identical command does not silently close the loop after a perturbation',()=>{
  const ref=start('stand'),open=start('stand'),live=start('stand')
  for(let i=0;i<230;i++){
    const hit=i===130?{impulse:[10,0,0]}:null
    balanceTick(ref)
    balanceTick(live,hit)
    replayTick(open,ref.inputs,hit)
    if(i<130)assert.deepEqual(open.body.q,live.body.q)
  }
  assert.equal(open.brain,null)
  assert.throws(()=>balanceTick(open))
  assert.ifError(live.failed)
  assert.ok(open.failed||Math.abs(open.c[0]-live.c[0])>.03)
})

test('a real recovery step follows unloading; no controller reset on a push',()=>{
  const s=start('stand')
  for(let i=0;i<140;i++)balanceTick(s)
  const prior=s.figure.legs[0].ankle[0]
  let off=false
  for(let i=0;i<500;i++){
    balanceTick(s,i?null:{impulse:[38,0,0]})
    assert.ifError(s.failed)
    if(s.support.feet[0].force[1]<1)off=true
    if(s.steps)assert.ok(off)
  }
  assert.equal(s.steps,1)
  assert.ok(s.figure.legs[0].ankle[0]-prior>.10&&Math.abs(s.v[0])<.05)
})

test('invalid signals never partially advance a replay or inject NaNs',()=>{
  const s=start('stand'),b=s.body,u=new Float64Array(b.muscles.length)
  const before=b.q.slice()
  for(const x of [null,[.2],new Array(u.length),u.slice().fill(NaN),u.slice().fill(-.001),u.slice().fill(1.01)]){
    assert.throws(()=>replayTick(s,[u,x]),RangeError)
    assert.throws(()=>propagate(b,x,s.dt),RangeError)
  }
  assert.throws(()=>balanceTick(s,{impulse:[0,,0]}),RangeError)
  assert.throws(()=>replayTick(s,[u,u],{impulse:[0,,0]}),RangeError)
  assert.throws(()=>balanceTick(s,{impulse:[2,0,0],point:[NaN,0,0]}),RangeError)
  assert.throws(()=>propagate(b,u,0),RangeError)
  assert.deepEqual(b.q,before)
  assert.equal(b.time,0)
  assert.ok(s.brain)
})

test('the raised heels return under load without an impulsive stop',()=>{
  for(const carriedMass of [0,10,20]){
    const s=start('raise',{carriedMass})
    const weight=s.body.total*9.81
    let high=0,last=-1
    const errors=[]
    for(let i=0;i<4/balanceStep;i++){
      balanceTick(s)
      assert.ifError(s.failed)
      const [a,b]=s.figure.legs
      high=Math.max(high,Math.min(a.heel,b.heel))
      if((a.heel+b.heel)/2>=.01)last=i
      errors.push(Math.abs(s.support.force[1]-weight)/weight)
    }
    // Measure the first 350 ms below 10 mm on descent, not a single
    // hand-picked frame. Require actual travel and a complete return.
    assert.ok(high>.05&&last>0&&last+42<errors.length)
    assert.ok(s.figure.legs.every(l=>Math.abs(l.heel)<.004))
    assert.ok(Math.max(...errors.slice(last+1,last+43))<.16)
  }
})
