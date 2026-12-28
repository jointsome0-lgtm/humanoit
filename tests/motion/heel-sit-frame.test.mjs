import test from 'node:test'
import assert from 'node:assert/strict'
import {registerHooks} from 'node:module'
import {mannequin} from '../fixtures/mannequin.mjs'

// The solver needs no trained corrective data for a synthetic body. Stub
// the private tables so this runs without a character package.
registerHooks({load(url,context,next){
  if(url.endsWith('/src/posing/solver-data.js'))return {format:'module',shortCircuit:true,
    source:'export const drivers=[],twists={},count=0,rows=[],columns=[],basis=[],packed=null,predictor=null'}
  if(url.endsWith('/src/epic/tables.js'))return {format:'module',shortCircuit:true,source:'export default {}'}
  return next(url,context)
}})
const {animateIdentity}=await import('../../src/motion/frame.js')
const {footTests}=await import('../../src/motion/foot-tests.js')
const {createPoser}=await import('../../src/posing/index.js')
const {normals}=await import('../../src/math/mesh.js')

function fixture(){
  const {body,rest,skin}=mannequin()
  const project={digits:{left:{},right:{}},dynamics:{},angles:{},translations:{},correctives:false,head:{},look:{}}
  const model={positions:rest.positions.slice(),normals:normals(rest.positions,body.triangles),joints:rest.joints.slice(),
    rotations:rest.rotations.slice(),restPositions:rest.positions,restJoints:rest.joints,restRotations:rest.rotations,
    rest,skin,head:rest.head,values:[],digits:project.digits}
  return {body,model,project}
}

function keep(id){
  const {body,model,project}=fixture(),{rest}=model
  const motion=animateIdentity(body,model,project,footTests[id],{ground:true})
  const live=motion.pose(2,true).joints.slice()
  const saved=structuredClone(project)
  motion.apply(saved)
  // The editor grounds a pose unless it carries its own root height.
  const kept=createPoser({...body,poseSkin:null})(rest,'a',{angles:saved.angles,poseOffsets:saved.poseOffsets,
    correctives:false,ground:saved.keepRootHeight!==true})
  let floor=Infinity
  for(let i=1;i<kept.positions.length;i+=3)floor=Math.min(floor,kept.positions[i])
  const pelvis=body.jointNames.indexOf('pelvis')*3+1
  return {saved,floor,drop:Math.abs(kept.joints[pelvis]-live[pelvis])}
}

test('keeping a frame of Sit on heels leaves the character on the floor',()=>{
  const {saved,floor,drop}=keep('FootKneel')
  assert.equal(saved.keepRootHeight,undefined)
  assert(Math.abs(floor)<.001,'lowest point '+floor)
  assert(drop<.001,'pelvis moved '+drop)
})

test('the standing foot tests still keep their own root height',()=>{
  const {saved,floor}=keep('FootRaise')
  assert.equal(saved.keepRootHeight,true)
  assert(Math.abs(floor)<.02,'lowest point '+floor)
})

test('scrubbing and fractional bakes preserve the prior calf solve at source ticks',async()=>{
  const {bakeMotion,solveContacts}=await import('../../src/dynamics/bake.js')
  const {openBake}=await import('../../src/dynamics/cache.js')
  const {body,model,project}=fixture()
  project.digits.right.calfResponse=100
  const kneel=footTests.FootKneel,sample=kneel.sampler()
  const clip={...kneel,frames:5,length:4/30,sampler:()=>t=>sample(1.5+t)}
  const settings=project.dynamics,actor=animateIdentity(body,model,project,clip,{ground:false})
  const {before}=await solveContacts(body,model,project,clip,settings,{})
  assert(before[2].calfMotion?.[1]?.poseDrive)
  actor.pose(0,true)
  actor.pose(1/30)
  const {positions,calfMotion}=actor.pose(2/30)
  const forward=positions.slice()
  actor.pose(4/30)
  for(let i=0;i<2;i++){
    actor.restore(before[2])
    assert.ok(actor.pose(2/30).positions.every((x,k)=>x===forward[k]))
    assert.deepEqual(actor.model.calfMotion,calfMotion)
  }
  async function bake(fps){
    const bytes=await bakeMotion(body,model,project,clip,{fps,settings})
    return openBake(bytes,model,body)
  }
  const native=await bake(30),extra=await bake(60)
  for(let i=1;i<clip.frames;i++){
    const reference=native.sample(i/30).positions
    assert.ok(extra.sample(i/30).positions.every((x,k)=>x===reference[k]),'source tick '+i)
  }
})
