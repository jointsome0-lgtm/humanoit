import {prepare as initialize} from './steps/reflex.js'
import {observe,estimate,track} from './steps/sense.js'
import {chooseSide,recapture,retract,gather} from './steps/recovery.js'
import {balance} from './steps/stance.js'
import {forward} from './steps/forward.js'
import {lateralStep} from './steps/lateral.js'
import {oblique} from './steps/oblique.js'
import {rollover,taper,forePressure,sidePressure} from './steps/pressure.js'
import {handoff,reversal} from './steps/transfer.js'
import {rise as resumeHeight,resume,continueTask} from './settle/resume.js'
import {place,standing,flexed} from './steps/catch.js'
import {preposition,steer,avoid} from './settle/catch.js'
import {rebase,shifting} from './settle/stance.js'
import {engage,soften,command} from './settle/task.js'
import {blend,rocker} from './settle/roll.js'
import {heel,transfer} from './settle/follow.js'
import {recoverHeight} from './settle/height.js'

// Free root. Each law only edits a motion/pressure request, not q, v,
// contacts or the next stimulus. Hook order matters: a wrapper observes
// incoming plans and then delegates; post-control corrections run inside out.

function stance(sim,baseline,coupled){
  initialize(sim)
  chooseSide(sim)
  recapture(sim)

  // Distinguish moving support from momentum delivered to the body.
  // Closures are evaluated on the first tick, after all bindings exist.
  const moving=()=>ride()
  balance(sim,()=>load.z>=-Math.max(.03,Math.abs(load.x)*.50),!baseline)
  forward(sim,moving,coupled?()=>load:null,baseline?null:()=>!recent())
  lateralStep(sim,moving)
  oblique(sim,moving)
  const ride=estimate(sim)
  resumeHeight(sim,!baseline)
  rollover(sim)
  taper(sim)
  const load=observe(sim)
  handoff(sim,ride)
  reversal(sim)

  const recent=track(sim,load)
  resume(sim,recent)
  gather(sim,recent)
  retract(sim)
  place(sim,load)
  forePressure(sim)
  sidePressure(sim,load)
  continueTask(sim,recent)
  standing(sim,recent)
  flexed(sim,recent,load)
  if(baseline)return
  preposition(sim,load)
  steer(sim,load)
  rebase(sim)
  avoid(sim)
  engage(sim)
  settle(sim,load,recent)
  return recent
}

// The two comparisons share their middle policy: support only, then
// support plus trunk impulse. Selection happens before the first tick.
export function prepare(sim,{baseline,coupled}){
  const incoming=stance(sim,baseline,coupled)
  if(baseline)return
  shifting(sim)
  blend(sim)
  heel(sim,incoming)
  const a=sim.s.brain.adjust,after=a.after
  a.after=(b,r,h,q)=>{
    after(b,r,h,q)
    if(incoming())transfer(b,r)
  }
  rocker(sim)
  soften(sim)
  command(sim,incoming)
  if(coupled)recoverHeight(sim,incoming)
}

// Rear capture with the swing foot behind the hip needs room to descend.
// Let the stance knee yield under part of the leg's weight. Keep at least
// 40% BW as a support request, unless it is already lower. Neither the
// physical state nor the contact reaction is overwritten here.
const g=9.81
const smooth=x=>x<=0?0:x>=1?1:x*x*(3-2*x)
function settle(sim,load,external){
 const ext=sim.s.brain.adjust,{after}=ext
 ext.after=(b,r,h,q)=>{
  after(b,r,h,q)
  if(!external()||!q?.off||q.front||q.lateral||q.moving||!r.recovery||r.steps||r.goal||r.noStep)return
  const tau=Math.sqrt(b.com[1]/g),sole=b.fit.sides[q.i]
  const heel=b.legs[1-q.i].ankle.p[2]-.78*sole.heel
  const z=b.com[2]+tau*(b.velocity[2]+b.H[0]/(b.total*b.com[1]))
  const need=smooth((heel-z)/sole.toe)*smooth(-tau*load.z/sole.width)
  if(!need)return
  const t=r.task,W=b.total*g
  t.load-=need*Math.max(0,Math.min(.14*W,t.load-.4*W))
 }
}
