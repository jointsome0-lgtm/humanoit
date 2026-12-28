// node measure.mjs [checkout] > result.csv — no character packages. All tables below are synthetic.
import {registerHooks} from 'node:module'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
const load=file=>import(pathToFileURL(resolve(process.argv[2]??'.',file)))
const {mannequin}=await load('tests/fixtures/mannequin.mjs')
const {body,rest,skin}=mannequin()
const ankle=body.jointNames.indexOf('foot_l'),q=Math.SQRT1_2
rest.rotations.set([0,q,0,q],4*ankle)
const table={rows:[9*ankle+2],columns:[1],count:1,basis:[.012,...Array(15).fill(0)],
  drivers:[[ankle,Math.PI/2,0,false,2,[0,1],[0,0,0,1,0,0,q,q]]],twists:{},packed:null,predictor:null}
const hooks=registerHooks({load(url,context,next){
  if(url.endsWith('/src/posing/solver-data.js'))return {format:'module',shortCircuit:true,
    source:'export const {drivers,twists,count,rows,columns,basis,packed,predictor}='+JSON.stringify(table)}
  if(url.endsWith('/src/epic/tables.js'))return {format:'module',shortCircuit:true,source:'export default {}'}
  return next(url,context)
}})
const {animateIdentity}=await load('src/motion/frame.js')
const {footTests}=await load('src/motion/foot-tests.js')
hooks.deregister()
const clip=footTests.FootKneel,state={digits:{left:{},right:{}},dynamics:{}}
const make=()=>animateIdentity(body,{...rest,rest,skin},state,clip,{faceTrack:false})
const delta=(a,b)=>a.reduce((m,v,i)=>Math.max(m,Math.abs(v-b[i])),0)
console.log('start,frame,seconds,correctives,skin_mm,joints_mm,flexion_deg')
for(const initial of [true,false]){
  // Reuse one actor throughout. The comparison actor is new at each timestamp.
  const actor=make()
  for(let frame=0;frame<=80;frame++){
    const time=frame/20
    const on=frame>=20&&frame<60?!initial:initial
    state.correctives=on
    const a=actor.pose(time),b=make().pose(time,true)
    const errors=[delta(a.positions,b.positions)*1000,delta(a.joints,b.joints)*1000,
      Math.abs(a.kneel.angle-b.kneel.angle)]
    if(!errors.every(Number.isFinite))throw Error('non-finite pose')
    console.log([initial,frame,time,on,...errors.map(x=>x.toFixed(6))].join(','))
  }
}
