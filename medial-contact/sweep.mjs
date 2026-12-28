// From the demo branch: node sweep.mjs /path/to/before /path/to/after > sweep.csv
// The two checkouts use the same lockfile and have their Node dependencies installed.
import assert from 'node:assert/strict'
import {createRequire} from 'node:module'
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'

const [before,after]=process.argv.slice(2)
const {Vector3,Quaternion}=createRequire(resolve(after,'package.json'))('three')
const load=root=>import(pathToFileURL(resolve(root,'src/dynamics/calf-load.js')).href)
const [base,candidate]=await Promise.all([load(before),load(after)])
console.log('side,step,roll_deg,yaw_deg,pitch_deg,target_mm,before_mm,after_mm')
const deg=180/Math.PI,mm=1000

const cols=17,rows=33,n=cols*rows
const anchor=new Float64Array(3*n),triangles=[]
for(let row=0;row<rows;row++)for(let col=0;col<cols;col++){
  const i=row*cols+col
  anchor[3*i]=(col-8)*.004
  anchor[3*i+2]=(row-8)*.006
  if(row&&col)triangles.push(i-cols-1,i-cols,i,i,i-1,i-cols-1)
}
const body={anchor,triangles:new Uint32Array(triangles)},map=Array.from({length:n},(_,i)=>i)
const up=new Vector3(0,1,0),front=new Vector3(0,0,1),right=new Vector3(1,0,0)
const origin=new Vector3(0,.08,0),initial=new Quaternion().setFromAxisAngle(right,.44)
const rest={joints:[...origin,0,.04,.14],rotations:initial.toArray()}
const maxAbs=[0,0],wrong=[0,0]
let total=0,fallbacks=0
for(const side of [0,1]){
  const sign=side?-1:1,basis={length:.4,flexion:0,pitch:Math.atan2(.04,.14),out:right.clone().multiplyScalar(sign)}
  const leg={basis,ids:{foot:0,ball:1},map,layout:{},section:()=>[0,0,.075,.05]}
  const solvers=[base,candidate].map(m=>m.bindCalfLoad(body,rest,leg,side))
  let last=[]
  for(let j=0;j<=48;j++){
    const angle=j*Math.PI/24
    const yaw=.8*Math.sin(angle+.5),pitch=.08*Math.cos(angle),roll=.36*Math.sin(angle)
    const turn=new Quaternion().setFromAxisAngle(up,yaw)
    const q=turn.clone().multiply(new Quaternion().setFromAxisAngle(front,roll)).multiply(new Quaternion().setFromAxisAngle(right,pitch))
    const positions=new Float64Array(3*n),pressure=new Float64Array(n)
    const ankle=new Vector3(sign*.11,.08,.21)
    for(const i of map)new Vector3().fromArray(anchor,3*i).sub(origin).applyQuaternion(q).add(ankle).toArray(positions,3*i)
    const ground=Math.min(...map.map(i=>positions[3*i+1]))
    ankle.y-=ground
    for(const i of map){
      const h=positions[3*i+1]-=ground
      pressure[i]=Math.max(0,1-h/.006)
    }
    // Rigid coplanar grid: every triangle has identical projected area.
    // Therefore local coordinates weighted by vertex incidence provide
    // an independent reference, including the off-axis roll/pitch cases.
    let sum=0,x=0
    for(const i of triangles){x+=pressure[i]*anchor[3*i];sum+=pressure[i]}
    const target=-sign*x/sum
    const ball=new Vector3().fromArray(rest.joints,3).sub(origin).applyQuaternion(q).add(ankle)
    const pose={load:side?.7:1.3,space:{ankle,knee:ankle.clone().addScaledVector(up,.4),out:basis.out.clone().applyQuaternion(turn),
      pitch:Math.asin((ankle.y-ball.y)/ankle.distanceTo(ball)),flexion:0}}
    const frame={joints:[...ankle,...ball],rotations:q.clone().multiply(initial).toArray(),positions}
    const sample=solvers.map((solve,k)=>solve(frame,pose,pressure,{time:j/60},last[k]))
    last=sample
    for(const [k,state] of sample.entries()){
      maxAbs[k]=Math.max(maxAbs[k],1000*Math.abs(state.medialArm-target))
      if(Math.abs(target)>1e-7&&state.medialArm*target<0)wrong[k]++
    }
    const [{medialArm:a,...A},{medialArm:b,...B}]=sample
    assert.deepEqual(A,B)
    total++
    if(j%4===0){
      for(const [f,s] of [[{...frame,rotations:null},pose],[frame,{...pose,load:0}],
        [{...frame,positions:positions.map((v,i)=>i%3===1?v+.04:v)},pose]]){
        const [base,fixed]=solvers.map(run=>run(f,s,pressure,{time:0}))
        assert.deepEqual(base,fixed)
        fallbacks++
      }
    }
    const values=[roll*deg,yaw*deg,pitch*deg,target*mm,a*mm,b*mm]
    console.log([side?'right':'left',j,...values.map(v=>Number(v.toFixed(6)))].join(','))
  }
}
assert.ok(maxAbs[1]<1e-8)
console.error({total,triangles:triangles.length/3,wrong,maxAbs,fallbacks})
