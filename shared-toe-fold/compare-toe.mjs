// node compare-toe.mjs BEFORE_ROOT AFTER_ROOT
// Synthetic strips, in mm. The two walls of the fourth web meet at the
// crease, then separate into free flanks. Sample the same opposing points
// throughout: a negative signed width means the walls have traded places.
import {resolve} from 'node:path'
import {pathToFileURL} from 'node:url'
import assert from 'node:assert/strict'

const sweep=[75,50,25,0,-25,-50,-75,-75,0]
const close=(a,b)=>assert.ok(Math.abs(a-b)<.0001, `${a} vs ${b} mm`)
async function fixture(root,sign=1,share=.65){
  const load=name=>import(pathToFileURL(resolve(root,'src/extremities',name+'.js')))
  const {createDigitSculpt}=await load('sculpt'),{toes}=await load('controls')
  const jointNames=['root'],joints=[0,0,0],rotations=[0,0,0,1]
  const positions=[],triangles=[],jointIds=[],weights=[],offsets=[0],free=[]
  function joint(id,x,y,z){
    joints.push(sign*x/1000,y/1000,z/1000)
    rotations.push(0,-sign*Math.SQRT1_2,0,Math.SQRT1_2)
    return jointNames.push(id+(sign>0?'_l':'_r'))-1
  }
  joint('foot',162,70,6)
  joint('ball',162,18,127)
  const bones=toes.map((id,i)=>{
    const x=150+14*i
    const base=joint(id+'_01',x,12,122)
    joint(id+'_02',x,12,137)
    return base
  })
  function row(x,z,d,w=1){
    const i=positions.length/3
    for(const y of [9,12,15]){
      if(w===1)free.push(positions.length)
      positions.push(sign*x/1000,y/1000,z/1000)
      jointIds.push(bones[d]);weights.push(w)
      if(w!==1){jointIds.push(bones[d===3?4:3]);weights.push(1-w)}
      offsets.push(weights.length)
    }
    return i
  }
  function wall(rows,normal){
    for(let r=1;r<rows.length;r++)for(let k=0;k<2;k++){
      const a=rows[r-1]+k,b=rows[r]+k
      const faces=[a,a+1,b,b,a+1,b+1]
      triangles.push(...(normal*sign>0?faces:faces.reverse()))
    }
    return rows
  }
  // Neighboring free surfaces provide a second, independently edited gap.
  const third=wall([140,146].map(z=>row(184,z,2)),1)
  const fourth=wall([140,146].map(z=>row(186,z,3)),-1)
  const crease=row(199,125,3,.5)
  const walls=[-1,1].map(side=>{
    const d=side<0?3:4
    return wall([crease,row(199+side*.1,128,d,share),row(199+side*.1,131,d,share),
      row(199+side*.35,135,d,share),row(199+side,140,d),row(199+side,146,d)],-side)
  })
  const anchor=Float32Array.from(positions)
  const sculpt=createDigitSculpt({jointNames,anchor,triangles,jointIds,weights,offsets,
    jointBase:joints.map(x=>x*100)})
  const rest={positions:anchor,joints:Float32Array.from(joints),rotations:Float32Array.from(rotations)}
  return (toeGap45,toeGap34=0,toeBaseFullness=0)=>{
    const controls={toeGap45,toeGap34,toeBaseFullness}
    const {positions:p,joints:j}=sculpt(rest,{[sign>0?'left':'right']:controls})
    const gap=(a,b)=>1000*sign*(p[3*b]-p[3*a])
    const widths=rows=>rows.flatMap(r=>[0,1,2].map(k=>gap(walls[0][r]+k,walls[1][r]+k)))
    const web=Math.min(...widths([1,2,3]))
    const flank=Math.min(...widths([4,5]))
    const neighbor=gap(third[0]+1,fourth[0]+1)
    const rigid=free.flatMap(k=>[p[k],p[k+1],p[k+2]]).concat(...j).map(x=>x*1000)
    assert.ok([web,flank,neighbor,...rigid].every(Number.isFinite))
    // Longitudinal section through the middle row of each strip,
    // removing just the common rigid translation for this picture.
    const section=walls.map(rows=>rows.map(i=>[1000*p[3*(i+1)+2],1000*sign*(p[3*(i+1)]-p[3*(crease+1)])]))
    return {web,flank,neighbor,rigid,section}
  }
}

const roots=process.argv.slice(2)
assert.equal(roots.length,2,'Usage: node compare-toe.mjs BEFORE_ROOT AFTER_ROOT')
const results=[]
for(const root of roots){
  const run=await fixture(root),mirror=await fixture(root,-1)
  function sample(...args){
    const left=run(...args),right=mirror(...args)
    for(const key of ['web','flank','neighbor'])close(left[key],right[key])
    return left
  }
  const frames=sweep.map(x=>sample(x))
  frames.forEach(({flank,neighbor},i)=>{
    const x=sweep[i]
    close(flank,2*(1+x/100))
    close(neighbor,2)
  })
  // Mixed entries are (gap45, gap34) = (-75,+50) and (+50,-75).
  const mixed=[sample(-75,50),sample(50,-75)]
  close(mixed[0].flank,.5);close(mixed[0].neighbor,3)
  close(mixed[1].flank,3);close(mixed[1].neighbor,.5)
  const full=sample(0,0,100)
  // Same narrow web with stronger attachment to its own toe (82:18).
  // Unlike the 65:35 sample this is inside the taper towards rigid skin.
  const edge=(await fixture(root,1,.82))(-75)
  results.push({web:frames.map(f=>f.web),free:frames.map(f=>f.flank),
    mixed:mixed.map(f=>f.web),full:full.web,edge:edge.web,section:frames[sweep.indexOf(-75)].section,
    rigid:[...frames,...mixed,full,edge].flatMap(f=>f.rigid)})
}
const [before,after]=results
// Compare every free coordinate and joint across all left-foot cases.
const maxRigidDelta=Math.max(...before.rigid.map((x,i)=>Math.abs(x-after.rigid[i])))
for(const result of results)delete result.rigid
assert.ok(before.web[6]<0&&after.web[6]>0)
assert.ok(before.full<0&&after.full>0&&before.edge<0&&after.edge>0)
assert.equal(maxRigidDelta,0)
console.log(JSON.stringify({units:'mm',toeGap45:sweep,before,after,maxRigidDelta},
  (_,x)=>typeof x==='number'?+x.toFixed(5):x))
