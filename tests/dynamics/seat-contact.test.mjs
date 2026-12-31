import test from 'node:test'
import assert from 'node:assert/strict'
import {topology} from '../../src/math/mesh.js'
import {seatContact,undoSeat} from '../../src/dynamics/seat-contact.js'

// Synthetic coordinates in the two Studio seat pads' plane. The independent
// height reference below is the circular shoulder of the 40 mm roundover.
const c=Math.cos(.11),s=Math.sin(.11)
function sample(vertices,faces,gain=1){
  const anchor=[],points=[]
  for(const [x,y,z,material=x] of vertices){
    anchor.push(material,.85,z)
    points.push(c*x+s*z,y,-s*x+c*z)
  }
  const body={jointNames:['thigh_l'],anchor,topology:topology(vertices.length,faces)}
  const p=Float32Array.from(points),before=p.slice(),pressure=new Float32Array(vertices.length)
  const undo=seatContact(body,{positions:p,joints:[0,.537,0]},gain,pressure)
  const dy=vertices.map((_,i)=>p[3*i+1]-before[3*i+1])
  const restored=p.slice()
  if(undo)undoSeat(restored,undo)
  assert.deepEqual(restored,before)
  return {dy,pressure,p,before}
}

test('two separate pads return their own volume; disabling contact is exact',()=>{
  const points=[],faces=[]
  for(const sign of [1,-1]){
    const start=points.length
    for(const [x,z] of [[0,0],[-.03,-.03],[.03,-.03],[.03,.03],[-.03,.03]]){
      const y=(x||z) ? .456 : sign>0 ? .432 : .436
      points.push([sign*.10+x,y,z,sign*.031+x*.1])
    }
    for(let i=0;i<4;i++)faces.push(start,start+i+1,start+(i+1)%4+1)
  }
  const off=sample(points,faces,0)
  assert.deepEqual(off.p,off.before)
  assert(off.pressure.every(x=>x===0))
  const {dy,pressure}=sample(points,faces)
  for(const start of [0,5]){
    assert(Math.abs(dy[start]-(start ? .002 : .006))<1e-6)
    assert(pressure[start]>0)
    // Four equal projected areas. The centre occurs in four triangles
    // and each boundary vertex in two.
    let balance=2*dy[start]
    for(let i=start+1;i<=start+4;i++){
      assert(dy[i]<0&&dy[i]>-.018)
      assert.equal(pressure[i],0)
      balance+=dy[i]
    }
    assert(Math.abs(balance)<1e-6)
  }
})

test('a saturated pressure cue does not cap clearance or the return volume',()=>{
  // A 16 mm indentation and a surrounding ring with room to move.
  const {dy,pressure,p}=sample([[.1,.422,0],[.07,.483,-.03],[.13,.483,-.03],
    [.13,.483,.03],[.07,.483,.03]],[0,1,2,0,2,3,0,3,4,0,4,1])
  assert.equal(pressure[0],1)
  assert(Math.abs(p[1]-.438)<1e-6)
  assert(dy.slice(1).every(d=>d<0&&d>-.045))
  assert(Math.abs(2*dy[0]+dy.slice(1).reduce((a,b)=>a+b,0))<1e-6)
})

test('a crossing shoulder chord is resolved, but a lifted chord exerts no pressure',()=>{
  const height=x=>.398+Math.sqrt(.04**2-(.042-x)**2)
  const triangle=(a,b)=>sample([[.022,height(.022)+a,0],[.042,height(.042)+b,0],
    [.022,height(.022)+a,.01]],[0,1,2])
  const {p}=triangle(0,0)
  assert((p[1]+p[4])*.5>=height(.032)-1e-6)
  // The starting clearance is positive and the slope exceeds the
  // maximum seat slope on this interval: no contact anywhere.
  const free=triangle(.0005,.008)
  assert.deepEqual(free.p,free.before)
  assert(free.pressure.every(x=>x===0))
})
