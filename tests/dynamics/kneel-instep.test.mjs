import {test} from 'node:test'
import assert from 'node:assert/strict'
import {bindInstep} from '../../src/dynamics/kneel-instep.js'

test('a loaded instep yields through its ankle shoulder without grounding the arch',()=>{
  const rest={joints:[0,.08,0,0,.02,.14],positions:[]}
  const leg={ids:{foot:0,ball:1},map:[]},triangles=[],posed=[]
  // A low strip between two raised walls. The shoulder and arch have
  // equal clearance; the next centre point already touches the floor.
  const gap=.009
  for(const z of [0,.049,.073,.10,.14])for(const x of [-.02,0,.02]){
    const i=leg.map.length
    leg.map.push(i)
    rest.positions.push(x,z===0||z===.14 ? 0 : .06,z)
    posed.push(x,x ? .031 : z===.10 ? 0 : gap,-z)
    if(z&&x>-.02)triangles.push(i-4,i-1,i,i-4,i,i-3)
  }
  const apply=bindInstep(rest,leg,triangles,'left')
  function sample(load,left={}){
    const positions=posed.slice(),digits={padResponse:100,left}
    apply({positions,joints:[0,.045,0,0,.045,-.14],digits},load)
    return positions
  }
  const light=sample(25),full=sample(150)
  assert.deepEqual(full.slice(0,9),posed.slice(0,9))
  assert.deepEqual(full.slice(-9),posed.slice(-9))
  assert.equal(full[31],0)
  const shoulder=gap-full[13],arch=gap-full[22]
  assert.ok(shoulder>arch/2&&shoulder<arch&&arch<gap)
  assert.ok(full[13]<light[13]&&light[13]<gap)
  assert.deepEqual(sample(0),posed)
  assert.deepEqual(sample(150,{padResponse:0}),posed)
  assert.deepEqual(sample(150,{heelSoftness:0}),posed)
})
