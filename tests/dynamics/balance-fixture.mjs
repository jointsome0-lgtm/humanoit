import {balanceFit} from '../../src/dynamics/balance-figure.js'

// Synthetic landmark set. No pose channels or motion samples.
export function skeleton(scale=1,{trunk=1,foot=1}={}){
  const dy=.5*(trunk-1)
  const p={neck_01:[0,1.45+dy,.04],head:[0,1.58+dy,.04]}
  for(const side of ['l','r']){
    const sign=side==='l'?1:-1
    for(const [name,x,y,z] of [['upperarm',.18,1.4+dy,.04],['lowerarm',.21,1.14+dy,.04],
      ['hand',.22,.88+dy,.04],['middle_01',.22,.8+dy,.04],['thigh',.1,.9,.04],
      ['calf',.1,.48,.04],['foot',.1,.08,0],['ball',.1,.02,.14*foot]])p[name+'_'+side]=[sign*x,y,z]
  }
  return balanceFit({jointNames:Object.keys(p)},{joints:Object.values(p).flat().map(x=>scale*x)})
}
