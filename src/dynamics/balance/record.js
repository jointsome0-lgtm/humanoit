// Each row is one completed 1/120 s interval. The plant owns and reuses
// its buffers. Copy only what the camera and the two traces will need.
export const ticks=1152,rate=120,down=246,up=672
export const cases={
  back:{label:'After rising',at:785,lag:24,signs:[1,1]},
  sit:{label:'Holding the squat',at:427,lag:24,signs:[-1,1]},
  bend:{label:'Lowering',at:264,lag:24,signs:[1,1]},
  lift:{label:'Rising',at:692,lag:24,signs:[1,-1]},
  stand:{label:'Before the squat',at:180,lag:24,signs:[-1,-1]},
}
export const stride=93
export const col={floor:0,vertical:1,left:2,right:3,peak:4,speed:5,steps:6,wait:7,hipY:8,
  depth:9,vertical50:10,comX:11,comY:12,comZ:13}
// Frames are one-based like the instrumented runs, not 0=first interval.
export function row(take,k){
  if(!Number.isInteger(k)||k<1||k>take.n)return null
  return take.data.subarray((k-1)*stride,k*stride)
}
export function poseAt(take,k){
  const r=row(take,k)
  if(!r)return null
  let i=14
  const xyz=()=>r.subarray(i,i+=3)
  const axes=()=>[xyz(),xyz()]
  const hip=xyz(),basis=axes(),arms=[],legs=[],feet=[]
  for(let j=0;j<2;j++){
    arms.push({shoulder:xyz(),elbow:xyz(),hand:xyz()})
    legs.push({upper:axes(),lower:axes(),foot:axes(),toes:axes()})
    feet.push({pitch:r[i++],lift:r[i++]})
  }
  if(i!==stride)throw Error('Unknown recording format')
  const [left,up]=basis
  const moment=take.pulse?.samples[k-take.pulse.at-1]
  return {impact:moment?{...moment,axis:take.pulse.axis}:null,figure:{hip,axes:basis,left,up,gaze:{left,up},arms,legs},task:{feet},
    loads:[2*r[col.left],2*r[col.right]],floor:r[col.floor]}
}
