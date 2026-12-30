// Read-only probe of the articulated body. These are computations,
// not measurements from a person or angles inferred from a camera.
import {ticks} from './record.js'
const toDeg=180/Math.PI
const groups=['gluteus','vasti','soleus']
// Per frame: CoP xyz, GRF xyz, planar transfers, AP transfers, then
// hip/knee/ankle/ball xyz + signed angles + activations per leg.
const block=18,stride=8+2*block

// A controller can count a toe scuff as landing. Require a load → air →
// load transition and displacement in deck coordinates. Count AP separately
// so the original sagittal scoring protocol remains reproducible.
export function stepReader(){
  let support=null,flight=null
  return (k,load,lift,x,z)=>{
    if(load>.04){
      const event=flight&&flight.high>=2?{
        start:flight.k,end:k,dx:x-support.x,dz:z-support.z
      }:null
      support={x,z}
      flight=null
      if(event&&Math.hypot(event.dx,event.dz)>=.03)return event
    }else if(support&&load<.015){
      flight??={k,high:0}
      if(lift>=.005)flight.high++
    }
    return null
  }
}

export function probe(b){
  const data=new Float64Array(ticks*stride)
  const muscles=b.units.map(units=>groups.map(name=>units.find(u=>u.name===name)))
  const read=[stepReader(),stepReader()],events=[]
  let ap=0
  function sample(s,k,floor){
    const {force,cop,feet}=s.support
    const p=(k-1)*stride
    data.set(cop,p)
    data.set(force,p+3)
    for(let i=0;i<2;i++){
      const l=b.legs[i],j=p+8+i*block
      data.set(l.hip.p,j)
      data.set(l.knee.p,j+3)
      data.set(l.ankle.p,j+6)
      data.set(l.toe.p,j+9)
      data[j+12]=b.q[l.hip.id]*toDeg
      data[j+13]=b.q[l.knee.id]*toDeg
      data[j+14]=-b.q[l.ankle.id]*toDeg
      for(let n=0;n<3;n++)data[j+15+n]=muscles[i][n].activity
      const hit=read[i](k,feet[i].force[1]/(9.81*b.total),s.task.feet[i].lift,l.ankle.p[0],l.ankle.p[2]-floor)
      if(hit){
        events.push({i,...hit})
        if(Math.abs(hit.dz)>=.03)ap++
      }
    }
    data[p+6]=events.length
    data[p+7]=ap
  }
  return {sample,data,events}
}
export function measurement(take,k,i=0){
  if(!Number.isInteger(k)||k<1||k>take.n||!(i===0||i===1))return null
  const data=take.probe,p=(k-1)*stride,j=p+8+block*i
  const read=index=>data.subarray(index,index+3)
  return {
    cop:data[p+4]>0?read(p):null,force:read(p+3),steps:data[p+6],ap:data[p+7],
    hip:read(j),knee:read(j+3),ankle:read(j+6),toe:read(j+9),
    angles:read(j+12),activation:read(j+15)
  }
}
