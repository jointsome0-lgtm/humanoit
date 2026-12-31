import {startBalance,balanceTick} from './plant/drive.js'
import {install} from './recovery.js'
import {attach} from './stance/balance.js'

// Only the physical world sees the platform schedule. The caller sends
// voluntary requests separately, after observing a completed tick.

function floorAt(waves,t){
 let dz=0
 for(const [at,mm,sec=.24] of waves) {
   const u=Math.min(1,Math.max(0,(t-at)/sec))
   dz+=mm/1000*(.5-.5*Math.cos(Math.PI*u))
 }
 return dz
}

export function simulation(fit,{mass,friction,hz,waves}) {
 const s=startBalance(fit,{mass,friction,substeps:hz/120})
 const tracker=install(s)
 attach(s,tracker)
 let floor=0
 function tick(){
   if(s.failed)throw Error('stopped body')
   const next=floorAt(waves,(s.count+1)/120)
   s.body.surfaceZ=(next-floor)*120
   floor=next
   return balanceTick(s)
 }
 return {s,tracker,tick,get floor(){return floor}}
}
