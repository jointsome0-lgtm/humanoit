import {rate,ticks,col,row} from '../../dynamics/balance/record.js'

// The two lanes share both axes. Blank tails are missing data, not zeroes.
export function traces(svg,takes,scenario,mm){
  svg.replaceChildren()
  function shape(tag,attrs){
    const el=document.createElementNS(svg.namespaceURI,tag)
    for(const [k,v] of Object.entries(attrs))el.setAttribute(k,v)
    svg.append(el)
    return el
  }
  const top=Math.max(2,...takes.map(t=>{
    let max=0
    for(let k=1;k<=t.n;k++)max=Math.max(max,row(t,k)[col.vertical])
    return Math.ceil(max*2)/2
  }))
  for(const [i,take] of takes.entries()){
    const base=i*46
    const y=f=>base+42-40*f/top
    shape('rect',{width:take.n,height:44,y:base,fill:'#192936'})
    if(mm)for(const at of [scenario.at,scenario.at+scenario.lag]){
      if(at<take.n)shape('rect',{x:at,y:base,height:44,width:Math.min(take.n-at,.25*rate),fill:'#8ebae338'})
    }
    if(take.pulse?.samples.length){
      const {at,samples}=take.pulse
      shape('rect',{x:at,y:base,height:44,width:samples.length,fill:'#ffcd8355'})
      shape('path',{d:'M'+at+','+base+'v44',stroke:'#ffcd83','stroke-width':2})
    }
    for(let k=rate;k<take.n;k+=rate)shape('path',{d:'M'+k+','+base+'v44',stroke:'#e0edfa0c'})
    shape('path',{d:'M0,'+y(1)+'h'+take.n,stroke:'#94afc1',opacity:'.48','stroke-dasharray':'3 3'})
    const path=[]
    for(let k=1;k<=take.n;k++){
      path.push((k===1?'M':'L')+((k-1)*ticks/(ticks-1)).toFixed(2)+','+y(row(take,k)[col.vertical]).toFixed(3))
    }
    shape('path',{d:path.join(''),stroke:i?'#69e1c2':'#ffb373','stroke-width':1.5,fill:'none'})
    if(take.stop)shape('path',{d:'M'+take.n+','+base+'v44',stroke:'#ff756a','stroke-width':2})
  }
  return top
}
