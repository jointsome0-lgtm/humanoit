import {Vector3} from 'three'
import {measurement} from '../../dynamics/balance/measure.js'
import {row,col} from '../../dynamics/balance/record.js'

// Project solver landmarks *after* the Studio camera has moved. Do not
// derive angles from screen coordinates or modify the shading of the skin.
const cyan='#8aebfd',mint='#8ff0c9',gold='#ffd083',paper='#f6fafb'
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x))
const decimal=x=>x.toFixed(1)
const interpolate=(a,b,t)=>a.map((x,i)=>x+(b[i]-x)*t)
const joint=['Hip','Knee','Ankle']
const groups=['Gluteus','Vasti','Soleus']

export function inspector(stage,canvas){
  const ctx=canvas.getContext('2d'),v=new Vector3()
  let layer='',side=1,take,k,w,h
  function project(p){
    v.fromArray(p).project(stage.camera)
    return [w*(1+v.x)/2,h*(1-v.y)/2]
  }
  function line(a,b,color,px,dashed=false){
    ctx.beginPath()
    ctx.strokeStyle=color;ctx.lineWidth=px
    if(dashed)ctx.setLineDash([4,5])
    ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke()
    if(dashed)ctx.setLineDash([])
  }
  function dot(p,col,r=4){
    ctx.beginPath()
    ctx.arc(...p,r,0,Math.PI*2)
    ctx.fillStyle='#08141d';ctx.fill()
    ctx.lineWidth=2;ctx.strokeStyle=col;ctx.stroke()
  }
  function box(x,y,width,height){
    ctx.fillStyle='rgba(7,20,30,.93)'
    ctx.strokeStyle='#ffffff24';ctx.lineWidth=1
    ctx.beginPath();ctx.roundRect(x,y,width,height,7)
    ctx.fill();ctx.stroke()
  }
  // One column to the side with the most space. Spread the labels on
  // the screen, not the joints. This also works looking down the shin.
  function callouts(items){
    const tight=w<550||h<410,margin=tight?8:19
    const bw=tight?99:137,bh=tight?37:42,dy=bh+5
    // Reserve one lane for the labels. Crossing the middle of the
    // screen during a step must not flip all callouts to the other side.
    const left=items.reduce((sum,it)=>sum+it.at[0],0)/items.length>bw+margin+16
    const edge=left?margin+bw:w-margin-bw,dir=left?-1:1
    const x=left?margin:edge
    const bottom=h-(tight?73:82)-bh/2
    const top=Math.min(bottom-(items.length-1)*dy,tight?119:98)
    const sorted=items.slice().sort((a,b)=>a.at[1]-b.at[1])
    let next=top
    for(const [i,it] of sorted.entries()){
      it.y=clamp(it.at[1],next,bottom-(items.length-1-i)*dy)
      next=it.y+dy
      const elbow=[edge-12*dir,it.y]
      line(it.at,elbow,it.color+'bb',1)
      line(elbow,[edge,it.y],it.color+'bb',1)
      dot(it.at,it.color,3.5)
    }
    for(const {label,value,color,y,fraction} of sorted){
      box(x,y-bh/2,bw,bh)
      ctx.fillStyle='#b8cdd9';ctx.font='500 '+(tight?10:11)+'px system-ui'
      ctx.fillText(label,x+9,y-(tight?5:6))
      ctx.font='650 '+(tight?13:15)+'px system-ui';ctx.fillStyle=color
      ctx.fillText(value,x+9,y+(tight?11:13))
      if(fraction!=null){
        const a=x+(tight?56:74),b=x+bw-10
        line([a,y+7],[b,y+7],'#314c5d',4)
        if(fraction>0)line([a,y+7],[a+(b-a)*fraction,y+7],color,4)
      }
    }
    const alt=items.map(item=>item.label+' '+item.value).join(', ')
    if(canvas.getAttribute('aria-label')!==alt)canvas.setAttribute('aria-label',alt)
  }
  function support(d,frame){
    const c=frame.subarray(col.comX,col.comZ+1),p=project(c),floor=project([c[0],0,c[2]])
    line(p,floor,cyan,1.6,true);dot(floor,cyan,4)
    const items=[{at:p,label:'Center of mass',value:decimal(100*c[1])+' cm',color:cyan}]
    if(d.cop){
      const a=project(d.cop)
      const tip=project(d.cop.map((x,i)=>x+.45*d.force[i]/take.weight))
      const angle=Math.atan2(tip[1]-a[1],tip[0]-a[0])
      line(a,tip,'#0c2235cc',5.6)
      line(a,tip,gold,2.8)
      if(Math.hypot(tip[1]-a[1],tip[0]-a[0])>10){
        for(const t of [-.46,.46])line(tip,[tip[0]-9*Math.cos(angle+t),tip[1]-9*Math.sin(angle+t)],gold,2.8)
      }
      items.push({at:a,label:'Pressure center',value:'Fᵧ '+Math.round(frame[col.vertical]*100)+'%',color:gold})
    }
    callouts(items)
  }
  function leg(d){
    const a=project(d.hip),b=project(d.knee),c=project(d.ankle),t=project(d.toe)
    const points=[a,b,c,t],muscles=layer==='muscles'
    for(let i=0;i<3;i++){
      line(points[i],points[i+1],'#0b253b9a',4)
      line(points[i],points[i+1],paper,1.3)
    }
    if(!muscles){
      dot(t,cyan,2)
      return callouts(joint.map((label,i)=>({at:points[i],label,color:[cyan,mint,gold][i],value:Math.round(d.angles[i])+'°'})))
    }
    // The coloured strokes are actuator indicators, not muscle outlines.
    const centers=[interpolate(a,b,.12),interpolate(a,b,.68),interpolate(b,c,.51)]
    const items=groups.map((label,i)=>{
      const fraction=d.activation[i],color=fraction>.6?'#ff785f':fraction>.25?gold:mint
      const [start,end]=i===0?[a,interpolate(a,b,.26)]:i===1?[interpolate(a,b,.39),interpolate(a,b,.89)]:[interpolate(b,c,.19),interpolate(b,c,.78)]
      line(start,end,color+'68',5+11*fraction)
      line(start,end,color,1.5+4*fraction)
      return {label,at:centers[i],value:Math.round(100*fraction)+'%',color,fraction}
    })
    callouts(items)
  }
  function draw(){
    if(!layer||!take)return
    const frame=row(take,k)
    if(!frame)return
    const el=stage.renderer.domElement,dpr=Math.min(window.devicePixelRatio||1,2)
    w=el.clientWidth;h=el.clientHeight
    if(!w||!h)return
    const W=Math.round(w*dpr),H=Math.round(h*dpr)
    if(canvas.width!==W||canvas.height!==H){canvas.width=W;canvas.height=H}
    ctx.setTransform(dpr,0,0,dpr,0,0)
    ctx.clearRect(0,0,w,h);ctx.lineCap='round'
    const sample=measurement(take,k,side)
    if(layer==='support')support(sample,frame)
    else leg(sample)
  }
  stage.onRender.add(draw)
  return {
    set(record,i){take=record;k=i},
    setLayer(mode,index){layer=mode;side=index;canvas.hidden=!layer;draw()},
    dispose(){stage.onRender.delete(draw);take=null}
  }
}
