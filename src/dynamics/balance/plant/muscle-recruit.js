import {series} from './muscle-series.js'
import {clamp} from '../../../math/mesh.js'
import {sides,vector} from './muscle-body.js'
import {riseTime,releaseTime} from './muscle-motors.js'

// Minimise squared moment residual plus a small activity penalty,
// subject to what each muscle can reach in a single control interval.
// Scratch state lives here, never on a motor in the physical plant.

const effort=1.5
export function recruitment(body){
  const legs=body.units.map((units,i)=>{
    const hip=sides[i]+2
    const sagittal=[],simple=[]
    for(const m of units){
      const term={m,lo:0,hi:0,a:0,b:0,c:0,x:0,edge:0}
      if(m.i<hip||m.i>hip+2)simple.push(term)
      else sagittal.push(term)
    }
    return {hip,sagittal,simple}
  })
  return {legs,goal:vector(body.muscles.length),u:vector(body.muscles.length),
    gains:vector(body.muscles.length),support:vector(body.q.length),trial:{}}
}

export function estimate(s,h){
  const rise=-Math.expm1(-h/riseTime),fall=-Math.expm1(-h/releaseTime)
  const {support,gains,trial}=s
  // The tangent over the next interval is steep near slack. Blend its
  // prediction with the instantaneous line of action. This affects the
  // command only, never the force transmitted by a tendon.
  const mix=.70
  support.fill(0)
  for(const m of s.b.muscles){
    if(!m.ankle){gains[m.index]=m.gain;continue}
    const lo=m.activity*(1-fall),hi=m.activity+rise*(1-m.activity)
    series(m,h,lo,m.rate,trial)
    const min=trial.force
    series(m,h,hi,m.rate,trial)
    const gain=Math.max(0,(trial.force-min)/(hi-lo))
    gains[m.index]=mix*gain+(1-mix)*m.gain
    const offset=mix*(min-lo*gain)+(1-mix)*m.tension
    support[m.i]+=m.arm*offset;support[m.j]+=m.knee*offset
  }
}

// Free-set solution: x = R' (R R' + penalty I)^-1 target.
// No muscle spans hip AND ankle, so this is a three-row arrow matrix.
// Travel to the first reachable bound, then release a bound only when
// the sign of the reduced gradient says it would improve the fit.
function sagittal(list,hip,target){
  for(let pass=0;pass<24;pass++){
    let hh=effort,kk=effort,aa=effort,hk=0,ka=0
    let h=target[hip],k=target[hip+1],t=target[hip+2]
    for(const r of list){
      const {a,b,c}=r
      if(r.edge){
        h-=a*r.x;k-=b*r.x;t-=c*r.x
      }else{
        hh+=a*a;hk+=a*b;kk+=b*b;ka+=b*c;aa+=c*c
      }
    }
    const y=(k-h*hk/hh-t*ka/aa)/(kk-hk*hk/hh-ka*ka/aa)
    const x=(h-y*hk)/hh,z=(t-y*ka)/aa
    let alpha=1,cut=null,release=null,worst=1e-8
    for(const r of list){
      const a=r.a*x+r.b*y+r.c*z
      if(r.edge){
        const descent=r.edge*(r.x-a)
        if(descent>worst){worst=descent;release=r}
      }else{
        r.trial=a
        if(a>=r.lo&&a<=r.hi)continue
        const ratio=((a<r.lo?r.lo:r.hi)-r.x)/(a-r.x)
        if(ratio<alpha){alpha=ratio;cut=r}
      }
    }
    for(const r of list)if(!r.edge)r.x=clamp(r.x+alpha*(r.trial-r.x),r.lo,r.hi)
    if(cut){
      cut.edge=cut.trial<cut.lo?-1:1
      cut.x=cut.edge<0?cut.lo:cut.hi
    }else if(release)release.edge=0
    else break
  }
}

export function recruit(s,h){
  const {request,error,u,goal}=s
  const rise=-Math.expm1(-h/riseTime),fall=-Math.expm1(-h/releaseTime)
  error.set(request)
  for(const {hip,sagittal:list,simple} of s.legs){
    // One opposing pair on each remaining axis. Start both at the
    // unavoidable level left by the previous contraction.
    for(const r of simple){
      const {m}=r
      r.lo=m.activity*(1-fall)
      r.a=m.arm*s.gains[m.index]
      error[m.i]-=r.lo*r.a
    }
    for(const r of simple){
      const {m,a,lo}=r
      const hi=m.activity+rise*(1-m.activity)
      const x=clamp((error[m.i]+lo*a)*a/(a*a+effort),lo,hi)
      error[m.i]-=(x-lo)*a
      goal[m.index]=x
    }
    for(const r of list){
      const {m}=r
      r.lo=m.activity*(1-fall)
      r.hi=m.activity+rise*(1-m.activity)
      r.x=clamp(m.activity,r.lo,r.hi);r.edge=0
      r.a=m.i===hip?m.arm*s.gains[m.index]:0
      r.b=(m.i===hip+1?m.arm:m.knee)*s.gains[m.index]
      r.c=m.i===hip+2?m.arm*s.gains[m.index]:0
    }
    sagittal(list,hip,request)
    for(const {m,a,b,c,x} of list){
      goal[m.index]=x
      error[hip]-=a*x;error[hip+1]-=b*x;error[hip+2]-=c*x
    }
  }
  for(const {activity,index} of s.b.muscles){
    const d=goal[index]-activity
    u[index]=clamp(activity+d/(d>0?rise:fall),0,1)
  }
}
