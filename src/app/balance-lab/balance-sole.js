// Pose-space fit only. The controller rolls about an ideal heel point;
// the fitted, rounded pad is not necessarily tangent to that point.
// Never translate a bone, alter the pressure calculation or close a
// missing step. Preserve the planned clearance as the foot approaches.
function fade(t){
  const u=Math.max(0,Math.min(1,t))
  return 1-u*u*(3-2*u)
}

export function bindSoles(rest){
  const sides=[[],[]]
  for(let k=1;k<rest.length;k+=3){
    if(rest[k]<.12)sides[rest[k-1]<0?1:0].push(k)
  }
  return function finish(positions,feet){
    for(let i=0;i<2;i++){
      const {pitch,lift}=feet[i],sole=sides[i]
      let offset=0,low=Infinity
      if(pitch<0&&lift<.015){
        for(const k of sole)low=Math.min(low,positions[k])
        const gap=low-lift
        // Millimetre-scale fit, fading out for residuals above 5 mm.
        if(gap>0&&gap<.008)offset=gap*fade((gap-.005)/.003)*fade(lift/.015)
      }
      for(const k of sole){
        const y=positions[k]
        if(y<0)positions[k]=0
        else if(offset&&y<low+.032)positions[k]=Math.max(lift,y-offset*fade((y-low)/.032))
      }
    }
  }
}
