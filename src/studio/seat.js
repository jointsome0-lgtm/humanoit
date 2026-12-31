import {Mesh,Group,MeshStandardMaterial} from 'three'
import {cushion as C} from '../dynamics/seat-contact.js'
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js'

// Studio prop. The front edge leaves room to tuck the heels back.
export function studioSeat(body){
  const group=new Group()
  group.name='Studio sofa'
  group.visible=false
  group.rotation.y=C.yaw
  const hip=body.jointNames.indexOf('thigh_l')*3
  function part(w,h,d,r,color,x,y,z){
    const mesh=new Mesh(new RoundedBoxGeometry(w,h,d,4,r),new MeshStandardMaterial({color,roughness:.87}))
    mesh.castShadow=mesh.receiveShadow=true
    mesh.position.set(x,y,z)
    group.add(mesh)
  }
  part(1.46,.21,.51,.042,0x565665,0,.218,-.106)
  part(1.35,.064,.46,.018,0x2d2d36,0,.093,-.101)
  for(const sign of [-1,1]){
    part(C.w,C.h,C.d,C.r,0x7d7c89,C.x*sign,C.y,C.z)
    part(.734,.46,.156,.055,0x747481,.366*sign,.568,-.32)
    part(.12,.45,.58,.045,0x6d6c79,.78*sign,.369,-.109)
    for(const z of [-.30,.08])part(.065,.09,.064,.012,0x34313a,sign*.68,.045,z)
  }
  return {group,update(m){
    group.visible=!!m.seated
    if(!group.visible)return
    group.scale.setScalar(m.joints[hip+1]/C.hip)
    group.position.set(0,0,m.joints[hip+2])
  },dispose(){for(const mesh of group.children){mesh.geometry.dispose();mesh.material.dispose()}}}
}
