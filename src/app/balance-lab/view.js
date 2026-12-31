import {Vector2,Vector3,LatheGeometry,MeshBasicMaterial,PlaneGeometry,ShaderMaterial,DoubleSide,Mesh} from 'three'
import {createStage} from '../../studio/stage.js'
import {qualitySet} from '../../studio/quality.js'
import {fillPipelines,setPipelineValues} from '../../studio/preview-pipelines.js'
import {previewLayers} from '../../studio/base-layer.js'
import {underLayer} from '../../clothing/definitions.js'
import {setPackageInventory} from '../../platform/pack-reader.js'
import {balancePose} from './balance-pose.js'
import {inspector} from './inspect.js'
import {poseAt} from '../../dynamics/balance/record.js'

const deg=Math.PI/180
// An annotation on the actual link at the last applied interval. The shaft
// length varies with the mean force, not with the actor's displacement.
function marker(){
  const geom=new LatheGeometry([[0,0],[.009,0],[.009,.69],[.039,.69],[0,1]].map(p=>new Vector2(...p)),20)
  const mat=new MeshBasicMaterial({color:0xffc157,toneMapped:false,side:DoubleSide})
  const mesh=new Mesh(geom,mat),up=new Vector3(0,1,0),v=new Vector3()
  mesh.visible=false
  return {mesh,set(hit){
    mesh.visible=!!hit
    if(!hit)return
    v.fromArray(hit.axis)
    const len=.16+.28*Math.min(hit.meanN/400,1.5)
    mesh.scale.y=len
    mesh.quaternion.setFromUnitVectors(up,v)
    mesh.position.fromArray(hit.location).addScaledVector(v,-len-.13)
  },dispose(){mesh.removeFromParent();geom.dispose();mat.dispose()}}
}
// A single transparent overlay, with coverage in pixel space. Very thin
// extruded boxes flash on and off at grazing angles and obscure landings.
function makeDeck(){
  const mat=new ShaderMaterial({
    transparent:true,depthWrite:false,side:DoubleSide,
    vertexShader:`
      varying vec2 cell;
      void main(){
        cell=vec2(position.x,-position.y);
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);
      }`,
    fragmentShader:`
      varying vec2 cell;
      float strokes(vec2 p,vec2 pix,float thickness){
        vec2 s=1.0-smoothstep(vec2(0.0),pix,abs(p));
        s*=min(vec2(1.0),thickness/pix);
        return max(s.x,s.y);
      }
      void main(){
        vec2 d=max(fwidth(cell),vec2(.0001));
        vec2 grid=mod(cell+.1,.2)-.1;
        float lines=strokes(grid,d,.0035);
        vec2 box=abs(cell-vec2(0.,.065))-.215;
        float edge=1.-smoothstep(.002,.002+max(d.x,d.y)*.55,max(box.x,box.y));
        float rim=strokes(box,d,.012)*edge;
        float fade=1.-smoothstep(.36,1.55,length(cell));
        vec3 color=mix(vec3(.59,.72,.83),vec3(.20,.9,.74),min(1.,rim*4.));
        gl_FragColor=vec4(color,(.24*lines+.84*rim+.035*edge)*fade);
      }`
  })
  const deck=new Mesh(new PlaneGeometry(3.4,3.4),mat)
  deck.rotation.x=-Math.PI/2
  deck.position.y=.0004
  deck.renderOrder=-1
  return {deck,dispose(){
    deck.removeFromParent()
    deck.geometry.dispose()
    mat.dispose()
  }}
}

function deckLook(state){
  const look=underLayer({...state.look,shade:'studio',renderStyle:'realistic',
    light:'daylight',floor:true,showHair:false,clothing:true,
    quality:{...qualitySet('High'),studio:true},backdrop:'#202831',
    lightAngle:-23,keyElevation:32,keyPower:110,keyShadow:96,ambientPower:68,
    fillPower:68,edgePower:75,exposure:-.16},[])
  const real=fillPipelines.find(p=>p.id==='realistic')
  setPipelineValues(look,real,{...real.preset.settings,portrait:false,reflections:116,
    microrelief:76,contactDetail:88,diffusion:40,matteFloor:true})
  previewLayers({color:'#375575',opacity:100},'#213752')
  return look
}


// A private Studio scene in this document. No imported poses, render cache,
// or preview tint can escape back to the editor when the frame is removed.
export async function createView(host,{body,model,settings,inventory}){
  setPackageInventory(inventory)
  const actor=balancePose(body,model,settings)
  const look=deckLook(settings)
  const grid=makeDeck(),push=marker()
  let stage,lens,observer,disposed=false
  function dispose(){
    if(disposed)return
    disposed=true
    observer?.disconnect()
    lens?.dispose()
    grid.dispose();push.dispose()
    if(stage){
      stage.dispose()
      stage.renderer.forceContextLoss()
    }
  }
  try{
    stage=await createStage(host,body)
    lens=inspector(stage,document.getElementById('layer'))
    const {renderer,orbit}=stage,canvas=renderer.domElement
    canvas.style.display='block'
    canvas.style.background='radial-gradient(ellipse farthest-corner at 47% 42%,#344958,#172631 68%,#111c25)'
    canvas.setAttribute('aria-label','Character on a moving platform. Drag to rotate.')
    stage.floor.surface.uniforms.guides.value=0
    stage.setProjection(true)
    stage.setLens(77)
    stage.scene.add(grid.deck,push.mesh)
    stage.setPreview(()=>{if(!disposed)stage.render({studioOnly:true})})
    let manual=false,angle=25,feet=false,takes
    orbit.addEventListener('start',()=>{manual=true})
    function fitCamera(){
      if(!takes||manual||disposed)return
      // One fixed camera encompasses BOTH paths, including a runaway step.
      // Do not recenter on a particular policy or chase a falling subject.
      const [a,b]=takes.map(t=>t.bounds)
      const x0=Math.min(a.minX,b.minX),x1=Math.max(a.maxX,b.maxX)
      const z0=Math.min(a.minZ,b.minZ),z1=Math.max(a.maxZ,b.maxZ)
      const cam=stage.camera,c=Math.cos(angle*deg),s=Math.sin(angle*deg)
      const dir=new Vector3(-c,.119,s).normalize()
      const height=Math.max(a.height,b.height)+.15
      const h=feet ? .96 : Math.max(2.23,height*1.32)
      const width=(x1-x0)*s+(z1-z0)*c+.52
      const span=Math.max(h,width/cam.aspect)
      const distance=span/(2*Math.tan(cam.fov*deg/2))
      orbit.target.set((x0+x1)/2,feet ? .35 : height*.49,(z0+z1)/2)
      cam.position.copy(orbit.target).addScaledVector(dir,distance)
      cam.up.set(0,1,0)
      cam.lookAt(orbit.target)
      orbit.update()
      stage.render()
    }
    function camera(degrees=25,zoom=false){
      angle=degrees;feet=zoom;manual=false
      fitCamera()
    }
    observer=new ResizeObserver(fitCamera)
    observer.observe(host)
    function draw(take,k){
      const pose=poseAt(take,k)
      if(!pose||disposed)return false
      const posed=actor(pose)
      grid.deck.position.z=pose.floor
      push.set(pose.impact)
      lens.set(take,k)
      stage.update({...model,...posed},look)
      return true
    }
    return {draw,dispose,camera,setLayer:lens.setLayer,prepare(pair){takes=pair;fitCamera()}}
  }catch(e){dispose();throw e}
}
