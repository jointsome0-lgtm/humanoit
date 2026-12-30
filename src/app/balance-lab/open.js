import {hasPackageFile} from '../../platform/pack-reader.js'

export const openBalance=import.meta.env.DEV&&import.meta.env.VITE_HUMANOIT_BALANCE==='1'?launch:null

// The editor's existing task transaction parks a playing timeline in place,
// including its direction, without calling seek, pause or apply. A private
// document keeps all Studio/graphics caches separate from the editor.
function launch(ctx){
  const {body,model,s}=ctx
  if(!model?.rest)throw Error('Open a fitted character first.')
  return new Promise((resolve,reject)=>{
    const modal=document.createElement('dialog'),frame=document.createElement('iframe')
    modal.setAttribute('aria-label','Balance lab')
    modal.className='balance-dialog'
    modal.style.cssText='border:0;padding:0;margin:0;inset:0;max-width:none;max-height:none;width:100vw;height:100dvh;background:#0b151e;overflow:hidden'
    frame.title='Balance · Before and after'
    frame.style.cssText='display:block;border:none;width:100%;height:100%;background:#0b151e'
    let closed=false,release
    function close(error){
      if(closed)return
      closed=true
      try{release?.()}finally{
        frame.onload=null
        modal.close()
        modal.remove()
        if(error)reject(error)
        else resolve()
      }
    }
    modal.oncancel=e=>{e.preventDefault();close()}
    modal.onclose=()=>close()
    frame.onload=async()=>{
      if(closed)return
      try{
        const {look,detail,digits,correctives,custom}=s
        const {startBalanceLab}=await frame.contentWindow.balanceLabModule
        if(closed)return
        const inventory=['studio/epic.ao','studio/epic.skin','epic/form-v1.bin','posing/skin-v1.bin']
          .map(name=>'Runtime/'+name).filter(hasPackageFile)
        const settings=structuredClone({look,detail,digits,correctives,custom})
        release=startBalanceLab({body,model,inventory,settings},()=>close())
      }catch(cause){
        close(new Error('Cannot open the local balance lab.',{cause}))
      }
    }
    frame.src='/balance-studio.html'
    modal.append(frame)
    document.body.append(modal)
    try{modal.showModal()}catch(e){close(e)}
  })
}
