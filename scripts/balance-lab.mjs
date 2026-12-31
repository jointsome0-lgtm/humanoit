// Local-only research host. Do not enable Companion, AI, export, sync,
// package installation, or access to a library of saved characters.
import {createServer,loadEnv} from 'vite'
import {fileURLToPath} from 'node:url'
import {join} from 'node:path'
import {realpathSync} from 'node:fs'
const root=fileURLToPath(new URL('../',import.meta.url))
process.umask(0o077)
process.chdir(root)
const port=Number(process.argv[2]||5874)
if(!Number.isInteger(port)||port<1024||port>65535)throw Error('Invalid port')
const host='127.0.0.1',authority=host+':'+port
const cacheDir=join(root,'node_modules','.vite-balance-'+port)
// Follow the current local preview's path selection. An explicit native
// runtime is also supported for development checkouts.
const preview=process.env.HUMANOIT_HOME||loadEnv('web',root,'HUMANOIT_PREVIEW_HOME').HUMANOIT_PREVIEW_HOME
const isolated=!!preview&&!process.env.HUMANOIT_EPIC_ROOT
if(isolated)process.env.HUMANOIT_HOME=preview
else if(!process.env.HUMANOIT_EPIC_ROOT){
  console.error('No local model configured. Run npm run setup:local, then start the balance lab again.')
  process.exit(1)
}
const {default:config}=await import('../vite.config.js')
const mode=isolated?'petite':'development'
const cfg=await config({command:'serve',mode})
const onlyLocal={
  name:'balance-local',enforce:'pre',
  configureServer(server){
    server.middlewares.use((req,res,next)=>{
      const {host,origin}=req.headers
      if(host!==authority||origin&&origin!=='http://'+authority||
         !['GET','HEAD'].includes(req.method)){
        res.writeHead(403);res.end();return
      }
      if(req.url==='/'){
        res.writeHead(302,{Location:'/editor.html?preset=asian&tab=Dynamics&tool=Load'})
        res.end();return
      }
      res.setHeader('Cross-Origin-Resource-Policy','same-origin')
      res.setHeader('X-Frame-Options','SAMEORIGIN')
      next()
    })
  }
}
const sources=isolated?['local-model-only']:['humanoit-private-character-data','humanoit-packages']
cfg.plugins=[onlyLocal,...cfg.plugins.filter(p=>p.name==='dynamic-version'||sources.includes(p.name))]
cfg.define['import.meta.env.VITE_HUMANOIT_BALANCE']=JSON.stringify('1')
cfg.define.__HUMANOIT_DEV_MCP__='null'
// This checkout may share dependencies through a symlink. Expose fonts only.
const fonts=realpathSync(join(root,'node_modules/@fontsource'))
cfg.server={...cfg.server,host,port,strictPort:true,cors:false,open:false,
  fs:{...cfg.server.fs,allow:[root,fonts,cacheDir]}}
const server=await createServer({...cfg,mode,root,configFile:false,envFile:false,cacheDir})
await server.listen()
console.log('Balance lab: http://'+authority+'/  ·  Dynamics → Load → Balance lab')
