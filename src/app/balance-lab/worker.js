import {record} from '../../dynamics/balance/simulate.js'

self.onmessage=({data:request})=>{
  try{
    const results=[]
    for(const version of ['before','after']){
      const take=record(request,version,p=>self.postMessage({progress:(results.length+p)/2}))
      results.push(take)
    }
    self.postMessage({results},results.flatMap(t=>[t.data.buffer,t.probe.buffer]))
  }catch{
    self.postMessage({error:true})
  }
}
