import {preview} from './part-view.js'
const root=document.getElementById('workshop')
root.innerHTML=`
<section class="builder">
    <div class="line"><h1>Part design</h1><button id="resetPart">Reset</button></div>
    <label class="stack">Template<select id="template"></select></label>
    <p id="note"></p>
    <div class="line measure"><div class="cap">Dimensions</div><small>mm unless marked</small></div>
    <form id="parameters"></form>
    <div class="actions">
      <button id="openDesign">Load design</button><input id="designFile" type="file" accept=".json" hidden>
      <button id="saveDesign" disabled>Save design ↓</button>
    </div>
    <p id="fileStatus" role="status"></p>
  </section>
  <section class="previewPane">
    <div class="line toolbar"><h1 id="partName">STL preview</h1>
      <div class="tools"><button id="iso">Isometric</button><button id="top">Top</button><button id="side">Front</button><button id="bed">Full bed</button></div>
    </div>
    <div id="viewport">
      <canvas id="scene" aria-label="3D part preview"></canvas>
      <div class="tag" id="viewLabel">Preview</div>
      <div class="hint" id="hint">Drag to orbit · scroll to zoom</div>
    </div>
    <div class="specs">
      <section class="panel"><div class="cap">Size · X × Y × Z</div><b id="size">—</b></section>
      <section class="panel"><div class="cap">Solid volume</div><b id="volume">—</b></section>
      <section class="panel"><div class="cap">Triangles</div><b id="faces">—</b></section>
      <section class="panel"><div class="cap">A1 envelope</div><b id="fit">—</b></section>
    </div>
    <section class="panel line export"><div><h2 id="status" role="status">Preparing model…</h2>
      <p id="advice">Bambu Lab A1 · 256 × 256 × 256 mm · 0.4 mm nozzle</p></div>
      <button id="stl" disabled>Download STL ↓</button></section>
    <p class="footnote">Open in Bambu Studio at 100% scale in millimetres. Check the first layer, clearances and sliced preview. Example dimensions are for test fitting. Structural strength and flight suitability are unverified.</p>
  </section>
`
const $=id=>root.querySelector('#'+id)
const viewer=preview($('scene'),$('viewLabel'))
let catalog,model,revision=0,timer,request
const part=()=>$('template').value
const dims=()=>Object.fromEntries(Object.keys(catalog[part()].fields).map(k=>[k,$('dim_'+k).valueAsNumber]))
const mm=v=>Number(v.toFixed(2))
function status(text,warn=false){
  $('status').textContent=text
  $('status').className=warn?'warn':'ok'
}
function download(blob,name){
  const link=document.createElement('a')
  link.download=name
  link.href=URL.createObjectURL(blob)
  link.click()
  setTimeout(()=>URL.revokeObjectURL(link.href),2000)
}
function update(delay=210){
  const id=++revision
  model=null
  $('fileStatus').textContent=''
  $('saveDesign').disabled=$('stl').disabled=true
  $('scene').style.visibility='hidden'
  $('viewLabel').textContent='Checking geometry…'
  for(const key of ['size','faces','fit','volume'])$(key).textContent='—'
  $('advice').textContent='Bambu Lab A1 · 256 × 256 × 256 mm · 0.4 mm nozzle'
  status('Checking dimensions…')
  request?.abort()
  clearTimeout(timer)
  timer=setTimeout(async()=>{
    try{
      const data={part:part(),dimensions:dims()}
      for(const [k,v] of Object.entries(data.dimensions)){
        const f=catalog[data.part].fields[k]
        if(!Number.isFinite(v)||v<f.min||v>f.max)throw Error(f.label+' must be '+f.min+'–'+f.max+' '+f.unit)
      }
      request=new AbortController()
      const res=await fetch('/api/parts/stl',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data),signal:request.signal})
      if(!res.ok)throw Error((await res.json()).error||'Could not generate this part')
      const buffer=await res.arrayBuffer()
      if(id!==revision)return
      const info=JSON.parse(res.headers.get('X-Print-Info'))
      viewer.load(buffer,info)
      $('scene').style.visibility='visible'
      $('size').textContent=info.size_mm.map(mm).join(' × ')+' mm'
      $('volume').textContent=info.volume_cm3.toFixed(2)+' cm³'
      $('faces').textContent=info.triangles.toLocaleString()
      $('fit').textContent=info.near_edge?'Near edge':'Fits'
      $('fit').className=info.near_edge?'warn':'ok'
      status('Watertight mesh · 1 solid')
      if(info.near_edge)$('advice').textContent='Less than 5 mm of centred edge clearance. Check brim and excluded areas in Bambu Studio.'
      model={data,buffer}
      $('saveDesign').disabled=$('stl').disabled=false
    }catch(error){
      if(id!==revision)return
      $('viewLabel').textContent='Preview unavailable'
      status(error.message,true)
    }
  },delay)
}
function display(name,dimensions={}){
  const template=catalog[name]
  $('template').value=name
  $('partName').textContent=template.name
  $('note').textContent=template.note
  $('parameters').innerHTML=Object.entries(template.fields).map(([k,f])=>
    `<label class="field">${f.label}${f.unit==='%'?' · %':''}<input type="number" id="dim_${k}" min="${f.min}" max="${f.max}" step="${f.unit==='count'?1:'any'}" required></label>`
  ).join('')
  for(const [key,f] of Object.entries(template.fields))$('dim_'+key).value=dimensions[key]??f.default
  update(0)
}
$('parameters').oninput=()=>update()
$('parameters').onsubmit=e=>e.preventDefault()
$('template').onchange=()=>display(part())
$('resetPart').onclick=()=>display(part())
for(const key of ['iso','top','side','bed'])$(key).onclick=()=>viewer.setView(key)
$('stl').onclick=()=>{
  if(model)download(new Blob([model.buffer],{type:'model/stl'}),'pyuav-'+model.data.part+'.stl')
}
$('saveDesign').onclick=()=>{
  if(model)download(new Blob([JSON.stringify({format:'pyUAV.part.v1',...model.data},null,2)],{type:'application/json'}),'pyuav-'+model.data.part+'.json')
}
$('openDesign').onclick=()=>$('designFile').click()
$('designFile').onchange=async e=>{
  try{
    const d=JSON.parse((await e.target.files[0].text()).replace(/^\uFEFF/,''))
    if(d.format!=='pyUAV.part.v1'||typeof d.part!=='string'||!Object.hasOwn(catalog,d.part))throw Error('Choose a saved pyUAV part design')
    const fields=catalog[d.part].fields
    if(!d.dimensions||Object.keys(d.dimensions).length!==Object.keys(fields).length||
        !Object.keys(fields).every(k=>Number.isFinite(d.dimensions[k])))throw Error('Invalid design dimensions')
    display(d.part,d.dimensions)
  }catch(err){$('fileStatus').textContent=err.message}
  e.target.value=''
}
try{
  catalog=(await (await fetch('/api/parts')).json()).catalog
  for(const [key,entry] of Object.entries(catalog))$('template').add(new Option(entry.name,key))
  display('mount')
}catch(e){status(e.message,true)}
