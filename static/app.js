import {configureMap,setupMission,readMission,showMap,updateMap,closeMap,resizeMap,camera} from './map.js'
import {drawFusion,readSensors,setupSensors,feedbackName} from './fusion.js'
import {chart,track,horizon} from './plots.js'
import {tuner,wireTuner,drawTuning,targets,setupFlightTargets} from './tuning.js'
import {pidMode,setupPID,readPID,setPID,pidTable} from './pid.js'
const $ = id=>document.getElementById(id)
const deg = 180/Math.PI
const fmt = (v,k=3)=>Math.abs(v)<1e-12?'0':(Math.abs(v)<.001?v.toExponential(2):+v.toFixed(k))
const badge = pass=>'<span class="pill '+(pass?'ok':'warn')+'">'+(pass?'Pass':'Review')+'</span>'
const heading = (name,info)=>'<div class="line"><h1>'+name+'</h1><span class="sub">'+info+'</span></div>'
const panel = (title,body)=>'<section class="panel"><h2>'+title+'</h2>'+body+'</section>'
const card = (title,value,unit='')=>'<div class="panel"><div class="cap">'+title+'</div><div class="stat">'+value+' <small>'+unit+'</small></div></div>'
const table = (labels,rows)=>'<div class="scroll"><table><thead><tr>'+labels.map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'+rows.map(r=>'<tr>'+r.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>'
let config,result,active='Replay',index=0,frame=0,series={},runNo=0
let matrixKey='full',matrixLetter='A',nodeIndex=0,runTitle=''
const labels = {
  speed:'Airspeed · m/s',altitude:'Altitude · m',climb:'Climb rate · m/s',radius:'Turn radius · m',
  speed_step:'Δ airspeed · m/s',height_step:'Δ altitude · m',heading_step:'Δ heading · °',
  speed_rate:'Airspeed · m/s²',height_rate:'Altitude · m/s',heading_rate:'Heading · °/s',waypoint_rate:'Bearing · °/s',
  lqg_noise:'Measurement noise ×',hinf_margin:'H∞ margin ×',
  event:'Start event · s',duration:'Duration · s',wind_n:'North · m/s',wind_e:'East · m/s',wind_d:'Down · m/s',
  gust_duration:'Gust length · s',elevator_pulse:'Elevator pulse · °',effort:'Control cost',trials:'Optuna trial cap',
  mass:'Mass · kg',gravity:'Gravity · m/s²',rho:'Air density · kg/m³',b:'Span · m',c:'Chord · m',
  S_wing:'Wing area · m²',S_prop:'Prop area · m²',k_motor:'Motor constant',surface_deg:'Max deflection · °'
}
const controllers = {scheduled:'Scheduled LQR',optimized:'Optimized LQR',pid:'Manual PID',optimized_pid:'Optimized PID',lqg:'LQG',hinf:'Robust H∞',open:'Open loop'}
const groups = [
  ['Initial trim','speed altitude climb radius'],
  ['Flight commands','mode lqg_noise hinf_margin speed_step height_step heading_step event duration'],
  ['Setpoint rates · 0 = unlimited','speed_rate height_rate heading_rate waypoint_rate'],
  ['Disturbances','wind_n wind_e wind_d gust_duration elevator_pulse'],
  ['Design settings','effort trials']
]
function field(k,v){
  let el
  if(k==='mode'||k==='thrust_scale'){
    const options=k==='mode'?Object.entries(controllers):[[.5,'Simulink ×0.5'],[1,'MATLAB ×1']]
    el='<select id="'+k+'">'+options.map(([value,name])=>'<option value="'+value+'" '+(v==value?'selected':'')+'>'+name+'</option>').join('')+'</select>'
  }else el='<input id="'+k+'" type="number" step="any" required value="'+v+'">'
  return '<label class="field">'+(labels[k]||({mode:'Control',thrust_scale:'Thrust law'})[k]||k)+el+'</label>'
}
function build(target,sets,values){
  $(target).innerHTML=sets.map(([title,keys],i)=>'<details '+(i<2?'open':'')+'><summary>'+title+'</summary>'+
    keys.split(' ').map(k=>field(k,values[k])).join('')+'</details>').join('')
}
function setupAir(v){
  build('props',[['Physical properties','mass gravity rho Jx Jy Jz Jxz S_wing b c'],
    ['Propulsion and limits','thrust_scale S_prop C_prop k_motor surface_deg'],
    ...['L','D','m','Y','l','n'].map((ax,i)=>[['Lift','Drag','Pitch moment','Side force','Roll moment','Yaw moment'][i],
      Object.keys(config.aircraft).filter(k=>k.startsWith('C_'+ax+'_')).join(' ')])],v)
}
function mode(){
  const selected=$('mode').value
  $('flightTargets').hidden=!['optimized','optimized_pid'].includes(selected)
  $('pidControls').hidden=!pidMode(selected)
  $('effort').closest('label').hidden=pidMode(selected)
  $('lqg_noise').closest('label').hidden=selected!=='lqg'
  $('hinf_margin').closest('label').hidden=selected!=='hinf'
  $('advancedNote').hidden=!['lqg','hinf'].includes(selected)
  $('advancedNote').textContent=selected==='lqg'?'0.1–10 × assumed measurement noise. Higher values trust model predictions more.':'1.05–5 × the local wind attenuation threshold. Lower values demand stronger rejection.'
  $('pidNote').textContent=selected==='optimized_pid'?'Starting gains. A zero term stays off during optimization.':'Run scenario uses these gains directly.'
  for(const k of ['speed_step','height_step','heading_step']){
    $(k).disabled=$('mode').value==='open'
    if($(k).disabled) $(k).value=0
  }
}
let planning=false, routing=false, savedCamera=null
function setupScenario(v,mission=null,savedTargets=null,pid=null){
  setupMission(mission)
  routing=!!mission
  planning=false
  build('settings',groups,v)
  setupPID(config.pid,pid)
  setupFlightTargets(savedTargets)
  $('hinf_margin').closest('label').insertAdjacentHTML('afterend','<p id="advancedNote"></p>')
  $('speed_rate').closest('details').open=true
  if(routing){
    $('mode').querySelector('[value="open"]').remove()
    for(const k of ['climb','radius','speed_step','heading_step','height_step','speed_rate','heading_rate','height_rate'])$(k).closest('label').hidden=true
  }else $('waypoint_rate').closest('label').hidden=true
  for(const key of ['speed_rate','height_rate','heading_rate','waypoint_rate']){
    $(key).min=0
    $(key).max=10000
  }
  $('mode').onchange=mode
  mode()
}
function values(defaults){
  return Object.fromEntries(Object.keys(defaults).map(k=>{
    const f=$(k)
    if(!f.value.trim()||!f.checkValidity()) throw Error('Check '+(labels[k]||k))
    return [k,k==='mode'?f.value:Number(f.value)]
  }))
}
function message(text,warn=false){
  $('message').textContent=text
  $('message').className=warn?'warn':''
}
function edited(){
  message('Settings changed · run to apply',true)
}
function stop(){
  cancelAnimationFrame(frame)
  frame=0
  if($('play')) $('play').textContent='▶'
}
// The design workspace survives replay. Never read unsaved sidebar edits into a point test.
let bench=null, seconds=2, pulse=0, checks={}, origin=''
let tuning=null
function asBench(r){
  const settings=r.scenario||r
  const p=r.trim
  if(!p||!r.aircraft)throw Error('Choose a point file or exported run JSON')
  const nodes=r.nodes||[]
  const legacy=!r.format&&nodes.length&&nodes.every(n=>!n.x)
  return {format:r.format||'pyUAV.point.v1',aircraft:r.aircraft,...(r.pid?{pid:r.pid}:{}),...(r.advanced?{advanced:r.advanced}:{}),
    trim:{...p,speed:p.speed??settings.speed,climb:p.climb??settings.climb,radius:p.radius??settings.radius},
    sensors:r.sensors||{...config.sensors,feedback:'ideal'},nodes:legacy?[]:nodes,effort:settings.effort,trials:settings.trials}
}
function selectBench(data,source){
  bench=asBench(data)
  tuning=data.tuning||null
  setupSensors(bench.sensors)
  origin=source
  checks={}
  nodeIndex=Math.max(0,bench.nodes.findIndex(n=>n.speed===bench.trim.speed))
}
function selectedPoint(){
  return bench.nodes[nodeIndex]||bench.trim
}
function selectedRecord(){
  const {gain,pole,...trim}=selectedPoint()
  return {...bench,trim,sensors:readSensors()}
}
function acceptResult(data,title){
  planning=false
  result=data
  runNo++
  runTitle=title
  $('save').disabled=false
  series=Object.fromEntries(data.columns.map((k,j)=>[k,data.samples.map(r=>r[j])]))
  series.height=series.pd.map(v=>-v)
  index=data.samples.length-1
  const issues=data.tests.filter(r=>r[1]>r[2]).length
  message('Run '+runNo+' complete · '+(issues?issues+' checks to review':'all checks passed'),!!issues)
}
function busy(state){
  $('run').disabled=$('load').disabled=$('solve').disabled=state
  $('forms').inert=$('content').inert=$('views').inert=state
}
function download(body,name,type){
  const link=document.createElement('a')
  link.download=name
  link.href=URL.createObjectURL(new Blob([body],{type}))
  link.click()
  setTimeout(()=>URL.revokeObjectURL(link.href),1000)
}
async function pointAction(action,mode,file){
  stop()
  busy(true)
  try{
    let payload,legacy=false
    if(action==='trim'){
      const {speed,altitude,climb,radius,effort,trials}=values({speed:0,altitude:0,climb:0,radius:0,effort:0,trials:0})
      payload={aircraft:values(config.aircraft),sensors:readSensors(),condition:{speed,altitude,climb,radius},effort,trials}
      if(pidMode($('mode').value))payload.pid=readPID()
      if(['lqg','hinf'].includes($('mode').value)){
        const key=$('mode').value==='lqg'?'lqg_noise':'hinf_margin'
        payload.advanced={mode:$('mode').value,scale:$(key).valueAsNumber}
      }
    }else if(action==='load'){
      const raw=JSON.parse((await file.text()).replace(/^\uFEFF/,''))
      payload=asBench(raw)
      legacy=raw.nodes?.length&&!payload.nodes.length
    }else{
      payload=selectedRecord()
      if(action==='tune')payload.targets=targets()
      if(action==='simulate'&&mode==='commands'){
        if(routing)throw Error('Choose a flight command preset to run this point')
        payload.scenario=values(config.presets[0].settings)
      }else if(action==='simulate'){
        if(!readTestSettings())return
        Object.assign(payload,{mode,duration:seconds,pulse})
        if(mode==='open')payload.nodes=[]
      }
      if(action==='design')payload.nodes=[]
    }
    message(({trim:'Solving trim…',design:'Designing gains…',tune:bench?.advanced?'Comparing nonlinear responses…':'Optimizing gains and checking nonlinear responses…',load:'Checking point…',simulate:'Simulating point…'})[action])
    const res=await fetch('/api/point/'+action,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)})
    if(res.status===413)throw Error('Point file exceeds the supported schedule size')
    const data=await res.json()
    if(!res.ok)throw Error(data.error||'Point request failed')
    if(action==='simulate'&&mode==='commands'){
      acceptResult(data,'Active gains · '+fmt(data.trim.speed)+' m/s')
      active='Replay'
    }else if(action==='simulate'){
      const name=mode==='open'?'Open loop':'Closed loop'
      acceptResult(data,name+' · '+fmt(data.trim.speed)+' m/s · '+seconds+' s')
      checks[mode]=pointMetrics()
      active='Replay'
    }else{
      const previous=checks.open
      selectBench(data,({trim:'Solved trim',design:'Designed schedule',tune:data.advanced?'Comparison complete':'Tuning complete',load:'Loaded file'})[action])
      const designed=action==='design'||action==='tune'
      if(designed&&previous)checks.open=previous
      active=designed?'Gain schedule':'Trim'
      message(legacy?'Older run loaded · design gains to enable feedback':origin+' · ready to test',!!legacy)
    }
    render()
    $('views').scrollIntoView({block:'nearest'})
  }catch(e){message(e.message,true)}
  finally{busy(false)}
}
function readTestSettings(){
  const d=$('pointDuration'),p=$('pointPulse')
  if(!d.reportValidity()||!p.reportValidity())return false
  if(seconds!==+d.value||pulse!==+p.value)checks={}
  seconds=+d.value;pulse=+p.value
  return true
}
function pointMetrics(){
  const peak=(key,ref,factor=1)=>Math.max(...series[key].map((x,i)=>Math.abs(x-series[ref][i])*factor))
  const deflection=Math.max(...series.elevator.map(v=>Math.abs(v-result.trim.cmd[1])*deg))
  const pitch=Math.max(...series.theta.map(v=>Math.abs(v-result.trim.x[4])*deg))
  return [peak('Va','speed_ref'),peak('height','height_ref'),peak('psi','heading_ref',deg),pitch,deflection].map(v=>fmt(v,5))
}
function comparison(){
  const rows=[]
  if(checks.open)rows.push(['Open loop',...checks.open])
  if(checks.scheduled)rows.push(['Closed loop',...checks.scheduled])
  return rows.length?panel('Peak deviations · '+seconds+' s · '+pulse+'° pulse',
    table(['Feedback','Speed · m/s','Height · m','Heading · °','Pitch · °','Elevator · °'],rows)+
    '<p>Speed, height and heading follow the reference. Pitch and elevator are relative to the loaded point. Peaks use replay samples.</p>'):''
}
function pointBar(where){
  const t=selectedPoint(),nodes=bench.nodes
  const options=nodes.map(n=>'<option>'+fmt(n.speed)+' m/s</option>').join('')
  return '<section class="panel bench"><div class="line"><div class="cap">'+origin+' · '+fmt(bench.aircraft.mass)+' kg · thrust ×'+bench.aircraft.thrust_scale+'</div>'+
    '<div class="tools"><button id="loadPoint">Load point</button><input id="pointFile" hidden type="file" accept=".json"><button id="savePoint">Save point ↓</button></div></div>'+
    '<div class="pointControls">'+(nodes.length?'<label>Design point<select id="node" aria-label="Design point">'+options+'</select></label>':'<div><small>Airspeed</small><br><b>'+fmt(t.speed)+' m/s</b></div>')+
    '<label>Duration · s<input id="pointDuration" required type="number" step="0.05" min="2" max="120" value="'+seconds+'"></label>'+
    '<label>Elevator pulse · °<input id="pointPulse" required type="number" step="any" min="-10" max="10" value="'+pulse+'"></label>'+
    '<div class="tools"><button id="openTest" class="'+(where==='trim'?'primary':'')+'">▶ Open loop</button>'+
    (nodes.length||bench.pid?'<button id="closedTest" class="'+(where==='gain'?'primary':'')+'">▶ Closed loop</button>':'<button id="designPoint" class="'+(where==='gain'?'primary':'')+'">Design schedule →</button>')+
    '</div></div><p>'+fmt(-t.x[2])+' m altitude · '+fmt(t.climb)+' m/s climb · '+(t.radius?fmt(t.radius)+' m radius':'straight flight')+(bench.pid?' · Cascaded PID':' · Control cost '+fmt(bench.effort))+'</p>'+
    '<p>Uses the stored aircraft and controls. A nonzero pulse starts at 0.5 s and lasts 0.5 s. The Sensors tab sets feedback for the next test.</p></section>'+
    '<div id="comparison">'+comparison()+'</div>'
}
function wireBench(){
  if($('node')){
    $('node').selectedIndex=nodeIndex
    $('node').onchange=e=>{nodeIndex=e.target.selectedIndex;checks={};render()}
  }
  for(const id of ['pointDuration','pointPulse'])$(id).onchange=()=>{
    if(readTestSettings())$('comparison').innerHTML=comparison()
  }
  $('openTest').onclick=()=>pointAction('simulate','open')
  if($('closedTest'))$('closedTest').onclick=()=>pointAction('simulate',bench.pid?'pid':'scheduled')
  if($('designPoint'))$('designPoint').onclick=()=>pointAction('design')
  $('loadPoint').onclick=()=>$('pointFile').click()
  $('pointFile').onchange=e=>{
    const f=e.target.files[0]
    if(f)pointAction('load',null,f)
    e.target.value=''
  }
  $('savePoint').onclick=()=>{try{download(JSON.stringify(selectedRecord(),null,2),
    'pyuav-point-'+fmt(selectedPoint().speed)+'mps.json','application/json')}catch(e){message(e.message,true)}}
}
function replayActions(){
  if(!result.point_test||!Object.keys(checks).length)return ''
  return '<div class="pointReturn"><button id="returnPoint">← Operating point</button><span>Holding '+fmt(result.trim.speed)+' m/s · '+fmt(-result.trim.x[2])+' m initial altitude · '+result.scenario.elevator_pulse+'° pulse</span></div>'
}

async function run(){
  stop()
  busy(true)
  try{
    const payload={aircraft:values(config.aircraft),sensors:readSensors(),scenario:values(config.presets[0].settings)}
    if(pidMode(payload.scenario.mode))payload.pid=readPID()
    if(!$('flightTargets').hidden)payload.targets=targets('flight-')
    if(routing)payload.mission=readMission()
    const selected=config.presets[$('preset').selectedIndex]
    const modified=selected&&Object.keys(selected.settings).some(k=>payload.scenario[k]!==selected.settings[k])
    const title=selected?(modified?'Custom scenario':selected.name):'Imported settings'
    message(payload.targets?'Optimizing gains and simulating…':'Trimming and simulating…')
    const response=await fetch('/api/run',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)})
    const data=await response.json()
    if(!response.ok) throw Error(data.error||'Run failed')
    const controller=controllers[data.scenario.mode]
    selectBench(data,controller)
    acceptResult(data,controller+' · '+(data.mission?'Waypoint navigation':title))
    if(data.tuning){
      const {after,targets:limits}=data.tuning
      const passed=Object.entries(after.metrics).filter(([k,v])=>v!==null&&v<=limits[k]).length
      message($('message').textContent+' · '+passed+'/4 targets met · See Gain schedule',passed<4||$('message').classList.contains('warn'))
    }
    if(data.mission){active='Map';index=0}
    render()
    if(data.mission){
      $('views').scrollIntoView({block:'nearest'})
      $('rate').value='5×'
      $('play').click()
    }
  }catch(e){message(e.message+(result?' · Showing previous run':''),true)}
  finally{busy(false)}
}

const traces=[
  ['Airspeed · m/s',['Va','speed_ref'],[1,1],['Actual','Command']],
  ['Altitude · m',['height','height_ref'],[1,1],['Actual','Command']],
  ['Attitude · °',['phi','theta','psi','heading_ref'],[deg,deg,deg,deg],['Roll','Pitch','Yaw','Command']],
  ['Control surfaces · °',['elevator','aileron','rudder'],[deg,deg,deg],['Elevator','Aileron','Rudder']]
]
const palette=['#51dfc5','#ffc078','#82b8ff','#d7a4ff']
function player(){
  return '<div class="play"><button id="play" aria-label="Play or pause">▶</button><input id="seek" aria-label="Replay time" type="range" min="0" max="'+(series.time.length-1)+'" step="1">'+
    '<output id="clock" class="mono"></output><select id="rate" aria-label="Replay speed"><option>1×</option><option>2×</option><option>5×</option><option>10×</option></select></div>'
}
function bindPlayer(){
  $('seek').oninput=e=>{stop();index=+e.target.value;draw()}
  $('play').onclick=()=>{
    if(frame){stop();return}
    if(index>=series.time.length-1){index=0;draw()}
    $('play').textContent='Ⅱ'
    let start=performance.now(),time=series.time[index]
    function tick(now){
      time+=Math.max(0,now-start)/1000*parseFloat($('rate').value)
      start=now
      const j=time>=series.time.at(-1)?series.time.length-1:Math.min(series.time.length-1,Math.round(time/.05))
      if(j!==index){index=j;draw()}
      if(j===series.time.length-1) stop()
      else frame=requestAnimationFrame(tick)
    }
    frame=requestAnimationFrame(tick)
  }

}
function replay(){
  $('content').innerHTML=heading('Flight replay',feedbackName(result)+' · '+runTitle+' &nbsp; / &nbsp; Run '+runNo)+replayActions()+
    player()+
    '<div class="cards" id="metrics"></div><div class="grid">'+
    panel('Plant attitude','<canvas id="horizon" class="instrument"></canvas><div class="readout" id="angles"></div>')+
    panel('Ground track','<canvas id="track" class="instrument"></canvas><div class="readout" id="location"></div>')+'</div>'+
    '<div class="charts">'+traces.map(([title,keys,factors,names],i)=>'<div class="panel"><div class="line"><h2>'+title+'</h2><div class="legend">'+names.map((n,j)=>'<span style="--swatch:'+palette[j]+'">'+n+'</span>').join('')+'</div></div><canvas class="chart" id="plot'+i+'"></canvas></div>').join('')+'</div>'
  if($('returnPoint'))$('returnPoint').onclick=()=>{
    active=result.scenario.mode==='open'?'Trim':'Gain schedule'
    render()
  }
  bindPlayer()
  traces.forEach((_,i)=>$('plot'+i).onclick=e=>{
    stop()
    index=Math.round(Math.max(0,Math.min(1,(e.offsetX-51)/(e.target.clientWidth-65)))*(series.time.length-1))
    draw()
  })
  draw()
}
function draw(){
  if(!$('seek'))return
  const get=k=>series[k][index],angle=k=>(deg*get(k)).toFixed(1)+'°'
  $('seek').value=index
  $('clock').textContent=get('time').toFixed(2)+' / '+series.time.at(-1).toFixed(1)+' s'
  if(active==='Map'){updateMap(index);return}
  $('metrics').innerHTML=card('Airspeed',get('Va').toFixed(2),'m/s')+card('Altitude',get('height').toFixed(1),'m')+
    card('Heading',((deg*get('psi')%360+360)%360).toFixed(1),'°')+card('Throttle',(100*get('throttle')).toFixed(1),'%')
  $('angles').innerHTML='<span>Roll '+angle('phi')+'</span><span>Pitch '+angle('theta')+'</span><span>α '+angle('alpha')+'</span><span>β '+angle('beta')+'</span>'
  $('location').innerHTML='<span>N '+get('pn').toFixed(1)+' m</span><span>E '+get('pe').toFixed(1)+' m</span>'
  horizon($('horizon'),get('phi'),get('theta'))
  track($('track'),series.pe,series.pn,index,get('psi'))
  traces.forEach(([,keys,factors],i)=>chart($('plot'+i),series.time,
    keys.map((k,j)=>series[k].map(v=>v*factors[j])),palette,index,result.scenario.event))
}
function trimView(){
  const t=selectedPoint(),sys=result?.models.full||{states:'pn pe pd phi theta psi u v w p q r'.split(' '),inputs:'throttle elevator aileron rudder'.split(' ')}
  $('content').innerHTML=heading('Operating point',t.history.length?'Still air · Optuna · '+t.history.length+' trials':'Still air · supplied state')+pointBar('trim')+
    '<div class="cards">'+card('Residual',t.residual.toExponential(2))+card('Incidence',(t.y[11]*deg).toFixed(3),'°')+
    card('Sideslip',(t.y[12]*deg).toFixed(3),'°')+card('Climb',(-t.dx[2]).toFixed(2),'m/s')+'</div>'+
    '<div class="grid">'+panel('State and derivative · SI',table(['State','x₀','dx/dt'],sys.states.map((k,i)=>[k,fmt(t.x[i],6),fmt(t.dx[i],6)])))+
    '<div>'+panel('Trim commands',table(['Actuator','SI','Display'],t.cmd.map((v,i)=>[sys.inputs[i],fmt(v,6),i?(v*deg).toFixed(3)+'°':(100*v).toFixed(2)+'%'])))+
    panel('Best objective · log₁₀','<canvas id="history" class="chart"></canvas><p>Trial number. The objective includes acceleration residuals and bound penalties.</p>')+'</div></div>'
  wireBench()
  if(t.history.length<2){
    $('history').parentElement.innerHTML='<p>No trial history for this operating point.</p>'
    return
  }
  let best=Infinity
  chart($('history'),t.history.map((_,i)=>i+1),[t.history.map(v=>Math.log10(Math.max(1e-15,best=Math.min(best,v))))],palette,null,null,'')
}
function matrix(labels,columns,rows){
  return table(['',...columns],rows.map((r,i)=>[labels[i],...r.map(v=>fmt(v,6))]))
}
function models(){
  const m=result.models[matrixKey],k=matrixLetter
  const names={full:'Numerical · 12 states',longitudinal:'Analytical · longitudinal',lateral:'Analytical · lateral'}
  $('content').innerHTML=heading('Linear models','Run '+runNo+' · '+fmt(result.scenario.speed)+' m/s · SI and radians')+
    '<div class="filters"><select id="model" aria-label="Model">'+Object.entries(names).map(([v,n])=>'<option value="'+v+'">'+n+'</option>').join('')+
    '</select><select id="letter" aria-label="Matrix">'+[...'ABCD'].map(x=>'<option>'+x+'</option>').join('')+'</select></div>'+
    panel('Matrix '+k+' · '+m[k].length+' × '+m[k][0].length,matrix('AB'.includes(k)?m.states:m.outputs,'AC'.includes(k)?m.states:m.inputs,m[k]))+
    panel('Open-loop poles',table(['Mode','Real · 1/s','Imaginary · rad/s','Damping ratio'],m.poles.map(([x,y],i)=>[i+1,fmt(x,5),fmt(y,5),Math.hypot(x,y)?fmt(-x/Math.hypot(x,y)):'—'])))+
    '<p>The analytical models follow Linearization/LinearizeUtilities.m. Scheduled feedback uses the numerical plant, excluding north and east positions.</p>'
  $('model').value=matrixKey;$('letter').value=k
  $('model').onchange=e=>{matrixKey=e.target.value;models()}
  $('letter').onchange=e=>{matrixLetter=e.target.value;models()}
}
function schedule(){
  const nodes=bench.nodes
  const advanced=bench.advanced
  $('content').innerHTML=heading(bench.pid?'PID design':'Gain schedule',advanced?controllers[advanced.mode]:bench.pid?'Cascaded feedback':'Airspeed interpolation · LQR')+pointBar('gain')
  const report=tuning?.speed===selectedPoint().speed?tuning:null
  if(bench.pid)$('content').innerHTML+=pidTable(bench.pid,{panel,table,fmt})
  if(advanced){
    const lqg=advanced.mode==='lqg'
    const rows=advanced.diagnostics.map(d=>[d.speed,fmt(d.control_radius,6),
      ...(lqg?[fmt(d.observer_radius,6)]:[fmt(d.gamma,5),fmt(d.peak,5),fmt(d.residual)])])
    $('content').innerHTML+=panel(lqg?'Kalman observer · noise × '+advanced.scale:'Wind attenuation · margin × '+advanced.scale,
      table(['Speed · m/s','Regulator radius',...(lqg?['Observer radius']:['γ bound','Sweep peak','Riccati residual'])],rows)+
      '<p>Discrete pole radii must be below one at each trim. '+(lqg?'The observer combines a 100 Hz model prediction with measurements from the selected feedback source.':'The bound applies to each frozen continuous model with ideal state feedback. The sweep samples the weighted wind response from DC through 1,000 rad/s.')+'</p>')
  }
  $('content').innerHTML+=tuner(report,!!(nodes.length||bench.pid)&&!routing,{table,badge,fmt},!!bench.pid,advanced)
  if(nodes.length)$('content').innerHTML+=panel('Design points',table(['Va · m/s','Throttle · %','Elevator · °','Max Re(λ) · 1/s','Trim norm'],nodes.map(n=>[n.speed,fmt(n.cmd[0]*100),fmt(n.cmd[1]*deg),fmt(n.pole,4),n.residual.toExponential(2)])))+

    panel('Feedback gain K',matrix(['throttle','elevator','aileron','rudder'],'pd phi theta psi u v w p q r'.split(' '),nodes[nodeIndex].gain))+
    '<p>Command = trim − K × state error. Measured airspeed selects the gain. Outside the table, the nearest endpoint is held. The selected node sets the initial state, controls and reference.</p>'
  wireBench()
  if(bench.pid)$('usePID').onclick=()=>{
    $('mode').value='pid'
    setPID(bench.pid)
    mode()
    document.querySelector('[data-page="scenario"]').click()
    $('mode').closest('details').open=true
    $('mode').scrollIntoView({block:'nearest'})
    message('Active gains copied to Manual PID · Run scenario to apply')
  }
  wireTuner(pointAction)
  drawTuning(report)
  for(const section of $('content').querySelectorAll(':scope > section.panel:not(.bench,.tuner)')){
    if(section.querySelector('th')?.textContent.includes('m/s'))section.querySelectorAll('tbody tr')[nodeIndex]?.classList.add('selected')
  }
}
function validation(){
  const tests=result.tests
  $('content').innerHTML=heading('Run '+runNo+' validation',badge(tests.every(r=>r[1]<=r[2])))+
    panel('Numerical and tracking checks',table(['Check','Measured','Maximum','Units','Result'],tests.map(([k,v,limit,unit])=>[k,fmt(v,6),fmt(limit,6),unit,badge(v<=limit)])))+
    panel('Scope','<p>These are internal simulation checks. Tracking uses the final ramped references. Stability is evaluated at design points only. Full Simulink trajectory and flight-test equivalence have not been established.</p><p>Trim is evaluated in still air. Replay integrates the nonlinear plant at 100 Hz with fixed-step RK4. Telemetry is sampled at 20 Hz.</p>')
}
function fusion(){
  drawFusion(result,series,index,{panel,table,card,heading,runNo,seek:i=>{index=i}})
}
function flightMap(){
  showMap(result,series,index,planning,{heading,player:player(),title:runTitle+' · Run '+runNo,camera:savedCamera,
    seek:i=>{stop();index=i;draw()}})
  savedCamera=null
  if(!planning){bindPlayer();draw()}
}
function preview(keep=false){
  stop()
  savedCamera=keep?camera():null
  planning=true
  active='Map'
  render()
  message('Route draft · fly to apply')
}
// Load once so changing analysis tabs keeps the design and camera intact.
async function designer(){
  try{
    await import('./designer.js')
  }catch(e){
    $('workshop').textContent='Unable to load the STL designer. '+e.message
  }
}
const views={'Replay':replay,'Map':flightMap,'Fusion':fusion,'Trim':trimView,'Linear models':models,'Gain schedule':schedule,'Validation':validation,'STL Designer':designer}
function render(){
  stop()
  closeMap()
  const designing=active==='STL Designer'
  $('layout').classList.toggle('designing',designing)
  document.querySelector('#layout > aside').hidden=designing
  $('content').hidden=$('load').hidden=$('save').hidden=designing
  $('workshop').hidden=$('printerTitle').hidden=!designing
  document.querySelector('header .model').innerHTML=designing?'STL Designer <span>/</span> A1':'Aerosonde <span>/</span> 6-DOF'
  document.querySelector('.live').lastChild.textContent=designing?'Local design':'Local simulation'
  $('views').innerHTML=Object.keys(views).filter(k=>result||['Trim','Gain schedule','STL Designer'].includes(k)).map(k=>'<button class="'+(k===active?'active':'')+'">'+k+'</button>').join('')
  for(const b of $('views').children){
    if(b.textContent===active)b.setAttribute('aria-current','page')
    b.onclick=()=>{
      const wasDesigning=active==='STL Designer'
      active=b.textContent
      render()
      if(wasDesigning||active==='STL Designer')$('views').scrollIntoView({block:'nearest'})
    }
  }
  views[active]()
}
$('setup').onclick=e=>{
  if(!e.target.dataset.page)return
  for(const b of $('setup').children){
    b.classList.toggle('active',b===e.target)
    $(b.dataset.page).hidden=b!==e.target
  }
  $('forms').scrollTop=0
}
$('forms').oninput=edited
function invalidateChecks(){
  checks={}
  if($('comparison'))$('comparison').innerHTML=''
}
$('sensorFields').oninput=invalidateChecks
$('resetSensors').onclick=()=>{setupSensors(config.sensors);invalidateChecks();edited()}
$('preset').onchange=e=>{
  const selected=config.presets[e.target.selectedIndex]
  setupScenario(selected.settings,selected.mission?config.mission:null)
  if(selected.mission)preview()
  else{if(active==='Map')render();edited()}
}
$('reset').onclick=()=>{setupAir(config.aircraft);edited()}
$('run').onclick=run
$('solve').onclick=()=>pointAction('trim')
$('save').onchange=e=>{
  const ext=e.target.value
  if(!ext||!result)return
  const body=ext==='csv'?[result.columns,...result.samples].map(r=>r.join(',')).join('\n'):JSON.stringify(result,null,2)
  download(body,'pyuav-run-'+runNo+'.'+ext,ext==='csv'?'text/csv':'application/json')
  e.target.value=''
}
$('load').onclick=()=>$('file').click()
$('file').onchange=async e=>{
  try{
    const raw=JSON.parse(await e.target.files[0].text())
    if(raw.format)return await pointAction('load',null,e.target.files[0])
    for(const k of ['speed_rate','height_rate','heading_rate','waypoint_rate','lqg_noise','hinf_margin']){
      if(raw.scenario&&!(k in raw.scenario))raw.scenario[k]=config.presets[0].settings[k]
    }
    for(const [key,base] of [['aircraft',config.aircraft],['scenario',config.presets[0].settings]]){
      for(const field of Object.keys(base)){
        const v=raw[key]?.[field]
        if(field==='mode'?!Object.hasOwn(controllers,v):!Number.isFinite(v))throw Error('Invalid setting '+field)
      }
    }
    if(![.5,1].includes(raw.aircraft.thrust_scale))throw Error('Choose a supported thrust law')
    const cfg=raw.sensors||{...config.sensors,feedback:'ideal'}
    for(const k of Object.keys(config.sensors)){
      if(k==='feedback'?!['ekf','complementary','ideal'].includes(cfg[k]):!Number.isFinite(cfg[k]))throw Error('Check imported sensor setting '+k)
    }
    setupScenario(raw.scenario,raw.mission,raw.tuning?.targets,raw.initial_pid||raw.pid);setupAir(raw.aircraft);setupSensors(cfg);invalidateChecks()
    if(raw.mission)preview()
    else if(active==='Map')render()
    $('preset').selectedIndex=-1
    edited()
  }catch(err){message(err.message,true)}
  e.target.value=''
}
let timer
window.onresize=()=>{clearTimeout(timer);timer=setTimeout(()=>{if(active==='Gain schedule')drawTuning(tuning);if(result){if(active==='Map')resizeMap();if(active==='Replay')draw();if(active==='Trim')trimView();if(active==='Fusion')fusion()}},100)}
$('solve').disabled=$('run').disabled=$('save').disabled=$('load').disabled=true
try{
  config=await (await fetch('/api/config')).json()
  $('preset').innerHTML=config.presets.map(p=>'<option>'+p.name+'</option>').join('')
  configureMap(config.mission,{
    preview,run,error:text=>message(text,true),
    cancel:()=>{planning=false;render();edited()},
    plan:()=>{
      document.querySelector('[data-page="scenario"]').click()
      if(!routing){
        $('preset').selectedIndex=config.presets.findIndex(p=>p.mission)
        $('preset').dispatchEvent(new Event('change'))
      }else preview()
    }
  })
  setupAir(config.aircraft)
  setupSensors(config.sensors)
  setupScenario(config.presets[0].settings)
  await run()
}catch(e){message(e.message,true)}
