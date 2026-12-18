import {chart} from './plots.js'

const $ = id=>document.getElementById(id)
const loops = ['airspeed','altitude','heading','pitch','roll']
const terms = ['Kp','Ki','Kd']
const label = key=>key[0].toUpperCase()+key.slice(1)
export const scheduledPID = mode=>['scheduled_pid','optimized_scheduled_pid'].includes(mode)
export const pidMode = mode=>mode==='pid'||mode==='optimized_pid'||scheduledPID(mode)

function grid(gains,prefix){
  const rows=loops.map(name=>{
    const row=gains?.[name]
    if(!Array.isArray(row)||row.length!==3||!row.every(v=>Number.isFinite(v)&&v>=0&&v<=100))
      throw Error('Check '+name+' PID gains')
    return '<span>'+label(name)+'</span>'+terms.map((term,i)=>
      `<input type="number" aria-label="${label(name)} ${term}" id="${prefix}${name}${i}"
        value="${row[i]}" min="0" max="100" step="any" required>`).join('')
  }).join('')
  return '<div class="pidGrid"><span>Loop</span><span>Kp</span><span>Ki</span><span>Kd</span>'+rows+'</div>'
}

function readGrid(prefix){
  return Object.fromEntries(loops.map(name=>[name,terms.map((term,i)=>{
    const input=$(prefix+name+i)
    if(!input.checkValidity())throw Error('Check '+name+' '+term)
    return input.valueAsNumber
  })]))
}

function validate(rows){
  if(!Array.isArray(rows)||rows.length<2||rows.length>8||rows.some(({speed},i)=>
    !Number.isFinite(speed)||speed<12||speed>40||(i>0&&speed<=rows[i-1].speed)))
    throw Error('Use 2–8 increasing breakpoints from 12 to 40 m/s')
}

export function readPID(){
  if(!scheduledPID($('mode').value))return readGrid('pid-')
  const schedule=[...$('pidRows').children].map((row,i)=>({
    speed:row.querySelector('input').valueAsNumber,gains:readGrid('node'+i+'-')
  }))
  validate(schedule)
  return {schedule}
}

function edited(){
  $('pidControls').dispatchEvent(new Event('input',{bubbles:true}))
}

export function setPID(gains){
  if(!gains.schedule){
    $('pidGrid').innerHTML=grid(gains,'pid-')
    return
  }
  const rows=gains.schedule
  validate(rows)
  $('pidRows').innerHTML=rows.map(({speed,gains},i)=>
    `<details ${i===0?'open':''}><summary>Point ${i+1} · ${speed} m/s</summary>
      <label class="field">Airspeed · m/s<input type="number" id="pid-speed${i}" value="${speed}" min="12" max="40" step="any" required></label>
      ${grid(gains,'node'+i+'-')}
      <button ${rows.length===2?'disabled':''}>Remove point</button></details>`).join('')
  Array.from($('pidRows').children).forEach((row,i)=>{
    row.querySelector('input').oninput=e=>row.querySelector('summary').textContent='Point '+(i+1)+' · '+e.target.value+' m/s'
    row.querySelector('button').onclick=()=>{
      try{
        const {schedule}=readPID()
        schedule.splice(i,1)
        setPID({schedule})
        edited()
      }catch(error){$('pidNote').textContent=error.message}
    }
  })
  $('addPID').disabled=rows.length===8
}

export function setupPID(defaults,saved,defaultSchedule){
  $('mode').closest('label').insertAdjacentHTML('afterend',
    `<div id="pidControls" hidden>
      <div class="line"><strong>PID gains</strong><button id="resetPID">Reset gains</button></div>
      <div id="pidGrid"></div>
      <div id="pidSchedule"><div id="pidRows"></div><button id="addPID">Add breakpoint</button>
      <p>Filtered airspeed selects gains between points. The end values hold outside this range.</p></div>
      <p id="pidNote"></p>
    </div>`)
  setPID(defaults)
  setPID(defaultSchedule)
  if(saved)setPID(saved)
  $('resetPID').onclick=()=>{
    setPID(scheduledPID($('mode').value)?defaultSchedule:defaults)
    edited()
  }
  $('addPID').onclick=()=>{
    try{
      const {schedule}=readPID()
      let j=1
      for(let i=2;i<schedule.length;i++)
        if(schedule[i].speed-schedule[i-1].speed>schedule[j].speed-schedule[j-1].speed)j=i
      const a=schedule[j-1],b=schedule[j]
      const gains=Object.fromEntries(loops.map(k=>[k,a.gains[k].map((v,i)=>(v+b.gains[k][i])/2)]))
      schedule.splice(j,0,{speed:(a.speed+b.speed)/2,gains})
      setPID({schedule})
      $('pidRows').children[j].open=true
      edited()
    }catch(error){$('pidNote').textContent=error.message}
  }
}

export function pidTable(gains,{panel,table,fmt}){
  const scheduled=!!gains.schedule
  const rows=(gains.schedule||[{gains}]).flatMap(node=>loops.map(k=>[
    ...(scheduled?[node.speed]:[]),label(k),...node.gains[k].map(v=>fmt(v,6))]))
  const plots=scheduled?`<label class="field">Gain curves<select id="gainLoop">${loops.map(k=>'<option value="'+k+'">'+label(k)+'</option>').join('')}</select></label>
    <div class="charts">${terms.map(term=>'<div>'+term+'<canvas class="chart" id="plot'+term+'"></canvas></div>').join('')}</div>`:''
  return panel(scheduled?'Gain-scheduled PID':'Active PID gains',plots+
    table([...(scheduled?['Va · m/s']:[]),'Loop',...terms],rows)+
    '<div class="tools"><button id="usePID">Copy to '+(scheduled?'Gain-scheduled PID':'Manual PID')+'</button></div>'+
    '<p>Airspeed controls throttle. Altitude commands pitch and heading commands bank. Pitch and roll feedback drive the surfaces.</p>')
}

export function plotPID(rows){
  if(!$('gainLoop'))return
  const draw=()=>terms.forEach((key,i)=>chart($('plot'+key),rows.map(n=>n.speed),
    [rows.map(n=>n.gains[$('gainLoop').value][i])],['#51dfc5'],null,null,' m/s'))
  $('gainLoop').onchange=draw
  draw()
}
