import {chart} from './plots.js'

const $ = id => document.getElementById(id)
const channels = {
  altitude: ['Altitude','m','2° elevator',1.5,5,3,0.1],
  heading: ['Heading','°','2° aileron',2,5,4,0.5],
  airspeed: ['Airspeed','m/s','5% throttle',1,5,2,0.25]
}
const fields = [
  ['rise','Rise time','s',0.05,12,0.05],
  ['overshoot','Overshoot','%',0,100,0.5],
  ['settling','Settling time','s',0.05,12,0.05],
  ['rejection','Peak disturbance error','',0.001,100,0.001]
]
let channel = 'altitude'
const settings = Object.fromEntries(Object.entries(channels).map(([name,values])=>[name,values.slice(3)]))

export function targets(prefix=''){
  const data = {channel}
  for(const [key] of fields){
    const input = $(prefix+'spec-'+key)
    if(!input.checkValidity())throw Error('Check the response limits')
    data[key] = input.valueAsNumber
  }
  return data
}

function channelOptions(){
  return Object.keys(channels).map(k=>
    `<option value="${k}" ${k===channel?'selected':''}>${channels[k][0]}</option>`).join('')
}

export function setupFlightTargets(saved){
  if(saved){
    if(!Object.hasOwn(channels,saved.channel) ||
       fields.some(([key,,,min,max])=>!Number.isFinite(saved[key])||saved[key]<min||saved[key]>max)){
      throw Error('Check imported response targets')
    }
    channel=saved.channel
    settings[channel]=fields.map(([key])=>saved[key])
  }
  $('mode').closest('label').insertAdjacentHTML('afterend',
    `<div id="flightTargets" hidden>
      <label class="field">Tune for<select id="flight-tuneChannel">${channelOptions()}</select></label>
      <div id="flight-knobs"></div>
      <p>Run scenario tunes the gains first. See Gain schedule for measured results.</p>
    </div>`)
  $('flight-tuneChannel').onchange = e=>{channel=e.target.value;knobs()}
  knobs()
}

export function tuner(report, canFly, {table,badge,fmt},pid=false,advanced=null){
  let results = ''
  if(report){
    const {targets:limits, before, after, weights, amplitude, speed} = report
    const [label,unit,pulse] = channels[limits.channel]
    const rows = fields.map(([key,name,suffix])=>{
      const actual = after.metrics[key], previous = before.metrics[key]
      const show = v=>v===null?'Not reached':fmt(v,4)
      return [name+' · '+(suffix||unit),limits[key],show(previous),show(actual),
        badge(actual!==null && actual<=limits[key])]
    })
    const summary = advanced ? 'Reference controller · scheduled LQR at the same trim and control cost.' : weights ? (pid?'PID gain multipliers':'Applied cost multipliers')+' · '+Object.entries(weights)
      .map(([k,v])=>k+' × '+fmt(v)).join(' · ') : 'Kept the previous gains. Neither candidate improved the combined score.'
    results = `<div id="tuneResults">
      <h2>${label} at ${fmt(speed)} m/s · ${amplitude} ${unit} step · ${pulse} pulse</h2>
      ${table(['Specification','Requested max',advanced?'LQR':'Before','Active','Result'],rows)}
      <p>${summary}</p>
      <p>Clipped ticks across both tests · ${before.clipped_ticks} ${advanced?'LQR':'before'}, ${after.clipped_ticks} active</p>
      <div class="charts">
        <div>Step response · ${unit}<canvas class="chart" id="stepPlot"></canvas></div>
        <div>Disturbance error · ${unit}<canvas class="chart" id="pulsePlot"></canvas></div>
      </div>
      <p><span class="ok">Solid · active gains</span> &nbsp; Dashed · ${advanced?'scheduled LQR':'previous gains'}. Time in seconds.</p>
    </div>`
  }
  return `<section class="panel tuner">
    <div class="line"><h2>Response targets</h2><select id="tuneChannel" aria-label="Response channel">${channelOptions()}</select></div>
    <div id="knobs"></div>
    <p id="specNotes"></p>
    <div class="tools"><button id="optimizeGains" class="primary">${advanced?'Compare with LQR':'Optimize gains'}</button>
    <button id="resetTargets">Reset limits</button>
    ${canFly?'<button id="flyGains">Run commands with active gains</button>':''}</div>
    <p>${advanced?'Compare the current design against the same targets. Change its settings in Flight commands.':pid?'Optimization adjusts the selected loop and its inner loop, if present.':'Optimization updates the entire table for the selected design point.'} Save point keeps the active gains.
    ${canFly?'Run commands uses this point with sidebar commands, disturbances and sensors.':''}</p>
    ${results}
  </section>`
}

function knobs(){
  const [,unit,pulse] = channels[channel]
  for(const prefix of ['flight-','']){
    if(!$(prefix+'knobs'))continue
    $(prefix+'tuneChannel').value=channel
    renderKnobs(prefix,unit)
  }
  if($('specNotes'))$('specNotes').textContent = 'Maximum values · 10–90% rise, 2% settling band and peak error from a separate 0.5 s '+pulse+' pulse. Each test uses 12 s of ideal state feedback.'
}

function renderKnobs(prefix,unit){
  $(prefix+'knobs').innerHTML = fields.map(([key,name,suffix,min,max,step],i)=>{
    const value = settings[channel][i]
    const label = name+' · '+(suffix||unit)
    const rangeMax = [6,25,12,channel==='heading'?3:1][i]
    return `<div><label for="${prefix}spec-${key}">${label}</label>
      <div class="knob"><input type="range" min="${min}" max="${rangeMax}" step="${step}" value="${value}" aria-label="${label} slider">
      <input id="${prefix}spec-${key}" required type="number" min="${min}" max="${max}" step="any" value="${value}"></div></div>`
  }).join('')
  fields.forEach(([key],i)=>{
    const number = $(prefix+'spec-'+key), slider = number.previousElementSibling
    slider.oninput = ()=>{ number.value=slider.value; number.oninput() }
    number.oninput = ()=>{
      if(!number.validity.valid)return
      slider.value=number.value
      settings[channel][i]=number.valueAsNumber
      const peer=$((prefix?'':'flight-')+'spec-'+key)
      if(peer)peer.value=peer.previousElementSibling.value=number.value
    }
  })
}

export function wireTuner(action){
  knobs()
  $('tuneChannel').onchange = e=>{channel=e.target.value;knobs()}
  $('resetTargets').onclick = ()=>{settings[channel]=channels[channel].slice(3);knobs()}
  $('optimizeGains').onclick = ()=>action('tune')
  if($('flyGains'))$('flyGains').onclick = ()=>action('simulate','commands')
}

export function drawTuning(report){
  if(!report || !$('stepPlot'))return
  const times = report.after.step.map((_,i)=>i*report.sample_dt)
  for(const key of ['step','pulse']){
    chart($(key+'Plot'),times,[report.after[key],report.before[key]],['#51dfc5','#91a9c5'],null,key==='pulse'?0.5:null)
  }
}
