import {chart} from './plots.js'

const $=id=>document.getElementById(id)
const deg=180/Math.PI
const names={ekf:'Error-state EKF',complementary:'Complementary',ideal:'Ideal feedback',open:'Open loop'}
const axes=['phi','theta','psi']
const axisLabels=['Roll','Pitch','Yaw']
const groups=[
  ['Feedback and noise',[
    ['feedback','Attitude source',names],['noise','Noise multiplier'],['seed','Random seed']]],
  ['MPU6050 · 100 Hz',[
    ['gyro_x','Gyro bias X · °/s'],['gyro_y','Gyro bias Y · °/s'],['gyro_z','Gyro bias Z · °/s'],
    ['accel_bias_mg','Accel bias σ · mg']]],
  ['QMC5883P · 50 Hz',[
    ['mag_x','Offset X · µT'],['mag_y','Offset Y · µT'],['mag_z','Offset Z · µT'],
    ['field_ut','Field · µT'],['inclination','Inclination · °'],['declination','Declination · °']]],
  ['GPS6MV2 · NEO-6M',[
    ['gps_hz','Fix rate',{'1':'1 Hz','5':'5 Hz'}]]]
]
export function setupSensors(cfg){
  const form=$('sensorFields')
  form.innerHTML=groups.map(([group,fields])=>'<details open><summary>'+group+'</summary>'+
    fields.map(([key,title,options])=>'<label class="field">'+title+(options?
      '<select id="cfg_'+key+'">'+Object.entries(options).filter(([v])=>v!=='open').map(([v,n])=>'<option value="'+v+'">'+n+'</option>').join('')+'</select>':
      '<input type="number" step="'+(key==='seed'?'1':'any')+'" id="cfg_'+key+'" required>')+'</label>').join('')+'</details>').join('')
  for(const [,fields] of groups)for(const [k] of fields)$('cfg_'+k).value=cfg[k]
}
export function readSensors(){
  const cfg={}
  for(const [,fields] of groups)for(const [k,title] of fields){
    const f=$('cfg_'+k)
    if(!f.value||!f.checkValidity())throw Error('Check Sensors / '+title)
    cfg[k]=k==='feedback'?f.value:Number(f.value)
  }
  return cfg
}
export function feedbackName(result){
  return names[result.fusion.controller_input]
}
export function drawFusion(result,series,index,helpers){
  const {panel,table,card,heading}=helpers
  const f=result.fusion
  const monitor=f.controller_input==='ideal'||f.controller_input==='open'
  const source=feedbackName(result)
  const status=monitor?'Estimates are monitored only.':'Estimated angles and bias-corrected gyro rates feed the controller.'
  $('content').innerHTML=heading('Attitude fusion',source+' · Run '+helpers.runNo)+
    '<div class="cards">'+axisLabels.map((a,i)=>card(a+' RMS',f.rms_deg[i].toFixed(3),'°')).join('')+
    card('GPS updates',f.sample_counts.gps,result.sensors.gps_hz+' Hz')+'</div>'+
    '<div class="panel"><div class="line"><h2>'+names[f.filter]+'</h2><div class="legend"><span style="--swatch:#51dfc5">Estimate</span><span style="--swatch:#ffc078">Plant</span></div></div>'+
    '<p>'+status+' Altitude and air data still come from the simulated model.</p>'+
    '<div class="play"><select id="signalView" aria-label="Attitude plot"><option value="angles">Attitude</option><option value="error">Error</option></select>'+
    '<input type="range" id="fusionTime" min="0" max="'+(series.time.length-1)+'" step="1" value="'+index+'" aria-label="Sensor time"><output class="mono" id="sensorTime"></output></div>'+
    '<div id="attitudeTable"></div></div>'+
    '<div class="charts">'+axisLabels.map((n,i)=>'<div class="panel"><h2>'+n+' · °</h2><canvas class="chart" id="att'+i+'"></canvas></div>').join('')+
    '<div class="panel"><h2>Estimated gyro bias · °/s</h2><div class="legend"><span style="--swatch:#51dfc5">X</span><span style="--swatch:#ffc078">Y</span><span style="--swatch:#82b8ff">Z</span></div><canvas class="chart" id="att3"></canvas></div></div>'+
    panel('Sensor measurements at cursor','<div id="readings"></div><p id="fresh"></p>')
  function paint(){
    const i=+$('fusionTime').value
    helpers.seek(i)
    const error=$('signalView').value==='error'
    const pick=(k,scale=1)=>(series[k][i]*scale).toFixed(3)
    const row=(name,keys,unit,scale=1)=>[name,...keys.split(' ').map(k=>pick(k,scale)),unit]
    $('sensorTime').textContent=series.time[i].toFixed(2)+' s'
    $('attitudeTable').innerHTML=table(['Axis','Plant · °','Estimate · °','Error · °','Peak |error| · °'],
      axes.map((a,j)=>[axisLabels[j],pick(a,deg),((series[a][i]+series['err_'+a][i])*deg).toFixed(3),pick('err_'+a,deg),f.peak_deg[j].toFixed(3)]))
    const colors=['#51dfc5','#ffc078','#82b8ff']
    axes.forEach((key,j)=>{
      const actual=series[key].map(v=>v*deg)
      const delta=series['err_'+key].map(v=>v*deg)
      const estimate=actual.map((v,k)=>v+delta[k])
      chart($('att'+j),series.time,error?[delta]:[estimate,actual],colors,i,null)
    })
    chart($('att3'),series.time,['bias_p','bias_q','bias_r'].map(k=>series[k].map(v=>v*deg)),colors,i,null)
    $('readings').innerHTML=table(['Measurement','X / N','Y / E','Z / D','Units'],[
      row('MPU6050 · specific force','acc_x acc_y acc_z','m/s²'),
      row('MPU6050 · gyro','gyro_x gyro_y gyro_z','°/s',deg),
      row('Corrected rates','est_p est_q est_r','°/s',deg),
      row('QMC5883P · field','mag_x mag_y mag_z','µT'),
      row('NEO-6M · position','gps_n gps_e gps_d','m'),
      row('NEO-6M · velocity','gps_vn gps_ve gps_vd','m/s')])
    $('fresh').textContent='GPS age '+pick('gps_age')+' s · '+f.sample_counts.imu+' IMU samples · '+f.sample_counts.mag+' magnetic samples · '+f.rejected_mag+' rejected magnetic updates. Charts use 20 Hz replay data.'
  }
  $('fusionTime').oninput=paint
  $('signalView').onchange=()=>{
    document.querySelector('#content .legend').style.visibility=$('signalView').value==='error'?'hidden':'visible'
    paint()
  }
  for(let j=0;j<4;j++)$('att'+j).onclick=e=>{
    $('fusionTime').value=Math.round((e.offsetX-51)/(e.target.clientWidth-65)*(series.time.length-1))
    paint()
  }
  paint()
}
