// Leaflet is served locally. Only the operator-selected street layer requests tiles.
const $ = id=>document.getElementById(id)
const deg = 180/Math.PI
let map, street=false, follow=false, gps=false, current, plan, config, handlers
const fixed=(v,k=1)=>v.toFixed(k)
const heading=v=>fixed((v*deg%360+360)%360,1)+'°'
const idLabel=i=>'WP '+String(i+1).padStart(2,'0')
const numberBox=(key,caption,value,min,max)=>`<label class="field">${caption}<input id="${key}" required type="number" step="any" min="${min}" max="${max}" value="${value}"></label>`

// WGS84 radii of curvature at the origin. Local horizontal projection for short routes.
export function projection({latitude,longitude}){
  const phi=latitude/deg
  const factor=1-0.00669437999014*Math.sin(phi)**2
  const north=6378137*(1-0.00669437999014)/factor**1.5/deg
  const east=6378137*Math.cos(phi)/Math.sqrt(factor)/deg
  return {
    geo:(n,e)=>L.latLng(latitude+n/north,longitude+e/east),
    local:p=>[(p.lat-latitude)*north,(p.lng-longitude)*east]
  }
}

function checked(m){
  const valid=(n,min,max)=>Number.isFinite(n)&&n>=min&&n<=max
  if(!valid(m.latitude,-80,80)||!valid(m.longitude,-180,180))throw Error('Check map origin (±80° latitude, ±180° longitude)')
  if(!valid(m.capture_m,5,250))throw Error('Set capture radius between 5 and 250 m')
  if(!Array.isArray(m.points)||!valid(m.points.length,1,24)||!m.points.every(p=>Array.isArray(p)&&p.length===2&&p.every(n=>valid(n,-10000,10000))))
    throw Error('Use 1–24 points within ±10 km north and east')
  return m
}
export function setupMission(m=null){
  plan=m?structuredClone(checked(m)):null
  $('routeEditor').hidden=!plan
  if(!plan){$('routeEditor').innerHTML='';return}
  $('routeEditor').innerHTML=`<div class="line"><b>Waypoint route</b><button id="preview">Edit on map</button></div>
    <p>Offsets from home in metres</p><div id="routeRows"></div>
    <button id="appendWP">＋ Add waypoint</button>
    ${numberBox('capture','Capture radius · m',plan.capture_m,5,250)}
    ${numberBox('lat0','Home latitude · °',plan.latitude,-80,80)}
    ${numberBox('lon0','Home longitude · °',plan.longitude,-180,180)}`
  $('preview').onclick=()=>{try{readMission();handlers.preview()}catch(e){handlers.error(e.message)}}
  $('routeEditor').onkeydown=e=>{if(e.key==='Enter')e.target.blur()}
  $('appendWP').onclick=()=>edit(m=>{
    const [n,e]=m.points.at(-1)
    m.points.push([n+300,e])
  })
  rows()
}
function rows(){
  $('routeRows').innerHTML='<div class="routeRow cap"><span>#</span><span>North</span><span>East</span></div>'+
    plan.points.map(([n,e],i)=>`<div class="routeRow"><span>${i+1}</span>${[n,e].map((v,j)=>`<input type="number" aria-label="${idLabel(i)} ${j?'east':'north'}" step="any" required value="${v}">`).join('')}<button aria-label="Remove waypoint ${i+1}" ${plan.points.length===1?'disabled':''}>×</button></div>`).join('')
  $('routeRows').querySelectorAll('button').forEach((b,i)=>b.onclick=()=>edit(m=>m.points.splice(i,1)))
  $('appendWP').disabled=plan.points.length===24
}
export function readMission(){
  if(!plan)return null
  const values=Array.from($('routeRows').querySelectorAll('input'),el=>el.valueAsNumber)
  plan=checked({latitude:$('lat0').valueAsNumber,longitude:$('lon0').valueAsNumber,
    capture_m:$('capture').valueAsNumber,points:plan.points.map((_,i)=>values.slice(i*2,i*2+2))})
  return structuredClone(plan)
}
function edit(fn,keep=false){
  try{
    const draft=readMission()
    fn(draft)
    plan=checked(draft)
    rows()
    handlers.preview(keep)
  }catch(e){handlers.error(e.message);if(keep)handlers.preview(true)}
}
export function configureMap(defaults,actions){
  config=defaults
  handlers=actions
  $('routeEditor').addEventListener('focusout',e=>{
    if(e.target.tagName!=='INPUT')return
    try{
      readMission()
      if(!['fly','run','appendWP','preview','cancelPlan','planRoute'].includes(e.relatedTarget?.id)
        && !$('routeRows').contains(e.relatedTarget))handlers.preview()
    }catch(err){handlers.error(err.message)}
  })
}
export function closeMap(){
  map?.remove()
  map=null
  current=null
}
export function updateMap(i){current?.(i)}
export function resizeMap(){map?.invalidateSize()}

// A local metric grid remains visible without network access.
function metricGrid(proj){
  const layer=L.gridLayer({tileSize:256,noWrap:false})
  layer.createTile=({x,y,z})=>{
    const tile=document.createElement('canvas')
    tile.width=tile.height=512
    const c=tile.getContext('2d')
    c.scale(2,2)
    const corner=L.point(x*256,y*256)
    const [n0,e0]=proj.local(map.unproject(corner,z))
    const [n1,e1]=proj.local(map.unproject(corner.add([256,256]),z))
    const size=(e1-e0)/3.7
    const base=10**Math.floor(Math.log10(size))
    const step=[1,2,5,10].find(v=>v*base>=size)*base
    c.fillStyle='#081721';c.fillRect(0,0,256,256)
    for(let i=0;i<2;i++){
      const lo=i?n1:e0,hi=i?n0:e1
      for(let j=Math.ceil(lo/step);j*step<=hi;j++){
        const pos=Math.floor(256*(i?(hi-j*step):(j*step-lo))/(hi-lo))
        c.fillStyle=j===0?'#315361':j%5===0?'#223c4b':'#162e3c'
        c.fillRect(i?0:pos,i?pos:0,i?256:1,i?1:256)
      }
    }
    return tile
  }
  return layer
}
const icon=(html,size,cls)=>L.divIcon({html,iconSize:[size,size],className:cls})
const aircraft='<svg viewBox="0 0 44 44" aria-label="UAV"><path d="M22 1 Q25 2 25 8 L25 16 42 23 42 27 25 24 24 35 31 39 31 42 22 40 13 42 13 39 20 35 19 24 2 27 2 23 19 16 19 8 Q19 2 22 1Z" stroke="#052331" stroke-width="1.7" fill="#6affdf"/></svg>'
const line=(pts,options)=>L.polyline(pts,{interactive:false,...options}).addTo(map)
const coords=ll=>fixed(ll.lat,6)+'°, '+fixed(ll.wrap().lng,6)+'°'
function mapLayers(proj){
  metricGrid(proj).addTo(map)
  const tiles=L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',{
    maxNativeZoom:19,maxZoom:21,zIndex:2,updateWhenIdle:true,
    attribution:'© <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a>'
  })
  tiles.on('tileerror',()=>{
    if(map?.hasLayer(tiles)){
      $('basemap').value='grid'
      $('basemap').onchange()
      $('mapNotice').textContent='Street tiles unavailable · using offline grid'
    }
  })
  $('basemap').value=street?'street':'grid'
  $('basemap').onchange=()=>{
    street=$('basemap').value==='street'
    $('mapNotice').textContent=street?'Street tiles requested from OpenStreetMap':'Offline · north up'
    if(street)tiles.addTo(map)
    else tiles.remove()
  }
  $('basemap').onchange()
  L.control.scale({imperial:false}).addTo(map)
}
export function showMap(result,s,index,preview,ui){
  const m=preview?plan:result.mission
  const proj=projection(m||config)
  const pts=(m?.points||[]).map(p=>proj.geo(...p))
  const track=preview?[]:s.pn.map((n,i)=>proj.geo(n,s.pe[i]))
  const home=proj.geo(0,0)
  const editing=preview?'Route planner':'Flight map'
  $('content').innerHTML=ui.heading(editing,preview?'Draft · level flight':ui.title)+
    (preview?'':ui.player)+
    `<div class="mapTools tools"><select id="basemap" aria-label="Map layer"><option value="grid">Local grid</option><option value="street">OpenStreetMap · online</option></select>
    <button id="fitRoute">Fit route</button>${preview?'':'<button id="follow">Follow UAV</button><label><input id="gpsFix" type="checkbox"> GPS fix</label>'}
    <span class="space"></span>${preview?'<button id="cancelPlan">Last flight</button><button class="primary" id="fly">▶ Fly route</button>':
    '<button class="primary" id="planRoute">'+(plan?'Edit route':'Plan waypoints')+'</button>'}</div>
    <div class="mapFrame"><div id="flightMap" aria-label="Geographic flight map"></div><div class="compass">N<span>▲</span></div>
    <div class="mapHud"><b id="leg"></b><span id="range"></span></div></div>
    <div class="mapInfo"><span id="coords" class="mono"></span><span id="mapNotice"></span></div>
    <div class="mapInfo"><div class="legend"><span style="--swatch:#ffc078">Planned</span>${preview?'':'<span style="--swatch:#51dfc5">Flown</span><span style="--swatch:#8abaee">Remaining flight</span>'}</div><span id="mapStats"></span></div>
    <p>${preview?'Click the map to add a waypoint or drag a numbered marker to move it. Edit offsets and home in Scenario.':m?'Select a recorded arrival below to inspect the flight.':'Select Plan waypoints to set up a flight. The grid uses the example home location.'}</p>
    <div id="stops"></div>`
  map=L.map('flightMap',{zoomSnap:0.25,zoomDelta:0.5,minZoom:3,maxZoom:21,zoomAnimation:false,preferCanvas:false})
  map.attributionControl.setPrefix('<a href="https://leafletjs.com">Leaflet</a>')
  mapLayers(proj)
  const bounds=L.latLngBounds([home,...pts,...track])
  if(m)pts.forEach(ll=>bounds.extend(ll.toBounds(m.capture_m*2)))
  const fit=()=>map.fitBounds(bounds,{paddingTopLeft:[42,70],paddingBottomRight:[42,38],maxZoom:19,animate:false})
  if(ui.camera)map.setView(ui.camera.center,ui.camera.zoom)
  else fit()
  $('fitRoute').onclick=()=>{setFollow(false);fit()}
  L.marker(home,{icon:icon('H',24,'homePin'),interactive:false}).addTo(map)
  if(pts.length){
    line([home,...pts],{color:'#15212a',weight:5,opacity:.75})
    line([home,...pts],{color:'#ffc078',weight:2.5,dashArray:'8 7'})
  }
  const rings=pts.map(p=>L.circle(p,{radius:m.capture_m,color:'#ffc078',weight:1,dashArray:'4 4',fillOpacity:.05,interactive:false}).addTo(map))
  const markers=pts.map((p,j)=>{
    const wp=L.marker(p,{icon:icon(String(j+1),26,'routePin'),title:idLabel(j),draggable:preview}).addTo(map)
    wp.bindTooltip(idLabel(j)+' · '+coords(p),{direction:'top',offset:[0,-15]})
    if(preview)wp.on('dragend',()=>edit(d=>d.points[j]=proj.local(wp.getLatLng()).map(Math.round),true))
    return wp
  })
  if(preview){
    map.doubleClickZoom.disable()
    $('flightMap').classList.add('planning')
    $('fly').onclick=handlers.run
    $('cancelPlan').onclick=handlers.cancel
    $('leg').textContent=pts.length+' waypoints'
    $('range').textContent='Capture within '+m.capture_m+' m'
    $('coords').textContent='Home  '+coords(home)
    const length=m.points.reduce((sum,[n,e],i)=>{const prev=m.points[i-1]||[0,0];return sum+Math.hypot(n-prev[0],e-prev[1])},0)
    $('mapStats').textContent=fixed(length/1000,2)+' km planned'
    map.on('click',e=>edit(d=>d.points.push(proj.local(e.latlng).map(Math.round)),true))
    map.on('mousemove',e=>{$('coords').textContent=coords(e.latlng)})
    return
  }
  $('planRoute').onclick=handlers.plan
  line(track,{color:'#8abaee',opacity:.8,weight:2,dashArray:'2 5'})
  const outline=line([],{color:'#052530',weight:6,opacity:.85})
  const travelled=line([],{color:'#51dfc5',weight:3.5})
  const plane=L.marker(track[index],{icon:icon(aircraft,42,'aircraftPin'),interactive:false,zIndexOffset:1000}).addTo(map)
  const fix=L.circleMarker(home,{color:'#d78aff',radius:21,weight:2.5,dashArray:'6 3',fillOpacity:.12,interactive:false})
  const fixLabel=$('gpsFix').parentElement
  const gpsReadout=document.createElement('span')
  gpsReadout.className='gpsReadout'
  fixLabel.after(gpsReadout)
  $('gpsFix').checked=gps
  $('gpsFix').onchange=()=>{
    gps=$('gpsFix').checked
    gpsReadout.hidden=!gps
    if(gps)fix.addTo(map)
    else fix.remove()
  }
  $('gpsFix').onchange()
  let cursor=index
  function setFollow(enabled){
    follow=enabled
    if(!$('follow'))return
    $('follow').setAttribute('aria-pressed',String(enabled))
    if(enabled)map.panTo(track[cursor],{animate:false})
  }
  setFollow(follow)
  $('follow').onclick=()=>setFollow(!follow)
  map.on('dragstart',()=>setFollow(false))
  const arrivals=result.arrivals||[]
  $('stops').innerHTML=pts.map((_,j)=>`<button ${j< arrivals.length?'':'disabled'}>${idLabel(j)} <span>${j<arrivals.length?fixed(arrivals[j],2)+' s':'Unreached'}</span></button>`).join('')
  const jump=j=>{if(j<arrivals.length)ui.seek(s.time.findIndex(t=>t>=arrivals[j]))}
  markers.forEach((marker,j)=>{
    marker.on('click',()=>jump(j))
    $('stops').children[j].onclick=()=>jump(j)
  })
  let last=-1
  current=i=>{
    cursor=i
    const ll=track[i],done=arrivals.filter(t=>t<=s.time[i]).length
    if(last!==done){
      markers.forEach((marker,j)=>{
        const state=j<done?'reached':j===done?'target':''
        marker.getElement().classList.toggle('reached',j<done)
        marker.getElement().classList.toggle('target',j===done)
        $('stops').children[j].className=state
        rings[j].setStyle({color:j<done?'#51dfc5':'#ffc078',weight:j===done?2:1,fillOpacity:j===done ? .16 : .04})
      })
      last=done
    }
    const p=m?.points[done]
    $('leg').textContent=p?idLabel(done)+' / '+pts.length:m?'Route complete':'Ground track'
    $('range').textContent=p?fixed(Math.hypot(p[0]-s.pn[i],p[1]-s.pe[i]),0)+' m to go':m?done+' reached':fixed(Math.hypot(s.pn[i],s.pe[i]),0)+' m from home'
    const history=track.slice(0,i+1)
    outline.setLatLngs(history)
    travelled.setLatLngs(history)
    plane.setLatLng(ll)
    plane.getElement().firstChild.style.transform='rotate('+s.psi[i]+'rad)'
    fix.setLatLng(proj.geo(s.gps_n[i],s.gps_e[i]))
    gpsReadout.textContent=fixed(Math.hypot(s.gps_n[i]-s.pn[i],s.gps_e[i]-s.pe[i]))+' m offset · '+fixed(s.gps_age[i],2)+' s old'
    if(follow)map.panTo(ll,{animate:false})
    $('coords').textContent=coords(ll)
    $('mapStats').textContent=heading(s.psi[i])+' HDG   ·   '+fixed(s.height[i])+' m ALT   ·   '+fixed(s.Va[i])+' m/s TAS'
  }
  current(index)
}
export function camera(){return map?{center:map.getCenter(),zoom:map.getZoom()}:null}
