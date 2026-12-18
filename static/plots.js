const tau=2*Math.PI
function canvas(el){
  const w=el.clientWidth,h=el.clientHeight,d=window.devicePixelRatio||1
  el.width=w*d;el.height=h*d
  const c=el.getContext('2d')
  c.scale(d,d)
  c.font='11px Consolas, monospace';c.textBaseline='middle'
  c.lineCap='round';c.lineJoin='round'
  return [c,w,h]
}
function line(c,x,y,u,v,col,width=1){
  c.strokeStyle=col;c.lineWidth=width
  c.beginPath();c.moveTo(x,y);c.lineTo(u,v);c.stroke()
}
function label(c,str,x,y,col='#9aadc1',align='center'){
  c.fillStyle=col;c.textAlign=align;c.fillText(str,x,y)
}
function circle(c,x,y,r,col){
  c.fillStyle=col;c.beginPath();c.arc(x,y,r,0,tau);c.fill()
}
export function horizon(el,roll,pitch){
  const [c,w,h]=canvas(el),r=Math.min(w/2-15,h/2-15)
  c.translate(w/2,h/2)
  circle(c,0,0,r+8,'#080f18')
  c.save()
  circle(c,0,0,r,'#255d83')
  c.clip()
  c.rotate(-roll)
  const unit=r/35
  c.translate(0,pitch*180/Math.PI*unit)
  const sky=c.createLinearGradient(0,-r,0,r)
  sky.addColorStop(0,'#1d527e');sky.addColorStop(.499,'#518fc0')
  sky.addColorStop(.50,'#966541');sky.addColorStop(1,'#563c33')
  c.fillStyle=sky;c.fillRect(-2*r,-5*r,4*r,10*r)
  line(c,-r,0,r,0,'white',2)
  for(let i=-85;i<90;i+=5){
    if(i===0)continue
    const l=i%10===0?r*.28:r*.12,y=-i*unit
    line(c,-l,y,l,y,'#ffffffc0',1.25)
    if(i%10===0){
      label(c,Math.abs(i),-l-13,y,'white')
      label(c,Math.abs(i),l+13,y,'white')
    }
  }
  c.restore()
  c.save();c.rotate(-roll)
  for(const a of [-60,-45,-30,-20,-10,0,10,20,30,45,60]){
    c.save();c.rotate(a*Math.PI/180)
    line(c,0,-r,0,-r+(a%30===0?13:7),'white',2);c.restore()
  }
  c.restore()
  c.fillStyle='#ffce6f';c.beginPath();c.moveTo(-6,-r-6);c.lineTo(6,-r-6);c.lineTo(0,-r+6);c.fill()
  for(const m of [-1,1]){
    for(const [color,thick] of [['#152231',7],['#ffda78',3.3]]){
      line(c,m*r*.65,0,m*r*.24,0,color,thick)
      line(c,m*r*.24,0,m*r*.24,10,color,thick)
    }
  }
  circle(c,0,0,5,'#182230');circle(c,0,0,3,'#ffda78')
}
export function track(el,east,north,index,psi){
  const [c,w,h]=canvas(el)
  const emin=Math.min(...east),emax=Math.max(...east),nmin=Math.min(...north),nmax=Math.max(...north)
  const scale=Math.min((w-68)/Math.max(1,emax-emin),(h-50)/Math.max(1,nmax-nmin))
  const X=e=>w/2+(e-(emin+emax)/2)*scale,Y=n=>h/2-(n-(nmin+nmax)/2)*scale
  const unit=10**Math.floor(Math.log10(50/scale))
  const gap=[1,2,5,10].find(i=>unit*i*scale>=40)*unit
  c.fillStyle='#0c1520';c.fillRect(0,0,w,h)
  for(let x=X(0)%(gap*scale);x<w;x+=gap*scale)line(c,x,0,x,h,'#203142')
  for(let y=Y(0)%(gap*scale);y<h;y+=gap*scale)line(c,0,y,w,y,'#203142')
  label(c,'N',w-19,13,'#cbdceb')
  line(c,w-19,24,w-19,46,'#cbdceb',1.4)
  line(c,w-23,30,w-19,23,'#cbdceb',1.4);line(c,w-15,30,w-19,23,'#cbdceb',1.4)
  line(c,14,h-14,14+gap*scale,h-14,'#adc6d6',2)
  label(c,gap+' m',14,h-26,'#adc6d6','left')
  for(const [n,col] of [[east.length-1,'#51677e'],[index,'#51dfc5']]){
    c.beginPath();c.strokeStyle=col;c.lineWidth=2.3
    for(let i=0;i<=n;i++)c.lineTo(X(east[i]),Y(north[i]))
    c.stroke()
  }
  circle(c,X(east[0]),Y(north[0]),5,'#51dfc5')
  circle(c,X(east[0]),Y(north[0]),2.3,'#0b1119')
  c.translate(X(east[index]),Y(north[index]));c.rotate(psi)
  c.beginPath()
  for(const [x,y] of [[0,-15],[2,-10],[2,-4],[14,3],[14,6],[2,3],[2,10],[6,13],[6,15],[0,13],[-6,15],[-6,13],[-2,10],[-2,3],[-14,6],[-14,3],[-2,-4],[-2,-10]]) c.lineTo(x,y)
  c.closePath();c.strokeStyle='#091826';c.lineWidth=3;c.stroke();c.fillStyle='#f0fbff';c.fill()
}
export function chart(el,t,ys,colors,index,event,unit='s'){
  const [c,w,h]=canvas(el)
  let low=Math.min(...ys.flat()),high=Math.max(...ys.flat())
  const pad=Math.max((high-low)*.13,.05)
  low-=pad;high+=pad
  const X=v=>51+(w-65)*(v-t[0])/(t.at(-1)-t[0]),Y=v=>h-24-(h-36)*(v-low)/(high-low)
  for(let i=0;i<5;i++){
    const v=low+(high-low)*i/4,y=Y(v)
    line(c,51,y,w-14,y,'#293948')
    label(c,+v.toFixed(high-low<1?3:1),44,y,'#9aadc1','right')
    const time=t[0]+(t.at(-1)-t[0])*i/4
    label(c,(+time.toFixed(1))+unit,X(time),h-8)
  }
  if(event!==null){
    c.setLineDash([2,4]);line(c,X(event),9,X(event),h-24,'#8a9eb0');c.setLineDash([])
  }
  for(let j=ys.length-1;j>=0;j--){
    const values=ys[j]
    c.setLineDash((ys.length===2&&j===1)||j===3?[5,4]:[])
    c.beginPath();c.lineWidth=1.8;c.strokeStyle=colors[j]
    values.forEach((v,i)=>c.lineTo(X(t[i]),Y(v)))
    c.stroke();c.setLineDash([])
  }
  if(index!==null){
    const x=X(t[index])
    line(c,x,9,x,h-24,'#d3deeb80')
    ys.forEach((values,j)=>circle(c,x,Y(values[index]),3,colors[j]))
  }
}
