import * as T from 'three'
import {OrbitControls} from './vendor/three/OrbitControls.js'
import {STLLoader} from './vendor/three/STLLoader.js'

export function preview(canvas,label){
  const scene=new T.Scene()
  const camera=new T.OrthographicCamera(-1,1,1,-1,.1,3000)
  camera.up.set(0,0,1)
  const controls=new OrbitControls(camera,canvas)
  controls.enablePan=false
  controls.minZoom=.12
  controls.maxZoom=50
  const gl=canvas.getContext('webgl2',{antialias:true,alpha:true})
  const renderer=gl?new T.WebGLRenderer({canvas,context:gl,alpha:true,antialias:true}):null
  const ctx=renderer?null:canvas.getContext('2d')
  const loader=new STLLoader()
  const partMat=new T.MeshStandardMaterial({color:0x50e1c4,roughness:.64,metalness:.1})
  const edgeMat=new T.LineBasicMaterial({color:0x10363d,transparent:true,opacity:.65})
  const light=new T.DirectionalLight(0xfffaf0,2.1)
  light.position.set(-5,-6,9)
  scene.add(light,new T.AmbientLight(0xd0e5ff,1.15))
  const rim=new T.DirectionalLight(0xbde2ff,1.25)
  rim.position.set(3,5,3)
  scene.add(rim)
  const grid=new T.GridHelper(256,32,0x5698b2,0x2a465d)
  grid.rotation.x=Math.PI/2
  grid.position.z=-.06
  scene.add(grid)
  const border=new T.LineLoop(new T.BufferGeometry().setFromPoints(
    [[-128,-128],[128,-128],[128,128],[-128,128]].map(([x,y])=>new T.Vector3(x,y,-.06))),
    new T.LineBasicMaterial({color:0x69a4b9}))
  scene.add(border)
  let part,edges,size,view='iso',w,h
  function resize(){
    w=canvas.clientWidth;h=canvas.clientHeight
    const scale=Math.min(2,window.devicePixelRatio||1)
    if(renderer){
      renderer.setPixelRatio(scale)
      renderer.setSize(w,h,false)
    }else{
      canvas.width=w*scale;canvas.height=h*scale
      ctx.setTransform(scale,0,0,scale,0,0)
    }
    fit()
  }

  // Software rendering for browsers where hardware acceleration is disabled.
  function paint(){
    camera.updateMatrixWorld()
    const m=new T.Matrix4().multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse)
    const xy=(x,y,z)=>{
      const v=new T.Vector3(x,y,z).applyMatrix4(m)
      return [(v.x+1)*w/2,(1-v.y)*h/2,v.z]
    }
    ctx.clearRect(0,0,w,h)
    if(grid.visible){
      ctx.strokeStyle='#2f4d61'
      ctx.beginPath()
      for(let i=-128;i<=128;i+=8){
        for(const [a,b] of [[[i,-128],[i,128]],[[-128,i],[128,i]]]){
          ctx.moveTo(...xy(...a,0).slice(0,2));ctx.lineTo(...xy(...b,0).slice(0,2))
        }
      }
      ctx.stroke()
    }
    const a=part.geometry.attributes.position.array
    const normal=part.geometry.attributes.normal.array
    const faces=[]
    for(let i=0;i<a.length;i+=9){
      const [p,q,r]=[i,i+3,i+6].map(k=>xy(a[k],a[k+1],a[k+2]))
      if((q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])>=0)continue
      const lum=38+17*normal[i+2]-8*normal[i]-12*normal[i+1]
      faces.push({p,q,r,z:p[2]+q[2]+r[2],color:'hsl(169 65% '+lum+'%)'})
    }
    for(const {p,q,r,color} of faces.sort((a,b)=>b.z-a.z)){
      ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.lineTo(r[0],r[1])
      ctx.closePath();ctx.fillStyle=ctx.strokeStyle=color;ctx.lineWidth=.6;ctx.fill();ctx.stroke()
    }
  }
  function draw(){
    if(!part)return
    if(renderer)renderer.render(scene,camera)
    else paint()
  }
  function fit(){
    if(!part||!w||!h)return
    const [x,y,z]=size
    const aspect=w/h
    let extent
    if(view==='top')extent=Math.max(x/aspect,y)
    else if(view==='side')extent=Math.max(x/aspect,z)
    else if(view==='bed')extent=256*Math.max(1,1/aspect)
    else extent=Math.max((.83*x+.56*y)/aspect,(.56*x+.83*y)*.68+.77*z)
    const half=extent*.64
    Object.assign(camera,{top:half,bottom:-half,left:-half*aspect,right:half*aspect})
    camera.updateProjectionMatrix()
    draw()
  }
  function setView(name){
    if(!part)return
    view=name
    controls.target.set(0,0,size[2]/2)
    camera.position.copy(controls.target).add(new T.Vector3(...({
      top:[0,-.001,750],side:[0,-750,0],iso:[360,-540,510],bed:[0,-.001,750]
    })[name]))
    grid.visible=border.visible=name!=='side'
    camera.zoom=1
    controls.update()
    label.textContent=name==='bed'?'A1 · 256 × 256 mm':name==='side'?'Front · X / Z':'Grid · 8 mm'
    fit()
  }
  function load(buffer,info){
    const geometry=loader.parse(buffer)
    if(part){
      scene.remove(part,edges)
      part.geometry.dispose()
      edges.geometry.dispose()
    }
    part=new T.Mesh(geometry,partMat)
    edges=new T.LineSegments(new T.EdgesGeometry(geometry,28),edgeMat)
    scene.add(part,edges)
    size=info.size_mm
    setView(view)
  }
  controls.addEventListener('change',draw)
  new ResizeObserver(resize).observe(canvas)
  resize()
  return {load,setView}
}
