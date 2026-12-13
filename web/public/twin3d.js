import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';

const agvRoleColor=id=>id<=2?'#129e87':id<=5?'#1f64c4':id<=8?'#914dcc':'#ef7a1a';
const PRESETS={inbound:{eye:[-26,48,0],target:[1,1,-23],label:'Nhập hàng / cửa trái'},overview:{eye:[95,78,62],target:[63,1,-40],label:'Toàn kho'},left:{eye:[4,16,-40],target:[43,4,-65],label:'Kho trữ trái'},right:{eye:[112,16,-40],target:[82,4,-65],label:'Kho trữ phải'},assembly:{eye:[51,17,8],target:[26,1,-16],label:'Lắp ráp'},packing:{eye:[100,16,8],target:[77,1,-15],label:'Đóng gói'},dock:{eye:[145,23,5],target:[110,2,-30],label:'Dock'}};
const world=v=>new THREE.Vector3(v[0],v[2],-v[1]);
const vec=(x,y,z)=>new THREE.Vector3(x,y,z);
const $=id=>document.getElementById(id);

class WarehouseView {
 constructor(){
  this.host=$('twin-three');this.mini=$('twin-camera');this.ready=false;this.robotMap=new Map();this.armTargets=new Map();this.parcelTargets=new Map();this.labels=[];this.selected=1;this.showLabels=true;this.showPaths=true;this.follow=false;this.pan=false;this.mode='3d';this.frameInterval=1000/24;this.miniInterval=300;this.quality='medium';this.miniPreset='overview';this.batches=new Map();this.mats=new Map();this.dynamicArms=[];this.dynamicParcels=[];this.frameTime=0;this.miniTime=0;this.frameCount=0;this.fpsTime=performance.now();this.fps=0;this.measurePoints=[];this.measureMode=false;
  this.scene=new THREE.Scene();this.scene.background=new THREE.Color('#080e18');this.scene.fog=new THREE.Fog('#080e18',250,480);
  this.camera=new THREE.PerspectiveCamera(34,1,.1,600);this.miniCamera=new THREE.PerspectiveCamera(49,1,.1,600);
  this.renderer=new THREE.WebGLRenderer({antialias:true,alpha:false,powerPreference:'low-power'});this.renderer.setPixelRatio(Math.min(devicePixelRatio,1));this.renderer.setClearColor('#080e18');this.renderer.outputColorSpace=THREE.SRGBColorSpace;this.renderer.toneMapping=THREE.ACESFilmicToneMapping;this.renderer.toneMappingExposure=1.25;this.host.append(this.renderer.domElement);
  this.controls=new OrbitControls(this.camera,this.renderer.domElement);this.controls.enableDamping=true;this.controls.dampingFactor=.1;this.controls.minDistance=8;this.controls.maxDistance=250;this.controls.maxPolarAngle=Math.PI*.48;this.controls.target.set(60,0,-40);
  this.renderer.domElement.setAttribute('aria-label','Kho 3D: kéo để xoay, cuộn để zoom, bấm chọn AGV');this.renderer.domElement.setAttribute('role','img');
  this.overlay=document.createElement('div');this.overlay.className='twin-labels';this.host.append(this.overlay);
  try{this.miniRenderer=new THREE.WebGLRenderer({antialias:false,alpha:false,powerPreference:'low-power'});this.miniRenderer.setPixelRatio(1);this.miniRenderer.outputColorSpace=THREE.SRGBColorSpace;this.miniRenderer.toneMapping=THREE.ACESFilmicToneMapping;this.miniRenderer.toneMappingExposure=1.25;this.mini.append(this.miniRenderer.domElement);}catch(e){this.mini.textContent='Góc quan sát phụ không khả dụng';}
  this.scene.add(new THREE.HemisphereLight(0xc4ddff,0x2c2930,2.0));const light=new THREE.DirectionalLight(0xfff3da,2.5);light.position.set(45,100,50);this.scene.add(light);const rim=new THREE.DirectionalLight(0x7faaf0,1.4);rim.position.set(40,45,-95);this.scene.add(rim);
  this.grid=new THREE.GridHelper(120,48,0x32465a,0x223043);this.grid.position.set(60,.012,-40);this.grid.scale.z=2/3;this.grid.material.transparent=true;this.grid.material.opacity=.35;this.scene.add(this.grid);
  this.flowMarkers=new Map();this.flowGeometry=new THREE.BoxGeometry(.65,.5,.5);this.pathGroup=new THREE.Group();this.scene.add(this.pathGroup);this.armGroup=new THREE.Group();this.scene.add(this.armGroup);
  this.raycaster=new THREE.Raycaster();this.pointer=new THREE.Vector2();this.floorPlane=new THREE.Plane(vec(0,1,0),0);
  let down=null;this.renderer.domElement.addEventListener('pointerdown',e=>down=[e.clientX,e.clientY]);this.renderer.domElement.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>5)return;this.pick(e);});
  new ResizeObserver(()=>this.resize()).observe(this.host);new ResizeObserver(()=>this.resize()).observe(this.mini);
  this.setPreset('overview');this.setMini('overview');this.resize();this.tick=this.tick.bind(this);requestAnimationFrame(this.tick);
 }
 material(color){if(!this.mats.has(color))this.mats.set(color,new THREE.MeshStandardMaterial({color,roughness:.76,metalness:.12}));return this.mats.get(color);}
 cube(x,y,z,w,d,h,color,group=null){const obj={pos:[x,z,-y],scale:[w,h,d]};if(group){const mesh=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),this.material(color));mesh.position.set(...obj.pos);group.add(mesh);return mesh;}if(!this.batches.has(color))this.batches.set(color,[]);this.batches.get(color).push(obj);}
 plateMaterial(text,paper=false){
  const key='plate:'+text+':'+paper;if(this.mats.has(key))return this.mats.get(key);
  const canvas=document.createElement('canvas');canvas.width=256;canvas.height=128;const ctx=canvas.getContext('2d');
  ctx.fillStyle=paper?'#f0f2e8':'#111b28';ctx.fillRect(0,0,256,128);ctx.fillStyle=paper?'#14202d':'#f5f8ff';ctx.font=`bold ${paper?43:92}px sans-serif`;ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(text,128,67);
  const texture=new THREE.CanvasTexture(canvas);texture.colorSpace=THREE.SRGBColorSpace;
  const mat=new THREE.MeshBasicMaterial({map:texture,side:THREE.DoubleSide});this.mats.set(key,mat);return mat;
 }
 meshBox(group,w,h,d,color,x=0,y=0,z=0){const mesh=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),this.material(color));mesh.position.set(x,y,z);group.add(mesh);return mesh;}
 flushBatches(){const geo=new THREE.BoxGeometry(1,1,1),dummy=new THREE.Object3D();for(const [color,items] of this.batches){const mesh=new THREE.InstancedMesh(geo,this.material(color),items.length);for(let i=0;i<items.length;i++){dummy.position.set(...items[i].pos);dummy.scale.set(...items[i].scale);dummy.rotation.set(0,0,0);dummy.updateMatrix();mesh.setMatrixAt(i,dummy.matrix);}mesh.computeBoundingSphere();this.scene.add(mesh);}this.batches.clear();}
 line(points,color,width=1,group=this.scene,dashed=false){const geometry=new THREE.BufferGeometry().setFromPoints(points.map(p=>world(p)));const mat=dashed?new THREE.LineDashedMaterial({color,dashSize:.8,gapSize:.5,transparent:true,opacity:.8}):new THREE.LineBasicMaterial({color,transparent:true,opacity:.8});const line=new THREE.Line(geometry,mat);if(dashed)line.computeLineDistances();group.add(line);return line;}
 addLabel(text,pos,cls='',robot=null){const el=document.createElement(robot?'button':'span');el.className='twin-scene-label '+cls;el.textContent=text;if(robot){el.dataset.robot=robot;el.setAttribute('aria-label','Chọn AGV '+robot);}this.overlay.append(el);const info={el,pos:world(pos),robot};this.labels.push(info);return info;}
 build(geometry){
  if(this.ready)return;this.geometry=geometry;const scene=geometry.scene;if(!scene)throw new Error('Thiếu config/web_scene.json. Cần xuất lại hình học kho.');
  this.cube(60,40,-.22,120,80,.4,'#34404d');this.cube(60,80,5.4,120,.45,10.8,'#202e40');this.cube(-6,6.5,5.4,.45,13,10.8,'#253347');this.cube(-6,49.5,5.4,.45,61,10.8,'#253347');this.cube(-6,16,7.5,.45,6,6.6,'#253347');
  for(let x=0;x<=120;x+=12){this.cube(x,79.6,5.8,.35,.4,11.6,'#354859');if(x<120)this.cube(x+6,79.7,7.3,10,.12,1.6,'#496879');}
  for(let y=0;y<80;y+=10){this.cube(-5.6,y,5.8,.4,.35,11.6,'#354859');this.cube(-5.8,y+5,7.3,.1,8,1.6,'#456271');}
  for(const r of scene.racks){const [x,y,z]=r.center,[w,d,h]=r.size;const floor=z-h/2;const frame='#23526a',beam='#c68032';for(const dx of [-w/2,w/2])for(const dy of [-d/2,d/2])this.cube(x+dx,y+dy,floor+h/2,.12,.13,h,frame);for(let level=0;level<5;level++){const zz=floor+.25+level*(h-.45)/4;this.cube(x,y,zz,w,d,.1,'#3a5865');this.cube(x,y-d/2,zz,w,.14,.18,beam);this.cube(x,y+d/2,zz,w,.14,.18,beam);if(level<4){const bw=(w-.65)/5,bh=(h-.6)/4*.76;for(let j=0;j<5;j++)for(let k=0;k<2;k++){const px=x-w/2+.35+bw*(j+.5),py=y-d/4+k*d/2;this.cube(px,py,zz+bh/2+.12,bw*.88,d*.43,bh,['#b58e61','#cfaa76','#9f7b54'][(j+k+level)%3]);this.cube(px,py,zz+bh+.13,.06,d*.43,.015,'#d7ba88');}}}}
  for(const belt of scene.belts){
   const length=belt.x1-belt.x0,cx=(belt.x0+belt.x1)/2,y=belt.y,top=belt.top;
   this.cube(cx,y,top-.17,length,1.2,.22,'#43565f');this.cube(cx,y,top-.04,length,.95,.08,'#1a2834');
   for(const dy of [-.57,.57])this.cube(cx,y+dy,top+.04,length,.08,.17,'#92a4aa');
   for(let x=belt.x0;x<belt.x1;x+=3)for(const dy of [-.45,.45])this.cube(x,y+dy,(top-.28)/2,.12,.12,top-.28,'#526774');
   for(let x=belt.x0;x<belt.x1;x+=.7)this.cube(x,y,top+.0005,.035,.93,.001,'#526570');
   if(belt.id>2){
    for(const x of [62,75,88]){this.cube(x,y+2.8,.9,2.6,1.2,.2,'#6b7c85');this.cube(x,y+2.8,.43,.15,1,.86,'#425763');for(const dy of [-1,1])this.cube(x,y+dy,1.5,.22,.22,3,'#8b9b9e');this.cube(x,y,3,.4,2.2,.25,'#9aa7a9');}
    const scan=belt.scanner,mid=(scan.x0+scan.x1)/2;
    this.cube(mid,y,top-.04,scan.x1-scan.x0,.95,.08,'#243542');
    for(const [left,right,z] of belt.surfaces||[])if(z>top+.001)this.cube((left+right)/2,y,z-.01,right-left,.9,.02,'#1a2834');
    for(const dy of [-.63,.63])this.cube(mid,y+dy,top+.7,1.6,.14,1.4,'#8195a1');
    this.cube(mid,y,top+1.45,1.6,1.4,.14,'#8195a1');
   }
   for(let j=0;j<13;j++){const group=new THREE.Object3D(),x=belt.x0+1.3+j*2.8;group.position.copy(world([x,y,top+belt.parcel_size[2]/2+.002]));this.dynamicParcels.push({line:belt.id,id:j,mode:'flow',group,target:group.position.clone()});}
  }
  for(const arm of scene.arms){this.cube(...[arm.base[0],arm.base[1],.55],1.2,1.2,1.1,'#485c6c');const links=[];const joints=[];for(let j=0;j<7;j++){const mesh=new THREE.Object3D();links.push(mesh);const joint=new THREE.Object3D();joints.push(joint);}this.dynamicArms.push({id:arm.id,points:arm.points.map(world),target:arm.points.map(world),links,joints});}
  for(const load of scene.loads){const [x,y,z]=load.center,[w,d,h]=load.size;this.cube(x,y,.13,w,d,.2,'#9b7849');for(let k=0;k<3;k++)for(let a=0;a<2;a++)for(let b=0;b<2;b++)this.cube(x+(a-.5)*w*.48,y+(b-.5)*d*.48,.22+(k+.5)*(h-.22)/3,w*.45,d*.45,(h-.22)/3*.95,k%2?'#b38d60':'#c8a372');}
  for(const [x,y] of scene.gantries){for(const dx of [-4.6,4.6]){this.cube(x+dx,y,4.1,.35,.5,8.2,'#cc812f');this.cube(x+dx,y,.2,.8,4,.35,'#bd782e');}this.cube(x,y,8.2,9.5,.5,.5,'#e59a3d');this.cube(x,y,7.7,.8,.8,.5,'#3c5361');this.cube(x,y,5.4,.035,.035,4.4,'#8c969e');}
  for(const [index,[x,y]] of scene.forklifts.entries()){
   if(index<2){const group=new THREE.Group();group.position.copy(world([x,y,0]));this.scene.add(group);
    this.meshBox(group,2.2,1.1,1.4,'#cf8735',0,.6,0);this.meshBox(group,.18,3.6,1.5,'#3f515a',.9,1.8,0);
    for(const z of [-.5,.5])this.meshBox(group,1.8,.1,.15,'#5d6a6f',1.7,.1,z);
    const payload=this.meshBox(group,.8,.7,.7,'#b88b52',1.4,.5,0);payload.visible=false;
    if(index===0)this.forkliftVisual={group,payload};else this.inboundForkliftVisual={group,payload};
   }else{this.cube(x,y,.6,2.2,1.4,1.1,'#cf8735');this.cube(x+.9,y,1.8,.18,1.5,3.6,'#3f515a');this.cube(x+1.7,y,.25,1.8,.15,.2,'#5d6a6f');this.cube(x+1.7,y+.5,.25,1.8,.15,.2,'#5d6a6f');}
  }
  this.cube(-3,40,-.15,6,80,.3,'#34404d');this.cube(-13,16,-.15,18,12,.3,'#34404d');this.cube(8,30,.025,5,4,.025,'#416c60');this.addLabel('NHẬP HÀNG',[8,31,2.4],'zone-green');
  this.westDoor=this.meshBox(this.scene,.18,4.3,5.8,'#8596a5',-7.8,2.25,-16);
  this.cube(113.5,33.5,.025,3,3,.025,'#416c60');this.addLabel('TẬP KẾT',[115,34,2.4],'zone-green');
  for(const y of [9,22]){this.cube(131,y,-.2,22,11,.35,'#222f3b');this.cube(130,y,2.25,14,3.6,4.2,y===9?'#315e82':'#798792');this.cube(139,y,1.85,3.8,3.6,3.4,'#c48342');this.cube(140.92,y,2.65,.05,2.8,1.1,'#315a70');for(const x of [125,133,139])for(const dy of [-1.9,1.9])this.cube(x,y+dy,.65,1.1,.35,1.1,'#141c25');}
  const room=scene.control_room;this.cube(112,69,5,14,18,.4,'#3e5265');this.cube(112,69,9.3,14,18,.3,'#31475a');for(const x of [105,112,119])for(const y of [60,69,78])this.cube(x,y,4.7,.18,.18,9.4,'#4c667a');for(let j=0;j<20;j++)this.cube(101,60+j*.45,.125+j*.25,2,.5,.25,'#526775');const glass=new THREE.Mesh(new THREE.BoxGeometry(14,3.8,18),new THREE.MeshStandardMaterial({color:'#69b0cb',transparent:true,opacity:.13,roughness:.2,depthWrite:false}));glass.position.set(112,7.1,-69);this.scene.add(glass);
  for(const y of [31.5,48.5])this.cube(60,y,.025,116,.13,.02,'#b6a251');for(let y=33;y<48;y+=2.6)for(let x=3;x<118;x+=4.8)this.cube(x,y,.026,1.4,.045,.02,'#556d7d');
  for(const [x,y,label,color] of [[43,49,'NHẬN · A','#4eab8e'],[85,49,'NHẬN · B','#6094c7'],[47,23,'GIAO · A','#4eab8e'],[91,27,'GIAO · B','#6094c7']]){for(const [dx,dy,w,d] of [[0,-1.2,2.4,.07],[0,1.2,2.4,.07],[-1.2,0,.07,2.4],[1.2,0,.07,2.4]])this.cube(x+dx,y+dy,.035,w,d,.02,color);}
  this.flushBatches();
  this.parcelMesh=new THREE.InstancedMesh(new THREE.BoxGeometry(.85,.65,.7),this.material('#cca570'),52);
  this.parcelTape=new THREE.InstancedMesh(new THREE.BoxGeometry(.045,.012,.705),this.material('#e0c28e'),52);
  this.armMesh=new THREE.InstancedMesh(new THREE.CylinderGeometry(.14,.2,1,7),this.material('#d49142'),56);
  this.jointMesh=new THREE.InstancedMesh(new THREE.SphereGeometry(.21,7,5),this.material('#d8a35e'),56);
  for(const mesh of [this.parcelMesh,this.parcelTape,this.armMesh,this.jointMesh]){mesh.frustumCulled=false;mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);this.scene.add(mesh);}
  this.instanceDummy=new THREE.Object3D();
  for(const [text,p,cls] of [['KHO TRỮ · TRÁI',[40,65,10.5],'zone-blue'],['KHO TRỮ · PHẢI',[82,65,10.5],'zone-violet'],['LẮP RÁP',[24,16,4.7],'zone-green'],['ĐÓNG GÓI',[77,15,4.7],'zone-blue'],['DOCK',[120,35,6],'zone-orange'],['PHÒNG ĐIỀU KHIỂN',[112,69,10.8],'zone-cyan']])this.addLabel(text,p,cls);
  for(let i=1;i<=Object.keys(geometry.robots).length;i++)this.addRobot(i,geometry.robots[i].start);
  this.ready=true;this.resize();$('three-loading').hidden=true;
 }
 addRobot(id,start){
  const group=new THREE.Group();group.position.copy(world([start[0],start[1],0]));this.scene.add(group);
  const body=this.meshBox(group,1.05,.32,.8,agvRoleColor(id),0,.38,0);
  this.meshBox(group,1.05,.08,.82,'#c1d0d7',0,.58,0);
  for(const x of [-.34,.34])for(const z of [-.44,.44]){const wheel=new THREE.Mesh(new THREE.CylinderGeometry(.18,.18,.1,10),this.material('#141a23'));wheel.rotation.x=Math.PI/2;wheel.position.set(x,.2,z);group.add(wheel);}
  this.meshBox(group,.86,.03,.70,'#647585',0,.61,0);this.meshBox(group,.08,.04,.08,'#161e27',.35,.64,.30);
  for(const side of [-1,1])for(const x of [-.34,.34])this.meshBox(group,.10,.018,.006,'#edf5ff',x,.28,side*.414);
  const leds=[];for(const z of [-.27,.27])leds.push(this.meshBox(group,.006,.025,.10,'#86bbd7',.533,.515,z));
  const payload=this.meshBox(group,.80,.65,.64,'#cda16a',0,.955,0);payload.visible=false;
  this.meshBox(payload,.075,.003,.642,'#b48a50',0,.326,0);
  const cargoLabels=[];
  for(const side of [-1,1]){this.meshBox(payload,.075,.65,.002,'#b48a50',0,0,side*.321);const label=new THREE.Mesh(new THREE.PlaneGeometry(.29,.15),this.plateMaterial('SIM-RAW',true));label.position.set(.18,.05,side*.323);if(side<0)label.rotation.y=Math.PI;payload.add(label);cargoLabels.push(label);}
  const halo=new THREE.Mesh(new THREE.RingGeometry(1.1,1.25,32),new THREE.MeshBasicMaterial({color:agvRoleColor(id),transparent:true,opacity:.8,side:THREE.DoubleSide}));halo.rotation.x=-Math.PI/2;halo.position.y=.04;group.add(halo);
  group.userData.robot=id;group.traverse(p=>p.userData.robot=id);
  const label=this.addLabel('AGV-'+String(id).padStart(2,'0'),[...start,1.9],'robot-tag',id);
  this.robotMap.set(id,{group,body,payload,leds,cargoLabels,halo,label,target:group.position.clone(),angle:0,online:false});
 }
 update(state,geometry,selected){if(!geometry)return;if(!this.ready)this.build(geometry);this.state=state;this.selected=selected;
  for(const r of state.robots){const item=this.robotMap.get(r.id);if(r.pose){item.target.copy(world([r.pose.x,r.pose.y,0]));item.angle=r.pose.yaw;}item.online=r.online;item.payload.visible=Boolean(r.loaded);item.body.material=this.material(r.online?agvRoleColor(r.id):'#66717d');const light=state.master?.fault?'#ff100a':r.traffic_wait||state.master?.held?'#ff8c08':r.loaded?'#0df266':r.active?'#0d73ff':'#b3cce6';for(const led of item.leds)led.material=this.material(light);const sku=['transfer','shipping'].includes(r.task?.leg)?'SIM-FG':'SIM-RAW';for(const label of item.cargoLabels)label.material=this.plateMaterial(sku,true);item.label.el.classList.toggle('stale',!r.online);item.label.el.classList.toggle('selected',r.id===selected);item.halo.material.opacity=r.id===selected?1:(r.online ? .45 : .16);}
  if(state.connection.production){for(const belt of state.production?.belts||[])for(const p of belt.parcels||[]){const item=this.dynamicParcels.find(v=>v.line===belt.id&&v.id===p.id);if(item&&Array.isArray(p.position)&&p.position.length===3){item.target.copy(world(p.position));item.mode=p.mode;item.group.visible=p.visible!==false;}}
   for(const a of state.production?.arms||[]){const item=this.dynamicArms.find(x=>x.id===a.id);if(item&&a.points?.length>1)item.target=a.points.map(world);}}
  const forklift=state.flow?.forklift||state.production?.forklift;
  if(forklift&&this.forkliftVisual){this.forkliftVisual.group.position.copy(world([...forklift.position,0]));this.forkliftVisual.group.rotation.y=forklift.yaw;this.forkliftVisual.payload.visible=forklift.loaded;}
  const inbound=forklift?.inbound;
  if(this.inboundForkliftVisual){this.inboundForkliftVisual.group.visible=Boolean(inbound);if(inbound){this.inboundForkliftVisual.group.position.copy(world([...inbound.position,0]));this.inboundForkliftVisual.group.rotation.y=inbound.yaw;this.inboundForkliftVisual.payload.visible=inbound.loaded;}}
  if(this.westDoor){const fraction=state.flow?.door_open||0;this.westDoor.scale.y=1-.98*fraction;this.westDoor.position.y=4.4-2.15*this.westDoor.scale.y;}
  const seen=new Set();
  for(const m of state.production?.flow_markers||[]){
   seen.add(m.batch_id);let mesh=this.flowMarkers.get(m.batch_id);
   if(!mesh){mesh=new THREE.Mesh(this.flowGeometry,this.material('#b88b52'));this.flowMarkers.set(m.batch_id,mesh);this.scene.add(mesh);}
   mesh.position.copy(world(m.position));mesh.visible=true;
  }
  for(const [id,mesh] of this.flowMarkers)if(!seen.has(id)){this.scene.remove(mesh);this.flowMarkers.delete(id);}
  this.updatePaths();
 }
 clearGroup(group){for(const item of [...group.children]){group.remove(item);item.geometry?.dispose();if(item.material instanceof THREE.Material)item.material.dispose();}}
 updatePaths(){if(!this.ready)return;this.clearGroup(this.pathGroup);if(!this.showPaths||!this.state)return;const ids=this.selected?[this.selected]:this.state.robots.filter(r=>r.active).map(r=>r.id);for(const id of ids){const r=this.state.robots.find(x=>x.id===id),routes=r?.route||(this.state.flow?.continuous?{}:this.state.flow?this.geometry.robots[id].flow_routes:this.geometry.robots[id].routes);const names=r?.active&&routes[r.phase]?[r.phase]:['pickup','drop','park'];for(const name of names.filter(n=>routes[n]))this.line(routes[name].map(p=>[p[0],p[1],.08]),id<=(this.geometry?.fleet?.left_count||5)?'#399ff4':'#ad80ef',1,this.pathGroup,true);}}
 setPreset(name){const preset=PRESETS[name]||PRESETS.overview;this.camera.position.set(...preset.eye);this.controls.target.set(...preset.target);this.controls.update();this.camera.zoom=Math.min(1,this.camera.aspect/1.85);this.camera.updateProjectionMatrix();this.follow=false;}
 setMini(name){this.miniPreset=name;const p=PRESETS[name]||PRESETS.overview;this.miniCamera.position.set(...p.eye);this.miniCamera.lookAt(...p.target);$('camera-caption').textContent=p.label+' · mô hình 3D';document.querySelectorAll('[data-mini-camera]').forEach(b=>b.classList.toggle('active',b.dataset.miniCamera===name));}
 setMode(name){this.mode=name;this.host.hidden=name!=='3d';this.resize();}
 setLabels(show){this.showLabels=show;this.overlay.hidden=!show;}
 setPaths(show){this.showPaths=show;this.updatePaths();}
 setQuality(value){this.quality=value;const ratio=value==='low' ? .65 : value==='high'?Math.min(devicePixelRatio,1.5):Math.min(devicePixelRatio,1);this.renderer.setPixelRatio(ratio);this.frameInterval=1000/(value==='low'?15:value==='high'?30:24);this.miniInterval=value==='low'?700:300;this.resize();}
 setPan(show){this.pan=show;this.controls.mouseButtons.LEFT=show?THREE.MOUSE.PAN:THREE.MOUSE.ROTATE;}
 resize(){const w=this.host.clientWidth,h=this.host.clientHeight;if(w&&h){this.renderer.setSize(w,h,false);this.camera.aspect=w/h;this.camera.zoom=Math.min(1,this.camera.aspect/1.85);this.camera.updateProjectionMatrix();}if(this.miniRenderer){const mw=this.mini.clientWidth,mh=this.mini.clientHeight;if(mw&&mh){this.miniRenderer.setSize(mw,mh,false);this.miniCamera.aspect=mw/mh;this.miniCamera.updateProjectionMatrix();}}}
 pick(event){if(!this.ready)return;const r=this.renderer.domElement.getBoundingClientRect();this.pointer.set((event.clientX-r.left)/r.width*2-1,-(event.clientY-r.top)/r.height*2+1);this.raycaster.setFromCamera(this.pointer,this.camera);
  if(this.measureMode){const p=new THREE.Vector3();if(this.raycaster.ray.intersectPlane(this.floorPlane,p)&&p.x>=0&&p.x<=120&&p.z<=0&&p.z>=-80){if(this.measurePoints.length===2){this.scene.remove(this.measureLine);this.measureLine.geometry.dispose();this.measureLine.material.dispose();this.measurePoints=[];}this.measurePoints.push(p.clone());if(this.measurePoints.length===2){const a=this.measurePoints[0],b=this.measurePoints[1];this.measureLine=this.line([[a.x,-a.z,.13],[b.x,-b.z,.13]],'#ffd166');$('measure-value').textContent=a.distanceTo(b).toFixed(2)+' m';}}return;}
  const hits=this.raycaster.intersectObjects([...this.robotMap.values()].map(r=>r.group),true);if(hits.length)window.dispatchEvent(new CustomEvent('warehouse:select',{detail:Number(hits[0].object.userData.robot)}));
 }
 focus(){const r=this.robotMap.get(this.selected);if(!r)return;this.controls.target.copy(r.group.position).add(vec(0,.5,0));this.camera.position.copy(r.group.position).add(vec(9,8,11));this.controls.update();}
 screenshot(){this.renderer.render(this.scene,this.camera);const a=document.createElement('a');a.download='warehouse-twin-3d.png';a.href=this.renderer.domElement.toDataURL('image/png');a.click();}
 debug(){return{ready:this.ready,robots:[...this.robotMap].map(([id,r])=>({id,x:r.target.x,y:-r.target.z,online:r.online})),racks:this.geometry?.scene?.racks.length,armChains:this.dynamicArms.length,parcels:this.dynamicParcels.length,drawCalls:this.renderer.info.render.calls,geometries:this.renderer.info.memory.geometries,fps:this.fps,mode:this.mode,quality:this.quality};}
 tick(now){requestAnimationFrame(this.tick);if(now-this.frameTime<this.frameInterval||document.hidden||document.body.dataset.page!=='overview')return;this.frameTime=now;if(this.ready){for(const [id,r] of this.robotMap){r.group.position.lerp(r.target,.28);r.group.rotation.y+=Math.atan2(Math.sin(r.angle-r.group.rotation.y),Math.cos(r.angle-r.group.rotation.y))*.28;r.label.pos.copy(r.group.position).add(vec(0,2,0));}
   for(const p of this.dynamicParcels){p.group.position.lerp(p.target,.3);if(p.mode!=='carried')p.group.position.y=p.target.y;}
   const up=vec(0,1,0);for(const arm of this.dynamicArms){while(arm.points.length<arm.target.length)arm.points.push(arm.target[arm.points.length].clone());for(let j=0;j<arm.target.length;j++)arm.points[j].lerp(arm.target[j],.28);for(let j=0;j<arm.links.length;j++){const a=arm.points[j],b=arm.points[j+1],mesh=arm.links[j],joint=arm.joints[j];mesh.visible=Boolean(a&&b);joint.visible=Boolean(a);if(a)joint.position.copy(a);if(a&&b){const delta=b.clone().sub(a),length=delta.length();mesh.position.copy(a).add(b).multiplyScalar(.5);mesh.scale.set(1,Math.max(.02,length),1);if(length>.0001)mesh.quaternion.setFromUnitVectors(up,delta.normalize());}}}
   if(this.follow&&this.selected){const r=this.robotMap.get(this.selected);if(r){const next=r.group.position.clone().add(vec(0,.5,0)),delta=next.sub(this.controls.target).multiplyScalar(.12);this.controls.target.add(delta);this.camera.position.add(delta);}}
  }if(this.ready){const dummy=this.instanceDummy;for(let i=0;i<this.dynamicParcels.length;i++){const p=this.dynamicParcels[i];dummy.position.copy(p.group.position);dummy.scale.setScalar(p.group.visible?1:0);dummy.quaternion.identity();dummy.updateMatrix();this.parcelMesh.setMatrixAt(i,dummy.matrix);dummy.position.y+=.328;dummy.updateMatrix();this.parcelTape.setMatrixAt(i,dummy.matrix);}for(const arm of this.dynamicArms)for(let j=0;j<7;j++){const link=arm.links[j],joint=arm.joints[j],index=(arm.id-1)*7+j;dummy.position.copy(link.position);dummy.quaternion.copy(link.quaternion);dummy.scale.copy(link.scale);if(!link.visible)dummy.scale.setScalar(0);dummy.updateMatrix();this.armMesh.setMatrixAt(index,dummy.matrix);dummy.position.copy(joint.position);dummy.quaternion.identity();dummy.scale.setScalar(joint.visible?1:0);dummy.updateMatrix();this.jointMesh.setMatrixAt(index,dummy.matrix);}for(const mesh of [this.parcelMesh,this.parcelTape,this.armMesh,this.jointMesh])mesh.instanceMatrix.needsUpdate=true;}
  this.controls.update();if(this.mode==='3d'){this.renderer.render(this.scene,this.camera);for(const label of this.labels){const p=label.pos.clone().project(this.camera);label.el.style.display=this.showLabels&&p.z<1&&p.z>-1&&Math.abs(p.x)<1.1&&Math.abs(p.y)<1.1?'':'none';label.el.style.transform=`translate(-50%,-100%) translate(${(p.x*.5+.5)*this.host.clientWidth}px,${(-p.y*.5+.5)*this.host.clientHeight}px)`;}}
  if(this.miniRenderer&&now-this.miniTime>this.miniInterval){this.miniRenderer.render(this.scene,this.miniCamera);this.miniTime=now;}
  this.frameCount++;if(now-this.fpsTime>1000){this.fps=Math.round(this.frameCount*1000/(now-this.fpsTime));this.frameCount=0;this.fpsTime=now;$('view-performance').textContent=`${this.mode==='3d'?this.fps+' FPS · WEBGL':'BẢN ĐỒ 2D'} · ${this.state?.mode==='demo'?'DEMO':'ROS'}`;}
 }
}
try{window.KhoTwin3D=new WarehouseView();window.dispatchEvent(new Event('warehouse:3d-ready'));}catch(error){console.error('3D viewport:',error);$('three-loading').textContent='Không khởi tạo được WebGL. Chọn Bản đồ 2D để tiếp tục.';window.dispatchEvent(new CustomEvent('warehouse:3d-error',{detail:error.message}));}
