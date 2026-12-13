"""Isolated synthetic demo + headless Chrome QA; no ROS/control publishers."""
import sys,subprocess,os,time,tempfile,json
from pathlib import Path
from urllib.request import urlopen
r=Path(__file__).resolve().parents[1];sys.path.insert(0,str(r/'tests'))
from web_browser_qa import CDP
profile=tempfile.TemporaryDirectory(prefix='warehouse-flow-browser-')
log=open('/tmp/warehouse_flow_browser.log','w')
server=subprocess.Popen(['bash','scripts/run_web.sh','--demo','--port','8093'],cwd=r,stdout=log,stderr=log)
browser=None
try:
 for _ in range(100):
  try:
   with urlopen('http://127.0.0.1:8093/api/state',timeout=1) as response:
    if json.load(response).get('flow'):break
  except Exception:pass
  time.sleep(.1)
 else:raise RuntimeError('Demo server did not start')
 browser=subprocess.Popen(['/opt/google/chrome/google-chrome','--headless=new','--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader','--remote-debugging-port=9233','--no-first-run','--user-data-dir='+profile.name,'http://127.0.0.1:8093'],stdout=log,stderr=log)
 for _ in range(100):
  try:c=CDP('http://127.0.0.1:8093',9233);break
  except Exception:time.sleep(.1)
 else:raise RuntimeError('Browser did not start')
 c.call('Runtime.enable');c.call('Page.enable')
 c.call('Emulation.setDeviceMetricsOverride',{'width':1536,'height':1024,'deviceScaleFactor':1,'mobile':False})
 c.wait('window.warehouseSnapshot?.flow?.continuous===true&&window.warehouseSnapshot.flow.batches.length>=24&&window.KhoTwin3D?.ready===true')
 assert c.js('window.warehouseSnapshot.robots.length===10&&window.KhoTwin3D.robotMap.size===10')
 assert c.js('document.querySelectorAll(".flow-stage").length===7')
 assert c.js('document.querySelectorAll("#flow-batches tr").length>=24')
 assert c.js('document.getElementById("new-order").disabled')
 assert c.js('window.warehouseSnapshot.inventory.length===0')
 assert c.js('window.warehouseSnapshot.production.animation_mode==="continuous"')
 assert c.js('window.KhoTwin3D.dynamicParcels.filter(x=>x.group.visible).length>40'),'Continuous illustrative belts must show cargo'
 c.js('document.querySelector(".flow-lots").open=true;document.querySelector("[data-flow-batch]").click()')
 assert c.js('document.getElementById("detail-dialog").open')
 assert c.js('document.getElementById("detail-body").textContent.includes("SIM-RAW")')
 c.js('document.getElementById("detail-dialog").close()')
 for page in ('production','orders','inventory','fleet','activity','operations','racks','overview'):
  c.js('location.hash='+json.dumps(page));time.sleep(.15)
  assert c.js('document.body.dataset.page==='+json.dumps(page))
 c.js('location.hash="operations"');c.wait('document.querySelectorAll("#operations-kpis .kpi").length===4')
 assert c.js('document.getElementById("operations-note").textContent.includes("Tồn đầu kỳ")')
 assert c.js('document.querySelectorAll(".movement-bin").length===12')
 c.wait('operationsData?.current.received>0&&operationsData?.current.shipped>0')
 assert c.js('document.querySelectorAll("#movement-rows tr").length>1')
 c.js('document.getElementById("movement-filter").value="in";document.getElementById("movement-filter").dispatchEvent(new Event("change"))')
 assert c.js('[...document.querySelectorAll("#movement-rows tr")].every(r=>r.textContent.includes("Nhập kho"))')
 c.js('document.getElementById("movement-filter").value="";document.getElementById("movement-filter").dispatchEvent(new Event("change"))')
 c.screenshot('/tmp/warehouse_operations.png')
 c.js('location.hash="racks"');c.wait('document.querySelectorAll(".rack-tile").length===40')
 assert c.js('document.querySelectorAll(".rack-tile.inactive").length===12')
 c.js('document.getElementById("rack-search").value="B-01-01";document.getElementById("rack-search").dispatchEvent(new Event("input"))')
 assert c.js('document.querySelectorAll(".rack-tile").length===1')
 c.js('document.querySelector(".rack-tile").click()')
 assert c.js('document.getElementById("rack-detail").textContent.includes("B-01-01")')
 c.js('document.getElementById("rack-search").value="";document.getElementById("rack-search").dispatchEvent(new Event("input"))')
 c.screenshot('/tmp/warehouse_racks.png')
 c.call('Emulation.setDeviceMetricsOverride',{'width':390,'height':844,'deviceScaleFactor':1,'mobile':True})
 time.sleep(.3)
 assert c.js('document.documentElement.scrollWidth<=window.innerWidth+1'),'Rack mobile horizontal overflow'
 c.screenshot('/tmp/warehouse_racks_mobile.png')
 c.js('location.hash="operations"');time.sleep(.2)
 assert c.js('document.documentElement.scrollWidth<=window.innerWidth+1'),'Operations mobile horizontal overflow'
 c.call('Emulation.setDeviceMetricsOverride',{'width':1536,'height':1024,'deviceScaleFactor':1,'mobile':False})
 c.js('location.hash="overview"');time.sleep(.2)
 c.js('document.querySelector(".flow-lots").open=false');time.sleep(.3)
 assert c.js('window.warehouseSnapshot.robots.every(r=>r.group===(r.id<=5?"left":"right"))')
 assert c.js('document.getElementById("flow-stock").textContent.includes("Bãi tập kết")')
 assert c.js('window.warehouseSnapshot.robots.every(r=>r.role?.name)')
 assert c.js('window.KhoTwin3D.inboundForkliftVisual.group.visible===true')
 assert c.js('(()=>{const s=structuredClone(window.warehouseSnapshot);s.flow.forklift={position:[117,22],yaw:1.57,loaded:true};s.production.flow_markers=[{batch_id:"qa-pile",stage:"stockpiled",position:[113,33,.45]}];window.KhoTwin3D.update(s,window.warehouseGeometry,1);return window.KhoTwin3D.forkliftVisual.group.position.x===117&&window.KhoTwin3D.forkliftVisual.group.position.z===-22&&window.KhoTwin3D.forkliftVisual.payload.visible&&window.KhoTwin3D.flowMarkers.has("qa-pile")})()')
 c.js('window.KhoTwin3D.update(window.warehouseSnapshot,window.warehouseGeometry,1)')
 c.js('window.KhoTwin3D.setPreset("inbound")');time.sleep(.2)
 c.screenshot('/tmp/warehouse_continuous_inbound.png')
 c.js('window.KhoTwin3D.setPreset("overview")');time.sleep(.2)
 c.screenshot('/tmp/warehouse_flow_desktop.png')
 c.call('Emulation.setDeviceMetricsOverride',{'width':390,'height':844,'deviceScaleFactor':1,'mobile':True})
 time.sleep(.3)
 assert c.js('document.documentElement.scrollWidth<=window.innerWidth+1'),'Mobile horizontal overflow'
 c.screenshot('/tmp/warehouse_flow_mobile.png')
 assert not c.errors,c.errors
 print('PASS: continuous demo, 10 role-based AGVs, two forklifts, opening WIP, lot history, receipts/dispatches, rack search/detail, 8 pages, 3D/mobile, no JS exceptions')
finally:
 for process in (browser,server):
  if process:
   process.terminate()
   try:process.wait(timeout=10)
   except subprocess.TimeoutExpired:process.kill();process.wait()
 log.close()
 profile.cleanup()
