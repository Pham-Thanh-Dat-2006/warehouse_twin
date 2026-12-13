"""CPU USD occupancy export and bounded A* routing; no ROS/Isaac imports at run time."""
import base64,heapq,json,math
from collections import OrderedDict
from pathlib import Path
from project_paths import CONFIG_DIR
NAV_PATH=CONFIG_DIR/'continuous_navigation.json'

class Navigator:
    def __init__(self,data):
        self.data=data;self.step=data['step'];self.origin=tuple(data['origin'])
        self.width=data['width'];self.height=data['height']
        self.blocked=base64.b64decode(data['blocked']);self.cache=OrderedDict();self.by_robot={};self.relaxed=False
    @classmethod
    def load(cls,path=NAV_PATH):
        if not Path(path).exists():raise RuntimeError('Missing continuous navigation map; run run_factory_live.sh first')
        return cls(json.loads(Path(path).read_text()))
    def cell(self,p):return tuple(round((p[k]-self.origin[k])/self.step) for k in (0,1))
    def point(self,p):return tuple(self.origin[k]+p[k]*self.step for k in (0,1))
    def free(self,p):return 0<=p[0]<self.width and 0<=p[1]<self.height and not self.blocked[p[1]*self.width+p[0]]
    def nearest(self,p):
        cell=self.cell(p)
        for radius in range(5):
            candidates=[(cell[0]+x,cell[1]+y) for x in range(-radius,radius+1) for y in range(-radius,radius+1) if self.free((cell[0]+x,cell[1]+y))]
            if candidates:return min(candidates,key=lambda q:math.dist(self.point(q),p))
        raise ValueError('Station inside obstacle: '+str(p))
    def _cost(self,p,q,start,end):
        x,y=self.point(p);dx=q[0]-p[0];dy=q[1]-p[1]
        cost=1.
        if y>=46 and ((24<x<59) or (65<x<99)):
            if dy:return None
            band=max(0,round((y-49)/5.5));direction=1 if band%2==0 else -1
            if dx*direction<0:return None
        access=min(math.dist(p,start),math.dist(p,end))<=20
        if 28<=y<=48 and -4<x<106:
            if dx:
                lanes={29.:1,34.:-1,38.:1,42.:-1,46.:1}
                if y in lanes:
                    if dx*lanes[y]<0:return None
                elif not (access and x<24):return None
            if dy:
                lanes={0.:-1,3.:1,16.:1,20.:-1,48.5:1,52.:-1,60.:1,63.:-1,101.:1,105.:-1}
                if x in lanes:
                    if dy*lanes[x]<0:return None
                elif not (access and x<14):return None
        if 0<y<49 and x<6 and dy:
            if x==0. and dy>0:return None
            if x==3. and dy<0:return None
            if x not in (0.,3.):return None
        if y<31 and 47<x<54 and dy:
            if x not in (48.5,52.) or (x==48.5 and dy<0) or (x==52. and dy>0):return None
        if y<31 and 99<x<107 and dy:
            if x not in (101.,105.) or (x==101. and dy<0) or (x==105. and dy>0):return None
        return cost
    def plan(self,start,end):
        a,b=self.nearest(start),self.nearest(end);key=(a,b)
        if key in self.cache:
            cells=self.cache.pop(key);self.cache[key]=cells
        else:
            queue=[(abs(a[0]-b[0])+abs(a[1]-b[1]),0,a)];distance={a:0};parent={}
            while queue:
                _,g,p=heapq.heappop(queue)
                if g!=distance.get(p):continue
                if p==b:break
                for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
                    q=(p[0]+dx,p[1]+dy)
                    if not self.free(q):continue
                    cost=self._cost(p,q,a,b)
                    if cost is None:
                        if not self.relaxed:continue
                        cost=8.
                    ng=g+cost
                    if ng<distance.get(q,math.inf):
                        distance[q]=ng;parent[q]=p
                        heapq.heappush(queue,(ng+abs(q[0]-b[0])+abs(q[1]-b[1]),ng,q))
            if b not in distance:raise ValueError(f'No safe route: {start} -> {end}')
            cells=[b]
            while cells[-1]!=a:cells.append(parent[cells[-1]])
            cells.reverse();self.cache[key]=cells
            if len(self.cache)>512:self.cache.popitem(last=False)
        path=[tuple(start)]
        coords=[self.point(c) for c in cells]
        for index,p in enumerate(coords):
            if index in (0,len(coords)-1) or (coords[index-1][0]-p[0],coords[index-1][1]-p[1])!=(p[0]-coords[index+1][0],p[1]-coords[index+1][1]):
                if math.dist(path[-1],p)>1e-6:path.append(p)
        if math.dist(path[-1],end)>1e-6:path.append(tuple(end))
        if len(path)==1:path.append(tuple(end))
        return path
    def avoiding(self,points,radius=2.4):
        mask=bytearray(self.blocked);cells=math.ceil(radius/self.step)
        for point in points:
            cx,cy=self.cell(point)
            for yy in range(max(0,cy-cells),min(self.height,cy+cells+1)):
                for xx in range(max(0,cx-cells),min(self.width,cx+cells+1)):
                    if math.dist(self.point((xx,yy)),point)<radius:mask[yy*self.width+xx]=1
        data=dict(self.data);data['blocked']=base64.b64encode(mask).decode();return Navigator(data)
    def mission(self,robot,task,start):
        from fleet_config import STARTS
        if robot not in self.by_robot:
            self.by_robot[robot]=self.avoiding([p for i,p in enumerate(STARTS,1) if i!=robot])
        nav=self.by_robot[robot];source,dest=task['pickup'],task['drop']
        def service_path(a,b):
            if math.dist(a,b)<.3:return nav.plan(a,b)
            from continuous_layout import ASSEMBLY_IN,ASSEMBLY_OUT,PACKING_IN,PACKING_OUT,STAGING_PORTS
            exit_point=None
            for p in ASSEMBLY_IN+ASSEMBLY_OUT:
                if math.dist(a,p)<.5:exit_point=(p[0],p[1]+3.5)
            for p in PACKING_IN:
                if math.dist(a,p)<.5:exit_point=(p[0],p[1]-3.5)
            for p in PACKING_OUT:
                if math.dist(a,p)<.5:exit_point=(101.,p[1]+3.5)
            for p in STAGING_PORTS:
                if math.dist(a,p)<.5:exit_point=(107.,p[1])
            if exit_point and nav.free(nav.cell(exit_point)):
                return [tuple(a),exit_point]+nav.plan(exit_point,b)[1:]
            return nav.plan(a,b)
        return [('pickup',service_path(start,source)),('drop',service_path(source,dest)),('park',service_path(dest,STARTS[robot-1]))]

def export_navigation(stage,path=NAV_PATH):
    from pxr import Usd,UsdGeom,UsdPhysics
    from continuous_layout import RACKS,ASSEMBLY_IN,ASSEMBLY_OUT,PACKING_IN,PACKING_OUT,RECEIVING_PORTS,STAGING_PORTS
    origin=(-12.,-4.);step=.5;width=300;height=176;blocked=bytearray(width*height)
    cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','guide'])
    for p in stage.Traverse():
        name=str(p.GetPath())
        if name.startswith(('/Warehouse/Robots/','/Warehouse/Zones/Forklifts/F0/','/Warehouse/Zones/Forklifts/F1/','/Warehouse/Architecture/Entrance/')) or name.endswith('/CollisionPlane'):continue
        if not p.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False:continue
        box=cache.ComputeWorldBound(p).ComputeAlignedRange()
        if box.IsEmpty() or box.GetMax()[2]<.20 or box.GetMin()[2]>1.3:continue
        lo,hi=box.GetMin(),box.GetMax();margin=1.15
        x0=max(0,math.ceil((lo[0]-margin-origin[0])/step));x1=min(width-1,math.floor((hi[0]+margin-origin[0])/step))
        y0=max(0,math.ceil((lo[1]-margin-origin[1])/step));y1=min(height-1,math.floor((hi[1]+margin-origin[1])/step))
        for y in range(y0,y1+1):blocked[y*width+x0:y*width+x1+1]=b'\1'*(x1-x0+1)
    # Keep traffic around the production islands. Shortcuts between workcells
    # create opposing flows in aisles too narrow for vehicles to pass.
    for lo_x,hi_x in ((6.5,47.),(54.,100.)):
        for y in range(math.ceil((0-origin[1])/step),math.floor((27.5-origin[1])/step)+1):
            x0=math.ceil((lo_x-origin[0])/step);x1=math.floor((hi_x-origin[0])/step)
            blocked[y*width+x0:y*width+x1+1]=b'\1'*(x1-x0+1)
    for yy in range(height):
        for xx in range(width):
            x,y=origin[0]+xx*step,origin[1]+yy*step
            if x<-4.5 or x>118.5 or y<1.5 or y>78.5:blocked[yy*width+xx]=1
    data={'version':1,'origin':origin,'step':step,'width':width,'height':height,'blocked':base64.b64encode(blocked).decode(),'clearance':1.15}
    nav=Navigator(data);racks=[]
    for rack in RACKS:
        port=tuple(rack['port'])
        if nav.free(nav.cell(port)):
            try:nav.plan(RECEIVING_PORTS[0],port);nav.plan(port,ASSEMBLY_IN[0])
            except ValueError:continue
            racks.append(rack)
    if len(racks)<12:raise ValueError(f'Too few accessible rack bays: {len(racks)}')
    for p in ASSEMBLY_IN+ASSEMBLY_OUT+PACKING_IN+PACKING_OUT+RECEIVING_PORTS+STAGING_PORTS:
        if math.dist(nav.point(nav.nearest(p)),p)>.51:raise ValueError('Service point obstructed: '+str(p))
    data['racks']=racks;Path(path).write_text(json.dumps(data,separators=(',',':')))
    print(f'[CONTINUOUS NAV] {len(racks)} accessible rack bays, 2 production + 2 packing lines; static clearance 1.15m',flush=True)
    return data
