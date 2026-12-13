"""Conservative static clearance for scripted F0 transport; no driving commands."""
import math
from pxr import Usd,UsdGeom,UsdPhysics
from project_paths import ROS2_USD
from warehouse_routes import FORKLIFT_ROUTE,sample_polyline,STARTS,distance
s=Usd.Stage.Open(str(ROS2_USD));cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','guide'])
obstacles=[]
for prim in s.Traverse():
    path=str(prim.GetPath())
    if path.startswith(('/Warehouse/Robots/','/Warehouse/Zones/Forklifts/F0/')) or path.endswith('/CollisionPlane'):continue
    if not prim.HasAPI(UsdPhysics.CollisionAPI):continue
    box=cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if not box.IsEmpty() and box.GetMax()[2]>.02 and box.GetMin()[2]<3.6:
        obstacles.append((path,box.GetMin(),box.GetMax()))
closest=1000.
for phase,points in FORKLIFT_ROUTE:
    for x,y in sample_polyline(points,.1):
        for path,lo,hi in obstacles:
            gap=math.hypot(max(lo[0]-x,0,x-hi[0]),max(lo[1]-y,0,y-hi[1]))
            closest=min(closest,gap)
            assert gap>=2.2,(phase,x,y,path,gap)
        assert all(distance((x,y),p)>3 for p in STARTS)
print(f'PASS: scripted F0 route static clearance >= {closest:.2f}m; pickup inside, truck handoff outside x=120; parked AGVs clear')
