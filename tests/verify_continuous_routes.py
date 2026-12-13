"""Actual USD clearance of both scripted forklifts in the expanded warehouse."""
import math
from pxr import Usd,Sdf,UsdGeom,UsdPhysics
from project_paths import ROS2_USD
from continuous_scene import prepare_scene
from continuous_layout import INBOUND_ROUTE
from warehouse_routes import FORKLIFT_ROUTE,sample_polyline
layer=Sdf.Layer.CreateAnonymous();layer.subLayerPaths=[str(ROS2_USD)]
s=Usd.Stage.Open(layer);prepare_scene(s)
prepared=s.GetRootLayer().ExportToString();prepare_scene(s)
assert s.GetRootLayer().ExportToString()==prepared,'West extension applied twice'
assert abs(UsdGeom.XformCache().GetLocalToWorldTransform(s.GetPrimAtPath('/Warehouse/Architecture/Column_W1')).ExtractTranslation()[0]+5.5)<1e-5
assert not s.GetPrimAtPath('/Warehouse/Architecture/Entrance/UnitsAndAxes/Model/Geometry/wall_01_obj_00').IsActive()
bounds_cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
for name,expected_lo,expected_hi in (
        ('WestExtensionSouth',(-6,-.37,0),(0,.37,11.1)),
        ('WestExtensionNorth',(-6,79.63,0),(0,80.37,11.1)),
        ('EntranceSouthInfill',(-6.37,10,0),(-5.63,13,11.1)),
        ('EntranceNorthInfill',(-6.37,19,0),(-5.63,22,11.1)),
        ('EntranceHeader',(-6.37,13,5.6),(-5.63,19,11.1))):
    prim=s.GetPrimAtPath('/Warehouse/Architecture/'+name)
    assert prim.GetChild('Panel').GetReferences(),name
    r=bounds_cache.ComputeWorldBound(prim).ComputeAlignedRange()
    for actual,expected in ((r.GetMin(),expected_lo),(r.GetMax(),expected_hi)):
        assert all(abs(actual[i]-expected[i])<1e-4 for i in range(3)),(name,actual,expected)
print('PASS: matching corner/infill panels; real 6m wide, 5.6m high entrance opening; idempotent overlay')
for path in ('/Warehouse/Zones/Traffic','/Warehouse/Zones/CycleRoads'):
    prim=s.GetPrimAtPath(path)
    if prim:assert UsdGeom.Imageable(prim).ComputeVisibility()=='invisible',path
letters=s.GetPrimAtPath('/Warehouse/Architecture/ExteriorSign/Letters')
assert letters.GetAttribute('sign:text').Get()=='SR-L Tech Lab'
assert len(UsdGeom.Mesh(letters).GetFaceVertexCountsAttr().Get())>100
for name in ('North','East'):
    assert s.GetPrimAtPath('/Warehouse/Architecture/RearRightCorner/'+name+'/Panel')
orientation_cache=UsdGeom.XformCache()
for repaired,neighbor in (
    ('WestExtensionNorth/Panel','WallPanels/Wall_North/Panel19'),
    ('EntranceSouthInfill/Panel','WallPanels/Wall_West_0/Panel00'),
    ('EntranceNorthInfill/Panel','WallPanels/Wall_West_1/Panel00'),
    ('RearRightCorner/North/Panel','WallPanels/Wall_North/Panel19')):
    from pxr import Gf
    def facing(path):
        panel=s.GetPrimAtPath('/Warehouse/Architecture/'+path)
        mesh=next(p for p in Usd.PrimRange(panel) if p.IsA(UsdGeom.Mesh))
        matrix=orientation_cache.GetLocalToWorldTransform(mesh)
        return matrix.TransformDir(Gf.Vec3d(0,1,0)).GetNormalized()
    assert Gf.Dot(facing(repaired),facing(neighbor))>.999,(repaired,neighbor)
print('PASS: added panels face the same way as neighboring wall panels')
print('PASS: rear-right corner panels, exterior vector sign, Isaac route markings hidden')
cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','guide']);obstacles=[]
for p in s.Traverse():
    path=str(p.GetPath())
    if path.startswith(('/Warehouse/Robots/','/Warehouse/Zones/Forklifts/F0/','/Warehouse/Zones/Forklifts/F1/')):continue
    if 'body_entrance_01_obj_00' in path:continue
    if not p.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is False:continue
    r=cache.ComputeWorldBound(p).ComputeAlignedRange()
    if r.IsEmpty() or r.GetMax()[2]<.20 or r.GetMin()[2]>3.6:continue
    obstacles.append((path,r.GetMin(),r.GetMax()))
# SAT overlap between the oriented 4.0 x 1.8 forklift and an axis-aligned collider.
def overlaps(x,y,angle,lo,hi):
    ux,uy=math.cos(angle),math.sin(angle);vx,vy=-uy,ux
    cx,cy=(lo[0]+hi[0])/2,(lo[1]+hi[1])/2;rx,ry=(hi[0]-lo[0])/2,(hi[1]-lo[1])/2
    for ax,ay in ((1,0),(0,1),(ux,uy),(vx,vy)):
        center=abs((cx-x)*ax+(cy-y)*ay)
        half=2.05*abs(ux*ax+uy*ay)+.95*abs(vx*ax+vy*ay)+rx*abs(ax)+ry*abs(ay)
        if center>=half:return False
    return True
for name,route in (('F0',FORKLIFT_ROUTE),('F1',INBOUND_ROUTE)):
    for phase,points in route:
        for a,b in zip(points,points[1:]):
            angle=math.atan2(b[1]-a[1],b[0]-a[0])
            for x,y in sample_polyline([a,b],.15):
                for path,lo,hi in obstacles:
                    assert not overlaps(x,y,angle,lo,hi),(name,phase,x,y,path)
    print(f'PASS: {name} 4m x 1.8m body plus 5cm margin clears actual colliders on every route segment')
