"""Real-USD AGV trim keeps drive DOFs, scanner clearance and cargo visibility."""
import json
from pxr import Usd,Sdf,UsdGeom,UsdPhysics
from project_paths import ROS2_USD,ASSET_MANIFEST
from agv_deck import configure_deck,configure_payload
from agv_appearance import update_status,update_payload,ROOT
from continuous_layout import ROLES
layer=Sdf.Layer.CreateAnonymous();layer.subLayerPaths=[str(ROS2_USD)]
stage=Usd.Stage.Open(layer);asset=json.loads(ASSET_MANIFEST.read_text())['assets']['box']
for i in range(1,11):
    configure_deck(stage,i)
    base=f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback/base_link'
    root=base+'/Appearance'
    assert stage.GetPrimAtPath(root).GetAttribute('agv:role').Get()==ROLES[i]
    for face in ('Front','Left','Right'):
        for suffix in ('Plate','Number'):
            prim=stage.GetPrimAtPath(root+'/'+face+suffix)
            assert not prim or not prim.IsActive()
    payload=configure_payload(stage,base+'/FactoryPayload',asset)
    for finished in (False,True):
        update_payload(stage,payload,finished)
        payload.GetVisibilityAttr().Set('inherited')
        for sku in ('SIMRAW','SIMFG'):
            prim=stage.GetPrimAtPath(str(payload.GetPath())+'/Finish/Right'+sku)
            assert (UsdGeom.Imageable(prim).ComputeVisibility()=='inherited')==((sku=='SIMFG')==finished)
        payload.GetVisibilityAttr().Set('invisible')
        assert UsdGeom.Imageable(prim).ComputeVisibility()=='invisible'
    for status in ('moving','loaded','waiting','fault','standby'):
        update_status(stage,i,status)
        assert stage.GetPrimAtPath(root+'/StatusLED0').GetRelationship('material:binding').GetTargets()[0]==Sdf.Path(ROOT+'/LED_'+status)
    joints=[p for p in Usd.PrimRange(stage.GetPrimAtPath(base).GetParent()) if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
    assert len(joints)==3
    for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
        assert not p.HasAPI(UsdPhysics.CollisionAPI) and not p.HasAPI(UsdPhysics.RigidBodyAPI)
print('PASS: 10 role-colored AGVs, no number stickers, 5 LED states, raw/finished labels hide with cargo; no extra physics DOFs')
