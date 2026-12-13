"""Resize saved warehouse robots/ROS graphs with CPU USD; keep other scene edits.

Clones the existing robot1 and graph template, retargets namespaces/relationships
and removes duplicate clock publishers. Original stages are backed up once.
"""
import shutil
from pathlib import Path
from pxr import Usd,UsdGeom,Sdf,Gf
from fleet_config import ROBOT_IDS,STARTS,FLEET_SIZE
from project_paths import ENVIRONMENT_USD,ROS2_USD

ROBOT='/Warehouse/Robots/Ridgeback_01'
GRAPH='/Warehouse/ROS2_robot1'


def resize(path,ros=False):
    path=Path(path);backup=path.with_name(path.name+'.before_10agv.bak')
    if not backup.exists():shutil.copy2(path,backup)
    stage=Usd.Stage.Open(str(path));layer=stage.GetRootLayer()
    template=Sdf.Layer.CreateAnonymous('fleet_template.usda')
    Sdf.CreatePrimInLayer(template,'/Warehouse/Robots')
    assert Sdf.CopySpec(layer,ROBOT,template,ROBOT)
    if ros:assert Sdf.CopySpec(layer,GRAPH,template,GRAPH)
    z=UsdGeom.XformCommonAPI(stage.GetPrimAtPath(ROBOT)).GetXformVectors(Usd.TimeCode.Default())[0][2]
    for p in list(stage.GetPrimAtPath('/Warehouse/Robots').GetChildren()):
        if p.GetName().startswith('Ridgeback_'):stage.RemovePrim(p.GetPath())
    for p in list(stage.GetPrimAtPath('/Warehouse').GetChildren()):
        if p.GetName().startswith('ROS2_robot'):stage.RemovePrim(p.GetPath())
    for i,(x,y) in zip(ROBOT_IDS,STARTS):
        robot=f'/Warehouse/Robots/Ridgeback_{i:02d}';graph=f'/Warehouse/ROS2_robot{i}'
        assert Sdf.CopySpec(template,ROBOT,layer,robot)
        UsdGeom.XformCommonAPI(stage.GetPrimAtPath(robot)).SetTranslate(Gf.Vec3d(x,y,z))
        if not ros:continue
        assert Sdf.CopySpec(template,GRAPH,layer,graph)
        if i!=1:stage.RemovePrim(graph+'/ClockPub')
        def remap(value):
            return Sdf.Path(str(value).replace(ROBOT,robot).replace(GRAPH+'/',graph+'/'))
        for prim in list(Usd.PrimRange(stage.GetPrimAtPath(robot)))+list(Usd.PrimRange(stage.GetPrimAtPath(graph))):
            for attr in prim.GetAttributes():
                if layer.GetPropertyAtPath(attr.GetPath()) is None:continue
                value=attr.Get()
                if isinstance(value,str):
                    rewritten=value.replace('robot1',f'robot{i}').replace(ROBOT,robot)
                    if rewritten!=value:attr.Set(rewritten)
                elif isinstance(value,Sdf.Path):attr.Set(remap(value))
                connections=attr.GetConnections()
                if connections:attr.SetConnections([remap(p) for p in connections])
            for rel in prim.GetRelationships():
                if layer.GetPropertyAtPath(rel.GetPath()) is None:continue
                targets=rel.GetTargets()
                if targets:rel.SetTargets([remap(p) for p in targets])
    metadata=dict(layer.customLayerData);metadata['mobile_robot_count']=FLEET_SIZE;metadata['fleet_size']=FLEET_SIZE
    layer.customLayerData=metadata
    temporary=path.with_name(path.stem+'.fleet.tmp'+path.suffix)
    assert layer.Export(str(temporary));temporary.replace(path)
    check=Usd.Stage.Open(str(path))
    assert all(check.GetPrimAtPath(f'/Warehouse/Robots/Ridgeback_{i:02d}') for i in ROBOT_IDS)
    if ros:
        for i in ROBOT_IDS:
            graph=f'/Warehouse/ROS2_robot{i}';robot=f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback'
            assert check.GetPrimAtPath(graph+'/WorldPose').GetRelationship('inputs:prim').GetTargets()==[Sdf.Path(robot+'/base_link')]
            assert check.GetPrimAtPath(graph+'/Art').GetAttribute('inputs:robotPath').Get()==robot
            assert check.GetPrimAtPath(graph+'/OdomPub').GetAttribute('inputs:nodeNamespace').Get()==f'robot{i}'
        assert sum(bool(check.GetPrimAtPath(f'/Warehouse/ROS2_robot{i}/ClockPub')) for i in ROBOT_IDS)==1
    print(f'PASS: {path.name}: {FLEET_SIZE} robots'+(' + namespace/TF/lidar graphs' if ros else '')+f'; backup {backup}')

if __name__=='__main__':
    resize(ENVIRONMENT_USD)
    resize(ROS2_USD,ros=True)
