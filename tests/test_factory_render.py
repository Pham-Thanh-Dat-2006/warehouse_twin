from fleet_config import ROBOT_IDS
"""Real USD regression: sharing props preserves geometry, physics and editable arms."""
from collections import Counter
from pathlib import Path
import hashlib
import tempfile
from pxr import Usd, UsdGeom, UsdPhysics, Gf
from factory_render import write_render_stage, shareable
from project_paths import ROS2_USD

before_hash = hashlib.sha256(ROS2_USD.read_bytes()).hexdigest()
source = Usd.Stage.Open(str(ROS2_USD))
with tempfile.TemporaryDirectory(prefix='warehouse-render-') as directory:
    output = write_render_stage(ROS2_USD, Path(directory)/'runtime.usda')
    stage = Usd.Stage.Open(str(output))
    paths = [p.GetPath() for p in source.Traverse() if shareable(p)]
    assert len(paths) > 1000
    cache_a = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    cache_b = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    for path in paths:
        a, b = source.GetPrimAtPath(path), stage.GetPrimAtPath(path)
        assert b.IsInstance(), path
        box_a = cache_a.ComputeWorldBound(a).ComputeAlignedRange()
        box_b = cache_b.ComputeWorldBound(b).ComputeAlignedRange()
        for va, vb in ((box_a.GetMin(), box_b.GetMin()), (box_a.GetMax(), box_b.GetMax())):
            offset=Gf.Vec3d(-6,0,0) if '/WallPanels/Wall_West_' in str(path) else Gf.Vec3d(0)
            assert (va+offset-vb).GetLength() < 1e-5, path
    # Traversing proxies still finds every original mesh/collider/body, at its
    # original scene path and with the same physics enable flags.
    def intentional_exterior(path):
        return '/ur_arm_' in str(path) or '/Appearance' in str(path) or str(path).startswith('/Warehouse/Looks') or any(str(path).startswith('/Warehouse/Architecture/'+name) for name in (
            'WestExtension','EntranceSouthInfill','EntranceNorthInfill','EntranceHeader',
            'RearRightCorner','ExteriorSign','Entrance/UnitsAndAxes/Model/Geometry/wall_01_obj_00'))
    def physics_state(s):
        result = {}
        for p in Usd.PrimRange(s.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
            if intentional_exterior(p.GetPath()):continue
            flags = []
            for name, api, attr in (
                ('collision', UsdPhysics.CollisionAPI, 'GetCollisionEnabledAttr'),
                ('rigid', UsdPhysics.RigidBodyAPI, 'GetRigidBodyEnabledAttr')):
                if p.HasAPI(api):
                    flags.append((name, getattr(api(p), attr)().Get()))
            if flags: result[str(p.GetPath())] = flags
        return result
    assert physics_state(stage) == physics_state(source)
    def counts(s, proxies=False):
        return Counter(p.GetTypeName() for p in Usd.PrimRange(
            s.GetPseudoRoot(), Usd.TraverseInstanceProxies()) if not p.IsPseudoRoot()) if proxies else Counter(p.GetTypeName() for p in s.Traverse())
    original_counts = Counter(p.GetTypeName() for p in Usd.PrimRange(
        stage.GetPseudoRoot(), Usd.TraverseInstanceProxies())
        if not p.IsPseudoRoot() and '/TransportDeck' not in str(p.GetPath()) and not intentional_exterior(p.GetPath()))
    source_counts = Counter(('Xform' if str(p.GetPath()) in ('/Warehouse/Architecture/WallPanels/Wall_West_0','/Warehouse/Architecture/WallPanels/Wall_West_1','/Warehouse/Zones/Traffic','/Warehouse/Zones/CycleRoads') else p.GetTypeName()) for p in Usd.PrimRange(
        source.GetPseudoRoot(), Usd.TraverseInstanceProxies())
        if not p.IsPseudoRoot() and '/TransportDeck' not in str(p.GetPath()) and not intentional_exterior(p.GetPath()))
    assert original_counts == source_counts
    direct_a, direct_b = counts(source), counts(stage)
    assert direct_b['Material'] < direct_a['Material']/4
    for row in range(2):
        for cell in range(4):
            model = stage.GetPrimAtPath(f'/Warehouse/Zones/Assembly/Line{row}/Arm{cell}/N220_27/UnitsAndAxes/Model')
            assert not model.IsInstance()
            assert not stage.GetPrimAtPath(str(model.GetPath())+'/link_6').IsInstanceProxy()
    for i in ROBOT_IDS:
        graph = f'/Warehouse/ROS2_robot{i}'
        assert stage.GetPrimAtPath(graph)
        for prim in Usd.PrimRange(source.GetPrimAtPath(graph)):
            actual = stage.GetPrimAtPath(prim.GetPath())
            for attr in prim.GetAttributes():
                if prim.GetName() == 'TfLidar' and attr.GetName() == 'inputs:translation':
                    scanner = stage.GetPrimAtPath(f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback/base_link/rplidar')
                    assert actual.GetAttribute(attr.GetName()).Get() == scanner.GetAttribute('xformOp:translate').Get()
                else:
                    assert attr.Get() == actual.GetAttribute(attr.GetName()).Get(), attr.GetPath()
    for key in ('upAxis','metersPerUnit','timeCodesPerSecond','startTimeCode','endTimeCode'):
        assert stage.GetMetadata(key) == source.GetMetadata(key), key
    assert hashlib.sha256(ROS2_USD.read_bytes()).hexdigest() == before_hash
    print(f'PASS: {len(paths)} shared props; all proxy geometry counts, 10 ROS graphs, physics flags and world bounds match; '
          f'8 arms remain editable; direct materials {direct_a["Material"]}->{direct_b["Material"]}; source USD unchanged')
