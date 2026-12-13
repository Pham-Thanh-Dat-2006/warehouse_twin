"""Regression for the orient-stack failure that left scanners inside the AGVs."""
import hashlib
from pxr import Gf, Usd, UsdGeom, UsdPhysics, Sdf
from fleet_config import ROBOT_IDS
from lidar_mount import mount_lidar
from agv_deck import configure_deck,configure_payload,CARGO_POSITION,CARGO_SCALE
from project_paths import ROS2_USD,ASSET_MANIFEST
import json

digest = hashlib.sha256(ROS2_USD.read_bytes()).hexdigest()
layer = Sdf.Layer.CreateAnonymous()
layer.subLayerPaths = [str(ROS2_USD)]
stage = Usd.Stage.Open(layer)
for robot_id in ROBOT_IDS:
    world = configure_deck(stage, robot_id)
    repeated = configure_deck(stage, robot_id)
    assert all(Gf.IsClose(matrix, repeated[path], 1e-8) for path, matrix in world.items())
    root = f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback/base_link'
    scanner = stage.GetPrimAtPath(root+'/rplidar')
    xf = UsdGeom.Xformable(scanner)
    old_ops = [op.GetOpName() for op in xf.GetOrderedXformOps()]
    orientation = scanner.GetAttribute('xformOp:orient').Get()
    xyz = mount_lidar(stage, robot_id)
    assert .30 < xyz[0] < .40 and -.35 < xyz[1] < -.25 and .32 < xyz[2] < .36, xyz
    assert (xf.GetLocalTransformation().ExtractTranslation()-Gf.Vec3d(*xyz)).GetLength() < 1e-8
    assert [op.GetOpName() for op in xf.GetOrderedXformOps()] == old_ops
    assert scanner.GetAttribute('xformOp:orient').Get() == orientation
    assert mount_lidar(stage, robot_id) == xyz, 'Mount drifts on repeated application'
    tf = stage.GetPrimAtPath(f'/Warehouse/ROS2_robot{robot_id}/TfLidar')
    assert tf.GetAttribute('inputs:translation').Get() == Gf.Vec3d(*xyz)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    base = stage.GetPrimAtPath(root)
    chassis = bounds.ComputeRelativeBound(stage.GetPrimAtPath(root+'/visuals'), base).ComputeAlignedRange()
    scanner_box = bounds.ComputeRelativeBound(scanner, base).ComputeAlignedRange()
    for axis in (0, 1):
        assert scanner_box.GetMin()[axis] >= chassis.GetMin()[axis]
        assert scanner_box.GetMax()[axis] <= chassis.GetMax()[axis]
    assert scanner_box.GetMin()[2] > chassis.GetMax()[2], 'Sensor intersects chassis'
    shelf = bounds.ComputeRelativeBound(stage.GetPrimAtPath(root+'/TransportDeck/CargoShelf'), base).ComputeAlignedRange()
    assert xyz[2]+.015 < shelf.GetMin()[2] < shelf.GetMax()[2] <= CARGO_POSITION[2]+1e-6
    arm_root = stage.GetPrimAtPath(root).GetParent()
    assert not any(p.GetName().startswith('ur_arm_') for p in Usd.PrimRange(arm_root))
    drive_joints=[p for p in Usd.PrimRange(arm_root) if p.IsA(UsdPhysics.RevoluteJoint) or p.IsA(UsdPhysics.PrismaticJoint)]
    assert len(drive_joints)==3,[str(p.GetPath()) for p in drive_joints]
    payload=configure_payload(stage,root+'/FactoryPayload',json.loads(ASSET_MANIFEST.read_text())['assets']['box'])
    payload.GetVisibilityAttr().Set('inherited')
    bounds.Clear()
    box=bounds.ComputeRelativeBound(payload.GetPrim().GetChild('Units'),base).ComputeAlignedRange()
    assert all(abs(box.GetSize()[i]-CARGO_SCALE[i])<2e-4 for i in range(3)),box
    assert abs(box.GetMin()[2]-CARGO_POSITION[2])<1e-5,box
    for axis in (0,1):
        assert box.GetMin()[axis]>shelf.GetMin()[axis] and box.GetMax()[axis]<shelf.GetMax()[axis]
    assert box.GetMin()[2]>xyz[2]+.04
    decorated=bounds.ComputeRelativeBound(payload.GetPrim(),base).ComputeAlignedRange()
    for axis in (0,1):
        assert decorated.GetMin()[axis]>shelf.GetMin()[axis] and decorated.GetMax()[axis]<shelf.GetMax()[axis]
    assert decorated.GetMin()[2]>xyz[2]+.04
assert hashlib.sha256(ROS2_USD.read_bytes()).hexdigest() == digest
print('PASS: 10 arm-free AGVs retain 3 drive DOFs; centered 80x64x65cm cartons fit decks, clear LiDAR, TF aligned, source unchanged')
