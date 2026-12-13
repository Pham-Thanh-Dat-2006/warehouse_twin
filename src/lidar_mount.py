"""Place the Ridgeback scanner clear of its chassis, with matching ROS TF."""
from pxr import Gf, Usd, UsdGeom


def mount_lidar(stage, robot_id, xyz=None):
    base = f'/Warehouse/Robots/Ridgeback_{robot_id:02d}/ridgeback/base_link'
    scanner = stage.GetPrimAtPath(base + '/rplidar')
    if not scanner:
        raise ValueError('Missing scanner: ' + base)
    if xyz is None:
        # Use chassis visuals only: including an already mounted sensor in the
        # bounds would move it farther away on every subsequent build.
        visuals = stage.GetPrimAtPath(base + '/visuals')
        if not visuals:
            raise ValueError('Missing chassis visuals: ' + base)
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        box = bounds.ComputeRelativeBound(visuals, stage.GetPrimAtPath(base)).ComputeAlignedRange()
        lo, hi = box.GetMin(), box.GetMax()
        # Front-right corner, entirely within the chassis footprint.
        # The arm-free deck from agv_deck.configure_deck and scan plane are
        # above the chassis but below the raised cargo shelf, not through it.
        xyz = (hi[0] - .115, lo[1] + .095, hi[2] + .04)
    value = Gf.Vec3d(*xyz)
    xf = UsdGeom.Xformable(scanner)
    # XformCommonAPI.SetTranslate silently fails on the asset's orient stack.
    # Update its existing translate op; retain its rotation and scale.
    op = next((op for op in xf.GetOrderedXformOps()
               if op.GetOpType() == UsdGeom.XformOp.TypeTranslate and not op.IsInverseOp()), None)
    if op is None:
        op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    if not op.Set(value):
        raise RuntimeError('Cannot place scanner: ' + str(scanner.GetPath()))
    tf = stage.GetPrimAtPath(f'/Warehouse/ROS2_robot{robot_id}/TfLidar')
    if tf:
        if not tf.GetAttribute('inputs:translation').Set(value):
            raise RuntimeError('Cannot update LiDAR TF')
    return tuple(value)
