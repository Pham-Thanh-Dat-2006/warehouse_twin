"""Isolated one-AGV physics/RTX regression, with empty and loaded cargo shelf.

Requires ROS_DOMAIN_ID=171. Motion commands only target this isolated test robot.
"""
import os
import math
import json
import argparse
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--screenshot')
parser.add_argument('--reproduce-session-overrides', action='store_true',
                    help='Reproduce the old runtime layer that froze rendered arm links')
args = parser.parse_args()
if os.environ.get('ROS_DOMAIN_ID') != '171':
    raise RuntimeError('Use isolated ROS_DOMAIN_ID=171')
from isaacsim.simulation_app import SimulationApp
app = SimulationApp({'headless': True, 'width': 960, 'height': 720,
                     'renderer': 'RaytracedLighting', 'multi_gpu': False})
node = context = executor = None
exit_code = 0
try:
    from isaacsim.core.utils.extensions import enable_extension
    for name in ('omni.graph.action', 'omni.graph.nodes', 'isaacsim.core.nodes',
                 'isaacsim.ros2.bridge', 'isaacsim.sensors.experimental.rtx'):
        enable_extension(name)
    app.update()
    import omni.usd
    import omni.timeline
    import omni.replicator.core as rep
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan, JointState
    from pxr import Usd, UsdUtils, Sdf, UsdGeom, UsdPhysics, UsdLux, Gf
    from project_paths import ROS2_USD, ASSET_MANIFEST
    from agv_deck import configure_deck, CARGO_POSITION, CARGO_SCALE, configure_payload, ARM_JOINTS, STOW_DEGREES
    from lidar_mount import mount_lidar
    source = Usd.Stage.Open(str(ROS2_USD))
    # Re-anchor relative robot/sensor asset paths before copying to an
    # anonymous test stage in a different directory.
    definitions = UsdUtils.FlattenLayerStack(source)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    stage.SetTimeCodesPerSecond(60.)
    UsdGeom.Xform.Define(stage, '/Warehouse/Robots')
    stage.SetDefaultPrim(stage.GetPrimAtPath('/Warehouse'))
    robot_path = '/Warehouse/Robots/Ridgeback_01'
    for path in (robot_path, '/Warehouse/ROS2_robot1', '/World_PhysicsScene'):
        assert Sdf.CopySpec(definitions, path, stage.GetRootLayer(), path)
    xf = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(robot_path))
    xyz = xf.GetXformVectors(Usd.TimeCode.Default())[0]
    xf.SetTranslate(Gf.Vec3d(0, 0, xyz[2]))
    configure_deck(stage, 1, keep_arm=args.reproduce_session_overrides)
    sensor_xyz = mount_lidar(stage, 1)
    if args.reproduce_session_overrides:
        runtime_layer = Sdf.Layer.CreateAnonymous('old_factory_live.usda')
        stage.GetSessionLayer().subLayerPaths.insert(0, runtime_layer.identifier)
        with Usd.EditContext(stage, runtime_layer):
            configure_deck(stage, 1, keep_arm=args.reproduce_session_overrides)
            mount_lidar(stage, 1)
    base = robot_path+'/ridgeback/base_link'
    payload = configure_payload(stage,base+'/FactoryPayload',json.loads(ASSET_MANIFEST.read_text())['assets']['box'])
    for name, position, scale in (
            ('Floor', (0, 0, -.05), (10, 10, .1)),
            ('Wall', (3, 0, .7), (.2, 6, 1.4))):
        cube = UsdGeom.Cube.Define(stage, '/Warehouse/'+name)
        cube.CreateSizeAttr(1.)
        UsdGeom.XformCommonAPI(cube).SetTranslate(Gf.Vec3d(*position))
        UsdGeom.XformCommonAPI(cube).SetScale(Gf.Vec3f(*scale))
        cube.CreateDisplayColorAttr([Gf.Vec3f(.3, .34, .4)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    obstacle = UsdGeom.Cube.Define(stage, '/Warehouse/TestObstacle')
    obstacle.CreateSizeAttr(.16)
    obstacle.CreateDisplayColorAttr([Gf.Vec3f(.9, .25, .1)])
    UsdGeom.XformCommonAPI(obstacle).SetTranslate(Gf.Vec3d(sensor_xyz[0]+.56, sensor_xyz[1], .36))
    obstacle.CreateVisibilityAttr('invisible')
    UsdLux.DomeLight.Define(stage, '/Warehouse/Light').CreateIntensityAttr(1000.)
    camera = UsdGeom.Camera.Define(stage, '/Warehouse/Camera')
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 100.))
    camera.CreateFocalLengthAttr(36.)
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(1.7, -2.3, 1.7), Gf.Vec3d(0, 0, .45), Gf.Vec3d(0, 0, 1)).GetInverse())
    product = rep.create.render_product(str(camera.GetPath()), (960, 720))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach([product])
    app.reset_render_settings()
    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('agv_deck_validation', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    distances = []
    def scan(msg):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min < r < msg.range_max]
        if valid: distances.append(min(valid))
    subscription = node.create_subscription(LaserScan, '/robot1/scan', scan, qos_profile_sensor_data)
    command = node.create_publisher(JointState, '/robot1/joint_command', 10)
    def move(vx, vy, yaw_rate):
        msg = JointState()
        msg.name = ['dummy_base_prismatic_x_joint', 'dummy_base_prismatic_y_joint',
                    'dummy_base_revolute_z_joint']
        msg.velocity = [float(vx), float(vy), float(yaw_rate)]
        command.publish(msg)
    omni.timeline.get_timeline_interface().play()
    def step(count):
        for _ in range(count):
            app.update()
            for _ in range(4): executor.spin_once(timeout_sec=0.)
    step(90)
    from isaacsim.core.prims import SingleArticulation
    robot = SingleArticulation(prim_path=robot_path+'/ridgeback')
    robot.initialize()
    for loaded in (False, True):
        payload.GetVisibilityAttr().Set('inherited' if loaded else 'invisible')
        step(30)
        distances.clear()
        step(120)
        assert len(distances) >= 5, ('Missing RTX scans', loaded, distances)
        assert min(distances) > .50, ('Self return inside APF radius', loaded, min(distances))
        angles = robot.get_joint_positions()
        measured = {name: math.degrees(float(angles[robot.get_dof_index('ur_arm_'+name+'_joint')]))
                    for name in (ARM_JOINTS if args.reproduce_session_overrides else ())}
        print(f'loaded={loaded} min_scan={min(distances):.3f} actual_angles={measured}', flush=True)
        if args.screenshot:
            from PIL import Image
            image = rgb.get_data()
            if image.size: Image.fromarray(image).save(args.screenshot)
        for name, target in zip(ARM_JOINTS if args.reproduce_session_overrides else (), STOW_DEGREES):
            angle = math.degrees(float(angles[robot.get_dof_index('ur_arm_'+name+'_joint')]))
            assert abs(angle-target) < 3., (name, angle, target)
        print(f'PASS loaded={loaded}: {len(distances)} RTX scans, min={min(distances):.3f}m; cargo carrier and LiDAR clear', flush=True)
    # A static joint-angle check cannot detect a rendered link frozen in world
    # space. Drive the same ROS graph used by production and check every link
    # relative to the moving base, including a turn and a Stop/Play reset.
    links = [stage.GetPrimAtPath(robot_path+'/ridgeback/ur_arm_'+name+'_link')
             for name in ('shoulder', 'upper_arm', 'forearm', 'wrist_1', 'wrist_2', 'wrist_3')]
    if not args.reproduce_session_overrides:
        assert robot.num_dof==3,robot.num_dof
        links=[stage.GetPrimAtPath(base+'/TransportDeck/CargoShelf'),payload.GetPrim()]
        assert not any(p.GetName().startswith('ur_arm_') for p in Usd.PrimRange(stage.GetPrimAtPath(robot_path)))
    def link_positions():
        cache = UsdGeom.XformCache()
        inverse = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(base)).GetInverse()
        return [(cache.GetLocalToWorldTransform(link)*inverse).ExtractTranslation() for link in links]
    relative = link_positions()
    initial_base = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(base)).ExtractTranslation()
    worst = 0.
    for vx, vy, yaw_rate, count in ((.6, 0., 0., 90), (0., .4, .35, 90), (0., 0., 0., 60)):
        for _ in range(count):
            move(vx, vy, yaw_rate)
            step(1)
            error = max((current-before).GetLength() for current, before in zip(link_positions(), relative))
            worst = max(worst, error)
            assert error < .04, ('Cargo deck detached from moving AGV', error, vx, vy, yaw_rate)
    final_base = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(base)).ExtractTranslation()
    assert (final_base-initial_base).GetLength() > .5, ('Motion test did not move the chassis', initial_base, final_base)
    print(f'PASS: forward/lateral travel, turning and braking; cargo geometry follows base, max relative drift={worst:.4f}m', flush=True)
    # Return to the origin before the nearby-obstacle check and close-up.
    timeline = omni.timeline.get_timeline_interface()
    timeline.stop()
    step(2)
    timeline.play()
    for _ in range(90):
        move(0., 0., 0.)
        step(1)
    assert max((current-before).GetLength() for current, before in zip(link_positions(), relative)) < .04
    if args.screenshot:
        from PIL import Image
        image = rgb.get_data()
        assert image.size
        Image.fromarray(image).save(args.screenshot)
        print('Preview: '+args.screenshot, flush=True)
    sensor = next(p for p in Usd.PrimRange(stage.GetPrimAtPath(base+'/rplidar')) if p.GetTypeName() == 'OmniLidar')
    sensor_world = UsdGeom.XformCache().GetLocalToWorldTransform(sensor)
    obstacle_position = sensor_world.Transform(Gf.Vec3d(.56, 0, 0))
    UsdGeom.XformCommonAPI(obstacle).SetTranslate(obstacle_position)
    obstacle.GetVisibilityAttr().Set('inherited')
    step(30)
    distances.clear()
    step(60)
    assert distances and .35 < min(distances) < .55, ('Nearby real obstacle not detected', distances)
    print(f'PASS: nearby external obstacle detected at {min(distances):.3f}m; no obstacle masking', flush=True)
except BaseException:
    import traceback
    traceback.print_exc()
    exit_code = 1
finally:
    if executor: executor.shutdown()
    if node: node.destroy_node()
    if context and context.ok(): context.shutdown()
    app.close(exit_code=exit_code)
