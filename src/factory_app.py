#!/usr/bin/env python3
"""Open the validated ROS2 warehouse with a scripted live-factory layer."""
import argparse
import os
from pathlib import Path
from project_paths import PROJECT_ROOT, ROS2_USD

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--stage',default=str(ROS2_USD))
p.add_argument('--play',action='store_true')
p.add_argument('--headless',action='store_true',help='Run without a GUI viewport; auto Play, observe on the web dashboard')
p.add_argument('--linked-animation',dest='continuous_animation',action='store_false',
               help='Animate only tracked lot cartons; default is continuous illustrative belts/arms')
p.add_argument('--no-ros',action='store_true',help='Standalone animation preview without AGV coupling')
p.add_argument('--quality',choices=('turbo','minimal','fast','quality'),default='quality',
               help='turbo: 640x360 + FXAA; minimal: textured diffuse 640x360; fast: 960x540; quality: realtime path tracing')
args=p.parse_args()
if not os.path.isfile(args.stage):p.error('Stage does not exist: '+args.stage)
from isaacsim.simulation_app import SimulationApp
launch={'headless':args.headless,'disable_viewport_updates':args.headless}
if args.quality in ('turbo','minimal','fast'):
    width,height=(960,540) if args.quality=='fast' else (640,360)
    launch.update(renderer='RaytracedLighting',width=width,height=height,multi_gpu=False)
    if args.quality=='turbo':launch['anti_aliasing']=2  # FXAA instead of DLSS
    if args.quality=='minimal':launch.update(renderer='MinimalRendering',minimal_shading_mode=2,anti_aliasing=2)
print(f'[FACTORY LOAD] Render profile: {args.quality}; '
      f'{launch.get("renderer", "RealTimePathTracing")} '
      f'{launch.get("width",1280)}x{launch.get("height",720)}',flush=True)
app=SimulationApp(launch)
from isaacsim.core.utils.extensions import enable_extension
for name in ('omni.graph.action','omni.graph.nodes','isaacsim.core.nodes',
             'isaacsim.ros2.bridge','isaacsim.sensors.experimental.rtx'):
    enable_extension(name)
app.update()
import omni.usd
import omni.timeline
ctx=omni.usd.get_context()
driver=None
try:
    print('[FACTORY LOAD] Opening '+args.stage,flush=True)
    if not ctx.open_stage(args.stage):raise RuntimeError('Cannot open '+args.stage)
    stage=ctx.get_stage()
    # Opening a USD can replace renderer settings. Reapply the selected profile
    # before the first scene render, as required by SimulationApp's API.
    app.reset_render_settings()
    if stage is None or not stage.GetPrimAtPath('/Warehouse/ROS2_robot1'):
        raise RuntimeError('Opened stage is missing /Warehouse/ROS2_robot1')
    print('[FACTORY LOAD] USD opened',flush=True)
    from factory_startup import set_overview,wait_for_assets
    if not args.headless:
        from omni.kit.viewport.utility import get_active_viewport
        for _ in range(5):app.update()
        viewport=get_active_viewport()
        if viewport is None:raise RuntimeError('No active viewport in Isaac')
        set_overview(stage,viewport)
        if args.quality in ('turbo','minimal','fast'):
            viewport.resolution=(launch['width'],launch['height'])
        print('[FACTORY LOAD] Camera selected: /Warehouse/Camera',flush=True)
    wait_for_assets(app,ctx)
    print('[FACTORY LOAD] Preparing conveyor and arm animation',flush=True)
    from factory_live import start_factory
    driver=start_factory(ros_enabled=not args.no_ros,continuous_animation=args.continuous_animation)
    if args.play or args.headless:omni.timeline.get_timeline_interface().play()
    instruction='Headless, auto Play; run' if args.headless else 'Press Play, then run'
    print(f'[FACTORY] {instruction}: WAREHOUSE_FACTORY=1 bash {PROJECT_ROOT}/scripts/run_warehouse_cycles.sh',flush=True)
    while app.is_running():app.update()
finally:
    if driver is not None:driver.stop()
    app.close()
