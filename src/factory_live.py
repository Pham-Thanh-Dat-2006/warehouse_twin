"""Live scripted factory layer for an already-open Isaac warehouse stage.
No physical gripper/contact solver: Comau uses its real USD joint frames (FK),
cartons follow conveyors/tool transforms, AGV loads follow dispatcher events.
"""
from fleet_config import ROBOT_IDS,FLEET_SIZE,LEFT_COUNT,LEFT_IDS,RIGHT_IDS
import json
import math
import time
import uuid
from pathlib import Path
from project_paths import CONFIG_DIR, ASSET_MANIFEST


def start_factory(stage=None,ros_enabled=True,continuous_animation=False):
    import builtins
    import omni.usd
    import omni.kit.app
    import omni.timeline
    import omni.physics.core
    from pxr import Usd,Sdf,UsdGeom,UsdPhysics,Gf
    import numpy as np
    from factory_cycle_core import create_factory
    from factory_kinematics import forward,angles_at
    from factory_surfaces import measure_belt,support_height,translate_world,CONTACT_GAP

    if getattr(builtins,'warehouse_factory_driver',None):
        builtins.warehouse_factory_driver.stop()
    stage=stage or omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath('/Warehouse/ROS2_robot1'):
        raise RuntimeError('Open warehouse_ros2_ridgeback.usd first')
    missing=[i for i in ROBOT_IDS if not stage.GetPrimAtPath(f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback') or not stage.GetPrimAtPath(f'/Warehouse/ROS2_robot{i}')]
    if missing:raise RuntimeError(f'Expected {FLEET_SIZE} AGVs and ROS graphs; missing IDs {missing}. Update/build the warehouse maps first.')
    plan=json.loads((CONFIG_DIR/'factory_motion_plan.json').read_text())
    manifest=json.loads(ASSET_MANIFEST.read_text())
    def gf(matrix):return Gf.Matrix4d(*np.array(matrix).reshape(-1).tolist())

    class Mover:
        def __init__(self,prim):
            self.prim=prim
            cache=UsdGeom.XformCache()
            self.initial=cache.GetLocalToWorldTransform(prim)
            self.parent_inv=cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
            bound=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render]).ComputeWorldBound(prim).ComputeAlignedRange()
            self.center=bound.GetMidpoint();self.size=bound.GetSize()
            self.local_center=self.initial.GetInverse().Transform(self.center)
            self.last_world=Gf.Matrix4d(self.initial)
            self.op=UsdGeom.Xformable(prim).MakeMatrixXform()
            self.op.Set(self.initial*self.parent_inv)
            for p in Usd.PrimRange(prim):
                if p.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
                if p.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        def set(self,world):
            self.op.Set(world*self.parent_inv);self.last_world=Gf.Matrix4d(world)
        def free(self,x,z=None):
            m=Gf.Matrix4d(self.initial)
            delta=Gf.Vec3d(x-self.center[0],0,0 if z is None else z-self.center[2])
            m.SetTranslateOnly(self.initial.ExtractTranslation()+delta)
            self.set(m);return m
        def planar(self,x,y,yaw):
            origin=Gf.Matrix4d().SetTranslate(Gf.Vec3d(-self.center[0],-self.center[1],0))
            rotate=Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),math.degrees(yaw)))
            target=Gf.Matrix4d().SetTranslate(Gf.Vec3d(x,y,0))
            self.set(self.initial*origin*rotate*target)

        def visible(self,show):UsdGeom.Imageable(self.prim).GetVisibilityAttr().Set('inherited' if show else 'invisible')

    class LiveFactory:
        def __init__(self):
            self.stage=stage;self.root_id=stage.GetRootLayer().identifier
            self.layer=Sdf.Layer.CreateAnonymous('factory_live.usda')
            stage.GetSessionLayer().subLayerPaths.insert(0,self.layer.identifier)
            self.timeline=omni.timeline.get_timeline_interface()
            self.process=None;self.runtime_id=uuid.uuid4().hex;self.route_key=None
            self.continuous_animation=continuous_animation
            self.lines=create_factory(controlled=ros_enabled and not continuous_animation);self.flow_markers={};self.boxes=[];self.arms=[];self.treads=[];self.payloads=[];self.agv_appearance_states={}
            self.belts=[measure_belt(stage,i) for i in range(4)]
            self.failed=False;self.closed=False;self.master=None;self.master_at=0.;self.ros=None
            self.executor=None;self.node=None;self.ros_context=None
            self.pending_dt=0.;self.sim_time=0.;self.physics_steps=0;self.reset_requested=False
            self.render_t=None;self.last_status=0.;self.heartbeat_at=0.
            self.telemetry_at=0.
            self.physics_sub=None;self.timeline_sub=None
            self.processed=0;self.state_dirty=True;self.sub=None;self.window=None
            print('[FACTORY LOAD] Building motion layer (4 lines, 8 arms)',flush=True)
            with Usd.EditContext(stage,self.layer):
                self.setup()
                self.render()
            if ros_enabled:
                print('[FACTORY LOAD] Connecting factory ROS node',flush=True)
                self.setup_ros()
            self.physics_sub=omni.physics.core.get_physics_simulation_interface().subscribe_physics_on_step_events(
                on_update=self.physics_step,pre_step=False,order=0)
            self.timeline_sub=self.timeline.get_timeline_event_stream().create_subscription_to_pop(
                self.timeline_event,name='warehouse-factory-reset')
            self.sub=omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.update,name='warehouse-factory-live')
            print('[FACTORY] Ready: 4 conveyors, 8 Comau pick/place workcells, 10 AGV load displays; scripted motion',flush=True)

        def setup(self):
            root='/Warehouse/FactoryLive'
            UsdGeom.Xform.Define(stage,root)
            for line_id in range(4):
                assembly=line_id<2;row=line_id if assembly else line_id-2
                path=f'/Warehouse/Zones/Assembly/Line{row}/Conveyor' if assembly else f'/Warehouse/Zones/Packing/Line{row}/Belt/Straight'
                y=(10,23)[row] if assembly else (8,21)[row]
                belt=self.belts[line_id]
                if 'scanner' in belt:
                    scan=belt['scanner']
                    translate_world(stage.GetPrimAtPath(scan['path']),scan['offset'])
                self.boxes.append([Mover(stage.GetPrimAtPath(path+f'/Parcel{i}')) for i in range(13)])
                tracks=[]
                for i in range(28):
                    p=UsdGeom.Cube.Define(stage,root+f'/Belt{line_id}/Tread{i}')
                    p.CreateSizeAttr(1.);p.CreateDisplayColorAttr([Gf.Vec3f(.1,.13,.14)])
                    xf=UsdGeom.XformCommonAPI(p);xf.SetScale(Gf.Vec3f(.035,.9,.001))
                    tracks.append((xf,y,i))
                self.treads.append(tracks)
                cells=[]
                if assembly:
                    for cell in range(4):
                        model=f'/Warehouse/Zones/Assembly/Line{row}/Arm{cell}/N220_27/UnitsAndAxes/Model'
                        prim=stage.GetPrimAtPath(model);assert prim,model
                        for p in Usd.PrimRange(prim):
                            if p.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
                            if p.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
                            if p.IsA(UsdPhysics.Joint):UsdPhysics.Joint(p).CreateJointEnabledAttr(False)
                        model_world=UsdGeom.XformCache().GetLocalToWorldTransform(prim)
                        ops={}
                        for joint in plan['rig']['joints']:
                            body=stage.GetPrimAtPath(model+'/'+joint['child']);assert body
                            ops[joint['child']]=UsdGeom.Xformable(body).MakeMatrixXform()
                        ee_path=model+'/link_6/VacuumTool'
                        tool=UsdGeom.Cylinder.Define(stage,ee_path+'/Tube')
                        tool.CreateRadiusAttr(.055);tool.CreateHeightAttr(.22)
                        UsdGeom.XformCommonAPI(tool).SetTranslate(Gf.Vec3d(0,0,.11))
                        tool.CreateDisplayColorAttr([Gf.Vec3f(.25,.28,.30)])
                        cup=UsdGeom.Cylinder.Define(stage,ee_path+'/Cup')
                        cup.CreateRadiusAttr(.12);cup.CreateHeightAttr(.025)
                        UsdGeom.XformCommonAPI(cup).SetTranslate(Gf.Vec3d(0,0,.235))
                        cup.CreateDisplayColorAttr([Gf.Vec3f(.04,.04,.04)])
                        cells.append({'ops':ops,'world':model_world,'held':None,'offset':None})
                self.arms.append(cells)
            from agv_deck import configure_payload
            for i in ROBOT_IDS:
                # Keep geometry attached to base_link; no session pose overrides.
                path=f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback/base_link/FactoryPayload'
                p=configure_payload(stage,path,manifest['assets']['box'])
                self.payloads.append(p.GetPrim())

            # F0 becomes a scripted moving forklift; F1/F2 remain parked.
            zone=UsdGeom.Cube.Define(stage,root+'/StockpileZone')
            zone.CreateSizeAttr(1.);zone.CreateDisplayColorAttr([Gf.Vec3f(.12,.45,.35)])
            zone_xf=UsdGeom.XformCommonAPI(zone);zone_xf.SetTranslate(Gf.Vec3d(113.5,33.5,.01));zone_xf.SetScale(Gf.Vec3f(3,3,.015))
            self.forklift_model=Mover(stage.GetPrimAtPath('/Warehouse/Zones/Forklifts/F0/Model'))
            self.inbound_model=Mover(stage.GetPrimAtPath('/Warehouse/Zones/Forklifts/F1/Model'))
            self.inbound_model.planar(-13.,16.,0.)
            self.door_mover=Mover(stage.GetPrimAtPath('/Warehouse/Architecture/Entrance/UnitsAndAxes/Model/Geometry/body_entrance_01_obj_00'))
            apron=UsdGeom.Cube.Define(stage,root+'/InboundApron')
            apron.CreateSizeAttr(1.);apron.CreateDisplayColorAttr([Gf.Vec3f(.34,.37,.39)])
            apron_xf=UsdGeom.XformCommonAPI(apron);apron_xf.SetTranslate(Gf.Vec3d(-13.,16.,-.12));apron_xf.SetScale(Gf.Vec3f(18.,12.,.24))
            self.inbound_payload=UsdGeom.Cube.Define(stage,root+'/InboundLoad')
            self.inbound_payload.CreateSizeAttr(1.);self.inbound_payload.CreateDisplayColorAttr([Gf.Vec3f(.66,.43,.22)])
            self.inbound_load_xf=UsdGeom.XformCommonAPI(self.inbound_payload);self.inbound_load_xf.SetScale(Gf.Vec3f(1.2,.9,.7))
            self.inbound_payload.CreateVisibilityAttr('invisible')
            self.forklift_payload=UsdGeom.Cube.Define(stage,root+'/ForkliftLoad')
            self.forklift_payload.CreateSizeAttr(1.)
            self.forklift_payload.CreateDisplayColorAttr([Gf.Vec3f(.66,.43,.22)])
            self.forklift_load_xf=UsdGeom.XformCommonAPI(self.forklift_payload)
            self.forklift_load_xf.SetScale(Gf.Vec3f(.8,.7,.7))
            self.forklift_payload.CreateVisibilityAttr('invisible')

        def setup_ros(self):
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import String,Bool
            self.ros=rclpy;self.ros_context=Context()
            rclpy.init(args=[],context=self.ros_context,signal_handler_options=SignalHandlerOptions.NO)
            self.node=Node('warehouse_factory_live',context=self.ros_context)
            # Kit's default context may be uninitialized after bridge startup.
            # Keep one executor on our own context instead of rclpy.spin_once's global one.
            self.executor=SingleThreadedExecutor(context=self.ros_context)
            self.executor.add_node(self.node)
            self.subscription=self.node.create_subscription(String,'/warehouse/factory_state',self.state,10)
            self.heartbeat=self.node.create_publisher(Bool,'/warehouse/factory_heartbeat',10)
            self.telemetry=self.node.create_publisher(String,'/warehouse/factory_telemetry',10)
            self.string_type=String
            self.bool_type=Bool

        def publish_telemetry(self,now,running):
            if not self.ros or self.failed or now-self.telemetry_at<.5:return
            belts=[];arms=[]
            for i,line in enumerate(self.lines):
                parcels=[]
                for item,mover in zip(line.parcels,self.boxes[i]):
                    pos=mover.last_world.Transform(mover.local_center)
                    parcels.append({'id':item.index,'position':[round(float(v),4) for v in pos],
                                    'mode':item.mode,'batch_id':item.batch_id,'visible':item.mode not in ('idle','outfeed')})
                belts.append({'id':i+1,'name':('Lắp ráp' if i<2 else 'Đóng gói')+f' {i%2+1}',
                              'speed':line.speed,'outputs':line.output,'running':running,'parcels':parcels})
                for arm in line.arms:
                    state=('idle' if arm.parcel is None else 'picking' if arm.age<1.2 else
                           'carrying' if arm.age<3.4 else 'placing' if arm.age<4.15 else 'returning')
                    arms.append({'id':i*4+arm.index+1,'line':i+1,'cell':arm.index+1,
                                 'cycles':arm.cycles,'state':state,
                                 'points':self.arms[i][arm.index].get('joint_points',[])})
            from continuous_layout import LAYOUT_VERSION
            layout_version=LAYOUT_VERSION if stage.GetRootLayer().customLayerData.get('continuousWestExtension')==6 else 0
            data={'version':1,'layout_version':layout_version,'factory_time':self.sim_time,'physics_steps':self.physics_steps,
                  'running':running,'failed':self.failed,'belts':belts,'arms':arms,
                  'animation_mode':'continuous' if self.continuous_animation else 'linked',
                  'runtime_id':self.runtime_id,'process':self.process.snapshot() if self.process else None,
                  'flow_markers':self.marker_data(),'forklift':(self.master or {}).get('flow',{}).get('forklift'),
                  'door_open':(self.master or {}).get('flow',{}).get('door_open',0.),
                  'arm_cycles':sum(a['cycles'] for a in arms),'belt_outputs':sum(b['outputs'] for b in belts)}
            self.telemetry.publish(self.string_type(data=json.dumps(data)))
            self.telemetry_at=now

        def state(self,msg):
            try:
                state=json.loads(msg.data)
                if state.get('version')!=1:return
                flow=state.get('flow')
                if flow:
                    from factory_process import FactoryProcess
                    if self.process is None or self.process.run_id!=flow['run_id']:
                        self.clear_markers()
                        self.process=FactoryProcess(flow['run_id'])
                        if not self.continuous_animation:self.lines=self.process.lines
                    self.process.sync(flow)
                elif self.process is not None or not self.lines[0].recycle:
                    self.clear_markers()
                    self.process=None;self.lines=create_factory()
                self.master=state;self.master_at=time.monotonic();self.state_dirty=True
            except (ValueError,TypeError):pass

        def reset(self):
            self.process=None;self.runtime_id=uuid.uuid4().hex;self.route_key=None
            self.lines=create_factory(controlled=ros_enabled and not self.continuous_animation)
            self.sim_time=0.;self.pending_dt=0.;self.physics_steps=0;self.render_t=None
            for cells in self.arms:
                for cell in cells:cell['held']=None;cell['offset']=None

        def physics_step(self,dt,*context):
            # Display timeline can stay at zero (the saved stage has start=end=0)
            # while PhysX and /clock keep running. Accumulate authoritative step dt.
            if not self.closed and not self.failed and math.isfinite(dt) and dt>0:
                self.pending_dt+=dt;self.physics_steps+=1

        def timeline_event(self,event):
            if event.type==int(omni.timeline.TimelineEventType.STOP):
                self.reset_requested=True;self.pending_dt=0.

        def clear_markers(self):
            with Usd.EditContext(stage,self.layer):
                stage.RemovePrim('/Warehouse/FactoryLive/FlowLots')
            self.flow_markers.clear()

        def marker_data(self):
            from warehouse_flow import station_markers
            markers=station_markers((self.master or {}).get('flow'))
            if (self.master or {}).get('flow',{}).get('continuous'):return markers
            return [m for m in markers if m['stage'] in ('stockpiled','forklift_wait','shipped')] if self.continuous_animation else markers

        def render(self):
            flow=(self.master or {}).get('flow',{})
            if flow.get('continuous'):
                fraction=max(0.,min(1.,flow.get('door_open',0.)))
                top=self.door_mover.center[2]+self.door_mover.size[2]/2
                pivot=Gf.Matrix4d().SetTranslate(Gf.Vec3d(0,0,-top))
                scale=Gf.Matrix4d().SetScale(Gf.Vec3d(1,1,1-.98*fraction))
                restore=Gf.Matrix4d().SetTranslate(Gf.Vec3d(0,0,top))
                self.door_mover.set(self.door_mover.initial*pivot*scale*restore)
            inbound=flow.get('forklift',{}).get('inbound')
            if inbound:
                x,y=inbound['position'];angle=inbound['yaw']
                self.inbound_model.planar(x,y,angle)
                self.inbound_load_xf.SetTranslate(Gf.Vec3d(x+1.4*math.cos(angle),y+1.4*math.sin(angle),.5))
                self.inbound_load_xf.SetRotate(Gf.Vec3f(0,0,math.degrees(angle)))
            self.inbound_payload.GetVisibilityAttr().Set('inherited' if inbound and inbound['loaded'] else 'invisible')
            forklift=(self.master or {}).get('flow',{}).get('forklift')
            if forklift:
                x,y=forklift['position'];yaw=forklift['yaw']
                self.forklift_model.planar(x,y,yaw)
                self.forklift_load_xf.SetTranslate(Gf.Vec3d(x+1.4*math.cos(yaw),y+1.4*math.sin(yaw),.5))
                self.forklift_load_xf.SetRotate(Gf.Vec3f(0,0,math.degrees(yaw)))
            self.forklift_payload.CreateVisibilityAttr('inherited' if forklift and forklift['loaded'] else 'invisible')
            from factory_exterior import hide_agv_routes
            hide_agv_routes(stage)
            visible=set()
            for marker in self.marker_data():
                key=marker['batch_id'];visible.add(key)
                if key not in self.flow_markers:
                    prim=UsdGeom.Cube.Define(stage,'/Warehouse/FactoryLive/FlowLots/Lot'+str(len(self.flow_markers)))
                    prim.CreateSizeAttr(1.);prim.CreateDisplayColorAttr([Gf.Vec3f(.66,.43,.22)])
                    xf=UsdGeom.XformCommonAPI(prim);xf.SetScale(Gf.Vec3f(.65,.5,.5))
                    self.flow_markers[key]=(prim,xf)
                prim,xf=self.flow_markers[key];xf.SetTranslate(Gf.Vec3d(*marker['position']))
                prim.CreateVisibilityAttr('inherited')
            for key,(prim,xf) in self.flow_markers.items():
                if key not in visible:prim.CreateVisibilityAttr('invisible')
            for line_id,line in enumerate(self.lines):
                for cell,arm in zip(self.arms[line_id],line.arms):
                    q=angles_at(plan,arm.age if arm.parcel is not None else 0.)
                    frames=forward(plan['rig'],q)
                    for name,op in cell['ops'].items():op.Set(gf(frames[name]))
                    ee=gf(frames['link_6'])*cell['world']
                    points=[(gf(frames[name])*cell['world']).ExtractTranslation()
                            for name in ('base_link',)+tuple(j['child'] for j in plan['rig']['joints'])]
                    points.append(ee.Transform(Gf.Vec3d(0,0,plan['tool_length'])))
                    cell['joint_points']=[[round(float(v),5) for v in point] for point in points]
                    if arm.parcel is not None and not arm.released and arm.age>=plan['attach_time']:
                        parcel=self.boxes[line_id][arm.parcel]
                        if cell['held']!=arm.parcel:
                            item=line.parcels[arm.parcel]
                            z=support_height(self.belts[line_id],arm.pick,parcel.size[0]/2)+parcel.size[2]/2+CONTACT_GAP
                            pickup_matrix=parcel.free(arm.pick,z)
                            pick_ee=gf(forward(plan['rig'],plan['solutions']['pick'])['link_6'])*cell['world']
                            cell['held']=arm.parcel;cell['offset']=pickup_matrix*pick_ee.GetInverse()
                        parcel.set(cell['offset']*ee)
                    else:cell['held']=None;cell['offset']=None
                for item,mover in zip(line.parcels,self.boxes[line_id]):
                    mover.visible(item.mode not in ('idle','outfeed'))
                    if item.mode!='carried':
                        z=support_height(self.belts[line_id],item.x,mover.size[0]/2)+mover.size[2]/2+CONTACT_GAP
                        mover.free(item.x,z)
                for xf,y,index in self.treads[line_id]:
                    x=line.x0+((index*(line.x1-line.x0)/28+line.time*line.speed)%(line.x1-line.x0))
                    xf.SetTranslate(Gf.Vec3d(x,y,self.belts[line_id]['top']+.0005))
            robots={} if self.master is None else self.master.get('robots',{})
            for i,p in enumerate(self.payloads,1):
                show=bool(robots.get(str(i),{}).get('loaded',False))
                UsdGeom.Imageable(p).GetVisibilityAttr().Set('inherited' if show else 'invisible')
                from agv_appearance import update_status,update_payload
                robot=robots.get(str(i),{})
                task=robot.get('task') or {}
                light='fault' if self.failed or (self.master or {}).get('fault') else 'waiting' if robot.get('traffic_wait') or (self.master or {}).get('held') else 'loaded' if show else 'moving' if robot.get('active') else 'standby'
                finished=task.get('leg') in ('transfer','shipping')
                appearance=(light,finished)
                if self.agv_appearance_states.get(i)!=appearance:
                    update_status(stage,i,light);update_payload(stage,p,finished)
                    self.agv_appearance_states[i]=appearance

        def update(self,event):
            if self.closed:return
            try:
                current=omni.usd.get_context().get_stage()
                if current is None or current.GetSessionLayer()!=stage.GetSessionLayer():
                    self.stop();return
                now=time.monotonic()
                if self.ros and not self.failed:
                    self.executor.spin_once(timeout_sec=0.)
                    if now-self.heartbeat_at>.2:
                        self.heartbeat.publish(self.bool_type(data=not self.failed));self.heartbeat_at=now
                if self.reset_requested:
                    self.reset();self.reset_requested=False
                dt=self.pending_dt;self.pending_dt=0.
                running=self.timeline.is_playing() and not self.failed
                if self.master is not None:
                    running &= bool(self.master.get('running')) and not self.master.get('held') and now-self.master_at<3.
                animation_running=(self.timeline.is_playing() and not self.failed) if self.continuous_animation else running
                if dt>0.:
                    if self.process and running:self.process.step(dt)
                    if self.continuous_animation and animation_running:
                        for line in self.lines:line.step(dt)
                    elif self.process is None and running:
                        for line in self.lines:line.step(dt)
                    if animation_running:self.sim_time+=dt
                if self.render_t is None or self.sim_time-self.render_t>=.04 or self.state_dirty:
                    with Usd.EditContext(stage,self.layer):self.render()
                    self.render_t=self.sim_time;self.state_dirty=False
                self.publish_telemetry(now,animation_running)
                if animation_running and now-self.last_status>10:
                    cycles=sum(a.cycles for l in self.lines for a in l.arms)
                    outputs=sum(l.output for l in self.lines)
                    print(f'[FACTORY] mode={"linked" if self.master is not None else "preview"} '
                          f'sim={self.sim_time:.2f}s physics_steps={self.physics_steps} '
                          f'arm_cycles={cycles} belt_outputs={outputs}',flush=True)
                    self.last_status=now
            except Exception as exc:
                if not self.failed:
                    import traceback
                    print('[FACTORY ERROR]',exc)
                    traceback.print_exc()
                    if getattr(self,'heartbeat',None):
                        try:self.heartbeat.publish(self.bool_type(data=False))
                        except Exception:pass
                self.failed=True

        def stop(self):
            if self.closed:return
            self.closed=True;self.sub=None;self.physics_sub=None;self.timeline_sub=None
            try:
                if getattr(self,'heartbeat',None):self.heartbeat.publish(self.bool_type(data=False))
            finally:
                try:
                    if self.executor is not None:self.executor.shutdown(timeout_sec=0.)
                    if self.node is not None:self.node.destroy_node()
                    if self.ros_context is not None and self.ros_context.ok():self.ros_context.shutdown()
                finally:
                    session=stage.GetSessionLayer()
                    session.subLayerPaths=[p for p in session.subLayerPaths if p!=self.layer.identifier]
            print('[FACTORY] Stopped; original USD files preserved')

    driver=object.__new__(LiveFactory)
    try:driver.__init__()
    except Exception:
        if getattr(driver,'layer',None):driver.stop()
        raise
    builtins.warehouse_factory_driver=driver
    return driver


if __name__=='__main__':start_factory()
