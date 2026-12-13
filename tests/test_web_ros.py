"""Read-only dashboard integration with actual ROS DDS on an isolated domain."""
import os,sys,json,time,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'web'))
from fleet_config import ROBOT_IDS,FLEET_SIZE,STARTS
from model import Warehouse
from ros_source import RosSource
import rclpy
from rclpy.node import Node
from rclpy.context import Context
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String,Bool

assert int(os.environ.get('ROS_DOMAIN_ID','0'))!=0,'Use an isolated domain'
s=Warehouse(':memory:');source=RosSource(s)
c=Context();rclpy.init(args=[],context=c,signal_handler_options=SignalHandlerOptions.NO)
peer=Node('warehouse_web_test_publisher',context=c)
try:
    pubs={i:peer.create_publisher(Odometry,f'/robot{i}/warehouse_pose',10) for i in ROBOT_IDS}
    scans={i:peer.create_publisher(LaserScan,f'/robot{i}/scan',10) for i in ROBOT_IDS}
    clock=peer.create_publisher(Clock,'/clock',10)
    master=peer.create_publisher(String,'/warehouse/factory_state',10)
    telemetry=peer.create_publisher(String,'/warehouse/factory_telemetry',10)
    heartbeat=peer.create_publisher(Bool,'/warehouse/factory_heartbeat',10)
    pose=Odometry();pose.header.stamp.sec=100;pose.pose.pose.position.x=12.;pose.pose.pose.position.y=33.;pose.pose.pose.orientation.w=1.
    tick=Clock();tick.clock.sec=100
    state={'version':1,'run_id':'dds-test','running':True,'held':False,'robots':{'1':{'active':True,'phase':'pickup','loaded':False,'cycle':1}}}
    prod={'version':1,'factory_time':22.,'physics_steps':1320,'running':True,'arm_cycles':12,'belt_outputs':4,'belts':[],'arms':[]}
    deadline=time.monotonic()+8.
    while time.monotonic()<deadline:
        for i in ROBOT_IDS:
            pose.pose.pose.position.x=12. if i==1 else float(STARTS[i-1][0])
            pose.pose.pose.position.y=float(STARTS[i-1][1])
            pubs[i].publish(pose);scans[i].publish(LaserScan())
        clock.publish(tick)
        master.publish(String(data=json.dumps(state)));telemetry.publish(String(data=json.dumps(prod)));heartbeat.publish(Bool(data=True))
        time.sleep(.05)
        snapshot=s.snapshot()
        if all(r['online'] and r['scan_online'] for r in snapshot['robots']) and all(snapshot['connection'].values()):break
    assert len(snapshot['robots'])==FLEET_SIZE
    assert all(r['online'] and r['scan_online'] for r in snapshot['robots'])
    assert snapshot['robots'][0]['pose']['x']==12.,snapshot['robots'][0]
    assert snapshot['production']['belt_outputs']==4,snapshot
    assert snapshot['master']['run_id']=='dds-test'
    assert snapshot['sim_time']==100.
    assert snapshot['robots'][0]['scan_online']
    published=source.node.get_publisher_names_and_types_by_node('warehouse_web_monitor','/')
    assert not any('cmd_vel' in name or 'joint_command' in name or 'motion_enabled' in name for name,_ in published)
    print('PASS: 10 real ROS pose/scan streams + clock + dispatcher + production + heartbeat reach the web model; monitor publishes no motor commands')
finally:
    source.close();peer.destroy_node();c.shutdown();s.close()
