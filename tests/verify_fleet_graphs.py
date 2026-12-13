"""Verify all ten ROS graphs target their own articulation and sensor."""
from pxr import Usd,Sdf
from project_paths import ROS2_USD
from fleet_config import ROBOT_IDS,FLEET_SIZE
s=Usd.Stage.Open(str(ROS2_USD));clocks=0
for i in ROBOT_IDS:
    root=f'/Warehouse/ROS2_robot{i}';robot=f'/Warehouse/Robots/Ridgeback_{i:02d}/ridgeback'
    graph=s.GetPrimAtPath(root);assert graph
    assert s.GetPrimAtPath(root+'/Art').GetAttribute('inputs:robotPath').Get()==robot
    for node in ('SubJS','OdomPub','WorldPosePub','LidarPub'):
        assert s.GetPrimAtPath(root+'/'+node).GetAttribute('inputs:nodeNamespace').Get()==f'robot{i}'
    for node,rel in (('WorldPose','inputs:prim'),('OdomCalc','inputs:chassisPrim')):
        assert s.GetPrimAtPath(root+'/'+node).GetRelationship(rel).GetTargets()==[Sdf.Path(robot+'/base_link')]
    targets=s.GetPrimAtPath(root+'/RP').GetRelationship('inputs:cameraPrim').GetTargets()
    assert len(targets)==1 and str(targets[0]).startswith(robot+'/base_link/rplidar')
    assert s.GetPrimAtPath(root+'/LidarPub').GetAttribute('inputs:frameId').Get()==f'robot{i}/rplidar_link'
    for prim in Usd.PrimRange(graph):
        for attr in prim.GetAttributes():
            for connection in attr.GetConnections():
                assert str(connection).startswith(root+'/'),(attr.GetPath(),connection)
                assert s.GetPropertyAtPath(connection),(attr.GetPath(),connection)
    clocks+=bool(s.GetPrimAtPath(root+'/ClockPub'))
assert clocks==1
print(f'PASS: {FLEET_SIZE} independently targeted articulations, namespaces, TF frames, lidar render products, local graph connections; single clock')
