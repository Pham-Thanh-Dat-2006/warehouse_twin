"""Pure route/coordinate helpers for repeatable warehouse cycles (no ROS)."""
from fleet_config import ROBOT_IDS,FLEET_SIZE,LEFT_COUNT,LEFT_IDS,RIGHT_IDS
import math

from fleet_config import STARTS
PICKUPS = {'assembly': (43,49), 'packing': (85,49)}
DROPS = {'assembly': (47,23), 'packing': (91,27)}


def mission(robot):
    x,y = STARTS[robot-1]
    if robot <= LEFT_COUNT:
        return [('pickup', [(x,y),(20,y),(20,46),(43,46),PICKUPS['assembly']]),
                ('drop', [PICKUPS['assembly'],(43,46),(48.8,46),(48.8,23),DROPS['assembly']]),
                ('park', [DROPS['assembly'],(52,23),(52,34),(20,34),(20,y),(x,y)])]
    return [('pickup', [(x,y),(101,y),(101,46),(85,46),PICKUPS['packing']]),
            ('drop', [PICKUPS['packing'],(85,46),(91,46),DROPS['packing']]),
            ('park', [DROPS['packing'],(91,31),(99,31),(99,40),(101,40),(101,y),(x,y)])]


def distance(a,b):
    return math.hypot(a[0]-b[0],a[1]-b[1])


def segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy))) if dx or dy else 0
    return distance(p,(a[0]+t*dx,a[1]+t*dy))


def sample_polyline(points, step=1.5):
    out=[tuple(points[0])]
    for a,b in zip(points,points[1:]):
        n=max(1,math.ceil(distance(a,b)/step))
        out.extend((a[0]+(b[0]-a[0])*k/n,a[1]+(b[1]-a[1])*k/n) for k in range(1,n+1))
    return out


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def correction(world, odom):
    """Planar map->odom such that map->base equals the measured world pose."""
    angle=math.atan2(math.sin(world[2]-odom[2]),math.cos(world[2]-odom[2]))
    c,s=math.cos(angle),math.sin(angle)
    return world[0]-c*odom[0]+s*odom[1], world[1]-s*odom[0]-c*odom[1], angle


def freshness_issues(seen, sim, wall, sim_timeout=.7, wall_timeout=3.0):
    """Check simulation-stamp age plus a bounded wall-clock transport deadline."""
    issues=[]
    for robot in ROBOT_IDS:
        for stream in ('world','odom','pair','scan'):
            sample=seen.get((robot,stream))
            if sample is None:
                issues.append(f'robot{robot}/{stream}: missing')
                continue
            stamp,receipt=sample
            sim_age=max(0.,sim-stamp*1e-9)
            wall_age=max(0.,wall-receipt)
            if sim_age>sim_timeout or wall_age>wall_timeout:
                issues.append(f'robot{robot}/{stream}: sim_age={sim_age:.3f}s wall_age={wall_age:.3f}s')
    return issues


def match_pose_stamp(stamp, other, slop_ns=20_000_000):
    if stamp in other:return stamp
    if not other:return None
    near=min(other,key=lambda key:abs(key-stamp))
    return near if abs(near-stamp)<=slop_ns else None

# End-to-end flow service points; handoffs to belts are scripted.
FLOW_STATIONS = {'storage': (43,49), 'storage_right': (85,49), 'production_in_right': (47,27), 'production_in': (2.7,27),
                 'production_out': (47,23), 'packing_in': (53,27),
                 'packing_out': (99,27), 'shipping': (115,31)}
FLOW_ROBOTS = {leg:tuple(ROBOT_IDS) for leg in ('supply','transfer','shipping')}
SIDE_ROBOTS = {'left':LEFT_IDS,'right':RIGHT_IDS}
FORKLIFT_PARK=(112,16)
FORKLIFT_ROUTE=[('pickup',[(112,16),(117,16),(117,31),(115,31)]),
                ('drop',[(115,31),(117,31),(117,22),(120.5,22)]),
                ('park',[(120.5,22),(117,22),(117,16),(112,16)])]


def flow_mission(robot, leg):
    """Pickup/drop/park paths; left AGVs serve left stock, right AGVs right stock."""
    x,y=STARTS[robot-1]
    # Both sides join the same clear central corridor, away from parked vehicles.
    entry=[(x,y),(20 if x<60 else 101,y),(20 if x<60 else 101,46)]
    if leg=='supply' and robot>LEFT_COUNT:
        pickup=entry+[(85,46),FLOW_STATIONS['storage_right']]
        drop=[FLOW_STATIONS['storage_right'],(85,42),(48.8,42),(48.8,27),FLOW_STATIONS['production_in_right']]
        back=[FLOW_STATIONS['production_in_right'],(48.8,27),(48.8,31),(105.2,31),(105.2,y),(x,y)]
    elif leg=='supply':
        pickup=entry+[(43,46),FLOW_STATIONS['storage']]
        drop=[FLOW_STATIONS['storage'],(43,46),(2.7,46),FLOW_STATIONS['production_in']]
        back=[FLOW_STATIONS['production_in'],(2.7,30),(16,30),(16,y),(x,y)]
    elif leg=='transfer':
        pickup=entry+[(48.8,46),(48.8,23),FLOW_STATIONS['production_out']]
        drop=[FLOW_STATIONS['production_out'],(48.8,23),(48.8,31),(53,31),FLOW_STATIONS['packing_in']]
        back=[FLOW_STATIONS['packing_in'],(53,31),(101 if x>60 else 20,31),(101 if x>60 else 20,y),(x,y)]
    elif leg=='shipping':
        pickup=entry+[(99,46),FLOW_STATIONS['packing_out']]
        drop=[FLOW_STATIONS['packing_out'],(99,31),FLOW_STATIONS['shipping']]
        back=[FLOW_STATIONS['shipping'],(101,31),(101 if x>60 else 20,31),(101 if x>60 else 20,y),(x,y)]
    else:raise ValueError('Unknown flow leg: '+str(leg))
    return [('pickup',pickup),('drop',drop),('park',back)]


def tracking_plan(points,step=3.0):
    """Advance straight targets before APF's 0.6m slowdown; preserve corners.

    Corridor checks refer to the original straight segment, so an early switch
    between collinear targets does not report a false cross-track violation.
    """
    targets=[tuple(points[0])];radii=[.45];corridors=[(points[0],points[0])]
    for a,b in zip(points,points[1:]):
        length=distance(a,b)
        if length<1e-9:continue
        n=max(1,math.ceil(length/step))
        for k in range(1,n+1):
            targets.append(tuple(b) if k==n else (a[0]+(b[0]-a[0])*k/n,a[1]+(b[1]-a[1])*k/n))
            radii.append(.45 if k==n else min(1.0,length/n*.49))
            corridors.append((a,b))
    if len(targets)<2:raise ValueError('Route must contain a nonzero segment')
    radii[-1]=.16
    return targets,radii,corridors
