"""Reserve the current phase and release segments already cleared by each AGV.

Pickup, loaded delivery and empty return request separate route reservations.
Existing grants finish their phase; new grants queue FIFO and respect vehicles
physically waiting on the route, so an unload does not lock the whole home trip.
"""
from warehouse_routes import flow_mission, segment_distance


def segments_cross(a,b,c,d):
    def cross(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    p,q,r,s=cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    if p*q<0 and r*s<0:return True
    return min(segment_distance(a,c,d),segment_distance(b,c,d),
               segment_distance(c,a,b),segment_distance(d,a,b))<1e-9


def route_conflict(first,second,clearance=3.6):
    for _,p in first:
        for _,q in second:
            for a,b in zip(p,p[1:]):
                for c,d in zip(q,q[1:]):
                    if segments_cross(a,b,c,d):return True
                    if min(segment_distance(a,c,d),segment_distance(b,c,d),
                           segment_distance(c,a,b),segment_distance(d,a,b))<clearance:
                        return True
    return False


def reservation_path(robot,state):
    phase=state.get('phase',0)
    routes=state['task'].get('routes') or flow_mission(robot,state['task']['leg'])
    name,authored=routes[phase]
    points=state.get('points') or authored
    position=state.get('position')
    if position is not None:
        index=min(state.get('index',1),len(points)-1)
        points=[tuple(position[:2])]+list(points[index:])
    if len(points)<2:points=points*2
    return [(name,points)]


class FleetTraffic:
    def __init__(self):
        self.owners=set();self.tickets={};self.serial=0;self.assignments={};self.phases={}

    def conflict(self,i,first,j,second):
        return route_conflict(reservation_path(i,first),reservation_path(j,second))

    def grant(self,active,blocked=(),positions=None):
        for i,state in active.items():
            identity=(state['task']['batch_id'],state['task']['leg'])
            if self.assignments.get(i)!=identity:
                self.owners.discard(i);self.tickets.pop(i,None)
            elif self.phases.get(i)!=state.get('phase',0):
                self.owners.discard(i)  # completed phase releases its old corridor
        self.assignments={i:(s['task']['batch_id'],s['task']['leg']) for i,s in active.items()}
        self.phases={i:s.get('phase',0) for i,s in active.items()}
        self.owners.intersection_update(active)
        self.tickets={i:t for i,t in self.tickets.items() if i in active}
        for i in active:
            if i not in self.tickets:self.serial+=1;self.tickets[i]=self.serial
        waiting=[]
        for i in sorted(active,key=lambda i:self.tickets[i]):
            if i in self.owners:continue
            if i in blocked:
                waiting.append(i);continue
            path=reservation_path(i,active[i])[0][1]
            occupied=any(j!=i and any(segment_distance(p[:2],a,b)<2.3 for a,b in zip(path,path[1:]))
                         for j,p in (positions or {}).items())
            if occupied:
                # A physically occupied route must not prevent that vehicle exiting.
                continue
            if any(self.conflict(i,active[i],j,active[j]) for j in self.owners|set(waiting)):
                waiting.append(i)
            else:self.owners.add(i)
        return set(self.owners)


def local_reservation(robot,state,horizon=5.):
    name,points=reservation_path(robot,state)[0];out=[points[0]];remaining=horizon
    for a,b in zip(points,points[1:]):
        length=((b[0]-a[0])**2+(b[1]-a[1])**2)**.5
        if length<=remaining:out.append(b);remaining-=length
        else:
            if length:out.append((a[0]+(b[0]-a[0])*remaining/length,a[1]+(b[1]-a[1])*remaining/length))
            break
    if len(out)<2:out=out*2
    return [(name,out)]

class RollingTraffic(FleetTraffic):
    """Local reservations: independent workers and separated same-aisle traffic."""
    def grant(self,active,blocked=(),positions=None):
        previous=set(self.owners);self.owners=set()
        for i in list(self.tickets):
            if i not in active:self.tickets.pop(i)
        for i,state in active.items():
            identity=(state['task']['batch_id'],state['task']['leg'],state.get('phase',0))
            if self.assignments.get(i)!=identity:
                previous.discard(i);self.serial+=1;self.tickets[i]=self.serial
            self.assignments[i]=identity
        paths={i:local_reservation(i,state) for i,state in active.items()}
        for i in sorted(active,key=lambda i:(i not in previous,self.tickets[i])):
            if i in blocked:continue
            path=paths[i][0][1]
            if any(j!=i and any(segment_distance(p[:2],a,b)<2.4 for a,b in zip(path,path[1:])) for j,p in (positions or {}).items()):continue
            if any(route_conflict(paths[i],paths[j],2.4) for j in self.owners):continue
            self.owners.add(i)
        return set(self.owners)
