"""Independent scripted inbound F1 and outbound F0, gated by nearby AGVs."""
import math
from continuous_layout import INBOUND_ROUTE,INBOUND_PARK
from warehouse_routes import FORKLIFT_ROUTE,FORKLIFT_PARK,segment_distance
from fleet_traffic import route_conflict,reservation_path

class Transport:
    def __init__(self,name,route,park,speed=.9,dwell=2.):
        self.name=name;self.route=route;self.position=(*park,0.);self.speed=speed;self.dwell=dwell
        self.task=None;self.phase=0;self.index=1;self.wait=None;self.completed=0
    def nearby_path(self):
        if not self.task:return []
        return [(self.route[self.phase][0],[self.position[:2],self.route[self.phase][1][min(self.index,len(self.route[self.phase][1])-1)]])]
    def obstructed(self,p,pose=None):
        x,y,a=pose or self.position;dx,dy=p[0]-x,p[1]-y
        along=dx*math.cos(a)+dy*math.sin(a);cross=abs(-dx*math.sin(a)+dy*math.cos(a))
        return -1.5<along<3.0 and cross<1.7
    def step(self,dt,flow,active):
        if self.task is None:
            if self.name=='F1':
                if flow.time<4:return
                self.task=flow.inbound_claim()
            else:self.task=flow.forklift_claim()
            if not self.task:return
            self.phase=0;self.index=1;self.wait=None
        # Positions, not whole assigned trips, gate this local crossing.
        if any(self.obstructed(s['position']) for s in active.values() if s.get('position')):return
        n=max(1,math.ceil(dt/.05))
        for _ in range(n):
            if self.task is None:break
            name,path=self.route[self.phase]
            if self.wait is not None:
                self.wait-=dt/n
                if self.wait>0:continue
                if name=='pickup':
                    assert (flow.inbound_pickup(self.task) if self.name=='F1' else flow.forklift_pickup(self.task))
                elif name=='drop':
                    assert (flow.inbound_deliver(self.task) if self.name=='F1' else flow.forklift_deliver(self.task))
                    self.completed+=1
                self.phase+=1;self.index=1;self.wait=None
                if self.phase==3:self.task=None
                continue
            x,y,a=self.position;tx,ty=path[self.index];gap=math.hypot(tx-x,ty-y)
            if gap:a=math.atan2(ty-y,tx-x)
            move=min(gap,self.speed*dt/n)
            candidate=(x+(tx-x)*move/gap,y+(ty-y)*move/gap,a) if gap else (x,y,a)
            if any(self.obstructed(s['position'],candidate) for s in active.values() if s.get('position')):return
            self.position=candidate
            if move>=gap:
                self.index+=1
                if self.index==len(path):self.wait=self.dwell
    def snapshot(self):
        return {'id':self.name,'batch_id':self.task,'active':bool(self.task),'phase':('pickup','drop','park')[self.phase] if self.task else 'parked',
                'loaded':bool(self.task and self.phase==1),'position':list(self.position[:2]),'yaw':self.position[2],
                'completed':self.completed,'scripted':True,'direction':'inbound' if self.name=='F1' else 'outbound'}

class ContinuousForklifts:
    def __init__(self):
        self.outbound=Transport('F0',FORKLIFT_ROUTE,FORKLIFT_PARK)
        self.inbound=Transport('F1',INBOUND_ROUTE,INBOUND_PARK)
    @property
    def task(self):return self.outbound.task or self.inbound.task
    @property
    def completed(self):return self.outbound.completed
    @property
    def positions(self):return [self.inbound.position[:2],self.outbound.position[:2]]
    def blocks(self,robot,state):
        from fleet_traffic import local_reservation
        path=local_reservation(robot,state,5.)
        # Reserve the moving vehicle footprint, not its entire future segment.
        # An AGV already ahead must be able to leave; both sides independently
        # stop before the footprint and replan around a stationary vehicle.
        return any(route_conflict(path,[('forklift',[f.position[:2],f.position[:2]])],2.8)
                   for f in (self.inbound,self.outbound))
    def step(self,dt,flow,active,owners):
        if dt<0:raise ValueError('negative dt')
        self.inbound.step(dt,flow,active);self.outbound.step(dt,flow,active)
    def snapshot(self):
        out=self.outbound.snapshot();out['inbound']=self.inbound.snapshot()
        out['vehicles']=[self.outbound.snapshot(),self.inbound.snapshot()]
        return out
