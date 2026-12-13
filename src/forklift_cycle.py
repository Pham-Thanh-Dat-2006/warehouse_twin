"""Scripted forklift station transport; shared by dispatcher and demo.

A full route lock excludes conflicting AGV trips. Goods are exported only after
pickup and truck handoff dwell; animation is not a contact/vehicle dynamics solver.
"""
import math
from warehouse_routes import FORKLIFT_ROUTE,FORKLIFT_PARK,segment_distance
from fleet_traffic import route_conflict,reservation_path


class ForkliftCycle:
    def __init__(self,speed=.7,dwell=3.):
        self.speed=speed;self.dwell=dwell;self.task=None;self.phase=0;self.index=1
        self.wait=None;self.position=(*FORKLIFT_PARK,0.);self.completed=0

    def blocks(self,robot,state):
        return route_conflict(reservation_path(robot,state),FORKLIFT_ROUTE,4.2)

    def step(self,dt,flow,active,owners):
        if dt<0:raise ValueError('negative forklift dt')
        if self.task is None:
            if not any(b['stage']=='stockpiled' for b in flow.batches.values()):return
            if any(self.blocks(i,active[i]) for i in owners if i in active):return
            if any(any(segment_distance(s['position'][:2],a,b)<3.2
                       for _,path in FORKLIFT_ROUTE for a,b in zip(path,path[1:]))
                   for s in active.values() if s.get('position') is not None):return
            self.task=flow.forklift_claim();self.phase=0;self.index=1;self.wait=None
        n=max(1,math.ceil(dt/.05))
        for _ in range(n):
            if self.task is None:break
            self._move(dt/n,flow)

    def _move(self,dt,flow):
        name,points=FORKLIFT_ROUTE[self.phase]
        if self.wait is not None:
            self.wait-=dt
            if self.wait>0:return
            if name=='pickup':assert flow.forklift_pickup(self.task)
            elif name=='drop':
                assert flow.forklift_deliver(self.task);self.completed+=1
            self.phase+=1;self.index=1;self.wait=None
            if self.phase==3:self.task=None
            return
        x,y,a=self.position;tx,ty=points[self.index];gap=math.hypot(tx-x,ty-y)
        if gap:a=math.atan2(ty-y,tx-x)
        move=min(gap,self.speed*dt)
        self.position=(x+(tx-x)*move/gap,y+(ty-y)*move/gap,a) if gap else (x,y,a)
        if move>=gap:
            self.index+=1
            if self.index==len(points):self.wait=self.dwell

    def snapshot(self):
        return {'id':'F0','batch_id':self.task,'active':self.task is not None,
                'phase':('pickup','drop','park')[self.phase] if self.task else 'parked',
                'loaded':bool(self.task and self.phase==1),'position':list(self.position[:2]),
                'yaw':self.position[2],'completed':self.completed,'scripted':True}
