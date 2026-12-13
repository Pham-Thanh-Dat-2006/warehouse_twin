"""Explicit synthetic AGV motion for dashboard demo and offline flow tests only."""
from fleet_config import ROBOT_IDS,FLEET_SIZE,LEFT_COUNT,LEFT_IDS,RIGHT_IDS
import math
from warehouse_routes import STARTS,flow_mission
from warehouse_flow import WarehouseFlow
from factory_process import FactoryProcess
from fleet_traffic import FleetTraffic
from forklift_cycle import ForkliftCycle


class FlowSimulation:
    def __init__(self,count=10,run_id='demo-six-step',speed=.9,dwell=3.):
        self.flow=WarehouseFlow(run_id,count);self.process=FactoryProcess(run_id)
        self.active={};self.traffic=FleetTraffic();self.forklift=ForkliftCycle()
        self.speed=speed;self.dwell=dwell;self.sim=0.
        self.poses={i:(*p,0.) for i,p in enumerate(STARTS,1)}
        self.delivered={i:0 for i in ROBOT_IDS}
        self.completed={i:0 for i in ROBOT_IDS}

    def step(self,dt):
        if dt<0:raise ValueError('negative dt')
        # Bounded steps preserve dwell and station events even after a slow frame.
        n=max(1,math.ceil(dt/.1))
        for _ in range(n):self._step(dt/n)

    def _step(self,dt):
        self.sim+=dt;self.flow.advance(dt)
        self.process.sync(self.flow.snapshot());self.process.step(dt)
        self.flow.feedback(self.process.snapshot())
        while True:
            task=self.flow.claim(self.active)
            if task is None:break
            self.active[task['robot']]={'task':task,'phase':0,'index':1,'wait':None}
        for i,state in self.active.items():state['position']=self.poses[i][:2]
        self.forklift.step(dt,self.flow,self.active,self.traffic.owners)
        blocked={i for i,s in self.active.items() if self.forklift.task and self.forklift.blocks(i,s)}
        grants=self.traffic.grant(self.active,blocked,self.poses)
        for i,state in list(self.active.items()):
            state['traffic_wait']=i not in grants
            if i in grants:self._move(i,state,dt)

    def _move(self,i,state,dt):
        task=state['task'];routes=task.get('routes') or flow_mission(i,task['leg']);name,points=routes[state['phase']]
        if state['wait'] is not None:
            state['wait']-=dt
            if state['wait']>0:return
            if name=='pickup':assert self.flow.pickup(task)
            elif name=='drop':
                assert self.flow.deliver(task);self.delivered[i]+=1
            self.traffic.owners.discard(i)
            state['phase']+=1;state['index']=1;state['wait']=None
            if state['phase']==3:self.completed[i]+=1;del self.active[i]
            return
        x,y,a=self.poses[i];tx,ty=points[state['index']];d=math.hypot(tx-x,ty-y)
        a=math.atan2(ty-y,tx-x) if d else a
        move=min(d,self.speed*dt)
        self.poses[i]=(x+(tx-x)*move/d,y+(ty-y)*move/d,a) if d else (x,y,a)
        if move>=d:
            state['index']+=1
            if state['index']==len(points):state['wait']=self.dwell

    def state(self):
        robots={}
        for i in ROBOT_IDS:
            state=self.active.get(i);active=state is not None
            phase=('pickup','drop','park')[state['phase']] if active else 'parked'
            robots[str(i)]={'active':active,'loaded':active and phase=='drop','phase':phase,
                           'completed':self.completed[i],'delivered':self.delivered[i],'cycle':self.completed[i]+int(active),
                           'at_station':active and state['wait'] is not None,
                           'traffic_wait':bool(active and state.get('traffic_wait')),
                           'task':dict(state['task']) if active else None,
                           'route':dict(state['task'].get('routes') or flow_mission(i,state['task']['leg'])) if active else None}
        flow=self.flow.snapshot();flow['forklift']=self.forklift.snapshot()
        return {'version':1,'run_id':self.flow.run_id,'sim_time':self.sim,'running':True,
                'held':False,'fault':None,'flow':flow,'robots':robots}
