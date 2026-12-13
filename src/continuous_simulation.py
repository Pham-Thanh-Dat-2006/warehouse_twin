"""Synthetic continuous flow using the same routes, queues and local locks as ROS."""
import math
from flow_simulation import FlowSimulation
from continuous_flow import ContinuousFlow
from continuous_navigation import Navigator
from continuous_forklifts import ContinuousForklifts
from fleet_traffic import RollingTraffic
from factory_process import FactoryProcess
from fleet_config import ROBOT_IDS,STARTS

class ContinuousSimulation(FlowSimulation):
    def __init__(self,run_id='demo-continuous',speed=.9,dwell=2.,wip_limit=36,navigator=None,opening=True):
        self.navigator=navigator or Navigator.load()
        self.flow=ContinuousFlow(run_id,self.navigator.data['racks'],wip_limit,opening)
        self.process=FactoryProcess(run_id);self.active={};self.traffic=RollingTraffic();self.forklift=ContinuousForklifts()
        self.speed=speed;self.dwell=dwell;self.sim=0.;self.poses={i:(*p,0.) for i,p in enumerate(STARTS,1)}
        self.delivered={i:0 for i in ROBOT_IDS};self.completed={i:0 for i in ROBOT_IDS}
    def assign(self,task):
        i=task['robot'];task['routes']=self.navigator.mission(i,task,self.poses[i][:2])
        self.active[i]={'task':task,'phase':0,'index':1,'wait':None}
    def _step(self,dt):
        self.sim+=dt;self.flow.advance(dt)
        self.process.sync(self.flow.snapshot());self.process.step(dt);self.flow.feedback(self.process.snapshot())
        for i,s in list(self.active.items()):
            if s['phase']==2:
                task=self.flow.claim(set(self.active)-{i},only_robot=i,positions=self.poses)
                if task:self.completed[i]+=1;self.assign(task)
        while True:
            task=self.flow.claim(self.active,positions=self.poses)
            if task is None:break
            self.assign(task)
        for i,s in self.active.items():s['position']=self.poses[i][:2]
        self.forklift.step(dt,self.flow,self.active,self.traffic.owners)
        blocked={i for i,s in self.active.items() if self.forklift.blocks(i,s)}
        grants=self.traffic.grant(self.active,blocked,self.poses)
        from continuous_recovery import recover_waiters
        recover_waiters(self.active,self.poses,self.navigator,self.traffic,grants,self.sim,self.forklift.positions)
        for i,s in list(self.active.items()):
            s['traffic_wait']=i not in grants
            if i in grants:self._move(i,s,dt)
