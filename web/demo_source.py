"""Explicitly labelled synthetic telemetry, isolated from ROS and live inventory."""
import threading
import time
from factory_cycle_core import create_factory
from warehouse_flow import station_markers
from factory_surfaces import support_height,CONTACT_GAP


class DemoSource:
    def __init__(self,store):
        self.store=store;self.stop=threading.Event();self.started=time.monotonic()
        from continuous_simulation import ContinuousSimulation
        self.simulation=ContinuousSimulation();self.lines=create_factory();self.last_sim=0.
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()

    def run(self):
        from warehouse_routes import STARTS
        # Demo has accelerated time; each active AGV still follows the authored route.
        while not self.stop.wait(.1):
            sim=(time.monotonic()-self.started)*6
            dt=max(0.,sim-self.last_sim)
            self.simulation.step(dt)
            for line in self.lines:line.step(dt)
            self.last_sim=sim
            for i,(x,y,a) in self.simulation.poses.items():
                self.store.pose(i,x,y,a,sim);self.store.scan(i)
            self.store.update_clock(sim);self.store.factory_heartbeat(True)
            self.store.factory_state(self.simulation.state())
            belts=[];arms=[]
            keys=(self.store.scene or {}).get('demo_arm_keyframes',[])
            for i,line in enumerate(self.lines):
                parcels=[]
                points_by_arm={}
                for a in line.arms:
                    age=a.age if a.parcel is not None else 0.
                    points=[]
                    if keys:
                        left,right=keys[-2:]
                        for left,right in zip(keys,keys[1:]):
                            if age<=right['time']:break
                        f=max(0.,min(1.,(age-left['time'])/(right['time']-left['time'])))
                        local=[[u+(v-u)*f for u,v in zip(p,q)] for p,q in zip(left['points'],right['points'])]
                        bx,by=11+a.index*10,(10,23)[i]-2.4
                        points=[[bx-v[1],by+v[0],1.1+v[2]] for v in local]
                    points_by_arm[a.index]=points
                    phase='idle' if a.parcel is None else 'picking' if age<1.2 else 'carrying' if age<3.4 else 'placing' if age<4.15 else 'returning'
                    arms.append({'id':i*4+a.index+1,'line':i+1,'cell':a.index+1,'cycles':a.cycles,'state':phase,'points':points})
                y=(10,23,8,21)[i]
                belt=self.store.scene['belts'][i]
                for item in line.parcels:
                    z=support_height(belt,item.x,belt['parcel_size'][0]/2)+belt['parcel_size'][2]/2+CONTACT_GAP
                    pos=[item.x,y,z]
                    if item.mode=='carried' and item.arm is not None and points_by_arm.get(item.arm):
                        pos=list(points_by_arm[item.arm][-1]);pos[2]-=belt['parcel_size'][2]/2
                    parcels.append({'id':item.index,'position':pos,'mode':item.mode,'batch_id':item.batch_id,'visible':item.mode not in ('idle','outfeed')})
                belts.append({'id':i+1,'name':('Lắp ráp' if i<2 else 'Đóng gói')+f' {i%2+1}','speed':line.speed,'outputs':line.output,'running':True,'parcels':parcels})
            self.store.factory_telemetry({'version':1,'layout_version':2,'factory_time':sim,'physics_steps':int(sim*60),'running':True,'failed':False,'runtime_id':'demo-runtime','process':self.simulation.process.snapshot(),'flow_markers':station_markers(self.simulation.flow.snapshot()),
                                          'forklift':self.simulation.forklift.snapshot(),'animation_mode':'continuous','belts':belts,'arms':arms,'arm_cycles':sum(a['cycles'] for a in arms),'belt_outputs':sum(b['outputs'] for b in belts)})

    def close(self):self.stop.set();self.thread.join(timeout=2.)
