"""Continuous, bounded WIP with independent stage workers and real forklift intake."""
import math
from collections import Counter
from copy import deepcopy
from warehouse_flow import WarehouseFlow,LEGS,STAGE_LOCATIONS
from continuous_layout import ROLES,ROLE_NAMES,RECEIVING_PORTS,ASSEMBLY_IN,ASSEMBLY_OUT,PACKING_IN,PACKING_OUT,STAGING_PORTS

class ContinuousFlow(WarehouseFlow):
    def __init__(self,run_id,racks,wip_limit=36,opening=True):
        if wip_limit<28 or wip_limit>100:raise ValueError('Continuous WIP limit must be 28..100')
        self.run_id=run_id;self.time=0.;self.events=[];self.seq=0;self.batches={}
        self.racks={r['id']:r for r in racks};self.rack_ids=list(self.racks)
        if not self.racks:raise ValueError('No reachable rack bays')
        self.continuous=True;self.wip_limit=wip_limit;self.created=0;self.received=0
        self.shipped_total=0;self.initial_stock=0;self.rack_cursor=0;self.robot_cursor=0
        if opening:
            # Explicit simulated opening stock and WIP: workers need not wait
            # for an empty factory to fill its entire two-belt pipeline.
            for stage,count in (('stored',10),('production_queue',4),('produced',4),
                                ('packing_queue',2),('packed',2),('stockpiled',2)):
                for index in range(count):self._new(stage,index%2,opening=True)
            self.initial_stock=self.created
    def _new(self,stage,line,opening=False):
        self.created+=1;key=f'LOT-{self.run_id}-{self.created:06}'
        rack=self.rack_ids[self.rack_cursor%len(self.rack_ids)];self.rack_cursor+=1
        r=self.racks[rack]
        b={'id':key,'qty':1,'raw_sku':'SIM-RAW','product_sku':'SIM-FG','stage':stage,
           'line':line,'robot':None,'owner_robot':None,'side':r['side'],'rack':rack,
           'received_at':self.time,'updated':self.time,'opening_stock':opening,'carriers':{}}
        self.batches[key]=b;self._event(b,stage);return key
    def _event(self,batch,stage,leg=None,robot=None):
        super()._event(batch,stage,leg,robot)
        if len(self.events)>256:del self.events[:-256]
    def advance(self,dt):
        if dt<0:raise ValueError('negative dt')
        self.time+=dt
        shipped=[key for key,b in self.batches.items() if b['stage']=='shipped']
        for key in shipped[:-8]:del self.batches[key]
    def inbound_claim(self):
        if self.created-self.shipped_total+4>self.wip_limit:return None
        return [self._new('inbound_wait',k%2) for k in range(4)]
    def inbound_pickup(self,keys):
        if any(self.batches[k]['stage']!='inbound_wait' for k in keys):return False
        for k in keys:self._move(self.batches[k],'inbound_transit','inbound')
        return True
    def inbound_deliver(self,keys):
        if any(self.batches[k]['stage']!='inbound_transit' for k in keys):return False
        for k in keys:self._move(self.batches[k],'receiving','inbound')
        self.received+=len(keys);return True
    def _ports(self,b,leg,robot):
        line=b['line'];rack=tuple(self.racks[b['rack']]['port'])
        if leg=='putaway':return RECEIVING_PORTS[(robot-1)%2],rack,'receiving','storage_'+b['side']
        if leg=='supply':return rack,ASSEMBLY_IN[line],'storage_'+b['side'],'assembly'
        if leg=='transfer':return ASSEMBLY_OUT[line],PACKING_IN[line],'assembly_out','packing'
        return PACKING_OUT[line],STAGING_PORTS[line],'packing_out','staging'
    def claim(self,busy=None,only_robot=None,positions=None):
        busy=set(busy or ())
        busy.update(b['robot'] for b in self.batches.values() if b['robot'] is not None)
        reserved=set()
        for b in self.batches.values():
            if b.get('reserved_ports'):reserved.update(tuple(p) for p in b['reserved_ports'])
        robots=[only_robot] if only_robot else [((self.robot_cursor+i)%10)+1 for i in range(10)]
        for robot in robots:
            if robot in busy:continue
            primary=ROLES[robot]
            fallback={'putaway':'supply','supply':'putaway','transfer':'shipping','shipping':'transfer'}[primary]
            for leg in (primary,fallback):
                if leg==fallback and primary=='putaway' and not self.received:continue
                ready=[b for b in self.batches.values() if b['stage']==LEGS[leg][0]]
                ready.sort(key=lambda b:(b['line']!=(robot%2),b['updated'],b['id']))
                for b in ready:
                    pickup,drop,source,dest=self._ports(b,leg,robot)
                    if pickup in reserved:continue
                    if any(i!=robot and math.dist(p[:2],pickup)<2.8 for i,p in (positions or {}).items()):continue
                    b['reserved_ports']=[pickup];b['owner_robot']=robot;b['carriers'][leg]=robot
                    self._move(b,LEGS[leg][1],leg,robot);self.robot_cursor=robot%10
                    return {'batch_id':b['id'],'leg':leg,'robot':robot,'source':source,'destination':dest,
                            'line':b['line'],'rack':b['rack'],'pickup':pickup,'drop':drop,'continuous':True}
        return None
    def pickup(self,task):
        success=super().pickup(task)
        if success:self.batches[task['batch_id']].pop('reserved_ports',None)
        return success
    def deliver(self,task):
        success=super().deliver(task)
        if success:self.batches[task['batch_id']].pop('reserved_ports',None)
        return success
    def forklift_deliver(self,key):
        success=super().forklift_deliver(key)
        if success:self.shipped_total+=1
        return success
    def snapshot(self):
        stock=Counter();counts=Counter()
        for b in self.batches.values():stock[STAGE_LOCATIONS[b['stage']]]+=b['qty'];counts[b['stage']]+=1
        stock['shipped']=self.shipped_total;counts['shipped']=self.shipped_total
        return {'version':1,'continuous':True,'run_id':self.run_id,'time':self.time,
                'recipe':{'raw_sku':'SIM-RAW','product_sku':'SIM-FG','ratio':'1:1','simulated':True},
                'batches':deepcopy(list(self.batches.values())),'events':deepcopy(self.events),
                'stock':dict(stock),'counts':dict(counts),'total':self.created,'shipped':self.shipped_total,
                'finished':False,'wip':self.created-self.shipped_total,'wip_limit':self.wip_limit,
                'initial_stock':self.initial_stock,'received':self.received,'racks':list(self.racks.values()),
                'door_open':min(1.,self.time/4.),'roles':{str(i):{'id':role,'name':ROLE_NAMES[role]} for i,role in ROLES.items()}}

def markers(flow):
    out=[];racks={r['id']:r for r in flow.get('racks',[])};offsets=Counter()
    for b in flow.get('batches',[]):
        stage=b['stage'];line=b['line'];base=None
        if stage=='inbound_wait':base=(-10.5,16.,.45)
        elif stage in ('receiving','putaway_wait'):base=(8.,30.5,.45)
        elif stage in ('stored','supply_wait'):
            r=racks.get(b.get('rack'))
            if r:base=(*r['position'],.6)
        elif stage in ('produced','transfer_wait'):base=(*ASSEMBLY_OUT[line],.5)
        elif stage in ('packed','shipping_wait'):base=(*PACKING_OUT[line],.5)
        elif stage in ('stockpiled','forklift_wait'):base=(113.,33.,.45)
        elif stage=='shipped':base=(124.,22.,1.)
        if base is None:continue
        index=offsets[base];offsets[base]+=1
        out.append({'batch_id':b['id'],'stage':stage,'position':[base[0]+(index%2)*.65,base[1]+(index//2%2)*.65,base[2]+(index//4)*.52]})
    return out
