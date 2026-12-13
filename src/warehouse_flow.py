"""Finite six-stage material flow, independent of ROS/USD and wall-clock time.

One raw unit becomes one finished unit (a demonstration recipe). Intake/putaway
are scripted station work; three AGV legs and two real belt completions gate
progress. A run is intentionally finite and never invents replenishment.
"""
from fleet_config import ROBOT_IDS,FLEET_SIZE,LEFT_COUNT,LEFT_IDS,RIGHT_IDS
from collections import Counter
from copy import deepcopy
from warehouse_routes import FLOW_ROBOTS

STAGES = {
    'inbound_wait':'Xe nâng đến nhận hàng nhập','inbound_transit':'Xe nâng đưa hàng vào kho',
    'receiving':'Bãi hàng nhập', 'putaway_wait':'Chờ AGV nhập kệ','putaway_transit':'AGV đưa hàng lên kệ', 'stored':'Lưu trữ',
    'supply_wait':'Chờ AGV cấp liệu', 'supply_transit':'AGV cấp nguyên liệu',
    'production_queue':'Chờ dây chuyền', 'producing':'Sản xuất',
    'produced':'Thành phẩm chờ chuyển', 'transfer_wait':'Chờ nhận thành phẩm',
    'transfer_transit':'Chuyển sang đóng gói', 'packing_queue':'Chờ đóng gói',
    'packing':'Đóng gói', 'packed':'Đã đóng gói',
    'shipping_wait':'Chờ AGV xuất hàng', 'shipping_transit':'Chở tới bãi tập kết',
    'stockpiled':'Đã tập kết', 'forklift_wait':'Xe nâng đến nhận',
    'forklift_transit':'Xe nâng chở ra xe tải',
    'shipped':'Đã xuất hàng',
}
LEGS = {
    'putaway': ('receiving','putaway_wait','putaway_transit','stored','receiving','storage'),
    'supply': ('stored','supply_wait','supply_transit','production_queue','storage','assembly'),
    'transfer': ('produced','transfer_wait','transfer_transit','packing_queue','assembly_out','packing'),
    'shipping': ('packed','shipping_wait','shipping_transit','stockpiled','packing_out','staging'),
}
STAGE_LOCATIONS = {
    'inbound_wait':'receiving_truck','inbound_transit':'inbound_forklift','putaway_wait':'receiving','putaway_transit':'agv',
    'receiving':'receiving','stored':'storage', 'supply_wait':'storage',
    'supply_transit':'agv', 'production_queue':'assembly','producing':'assembly',
    'produced':'assembly_out','transfer_wait':'assembly_out','transfer_transit':'agv',
    'packing_queue':'packing','packing':'packing','packed':'packing_out',
    'shipping_wait':'packing_out','shipping_transit':'agv','stockpiled':'staging',
    'forklift_wait':'staging','forklift_transit':'forklift','shipped':'shipped',
}


class WarehouseFlow:
    def __init__(self, run_id, count=10):
        if isinstance(count,bool) or not isinstance(count,int) or not 1<=count<=52:
            raise ValueError('batch count must be 1..52')
        self.run_id=run_id;self.time=0.;self.events=[];self.seq=0
        self.batches={}
        self.rotation={leg:0 for leg in LEGS}
        for index in range(count):
            key=f'LOT-{run_id}-{index+1:03}'
            self.batches[key]={'id':key,'qty':1,'raw_sku':'SIM-RAW','product_sku':'SIM-FG',
                               'stage':'receiving','line':index%2,'robot':None,
                               'received_at':index*2.,'updated':0.,'owner_robot':None,'side':'left' if index%2==0 else 'right'}
            self._event(self.batches[key],'receiving')

    def _event(self,batch,stage,leg=None,robot=None):
        self.seq+=1
        self.events.append({'seq':self.seq,'batch_id':batch['id'],'stage':stage,
                            'sim_time':self.time,'qty':batch['qty'],'leg':leg,'robot':robot})

    def _move(self,batch,stage,leg=None,robot=None):
        batch.update(stage=stage,updated=self.time,robot=robot)
        self._event(batch,stage,leg,robot)

    def advance(self,dt):
        if dt<0:raise ValueError('dt must be nonnegative')
        self.time+=dt
        for b in self.batches.values():
            if b['stage']=='receiving' and self.time>=b['received_at']+5.:
                self._move(b,'stored')

    def claim(self,busy=None):
        # A robot may have one assigned trip; multiple legs/lots may coexist.
        busy=set(busy or ())
        busy.update(b['robot'] for b in self.batches.values() if b['robot'] is not None)
        owned={b['owner_robot'] for b in self.batches.values() if b.get('owner_robot') and b['stage'] not in ('stockpiled','forklift_wait','forklift_transit','shipped')}
        for leg in ('shipping','transfer','supply'):
            robots=FLOW_ROBOTS[leg];offset=self.rotation[leg]
            candidates=[robots[(offset+j)%len(robots)] for j in range(len(robots))]
            for robot in candidates:
                if robot in busy or (leg=='supply' and robot in owned):continue
                ready=next((b for b in self.batches.values()
                            if b['stage']==LEGS[leg][0] and
                            ((leg=='supply' and b['line']==int(robot>LEFT_COUNT)) or
                             (leg!='supply' and b.get('owner_robot')==robot))),None)
                if ready:
                    self.rotation[leg]=(robots.index(robot)+1)%len(robots)
                    if leg=='supply':ready['owner_robot']=robot
                    self._move(ready,LEGS[leg][1],leg,robot)
                    source=('storage_left' if robot<=LEFT_COUNT else 'storage_right') if leg=='supply' else LEGS[leg][4]
                    return {'batch_id':ready['id'],'leg':leg,'robot':robot,
                            'source':source,'destination':LEGS[leg][5]}
        return None

    def pickup(self,task):
        b=self.batches[task['batch_id']];states=LEGS[task['leg']]
        if b['stage']==states[1] and b['robot']==task['robot']:
            self._move(b,states[2],task['leg'],task['robot']);return True
        return False

    def deliver(self,task):
        b=self.batches[task['batch_id']];states=LEGS[task['leg']]
        if b['stage']==states[2] and b['robot']==task['robot']:
            self._move(b,states[3],task['leg']);return True
        return False

    def forklift_claim(self):
        batch=next((b for b in self.batches.values() if b['stage']=='stockpiled'),None)
        if batch is None:return None
        self._move(batch,'forklift_wait',leg='forklift')
        return batch['id']

    def forklift_pickup(self,key):
        batch=self.batches[key]
        if batch['stage']!='forklift_wait':return False
        self._move(batch,'forklift_transit',leg='forklift');return True

    def forklift_deliver(self,key):
        batch=self.batches[key]
        if batch['stage']!='forklift_transit':return False
        self._move(batch,'shipped',leg='forklift');return True

    def feedback(self,data):
        if not isinstance(data,dict) or data.get('run_id')!=self.run_id:return
        for kind,queued,active,done in (('production','production_queue','producing','produced'),
                                        ('packing','packing_queue','packing','packed')):
            for key in data.get('active',{}).get(kind,[]):
                b=self.batches.get(key)
                if b and b['stage']==queued:self._move(b,active)
            for key in data.get('completed',{}).get(kind,[]):
                b=self.batches.get(key)
                if b and b['stage'] in (queued,active):self._move(b,done)

    def snapshot(self):
        stock=Counter();counts=Counter()
        for b in self.batches.values():
            stock[STAGE_LOCATIONS[b['stage']]]+=b['qty'];counts[b['stage']]+=1
        return {'version':1,'run_id':self.run_id,'time':self.time,
                'recipe':{'raw_sku':'SIM-RAW','product_sku':'SIM-FG','ratio':'1:1','simulated':True},
                'batches':deepcopy(list(self.batches.values())), 'events':deepcopy(self.events),
                'stock':dict(stock),'counts':dict(counts),'total':len(self.batches),
                'shipped':counts['shipped'],'finished':counts['shipped']==len(self.batches)}


def station_markers(flow):
    """Visual-only scripted buffers; hidden while the lot is on an AGV/belt."""
    if (flow or {}).get('continuous'):
        from continuous_flow import markers
        return markers(flow)
    bases={'receiving':(115,9,.45),'stored':(43,50,.45),'supply_wait':(43,50,.45),
           'produced':(47,23,.45),'transfer_wait':(47,23,.45),
           'packed':(99,27,.45),'shipping_wait':(99,27,.45),
           'stockpiled':(113,33,.45),'forklift_wait':(113,33,.45),'shipped':(124,22,1.)}
    counts={};out=[]
    for batch in (flow or {}).get('batches',[]):
        base=bases.get(batch['stage'])
        if batch['stage'] in ('stored','supply_wait') and batch['line']==1:base=(85,50,.45)
        if base is None:continue
        index=counts.get(base,0);counts[base]=index+1
        out.append({'batch_id':batch['id'],'stage':batch['stage'],
                    'position':[base[0]+index%2*.8,base[1]+(index//2%2)*.8,base[2]+(index//4)*.55]})
    return out
