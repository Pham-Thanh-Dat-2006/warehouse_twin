"""Run finite batches through the actual conveyor/workcell model.

Repeated dispatcher snapshots do not insert duplicate cartons. Completion is
reported only after a batch exits the assigned line; no duration-based shortcut.
"""
from factory_cycle_core import create_factory


class FactoryProcess:
    def __init__(self,run_id):
        self.run_id=run_id;self.lines=create_factory(controlled=True)
        self.commands=[];self.accepted={'production':set(),'packing':set()}
        self.completed={'production':set(),'packing':set()}

    def sync(self,flow):
        if flow.get('run_id')!=self.run_id:raise ValueError('Factory process run mismatch')
        self.commands=flow.get('batches',[])
        if flow.get('continuous'):
            live={b['id'] for b in self.commands}
            for kind in self.accepted:
                self.accepted[kind].intersection_update(live);self.completed[kind].intersection_update(live)

    def step(self,dt):
        for batch in self.commands:
            stage=batch['stage']
            kind='production' if stage in ('production_queue','producing') else 'packing' if stage in ('packing_queue','packing') else None
            if kind is None or batch['id'] in self.accepted[kind]:continue
            line=int(batch['line'])+(0 if kind=='production' else 2)
            if self.lines[line].feed(batch['id']):self.accepted[kind].add(batch['id'])
        for index,line in enumerate(self.lines):
            line.step(dt)
            kind='production' if index<2 else 'packing'
            for parcel in line.parcels:
                if parcel.mode=='outfeed' and parcel.batch_id in self.accepted[kind]:
                    self.completed[kind].add(parcel.batch_id)

    def snapshot(self):
        return {'run_id':self.run_id,
                'active':{kind:sorted(ids-self.completed[kind]) for kind,ids in self.accepted.items()},
                'completed':{kind:sorted(ids) for kind,ids in self.completed.items()}}
