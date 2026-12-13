"""Actual dispatcher callbacks in continuous mode; no DDS or live motor commands."""
import runpy,time,math,json
from pathlib import Path
from types import SimpleNamespace as S
ns=runpy.run_path(str(Path(__file__).with_name('test_warehouse_cycle_dispatch.py')))
fixture=ns['fixture'];make_cycle_node=ns['make_cycle_node']
from continuous_navigation import Navigator
from continuous_flow import ContinuousFlow
from continuous_forklifts import ContinuousForklifts
from fleet_traffic import RollingTraffic
from factory_process import FactoryProcess
from fleet_config import ROBOT_IDS
Cycles=make_cycle_node(S(dwell=.2,pipeline=True,require_factory=True,continuous=True))
n,clock,logs,goals,enabled=fixture(Cycles)
n.run_id='continuous-dispatch-test';n.navigator=Navigator.load();n.continuous=True
n.flow=ContinuousFlow(n.run_id,n.navigator.data['racks']);n.flow_sim=None
n.process_at=0.;n.process_runtime=None;n.traffic=RollingTraffic();n.forklift=ContinuousForklifts()
process=FactoryProcess(n.run_id);peak=0;imported_shipped=False
# A running old Isaac process must not drive a new layout's negative-x routes.
n.production_feedback(S(data=json.dumps({'version':1,'runtime_id':'old-runtime','process':process.snapshot()})))
assert n.fault and 'outdated' in n.fault
n.fault=None
print('PASS: outdated Isaac layout is rejected before AGV motion',flush=True)
for tick in range(22000):
    clock[0]+=.2
    for i,s in list(n.active.items()):
        if not enabled.get(i) or s['goal'] is None:continue
        x,y,a=n.world[i][0];tx,ty=s['points'][s['index']];gap=math.hypot(tx-x,ty-y)
        move=min(gap,.18)
        if gap:n.world[i]=((x+(tx-x)*move/gap,y+(ty-y)*move/gap,math.atan2(ty-y,tx-x)),time.monotonic(),0)
    process.sync(n.flow.snapshot());process.step(.2)
    n.factory_heartbeat(S(data=True))
    n.production_feedback(S(data=json.dumps({'version':1,'layout_version':2,'runtime_id':'continuous-runtime','process':process.snapshot()})))
    for i in ROBOT_IDS:
        for stream in ('world','odom','pair','scan'):n.seen[i,stream]=(int(clock[0]*1e9),time.monotonic())
    n.tick();assert n.fault is None,(n.fault,logs[-8:])
    peak=max(peak,sum(enabled.values()))
    imported_shipped |= any(b['stage']=='shipped' and not b['opening_stock'] for b in n.flow.batches.values())
    if imported_shipped and n.flow.shipped_total>=12 and all(n.delivered.get(i,0)>0 for i in ROBOT_IDS):break
else:raise AssertionError(('Continuous dispatcher did not sustain inbound-to-truck flow',n.flow.snapshot()['counts'],n.delivered,logs[-8:]))
assert peak>=5,peak
assert sum(n.flow.snapshot()['stock'].values())==n.flow.created
n.publish_factory(force=True)
assert n.factory_messages[-1]['flow']['continuous'] and not n.factory_messages[-1]['flow']['finished']
assert n.factory_messages[-1]['flow']['forklift']['inbound']['completed']>0
print(f'PASS: actual continuous dispatcher callbacks, imported lots reach truck, all ten deliver, peak grants={peak}; sim={n.flow.time:.1f}s, shipped={n.flow.shipped_total}')
