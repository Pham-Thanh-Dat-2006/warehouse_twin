"""Read-only material receipts/dispatches and rack addresses from tracked flow."""
import json
import math
from continuous_layout import RACKS
from warehouse_flow import STAGES


def rack_inventory(flow):
    enabled={r['id'] for r in (flow or {}).get('racks',[])}
    batches=(flow or {}).get('batches',[])
    result=[]
    for rack in RACKS:
        present=[];incoming=[]
        for b in batches:
            if b.get('rack')!=rack['id']:continue
            target=present if b['stage'] in ('stored','supply_wait') else incoming if b['stage'] in ('putaway_wait','putaway_transit') else None
            if target is not None:target.append({k:b.get(k) for k in ('id','qty','raw_sku','stage','robot','updated','opening_stock')})
        reserved=sum(b['qty'] for b in present if b['stage']=='supply_wait')
        stored=sum(b['qty'] for b in present)
        result.append({**rack,'address':f'{"A" if rack["side"]=="left" else "B"}-{rack["row"]+1:02}-{rack["bay"]+1:02}',
                       'enabled':rack['id'] in enabled,'stored':stored,'reserved':reserved,
                       'available':stored-reserved,'incoming':sum(b['qty'] for b in incoming),
                       'lots':present+incoming,'status':'inactive' if rack['id'] not in enabled else 'reserved' if reserved else 'occupied' if stored else 'incoming' if incoming else 'empty'})
    return result


def report(db,flow):
    flow=flow or {};run=flow.get('run_id');current_time=float(flow.get('time',0))
    sessions=[]
    for row in db.execute('SELECT run_id,snapshot,status,updated FROM flow_runs ORDER BY updated DESC,rowid DESC'):
        s=json.loads(row['snapshot'])
        if not s.get('continuous'):continue
        sessions.append({'run_id':row['run_id'],'received':s.get('received',0),'shipped':s.get('shipped',0),
                         'opening':s.get('initial_stock',0),'status':row['status'],'updated':row['updated']})
    events=[]
    if run:
        for row in db.execute("SELECT payload FROM flow_events WHERE run_id=? AND stage IN ('receiving','shipped') ORDER BY seq",(run,)):
            e=json.loads(row['payload']);events.append({**e,'direction':'in' if e['stage']=='receiving' else 'out','run_id':run})
    received=int(flow.get('received',0));shipped=int(flow.get('shipped',0))
    opening=int(flow.get('initial_stock',0))
    # Goods are physically inside after F1 delivery and until F0 truck handoff.
    inside=opening+received-shipped if flow.get('continuous') else None
    interval=max(10,math.ceil(current_time/12/10)*10)
    trend=[{'start':i*interval,'received':0,'shipped':0} for i in range(12)]
    observed={'received':0,'shipped':0}
    for e in events:
        field='received' if e['direction']=='in' else 'shipped'
        observed[field]+=e['qty'];trend[min(11,int(e['sim_time']//interval))][field]+=e['qty']
    racks=rack_inventory(flow)
    return {'run_id':run,'fresh':flow.get('fresh',False),'continuous':bool(flow.get('continuous')),
            'current':{'received':received,'shipped':shipped,'opening':opening,'inside':inside,
                       'stored':sum(r['stored'] for r in racks),'inbound_pending':sum(b.get('qty',1) for b in flow.get('batches',[]) if b['stage'] in ('inbound_wait','inbound_transit'))},
            'all_sessions':{'received':sum(s['received'] for s in sessions),'shipped':sum(s['shipped'] for s in sessions),'runs':len(sessions)},
            'sessions':sessions[:30],'movements':list(reversed(events[-60:])),
            'trend':trend,'interval':interval,'coverage':{**observed,'complete':observed['received']==received and observed['shipped']==shipped},
            'racks':racks,'stage_names':STAGES,'unit':'lô mô phỏng',
            'rack_summary':{'total':len(racks),'enabled':sum(r['enabled'] for r in racks),
                            'occupied':sum(r['stored']>0 for r in racks),'stored':sum(r['stored'] for r in racks),
                            'incoming':sum(r['incoming'] for r in racks),'reserved':sum(r['reserved'] for r in racks)}}
