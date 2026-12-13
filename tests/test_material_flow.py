"""Six-stage conservation, dependency gates and finite conveyor integration."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'src'),str(Path(__file__).resolve().parents[1]/'web')]
from warehouse_flow import WarehouseFlow
from factory_process import FactoryProcess
from flow_simulation import FlowSimulation
from model import Warehouse
from fleet_traffic import FleetTraffic,route_conflict
from warehouse_routes import distance
from fleet_config import FLEET_SIZE,LEFT_COUNT,STARTS,RIGHT_IDS


class MaterialFlow(unittest.TestCase):
    def test_waits_for_real_output_and_rejects_wrong_run_and_early_feedback(self):
        f=WarehouseFlow('gated',1)
        self.assertIsNone(f.claim())
        f.advance(5);task=f.claim();self.assertEqual(task['leg'],'supply')
        self.assertFalse(f.deliver(task));self.assertTrue(f.pickup(task));self.assertFalse(f.pickup(task))
        self.assertTrue(f.deliver(task));self.assertFalse(f.deliver(task))
        p=FactoryProcess('gated');p.sync(f.snapshot());p.step(1)
        self.assertEqual(p.snapshot()['completed']['production'],[])
        f.feedback({'run_id':'other','completed':{'production':list(f.batches)}})
        f.feedback({'run_id':'gated','completed':{'packing':list(f.batches)}})
        self.assertIsNone(f.claim())
        for _ in range(1700):p.sync(f.snapshot());p.step(.1);f.feedback(p.snapshot())
        self.assertEqual(f.claim()['leg'],'transfer')
        self.assertEqual(sum(line.output for line in p.lines),1)
        for _ in range(400):p.step(.1)
        self.assertEqual(sum(line.output for line in p.lines),1,'No automatic carton recycling')

    def test_full_chain_conserves_units_uses_all_robots_and_all_arms(self):
        sim=FlowSimulation(count=FLEET_SIZE,speed=.9,dwell=.2)
        peak=0
        for _ in range(16000):
            sim.step(.5)
            snap=sim.flow.snapshot()
            for i,p in sim.poses.items():
                for j,q in sim.poses.items():
                    if i<j:self.assertGreaterEqual(distance(p,q),2.,(sim.sim,i,j,p,q))
            self.assertEqual(sum(snap['stock'].values()),FLEET_SIZE)
            peak=max(peak,len(sim.traffic.owners))
            owners=list(sim.traffic.owners&sim.active.keys())
            for i in owners:
                if sim.forklift.task:self.assertFalse(sim.forklift.blocks(i,sim.active[i]))
                for j in owners:
                    if i!=j:self.assertFalse(sim.traffic.conflict(i,sim.active[i],j,sim.active[j]))
            if snap['finished'] and not sim.active and sim.forklift.task is None:break
        else:self.fail('Finite flow did not complete')
        self.assertGreaterEqual(peak,2,'Disjoint roles never ran concurrently')
        self.assertEqual(snap['shipped'],FLEET_SIZE)
        self.assertEqual(sim.forklift.completed,FLEET_SIZE)
        self.assertEqual(len({b['owner_robot'] for b in snap['batches']}),FLEET_SIZE)
        for b in snap['batches']:
            self.assertEqual(b['line'],int(b['owner_robot']>LEFT_COUNT))
            self.assertEqual({e['robot'] for e in snap['events'] if e['batch_id']==b['id'] and e['robot']}, {b['owner_robot']})
        self.assertTrue(all(n>0 for n in sim.completed.values()),sim.completed)
        self.assertTrue(all(a.cycles>0 for line in sim.process.lines for a in line.arms))
        self.assertEqual([line.output for line in sim.process.lines],[5,5,5,5])
        wanted=['receiving','stored','supply_wait','supply_transit','production_queue','producing',
                'produced','transfer_wait','transfer_transit','packing_queue','packing',
                'packed','shipping_wait','shipping_transit','stockpiled','forklift_wait','forklift_transit','shipped']
        for key in sim.flow.batches:
            self.assertEqual([e['stage'] for e in snap['events'] if e['batch_id']==key],wanted)
        before=sim.process.snapshot();sim.step(100)
        self.assertEqual(sim.process.snapshot(),before)

    def test_web_persists_deduplicates_and_keeps_interrupted_runs(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'stock.sqlite';w=Warehouse(path)
            f=WarehouseFlow('one',2)
            packet={'version':1,'run_id':'one','robots':{},'flow':f.snapshot()}
            w.factory_state(packet);w.factory_state(packet)
            self.assertEqual(w.db.execute('SELECT COUNT(*) FROM flow_events').fetchone()[0],2)
            old=packet['flow'];f.advance(6);packet['flow']=f.snapshot();w.factory_state(packet)
            count=w.db.execute('SELECT COUNT(*) FROM flow_events').fetchone()[0]
            packet['flow']=old;w.factory_state(packet)
            self.assertEqual(w.flow['counts']['stored'],1)
            self.assertEqual(w.db.execute('SELECT COUNT(*) FROM flow_events').fetchone()[0],count)
            self.assertEqual(w.snapshot()['inventory'],[],'Simulation lots must not invent operator SKU stock')
            self.assertEqual(w.snapshot()['jobs'],[],'Pipeline trips must not bind legacy orders')
            with self.assertRaises(ValueError):w.create_job({'sku':'SIM-RAW','qty':1,'destination':'assembly'})
            w.close();w=Warehouse(path)
            self.assertEqual(w.flow['run_id'],'one');self.assertFalse(w.snapshot()['flow']['fresh'])
            f2=WarehouseFlow('two',1)
            w.factory_state({'version':1,'run_id':'two','robots':{},'flow':f2.snapshot()})
            self.assertEqual(w.db.execute("SELECT status FROM flow_runs WHERE run_id='one'").fetchone()[0],'interrupted')
            self.assertEqual(w.snapshot()['flow']['shipped'],0)
            w.factory_state({'version':1,'run_id':'one','robots':{},'flow':f.snapshot()})
            self.assertEqual(w.flow['run_id'],'two','Late packets must not resurrect a retired run')
            self.assertEqual(w.master['run_id'],'two')
            w.close()

    def test_agv_delivery_counters_are_monotonic_and_persist_per_run(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'deliveries.sqlite';w=Warehouse(path)
            packet={'version':1,'run_id':'run-a','robots':{'1':{'active':False,'delivered':2}}}
            w.factory_state(packet);w.factory_state(packet)
            self.assertEqual(w.snapshot()['kpis']['agv_delivered'],2)
            packet['robots']['1']['delivered']=1;w.factory_state(packet)
            self.assertEqual(w.fleet[1]['delivered_run'],2)
            self.assertEqual(w.snapshot()['kpis']['agv_delivered'],2)
            w.close();w=Warehouse(path)
            self.assertEqual(w.fleet[1]['delivered_total'],2)
            w.factory_state({'version':1,'run_id':'run-b','robots':{'1':{'delivered':1},'2':{'delivered':3}}})
            self.assertEqual(w.snapshot()['kpis']['agv_delivered'],6)
            self.assertEqual(w.fleet[1]['delivered_total'],3)
            self.assertEqual(w.fleet[2]['delivered_total'],3)
            self.assertEqual(w.snapshot()['inventory'],[])
            w.close()

    def test_both_feeders_move_before_any_production_completes(self):
        sim=FlowSimulation(speed=.9)
        sim.step(12)
        state=sim.state()
        self.assertTrue(state['robots']['1']['active'])
        self.assertTrue(state['robots']['6']['active'])
        self.assertFalse(state['robots']['1']['traffic_wait'])
        self.assertFalse(state['robots']['6']['traffic_wait'])
        self.assertEqual(sim.traffic.owners,{1,6})
        self.assertEqual(sim.process.snapshot()['completed']['production'],[])
        self.assertEqual(state['robots']['1']['task']['source'],'storage_left')
        self.assertEqual(state['robots']['6']['task']['source'],'storage_right')

    def test_traffic_reservations_parallel_corridors_and_fifo(self):
        traffic=FleetTraffic()
        def trip(leg,lot):return {'task':{'leg':leg,'batch_id':lot}}
        active={1:trip('supply','a'),2:trip('supply','b'),7:trip('shipping','c'),8:trip('shipping','d')}
        self.assertEqual(traffic.grant(active),{1,7})
        old_ticket=traffic.tickets[1]
        # A new task on the same robot gets a fresh ticket.
        active[1]=trip('supply','e')
        self.assertEqual(traffic.grant(active),{2,7})
        self.assertGreater(traffic.tickets[1],old_ticket)
        self.assertLess(traffic.tickets[2],traffic.tickets[1])
        del active[7]
        self.assertEqual(traffic.grant(active),{2,8})
        crossing=[('pickup',[(0,0),(10,10)])]
        self.assertTrue(route_conflict(crossing,[('pickup',[(0,10),(10,0)])]))
        self.assertFalse(route_conflict([('p',[(0,0),(10,0)])],[('p',[(0,4),(10,4)])]))
        self.assertTrue(route_conflict([('p',[(0,0),(10,0)])],[('p',[(0,3),(10,3)])]))

    def test_forklift_is_required_after_agv_stockpiles(self):
        f=WarehouseFlow('handoff',1);f.advance(5)
        task=f.claim();owner=task['robot'];f.pickup(task);f.deliver(task)
        key=task['batch_id'];f.feedback({'run_id':f.run_id,'completed':{'production':[key]}})
        task=f.claim();self.assertEqual(task['robot'],owner);f.pickup(task);f.deliver(task)
        f.feedback({'run_id':f.run_id,'completed':{'packing':[key]}})
        task=f.claim();self.assertEqual(task['robot'],owner);f.pickup(task);f.deliver(task)
        self.assertEqual(f.batches[key]['stage'],'stockpiled');self.assertEqual(f.snapshot()['shipped'],0)
        from forklift_cycle import ForkliftCycle
        forklift=ForkliftCycle()
        forklift.step(1.,f,{owner:{'task':task,'phase':2,'position':(115,31)}},set())
        self.assertIsNone(forklift.task,'Forklift must wait for an AGV physically occupying the berth')
        key=f.forklift_claim();self.assertFalse(f.forklift_deliver(key))
        self.assertTrue(f.forklift_pickup(key));self.assertTrue(f.forklift_deliver(key))
        self.assertFalse(f.forklift_deliver(key));self.assertEqual(f.snapshot()['shipped'],1)

    def test_next_pickup_is_granted_while_previous_vehicle_is_returning(self):
        traffic=FleetTraffic()
        active={1:{'task':{'leg':'supply','batch_id':'delivered'},'phase':2,
                   'index':2,'position':(7,30)},
                2:{'task':{'leg':'supply','batch_id':'next'},'phase':0,
                   'index':1,'position':(10,38.2)}}
        self.assertEqual(traffic.grant(active,positions={1:(7,30),2:(10,38.2)}),{1,2})
        self.assertNotEqual(active[1]['position'],(10,33),'First vehicle must still be away from home')
        active[6]={'task':{'leg':'supply','batch_id':'right-return'},'phase':2,'index':2,'position':(48.8,28)}
        active[7]={'task':{'leg':'supply','batch_id':'right-next'},'phase':0,'index':1,'position':(110,40.8)}
        self.assertEqual(traffic.grant(active,positions={i:s['position'] for i,s in active.items()}),{1,2,6,7})
        # A berth occupied by an unloaded vehicle cannot be driven through.
        waiting={1:{'task':{'leg':'supply','batch_id':'standing'},'phase':2,
                    'index':1,'position':(2.7,27)},
                 2:{'task':{'leg':'supply','batch_id':'loaded'},'phase':1,
                    'index':1,'position':(43,49)}}
        granted=FleetTraffic().grant(waiting,positions={1:(2.7,27),2:(43,49)})
        self.assertNotIn(2,granted)

    def test_new_leg_on_same_lot_releases_old_traffic_lock(self):
        t=FleetTraffic()
        active={1:{'task':{'leg':'supply','batch_id':'one'}},6:{'task':{'leg':'supply','batch_id':'two'},'phase':1}}
        self.assertEqual(t.grant(active),{1,6})
        active[1]['task']['leg']='transfer'
        self.assertNotIn(1,t.grant(active),'Changing leg must obtain a new corridor reservation')

    def test_no_material_without_supply_and_reset_clears_process(self):
        process=FactoryProcess('empty');process.sync(WarehouseFlow('empty').snapshot())
        process.step(1000)
        self.assertTrue(all(p.mode=='idle' for line in process.lines for p in line.parcels))
        self.assertTrue(all(line.output==0 for line in process.lines))
        with self.assertRaises(ValueError):WarehouseFlow('bad',0)
        with self.assertRaises(ValueError):WarehouseFlow('bad',53)
        with self.assertRaises(ValueError):process.sync({'run_id':'wrong'})

if __name__=='__main__':unittest.main(verbosity=2)
