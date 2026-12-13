"""Continuous operation, material conservation, bounded state and vehicle separation."""
import sys,math,json,tempfile,unittest
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'src'),str(Path(__file__).resolve().parents[1]/'web')]
from continuous_simulation import ContinuousSimulation
from continuous_flow import ContinuousFlow
from continuous_navigation import Navigator
from continuous_forklifts import ContinuousForklifts
from model import Warehouse

class ContinuousTests(unittest.TestCase):
    def test_intake_requires_open_door_and_real_forklift_handoff(self):
        flow=ContinuousFlow('no-opening',Navigator.load().data['racks'],opening=False)
        forklifts=ContinuousForklifts()
        flow.advance(3.9);forklifts.step(1.,flow,{},set())
        self.assertEqual(flow.created,0)
        flow.advance(.1);forklifts.step(.1,flow,{},set())
        self.assertEqual(flow.created,4);self.assertEqual(flow.received,0)
        self.assertIsNone(flow.claim())
        for _ in range(150):
            flow.advance(.5);forklifts.step(.5,flow,{},set())
            if flow.received:break
        self.assertEqual(flow.received,4)
        task=flow.claim(positions={})
        self.assertEqual(task['leg'],'putaway');self.assertIn(task['robot'],(1,2,3,4,5))
        self.assertFalse(flow.deliver(task));self.assertTrue(flow.pickup(task));self.assertTrue(flow.deliver(task))
        self.assertEqual(flow.batches[task['batch_id']]['stage'],'stored')
    def test_stage_workers_handoff_and_avoid_occupied_pickups(self):
        f=ContinuousFlow('handoff',Navigator.load().data['racks'])
        t=f.claim(only_robot=3);self.assertEqual(t['leg'],'supply')
        f.pickup(t);f.deliver(t);key=t['batch_id']
        f.feedback({'run_id':f.run_id,'completed':{'production':[key]}})
        # Isolate this produced lot to prove it can change carrier.
        for b in f.batches.values():
            if b['stage']=='produced' and b['id']!=key:b['stage']='production_queue'
        from continuous_layout import ASSEMBLY_OUT
        for b in f.batches.values():
            if b['stage']=='packed':b['stage']='packing_queue'
        self.assertIsNone(f.claim(only_robot=6,positions={7:ASSEMBLY_OUT[f.batches[key]['line']]}))
        t2=f.claim(only_robot=6);self.assertEqual(t2['batch_id'],key);self.assertEqual(t2['leg'],'transfer')
        self.assertNotEqual(t['robot'],t2['robot'])
    def test_one_hour_replenishes_uses_every_worker_and_keeps_state_bounded(self):
        sim=ContinuousSimulation();minimum=100.;peak=0;received=set();used_racks=set()
        first_shipped=None;last_progress=0;last_shipped=0
        for tick in range(36000):
            sim.step(.1)
            minimum=min(minimum,min(math.dist(sim.poses[i][:2],sim.poses[j][:2]) for i in sim.poses for j in sim.poses if i<j))
            peak=max(peak,len(sim.traffic.owners))
            for s in sim.active.values():
                if s['task']['leg']=='putaway':used_racks.add(s['task']['rack'])
            if tick%100==0:
                snap=sim.flow.snapshot()
                self.assertEqual(sum(snap['stock'].values()),snap['total'])
                self.assertLessEqual(snap['wip'],snap['wip_limit'])
                self.assertLessEqual(len(snap['batches']),snap['wip_limit']+8)
                self.assertLessEqual(len(snap['events']),256)
                self.assertFalse(snap['finished'])
                for kind,values in sim.process.accepted.items():self.assertLessEqual(len(values),snap['wip_limit']+8)
            if sim.flow.shipped_total>last_shipped:
                last_shipped=sim.flow.shipped_total;last_progress=sim.sim
                if first_shipped is None:first_shipped=sim.sim
        self.assertGreaterEqual(sim.flow.shipped_total,35)
        self.assertGreater(sim.flow.received,36)
        self.assertLess(sim.sim-last_progress,300)
        self.assertTrue(all(count>0 for count in sim.delivered.values()),sim.delivered)
        self.assertGreaterEqual(len(used_racks),12)
        self.assertGreaterEqual(minimum,2.)
        self.assertGreaterEqual(peak,7)
        self.assertTrue(all(line.output>0 for line in sim.process.lines))
        self.assertTrue(any(b['stage']=='shipped' and not b['opening_stock'] for b in sim.flow.batches.values()))
        with tempfile.TemporaryDirectory() as d:
            w=Warehouse(Path(d)/'continuous.sqlite',demo=True)
            try:
                w.factory_state(sim.state());before=w.db.execute('SELECT COUNT(*) FROM flow_events').fetchone()[0]
                w.factory_state(sim.state());after=w.db.execute('SELECT COUNT(*) FROM flow_events').fetchone()[0]
                self.assertEqual(before,after)
                self.assertEqual(w.snapshot()['flow']['shipped'],sim.flow.shipped_total)
                self.assertTrue(all(r['role'] for r in w.snapshot()['robots']))
            finally:w.close()
        print(f'CONTINUOUS: shipped={sim.flow.shipped_total}, inbound={sim.flow.received}, racks={len(used_racks)}, peak grants={peak}, min separation={minimum:.3f}m',flush=True)

if __name__=='__main__':unittest.main(verbosity=2)
