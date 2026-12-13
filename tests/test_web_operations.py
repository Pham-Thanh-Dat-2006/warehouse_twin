"""Tracked receipts/dispatches, rack reservations and persistence, without ROS."""
import sys
import tempfile
import unittest
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'src'),str(root/'web')]
from model import Warehouse
from continuous_flow import ContinuousFlow
from continuous_layout import RACKS

class Operations(unittest.TestCase):
    def setUp(self):
        self.store=Warehouse(':memory:');self.flow=ContinuousFlow('ops-one',RACKS[:3])
    def tearDown(self):self.store.close()
    def sync(self):
        self.store.record_flow(self.flow.snapshot());return self.store.operations()
    def test_opening_not_counted_as_receipts_and_real_handoffs(self):
        d=self.sync();self.assertEqual(d['current']['received'],0)
        self.assertEqual(d['current']['inside'],24);self.assertEqual(d['rack_summary']['stored'],10)
        keys=self.flow.inbound_claim();self.flow.inbound_pickup(keys)
        d=self.sync();self.assertEqual(d['current']['received'],0);self.assertEqual(d['current']['inside'],24)
        self.flow.inbound_deliver(keys)
        key=self.flow.forklift_claim();self.flow.forklift_pickup(key)
        self.assertEqual(self.sync()['current']['shipped'],0)
        self.flow.forklift_deliver(key)
        for _ in range(3):d=self.sync()
        self.assertEqual(d['current']['received'],4);self.assertEqual(d['current']['shipped'],1)
        self.assertEqual(d['current']['inside'],27)
        self.assertEqual(len(d['movements']),5);self.assertTrue(d['coverage']['complete'])
        self.assertEqual(sum(b['received'] for b in d['trend']),4)
        self.assertEqual(len(self.store.movement_export()),5)
    def test_rack_reservations_are_not_credited_before_delivery(self):
        keys=self.flow.inbound_claim();self.flow.inbound_pickup(keys);self.flow.inbound_deliver(keys)
        task=self.flow.claim(only_robot=1)
        self.assertEqual(task['leg'],'putaway')
        d=self.sync();self.assertEqual(d['rack_summary']['stored'],10)
        self.assertEqual(d['rack_summary']['incoming'],1)
        self.flow.pickup(task);self.flow.deliver(task)
        d=self.sync();self.assertEqual(d['rack_summary']['stored'],11)
        self.assertEqual(d['rack_summary']['incoming'],0)
        task=self.flow.claim(only_robot=3);self.assertEqual(task['leg'],'supply')
        d=self.sync();self.assertEqual(d['rack_summary']['reserved'],1)
        self.assertEqual(sum(r['available'] for r in d['racks']),10)
        self.flow.pickup(task)
        d=self.sync();self.assertEqual(d['rack_summary']['stored'],10)
        self.assertEqual(d['rack_summary']['reserved'],0)
        self.assertEqual(len(d['racks']),40)
        self.assertEqual(len({r['address'] for r in d['racks']}),40)
        self.assertEqual(d['rack_summary']['enabled'],3)
    def test_totals_survive_restart_and_keep_sessions_separate(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'ops.sqlite';w=Warehouse(path)
            for run in ('first','second'):
                f=ContinuousFlow(run,RACKS[:3]);keys=f.inbound_claim();f.inbound_pickup(keys);f.inbound_deliver(keys)
                with w.db:w.record_flow(f.snapshot())
            w.close();w=Warehouse(path)
            try:
                d=w.operations();self.assertEqual(d['all_sessions'],{'received':8,'shipped':0,'runs':2})
                self.assertEqual(d['current']['received'],4);self.assertFalse(d['fresh'])
                self.assertEqual(len(w.movement_export()),8)
            finally:w.close()
    def test_missing_history_does_not_invent_chart_events(self):
        f=self.flow;keys=f.inbound_claim();f.inbound_pickup(keys);f.inbound_deliver(keys)
        f.events=f.events[-2:]
        d=self.sync();self.assertEqual(d['current']['received'],4)
        self.assertEqual(d['coverage']['received'],2);self.assertFalse(d['coverage']['complete'])
    def test_empty_report(self):
        d=self.store.operations();self.assertIsNone(d['current']['inside'])
        self.assertFalse(d['continuous']);self.assertEqual(len(d['racks']),40)
        self.assertEqual(d['all_sessions']['runs'],0)

if __name__=='__main__':unittest.main(verbosity=2)
