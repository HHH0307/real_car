from types import SimpleNamespace as Obj
import unittest

from scripts.field import Sample, topics
from scripts.topology import LAYERS, snapshot


class TopologyTests(unittest.TestCase):
    def setUp(self):
        header = Obj(frame_id='robot_3/map', stamp=Obj(sec=1, nanosec=0))
        self.layers = {k: Obj(ns=k, points=[], text='', header=header) for k in LAYERS}
        self.layers['anchor'].text = '-1'
        self.layers['candidates'].text = 'no_scan'
        self.msg = Obj(markers=list(self.layers.values()))

    def test_no_scan(self):
        self.assertEqual(topics('robot_3')['/robot_3/preview/topology'], 'MarkerArray')
        sample = Sample()
        sample.receive(self.msg)
        self.assertEqual(sample.frame, 'robot_3/map')
        self.assertIn('等待新关键帧', sample.summary(sample.last))

    def test_edge_replacement(self):
        points = [Obj(x=0., y=1.), Obj(x=2., y=1.)]
        self.layers['skeleton_edges'].points = points
        self.layers['skeleton_nodes'].points = points
        sample = Sample()
        sample.receive(self.msg)
        self.assertIn('2 节点/1 边', sample.summary(sample.last))
        self.layers['skeleton_edges'].points = []
        sample.receive(self.msg)
        self.assertIn('2 节点/0 边', sample.summary(sample.last))

    def test_incomplete_snapshot(self):
        self.layers['history'].points = [Obj(x=0., y=1.)]
        with self.assertRaises(ValueError):
            snapshot(self.msg)
        self.msg.markers.pop()
        with self.assertRaises(ValueError):
            snapshot(self.msg)
