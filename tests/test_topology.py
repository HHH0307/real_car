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

    def test_identity_does_not_depend_on_xy(self):
        from scripts.topology import components
        self.assertEqual(components(6, [(1, 2), (2, 3), (4, 5)], 0),
                         dict(components=3, isolated=1, largest=3, degree=0))
        for edges in [[(0, 0)], [(1, 2), (1, 2)], [(0, 4)]]:
            with self.assertRaises(ValueError):
                components(3, edges, 0)

    def test_audit_same_cycle_and_malformed(self):
        from scripts.topology import audit, EVENTS
        self.assertEqual(topics('robot_3')['/robot_3/preview/graph_audit'], 'MarkerArray')
        layers = {k: Obj(ns=k, points=[], text='', header=self.msg.markers[0].header)
                  for k in EVENTS + ('key_only', 'fusion_only', 'audit_anchor')}
        layers['audit_anchor'].text = '0,0,3,3,0,1,0,0,0,1,0,'
        for k, text in [('fusion_added', '0,1,2,sync;'), ('fusion_removed', '1,1,2,node;'),
                        ('key_only', '1,2;')]:
            layers[k].text = text
            layers[k].points = [Obj(x=1, y=2), Obj(x=1, y=3)]
        msg = Obj(markers=list(layers.values()))
        sample = Sample()
        sample.receive(msg)
        self.assertEqual(sample.audit['mapped'], 3)
        self.assertIn('融合-节点碰撞 1', sample.summary(sample.last))
        self.assertEqual(sample.isolated_frames, 1)
        layers['key_only'].points.pop()
        with self.assertRaises(ValueError):
            audit(msg)

    def test_repeated_deletes_count_once_per_edge(self):
        from scripts.topology import reversals
        d = dict(key_removed=[[0, 1, 2]], key_added=[[1, 1, 2]],
                 fusion_added=[[0, 3, 4]], fusion_removed=[[1, 3, 4], [2, 3, 4]])
        self.assertEqual(reversals(d), dict(key_readded=1, key_retracted=0,
                                            fusion_readded=0, fusion_retracted=1))
        d['key_added'][0][0] = 3
        with self.assertRaises(ValueError):
            reversals(d)
