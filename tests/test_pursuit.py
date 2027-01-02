import unittest
from car1_pp.follow import Inputs, pursuit


class PursuitTests(unittest.TestCase):
    def test_reject_bad_tail_after_lookahead(self):
        pts = [(i * .05, 0.) for i in range(16)]
        self.assertEqual(pursuit(pts, .15), ('ready', 0.))
        for end in [(.65, 0.), (1., 0.)]:
            self.assertEqual(pursuit(pts + [end], .15)[0], 'reverse/gap')

    def test_keep_first_lookahead(self):
        pts = [(i * .05, 0.) for i in range(16)]
        self.assertEqual(pursuit(pts + [(.80, .05)], .15), ('ready', 0.))

    def test_invalid_path_latches(self):
        state = Inputs(.15)
        state.active = True
        state.put('path', None, 1., 1.)
        state.put('path', [(0., 0.), (.05, 0.)], 1.05, 1.05)
        self.assertEqual(state.evaluate(1.05, 1.05), ('invalid path', 0.))

    def test_offline_envelope_and_drive_floor(self):
        import numpy as np
        from car1_pp.follow import clear, G
        pose = (0., 0., 0.)
        for point in [[0., .20], [.70, 0.], [-.25, 0.]]:
            self.assertFalse(clear(np.array([point]), pose, G['imu_ahead'], 0.))
        for point in [[0., .32], [-.32, 0.]]:
            cloud = np.array([point])
            self.assertTrue(clear(cloud, pose, G['imu_ahead'], 0.))
            self.assertFalse(clear(cloud, pose, G['imu_ahead'], 0., drive=True))
        for sign in [-1, 1]:
            cloud = np.array([[.65, sign*.33]])
            self.assertFalse(clear(cloud, pose, .12, sign*.8))
            self.assertTrue(clear(cloud, pose, .12, -sign*.8))

    def test_curvature_cases(self):
        pts = [(i*.05, .45*(i*.05)**2) for i in range(16)]
        self.assertEqual(pursuit(pts, .12, .5)[0], 'curvature')
        self.assertEqual(pursuit(pts, .12, .7)[0], 'ready')

    def test_preview_matches_follow(self):
        from scripts.preview import specs
        from car1_pp.follow import G
        for robot in ['robot_1','robot_2']:
            for pkg, _, _, params, _ in specs(robot):
                if pkg not in ['tare_planner','local_planner']:
                    continue
                if robot=='robot_1':
                    self.assertEqual(params['ackMaxCurvature'], G['max_curvature'])
                    self.assertEqual(params['ackRearOffset'], .12)
                    if pkg=='local_planner':
                        self.assertAlmostEqual(params['ackHalfWidth'], .2634)
                else:
                    self.assertNotIn('ackMaxCurvature', params)

    def test_offline_limit_rejected_by_live_launcher(self):
        from unittest.mock import patch
        from scripts.preview import specs
        from car1_pp.follow import G
        with patch('scripts.car1_geometry.load_geometry', return_value=dict(G,max_curvature=.9)):
            with self.assertRaises(ValueError):
                list(specs('robot_1'))
