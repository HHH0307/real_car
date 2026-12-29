from pathlib import Path
from types import SimpleNamespace
import subprocess
import unittest

from scripts import preview, start_car


class PreviewTests(unittest.TestCase):
    def test_only_preview(self):
        args = SimpleNamespace(plan=False, plan_only=True, chassis=False,
                               robot='robot_2', rviz=True)
        self.assertEqual(start_car.plan(args), [
            ('规划预览', ['scripts/start_preview.sh', 'robot_2', '--rviz'])])
        args.plan, args.plan_only = True, False
        commands = start_car.plan(args)
        self.assertEqual([name for name, cmd in commands], ['C16', 'N100', 'FAST-LIO2', '规划预览'])
        self.assertIn('--headless', commands[0][1])

    def test_exclusive(self):
        for mode in ('--plan', '--plan-only'):
            result = subprocess.run([str(Path(start_car.ROOT) / 'start.sh'),
                                     '--check', mode, '--chassis'], capture_output=True)
            self.assertEqual(result.returncode, 2)

    def test_isolated_targets(self):
        for robot in ('robot_1', 'robot_2', 'robot_3'):
            specs = list(preview.specs(robot))
            self.assertEqual({node for _, node, *_ in specs}, {
                'fastlio_bridge', 'multi_sensorScanGeneration', 'multi_terrainAnalysis',
                'multi_terrainAnalysisExt', 'multi_tare_planner_node', 'multi_localPlanner'})
            prefix = '/' + robot
            for pkg, _, ns, params, remaps in specs:
                self.assertEqual(params['robot_name'], robot)
                self.assertTrue(all(dst.startswith(prefix + '/preview/') for _, dst in remaps))
                if pkg == 'tare_planner':
                    self.assertEqual(ns, prefix + '/preview')
                    self.assertFalse(params['publish_initial_waypoint'])
                    self.assertTrue(params['preview_only'])
                    self.assertEqual(params['marker_timeout'], 2.5)
                    self.assertEqual(params['pub_waypoint_topic_'], ns + '/way_point')
                    self.assertEqual(params['robot_num'], 1)
                if pkg == 'local_planner':
                    self.assertTrue(params['waitForGoal'])
                    self.assertEqual(params['goalTimeout'], 2.5)
                    self.assertEqual(dict(remaps)[prefix + '/waypoint_valid'], prefix + '/preview/waypoint_valid')
                    self.assertEqual(dict(remaps)[prefix + '/way_point'], prefix + '/preview/way_point')
