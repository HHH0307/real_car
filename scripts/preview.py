"""单车规划预览。只启动白名单内的计算节点，不使用包含跟踪控制器的旧 launch。"""
from pathlib import Path
import sys
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[1]
ENV_WS = ROOT / 'Multi_TARE/autoExpEnv_ws'
TARE_WS = ROOT / 'Multi_TARE/multi_Tare_planner'
NODES = (
    ('loam_interface', 'fastlio_bridge'),
    ('sensor_scan_generation', 'multi_sensorScanGeneration'),
    ('terrain_analysis', 'multi_terrainAnalysis'),
    ('terrain_analysis_ext', 'multi_terrainAnalysisExt'),
    ('tare_planner', 'multi_tare_planner_node'),
    ('local_planner', 'multi_localPlanner'),
)
PATHS = ENV_WS / 'install/local_planner/share/local_planner/paths'


def executable(package, node):
    ws = TARE_WS if package == 'tare_planner' else ENV_WS
    return ws / 'install' / package / 'lib' / package / node


def specs(robot):
    config = yaml.safe_load((ROOT / 'config/preview.yaml').read_text())
    if robot == 'robot_1':
        from .car1_geometry import load_geometry
        g = load_geometry()
        if g['max_curvature'] > .50:
            raise ValueError('Curvature above chassis curvature limit is offline only')
        config['local_planner'].update(vehicleLength=g['length'], vehicleWidth=g['width'],
            ackFront=g['front'], ackRear=g['rear'], ackHalfWidth=g['half_width'], ackHorizon=g['horizon'])
        config['tare'].update(ackFront=g['front'], ackRear=g['rear'], ackHalfWidth=g['half_width'])
        for section in ('tare', 'local_planner'):
            config[section].update(ackMaxCurvature=g['max_curvature'], ackRearOffset=g['imu_ahead'])
    prefix = '/' + robot
    preview = prefix + '/preview'
    for package, node in NODES:
        params = dict(config.get(package, {}))
        remaps = []
        namespace = prefix
        if package == 'tare_planner':
            namespace = preview
            params = dict(config['tare'], robot_num=1, robot_public_name_='robot',
                          publish_initial_waypoint=False, preview_only=True,
                          marker_timeout=config["local_planner"]["goalTimeout"],
                          sub_state_estimation_topic_=prefix + '/state_estimation_at_scan',
                          sub_registered_scan_topic_=prefix + '/registered_scan',
                          sub_terrain_map_topic_=prefix + '/terrain_map',
                          sub_terrain_map_ext_topic_=prefix + '/terrain_map_ext',
                          pub_waypoint_topic_=preview + '/way_point',
                          pub_runtime_topic_=preview + '/runtime',
                          pub_exploration_finish_topic_=preview + '/exploration_finish')
            # 隔离原节点的导航目标和多车共享话题，避免旧导航栈消费预览目标。
            for name in ('move_base_simple/goal', 'goal_point', 'need_goal_planning',
                         'request_path_server'):
                remaps.append((prefix + '/' + name, preview + '/' + name))
            for name in ('NewGridWorldCellStatus', 'MTSP_SubGrapher', 'Subgraph',
                         'is_returning_home', 'SharedMergerInfor', 'MergerGraphEdge',
                         'exploration_start', 'coverage_boundary', 'navigation_boundary',
                         'nogo_boundary', 'joy', 'reset_waypoint'):
                remaps.append(('/' + name, preview + '/' + name))
        elif package == 'local_planner':
            params['pathFolder'] = str(PATHS)
            params["waitForGoal"] = True
            remaps.append((prefix + "/waypoint_valid", preview + "/waypoint_valid"))
            for name in ('way_point', 'path', 'path_map', 'free_paths', 'joy', 'speed',
                         'check_obstacle', 'navigation_boundary', 'added_obstacles'):
                remaps.append((prefix + '/' + name, preview + '/' + name))
        elif package.startswith('terrain_analysis'):
            remaps.append((prefix + '/joy', preview + '/joy'))
        params['robot_name'] = robot
        yield package, node, namespace, params, remaps


def main(robot, rviz):
    from launch import LaunchDescription, LaunchService
    from launch.actions import Shutdown
    from launch_ros.actions import Node

    actions = []
    for pkg, node, ns, params, remaps in specs(robot):
        actions.append(Node(package=pkg, executable=node, namespace=ns, output='screen',
                            parameters=[params], remappings=remaps,
                            on_exit=[Shutdown(reason=node + ' 已退出')]))
    with tempfile.TemporaryDirectory(prefix='real-car-view-') as tmp:
        if rviz:
            view = Path(tmp) / 'preview.rviz'
            template = (ROOT / 'config/preview.rviz').read_text()
            view.write_text(template.replace('ROBOT_NAME', robot))
            actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(view)]))
        service = LaunchService()
        service.include_launch_description(LaunchDescription(actions))
        return service.run()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1], '--rviz' in sys.argv[2:]))
