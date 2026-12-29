# Multi_TARE 实车规划预览

从 [real_car 根目录](../README.md) 执行 `./build.sh tare` 编译感知和规划。使用 `./start.sh --plan --rviz` 同时启动定位和预览，定位已运行时用 `./start.sh --plan-only --rviz`。请勿同时运行旧导航或跟踪脚本。

## 数据接口

以下以 car_1 为例。切车时脚本用车辆 YAML 的 robot_id 替换 robot_1。每个 ROS 域只运行一辆车，规划器设置 robot_num=1。当前规划器按末位数字识别车辆，预览支持编号 1 到 9。

| 节点 | 输入 | 输出 |
| --- | --- | --- |
| fastlio_bridge | /Odometry、/cloud_registered | /robot_1/state_estimation、/robot_1/registered_scan |
| multi_sensorScanGeneration | 同步后的位姿和世界系点云 | /robot_1/state_estimation_at_scan、/robot_1/sensor_scan |
| multi_terrainAnalysis、multi_terrainAnalysisExt | 位姿、点云和近场地形 | /robot_1/terrain_map、/robot_1/terrain_map_ext |
| multi_tare_planner_node | 扫描时位姿、注册点云和地形 | /robot_1/preview/global_path、local_path、way_point、waypoint_valid、topology、collision_cloud（同一前缀） |
| multi_localPlanner | 位姿、地形和预览航点 | /robot_1/preview/path_map（地图系）、/robot_1/preview/path（车体系） |

桥接器按扫描结束时间精确配对。要求里程计为 camera_init → body，非空点云位于 camera_init。桥接器保留原始点坐标和时间戳，发布 camera_init → robot_1/map 的单位变换、map 到 sensor 的动态位姿，以及 sensor 到 vehicle 的单位变换。后者暂用 IMU 原点近似车辆参考点。缺帧、时间戳不一致或坐标系不符时不会输出该帧。回放需包含同一套 FAST-LIO2 输出，避免与实时定位同时发布。

[启动清单](../scripts/preview.py) 只加载表中六个计算节点，RViz 可选。初始化时不发送预设前向航点，局部规划器等待 TARE 给出目标。预览模式持续评估局部收益，不会因静止几秒就永久关闭覆盖更新。预览发布本轮全局求解路线，不再把局部首尾点附加到全局路径。路径长度不足 0.25 m 时发送空路径。局部路线使用排序结果，长度不足 0.5 m 时为空。

`waypoint_valid` 为 Bool，`way_point` 只发布有效目标，`waypoint_marker` 供 RViz 显示并自动过期。不要用上一帧坐标填补空目标。局部规划器按消息时间扣除传输延时，之后用单调时钟检查有效期。回放重算只输入里程计和配准点云，避免旧航点及路径混入新输出。旧 launch 中可能包含路径跟踪器，请使用仓库根目录入口。预览未接入转向、速度或底盘控制。

[参数](../config/preview.yaml) 以室内单车为基线。现场先核对车长、车宽、雷达和 IMU 安装位置、地面高度及障碍阈值。当前局部路径没有验证阿克曼最小转弯半径。停更时 RViz 可能保留上一帧，请检查时间戳和频率。

移除了 Gazebo 车辆和雷达仿真、仿真展示与示例、旧启动脚本和未选用的 paths/old、paths/new。当前路径表位于 autoExpEnv_ws/src/local_planner/paths。历史版本可在 Git 提交 `e572a69` 查看。

## 无硬件回归测试

编译完成并停止预览后，在仓库根目录执行以下命令。测试使用本机 ROS 域 179 和 robot_2，约需半分钟，检查启动时没有占位目标、合成点云与里程计配对、地形和多点路径输出，以及没有 cmd_vel 话题。不要同时在该域运行其他节点。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 tests/preview_smoke.py
/usr/bin/python3 tests/waypoint_timeout.py
```

超时测试独占本机 ROS 域 178，使用 0.6 秒测试窗口，检查断流后清空路径、拒绝迟到消息和主动撤销。两个测试均不打开硬件。

## 拓扑骨架的维护与观测

全局求解器 `SolveGlobalMdvrp_merger_graph` 使用融合图查询最短路。局部关键位姿图包含车辆关键位姿以及连接网格的辅助节点，融合图通过节点映射和增删边消息维护。单车时两者可以非常相近。预览沿用原图和求解器，不以轨迹采样或历史路径替代骨架。

- 新关键帧到达且候选为零时，仍更新关键位姿图碰撞和连通性，同步变更到融合图并重检连接。跳过覆盖推断和路径求解，撤销航点。无新关键帧时保留图并标注等待，不将旧观测当作新观测。
- 每轮发布一次 `/robot_1/preview/topology`（visualization_msgs/MarkerArray，地图坐标系）。以整帧替换上帧，空层用 DELETE。图在本次运行期间维护，重启不加载上一趟的骨架。节点按内部索引排列，边按节点索引对去重，允许碰撞检查删除旧连接。
- `keypose_nodes/edges` 和 `skeleton_nodes/edges` 分别对应关键位姿图和融合图。后者青色边表示图中存在连接，未必与车连通。`connected` 标记当前连通分量，`anchor` 标记当前关键位姿映射到的节点，编号在 text 字段中。映射缺失时不默认指向 0，原连通检查可退回最近节点。
- `candidates` 是本轮候选视点，text 区分 fresh 和 no_scan。`covered`、`exploring` 仅标记曾进入邻域网格中的已覆盖和探索中单元中心，不代表真实可通行面积或全部未知区域。
- `history` 是独立的断续线段集合，按路线点坐标变化归档，最多保留 8 条，永不参与求解和航点发布。RViz 可能保留停止发布前的最后画面，请结合诊断检查快照时间。


### 视点诊断

预览保留原来的碰撞阈值和连接策略。车辆号比较使用消息中的数字 ID，忽略自身网格更新，拒绝缺少字段、越界网格及非法状态。拓扑快照在同轮附带车辆视点、直接命中点、连通搜索种子、分级视点和航点判定结果。skeleton_edges 的 text 存放按索引去重的边对，格式为 `i,j;`，不依赖位置是否重叠。详见[近场排查](../README.md#近场碰撞与骨架排查)。

- 同步诊断话题 `preview/graph_audit` 记录各图增删操作及原因，按节点映射比较图差异。使用方法见[实车部署说明](../README.md#动态实验前检查骨架)。
