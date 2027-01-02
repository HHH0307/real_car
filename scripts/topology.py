"""Decode a single atomic RViz topology snapshot for diagnostics and replay."""

LAYERS = ('keypose_nodes', 'keypose_edges', 'skeleton_nodes', 'skeleton_edges',
          'connected', 'anchor', 'candidates', 'covered', 'exploring', 'history')


DETAILS = ('blocked', 'separated', 'hidden', 'seed', 'origin', 'origin_hits')
REASONS = {'valid': '航点有效', 'no_scan': '等待关键帧', 'no_candidates': '无候选',
           'return_home': '返航分支', 'no_route': '无可选探索路线', 'too_close': '节点太近',
           'too_far': '超出前视距离', 'outside': '超出视点网格', 'nonfinite': '坐标异常',
           'disconnected': '目标不连通', 'hidden': '视线受阻', 'segment_blocked': '直线段碰撞',
           'no_reachable_goal': '无可达探索航点', 'ackermann_geometry': '前进方向或曲率不满足',
           'arc_blocked': '圆弧受阻', 'local_rejection': '局部规划拒绝冷却中'}


def components(count, pairs, anchor):
    neighbors = [set() for _ in range(count)]
    for i, j in pairs:
        if not 0 <= i < j < count or j in neighbors[i]:
            raise ValueError('骨架边索引异常')
        neighbors[i].add(j)
        neighbors[j].add(i)
    visited = set()
    sizes = []
    for i in range(count):
        if i in visited:
            continue
        stack = [i]
        before = len(visited)
        while stack:
            j = stack.pop()
            if j not in visited:
                visited.add(j)
                stack.extend(neighbors[j] - visited)
        sizes.append(len(visited) - before)
    return dict(components=len(sizes), isolated=sizes.count(1), largest=max(sizes, default=0),
                degree=len(neighbors[anchor]) if 0 <= anchor < count else -1)


def snapshot(msg):
    layers = {m.ns: m for m in msg.markers}
    if set(layers) not in (set(LAYERS), set(LAYERS + DETAILS)) or len(msg.markers) != len(layers):
        raise ValueError('拓扑图层缺失或重复')
    header = msg.markers[0].header
    if any(m.header != header for m in msg.markers):
        raise ValueError('拓扑快照坐标或时间不一致')
    data = {k: [[round(p.x, 4), round(p.y, 4)] for p in m.points] for k, m in layers.items()}
    for k in ('keypose_edges', 'skeleton_edges', 'history'):
        if len(data[k]) % 2:
            raise ValueError('拓扑边端点数量异常')
    data['stamp'] = [header.stamp.sec, header.stamp.nanosec] if hasattr(header, 'stamp') else None
    data['anchor_id'] = int(layers['anchor'].text)
    data['fresh'] = layers['candidates'].text == 'fresh'
    if 'origin' in layers:
        pairs = [tuple(map(int, e.split(','))) for e in layers['skeleton_edges'].text.split(';') if e]
        if len(pairs)*2 != len(data['skeleton_edges']) or any(len(e) != 2 for e in pairs):
            raise ValueError('骨架边与索引数量不一致')
        data.update(components(len(data['skeleton_nodes']), pairs, data['anchor_id']))
        data.update(origin_state=layers['origin'].text, mode=layers['seed'].text,
                    visible=int(layers['hidden'].text or 0), reason=layers['origin_hits'].text,
                    hit_xyz=[[round(p.x, 4), round(p.y, 4), round(p.z, 4)]
                             for p in layers['origin_hits'].points])
    return data


def describe_graph(d):
    n = len(d['skeleton_nodes'])
    extra = ''
    if 'components' in d:
        extra = (f"，分量 {d['components']}，孤立 {d['isolated']}，最大分量 {d['largest']}，"
                 f"锚点度数 {d['degree']}")
        if d['fresh']:
            total = sum(len(d[k]) for k in ('blocked', 'separated', 'hidden', 'candidates'))
            extra += (f"，视点 {total}，碰撞 {len(d['blocked'])}，空闲但断连 {len(d['separated'])}，"
                      f"视线剔除 {len(d['hidden'])}，空闲可见 {d['visible']}，原点 {d['origin_state']}，"
                      f"直接命中 {len(d['origin_hits'])}，搜索起点 {len(d['seed'])}，"
                      + REASONS.get(d['reason'], d['reason']))
    return (f"关键位姿 {len(d['keypose_nodes'])} 节点/{len(d['keypose_edges'])//2} 边，"
            f"融合骨架 {n} 节点/{len(d['skeleton_edges'])//2} 边，"
            f"连通 {len(d['connected'])}/{n}，锚点 {d['anchor_id']}，"
            f"候选视点 {len(d['candidates'])}，覆盖/探索中 {len(d['covered'])}/{len(d['exploring'])}"
            + extra + ('' if d['fresh'] else '，等待新关键帧'))


CAUSES = dict(pose='关键位姿连接', grid='网格连接', path='路径补边', sync='共享图同步',
              remote='其他车辆更新', bridge='跨车连边', node='节点碰撞', segment='边采样碰撞')
FIELDS = 'local local_degree mapped anchor degree poses missing collapsed common key_count fusion_count'.split()
EVENTS = ('key_added', 'key_removed', 'fusion_added', 'fusion_removed')


def audit(msg):
    layers = {m.ns: m for m in msg.markers}
    if set(layers) != set(EVENTS + ('key_only', 'fusion_only', 'audit_anchor')) or len(msg.markers) != 7:
        raise ValueError('骨架诊断图层缺失或重复')
    header = layers['audit_anchor'].header
    if any(m.header != header for m in msg.markers):
        raise ValueError('骨架诊断时间或坐标不一致')
    values = layers['audit_anchor'].text.rstrip(',').split(',')
    if len(values) != len(FIELDS):
        raise ValueError('锚点字段数量错误')
    d = dict(zip(FIELDS, map(int, values)))
    d['stamp'] = [header.stamp.sec, header.stamp.nanosec]
    for name, m in layers.items():
        if name == 'audit_anchor':
            continue
        rows = [r.split(',') for r in m.text.split(';') if r]
        if len(rows)*2 != len(m.points):
            raise ValueError('骨架诊断端点数量错误')
        d[name] = []
        for i, row in enumerate(rows):
            if name in EVENTS:
                seq, a, b, reason = row
                if reason not in CAUSES:
                    raise ValueError('未知骨架变更原因')
                record = [int(seq), int(a), int(b), reason]
            else:
                a, b = row
                record = [int(a), int(b)]
            if not 0 <= int(a) < int(b):
                raise ValueError('骨架诊断边编号错误')
            record.extend([[round(p.x, 4), round(p.y, 4)] for p in m.points[2*i:2*i+2]])
            d[name].append(record)
    if (d['fusion_count'] != d['common'] + len(d['fusion_only']) or
            d['key_count'] < d['common'] + len(d['key_only']) + d['missing'] + d['collapsed']):
        raise ValueError('双图边数不一致')
    return d


def describe_audit(d):
    return (f"关键位姿 {d['poses']} 个，当前 #{d['local']} 度 {d['local_degree']} → #{d['mapped']}，"
            f"融合锚点 #{d['anchor']} 度 {d['degree']}，共同/仅关键/仅融合 "
            f"{d['common']}/{len(d['key_only'])}/{len(d['fusion_only'])}，"
            f"未映射/折叠 {d['missing']}/{d['collapsed']}")


def reversals(d):
    """Count unique pairs per direction and graph within one snapshot."""
    result = {}
    for kind in ('key', 'fusion'):
        last = {}
        changes = {'readded': set(), 'retracted': set()}
        ops = sorted((seq, (u, v), action)
                     for action in ('added', 'removed')
                     for seq, u, v, *_ in d[kind + '_' + action])
        for i, (seq, pair, action) in enumerate(ops):
            if seq != i:
                raise ValueError('骨架事件序号不连续')
            if last.get(pair, action) != action:
                changes['readded' if action == 'added' else 'retracted'].add(pair)
            last[pair] = action
        for name, pairs in changes.items():
            result[kind + '_' + name] = len(pairs)
    return result


def export_scene():
    """Read car_1 SQLite bags offline. Keep original indexed edges, never infer links."""
    import argparse
    import json
    import sqlite3
    from pathlib import Path

    import numpy as np
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from visualization_msgs.msg import MarkerArray

    parser = argparse.ArgumentParser(description='导出 car_1 实测拓扑回放')
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.suffix.lower() != '.html' or args.output.exists():
        parser.error('请指定新的 .html 文件，避免覆盖原数据')
    files = [args.bag] if args.bag.is_file() else sorted(args.bag.glob('*.db3'))
    graphs, poses, cloud = [], [], set()
    origin = None
    for path in files:
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True) as db:
            start = db.execute('SELECT min(timestamp) FROM messages').fetchone()[0]
            if start is None:
                continue
            origin = min(origin, start) if origin is not None else start
            topics = ('/robot_1/preview/topology', '/robot_1/state_estimation',
                      '/robot_1/preview/collision_cloud')
            rows = db.execute('SELECT timestamp,name,data FROM messages JOIN topics '
                              'ON messages.topic_id=topics.id WHERE name IN (?,?,?) '
                              'ORDER BY timestamp', topics)
            for stamp, name, raw in rows:
                if name == topics[0]:
                    msg = deserialize_message(raw, MarkerArray)
                    d = snapshot(msg)
                    if msg.markers[0].header.frame_id != 'robot_1/map' or 'components' not in d:
                        raise ValueError('需要带边索引的 robot_1/map 拓扑快照')
                    edges = next(m.text for m in msg.markers if m.ns == 'skeleton_edges')
                    pairs = [list(map(int, e.split(','))) for e in edges.split(';') if e]
                    graphs.append([stamp, d['skeleton_nodes'], pairs, d['anchor_id'],
                                   len(d['connected']), d['isolated'], d['components']])
                elif name == topics[1]:
                    msg = deserialize_message(raw, Odometry)
                    if msg.header.frame_id == 'robot_1/map':
                        p = msg.pose.pose.position
                        poses.append([stamp, round(p.x, 4), round(p.y, 4)])
                else:
                    msg = deserialize_message(raw, PointCloud2)
                    if msg.header.frame_id != 'robot_1/map' or not msg.width:
                        continue
                    fields = {f.name: f for f in msg.fields}
                    if any(fields[k].datatype != 7 for k in ('x','y')):
                        raise ValueError('点云需要 float32 的 x、y 坐标')
                    xy = np.stack([np.ndarray((msg.height, msg.width),
                                  dtype='>f4' if msg.is_bigendian else '<f4',
                                  buffer=msg.data, offset=fields[k].offset,
                                  strides=(msg.row_step, msg.point_step)) for k in ('x','y')], -1)
                    xy = xy[np.isfinite(xy).all(axis=-1)]
                    cloud.update(map(tuple, np.rint(xy*20).astype(int).tolist()))
    if not graphs or not any(g[1] for g in graphs):
        parser.error('未找到非空的 car_1 拓扑快照，请核对录包话题')
    for rows in graphs, poses:
        rows.sort(key=lambda r: r[0])
        for row in rows:
            row[0] = round((row[0]-origin)/1e9, 3)
    data = json.dumps([graphs, poses, sorted(cloud)], allow_nan=False, separators=(',', ':'))
    template = Path(__file__).with_suffix('.html').read_text()
    args.output.write_text(template.replace('__SCENE__', data))
    print(f'{len(graphs)} 帧，末帧 {len(graphs[-1][1])} 节点、{len(graphs[-1][2])} 边')


if __name__ == '__main__':
    export_scene()
