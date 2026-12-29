"""Decode a single atomic RViz topology snapshot for diagnostics and replay."""

LAYERS = ('keypose_nodes', 'keypose_edges', 'skeleton_nodes', 'skeleton_edges',
          'connected', 'anchor', 'candidates', 'covered', 'exploring', 'history')


def snapshot(msg):
    layers = {m.ns: m for m in msg.markers}
    if set(layers) != set(LAYERS) or len(msg.markers) != len(LAYERS):
        raise ValueError('拓扑图层缺失或重复')
    header = msg.markers[0].header
    if any(m.header != header for m in msg.markers):
        raise ValueError('拓扑快照坐标或时间不一致')
    data = {k: [[round(p.x, 4), round(p.y, 4)] for p in m.points] for k, m in layers.items()}
    for k in ('keypose_edges', 'skeleton_edges', 'history'):
        if len(data[k]) % 2:
            raise ValueError('拓扑边端点数量异常')
    data['anchor_id'] = int(layers['anchor'].text)
    data['fresh'] = layers['candidates'].text == 'fresh'
    return data


def describe_graph(d):
    n = len(d['skeleton_nodes'])
    return (f"关键位姿 {len(d['keypose_nodes'])} 节点/{len(d['keypose_edges'])//2} 边，"
            f"融合骨架 {n} 节点/{len(d['skeleton_edges'])//2} 边，"
            f"连通 {len(d['connected'])}/{n}，锚点 {d['anchor_id']}，"
            f"候选视点 {len(d['candidates'])}，覆盖/探索中 {len(d['covered'])}/{len(d['exploring'])}"
            + ('' if d['fresh'] else '，等待新关键帧'))
