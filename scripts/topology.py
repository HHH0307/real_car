"""Decode a single atomic RViz topology snapshot for diagnostics and replay."""

LAYERS = ('keypose_nodes', 'keypose_edges', 'skeleton_nodes', 'skeleton_edges',
          'connected', 'anchor', 'candidates', 'covered', 'exploring', 'history')


DETAILS = ('blocked', 'separated', 'hidden', 'seed', 'origin', 'origin_hits')
REASONS = {'valid': '航点有效', 'no_scan': '等待关键帧', 'no_candidates': '无候选',
           'return_home': '返航分支', 'no_route': '无可选探索路线', 'too_close': '节点太近',
           'too_far': '超出前视距离', 'outside': '超出视点网格', 'nonfinite': '坐标异常',
           'disconnected': '目标不连通', 'hidden': '视线受阻', 'segment_blocked': '直线段碰撞'}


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
