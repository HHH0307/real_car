"""Regression checks for the car_1 indoor replay JSONL used by replay.sh."""
import json
import sys
from collections import defaultdict


def check(snapshot):
    # This recording is planar and has distinct XY positions. Do not infer
    # identity by XY for a building with overlapping floors.
    nodes = list(map(tuple, snapshot['skeleton_nodes']))
    assert len(set(nodes)) == len(nodes)
    edges = list(map(tuple, snapshot['skeleton_edges']))
    assert len(edges) % 2 == 0
    graph = {n: set() for n in nodes}
    for a, b in zip(edges[::2], edges[1::2]):
        assert a != b and b not in graph[a]
        graph[a].add(b)
        graph[b].add(a)
    assert 0 <= snapshot['anchor_id'] < len(nodes)
    anchor = nodes[snapshot['anchor_id']]
    assert snapshot['anchor'] == [list(anchor)]
    visited = set()
    pending = [anchor]
    while pending:
        current = pending.pop()
        if current not in visited:
            visited.add(current)
            pending.extend(graph[current] - visited)
    assert visited == set(map(tuple, snapshot['connected']))


def main(filename):
    data = defaultdict(list)
    with open(filename) as source:
        for line in source:
            t, k, v = json.loads(line)
            if 0 <= t <= 192.65:
                data[k].append((t, v))
    snapshots = data['topology']
    assert len(snapshots) >= 180 and snapshots[-1][0] > 190
    assert max(b[0] - a[0] for a, b in zip(snapshots, snapshots[1:])) < 2.5
    assert len(snapshots) == len(data['global_path'])
    for (t, g), (stamp, route) in zip(snapshots, data['global_path']):
        assert abs(t - stamp) < .5
        check(g)
    assert any(not route and g['history'] and g['skeleton_edges']
               for (_, g), (_, route) in zip(snapshots, data['global_path']))
    assert any(len(p) > 1 for _, p in data['local_path'])
    assert any(len(p) > 1 for _, p in data['path_map'])
    assert data['way_point'] and len(data['way_point']) == sum(v for _, v in data['waypoint_valid'])
    print(len(snapshots), '帧连通分量、历史路线、航点及多点路径验证通过')


if __name__ == '__main__':
    main(sys.argv[1])
