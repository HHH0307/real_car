"""Validate a complete, cold-start recomputation, including same-cycle mutations."""
from collections import Counter
import json
import sys


def verify(path):
    graphs, audits = {}, {}
    with open(path) as stream:
        for t, key, data in map(json.loads, stream):
            if key not in ('topology', 'graph_audit'):
                continue
            target = graphs if key == 'topology' else audits
            stamp = tuple(data['stamp'])
            assert stamp not in target
            target[stamp] = data
    assert audits and graphs.keys() == audits.keys(), '快照时间戳不配对'
    counts = Counter()
    edges = {'key': Counter(), 'fusion': Counter()}
    for stamp, a in audits.items():
        g = graphs[stamp]
        assert (a['anchor'], a['degree']) == (g['anchor_id'], g['degree'])
        counts['isolated'] += a['degree'] == 0
        counts['different'] += bool(a['key_only'] or a['fusion_only'])
        counts['unmapped'] += a['missing']
        for kind, name in [('key', 'keypose'), ('fusion', 'skeleton')]:
            current = edges[kind]
            operations = sorted((seq, u, v, reason, change)
                                for action, change in [('added', 1), ('removed', -1)]
                                for seq, u, v, reason, *_ in a[kind+'_'+action])
            for n, (seq, u, v, reason, change) in enumerate(operations):
                assert n == seq and 0 <= u < v < len(g[name+'_nodes'])
                current[u, v] += change
                assert current[u, v] >= 0, (stamp, kind, u, v)
                counts[kind + ('+' if change > 0 else '-') + reason] += 1
            pairs = {edge for edge, value in current.items() if value}
            assert len(pairs) == a[kind+'_count'] == len(g[name+'_edges'])//2
            # RViz line order follows adjacency insertion order, not sorted IDs.
            nodes, lines = g[name+'_nodes'], g[name+'_edges']
            def segment(p, q):
                return tuple(sorted((tuple(p), tuple(q))))
            assert Counter(segment(nodes[i], nodes[j]) for i, j in pairs) == Counter(
                segment(p, q) for p, q in zip(lines[::2], lines[1::2]))
            anchor = a['local' if kind == 'key' else 'anchor']
            if anchor >= 0:
                assert sum(anchor in e for e in pairs) == a['local_degree' if kind == 'key' else 'degree']
        assert all(tuple(e[:2]) in pairs for e in a['fusion_only'])
        assert all(tuple(e[:2]) not in pairs for e in a['key_only'])
        assert a['common'] + len(a['fusion_only']) == len(pairs)
    print(path, len(audits), '帧', dict(counts))
    print('末帧', {k: v for k, v in a.items() if isinstance(v, int)},
          '仅关键', len(a['key_only']), '仅融合', len(a['fusion_only']))


if __name__ == '__main__':
    for filename in sys.argv[1:]:
        verify(filename)
