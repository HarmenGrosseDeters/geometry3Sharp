"""Summary of ROW lines (run.py) from the given log files: report.py log..."""
import json, math, sys
import numpy as np

rows, files = {}, {}
for path in sys.argv[1:]:
    for line in open(path, errors='replace'):
        at = line.find('ROW {')
        if at < 0:
            continue
        r = json.loads(line[at + 4:])
        if r['v'] == 'file':
            files[r['uid']] = r['status']
        else:
            rows[r['uid'], r['v']] = r
canary = [r for (u, _), r in rows.items() if u == 'canary']
bad = [r['v'] for r in canary if r.get('status') != 'Success' or r.get('wrong') != 0]
print(f'canary rows {len(canary)}, failed: {bad}')
measured = [u for u, s in files.items() if s == 'measured']
print(f'files {len(files)}, measured {len(measured)}')
why = {}
for s in files.values():
    why[s] = why.get(s, 0) + 1
for s, n in sorted(why.items(), key=lambda x: -x[1]):
    print(f'  {n} {s}')
names = sorted({v for _, v in rows if v != 'harness'})
for u, v in rows:
    if v == 'harness':
        print('harness error', u, rows[u, v]['status'])


def ok(u, v):
    return rows.get((u, v), {}).get('status') == 'Success'


KEYS = ('wrong', 'across', 'precision', 'recall', 'l1', 'dist', 'dist_max', 'far', 'seconds')


def table(title, uids):
    print(f'\n== {title}: {len(uids)} figures\nvariant solved | ' + ' | '.join(KEYS) + ' (median; mean)')
    for v in names:
        use = [u for u in uids if ok(u, v)]
        if not use:
            print(v, 0)
            continue
        cells = []
        for k in KEYS:
            x = np.array([rows[u, v][k] for u in use])
            cells.append(f'{np.median(x):.4g}; {x.mean():.4g}')
        w = np.array([rows[u, v]['wrong'] for u in use])
        print(v, len(use), '|', ' | '.join(cells), f'| figures with no wrong vertex {(w == 0).sum()}, under 1% {(w < .01).sum()}, '
              f'over 5% {(w > .05).sum()}; p90 wrong {np.percentile(w, 90):.4g}')


table('all', [u for u in measured if any(ok(u, v) for v in names)])
table('solved by every variant', [u for u in measured if all(ok(u, v) for v in names)])
print('\n== failures')
for v in names:
    s = {}
    for u in measured:
        x = rows.get((u, v), {}).get('status', 'missing')
        if x != 'Success':
            s[x] = s.get(x, 0) + 1
    print(v, s)


def sign(a, b):
    n = a + b
    return min(1.0, 2 * sum(math.comb(n, k) for k in range(min(a, b) + 1)) / 2 ** n) if n else 1.0


print('\n== paired (first against second, on the figures both solve): better / worse / same')
pairs = [('master-plain', 'blender-merged'), ('master-groups', 'blender-merged'), ('pr-plain', 'blender-merged'), ('pr-groups', 'blender-merged'),
         ('master-plain', 'blender-best'), ('master-groups', 'blender-best'), ('pr-groups', 'blender-best'),
         ('pr-plain', 'master-plain'), ('pr-groups', 'master-groups'), ('master-groups', 'master-plain'), ('blender-merged', 'blender-unmerged')]
for a, b in pairs:
    use = [u for u in measured if ok(u, a) and ok(u, b)]
    for key, margin in (('wrong', .005), ('dist', .002)):
        d = np.array([rows[u, a][key] - rows[u, b][key] for u in use])
        better, worse = int((d < -margin).sum()), int((d > margin).sum())
        print(f'{a} vs {b} [{key}]: {better} / {worse} / {len(use) - better - worse}  p={sign(better, worse):.3g}')
