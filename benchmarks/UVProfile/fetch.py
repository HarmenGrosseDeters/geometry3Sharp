# fetch.py name...  : used Thingi10K (t<row>_<id8>) and web (w<row>_<id8>) models into /tmp/m/in, joined vertices (as the concept runs did)
import sys, os
root = os.environ['G3']
sys.path.insert(0, os.path.join(root, 'benchmarks/UVAtlasBenchmark/concept'))
import get
os.makedirs('/tmp/m/in', exist_ok=True)
for name in sys.argv[1:]:
    kind, row = name[0], int(name.split('_')[0][1:])
    r = (get.T if kind == 't' else get.W)[row]
    assert r['file_id'][:8] == name.split('_')[1], (name, r['file_id'])
    print(*get.one((kind, r, name)), flush=True)
