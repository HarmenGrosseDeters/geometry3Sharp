"""Weights of every variant on a share of sample.csv, one "ROW {json}" line per figure and variant.
Usage: run.py --ours name=path/SkinWeightsCompare.dll ... [--shard i/n] [--limit k] [--data dir] [--keep]
Meshes are downloaded into --data (outside the repository), used and deleted."""
import argparse, csv, json, os, shutil, struct, subprocess, sys, tempfile, time, urllib.request
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canary, figures, judge

HERE = os.path.dirname(os.path.abspath(__file__))
BASE = 'https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8'
LIMIT = 300  # seconds for one variant of one figure
ONLY = ''  # a variant name prefix, '' for all
MODES = ['plain', 'groups']


def download(path):
    for wait in (10, 30, 90, 240, None):
        try:
            with urllib.request.urlopen(f'{BASE}/{path}', timeout=300) as r:
                data = r.read(150_000_001)
            if len(data) > 150_000_000:
                raise figures.Reject('file over 150 MB')
            return data
        except OSError:
            if wait is None:
                raise
            time.sleep(wait)


def row(**kw):
    print('ROW ' + json.dumps(kw, separators=(',', ':')), flush=True)


def variants(uid, fig, work, ours, keep):
    P, F, W, B = fig
    binary, npz = os.path.join(work, uid + '.bin'), os.path.join(work, uid + '.npz')
    with open(binary, 'wb') as f:
        f.write(struct.pack('<ii', len(P), len(F)))
        f.write(P.astype('<f8').tobytes())
        f.write(F.astype('<i4').tobytes())
        f.write(B.astype('<f8').tobytes())
    np.savez(npz, P=P, F=F, W=W, B=B)
    judged = judge.Figure(P, W, B)
    commands = [(f'{name}-{mode}', ['dotnet', dll, binary, None, mode]) for name, dll in ours for mode in MODES]
    commands += [(f'blender-{how}', [sys.executable, os.path.join(HERE, 'blender_weights.py'), npz, None, how]) for how in ('merged', 'unmerged', 'best')]
    commands = [c for c in commands if c[0].startswith(ONLY)]
    for name, command in commands:
        out = os.path.join(work, uid + '.' + name + ('.npz' if name.startswith('blender') else '.w'))
        command[command.index(None)] = out
        start = time.time()
        try:
            r = subprocess.run(command, capture_output=True, timeout=LIMIT)
        except subprocess.TimeoutExpired:
            row(uid=uid, v=name, status='timeout')
            continue
        if r.returncode != 0 or not os.path.exists(out):
            row(uid=uid, v=name, status=f'crash {r.returncode}')
            continue
        if name.startswith('blender'):
            z = np.load(out)
            status, seconds, w, used = 'Success', float(z['seconds']), z['W'], str(z['used'])
        else:
            with open(out, 'rb') as f:
                data = f.read()
            n = data[0]
            status, seconds = data[1:1 + n].decode(), struct.unpack_from('<d', data, 1 + n)[0]
            w = np.frombuffer(data, '<f8', offset=9 + n).reshape(-1, 17) if status == 'Success' else None
        if w is None:
            row(uid=uid, v=name, status=status, seconds=round(seconds, 2), wall=round(time.time() - start, 1))
            continue
        m = judged.measure(w)
        if m['unweighted'] > .01:
            status = 'unweighted'
        if name.startswith('blender'):
            m['used'] = used
        row(uid=uid, v=name, status=status, seconds=round(seconds, 2), wall=round(time.time() - start, 1), **m)
        if keep:
            np.save(os.path.join(work, uid + '.' + name + '.npy'), w)


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--ours', action='append', required=True)
    a.add_argument('--shard', default='0/1')
    a.add_argument('--limit', type=int, default=0)
    a.add_argument('--data')
    a.add_argument('--keep', action='store_true')
    a.add_argument('--only', default='')
    a.add_argument('--modes', default='plain,groups')
    a = a.parse_args()
    global ONLY
    ONLY = a.only
    MODES[:] = a.modes.split(',')
    ours = [(x.split('=', 1)[0], os.path.abspath(x.split('=', 1)[1])) for x in a.ours]
    work = a.data or tempfile.mkdtemp()
    os.makedirs(work, exist_ok=True)
    variants('canary', canary.figure(), work, ours, a.keep)
    index, shards = map(int, a.shard.split('/'))
    with open(os.path.join(HERE, 'sample.csv'), newline='') as f:
        rows = list(csv.DictReader(f))
    if a.limit:
        rows = rows[:a.limit]
    for r in rows[index::shards]:
        uid = r['uid']
        try:
            fig = figures.load(download(r['path']))
        except figures.Reject as e:
            row(uid=uid, v='file', status='left out: ' + str(e))
            continue
        except Exception as e:  # a file the reader of this harness cannot take is counted, not hidden
            row(uid=uid, v='file', status='unread: ' + type(e).__name__)
            continue
        row(uid=uid, v='file', status='measured', vertices=len(fig[0]), triangles=len(fig[1]))
        try:
            variants(uid, fig, work, ours, a.keep)
        except Exception as e:
            row(uid=uid, v='harness', status=f'error {type(e).__name__}: {e}'[:200])
        if not a.keep:
            for f in os.listdir(work):
                if f.startswith(uid):
                    os.remove(os.path.join(work, f))


if __name__ == '__main__':
    main()
