"""Writes sample.csv: figures of Objaverse 1.0 in a seeded order, kept by their file headers alone (no mesh is read)."""
import csv, gzip, json, random, struct, sys, time, urllib.request
from concurrent.futures import ThreadPoolExecutor
import figures

BASE = 'https://huggingface.co/datasets/allenai/objaverse/resolve/556637099bf4fa79ea7b239d0d9c328b8a2e9ac8'
SEED, SHARDS, ROWS = 20270102, 16, 220


def get(url, rng=None):
    for wait in (5, 15, 40, 90, 180, 300, None):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers={'Range': rng} if rng else {}), timeout=120) as r:
                return r.read()
        except OSError:
            if wait is None:
                raise
            time.sleep(wait)


def check(uid, path):
    try:
        h = get(f'{BASE}/{path}', 'bytes=0-19')
        n = struct.unpack_from('<I', h, 12)[0]
        if n > 30_000_000:
            return 'header too large'
        g = json.loads(get(f'{BASE}/{path}', f'bytes=20-{20 + n - 1}'))
        names, joints, parent = figures.header(g)
        if not joints:
            return 'no skin'
        figures.match(names, joints, parent)
        return None
    except figures.Reject as e:
        return str(e)
    except (OSError, ValueError, struct.error) as e:
        return 'unreadable ' + type(e).__name__


def main():
    paths = json.loads(gzip.decompress(get(BASE + '/object-paths.json.gz')))
    every = [f'{a:03d}-{b:03d}' for a in (0,) for b in range(160)]
    rng = random.Random(SEED)
    meta = {}
    for shard in sorted(rng.sample(every, SHARDS)):
        m = json.loads(gzip.decompress(get(f'{BASE}/metadata/{shard}.json.gz')))
        for uid, v in m.items():
            if v.get('license') in ('by', 'cc0') and v.get('animationCount', 0) > 0 and not v.get('isAgeRestricted') \
                    and 500 <= v.get('faceCount', 0) <= 100000 and uid in paths:
                meta[uid] = (v['license'], v['user']['uid'])
    order = sorted(meta)
    rng.shuffle(order)
    seen, rows, why, screened = set(), [], {}, 0
    with ThreadPoolExecutor(3) as pool:
        for at in range(0, len(order), 30):
            if len(rows) >= ROWS:
                break
            chunk = order[at:at + 30]
            for uid, reason in zip(chunk, pool.map(lambda u: check(u, paths[u]), chunk)):
                screened += 1
                if reason is None:
                    if meta[uid][1] in seen:
                        reason = 'uploader already drawn'
                    else:
                        seen.add(meta[uid][1])
                        rows.append((uid, paths[uid], meta[uid][0]))
                if reason:
                    why[reason] = why.get(reason, 0) + 1
                if len(rows) >= ROWS:
                    break
            print(screened, len(rows), file=sys.stderr, flush=True)
    with open('sample.csv', 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['uid', 'path', 'license'])
        w.writerows(rows)
    print(f'candidates {len(order)}, screened {screened}, kept {len(rows)}')
    for k, v in sorted(why.items(), key=lambda x: -x[1]):
        print(f'  {v} {k}')


if __name__ == '__main__':
    main()
