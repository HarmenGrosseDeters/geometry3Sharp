"""A glTF figure as mesh, 17 bones and the artist's weights collapsed to them (x right, y forward, z up), or Reject with the reason."""
import json, re, struct
import numpy as np

B17 = ['Hips', 'Spine', 'Chest', 'Neck', 'Head'] + [s + b for s in ('Left', 'Right') for b in ('UpperArm', 'Forearm', 'Hand', 'Thigh', 'Shin', 'Foot')]
PARENT = [-1, 0, 1, 2, 3, 2, 5, 6, 0, 8, 9, 2, 11, 12, 0, 14, 15]
GROUP = np.array([0] * 5 + [1] * 3 + [2] * 3 + [3] * 3 + [4] * 3)  # trunk, left arm, left leg, right arm, right leg


class Reject(Exception):
    pass


def tokens(name):
    n = name.split(':')[-1]
    n = re.sub(r'(_\d+)+$', '', n)  # Sketchfab's node number
    n = re.sub(r'(?i)^(mixamorig|quickrigcharacter|cc_base|j_bip|def|bip\d*|bn)[ _\-]', '', n)
    n = re.sub(r'(?i)[ _](armature|metarig|jnt|bn|joint|bone)$', '', n)
    n = re.sub(r'(?i)[ _](jnt|bn)(?=[ _\d])', '', n)
    n = re.sub(r'([a-z])([A-Z])', r'\1 \2', n)
    n = re.sub(r'([A-Z])([A-Z][a-z])', r'\1 \2', n)
    return [t for t in re.split(r'[^A-Za-z]+', n.lower()) if t]


HELPER = {'ik', 'pole', 'target', 'ctrl', 'control', 'twist', 'roll', 'mch', 'org', 'vis', 'end', 'nub', 'thumb', 'index', 'middle', 'ring',
          'pinky', 'finger', 'palm', 'toe', 'eye', 'jaw', 'hair', 'pv', 'tracking', 'pointer', 'top'}
PART = {'upperarm': 'UpperArm', 'uparm': 'UpperArm', 'arm': 'UpperArm', 'shldr': 'UpperArm', 'shldrbend': 'UpperArm', 'armupper': 'UpperArm',
        'forearm': 'Forearm', 'lowerarm': 'Forearm', 'lowarm': 'Forearm', 'elbow': 'Forearm', 'forearmbend': 'Forearm', 'armlower': 'Forearm',
        'hand': 'Hand', 'wrist': 'Hand',
        'upleg': 'Thigh', 'thigh': 'Thigh', 'upperleg': 'Thigh', 'thighbend': 'Thigh', 'legupper': 'Thigh',
        'leg': 'Leg', 'calf': 'Shin', 'shin': 'Shin', 'lowerleg': 'Shin', 'lowleg': 'Shin', 'knee': 'Shin', 'leglower': 'Shin',
        'foot': 'Foot', 'ankle': 'Foot', 'shoulder': 'Shoulder', 'hips': 'Hips', 'pelvis': 'Hips', 'hip': 'Hips',
        'spine': 'Spine', 'abdomen': 'Spine', 'abdomenlower': 'Spine', 'abdomenupper': 'Spine', 'waist': 'Spine',
        'chest': 'Spine', 'chestlower': 'Spine', 'chestupper': 'Spine', 'torso': 'Spine',
        'neck': 'Neck', 'necklower': 'Neck', 'head': 'Head'}


def label(name):
    """(part, side) with side 'Left', 'Right' or '', or None for a joint that stands for none of the 17."""
    t = tokens(name)
    side = ''
    rest = []
    for x in t:
        if x in ('l', 'left'):
            side = 'Left'
        elif x in ('r', 'right'):
            side = 'Right'
        else:
            rest.append(x)
    if any(x in HELPER or x.endswith('ik') for x in rest):
        return None
    part = PART.get(''.join(rest))
    return (part, side) if part else None


def match(names, joints, parent):
    """joint node -> index in B17, from names and checked against the hierarchy."""
    def chain(i):
        while i is not None:
            yield i
            i = parent.get(i)
    depth = {j: sum(1 for _ in chain(j)) for j in joints}
    found = {}
    for j in sorted(joints, key=lambda j: (depth[j], j)):
        x = label(names[j])
        if x:
            found.setdefault(x, []).append(j)
    out = {}

    def take(bone, nodes):
        first = nodes[0]
        for n in nodes[1:]:
            if first not in chain(n):
                raise Reject('two joints for ' + bone)
        for n in nodes:
            out[n] = B17.index(bone)
        return first
    at = {}
    for side in ('Left', 'Right'):
        have = {p: v for (p, s), v in found.items() if s == side}
        if 'Hips' in have:  # a hip with a side is the thigh (Maya: L_hip, L_knee, L_ankle)
            have.setdefault('Thigh', have.pop('Hips'))
        if 'Leg' in have:  # Mixamo's Leg is the shin; where there is a knee besides and no thigh, Leg is the thigh
            leg = have.pop('Leg')
            have.setdefault('Shin' if 'Thigh' in have else 'Thigh', leg)
        if 'UpperArm' not in have and 'Shoulder' in have:
            have['UpperArm'] = have['Shoulder']
        for part in ('UpperArm', 'Forearm', 'Hand', 'Thigh', 'Shin', 'Foot'):
            if part not in have:
                raise Reject('no ' + part)
            at[side + part] = take(side + part, have[part])
        for a, b in (('UpperArm', 'Forearm'), ('Forearm', 'Hand'), ('Thigh', 'Shin'), ('Shin', 'Foot')):
            if at[side + a] not in list(chain(at[side + b]))[1:]:
                raise Reject(b + ' not below ' + a)
    mid = {p: v for (p, s), v in found.items() if s == ''}
    for part in ('Hips', 'Head'):
        if part not in mid:
            raise Reject('no ' + part)
        at[part] = take(part, mid[part])
    spine = [j for j in mid.get('Spine', []) if at['Hips'] in list(chain(j))[1:]]
    if not spine:
        raise Reject('no Spine')
    at['Spine'] = spine[0]
    out[spine[0]] = 1
    if len(spine) > 1:
        at['Chest'] = spine[1]
        for j in spine[1:]:
            out[j] = 2
    if 'Neck' in mid:
        at['Neck'] = take('Neck', mid['Neck'])
    if at['Hips'] not in chain(at['Head']) or at['Hips'] not in chain(at['LeftThigh']):
        raise Reject('head or thigh not below the hips')
    return out, at


def parse_glb(data):
    if data[:4] != b'glTF':
        raise Reject('not a glb')
    n = struct.unpack_from('<I', data, 12)[0]
    g = json.loads(data[20:20 + n])
    return g, data[20 + n + 8:]


def header(g):
    """(names, joints, parent) of the skins, as far as the JSON alone tells."""
    nodes = g.get('nodes', [])
    parent = {c: i for i, x in enumerate(nodes) for c in x.get('children', [])}
    joints = sorted({j for s in g.get('skins', []) for j in s.get('joints', [])})
    return [x.get('name', '') for x in nodes], joints, parent


ALL = False  # every joint of the skins, not only those with weight


def load(data, human=True):
    """(P, F, W17, B17, full) where full = dict(W weights per used joint, S segments, par, names); W17 and B17 are None unless human"""
    g, bn = parse_glb(data)
    required = g.get('extensionsRequired', [])
    if any('draco' in e or 'meshopt' in e for e in required):
        raise Reject('compressed')
    names, joints, parent = header(g)
    if not joints:
        raise Reject('no skin')
    nm, at = match(names, joints, parent) if human else ({}, {})
    nodes = g['nodes']

    def local(x):
        if 'matrix' in x:
            return np.array(x['matrix'], float).reshape(4, 4).T
        qx, qy, qz, w = x.get('rotation', [0, 0, 0, 1])
        M = np.eye(4)
        M[:3, :3] = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * w), 2 * (qx * qz + qy * w)],
                              [2 * (qx * qy + qz * w), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * w)],
                              [2 * (qx * qz - qy * w), 2 * (qy * qz + qx * w), 1 - 2 * (qx * qx + qy * qy)]]) * np.array(x.get('scale', [1, 1, 1]))
        M[:3, 3] = x.get('translation', [0, 0, 0])
        return M
    memo = {}

    def glob(i):
        if i not in memo:
            memo[i] = (glob(parent[i]) if i in parent else np.eye(4)) @ local(nodes[i])
        return memo[i]

    def bone(i):
        while i is not None:
            if i in nm:
                return nm[i]
            i = parent.get(i)
        return None

    def up(i):
        while i is not None:
            yield i
            i = parent.get(i)

    def read(i):
        a = g['accessors'][i]
        if 'sparse' in a or 'bufferView' not in a:
            raise Reject('sparse accessor')
        v = g['bufferViews'][a['bufferView']]
        t = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32, 5120: np.int8, 5122: np.int16}[a['componentType']]
        k = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}[a['type']]
        off = v.get('byteOffset', 0) + a.get('byteOffset', 0)
        size = t().nbytes * k
        st = v.get('byteStride', 0) or size
        raw = np.frombuffer(bn, np.uint8, st * (a['count'] - 1) + size, off)
        r = raw[np.arange(a['count'])[:, None] * st + np.arange(size)].view(t).reshape(-1, k)
        if a.get('normalized') and t != np.float32:
            return r / np.iinfo(t).max
        return r
    P, F, W, WJ = [], [], [], []
    jat = {j: k for k, j in enumerate(joints)}
    base = 0
    for i, x in enumerate(nodes):
        if 'mesh' not in x:
            continue
        skin = g['skins'][x['skin']] if 'skin' in x else None
        if skin is None and (bone(i) is None if human else not any(q in jat for q in up(i))):
            continue  # scenery
        if skin:
            ids = skin['joints']
            ibm = read(skin['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1) if 'inverseBindMatrices' in skin else np.repeat(np.eye(4)[None], len(ids), 0)
            J = np.array([glob(q) for q in ids]) @ ibm
            jb = np.array([-1 if bone(q) is None else bone(q) for q in ids])
        for p in g['meshes'][x['mesh']]['primitives']:
            mode = p.get('mode', 4)
            if mode not in (4, 5, 6):
                continue
            A = p['attributes']
            v = read(A['POSITION']).astype(float)
            v4 = np.c_[v, np.ones(len(v))]
            wj = np.zeros((len(v), len(joints)), np.float32)
            w17 = np.zeros((len(v), 18))  # the last: joints above the hips, which have none of the 17
            if skin:
                jj, ww = [], []
                s = 0
                while f'JOINTS_{s}' in A:
                    jj.append(read(A[f'JOINTS_{s}']).astype(int))
                    ww.append(read(A[f'WEIGHTS_{s}']).astype(float))
                    s += 1
                if not jj:
                    raise Reject('skinned mesh without weights')
                jj = np.concatenate(jj, 1)
                ww = np.concatenate(ww, 1)
                total = ww.sum(1, keepdims=True)
                ww = ww / np.maximum(total, 1e-9)
                X = np.einsum('vk,vkij->vij', ww, J[jj])
                for k in range(jj.shape[1]):
                    np.add.at(w17, (np.arange(len(v)), jb[jj[:, k]]), ww[:, k])
                    np.add.at(wj, (np.arange(len(v)), np.array([jat[q] for q in ids])[jj[:, k]]), ww[:, k])
                X[total[:, 0] <= 0] = glob(i)
            else:
                X = np.repeat(glob(i)[None], len(v), 0)
                w17[:, bone(i) if human else 0] = 1
                wj[:, next(jat[q] for q in up(i) if q in jat)] = 1
            P.append(np.einsum('vij,vj->vi', X, v4)[:, :3])
            W.append(w17)
            WJ.append(wj)
            f = read(p['indices']).reshape(-1).astype(np.int64) if 'indices' in p else np.arange(len(v))
            if mode == 4:
                f = f[:len(f) // 3 * 3].reshape(-1, 3)
            elif mode == 5:
                f = np.array([(f[k], f[k + 1 + k % 2], f[k + 2 - k % 2]) for k in range(len(f) - 2)]).reshape(-1, 3)
            else:
                f = np.array([(f[k + 1], f[k + 2], f[0]) for k in range(len(f) - 2)]).reshape(-1, 3)
            F.append(f + base)
            base += len(v)
            if base > 400000:
                raise Reject('too many vertices')
    if not P:
        raise Reject('no mesh')
    P, F, W, WJ = np.concatenate(P), np.concatenate(F), np.concatenate(W), np.concatenate(WJ)
    keep = np.unique(F)
    F = np.searchsorted(keep, F)
    P, W, WJ = P[keep], W[keep], WJ[keep]
    if len(P) > 200000:
        raise Reject('too many vertices')
    if not np.isfinite(P).all() or len(F) < 100:
        raise Reject('bad mesh')
    import rig
    some = WJ.sum(1) > .5
    if some.mean() < .99:
        raise Reject('vertices without weight')
    use = {joints[k] for k in np.nonzero(WJ.max(0) > .01)[0]}
    ids, S, par, _ = rig.skeleton(g, None if ALL else use)
    WJ = WJ[:, [jat[j] for j in ids]]
    WJ = WJ / np.maximum(WJ.sum(1, keepdims=True), 1e-9)
    WJ[WJ.sum(1) < .5, 0] = 1
    full = dict(W=WJ, S=S, par=par, names=[names[j] for j in ids])
    if not human:
        low = P.min(0)
        full['S'] = S - low
        return P - low, F, None, None, full
    full['b17'], full['collar'], _ = rig.to17(g, ids)
    J = {b: glob(n)[:3, 3] for b, n in at.items()}
    right = J['RightUpperArm'] - J['LeftUpperArm']
    right[1] = 0
    if not np.linalg.norm(right) > 0:
        raise Reject('arms not side by side')
    x = right / np.linalg.norm(right)
    z = np.array([0.0, 1, 0])
    R = np.stack([x, np.cross(z, x), z])
    P = P @ R.T
    J = {b: R @ p for b, p in J.items()}
    J.setdefault('Neck', J.get('Chest', J['Spine']) * .5 + J['Head'] * .5)
    J.setdefault('Chest', J['Spine'] * .5 + J['Neck'] * .5)
    lo, hi = P.min(0), P.max(0)
    H = hi[2] - lo[2]
    if not H > 0:
        raise Reject('flat')
    P, J = P - lo, {b: p - lo for b, p in J.items()}
    full['S'] = full['S'] @ R.T - lo
    for side in ('Left', 'Right'):
        if not (J['Head'][2] > J['Hips'][2] > J[side + 'Foot'][2] + .1 * H):
            raise Reject('not upright')
    for p in J.values():
        if (p < -.05 * H).any() or (p > hi - lo + .05 * H).any():
            raise Reject('joint outside the mesh')
    up = np.array([0, 0, 1.0])
    seg = [(J['Hips'], J['Spine']), (J['Spine'], J['Chest']), (J['Chest'], J['Neck']), (J['Neck'], J['Head']), (J['Head'], J['Head'] + .1 * H * up)]
    for side in ('Left', 'Right'):
        a, b, c = [J[side + q] for q in ('UpperArm', 'Forearm', 'Hand')]
        d = (c - b) / max(np.linalg.norm(c - b), 1e-12)
        seg += [(a, b), (b, c), (c, c + .06 * H * d)]
        a, b, c = [J[side + q] for q in ('Thigh', 'Shin', 'Foot')]
        seg += [(a, b), (b, c), (c, c + np.array([0, .06 * H, -.5 * max(c[2], .02 * H)]))]
    B = np.array(seg)
    if (np.linalg.norm(B[:, 1] - B[:, 0], axis=1) < 1e-4 * H).any():
        raise Reject('bone of no length')
    # the artist's weights: what only joints above the hips move goes to the hips
    W[:, 0] += W[:, 17]
    W = W[:, :17]
    total = W.sum(1)
    if (total < .5).mean() > .01:
        raise Reject('vertices without weight')
    W = W / np.maximum(total, 1e-9)[:, None]
    W[total <= 0, 0] = 1
    broken(P, W, B, H)
    return P, F, W, B, full


def segment_distance(P, a, b):
    d = b - a
    t = np.clip((P - a) @ d / max(d @ d, 1e-30), 0, 1)
    return np.linalg.norm(P - a - t[:, None] * d, axis=1)


def broken(P, W, B, H):
    G = W @ np.eye(5)[GROUP]
    far = np.zeros(len(P), bool)
    for g in range(1, 5):
        if not (G[:, g] >= .5).any():
            raise Reject('limb nothing follows')
        d = np.min([segment_distance(P, *B[b]) for b in np.nonzero(GROUP == g)[0]], axis=0)
        far |= (G[:, g] > .5) & (d > .35 * H)
    if far.mean() > .02:
        raise Reject('weights far from their limb')
    for left, right in ((1, 3), (2, 4)):
        if P[G[:, left] > .5, 0].mean() >= P[G[:, right] > .5, 0].mean():
            raise Reject('left and right swapped')
