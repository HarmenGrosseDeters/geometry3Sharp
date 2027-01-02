"""A made figure of separate closed limbs with known weights: every method has to get it without a wrong-limb vertex."""
import numpy as np
from figures import GROUP


def capsule(a, b, r, n=20, rings=12):
    a, b = np.array(a, float), np.array(b, float)
    u = (b - a) / np.linalg.norm(b - a)
    e = np.cross(u, [0, 1, 0] if abs(u[1]) < .9 else [1, 0, 0])
    e /= np.linalg.norm(e)
    f = np.cross(u, e)
    profile = [(a - u * r * np.cos(x), r * np.sin(x)) for x in np.linspace(0, np.pi / 2, 5)[1:]]
    profile += [(a + (b - a) * s, r) for s in np.linspace(0, 1, rings)[1:]]
    profile += [(b + u * r * np.sin(x), r * np.cos(x)) for x in np.linspace(0, np.pi / 2, 5)[1:-1]]
    V = [a - u * r]
    for c, q in profile:
        V += [c + q * (e * np.cos(x) + f * np.sin(x)) for x in np.linspace(0, 2 * np.pi, n, endpoint=False)]
    V.append(b + u * r)
    F = [(0, 1 + (k + 1) % n, 1 + k) for k in range(n)]
    for i in range(len(profile) - 1):
        for k in range(n):
            p, q, s, t = 1 + i * n + k, 1 + i * n + (k + 1) % n, 1 + (i + 1) * n + k, 1 + (i + 1) * n + (k + 1) % n
            F += [(p, q, t), (p, t, s)]
    last = 1 + (len(profile) - 1) * n
    F += [(len(V) - 1, last + k, last + (k + 1) % n) for k in range(n)]
    return np.array(V), np.array(F)


def figure():
    J = dict(Hips=(0, 0, .9), Spine=(0, 0, 1.05), Chest=(0, 0, 1.2), Neck=(0, 0, 1.45), Head=(0, 0, 1.55))
    seg = [(J['Hips'], J['Spine']), (J['Spine'], J['Chest']), (J['Chest'], J['Neck']), (J['Neck'], J['Head']), (J['Head'], (0, 0, 1.73))]
    parts = [capsule((0, 0, .98), (0, 0, 1.34), .08), capsule((0, 0, 1.58), (0, 0, 1.68), .08)]
    limb = [0, 0]
    for g, x in ((1, -1), (3, 1)):
        arm = [(x * q, 0, 1.4) for q in (.28, .54, .78, .88)]
        leg = [(x * .12, 0, .84), (x * .13, 0, .47), (x * .14, 0, .1), (x * .14, .12, .04)]
        seg += [(arm[0], arm[1]), (arm[1], arm[2]), (arm[2], arm[3])] + [(leg[0], leg[1]), (leg[1], leg[2]), (leg[2], leg[3])]
        parts += [capsule(arm[0], arm[3], .05), capsule(leg[0], leg[2], .07)]
        limb += [g, g + 1]
    B = np.array(seg, float)
    P = np.concatenate([p for p, _ in parts])
    F = np.concatenate([f + sum(len(p) for p, _ in parts[:i]) for i, (_, f) in enumerate(parts)])
    of = np.concatenate([[g] * len(p) for g, (p, _) in zip(limb, parts)])
    W = np.zeros((len(P), 17))
    for i, p in enumerate(P):
        bones = np.nonzero(GROUP == of[i])[0]
        d = [np.linalg.norm(p - B[b, 0] - np.clip((p - B[b, 0]) @ (B[b, 1] - B[b, 0]) / np.sum((B[b, 1] - B[b, 0]) ** 2), 0, 1) * (B[b, 1] - B[b, 0])) for b in bones]
        W[i, bones[int(np.argmin(d))]] = 1
    low = P.min(0)
    return P - low, F, W, B - low
