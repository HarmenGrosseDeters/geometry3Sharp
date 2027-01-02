"""Measures of one set of weights against the artist's."""
import numpy as np
from figures import GROUP, PARENT

MOVED = (1, 3, 5, 6, 8, 9, 11, 12, 14, 15)


def poses(count=10, most=45.0, seed=7):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(count):
        R = {}
        for b in MOVED:
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            a = np.radians(rng.uniform(-most, most))
            K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            R[b] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
        out.append(R)
    return out


def motions(B, R):
    M = []
    for b in range(17):
        m = np.eye(4)
        if b in R:
            m[:3, :3] = R[b]
            m[:3, 3] = B[b, 0] - R[b] @ B[b, 0]
        M.append(m if PARENT[b] < 0 else M[PARENT[b]] @ m)
    return np.array(M)


def skin(P, W, M):
    X = np.einsum('vb,bij->vij', W, M[:, :3])
    out = np.einsum('vij,vj->vi', X, np.c_[P, np.ones(len(P))])
    still = W.sum(1) < .5  # a vertex without weight stays where it is
    out[still] = P[still]
    return out


class Figure:
    def __init__(self, P, W, B):
        self.H = np.ptp(P[:, 2])
        _, self.first = np.unique(np.round(P / self.H, 6), axis=0, return_index=True)
        self.P, self.T, self.B = P, W, B
        self.motions = [motions(B, R) for R in poses()]
        self.true = [skin(P, W, M) for M in self.motions]

    def measure(self, W):
        total = W.sum(1)
        W = np.where(total[:, None] > 1e-6, W / np.maximum(total, 1e-12)[:, None], 0)
        f = self.first
        w, t = W[f], self.T[f]
        E = np.eye(5)[GROUP]
        g, gt = w @ E, t @ E
        bad = (g[:, 1:] > .2) & (gt[:, 1:] < .01)
        wrong = bad.any(1)
        main = gt.argmax(1)
        across = wrong & (main > 0)
        a, b = w > 1e-4, t > 1e-4
        both = (a & b).sum(1)
        weighted = w.sum(1) > .5
        d = np.stack([np.linalg.norm(skin(self.P, W, M) - x, axis=1)[f] / self.H for M, x in zip(self.motions, self.true)])
        return dict(unweighted=round(float(1 - weighted.mean()), 5), wrong=round(float(wrong.mean()), 5), across=round(float(across.mean()), 5),
                    wrong_count=int(wrong.sum()),
                    precision=round(float((both[weighted] / np.maximum(a.sum(1)[weighted], 1)).mean()), 4) if weighted.any() else 0,
                    recall=round(float((both / np.maximum(b.sum(1), 1)).mean()), 4),
                    l1=round(float(np.abs(w - t).sum(1).mean()), 4),
                    dist=round(float(d.mean()), 5), dist_max=round(float(d.max(1).mean()), 4),
                    far=round(float((d > .04).mean()), 5))
