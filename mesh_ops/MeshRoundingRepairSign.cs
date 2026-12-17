// SPIKE (#1047, P-L2; never merged): the exact signs of the arrangement as a second acceptance term of the repair.
// With SignPotential on and ExactPointF set (the exact point of a vertex, W = 0 where unknown), an edit that improves_core accepts is refused when
// it raises S, the number of flipped exact orient signs between the changed triangles and their box neighbours (a corner of one against the
// plane of the other, the exact sign of the arrangement against the sign of the doubles). Off by default: nothing changes.
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        internal bool SignMeasureOnly = System.Environment.GetEnvironmentVariable("BOOLCMP_SIGN_MEASURE") == "1";
        internal long SignSlack = long.Parse(System.Environment.GetEnvironmentVariable("BOOLCMP_SIGN_SLACK") ?? "0");
        internal double SignRandomRate = double.Parse(System.Environment.GetEnvironmentVariable("BOOLCMP_SIGN_RANDOM") ?? "-1", System.Globalization.CultureInfo.InvariantCulture);
        readonly System.Random signRng = new System.Random(int.Parse(System.Environment.GetEnvironmentVariable("BOOLCMP_SIGN_SEED") ?? "1"));
        internal bool SignPotential = false;
        internal Func<int, ExactPoint3> ExactPointF = null;
        internal long SignChecks, SignVetoes, SignOldTotal, SignNewTotal;

        static ExactPoint3 ExactOfDouble(Vector3d v)
        {
            BigInteger[] m = new BigInteger[3]; int[] e = new int[3]; int emin = 0;
            for (int c = 0; c < 3; ++c) { ExactPoint3.Decompose(v[c], out m[c], out e[c]); if (!m[c].IsZero) emin = Math.Min(emin, e[c]); }
            BigInteger[] n = new BigInteger[3];
            for (int c = 0; c < 3; ++c) n[c] = m[c].IsZero ? BigInteger.Zero : m[c] * (BigInteger.One << (e[c] - emin));
            return ExactPoint3.CreateUnreduced(n[0], n[1], n[2], BigInteger.One << (-emin));
        }

        static int OrientRational(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 d)
        {
            BigInteger det =
                -a.W * ExactPoint3.Det3(b.X, b.Y, b.Z, c.X, c.Y, c.Z, d.X, d.Y, d.Z)
                + b.W * ExactPoint3.Det3(a.X, a.Y, a.Z, c.X, c.Y, c.Z, d.X, d.Y, d.Z)
                - c.W * ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, d.X, d.Y, d.Z)
                + d.W * ExactPoint3.Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            return det.Sign;
        }

        // the sign convention of ExactPredicates.Orient3d against OrientRational (calibrated once on a fixed tetrahedron)
        static int orientConv = 0;
        static int conv()
        {
            if (orientConv == 0) {
                var a = new Vector3d(0, 0, 0); var b = new Vector3d(1, 0, 0); var c = new Vector3d(0, 1, 0); var d = new Vector3d(0, 0, 1);
                int r = OrientRational(ExactOfDouble(a), ExactOfDouble(b), ExactOfDouble(c), ExactOfDouble(d));
                int p = ExactPredicates.Orient3d(a, b, c, d);
                orientConv = (r == p) ? 1 : -1;
            }
            return orientConv;
        }

        // the exact sign of vertex v against the exact plane of the triangle uv, cached per (triangle, vertex)
        readonly Dictionary<(int, int, int, int), int> signCache = new Dictionary<(int, int, int, int), int>();
        int exact_sign(Index3i uv, int v, ExactPoint3 ua, ExactPoint3 ub, ExactPoint3 uc, ExactPoint3 ev)
        {
            int x = uv.a, y = uv.b, z = uv.c, t;
            // (a sorted triple: the sign flips with the permutation parity, so keep the parity)
            int parity = 1;
            if (x > y) { t = x; x = y; y = t; parity = -parity; }
            if (y > z) { t = y; y = z; z = t; parity = -parity; }
            if (x > y) { t = x; x = y; y = t; parity = -parity; }
            var key = (x, y, z, v);
            int s;
            if (signCache.TryGetValue(key, out s))
                return s * parity;
            s = OrientRational(ua, ub, uc, ev) * parity;   // (the sorted order's sign: parity * sign of the given order, parity = +-1)
            signCache[key] = s;
            return s * parity;
        }

        // flipped signs of the corners of t (vertex ids tv, current positions tp) against the plane of u (ids uv, positions up)
        int sign_flips(Index3i tv, Vector3d[] tp, Index3i uv, Vector3d[] up)
        {
            ExactPoint3 ua = ExactPointF(uv.a), ub = ExactPointF(uv.b), uc = ExactPointF(uv.c);
            if (ua.W.IsZero || ub.W.IsZero || uc.W.IsZero)
                return 0;
            int cv = conv();
            int flips = 0;
            for (int k = 0; k < 3; ++k) {
                int v = tv[k];
                if (v == uv.a || v == uv.b || v == uv.c)
                    continue;
                ExactPoint3 ev = ExactPointF(v);
                if (ev.W.IsZero)
                    continue;
                int s0 = exact_sign(uv, v, ua, ub, uc, ev);
                int sd = cv * ExactPredicates.Orient3d(up[0], up[1], up[2], tp[k]);
                if (s0 != sd) ++flips;
            }
            return flips;
        }

        int sign_pair(Index3i tv, Vector3d[] tp, Index3i uv, Vector3d[] up)
        {
            return sign_flips(tv, tp, uv, up) + sign_flips(uv, up, tv, tp);
        }

        // true: the edit raises S and is refused. Called after improves_core accepted, with its moved state still set
        bool sign_veto()
        {
            ++SignChecks;
            var nbrs = new HashSet<int>();
            var removedSet2 = new HashSet<int>(removed);
            var tmp = new List<int>();
            for (int i = 0; i < added.Count; ++i) {
                near(box(added[i]), tmp);
                foreach (int x in tmp) if (!removedSet2.Contains(x)) nbrs.Add(x);
            }
            {
                int sv0 = movedV, sv20 = movedV2; var sm0 = movedMany;
                movedV = movedV2 = -1; movedMany = null;
                try {
                    for (int i = 0; i < removed.Count; ++i) {
                        near(box(Mesh.GetTriangle(removed[i])), tmp);
                        foreach (int x in tmp) if (!removedSet2.Contains(x)) nbrs.Add(x);
                    }
                } finally { movedV = sv0; movedV2 = sv20; movedMany = sm0; }
            }
            long sNew = 0;
            for (int i = 0; i < added.Count; ++i) {
                Index3i t = added[i];
                Vector3d[] tp = { pos(t.a), pos(t.b), pos(t.c) };
                foreach (int x in nbrs) {
                    Index3i u = Mesh.GetTriangle(x);
                    Vector3d[] up = { pos(u.a), pos(u.b), pos(u.c) };
                    sNew += sign_pair(t, tp, u, up);
                }
            }
            // the old side: the removed triangles at their stored corners, their neighbours
            int sv = movedV, sv2 = movedV2; var sm = movedMany;
            movedV = movedV2 = -1; movedMany = null;
            long sOld = 0;
            try {
                for (int i = 0; i < removed.Count; ++i) {
                    near(box(Mesh.GetTriangle(removed[i])), tmp);
                    foreach (int x in tmp) if (!removedSet2.Contains(x)) nbrs.Add(x);
                }
                for (int i = 0; i < removed.Count; ++i) {
                    Index3i t = Mesh.GetTriangle(removed[i]);
                    Vector3d[] tp = { Mesh.GetVertex(t.a), Mesh.GetVertex(t.b), Mesh.GetVertex(t.c) };
                    foreach (int x in nbrs) {
                        Index3i u = Mesh.GetTriangle(x);
                        Vector3d[] up = { Mesh.GetVertex(u.a), Mesh.GetVertex(u.b), Mesh.GetVertex(u.c) };
                        sOld += sign_pair(t, tp, u, up);
                    }
                }
            } finally { movedV = sv; movedV2 = sv2; movedMany = sm; }
            SignOldTotal += sOld; SignNewTotal += sNew;
            if (SignRandomRate >= 0 ? signRng.NextDouble() < SignRandomRate : sNew - sOld > SignSlack) { ++SignVetoes; return !SignMeasureOnly; }
            return false;
        }
    }
}
