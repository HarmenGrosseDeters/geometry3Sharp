using System;
using System.Linq;
using System.Numerics;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    // #2979 lane P2 probe (probe branch only, never merged): what the "membrane" is and which measure detects it.
    // Env G3_2979M = cases separated by ';': "terrain:<L>" (Terrain2979ProbeTests.TerrainBlock, set G3_2979_GEN=real for PitSolids)
    // or "stl:<file>:<fraction of diagonal>". Per case: run A = the exact union without the rounding repair (SafeRounding off,
    // exact vertices), run B = the default run (the result handed to the distance check, VerifyHook). G3_2979M_PROV=1 adds run C
    // (exact face provenance of the pairs found in A's measure, via TrackFaceProvenance; a separate run, its result may differ).
    // Measures on each result: K8 (opposite pairs with equal corners printed with F8, the old Membranes() key), KR (equal corners
    // bit for bit, split by same / different vertex ids), ONO (opposite near-coplanar overlap: opposite normals, exact gap of the
    // corners to the other plane <= tau, projected overlap area > 0), and the vertices below 0.9 d.
    public class Membrane2979ProbeTests
    {
        readonly ITestOutputHelper o;
        public Membrane2979ProbeTests(ITestOutputHelper o) { this.o = o; }

        public const double LineX = 0.87890625;

        // ---------- measures ----------

        // the old criterion (Terrain2979ProbeTests.Membranes, copied verbatim in effect): corners keyed by Vector3d.ToString() (F8)
        internal static int K8(DMesh3 r, List<(int, int)> list = null)
        {
            var seen = new Dictionary<string, (int orient, int tri)>(); int n = 0;
            foreach (int t in r.TriangleIndices()) {
                var tr = r.GetTriangle(t);
                string[] ps = { r.GetVertex(tr.a).ToString(), r.GetVertex(tr.b).ToString(), r.GetVertex(tr.c).ToString() };
                string[] sorted = (string[])ps.Clone(); Array.Sort(sorted, StringComparer.Ordinal);
                string key = string.Join("|", sorted);
                int orient = (Array.IndexOf(sorted, ps[1]) - Array.IndexOf(sorted, ps[0]) + 3) % 3 == 1 ? 1 : -1;
                if (seen.TryGetValue(key, out var o0) && o0.orient != orient) { ++n; list?.Add((o0.tri, t)); }
                seen[key] = (orient, t);
            }
            return n;
        }

        // ExactFinGap's criterion: corners equal bit for bit ("R"), groups of exactly two, opposite double normals; split by vertex ids
        internal static (int sameIds, int diffIds) KR(DMesh3 r)
        {
            var byKey = new Dictionary<string, List<int>>();
            foreach (int t in r.TriangleIndices()) {
                var tr = r.GetTriangle(t);
                string[] ps = { r.GetVertex(tr.a).ToString("R"), r.GetVertex(tr.b).ToString("R"), r.GetVertex(tr.c).ToString("R") };
                Array.Sort(ps, StringComparer.Ordinal);
                string key = string.Join("|", ps);
                if (!byKey.TryGetValue(key, out var l)) byKey[key] = l = new List<int>(); l.Add(t);
            }
            int same = 0, diff = 0;
            foreach (var kv in byKey) {
                if (kv.Value.Count != 2) continue;
                var a = r.GetTriangle(kv.Value[0]); var b = r.GetTriangle(kv.Value[1]);
                if (Normal(r, a).Dot(Normal(r, b)) >= 0) continue;
                var i1 = new[] { a.a, a.b, a.c }.OrderBy(i => i).ToArray(); var i2 = new[] { b.a, b.b, b.c }.OrderBy(i => i).ToArray();
                if (i1.SequenceEqual(i2)) ++same; else ++diff;
            }
            return (same, diff);
        }

        static Vector3d Normal(DMesh3 r, Index3i t) => (r.GetVertex(t.b) - r.GetVertex(t.a)).Cross(r.GetVertex(t.c) - r.GetVertex(t.a));

        // Cls: 'V' void (each triangle's corners on or in front of the other's plane, the region between is exterior), 'S' slab (on or behind:
        // a thin solid), 'C' coplanar (all six corners on the other plane exactly), 'X' crossing (mixed signs)
        internal sealed class Pair { public int S, T; public double Gap, Overlap, AreaS, AreaT; public bool SameIds, SharesEdge, OnLine; public char Cls; public double NearWall; }

        internal static BigInteger Big(double x)
        {
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0; int exp = (int)((bits >> 52) & 0x7FF); long mant = bits & ((1L << 52) - 1);
            int e; if (exp == 0) e = -1074; else { mant |= 1L << 52; e = exp - 1075; }
            BigInteger v = new BigInteger(mant) << (e + 1100);
            return neg ? -v : v;
        }
        internal static ExactPoint3 FromDouble(Vector3d p) => ExactPoint3.CreateUnreduced(Big(p.x), Big(p.y), Big(p.z), BigInteger.One << 1100);

        static BigInteger Det4(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 p)
        {
            ExactPoint3[] q = { a, b, c, p };
            var m = new BigInteger[4, 4];
            for (int i = 0; i < 4; ++i) { m[i, 0] = q[i].X; m[i, 1] = q[i].Y; m[i, 2] = q[i].Z; m[i, 3] = q[i].W; }
            BigInteger det = 0;
            for (int c0 = 0; c0 < 4; ++c0) {
                var s = new BigInteger[3, 3];
                for (int r = 1; r < 4; ++r) { int cc = 0; for (int k = 0; k < 4; ++k) { if (k == c0) continue; s[r - 1, cc++] = m[r, k]; } }
                var d3 = s[0, 0] * (s[1, 1] * s[2, 2] - s[1, 2] * s[2, 1]) - s[0, 1] * (s[1, 0] * s[2, 2] - s[1, 2] * s[2, 0]) + s[0, 2] * (s[1, 0] * s[2, 1] - s[1, 1] * s[2, 0]);
                det += ((c0 & 1) == 0 ? 1 : -1) * m[0, c0] * d3;
            }
            return det;
        }
        // exact distance of p to the plane of (a,b,c), the volume exact, divided by the double length of the double normal
        static double Dist(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c, ExactPoint3 p, double nlen)
        {
            var num = Det4(a, b, c, p);
            if (num.IsZero) return 0;
            return Math.Abs(ExactPoint3.ToDouble(num, a.W * b.W * c.W * p.W, 0)) / nlen;
        }

        static double Area2(List<Vector2d> poly)
        {
            double s = 0; for (int i = 0; i < poly.Count; ++i) { var p = poly[i]; var q = poly[(i + 1) % poly.Count]; s += p.x * q.y - q.x * p.y; }
            return 0.5 * s;
        }
        // area of (convex triangle t) clipped by (convex triangle s), both projected
        static double Overlap2(Vector2d[] s, Vector2d[] t)
        {
            var S = s.ToList(); if (Area2(S) < 0) S.Reverse();
            var poly = t.ToList();
            for (int i = 0; i < 3 && poly.Count > 0; ++i) {
                Vector2d a = S[i], b = S[(i + 1) % 3];
                var outp = new List<Vector2d>();
                for (int k = 0; k < poly.Count; ++k) {
                    Vector2d p = poly[k], q = poly[(k + 1) % poly.Count];
                    double sp = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
                    double sq = (b.x - a.x) * (q.y - a.y) - (b.y - a.y) * (q.x - a.x);
                    if (sp >= 0) outp.Add(p);
                    if ((sp >= 0) != (sq >= 0)) { double u = sp / (sp - sq); outp.Add(p + u * (q - p)); }
                }
                poly = outp;
            }
            return poly.Count < 3 ? 0 : Math.Abs(Area2(poly));
        }

        // exact outward plane of a triangle: m . (X, Y, Z) + f W = 0 for the homogeneous points on it, m points to the front (the CCW normal);
        // the signed offset of a point p (W > 0) is (m . P + f Wp) / (Wp |m|). Len = |m| = MLen * 2^Shift.
        internal sealed class XPlane { public BigInteger MX, MY, MZ, F; public double MLen; public int Shift; public Vector3d N; public bool Deg; }

        static BigInteger Det3(BigInteger a, BigInteger b, BigInteger c, BigInteger d, BigInteger e, BigInteger f, BigInteger g, BigInteger h, BigInteger i)
            => a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);

        internal static XPlane PlaneOf(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
        {
            // minors M_3k of the 4x4 matrix with rows a, b, c, p (columns X, Y, Z, W): Det4 = -M30 pX + M31 pY - M32 pZ + M33 pW
            // and Det4 = -Wa Wb Wc Wp n.(p - a) (n the CCW normal), so m = (M30, -M31, M32), f = -M33
            var mx = Det3(a.Y, a.Z, a.W, b.Y, b.Z, b.W, c.Y, c.Z, c.W);
            var my = -Det3(a.X, a.Z, a.W, b.X, b.Z, b.W, c.X, c.Z, c.W);
            var mz = Det3(a.X, a.Y, a.W, b.X, b.Y, b.W, c.X, c.Y, c.W);
            var f = -Det3(a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z);
            var pl = new XPlane { MX = mx, MY = my, MZ = mz, F = f };
            long bits = Math.Max(Math.Max(BitLen(mx), BitLen(my)), BitLen(mz));
            if (bits == 0) { pl.Deg = true; return pl; }
            int sh = (int)Math.Max(0, bits - 60);
            double x = (double)(mx >> sh), y = (double)(my >> sh), z = (double)(mz >> sh);
            // (>> on a negative BigInteger rounds toward -inf; the error is 1 in 2^60, irrelevant for a length or a direction)
            pl.MLen = Math.Sqrt(x * x + y * y + z * z); pl.Shift = sh; pl.N = new Vector3d(x / pl.MLen, y / pl.MLen, z / pl.MLen);
            return pl;
        }
        static long BitLen(BigInteger v) => v.IsZero ? 0 : (long)BigInteger.Abs(v).GetBitLength();

        // exact sign and double value of the signed offset of p from the plane
        internal static (int sign, double off) Offset(XPlane pl, ExactPoint3 p)
        {
            var num = pl.MX * p.X + pl.MY * p.Y + pl.MZ * p.Z + pl.F * p.W;
            if (num.IsZero) return (0, 0);
            double v = ExactPoint3.ToDouble(num, p.W << pl.Shift, 0) / pl.MLen;
            return (num.Sign, v);
        }

        // ONO v2: pairs of triangles with exactly opposite normals (the sign of the dot product of the exact normals), exact gap (max |offset|
        // of the six corners from the other triangle's plane) <= tauMax, projected overlap area > 0. ev: exact vertices (null: the doubles
        // are the exact values). Each pair is classified V / S / C / X (see Pair).
        internal static List<Pair> Ono(DMesh3 r, ExactPoint3[] ev, double tauMax, out long candidates, out int degenerateSkipped)
        {
            var tree = new DMeshAABBTree3(r, true); tree.Build();
            var res = new List<Pair>(); long cand = 0; int degSkip = 0;
            var ex = new Dictionary<int, ExactPoint3>();
            ExactPoint3 E(int v) { if (ev != null) return ev[v]; if (!ex.TryGetValue(v, out var p)) ex[v] = p = FromDouble(r.GetVertex(v)); return p; }
            var planes = new Dictionary<int, XPlane>();
            XPlane PL(int t) { if (!planes.TryGetValue(t, out var pl)) { var tr = r.GetTriangle(t); planes[t] = pl = PlaneOf(E(tr.a), E(tr.b), E(tr.c)); } return pl; }
            double scale = r.CachedBounds.MaxDim + r.CachedBounds.Center.Length;
            double slack = 1e-12 * scale;
            foreach (int s in r.TriangleIndices()) {
                var ts = r.GetTriangle(s);
                Vector3d a = r.GetVertex(ts.a), b = r.GetVertex(ts.b), c = r.GetVertex(ts.c);
                var box = new AxisAlignedBox3d(a); box.Contain(b); box.Contain(c); box.Expand(tauMax + slack);
                var hits = new List<int>();
                var trav = new DMeshAABBTree3.TreeTraversal { NextBoxDF = (bx, depth) => bx.Intersects(box), NextTriangleF = t => { if (t > s) hits.Add(t); } };
                tree.DoTraversal(trav);
                if (hits.Count == 0) continue;
                var ps = PL(s);
                if (ps.Deg) { ++degSkip; continue; }
                foreach (int t in hits) {
                    var tt = r.GetTriangle(t);
                    Vector3d a2 = r.GetVertex(tt.a), b2 = r.GetVertex(tt.b), c2 = r.GetVertex(tt.c);
                    var bt = new AxisAlignedBox3d(a2); bt.Contain(b2); bt.Contain(c2);
                    if (!bt.Intersects(box)) continue;
                    var pt = PL(t);
                    if (pt.Deg) { ++degSkip; continue; }
                    double dd = ps.N.Dot(pt.N);
                    if (dd > 1e-6) continue;
                    if (dd > -1e-6 && (ps.MX * pt.MX + ps.MY * pt.MY + ps.MZ * pt.MZ).Sign >= 0) continue;
                    // (|dd| > 1e-6: the double directions of the exact normals have relative error ~1e-16, the sign is certain)
                    ++cand;
                    // double prefilter: corner distances to the other plane through the double directions of the exact normals
                    bool far = false;
                    foreach (var q in new[] { a2, b2, c2 }) if (Math.Abs(ps.N.Dot(q - a)) > tauMax + slack) { far = true; break; }
                    if (!far) foreach (var q in new[] { a, b, c }) if (Math.Abs(pt.N.Dot(q - a2)) > tauMax + slack) { far = true; break; }
                    if (far) continue;
                    double gap = 0; int pos = 0, neg = 0;
                    foreach (int v in new[] { tt.a, tt.b, tt.c }) { var (sg, off) = Offset(ps, E(v)); gap = Math.Max(gap, Math.Abs(off)); if (sg > 0) ++pos; else if (sg < 0) ++neg; }
                    foreach (int v in new[] { ts.a, ts.b, ts.c }) { var (sg, off) = Offset(pt, E(v)); gap = Math.Max(gap, Math.Abs(off)); if (sg > 0) ++pos; else if (sg < 0) ++neg; }
                    if (gap > tauMax) continue;
                    char cls = pos == 0 && neg == 0 ? 'C' : neg == 0 ? 'V' : pos == 0 ? 'S' : 'X';
                    // projection: drop the dominant axis of the exact normal of s
                    var ns = ps.N;
                    int ax = Math.Abs(ns.x) >= Math.Abs(ns.y) && Math.Abs(ns.x) >= Math.Abs(ns.z) ? 0 : Math.Abs(ns.y) >= Math.Abs(ns.z) ? 1 : 2;
                    Vector2d P(Vector3d q) => ax == 0 ? new Vector2d(q.y, q.z) : ax == 1 ? new Vector2d(q.z, q.x) : new Vector2d(q.x, q.y);
                    double ov = Overlap2(new[] { P(a), P(b), P(c) }, new[] { P(a2), P(b2), P(c2) }) / Math.Abs(ns[ax]);
                    if (!(ov > 0)) continue;
                    var i1 = new[] { ts.a, ts.b, ts.c }; var i2 = new[] { tt.a, tt.b, tt.c };
                    int shared = i1.Count(i => i2.Contains(i));
                    double nearWall = new[] { a, b, c, a2, b2, c2 }.Max(q => Math.Abs(q.x - LineX));
                    res.Add(new Pair { S = s, T = t, Gap = gap, Overlap = ov, AreaS = 0.5 * (b - a).Cross(c - a).Length, AreaT = 0.5 * (b2 - a2).Cross(c2 - a2).Length,
                        SameIds = shared == 3, SharesEdge = shared == 2, OnLine = nearWall <= 1e-9, Cls = cls, NearWall = nearWall });
                }
            }
            candidates = cand; degenerateSkipped = degSkip;
            return res;
        }

        internal static List<int> BelowBound(DMesh3 r, DMesh3 input, double d, double frac = 0.9)
        {
            var tree = new DMeshAABBTree3(input, true); tree.Build();
            var bad = new List<int>();
            foreach (int v in r.VertexIndices()) {
                var p = r.GetVertex(v);
                int nt = tree.FindNearestTriangle(p, out double dsq);
                if (nt >= 0 && Math.Sqrt(dsq) < frac * d) bad.Add(v);
            }
            return bad;
        }

        static string E3(double x) => x.ToString("0.0##E+0", System.Globalization.CultureInfo.InvariantCulture);
        static string Bk(double x) => x == 0 ? "0" : "1e" + (int)Math.Floor(Math.Log10(x));

        public static readonly double[] GapT = { 0, 1e-9, 1e-6, 1e-3, 1e-2 }; // relative to d
        public static readonly double[] OvT = { 0, 1e-12, 1e-8, 1e-4 };  // relative to d^2 (0 means > 0)

        string Summary(string tag, DMesh3 r, ExactPoint3[] ev, DMesh3 input, double d, double tauRel, out List<Pair> pairsOut)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            int k8 = K8(r); var kr = KR(r);
            double tauMax = Math.Max(tauRel, GapT[GapT.Length - 1]) * d;
            var pairs = Ono(r, ev, tauMax, out long cand, out int degSkip); pairsOut = pairs;
            var bad = input == null ? new List<int>() : BelowBound(r, input, d);
            var badSet = new HashSet<int>(bad);
            DMeshAABBTree3 itree = null; if (input != null) { itree = new DMeshAABBTree3(input, true); itree.Build(); }
            double Depth(Pair p)
            {
                if (itree == null) return double.NaN;
                double m = double.MaxValue;
                foreach (int t in new[] { p.S, p.T }) { var tr = r.GetTriangle(t); foreach (int v in new[] { tr.a, tr.b, tr.c }) { itree.FindNearestTriangle(r.GetVertex(v), out double dsq); m = Math.Min(m, Math.Sqrt(dsq)); } }
                return m / d;
            }
            bool TouchesBad(Pair p) { var a = r.GetTriangle(p.S); var b = r.GetTriangle(p.T); return badSet.Contains(a.a) || badSet.Contains(a.b) || badSet.Contains(a.c) || badSet.Contains(b.a) || badSet.Contains(b.b) || badSet.Contains(b.c); }
            var sb = new System.Text.StringBuilder();
            sb.Append($"{tag}: tris={r.TriangleCount} K8={k8} KR_same={kr.sameIds} KR_diff={kr.diffIds} below09={bad.Count} opposite_candidates={cand} degenerate_exact={degSkip} pairs(gap<={E3(tauMax / d)}d, overlap>0)={pairs.Count}\n");
            // count table: class x gap threshold x overlap threshold
            foreach (char cls in new[] { 'V', 'S', 'C', 'X' }) {
                sb.Append($"   {cls}:");
                foreach (double g in GapT) {
                    sb.Append($" gap{(g == 0 ? "=0" : "<=" + E3(g))}[");
                    sb.Append(string.Join(",", OvT.Select(ot => pairs.Count(p => p.Cls == cls && (g == 0 ? p.Gap == 0 : p.Gap <= g * d) && (ot == 0 ? p.Overlap > 0 : p.Overlap >= ot * d * d)))));
                    sb.Append("]");
                }
                sb.Append("\n");
            }
            sb.Append("   (columns per gap: overlap >0, >=1e-12 d^2, >=1e-8 d^2, >=1e-4 d^2)\n");
            // depth of the pairs (min corner distance to the input / d) and touching the below-0.9 d vertices
            if (itree != null) {
                foreach (char cls in new[] { 'V', 'S', 'C', 'X' }) {
                    var ps = pairs.Where(p => p.Cls == cls).ToList(); if (ps.Count == 0) continue;
                    var dh = new SortedDictionary<int, int>();
                    foreach (var p in ps) { double dp = Depth(p); int bk = dp < 0.5 ? 0 : dp < 0.9 ? 1 : dp < 0.999 ? 2 : 3; dh[bk] = dh.TryGetValue(bk, out int q) ? q + 1 : 1; }
                    string[] lab = { "<0.5d", "<0.9d", "<0.999d", ">=0.999d" };
                    sb.Append($"   {cls} depth: " + string.Join(" ", dh.Select(kv => lab[kv.Key] + ":" + kv.Value)) + $"; touching below09 vertices: {ps.Count(TouchesBad)}\n");
                }
            }
            // planes of the larger pairs (gap <= 1e-6 d, overlap >= 1e-8 d^2), exact normal direction
            var planes = new Dictionary<string, int>();
            foreach (var p in pairs.Where(p => p.Gap <= 1e-6 * d && p.Overlap >= 1e-8 * d * d)) {
                var ts = r.GetTriangle(p.S); var pl = PlaneOf(ev != null ? ev[ts.a] : FromDouble(r.GetVertex(ts.a)), ev != null ? ev[ts.b] : FromDouble(r.GetVertex(ts.b)), ev != null ? ev[ts.c] : FromDouble(r.GetVertex(ts.c)));
                var n = pl.N; if (n.x < 0 || (n.x == 0 && (n.y < 0 || (n.y == 0 && n.z < 0)))) n = -n;
                double off = n.Dot(r.GetVertex(ts.a));
                string key = $"{p.Cls} n=({n.x.ToString("F3", ci)},{n.y.ToString("F3", ci)},{n.z.ToString("F3", ci)}) c={off.ToString("F6", ci)}";
                planes[key] = planes.TryGetValue(key, out int q) ? q + 1 : 1;
            }
            sb.Append("   planes(gap<=1e-6d, overlap>=1e-8d^2)=[" + string.Join("; ", planes.OrderByDescending(kv => kv.Value).Take(6).Select(kv => kv.Key + ":" + kv.Value)) + "]\n");
            // the pairs at the below-0.9 d vertices
            foreach (var p in pairs.Where(TouchesBad).OrderBy(p => p.Gap).Take(12))
                sb.Append($"   at below09: {p.Cls} gap={E3(p.Gap / d)}d overlap={E3(p.Overlap / (d * d))}d^2 depth={Depth(p).ToString("F4", ci)}d shares_edge={p.SharesEdge} wall_dist={E3(p.NearWall)} areas={E3(p.AreaS / (d * d))},{E3(p.AreaT / (d * d))}d^2\n");
            // candidate measure M_deep: thin void pairs (V, or X after rounding) with gap <= 1e-3 d reaching below 0.9 d
            if (itree != null) {
                var deep = pairs.Where(p => Depth(p) < 0.9).ToList();
                sb.Append($"   M_DEEP={deep.Count} (gap<=1e-2d) M_deep3={deep.Count(p => p.Gap <= 1e-3 * d)} (gap<=1e-3d) M_deep9={deep.Count(p => p.Gap <= 1e-9 * d)} (gap<=1e-9d) min_gap={E3(deep.Select(p => p.Gap / d).DefaultIfEmpty(0).Min())}d; by class V={deep.Count(p => p.Cls == 'V')} X={deep.Count(p => p.Cls == 'X')} S={deep.Count(p => p.Cls == 'S')} C={deep.Count(p => p.Cls == 'C')}" +
                    $" (V with overlap>=1e-8d^2: {deep.Count(p => p.Cls == 'V' && p.Overlap >= 1e-8 * d * d)}); max gap of deep V {E3(deep.Where(p => p.Cls == 'V').Select(p => p.Gap / d).DefaultIfEmpty(0).Max())}d\n");
                // K8's pairs: depth and ONO class
                var k8l = new List<(int, int)>(); K8(r, k8l);
                var pairKey = new Dictionary<(int, int), Pair>(); foreach (var p in pairs) pairKey[(Math.Min(p.S, p.T), Math.Max(p.S, p.T))] = p;
                var k8cls = new Dictionary<string, int>();
                foreach (var (t1, t2) in k8l) {
                    double dp = Depth(new Pair { S = t1, T = t2 });
                    string c = pairKey.TryGetValue((Math.Min(t1, t2), Math.Max(t1, t2)), out var pp) ? pp.Cls.ToString() : "-";
                    string key = c + (dp < 0.9 ? " deep" : " shallow");
                    k8cls[key] = k8cls.TryGetValue(key, out int q) ? q + 1 : 1;
                }
                sb.Append("   K8 pairs by ONO class and depth: " + string.Join(" ", k8cls.OrderBy(kv => kv.Key).Select(kv => kv.Key + ":" + kv.Value)) + "\n");
            }
            // components: count, negative-volume ones, the one(s) holding below-0.9 d vertices
            var mc = new MeshConnectedComponents(r); mc.FindConnectedT();
            int neg = 0; var cs = new List<string>();
            foreach (var comp in mc.Components) {
                var va = MeshMeasurements.VolumeArea(r, comp.Indices, r.GetVertex);
                if (va.x < 0) ++neg;
                var vs = new HashSet<int>(); foreach (int t in comp.Indices) { var tr = r.GetTriangle(t); vs.Add(tr.a); vs.Add(tr.b); vs.Add(tr.c); }
                int nb = vs.Count(badSet.Contains);
                if (nb > 0 || mc.Components.Count <= 6) cs.Add($"[tris={comp.Indices.Length} vol={E3(va.x / (d * d * d))}d^3 area={E3(va.y / (d * d))}d^2 below09={nb}]");
            }
            sb.Append($"   components={mc.Count} negative_volume={neg} " + string.Join(" ", cs.Take(8)));
            return sb.ToString();
        }

        // ---------- cases ----------

        static DMesh3 LoadStl(string file)
        {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0) return null;
            DMesh3 a = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i) MeshEditor.Append(a, builder.Meshes[i]);
            return a;
        }

        static (DMesh3 mesh, double d, string name) Case(string spec)
        {
            var ci = System.Globalization.CultureInfo.InvariantCulture;
            var p = spec.Split(':');
            if (p[0] == "terrain") return (Terrain2979ProbeTests.TerrainBlock(double.Parse(p[1], ci)), 2.0, spec);
            var m = LoadStl(p[1]);
            double frac = double.Parse(p[2], ci);
            return (m, frac * m.CachedBounds.DiagonalLength, "stl " + System.IO.Path.GetFileNameWithoutExtension(p[1]) + " " + p[2]);
        }

        static ExactMeshBoolean MainBoolean(List<ExactMeshBoolean> all) => all.LastOrDefault(b => !b.SkipMeshOutput);

        [Fact]
        public void Measure()
        {
            string s = Environment.GetEnvironmentVariable("G3_2979M");
            if (string.IsNullOrEmpty(s)) return;
            double tauRel = double.Parse(Environment.GetEnvironmentVariable("G3_2979M_TAU") ?? "1e-6", System.Globalization.CultureInfo.InvariantCulture);
            MeshMiteredOffset.WedgeWallBehindPrismEnabled = Environment.GetEnvironmentVariable("G3_2979_FIX") == "1";
            MeshMiteredOffset.NudgeOwnOnly = Environment.GetEnvironmentVariable("G3_2979_OWN") == "1"; MeshMiteredOffset.NudgeStats.Clear();
            MeshMiteredOffset.WedgeWallNudged = 0; MeshMiteredOffset.WedgeWallNudgeFailed = 0;
            var wlog = new List<string>();
            if (Environment.GetEnvironmentVariable("G3_2979_CASCADE") != null) MeshMiteredOffset.ProbeNewPoints2979 = new List<Vector3d>();
            if (Environment.GetEnvironmentVariable("G3_2979_WLOG") != null) MeshMiteredOffset.ProbeLog2979 = x => { lock (wlog) wlog.Add(x); };
            foreach (string spec in s.Split(';')) {
                var (mesh, d, name) = Case(spec);
                // run A: exact union, no repair
                var all = new List<ExactMeshBoolean>(); (DMesh3 r, DMesh3 inp, double dw)? va = null;
                var opA = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000,
                    BooleanCreatedHook = b => { b.ComputeExactVertices = true; b.SafeRounding = false; b.StrictRounding = false; all.Add(b); } };
                MiteredOffsetHooks.SetVerifyHook(opA, (r, inp, dw) => { va = (r, inp, dw); });
                var sw = System.Diagnostics.Stopwatch.StartNew();
                bool okA = opA.Compute();
                var bA = MainBoolean(all);
                o.WriteLine($"== {name}: run A (exact, no repair) ok={okA} {opA.Status} ms={sw.ElapsedMilliseconds} err={opA.Error}");
                if (bA?.Result != null && bA.ResultExactVertices != null && va != null)
                    o.WriteLine(Summary("A exact union", bA.Result, bA.ResultExactVertices, va.Value.inp, va.Value.dw, tauRel, out _));
                else o.WriteLine($"A: no exact result (boolean status {bA?.Status}) or no verify call");
                if (MeshMiteredOffset.ProbeNewPoints2979 != null && bA?.MeshA != null) {
                    var A0 = bA.MeshA; double tol = 1e-12; var hist = new SortedDictionary<int, int>(); int npts = 0;
                    foreach (var q in MeshMiteredOffset.ProbeNewPoints2979.Distinct()) {
                        ++npts; int others = 0; var tri = new HashSet<int>();
                        foreach (int t in A0.TriangleIndices()) {
                            var tt = A0.GetTriangle(t); var v0 = A0.GetVertex(tt.a); var v1 = A0.GetVertex(tt.b); var v2 = A0.GetVertex(tt.c);
                            if (v0 == q || v1 == q || v2 == q) continue;
                            bool hit = false;
                            foreach (var (u, w) in new[] { (v0, v1), (v1, v2), (v2, v0) }) {
                                var e = w - u; double L2 = e.LengthSquared; if (L2 <= 0) continue;
                                double tpar = (q - u).Dot(e) / L2; if (tpar <= 0 || tpar >= 1) continue;
                                if ((u + tpar * e - q).Length < tol) { hit = true; break; }
                            }
                            if (hit) ++others;
                        }
                        hist[others] = hist.TryGetValue(others, out int c0) ? c0 + 1 : 1;
                    }
                    o.WriteLine($"   CASCADE new wedge wall points={npts}; faces (other than the wedge's) with an edge through the point (count: points): " + string.Join(" ", hist.Select(kv => kv.Key + ":" + kv.Value)));
                    MeshMiteredOffset.ProbeNewPoints2979 = null;
                }
                if (MeshMiteredOffset.ProbeLog2979 != null) { System.IO.File.WriteAllLines("/tmp/wlog_" + name.Replace(":", "_") + ".txt", wlog.Distinct()); MeshMiteredOffset.ProbeLog2979 = null; }
                foreach (var st in MeshMiteredOffset.NudgeStats) o.WriteLine("   NUDGESTAT " + st);
                o.WriteLine($"   own={MeshMiteredOffset.NudgeOwnOnly} fix={MeshMiteredOffset.WedgeWallBehindPrismEnabled} nudged={MeshMiteredOffset.WedgeWallNudged} failed={MeshMiteredOffset.WedgeWallNudgeFailed}");
                // run B: default
                (DMesh3 r, DMesh3 inp, double dw)? vb = null;
                var opB = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000 };
                MiteredOffsetHooks.SetVerifyHook(opB, (r, inp, dw) => { vb = (r, inp, dw); });
                sw.Restart();
                bool okB = opB.Compute();
                o.WriteLine($"== {name}: run B (default) ok={okB} {opB.Status} ms={sw.ElapsedMilliseconds} err={opB.Error}");
                if (vb != null) o.WriteLine(Summary("B repaired (verify input)", vb.Value.r, null, vb.Value.inp, vb.Value.dw, tauRel, out _));
                if (okB && opB.Result != null) o.WriteLine(Summary("B final result (world)", opB.Result, null, null, d, tauRel, out _));
                if (Environment.GetEnvironmentVariable("G3_2979M_PROV") == "1") Provenance(mesh, d, tauRel);
            }
        }

        void Provenance(DMesh3 mesh, double d, double tauRel)
        {
            var all = new List<ExactMeshBoolean>(); MeshMiteredOffset.ArrangementProvenanceSnapshot snap = null; (DMesh3 r, DMesh3 inp, double dw)? vc = null;
            var op = new MeshMiteredOffset { Mesh = new DMesh3(mesh), Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = d, MaxPieces = 40_000_000,
                ArrangementProvenanceHook = sn => snap = sn,
                BooleanCreatedHook = b => { b.ComputeExactVertices = true; b.SafeRounding = false; b.StrictRounding = false; b.TrackFaceProvenance = true; all.Add(b); } };
            MiteredOffsetHooks.SetVerifyHook(op, (r, inp, dw) => { vc = (r, inp, dw); });
            bool ok = op.Compute();
            var b0 = MainBoolean(all);
            o.WriteLine($"== run C (exact, provenance) ok={ok} {op.Status}");
            if (b0?.Result == null || snap == null || vc == null || b0.ResultProvenance == null) { o.WriteLine("C: no data"); return; }
            var R = b0.Result; var A = b0.MeshA;
            o.WriteLine(Summary("C exact union (provenance run)", R, b0.ResultExactVertices, vc.Value.inp, vc.Value.dw, tauRel, out var pairs));
            var names = MiteredOffsetProvenance.KindNames;
            string K(int rt)
            {
                var pv = b0.ResultProvenance[rt];
                if (!pv.IsValid) return "?";
                byte k = pv.MeshIndex == 0 ? snap.Mesh0Kinds[pv.SourceTriangle] : (snap.Mesh1Kinds != null ? snap.Mesh1Kinds[pv.SourceTriangle] : (byte)255);
                return (k < names.Length ? names[k] : "k" + k) + (pv.Reversed ? "-" : "+");
            }
            double dw = vc.Value.dw;
            var badSet = new HashSet<int>(BelowBound(R, vc.Value.inp, dw));
            bool TouchesBad(Pair p) { var a = R.GetTriangle(p.S); var b = R.GetTriangle(p.T); return new[] { a.a, a.b, a.c, b.a, b.b, b.c }.Any(badSet.Contains); }
            // tally of the larger pairs (gap <= 1e-6 d, overlap >= 1e-8 d^2) by class and kinds
            var tally = new Dictionary<string, int>();
            foreach (var p in pairs.Where(p => p.Gap <= 1e-6 * dw && p.Overlap >= 1e-8 * dw * dw)) {
                var k = new[] { K(p.S), K(p.T) }; Array.Sort(k, StringComparer.Ordinal);
                string key = p.Cls + " " + string.Join(" vs ", k) + (p.NearWall <= 1e-3 ? " (wall)" : "");
                tally[key] = tally.TryGetValue(key, out int q) ? q + 1 : 1;
            }
            foreach (var kv in tally.OrderByDescending(k => k.Value).Take(12)) o.WriteLine($"   larger pairs {kv.Key}: {kv.Value}");
            // the deep pairs (a corner below 0.9 d): kinds and the angle between the two operand faces (from exactly opposite)
            {
                var it = new DMeshAABBTree3(vc.Value.inp, true); it.Build();
                double Dp(Pair p) { double m = double.MaxValue; foreach (int t in new[] { p.S, p.T }) { var tr = R.GetTriangle(t); foreach (int v in new[] { tr.a, tr.b, tr.c }) { it.FindNearestTriangle(R.GetVertex(v), out double dsq); m = Math.Min(m, Math.Sqrt(dsq)); } } return m / dw; }
                var angH = new SortedDictionary<string, int>(); var kindH = new Dictionary<string, int>();
                foreach (var p in pairs.Where(p => Dp(p) < 0.9)) {
                    var pu = b0.ResultProvenance[p.S]; var pw = b0.ResultProvenance[p.T];
                    var k = new[] { K(p.S), K(p.T) }; Array.Sort(k, StringComparer.Ordinal); string kk = string.Join(" vs ", k);
                    kindH[kk] = kindH.TryGetValue(kk, out int q0) ? q0 + 1 : 1;
                    string ab = "?";
                    if (pu.IsValid && pw.IsValid && pu.MeshIndex == 0 && pw.MeshIndex == 0) {
                        var tu = A.GetTriangle(pu.SourceTriangle); var tw = A.GetTriangle(pw.SourceTriangle);
                        var nu = PlaneOf(FromDouble(A.GetVertex(tu.a)), FromDouble(A.GetVertex(tu.b)), FromDouble(A.GetVertex(tu.c))).N;
                        var nw = PlaneOf(FromDouble(A.GetVertex(tw.a)), FromDouble(A.GetVertex(tw.b)), FromDouble(A.GetVertex(tw.c))).N;
                        // angle from exactly opposite via the norm of the sum (accurate for small angles)
                        double ang = 2 * Math.Asin(Math.Min(1, (nu + nw).Length / 2));
                        ab = ang < 1e-6 ? "<1e-6rad" : ang < 1e-3 ? "1e-6..1e-3rad" : ">=1e-3rad";
                    }
                    string gk = (p.Gap <= 1e-9 * dw ? "gap<=1e-9d" : "gap>1e-9d") + " " + ab;
                    angH[gk] = angH.TryGetValue(gk, out int q1) ? q1 + 1 : 1;
                }
                o.WriteLine("   deep pairs by gap and operand angle: " + string.Join(" ", angH.Select(kv => kv.Key + ":" + kv.Value)));
                o.WriteLine("   deep pairs by kinds: " + string.Join(" ", kindH.OrderByDescending(kv => kv.Value).Select(kv => kv.Key + ":" + kv.Value)));
            }
            // the pairs at the below-0.9 d vertices: the operand faces under them, their exact relation
            ExactPoint3 X(int v) => FromDouble(A.GetVertex(v));
            foreach (var p in pairs.Where(TouchesBad).OrderBy(p => p.Gap).Take(16)) {
                var pu = b0.ResultProvenance[p.S]; var pw = b0.ResultProvenance[p.T];
                string opd = "";
                if (pu.IsValid && pw.IsValid && pu.MeshIndex == 0 && pw.MeshIndex == 0) {
                    int u = pu.SourceTriangle, w = pw.SourceTriangle;
                    var tu = A.GetTriangle(u); var tw = A.GetTriangle(w);
                    var plu = PlaneOf(X(tu.a), X(tu.b), X(tu.c)); var plw = PlaneOf(X(tw.a), X(tw.b), X(tw.c));
                    double g = 0; int pos = 0, neg = 0;
                    if (!plu.Deg && !plw.Deg) {
                        foreach (int v in new[] { tw.a, tw.b, tw.c }) { var (sg, off) = Offset(plu, X(v)); g = Math.Max(g, Math.Abs(off)); if (sg > 0) ++pos; else if (sg < 0) ++neg; }
                        foreach (int v in new[] { tu.a, tu.b, tu.c }) { var (sg, off) = Offset(plw, X(v)); g = Math.Max(g, Math.Abs(off)); if (sg > 0) ++pos; else if (sg < 0) ++neg; }
                    }
                    double ang = Math.Acos(Math.Max(-1, Math.Min(1, -plu.N.Dot(plw.N))));
                    opd = $" operand {u}/{w} same_source={u == w} operand_planes_gap={E3(g / dw)}d pos={pos} neg={neg} angle_from_opposite={E3(ang)}rad n_u=({plu.N.x:F4},{plu.N.y:F4},{plu.N.z:F4}) n_w=({plw.N.x:F4},{plw.N.y:F4},{plw.N.z:F4})";
                }
                o.WriteLine($"   C at below09: {p.Cls} {K(p.S)} vs {K(p.T)} gap={E3(p.Gap / dw)}d overlap={E3(p.Overlap / (dw * dw))}d^2 wall_dist={E3(p.NearWall)}{opd}");
            }
            // operand faces under the crack: the corner points of each side (bitwise), shared points, and the planarity of each side's point set
            var groups = new Dictionary<long, (HashSet<int> U, HashSet<int> W)>();
            foreach (var p in pairs.Where(TouchesBad)) {
                var pu = b0.ResultProvenance[p.S]; var pw = b0.ResultProvenance[p.T];
                if (!pu.IsValid || !pw.IsValid || pu.MeshIndex != 0 || pw.MeshIndex != 0) continue;
                // side U = the lower kind (Prism before Wedge), side W = the other; grouped by the direction of U's plane (one group per crack)
                bool sLow = snap.Mesh0Kinds[pu.SourceTriangle] <= snap.Mesh0Kinds[pw.SourceTriangle];
                int u = sLow ? pu.SourceTriangle : pw.SourceTriangle, w = sLow ? pw.SourceTriangle : pu.SourceTriangle;
                var tu = A.GetTriangle(u); var nu = PlaneOf(X(tu.a), X(tu.b), X(tu.c)).N;
                long key = (long)Math.Round(nu.x * 1e4) * 1000003L * 1000003L + (long)Math.Round(nu.y * 1e4) * 1000003L + (long)Math.Round(nu.z * 1e4);
                if (!groups.TryGetValue(key, out var g)) groups[key] = g = (new HashSet<int>(), new HashSet<int>());
                g.U.Add(u); g.W.Add(w);
            }
            List<Vector3d> Pts(HashSet<int> ts) { var l = new List<Vector3d>(); foreach (int t in ts) { var tr = A.GetTriangle(t); foreach (int v in new[] { tr.a, tr.b, tr.c }) { var q = A.GetVertex(v); if (!l.Contains(q)) l.Add(q); } } return l; }
            foreach (var g in groups.Values) {
                var PU = Pts(g.U); var PW = Pts(g.W);
                foreach (var q in PW.Where(q => !PU.Contains(q))) {
                    var nq = PU.OrderBy(x => (x - q).Length).First();
                    double ulp = Math.Max(Math.Abs(q.x), Math.Max(Math.Abs(q.y), Math.Abs(q.z))) * 2.220446049250313e-16;
                    o.WriteLine("   CRACKW " + q.x.ToString("R") + "," + q.y.ToString("R") + "," + q.z.ToString("R"));
                    o.WriteLine($"   crack W point not in U: nearest U point at {E3((nq - q).Length / dw)}d = {((nq - q).Length / ulp).ToString("F1", System.Globalization.CultureInfo.InvariantCulture)} ulp (per axis {Math.Abs(nq.x - q.x) / ulp:F1},{Math.Abs(nq.y - q.y) / ulp:F1},{Math.Abs(nq.z - q.z) / ulp:F1})");
                }
                o.WriteLine($"   crack operand faces: side U {string.Join(",", g.U.Select(t => names[snap.Mesh0Kinds[t]] + t))} ({PU.Count} distinct points), side W {string.Join(",", g.W.Select(t => names[snap.Mesh0Kinds[t]] + t))} ({PW.Count} distinct points), points shared bitwise {PU.Count(PW.Contains)}");
                foreach (var (nm, P) in new[] { ("U", PU), ("W", PW), ("U+W", PU.Union(PW).ToList()) }) {
                    if (P.Count < 4) continue;
                    XPlane pl = null;
                    for (int i = 0; i < P.Count && pl == null; ++i) for (int j = i + 1; j < P.Count && pl == null; ++j) for (int k = j + 1; k < P.Count && pl == null; ++k) { var c = PlaneOf(FromDouble(P[i]), FromDouble(P[j]), FromDouble(P[k])); if (!c.Deg && (P[j] - P[i]).Cross(P[k] - P[i]).Length > 1e-6 * (P[j] - P[i]).LengthSquared) pl = c; }
                    if (pl == null) continue;
                    double mx = P.Max(q => Math.Abs(Offset(pl, FromDouble(q)).off));
                    o.WriteLine($"   crack operand point set {nm}: {P.Count} points, max offset from a plane through three of them {E3(mx / dw)}d (ulp of the coordinates ~{E3(P.Max(q => Math.Max(Math.Abs(q.x), Math.Max(Math.Abs(q.y), Math.Abs(q.z)))) * 2.2e-16 / dw)}d)");
                }
            }
        }

        // ---------- minimal procedural case ----------

        static void Q(DMesh3 m, int a, int b, int c, int dd) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, dd); }

        // a closed convex polyhedron from its 8 corners in box order (0..3 the y=y0 face, 4..7 the y=y1 face, each in the order
        // bottom-left, bottom-right, top-right, top-left seen from -y), outward oriented
        static DMesh3 Hexa(Vector3d[] p)
        {
            var m = new DMesh3(); foreach (var q in p) m.AppendVertex(q);
            Q(m, 0, 1, 2, 3);       // y0 face (normal -y)
            Q(m, 4, 7, 6, 5);       // y1 face (normal +y)
            Q(m, 0, 4, 5, 1);       // bottom
            Q(m, 1, 5, 6, 2);       // right
            Q(m, 2, 6, 7, 3);       // top
            Q(m, 3, 7, 4, 0);       // left
            return m;
        }

        // The terrain situation reduced to three convex solids: an input block I whose top face is tilted (slope s in x) and whose right
        // wall is the plane x = x0 = 0.87890625; the prism P of the top face (height d along the double unit normal n); the mitered wedge W at the
        // top-right edge (a, b) between n and +x. P's right wall and W's left wall should be the same quad (a, b, b + d n, a + d n).
        // W's copies of the two outer points are moved by (kx, kz) ulp; (0, 0) is the control with bit-identical wall points.
        internal static (List<DMesh3> pieces, DMesh3 input, double d) MinimalCase(int kx, int kz, double s = 0.002)
        {
            double x0 = LineX, d = 0.00390625, L = 0.05, Wy = 0.05, H = 0.02;
            Vector3d n = new Vector3d(-s, 0, 1); n.Normalize();
            Vector3d ex = new Vector3d(1, 0, 0);
            double zl = -s * L;
            Vector3d a0 = new Vector3d(x0 - L, 0, zl), a = new Vector3d(x0, 0, 0), b0 = new Vector3d(x0 - L, Wy, zl), b = new Vector3d(x0, Wy, 0);
            var I = Hexa(new[] { new Vector3d(x0 - L, 0, -H), new Vector3d(x0, 0, -H), a, a0, new Vector3d(x0 - L, Wy, -H), new Vector3d(x0, Wy, -H), b, b0 });
            Vector3d a1 = a + d * n, b1 = b + d * n, a01 = a0 + d * n, b01 = b0 + d * n;
            // P: bottom = I's top face, top = offset face; corner order: y0 face (a0, a, a1, a01), y1 face (b0, b, b1, b01)
            var P = Hexa(new[] { a0, a, a1, a01, b0, b, b1, b01 });
            // W: cross-section a, a + d ex, apex (miter: on both offset planes), a + d n; its left wall uses moved copies of a1, b1
            Vector3d Mv(Vector3d q) { for (int i = 0; i < Math.Abs(kx); ++i) q.x = kx > 0 ? Math.BitIncrement(q.x) : Math.BitDecrement(q.x); for (int i = 0; i < Math.Abs(kz); ++i) q.z = kz > 0 ? Math.BitIncrement(q.z) : Math.BitDecrement(q.z); return q; }
            Vector3d apexDir = (n + ex) / (1 + n.Dot(ex));
            Vector3d ax = a + d * apexDir, bx = b + d * apexDir;
            var W = Hexa(new[] { a, a + d * ex, ax, Mv(a1), b, b + d * ex, bx, Mv(b1) });
            return (new List<DMesh3> { I, P, W }, I, d);
        }

        [Fact]
        public void MinimalCrack()
        {
            foreach (var (kx, kz, label) in new[] { (0, 0, "control: bit-identical wall points"), (0, 1, "W's outer wall points +1 ulp in z"), (1, 0, "+1 ulp in x (away from P)"), (-1, 0, "-1 ulp in x (into P)"), (0, -1, "-1 ulp in z") }) {
                var (pieces, input, d) = MinimalCase(kx, kz);
                foreach (bool exact in new[] { true, false }) {
                    var bo = new ExactMeshBoolean(pieces.Select(p => new DMesh3(p)), ExactMeshBoolean.Operations.Union);
                    if (exact) { bo.ComputeExactVertices = true; bo.SafeRounding = false; bo.StrictRounding = false; }
                    bool ok = bo.Compute();
                    o.WriteLine($"== minimal {label} ({(exact ? "A exact, no repair" : "B default rounding")}): ok={ok} {bo.Status}");
                    if (bo.Result == null) continue;
                    o.WriteLine(Summary("   " + (exact ? "A" : "B"), bo.Result, exact ? bo.ResultExactVertices : null, input, d, 1e-6, out var pairs));
                }
            }
        }
    }
}
