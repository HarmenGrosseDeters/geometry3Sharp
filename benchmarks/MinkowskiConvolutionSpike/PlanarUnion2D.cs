using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace MinkowskiConvolutionSpike
{
    readonly struct Int3 : IEquatable<Int3>, IComparable<Int3>
    {
        public readonly BigInteger X, Y, Z;
        public Int3(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
        public BigInteger this[int i] => i == 0 ? X : (i == 1 ? Y : Z);
        public static Int3 operator +(Int3 a, Int3 b) => new Int3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Int3 operator -(Int3 a, Int3 b) => new Int3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Int3 Cross(Int3 a, Int3 b) => new Int3(
            a.Y * b.Z - a.Z * b.Y,
            a.Z * b.X - a.X * b.Z,
            a.X * b.Y - a.Y * b.X);
        public static BigInteger Dot(Int3 a, Int3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        public bool IsZero => X.IsZero && Y.IsZero && Z.IsZero;
        public bool Equals(Int3 o) => X == o.X && Y == o.Y && Z == o.Z;
        public override bool Equals(object o) => o is Int3 t && Equals(t);
        public override int GetHashCode()
        {
            unchecked {
                int h = X.GetHashCode();
                h = h * 31 + Y.GetHashCode();
                return h * 31 + Z.GetHashCode();
            }
        }
        public int CompareTo(Int3 o)
        {
            int c = X.CompareTo(o.X);
            if (c != 0) return c;
            c = Y.CompareTo(o.Y);
            return c != 0 ? c : Z.CompareTo(o.Z);
        }

        public static Int3 PrimDir(Int3 n)
        {
            BigInteger ax = BigInteger.Abs(n.X);
            BigInteger ay = BigInteger.Abs(n.Y);
            BigInteger az = BigInteger.Abs(n.Z);
            BigInteger g = BigInteger.GreatestCommonDivisor(ax, BigInteger.GreatestCommonDivisor(ay, az));
            if (g.IsZero || g.IsOne) return n;
            return new Int3(n.X / g, n.Y / g, n.Z / g);
        }
    }

    readonly struct PlaneKey : IEquatable<PlaneKey>, IComparable<PlaneKey>
    {
        public readonly Int3 Dir; // primitive outward normal
        public readonly BigInteger D;

        public PlaneKey(Int3 dir, BigInteger d) { Dir = dir; D = d; }

        public static PlaneKey FromNormalAndPoint(Int3 normal, Int3 p)
        {
            Int3 dir = Int3.PrimDir(normal);
            return new PlaneKey(dir, Int3.Dot(dir, p));
        }

        public bool Equals(PlaneKey o) => D == o.D && Dir.Equals(o.Dir);
        public override bool Equals(object o) => o is PlaneKey k && Equals(k);
        public override int GetHashCode()
        {
            unchecked { return Dir.GetHashCode() * 397 ^ D.GetHashCode(); }
        }
        public int CompareTo(PlaneKey o)
        {
            int c = Dir.CompareTo(o.Dir);
            return c != 0 ? c : D.CompareTo(o.D);
        }
    }

    readonly struct Rat : IEquatable<Rat>, IComparable<Rat>
    {
        public static readonly Rat Zero = new Rat(BigInteger.Zero, BigInteger.One);
        public static readonly Rat One = new Rat(BigInteger.One, BigInteger.One);

        public readonly BigInteger Num;
        public readonly BigInteger Den; // always > 0

        Rat(BigInteger num, BigInteger den) { Num = num; Den = den; }

        public static Rat Create(BigInteger n, BigInteger d)
        {
            if (n.IsZero) return Zero;
            if (d.Sign < 0) { n = -n; d = -d; }
            if (d.IsOne) return new Rat(n, d);
            BigInteger g = BigInteger.GreatestCommonDivisor(BigInteger.Abs(n), d);
            return g.IsOne ? new Rat(n, d) : new Rat(n / g, d / g);
        }

        public static Rat FromInt(BigInteger n) => new Rat(n, BigInteger.One);

        public static Rat operator +(Rat a, Rat b)
            => a.Den == b.Den ? Create(a.Num + b.Num, a.Den) : Create(a.Num * b.Den + b.Num * a.Den, a.Den * b.Den);
        public static Rat operator -(Rat a, Rat b)
            => a.Den == b.Den ? Create(a.Num - b.Num, a.Den) : Create(a.Num * b.Den - b.Num * a.Den, a.Den * b.Den);
        public static Rat operator *(Rat a, Rat b) => Create(a.Num * b.Num, a.Den * b.Den);

        public bool Equals(Rat o) => Num == o.Num && Den == o.Den;
        public override bool Equals(object o) => o is Rat r && Equals(r);
        public override int GetHashCode()
        {
            unchecked { return Num.GetHashCode() * 397 ^ Den.GetHashCode(); }
        }
        public int CompareTo(Rat o) => (Num * o.Den).CompareTo(o.Num * Den);
    }

    readonly struct Rat2 : IEquatable<Rat2>, IComparable<Rat2>
    {
        public readonly Rat U, V;
        public Rat2(Rat u, Rat v) { U = u; V = v; }
        public bool Equals(Rat2 o) => U.Equals(o.U) && V.Equals(o.V);
        public override bool Equals(object o) => o is Rat2 p && Equals(p);
        public override int GetHashCode()
        {
            unchecked { return U.GetHashCode() * 397 ^ V.GetHashCode(); }
        }
        public int CompareTo(Rat2 o)
        {
            int c = U.CompareTo(o.U);
            return c != 0 ? c : V.CompareTo(o.V);
        }
    }

    static class PlanarUnion2D
    {
        readonly struct Int2 : IEquatable<Int2>
        {
            public readonly BigInteger U, V;
            public Int2(BigInteger u, BigInteger v) { U = u; V = v; }
            public static Int2 operator -(Int2 a, Int2 b) => new Int2(a.U - b.U, a.V - b.V);
            public bool Equals(Int2 o) => U == o.U && V == o.V;
            public override bool Equals(object o) => o is Int2 p && Equals(p);
            public override int GetHashCode() { unchecked { return U.GetHashCode() * 397 ^ V.GetHashCode(); } }
        }

        readonly struct IntEdgeKey : IEquatable<IntEdgeKey>
        {
            public readonly Int2 A, B;
            public IntEdgeKey(Int2 a, Int2 b) { A = a; B = b; }
            public bool Equals(IntEdgeKey o) => A.Equals(o.A) && B.Equals(o.B);
            public override bool Equals(object o) => o is IntEdgeKey k && Equals(k);
            public override int GetHashCode() { unchecked { return A.GetHashCode() * 397 ^ B.GetHashCode(); } }
        }

        struct Poly2D
        {
            public Int2[] Pts;
            public BigInteger MinU, MaxU, MinV, MaxV;
        }

        struct EdgeItem
        {
            public Int2 P0, P1;
            public Int3 W0, W1;
            public int Owner;
            public BigInteger MinU, MaxU, MinV, MaxV;
        }

        readonly struct OutSeg
        {
            public readonly Rat2 A, B;
            public OutSeg(Rat2 a, Rat2 b) { A = a; B = b; }
        }

        static BigInteger Cross2I(Int2 a, Int2 b) => a.U * b.V - a.V * b.U;
        static BigInteger Dot2I(Int2 a, Int2 b) => a.U * b.U + a.V * b.V;

        static int Cross2RSign(in Rat2 o, in Rat2 a, in Rat2 b)
        {
            // sign((a.U - o.U)*(b.V - o.V) - (a.V - o.V)*(b.U - o.U)) with positive denominators
            BigInteger du1 = a.U.Num * o.U.Den - o.U.Num * a.U.Den;
            BigInteger dv1 = a.V.Num * o.V.Den - o.V.Num * a.V.Den;
            BigInteger du2 = b.U.Num * o.U.Den - o.U.Num * b.U.Den;
            BigInteger dv2 = b.V.Num * o.V.Den - o.V.Num * b.V.Den;
            // Scale by common factor: (du1/(aUD*oUD))*(dv2/(bVD*oVD)) - (dv1/(aVD*oVD))*(du2/(bUD*oUD))
            BigInteger lhs = du1 * dv2 * a.V.Den * b.U.Den;
            BigInteger rhs = dv1 * du2 * a.U.Den * b.V.Den;
            return (lhs - rhs).Sign;
        }

        static int Cross2RVecSign(in Rat2 d1, in Rat2 d2)
        {
            // sign(d1.U*d2.V - d1.V*d2.U) with positive denominators
            BigInteger lhs = d1.U.Num * d2.V.Num * d1.V.Den * d2.U.Den;
            BigInteger rhs = d1.V.Num * d2.U.Num * d1.U.Den * d2.V.Den;
            return (lhs - rhs).Sign;
        }

        static int Dot2RVecSign(in Rat2 d1, in Rat2 d2)
        {
            BigInteger lhs = d1.U.Num * d2.U.Num * d1.V.Den * d2.V.Den;
            BigInteger rhs = d1.V.Num * d2.V.Num * d1.U.Den * d2.U.Den;
            return (lhs + rhs).Sign;
        }

        static Rat2 SubR(in Rat2 a, in Rat2 b) => new Rat2(a.U - b.U, a.V - b.V);

        static BigInteger SignedArea2RNumSign(List<Rat2> loop, out Rat area2)
        {
            Rat sum = Rat.Zero;
            int n = loop.Count;
            for (int i = 0; i < n; ++i) {
                Rat2 a = loop[i];
                Rat2 b = loop[(i + 1) % n];
                sum = sum + (a.U * b.V - a.V * b.U);
            }
            area2 = sum;
            return sum.Num;
        }

        static void GetPlaneAxes(Int3 dir, out int dropAxis, out int axU, out int axV, out bool flipOrient)
        {
            BigInteger ax = BigInteger.Abs(dir.X), ay = BigInteger.Abs(dir.Y), az = BigInteger.Abs(dir.Z);
            if (ax >= ay && ax >= az) { dropAxis = 0; axU = 1; axV = 2; flipOrient = dir.X.Sign < 0; }
            else if (ay >= az) { dropAxis = 1; axU = 2; axV = 0; flipOrient = dir.Y.Sign < 0; }
            else { dropAxis = 2; axU = 0; axV = 1; flipOrient = dir.Z.Sign < 0; }
        }

        static ExactPoint3 Reconstruct3D(PlaneKey plane, int dropAxis, int axU, int axV, in Rat2 p2)
        {
            // dir[axU]*U + dir[axV]*V + dir[dropAxis]*W = D
            // => W = (D*du*dv - dir[axU]*p2.U.Num*dv - dir[axV]*p2.V.Num*du) / (dir[dropAxis]*du*dv)
            BigInteger du = p2.U.Den, dv = p2.V.Den;
            BigInteger den = plane.Dir[dropAxis] * du * dv;
            BigInteger uNum = p2.U.Num * dv * plane.Dir[dropAxis];
            BigInteger vNum = p2.V.Num * du * plane.Dir[dropAxis];
            BigInteger wNum = plane.D * du * dv - plane.Dir[axU] * p2.U.Num * dv - plane.Dir[axV] * p2.V.Num * du;
            if (den.Sign < 0) { uNum = -uNum; vNum = -vNum; wNum = -wNum; den = -den; }

            BigInteger x = 0, y = 0, z = 0;
            if (axU == 0) x = uNum; else if (axU == 1) y = uNum; else z = uNum;
            if (axV == 0) x = vNum; else if (axV == 1) y = vNum; else z = vNum;
            if (dropAxis == 0) x = wNum; else if (dropAxis == 1) y = wNum; else z = wNum;
            return ExactPoint3.Create(x, y, z, den);
        }

        /// <summary>
        /// Computes the exact 2D union of coplanar CCW convex polygons on <paramref name="plane"/> using
        /// exact rational Cyrus-Beck edge clipping, loop stitching, hole bridging, and ear triangulation.
        /// Appends non-overlapping outward-oriented 3D triangles (double rounded once) to <paramref name="outMesh"/>.
        /// </summary>
        public static void EmitUnionTriangles(
            PlaneKey plane,
            List<Int3[]> polys3D,
            int scaleExp,
            DMesh3 outMesh,
            out bool fellBack)
        {
            fellBack = false;
            if (polys3D.Count == 0) return;
            if (polys3D.Count == 1) {
                EmitFan(polys3D[0], scaleExp, outMesh);
                return;
            }

            GetPlaneAxes(plane.Dir, out int dropAxis, out int axU, out int axV, out bool flipOrient);
            bool isAxisAlignedPlane = ((plane.Dir.X.IsZero ? 1 : 0) + (plane.Dir.Y.IsZero ? 1 : 0) + (plane.Dir.Z.IsZero ? 1 : 0)) == 2;

            List<Int3[]> curInput3D = polys3D;
            var outSegs = new List<OutSeg>();
            var polys = new List<Poly2D>(curInput3D.Count);
            var orig3D = new List<Int3[]>(curInput3D.Count);
            var keptInput3D = new List<Int3[]>(curInput3D.Count);
            var dirty = new HashSet<int>();
            var intervals = new List<(Rat t0, Rat t1)>(8);
            var nextIntervals = new List<(Rat t0, Rat t1)>(8);

            const int MaxPeelRounds = 3;
            for (int round = 0; ; ++round) {
                polys.Clear();
                orig3D.Clear();
                keptInput3D.Clear();
                int lastOrigIdx = -1;
                for (int i = 0; i < curInput3D.Count; ++i) {
                    Int3[] src = curInput3D[i];
                    if (src.Length < 3) continue;
                    var pts2 = new Int2[src.Length];
                    var pts3 = new Int3[src.Length];
                    BigInteger minU = 0, maxU = 0, minV = 0, maxV = 0;
                    for (int k = 0; k < src.Length; ++k) {
                        int sk = flipOrient ? (src.Length - 1 - k) : k;
                        Int3 w = src[sk];
                        pts3[k] = w;
                        BigInteger u = w[axU], v = w[axV];
                        pts2[k] = new Int2(u, v);
                        if (k == 0) { minU = maxU = u; minV = maxV = v; }
                        else {
                            if (u < minU) minU = u; if (u > maxU) maxU = u;
                            if (v < minV) minV = v; if (v > maxV) maxV = v;
                        }
                    }
                    // Verify positive 2D signed area.
                    BigInteger a2 = 0;
                    for (int k = 0; k < pts2.Length; ++k)
                        a2 += Cross2I(pts2[k], pts2[(k + 1) % pts2.Length]);
                    if (a2.IsZero) continue;
                    if (a2.Sign < 0) { Array.Reverse(pts2); Array.Reverse(pts3); }
                    polys.Add(new Poly2D { Pts = pts2, MinU = minU, MaxU = maxU, MinV = minV, MaxV = maxV });
                    orig3D.Add(pts3);
                    keptInput3D.Add(src);
                    lastOrigIdx = i;
                }

                if (polys.Count == 0) return;
                if (polys.Count == 1) {
                    EmitFan(curInput3D[lastOrigIdx], scaleExp, outMesh);
                    return;
                }

                // 1. One-for-one cancellation of exact opposite directed edges (eliminates interior triangulation seams immediately),
                //    and deduplication of identical directed edges keeping the lowest polygon index.
                var edgeBalance = new Dictionary<IntEdgeKey, List<EdgeItem>>(polys.Count * 4);
                for (int pi = 0; pi < polys.Count; ++pi) {
                    Int2[] pts = polys[pi].Pts;
                    Int3[] w3 = orig3D[pi];
                    int m = pts.Length;
                    for (int k = 0; k < m; ++k) {
                        int kn = (k + 1) % m;
                        Int2 p0 = pts[k], p1 = pts[kn];
                        if (p0.Equals(p1)) continue;
                        var revKey = new IntEdgeKey(p1, p0);
                        if (edgeBalance.TryGetValue(revKey, out var revList) && revList.Count > 0) {
                            revList.RemoveAt(revList.Count - 1);
                            if (revList.Count == 0) edgeBalance.Remove(revKey);
                            continue;
                        }
                        var fwdKey = new IntEdgeKey(p0, p1);
                        if (!edgeBalance.TryGetValue(fwdKey, out var fwdList)) {
                            fwdList = new List<EdgeItem>(1);
                            edgeBalance[fwdKey] = fwdList;
                        }
                        fwdList.Add(new EdgeItem {
                            P0 = p0, P1 = p1, W0 = w3[k], W1 = w3[kn], Owner = pi,
                            MinU = p0.U < p1.U ? p0.U : p1.U,
                            MaxU = p0.U > p1.U ? p0.U : p1.U,
                            MinV = p0.V < p1.V ? p0.V : p1.V,
                            MaxV = p0.V > p1.V ? p0.V : p1.V
                        });
                    }
                }

                // Keep smallest Owner for any duplicate identical directed edge.
                var edges = new List<EdgeItem>(edgeBalance.Count);
                foreach (var kv in edgeBalance) {
                    var lst = kv.Value;
                    EdgeItem best = lst[0];
                    for (int i = 1; i < lst.Count; ++i)
                        if (lst[i].Owner < best.Owner) best = lst[i];
                    edges.Add(best);
                }
                if (edges.Count == 0) return;

                // 2. Build spatial sort by MinU for fast overlapping-polygon lookup (sweep-and-prune).
                var order = new int[polys.Count];
                for (int i = 0; i < polys.Count; ++i) order[i] = i;
                Array.Sort(order, (a, b) => {
                    int c = polys[a].MinU.CompareTo(polys[b].MinU);
                    return c != 0 ? c : a.CompareTo(b);
                });
                var prefixMaxU = new BigInteger[polys.Count];
                BigInteger runMax = polys[order[0]].MaxU;
                prefixMaxU[0] = runMax;
                for (int i = 1; i < polys.Count; ++i) {
                    BigInteger mu = polys[order[i]].MaxU;
                    if (mu > runMax) runMax = mu;
                    prefixMaxU[i] = runMax;
                }

                // 3. Exact rational Cyrus-Beck clipping of each surviving edge against overlapping blocker polygons.
                //    Only peel e.Owner on non-exact-in-double endpoints so cancelled interior R+s0 triangles are never disturbed.
                outSegs.Clear();
                outSegs.Capacity = Math.Max(outSegs.Capacity, edges.Count);
                dirty.Clear();

                for (int ei = 0; ei < edges.Count; ++ei) {
                    EdgeItem e = edges[ei];
                    Int2 d = e.P1 - e.P0;
                    bool axisAlignedEdge = d.U.IsZero || d.V.IsZero;
                    intervals.Clear();
                    intervals.Add((Rat.Zero, Rat.One));

                    // Binary search upper end where MinU > e.MaxU.
                    int lo = 0, hi = order.Length;
                    while (lo < hi) {
                        int mid = (lo + hi) >> 1;
                        if (polys[order[mid]].MinU <= e.MaxU) lo = mid + 1;
                        else hi = mid;
                    }
                    int scanEnd = lo;

                    for (int oi = scanEnd - 1; oi >= 0; --oi) {
                        if (prefixMaxU[oi] < e.MinU) break;
                        int bi = order[oi];
                        if (bi == e.Owner) continue;
                        Poly2D qb = polys[bi];
                        if (qb.MaxU < e.MinU || qb.MaxV < e.MinV || qb.MinV > e.MaxV) continue;

                        if (ClipEdgeAgainstConvex(e.P0, d, qb.Pts, out Rat tEnter, out Rat tExit, out bool onBoundary, out bool sameDir)) {
                            if (onBoundary && sameDir && bi > e.Owner)
                                continue;
                            nextIntervals.Clear();
                            for (int ii = 0; ii < intervals.Count; ++ii) {
                                var iv = intervals[ii];
                                if (tExit.CompareTo(iv.t0) <= 0 || tEnter.CompareTo(iv.t1) >= 0) {
                                    nextIntervals.Add(iv);
                                } else {
                                    if (iv.t0.CompareTo(tEnter) < 0) nextIntervals.Add((iv.t0, tEnter));
                                    if (tExit.CompareTo(iv.t1) < 0) nextIntervals.Add((tExit, iv.t1));
                                }
                            }
                            var tmp = intervals; intervals = nextIntervals; nextIntervals = tmp;
                            if (intervals.Count == 0) break;
                        }
                    }

                    for (int ii = 0; ii < intervals.Count; ++ii) {
                        var iv = intervals[ii];
                        if (iv.t0.CompareTo(iv.t1) >= 0) continue;
                        Rat2 pA = new Rat2(
                            Rat.FromInt(e.P0.U) + Rat.FromInt(d.U) * iv.t0,
                            Rat.FromInt(e.P0.V) + Rat.FromInt(d.V) * iv.t0);
                        Rat2 pB = new Rat2(
                            Rat.FromInt(e.P0.U) + Rat.FromInt(d.U) * iv.t1,
                            Rat.FromInt(e.P0.V) + Rat.FromInt(d.V) * iv.t1);
                        if (pA.Equals(pB)) continue;

                        bool aExact = iv.t0.Equals(Rat.Zero) || iv.t0.Equals(Rat.One)
                            || (isAxisAlignedPlane && axisAlignedEdge && pA.U.Den.IsOne && pA.V.Den.IsOne);
                        bool bExact = iv.t1.Equals(Rat.Zero) || iv.t1.Equals(Rat.One)
                            || (isAxisAlignedPlane && axisAlignedEdge && pB.U.Den.IsOne && pB.V.Den.IsOne);
                        if (!aExact || !bExact)
                            dirty.Add(e.Owner);
                        outSegs.Add(new OutSeg(pA, pB));
                    }
                }

                if (dirty.Count == 0) break;

                if (round >= MaxPeelRounds) {
                    fellBack = keptInput3D.Count > 16;
                    EmitAllFans(keptInput3D, scaleExp, outMesh);
                    return;
                }

                var nextPolys = new List<Int3[]>(keptInput3D.Count - dirty.Count);
                for (int pi = 0; pi < keptInput3D.Count; ++pi) {
                    if (dirty.Contains(pi)) EmitFan(keptInput3D[pi], scaleExp, outMesh);
                    else nextPolys.Add(keptInput3D[pi]);
                }
                if (nextPolys.Count == 0) return;
                if (nextPolys.Count == 1) {
                    EmitFan(nextPolys[0], scaleExp, outMesh);
                    return;
                }
                curInput3D = nextPolys;
            }

            if (outSegs.Count == 0) return;

            // 4. Stitch surviving segments into simple closed loops (sharpest left turn at pinched vertices).
            var outAdj = new Dictionary<Rat2, List<int>>(outSegs.Count);
            for (int i = 0; i < outSegs.Count; ++i) {
                Rat2 a = outSegs[i].A;
                if (!outAdj.TryGetValue(a, out var lst)) { lst = new List<int>(1); outAdj[a] = lst; }
                lst.Add(i);
            }

            var used = new bool[outSegs.Count];
            var loops = new List<List<Rat2>>();
            for (int si = 0; si < outSegs.Count; ++si) {
                if (used[si]) continue;
                var loop = new List<Rat2>();
                int curSeg = si;
                bool closed = false;
                Rat2 start = outSegs[si].A;
                while (true) {
                    used[curSeg] = true;
                    Rat2 prev = outSegs[curSeg].A;
                    Rat2 cur = outSegs[curSeg].B;
                    loop.Add(prev);
                    if (cur.Equals(start)) { closed = true; break; }
                    if (!outAdj.TryGetValue(cur, out var cands)) break;
                    int nextSeg = -1;
                    Rat2 inDir = SubR(cur, prev);
                    for (int ci = 0; ci < cands.Count; ++ci) {
                        int cand = cands[ci];
                        if (used[cand]) continue;
                        if (nextSeg < 0) { nextSeg = cand; continue; }
                        Rat2 dBest = SubR(outSegs[nextSeg].B, cur);
                        Rat2 dCand = SubR(outSegs[cand].B, cur);
                        if (IsSharperLeftTurn(inDir, dCand, dBest))
                            nextSeg = cand;
                    }
                    if (nextSeg < 0) break;
                    curSeg = nextSeg;
                }
                if (!closed) {
                    fellBack = true;
                    EmitAllFans(keptInput3D, scaleExp, outMesh);
                    return;
                }
                // Drop exact collinear vertices.
                loop = SimplifyCollinear(loop);
                if (loop.Count >= 3)
                    loops.Add(loop);
            }

            if (loops.Count == 0) return;

            // 5. Separate outer CCW loops (area > 0) and CW holes (area < 0).
            var outers = new List<(List<Rat2> pts, Rat area2, List<List<Rat2>> holes)>();
            var holes = new List<List<Rat2>>();
            for (int i = 0; i < loops.Count; ++i) {
                BigInteger s = SignedArea2RNumSign(loops[i], out Rat area2);
                if (s > 0) outers.Add((loops[i], area2, new List<List<Rat2>>()));
                else if (s < 0) holes.Add(loops[i]);
            }

            // Assign each hole to smallest-area outer loop containing its first vertex.
            for (int hi = 0; hi < holes.Count; ++hi) {
                Rat2 sample = holes[hi][0];
                int bestOi = -1;
                for (int oi = 0; oi < outers.Count; ++oi) {
                    if (!PointInLoop2D(sample, outers[oi].pts)) continue;
                    if (bestOi < 0 || outers[oi].area2.CompareTo(outers[bestOi].area2) < 0)
                        bestOi = oi;
                }
                if (bestOi >= 0) outers[bestOi].holes.Add(holes[hi]);
            }

            // 6. Bridge holes and ear-clip each outer loop into non-overlapping triangles.
            var pt3Cache = new Dictionary<Rat2, Vector3d>();
            Vector3d ToWorld(Rat2 p2)
            {
                if (!pt3Cache.TryGetValue(p2, out Vector3d v)) {
                    ExactPoint3 ep = Reconstruct3D(plane, dropAxis, axU, axV, p2);
                    v = new Vector3d(
                        ExactPoint3.ToDouble(ep.X, ep.W, scaleExp),
                        ExactPoint3.ToDouble(ep.Y, ep.W, scaleExp),
                        ExactPoint3.ToDouble(ep.Z, ep.W, scaleExp));
                    pt3Cache[p2] = v;
                }
                return v;
            }

            for (int oi = 0; oi < outers.Count; ++oi) {
                List<Rat2> poly = outers[oi].pts;
                List<List<Rat2>> oHoles = outers[oi].holes;
                if (oHoles.Count > 0) {
                    if (!BridgeHoles(poly, oHoles, out poly)) {
                        fellBack = true;
                        EmitAllFans(keptInput3D, scaleExp, outMesh);
                        return;
                    }
                }
                if (!EarClip(poly, ToWorld, flipOrient, outMesh)) {
                    fellBack = true;
                    EmitAllFans(keptInput3D, scaleExp, outMesh);
                    return;
                }
            }
        }

        static bool ClipEdgeAgainstConvex(
            Int2 p0, Int2 d, Int2[] q,
            out Rat tEnter, out Rat tExit, out bool onBoundary, out bool sameDir)
        {
            tEnter = Rat.Zero;
            tExit = Rat.One;
            onBoundary = false;
            sameDir = false;
            int m = q.Length;
            for (int k = 0; k < m; ++k) {
                Int2 q0 = q[k];
                Int2 ek = q[(k + 1) % m] - q0;
                BigInteger num = Cross2I(ek, p0 - q0);
                BigInteger denom = Cross2I(ek, d);
                if (denom.IsZero) {
                    if (num.Sign < 0) return false;
                    if (num.IsZero) {
                        onBoundary = true;
                        sameDir = Dot2I(d, ek).Sign > 0;
                    }
                } else {
                    Rat t = Rat.Create(-num, denom);
                    if (denom.Sign > 0) {
                        if (t.CompareTo(tEnter) > 0) tEnter = t;
                    } else {
                        if (t.CompareTo(tExit) < 0) tExit = t;
                    }
                    if (tEnter.CompareTo(tExit) >= 0) return false;
                }
            }
            return tEnter.CompareTo(tExit) < 0;
        }

        // Returns true if outgoing direction dA makes a smaller CCW interior turn (sharper left turn)
        // from incoming direction inDir than dB does.
        static bool IsSharperLeftTurn(in Rat2 inDir, in Rat2 dA, in Rat2 dB)
        {
            int cA = Cross2RVecSign(inDir, dA);
            int cB = Cross2RVecSign(inDir, dB);
            int dotA = Dot2RVecSign(inDir, dA);
            int dotB = Dot2RVecSign(inDir, dB);
            // Map angle delta in (-pi, pi] from inDir (0 = straight, + = left turn, - = right turn).
            // Sharpest LEFT turn maximizes angle in (-pi, pi]:
            //   rank 3: c > 0 (left turn, angle in (0, pi)); larger angle -> smaller cos -> larger Cross(dA, dB) < 0
            //   rank 2: c == 0 && dot > 0 (straight)
            //   rank 1: c == 0 && dot < 0 (backtrack)
            //   rank 0: c < 0 (right turn, angle in (-pi, 0)); closer to 0 (larger angle) -> Cross(dA, dB) < 0
            int Rank(int c, int dot) => c > 0 ? 3 : (c == 0 ? (dot > 0 ? 2 : 1) : 0);
            int rA = Rank(cA, dotA), rB = Rank(cB, dotB);
            if (rA != rB) return rA > rB;
            return Cross2RVecSign(dA, dB) < 0;
        }

        static List<Rat2> SimplifyCollinear(List<Rat2> loop)
        {
            var cur = loop;
            bool changed;
            do {
                changed = false;
                if (cur.Count <= 3) break;
                var next = new List<Rat2>(cur.Count);
                int n = cur.Count;
                for (int i = 0; i < n; ++i) {
                    Rat2 p = cur[(i + n - 1) % n];
                    Rat2 c = cur[i];
                    Rat2 nx = cur[(i + 1) % n];
                    if (Cross2RSign(p, c, nx) == 0 && !p.Equals(nx)) {
                        changed = true;
                        continue;
                    }
                    next.Add(c);
                }
                if (next.Count >= 3) cur = next;
                else break;
            } while (changed);
            return cur;
        }

        static bool PointInLoop2D(in Rat2 p, List<Rat2> loop)
        {
            bool inside = false;
            int n = loop.Count;
            for (int i = 0, j = n - 1; i < n; j = i++) {
                Rat2 a = loop[j], b = loop[i];
                bool aAbove = a.V.CompareTo(p.V) > 0;
                bool bAbove = b.V.CompareTo(p.V) > 0;
                if (aAbove == bAbove) continue;
                // Check whether p is strictly left of upward segment (or right of downward segment).
                int orient = Cross2RSign(a, b, p);
                if (bAbove && orient > 0) inside = !inside;
                else if (aAbove && orient < 0) inside = !inside;
            }
            return inside;
        }

        static bool BridgeHoles(List<Rat2> outer, List<List<Rat2>> holes, out List<Rat2> merged)
        {
            merged = new List<Rat2>(outer);
            // Sort holes by rightmost vertex descending.
            var sorted = new List<(List<Rat2> pts, int maxIdx, Rat2 maxPt)>(holes.Count);
            for (int hi = 0; hi < holes.Count; ++hi) {
                var h = holes[hi];
                int mi = 0;
                for (int k = 1; k < h.Count; ++k) {
                    if (h[k].CompareTo(h[mi]) > 0) mi = k;
                }
                sorted.Add((h, mi, h[mi]));
            }
            sorted.Sort((a, b) => b.maxPt.CompareTo(a.maxPt));

            foreach (var (hole, mIdx, mPt) in sorted) {
                int bestBridge = FindBridgeVertex(merged, mPt);
                if (bestBridge < 0) return false;
                // Splice: outer[0..bestBridge] + hole[mIdx..end, 0..mIdx] + outer[bestBridge..end]
                var next = new List<Rat2>(merged.Count + hole.Count + 2);
                for (int i = 0; i <= bestBridge; ++i) next.Add(merged[i]);
                for (int k = 0; k <= hole.Count; ++k) next.Add(hole[(mIdx + k) % hole.Count]);
                for (int i = bestBridge; i < merged.Count; ++i) next.Add(merged[i]);
                merged = next;
            }
            return true;
        }

        static int FindBridgeVertex(List<Rat2> outer, in Rat2 m)
        {
            int n = outer.Count;
            // Shoot +U ray from m to find closest intersection I with outer edges.
            bool found = false;
            Rat bestU = Rat.Zero;
            int hitIdx = -1;
            bool hitIsVertex = false;

            for (int i = 0; i < n; ++i) {
                Rat2 a = outer[i], b = outer[(i + 1) % n];
                if (a.V.Equals(m.V) && a.U.CompareTo(m.U) >= 0) {
                    if (!found || a.U.CompareTo(bestU) < 0) {
                        found = true; bestU = a.U; hitIdx = i; hitIsVertex = true;
                    }
                    continue;
                }
                bool aBelow = a.V.CompareTo(m.V) <= 0;
                bool bBelow = b.V.CompareTo(m.V) <= 0;
                if (aBelow == bBelow) continue;
                // Intersection u = a.U + (b.U - a.U) * (m.V - a.V) / (b.V - a.V)
                Rat num = (b.U - a.U) * (m.V - a.V);
                Rat den = b.V - a.V;
                Rat t = Rat.Create(num.Num * den.Den, num.Den * den.Num);
                Rat iu = a.U + t;
                if (iu.CompareTo(m.U) >= 0 && (!found || iu.CompareTo(bestU) < 0)) {
                    found = true; bestU = iu;
                    hitIdx = a.U.CompareTo(b.U) >= 0 ? i : (i + 1) % n;
                    hitIsVertex = false;
                }
            }
            if (!found) return -1;
            if (hitIsVertex) return hitIdx;

            Rat2 iPt = new Rat2(bestU, m.V);
            Rat2 pPt = outer[hitIdx];
            int bestV = hitIdx;
            Rat bestAbsSlope = Rat.Zero;
            bool haveReflex = false;

            for (int i = 0; i < n; ++i) {
                Rat2 r = outer[i];
                if (r.Equals(pPt) || r.Equals(m)) continue;
                if (r.U.CompareTo(m.U) < 0) continue;
                // Only reflex vertices need checking.
                Rat2 prev = outer[(i + n - 1) % n];
                Rat2 next = outer[(i + 1) % n];
                if (Cross2RSign(prev, r, next) >= 0) continue;
                if (!PointInTriangleOrEdge(r, m, iPt, pPt)) continue;

                Rat du = r.U - m.U;
                Rat dv = Rat.Create(BigInteger.Abs((r.V - m.V).Num), (r.V - m.V).Den);
                // Minimize |dv| / du (avoid division by zero when du == 0).
                if (du.Num.IsZero) continue;
                Rat slope = Rat.Create(dv.Num * du.Den, dv.Den * du.Num);
                if (!haveReflex || slope.CompareTo(bestAbsSlope) < 0 ||
                    (slope.Equals(bestAbsSlope) && r.U.CompareTo(outer[bestV].U) < 0)) {
                    haveReflex = true;
                    bestAbsSlope = slope;
                    bestV = i;
                }
            }
            return bestV;
        }

        static bool PointInTriangleOrEdge(in Rat2 p, in Rat2 a, in Rat2 b, in Rat2 c)
        {
            int s = Cross2RSign(a, b, c);
            if (s == 0) return false;
            return Cross2RSign(a, b, p) * s >= 0 && Cross2RSign(b, c, p) * s >= 0 && Cross2RSign(c, a, p) * s >= 0;
        }

        static bool EarClip(List<Rat2> poly, Func<Rat2, Vector3d> toWorld, bool flipOrient, DMesh3 outMesh)
        {
            var idx = new List<int>(poly.Count);
            for (int i = 0; i < poly.Count; ++i) idx.Add(i);

            int guard = poly.Count * poly.Count + 16;
            while (idx.Count > 3 && guard-- > 0) {
                bool clipped = false;
                int n = idx.Count;
                for (int i = 0; i < n; ++i) {
                    int ia = idx[(i + n - 1) % n];
                    int ib = idx[i];
                    int ic = idx[(i + 1) % n];
                    Rat2 a = poly[ia], b = poly[ib], c = poly[ic];
                    int s = Cross2RSign(a, b, c);
                    if (s == 0) {
                        // Drop zero-area spike vertex safely.
                        idx.RemoveAt(i);
                        clipped = true;
                        break;
                    }
                    if (s < 0) continue;
                    bool empty = true;
                    for (int k = 0; k < n; ++k) {
                        int ik = idx[k];
                        if (ik == ia || ik == ib || ik == ic) continue;
                        Rat2 p = poly[ik];
                        if (p.Equals(a) || p.Equals(b) || p.Equals(c)) continue;
                        if (Cross2RSign(a, b, p) >= 0 && Cross2RSign(b, c, p) >= 0 && Cross2RSign(c, a, p) >= 0) {
                            empty = false;
                            break;
                        }
                    }
                    if (!empty) continue;
                    EmitSoupTri(toWorld(a), toWorld(b), toWorld(c), flipOrient, outMesh);
                    idx.RemoveAt(i);
                    clipped = true;
                    break;
                }
                if (!clipped) return false;
            }
            if (idx.Count == 3) {
                Rat2 a = poly[idx[0]], b = poly[idx[1]], c = poly[idx[2]];
                if (Cross2RSign(a, b, c) != 0)
                    EmitSoupTri(toWorld(a), toWorld(b), toWorld(c), flipOrient, outMesh);
            }
            return true;
        }

        static void EmitFan(Int3[] poly, int scaleExp, DMesh3 outMesh)
        {
            Vector3d v0 = ToVec(poly[0], scaleExp);
            for (int i = 1; i < poly.Length - 1; ++i)
                EmitSoupTri(v0, ToVec(poly[i], scaleExp), ToVec(poly[i + 1], scaleExp), false, outMesh);
        }

        static void EmitAllFans(List<Int3[]> polys, int scaleExp, DMesh3 outMesh)
        {
            for (int i = 0; i < polys.Count; ++i)
                EmitFan(polys[i], scaleExp, outMesh);
        }

        static Vector3d ToVec(in Int3 p, int scaleExp) => new Vector3d(
            ExactPoint3.ToDouble(p.X, BigInteger.One, scaleExp),
            ExactPoint3.ToDouble(p.Y, BigInteger.One, scaleExp),
            ExactPoint3.ToDouble(p.Z, BigInteger.One, scaleExp));

        static void EmitSoupTri(Vector3d a, Vector3d b, Vector3d c, bool flipOrient, DMesh3 outMesh)
        {
            int va = outMesh.AppendVertex(a);
            int vb = outMesh.AppendVertex(flipOrient ? c : b);
            int vc = outMesh.AppendVertex(flipOrient ? b : c);
            outMesh.AppendTriangle(va, vb, vc);
        }
    }
}
