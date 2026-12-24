// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Independent exact-arithmetic judge (oracle) for <see cref="StraightSkeleton2d"/> and
    /// <see cref="PolygonRoofGenerator"/>.
    /// <para>
    /// Shares zero predicate or arithmetic code with <c>StraightSkeleton2dKernel</c>: implements its own
    /// exact binary64-to-BigInteger dyadic rational arithmetic (<see cref="JDyadic"/>, <see cref="JRat"/>),
    /// exact 2D orientation, exact segment intersection, exact winding numbers, exact twice-area sums,
    /// exact squared perpendicular line-distance bounds, independent 3D manifold / self-intersection checks,
    /// and exact bit-for-bit <c>2^k</c> scaling verification.
    /// </para>
    /// </summary>
    public static class StraightSkeletonJudge
    {
        public sealed class Verdict
        {
            public bool Passed { get { return Failures.Count == 0; } }
            public readonly List<string> Failures = new List<string>();
            public readonly List<string> FailedClauses = new List<string>();

            public void Fail(string clause, string message)
            {
                FailedClauses.Add(clause);
                Failures.Add($"[{clause}] {message}");
            }

            public bool HasClause(string clause)
            {
                for (int i = 0; i < FailedClauses.Count; ++i)
                    if (FailedClauses[i] == clause) return true;
                return false;
            }

            public string Summary()
            {
                return Passed ? "PASS" : string.Join(" | ", Failures);
            }
        }

        // =========================================================================
        // Independent exact BigInteger dyadic & rational arithmetic (no g3 exact code)
        // =========================================================================

        readonly struct JDyadic : IComparable<JDyadic>
        {
            public readonly BigInteger M;
            public readonly int E;

            public static readonly JDyadic Zero = new JDyadic(BigInteger.Zero, 0);

            public JDyadic(BigInteger m, int e)
            {
                if (m.IsZero) { M = BigInteger.Zero; E = 0; }
                else { M = m; E = e; }
            }

            public static JDyadic FromDouble(double x)
            {
                if (x == 0.0) return Zero;
                long bits = BitConverter.DoubleToInt64Bits(x);
                bool neg = bits < 0;
                int exp = (int)((bits >> 52) & 0x7FFL);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                long sig;
                int e;
                if (exp == 0) {
                    sig = frac;
                    e = -1074;
                } else {
                    sig = (1L << 52) | frac;
                    e = exp - 1075;
                }
                return new JDyadic(neg ? new BigInteger(-sig) : new BigInteger(sig), e);
            }

            public int Sign { get { return M.Sign; } }
            public bool IsZero { get { return M.IsZero; } }

            public static JDyadic operator -(JDyadic a) { return new JDyadic(-a.M, a.E); }

            public static JDyadic operator +(JDyadic a, JDyadic b)
            {
                if (a.IsZero) return b;
                if (b.IsZero) return a;
                if (a.E == b.E) return new JDyadic(a.M + b.M, a.E);
                if (a.E < b.E) return new JDyadic(a.M + (b.M << (b.E - a.E)), a.E);
                return new JDyadic((a.M << (a.E - b.E)) + b.M, b.E);
            }

            public static JDyadic operator -(JDyadic a, JDyadic b) { return a + (-b); }

            public static JDyadic operator *(JDyadic a, JDyadic b)
            {
                if (a.IsZero || b.IsZero) return Zero;
                return new JDyadic(a.M * b.M, a.E + b.E);
            }

            public int CompareTo(JDyadic other) { return (this - other).Sign; }
        }

        readonly struct JRat
        {
            public readonly BigInteger Num;
            public readonly BigInteger Den; // > 0

            public JRat(BigInteger num, BigInteger den)
            {
                if (den.Sign < 0) { num = -num; den = -den; }
                Num = num;
                Den = den;
            }

            public static JRat FromDyadic(JDyadic d)
            {
                if (d.IsZero) return new JRat(BigInteger.Zero, BigInteger.One);
                if (d.E >= 0) return new JRat(d.M << d.E, BigInteger.One);
                return new JRat(d.M, BigInteger.One << (-d.E));
            }
        }

        static int JudgeOrient2d(Vector2d a, Vector2d b, Vector2d c)
        {
            JDyadic ux = JDyadic.FromDouble(b.x) - JDyadic.FromDouble(a.x);
            JDyadic uy = JDyadic.FromDouble(b.y) - JDyadic.FromDouble(a.y);
            JDyadic vx = JDyadic.FromDouble(c.x) - JDyadic.FromDouble(a.x);
            JDyadic vy = JDyadic.FromDouble(c.y) - JDyadic.FromDouble(a.y);
            return (ux * vy - uy * vx).Sign;
        }

        static int JudgeOrient2dRat(Vector2d a, Vector2d b, JRat px, JRat py)
        {
            // Sign of (b - a) x (p - a)
            JRat ax = JRat.FromDyadic(JDyadic.FromDouble(a.x));
            JRat ay = JRat.FromDyadic(JDyadic.FromDouble(a.y));
            JDyadic dx = JDyadic.FromDouble(b.x) - JDyadic.FromDouble(a.x);
            JDyadic dy = JDyadic.FromDouble(b.y) - JDyadic.FromDouble(a.y);
            JRat rdx = JRat.FromDyadic(dx);
            JRat rdy = JRat.FromDyadic(dy);

            // (px - ax) = (px.Num * ax.Den - ax.Num * px.Den) / (px.Den * ax.Den)
            BigInteger vxNum = px.Num * ax.Den - ax.Num * px.Den;
            BigInteger vxDen = px.Den * ax.Den;
            BigInteger vyNum = py.Num * ay.Den - ay.Num * py.Den;
            BigInteger vyDen = py.Den * ay.Den;

            // rdx * vy - rdy * vx -> compare (rdx.Num * vyNum) * (rdy.Den * vxDen) vs (rdy.Num * vxNum) * (rdx.Den * vyDen)
            BigInteger lhs = rdx.Num * vyNum * rdy.Den * vxDen;
            BigInteger rhs = rdy.Num * vxNum * rdx.Den * vyDen;
            return lhs.CompareTo(rhs);
        }

        static int JudgeCompareY(Vector2d a, JRat py)
        {
            JRat ay = JRat.FromDyadic(JDyadic.FromDouble(a.y));
            return (ay.Num * py.Den).CompareTo(py.Num * ay.Den);
        }

        static int JudgeWindingRat(IReadOnlyList<Vector2d> ring, JRat px, JRat py)
        {
            int w = 0;
            int n = ring.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d a = ring[i];
                Vector2d b = ring[(i + 1) % n];
                int ya = JudgeCompareY(a, py);
                int yb = JudgeCompareY(b, py);
                if (ya <= 0) {
                    if (yb > 0 && JudgeOrient2dRat(a, b, px, py) > 0) w++;
                } else {
                    if (yb <= 0 && JudgeOrient2dRat(a, b, px, py) < 0) w--;
                }
            }
            return w;
        }

        static JDyadic JudgeTwiceArea(IReadOnlyList<Vector2d> pts)
        {
            JDyadic sum = JDyadic.Zero;
            int n = pts.Count;
            for (int i = 0; i < n; ++i) {
                Vector2d a = pts[i], b = pts[(i + 1) % n];
                sum = sum + (JDyadic.FromDouble(a.x) * JDyadic.FromDouble(b.y) - JDyadic.FromDouble(a.y) * JDyadic.FromDouble(b.x));
            }
            return sum;
        }

        static bool JudgeSegmentsImproperOrProperCross(Vector2d a, Vector2d b, Vector2d c, Vector2d d, bool shareEndpoint)
        {
            int o1 = JudgeOrient2d(a, b, c);
            int o2 = JudgeOrient2d(a, b, d);
            int o3 = JudgeOrient2d(c, d, a);
            int o4 = JudgeOrient2d(c, d, b);

            if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) &&
                ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
                return true;

            if (shareEndpoint) {
                // Allowed only if they meet at a shared endpoint without overlapping collinearly
                if (o1 == 0 && o2 == 0) {
                    // Reject zero-width reversed fin (a->b) + (b->a) or identical duplicate edge
                    if ((a.x == d.x && a.y == d.y && b.x == c.x && b.y == c.y) ||
                        (a.x == c.x && a.y == c.y && b.x == d.x && b.y == d.y))
                        return true;
                    // Check open interior overlap
                    if (PointStrictlyOnSeg(a, b, c) || PointStrictlyOnSeg(a, b, d) ||
                        PointStrictlyOnSeg(c, d, a) || PointStrictlyOnSeg(c, d, b))
                        return true;
                }
                return false;
            }

            if (o1 == 0 && PointOnClosedSeg(a, b, c)) return true;
            if (o2 == 0 && PointOnClosedSeg(a, b, d)) return true;
            if (o3 == 0 && PointOnClosedSeg(c, d, a)) return true;
            if (o4 == 0 && PointOnClosedSeg(c, d, b)) return true;
            return false;
        }

        static bool PointOnClosedSeg(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x) &&
                   p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static bool PointStrictlyOnSeg(Vector2d a, Vector2d b, Vector2d p)
        {
            if ((p.x == a.x && p.y == a.y) || (p.x == b.x && p.y == b.y)) return false;
            return PointOnClosedSeg(a, b, p);
        }

        internal static double DoubleUlp(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0.0) return double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int exp = (int)((bits >> 52) & 0x7FFL);
            if (exp <= 1) return double.Epsilon;
            if (exp <= 52) return BitConverter.Int64BitsToDouble(1L << (exp - 1));
            return BitConverter.Int64BitsToDouble(((long)(exp - 52)) << 52);
        }

        // =========================================================================
        // Oriented input extraction (independent of solver)
        // =========================================================================

        sealed class JudgeInputEdge
        {
            public int RingIndex;
            public int OrigEdgeIndex;
            public Vector2d U;
            public Vector2d V;
        }

        static List<Vector2d[]> ExtractOrientedInputRings(GeneralPolygon2d poly, out List<JudgeInputEdge> orientedEdges, out JDyadic exactTwiceArea)
        {
            var rings = new List<Vector2d[]>();
            orientedEdges = new List<JudgeInputEdge>();
            exactTwiceArea = JDyadic.Zero;

            AddOrientedRing(-1, poly.Outer, wantCCW: true, rings, orientedEdges, ref exactTwiceArea);
            if (poly.Holes != null) {
                for (int h = 0; h < poly.Holes.Count; ++h)
                    AddOrientedRing(h, poly.Holes[h], wantCCW: false, rings, orientedEdges, ref exactTwiceArea);
            }
            return rings;
        }

        static void AddOrientedRing(
            int ringIdx, Polygon2d poly, bool wantCCW,
            List<Vector2d[]> rings, List<JudgeInputEdge> edges, ref JDyadic totalTwiceArea)
        {
            int m = poly.VertexCount;
            var pts = new Vector2d[m];
            for (int i = 0; i < m; ++i) pts[i] = poly[i];
            JDyadic a2 = JudgeTwiceArea(pts);
            bool isCCW = a2.Sign > 0;

            if (isCCW == wantCCW) {
                rings.Add(pts);
                totalTwiceArea = totalTwiceArea + a2;
                for (int i = 0; i < m; ++i) {
                    edges.Add(new JudgeInputEdge {
                        RingIndex = ringIdx,
                        OrigEdgeIndex = i,
                        U = pts[i],
                        V = pts[(i + 1) % m]
                    });
                }
            } else {
                var rev = new Vector2d[m];
                for (int j = 0; j < m; ++j) rev[j] = pts[m - 1 - j];
                rings.Add(rev);
                totalTwiceArea = totalTwiceArea - a2;
                for (int j = 0; j < m; ++j) {
                    int origEdge = (m - 2 - j + m) % m;
                    edges.Add(new JudgeInputEdge {
                        RingIndex = ringIdx,
                        OrigEdgeIndex = origEdge,
                        U = rev[j],
                        V = rev[(j + 1) % m]
                    });
                }
            }
        }

        // =========================================================================
        // Public Judge Entry Points
        // =========================================================================

        /// <summary>
        /// Judges a <see cref="StraightSkeleton2dResult"/> independently on clauses:
        /// J1 (face-to-edge bijection), J2 (exact single cover of input polygon), J3 (height = distance to edge line).
        /// </summary>
        public static Verdict JudgeSkeleton(
            GeneralPolygon2d polygon,
            StraightSkeleton2dResult skel,
            double expectedMaxTime = double.PositiveInfinity)
        {
            var v = new Verdict();
            if (skel == null || !skel.Ok) {
                v.Fail("Status", $"Skeleton did not succeed ({skel?.Status}: {skel?.FailureReason}).");
                return v;
            }

            List<Vector2d[]> inputRings = ExtractOrientedInputRings(polygon, out List<JudgeInputEdge> inputEdges, out JDyadic inputTwiceArea);
            int nEdges = inputEdges.Count;

            // Map (ringIndex, origEdgeIndex) -> JudgeInputEdge
            var edgeLookup = new Dictionary<long, JudgeInputEdge>(nEdges);
            for (int i = 0; i < nEdges; ++i)
                edgeLookup[RingEdgeKey(inputEdges[i].RingIndex, inputEdges[i].OrigEdgeIndex)] = inputEdges[i];

            // --- J1: Face-to-edge bijection ---
            if (skel.Faces == null || skel.Faces.Count != nEdges) {
                v.Fail("J1_Bijection", $"Face count {skel.Faces?.Count ?? 0} != input edge count {nEdges}.");
                return v;
            }

            var seenEdgeKeys = new HashSet<long>();
            var faceInputEdge = new JudgeInputEdge[nEdges];
            for (int f = 0; f < skel.Faces.Count; ++f) {
                StraightSkeleton2dFace face = skel.Faces[f];
                long key = RingEdgeKey(face.RingIndex, face.EdgeIndex);
                if (!edgeLookup.TryGetValue(key, out JudgeInputEdge ie)) {
                    v.Fail("J1_Bijection", $"Face {f} references unknown input edge (ring={face.RingIndex}, edge={face.EdgeIndex}).");
                    continue;
                }
                if (!seenEdgeKeys.Add(key)) {
                    v.Fail("J1_Bijection", $"Input edge (ring={face.RingIndex}, edge={face.EdgeIndex}) is claimed by more than one face.");
                    continue;
                }
                faceInputEdge[f] = ie;

                int[] bn = face.BoundaryNodes;
                if (bn == null || bn.Length < 3) {
                    v.Fail("J1_Bijection", $"Face {f} has fewer than 3 boundary nodes.");
                    continue;
                }
                for (int k = 0; k < bn.Length; ++k) {
                    if (bn[k] < 0 || bn[k] >= skel.Nodes.Count) {
                        v.Fail("J1_Bijection", $"Face {f} references out-of-range node {bn[k]}.");
                        return v;
                    }
                }
                // Face's base edge must match the oriented input edge endpoints exactly
                Vector2d b0 = skel.Nodes[bn[0]].Position;
                Vector2d b1 = skel.Nodes[bn[1]].Position;
                if (b0.x != ie.U.x || b0.y != ie.U.y || b1.x != ie.V.x || b1.y != ie.V.y) {
                    v.Fail("J1_Bijection", $"Face {f} base edge ({b0} -> {b1}) does not match input edge (ring={face.RingIndex}, edge={face.EdgeIndex}: {ie.U} -> {ie.V}).");
                }
            }
            if (seenEdgeKeys.Count != nEdges)
                v.Fail("J1_Bijection", $"Only {seenEdgeKeys.Count} of {nEdges} input edges are represented.");

            // --- J2: Exact single cover of the input polygon ---
            CheckSkeletonSingleCover(v, inputRings, inputEdges, inputTwiceArea, skel);

            // --- J3: Height equals perpendicular distance to edge's supporting line ---
            CheckSkeletonHeights(v, skel, faceInputEdge, expectedMaxTime);

            // --- J6: Borders between coplanar same-direction faces are perpendicular and start at pocket closure ---
            CheckCollinearCoplanarBorders(v, skel, faceInputEdge);

            return v;
        }

        /// <summary>
        /// Judges a <see cref="PolygonRoofResult"/> (and its underlying skeleton) independently on ALL clauses:
        /// J1 (face bijection &amp; triangle groups), J2 (exact single cover), J3 (roof height = slope * line distance),
        /// J4 (closed, 2-manifold, finite, positive volume, self-intersection-free <see cref="DMesh3"/>).
        /// </summary>
        public static Verdict JudgeRoof(
            GeneralPolygon2d polygon,
            PolygonRoofResult roof,
            PolygonRoofMode mode,
            double bevelWidth = 0.0,
            double slope = 1.0)
        {
            double expectedMaxT = mode == PolygonRoofMode.Bevel ? bevelWidth : double.PositiveInfinity;
            var v = new Verdict();
            if (roof == null || !roof.Ok || roof.Mesh == null) {
                v.Fail("Status", $"Roof did not succeed ({roof?.Status}: {roof?.FailureReason}).");
                return v;
            }

            // Run full skeleton judgment first
            Verdict sv = JudgeSkeleton(polygon, roof.Skeleton, expectedMaxT);
            for (int i = 0; i < sv.Failures.Count; ++i)
                v.Fail(sv.FailedClauses[i], sv.Failures[i].Substring(sv.FailedClauses[i].Length + 3));

            List<Vector2d[]> inputRings = ExtractOrientedInputRings(polygon, out List<JudgeInputEdge> inputEdges, out JDyadic inputTwiceArea);
            CheckRoofMesh(v, roof, inputRings, inputEdges, inputTwiceArea, mode, bevelWidth, slope);
            return v;
        }

        /// <summary>
        /// Clause J5: runs both <see cref="StraightSkeleton2d"/> and <see cref="PolygonRoofGenerator"/> on
        /// <c>2^-10</c> and <c>2^+10</c> scaled copies of <paramref name="polygon"/> and asserts bit-identical
        /// topology, work counts, scaled node positions/times, and scaled <see cref="DMesh3"/> geometry.
        /// </summary>
        public static Verdict JudgeScalePow2BitIdentical(
            GeneralPolygon2d polygon,
            PolygonRoofMode mode,
            double bevelWidth = 0.0,
            double slope = 1.0,
            int[] exponents = null)
        {
            var v = new Verdict();
            exponents = exponents ?? new[] { -10, 10 };

            PolygonRoofResult baseRoof = RunRoof(polygon, mode, bevelWidth, slope);
            if (!baseRoof.Ok) {
                v.Fail("J5_Pow2", $"Base run failed ({baseRoof.Status}: {baseRoof.FailureReason}).");
                return v;
            }

            for (int ei = 0; ei < exponents.Length; ++ei) {
                int k = exponents[ei];
                GeneralPolygon2d scaledPoly = ScalePolygonPow2(polygon, k);
                double scaledBevel = mode == PolygonRoofMode.Bevel ? ExactPoint3.ScaleB(bevelWidth, k) : 0.0;
                PolygonRoofResult scaledRoof = RunRoof(scaledPoly, mode, scaledBevel, slope);
                CompareRoofBitIdentical(v, baseRoof, scaledRoof, k);
            }

            return v;
        }

        /// <summary>
        /// Direct bit-identity comparison between a base roof and a <c>2^k</c>-scaled roof (also used by planted-error tests).
        /// </summary>
        public static void CompareRoofBitIdentical(Verdict v, PolygonRoofResult baseRoof, PolygonRoofResult scaledRoof, int k)
        {
            if (scaledRoof == null || scaledRoof.Status != baseRoof.Status) {
                v.Fail("J5_Pow2", $"Status mismatch at 2^{k}: {baseRoof.Status} vs {scaledRoof?.Status}.");
                return;
            }
            if (!baseRoof.Ok) return;

            StraightSkeleton2dResult bs = baseRoof.Skeleton;
            StraightSkeleton2dResult ss = scaledRoof.Skeleton;
            if (bs.Nodes.Count != ss.Nodes.Count || bs.Arcs.Count != ss.Arcs.Count ||
                bs.Faces.Count != ss.Faces.Count || bs.WorkSteps != ss.WorkSteps) {
                v.Fail("J5_Pow2", $"Skeleton counts differ at 2^{k} (nodes {bs.Nodes.Count}/{ss.Nodes.Count}, arcs {bs.Arcs.Count}/{ss.Arcs.Count}, work {bs.WorkSteps}/{ss.WorkSteps}).");
                return;
            }

            for (int i = 0; i < bs.Nodes.Count; ++i) {
                StraightSkeleton2dNode bn = bs.Nodes[i], sn = ss.Nodes[i];
                double ux = ExactPoint3.ScaleB(sn.Position.x, -k);
                double uy = ExactPoint3.ScaleB(sn.Position.y, -k);
                double ut = ExactPoint3.ScaleB(sn.Time, -k);
                if (!BitsEqual(bn.Position.x, ux) || !BitsEqual(bn.Position.y, uy) || !BitsEqual(bn.Time, ut)) {
                    v.Fail("J5_Pow2", $"Node {i} not bit-identical at 2^{k}: ({bn.Position.x}, {bn.Position.y}, {bn.Time}) vs unscaled ({ux}, {uy}, {ut}).");
                    return;
                }
            }

            for (int i = 0; i < bs.Faces.Count; ++i) {
                int[] bf = bs.Faces[i].BoundaryNodes, sf = ss.Faces[i].BoundaryNodes;
                if (bf.Length != sf.Length) {
                    v.Fail("J5_Pow2", $"Face {i} vertex count differs at 2^{k}.");
                    return;
                }
                for (int j = 0; j < bf.Length; ++j) {
                    if (bf[j] != sf[j]) {
                        v.Fail("J5_Pow2", $"Face {i} boundary differs at 2^{k}.");
                        return;
                    }
                }
            }

            DMesh3 bm = baseRoof.Mesh, sm = scaledRoof.Mesh;
            if (bm.VertexCount != sm.VertexCount || bm.TriangleCount != sm.TriangleCount ||
                bm.MaxVertexID != sm.MaxVertexID || bm.MaxTriangleID != sm.MaxTriangleID) {
                v.Fail("J5_Pow2", $"DMesh3 counts differ at 2^{k}.");
                return;
            }
            for (int vid = 0; vid < bm.MaxVertexID; ++vid) {
                if (bm.IsVertex(vid) != sm.IsVertex(vid)) {
                    v.Fail("J5_Pow2", $"Vertex presence differs at id {vid} for 2^{k}.");
                    return;
                }
                if (!bm.IsVertex(vid)) continue;
                Vector3d bv = bm.GetVertex(vid), sv = sm.GetVertex(vid);
                if (!BitsEqual(bv.x, ExactPoint3.ScaleB(sv.x, -k)) ||
                    !BitsEqual(bv.y, ExactPoint3.ScaleB(sv.y, -k)) ||
                    !BitsEqual(bv.z, ExactPoint3.ScaleB(sv.z, -k))) {
                    v.Fail("J5_Pow2", $"Mesh vertex {vid} not bit-identical at 2^{k}.");
                    return;
                }
            }
            for (int tid = 0; tid < bm.MaxTriangleID; ++tid) {
                if (bm.IsTriangle(tid) != sm.IsTriangle(tid)) {
                    v.Fail("J5_Pow2", $"Triangle presence differs at id {tid} for 2^{k}.");
                    return;
                }
                if (!bm.IsTriangle(tid)) continue;
                if (bm.GetTriangle(tid) != sm.GetTriangle(tid) || bm.GetTriangleGroup(tid) != sm.GetTriangleGroup(tid)) {
                    v.Fail("J5_Pow2", $"Triangle {tid} or its group differs at 2^{k}.");
                    return;
                }
            }
        }

        // =========================================================================
        // Detailed Clause Implementations
        // =========================================================================

        static void CheckSkeletonSingleCover(
            Verdict v,
            List<Vector2d[]> inputRings,
            List<JudgeInputEdge> inputEdges,
            JDyadic inputTwiceArea,
            StraightSkeleton2dResult skel)
        {
            var facePolys = new List<Vector2d[]>(skel.Faces.Count);
            JDyadic totalCoverTwiceArea = JDyadic.Zero;

            // Track directed coordinate-keyed half-edges across all faces + truncation loops
            var edgeCounts = new Dictionary<EdgePtKey, int>();
            var allSegs = new List<(Vector2d A, Vector2d B, int OwnerId)>();

            for (int f = 0; f < skel.Faces.Count; ++f) {
                int[] bn = skel.Faces[f].BoundaryNodes;
                if (bn == null || bn.Length < 3) continue;
                var pts = new Vector2d[bn.Length];
                var seenFaceNodes = new HashSet<int>();
                for (int k = 0; k < bn.Length; ++k) {
                    if (!seenFaceNodes.Add(bn[k])) {
                        v.Fail("J2_SingleCover", $"Face {f} visits node {bn[k]} more than once.");
                        return;
                    }
                    Vector2d p = skel.Nodes[bn[k]].Position;
                    if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y)) {
                        v.Fail("J2_SingleCover", $"Face {f} has non-finite vertex.");
                        return;
                    }
                    pts[k] = p;
                }
                facePolys.Add(pts);

                JDyadic a2 = JudgeTwiceArea(pts);
                if (a2.Sign <= 0) {
                    v.Fail("J2_SingleCover", $"Face {f} has non-positive 2D area (sign={a2.Sign}).");
                }
                totalCoverTwiceArea = totalCoverTwiceArea + a2;

                for (int k = 0; k < pts.Length; ++k) {
                    Vector2d a = pts[k], b = pts[(k + 1) % pts.Length];
                    if (a.x == b.x && a.y == b.y) {
                        v.Fail("J2_SingleCover", $"Face {f} has zero-length boundary edge at index {k}.");
                        continue;
                    }
                    AddDirectedPtEdge(edgeCounts, a, b);
                    allSegs.Add((a, b, f));
                }
            }

            // Include truncation loops (flat top) in the single-cover sum & half-edge balance
            if (skel.TruncationLoops != null) {
                for (int li = 0; li < skel.TruncationLoops.Count; ++li) {
                    int[] loop = skel.TruncationLoops[li];
                    if (loop == null || loop.Length < 3) {
                        v.Fail("J2_SingleCover", $"Truncation loop {li} has fewer than 3 vertices.");
                        continue;
                    }
                    var pts = new Vector2d[loop.Length];
                    for (int k = 0; k < loop.Length; ++k)
                        pts[k] = skel.Nodes[loop[k]].Position;

                    JDyadic a2 = JudgeTwiceArea(pts);
                    if (a2.Sign == 0)
                        v.Fail("J2_SingleCover", $"Truncation loop {li} has zero area.");
                    totalCoverTwiceArea = totalCoverTwiceArea + a2;

                    for (int k = 0; k < pts.Length; ++k) {
                        Vector2d a = pts[k], b = pts[(k + 1) % pts.Length];
                        AddDirectedPtEdge(edgeCounts, a, b);
                    }
                }
            }

            // 1. Exact area equality: sum(faces) + flatTop == input polygon (EXACT zero residual!)
            if ((totalCoverTwiceArea - inputTwiceArea).Sign != 0) {
                v.Fail("J2_SingleCover", "Exact sum of face (+ flat-top) twice-areas does not equal input polygon twice-area.");
            }

            // 2. Exact directed half-edge cancellation: net boundary MUST equal oriented input boundary edges
            var expectedInputMap = new Dictionary<EdgePtKey, int>(inputEdges.Count);
            for (int i = 0; i < inputEdges.Count; ++i)
                AddDirectedPtEdge(expectedInputMap, inputEdges[i].U, inputEdges[i].V);

            int matchedBoundary = 0;
            foreach (KeyValuePair<EdgePtKey, int> kv in edgeCounts) {
                EdgePtKey rev = kv.Key.Reversed();
                edgeCounts.TryGetValue(rev, out int revCount);
                int net = kv.Value - revCount;
                if (net < 0) continue;
                if (net == 0) {
                    if (kv.Value > 1)
                        v.Fail("J2_SingleCover", "Duplicate same-direction interior half-edge detected (face overlap/double-cover).");
                    continue;
                }
                if (net > 1) {
                    v.Fail("J2_SingleCover", $"Uncancelled half-edge with multiplicity {net} > 1.");
                    continue;
                }
                if (!expectedInputMap.ContainsKey(kv.Key)) {
                    v.Fail("J2_SingleCover", "Uncancelled non-boundary half-edge (gap or overhang in face cover).");
                } else {
                    matchedBoundary++;
                }
            }
            if (matchedBoundary != expectedInputMap.Count) {
                v.Fail("J2_SingleCover", $"Net boundary matched {matchedBoundary} of {expectedInputMap.Count} input edges.");
            }

            // 3. Pairwise 2D edge-crossing check across all face edges (sweep-line on X for speed)
            CheckNo2DSegmentCrossings(v, allSegs);

            // 4. Exact rational interior witness for every face: must be strictly inside input polygon and outside every other face
            for (int f = 0; f < facePolys.Count; ++f) {
                if (!TryFindExactFaceInteriorWitness(facePolys[f], out JRat wx, out JRat wy)) {
                    v.Fail("J2_SingleCover", $"Could not find a strictly positive interior witness for face {f}.");
                    continue;
                }
                // Check inside outer ring and outside every hole
                if (JudgeWindingRat(inputRings[0], wx, wy) != 1) {
                    v.Fail("J2_SingleCover", $"Interior witness of face {f} lies outside the input outer ring.");
                }
                for (int h = 1; h < inputRings.Count; ++h) {
                    if (JudgeWindingRat(inputRings[h], wx, wy) != 0) {
                        v.Fail("J2_SingleCover", $"Interior witness of face {f} lies inside hole {h - 1}.");
                    }
                }
                // Check outside every other face (with bounding-box prefilter for O(1) rejection)
                for (int g = 0; g < facePolys.Count; ++g) {
                    if (g == f) continue;
                    if (!RatInPolyBox(wx, wy, facePolys[g])) continue;
                    if (JudgeWindingRat(facePolys[g], wx, wy) != 0) {
                        v.Fail("J2_SingleCover", $"Interior witness of face {f} lies inside face {g} (overlapping faces).");
                        break;
                    }
                }
            }
        }

        static void CheckNo2DSegmentCrossings(Verdict v, List<(Vector2d A, Vector2d B, int OwnerId)> segs)
        {
            if (segs.Count == 0) return;
            var items = new (double MinX, double MaxX, double MinY, double MaxY, Vector2d A, Vector2d B, int Owner)[segs.Count];
            for (int i = 0; i < segs.Count; ++i) {
                Vector2d a = segs[i].A, b = segs[i].B;
                items[i] = (
                    a.x < b.x ? a.x : b.x, a.x > b.x ? a.x : b.x,
                    a.y < b.y ? a.y : b.y, a.y > b.y ? a.y : b.y,
                    a, b, segs[i].OwnerId);
            }
            Array.Sort(items, (x, y) => x.MinX.CompareTo(y.MinX));

            for (int i = 0; i < items.Length; ++i) {
                var si = items[i];
                for (int j = i + 1; j < items.Length; ++j) {
                    var sj = items[j];
                    if (sj.MinX > si.MaxX) break;
                    if (sj.MinY > si.MaxY || si.MinY > sj.MaxY) continue;

                    // Identical reversed twin edge shared by two adjacent faces is valid
                    if (si.Owner != sj.Owner &&
                        si.A.x == sj.B.x && si.A.y == sj.B.y && si.B.x == sj.A.x && si.B.y == sj.A.y)
                        continue;

                    // Identical same-direction edge is an overlap (already caught by edge count, also flag here)
                    if (si.A.x == sj.A.x && si.A.y == sj.A.y && si.B.x == sj.B.x && si.B.y == sj.B.y) {
                        v.Fail("J2_SingleCover", $"Faces {si.Owner} and {sj.Owner} share an identical same-direction edge.");
                        return;
                    }

                    bool shareEnd = (si.A.x == sj.A.x && si.A.y == sj.A.y) ||
                                    (si.A.x == sj.B.x && si.A.y == sj.B.y) ||
                                    (si.B.x == sj.A.x && si.B.y == sj.A.y) ||
                                    (si.B.x == sj.B.x && si.B.y == sj.B.y);
                    if (JudgeSegmentsImproperOrProperCross(si.A, si.B, sj.A, sj.B, shareEnd)) {
                        v.Fail("J2_SingleCover", $"Crossing or T-junction between face {si.Owner} and face {sj.Owner} edges.");
                        return;
                    }
                }
            }
        }

        static bool TryFindExactFaceInteriorWitness(Vector2d[] poly, out JRat wx, out JRat wy)
        {
            wx = default(JRat);
            wy = default(JRat);
            int n = poly.Length;
            for (int i = 0; i < n; ++i) {
                Vector2d a = poly[(i - 1 + n) % n];
                Vector2d b = poly[i];
                Vector2d c = poly[(i + 1) % n];
                if (JudgeOrient2d(a, b, c) <= 0) continue;

                // Ensure no other vertex of poly lies inside or on triangle (a, b, c)
                bool blocked = false;
                for (int j = 0; j < n; ++j) {
                    if (j == i || j == (i - 1 + n) % n || j == (i + 1) % n) continue;
                    Vector2d p = poly[j];
                    if (JudgeOrient2d(a, b, p) >= 0 && JudgeOrient2d(b, c, p) >= 0 && JudgeOrient2d(c, a, p) >= 0) {
                        blocked = true;
                        break;
                    }
                }
                if (blocked) continue;

                // Exact rational centroid (a + b + c) / 3 is strictly inside the empty ear!
                JDyadic sx = JDyadic.FromDouble(a.x) + JDyadic.FromDouble(b.x) + JDyadic.FromDouble(c.x);
                JDyadic sy = JDyadic.FromDouble(a.y) + JDyadic.FromDouble(b.y) + JDyadic.FromDouble(c.y);
                JRat rx = JRat.FromDyadic(sx);
                JRat ry = JRat.FromDyadic(sy);
                wx = new JRat(rx.Num, rx.Den * 3);
                wy = new JRat(ry.Num, ry.Den * 3);
                return true;
            }
            return false;
        }

        static bool RatInPolyBox(JRat px, JRat py, Vector2d[] poly)
        {
            double minX = poly[0].x, maxX = poly[0].x, minY = poly[0].y, maxY = poly[0].y;
            for (int i = 1; i < poly.Length; ++i) {
                if (poly[i].x < minX) minX = poly[i].x;
                if (poly[i].x > maxX) maxX = poly[i].x;
                if (poly[i].y < minY) minY = poly[i].y;
                if (poly[i].y > maxY) maxY = poly[i].y;
            }
            JRat rMinX = JRat.FromDyadic(JDyadic.FromDouble(minX));
            JRat rMaxX = JRat.FromDyadic(JDyadic.FromDouble(maxX));
            JRat rMinY = JRat.FromDyadic(JDyadic.FromDouble(minY));
            JRat rMaxY = JRat.FromDyadic(JDyadic.FromDouble(maxY));
            return px.Num * rMinX.Den >= rMinX.Num * px.Den &&
                   px.Num * rMaxX.Den <= rMaxX.Num * px.Den &&
                   py.Num * rMinY.Den >= rMinY.Num * py.Den &&
                   py.Num * rMaxY.Den <= rMaxY.Num * py.Den;
        }

        static void CheckSkeletonHeights(
            Verdict v,
            StraightSkeleton2dResult skel,
            JudgeInputEdge[] faceInputEdge,
            double expectedMaxTime)
        {
            for (int f = 0; f < skel.Faces.Count; ++f) {
                JudgeInputEdge ie = faceInputEdge[f];
                if (ie == null) continue;
                int[] bn = skel.Faces[f].BoundaryNodes;
                for (int k = 0; k < bn.Length; ++k) {
                    StraightSkeleton2dNode nd = skel.Nodes[bn[k]];
                    if (!CheckHeightEqualsLineDistance(nd.Position.x, nd.Position.y, nd.Time, 1.0, ie.U, ie.V, out string err)) {
                        v.Fail("J3_Height", $"Skeleton face {f} node {nd.Id}: {err}");
                        return;
                    }
                    if (!double.IsPositiveInfinity(expectedMaxTime) && nd.Time > expectedMaxTime) {
                        v.Fail("J3_Height", $"Skeleton node {nd.Id} height {nd.Time} exceeds bevel MaxTime {expectedMaxTime}.");
                        return;
                    }
                }
            }
            if (!double.IsPositiveInfinity(expectedMaxTime) && skel.TruncationLoops != null) {
                double maxTimeTol = 2.0 * DoubleUlp(expectedMaxTime);
                for (int li = 0; li < skel.TruncationLoops.Count; ++li) {
                    int[] loop = skel.TruncationLoops[li];
                    if (loop == null) continue;
                    for (int k = 0; k < loop.Length; ++k) {
                        StraightSkeleton2dNode nd = skel.Nodes[loop[k]];
                        if (!MathUtil.IsFinite(nd.Time) || Math.Abs(nd.Time - expectedMaxTime) > maxTimeTol) {
                            v.Fail("J3_Height", $"Truncation loop {li} node {nd.Id} height {nd.Time} differs from MaxTime {expectedMaxTime}.");
                            return;
                        }
                    }
                }
            }
        }

        /// <summary>
        /// Exact BigInteger verification that <c>|z - slope * dist_perp((x,y), line(u->v))| &lt;= bound</c>,
        /// where <c>bound = 8 * slope * ulp(maxCoord) + 4 * ulp(|z|)</c> (exact rounding error envelope of a single
        /// binary64 rounding, zero loose epsilon).
        /// </summary>
        static bool CheckHeightEqualsLineDistance(
            double x, double y, double z, double slope,
            Vector2d u, Vector2d v,
            out string error)
        {
            error = null;
            if (!MathUtil.IsFinite(x) || !MathUtil.IsFinite(y) || !MathUtil.IsFinite(z) || z < 0.0) {
                error = $"Non-finite or negative height z={z}.";
                return false;
            }

            JDyadic dx = JDyadic.FromDouble(v.x) - JDyadic.FromDouble(u.x);
            JDyadic dy = JDyadic.FromDouble(v.y) - JDyadic.FromDouble(u.y);
            JDyadic l2 = dx * dx + dy * dy; // L^2 > 0
            if (l2.Sign <= 0) {
                error = "Zero-length input edge.";
                return false;
            }

            // Signed cross numerator S = (x - u.x)*(-dy) + (y - u.y)*(dx) = L * d_perp
            JDyadic px = JDyadic.FromDouble(x) - JDyadic.FromDouble(u.x);
            JDyadic py = JDyadic.FromDouble(y) - JDyadic.FromDouble(u.y);
            JDyadic sNum = py * dx - px * dy;

            double maxCoord = Math.Max(
                Math.Max(Math.Abs(x), Math.Abs(y)),
                Math.Max(Math.Max(Math.Abs(u.x), Math.Abs(u.y)), Math.Max(Math.Abs(v.x), Math.Abs(v.y))));
            double ulpCoord = DoubleUlp(maxCoord);
            double ulpZ = DoubleUlp(z);
            double tol = 8.0 * slope * ulpCoord + 4.0 * ulpZ;
            if (!MathUtil.IsFinite(tol)) {
                error = "Height rounding bound overflowed binary64.";
                return false;
            }

            JDyadic jZ = JDyadic.FromDouble(z);
            JDyadic jSlope = JDyadic.FromDouble(slope);
            JDyadic jTol = JDyadic.FromDouble(tol);

            // Exact check: (z - tol) * L <= slope * S <= (z + tol) * L
            // Multiply by L > 0 and square where signs require:
            JDyadic rhs = jSlope * sNum;
            JDyadic lo = jZ - jTol;
            JDyadic hi = jZ + jTol; // always > 0

            // Upper bound: slope * S <= (z + tol) * L
            if (rhs.Sign > 0) {
                // rhs^2 <= hi^2 * L^2
                if ((rhs * rhs - hi * hi * l2).Sign > 0) {
                    error = $"Height {z} is smaller than slope*dist_to_line beyond tight rounding bound {tol:E3}.";
                    return false;
                }
            }

            // Lower bound: (z - tol) * L <= slope * S
            if (lo.Sign > 0) {
                if (rhs.Sign <= 0) {
                    error = $"Vertex lies on wrong side of edge line (S <= 0) while z={z} > bound {tol:E3}.";
                    return false;
                }
                if ((lo * lo * l2 - rhs * rhs).Sign > 0) {
                    error = $"Height {z} is larger than slope*dist_to_line beyond tight rounding bound {tol:E3}.";
                    return false;
                }
            } else {
                // When z <= tol, vertex may sit on the line: ensure it is not far behind the line (-S > (tol - z)*L)
                if (rhs.Sign < 0) {
                    JDyadic negLo = -lo; // tol - z >= 0
                    if ((rhs * rhs - negLo * negLo * l2).Sign > 0) {
                        error = $"Vertex lies behind edge line beyond rounding bound {tol:E3}.";
                        return false;
                    }
                }
            }

            return true;
        }

        readonly struct NodePairKey : IEquatable<NodePairKey>
        {
            public readonly int A;
            public readonly int B;
            public NodePairKey(int a, int b) { A = a; B = b; }
            public bool Equals(NodePairKey other) => A == other.A && B == other.B;
            public override bool Equals(object obj) => obj is NodePairKey o && Equals(o);
            public override int GetHashCode() => unchecked((A * 397) ^ B);
        }

        static bool AreSameSupportingLineAndDirection(JudgeInputEdge a, JudgeInputEdge b)
        {
            JDyadic dxA = JDyadic.FromDouble(a.V.x) - JDyadic.FromDouble(a.U.x);
            JDyadic dyA = JDyadic.FromDouble(a.V.y) - JDyadic.FromDouble(a.U.y);
            JDyadic dxB = JDyadic.FromDouble(b.V.x) - JDyadic.FromDouble(b.U.x);
            JDyadic dyB = JDyadic.FromDouble(b.V.y) - JDyadic.FromDouble(b.U.y);

            // Must be parallel (cross == 0) and same direction (dot > 0)
            if ((dxA * dyB - dyA * dxB).Sign != 0) return false;
            if ((dxA * dxB + dyA * dyB).Sign <= 0) return false;

            // Must lie on the exact same supporting line: (b.U - a.U) x (a.V - a.U) == 0
            JDyadic ux = JDyadic.FromDouble(b.U.x) - JDyadic.FromDouble(a.U.x);
            JDyadic uy = JDyadic.FromDouble(b.U.y) - JDyadic.FromDouble(a.U.y);
            return (ux * dyA - uy * dxA).Sign == 0;
        }

        static JDyadic WallDistanceNumerator(Vector2d p, JudgeInputEdge wall)
        {
            JDyadic dx = JDyadic.FromDouble(wall.V.x) - JDyadic.FromDouble(wall.U.x);
            JDyadic dy = JDyadic.FromDouble(wall.V.y) - JDyadic.FromDouble(wall.U.y);
            JDyadic px = JDyadic.FromDouble(p.x) - JDyadic.FromDouble(wall.U.x);
            JDyadic py = JDyadic.FromDouble(p.y) - JDyadic.FromDouble(wall.U.y);
            return py * dx - px * dy;
        }

        /// <summary>
        /// Clause J6: wherever two neighbouring faces lie on the exact same supporting roof plane (same line
        /// and same inward direction), their shared border must be perpendicular to the supporting wall within
        /// the exact binary64 rounding envelope and must begin at the exact pocket closure (incident to at least
        /// two distinct non-coplanar faces) or at the shared 180-degree input vertex (at t = 0).
        /// </summary>
        static void CheckCollinearCoplanarBorders(
            Verdict v,
            StraightSkeleton2dResult skel,
            JudgeInputEdge[] faceInputEdge)
        {
            int nFaces = skel.Faces.Count;
            var directedEdgeOwner = new Dictionary<NodePairKey, int>(nFaces * 4);
            var nodeFaces = new Dictionary<int, List<int>>(skel.Nodes.Count);

            for (int f = 0; f < nFaces; ++f) {
                if (faceInputEdge[f] == null) continue;
                int[] bn = skel.Faces[f].BoundaryNodes;
                if (bn == null || bn.Length < 3) continue;
                for (int k = 0; k < bn.Length; ++k) {
                    int u = bn[k];
                    int w = bn[(k + 1) % bn.Length];
                    if (!nodeFaces.TryGetValue(u, out List<int> fl)) {
                        fl = new List<int>(4);
                        nodeFaces[u] = fl;
                    }
                    fl.Add(f);
                    var key = new NodePairKey(u, w);
                    if (!directedEdgeOwner.ContainsKey(key))
                        directedEdgeOwner[key] = f;
                }
            }

            var truncNodes = new HashSet<int>();
            if (skel.TruncationLoops != null) {
                for (int li = 0; li < skel.TruncationLoops.Count; ++li) {
                    int[] loop = skel.TruncationLoops[li];
                    if (loop == null) continue;
                    for (int k = 0; k < loop.Length; ++k) truncNodes.Add(loop[k]);
                }
            }

            // Collect all shared internal borders between coplanar same-direction faces
            var coplanarBorders = new List<(int FaceA, int FaceB, int LoNode, int HiNode, JudgeInputEdge Wall)>();
            var seenUndirected = new HashSet<NodePairKey>();

            foreach (KeyValuePair<NodePairKey, int> kv in directedEdgeOwner) {
                int u = kv.Key.A, w = kv.Key.B;
                int fA = kv.Value;
                if (!directedEdgeOwner.TryGetValue(new NodePairKey(w, u), out int fB) || fB == fA)
                    continue;
                int nMin = u < w ? u : w, nMax = u < w ? w : u;
                if (!seenUndirected.Add(new NodePairKey(nMin, nMax)))
                    continue;

                JudgeInputEdge ieA = faceInputEdge[fA];
                JudgeInputEdge ieB = faceInputEdge[fB];
                if (ieA == null || ieB == null) continue;
                if (!AreSameSupportingLineAndDirection(ieA, ieB)) continue;

                StraightSkeleton2dNode ndU = skel.Nodes[u];
                StraightSkeleton2dNode ndW = skel.Nodes[w];
                JDyadic sU = WallDistanceNumerator(ndU.Position, ieA);
                JDyadic sW = WallDistanceNumerator(ndW.Position, ieA);
                int cmpS = (sU - sW).Sign;
                if (cmpS == 0) {
                    v.Fail("J6_CollinearCut", $"Coplanar faces {fA} and {fB} share a horizontal border edge ({u}->{w}) parallel to their supporting wall.");
                    return;
                }
                int loId = cmpS < 0 ? u : w;
                int hiId = cmpS < 0 ? w : u;
                coplanarBorders.Add((fA, fB, loId, hiId, ieA));
            }

            if (coplanarBorders.Count == 0) return;

            for (int i = 0; i < coplanarBorders.Count; ++i) {
                var cb = coplanarBorders[i];
                StraightSkeleton2dNode lo = skel.Nodes[cb.LoNode];
                StraightSkeleton2dNode hi = skel.Nodes[cb.HiNode];
                JudgeInputEdge wall = cb.Wall;

                // 1. Exact perpendicularity check: |(hi - lo) . (V - U)| <= 8 * ulp(maxCoord) * |V - U|
                JDyadic dx = JDyadic.FromDouble(wall.V.x) - JDyadic.FromDouble(wall.U.x);
                JDyadic dy = JDyadic.FromDouble(wall.V.y) - JDyadic.FromDouble(wall.U.y);
                JDyadic l2 = dx * dx + dy * dy;
                JDyadic ex = JDyadic.FromDouble(hi.Position.x) - JDyadic.FromDouble(lo.Position.x);
                JDyadic ey = JDyadic.FromDouble(hi.Position.y) - JDyadic.FromDouble(lo.Position.y);
                JDyadic dot = ex * dx + ey * dy;

                double maxCoord = Math.Max(
                    Math.Max(Math.Max(Math.Abs(lo.Position.x), Math.Abs(lo.Position.y)),
                             Math.Max(Math.Abs(hi.Position.x), Math.Abs(hi.Position.y))),
                    Math.Max(Math.Max(Math.Abs(wall.U.x), Math.Abs(wall.U.y)),
                             Math.Max(Math.Abs(wall.V.x), Math.Abs(wall.V.y))));
                double tol = 8.0 * DoubleUlp(maxCoord);
                if (!MathUtil.IsFinite(tol)) {
                    v.Fail("J6_CollinearCut", $"Perpendicularity rounding bound overflowed for coplanar border ({cb.LoNode}->{cb.HiNode}).");
                    return;
                }
                JDyadic jTol = JDyadic.FromDouble(tol);
                if ((dot * dot - jTol * jTol * l2).Sign > 0) {
                    v.Fail("J6_CollinearCut", $"Coplanar border ({cb.LoNode}->{cb.HiNode}) between faces {cb.FaceA} and {cb.FaceB} is not perpendicular to the supporting wall.");
                    return;
                }

                // 2. Chain start check: if no lower coplanar border on the same supporting line ends at lo,
                //    then lo must be either a shared 180-degree input vertex or a pocket closure (incident to >= 2 non-coplanar faces).
                bool hasLowerPred = false;
                bool hasUpperSucc = false;
                for (int j = 0; j < coplanarBorders.Count; ++j) {
                    if (j == i) continue;
                    var other = coplanarBorders[j];
                    if (!AreSameSupportingLineAndDirection(wall, other.Wall)) continue;
                    if (other.HiNode == cb.LoNode) hasLowerPred = true;
                    if (other.LoNode == cb.HiNode) hasUpperSucc = true;
                }

                if (!hasLowerPred) {
                    if (lo.IsInputVertex) {
                        bool hasEnding = false, hasStarting = false;
                        for (int f = 0; f < nFaces; ++f) {
                            JudgeInputEdge ie = faceInputEdge[f];
                            if (ie == null || !AreSameSupportingLineAndDirection(wall, ie)) continue;
                            if (ie.V.x == lo.Position.x && ie.V.y == lo.Position.y) hasEnding = true;
                            if (ie.U.x == lo.Position.x && ie.U.y == lo.Position.y) hasStarting = true;
                        }
                        if (!hasEnding || !hasStarting) {
                            v.Fail("J6_CollinearCut", $"Coplanar border ({cb.LoNode}->{cb.HiNode}) starts at input vertex {cb.LoNode} that is not a shared 180-degree collinear corner.");
                            return;
                        }
                    } else {
                        int nonCoplanarFaces = 0;
                        if (nodeFaces.TryGetValue(cb.LoNode, out List<int> inc)) {
                            for (int k = 0; k < inc.Count; ++k) {
                                JudgeInputEdge ie = faceInputEdge[inc[k]];
                                if (ie != null && !AreSameSupportingLineAndDirection(wall, ie))
                                    nonCoplanarFaces++;
                            }
                        }
                        if (nonCoplanarFaces < 2) {
                            v.Fail("J6_CollinearCut", $"Coplanar border ({cb.LoNode}->{cb.HiNode}) between faces {cb.FaceA} and {cb.FaceB} starts at node {cb.LoNode} with only {nonCoplanarFaces} non-coplanar incident face(s) (expected pocket closure >= 2).");
                            return;
                        }
                    }
                }

                // 3. Chain end check: upper endpoint must terminate at a truncation loop or at least 1 non-coplanar face.
                if (!hasUpperSucc && !truncNodes.Contains(cb.HiNode)) {
                    int nonCoplanarTop = 0;
                    if (nodeFaces.TryGetValue(cb.HiNode, out List<int> incTop)) {
                        for (int k = 0; k < incTop.Count; ++k) {
                            JudgeInputEdge ie = faceInputEdge[incTop[k]];
                            if (ie != null && !AreSameSupportingLineAndDirection(wall, ie))
                                nonCoplanarTop++;
                        }
                    }
                    if (nonCoplanarTop < 1) {
                        v.Fail("J6_CollinearCut", $"Coplanar border ({cb.LoNode}->{cb.HiNode}) upper end {cb.HiNode} does not terminate on a non-coplanar face or truncation loop.");
                        return;
                    }
                }
            }
        }

        static void CheckRoofMesh(
            Verdict v,
            PolygonRoofResult roof,
            List<Vector2d[]> inputRings,
            List<JudgeInputEdge> inputEdges,
            JDyadic inputTwiceArea,
            PolygonRoofMode mode,
            double bevelWidth,
            double slope)
        {
            DMesh3 mesh = roof.Mesh;
            if (mesh.TriangleCount == 0 || mesh.VertexCount == 0) {
                v.Fail("J4_CleanMesh", "Roof mesh is empty.");
                return;
            }

            // 1. Check all vertices are finite BEFORE exact self-intersection / predicate checks
            bool anyNonFinite = false;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z)) {
                    v.Fail("J4_CleanMesh", $"Non-finite mesh vertex {vid}.");
                    anyNonFinite = true;
                }
            }
            if (anyNonFinite)
                return;

            // 2. Repository exact cleanliness check (closed, manifold, finite, consistent orientation, outward, no exact 3D self-intersections)
            // Note: DegenerateTriangles (heuristic 1e-12*diag^2 repair floor) is masked as in MeshConvexDecomposition / ExactMeshPartition;
            // exact non-zero 2D (JDyadic) and 3D triangle area are checked per-triangle below.
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(mesh, checkSelfIntersections: true)
                & ~MeshRobustRepair.Defects.DegenerateTriangles;
            if (defects != MeshRobustRepair.Defects.None) {
                v.Fail("J4_CleanMesh", $"MeshRobustRepair.FindDefects failed: {MeshRobustRepair.DescribeDefects(defects)}");
            }

            // 3. Independent closed, oriented 2-manifold, finite, positive-volume, non-degenerate checks
            var directedEdges = new Dictionary<long, int>();
            var vertTris = new Dictionary<int, List<Index3i>>();

            // Map InputEdgeId -> JudgeInputEdge
            var skelEdgeById = new Dictionary<int, JudgeInputEdge>(inputEdges.Count);
            var lookup = new Dictionary<long, JudgeInputEdge>(inputEdges.Count);
            for (int i = 0; i < inputEdges.Count; ++i)
                lookup[RingEdgeKey(inputEdges[i].RingIndex, inputEdges[i].OrigEdgeIndex)] = inputEdges[i];
            for (int f = 0; f < roof.Skeleton.Faces.Count; ++f) {
                StraightSkeleton2dFace sf = roof.Skeleton.Faces[f];
                if (lookup.TryGetValue(RingEdgeKey(sf.RingIndex, sf.EdgeIndex), out JudgeInputEdge ie))
                    skelEdgeById[sf.InputEdgeId] = ie;
            }

            JDyadic bottomTwiceArea = JDyadic.Zero;
            JDyadic upperTwiceArea = JDyadic.Zero;
            var seenRoofGroups = new HashSet<int>();
            bool seenBottom = false, seenTop = false;
            double expectedTopZ = mode == PolygonRoofMode.Bevel ? (slope == 1.0 ? bevelWidth : slope * bevelWidth) : double.PositiveInfinity;
            double topZTol = mode == PolygonRoofMode.Bevel ? 2.0 * DoubleUlp(expectedTopZ) : 0.0;

            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);

                // Exact non-degenerate 3D triangle (zero plain-double underflow/overflow at any 2^k scale)
                if (!MathUtil.IsFinite(a.x) || !MathUtil.IsFinite(a.y) || !MathUtil.IsFinite(a.z) ||
                    !MathUtil.IsFinite(b.x) || !MathUtil.IsFinite(b.y) || !MathUtil.IsFinite(b.z) ||
                    !MathUtil.IsFinite(c.x) || !MathUtil.IsFinite(c.y) || !MathUtil.IsFinite(c.z)) {
                    v.Fail("J4_CleanMesh", $"Triangle {tid} has non-finite vertex.");
                    continue;
                }
                if (JudgeTri3DCrossIsZeroExact(a, b, c))
                    v.Fail("J4_CleanMesh", $"Degenerate zero-area 3D triangle {tid}.");

                // Directed half-edges for independent closed/manifold check
                IncrementLong(directedEdges, ((long)(uint)t.a << 32) | (uint)t.b);
                IncrementLong(directedEdges, ((long)(uint)t.b << 32) | (uint)t.c);
                IncrementLong(directedEdges, ((long)(uint)t.c << 32) | (uint)t.a);

                AddVertTri(vertTris, t.a, t);
                AddVertTri(vertTris, t.b, t);
                AddVertTri(vertTris, t.c, t);

                // Group provenance & height checks
                int grp = mesh.HasTriangleGroups ? mesh.GetTriangleGroup(tid) : -1;
                Vector2d a2 = new Vector2d(a.x, a.y), b2 = new Vector2d(b.x, b.y), c2 = new Vector2d(c.x, c.y);
                JDyadic triArea2 = (JDyadic.FromDouble(b2.x) - JDyadic.FromDouble(a2.x)) * (JDyadic.FromDouble(c2.y) - JDyadic.FromDouble(a2.y))
                                 - (JDyadic.FromDouble(b2.y) - JDyadic.FromDouble(a2.y)) * (JDyadic.FromDouble(c2.x) - JDyadic.FromDouble(a2.x));

                if (grp == PolygonRoofGenerator.BottomCapGroupId) {
                    seenBottom = true;
                    if (a.z != 0.0 || b.z != 0.0 || c.z != 0.0)
                        v.Fail("J3_Height", $"Bottom-cap triangle {tid} has non-zero z.");
                    if (triArea2.Sign >= 0)
                        v.Fail("J4_CleanMesh", $"Bottom-cap triangle {tid} is not oriented downward (CW in XY).");
                    bottomTwiceArea = bottomTwiceArea + triArea2;
                } else if (grp == PolygonRoofGenerator.FlatTopGroupId) {
                    seenTop = true;
                    if (mode != PolygonRoofMode.Bevel)
                        v.Fail("J1_Bijection", $"Flat-top triangle {tid} present in FullRoof mode.");
                    if (Math.Abs(a.z - expectedTopZ) > topZTol || Math.Abs(b.z - expectedTopZ) > topZTol || Math.Abs(c.z - expectedTopZ) > topZTol)
                        v.Fail("J3_Height", $"Flat-top triangle {tid} height differs from Slope*BevelWidth ({expectedTopZ}).");
                    if (triArea2.Sign <= 0)
                        v.Fail("J4_CleanMesh", $"Flat-top triangle {tid} is not oriented upward (CCW in XY).");
                    upperTwiceArea = upperTwiceArea + triArea2;
                } else if (grp >= PolygonRoofGenerator.RoofFaceGroupBase) {
                    int eid = grp - PolygonRoofGenerator.RoofFaceGroupBase;
                    seenRoofGroups.Add(eid);
                    if (!skelEdgeById.TryGetValue(eid, out JudgeInputEdge ie)) {
                        v.Fail("J1_Bijection", $"Roof triangle {tid} references invalid input edge group {eid}.");
                    } else {
                        if (triArea2.Sign <= 0)
                            v.Fail("J2_SingleCover", $"Roof triangle {tid} of edge {eid} is inverted or degenerate in XY.");
                        upperTwiceArea = upperTwiceArea + triArea2;
                        if (!CheckHeightEqualsLineDistance(a.x, a.y, a.z, slope, ie.U, ie.V, out string ea))
                            v.Fail("J3_Height", $"Roof tri {tid} (edge {eid}) vert a: {ea}");
                        if (!CheckHeightEqualsLineDistance(b.x, b.y, b.z, slope, ie.U, ie.V, out string eb))
                            v.Fail("J3_Height", $"Roof tri {tid} (edge {eid}) vert b: {eb}");
                        if (!CheckHeightEqualsLineDistance(c.x, c.y, c.z, slope, ie.U, ie.V, out string ec))
                            v.Fail("J3_Height", $"Roof tri {tid} (edge {eid}) vert c: {ec}");
                    }
                } else {
                    v.Fail("J1_Bijection", $"Roof triangle {tid} has unknown group {grp}.");
                }
            }

            if (!seenBottom) v.Fail("J4_CleanMesh", "Mesh has no bottom-cap triangles.");
            if (seenRoofGroups.Count != inputEdges.Count)
                v.Fail("J1_Bijection", $"Mesh has sloped triangles for {seenRoofGroups.Count} of {inputEdges.Count} input edges.");
            if (roof.HasFlatTop != seenTop)
                v.Fail("J1_Bijection", $"HasFlatTop={roof.HasFlatTop} disagrees with flat-top triangles present={seenTop}.");

            // Exact XY area parity on the 3D mesh itself
            if ((bottomTwiceArea + inputTwiceArea).Sign != 0)
                v.Fail("J2_SingleCover", "Bottom cap XY twice-area does not match -input twice-area.");
            if ((upperTwiceArea - inputTwiceArea).Sign != 0)
                v.Fail("J2_SingleCover", "Upper roof (+ flat top) XY twice-area does not match +input twice-area.");

            // Closed oriented edge-manifold verification
            foreach (KeyValuePair<long, int> kv in directedEdges) {
                if (kv.Value != 1) {
                    v.Fail("J4_CleanMesh", $"Non-manifold or duplicate directed half-edge (count={kv.Value}).");
                    break;
                }
                long rev = ((kv.Key & 0xFFFFFFFFL) << 32) | (long)((ulong)kv.Key >> 32);
                if (!directedEdges.TryGetValue(rev, out int rc) || rc != 1) {
                    v.Fail("J4_CleanMesh", "Open boundary edge or non-manifold twin count found in independent edge check.");
                    break;
                }
            }

            // Vertex-manifold single-umbrella verification
            foreach (KeyValuePair<int, List<Index3i>> kv in vertTris) {
                int vid = kv.Key;
                List<Index3i> star = kv.Value;
                var nextAround = new Dictionary<int, int>(star.Count);
                for (int i = 0; i < star.Count; ++i) {
                    Index3i t = star[i];
                    int prev, next;
                    if (t.a == vid) { next = t.b; prev = t.c; }
                    else if (t.b == vid) { next = t.c; prev = t.a; }
                    else { next = t.a; prev = t.b; }
                    if (nextAround.ContainsKey(next)) {
                        v.Fail("J4_CleanMesh", $"Bowtie/non-manifold vertex {vid}.");
                        break;
                    }
                    nextAround[next] = prev;
                }
                if (nextAround.Count != star.Count) break;
                int start = -1;
                foreach (int key in nextAround.Keys) { start = key; break; }
                int cur = start, visited = 0;
                while (visited < star.Count && nextAround.TryGetValue(cur, out cur)) {
                    visited++;
                    if (cur == start) break;
                }
                if (visited != star.Count || cur != start) {
                    v.Fail("J4_CleanMesh", $"Vertex {vid} has disconnected triangle fans (bowtie vertex).");
                    break;
                }
            }

            // Exact JDyadic positive signed volume (scale-free across the full binary64 range; zero plain-double underflow/overflow)
            int volSign = JudgeSignedVolumeSignExact(mesh);
            if (volSign <= 0)
                v.Fail("J4_CleanMesh", $"Mesh exact signed volume is not strictly positive (sign={volSign}).");
        }

        static bool JudgeTri3DCrossIsZeroExact(Vector3d a, Vector3d b, Vector3d c)
        {
            JDyadic abx = JDyadic.FromDouble(b.x) - JDyadic.FromDouble(a.x);
            JDyadic aby = JDyadic.FromDouble(b.y) - JDyadic.FromDouble(a.y);
            JDyadic abz = JDyadic.FromDouble(b.z) - JDyadic.FromDouble(a.z);
            JDyadic acx = JDyadic.FromDouble(c.x) - JDyadic.FromDouble(a.x);
            JDyadic acy = JDyadic.FromDouble(c.y) - JDyadic.FromDouble(a.y);
            JDyadic acz = JDyadic.FromDouble(c.z) - JDyadic.FromDouble(a.z);
            JDyadic cx = aby * acz - abz * acy;
            if (cx.Sign != 0) return false;
            JDyadic cy = abz * acx - abx * acz;
            if (cy.Sign != 0) return false;
            JDyadic cz = abx * acy - aby * acx;
            return cz.Sign == 0;
        }

        static int JudgeSignedVolumeSignExact(DMesh3 mesh)
        {
            if (mesh.TriangleCount == 0) return 0;
            // Anchor at the first finite vertex to keep shifts small without losing exactness
            Vector3d anchor = Vector3d.Zero;
            bool hasAnchor = false;
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y) || !MathUtil.IsFinite(p.z))
                    return 0;
                if (!hasAnchor) { anchor = p; hasAnchor = true; }
            }
            JDyadic ox = JDyadic.FromDouble(anchor.x);
            JDyadic oy = JDyadic.FromDouble(anchor.y);
            JDyadic oz = JDyadic.FromDouble(anchor.z);

            JDyadic total6V = JDyadic.Zero;
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, d = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriVertices(t, ref a, ref b, ref d);
                JDyadic ax = JDyadic.FromDouble(a.x) - ox, ay = JDyadic.FromDouble(a.y) - oy, az = JDyadic.FromDouble(a.z) - oz;
                JDyadic bx = JDyadic.FromDouble(b.x) - ox, by = JDyadic.FromDouble(b.y) - oy, bz = JDyadic.FromDouble(b.z) - oz;
                JDyadic dx = JDyadic.FromDouble(d.x) - ox, dy = JDyadic.FromDouble(d.y) - oy, dz = JDyadic.FromDouble(d.z) - oz;
                JDyadic cx = by * dz - bz * dy;
                JDyadic cy = bz * dx - bx * dz;
                JDyadic cz = bx * dy - by * dx;
                total6V = total6V + (ax * cx + ay * cy + az * cz);
            }
            return total6V.Sign;
        }

        // =========================================================================
        // Helpers
        // =========================================================================

        readonly struct EdgePtKey : IEquatable<EdgePtKey>
        {
            public readonly long Ax, Ay, Bx, By;
            public EdgePtKey(Vector2d a, Vector2d b)
            {
                Ax = BitConverter.DoubleToInt64Bits(a.x == 0.0 ? 0.0 : a.x);
                Ay = BitConverter.DoubleToInt64Bits(a.y == 0.0 ? 0.0 : a.y);
                Bx = BitConverter.DoubleToInt64Bits(b.x == 0.0 ? 0.0 : b.x);
                By = BitConverter.DoubleToInt64Bits(b.y == 0.0 ? 0.0 : b.y);
            }
            EdgePtKey(long ax, long ay, long bx, long by) { Ax = ax; Ay = ay; Bx = bx; By = by; }
            public EdgePtKey Reversed() { return new EdgePtKey(Bx, By, Ax, Ay); }
            public bool Equals(EdgePtKey o) { return Ax == o.Ax && Ay == o.Ay && Bx == o.Bx && By == o.By; }
            public override bool Equals(object obj) { return obj is EdgePtKey other && Equals(other); }
            public override int GetHashCode()
            {
                unchecked {
                    ulong h = (ulong)Ax * 0x9E3779B97F4A7C15UL;
                    h ^= (ulong)Ay * 0xBF58476D1CE4E5B9UL;
                    h ^= (ulong)Bx * 0x94D049BB133111EBUL;
                    h ^= (ulong)By * 0xD6E8FEB86659FD93UL;
                    return (int)(h ^ (h >> 32));
                }
            }
        }

        static void AddDirectedPtEdge(Dictionary<EdgePtKey, int> map, Vector2d a, Vector2d b)
        {
            var k = new EdgePtKey(a, b);
            map.TryGetValue(k, out int c);
            map[k] = c + 1;
        }

        static void IncrementLong(Dictionary<long, int> map, long k)
        {
            map.TryGetValue(k, out int c);
            map[k] = c + 1;
        }

        static void AddVertTri(Dictionary<int, List<Index3i>> map, int vid, Index3i t)
        {
            if (!map.TryGetValue(vid, out List<Index3i> list)) {
                list = new List<Index3i>(6);
                map[vid] = list;
            }
            list.Add(t);
        }

        static long RingEdgeKey(int ringIdx, int edgeIdx)
        {
            return ((long)(ringIdx + 2) << 32) | (uint)edgeIdx;
        }

        static bool BitsEqual(double a, double b)
        {
            if (a == 0.0 && b == 0.0) return true;
            return BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
        }

        static PolygonRoofResult RunRoof(GeneralPolygon2d poly, PolygonRoofMode mode, double bevelWidth, double slope)
        {
            return mode == PolygonRoofMode.Bevel
                ? PolygonRoofGenerator.GenerateBevel(poly, bevelWidth, slope)
                : PolygonRoofGenerator.GenerateFullRoof(poly, slope);
        }

        public static GeneralPolygon2d ScalePolygonPow2(GeneralPolygon2d poly, int k)
        {
            Polygon2d ScaleRing(Polygon2d r)
            {
                var pts = new Vector2d[r.VertexCount];
                for (int i = 0; i < pts.Length; ++i) {
                    Vector2d p = r[i];
                    pts[i] = new Vector2d(ExactPoint3.ScaleB(p.x, k), ExactPoint3.ScaleB(p.y, k));
                }
                return new Polygon2d(pts);
            }

            var gp = new GeneralPolygon2d(ScaleRing(poly.Outer));
            if (poly.Holes != null) {
                for (int h = 0; h < poly.Holes.Count; ++h)
                    gp.AddHole(ScaleRing(poly.Holes[h]), bCheckContainment: false, bCheckOrientation: false);
            }
            return gp;
        }
    }
}
