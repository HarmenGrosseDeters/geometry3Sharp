using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T2
{
    /// <summary>
    /// Independent oracle for Bug Hunt Wave T2 (issue #3930 comment 8068949601 Step 3).
    /// Carries forward every upgrade from T1IndependentOracle (10-pt/tri brute-force two-sided surface
    /// distance reporting lost/added separately, per-method limits, exact BigInteger intersection scan
    /// with NO 4,000-triangle skip, per-part and total signed volume comparison, zero silent skips),
    /// and adds Wave T2 exact-fraction checks:
    /// - Exact BigInteger rational ray-casting winding number (ExactWindingNumber) with deterministic
    ///   multi-direction fallback and exact on-surface detection (zero library geometry/winding/tree code).
    /// - Exact BigInteger plane-side test for plane cuts.
    /// - Boolean volume additivity identities: vol(A|B) = vol(A) + vol(B) - vol(A&amp;B), cut halves add up.
    /// - Brute-force surface-provenance check: every point of result (10 pts/tri) lies on A, B, or cut plane.
    /// - Independent imprint invariants (kept target vertex IDs/positions, source triangle containment,
    ///   curve edges on cutter).
    /// </summary>
    public static class T2IndependentOracle
    {
        public sealed class ComponentInfo
        {
            public List<int> Triangles = new List<int>();
            public bool IsClosed;
            public double SignedVolume;
            public double Area;
            public Vector3d Min;
            public Vector3d Max;
            public Vector3d Center { get { return 0.5 * (Min + Max); } }
            public double Diag { get { return (Max - Min).Length; } }
        }

        public sealed class ExactIntersectionReport
        {
            public int ZeroAreaTriangles;
            public int NearDegenerateTriangles;
            public int CoincidentVertexPairs;
            public int CrossingPairs;
            public int CoplanarOverlapPairs;
            public int SharedEdgeOverlapPairs;
            public int TrianglesChecked;
            public string FirstDetail = "";

            public int TotalIntersections { get { return CrossingPairs + CoplanarOverlapPairs + SharedEdgeOverlapPairs; } }
        }

        public sealed class SurfaceDistanceReport
        {
            public const int DefaultSamplesPerTriangle = 10;

            public double LostMax;
            public Vector3d LostPoint;
            public int LostSourceTri = -1;
            public int LostSamplesChecked;

            public double AddedMax;
            public Vector3d AddedPoint;
            public int AddedSourceTri = -1;
            public int AddedSamplesChecked;

            public double TwoSidedMax { get { return Math.Max(LostMax, AddedMax); } }
        }

        public sealed class SurfaceContainmentReport
        {
            public double MaxDist;
            public Vector3d WorstPoint;
            public int WorstTri = -1;
            public int SamplesChecked;
        }

        public sealed class MethodLimit
        {
            public string MethodName = "";
            public double LostDistLimit;
            public double AddedDistLimit;
            public double TotalVolumeRelTol;
            public double PartVolumeRelTol;
            public double WindingMargin;
            public bool RequireExactComponentCount = true;
        }

        /// <summary>
        /// Explicit per-method limits for Wave T2 algorithms (issue #3930 comment 8068949601).
        /// </summary>
        public static class MethodLimits
        {
            // Exact boolean / partition / exact cut / planar simplify:
            // rounding displacement is bounded by RoundingMaxDisplacement (default 1e-5 * diag, or ~1e-9*diag on unperturbed exact inputs)
            public static MethodLimit ExactBoolean(string name, double diag, double roundingMaxDisp = 1e-5, double extraSnapTol = 0.0)
            {
                double baseTol = Math.Max(1e-9 * diag, roundingMaxDisp * diag + extraSnapTol);
                return new MethodLimit {
                    MethodName = name,
                    LostDistLimit = baseTol,
                    AddedDistLimit = baseTol,
                    TotalVolumeRelTol = Math.Max(1e-6, 10.0 * roundingMaxDisp),
                    PartVolumeRelTol = Math.Max(1e-5, 20.0 * roundingMaxDisp),
                    WindingMargin = Math.Max(1e-6 * diag, 2.0 * baseTol),
                    RequireExactComponentCount = true
                };
            }

            // Strict exact cut / imprint with zero coordinate snapping (1e-9 * diag where result must lie on input/plane)
            public static MethodLimit ExactSurfaceOrCut(string name, double diag, double roundingMaxDisp = 0.0)
            {
                double tol = Math.Max(1e-9 * diag, roundingMaxDisp * diag);
                return new MethodLimit {
                    MethodName = name,
                    LostDistLimit = tol,
                    AddedDistLimit = tol,
                    TotalVolumeRelTol = Math.Max(1e-7, 10.0 * roundingMaxDisp),
                    PartVolumeRelTol = Math.Max(1e-6, 20.0 * roundingMaxDisp),
                    WindingMargin = Math.Max(1e-6 * diag, 2.0 * tol),
                    RequireExactComponentCount = true
                };
            }

            // SolidBooleanPipeline with reduction (MaxDeviation) or grid snapping (InputGrid)
            public static MethodLimit SolidBooleanPipeline(double diag, double roundingMaxDisp = 1e-5, double maxDeviation = 0.0, double gridCell = 0.0)
            {
                double tol = Math.Max(1e-9 * diag, roundingMaxDisp * diag + maxDeviation + gridCell);
                return new MethodLimit {
                    MethodName = "SolidBooleanPipeline",
                    LostDistLimit = tol,
                    AddedDistLimit = tol,
                    TotalVolumeRelTol = Math.Max(1e-5, 10.0 * (tol / Math.Max(diag, 1e-30))),
                    PartVolumeRelTol = Math.Max(1e-4, 20.0 * (tol / Math.Max(diag, 1e-30))),
                    WindingMargin = Math.Max(1e-5 * diag, 2.0 * tol),
                    RequireExactComponentCount = false
                };
            }

            // MeshPlaneCut: documented RelativeDegenerateEdgeTol (default 1e-6 * diag) collapse + 16*eps*maxAbs plane band
            public static MethodLimit MeshPlaneCut(double diag, double effectiveEdgeTol, double maxCoordAbs)
            {
                double tol = Math.Max(1e-9 * diag, Math.Max(effectiveEdgeTol, 32.0 * MathUtil.Epsilon * maxCoordAbs));
                return new MethodLimit {
                    MethodName = "MeshPlaneCut",
                    LostDistLimit = tol,
                    AddedDistLimit = tol,
                    TotalVolumeRelTol = Math.Max(1e-5, 10.0 * (tol / Math.Max(diag, 1e-30))),
                    PartVolumeRelTol = Math.Max(1e-4, 20.0 * (tol / Math.Max(diag, 1e-30))),
                    WindingMargin = Math.Max(1e-5 * diag, 2.0 * tol),
                    RequireExactComponentCount = false
                };
            }

            // SolidPlaneCut: MeshPlaneCut (1e-6 * diag) or SolidBooleanPipeline exact fallback (1e-5 * diag)
            public static MethodLimit SolidPlaneCut(double diag, bool isExact)
            {
                double tol = isExact ? Math.Max(1e-9 * diag, 1e-5 * diag) : Math.Max(1e-9 * diag, 2e-6 * diag);
                return new MethodLimit {
                    MethodName = isExact ? "SolidPlaneCut(Exact)" : "SolidPlaneCut(Direct)",
                    LostDistLimit = tol,
                    AddedDistLimit = tol,
                    TotalVolumeRelTol = isExact ? 1e-4 : 1e-5,
                    PartVolumeRelTol = isExact ? 2e-4 : 2e-5,
                    WindingMargin = Math.Max(1e-5 * diag, 2.0 * tol),
                    RequireExactComponentCount = false
                };
            }

            // MeshMeshCut: documented floating-point VertexSnapTol
            public static MethodLimit MeshMeshCut(double diag, double vertexSnapTol)
            {
                double tol = Math.Max(1e-9 * diag, 2.0 * vertexSnapTol);
                return new MethodLimit {
                    MethodName = "MeshMeshCut",
                    LostDistLimit = tol,
                    AddedDistLimit = tol,
                    TotalVolumeRelTol = 1e-3,
                    PartVolumeRelTol = 1e-3,
                    WindingMargin = Math.Max(1e-4 * diag, 2.0 * tol),
                    RequireExactComponentCount = false
                };
            }
        }

        public static bool IsFinite(double v) { return !double.IsNaN(v) && !double.IsInfinity(v); }
        public static bool IsFinite(Vector3d p) { return IsFinite(p.x) && IsFinite(p.y) && IsFinite(p.z); }

        public static (Vector3d min, Vector3d max, double diag) Bounds(DMesh3 m)
        {
            double x0 = double.PositiveInfinity, y0 = double.PositiveInfinity, z0 = double.PositiveInfinity;
            double x1 = double.NegativeInfinity, y1 = double.NegativeInfinity, z1 = double.NegativeInfinity;
            bool any = false;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    if (!IsFinite(p))
                        throw new ArgumentException($"Non-finite vertex {tv[k]} ({p}) in mesh");
                    if (p.x < x0) x0 = p.x; if (p.x > x1) x1 = p.x;
                    if (p.y < y0) y0 = p.y; if (p.y > y1) y1 = p.y;
                    if (p.z < z0) z0 = p.z; if (p.z > z1) z1 = p.z;
                    any = true;
                }
            }
            if (!any) return (Vector3d.Zero, Vector3d.Zero, 0.0);
            Vector3d lo = new Vector3d(x0, y0, z0), hi = new Vector3d(x1, y1, z1);
            return (lo, hi, (hi - lo).Length);
        }

        public static double MaxAbsCoord(DMesh3 m)
        {
            double mx = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    double a = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                    if (a > mx) mx = a;
                }
            }
            return mx;
        }

        public static double SignedVolume(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0) return 0.0;
            var (lo, hi, _) = Bounds(m);
            Vector3d c = 0.5 * (lo + hi);
            double sum = 0.0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a) - c;
                Vector3d b = m.GetVertex(tv.b) - c;
                Vector3d d = m.GetVertex(tv.c) - c;
                sum += a.Dot(b.Cross(d));
            }
            return sum / 6.0;
        }

        public static double TotalArea(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0) return 0.0;
            double sum = 0.0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                sum += 0.5 * (b - a).Cross(c - a).Length;
            }
            return sum;
        }

        public static string ClosedManifold(DMesh3 m)
        {
            if (m == null) return "mesh is null";
            if (m.TriangleCount == 0) return "mesh has 0 triangles";
            foreach (int v in m.VertexIndices())
                if (!IsFinite(m.GetVertex(v)))
                    return $"non-finite vertex {v}";

            var directed = new Dictionary<(int, int), int>();
            var undirected = new Dictionary<(int, int), int>();
            var vtxTris = new Dictionary<int, List<int>>();
            var triVerts = new Dictionary<int, Index3i>();

            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == tv.b || tv.b == tv.c || tv.c == tv.a)
                    return $"degenerate vertex-id triangle {t} ({tv.a},{tv.b},{tv.c})";
                for (int k = 0; k < 3; ++k)
                    if (!IsFinite(m.GetVertex(tv[k])))
                        return $"non-finite vertex {tv[k]} in tri {t}";
                triVerts[t] = tv;
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    var dk = (u, v);
                    directed.TryGetValue(dk, out int dc);
                    directed[dk] = dc + 1;
                    var uk = u < v ? (u, v) : (v, u);
                    undirected.TryGetValue(uk, out int uc);
                    undirected[uk] = uc + 1;
                    if (!vtxTris.TryGetValue(u, out var lst)) vtxTris[u] = lst = new List<int>();
                    lst.Add(t);
                }
            }

            foreach (var kv in undirected) {
                if (kv.Value == 1)
                    return $"open boundary edge ({kv.Key.Item1},{kv.Key.Item2})";
                if (kv.Value > 2)
                    return $"non-manifold edge ({kv.Key.Item1},{kv.Key.Item2}) count={kv.Value}";
            }
            foreach (var kv in directed) {
                if (kv.Value != 1)
                    return $"inconsistent/duplicate directed edge ({kv.Key.Item1}->{kv.Key.Item2}) count={kv.Value}";
                if (!directed.TryGetValue((kv.Key.Item2, kv.Key.Item1), out int rev) || rev != 1)
                    return $"orientation mismatch on edge ({kv.Key.Item1}->{kv.Key.Item2})";
            }

            foreach (var kv in vtxTris) {
                int vid = kv.Key;
                var tris = kv.Value;
                var adj = new Dictionary<int, List<int>>();
                foreach (int t in tris) {
                    Index3i tv = triVerts[t];
                    int x, y;
                    if (tv.a == vid) { x = tv.b; y = tv.c; }
                    else if (tv.b == vid) { x = tv.c; y = tv.a; }
                    else { x = tv.a; y = tv.b; }
                    if (!adj.TryGetValue(x, out var lx)) adj[x] = lx = new List<int>();
                    if (!adj.TryGetValue(y, out var ly)) adj[y] = ly = new List<int>();
                    lx.Add(y); ly.Add(x);
                }
                var seen = new HashSet<int>();
                var q = new Queue<int>();
                int start = adj.Keys.First();
                seen.Add(start); q.Enqueue(start);
                while (q.Count > 0) {
                    int cur = q.Dequeue();
                    foreach (int nxt in adj[cur])
                        if (seen.Add(nxt)) q.Enqueue(nxt);
                }
                if (seen.Count != adj.Count)
                    return $"bowtie vertex {vid} ({seen.Count}/{adj.Count} link vertices in first fan)";
            }
            return "";
        }

        public static List<ComponentInfo> Components(DMesh3 m)
        {
            var res = new List<ComponentInfo>();
            if (m == null || m.TriangleCount == 0) return res;
            var tids = new List<int>();
            var triIdx = new Dictionary<int, int>();
            foreach (int t in m.TriangleIndices()) {
                triIdx[t] = tids.Count;
                tids.Add(t);
            }
            int n = tids.Count;
            int[] parent = new int[n];
            for (int i = 0; i < n; ++i) parent[i] = i;
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[a] = b; }

            var edgeFirst = new Dictionary<(int, int), int>();
            var edgeCount = new Dictionary<(int, int), int>();
            for (int i = 0; i < n; ++i) {
                Index3i tv = m.GetTriangle(tids[i]);
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    int u = vs[k], v = vs[(k + 1) % 3];
                    var ek = u < v ? (u, v) : (v, u);
                    if (edgeFirst.TryGetValue(ek, out int prev)) Union(i, prev);
                    else edgeFirst[ek] = i;
                    edgeCount.TryGetValue(ek, out int c);
                    edgeCount[ek] = c + 1;
                }
            }

            var groups = new Dictionary<int, ComponentInfo>();
            for (int i = 0; i < n; ++i) {
                int r = Find(i);
                if (!groups.TryGetValue(r, out var ci)) {
                    ci = new ComponentInfo {
                        IsClosed = true,
                        Min = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity),
                        Max = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity)
                    };
                    groups[r] = ci;
                }
                int tid = tids[i];
                ci.Triangles.Add(tid);
                Index3i tv = m.GetTriangle(tid);
                int[] vs = { tv.a, tv.b, tv.c };
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(vs[k]);
                    ci.Min = new Vector3d(Math.Min(ci.Min.x, p.x), Math.Min(ci.Min.y, p.y), Math.Min(ci.Min.z, p.z));
                    ci.Max = new Vector3d(Math.Max(ci.Max.x, p.x), Math.Max(ci.Max.y, p.y), Math.Max(ci.Max.z, p.z));
                    int u = vs[k], v = vs[(k + 1) % 3];
                    var ek = u < v ? (u, v) : (v, u);
                    if (edgeCount[ek] != 2) ci.IsClosed = false;
                }
            }

            foreach (var ci in groups.Values) {
                Vector3d c = ci.Center;
                double vol6 = 0.0, area = 0.0;
                foreach (int tid in ci.Triangles) {
                    Index3i tv = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(tv.a) - c;
                    Vector3d b = m.GetVertex(tv.b) - c;
                    Vector3d d = m.GetVertex(tv.c) - c;
                    vol6 += a.Dot(b.Cross(d));
                    area += 0.5 * (b - a).Cross(d - a).Length;
                }
                ci.SignedVolume = vol6 / 6.0;
                ci.Area = area;
                res.Add(ci);
            }
            res.Sort((x, y) => Math.Abs(y.SignedVolume).CompareTo(Math.Abs(x.SignedVolume)));
            return res;
        }

        public static double PointTriangleDistSq(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d ab = b - a, ac = c - a, ap = p - a;
            double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
            if (d1 <= 0 && d2 <= 0) return ap.LengthSquared;
            Vector3d bp = p - b;
            double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
            if (d3 >= 0 && d4 <= d3) return bp.LengthSquared;
            double vc = d1 * d4 - d3 * d2;
            if (vc <= 0 && d1 >= 0 && d3 <= 0) {
                double v = d1 / (d1 - d3);
                return (p - (a + v * ab)).LengthSquared;
            }
            Vector3d cp = p - c;
            double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
            if (d6 >= 0 && d5 <= d6) return cp.LengthSquared;
            double vb = d5 * d2 - d1 * d6;
            if (vb <= 0 && d2 >= 0 && d6 <= 0) {
                double w = d2 / (d2 - d6);
                return (p - (a + w * ac)).LengthSquared;
            }
            double va = d3 * d6 - d5 * d4;
            if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
                double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
                return (p - (b + w * (c - b))).LengthSquared;
            }
            double denom = 1.0 / (va + vb + vc);
            double v2 = vb * denom, w2 = vc * denom;
            return (p - (a + ab * v2 + ac * w2)).LengthSquared;
        }

        sealed class ExactSortedTriSet
        {
            readonly Vector3d[] A, B, C;
            readonly double[] MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            readonly int[] Order;
            readonly double[] SortedMinX;
            readonly double[] PrefixMaxX;
            public int Count { get { return A.Length; } }

            public ExactSortedTriSet(DMesh3 m)
            {
                int n = m.TriangleCount;
                A = new Vector3d[n]; B = new Vector3d[n]; C = new Vector3d[n];
                MinX = new double[n]; MaxX = new double[n];
                MinY = new double[n]; MaxY = new double[n];
                MinZ = new double[n]; MaxZ = new double[n];
                Order = new int[n];
                int k = 0;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                    if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c))
                        throw new ArgumentException($"Non-finite vertex in triangle {t}");
                    A[k] = a; B[k] = b; C[k] = c;
                    MinX[k] = Math.Min(a.x, Math.Min(b.x, c.x)); MaxX[k] = Math.Max(a.x, Math.Max(b.x, c.x));
                    MinY[k] = Math.Min(a.y, Math.Min(b.y, c.y)); MaxY[k] = Math.Max(a.y, Math.Max(b.y, c.y));
                    MinZ[k] = Math.Min(a.z, Math.Min(b.z, c.z)); MaxZ[k] = Math.Max(a.z, Math.Max(b.z, c.z));
                    Order[k] = k;
                    k++;
                }
                Array.Sort(Order, (i, j) => MinX[i].CompareTo(MinX[j]));
                SortedMinX = new double[n];
                PrefixMaxX = new double[n];
                double runMax = double.NegativeInfinity;
                for (int i = 0; i < n; ++i) {
                    int idx = Order[i];
                    SortedMinX[i] = MinX[idx];
                    if (MaxX[idx] > runMax) runMax = MaxX[idx];
                    PrefixMaxX[i] = runMax;
                }
            }

            public double ExactMinDistSq(Vector3d p)
            {
                int n = Order.Length;
                if (n == 0) return double.PositiveInfinity;
                int lo = 0, hi = n;
                while (lo < hi) {
                    int mid = (lo + hi) >> 1;
                    if (SortedMinX[mid] < p.x) lo = mid + 1;
                    else hi = mid;
                }
                int start = lo < n ? lo : n - 1;
                double bestSq = PointTriangleDistSq(p, A[Order[start]], B[Order[start]], C[Order[start]]);
                for (int i = start + 1; i < n; ++i) {
                    double dx = SortedMinX[i] - p.x;
                    if (dx * dx >= bestSq) break;
                    int idx = Order[i];
                    double dsq = BoxLowerBoundSq(p, idx);
                    if (dsq < bestSq) {
                        double exact = PointTriangleDistSq(p, A[idx], B[idx], C[idx]);
                        if (exact < bestSq) bestSq = exact;
                    }
                }
                for (int i = start - 1; i >= 0; --i) {
                    double dxPre = p.x - PrefixMaxX[i];
                    if (dxPre > 0 && dxPre * dxPre >= bestSq) break;
                    int idx = Order[i];
                    double dsq = BoxLowerBoundSq(p, idx);
                    if (dsq < bestSq) {
                        double exact = PointTriangleDistSq(p, A[idx], B[idx], C[idx]);
                        if (exact < bestSq) bestSq = exact;
                    }
                }
                return bestSq;
            }

            double BoxLowerBoundSq(Vector3d p, int idx)
            {
                double dx = p.x < MinX[idx] ? MinX[idx] - p.x : (p.x > MaxX[idx] ? p.x - MaxX[idx] : 0.0);
                double dy = p.y < MinY[idx] ? MinY[idx] - p.y : (p.y > MaxY[idx] ? p.y - MaxY[idx] : 0.0);
                double dz = p.z < MinZ[idx] ? MinZ[idx] - p.z : (p.z > MaxZ[idx] ? p.z - MaxZ[idx] : 0.0);
                return dx * dx + dy * dy + dz * dz;
            }
        }

        static readonly double[,] SampleBary10 = {
            { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 },
            { 0.5, 0.5, 0.0 }, { 0.0, 0.5, 0.5 }, { 0.5, 0.0, 0.5 },
            { 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0 },
            { 2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0 },
            { 1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0 },
            { 1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0 }
        };

        public static double BruteForceDistance(DMesh3 m, Vector3d p)
        {
            double bestSq = double.PositiveInfinity;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                double d = PointTriangleDistSq(p, m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
                if (d < bestSq) bestSq = d;
            }
            return Math.Sqrt(bestSq);
        }

        public static (double maxDist, Vector3d worstPoint, int worstTri, int samplesChecked) DirectedSurfaceDistance(DMesh3 source, DMesh3 target)
        {
            if (source == null) throw new ArgumentNullException(nameof(source));
            if (target == null) throw new ArgumentNullException(nameof(target));
            if (source.TriangleCount == 0 && target.TriangleCount == 0)
                return (0.0, Vector3d.Zero, -1, 0);
            if (source.TriangleCount == 0)
                return (0.0, Vector3d.Zero, -1, 0);
            if (target.TriangleCount == 0) {
                int firstT = source.TriangleIndices().First();
                Vector3d p0 = source.GetVertex(source.GetTriangle(firstT).a);
                return (double.PositiveInfinity, p0, firstT, 1);
            }
            var targetSet = new ExactSortedTriSet(target);
            double maxSq = -1.0;
            Vector3d worstPt = Vector3d.Zero;
            int worstTri = -1;
            int samples = 0;
            foreach (int t in source.TriangleIndices()) {
                Index3i tv = source.GetTriangle(t);
                Vector3d a = source.GetVertex(tv.a), b = source.GetVertex(tv.b), c = source.GetVertex(tv.c);
                if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c))
                    throw new ArgumentException($"Non-finite vertex in source triangle {t}");
                for (int s = 0; s < 10; ++s) {
                    Vector3d p = SampleBary10[s, 0] * a + SampleBary10[s, 1] * b + SampleBary10[s, 2] * c;
                    double dsq = targetSet.ExactMinDistSq(p);
                    samples++;
                    if (dsq > maxSq) {
                        maxSq = dsq;
                        worstPt = p;
                        worstTri = t;
                    }
                }
            }
            return (Math.Sqrt(Math.Max(0.0, maxSq)), worstPt, worstTri, samples);
        }

        public static SurfaceDistanceReport SurfaceDistanceBothWays(DMesh3 expected, DMesh3 actual)
        {
            var lost = DirectedSurfaceDistance(expected, actual);
            var added = DirectedSurfaceDistance(actual, expected);
            return new SurfaceDistanceReport {
                LostMax = lost.maxDist,
                LostPoint = lost.worstPoint,
                LostSourceTri = lost.worstTri,
                LostSamplesChecked = lost.samplesChecked,
                AddedMax = added.maxDist,
                AddedPoint = added.worstPoint,
                AddedSourceTri = added.worstTri,
                AddedSamplesChecked = added.samplesChecked
            };
        }

        /// <summary>
        /// Checks that every point on <paramref name="result"/> (10 deterministic points per triangle)
        /// lies on at least one of <paramref name="sourceSurfaces"/> or on the optional cut plane
        /// (planeOrigin, planeNormal). Uses exact brute-force PointTriangleDistSq with sorted X-sweep.
        /// </summary>
        public static SurfaceContainmentReport EveryPointOnSurfacesOrPlane(
            DMesh3 result,
            IReadOnlyList<DMesh3> sourceSurfaces,
            Vector3d? planeOrigin = null,
            Vector3d? planeNormal = null)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            var rep = new SurfaceContainmentReport();
            if (result.TriangleCount == 0) return rep;

            var sets = new List<ExactSortedTriSet>();
            if (sourceSurfaces != null) {
                foreach (var sm in sourceSurfaces)
                    if (sm != null && sm.TriangleCount > 0)
                        sets.Add(new ExactSortedTriSet(sm));
            }
            bool hasPlane = planeOrigin.HasValue && planeNormal.HasValue;
            Vector3d pO = hasPlane ? planeOrigin.Value : Vector3d.Zero;
            Vector3d pN = hasPlane ? planeNormal.Value.Normalized : Vector3d.AxisZ;

            double maxSq = -1.0;
            foreach (int t in result.TriangleIndices()) {
                Index3i tv = result.GetTriangle(t);
                Vector3d a = result.GetVertex(tv.a), b = result.GetVertex(tv.b), c = result.GetVertex(tv.c);
                if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c))
                    throw new ArgumentException($"Non-finite vertex in result triangle {t}");
                for (int s = 0; s < 10; ++s) {
                    Vector3d p = SampleBary10[s, 0] * a + SampleBary10[s, 1] * b + SampleBary10[s, 2] * c;
                    double bestSq = double.PositiveInfinity;
                    for (int si = 0; si < sets.Count; ++si) {
                        double dsq = sets[si].ExactMinDistSq(p);
                        if (dsq < bestSq) bestSq = dsq;
                    }
                    if (hasPlane) {
                        double pd = (p - pO).Dot(pN);
                        double pdSq = pd * pd;
                        if (pdSq < bestSq) bestSq = pdSq;
                    }
                    rep.SamplesChecked++;
                    if (bestSq > maxSq) {
                        maxSq = bestSq;
                        rep.WorstPoint = p;
                        rep.WorstTri = t;
                    }
                }
            }
            rep.MaxDist = Math.Sqrt(Math.Max(0.0, maxSq));
            return rep;
        }

        // =========================================================================
        // Exact IEEE-754 -> BigInteger exact arithmetic (zero library code)
        // =========================================================================

        static void DecomposeDoubleExact(double x, out long mantissa, out int exp)
        {
            if (double.IsNaN(x) || double.IsInfinity(x))
                throw new ArgumentException($"Non-finite coordinate {x} in exact predicate");
            long bits = BitConverter.DoubleToInt64Bits(x);
            long rawExp = (bits >> 52) & 0x7FFL;
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (rawExp == 0 && frac == 0) { mantissa = 0; exp = 0; return; }
            bool neg = bits < 0;
            if (rawExp == 0) { mantissa = frac; exp = -1074; }
            else { mantissa = (1L << 52) | frac; exp = (int)rawExp - 1075; }
            while ((mantissa & 1L) == 0) { mantissa >>= 1; exp++; }
            if (neg) mantissa = -mantissa;
        }

        public readonly struct Big3
        {
            public readonly BigInteger X, Y, Z;
            public Big3(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
            public static Big3 operator +(Big3 a, Big3 b) { return new Big3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
            public static Big3 operator -(Big3 a, Big3 b) { return new Big3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
            public static Big3 Cross(Big3 a, Big3 b)
            {
                return new Big3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
            }
            public static BigInteger Dot(Big3 a, Big3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
            public bool IsZero { get { return X.IsZero && Y.IsZero && Z.IsZero; } }
            public bool EqualsExact(Big3 o) { return X == o.X && Y == o.Y && Z == o.Z; }
        }

        public static BigInteger Orient3d(Big3 a, Big3 b, Big3 c, Big3 d)
        {
            return Big3.Dot(Big3.Cross(b - a, c - a), d - a);
        }

        static BigInteger Orient2d(BigInteger ax, BigInteger ay, BigInteger bx, BigInteger by, BigInteger cx, BigInteger cy)
        {
            return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        }

        static Big3 ToBig3(Vector3d p, int minExp)
        {
            BigInteger Conv(double v)
            {
                DecomposeDoubleExact(v, out long m, out int e);
                if (m == 0) return BigInteger.Zero;
                return new BigInteger(m) << (e - minExp);
            }
            return new Big3(Conv(p.x), Conv(p.y), Conv(p.z));
        }

        static int MinExponentOf(params IEnumerable<Vector3d>[] pointLists)
        {
            int minExp = int.MaxValue;
            foreach (var list in pointLists) {
                foreach (Vector3d p in list) {
                    DecomposeDoubleExact(p.x, out long mx, out int ex); if (mx != 0 && ex < minExp) minExp = ex;
                    DecomposeDoubleExact(p.y, out long my, out int ey); if (my != 0 && ey < minExp) minExp = ey;
                    DecomposeDoubleExact(p.z, out long mz, out int ez); if (mz != 0 && ez < minExp) minExp = ez;
                }
            }
            return minExp == int.MaxValue ? 0 : minExp;
        }

        /// <summary>
        /// Exact-fraction (BigInteger) representation of a closed mesh for exact rational point-in-solid
        /// winding evaluation. Zero floating-point decisions; zero library code.
        /// </summary>
        public sealed class ExactSolid
        {
            public readonly int MinExp;
            readonly Big3[] A, B, C;
            readonly Big3[] N;
            readonly double[] MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
            readonly Vector3d BoxLo, BoxHi;
            readonly double Pad;

            public ExactSolid(DMesh3 m)
            {
                if (m == null) throw new ArgumentNullException(nameof(m));
                var pts = new List<Vector3d>(m.VertexCount);
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    pts.Add(m.GetVertex(tv.a)); pts.Add(m.GetVertex(tv.b)); pts.Add(m.GetVertex(tv.c));
                }
                MinExp = MinExponentOf(pts);
                int n = m.TriangleCount;
                A = new Big3[n]; B = new Big3[n]; C = new Big3[n]; N = new Big3[n];
                MinX = new double[n]; MaxX = new double[n];
                MinY = new double[n]; MaxY = new double[n];
                MinZ = new double[n]; MaxZ = new double[n];
                double gx0 = double.PositiveInfinity, gy0 = double.PositiveInfinity, gz0 = double.PositiveInfinity;
                double gx1 = double.NegativeInfinity, gy1 = double.NegativeInfinity, gz1 = double.NegativeInfinity;
                double maxAbs = 1.0;
                int k = 0;
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                    A[k] = ToBig3(a, MinExp); B[k] = ToBig3(b, MinExp); C[k] = ToBig3(c, MinExp);
                    N[k] = Big3.Cross(B[k] - A[k], C[k] - A[k]);
                    MinX[k] = Math.Min(a.x, Math.Min(b.x, c.x)); MaxX[k] = Math.Max(a.x, Math.Max(b.x, c.x));
                    MinY[k] = Math.Min(a.y, Math.Min(b.y, c.y)); MaxY[k] = Math.Max(a.y, Math.Max(b.y, c.y));
                    MinZ[k] = Math.Min(a.z, Math.Min(b.z, c.z)); MaxZ[k] = Math.Max(a.z, Math.Max(b.z, c.z));
                    if (MinX[k] < gx0) gx0 = MinX[k]; if (MaxX[k] > gx1) gx1 = MaxX[k];
                    if (MinY[k] < gy0) gy0 = MinY[k]; if (MaxY[k] > gy1) gy1 = MaxY[k];
                    if (MinZ[k] < gz0) gz0 = MinZ[k]; if (MaxZ[k] > gz1) gz1 = MaxZ[k];
                    maxAbs = Math.Max(maxAbs, Math.Max(Math.Abs(MinX[k]), Math.Max(Math.Abs(MaxX[k]),
                             Math.Max(Math.Abs(MinY[k]), Math.Max(Math.Abs(MaxY[k]),
                             Math.Max(Math.Abs(MinZ[k]), Math.Abs(MaxZ[k])))))));
                    k++;
                }
                BoxLo = new Vector3d(gx0, gy0, gz0);
                BoxHi = new Vector3d(gx1, gy1, gz1);
                Pad = 1e-8 * maxAbs + 1e-12;
            }

            static readonly (long dx, long dy, long dz)[] RayDirs = {
                (13, 7, 5), (17, -11, 3), (23, 19, -7), (31, -13, 29),
                (41, 37, 11), (53, -43, 17), (67, 29, -59), (83, -71, 47),
                (97, 61, 37), (109, -89, 73), (127, 101, -67), (149, -113, 89)
            };

            static bool PointOnClosedTriExact(Big3 p, Big3 a, Big3 b, Big3 c, Big3 n)
            {
                if (n.IsZero) {
                    // Collinear/degenerate triangle: check bounding box + exact segment collinearity
                    return PointOnSegmentExact(p, a, b) || PointOnSegmentExact(p, b, c) || PointOnSegmentExact(p, c, a);
                }
                if (!Big3.Dot(n, p - a).IsZero) return false;
                BigInteger ax = BigInteger.Abs(n.X), ay = BigInteger.Abs(n.Y), az = BigInteger.Abs(n.Z);
                BigInteger o1, o2, o3;
                if (ax >= ay && ax >= az) {
                    o1 = Orient2d(a.Y, a.Z, b.Y, b.Z, p.Y, p.Z);
                    o2 = Orient2d(b.Y, b.Z, c.Y, c.Z, p.Y, p.Z);
                    o3 = Orient2d(c.Y, c.Z, a.Y, a.Z, p.Y, p.Z);
                } else if (ay >= ax && ay >= az) {
                    o1 = Orient2d(a.Z, a.X, b.Z, b.X, p.Z, p.X);
                    o2 = Orient2d(b.Z, b.X, c.Z, c.X, p.Z, p.X);
                    o3 = Orient2d(c.Z, c.X, a.Z, a.X, p.Z, p.X);
                } else {
                    o1 = Orient2d(a.X, a.Y, b.X, b.Y, p.X, p.Y);
                    o2 = Orient2d(b.X, b.Y, c.X, c.Y, p.X, p.Y);
                    o3 = Orient2d(c.X, c.Y, a.X, a.Y, p.X, p.Y);
                }
                return (o1 >= 0 && o2 >= 0 && o3 >= 0) || (o1 <= 0 && o2 <= 0 && o3 <= 0);
            }

            static bool PointOnSegmentExact(Big3 p, Big3 a, Big3 b)
            {
                if (!Big3.Cross(b - a, p - a).IsZero) return false;
                return Big3.Dot(p - a, b - a) >= 0 && Big3.Dot(p - b, a - b) >= 0;
            }

            static bool RayIntersectsBoxLoose(Vector3d p, double dx, double dy, double dz,
                double bx0, double bx1, double by0, double by1, double bz0, double bz1, double pad)
            {
                double tmin = 0.0, tmax = double.PositiveInfinity;
                double[] o = { p.x, p.y, p.z };
                double[] d = { dx, dy, dz };
                double[] lo = { bx0 - pad, by0 - pad, bz0 - pad };
                double[] hi = { bx1 + pad, by1 + pad, bz1 + pad };
                for (int i = 0; i < 3; ++i) {
                    double inv = 1.0 / d[i];
                    double t0 = (lo[i] - o[i]) * inv;
                    double t1 = (hi[i] - o[i]) * inv;
                    if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; }
                    if (t0 > tmin) tmin = t0;
                    if (t1 < tmax) tmax = t1;
                    if (tmax < tmin) return false;
                }
                return tmax >= 0.0;
            }

            /// <summary>
            /// Computes the exact integer winding number of query point <paramref name="pt"/> using
            /// 100% exact BigInteger arithmetic. Never silently skips: throws if no ray avoids edges.
            /// </summary>
            public int ExactWinding(Vector3d pt, out bool onSurface)
            {
                onSurface = false;
                if (A.Length == 0) return 0;
                if (!IsFinite(pt)) throw new ArgumentException($"Non-finite query point {pt}");
                // Quick strict outside-box check (with safe padding)
                if (pt.x < BoxLo.x - Pad || pt.x > BoxHi.x + Pad ||
                    pt.y < BoxLo.y - Pad || pt.y > BoxHi.y + Pad ||
                    pt.z < BoxLo.z - Pad || pt.z > BoxHi.z + Pad)
                    return 0;

                // Lift point and mesh to common binary exponent if pt has finer exponent than mesh
                DecomposeDoubleExact(pt.x, out long mx, out int ex);
                DecomposeDoubleExact(pt.y, out long my, out int ey);
                DecomposeDoubleExact(pt.z, out long mz, out int ez);
                int pMin = MinExp;
                if (mx != 0 && ex < pMin) pMin = ex;
                if (my != 0 && ey < pMin) pMin = ey;
                if (mz != 0 && ez < pMin) pMin = ez;
                int shiftMesh = MinExp - pMin;
                Big3 P = ToBig3(pt, pMin);

                // First check exact on-surface for any triangle whose padded box contains pt
                for (int i = 0; i < A.Length; ++i) {
                    if (pt.x < MinX[i] - Pad || pt.x > MaxX[i] + Pad ||
                        pt.y < MinY[i] - Pad || pt.y > MaxY[i] + Pad ||
                        pt.z < MinZ[i] - Pad || pt.z > MaxZ[i] + Pad)
                        continue;
                    Big3 ai = shiftMesh == 0 ? A[i] : new Big3(A[i].X << shiftMesh, A[i].Y << shiftMesh, A[i].Z << shiftMesh);
                    Big3 bi = shiftMesh == 0 ? B[i] : new Big3(B[i].X << shiftMesh, B[i].Y << shiftMesh, B[i].Z << shiftMesh);
                    Big3 ci = shiftMesh == 0 ? C[i] : new Big3(C[i].X << shiftMesh, C[i].Y << shiftMesh, C[i].Z << shiftMesh);
                    Big3 ni = shiftMesh == 0 ? N[i] : Big3.Cross(bi - ai, ci - ai);
                    if (PointOnClosedTriExact(P, ai, bi, ci, ni)) {
                        onSurface = true;
                        return 0;
                    }
                }

                // Cast exact ray in deterministic non-degenerate direction
                for (int r = 0; r < RayDirs.Length; ++r) {
                    long dx = RayDirs[r].dx, dy = RayDirs[r].dy, dz = RayDirs[r].dz;
                    Big3 D = new Big3(dx, dy, dz);
                    int winding = 0;
                    bool degenerate = false;

                    for (int i = 0; i < A.Length; ++i) {
                        if (!RayIntersectsBoxLoose(pt, dx, dy, dz, MinX[i], MaxX[i], MinY[i], MaxY[i], MinZ[i], MaxZ[i], Pad))
                            continue;
                        Big3 ai = shiftMesh == 0 ? A[i] : new Big3(A[i].X << shiftMesh, A[i].Y << shiftMesh, A[i].Z << shiftMesh);
                        Big3 bi = shiftMesh == 0 ? B[i] : new Big3(B[i].X << shiftMesh, B[i].Y << shiftMesh, B[i].Z << shiftMesh);
                        Big3 ci = shiftMesh == 0 ? C[i] : new Big3(C[i].X << shiftMesh, C[i].Y << shiftMesh, C[i].Z << shiftMesh);
                        Big3 ni = shiftMesh == 0 ? N[i] : Big3.Cross(bi - ai, ci - ai);
                        if (ni.IsZero) continue;

                        BigInteger denom = Big3.Dot(ni, D);
                        BigInteger sA = Big3.Dot(ni, P - ai);
                        if (denom.IsZero) {
                            if (sA.IsZero) { degenerate = true; break; }
                            continue;
                        }
                        if (sA.IsZero) continue; // plane hit at t = 0 (strictly outside tri since onSurface==false)
                        int denomSign = denom.Sign;
                        int sASign = sA.Sign;
                        if (denomSign == sASign) continue; // t = -sA / denom < 0 (behind ray)

                        Big3 ap = ai - P, bp = bi - P, cp = ci - P;
                        BigInteger o0 = Big3.Dot(D, Big3.Cross(ap, bp));
                        BigInteger o1 = Big3.Dot(D, Big3.Cross(bp, cp));
                        BigInteger o2 = Big3.Dot(D, Big3.Cross(cp, ap));
                        if (denomSign > 0) {
                            if (o0.Sign > 0 && o1.Sign > 0 && o2.Sign > 0) winding++;
                            else if (o0.Sign >= 0 && o1.Sign >= 0 && o2.Sign >= 0) { degenerate = true; break; }
                        } else {
                            if (o0.Sign < 0 && o1.Sign < 0 && o2.Sign < 0) winding--;
                            else if (o0.Sign <= 0 && o1.Sign <= 0 && o2.Sign <= 0) { degenerate = true; break; }
                        }
                    }

                    if (!degenerate)
                        return winding;
                }
                throw new InvalidOperationException($"ExactSolid.ExactWinding: all {RayDirs.Length} ray directions hit a triangle edge/vertex at {pt}");
            }
        }

        /// <summary>Exact BigInteger sign of (p - planeOrigin) . planeNormal: +1 positive side, -1 negative side, 0 on plane.</summary>
        public static int ExactPlaneSide(Vector3d planeOrigin, Vector3d planeNormal, Vector3d p)
        {
            int minExp = MinExponentOf(new[] { planeOrigin, planeNormal, p });
            Big3 O = ToBig3(planeOrigin, minExp);
            Big3 N = ToBig3(planeNormal, minExp);
            Big3 P = ToBig3(p, minExp);
            return Big3.Dot(P - O, N).Sign;
        }

        // =========================================================================
        // Exact BigInteger triangle-triangle self-intersection scan (NO 4,000-tri skip!)
        // =========================================================================

        sealed class ExactTri
        {
            public int Tid;
            public int Va, Vb, Vc;
            public Big3 A, B, C, Normal;
            public bool IsZeroArea;
            public double MinX, MaxX, MinY, MaxY, MinZ, MaxZ;
        }

        public static ExactIntersectionReport CheckExactIntersections(DMesh3 m, HashSet<int> onlyPairsTouching = null, int maxTriangles = 0)
        {
            var rep = new ExactIntersectionReport();
            if (m == null || m.TriangleCount == 0) return rep;
            if (maxTriangles > 0 && m.TriangleCount > maxTriangles)
                throw new InvalidOperationException($"CheckExactIntersections: mesh has {m.TriangleCount} triangles which exceeds explicit cap maxTriangles={maxTriangles}");

            var verts = new List<Vector3d>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                verts.Add(m.GetVertex(tv.a)); verts.Add(m.GetVertex(tv.b)); verts.Add(m.GetVertex(tv.c));
            }
            int minExp = MinExponentOf(verts);

            var tris = new List<ExactTri>(m.TriangleCount);
            var posMap = new Dictionary<(BigInteger, BigInteger, BigInteger), int>();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (!IsFinite(p)) throw new ArgumentException($"Non-finite vertex {v}");
                Big3 bp = ToBig3(p, minExp);
                var key = (bp.X, bp.Y, bp.Z);
                if (posMap.TryGetValue(key, out _)) rep.CoincidentVertexPairs++;
                else posMap[key] = v;
            }

            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                Big3 ba = ToBig3(a, minExp), bb = ToBig3(b, minExp), bc = ToBig3(c, minExp);
                Big3 n = Big3.Cross(bb - ba, bc - ba);
                bool zero = n.IsZero;
                if (zero) rep.ZeroAreaTriangles++;
                tris.Add(new ExactTri {
                    Tid = t, Va = tv.a, Vb = tv.b, Vc = tv.c, A = ba, B = bb, C = bc, Normal = n, IsZeroArea = zero,
                    MinX = Math.Min(a.x, Math.Min(b.x, c.x)), MaxX = Math.Max(a.x, Math.Max(b.x, c.x)),
                    MinY = Math.Min(a.y, Math.Min(b.y, c.y)), MaxY = Math.Max(a.y, Math.Max(b.y, c.y)),
                    MinZ = Math.Min(a.z, Math.Min(b.z, c.z)), MaxZ = Math.Max(a.z, Math.Max(b.z, c.z))
                });
            }
            rep.TrianglesChecked = tris.Count;

            double rx = tris.Max(t => t.MaxX) - tris.Min(t => t.MinX);
            double ry = tris.Max(t => t.MaxY) - tris.Min(t => t.MinY);
            double rz = tris.Max(t => t.MaxZ) - tris.Min(t => t.MinZ);
            int axis = (rx >= ry && rx >= rz) ? 0 : (ry >= rz ? 1 : 2);
            tris.Sort((u, v) => axis == 0 ? u.MinX.CompareTo(v.MinX) : (axis == 1 ? u.MinY.CompareTo(v.MinY) : u.MinZ.CompareTo(v.MinZ)));

            for (int i = 0; i < tris.Count; ++i) {
                var t1 = tris[i];
                if (t1.IsZeroArea) continue;
                double max1 = axis == 0 ? t1.MaxX : (axis == 1 ? t1.MaxY : t1.MaxZ);
                for (int j = i + 1; j < tris.Count; ++j) {
                    var t2 = tris[j];
                    double min2 = axis == 0 ? t2.MinX : (axis == 1 ? t2.MinY : t2.MinZ);
                    if (min2 > max1) break;
                    if (t2.IsZeroArea) continue;
                    if (onlyPairsTouching != null && !onlyPairsTouching.Contains(t1.Tid) && !onlyPairsTouching.Contains(t2.Tid))
                        continue;
                    if (t1.MaxX < t2.MinX || t2.MaxX < t1.MinX ||
                        t1.MaxY < t2.MinY || t2.MaxY < t1.MinY ||
                        t1.MaxZ < t2.MinZ || t2.MaxZ < t1.MinZ)
                        continue;

                    int shared = CountSharedVertexPositions(t1, t2);
                    if (shared == 3) {
                        rep.CoplanarOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"duplicate tris ({t1.Tid},{t2.Tid})";
                        continue;
                    }
                    if (shared == 2) {
                        if (SharedEdgeOverlapExact(t1, t2)) {
                            rep.SharedEdgeOverlapPairs++;
                            if (rep.FirstDetail == "") rep.FirstDetail = $"shared-edge fold tris ({t1.Tid},{t2.Tid})";
                        }
                        continue;
                    }
                    if (shared == 1) {
                        int kind = SharedVertexOverlapOrCrossExact(t1, t2);
                        if (kind == 1) {
                            rep.CrossingPairs++;
                            if (rep.FirstDetail == "") rep.FirstDetail = $"shared-vtx crossing tris ({t1.Tid},{t2.Tid})";
                        } else if (kind == 2) {
                            rep.CoplanarOverlapPairs++;
                            if (rep.FirstDetail == "") rep.FirstDetail = $"shared-vtx coplanar tris ({t1.Tid},{t2.Tid})";
                        }
                        continue;
                    }

                    int res = DisjointTrisIntersectExact(t1, t2);
                    if (res == 1) {
                        rep.CrossingPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"crossing tris ({t1.Tid},{t2.Tid})";
                    } else if (res == 2) {
                        rep.CoplanarOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"coplanar overlap tris ({t1.Tid},{t2.Tid})";
                    }
                }
            }
            return rep;
        }

        static int CountSharedVertexPositions(ExactTri t1, ExactTri t2)
        {
            Big3[] p1 = { t1.A, t1.B, t1.C };
            Big3[] p2 = { t2.A, t2.B, t2.C };
            int s = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (p1[i].EqualsExact(p2[j])) { s++; break; }
            return s;
        }

        static bool SharedEdgeOverlapExact(ExactTri t1, ExactTri t2)
        {
            Big3[] p1 = { t1.A, t1.B, t1.C };
            Big3[] p2 = { t2.A, t2.B, t2.C };
            Big3 u = default(Big3), v = default(Big3), o1 = default(Big3), o2 = default(Big3);
            bool foundU = false;
            for (int i = 0; i < 3; ++i) {
                bool match = false;
                for (int j = 0; j < 3; ++j) if (p1[i].EqualsExact(p2[j])) { match = true; break; }
                if (match) { if (!foundU) { u = p1[i]; foundU = true; } else v = p1[i]; }
                else o1 = p1[i];
            }
            for (int j = 0; j < 3; ++j)
                if (!p2[j].EqualsExact(u) && !p2[j].EqualsExact(v)) { o2 = p2[j]; break; }
            if (!Orient3d(u, v, o1, o2).IsZero) return false;
            Big3 e = v - u;
            Big3 c1 = Big3.Cross(e, o1 - u), c2 = Big3.Cross(e, o2 - u);
            return Big3.Dot(c1, c2).Sign > 0;
        }

        static int SharedVertexOverlapOrCrossExact(ExactTri t1, ExactTri t2)
        {
            Big3[] p1 = { t1.A, t1.B, t1.C };
            Big3[] p2 = { t2.A, t2.B, t2.C };
            Big3 s = default(Big3), a1 = default(Big3), b1 = default(Big3), a2 = default(Big3), b2 = default(Big3);
            int i1 = 0, i2 = 0;
            for (int i = 0; i < 3; ++i) {
                bool match = false;
                for (int j = 0; j < 3; ++j) if (p1[i].EqualsExact(p2[j])) { match = true; s = p1[i]; break; }
                if (!match) { if (i1++ == 0) a1 = p1[i]; else b1 = p1[i]; }
            }
            for (int j = 0; j < 3; ++j)
                if (!p2[j].EqualsExact(s)) { if (i2++ == 0) a2 = p2[j]; else b2 = p2[j]; }

            int da = Orient3d(t1.A, t1.B, t1.C, a2).Sign;
            int db = Orient3d(t1.A, t1.B, t1.C, b2).Sign;
            if (da == 0 && db == 0)
                return CoplanarTrianglesOverlap2D(t1, t2) ? 2 : 0;
            if (da * db > 0) return 0;

            int e1 = Orient3d(t2.A, t2.B, t2.C, a1).Sign;
            int e2 = Orient3d(t2.A, t2.B, t2.C, b1).Sign;
            if (e1 * e2 > 0) return 0;

            if (SegmentHitsTriInteriorOrOppEdge(a2, b2, s, a1, b1)) return 1;
            if (SegmentHitsTriInteriorOrOppEdge(a1, b1, s, a2, b2)) return 1;
            return 0;
        }

        static bool SegmentHitsTriInteriorOrOppEdge(Big3 p, Big3 q, Big3 s, Big3 a, Big3 b)
        {
            Big3 n = Big3.Cross(a - s, b - s);
            BigInteger sp = Big3.Dot(n, p - s), sq = Big3.Dot(n, q - s);
            if (sp.Sign * sq.Sign > 0) return false;
            if (sp.IsZero && sq.IsZero) return false;
            BigInteger d1 = Orient3d(p, q, s, a);
            BigInteger d2 = Orient3d(p, q, a, b);
            BigInteger d3 = Orient3d(p, q, b, s);
            bool pos = d1.Sign >= 0 && d2.Sign >= 0 && d3.Sign >= 0;
            bool neg = d1.Sign <= 0 && d2.Sign <= 0 && d3.Sign <= 0;
            if (!pos && !neg) return false;
            if (d1.IsZero && d3.IsZero) return false; // hits only shared vertex s
            return true;
        }

        static int DisjointTrisIntersectExact(ExactTri t1, ExactTri t2)
        {
            int s2a = Orient3d(t1.A, t1.B, t1.C, t2.A).Sign;
            int s2b = Orient3d(t1.A, t1.B, t1.C, t2.B).Sign;
            int s2c = Orient3d(t1.A, t1.B, t1.C, t2.C).Sign;
            if (s2a == 0 && s2b == 0 && s2c == 0)
                return CoplanarTrianglesOverlap2D(t1, t2) ? 2 : 0;
            if (s2a > 0 && s2b > 0 && s2c > 0) return 0;
            if (s2a < 0 && s2b < 0 && s2c < 0) return 0;

            int s1a = Orient3d(t2.A, t2.B, t2.C, t1.A).Sign;
            int s1b = Orient3d(t2.A, t2.B, t2.C, t1.B).Sign;
            int s1c = Orient3d(t2.A, t2.B, t2.C, t1.C).Sign;
            if (s1a > 0 && s1b > 0 && s1c > 0) return 0;
            if (s1a < 0 && s1b < 0 && s1c < 0) return 0;

            Big3[] e1 = { t1.A, t1.B, t1.C };
            Big3[] e2 = { t2.A, t2.B, t2.C };
            int[] f1 = { s1a, s1b, s1c };
            int[] f2 = { s2a, s2b, s2c };

            for (int k = 0; k < 3; ++k) {
                int kn = (k + 1) % 3;
                if (f2[k] * f2[kn] <= 0 && (f2[k] != 0 || f2[kn] != 0))
                    if (SegmentIntersectsClosedTri(e2[k], e2[kn], t1.A, t1.B, t1.C)) return 1;
                if (f1[k] * f1[kn] <= 0 && (f1[k] != 0 || f1[kn] != 0))
                    if (SegmentIntersectsClosedTri(e1[k], e1[kn], t2.A, t2.B, t2.C)) return 1;
            }
            return 0;
        }

        static bool SegmentIntersectsClosedTri(Big3 p, Big3 q, Big3 a, Big3 b, Big3 c)
        {
            BigInteger d1 = Orient3d(p, q, a, b);
            BigInteger d2 = Orient3d(p, q, b, c);
            BigInteger d3 = Orient3d(p, q, c, a);
            return (d1.Sign >= 0 && d2.Sign >= 0 && d3.Sign >= 0) || (d1.Sign <= 0 && d2.Sign <= 0 && d3.Sign <= 0);
        }

        static bool CoplanarTrianglesOverlap2D(ExactTri t1, ExactTri t2)
        {
            BigInteger ax = BigInteger.Abs(t1.Normal.X), ay = BigInteger.Abs(t1.Normal.Y), az = BigInteger.Abs(t1.Normal.Z);
            int drop = (ax >= ay && ax >= az) ? 0 : (ay >= az ? 1 : 2);
            (BigInteger, BigInteger) Proj(Big3 p) { return drop == 0 ? (p.Y, p.Z) : (drop == 1 ? (p.Z, p.X) : (p.X, p.Y)); }
            var P1 = new[] { Proj(t1.A), Proj(t1.B), Proj(t1.C) };
            var P2 = new[] { Proj(t2.A), Proj(t2.B), Proj(t2.C) };
            if (Orient2d(P1[0].Item1, P1[0].Item2, P1[1].Item1, P1[1].Item2, P1[2].Item1, P1[2].Item2) < 0)
                { var tmp = P1[1]; P1[1] = P1[2]; P1[2] = tmp; }
            if (Orient2d(P2[0].Item1, P2[0].Item2, P2[1].Item1, P2[1].Item2, P2[2].Item1, P2[2].Item2) < 0)
                { var tmp = P2[1]; P2[1] = P2[2]; P2[2] = tmp; }

            bool HasSepAxis((BigInteger, BigInteger)[] triA, (BigInteger, BigInteger)[] triB)
            {
                for (int i = 0; i < 3; ++i) {
                    var u = triA[i]; var v = triA[(i + 1) % 3];
                    bool allOutside = true;
                    for (int j = 0; j < 3; ++j)
                        if (Orient2d(u.Item1, u.Item2, v.Item1, v.Item2, triB[j].Item1, triB[j].Item2) > 0)
                            { allOutside = false; break; }
                    if (allOutside) return true;
                }
                return false;
            }
            return !HasSepAxis(P1, P2) && !HasSepAxis(P2, P1);
        }

        // =========================================================================
        // High-level T2 independent verification helpers
        // =========================================================================

        public static string ComparePartVolumes(DMesh3 expected, DMesh3 actual, MethodLimit lim)
        {
            double expTotal = SignedVolume(expected);
            double actTotal = SignedVolume(actual);
            double denomTotal = Math.Max(Math.Abs(expTotal), 1e-12);
            double errTotal = Math.Abs(actTotal - expTotal);
            if (errTotal > lim.TotalVolumeRelTol * denomTotal)
                return string.Format(CultureInfo.InvariantCulture,
                    "total volume mismatch ({0}): actual={1:G10}, expected={2:G10}, err={3:G4} > allowed={4:G4}",
                    lim.MethodName, actTotal, expTotal, errTotal, lim.TotalVolumeRelTol * denomTotal);

            var expComps = Components(expected);
            var actComps = Components(actual);
            if (lim.RequireExactComponentCount && expComps.Count != actComps.Count)
                return string.Format(CultureInfo.InvariantCulture,
                    "part count mismatch ({0}): actual={1} vs expected={2}", lim.MethodName, actComps.Count, expComps.Count);
            if (expComps.Count == actComps.Count) {
                bool[] used = new bool[actComps.Count];
                for (int i = 0; i < expComps.Count; ++i) {
                    var ec = expComps[i];
                    int bestJ = -1; double bestScore = double.PositiveInfinity;
                    for (int j = 0; j < actComps.Count; ++j) {
                        if (used[j]) continue;
                        if (Math.Sign(actComps[j].SignedVolume) != Math.Sign(ec.SignedVolume)) continue;
                        double score = (actComps[j].Center - ec.Center).Length + Math.Abs(actComps[j].SignedVolume - ec.SignedVolume);
                        if (score < bestScore) { bestScore = score; bestJ = j; }
                    }
                    if (bestJ < 0)
                        return $"part sign/matching mismatch ({lim.MethodName}) at expected comp {i}";
                    used[bestJ] = true;
                    double pErr = Math.Abs(actComps[bestJ].SignedVolume - ec.SignedVolume);
                    double pAllow = lim.PartVolumeRelTol * Math.Max(Math.Abs(ec.SignedVolume), 1e-12);
                    if (pErr > pAllow)
                        return string.Format(CultureInfo.InvariantCulture,
                            "part {0} volume mismatch ({1}): actual={2:G8}, expected={3:G8}, err={4:G4} > allowed={5:G4}",
                            i, lim.MethodName, actComps[bestJ].SignedVolume, ec.SignedVolume, pErr, pAllow);
                }
            }
            return "";
        }

        /// <summary>
        /// Samples deterministic points across input components, overlaps, and result components and checks
        /// EXACT BigInteger point-in-solid membership of <paramref name="result"/> against the exact
        /// boolean predicate <paramref name="expectedInside"/>(winding_of_inputs).
        /// Skips points within <paramref name="surfaceMargin"/> of any input or result triangle; refuses 0 checked points.
        /// </summary>
        public static string VerifyBooleanMembershipExact(
            IReadOnlyList<DMesh3> inputs,
            DMesh3 result,
            Func<int[], bool> expectedInside,
            int sampleCount,
            int seed,
            double surfaceMargin)
        {
            var exactInputs = new ExactSolid[inputs.Count];
            var inputSets = new ExactSortedTriSet[inputs.Count];
            for (int i = 0; i < inputs.Count; ++i) {
                exactInputs[i] = new ExactSolid(inputs[i]);
                inputSets[i] = new ExactSortedTriSet(inputs[i]);
            }
            ExactSolid exactRes = result != null && result.TriangleCount > 0 ? new ExactSolid(result) : null;
            ExactSortedTriSet resSet = result != null && result.TriangleCount > 0 ? new ExactSortedTriSet(result) : null;

            var rng = new Random(seed);
            var candidates = new List<Vector3d>();
            Vector3d allLo = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d allHi = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);

            foreach (var inp in inputs) {
                var comps = Components(inp);
                foreach (var c in comps) {
                    candidates.Add(c.Center);
                    allLo = new Vector3d(Math.Min(allLo.x, c.Min.x), Math.Min(allLo.y, c.Min.y), Math.Min(allLo.z, c.Min.z));
                    allHi = new Vector3d(Math.Max(allHi.x, c.Max.x), Math.Max(allHi.y, c.Max.y), Math.Max(allHi.z, c.Max.z));
                    for (int k = 0; k < 12; ++k)
                        candidates.Add(new Vector3d(
                            c.Min.x + rng.NextDouble() * (c.Max.x - c.Min.x),
                            c.Min.y + rng.NextDouble() * (c.Max.y - c.Min.y),
                            c.Min.z + rng.NextDouble() * (c.Max.z - c.Min.z)));
                }
            }
            if (result != null && result.TriangleCount > 0) {
                foreach (var c in Components(result)) {
                    candidates.Add(c.Center);
                    for (int k = 0; k < 8; ++k)
                        candidates.Add(new Vector3d(
                            c.Min.x + rng.NextDouble() * (c.Max.x - c.Min.x),
                            c.Min.y + rng.NextDouble() * (c.Max.y - c.Min.y),
                            c.Min.z + rng.NextDouble() * (c.Max.z - c.Min.z)));
                }
            }
            Vector3d pad = 0.05 * (allHi - allLo);
            for (int k = 0; k < sampleCount; ++k)
                candidates.Add(new Vector3d(
                    (allLo.x - pad.x) + rng.NextDouble() * ((allHi.x - allLo.x) + 2 * pad.x),
                    (allLo.y - pad.y) + rng.NextDouble() * ((allHi.y - allLo.y) + 2 * pad.y),
                    (allLo.z - pad.z) + rng.NextDouble() * ((allHi.z - allLo.z) + 2 * pad.z)));

            double marginSq = surfaceMargin * surfaceMargin;
            int checkedPts = 0, wrong = 0;
            string firstWrong = "";
            int[] wIn = new int[inputs.Count];

            foreach (Vector3d p in candidates) {
                bool nearSurf = false;
                for (int i = 0; i < inputSets.Length; ++i)
                    if (inputSets[i].ExactMinDistSq(p) <= marginSq) { nearSurf = true; break; }
                if (!nearSurf && resSet != null && resSet.ExactMinDistSq(p) <= marginSq)
                    nearSurf = true;
                if (nearSurf) continue;

                bool onAny = false;
                for (int i = 0; i < exactInputs.Length; ++i) {
                    wIn[i] = exactInputs[i].ExactWinding(p, out bool onS);
                    if (onS) { onAny = true; break; }
                }
                if (onAny) continue;

                int wOut = 0;
                if (exactRes != null) {
                    wOut = exactRes.ExactWinding(p, out bool onOut);
                    if (onOut) continue;
                }
                checkedPts++;
                int want = expectedInside(wIn) ? 1 : 0;
                if (wOut != want) {
                    wrong++;
                    if (firstWrong == "")
                        firstWrong = string.Format(CultureInfo.InvariantCulture,
                            "at ({0:G6},{1:G6},{2:G6}): wOut={3}, want={4}, wIn=[{5}]",
                            p.x, p.y, p.z, wOut, want, string.Join(",", wIn));
                }
            }

            if (checkedPts == 0)
                return $"exact membership check checked 0 points (surfaceMargin={surfaceMargin:G4} excluded all {candidates.Count} candidates)";
            if (wrong > 0)
                return $"exact membership mismatch: {wrong}/{checkedPts} points wrong, first {firstWrong}";
            return "";
        }

        /// <summary>
        /// Verifies exact-fraction point membership for a plane cut (Kept = side &lt; 0, Removed = side &gt; 0)
        /// plus volume additivity vol(Kept) + vol(Removed) == vol(Input) and surface provenance.
        /// </summary>
        public static string VerifyPlaneCutHalves(
            DMesh3 input, DMesh3 kept, DMesh3 removed,
            Vector3d planeOrigin, Vector3d planeNormal,
            MethodLimit lim, int seed, double? expectedTotalVolume = null)
        {
            double vIn = expectedTotalVolume ?? SignedVolume(input);
            double vKept = kept != null && kept.TriangleCount > 0 ? SignedVolume(kept) : 0.0;
            double vRem = removed != null && removed.TriangleCount > 0 ? SignedVolume(removed) : 0.0;
            double vSum = vKept + vRem;
            double vAllow = lim.TotalVolumeRelTol * Math.Max(Math.Abs(vIn), 1e-12);
            if (Math.Abs(vSum - vIn) > vAllow)
                return string.Format(CultureInfo.InvariantCulture,
                    "cut halves volume mismatch: kept({0:G8}) + removed({1:G8}) = {2:G8} != input({3:G8}), err={4:G4} > {5:G4}",
                    vKept, vRem, vSum, vIn, Math.Abs(vSum - vIn), vAllow);

            // Surface provenance: every point on Kept and Removed must lie on Input or on the cut plane!
            var sources = new[] { input };
            if (kept != null && kept.TriangleCount > 0) {
                var scK = EveryPointOnSurfacesOrPlane(kept, sources, planeOrigin, planeNormal);
                if (scK.MaxDist > lim.AddedDistLimit)
                    return string.Format(CultureInfo.InvariantCulture,
                        "Kept surface off input/plane: maxDist={0:G4} > {1:G4} at {2} (tri {3})",
                        scK.MaxDist, lim.AddedDistLimit, scK.WorstPoint, scK.WorstTri);
            }
            if (removed != null && removed.TriangleCount > 0) {
                var scR = EveryPointOnSurfacesOrPlane(removed, sources, planeOrigin, planeNormal);
                if (scR.MaxDist > lim.AddedDistLimit)
                    return string.Format(CultureInfo.InvariantCulture,
                        "Removed surface off input/plane: maxDist={0:G4} > {1:G4} at {2} (tri {3})",
                        scR.MaxDist, lim.AddedDistLimit, scR.WorstPoint, scR.WorstTri);
            }

            // Exact-fraction membership for Kept and Removed!
            ExactSolid exIn = new ExactSolid(input);
            ExactSolid exK = kept != null && kept.TriangleCount > 0 ? new ExactSolid(kept) : null;
            ExactSolid exR = removed != null && removed.TriangleCount > 0 ? new ExactSolid(removed) : null;
            var inSet = new ExactSortedTriSet(input);
            var kSet = kept != null && kept.TriangleCount > 0 ? new ExactSortedTriSet(kept) : null;
            var rSet = removed != null && removed.TriangleCount > 0 ? new ExactSortedTriSet(removed) : null;
            Vector3d pN = planeNormal.Normalized;
            double m = lim.WindingMargin;
            double mSq = m * m;

            var rng = new Random(seed);
            var pts = new List<Vector3d>();
            foreach (var c in Components(input)) {
                pts.Add(c.Center);
                for (int k = 0; k < 20; ++k)
                    pts.Add(new Vector3d(
                        c.Min.x + rng.NextDouble() * (c.Max.x - c.Min.x),
                        c.Min.y + rng.NextDouble() * (c.Max.y - c.Min.y),
                        c.Min.z + rng.NextDouble() * (c.Max.z - c.Min.z)));
            }
            if (kept != null && kept.TriangleCount > 0)
                foreach (var c in Components(kept)) pts.Add(c.Center);
            if (removed != null && removed.TriangleCount > 0)
                foreach (var c in Components(removed)) pts.Add(c.Center);

            int checkedPts = 0, wrong = 0;
            string first = "";
            foreach (var p in pts) {
                if (Math.Abs((p - planeOrigin).Dot(pN)) <= m) continue;
                if (inSet.ExactMinDistSq(p) <= mSq) continue;
                if (kSet != null && kSet.ExactMinDistSq(p) <= mSq) continue;
                if (rSet != null && rSet.ExactMinDistSq(p) <= mSq) continue;

                int wIn = exIn.ExactWinding(p, out bool onIn);
                if (onIn) continue;
                int side = ExactPlaneSide(planeOrigin, planeNormal, p);
                if (side == 0) continue;

                int wK = exK != null ? exK.ExactWinding(p, out bool onK) : 0;
                int wR = exR != null ? exR.ExactWinding(p, out bool onR) : 0;
                checkedPts++;
                int wantK = (wIn > 0 && side < 0) ? 1 : 0;
                int wantR = (wIn > 0 && side > 0) ? 1 : 0;
                if (wK != wantK || wR != wantR) {
                    wrong++;
                    if (first == "")
                        first = $"at ({p.x:G6},{p.y:G6},{p.z:G6}): wIn={wIn} side={side} wK={wK}(want {wantK}) wR={wR}(want {wantR})";
                }
            }
            if (checkedPts == 0)
                return $"plane cut exact check checked 0 points (margin={m:G4})";
            if (wrong > 0)
                return $"plane cut exact membership mismatch: {wrong}/{checkedPts} wrong, first {first}";
            return "";
        }

        /// <summary>
        /// Independently verifies ExactMeshImprint invariants:
        /// 1. Every target vertex ID still exists at exact same coordinates.
        /// 2. Two-sided surface distance between Target and Result <= limit.
        /// 3. ClosedManifold preserved if Target was closed manifold.
        /// 4. Every Result triangle's SourceTriangle[t] maps to a valid Target triangle containing its centroid within limit.
        /// 5. Every edge in CurveEdges exists in Result and its endpoints &amp; midpoint lie within limit of at least one cutter.
        /// </summary>
        public static string VerifyImprint(
            DMesh3 target, IReadOnlyList<DMesh3> cutters, DMesh3 result,
            int[] sourceTriangle, HashSet<long> curveEdges, double limit)
        {
            if (result == null) return "imprint Result is null";
            foreach (int vid in target.VertexIndices()) {
                if (!result.IsVertex(vid))
                    return $"target vertex id {vid} missing in Result";
                if (result.GetVertex(vid) != target.GetVertex(vid))
                    return $"target vertex {vid} moved from {target.GetVertex(vid)} to {result.GetVertex(vid)}";
            }
            if (ClosedManifold(target) == "") {
                string cm = ClosedManifold(result);
                if (cm != "") return $"closed target became non-manifold/open: {cm}";
            }
            var sd = SurfaceDistanceBothWays(target, result);
            if (sd.LostMax > limit || sd.AddedMax > limit)
                return string.Format(CultureInfo.InvariantCulture,
                    "imprint surface drift: lost={0:G4}, added={1:G4} > limit={2:G4}", sd.LostMax, sd.AddedMax, limit);

            if (sourceTriangle == null || sourceTriangle.Length < result.MaxTriangleID)
                return "SourceTriangle missing or too short";
            foreach (int tid in result.TriangleIndices()) {
                int st = sourceTriangle[tid];
                if (!target.IsTriangle(st))
                    return $"SourceTriangle[{tid}]={st} is not a valid target triangle";
                Index3i rv = result.GetTriangle(tid);
                Vector3d cen = (result.GetVertex(rv.a) + result.GetVertex(rv.b) + result.GetVertex(rv.c)) / 3.0;
                Index3i tv = target.GetTriangle(st);
                double d = Math.Sqrt(PointTriangleDistSq(cen, target.GetVertex(tv.a), target.GetVertex(tv.b), target.GetVertex(tv.c)));
                if (d > limit)
                    return $"Result tri {tid} centroid dist {d:G4} > {limit:G4} from SourceTriangle[{tid}]={st}";
            }

            if (curveEdges != null && curveEdges.Count > 0 && cutters != null && cutters.Count > 0) {
                var cutterSets = cutters.Where(c => c != null && c.TriangleCount > 0).Select(c => new ExactSortedTriSet(c)).ToList();
                var resEdges = new HashSet<long>();
                foreach (int t in result.TriangleIndices()) {
                    Index3i tv = result.GetTriangle(t);
                    int[] vs = { tv.a, tv.b, tv.c };
                    for (int k = 0; k < 3; ++k) {
                        int a = vs[k], b = vs[(k + 1) % 3];
                        int lo = a < b ? a : b, hi = a < b ? b : a;
                        resEdges.Add(((long)lo << 32) | (uint)hi);
                    }
                }
                foreach (long ek in curveEdges) {
                    if (!resEdges.Contains(ek))
                        return $"CurveEdge key {ek} not found in Result mesh";
                    int a = (int)(ek >> 32), b = (int)(uint)ek;
                    Vector3d pa = result.GetVertex(a), pb = result.GetVertex(b), pm = 0.5 * (pa + pb);
                    foreach (Vector3d q in new[] { pa, pb, pm }) {
                        double bestSq = double.PositiveInfinity;
                        foreach (var cs in cutterSets) {
                            double dsq = cs.ExactMinDistSq(q);
                            if (dsq < bestSq) bestSq = dsq;
                        }
                        double d = Math.Sqrt(bestSq);
                        if (d > limit)
                            return $"CurveEdge ({a},{b}) point {q} is {d:G4} > {limit:G4} off all cutters";
                    }
                }
            }
            return "";
        }
    }
}
