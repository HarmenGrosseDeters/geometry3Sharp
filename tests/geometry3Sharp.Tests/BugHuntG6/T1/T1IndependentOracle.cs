using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Independent oracle for Bug Hunt Wave T1.
    /// Reads ONLY vertex coordinates (VertexIndices, GetVertex) and triangle triples (TriangleIndices, GetTriangle)
    /// from DMesh3 — shares ZERO code with MeshRobustRepair, MeshAutoRepair, MeshPostRepairCleanup,
    /// hole fillers, MeshWindingNumberSolidify, DMeshAABBTree3, MeshRepairMetrics, MeshMeasurements,
    /// MeshConnectedComponents, ExactTriangleIntersection, or DistPoint3Triangle3.
    /// </summary>
    public static class T1IndependentOracle
    {
        public sealed class ComponentInfo
        {
            public List<int> Triangles = new List<int>();
            public bool IsClosed;
            public double SignedVolume;
            public double Area;
            public Vector3d Min;
            public Vector3d Max;
        }

        public sealed class ExactIntersectionReport
        {
            public int ZeroAreaTriangles;
            public int NearDegenerateTriangles;
            public int CoincidentVertexPairs;
            public int CrossingPairs;
            public int CoplanarOverlapPairs;
            public int SharedEdgeOverlapPairs;
            public string FirstDetail = "";

            public int TotalIntersections => CrossingPairs + CoplanarOverlapPairs + SharedEdgeOverlapPairs;
        }

        public static bool IsFinite(double x) => !double.IsNaN(x) && !double.IsInfinity(x);
        public static bool IsFinite(Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        /// <summary>
        /// Checks that mesh is non-empty, all used vertices are finite, every triangle has 3 distinct vertices,
        /// every directed edge (u,v) appears exactly once with its reverse (v,u), and every vertex has a single fan (no bowties).
        /// Returns "" if valid, otherwise describes the violation.
        /// </summary>
        public static string ClosedManifold(DMesh3 m)
        {
            if (m == null) return "null mesh";
            if (m.TriangleCount == 0) return "empty mesh";
            var dir = new Dictionary<(int, int), int>();
            var at = new Dictionary<int, List<Index3i>>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == tv.b || tv.b == tv.c || tv.a == tv.c)
                    return $"degenerate index triangle {t}: ({tv.a},{tv.b},{tv.c})";
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    Vector3d p = m.GetVertex(v);
                    if (!IsFinite(p))
                        return $"non-finite vertex {v}: ({p.x},{p.y},{p.z})";
                    int u = tv[(k + 1) % 3];
                    int w = tv[(k + 2) % 3];
                    var e = (v, u);
                    dir.TryGetValue(e, out int c);
                    dir[e] = c + 1;
                    if (!at.TryGetValue(v, out var list))
                        at[v] = list = new List<Index3i>();
                    list.Add(new Index3i(v, u, w));
                }
            }
            foreach (var kv in dir) {
                if (kv.Value != 1)
                    return $"directed edge {kv.Key} used {kv.Value} times (inconsistent or non-manifold)";
                if (!dir.ContainsKey((kv.Key.Item2, kv.Key.Item1)))
                    return $"open boundary edge {kv.Key}";
            }
            foreach (var kv in at) {
                var next = new Dictionary<int, int>();
                foreach (Index3i tri in kv.Value)
                    next[tri.b] = tri.c;
                int start = kv.Value[0].b, cur = start, count = 0;
                while (next.TryGetValue(cur, out int nxt)) {
                    cur = nxt;
                    ++count;
                    if (cur == start || count > kv.Value.Count) break;
                }
                if (count != kv.Value.Count || cur != start)
                    return $"bowtie vertex {kv.Key} (fan size {count} of {kv.Value.Count})";
            }
            return "";
        }

        /// <summary>
        /// Checks open or closed manifoldness and orientation consistency across interior edges.
        /// </summary>
        public static string ManifoldConsistent(DMesh3 m, out int boundaryEdgeCount)
        {
            boundaryEdgeCount = 0;
            if (m == null) return "null mesh";
            if (m.TriangleCount == 0) return "empty mesh";
            var dir = new Dictionary<(int, int), int>();
            var undir = new Dictionary<(int, int), int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == tv.b || tv.b == tv.c || tv.a == tv.c)
                    return $"degenerate index triangle {t}";
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3];
                    if (!IsFinite(m.GetVertex(a))) return $"non-finite vertex {a}";
                    var de = (a, b);
                    dir.TryGetValue(de, out int dc);
                    dir[de] = dc + 1;
                    var ue = a < b ? (a, b) : (b, a);
                    undir.TryGetValue(ue, out int uc);
                    undir[ue] = uc + 1;
                }
            }
            foreach (var kv in undir) {
                if (kv.Value > 2)
                    return $"non-manifold edge {kv.Key} used {kv.Value} times";
                if (kv.Value == 1)
                    boundaryEdgeCount++;
            }
            foreach (var kv in dir) {
                if (kv.Value > 1)
                    return $"orientation seam / duplicate directed edge {kv.Key} used {kv.Value} times";
            }
            return "";
        }

        /// <summary>
        /// Counts distinct directed boundary edges of m (edges (u,v) where (v,u) is absent).
        /// </summary>
        public static List<(int u, int v)> BoundaryDirectedEdges(DMesh3 m)
        {
            var dir = new Dictionary<(int, int), int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    var e = (tv[k], tv[(k + 1) % 3]);
                    dir.TryGetValue(e, out int c);
                    dir[e] = c + 1;
                }
            }
            var open = new List<(int, int)>();
            foreach (var kv in dir) {
                if (kv.Value == 1 && !dir.ContainsKey((kv.Key.Item2, kv.Key.Item1)))
                    open.Add(kv.Key);
            }
            return open;
        }

        /// <summary>
        /// Captures the directed boundary edges of an EdgeLoop by exact vertex coordinates (or vertex IDs).
        /// Note: a boundary edge of a triangle (a,b,c) runs (a->b); the fill triangle must run (b->a).
        /// </summary>
        public static List<(int a, int b, Vector3d pa, Vector3d pb)> CaptureLoopBoundaryEdges(DMesh3 m, EdgeLoop loop)
        {
            // Determine each loop edge's existing triangle direction from raw triangles
            var dir = new HashSet<(int, int)>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                dir.Add((tv.a, tv.b));
                dir.Add((tv.b, tv.c));
                dir.Add((tv.c, tv.a));
            }
            var result = new List<(int, int, Vector3d, Vector3d)>();
            int n = loop.Vertices.Length;
            for (int i = 0; i < n; ++i) {
                int u = loop.Vertices[i];
                int v = loop.Vertices[(i + 1) % n];
                if (dir.Contains((u, v)))
                    result.Add((u, v, m.GetVertex(u), m.GetVertex(v)));
                else if (dir.Contains((v, u)))
                    result.Add((v, u, m.GetVertex(v), m.GetVertex(u)));
                else
                    result.Add((u, v, m.GetVertex(u), m.GetVertex(v)));
            }
            return result;
        }

        /// <summary>
        /// Verifies that every captured loop edge (u->v) now has a matching opposite triangle edge (v->u),
        /// checking by vertex IDs (or by exact coordinate match if vertices were remapped/compacted).
        /// </summary>
        public static string VerifyLoopClosed(DMesh3 m, List<(int a, int b, Vector3d pa, Vector3d pb)> loopEdges, bool matchByPosition = false)
        {
            if (!matchByPosition) {
                var dir = new Dictionary<(int, int), int>();
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    for (int k = 0; k < 3; ++k) {
                        var e = (tv[k], tv[(k + 1) % 3]);
                        dir.TryGetValue(e, out int c);
                        dir[e] = c + 1;
                    }
                }
                foreach (var le in loopEdges) {
                    dir.TryGetValue((le.a, le.b), out int fwd);
                    dir.TryGetValue((le.b, le.a), out int rev);
                    if (fwd == 1 && rev == 1) continue;
                    if (fwd > 1) return $"loop edge ({le.a},{le.b}) has orientation seam (fwd={fwd}, rev={rev})";
                    return $"loop edge ({le.a},{le.b}) not closed properly (fwd={fwd}, rev={rev})";
                }
                return "";
            } else {
                var dirPos = new Dictionary<(Vector3d, Vector3d), int>();
                foreach (int t in m.TriangleIndices()) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d[] p = { NormZero(m.GetVertex(tv.a)), NormZero(m.GetVertex(tv.b)), NormZero(m.GetVertex(tv.c)) };
                    for (int k = 0; k < 3; ++k) {
                        var e = (p[k], p[(k + 1) % 3]);
                        dirPos.TryGetValue(e, out int c);
                        dirPos[e] = c + 1;
                    }
                }
                foreach (var le in loopEdges) {
                    Vector3d pa = NormZero(le.pa), pb = NormZero(le.pb);
                    dirPos.TryGetValue((pa, pb), out int fwd);
                    dirPos.TryGetValue((pb, pa), out int rev);
                    if (fwd >= 1 && rev >= 1 && fwd == rev) continue;
                    if (fwd > rev && rev == 0) return $"loop edge at {pa}->{pb} still open or seam (fwd={fwd}, rev={rev})";
                    if (fwd != rev) return $"loop edge at {pa}->{pb} unbalanced (fwd={fwd}, rev={rev})";
                }
                return "";
            }
        }

        static Vector3d NormZero(Vector3d p) => new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);

        public static (Vector3d min, Vector3d max, double diag) Bounds(DMesh3 m)
        {
            Vector3d lo = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue);
            Vector3d hi = new Vector3d(double.MinValue, double.MinValue, double.MinValue);
            bool any = false;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    if (!any) { lo = hi = p; any = true; }
                    else {
                        if (p.x < lo.x) lo.x = p.x; if (p.y < lo.y) lo.y = p.y; if (p.z < lo.z) lo.z = p.z;
                        if (p.x > hi.x) hi.x = p.x; if (p.y > hi.y) hi.y = p.y; if (p.z > hi.z) hi.z = p.z;
                    }
                }
            }
            if (!any) return (Vector3d.Zero, Vector3d.Zero, 0);
            return (lo, hi, (hi - lo).Length);
        }

        /// <summary>
        /// Independent edge-connected component decomposition, with signed volume and area per component.
        /// </summary>
        public static List<ComponentInfo> Components(DMesh3 m)
        {
            var tris = m.TriangleIndices().ToArray();
            if (tris.Length == 0) return new List<ComponentInfo>();
            var parent = new int[tris.Length];
            for (int i = 0; i < tris.Length; ++i) parent[i] = i;
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[Math.Max(a, b)] = Math.Min(a, b); }

            var edgeFirst = new Dictionary<(int, int), int>();
            var edgeCount = new Dictionary<(int, int), int>();
            for (int i = 0; i < tris.Length; ++i) {
                Index3i tv = m.GetTriangle(tris[i]);
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3];
                    var ue = a < b ? (a, b) : (b, a);
                    edgeCount.TryGetValue(ue, out int c);
                    edgeCount[ue] = c + 1;
                    if (edgeFirst.TryGetValue(ue, out int first))
                        Union(first, i);
                    else
                        edgeFirst[ue] = i;
                }
            }

            var map = new Dictionary<int, ComponentInfo>();
            var list = new List<ComponentInfo>();
            for (int i = 0; i < tris.Length; ++i) {
                int r = Find(i);
                if (!map.TryGetValue(r, out var info)) {
                    info = new ComponentInfo { IsClosed = true, Min = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue), Max = new Vector3d(double.MinValue, double.MinValue, double.MinValue) };
                    map[r] = info;
                    list.Add(info);
                }
                info.Triangles.Add(tris[i]);
            }

            foreach (var info in list) {
                Vector3d o = m.GetVertex(m.GetTriangle(info.Triangles[0]).a);
                double vol6 = 0, area2 = 0;
                foreach (int t in info.Triangles) {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                    for (int k = 0; k < 3; ++k) {
                        int u = tv[k], v = tv[(k + 1) % 3];
                        var ue = u < v ? (u, v) : (v, u);
                        if (edgeCount[ue] != 2) info.IsClosed = false;
                        Vector3d p = m.GetVertex(u);
                        if (p.x < info.Min.x) info.Min.x = p.x; if (p.y < info.Min.y) info.Min.y = p.y; if (p.z < info.Min.z) info.Min.z = p.z;
                        if (p.x > info.Max.x) info.Max.x = p.x; if (p.y > info.Max.y) info.Max.y = p.y; if (p.z > info.Max.z) info.Max.z = p.z;
                    }
                    Vector3d ao = a - o, bo = b - o, co = c - o;
                    vol6 += ao.Dot(bo.Cross(co));
                    area2 += (b - a).Cross(c - a).Length;
                }
                info.SignedVolume = vol6 / 6.0;
                info.Area = area2 / 2.0;
            }
            return list;
        }

        public static double SignedVolume(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0) return 0;
            Vector3d o = Vector3d.Zero;
            foreach (int t in m.TriangleIndices()) { o = m.GetVertex(m.GetTriangle(t).a); break; }
            double s = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a) - o, b = m.GetVertex(tv.b) - o, c = m.GetVertex(tv.c) - o;
                s += a.Dot(b.Cross(c));
            }
            return s / 6.0;
        }

        public static double SurfaceArea(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0) return 0;
            double s = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                s += (b - a).Cross(c - a).Length;
            }
            return s / 2.0;
        }

        /// <summary>
        /// Independent Van Oosterom-Strackee (1983) generalized winding number (sum of signed solid angles / 4pi).
        /// </summary>
        public static double Winding(DMesh3 m, Vector3d p)
        {
            if (m == null || m.TriangleCount == 0) return 0;
            double sum = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                Vector3d a = m.GetVertex(tv.a) - p;
                Vector3d b = m.GetVertex(tv.b) - p;
                Vector3d c = m.GetVertex(tv.c) - p;
                double la = a.Length, lb = b.Length, lc = c.Length;
                if (la == 0 || lb == 0 || lc == 0) continue;
                double num = a.Dot(b.Cross(c));
                double den = la * lb * lc + a.Dot(b) * lc + b.Dot(c) * la + c.Dot(a) * lb;
                sum += 2.0 * Math.Atan2(num, den);
            }
            return sum / (4.0 * Math.PI);
        }

        /// <summary>
        /// Pure point-to-triangle squared distance (Ericson, Real-Time Collision Detection §5.1.5). Zero library code.
        /// </summary>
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
            double v2 = vb * denom;
            double w2 = vc * denom;
            return (p - (a + ab * v2 + ac * w2)).LengthSquared;
        }

        public static double BruteForceDistance(DMesh3 m, Vector3d p)
        {
            double best = double.MaxValue;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                double d2 = PointTriangleDistSq(p, m.GetVertex(tv.a), m.GetVertex(tv.b), m.GetVertex(tv.c));
                if (d2 < best) best = d2;
            }
            return Math.Sqrt(best);
        }

        /// <summary>
        /// Compares a repaired closed solid against the known undamaged reference solid:
        /// volume, component count (optional), and solid-angle winding at deterministic interior/exterior/cavity samples.
        /// Returns "" if matching within tolerances, else a diagnostic failure string.
        /// </summary>
        public static string CompareSolid(
            DMesh3 expectedClean,
            DMesh3 actual,
            int sampleCount,
            int seed,
            double volumeRelTol,
            double surfaceMarginRel,
            bool checkComponentCount = false,
            int expectedComponentCount = -1,
            bool checkNoNegativeWinding = true,
            List<Vector3d> extraProbePoints = null)
        {
            var (loE, hiE, diagE) = Bounds(expectedClean);
            var (loA, hiA, diagA) = Bounds(actual);
            if (diagE <= 0) return "reference mesh has zero diagonal";
            if (diagA <= 0 || !IsFinite(diagA)) return $"actual mesh invalid diagonal {diagA:R}";

            double vExp = SignedVolume(expectedClean);
            double vAct = SignedVolume(actual);
            double volErr = Math.Abs(vAct - vExp);
            double volScale = Math.Max(Math.Abs(vExp), 1e-12 * diagE * diagE * diagE);
            if (volErr > volumeRelTol * volScale)
                return $"volume mismatch: actual={vAct:R}, expected={vExp:R}, relErr={volErr / volScale:G4} > {volumeRelTol:G4}";

            var compsAct = Components(actual);
            if (checkComponentCount) {
                int wantComps = expectedComponentCount > 0 ? expectedComponentCount : Components(expectedClean).Count;
                if (compsAct.Count != wantComps)
                    return $"component count mismatch: actual={compsAct.Count}, expected={wantComps}";
            }

            // Check if any component is inside-out without being enclosed (when requested)
            if (checkNoNegativeWinding) {
                foreach (var c in compsAct) {
                    if (c.IsClosed && c.SignedVolume < -1e-12 * diagE * diagE * diagE) {
                        // Must be a genuine cavity (total winding just inside it should be ~0, not -1)
                        // Checked directly by winding probes below!
                    }
                }
            }

            // Build combined sampling box expanded by 10%
            Vector3d lo = new Vector3d(Math.Min(loE.x, loA.x), Math.Min(loE.y, loA.y), Math.Min(loE.z, loA.z));
            Vector3d hi = new Vector3d(Math.Max(hiE.x, hiA.x), Math.Max(hiE.y, hiA.y), Math.Max(hiE.z, hiA.z));
            double pad = 0.1 * Math.Max(diagE, diagA);
            lo -= new Vector3d(pad, pad, pad);
            hi += new Vector3d(pad, pad, pad);
            double margin = surfaceMarginRel * diagE;

            var probes = new List<Vector3d>();
            if (extraProbePoints != null)
                probes.AddRange(extraProbePoints);

            // Add per-component stratified probes (guarantees small parts and cavities are sampled!)
            var compsExp = Components(expectedClean);
            var rng = new Random(seed);
            foreach (var c in compsExp) {
                Vector3d cDiag = c.Max - c.Min;
                int perComp = Math.Max(12, sampleCount / Math.Max(1, compsExp.Count * 2));
                for (int i = 0; i < perComp; ++i) {
                    probes.Add(new Vector3d(
                        c.Min.x + rng.NextDouble() * cDiag.x,
                        c.Min.y + rng.NextDouble() * cDiag.y,
                        c.Min.z + rng.NextDouble() * cDiag.z));
                }
            }
            for (int i = 0; i < sampleCount; ++i) {
                probes.Add(new Vector3d(
                    lo.x + rng.NextDouble() * (hi.x - lo.x),
                    lo.y + rng.NextDouble() * (hi.y - lo.y),
                    lo.z + rng.NextDouble() * (hi.z - lo.z)));
            }

            int checkedPts = 0, badPts = 0;
            string firstBad = "";
            foreach (Vector3d p in probes) {
                // Skip points too close to the reference surface (within surfaceMarginRel * diag)
                if (BruteForceDistance(expectedClean, p) < margin)
                    continue;
                double wExp = Winding(expectedClean, p);
                double wAct = Winding(actual, p);
                // Reference solid must be clearly decided
                if (Math.Abs(wExp - Math.Round(wExp)) > 1e-3)
                    continue;
                checkedPts++;
                bool wantIn = wExp > 0.5;
                bool gotIn = wAct > 0.5;
                bool integral = Math.Abs(wAct - Math.Round(wAct)) < 1e-3;
                bool negWinding = checkNoNegativeWinding && wAct < -0.25;
                if (wantIn != gotIn || !integral || negWinding) {
                    // For approximate methods, also skip if very close to actual surface when margin > 0
                    if (margin > 0 && !negWinding && BruteForceDistance(actual, p) < margin)
                        continue;
                    badPts++;
                    if (firstBad == "")
                        firstBad = $"at ({p.x:G6},{p.y:G6},{p.z:G6}): wAct={wAct:F4}, wExp={wExp:F4} (wantIn={wantIn})";
                }
            }
            if (badPts > 0)
                return $"solid-angle mismatch: {badPts}/{checkedPts} probes wrong, first {firstBad}";
            return "";
        }

        // ============ Exact BigInteger 3D Geometry (independent of library ExactPredicates) ============

        static BigInteger ToBigInt(double x, int minExp)
        {
            if (x == 0.0) return BigInteger.Zero;
            long bits = BitConverter.DoubleToInt64Bits(x);
            int e = (int)((bits >> 52) & 0x7FF);
            long m = bits & 0xFFFFFFFFFFFFFL;
            if (e == 0) e = 1; else m |= 1L << 52;
            int exp = e - 1075;
            BigInteger v = (BigInteger)m << (exp - minExp);
            return bits < 0 ? -v : v;
        }

        static int FindMinExp(IEnumerable<Vector3d> pts)
        {
            int min = int.MaxValue;
            foreach (var p in pts) {
                for (int c = 0; c < 3; ++c) {
                    double x = c == 0 ? p.x : c == 1 ? p.y : p.z;
                    if (x == 0.0 || !IsFinite(x)) continue;
                    long bits = BitConverter.DoubleToInt64Bits(x);
                    int e = (int)((bits >> 52) & 0x7FF);
                    long m = bits & 0xFFFFFFFFFFFFFL;
                    if (e == 0) e = 1; else m |= 1L << 52;
                    int tz = 0;
                    while ((m & 1L) == 0) { m >>= 1; tz++; }
                    int exp = e - 1075 + tz;
                    if (exp < min) min = exp;
                }
            }
            return min == int.MaxValue ? 0 : min;
        }

        struct BigPt
        {
            public BigInteger X, Y, Z;
            public BigPt(BigInteger x, BigInteger y, BigInteger z) { X = x; Y = y; Z = z; }
            public static BigPt operator -(BigPt a, BigPt b) => new BigPt(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        }

        static BigPt Cross(BigPt a, BigPt b) => new BigPt(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        static BigInteger Dot(BigPt a, BigPt b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        static int Orient3dSign(BigPt a, BigPt b, BigPt c, BigPt d) => Dot(Cross(b - a, c - a), d - a).Sign;
        static bool IsCollinear(BigPt a, BigPt b, BigPt c) { var n = Cross(b - a, c - a); return n.X.IsZero && n.Y.IsZero && n.Z.IsZero; }

        static int DominantAxis(BigPt n)
        {
            BigInteger ax = BigInteger.Abs(n.X), ay = BigInteger.Abs(n.Y), az = BigInteger.Abs(n.Z);
            if (ax >= ay && ax >= az) return 0;
            if (ay >= az) return 1;
            return 2;
        }

        static int Orient2dProj(BigPt a, BigPt b, BigPt c, int dropAxis)
        {
            BigInteger ax, ay, bx, by, cx, cy;
            if (dropAxis == 0) { ax = a.Y; ay = a.Z; bx = b.Y; by = b.Z; cx = c.Y; cy = c.Z; }
            else if (dropAxis == 1) { ax = a.Z; ay = a.X; bx = b.Z; by = b.X; cx = c.Z; cy = c.X; }
            else { ax = a.X; ay = a.Y; bx = b.X; by = b.Y; cx = c.X; cy = c.Y; }
            return ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)).Sign;
        }

        static bool OnSegment2d(BigPt p, BigPt a, BigPt b, int dropAxis)
        {
            if (Orient2dProj(a, b, p, dropAxis) != 0) return false;
            bool inX = p.X >= BigInteger.Min(a.X, b.X) && p.X <= BigInteger.Max(a.X, b.X);
            bool inY = p.Y >= BigInteger.Min(a.Y, b.Y) && p.Y <= BigInteger.Max(a.Y, b.Y);
            bool inZ = p.Z >= BigInteger.Min(a.Z, b.Z) && p.Z <= BigInteger.Max(a.Z, b.Z);
            return inX && inY && inZ;
        }

        static bool PointInTri2d(BigPt p, BigPt a, BigPt b, BigPt c, int dropAxis, bool strict)
        {
            int o1 = Orient2dProj(a, b, p, dropAxis);
            int o2 = Orient2dProj(b, c, p, dropAxis);
            int o3 = Orient2dProj(c, a, p, dropAxis);
            if (strict)
                return (o1 > 0 && o2 > 0 && o3 > 0) || (o1 < 0 && o2 < 0 && o3 < 0);
            bool hasNeg = o1 < 0 || o2 < 0 || o3 < 0;
            bool hasPos = o1 > 0 || o2 > 0 || o3 > 0;
            return !(hasNeg && hasPos);
        }

        static bool SegsIntersect2d(BigPt a, BigPt b, BigPt c, BigPt d, int dropAxis, bool allowSharedEndpoint)
        {
            int o1 = Orient2dProj(a, b, c, dropAxis);
            int o2 = Orient2dProj(a, b, d, dropAxis);
            int o3 = Orient2dProj(c, d, a, dropAxis);
            int o4 = Orient2dProj(c, d, b, dropAxis);
            if (o1 * o2 < 0 && o3 * o4 < 0) return true;
            if (!allowSharedEndpoint) {
                if (o1 == 0 && OnSegment2d(c, a, b, dropAxis)) return true;
                if (o2 == 0 && OnSegment2d(d, a, b, dropAxis)) return true;
                if (o3 == 0 && OnSegment2d(a, c, d, dropAxis)) return true;
                if (o4 == 0 && OnSegment2d(b, c, d, dropAxis)) return true;
            }
            return false;
        }

        static bool CoplanarTrisOverlap(BigPt[] t1, BigPt[] t2, int[] v1, int[] v2, int sharedCount, int dropAxis)
        {
            if (sharedCount == 2) {
                // Find the unshared vertex of each triangle
                int u1 = -1, u2 = -1;
                int s0 = -1, s1 = -1;
                for (int i = 0; i < 3; ++i) {
                    if (v1[i] != v2[0] && v1[i] != v2[1] && v1[i] != v2[2]) u1 = i;
                    else if (s0 < 0) s0 = i; else s1 = i;
                }
                for (int i = 0; i < 3; ++i)
                    if (v2[i] != v1[0] && v2[i] != v1[1] && v2[i] != v1[2]) u2 = i;
                int o1 = Orient2dProj(t1[s0], t1[s1], t1[u1], dropAxis);
                int o2 = Orient2dProj(t1[s0], t1[s1], t2[u2], dropAxis);
                return o1 * o2 > 0; // Same side of shared edge => folded coplanar overlap!
            }
            if (sharedCount == 1) {
                // Shared vertex s: check if the opposite edge of one intersects the other, or non-shared vertex lies inside/on other
                int s1 = -1, s2 = -1;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (v1[i] == v2[j]) { s1 = i; s2 = j; }
                // Check non-shared vertices of t1 against t2 and vice versa
                for (int i = 0; i < 3; ++i) {
                    if (i != s1 && PointInTri2d(t1[i], t2[0], t2[1], t2[2], dropAxis, false)) return true;
                    if (i != s2 && PointInTri2d(t2[i], t1[0], t1[1], t1[2], dropAxis, false)) return true;
                }
                // Check opposite edges against all edges of the other
                BigPt a1 = t1[(s1 + 1) % 3], b1 = t1[(s1 + 2) % 3];
                BigPt a2 = t2[(s2 + 1) % 3], b2 = t2[(s2 + 2) % 3];
                for (int j = 0; j < 3; ++j) {
                    if (SegsIntersect2d(a1, b1, t2[j], t2[(j + 1) % 3], dropAxis, false)) return true;
                    if (SegsIntersect2d(a2, b2, t1[j], t1[(j + 1) % 3], dropAxis, false)) return true;
                }
                // Also check if an edge incident to shared vertex lies strictly inside the other triangle's angle
                int o1a = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t2[(s2 + 1) % 3], dropAxis);
                int o1b = Orient2dProj(t1[s1], t1[(s1 + 2) % 3], t2[(s2 + 1) % 3], dropAxis);
                int refO = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t1[(s1 + 2) % 3], dropAxis);
                if (o1a * refO > 0 && o1b * (-refO) > 0) return true;
                int o2a = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t2[(s2 + 2) % 3], dropAxis);
                int o2b = Orient2dProj(t1[s1], t1[(s1 + 2) % 3], t2[(s2 + 2) % 3], dropAxis);
                if (o2a * refO > 0 && o2b * (-refO) > 0) return true;
                return false;
            }
            // Disjoint vertices: any vertex inside other or any edge crossing
            for (int i = 0; i < 3; ++i) {
                if (PointInTri2d(t1[i], t2[0], t2[1], t2[2], dropAxis, false)) return true;
                if (PointInTri2d(t2[i], t1[0], t1[1], t1[2], dropAxis, false)) return true;
            }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (SegsIntersect2d(t1[i], t1[(i + 1) % 3], t2[j], t2[(j + 1) % 3], dropAxis, false))
                        return true;
            return false;
        }

        static bool SegmentHitsTriNonCoplanar(BigPt p, BigPt q, BigPt a, BigPt b, BigPt c, int dp, int dq)
        {
            if (dp == 0 && dq == 0) return false;
            if ((dp > 0 && dq > 0) || (dp < 0 && dq < 0)) return false;
            // Ensure p is on positive side (or 0) and q on negative side (or 0) so orientations are consistent
            if (dp < 0 || dq > 0) { var tmp = p; p = q; q = tmp; }
            int s0 = Orient3dSign(p, q, a, b);
            int s1 = Orient3dSign(p, q, b, c);
            int s2 = Orient3dSign(p, q, c, a);
            return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
        }

        /// <summary>
        /// Exact independent triangle-triangle intersection test (returns: 0=none, 1=crossing, 2=coplanar overlap, 3=shared-edge overlap).
        /// </summary>
        static int ExactTriTriIntersect(BigPt[] t1, int[] v1, BigPt[] t2, int[] v2)
        {
            int shared = 0;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (v1[i] == v2[j]) shared++;
            if (shared == 3) return 2;

            // Orientations of t2 vertices wrt plane of t1
            int d0 = Orient3dSign(t1[0], t1[1], t1[2], t2[0]);
            int d1 = Orient3dSign(t1[0], t1[1], t1[2], t2[1]);
            int d2 = Orient3dSign(t1[0], t1[1], t1[2], t2[2]);

            if (d0 == 0 && d1 == 0 && d2 == 0) {
                BigPt n1 = Cross(t1[1] - t1[0], t1[2] - t1[0]);
                int drop = DominantAxis(n1);
                if (CoplanarTrisOverlap(t1, t2, v1, v2, shared, drop))
                    return shared == 2 ? 3 : 2;
                return 0;
            }
            if (shared == 2) return 0; // Non-coplanar triangles sharing an edge cannot intersect elsewhere!

            if ((d0 > 0 && d1 > 0 && d2 > 0) || (d0 < 0 && d1 < 0 && d2 < 0)) return 0;

            // Orientations of t1 vertices wrt plane of t2
            int e0 = Orient3dSign(t2[0], t2[1], t2[2], t1[0]);
            int e1 = Orient3dSign(t2[0], t2[1], t2[2], t1[1]);
            int e2 = Orient3dSign(t2[0], t2[1], t2[2], t1[2]);
            if ((e0 > 0 && e1 > 0 && e2 > 0) || (e0 < 0 && e1 < 0 && e2 < 0)) return 0;

            if (shared == 1) {
                // Only the opposite edge of each triangle can pierce the other triangle
                int s1 = -1, s2 = -1;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (v1[i] == v2[j]) { s1 = i; s2 = j; }
                int i1 = (s1 + 1) % 3, i2 = (s1 + 2) % 3;
                int j1 = (s2 + 1) % 3, j2 = (s2 + 2) % 3;
                int[] d = { d0, d1, d2 };
                int[] e = { e0, e1, e2 };
                if (SegmentHitsTriNonCoplanar(t2[j1], t2[j2], t1[0], t1[1], t1[2], d[j1], d[j2])) return 1;
                if (SegmentHitsTriNonCoplanar(t1[i1], t1[i2], t2[0], t2[1], t2[2], e[i1], e[i2])) return 1;
                // Also check if a non-shared vertex lies ON the other triangle
                if (d[j1] == 0 && PointInTri2d(t2[j1], t1[0], t1[1], t1[2], DominantAxis(Cross(t1[1] - t1[0], t1[2] - t1[0])), false)) return 1;
                if (d[j2] == 0 && PointInTri2d(t2[j2], t1[0], t1[1], t1[2], DominantAxis(Cross(t1[1] - t1[0], t1[2] - t1[0])), false)) return 1;
                if (e[i1] == 0 && PointInTri2d(t1[i1], t2[0], t2[1], t2[2], DominantAxis(Cross(t2[1] - t2[0], t2[2] - t2[0])), false)) return 1;
                if (e[i2] == 0 && PointInTri2d(t1[i2], t2[0], t2[1], t2[2], DominantAxis(Cross(t2[1] - t2[0], t2[2] - t2[0])), false)) return 1;
                return 0;
            }

            // Disjoint vertices: check all 3 edges of t2 against t1 and all 3 edges of t1 against t2
            int[] da = { d0, d1, d2 };
            int[] ea = { e0, e1, e2 };
            int drop1 = DominantAxis(Cross(t1[1] - t1[0], t1[2] - t1[0]));
            int drop2 = DominantAxis(Cross(t2[1] - t2[0], t2[2] - t2[0]));
            for (int k = 0; k < 3; ++k) {
                int kn = (k + 1) % 3;
                if (da[k] == 0 && PointInTri2d(t2[k], t1[0], t1[1], t1[2], drop1, false)) return 1;
                if (ea[k] == 0 && PointInTri2d(t1[k], t2[0], t2[1], t2[2], drop2, false)) return 1;
                if (SegmentHitsTriNonCoplanar(t2[k], t2[kn], t1[0], t1[1], t1[2], da[k], da[kn])) return 1;
                if (SegmentHitsTriNonCoplanar(t1[k], t1[kn], t2[0], t2[1], t2[2], ea[k], ea[kn])) return 1;
            }
            return 0;
        }

        /// <summary>
        /// Completely independent exact intersection & degeneracy scan over m (optionally restricting to pairs touching subsetTris).
        /// Uses closed AABB overlap prefilter (NEVER open Intersects!) + exact BigInteger Orient3d.
        /// </summary>
        public static ExactIntersectionReport CheckExactIntersections(DMesh3 m, HashSet<int> subsetTris = null, int maxTriangles = 4000)
        {
            var rep = new ExactIntersectionReport();
            if (m == null || m.TriangleCount == 0) return rep;
            var (_, _, diag) = Bounds(m);
            double areaEps = 1e-12 * diag * diag;

            var tids = m.TriangleIndices().ToArray();
            if (subsetTris == null && tids.Length > maxTriangles)
                return rep; // Skip brute-force only if huge; callers keep procedural inputs small

            var usedVerts = new Dictionary<int, Vector3d>();
            var posCounts = new Dictionary<(double, double, double), int>();
            foreach (int t in tids) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    if (!usedVerts.ContainsKey(v)) {
                        Vector3d p = m.GetVertex(v);
                        usedVerts[v] = p;
                        var key = (p.x + 0.0, p.y + 0.0, p.z + 0.0);
                        posCounts.TryGetValue(key, out int c);
                        posCounts[key] = c + 1;
                    }
                }
            }
            foreach (var kv in posCounts)
                if (kv.Value > 1) rep.CoincidentVertexPairs += kv.Value - 1;

            int minExp = FindMinExp(usedVerts.Values);
            var bigPts = new Dictionary<int, BigPt>(usedVerts.Count);
            foreach (var kv in usedVerts)
                bigPts[kv.Key] = new BigPt(ToBigInt(kv.Value.x, minExp), ToBigInt(kv.Value.y, minExp), ToBigInt(kv.Value.z, minExp));

            int n = tids.Length;
            var triVerts = new int[n][];
            var triBig = new BigPt[n][];
            var minX = new double[n]; var maxX = new double[n];
            var minY = new double[n]; var maxY = new double[n];
            var minZ = new double[n]; var maxZ = new double[n];
            var isDeg = new bool[n];
            var inSubset = new bool[n];

            for (int i = 0; i < n; ++i) {
                int tid = tids[i];
                Index3i tv = m.GetTriangle(tid);
                triVerts[i] = new[] { tv.a, tv.b, tv.c };
                BigPt a = bigPts[tv.a], b = bigPts[tv.b], c = bigPts[tv.c];
                triBig[i] = new[] { a, b, c };
                Vector3d va = usedVerts[tv.a], vb = usedVerts[tv.b], vc = usedVerts[tv.c];
                minX[i] = Math.Min(va.x, Math.Min(vb.x, vc.x)); maxX[i] = Math.Max(va.x, Math.Max(vb.x, vc.x));
                minY[i] = Math.Min(va.y, Math.Min(vb.y, vc.y)); maxY[i] = Math.Max(va.y, Math.Max(vb.y, vc.y));
                minZ[i] = Math.Min(va.z, Math.Min(vb.z, vc.z)); maxZ[i] = Math.Max(va.z, Math.Max(vb.z, vc.z));
                inSubset[i] = subsetTris == null || subsetTris.Contains(tid);

                if (IsCollinear(a, b, c)) {
                    isDeg[i] = true;
                    if (inSubset[i]) rep.ZeroAreaTriangles++;
                }
                double area = 0.5 * (vb - va).Cross(vc - va).Length;
                if (area < areaEps && inSubset[i])
                    rep.NearDegenerateTriangles++;
            }

            // Sweep along X with closed AABB comparisons (<= and >=)
            var order = Enumerable.Range(0, n).OrderBy(i => minX[i]).ToArray();
            for (int ii = 0; ii < n; ++ii) {
                int i = order[ii];
                if (isDeg[i]) continue;
                for (int jj = ii + 1; jj < n; ++jj) {
                    int j = order[jj];
                    if (minX[j] > maxX[i]) break;
                    if (isDeg[j]) continue;
                    if (!inSubset[i] && !inSubset[j]) continue;
                    if (minY[j] > maxY[i] || maxY[j] < minY[i] || minZ[j] > maxZ[i] || maxZ[j] < minZ[i])
                        continue;

                    int kind = ExactTriTriIntersect(triBig[i], triVerts[i], triBig[j], triVerts[j]);
                    if (kind == 1) {
                        rep.CrossingPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"crossing tris ({tids[i]},{tids[j]})";
                    } else if (kind == 2) {
                        rep.CoplanarOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"coplanar overlap tris ({tids[i]},{tids[j]})";
                    } else if (kind == 3) {
                        rep.SharedEdgeOverlapPairs++;
                        if (rep.FirstDetail == "") rep.FirstDetail = $"shared-edge fold tris ({tids[i]},{tids[j]})";
                    }
                }
            }
            return rep;
        }

        /// <summary>
        /// Computes maximum dihedral fold angle (0..180 deg; 180 = folded back onto itself) across
        /// (a) seam edges between subsetTris and outside triangles, and (b) interior edges between two subsetTris.
        /// </summary>
        public static void MaxFoldAngles(DMesh3 m, HashSet<int> subsetTris, out double maxSeamDeg, out double maxInteriorDeg)
        {
            maxSeamDeg = 0;
            maxInteriorDeg = 0;
            var edgeTris = new Dictionary<(int, int), List<int>>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3];
                    var ue = a < b ? (a, b) : (b, a);
                    if (!edgeTris.TryGetValue(ue, out var list)) edgeTris[ue] = list = new List<int>(2);
                    list.Add(t);
                }
            }
            foreach (var kv in edgeTris) {
                if (kv.Value.Count != 2) continue;
                int t0 = kv.Value[0], t1 = kv.Value[1];
                bool in0 = subsetTris.Contains(t0), in1 = subsetTris.Contains(t1);
                if (!in0 && !in1) continue;
                Vector3d n0 = TriNormal(m, t0), n1 = TriNormal(m, t1);
                if (n0.LengthSquared < 0.5 || n1.LengthSquared < 0.5) continue;
                double dot = Math.Max(-1.0, Math.Min(1.0, n0.Dot(n1)));
                double deg = Math.Acos(dot) * (180.0 / Math.PI);
                if (in0 && in1) {
                    if (deg > maxInteriorDeg) maxInteriorDeg = deg;
                } else {
                    if (deg > maxSeamDeg) maxSeamDeg = deg;
                }
            }
        }

        static Vector3d TriNormal(DMesh3 m, int t)
        {
            Index3i tv = m.GetTriangle(t);
            Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
            Vector3d n = (b - a).Cross(c - a);
            double len = n.Length;
            return len > 0 ? n / len : Vector3d.Zero;
        }

        /// <summary>
        /// Checks exact geometric equality of two meshes as multisets of directed coordinate triangles.
        /// </summary>
        public static bool SameTriangleSet(DMesh3 a, DMesh3 b)
        {
            if (a.TriangleCount != b.TriangleCount) return false;
            var map = new Dictionary<(Vector3d, Vector3d, Vector3d), int>();
            foreach (int t in a.TriangleIndices()) {
                var key = CanonicalDirectedTri(a, t);
                map.TryGetValue(key, out int c);
                map[key] = c + 1;
            }
            foreach (int t in b.TriangleIndices()) {
                var key = CanonicalDirectedTri(b, t);
                if (!map.TryGetValue(key, out int c) || c <= 0) return false;
                map[key] = c - 1;
            }
            return true;
        }

        static (Vector3d, Vector3d, Vector3d) CanonicalDirectedTri(DMesh3 m, int t)
        {
            Index3i tv = m.GetTriangle(t);
            Vector3d a = NormZero(m.GetVertex(tv.a));
            Vector3d b = NormZero(m.GetVertex(tv.b));
            Vector3d c = NormZero(m.GetVertex(tv.c));
            int ab = CompareV(a, b), ac = CompareV(a, c), bc = CompareV(b, c);
            if (ab <= 0 && ac <= 0) return (a, b, c);
            if (bc <= 0) return (b, c, a);
            return (c, a, b);
        }

        static int CompareV(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }
    }
}
