using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T1
{
    /// <summary>
    /// Independent oracle for Bug Hunt Wave T1 (upgraded per issue #3930 comment 8068949601 Step 1).
    /// Reads ONLY vertex coordinates (VertexIndices, GetVertex) and triangle triples (TriangleIndices, GetTriangle)
    /// from DMesh3 — shares ZERO code with MeshRobustRepair, MeshAutoRepair, MeshPostRepairCleanup,
    /// hole fillers, MeshWindingNumberSolidify, DMeshAABBTree3, MeshRepairMetrics, MeshMeasurements,
    /// MeshConnectedComponents, ExactTriangleIntersection, or DistPoint3Triangle3.
    ///
    /// Never skips checks silently:
    /// - CheckExactIntersections checks meshes of any size (no 4,000-triangle skip; throws if an explicit cap is exceeded).
    /// - Non-finite vertices throw / fail explicitly (never silently cast to BigInteger or skipped).
    /// - SurfaceDistanceBothWays evaluates 10 deterministic points per triangle in both directions via exact PointTriangleDistSq.
    /// - ComparePartVolumes checks both total signed volume and every matched connected component's volume.
    /// - CompareSolid requires checkedPts > 0, checks exact integer winding match (catching doubled parts w=2 vs w=1),
    ///   and samples every expected and actual component explicitly.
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
            public Vector3d Center => 0.5 * (Min + Max);
            public double Diag => (Max - Min).Length;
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

            public int TotalIntersections => CrossingPairs + CoplanarOverlapPairs + SharedEdgeOverlapPairs;
        }

        /// <summary>
        /// Two-sided surface distance measured with 10 deterministic points per triangle
        /// (3 corners, 3 edge midpoints, centroid, 3 symmetric interior points) via exact PointTriangleDistSq.
        /// Reports "lost" (expected -> actual) and "added" (actual -> expected) separately.
        /// </summary>
        public sealed class SurfaceDistanceReport
        {
            public const int DefaultSamplesPerTriangle = 10;

            public double LostMax;
            public Vector3d LostPoint;
            public int LostExpectedTri = -1;
            public int ExpectedSamplesEvaluated;

            public double AddedMax;
            public Vector3d AddedPoint;
            public int AddedActualTri = -1;
            public int ActualSamplesEvaluated;

            public int SamplesPerTriangle = DefaultSamplesPerTriangle;

            public double SymmetricMax => Math.Max(LostMax, AddedMax);

            public override string ToString() =>
                string.Format(CultureInfo.InvariantCulture,
                    "lost={0:G6} (tri {1} at ({2:G6},{3:G6},{4:G6}), {5} pts), added={6:G6} (tri {7} at ({8:G6},{9:G6},{10:G6}), {11} pts)",
                    LostMax, LostExpectedTri, LostPoint.x, LostPoint.y, LostPoint.z, ExpectedSamplesEvaluated,
                    AddedMax, AddedActualTri, AddedPoint.x, AddedPoint.y, AddedPoint.z, ActualSamplesEvaluated);
        }

        /// <summary>
        /// Per-method geometric and volume acceptance bounds (comment 8068949601 Step 1b).
        /// Always choose the limit matching the method and stage under test — never one blanket limit for all.
        /// </summary>
        public sealed class MethodLimit
        {
            public string MethodName;
            /// <summary> Max allowed expected -> actual surface distance ("lost") in model units. </summary>
            public double LostDistLimit;
            /// <summary> Max allowed actual -> expected surface distance ("added") in model units. </summary>
            public double AddedDistLimit;
            /// <summary> Relative tolerance on total signed volume. </summary>
            public double TotalVolumeRelTol;
            /// <summary> Relative tolerance on each matched component's signed volume. </summary>
            public double PartVolumeRelTol;
            /// <summary>
            /// Additional volume slack = PartVolumeAreaFactor * partArea * max(LostDistLimit, AddedDistLimit)
            /// for grid/remeshing methods where a 1-cell surface shift scales volume error with area * cellSize.
            /// Always 0 for exact/input-preserving methods.
            /// </summary>
            public double PartVolumeAreaFactor;
            /// <summary> Surface exclusion band (in model units) for solid-angle winding probes. </summary>
            public double WindingMargin;
            /// <summary> Require 1-to-1 matched component count between expected and actual. </summary>
            public bool RequireExactComponentCount = true;
            /// <summary> Require exact zero self-intersections and zero degenerate triangles. </summary>
            public bool CheckIntersections = true;
            public string Rationale;

            public double SurfaceDistLimit => Math.Max(LostDistLimit, AddedDistLimit);
        }

        /// <summary>
        /// Documented per-method limits for every T1 operation (comment 8068949601 Step 1b).
        /// </summary>
        public static class MethodLimits
        {
            /// <summary>
            /// Result must equal the input or an exact cut (MeshRobustRepair PassThrough, untouched closed mesh,
            /// planar hole filler on exact planar face without remeshing): 1e-9 of diagonal.
            /// </summary>
            public static MethodLimit ExactInputOrCut(string name, double diag) => new MethodLimit {
                MethodName = name,
                LostDistLimit = 1e-9 * diag,
                AddedDistLimit = 1e-9 * diag,
                TotalVolumeRelTol = 1e-6,
                PartVolumeRelTol = 1e-5,
                PartVolumeAreaFactor = 0.0,
                WindingMargin = 1e-6 * diag,
                RequireExactComponentCount = true,
                CheckIntersections = true,
                Rationale = "1e-9 of diagonal where result must equal input or exact cut"
            };

            /// <summary>
            /// MeshPostRepairCleanup: documented MaxCollapseDisplacement * diag (default 1e-4 * diag)
            /// and volume guard 0.5 * area * sqrt(DegenerateAreaFactor) * diag (MeshPostRepairCleanup.cs:25-70).
            /// </summary>
            public static MethodLimit PostRepairCleanup(double diag, double maxCollapseDisplacement = 1e-4)
            {
                double dist = maxCollapseDisplacement > 0
                    ? Math.Max(1e-9 * diag, maxCollapseDisplacement * diag)
                    : 1e-9 * diag;
                return new MethodLimit {
                    MethodName = "MeshPostRepairCleanup",
                    LostDistLimit = dist,
                    AddedDistLimit = dist,
                    TotalVolumeRelTol = 1e-3,
                    PartVolumeRelTol = 2e-3,
                    PartVolumeAreaFactor = 0.0,
                    WindingMargin = Math.Max(1e-6 * diag, dist),
                    RequireExactComponentCount = true,
                    CheckIntersections = true,
                    Rationale = $"MeshPostRepairCleanup documented MaxCollapseDisplacement={maxCollapseDisplacement:G3} * diag"
                };
            }

            /// <summary>
            /// MeshAutoRepair: documented EffectiveRepairTolerance (2x merge pass, default 1e-8 * diag),
            /// EffectiveMinEdgeLength (default 1e-6 * diag), and PostRepairCleanup MaxCollapseDisplacement (1e-4 * diag)
            /// when enabled (MeshAutoRepair.cs:64-92). Pass holeSagittaBound > 0 only when reconstructing a curved hole.
            /// </summary>
            public static MethodLimit AutoRepair(
                double diag,
                double effectiveRepairTol = 0,
                double effectiveMinEdge = 0,
                bool postRepairCleanup = true,
                double holeSagittaBound = 0)
            {
                double cleanupLim = postRepairCleanup ? 1e-4 * diag : 1e-9 * diag;
                double tolLim = Math.Max(2.0 * effectiveRepairTol, effectiveMinEdge);
                double dist = Math.Max(Math.Max(cleanupLim, tolLim), Math.Max(1e-9 * diag, holeSagittaBound));
                double volRel = holeSagittaBound > 0 ? 5e-3 : 1e-3;
                return new MethodLimit {
                    MethodName = "MeshAutoRepair",
                    LostDistLimit = dist,
                    AddedDistLimit = dist,
                    TotalVolumeRelTol = volRel,
                    PartVolumeRelTol = 2.0 * volRel,
                    PartVolumeAreaFactor = holeSagittaBound > 0 ? 0.5 : 0.0,
                    WindingMargin = Math.Max(1e-6 * diag, dist),
                    RequireExactComponentCount = true,
                    CheckIntersections = true,
                    Rationale = $"MeshAutoRepair documented tol max(2*repairTol, minEdge, cleanup={(postRepairCleanup ? "1e-4*diag" : "1e-9*diag")}, holeBound={holeSagittaBound:G3})"
                };
            }

            /// <summary>
            /// MeshRobustRepair ExactResolve stage: documented SafeRounding displacement bound
            /// (RoundingMaxDisplacement * largestPartDiag, default 1e-5) + post-resolve cleanup (1e-4 * largestPartDiag).
            /// </summary>
            public static MethodLimit ExactResolve(
                double diag,
                double largestPartDiag,
                double roundingMaxDisplacement = 1e-5,
                double roundingAbsTol = 0,
                double holeSagittaBound = 0)
            {
                double refDiag = largestPartDiag > 0 ? largestPartDiag : diag;
                double dist = Math.Max(
                    Math.Max(1e-9 * diag, Math.Max(roundingMaxDisplacement * refDiag, roundingAbsTol)),
                    Math.Max(1e-4 * refDiag, holeSagittaBound));
                return new MethodLimit {
                    MethodName = "MeshRobustRepair.ExactResolve",
                    LostDistLimit = dist,
                    AddedDistLimit = dist,
                    TotalVolumeRelTol = 2e-3,
                    PartVolumeRelTol = 5e-3,
                    PartVolumeAreaFactor = holeSagittaBound > 0 ? 0.5 : 0.0,
                    WindingMargin = Math.Max(1e-6 * diag, dist),
                    RequireExactComponentCount = true,
                    CheckIntersections = true,
                    Rationale = $"ExactResolve rounding ({roundingMaxDisplacement:G3}) + cleanup (1e-4) * largestPartDiag"
                };
            }

            /// <summary>
            /// Grid methods (MeshWindingNumberSolidify and MeshRobustRepair Solidify stage):
            /// DualContouring (Hermite sharp-feature projection): 1 grid cell side (UsedCellSize) in both directions.
            /// MarchingCubes (documented as rounding sharp edges/corners): 1 grid cell diagonal (sqrt(3) * UsedCellSize).
            /// Per-part volume bound scales with partArea * surfaceDistLimit (plus 5% floor).
            /// </summary>
            public static MethodLimit GridSolidify(string name, double cellSize, double diag, bool isMarchingCubes = false, bool requireExactComponents = true)
            {
                if (!IsFinite(cellSize) || cellSize <= 0)
                    throw new ArgumentException($"GridSolidify requires positive finite cellSize, got {cellSize:R}");
                double distLim = isMarchingCubes ? Math.Sqrt(3.0) * cellSize : cellSize;
                return new MethodLimit {
                    MethodName = name,
                    LostDistLimit = distLim,
                    AddedDistLimit = distLim,
                    TotalVolumeRelTol = 0.05,
                    PartVolumeRelTol = 0.05,
                    PartVolumeAreaFactor = 1.0,
                    WindingMargin = distLim,
                    RequireExactComponentCount = requireExactComponents,
                    CheckIntersections = true,
                    Rationale = isMarchingCubes
                        ? $"Grid method (MarchingCubes, rounds sharp corners): 1 cell diagonal = sqrt(3) * {cellSize:G6} = {distLim:G6} (diag={diag:G6})"
                        : $"Grid method (DualContouring): 1 cell = {cellSize:G6} (diag={diag:G6})"
                };
            }

            /// <summary>
            /// MeshRobustRepair AlphaWrap stage: documented UsedOffset (x1.5 when simplified) outside the input,
            /// plus UsedAlpha for bridged concavities (docs/guides/repair-and-wrapping.md).
            /// </summary>
            public static MethodLimit AlphaWrap(double usedOffset, double usedAlpha, double diag, bool simplified = true)
            {
                double addedLim = (simplified ? 1.5 : 1.0) * usedOffset + 1e-6 * diag;
                double lostLim = usedOffset + usedAlpha + 1e-6 * diag;
                return new MethodLimit {
                    MethodName = "MeshRobustRepair.AlphaWrap",
                    LostDistLimit = lostLim,
                    AddedDistLimit = addedLim,
                    TotalVolumeRelTol = 0.10,
                    PartVolumeRelTol = 0.10,
                    PartVolumeAreaFactor = 1.5,
                    WindingMargin = Math.Max(addedLim, usedOffset),
                    RequireExactComponentCount = false,
                    CheckIntersections = true,
                    Rationale = $"AlphaWrap documented Offset={usedOffset:G4}, Alpha={usedAlpha:G4}, simplified={simplified}"
                };
            }

            /// <summary>
            /// PlanarHoleFiller: documented merge tolerance ~1e-6 * max(loopBounds.Width, loopBounds.Height)
            /// (PlanarHoleFiller.cs:22).
            /// </summary>
            public static MethodLimit PlanarHoleFiller(double diag, double loopBoundsMaxSide)
            {
                double dist = Math.Max(1e-9 * diag, 2e-6 * Math.Max(loopBoundsMaxSide, diag));
                return new MethodLimit {
                    MethodName = "PlanarHoleFiller",
                    LostDistLimit = dist,
                    AddedDistLimit = dist,
                    TotalVolumeRelTol = 1e-5,
                    PartVolumeRelTol = 1e-4,
                    PartVolumeAreaFactor = 0.0,
                    WindingMargin = Math.Max(1e-6 * diag, dist),
                    RequireExactComponentCount = true,
                    CheckIntersections = true,
                    Rationale = "PlanarHoleFiller documented ~1e-6 * loopBounds merge tolerance"
                };
            }

            /// <summary>
            /// Hole fillers (SimpleHoleFiller, MinimalHoleFill, LiepaHoleFill, SmoothedHoleFill,
            /// BiharmonicHoleFill, AutoHoleFill): 1e-9 * diag on planar holes (holeSagittaBound == 0),
            /// or explicit sagitta/chord bound on curved holes.
            /// </summary>
            public static MethodLimit HoleFiller(string name, double diag, double holeSagittaBound = 0)
            {
                double dist = Math.Max(1e-9 * diag, holeSagittaBound);
                double volRel = holeSagittaBound > 0 ? 5e-3 : 1e-6;
                return new MethodLimit {
                    MethodName = name,
                    LostDistLimit = dist,
                    AddedDistLimit = dist,
                    TotalVolumeRelTol = volRel,
                    PartVolumeRelTol = holeSagittaBound > 0 ? 1e-2 : 1e-5,
                    PartVolumeAreaFactor = holeSagittaBound > 0 ? 0.5 : 0.0,
                    WindingMargin = Math.Max(1e-6 * diag, dist),
                    RequireExactComponentCount = true,
                    CheckIntersections = true,
                    Rationale = holeSagittaBound > 0
                        ? $"{name} curved hole sagitta bound {holeSagittaBound:G4}"
                        : $"{name} planar hole exact bound 1e-9 * diag"
                };
            }
        }

        public static bool IsFinite(double x) => !double.IsNaN(x) && !double.IsInfinity(x);
        public static bool IsFinite(Vector3d v) => IsFinite(v.x) && IsFinite(v.y) && IsFinite(v.z);

        /// <summary>
        /// Checks that mesh is non-empty, ALL vertices (including unreferenced ones) are finite,
        /// every triangle has 3 distinct vertices, every directed edge (u,v) appears exactly once
        /// with its reverse (v,u), and every vertex has a single fan (no bowties).
        /// Returns "" if valid, otherwise describes the violation.
        /// </summary>
        public static string ClosedManifold(DMesh3 m)
        {
            if (m == null) return "null mesh";
            if (m.TriangleCount == 0) return "empty mesh";
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (!IsFinite(p))
                    return $"non-finite vertex {v}: ({p.x},{p.y},{p.z})";
            }
            var dir = new Dictionary<(int, int), int>();
            var at = new Dictionary<int, List<Index3i>>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == tv.b || tv.b == tv.c || tv.a == tv.c)
                    return $"degenerate index triangle {t}: ({tv.a},{tv.b},{tv.c})";
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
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
        /// Checks all vertices for finiteness.
        /// </summary>
        public static string ManifoldConsistent(DMesh3 m, out int boundaryEdgeCount)
        {
            boundaryEdgeCount = 0;
            if (m == null) return "null mesh";
            if (m.TriangleCount == 0) return "empty mesh";
            foreach (int v in m.VertexIndices()) {
                if (!IsFinite(m.GetVertex(v)))
                    return $"non-finite vertex {v}";
            }
            var dir = new Dictionary<(int, int), int>();
            var undir = new Dictionary<(int, int), int>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                if (tv.a == tv.b || tv.b == tv.c || tv.a == tv.c)
                    return $"degenerate index triangle {t}";
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3];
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

        public static List<(int a, int b, Vector3d pa, Vector3d pb)> CaptureLoopBoundaryEdges(DMesh3 m, EdgeLoop loop)
        {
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
                    if (!IsFinite(p))
                        throw new InvalidOperationException($"Bounds: non-finite vertex {tv[k]}: ({p.x},{p.y},{p.z})");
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
        /// Independent edge-connected component decomposition, with per-component signed volume
        /// (computed relative to each component's own origin for UTM accuracy) and surface area.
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
                    info = new ComponentInfo {
                        IsClosed = true,
                        Min = new Vector3d(double.MaxValue, double.MaxValue, double.MaxValue),
                        Max = new Vector3d(double.MinValue, double.MinValue, double.MinValue)
                    };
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
            var comps = Components(m);
            bool allClosed = true;
            foreach (var c in comps) if (!c.IsClosed) { allClosed = false; break; }
            if (allClosed) {
                double total = 0;
                foreach (var c in comps) total += c.SignedVolume;
                return total;
            }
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
        /// Returns NaN if p coincides with a mesh vertex (never silently skips a triangle).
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
                if (la == 0 || lb == 0 || lc == 0)
                    return double.NaN;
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
            return best == double.MaxValue ? double.PositiveInfinity : Math.Sqrt(best);
        }

        // ============ Independent Sorted-Axis Exact Brute-Force Distance Index ============

        /// <summary>
        /// Zero-dependency sorted-axis exact triangle distance structure.
        /// Uses ONLY exact closed AABB lower bounds + prefixMax pruning + PointTriangleDistSq.
        /// Mathematically guaranteed to return the exact same squared distance as an O(N) brute-force scan.
        /// </summary>
        sealed class ExactSortedTriSet
        {
            public readonly int Count;
            readonly int axis; // 0=X, 1=Y, 2=Z
            readonly Vector3d[] A, B, C;
            readonly double[] Min0, Max0, Min1, Max1, Min2, Max2; // axis-permuted AABBs
            readonly double[] PrefixMax0;

            public ExactSortedTriSet(DMesh3 m)
            {
                var tids = m.TriangleIndices().ToArray();
                Count = tids.Length;
                if (Count == 0) {
                    A = B = C = new Vector3d[0];
                    Min0 = Max0 = Min1 = Max1 = Min2 = Max2 = PrefixMax0 = new double[0];
                    return;
                }

                var rawA = new Vector3d[Count];
                var rawB = new Vector3d[Count];
                var rawC = new Vector3d[Count];
                var xLo = new double[Count]; var xHi = new double[Count];
                var yLo = new double[Count]; var yHi = new double[Count];
                var zLo = new double[Count]; var zHi = new double[Count];
                double gx0 = double.MaxValue, gx1 = double.MinValue;
                double gy0 = double.MaxValue, gy1 = double.MinValue;
                double gz0 = double.MaxValue, gz1 = double.MinValue;
                double sumSx = 0, sumSy = 0, sumSz = 0;

                for (int i = 0; i < Count; ++i) {
                    Index3i tv = m.GetTriangle(tids[i]);
                    Vector3d a = m.GetVertex(tv.a), b = m.GetVertex(tv.b), c = m.GetVertex(tv.c);
                    if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c))
                        throw new InvalidOperationException($"ExactSortedTriSet: non-finite vertex in triangle {tids[i]}");
                    rawA[i] = a; rawB[i] = b; rawC[i] = c;
                    double lx = Math.Min(a.x, Math.Min(b.x, c.x)), hx = Math.Max(a.x, Math.Max(b.x, c.x));
                    double ly = Math.Min(a.y, Math.Min(b.y, c.y)), hy = Math.Max(a.y, Math.Max(b.y, c.y));
                    double lz = Math.Min(a.z, Math.Min(b.z, c.z)), hz = Math.Max(a.z, Math.Max(b.z, c.z));
                    xLo[i] = lx; xHi[i] = hx; yLo[i] = ly; yHi[i] = hy; zLo[i] = lz; zHi[i] = hz;
                    if (lx < gx0) gx0 = lx; if (hx > gx1) gx1 = hx;
                    if (ly < gy0) gy0 = ly; if (hy > gy1) gy1 = hy;
                    if (lz < gz0) gz0 = lz; if (hz > gz1) gz1 = hz;
                    sumSx += hx - lx; sumSy += hy - ly; sumSz += hz - lz;
                }

                // Pick axis with smallest average relative triangle span (maximizes pruning)
                double rx = gx1 > gx0 ? sumSx / (gx1 - gx0) : double.PositiveInfinity;
                double ry = gy1 > gy0 ? sumSy / (gy1 - gy0) : double.PositiveInfinity;
                double rz = gz1 > gz0 ? sumSz / (gz1 - gz0) : double.PositiveInfinity;
                if (rx <= ry && rx <= rz) axis = 0;
                else if (ry <= rz) axis = 1;
                else axis = 2;

                double[] keyLo = axis == 0 ? xLo : (axis == 1 ? yLo : zLo);
                var order = new int[Count];
                for (int i = 0; i < Count; ++i) order[i] = i;
                Array.Sort(order, (i, j) => keyLo[i].CompareTo(keyLo[j]));

                A = new Vector3d[Count]; B = new Vector3d[Count]; C = new Vector3d[Count];
                Min0 = new double[Count]; Max0 = new double[Count];
                Min1 = new double[Count]; Max1 = new double[Count];
                Min2 = new double[Count]; Max2 = new double[Count];
                PrefixMax0 = new double[Count];

                double runMax = double.NegativeInfinity;
                for (int k = 0; k < Count; ++k) {
                    int idx = order[k];
                    A[k] = rawA[idx]; B[k] = rawB[idx]; C[k] = rawC[idx];
                    if (axis == 0) {
                        Min0[k] = xLo[idx]; Max0[k] = xHi[idx];
                        Min1[k] = yLo[idx]; Max1[k] = yHi[idx];
                        Min2[k] = zLo[idx]; Max2[k] = zHi[idx];
                    } else if (axis == 1) {
                        Min0[k] = yLo[idx]; Max0[k] = yHi[idx];
                        Min1[k] = zLo[idx]; Max1[k] = zHi[idx];
                        Min2[k] = xLo[idx]; Max2[k] = xHi[idx];
                    } else {
                        Min0[k] = zLo[idx]; Max0[k] = zHi[idx];
                        Min1[k] = xLo[idx]; Max1[k] = xHi[idx];
                        Min2[k] = yLo[idx]; Max2[k] = yHi[idx];
                    }
                    if (Max0[k] > runMax) runMax = Max0[k];
                    PrefixMax0[k] = runMax;
                }
            }

            public double DistanceSq(Vector3d p, ref int hintIdx)
            {
                if (Count == 0) return double.PositiveInfinity;
                double p0, p1, p2;
                if (axis == 0) { p0 = p.x; p1 = p.y; p2 = p.z; }
                else if (axis == 1) { p0 = p.y; p1 = p.z; p2 = p.x; }
                else { p0 = p.z; p1 = p.x; p2 = p.y; }

                // Binary search for first triangle with Min0[i] >= p0
                int lo = 0, hi = Count;
                while (lo < hi) {
                    int mid = (lo + hi) >> 1;
                    if (Min0[mid] < p0) lo = mid + 1;
                    else hi = mid;
                }
                int start = lo;

                double bestSq = double.PositiveInfinity;
                int bestIdx = hintIdx >= 0 && hintIdx < Count ? hintIdx : (start < Count ? start : Count - 1);
                if (bestIdx >= 0 && bestIdx < Count) {
                    bestSq = PointTriangleDistSq(p, A[bestIdx], B[bestIdx], C[bestIdx]);
                    if (bestSq == 0.0) { hintIdx = bestIdx; return 0.0; }
                }
                if (start < Count && start != bestIdx) {
                    double d2 = PointTriangleDistSq(p, A[start], B[start], C[start]);
                    if (d2 < bestSq) { bestSq = d2; bestIdx = start; if (bestSq == 0.0) { hintIdx = bestIdx; return 0.0; } }
                }
                if (start > 0 && start - 1 != bestIdx) {
                    double d2 = PointTriangleDistSq(p, A[start - 1], B[start - 1], C[start - 1]);
                    if (d2 < bestSq) { bestSq = d2; bestIdx = start - 1; if (bestSq == 0.0) { hintIdx = bestIdx; return 0.0; } }
                }

                // Scan right: Min0[i] is sorted ascending, so once (Min0[i] - p0)^2 >= bestSq, stop.
                for (int i = start; i < Count; ++i) {
                    double d0 = Min0[i] - p0;
                    double d0Sq = d0 > 0 ? d0 * d0 : 0.0;
                    if (d0Sq >= bestSq) break;
                    double d1 = p1 < Min1[i] ? Min1[i] - p1 : (p1 > Max1[i] ? p1 - Max1[i] : 0.0);
                    double boxSq = d0Sq + d1 * d1;
                    if (boxSq >= bestSq) continue;
                    double d2 = p2 < Min2[i] ? Min2[i] - p2 : (p2 > Max2[i] ? p2 - Max2[i] : 0.0);
                    if (boxSq + d2 * d2 >= bestSq) continue;
                    double triSq = PointTriangleDistSq(p, A[i], B[i], C[i]);
                    if (triSq < bestSq) {
                        bestSq = triSq;
                        bestIdx = i;
                        if (bestSq == 0.0) { hintIdx = bestIdx; return 0.0; }
                    }
                }

                // Scan left: PrefixMax0[i] = max_{j<=i} Max0[j], so once (p0 - PrefixMax0[i])^2 >= bestSq, stop.
                for (int i = start - 1; i >= 0; --i) {
                    double pfx = p0 - PrefixMax0[i];
                    if (pfx > 0 && pfx * pfx >= bestSq) break;
                    double d0 = p0 > Max0[i] ? p0 - Max0[i] : 0.0;
                    double d0Sq = d0 * d0;
                    if (d0Sq >= bestSq) continue;
                    double d1 = p1 < Min1[i] ? Min1[i] - p1 : (p1 > Max1[i] ? p1 - Max1[i] : 0.0);
                    double boxSq = d0Sq + d1 * d1;
                    if (boxSq >= bestSq) continue;
                    double d2 = p2 < Min2[i] ? Min2[i] - p2 : (p2 > Max2[i] ? p2 - Max2[i] : 0.0);
                    if (boxSq + d2 * d2 >= bestSq) continue;
                    double triSq = PointTriangleDistSq(p, A[i], B[i], C[i]);
                    if (triSq < bestSq) {
                        bestSq = triSq;
                        bestIdx = i;
                        if (bestSq == 0.0) { hintIdx = bestIdx; return 0.0; }
                    }
                }

                hintIdx = bestIdx;
                return bestSq;
            }
        }

        // 10 deterministic barycentric sample points per triangle:
        // 3 corners, 3 edge midpoints, centroid, and 3 symmetric inner points.
        static readonly (double u, double v, double w)[] TriSamples10 = {
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.5, 0.5, 0.0),
            (0.0, 0.5, 0.5),
            (0.5, 0.0, 0.5),
            (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
            (2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0),
            (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0),
            (1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0),
        };

        /// <summary>
        /// Computes one-sided directed surface distance from every triangle of <paramref name="source"/>
        /// (10 deterministic points per triangle) to <paramref name="target"/> via exact PointTriangleDistSq.
        /// </summary>
        public static double DirectedSurfaceDistance(
            DMesh3 source,
            DMesh3 target,
            out Vector3d worstPoint,
            out int worstTri,
            out int samplesEvaluated)
        {
            worstPoint = Vector3d.Zero;
            worstTri = -1;
            samplesEvaluated = 0;
            if (source == null || source.TriangleCount == 0)
                return 0.0;
            if (target == null || target.TriangleCount == 0)
                return double.PositiveInfinity;

            var targetSet = new ExactSortedTriSet(target);
            double maxSq = -1.0;
            int hint = 0;
            foreach (int tid in source.TriangleIndices()) {
                Index3i tv = source.GetTriangle(tid);
                Vector3d a = source.GetVertex(tv.a), b = source.GetVertex(tv.b), c = source.GetVertex(tv.c);
                if (!IsFinite(a) || !IsFinite(b) || !IsFinite(c))
                    throw new InvalidOperationException($"DirectedSurfaceDistance: non-finite vertex in source triangle {tid}");
                for (int s = 0; s < TriSamples10.Length; ++s) {
                    var (u, v, w) = TriSamples10[s];
                    Vector3d p = u * a + v * b + w * c;
                    double d2 = targetSet.DistanceSq(p, ref hint);
                    samplesEvaluated++;
                    if (d2 > maxSq) {
                        maxSq = d2;
                        worstPoint = p;
                        worstTri = tid;
                    }
                }
            }
            return maxSq <= 0.0 ? 0.0 : Math.Sqrt(maxSq);
        }

        /// <summary>
        /// Computes two-sided surface distance with 10 points per triangle in both directions
        /// using independent exact PointTriangleDistSq. Reports "lost" (expected -> actual)
        /// and "added" (actual -> expected) separately (comment 8068949601 Step 1a).
        /// </summary>
        public static SurfaceDistanceReport SurfaceDistanceBothWays(DMesh3 expected, DMesh3 actual)
        {
            var rep = new SurfaceDistanceReport { SamplesPerTriangle = TriSamples10.Length };
            rep.LostMax = DirectedSurfaceDistance(expected, actual, out rep.LostPoint, out rep.LostExpectedTri, out rep.ExpectedSamplesEvaluated);
            rep.AddedMax = DirectedSurfaceDistance(actual, expected, out rep.AddedPoint, out rep.AddedActualTri, out rep.ActualSamplesEvaluated);
            return rep;
        }

        // ============ Per-Part and Total Volume Comparison (Step 1d) ============

        /// <summary>
        /// Compares both total signed volume and per-component signed volumes between expected and actual
        /// (comment 8068949601 Step 1d). Matches components 1-to-1 by volume sign and spatial proximity.
        /// Returns "" if matching within limits, else a diagnostic failure string.
        /// </summary>
        public static string ComparePartVolumes(
            DMesh3 expectedClean,
            DMesh3 actual,
            MethodLimit limit)
        {
            var (_, _, diagE) = Bounds(expectedClean);
            if (diagE <= 0) return "reference mesh has zero diagonal";
            var expComps = Components(expectedClean);
            var actComps = Components(actual);
            if (expComps.Count == 0) return "reference mesh has 0 components";
            if (actComps.Count == 0) return "actual mesh has 0 components";

            for (int j = 0; j < actComps.Count; ++j) {
                if (!actComps[j].IsClosed)
                    return $"actual component {j} ({actComps[j].Triangles.Count} tris) is open";
            }

            double vExpTotal = 0, vActTotal = 0;
            foreach (var c in expComps) vExpTotal += c.SignedVolume;
            foreach (var c in actComps) vActTotal += c.SignedVolume;

            double totalErr = Math.Abs(vActTotal - vExpTotal);
            double totalScale = Math.Max(Math.Abs(vExpTotal), 1e-12 * diagE * diagE * diagE);
            double totalAreaSlack = limit.PartVolumeAreaFactor > 0
                ? limit.PartVolumeAreaFactor * expComps.Sum(c => c.Area) * limit.SurfaceDistLimit
                : 0.0;
            double totalAllowed = Math.Max(limit.TotalVolumeRelTol * totalScale, totalAreaSlack);
            if (totalErr > totalAllowed)
                return $"total volume mismatch ({limit.MethodName}): actual={vActTotal:R}, expected={vExpTotal:R}, err={totalErr:G4} > allowed={totalAllowed:G4}";

            if (limit.RequireExactComponentCount && actComps.Count != expComps.Count) {
                string expList = string.Join(",", expComps.Select(c => c.SignedVolume.ToString("G4")));
                string actList = string.Join(",", actComps.Select(c => c.SignedVolume.ToString("G4")));
                return $"part count mismatch ({limit.MethodName}): actual={actComps.Count} [{actList}] vs expected={expComps.Count} [{expList}]";
            }

            if (actComps.Count == expComps.Count) {
                // Match 1-to-1 by same sign and minimum center distance (greedy on sorted candidate pairs)
                var pairs = new List<(double cost, int ei, int ai)>();
                for (int i = 0; i < expComps.Count; ++i) {
                    for (int j = 0; j < actComps.Count; ++j) {
                        bool sameSign = (expComps[i].SignedVolume >= 0 && actComps[j].SignedVolume >= 0)
                            || (expComps[i].SignedVolume < 0 && actComps[j].SignedVolume < 0);
                        if (!sameSign) continue;
                        double scale = Math.Max(expComps[i].Diag, 1e-12 * diagE);
                        double centerDist = (expComps[i].Center - actComps[j].Center).Length / scale;
                        double volDiff = Math.Abs(actComps[j].SignedVolume - expComps[i].SignedVolume) /
                            Math.Max(Math.Abs(expComps[i].SignedVolume), 1e-12 * scale * scale * scale);
                        pairs.Add((centerDist + 0.25 * volDiff, i, j));
                    }
                }
                pairs.Sort((a, b) => a.cost.CompareTo(b.cost));
                var usedE = new bool[expComps.Count];
                var usedA = new bool[actComps.Count];
                int matched = 0;
                foreach (var (_, ei, ai) in pairs) {
                    if (usedE[ei] || usedA[ai]) continue;
                    usedE[ei] = true;
                    usedA[ai] = true;
                    matched++;

                    var ec = expComps[ei];
                    var ac = actComps[ai];
                    double err = Math.Abs(ac.SignedVolume - ec.SignedVolume);
                    double partScale = Math.Max(Math.Abs(ec.SignedVolume), 1e-12 * diagE * diagE * diagE);
                    double areaSlack = limit.PartVolumeAreaFactor > 0
                        ? limit.PartVolumeAreaFactor * ec.Area * limit.SurfaceDistLimit
                        : 0.0;
                    double allowed = Math.Max(limit.PartVolumeRelTol * partScale, areaSlack);
                    if (err > allowed)
                        return $"part {ei} volume mismatch ({limit.MethodName}): actual={ac.SignedVolume:R}, expected={ec.SignedVolume:R}, err={err:G4} > allowed={allowed:G4} (part center {ec.Center:G4})";
                }
                if (matched != expComps.Count) {
                    return $"part sign/matching mismatch ({limit.MethodName}): only {matched}/{expComps.Count} components matched with same orientation sign";
                }
            }
            return "";
        }

        /// <summary>
        /// Full independent verification of a closed solid result against a known undamaged reference solid
        /// using the method-specific <see cref="MethodLimit"/>:
        /// 1. ClosedManifold
        /// 2. CheckExactIntersections (no 4,000-triangle skip) + ZeroAreaTriangles == 0
        /// 3. SurfaceDistanceBothWays (10 pts/tri, checking lost <= LostDistLimit and added <= AddedDistLimit separately)
        /// 4. ComparePartVolumes (per-part and total signed volume)
        /// 5. Solid-angle winding probes (exact integer winding match, catching doubled parts w=2 and inside-out parts w=-1)
        /// Returns "" if all checks pass, else the first detailed violation.
        /// </summary>
        public static string VerifyResult(
            DMesh3 expectedClean,
            DMesh3 actual,
            MethodLimit limit,
            int sampleCount = 120,
            int seed = 1001,
            List<Vector3d> extraProbePoints = null)
        {
            string cm = ClosedManifold(actual);
            if (cm != "")
                return $"[{limit.MethodName}] manifold: {cm}";

            if (limit.CheckIntersections) {
                var si = CheckExactIntersections(actual);
                if (si.ZeroAreaTriangles > 0)
                    return $"[{limit.MethodName}] exact-si: {si.ZeroAreaTriangles} exact zero-area triangles";
                if (si.TotalIntersections > 0)
                    return $"[{limit.MethodName}] exact-si: {si.TotalIntersections} intersections (cross={si.CrossingPairs}, cop={si.CoplanarOverlapPairs}, edge={si.SharedEdgeOverlapPairs}; {si.FirstDetail})";
            }

            var sd = SurfaceDistanceBothWays(expectedClean, actual);
            if (sd.LostMax > limit.LostDistLimit)
                return $"[{limit.MethodName}] surface-lost: {sd.LostMax:G6} > limit {limit.LostDistLimit:G6} ({sd})";
            if (sd.AddedMax > limit.AddedDistLimit)
                return $"[{limit.MethodName}] surface-added: {sd.AddedMax:G6} > limit {limit.AddedDistLimit:G6} ({sd})";

            string pv = ComparePartVolumes(expectedClean, actual, limit);
            if (pv != "")
                return $"[{limit.MethodName}] volume: {pv}";

            string w = CompareWindingProbes(expectedClean, actual, sampleCount, seed, limit.WindingMargin, true, extraProbePoints);
            if (w != "")
                return $"[{limit.MethodName}] winding: {w}";

            return "";
        }

        /// <summary>
        /// Checks solid-angle winding numbers at deterministic stratified probes covering EVERY expected
        /// component, EVERY actual component, and the combined bounding box.
        /// Requires exact integer winding agreement (|wAct - wExp| <= 1e-3), catching lost parts,
        /// filled hollows, inside-out parts (w=-1), and doubled shells (w=2 vs w=1).
        /// Never silently succeeds with 0 checked probes.
        /// </summary>
        public static string CompareWindingProbes(
            DMesh3 expectedClean,
            DMesh3 actual,
            int sampleCount,
            int seed,
            double marginAbs,
            bool checkExactMultiplicity = true,
            List<Vector3d> extraProbePoints = null)
        {
            var (loE, hiE, diagE) = Bounds(expectedClean);
            var (loA, hiA, diagA) = Bounds(actual);
            if (diagE <= 0) return "reference mesh has zero diagonal";
            if (diagA <= 0 || !IsFinite(diagA)) return $"actual mesh invalid diagonal {diagA:R}";

            Vector3d lo = new Vector3d(Math.Min(loE.x, loA.x), Math.Min(loE.y, loA.y), Math.Min(loE.z, loA.z));
            Vector3d hi = new Vector3d(Math.Max(hiE.x, hiA.x), Math.Max(hiE.y, hiA.y), Math.Max(hiE.z, hiA.z));
            double pad = 0.1 * Math.Max(diagE, diagA);
            lo -= new Vector3d(pad, pad, pad);
            hi += new Vector3d(pad, pad, pad);

            var probes = new List<Vector3d>();
            if (extraProbePoints != null)
                probes.AddRange(extraProbePoints);

            var compsExp = Components(expectedClean);
            var compsAct = Components(actual);
            var rng = new Random(seed);

            // Stratified probes inside every expected component AND every actual component
            // (ensures small parts, cavities, extra balls, and doubled parts are ALWAYS probed!)
            void AddComponentProbes(List<ComponentInfo> comps)
            {
                foreach (var c in comps) {
                    probes.Add(c.Center);
                    Vector3d cDiag = c.Max - c.Min;
                    int perComp = Math.Max(12, sampleCount / Math.Max(1, comps.Count * 2));
                    for (int i = 0; i < perComp; ++i) {
                        probes.Add(new Vector3d(
                            c.Min.x + rng.NextDouble() * cDiag.x,
                            c.Min.y + rng.NextDouble() * cDiag.y,
                            c.Min.z + rng.NextDouble() * cDiag.z));
                    }
                }
            }
            AddComponentProbes(compsExp);
            AddComponentProbes(compsAct);

            for (int i = 0; i < sampleCount; ++i) {
                probes.Add(new Vector3d(
                    lo.x + rng.NextDouble() * (hi.x - lo.x),
                    lo.y + rng.NextDouble() * (hi.y - lo.y),
                    lo.z + rng.NextDouble() * (hi.z - lo.z)));
            }

            var expTriSet = new ExactSortedTriSet(expectedClean);
            var actTriSet = new ExactSortedTriSet(actual);
            double marginSq = marginAbs * marginAbs;
            int hintE = 0, hintA = 0;

            int checkedPts = 0, badPts = 0;
            string firstBad = "";
            foreach (Vector3d p in probes) {
                double dExpSq = expTriSet.DistanceSq(p, ref hintE);
                if (dExpSq < marginSq)
                    continue;
                double wExp = Winding(expectedClean, p);
                if (!IsFinite(wExp) || Math.Abs(wExp - Math.Round(wExp)) > 1e-3)
                    continue;
                double wAct = Winding(actual, p);
                if (!IsFinite(wAct)) {
                    // Point is far from expected surface (>= margin) yet sits directly on an actual vertex!
                    checkedPts++;
                    badPts++;
                    if (firstBad == "")
                        firstBad = $"at ({p.x:G6},{p.y:G6},{p.z:G6}): p sits on actual vertex while >= margin from expected (wExp={wExp:F4})";
                    continue;
                }

                checkedPts++;
                double rExp = Math.Round(wExp);
                double rAct = Math.Round(wAct);
                bool integral = Math.Abs(wAct - rAct) < 1e-3;
                bool wantIn = rExp > 0.5;
                bool gotIn = rAct > 0.5;
                bool negWinding = wAct < -0.25;
                bool multMismatch = checkExactMultiplicity && Math.Abs(wAct - wExp) > 1e-3;

                if (wantIn != gotIn || !integral || negWinding || multMismatch) {
                    // Only allow margin forgiveness near actual surface if winding isn't negative or doubled (|wAct| > 1.25)
                    bool severe = negWinding || wAct > 1.25;
                    if (marginAbs > 0 && !severe && actTriSet.DistanceSq(p, ref hintA) < marginSq)
                        continue;
                    badPts++;
                    if (firstBad == "")
                        firstBad = $"at ({p.x:G6},{p.y:G6},{p.z:G6}): wAct={wAct:F4}, wExp={wExp:F4} (wantIn={wantIn})";
                }
            }
            if (checkedPts == 0)
                return $"winding check evaluated 0 usable probes (margin={marginAbs:G4}, diag={diagE:G4})";
            if (badPts > 0)
                return $"solid-angle mismatch: {badPts}/{checkedPts} probes wrong, first {firstBad}";
            return "";
        }

        /// <summary>
        /// Backwards-compatible wrapper used by existing T1ConfirmedFindingsTests (F03, F08),
        /// now backed by the upgraded per-part volume + exact-multiplicity winding checks
        /// with no silent 0-probe skip.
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
            var (_, _, diagE) = Bounds(expectedClean);
            if (diagE <= 0) return "reference mesh has zero diagonal";
            var lim = new MethodLimit {
                MethodName = "CompareSolid",
                LostDistLimit = Math.Max(1e-9 * diagE, surfaceMarginRel * diagE),
                AddedDistLimit = Math.Max(1e-9 * diagE, surfaceMarginRel * diagE),
                TotalVolumeRelTol = volumeRelTol,
                PartVolumeRelTol = volumeRelTol,
                PartVolumeAreaFactor = 0.0,
                WindingMargin = surfaceMarginRel * diagE,
                RequireExactComponentCount = checkComponentCount,
                CheckIntersections = false
            };

            if (checkComponentCount && expectedComponentCount > 0) {
                var compsAct = Components(actual);
                if (compsAct.Count != expectedComponentCount)
                    return $"component count mismatch: actual={compsAct.Count}, expected={expectedComponentCount}";
            }

            string pv = ComparePartVolumes(expectedClean, actual, lim);
            if (pv != "") return pv;

            return CompareWindingProbes(expectedClean, actual, sampleCount, seed, surfaceMarginRel * diagE, checkNoNegativeWinding, extraProbePoints);
        }

        // ============ Exact BigInteger 3D Geometry (independent of library ExactPredicates) ============

        static BigInteger ToBigInt(double x, int minExp)
        {
            if (x == 0.0) return BigInteger.Zero;
            if (!IsFinite(x))
                throw new InvalidOperationException($"ToBigInt: non-finite coordinate {x}");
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
                    if (!IsFinite(x))
                        throw new InvalidOperationException($"FindMinExp: non-finite coordinate {x}");
                    if (x == 0.0) continue;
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
                int u1 = -1, u2 = -1, s0 = -1, s1 = -1;
                for (int i = 0; i < 3; ++i) {
                    if (v1[i] != v2[0] && v1[i] != v2[1] && v1[i] != v2[2]) u1 = i;
                    else if (s0 < 0) s0 = i; else s1 = i;
                }
                for (int i = 0; i < 3; ++i)
                    if (v2[i] != v1[0] && v2[i] != v1[1] && v2[i] != v1[2]) u2 = i;
                int o1 = Orient2dProj(t1[s0], t1[s1], t1[u1], dropAxis);
                int o2 = Orient2dProj(t1[s0], t1[s1], t2[u2], dropAxis);
                return o1 * o2 > 0;
            }
            if (sharedCount == 1) {
                int s1 = -1, s2 = -1;
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        if (v1[i] == v2[j]) { s1 = i; s2 = j; }
                for (int i = 0; i < 3; ++i) {
                    if (i != s1 && PointInTri2d(t1[i], t2[0], t2[1], t2[2], dropAxis, false)) return true;
                    if (i != s2 && PointInTri2d(t2[i], t1[0], t1[1], t1[2], dropAxis, false)) return true;
                }
                BigPt a1 = t1[(s1 + 1) % 3], b1 = t1[(s1 + 2) % 3];
                BigPt a2 = t2[(s2 + 1) % 3], b2 = t2[(s2 + 2) % 3];
                for (int j = 0; j < 3; ++j) {
                    if (SegsIntersect2d(a1, b1, t2[j], t2[(j + 1) % 3], dropAxis, false)) return true;
                    if (SegsIntersect2d(a2, b2, t1[j], t1[(j + 1) % 3], dropAxis, false)) return true;
                }
                int o1a = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t2[(s2 + 1) % 3], dropAxis);
                int o1b = Orient2dProj(t1[s1], t1[(s1 + 2) % 3], t2[(s2 + 1) % 3], dropAxis);
                int refO = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t1[(s1 + 2) % 3], dropAxis);
                if (o1a * refO > 0 && o1b * (-refO) > 0) return true;
                int o2a = Orient2dProj(t1[s1], t1[(s1 + 1) % 3], t2[(s2 + 2) % 3], dropAxis);
                int o2b = Orient2dProj(t1[s1], t1[(s1 + 2) % 3], t2[(s2 + 2) % 3], dropAxis);
                if (o2a * refO > 0 && o2b * (-refO) > 0) return true;
                return false;
            }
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
            if (dp < 0 || dq > 0) { var tmp = p; p = q; q = tmp; }
            int s0 = Orient3dSign(p, q, a, b);
            int s1 = Orient3dSign(p, q, b, c);
            int s2 = Orient3dSign(p, q, c, a);
            return (s0 >= 0 && s1 >= 0 && s2 >= 0) || (s0 <= 0 && s1 <= 0 && s2 <= 0);
        }

        /// <summary>
        /// Exact independent triangle-triangle intersection test (0=none, 1=crossing, 2=coplanar overlap, 3=shared-edge fold).
        /// Fast-paths shared==2 (1 exact Orient3d instead of 3) and shared==1 (2 exact Orient3d instead of 3).
        /// </summary>
        static int ExactTriTriIntersect(BigPt[] t1, int[] v1, BigPt[] t2, int[] v2)
        {
            int shared = 0, s1 = -1, s2 = -1;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (v1[i] == v2[j]) { shared++; s1 = i; s2 = j; }
            if (shared == 3) return 2;

            if (shared == 2) {
                int u2 = -1;
                for (int j = 0; j < 3; ++j)
                    if (v2[j] != v1[0] && v2[j] != v1[1] && v2[j] != v1[2]) { u2 = j; break; }
                // Non-coplanar triangles sharing an edge cannot intersect elsewhere!
                if (Orient3dSign(t1[0], t1[1], t1[2], t2[u2]) != 0)
                    return 0;
                BigPt n1 = Cross(t1[1] - t1[0], t1[2] - t1[0]);
                return CoplanarTrisOverlap(t1, t2, v1, v2, 2, DominantAxis(n1)) ? 3 : 0;
            }

            if (shared == 1) {
                int j1 = (s2 + 1) % 3, j2 = (s2 + 2) % 3;
                int dj1 = Orient3dSign(t1[0], t1[1], t1[2], t2[j1]);
                int dj2 = Orient3dSign(t1[0], t1[1], t1[2], t2[j2]);
                if (dj1 == 0 && dj2 == 0) {
                    BigPt n1 = Cross(t1[1] - t1[0], t1[2] - t1[0]);
                    return CoplanarTrisOverlap(t1, t2, v1, v2, 1, DominantAxis(n1)) ? 2 : 0;
                }
                if ((dj1 > 0 && dj2 > 0) || (dj1 < 0 && dj2 < 0)) return 0;

                int i1 = (s1 + 1) % 3, i2 = (s1 + 2) % 3;
                int ei1 = Orient3dSign(t2[0], t2[1], t2[2], t1[i1]);
                int ei2 = Orient3dSign(t2[0], t2[1], t2[2], t1[i2]);
                if ((ei1 > 0 && ei2 > 0) || (ei1 < 0 && ei2 < 0)) return 0;

                if (SegmentHitsTriNonCoplanar(t2[j1], t2[j2], t1[0], t1[1], t1[2], dj1, dj2)) return 1;
                if (SegmentHitsTriNonCoplanar(t1[i1], t1[i2], t2[0], t2[1], t2[2], ei1, ei2)) return 1;
                int drop1 = DominantAxis(Cross(t1[1] - t1[0], t1[2] - t1[0]));
                int drop2 = DominantAxis(Cross(t2[1] - t2[0], t2[2] - t2[0]));
                if (dj1 == 0 && PointInTri2d(t2[j1], t1[0], t1[1], t1[2], drop1, false)) return 1;
                if (dj2 == 0 && PointInTri2d(t2[j2], t1[0], t1[1], t1[2], drop1, false)) return 1;
                if (ei1 == 0 && PointInTri2d(t1[i1], t2[0], t2[1], t2[2], drop2, false)) return 1;
                if (ei2 == 0 && PointInTri2d(t1[i2], t2[0], t2[1], t2[2], drop2, false)) return 1;
                return 0;
            }

            // Disjoint vertices
            int d0 = Orient3dSign(t1[0], t1[1], t1[2], t2[0]);
            int d1 = Orient3dSign(t1[0], t1[1], t1[2], t2[1]);
            int d2 = Orient3dSign(t1[0], t1[1], t1[2], t2[2]);
            if (d0 == 0 && d1 == 0 && d2 == 0) {
                BigPt n1 = Cross(t1[1] - t1[0], t1[2] - t1[0]);
                return CoplanarTrisOverlap(t1, t2, v1, v2, 0, DominantAxis(n1)) ? 2 : 0;
            }
            if ((d0 > 0 && d1 > 0 && d2 > 0) || (d0 < 0 && d1 < 0 && d2 < 0)) return 0;

            int e0 = Orient3dSign(t2[0], t2[1], t2[2], t1[0]);
            int e1 = Orient3dSign(t2[0], t2[1], t2[2], t1[1]);
            int e2 = Orient3dSign(t2[0], t2[1], t2[2], t1[2]);
            if ((e0 > 0 && e1 > 0 && e2 > 0) || (e0 < 0 && e1 < 0 && e2 < 0)) return 0;

            int[] da = { d0, d1, d2 };
            int[] ea = { e0, e1, e2 };
            int dropA = DominantAxis(Cross(t1[1] - t1[0], t1[2] - t1[0]));
            int dropB = DominantAxis(Cross(t2[1] - t2[0], t2[2] - t2[0]));
            for (int k = 0; k < 3; ++k) {
                int kn = (k + 1) % 3;
                if (da[k] == 0 && PointInTri2d(t2[k], t1[0], t1[1], t1[2], dropA, false)) return 1;
                if (ea[k] == 0 && PointInTri2d(t1[k], t2[0], t2[1], t2[2], dropB, false)) return 1;
                if (SegmentHitsTriNonCoplanar(t2[k], t2[kn], t1[0], t1[1], t1[2], da[k], da[kn])) return 1;
                if (SegmentHitsTriNonCoplanar(t1[k], t1[kn], t2[0], t2[1], t2[2], ea[k], ea[kn])) return 1;
            }
            return 0;
        }

        /// <summary>
        /// Completely independent exact intersection &amp; degeneracy scan over m (optionally restricting to pairs touching subsetTris).
        /// Uses best-axis sweep with closed AABB overlap prefilter (NEVER open Intersects!) + exact BigInteger Orient3d.
        /// NEVER skips silently: default maxTriangles=0 checks meshes of any size. If a positive maxTriangles cap is passed
        /// and exceeded, throws InvalidOperationException instead of returning 0 (comment 8068949601 Step 1c).
        /// </summary>
        public static ExactIntersectionReport CheckExactIntersections(DMesh3 m, HashSet<int> subsetTris = null, int maxTriangles = 0)
        {
            var rep = new ExactIntersectionReport();
            if (m == null || m.TriangleCount == 0) return rep;
            var (_, _, diag) = Bounds(m);
            double areaEps = 1e-12 * diag * diag;

            var tids = m.TriangleIndices().ToArray();
            if (maxTriangles > 0 && subsetTris == null && tids.Length > maxTriangles)
                throw new InvalidOperationException($"CheckExactIntersections: mesh has {tids.Length} triangles, exceeding explicit maxTriangles={maxTriangles} (never skip silently)");
            rep.TrianglesChecked = tids.Length;

            var usedVerts = new Dictionary<int, Vector3d>();
            var posCounts = new Dictionary<(double, double, double), int>();
            foreach (int t in tids) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int v = tv[k];
                    if (!usedVerts.ContainsKey(v)) {
                        Vector3d p = m.GetVertex(v);
                        if (!IsFinite(p))
                            throw new InvalidOperationException($"CheckExactIntersections: non-finite vertex {v}: ({p.x},{p.y},{p.z})");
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

            double gx0 = double.MaxValue, gx1 = double.MinValue;
            double gy0 = double.MaxValue, gy1 = double.MinValue;
            double gz0 = double.MaxValue, gz1 = double.MinValue;
            double sumSx = 0, sumSy = 0, sumSz = 0;

            for (int i = 0; i < n; ++i) {
                int tid = tids[i];
                Index3i tv = m.GetTriangle(tid);
                triVerts[i] = new[] { tv.a, tv.b, tv.c };
                BigPt a = bigPts[tv.a], b = bigPts[tv.b], c = bigPts[tv.c];
                triBig[i] = new[] { a, b, c };
                Vector3d va = usedVerts[tv.a], vb = usedVerts[tv.b], vc = usedVerts[tv.c];
                double lx = Math.Min(va.x, Math.Min(vb.x, vc.x)), hx = Math.Max(va.x, Math.Max(vb.x, vc.x));
                double ly = Math.Min(va.y, Math.Min(vb.y, vc.y)), hy = Math.Max(va.y, Math.Max(vb.y, vc.y));
                double lz = Math.Min(va.z, Math.Min(vb.z, vc.z)), hz = Math.Max(va.z, Math.Max(vb.z, vc.z));
                minX[i] = lx; maxX[i] = hx; minY[i] = ly; maxY[i] = hy; minZ[i] = lz; maxZ[i] = hz;
                if (lx < gx0) gx0 = lx; if (hx > gx1) gx1 = hx;
                if (ly < gy0) gy0 = ly; if (hy > gy1) gy1 = hy;
                if (lz < gz0) gz0 = lz; if (hz > gz1) gz1 = hz;
                sumSx += hx - lx; sumSy += hy - ly; sumSz += hz - lz;
                inSubset[i] = subsetTris == null || subsetTris.Contains(tid);

                if (IsCollinear(a, b, c)) {
                    isDeg[i] = true;
                    if (inSubset[i]) rep.ZeroAreaTriangles++;
                }
                double area = 0.5 * (vb - va).Cross(vc - va).Length;
                if (area < areaEps && inSubset[i])
                    rep.NearDegenerateTriangles++;
            }

            // Pick best sweep axis (smallest relative triangle span) and permute AABB arrays for cache locality
            double rx = gx1 > gx0 ? sumSx / (gx1 - gx0) : double.PositiveInfinity;
            double ry = gy1 > gy0 ? sumSy / (gy1 - gy0) : double.PositiveInfinity;
            double rz = gz1 > gz0 ? sumSz / (gz1 - gz0) : double.PositiveInfinity;
            int sweepAxis = (rx <= ry && rx <= rz) ? 0 : (ry <= rz ? 1 : 2);
            double[] primaryLo = sweepAxis == 0 ? minX : (sweepAxis == 1 ? minY : minZ);

            var order = new int[n];
            for (int i = 0; i < n; ++i) order[i] = i;
            Array.Sort(order, (i, j) => primaryLo[i].CompareTo(primaryLo[j]));

            var sMin0 = new double[n]; var sMax0 = new double[n];
            var sMin1 = new double[n]; var sMax1 = new double[n];
            var sMin2 = new double[n]; var sMax2 = new double[n];
            var sDeg = new bool[n];
            var sSub = new bool[n];
            for (int k = 0; k < n; ++k) {
                int idx = order[k];
                sDeg[k] = isDeg[idx];
                sSub[k] = inSubset[idx];
                if (sweepAxis == 0) {
                    sMin0[k] = minX[idx]; sMax0[k] = maxX[idx];
                    sMin1[k] = minY[idx]; sMax1[k] = maxY[idx];
                    sMin2[k] = minZ[idx]; sMax2[k] = maxZ[idx];
                } else if (sweepAxis == 1) {
                    sMin0[k] = minY[idx]; sMax0[k] = maxY[idx];
                    sMin1[k] = minZ[idx]; sMax1[k] = maxZ[idx];
                    sMin2[k] = minX[idx]; sMax2[k] = maxX[idx];
                } else {
                    sMin0[k] = minZ[idx]; sMax0[k] = maxZ[idx];
                    sMin1[k] = minX[idx]; sMax1[k] = maxX[idx];
                    sMin2[k] = minY[idx]; sMax2[k] = maxY[idx];
                }
            }

            // Sweep along best axis with closed AABB comparisons (<= and >=)
            for (int ii = 0; ii < n; ++ii) {
                if (sDeg[ii]) continue;
                double max0i = sMax0[ii], min1i = sMin1[ii], max1i = sMax1[ii], min2i = sMin2[ii], max2i = sMax2[ii];
                bool subi = sSub[ii];
                int i = order[ii];
                for (int jj = ii + 1; jj < n; ++jj) {
                    if (sMin0[jj] > max0i) break;
                    if (sDeg[jj]) continue;
                    if (!subi && !sSub[jj]) continue;
                    if (sMin1[jj] > max1i || sMax1[jj] < min1i || sMin2[jj] > max2i || sMax2[jj] < min2i)
                        continue;

                    int j = order[jj];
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

        public static void MaxFoldAngles(DMesh3 m, HashSet<int> subsetTris, out double maxSeamDeg, out double maxInteriorDeg)
        {
            MaxFoldAngles(m, subsetTris, out maxSeamDeg, out maxInteriorDeg, out _);
        }

        /// <summary>
        /// Computes maximum dihedral fold angle (0..180 deg) across seam and interior edges of subsetTris,
        /// reporting any edges skipped due to degenerate zero-normal triangles (never silent).
        /// </summary>
        public static void MaxFoldAngles(DMesh3 m, HashSet<int> subsetTris, out double maxSeamDeg, out double maxInteriorDeg, out int degenerateEdges)
        {
            maxSeamDeg = 0;
            maxInteriorDeg = 0;
            degenerateEdges = 0;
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
                if (n0.LengthSquared < 0.5 || n1.LengthSquared < 0.5) {
                    degenerateEdges++;
                    continue;
                }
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
