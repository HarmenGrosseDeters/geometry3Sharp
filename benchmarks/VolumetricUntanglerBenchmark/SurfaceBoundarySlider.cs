// Surface-constrained boundary sliding + coupled 3D Garanzha barrier untangling for octree-dual hex meshes.
// Benchmark-only prototype (stacked on #3164; zero library changes).
// Calls gs.VolumetricMeshUntangler, gs.HexMeshQuality, and gs.MeshHausdorffDistance directly.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;
using HexMeshSpike;

namespace VolumetricUntanglerBenchmark
{
    internal sealed class SlidingOptions
    {
        public double MinSjTarget = 0.10;
        public int OuterIterations = 7;
        public double CreaseAngleDeg = 30.0;
        public bool EnableParallel = true;
        public bool TracePhases = false;
        public bool UseReusableUntangler = true;
        public Func<bool> CancelF;
    }

    internal sealed class SlidingResult
    {
        public bool Cancelled;
        public bool OracleOk;
        public string OracleReason;
        public Vector3d[] Vertices;
        public int InitialInvalidElements;
        public int FinalInvalidElements;
        public int OuterIterationsUsed;
        public int UntanglerStagesUsed;
        public int UntanglerSweepsUsed;
        public double MinScaledJacobian = -1.0;
        public double AvgScaledJacobian = -1.0;
        public int FoldedBoundaryQuads;
        public int EdgeFoldedQuads;
        public int CadFlipQuads;
        public int ReflexQuads;
        public int CollapsedQuads;
        public double HausdorffDist;
        public double HausdorffPctDiag = -1.0;
        public int CreaseVerticesSnapped;
        public int CornerVerticesSnapped;
        public double ElapsedSeconds;

        // Per-phase profiling (ms) and counters.
        public double PrepNormTopoMs;
        public double Phase0UntangleMs;
        public double Phase1aInteriorMs;
        public double Phase1bTargetsCacheMs;
        public double Phase1cProjMs;
        public double Phase1dRescueMs;
        public double Phase1eGnSlideMs;
        public double Phase2PolishMs;
        public double Phase3TightenMs;
        public double HausdorffMs;
        public double FinalOracleFoldsMs;
        public double SlideRebuildMs;
        public double SlideProjectionMs;
        public double SlideUntangleMs;
        public int UntanglerCalls;
        public long ProjectPointCalls;
        public Vector3d WorstHdPoint;
        public Vector3d WorstHdClosest;
        public bool WorstHdOnB;
    }

    internal static class SurfaceBoundarySlider
    {
        struct Int3Key : IEquatable<Int3Key>
        {
            public readonly int X, Y, Z;
            public Int3Key(int x, int y, int z) { X = x; Y = y; Z = z; }
            public bool Equals(Int3Key o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object o) => o is Int3Key k && Equals(k);
            public override int GetHashCode()
            {
                unchecked { return ((X * 73856093) ^ (Y * 19349663) ^ (Z * 83492791)); }
            }
        }

        struct EdgeKey : IEquatable<EdgeKey>
        {
            public readonly int A, B;
            public EdgeKey(int a, int b) { if (a < b) { A = a; B = b; } else { A = b; B = a; } }
            public bool Equals(EdgeKey o) => A == o.A && B == o.B;
            public override bool Equals(object o) => o is EdgeKey e && Equals(e);
            public override int GetHashCode() { unchecked { return (A * 73856093) ^ B; } }
        }

        sealed class FeatureIndex
        {
            public readonly List<(Vector3d a, Vector3d b)> Segments = new List<(Vector3d a, Vector3d b)>();
            public readonly List<Vector3d> Corners = new List<Vector3d>();
            readonly double _cellSize;
            readonly Dictionary<Int3Key, List<int>> _grid = new Dictionary<Int3Key, List<int>>();

            public FeatureIndex(DMesh3 mesh, double creaseAngleDeg, double diag)
            {
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDeg };
                topo.Compute();

                var vtxNbrs = new Dictionary<int, List<int>>();
                foreach (int eid in topo.CreaseEdges.OrderBy(e => e)) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    Segments.Add((mesh.GetVertex(ev.a), mesh.GetVertex(ev.b)));
                    if (!vtxNbrs.TryGetValue(ev.a, out var la)) vtxNbrs[ev.a] = la = new List<int>(2);
                    la.Add(ev.b);
                    if (!vtxNbrs.TryGetValue(ev.b, out var lb)) vtxNbrs[ev.b] = lb = new List<int>(2);
                    lb.Add(ev.a);
                }

                // Feature corners: >= 3 incident crease edges, or 2 edges turning sharper than 35 deg.
                double cosCorner = Math.Cos(145.0 * Math.PI / 180.0);
                foreach (var kv in vtxNbrs.OrderBy(x => x.Key)) {
                    if (kv.Value.Count != 2) {
                        Corners.Add(mesh.GetVertex(kv.Key));
                        continue;
                    }
                    Vector3d p = mesh.GetVertex(kv.Key);
                    Vector3d d0 = NormalizeSafe(mesh.GetVertex(kv.Value[0]) - p);
                    Vector3d d1 = NormalizeSafe(mesh.GetVertex(kv.Value[1]) - p);
                    if (d0.LengthSquared > 0 && d1.LengthSquared > 0 && d0.Dot(d1) > cosCorner)
                        Corners.Add(p);
                }

                _cellSize = Math.Max(diag * 0.035, 1e-12);
                for (int si = 0; si < Segments.Count; si++) {
                    var (a, b) = Segments[si];
                    int x0 = Cell(Math.Min(a.x, b.x)), x1 = Cell(Math.Max(a.x, b.x));
                    int y0 = Cell(Math.Min(a.y, b.y)), y1 = Cell(Math.Max(a.y, b.y));
                    int z0 = Cell(Math.Min(a.z, b.z)), z1 = Cell(Math.Max(a.z, b.z));
                    for (int x = x0; x <= x1; x++)
                    for (int y = y0; y <= y1; y++)
                    for (int z = z0; z <= z1; z++) {
                        var key = new Int3Key(x, y, z);
                        if (!_grid.TryGetValue(key, out var list)) _grid[key] = list = new List<int>();
                        list.Add(si);
                    }
                }
            }

            int Cell(double c) => (int)Math.Floor(c / _cellSize);

            public bool FindNearestCreasePoint(in Vector3d p, double maxDist, out Vector3d nearest, out double dist)
            {
                nearest = p;
                dist = double.MaxValue;
                if (Segments.Count == 0 || maxDist <= 0.0) return false;
                int r = (int)Math.Ceiling(maxDist / _cellSize);
                if (r > 3) r = 3;
                int cx = Cell(p.x), cy = Cell(p.y), cz = Cell(p.z);
                double bestSq = maxDist * maxDist;
                int bestSi = int.MaxValue;
                bool found = false;
                var seen = new HashSet<int>();
                for (int x = cx - r; x <= cx + r; x++)
                for (int y = cy - r; y <= cy + r; y++)
                for (int z = cz - r; z <= cz + r; z++) {
                    if (!_grid.TryGetValue(new Int3Key(x, y, z), out var list)) continue;
                    for (int li = 0; li < list.Count; li++) {
                        int si = list[li];
                        if (!seen.Add(si)) continue;
                        var (a, b) = Segments[si];
                        Vector3d q = ClosestPointOnSegment(p, a, b);
                        double dsq = (q - p).LengthSquared;
                        if (dsq < bestSq || (dsq == bestSq && si < bestSi)) {
                            bestSq = dsq;
                            bestSi = si;
                            nearest = q;
                            found = true;
                        }
                    }
                }
                if (found) dist = Math.Sqrt(bestSq);
                return found;
            }

            static Vector3d ClosestPointOnSegment(in Vector3d p, in Vector3d a, in Vector3d b)
            {
                Vector3d ab = b - a;
                double denom = ab.LengthSquared;
                if (denom <= 0.0) return a;
                double t = (p - a).Dot(ab) / denom;
                if (t < 0.0) t = 0.0;
                else if (t > 1.0) t = 1.0;
                return a + t * ab;
            }
        }

        static Vector3d NormalizeSafe(in Vector3d v)
        {
            double l = v.Length;
            return l > 0.0 && double.IsFinite(l) ? v / l : Vector3d.Zero;
        }

        static int PowerScaleExp(double extent)
        {
            if (!(extent > 0.0) || !double.IsFinite(extent)) return 0;
            return Math.ILogB(extent);
        }

        static Vector3d ScaleVec(in Vector3d v, int exp)
        {
            if (exp == 0) return v;
            return new Vector3d(Math.ScaleB(v.x, exp), Math.ScaleB(v.y, exp), Math.ScaleB(v.z, exp));
        }

        static double MaxAbsComp(in Vector3d v) => Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));

        static DMesh3 NormalizeSurface(DMesh3 src, in Vector3d origin, int scaleExp, out double diagNorm)
        {
            var dst = new DMesh3();
            var map = new int[src.MaxVertexID];
            Array.Fill(map, DMesh3.InvalidID);
            AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
            foreach (int vid in src.VertexIndices()) {
                Vector3d w = ScaleVec(src.GetVertex(vid) - origin, -scaleExp);
                map[vid] = dst.AppendVertex(w);
                bb.Contain(w);
            }
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            diagNorm = bb.DiagonalLength;
            if (!(diagNorm > 0.0) || !double.IsFinite(diagNorm)) diagNorm = 1.0;
            return dst;
        }

        static bool IsHexAllValid(IReadOnlyList<Vector3d> vs, int[] h, out double sj)
        {
            bool valid = HexMeshQuality.IsHexValid(
                vs[h[0]], vs[h[1]], vs[h[2]], vs[h[3]],
                vs[h[4]], vs[h[5]], vs[h[6]], vs[h[7]], out sj);
            return valid && sj > 0.0;
        }

        static int CountInvalidHexes(IReadOnlyList<Vector3d> vs, List<int[]> hexes, bool[] invalidMask = null)
        {
            if (invalidMask != null) Array.Clear(invalidMask, 0, invalidMask.Length);
            int bad = 0;
            for (int hid = 0; hid < hexes.Count; hid++) {
                if (!IsHexAllValid(vs, hexes[hid], out _)) {
                    bad++;
                    if (invalidMask != null) invalidMask[hid] = true;
                }
            }
            return bad;
        }

        public static SlidingResult SlideAndUntangle(
            IReadOnlyList<Vector3d> rawVerts,
            List<int[]> hexes,
            DMesh3 targetSurfaceWorld,
            double diagWorld,
            SlidingOptions options = null)
        {
            options ??= new SlidingOptions();
            var sw = Stopwatch.StartNew();
            var result = new SlidingResult();
            int nv = rawVerts.Count;
            int nh = hexes.Count;
            if (nv == 0 || nh == 0) {
                result.OracleReason = "empty mesh";
                return result;
            }

            // Normalize everything into an exact power-of-two working frame for exact 2^k scale bit-identity.
            AxisAlignedBox3d bb = AxisAlignedBox3d.Empty;
            for (int i = 0; i < nv; i++) bb.Contain(rawVerts[i]);
            foreach (int vid in targetSurfaceWorld.VertexIndices()) bb.Contain(targetSurfaceWorld.GetVertex(vid));
            Vector3d origin = bb.Center;
            double extent = Math.Max(MaxAbsComp(bb.Extents), 1e-30);
            int scaleExp = PowerScaleExp(extent);

            var verts = new Vector3d[nv];
            var rawNorm = new Vector3d[nv];
            for (int i = 0; i < nv; i++) {
                Vector3d w = ScaleVec(rawVerts[i] - origin, -scaleExp);
                verts[i] = w;
                rawNorm[i] = w;
            }
            DMesh3 surf = NormalizeSurface(targetSurfaceWorld, origin, scaleExp, out double diag);
            var tree = new DMeshAABBTree3(surf);
            tree.Build();

            // Topology & boundary quad adjacency in working space (identical indices).
            var topo = RunnerSingleMesh.AnalyzeHexTopology(verts, hexes);
            bool[] isBnd = topo.IsBoundaryVtx;
            var bQuads = topo.BoundaryQuads;
            var vtxBQuads = topo.VtxBoundaryQuads;
            int nq = bQuads.Count;

            var bndVids = new List<int>();
            var freeVids = topo.FreeVertices;
            for (int i = 0; i < nv; i++) if (isBnd[i]) bndVids.Add(i);

            // Boundary-quad edge adjacency (for >165 deg edge-fold detection and coloring).
            var edgeToQuads = new Dictionary<EdgeKey, List<int>>(nq * 2);
            for (int qi = 0; qi < nq; qi++) {
                int[] q = bQuads[qi].q;
                for (int k = 0; k < 4; k++) {
                    var ek = new EdgeKey(q[k], q[(k + 1) & 3]);
                    if (!edgeToQuads.TryGetValue(ek, out var list)) edgeToQuads[ek] = list = new List<int>(2);
                    list.Add(qi);
                }
            }
            var quadAdj = new int[nq][];
            for (int qi = 0; qi < nq; qi++) {
                var adj = new List<int>(4);
                int[] q = bQuads[qi].q;
                for (int k = 0; k < 4; k++) {
                    var ek = new EdgeKey(q[k], q[(k + 1) & 3]);
                    if (!edgeToQuads.TryGetValue(ek, out var list)) continue;
                    for (int li = 0; li < list.Count; li++) {
                        int oq = list[li];
                        if (oq != qi && !adj.Contains(oq)) adj.Add(oq);
                    }
                }
                quadAdj[qi] = adj.ToArray();
            }

            // Vertex -> incident hexes CSR.
            var vtxHexes = new List<int>[nv];
            for (int i = 0; i < nv; i++) vtxHexes[i] = new List<int>(8);
            for (int hid = 0; hid < nh; hid++) {
                int[] h = hexes[hid];
                for (int k = 0; k < 8; k++) vtxHexes[h[k]].Add(hid);
            }

            // Boundary quad neighbor vertices (for tangential surface smoothing).
            var bndNbrs = new List<int>[nv];
            for (int i = 0; i < bndVids.Count; i++) {
                int v = bndVids[i];
                var ns = new SortedSet<int>();
                var vqs = vtxBQuads[v];
                if (vqs != null) {
                    for (int j = 0; j < vqs.Count; j++) {
                        int[] q = bQuads[vqs[j]].q;
                        for (int k = 0; k < 4; k++) {
                            if (q[k] != v) continue;
                            ns.Add(q[(k + 1) & 3]);
                            ns.Add(q[(k + 3) & 3]);
                        }
                    }
                }
                bndNbrs[v] = ns.ToList();
            }

            // Deterministic greedy coloring over boundary vertices:
            // two boundary vertices sharing a hex OR sharing a boundary quad (or edge-adjacent quad) get different colors.
            var bndAdj = new List<int>[nv];
            for (int i = 0; i < bndVids.Count; i++) bndAdj[bndVids[i]] = new List<int>(16);
            void LinkBnd(int a, int b)
            {
                if (a == b || !isBnd[a] || !isBnd[b]) return;
                if (!bndAdj[a].Contains(b)) bndAdj[a].Add(b);
                if (!bndAdj[b].Contains(a)) bndAdj[b].Add(a);
            }
            for (int hid = 0; hid < nh; hid++) {
                int[] h = hexes[hid];
                for (int i = 0; i < 8; i++) {
                    if (!isBnd[h[i]]) continue;
                    for (int j = i + 1; j < 8; j++)
                        if (isBnd[h[j]]) LinkBnd(h[i], h[j]);
                }
            }
            for (int qi = 0; qi < nq; qi++) {
                int[] q = bQuads[qi].q;
                int[] adj = quadAdj[qi];
                for (int ai = 0; ai < adj.Length; ai++) {
                    int[] q2 = bQuads[adj[ai]].q;
                    for (int i = 0; i < 4; i++)
                        for (int j = 0; j < 4; j++)
                            LinkBnd(q[i], q2[j]);
                }
            }
            var bndColorOf = new int[nv];
            Array.Fill(bndColorOf, -1);
            int numColors = 0;
            for (int i = 0; i < bndVids.Count; i++) {
                int v = bndVids[i];
                var adj = bndAdj[v];
                var forbidden = new HashSet<int>();
                for (int j = 0; j < adj.Count; j++) {
                    int c = bndColorOf[adj[j]];
                    if (c >= 0) forbidden.Add(c);
                }
                int col = 0;
                while (forbidden.Contains(col)) col++;
                bndColorOf[v] = col;
                if (col + 1 > numColors) numColors = col + 1;
            }
            var bndColors = new List<int>[numColors];
            for (int c = 0; c < numColors; c++) bndColors[c] = new List<int>();
            for (int i = 0; i < bndVids.Count; i++) {
                int v = bndVids[i];
                bndColors[bndColorOf[v]].Add(v);
            }

            // Local edge lengths (scale-normalized).
            var localEdge = new double[nv];
            double edgeFallback = diag * 0.05;
            for (int i = 0; i < nv; i++)
                localEdge[i] = topo.MinEdge[i] < double.MaxValue && topo.MinEdge[i] > 0 ? topo.MinEdge[i] : edgeFallback;

            // Surface query helpers.
            long projectPointCalls = 0;
            Vector3d ProjectPoint(in Vector3d p, out Vector3d triNormal, out double dist)
            {
                System.Threading.Interlocked.Increment(ref projectPointCalls);
                int tid = tree.FindNearestTriangle(p, out double dSq);
                if (tid == DMesh3.InvalidID) {
                    triNormal = Vector3d.Zero;
                    dist = 0.0;
                    return p;
                }
                Vector3d v0 = default, v1 = default, v2 = default;
                surf.GetTriVertices(tid, ref v0, ref v1, ref v2);
                Vector3d cp = new DistPoint3Triangle3(p, new Triangle3d(v0, v1, v2)).Compute().TriangleClosest;
                triNormal = NormalizeSafe((v1 - v0).Cross(v2 - v0));
                dist = (cp - p).Length;
                return cp;
            }

            double minAreaThresh = 1e-12 * diag * diag;

            // Cached per-vertex CAD normal and per-boundary-quad geometry/fold state.
            // Race-free inside RunColorLoop because bndAdj colors across hexes, boundary quads, and edge-adjacent quads.
            var vtxCadNormal = new Vector3d[nv];
            var qNorm = new Vector3d[nq];
            var qCad = new Vector3d[nq];
            var qOk = new bool[nq];
            var qSelfFold = new bool[nq];

            bool EvalQuadSelf(int qi, IReadOnlyList<Vector3d> vs, int overrideVid, in Vector3d overridePos,
                              in Vector3d overrideCadNorm, bool useVtxCadCache,
                              out Vector3d outNormal, out Vector3d outCadNormal, out bool outAreaOk,
                              out bool outCadFlip, out bool outReflex, out bool outCollapsed)
            {
                int[] q = bQuads[qi].q;
                Vector3d p0 = q[0] == overrideVid ? overridePos : vs[q[0]];
                Vector3d p1 = q[1] == overrideVid ? overridePos : vs[q[1]];
                Vector3d p2 = q[2] == overrideVid ? overridePos : vs[q[2]];
                Vector3d p3 = q[3] == overrideVid ? overridePos : vs[q[3]];
                Vector3d aq = (p2 - p0).Cross(p3 - p1) * 0.5;
                double area = aq.Length;
                outAreaOk = area > minAreaThresh;
                outCollapsed = !outAreaOk;
                outNormal = outAreaOk ? aq / area : Vector3d.Zero;

                Vector3d cen = 0.25 * (p0 + p1 + p2 + p3);
                ProjectPoint(cen, out outCadNormal, out _);

                outCadFlip = false;
                if (outCadNormal.LengthSquared > 0) {
                    Vector3d nVtx = Vector3d.Zero;
                    for (int k = 0; k < 4; k++) {
                        int u = q[k];
                        if (u == overrideVid) {
                            nVtx += overrideCadNorm;
                        } else if (useVtxCadCache) {
                            nVtx += vtxCadNormal[u];
                        } else {
                            ProjectPoint(vs[u], out Vector3d vn, out _);
                            nVtx += vn;
                        }
                    }
                    bool flipCad = aq.Dot(outCadNormal) <= 0;
                    bool flipVtx = (nVtx.LengthSquared == 0) || (aq.Dot(nVtx) <= 0);
                    outCadFlip = flipCad && flipVtx;
                }

                outReflex = false;
                if (outAreaOk) {
                    Vector3d[] pts = { p0, p1, p2, p3 };
                    for (int k = 0; k < 4; k++) {
                        Vector3d ck = (pts[(k + 1) & 3] - pts[k]).Cross(pts[(k + 3) & 3] - pts[k]);
                        if (ck.Dot(outNormal) <= 0) { outReflex = true; break; }
                    }
                }
                return outCollapsed || outCadFlip || outReflex;
            }

            void RefreshQuadCacheForVertex(int vid)
            {
                var vqs = vtxBQuads[vid];
                if (vqs == null) return;
                for (int i = 0; i < vqs.Count; i++) {
                    int qi = vqs[i];
                    qSelfFold[qi] = EvalQuadSelf(qi, verts, -1, Vector3d.Zero, Vector3d.Zero, true,
                        out qNorm[qi], out qCad[qi], out qOk[qi], out _, out _, out _);
                }
            }

            void RebuildQuadCache()
            {
                if (options.EnableParallel && bndVids.Count >= 64) {
                    System.Threading.Tasks.Parallel.For(0, bndVids.Count, bi => {
                        int v = bndVids[bi];
                        ProjectPoint(verts[v], out Vector3d tn, out _);
                        vtxCadNormal[v] = tn;
                    });
                } else {
                    for (int bi = 0; bi < bndVids.Count; bi++) {
                        int v = bndVids[bi];
                        ProjectPoint(verts[v], out Vector3d tn, out _);
                        vtxCadNormal[v] = tn;
                    }
                }
                if (options.EnableParallel && nq >= 64) {
                    System.Threading.Tasks.Parallel.For(0, nq, qi => {
                        qSelfFold[qi] = EvalQuadSelf(qi, verts, -1, Vector3d.Zero, Vector3d.Zero, true,
                            out qNorm[qi], out qCad[qi], out qOk[qi], out _, out _, out _);
                    });
                } else {
                    for (int qi = 0; qi < nq; qi++) {
                        qSelfFold[qi] = EvalQuadSelf(qi, verts, -1, Vector3d.Zero, Vector3d.Zero, true,
                            out qNorm[qi], out qCad[qi], out qOk[qi], out _, out _, out _);
                    }
                }
            }

            // Fast, exact, race-free local fold count around vid at candidate position cand.
            // Evaluates only the ~4 directly incident boundary quads against cached neighbors.
            int CountLocalFoldedQuads(int vid, in Vector3d cand, in Vector3d candCadNorm)
            {
                var vqs = vtxBQuads[vid];
                if (vqs == null || vqs.Count == 0) return 0;
                int m = vqs.Count;
                Span<bool> incSelf = m <= 16 ? stackalloc bool[m] : new bool[m];
                Span<bool> incOk = m <= 16 ? stackalloc bool[m] : new bool[m];
                var incNorm = m <= 16 ? new Vector3d[m] : new Vector3d[m];
                var incCad = m <= 16 ? new Vector3d[m] : new Vector3d[m];
                for (int i = 0; i < m; i++) {
                    int qi = vqs[i];
                    incSelf[i] = EvalQuadSelf(qi, verts, vid, cand, candCadNorm, true,
                        out incNorm[i], out incCad[i], out incOk[i], out _, out _, out _);
                }

                int cnt = 0;
                for (int i = 0; i < m; i++) {
                    int qi = vqs[i];
                    bool folded = incSelf[i];
                    if (!folded && incOk[i] && incCad[i].LengthSquared > 0) {
                        int[] adj = quadAdj[qi];
                        for (int j = 0; j < adj.Length; j++) {
                            int oi = adj[j];
                            int localOther = -1;
                            for (int k = 0; k < m; k++) if (vqs[k] == oi) { localOther = k; break; }
                            bool oOk;
                            Vector3d oNorm, oCad;
                            if (localOther >= 0) {
                                oOk = incOk[localOther];
                                oNorm = incNorm[localOther];
                                oCad = incCad[localOther];
                            } else {
                                oOk = qOk[oi];
                                oNorm = qNorm[oi];
                                oCad = qCad[oi];
                            }
                            if (oOk && oCad.LengthSquared > 0 &&
                                incCad[i].Dot(oCad) > 0.5 && incNorm[i].Dot(oNorm) < -0.966) {
                                folded = true;
                                break;
                            }
                        }
                    }
                    if (folded) cnt++;
                }
                return cnt;
            }

            void CountAllFoldedQuads(IReadOnlyList<Vector3d> vs, out int totFold, out int totEdge, out int totCad,
                                     out int totRef, out int totCol, bool[] foldedMask = null)
            {
                if (foldedMask != null) Array.Clear(foldedMask, 0, nq);
                var qFold = new bool[nq];
                var qEdge = new bool[nq];
                var localNorm = new Vector3d[nq];
                var localCad = new Vector3d[nq];
                var localOk = new bool[nq];
                totFold = totEdge = totCad = totRef = totCol = 0;
                for (int qi = 0; qi < nq; qi++) {
                    if (EvalQuadSelf(qi, vs, -1, Vector3d.Zero, Vector3d.Zero, false,
                        out localNorm[qi], out localCad[qi], out localOk[qi],
                        out bool cf, out bool rf, out bool co))
                        qFold[qi] = true;
                    if (cf) totCad++;
                    if (rf) totRef++;
                    if (co) totCol++;
                }
                for (int qi = 0; qi < nq; qi++) {
                    if (!localOk[qi] || localCad[qi].LengthSquared == 0) continue;
                    int[] adj = quadAdj[qi];
                    for (int j = 0; j < adj.Length; j++) {
                        int oi = adj[j];
                        if (oi <= qi || !localOk[oi] || localCad[oi].LengthSquared == 0) continue;
                        if (localCad[qi].Dot(localCad[oi]) > 0.5 && localNorm[qi].Dot(localNorm[oi]) < -0.966) {
                            qEdge[qi] = true;
                            qEdge[oi] = true;
                            qFold[qi] = true;
                            qFold[oi] = true;
                        }
                    }
                }
                for (int qi = 0; qi < nq; qi++) {
                    if (qEdge[qi]) totEdge++;
                    if (qFold[qi]) {
                        totFold++;
                        if (foldedMask != null) foldedMask[qi] = true;
                    }
                }
            }

            bool AllIncidentValid(int vid, in Vector3d cand, out double minSJ)
            {
                minSJ = double.MaxValue;
                var hlist = vtxHexes[vid];
                for (int i = 0; i < hlist.Count; i++) {
                    int[] h = hexes[hlist[i]];
                    Vector3d p0 = h[0] == vid ? cand : verts[h[0]];
                    Vector3d p1 = h[1] == vid ? cand : verts[h[1]];
                    Vector3d p2 = h[2] == vid ? cand : verts[h[2]];
                    Vector3d p3 = h[3] == vid ? cand : verts[h[3]];
                    Vector3d p4 = h[4] == vid ? cand : verts[h[4]];
                    Vector3d p5 = h[5] == vid ? cand : verts[h[5]];
                    Vector3d p6 = h[6] == vid ? cand : verts[h[6]];
                    Vector3d p7 = h[7] == vid ? cand : verts[h[7]];
                    if (!HexMeshQuality.IsHexValid(p0, p1, p2, p3, p4, p5, p6, p7, out double sj) || sj <= 0.0) {
                        minSJ = -1.0;
                        return false;
                    }
                    if (sj < minSJ) minSJ = sj;
                }
                if (minSJ == double.MaxValue) minSJ = 0.0;
                return true;
            }

            // Feature index & skin-based sharp ridge/corner detection (matching GaranzhaUntangler3D.cs).
            var featIdx = new FeatureIndex(surf, options.CreaseAngleDeg, diag);
            var isHexCreaseVtx = new bool[nv];
            var isHexCornerVtx = new bool[nv];
            if (featIdx.Segments.Count > 0) {
                double cosThresh = Math.Cos(options.CreaseAngleDeg * Math.PI / 180.0);
                for (int bi = 0; bi < bndVids.Count; bi++) {
                    int vid = bndVids[bi];
                    var vqs = vtxBQuads[vid];
                    if (vqs == null || vqs.Count < 2) continue;
                    bool sharp = false;
                    var norms = new Vector3d[vqs.Count];
                    for (int i = 0; i < vqs.Count; i++) {
                        int[] q = bQuads[vqs[i]].q;
                        Vector3d n = (rawNorm[q[1]] - rawNorm[q[0]]).Cross(rawNorm[q[2]] - rawNorm[q[0]]);
                        double nl = n.Length;
                        norms[i] = nl > 0 ? n / nl : Vector3d.AxisZ;
                    }
                    for (int i = 0; i < norms.Length && !sharp; i++)
                        for (int j = i + 1; j < norms.Length; j++)
                            if (norms[i].Dot(norms[j]) < cosThresh) { sharp = true; break; }
                    isHexCreaseVtx[vid] = sharp;

                    if (vqs.Count == 3) {
                        isHexCornerVtx[vid] = true;
                    } else if (norms.Length >= 3) {
                        bool isCorner = false;
                        for (int i = 0; i < norms.Length && !isCorner; i++)
                            for (int j = i + 1; j < norms.Length && !isCorner; j++) {
                                if (norms[i].Dot(norms[j]) >= cosThresh) continue;
                                for (int k = j + 1; k < norms.Length; k++) {
                                    if (norms[i].Dot(norms[k]) < cosThresh && norms[j].Dot(norms[k]) < cosThresh) {
                                        isCorner = true;
                                        break;
                                    }
                                }
                            }
                        isHexCornerVtx[vid] = isCorner;
                    }
                }
            }

            var cornerPin = new int[nv];
            Array.Fill(cornerPin, -1);
            var bSmoothTarget = new Vector3d[nv];
            var bTarget = new Vector3d[nv];
            var bTriNormal = new Vector3d[nv];
            var bIsCreaseTarget = new bool[nv];

            void RebuildCornerPins()
            {
                Array.Fill(cornerPin, -1);
                if (featIdx.Corners.Count == 0 || featIdx.Corners.Count > 2000 || bndVids.Count == 0) return;
                var usedV = new HashSet<int>();
                for (int ci = 0; ci < featIdx.Corners.Count; ci++) {
                    Vector3d cPos = featIdx.Corners[ci];
                    int bestV = -1;
                    double bestD = double.MaxValue;
                    for (int bi = 0; bi < bndVids.Count; bi++) {
                        int v = bndVids[bi];
                        if (!isHexCornerVtx[v] || usedV.Contains(v)) continue;
                        double d = (verts[v] - cPos).Length;
                        double snapLim = Math.Max(localEdge[v] * 1.15, diag * 0.015);
                        if (d <= snapLim && (d < bestD || (d == bestD && v < bestV))) {
                            bestD = d;
                            bestV = v;
                        }
                    }
                    if (bestV >= 0) {
                        cornerPin[bestV] = ci;
                        usedV.Add(bestV);
                    }
                }
            }
            RebuildCornerPins();

            void RefreshTargets(bool snapCreases)
            {
                var creaseFlags = new int[bndVids.Count];
                var cornerFlags = new int[bndVids.Count];
                void ComputeOne(int bi)
                {
                    int v = bndVids[bi];
                    Vector3d sp = ProjectPoint(verts[v], out Vector3d tn, out _);
                    bSmoothTarget[v] = sp;
                    bTriNormal[v] = tn;
                    vtxCadNormal[v] = tn;
                    bTarget[v] = sp;
                    bIsCreaseTarget[v] = false;
                    if (!snapCreases) return;
                    if (cornerPin[v] >= 0) {
                        bTarget[v] = featIdx.Corners[cornerPin[v]];
                        cornerFlags[bi] = 1;
                        return;
                    }
                    if (featIdx.Segments.Count > 0 && isHexCreaseVtx[v]) {
                        double cTol = localEdge[v] * 0.65;
                        if (featIdx.FindNearestCreasePoint(sp, cTol, out Vector3d cp, out _)) {
                            bTarget[v] = cp;
                            bIsCreaseTarget[v] = true;
                            creaseFlags[bi] = 1;
                        }
                    }
                }
                if (options.EnableParallel && bndVids.Count >= 64)
                    System.Threading.Tasks.Parallel.For(0, bndVids.Count, ComputeOne);
                else
                    for (int bi = 0; bi < bndVids.Count; bi++) ComputeOne(bi);

                if (snapCreases) {
                    int cs = 0, cn = 0;
                    for (int bi = 0; bi < bndVids.Count; bi++) {
                        cs += creaseFlags[bi];
                        cn += cornerFlags[bi];
                    }
                    result.CreaseVerticesSnapped = cs;
                    result.CornerVerticesSnapped = cn;
                }
            }

            var allFreePins = new bool[nv]; // all false
            var bndPins = (bool[])isBnd.Clone();
            var intPins = new bool[nv];
            for (int i = 0; i < nv; i++) intPins[i] = !isBnd[i];
            bool allValid = false;

            ReusableHexUntanglerSession reuseSession = options.UseReusableUntangler
                ? new ReusableHexUntanglerSession(nv, hexes, isBnd)
                : null;

            Vector3d[] RunUntangler(bool[] pinned, Vector3d[] targets, double targetW,
                                    int maxStages, int sweepsPerStage, int polishSweeps, bool applyVerts)
            {
                var utSw = Stopwatch.StartNew();
                Vector3d[] outVerts;
                int stagesUsed, sweepsUsed;
                bool wasCancelled;
                if (reuseSession != null) {
                    UntanglerPinKind kind =
                        ReferenceEquals(pinned, allFreePins) ? UntanglerPinKind.AllFree :
                        ReferenceEquals(pinned, bndPins) ? UntanglerPinKind.BndPinned :
                        ReferenceEquals(pinned, intPins) ? UntanglerPinKind.IntPinned :
                        UntanglerPinKind.Custom;
                    outVerts = reuseSession.Run(
                        verts, pinned, kind, targets, targetW, 0.85,
                        maxStages, Math.Max(1, sweepsPerStage), polishSweeps,
                        options.EnableParallel, options.CancelF, allValid && maxStages == 0,
                        out stagesUsed, out sweepsUsed, out wasCancelled);
                } else {
                    var u = new VolumetricMeshUntangler(verts, hexes) {
                        PinnedVertices = pinned,
                        TargetPositions = targets,
                        TargetWeight = targetW,
                        ShapeWeight = 0.85,
                        MaxStages = maxStages,
                        SweepsPerStage = Math.Max(1, sweepsPerStage),
                        PolishSweeps = polishSweeps,
                        EnableParallel = options.EnableParallel,
                        CancelF = options.CancelF
                    };
                    var r = u.Compute();
                    outVerts = r.Vertices;
                    stagesUsed = r.StagesUsed;
                    sweepsUsed = r.SweepsUsed;
                    wasCancelled = r.Status == VolumetricUntangleStatus.Cancelled;
                }
                result.SlideUntangleMs += utSw.Elapsed.TotalMilliseconds;
                result.UntanglerCalls++;
                result.UntanglerStagesUsed += stagesUsed;
                result.UntanglerSweepsUsed += sweepsUsed;
                if (wasCancelled) {
                    result.Cancelled = true;
                    return outVerts;
                }
                if (applyVerts && outVerts != null) {
                    for (int i = 0; i < nv; i++) {
                        if (double.IsFinite(outVerts[i].x) && double.IsFinite(outVerts[i].y) && double.IsFinite(outVerts[i].z))
                            verts[i] = outVerts[i];
                    }
                }
                return outVerts;
            }

            void RunColorLoop(Action<int> body, List<int> list)
            {
                int count = list.Count;
                if (count == 0) return;
                if (options.EnableParallel && count >= 32)
                    System.Threading.Tasks.Parallel.For(0, count, idx => body(list[idx]));
                else
                    for (int idx = 0; idx < count; idx++) body(list[idx]);
            }

            void TraceState(string label)
            {
                if (!options.TracePhases) return;
                HexQualityStatistics ts = HexMeshQuality.Measure(verts, hexes);
                CountAllFoldedQuads(verts, out int tf, out int te, out int tc, out int tr, out int tco);
                double maxD = 0.0;
                int worstVid = -1;
                for (int bi = 0; bi < bndVids.Count; bi++) {
                    int v = bndVids[bi];
                    ProjectPoint(verts[v], out _, out double dv);
                    if (dv > maxD) { maxD = dv; worstVid = v; }
                }
                double maxPct = diag > 0 ? 100.0 * maxD / diag : 0.0;
                string wInfo = worstVid >= 0
                    ? $"vid={worstVid} p=({verts[worstVid].x:F4},{verts[worstVid].y:F4},{verts[worstVid].z:F4}) cr={isHexCreaseVtx[worstVid]} co={isHexCornerVtx[worstVid]} pin={cornerPin[worstVid]}"
                    : "none";
                Console.WriteLine($"  [trace] {label,-16} inv={ts.Invalid,-4} minSJ={ts.MinScaledJacobian:F5} avgSJ={ts.AverageScaledJacobian:F5} folds={tf}(e={te},c={tc},r={tr},co={tco}) maxVtxDist={maxPct:F3}% crSnap={result.CreaseVerticesSnapped} coSnap={result.CornerVerticesSnapped} {wInfo}");
            }

            result.InitialInvalidElements = CountInvalidHexes(rawNorm, hexes);
            result.PrepNormTopoMs = sw.Elapsed.TotalMilliseconds;

            if (options.TracePhases) {
                int hexCr = 0, hexCo = 0;
                for (int bi = 0; bi < bndVids.Count; bi++) {
                    if (isHexCreaseVtx[bndVids[bi]]) hexCr++;
                    if (isHexCornerVtx[bndVids[bi]]) hexCo++;
                }
                Console.WriteLine($"  [trace] meta             nv={nv} nh={nh} bnd={bndVids.Count} nq={nq} featSegs={featIdx.Segments.Count} featCorners={featIdx.Corners.Count} hexCreaseVtx={hexCr} hexCornerVtx={hexCo} initCornerPins={cornerPin.Count(x => x >= 0)}");
                TraceState("raw");
            }

            var phaseSw = new Stopwatch();

            // Phase 0: Unfold raw pillow with free boundary softly anchored to raw positions.
            if (result.InitialInvalidElements > 0 && !(options.CancelF != null && options.CancelF())) {
                phaseSw.Restart();
                RunUntangler(allFreePins, rawNorm, 1.0, 8, 5, 2, true);
                result.Phase0UntangleMs += phaseSw.Elapsed.TotalMilliseconds;
                TraceState("phase0");
            }

            var invalidMask = new bool[nh];
            var foldedMask = new bool[nq];
            allValid = CountInvalidHexes(verts, hexes, invalidMask) == 0;
            double[] alphas = { 1.0, 0.8, 0.6, 0.4, 0.25, 0.12 };
            double[] slideAlphas = { 1.0, 0.6, 0.3 };

            // Phase 1: Coupled interior relaxation + progressive fold-guarded projection + GN tangential boundary sliding.
            for (int iter = 0; iter < options.OuterIterations && !result.Cancelled; iter++) {
                if (options.CancelF != null && options.CancelF()) { result.Cancelled = true; break; }
                result.OuterIterationsUsed++;

                // (a) Relax interior with boundary held fixed.
                phaseSw.Restart();
                RunUntangler(bndPins, null, 0.0, allValid ? 0 : 4, allValid ? 1 : 4, allValid ? 2 : 1, true);
                result.Phase1aInteriorMs += phaseSw.Elapsed.TotalMilliseconds;
                if (result.Cancelled) break;

                // (b) Refresh feature targets and cached quad fold state.
                phaseSw.Restart();
                if (iter == 1) RebuildCornerPins();
                RefreshTargets(iter >= 1);
                RebuildQuadCache();
                result.Phase1bTargetsCacheMs += phaseSw.Elapsed.TotalMilliseconds;

                // (c) Progressive fold-guarded projection onto bTarget per color class.
                phaseSw.Restart();
                double blendGoal = iter == 0 ? 0.65 : (iter == 1 ? 0.85 : 1.0);
                double smoothFloor = iter == 0 ? 0.10 : (iter == 1 ? 0.12 : 0.14);
                double creaseFloor = 0.18;

                for (int c = 0; c < numColors; c++) {
                    var list = bndColors[c];
                    RunColorLoop(vid => {
                        Vector3d p = verts[vid];
                        Vector3d tgt = bTarget[vid];
                        Vector3d smoothTgt = bSmoothTarget[vid];
                        bool isFeature = (tgt - smoothTgt).LengthSquared > (1e-24 * diag * diag);
                        double primaryFloor = isFeature ? creaseFloor : smoothFloor;

                        Vector3d goal = p + blendGoal * (tgt - p);
                        if (!allValid) {
                            verts[vid] = goal;
                            ProjectPoint(goal, out Vector3d gn, out _);
                            vtxCadNormal[vid] = gn;
                            RefreshQuadCacheForVertex(vid);
                            return;
                        }
                        if (!AllIncidentValid(vid, p, out double curSJ)) return;
                        int curFolds = CountLocalFoldedQuads(vid, p, vtxCadNormal[vid]);
                        double acceptFloor = Math.Min(curSJ, primaryFloor);

                        for (int ai = 0; ai < alphas.Length; ai++) {
                            Vector3d cand = p + alphas[ai] * (goal - p);
                            if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                            ProjectPoint(cand, out Vector3d candN, out _);
                            int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                            if ((candFolds < curFolds && candSJ >= Math.Min(curSJ, 0.05)) ||
                                (candFolds <= curFolds && candSJ >= acceptFloor)) {
                                verts[vid] = cand;
                                vtxCadNormal[vid] = candN;
                                RefreshQuadCacheForVertex(vid);
                                return;
                            }
                        }

                        if (isFeature) {
                            Vector3d sGoal = p + blendGoal * (smoothTgt - p);
                            double sAcceptFloor = Math.Min(curSJ, smoothFloor);
                            for (int ai = 0; ai < alphas.Length; ai++) {
                                Vector3d cand = p + alphas[ai] * (sGoal - p);
                                if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                                ProjectPoint(cand, out Vector3d candN, out _);
                                int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                                if ((candFolds < curFolds && candSJ >= Math.Min(curSJ, 0.05)) ||
                                    (candFolds <= curFolds && candSJ >= sAcceptFloor)) {
                                    verts[vid] = cand;
                                    vtxCadNormal[vid] = candN;
                                    RefreshQuadCacheForVertex(vid);
                                    return;
                                }
                            }
                        } else if (curSJ < smoothFloor) {
                            Vector3d sGoal = p + blendGoal * (smoothTgt - p);
                            double[] gentleAlphas = { 0.5, 0.25, 0.1 };
                            for (int ai = 0; ai < gentleAlphas.Length; ai++) {
                                Vector3d cand = p + gentleAlphas[ai] * (sGoal - p);
                                if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                                ProjectPoint(cand, out Vector3d candN, out _);
                                int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                                if ((candFolds < curFolds && candSJ >= Math.Min(curSJ, 0.05)) ||
                                    (candFolds <= curFolds && candSJ >= curSJ)) {
                                    verts[vid] = cand;
                                    vtxCadNormal[vid] = candN;
                                    RefreshQuadCacheForVertex(vid);
                                    return;
                                }
                            }
                        }
                    }, list);
                }
                result.Phase1cProjMs += phaseSw.Elapsed.TotalMilliseconds;
                TraceState($"p1.iter{iter}.c");

                // (d) Invalid-hex rescue ONLY when badNow > 0.
                phaseSw.Restart();
                int badNow = CountInvalidHexes(verts, hexes, invalidMask);
                if (badNow > 0) {
                    var badV = new bool[nv];
                    for (int hid = 0; hid < nh; hid++)
                        if (invalidMask[hid])
                            for (int k = 0; k < 8; k++) badV[hexes[hid][k]] = true;

                    var rescuePin = (bool[])isBnd.Clone();
                    var freed = new List<int>();
                    for (int hid = 0; hid < nh; hid++) {
                        int[] h = hexes[hid];
                        bool hit = false;
                        for (int k = 0; k < 8; k++) if (badV[h[k]]) { hit = true; break; }
                        if (!hit) continue;
                        for (int k = 0; k < 8; k++) {
                            int u = h[k];
                            if (isBnd[u] && rescuePin[u]) {
                                rescuePin[u] = false;
                                freed.Add(u);
                            }
                        }
                    }
                    freed.Sort();
                    if (freed.Count > 0) {
                        RunUntangler(rescuePin, bTarget, 2.0, 5, 4, 1, true);
                        if (result.Cancelled) break;
                        RebuildQuadCache();
                        // Guarded re-projection of freed vertices back onto ∂M.
                        for (int fi = 0; fi < freed.Count; fi++) {
                            int vid = freed[fi];
                            Vector3d p = verts[vid];
                            if (!AllIncidentValid(vid, p, out double curSJ)) continue;
                            int curFolds = CountLocalFoldedQuads(vid, p, vtxCadNormal[vid]);
                            Vector3d sp = ProjectPoint(p, out _, out _);
                            for (int ai = 0; ai < alphas.Length; ai++) {
                                Vector3d cand = p + alphas[ai] * (sp - p);
                                if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                                ProjectPoint(cand, out Vector3d candN, out _);
                                int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                                if ((candFolds < curFolds && candSJ >= Math.Min(curSJ, 0.05)) ||
                                    (candFolds <= curFolds && candSJ >= Math.Min(curSJ, smoothFloor))) {
                                    verts[vid] = cand;
                                    vtxCadNormal[vid] = candN;
                                    RefreshQuadCacheForVertex(vid);
                                    break;
                                }
                            }
                        }
                    }
                    badNow = CountInvalidHexes(verts, hexes, invalidMask);
                }
                result.Phase1dRescueMs += phaseSw.Elapsed.TotalMilliseconds;

                allValid = (badNow == 0);

                // (e) Coupled fold-guarded Gauss-Newton tangential boundary sliding (matches GaranzhaUntangler3D).
                phaseSw.Restart();
                if (iter < options.OuterIterations - 1 && allValid && !result.Cancelled) {
                    Vector3d[] trialVerts = RunUntangler(intPins, bTarget, 2.5, 0, 1, 1, false);
                    if (result.Cancelled) break;
                    if (trialVerts != null) {
                        RebuildQuadCache();
                        for (int c = 0; c < numColors; c++) {
                            var list = bndColors[c];
                            RunColorLoop(vid => {
                                if (cornerPin[vid] >= 0) return;
                                Vector3d p = verts[vid];
                                Vector3d tv = trialVerts[vid];
                                if (!double.IsFinite(tv.x) || !double.IsFinite(tv.y) || !double.IsFinite(tv.z)) return;
                                if (bIsCreaseTarget[vid]) {
                                    double slideTol = Math.Max(localEdge[vid] * 2.0, diag * 0.05);
                                    if (!featIdx.FindNearestCreasePoint(tv, slideTol, out Vector3d cp, out _))
                                        return;
                                    tv = cp;
                                }
                                if ((tv - p).LengthSquared <= (1e-24 * diag * diag)) return;
                                if (!AllIncidentValid(vid, p, out double curSJ)) return;
                                int curFolds = CountLocalFoldedQuads(vid, p, vtxCadNormal[vid]);
                                double floor = Math.Min(curSJ, smoothFloor);

                                double[] gnAlphas = { 1.0, 0.5 };
                                for (int ai = 0; ai < gnAlphas.Length; ai++) {
                                    Vector3d cand = p + gnAlphas[ai] * (tv - p);
                                    if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                                    ProjectPoint(cand, out Vector3d candN, out _);
                                    int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                                    if (candFolds < curFolds || (candFolds == curFolds && candSJ >= floor)) {
                                        verts[vid] = cand;
                                        vtxCadNormal[vid] = candN;
                                        RefreshQuadCacheForVertex(vid);
                                        return;
                                    }
                                }
                            }, list);
                        }
                    }
                } else if (iter == options.OuterIterations - 1 && allValid && !result.Cancelled) {
                    // (f) Final interior polish sweeps.
                    RunUntangler(bndPins, null, 0.0, 0, 1, 2, true);
                }
                result.Phase1eGnSlideMs += phaseSw.Elapsed.TotalMilliseconds;
                TraceState($"p1.iter{iter}.e");
            }

            // Phase 2: Targeted worst-hex / fold polish (3 passes).
            phaseSw.Restart();
            if (!result.Cancelled && allValid) {
                double maxDrift = 0.002 * diag;
                for (int pass = 0; pass < 3; pass++) {
                    if (options.CancelF != null && options.CancelF()) { result.Cancelled = true; break; }
                    CountAllFoldedQuads(verts, out int foldP, out _, out _, out _, out _, foldedMask);
                    var lowV = new SortedSet<int>();
                    for (int hid = 0; hid < nh; hid++) {
                        int[] h = hexes[hid];
                        double sj = HexMeshQuality.ScaledJacobian(
                            verts[h[0]], verts[h[1]], verts[h[2]], verts[h[3]],
                            verts[h[4]], verts[h[5]], verts[h[6]], verts[h[7]]);
                        if (sj < 0.22)
                            for (int k = 0; k < 8; k++) lowV.Add(h[k]);
                    }
                    if (foldP > 0) {
                        for (int qi = 0; qi < nq; qi++)
                            if (foldedMask[qi])
                                for (int k = 0; k < 4; k++) lowV.Add(bQuads[qi].q[k]);
                    }
                    if (lowV.Count == 0) break;

                    // Relax interior vertices in lowV.
                    var pinP = new bool[nv];
                    Array.Fill(pinP, true);
                    foreach (int v in lowV) if (!isBnd[v]) pinP[v] = false;
                    RunUntangler(pinP, null, 0.0, 0, 1, 2, true);
                    if (result.Cancelled) break;

                    // Propose Gauss-Newton moves on lowV boundary vertices anchored to smooth surface.
                    RefreshTargets(false);
                    var lowBndPin = new bool[nv];
                    Array.Fill(lowBndPin, true);
                    var lowBnd = new List<int>();
                    foreach (int v in lowV) {
                        if (isBnd[v]) {
                            lowBndPin[v] = false;
                            lowBnd.Add(v);
                        }
                    }
                    if (lowBnd.Count == 0) continue;

                    Vector3d[] trialVerts = RunUntangler(lowBndPin, bSmoothTarget, 3.5, 0, 1, 1, false);
                    if (result.Cancelled) break;
                    RebuildQuadCache();

                    for (int bi = 0; bi < lowBnd.Count; bi++) {
                        int vid = lowBnd[bi];
                        Vector3d p = verts[vid];
                        if (!AllIncidentValid(vid, p, out double curSJ)) continue;
                        int curFolds = CountLocalFoldedQuads(vid, p, vtxCadNormal[vid]);
                        ProjectPoint(p, out Vector3d n, out double dBefore);
                        double driftCap = Math.Max(dBefore, maxDrift);
                        bool moved = false;

                        // First try GN proposal projected onto ∂M (or raw GN proposal if within drift cap).
                        if (trialVerts != null) {
                            Vector3d tv = trialVerts[vid];
                            if (double.IsFinite(tv.x) && double.IsFinite(tv.y) && double.IsFinite(tv.z) &&
                                (tv - p).LengthSquared > (1e-24 * diag * diag)) {
                                Vector3d gnTgt = ProjectPoint(tv, out _, out _);
                                for (int ai = 0; ai < slideAlphas.Length; ai++) {
                                    Vector3d cand = p + slideAlphas[ai] * (gnTgt - p);
                                    ProjectPoint(cand, out Vector3d candN, out double dAfter);
                                    if (dAfter > driftCap) continue;
                                    if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                                    int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                                    if (candFolds < curFolds || (candFolds == curFolds && candSJ > curSJ)) {
                                        verts[vid] = cand;
                                        vtxCadNormal[vid] = candN;
                                        RefreshQuadCacheForVertex(vid);
                                        curSJ = candSJ;
                                        curFolds = candFolds;
                                        moved = true;
                                        break;
                                    }
                                }
                            }
                        }
                        if (moved) continue;

                        // Fallback: tangential neighbor-centroid slide projected onto ∂M.
                        var nbrs = bndNbrs[vid];
                        if (nbrs.Count == 0) continue;
                        Vector3d avg = Vector3d.Zero;
                        for (int ni = 0; ni < nbrs.Count; ni++) avg += verts[nbrs[ni]];
                        avg /= nbrs.Count;
                        Vector3d delta = avg - p;
                        if (n.LengthSquared > 0) delta -= delta.Dot(n) * n;
                        Vector3d tgt = ProjectPoint(p + 0.65 * delta, out _, out _);

                        double[] tangAlphas = { 1.0, 0.6, 0.3, 0.15 };
                        for (int ai = 0; ai < tangAlphas.Length; ai++) {
                            Vector3d cand = p + tangAlphas[ai] * (tgt - p);
                            ProjectPoint(cand, out Vector3d candN, out double dAfter);
                            if (dAfter > driftCap) continue;
                            if (!AllIncidentValid(vid, cand, out double candSJ)) continue;
                            int candFolds = CountLocalFoldedQuads(vid, cand, candN);
                            if (candFolds < curFolds || (candFolds == curFolds && candSJ > curSJ)) {
                                verts[vid] = cand;
                                vtxCadNormal[vid] = candN;
                                RefreshQuadCacheForVertex(vid);
                                break;
                            }
                        }
                    }
                }
            }

            result.Phase2PolishMs = phaseSw.Elapsed.TotalMilliseconds;
            TraceState("phase2");

            // Phase 3: Final zero-drift surface/crease tightening.
            phaseSw.Restart();
            if (!result.Cancelled && allValid) {
                RefreshTargets(true);
                RebuildQuadCache();
                double[] finalAlphas = { 1.0, 0.85, 0.7, 0.5, 0.3, 0.15, 0.05 };
                for (int c = 0; c < numColors; c++) {
                    var list = bndColors[c];
                    RunColorLoop(vid => {
                        Vector3d p = verts[vid];
                        if (!AllIncidentValid(vid, p, out double curSJ)) return;
                        int curFolds = CountLocalFoldedQuads(vid, p, vtxCadNormal[vid]);
                        double floor = curSJ >= 0.15 ? 0.15 : (curSJ >= options.MinSjTarget ? options.MinSjTarget : curSJ);
                        Vector3d tgt = bTarget[vid];
                        if ((tgt - p).LengthSquared > (1e-24 * diag * diag)) {
                            for (int ai = 0; ai < finalAlphas.Length; ai++) {
                                Vector3d cand = p + finalAlphas[ai] * (tgt - p);
                                if (!AllIncidentValid(vid, cand, out double candSJ) || candSJ < floor) continue;
                                ProjectPoint(cand, out Vector3d candN, out _);
                                if (CountLocalFoldedQuads(vid, cand, candN) <= curFolds) {
                                    verts[vid] = cand;
                                    vtxCadNormal[vid] = candN;
                                    RefreshQuadCacheForVertex(vid);
                                    return;
                                }
                            }
                        }
                        Vector3d stgt = bSmoothTarget[vid];
                        if ((stgt - p).LengthSquared > (1e-24 * diag * diag)) {
                            for (int ai = 0; ai < finalAlphas.Length; ai++) {
                                Vector3d cand = p + finalAlphas[ai] * (stgt - p);
                                if (!AllIncidentValid(vid, cand, out double candSJ) || candSJ < floor) continue;
                                ProjectPoint(cand, out Vector3d candN, out _);
                                if (CountLocalFoldedQuads(vid, cand, candN) <= curFolds) {
                                    verts[vid] = cand;
                                    vtxCadNormal[vid] = candN;
                                    RefreshQuadCacheForVertex(vid);
                                    return;
                                }
                            }
                        }
                    }, list);
                }
            }
            result.Phase3TightenMs = phaseSw.Elapsed.TotalMilliseconds;
            TraceState("phase3");

            // Final symmetric Hausdorff in working space (invariant under 2^k scaling).
            phaseSw.Restart();
            if (!result.Cancelled) {
                try {
                    var hexNorm = new SpikeHexMesh();
                    for (int i = 0; i < nv; i++) hexNorm.Vertices.Add(verts[i]);
                    for (int hid = 0; hid < nh; hid++) hexNorm.Hexes.Add((int[])hexes[hid].Clone());
                    DMesh3 skin = hexNorm.ExtractBoundaryDMesh3(out _, out _);
                    var hd = new MeshHausdorffDistance(skin, surf) {
                        Symmetric = true,
                        RelativeTolerance = 1e-3,
                        MaxSubdivisions = 2_000_000,
                        CancelF = options.CancelF ?? (() => false)
                    };
                    if (hd.Compute()) {
                        result.HausdorffDist = Math.ScaleB(hd.UpperBound, scaleExp);
                        result.HausdorffPctDiag = diag > 0 ? (100.0 * hd.UpperBound / diag) : 0.0;
                        result.WorstHdPoint = origin + ScaleVec(hd.WorstPoint, scaleExp);
                        result.WorstHdClosest = origin + ScaleVec(hd.WorstPointClosest, scaleExp);
                        result.WorstHdOnB = hd.WorstPointOnB;
                        if (options.TracePhases) {
                            Console.WriteLine($"  [trace] hausdorff        HD={result.HausdorffPctDiag:F4}% onB={hd.WorstPointOnB} wp=({hd.WorstPoint.x:F5},{hd.WorstPoint.y:F5},{hd.WorstPoint.z:F5}) cp=({hd.WorstPointClosest.x:F5},{hd.WorstPointClosest.y:F5},{hd.WorstPointClosest.z:F5}) subs={hd.Subdivisions} conv={hd.Converged}");
                        }
                    }
                } catch (Exception ex) {
                    result.HausdorffPctDiag = -1.0;
                    if (string.IsNullOrEmpty(result.OracleReason))
                        result.OracleReason = $"hausdorff error: {ex.Message}";
                }
            }
            result.HausdorffMs = phaseSw.Elapsed.TotalMilliseconds;

            // Restore exact world coordinates.
            phaseSw.Restart();
            var outVerts = new Vector3d[nv];
            for (int i = 0; i < nv; i++) outVerts[i] = origin + ScaleVec(verts[i], scaleExp);
            result.Vertices = outVerts;

            // Exact world-frame certification via library oracle + quality + boundary folds.
            result.OracleReason = HexMeshQuality.NotValidReason(outVerts, hexes);
            result.OracleOk = !result.Cancelled && result.OracleReason == null;
            HexQualityStatistics stats = HexMeshQuality.Measure(outVerts, hexes);
            result.FinalInvalidElements = stats.Invalid;
            result.MinScaledJacobian = stats.MinScaledJacobian;
            result.AvgScaledJacobian = stats.AverageScaledJacobian;

            CountAllFoldedQuads(verts, out int fTot, out int eTot, out int cTot, out int rTot, out int colTot);
            result.FoldedBoundaryQuads = fTot;
            result.EdgeFoldedQuads = eTot;
            result.CadFlipQuads = cTot;
            result.ReflexQuads = rTot;
            result.CollapsedQuads = colTot;
            result.FinalOracleFoldsMs = phaseSw.Elapsed.TotalMilliseconds;
            result.SlideRebuildMs = result.PrepNormTopoMs;
            double solveBodyMs = result.Phase0UntangleMs + result.Phase1aInteriorMs + result.Phase1bTargetsCacheMs +
                result.Phase1cProjMs + result.Phase1dRescueMs + result.Phase1eGnSlideMs +
                result.Phase2PolishMs + result.Phase3TightenMs;
            result.SlideProjectionMs = Math.Max(0.0, solveBodyMs - result.SlideUntangleMs);
            result.ProjectPointCalls = System.Threading.Interlocked.Read(ref projectPointCalls);

            if (options.TracePhases && cTot > 0) {
                int printed = 0;
                for (int qi = 0; qi < nq && printed < 5; qi++) {
                    bool self = EvalQuadSelf(qi, verts, -1, Vector3d.Zero, Vector3d.Zero, false,
                        out Vector3d qn, out Vector3d qcn, out bool ok, out bool cf, out bool rf, out bool co);
                    if (!cf) continue;
                    int[] q = bQuads[qi].q;
                    Vector3d cen = 0.25 * (verts[q[0]] + verts[q[1]] + verts[q[2]] + verts[q[3]]);
                    ProjectPoint(cen, out _, out double dCen);
                    double rawDisp = 0.0;
                    for (int k = 0; k < 4; k++) rawDisp = Math.Max(rawDisp, (verts[q[k]] - rawNorm[q[k]]).Length);
                    Console.WriteLine($"  [trace] cad_flip[{printed}]      qi={qi} v=({q[0]},{q[1]},{q[2]},{q[3]}) dot(qn,qcn)={qn.Dot(qcn):F4} dCenPct={(100.0 * dCen / diag):F3}% maxRawDispPct={(100.0 * rawDisp / diag):F3}% rf={rf} co={co} cen=({cen.x:F4},{cen.y:F4},{cen.z:F4})");
                    printed++;
                }
            }

            sw.Stop();
            result.ElapsedSeconds = sw.Elapsed.TotalSeconds;
            return result;
        }
    }
}
