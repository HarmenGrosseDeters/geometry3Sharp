// 3D regularized barrier untangler and quality/surface/crease/corner fitter (Round 2).
// Implemented from:
//   Garanzha, Kaporin, Kudryavtseva, Protais, Ray, Sokolov (2021),
//   "Foldover-free maps in 50 lines of code", ACM Transactions on Graphics 40(4).
// Uses deterministic multi-color parallel 3x3 Gauss-Newton sweeps, sharp corner/crease snapping,
// and exact ExactPredicates.Orient3d guards on all 8 corner tets + Verdict's 9th principal-axes subtet.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

namespace HexMeshSpike
{
    public sealed class FitterSettings
    {
        public int MaxUntangleStages = 10;
        public int UntangleSweepsPerStage = 5;
        public int FitOuterIterations = 7;
        public int SmoothSweepsPerIter = 2;
        public double ShapeWeight = 0.85;
        public double CreaseAngleDeg = 30.0;
        public Func<bool> TimedOut;
    }

    public sealed class FitterResult
    {
        public bool ValidAfterFit;
        public int UntangleStagesUsed;
        public int FitIterationsUsed;
        public double MaxSurfaceDistance;
        public int CreaseVerticesSnapped;
        public int CornerVerticesSnapped;
    }

    public static class GaranzhaUntangler3D
    {
        struct TetRef
        {
            public int HexId;
            public int CornerId;
            public int Role; // 0=a, 1=b, 2=c, 3=o
        }

        sealed class FeatureIndex
        {
            public readonly List<(Vector3d a, Vector3d b)> Segments = new List<(Vector3d a, Vector3d b)>();
            public readonly List<Vector3d> Corners = new List<Vector3d>();
            readonly double _cellSize;
            readonly Dictionary<(int, int, int), List<int>> _grid = new Dictionary<(int, int, int), List<int>>();

            public FeatureIndex(DMesh3 mesh, double creaseAngleDeg, double diag)
            {
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDeg };
                topo.Compute();

                var vtxNbrs = new Dictionary<int, List<int>>();
                foreach (int eid in topo.CreaseEdges)
                {
                    var ev = mesh.GetEdgeV(eid);
                    Segments.Add((mesh.GetVertex(ev.a), mesh.GetVertex(ev.b)));
                    if (!vtxNbrs.TryGetValue(ev.a, out var la)) vtxNbrs[ev.a] = la = new List<int>(2);
                    la.Add(ev.b);
                    if (!vtxNbrs.TryGetValue(ev.b, out var lb)) vtxNbrs[ev.b] = lb = new List<int>(2);
                    lb.Add(ev.a);
                }

                // Feature corners: >= 3 incident crease edges, or 2 crease edges bending sharper than 145 deg
                double cosCorner = Math.Cos(145.0 * Math.PI / 180.0);
                foreach (var kv in vtxNbrs.OrderBy(x => x.Key))
                {
                    if (kv.Value.Count != 2)
                    {
                        Corners.Add(mesh.GetVertex(kv.Key));
                        continue;
                    }
                    Vector3d p = mesh.GetVertex(kv.Key);
                    Vector3d d0 = (mesh.GetVertex(kv.Value[0]) - p).Normalized;
                    Vector3d d1 = (mesh.GetVertex(kv.Value[1]) - p).Normalized;
                    if (d0.Dot(d1) > cosCorner)
                        Corners.Add(p);
                }

                _cellSize = Math.Max(diag * 0.035, 1e-12);
                for (int si = 0; si < Segments.Count; si++)
                {
                    var (a, b) = Segments[si];
                    int x0 = Cell(Math.Min(a.x, b.x)), x1 = Cell(Math.Max(a.x, b.x));
                    int y0 = Cell(Math.Min(a.y, b.y)), y1 = Cell(Math.Max(a.y, b.y));
                    int z0 = Cell(Math.Min(a.z, b.z)), z1 = Cell(Math.Max(a.z, b.z));
                    for (int x = x0; x <= x1; x++)
                    for (int y = y0; y <= y1; y++)
                    for (int z = z0; z <= z1; z++)
                    {
                        var key = (x, y, z);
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
                if (Segments.Count == 0) return false;
                int r = (int)Math.Ceiling(maxDist / _cellSize);
                if (r > 3) r = 3;
                int cx = Cell(p.x), cy = Cell(p.y), cz = Cell(p.z);
                double bestSq = maxDist * maxDist;
                bool found = false;
                var seen = new HashSet<int>();
                for (int x = cx - r; x <= cx + r; x++)
                for (int y = cy - r; y <= cy + r; y++)
                for (int z = cz - r; z <= cz + r; z++)
                {
                    if (!_grid.TryGetValue((x, y, z), out var list)) continue;
                    for (int li = 0; li < list.Count; li++)
                    {
                        int si = list[li];
                        if (!seen.Add(si)) continue;
                        var (a, b) = Segments[si];
                        Vector3d q = ClosestPointOnSegment(p, a, b);
                        double dsq = (q - p).LengthSquared;
                        if (dsq < bestSq) { bestSq = dsq; nearest = q; found = true; }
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

        public static FitterResult FitAndUntangle(
            SpikeHexMesh hexMesh,
            DMesh3 targetSurface,
            DMeshAABBTree3 targetTree,
            double[] hexRestEdgeLen,
            double targetDiag,
            FitterSettings settings = null)
        {
            settings ??= new FitterSettings();
            var result = new FitterResult();
            int nv = hexMesh.NumVertices;
            int nh = hexMesh.NumHexes;
            if (nh == 0) return result;

            var verts = hexMesh.Vertices;
            var hexes = hexMesh.Hexes;

            // Flat CSR incidence arrays for fast zero-indirection sweeps
            var vtxTetCounts = new int[nv];
            var vtxHexCounts = new int[nv];
            var faceCounts = new Dictionary<QuadKey, int>(nh * 3);

            for (int hid = 0; hid < nh; hid++)
            {
                var h = hexes[hid];
                for (int i = 0; i < 8; i++)
                {
                    vtxHexCounts[h[i]]++;
                    vtxTetCounts[h[i]] += 4; // each vertex belongs to 4 corner tets per incident hex
                }
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    faceCounts[fk] = faceCounts.TryGetValue(fk, out int cnt) ? cnt + 1 : 1;
                }
            }

            var vtxTetStart = new int[nv + 1];
            var vtxHexStart = new int[nv + 1];
            for (int i = 0; i < nv; i++)
            {
                vtxTetStart[i + 1] = vtxTetStart[i] + vtxTetCounts[i];
                vtxHexStart[i + 1] = vtxHexStart[i] + vtxHexCounts[i];
            }
            var flatTets = new TetRef[vtxTetStart[nv]];
            var flatHexes = new int[vtxHexStart[nv]];
            var tetCursor = (int[])vtxTetStart.Clone();
            var hexCursor = (int[])vtxHexStart.Clone();

            var isBoundaryVtx = new bool[nv];
            var vtxBQuads = new List<int[]>[nv];

            for (int hid = 0; hid < nh; hid++)
            {
                var h = hexes[hid];
                for (int i = 0; i < 8; i++)
                    flatHexes[hexCursor[h[i]]++] = hid;
                for (int c = 0; c < 8; c++)
                {
                    var ct = SpikeHexMesh.CornerTets[c];
                    flatTets[tetCursor[h[ct[0]]]++] = new TetRef { HexId = hid, CornerId = c, Role = 0 };
                    flatTets[tetCursor[h[ct[1]]]++] = new TetRef { HexId = hid, CornerId = c, Role = 1 };
                    flatTets[tetCursor[h[ct[2]]]++] = new TetRef { HexId = hid, CornerId = c, Role = 2 };
                    flatTets[tetCursor[h[ct[3]]]++] = new TetRef { HexId = hid, CornerId = c, Role = 3 };
                }
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faceCounts[fk] != 1) continue;
                    var q = new[] { h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]] };
                    for (int k = 0; k < 4; k++)
                    {
                        int u = q[k];
                        isBoundaryVtx[u] = true;
                        (vtxBQuads[u] ??= new List<int[]>(4)).Add(q);
                    }
                }
            }

            // Compute local edge length per vertex & deterministic vertex coloring (vertices sharing a hex get different colors)
            var localEdge = new double[nv];
            Array.Fill(localEdge, double.MaxValue);
            for (int hid = 0; hid < nh; hid++)
            {
                var h = hexes[hid];
                for (int e = 0; e < 12; e++)
                {
                    var le = SpikeHexMesh.LocalEdges[e];
                    int a = h[le[0]], b = h[le[1]];
                    double len = (verts[b] - verts[a]).Length;
                    if (len > 0)
                    {
                        if (len < localEdge[a]) localEdge[a] = len;
                        if (len < localEdge[b]) localEdge[b] = len;
                    }
                }
            }
            for (int i = 0; i < nv; i++)
                if (localEdge[i] == double.MaxValue) localEdge[i] = targetDiag * 0.05;

            var colorOf = new int[nv];
            Array.Fill(colorOf, -1);
            var usedColors = new HashSet<int>(32);
            int maxColor = 0;
            for (int vid = 0; vid < nv; vid++)
            {
                if (vtxHexCounts[vid] == 0) continue;
                usedColors.Clear();
                for (int hi = vtxHexStart[vid]; hi < vtxHexStart[vid + 1]; hi++)
                {
                    var h = hexes[flatHexes[hi]];
                    for (int k = 0; k < 8; k++)
                    {
                        int c = colorOf[h[k]];
                        if (c >= 0) usedColors.Add(c);
                    }
                }
                int chosen = 0;
                while (usedColors.Contains(chosen)) chosen++;
                colorOf[vid] = chosen;
                if (chosen > maxColor) maxColor = chosen;
            }
            int numColors = maxColor + 1;
            var intColors = Enumerable.Range(0, numColors).Select(_ => new List<int>()).ToArray();
            var bndColors = Enumerable.Range(0, numColors).Select(_ => new List<int>()).ToArray();
            var boundaryVids = new List<int>();
            var interiorVids = new List<int>();
            for (int vid = 0; vid < nv; vid++)
            {
                int c = colorOf[vid];
                if (c < 0) continue;
                if (isBoundaryVtx[vid]) { bndColors[c].Add(vid); boundaryVids.Add(vid); }
                else { intColors[c].Add(vid); interiorVids.Add(vid); }
            }

            // Use parallel execution inside each independent color (bit-identical to serial!)
            bool useParallel = nv >= 256;

            Vector3d ProjectToSurface(in Vector3d p, out Vector3d triNormal)
            {
                triNormal = Vector3d.AxisZ;
                int tid = targetTree.FindNearestTriangle(p, out _);
                if (tid == DMesh3.InvalidID) return p;
                Vector3d v0 = default, v1 = default, v2 = default;
                targetTree.Mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                Vector3d n = (v1 - v0).Cross(v2 - v0);
                double nl = n.Length;
                if (nl > 0) triNormal = n / nl;
                var q = new DistPoint3Triangle3(p, new Triangle3d(v0, v1, v2)).Compute();
                return q.TriangleClosest;
            }

            double DistanceToSurface(in Vector3d p)
            {
                int tid = targetTree.FindNearestTriangle(p, out double distSq);
                return tid == DMesh3.InvalidID ? 0.0 : Math.Sqrt(Math.Max(0.0, distSq));
            }

            // Exact validity check on all incident hexes: 8 corner tets + 9th principal-axes subtet + Verdict SJ > 0
            bool AllIncidentHexesValid(int vid, in Vector3d pos, out double minSJ)
            {
                minSJ = double.MaxValue;
                int hs = vtxHexStart[vid], he = vtxHexStart[vid + 1];
                for (int hi = hs; hi < he; hi++)
                {
                    var h = hexes[flatHexes[hi]];
                    Vector3d p0 = h[0] == vid ? pos : verts[h[0]];
                    Vector3d p1 = h[1] == vid ? pos : verts[h[1]];
                    Vector3d p2 = h[2] == vid ? pos : verts[h[2]];
                    Vector3d p3 = h[3] == vid ? pos : verts[h[3]];
                    Vector3d p4 = h[4] == vid ? pos : verts[h[4]];
                    Vector3d p5 = h[5] == vid ? pos : verts[h[5]];
                    Vector3d p6 = h[6] == vid ? pos : verts[h[6]];
                    Vector3d p7 = h[7] == vid ? pos : verts[h[7]];

                    // 8 exact corner Orient3d checks
                    if (ExactPredicates.Orient3d(p0, p1, p3, p4) <= 0 ||
                        ExactPredicates.Orient3d(p1, p2, p0, p5) <= 0 ||
                        ExactPredicates.Orient3d(p2, p3, p1, p6) <= 0 ||
                        ExactPredicates.Orient3d(p3, p0, p2, p7) <= 0 ||
                        ExactPredicates.Orient3d(p4, p7, p5, p0) <= 0 ||
                        ExactPredicates.Orient3d(p5, p4, p6, p1) <= 0 ||
                        ExactPredicates.Orient3d(p6, p5, p7, p2) <= 0 ||
                        ExactPredicates.Orient3d(p7, p6, p4, p3) <= 0)
                    { minSJ = -1.0; return false; }

                    // 9th principal-axes exact Orient3d check
                    Vector3d x0 = (p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7);
                    Vector3d x1 = (p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5);
                    Vector3d x2 = (p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3);
                    if (ExactPredicates.Orient3d(Vector3d.Zero, x0, x1, x2) <= 0)
                    { minSJ = -1.0; return false; }

                    double sj = ScaledJacobianPts(p0, p1, p2, p3, p4, p5, p6, p7);
                    if (!double.IsFinite(sj) || sj <= 1e-4)
                    { minSJ = sj; return false; }
                    if (sj < minSJ) minSJ = sj;
                }
                return true;
            }

            // Detect sharp boundary ridge & corner vertices on the hex skin
            var featIdx = new FeatureIndex(targetSurface, settings.CreaseAngleDeg, targetDiag);
            var isHexCreaseVtx = new bool[nv];
            var isHexCornerVtx = new bool[nv];
            if (featIdx.Segments.Count > 0)
            {
                double cosThresh = Math.Cos(settings.CreaseAngleDeg * Math.PI / 180.0);
                foreach (int vid in boundaryVids)
                {
                    var qs = vtxBQuads[vid];
                    if (qs == null || qs.Count < 2) continue;
                    bool sharp = false;
                    var norms = new Vector3d[qs.Count];
                    for (int i = 0; i < qs.Count; i++)
                    {
                        var q = qs[i];
                        Vector3d n = (verts[q[1]] - verts[q[0]]).Cross(verts[q[2]] - verts[q[0]]);
                        double nl = n.Length;
                        norms[i] = nl > 0 ? n / nl : Vector3d.AxisZ;
                    }
                    for (int i = 0; i < norms.Length && !sharp; i++)
                        for (int j = i + 1; j < norms.Length; j++)
                            if (norms[i].Dot(norms[j]) < cosThresh) { sharp = true; break; }
                    isHexCreaseVtx[vid] = sharp;

                    if (qs.Count == 3)
                    {
                        isHexCornerVtx[vid] = true;
                    }
                    else if (norms.Length >= 3)
                    {
                        bool isCorner = false;
                        for (int i = 0; i < norms.Length && !isCorner; i++)
                            for (int j = i + 1; j < norms.Length && !isCorner; j++)
                            {
                                if (norms[i].Dot(norms[j]) >= cosThresh) continue;
                                for (int k = j + 1; k < norms.Length; k++)
                                {
                                    if (norms[i].Dot(norms[k]) < cosThresh && norms[j].Dot(norms[k]) < cosThresh)
                                    { isCorner = true; break; }
                                }
                            }
                        isHexCornerVtx[vid] = isCorner;
                    }
                }
            }

            // 1-to-1 greedy snapping of input feature corners to closest hex corner vertices
            var cornerPinTarget = new Dictionary<int, Vector3d>();
            void RebuildCornerPins()
            {
                cornerPinTarget.Clear();
                if (featIdx.Corners.Count > 0 && featIdx.Corners.Count <= 2000 && boundaryVids.Count > 0)
                {
                    var usedV = new HashSet<int>();
                    foreach (var cp in featIdx.Corners)
                    {
                        int bestV = -1;
                        double bestD2 = double.MaxValue;
                        for (int bi = 0; bi < boundaryVids.Count; bi++)
                        {
                            int vid = boundaryVids[bi];
                            if (!isHexCornerVtx[vid] || usedV.Contains(vid)) continue;
                            double maxR = localEdge[vid] * 0.90;
                            double d2 = (verts[vid] - cp).LengthSquared;
                            if (d2 <= maxR * maxR && d2 < bestD2)
                            { bestD2 = d2; bestV = vid; }
                        }
                        if (bestV >= 0)
                        {
                            usedV.Add(bestV);
                            cornerPinTarget[bestV] = cp;
                        }
                    }
                }
                result.CornerVerticesSnapped = cornerPinTarget.Count;
            }
            RebuildCornerPins();

            var bTarget = new Vector3d[nv];
            var bSmoothTarget = new Vector3d[nv];
            var hasTarget = new bool[nv];
            foreach (int vid in boundaryVids) hasTarget[vid] = true;

            void RefreshTargets(bool includeCreases)
            {
                var snappedCount = new int[boundaryVids.Count];
                void ComputeOne(int bi)
                {
                    int vid = boundaryVids[bi];
                    Vector3d p = verts[vid];
                    Vector3d sp = ProjectToSurface(p, out _);
                    bSmoothTarget[vid] = sp;
                    if (includeCreases && cornerPinTarget.TryGetValue(vid, out Vector3d pinned))
                    {
                        bTarget[vid] = pinned;
                        snappedCount[bi] = 1;
                        return;
                    }
                    if (includeCreases && featIdx.Segments.Count > 0 && isHexCreaseVtx[vid])
                    {
                        double le = localEdge[vid];
                        if (featIdx.FindNearestCreasePoint(sp, le * 0.65, out Vector3d cp, out _))
                        {
                            bTarget[vid] = cp;
                            snappedCount[bi] = 1;
                            return;
                        }
                    }
                    bTarget[vid] = sp;
                }
                if (useParallel) Parallel.For(0, boundaryVids.Count, ComputeOne);
                else for (int bi = 0; bi < boundaryVids.Count; bi++) ComputeOne(bi);
                int sum = 0;
                for (int i = 0; i < snappedCount.Length; i++) sum += snappedCount[i];
                result.CreaseVerticesSnapped = sum;
            }

            // Full 3x3 symmetric Gauss-Newton vertex update (deterministic per color!)
            void UpdateVertex(int vid, double eps, bool strictExactGuard, double surfWeight)
            {
                int ts = vtxTetStart[vid], te = vtxTetStart[vid + 1];
                if (ts == te) return;

                double theta = settings.ShapeWeight;
                Vector3d p = verts[vid];
                double curE = 0.0;
                double gx = 0, gy = 0, gz = 0;
                double h00 = 0, h01 = 0, h02 = 0, h11 = 0, h12 = 0, h22 = 0;

                for (int i = ts; i < te; i++)
                {
                    EvalTetEnergyGradHess(hexMesh, flatTets[i], hexRestEdgeLen[flatTets[i].HexId], eps, theta,
                        out double eTet, out Vector3d g, out double th00, out double th01, out double th02, out double th11, out double th12, out double th22);
                    curE += eTet;
                    gx += g.x; gy += g.y; gz += g.z;
                    h00 += th00; h01 += th01; h02 += th02;
                    h11 += th11; h12 += th12; h22 += th22;
                }

                bool pull = surfWeight > 0.0 && hasTarget[vid];
                Vector3d tgt = pull ? bTarget[vid] : default;
                double invS2 = 0.0;
                if (pull)
                {
                    double le = localEdge[vid];
                    invS2 = 1.0 / (le * le + 1e-30);
                    double dx = p.x - tgt.x, dy = p.y - tgt.y, dz = p.z - tgt.z;
                    curE += 0.5 * surfWeight * (dx * dx + dy * dy + dz * dz) * invS2;
                    double w = surfWeight * invS2;
                    gx += w * dx; gy += w * dy; gz += w * dz;
                    h00 += w; h11 += w; h22 += w;
                }

                double gNorm = Math.Sqrt(gx * gx + gy * gy + gz * gz);
                if (!double.IsFinite(gNorm) || gNorm <= 1e-14) return;

                // Solve (H + lambda*I) * step = -grad analytically
                double trace = h00 + h11 + h22;
                double damp = Math.Max(1e-9, 1e-4 * Math.Abs(trace));
                Vector3d step;
                if (!SolveSym3x3(h00 + damp, h01, h02, h11 + damp, h12, h22 + damp, -gx, -gy, -gz, out step) ||
                    (step.x * gx + step.y * gy + step.z * gz) >= 0.0)
                {
                    double invH = 1.0 / Math.Max(1e-12, trace / 3.0 + damp);
                    step = new Vector3d(-gx * invH, -gy * invH, -gz * invH);
                }

                double maxMove = 0.45 * localEdge[vid];
                double sLen = step.Length;
                if (!double.IsFinite(sLen) || sLen <= 1e-15) return;
                if (sLen > maxMove) step *= (maxMove / sLen);

                double alpha = 1.0;
                for (int ls = 0; ls < 8; ls++)
                {
                    Vector3d cand = p + alpha * step;
                    if (!double.IsFinite(cand.x) || !double.IsFinite(cand.y) || !double.IsFinite(cand.z))
                    { alpha *= 0.5; continue; }
                    if (strictExactGuard && !AllIncidentHexesValid(vid, cand, out _))
                    { alpha *= 0.5; continue; }

                    double newE = 0.0;
                    bool ok = true;
                    for (int i = ts; i < te; i++)
                    {
                        double eTet = EvalTetEnergyOnlyPos(hexMesh, flatTets[i], vid, cand, hexRestEdgeLen[flatTets[i].HexId], eps, theta);
                        if (!double.IsFinite(eTet)) { ok = false; break; }
                        newE += eTet;
                    }
                    if (ok && pull)
                    {
                        Vector3d d = cand - tgt;
                        newE += 0.5 * surfWeight * d.LengthSquared * invS2;
                    }
                    if (ok && newE <= curE + 1e-12)
                    {
                        verts[vid] = cand;
                        return;
                    }
                    alpha *= 0.5;
                }
            }

            void SweepColorLists(List<int>[] colorLists, double eps, bool strictExactGuard, double surfWeight)
            {
                for (int c = 0; c < numColors; c++)
                {
                    var list = colorLists[c];
                    if (list.Count == 0) continue;
                    if (useParallel && list.Count >= 32)
                        Parallel.For(0, list.Count, idx => UpdateVertex(list[idx], eps, strictExactGuard, surfWeight));
                    else
                        for (int idx = 0; idx < list.Count; idx++) UpdateVertex(list[idx], eps, strictExactGuard, surfWeight);
                }
            }

            int CountInvalidHexes(out double minSigma)
            {
                int bad = 0;
                minSigma = double.MaxValue;
                for (int hid = 0; hid < nh; hid++)
                {
                    var h = hexes[hid];
                    double s = hexRestEdgeLen[hid];
                    bool hexBad = false;
                    for (int c = 0; c < 8; c++)
                    {
                        var ct = SpikeHexMesh.CornerTets[c];
                        Vector3d pa = verts[h[ct[0]]], pb = verts[h[ct[1]]], pc = verts[h[ct[2]]], pd = verts[h[ct[3]]];
                        if (ExactPredicates.Orient3d(pd, pa, pb, pc) <= 0) hexBad = true;
                        Vector3d e0 = (pa - pd) / s, e1 = (pb - pd) / s, e2 = (pc - pd) / s;
                        double d = e0.Dot(e1.Cross(e2));
                        if (d < minSigma) minSigma = d;
                    }
                    Vector3d p0 = verts[h[0]], p1 = verts[h[1]], p2 = verts[h[2]], p3 = verts[h[3]];
                    Vector3d p4 = verts[h[4]], p5 = verts[h[5]], p6 = verts[h[6]], p7 = verts[h[7]];
                    Vector3d x0 = (p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7);
                    Vector3d x1 = (p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5);
                    Vector3d x2 = (p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3);
                    if (ExactPredicates.Orient3d(Vector3d.Zero, x0, x1, x2) <= 0) hexBad = true;
                    double sj = ScaledJacobianPts(p0, p1, p2, p3, p4, p5, p6, p7);
                    if (!double.IsFinite(sj) || sj <= 0.0) hexBad = true;
                    if (hexBad) bad++;
                }
                return bad;
            }

            // Phase 1: Untangle if raw mesh has any invalid hex
            int badStart = CountInvalidHexes(out double minSigStart);
            if (badStart > 0)
            {
                double eps = Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -minSigStart)) * 0.5);
                for (int stage = 0; stage < settings.MaxUntangleStages; stage++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    result.UntangleStagesUsed++;
                    for (int sw = 0; sw < settings.UntangleSweepsPerStage; sw++)
                    {
                        SweepColorLists(intColors, eps, false, 0.0);
                        SweepColorLists(bndColors, eps, false, 0.0);
                    }
                    if (CountInvalidHexes(out double minSigNow) == 0) break;
                    eps = Math.Max(1e-6, Math.Min(eps * 0.5, Math.Sqrt(Math.Max(0.0, -minSigNow)) * 0.25 + 1e-6));
                }
            }

            // Phase 2: Iterative interior-first relaxation + progressive guarded surface/crease/corner snapping
            bool isAllValid = CountInvalidHexes(out _) == 0;
            for (int iter = 0; iter < settings.FitOuterIterations; iter++)
            {
                if (settings.TimedOut != null && settings.TimedOut()) break;
                result.FitIterationsUsed++;

                // Relax interior first so boundary vertices have room to snap cleanly onto features
                double epsSmooth = isAllValid ? 0.0 : 1e-3;
                for (int sw = 0; sw < settings.SmoothSweepsPerIter; sw++)
                    SweepColorLists(intColors, epsSmooth, isAllValid, 0.0);

                bool snapCreases = iter >= 1;
                if (iter == 1) RebuildCornerPins();
                RefreshTargets(snapCreases);

                double blendGoal = iter == 0 ? 0.65 : (iter == 1 ? 0.85 : 1.0);
                double smoothFloor = iter == 0 ? 0.10 : (iter == 1 ? 0.13 : 0.16);
                double creaseFloor = 0.20;

                // Parallel-safe per-color projection onto targets with strict 9-subtet & separate smooth/crease SJ floors
                for (int c = 0; c < numColors; c++)
                {
                    var list = bndColors[c];
                    if (list.Count == 0) continue;
                    void ProjOne(int idx)
                    {
                        int vid = list[idx];
                        Vector3d p = verts[vid];
                        Vector3d goal = p + blendGoal * (bTarget[vid] - p);
                        bool isFeatureSnap = (bTarget[vid] - bSmoothTarget[vid]).LengthSquared > 1e-24;
                        double primaryFloor = isFeatureSnap ? creaseFloor : smoothFloor;
                        double[] alphas = { 1.0, 0.8, 0.6, 0.4, 0.25, 0.12 };
                        foreach (double a in alphas)
                        {
                            Vector3d cand = p + a * (goal - p);
                            if (!isAllValid) { verts[vid] = cand; return; }
                            if (AllIncidentHexesValid(vid, cand, out double candSJ) && candSJ >= primaryFloor)
                            { verts[vid] = cand; return; }
                        }
                        if (!isAllValid) return;

                        Vector3d smoothGoal = p + blendGoal * (bSmoothTarget[vid] - p);
                        if (isFeatureSnap)
                        {
                            foreach (double a in alphas)
                            {
                                Vector3d cand = p + a * (smoothGoal - p);
                                if (AllIncidentHexesValid(vid, cand, out double candSJ) && candSJ >= smoothFloor)
                                { verts[vid] = cand; return; }
                            }
                        }
                        else if (AllIncidentHexesValid(vid, p, out double curSJ) && curSJ < smoothFloor)
                        {
                            foreach (double a in new[] { 0.5, 0.25, 0.1 })
                            {
                                Vector3d cand = p + a * (smoothGoal - p);
                                if (AllIncidentHexesValid(vid, cand, out double candSJ) && candSJ >= curSJ)
                                { verts[vid] = cand; return; }
                            }
                        }
                    }
                    if (useParallel && list.Count >= 32) Parallel.For(0, list.Count, ProjOne);
                    else for (int idx = 0; idx < list.Count; idx++) ProjOne(idx);
                }

                int badNow = CountInvalidHexes(out double minSigNow);
                if (badNow > 0)
                {
                    isAllValid = false;
                    double eps = Math.Max(1e-4, Math.Sqrt(Math.Max(0.0, -minSigNow)) * 0.5);
                    for (int st = 0; st < 4 && badNow > 0; st++)
                    {
                        result.UntangleStagesUsed++;
                        for (int sw = 0; sw < 4; sw++)
                        {
                            SweepColorLists(intColors, eps, false, 0.0);
                            SweepColorLists(bndColors, eps, false, 2.0);
                        }
                        badNow = CountInvalidHexes(out minSigNow);
                        eps *= 0.35;
                    }
                    isAllValid = (badNow == 0);
                }

                // Tangential boundary smoothing so quads distribute smoothly along curves and creases
                if (iter < settings.FitOuterIterations - 1)
                {
                    SweepColorLists(bndColors, isAllValid ? 0.0 : 1e-3, isAllValid, 2.5);
                }
                else
                {
                    for (int sw = 0; sw < 2; sw++)
                        SweepColorLists(intColors, 0.0, true, 0.0);
                }
            }

            // Phase 3: Final untangle rescue if any invalid hex remains
            if (CountInvalidHexes(out double msFinal) > 0)
            {
                double eps = Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -msFinal)) * 0.5);
                for (int st = 0; st < settings.MaxUntangleStages; st++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    result.UntangleStagesUsed++;
                    for (int sw = 0; sw < settings.UntangleSweepsPerStage; sw++)
                    {
                        SweepColorLists(intColors, eps, false, 0.0);
                        SweepColorLists(bndColors, eps, false, 1.5);
                    }
                    if (CountInvalidHexes(out _) == 0) break;
                    eps = Math.Max(1e-7, eps * 0.4);
                }
            }

            // Phase 4: Targeted worst-hex quality polish (lift hexes with SJ < 0.25, keeping boundary on smooth surface)
            bool validEnd = CountInvalidHexes(out _) == 0;
            if (validEnd)
            {
                if (settings.TimedOut == null || !settings.TimedOut())
                    SweepColorLists(intColors, 0.0, true, 0.0);

                for (int pass = 0; pass < 4; pass++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;

                    // Collect vertices belonging to any low-quality hex (SJ < 0.28)
                    var lowV = new HashSet<int>();
                    for (int hid = 0; hid < nh; hid++)
                    {
                        var h = hexes[hid];
                        double sj = ScaledJacobianPts(verts[h[0]], verts[h[1]], verts[h[2]], verts[h[3]],
                                                      verts[h[4]], verts[h[5]], verts[h[6]], verts[h[7]]);
                        if (sj < 0.28)
                            for (int k = 0; k < 8; k++) lowV.Add(h[k]);
                    }
                    if (lowV.Count == 0) break;

                    // Serial canonical-order polish on the tiny worst-hex subset (preserves exact determinism)
                    var lowInt = new List<int>();
                    var lowBnd = new List<int>();
                    foreach (int v in lowV.OrderBy(x => x))
                    {
                        if (isBoundaryVtx[v]) lowBnd.Add(v);
                        else lowInt.Add(v);
                    }
                    for (int isw = 0; isw < 3; isw++)
                        foreach (int v in lowInt) UpdateVertex(v, 0.0, true, 0.0);

                    foreach (int v in lowBnd)
                    {
                        Vector3d pSaved = verts[v];
                        bTarget[v] = ProjectToSurface(pSaved, out _);
                        double dBefore = DistanceToSurface(pSaved);
                        AllIncidentHexesValid(v, pSaved, out double sjBefore);
                        UpdateVertex(v, 0.0, true, 3.5);
                        AllIncidentHexesValid(v, verts[v], out double sjAfter);
                        double dAfter = DistanceToSurface(verts[v]);
                        if (sjAfter <= sjBefore || dAfter > Math.Max(dBefore * 1.15, 0.15 * localEdge[v]))
                            verts[v] = pSaved;
                    }
                    foreach (int v in lowBnd)
                    {
                        Vector3d p = verts[v];
                        Vector3d tgt = bTarget[v];
                        if (!AllIncidentHexesValid(v, p, out double curSJ)) continue;
                        double floor = Math.Max(curSJ, 0.18);
                        foreach (double a in new[] { 1.0, 0.6, 0.3 })
                        {
                            Vector3d cand = p + a * (tgt - p);
                            if (AllIncidentHexesValid(v, cand, out double candSJ) && candSJ >= floor)
                            { verts[v] = cand; break; }
                        }
                    }
                }
                for (int sw = 0; sw < 2; sw++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    SweepColorLists(intColors, 0.0, true, 0.0);
                }

                // Final guarded zero-drift boundary projection pass onto creases/corners/surface
                if (settings.TimedOut == null || !settings.TimedOut())
                {
                    RefreshTargets(true);
                    double[] finalAlphas = { 1.0, 0.75, 0.5, 0.25 };
                    for (int c = 0; c < numColors; c++)
                    {
                        var list = bndColors[c];
                        if (list.Count == 0) continue;
                        void FinalProjOne(int idx)
                        {
                            int vid = list[idx];
                            Vector3d p = verts[vid];
                            if (!AllIncidentHexesValid(vid, p, out double curSJ)) return;
                            Vector3d tgt = bTarget[vid];
                            bool isFeature = (tgt - bSmoothTarget[vid]).LengthSquared > 1e-24;
                            double featFloor = Math.Max(curSJ, isFeature ? 0.20 : 0.16);
                            if ((tgt - p).LengthSquared > 1e-24)
                            {
                                foreach (double a in finalAlphas)
                                {
                                    Vector3d cand = p + a * (tgt - p);
                                    if (AllIncidentHexesValid(vid, cand, out double candSJ) && candSJ >= featFloor)
                                    { verts[vid] = cand; return; }
                                }
                            }
                            Vector3d stgt = bSmoothTarget[vid];
                            double smoothFloorFinal = Math.Max(curSJ, 0.16);
                            if ((stgt - p).LengthSquared > 1e-24)
                            {
                                foreach (double a in finalAlphas)
                                {
                                    Vector3d cand = p + a * (stgt - p);
                                    if (AllIncidentHexesValid(vid, cand, out double candSJ) && candSJ >= smoothFloorFinal)
                                    { verts[vid] = cand; return; }
                                }
                            }
                        }
                        if (useParallel && list.Count >= 32) Parallel.For(0, list.Count, FinalProjOne);
                        else for (int idx = 0; idx < list.Count; idx++) FinalProjOne(idx);
                    }
                }
            }

            double maxSurfDist = 0.0;
            for (int i = 0; i < boundaryVids.Count; i++)
            {
                double d = DistanceToSurface(verts[boundaryVids[i]]);
                if (d > maxSurfDist) maxSurfDist = d;
            }
            result.MaxSurfaceDistance = maxSurfDist;
            result.ValidAfterFit = CountInvalidHexes(out _) == 0;
            return result;
        }

        static double ScaledJacobianPts(in Vector3d p0, in Vector3d p1, in Vector3d p2, in Vector3d p3,
                                        in Vector3d p4, in Vector3d p5, in Vector3d p6, in Vector3d p7)
        {
            static Vector3d N(in Vector3d v) { double l = v.Length; return l > 0.0 ? v / l : v; }
            static double D(in Vector3d a, in Vector3d b, in Vector3d c) => a.Dot(b.Cross(c));

            Vector3d l0 = N(p1 - p0), l1 = N(p2 - p1), l2 = N(p3 - p2), l3 = N(p3 - p0);
            Vector3d l4 = N(p4 - p0), l5 = N(p5 - p1), l6 = N(p6 - p2), l7 = N(p7 - p3);
            Vector3d l8 = N(p5 - p4), l9 = N(p6 - p5), l10 = N(p7 - p6), l11 = N(p7 - p4);
            Vector3d x0 = N((p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7));
            Vector3d x1 = N((p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5));
            Vector3d x2 = N((p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3));

            double msj = D(l0, l3, l4);
            msj = Math.Min(msj, D(l1, -l0, l5));
            msj = Math.Min(msj, D(l2, -l1, l6));
            msj = Math.Min(msj, D(-l3, -l2, l7));
            msj = Math.Min(msj, D(l11, l8, -l4));
            msj = Math.Min(msj, D(-l8, l9, -l5));
            msj = Math.Min(msj, D(-l9, l10, -l6));
            msj = Math.Min(msj, D(-l10, -l11, -l7));
            msj = Math.Min(msj, D(x0, x1, x2));
            return msj > 1.0001 ? -1.0 : msj;
        }

        static bool SolveSym3x3(double a00, double a01, double a02, double a11, double a12, double a22,
                                double b0, double b1, double b2, out Vector3d x)
        {
            double c00 = a11 * a22 - a12 * a12;
            double c01 = a02 * a12 - a01 * a22;
            double c02 = a01 * a12 - a02 * a11;
            double det = a00 * c00 + a01 * c01 + a02 * c02;
            if (!double.IsFinite(det) || Math.Abs(det) <= 1e-24)
            {
                x = Vector3d.Zero;
                return false;
            }
            double invDet = 1.0 / det;
            double c11 = a00 * a22 - a02 * a02;
            double c12 = a01 * a02 - a00 * a12;
            double c22 = a00 * a11 - a01 * a01;
            x = new Vector3d(
                (c00 * b0 + c01 * b1 + c02 * b2) * invDet,
                (c01 * b0 + c11 * b1 + c12 * b2) * invDet,
                (c02 * b0 + c12 * b1 + c22 * b2) * invDet);
            return double.IsFinite(x.x) && double.IsFinite(x.y) && double.IsFinite(x.z);
        }

        static void EvalChi(double det, double eps, out double r, out double chi)
        {
            if (eps <= 0.0)
            {
                r = det;
                chi = det;
                return;
            }
            double a = Math.Abs(det);
            double b = 2.0 * eps;
            double m = a > b ? a : b;
            double sa = a / m;
            double sb = b / m;
            r = m * Math.Sqrt(sa * sa + sb * sb);
            chi = det >= 0.0 ? 0.5 * (det + r) : (2.0 * eps * eps) / (r - det);
        }

        static double EvalTetEnergyOnlyPos(SpikeHexMesh mesh, in TetRef tr, int vid, in Vector3d cand, double restLen, double eps, double theta)
        {
            var h = mesh.Hexes[tr.HexId];
            var ct = SpikeHexMesh.CornerTets[tr.CornerId];
            var vs = mesh.Vertices;
            double invS = 1.0 / restLen;
            int i0 = h[ct[0]], i1 = h[ct[1]], i2 = h[ct[2]], i3 = h[ct[3]];
            Vector3d po = i3 == vid ? cand : vs[i3];
            Vector3d e0 = ((i0 == vid ? cand : vs[i0]) - po) * invS;
            Vector3d e1 = ((i1 == vid ? cand : vs[i1]) - po) * invS;
            Vector3d e2 = ((i2 == vid ? cand : vs[i2]) - po) * invS;

            double det = e0.Dot(e1.Cross(e2));
            if (eps <= 0.0 && det <= 0.0) return double.PositiveInfinity;
            EvalChi(det, eps, out _, out double chi);
            if (chi <= 1e-30) return double.PositiveInfinity;

            double frob2 = e0.LengthSquared + e1.LengthSquared + e2.LengthSquared;
            double cb = Math.Cbrt(chi);
            double chi23 = cb * cb;
            return theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) / (2.0 * chi));
        }

        static void EvalTetEnergyGradHess(SpikeHexMesh mesh, in TetRef tr, double restLen, double eps, double theta,
                                          out double energy, out Vector3d grad,
                                          out double h00, out double h01, out double h02,
                                          out double h11, out double h12, out double h22)
        {
            var h = mesh.Hexes[tr.HexId];
            var ct = SpikeHexMesh.CornerTets[tr.CornerId];
            var vs = mesh.Vertices;
            double invS = 1.0 / restLen;
            Vector3d po = vs[h[ct[3]]];
            Vector3d e0 = (vs[h[ct[0]]] - po) * invS;
            Vector3d e1 = (vs[h[ct[1]]] - po) * invS;
            Vector3d e2 = (vs[h[ct[2]]] - po) * invS;

            Vector3d c0 = e1.Cross(e2);
            Vector3d c1 = e2.Cross(e0);
            Vector3d c2 = e0.Cross(e1);
            double det = e0.Dot(c0);

            if (eps <= 0.0 && det <= 0.0)
            {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }

            EvalChi(det, eps, out double r, out double chi);
            if (chi <= 1e-30)
            {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                h00 = h11 = h22 = 1.0;
                h01 = h02 = h12 = 0.0;
                return;
            }
            double dchi_dd = eps <= 0.0 ? 1.0 : (chi / r);

            double frob2 = e0.LengthSquared + e1.LengthSquared + e2.LengthSquared;
            double cb = Math.Cbrt(chi);
            double chi23 = cb * cb;
            double invChi = 1.0 / chi;
            energy = theta * (frob2 / (3.0 * chi23)) + (1.0 - theta) * ((1.0 + det * det) * 0.5 * invChi);

            double dE_dF = theta / (3.0 * chi23);
            double dE_dd =
                theta * (-(2.0 / 9.0) * frob2 * invChi / chi23 * dchi_dd)
                + (1.0 - theta) * (det * invChi - (1.0 + det * det) * 0.5 * invChi * invChi * dchi_dd);

            Vector3d g0 = (2.0 * dE_dF * e0 + dE_dd * c0) * invS;
            Vector3d g1 = (2.0 * dE_dF * e1 + dE_dd * c1) * invS;
            Vector3d g2 = (2.0 * dE_dF * e2 + dE_dd * c2) * invS;

            Vector3d cj;
            double scaleFactor;
            switch (tr.Role)
            {
                case 0: grad = g0; cj = c0; scaleFactor = 1.0; break;
                case 1: grad = g1; cj = c1; scaleFactor = 1.0; break;
                case 2: grad = g2; cj = c2; scaleFactor = 1.0; break;
                default: grad = -(g0 + g1 + g2); cj = -(c0 + c1 + c2); scaleFactor = 3.0; break;
            }

            double invS2 = invS * invS;
            double iso = 2.0 * dE_dF * scaleFactor * invS2;
            double d2E_dd2 =
                theta * ((10.0 / 27.0) * frob2 * invChi * invChi / chi23 * dchi_dd * dchi_dd)
                + (1.0 - theta) * (invChi + (1.0 + det * det) * invChi * invChi * invChi * dchi_dd * dchi_dd);
            double gn = Math.Max(0.0, d2E_dd2) * invS2;

            h00 = iso + gn * cj.x * cj.x;
            h01 = gn * cj.x * cj.y;
            h02 = gn * cj.x * cj.z;
            h11 = iso + gn * cj.y * cj.y;
            h12 = gn * cj.y * cj.z;
            h22 = iso + gn * cj.z * cj.z;
        }
    }
}
