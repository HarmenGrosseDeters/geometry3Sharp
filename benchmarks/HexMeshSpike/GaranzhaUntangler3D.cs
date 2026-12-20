// 3D regularized barrier untangler and quality/surface/crease fitter.
// Implemented from:
//   Garanzha, Kaporin, Kudryavtseva, Protais, Ray, Sokolov (2021),
//   "Foldover-free maps in 50 lines of code", ACM Transactions on Graphics 40(4).
// Uses exact ExactPredicates.Orient3d guards on all 8 corner tets per hex.

using System;
using System.Collections.Generic;
using g3;
using gs;

namespace HexMeshSpike
{
    public sealed class FitterSettings
    {
        public int MaxUntangleStages = 12;
        public int UntangleSweepsPerStage = 6;
        public int FitOuterIterations = 10;
        public int SmoothSweepsPerIter = 4;
        public double ShapeWeight = 0.85;
        public double CreaseAngleDeg = 35.0;
        public double SurfacePullWeight = 0.5;
        public Func<bool> TimedOut;
    }

    public sealed class FitterResult
    {
        public bool ValidAfterFit;
        public int UntangleStagesUsed;
        public int FitIterationsUsed;
        public double MaxSurfaceDistance;
        public int CreaseVerticesSnapped;
    }

    public static class GaranzhaUntangler3D
    {
        struct TetRef
        {
            public int HexId;
            public int CornerId;
            public int Role; // 0=a, 1=b, 2=c, 3=o
        }

        sealed class CreaseIndex
        {
            public readonly List<(Vector3d a, Vector3d b)> Segments = new List<(Vector3d a, Vector3d b)>();
            public readonly DMeshAABBTree3 Tree;
            public readonly List<int> CreaseEdgeIds = new List<int>();
            public readonly DMesh3 SourceMesh;

            // Simple spatial grid hash for fast nearest crease segment lookup
            readonly double _cellSize;
            readonly Dictionary<(int, int, int), List<int>> _grid = new Dictionary<(int, int, int), List<int>>();

            public CreaseIndex(DMesh3 mesh, DMeshAABBTree3 tree, double creaseAngleDeg, double diag)
            {
                SourceMesh = mesh;
                Tree = tree;
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDeg };
                topo.Compute();
                foreach (int eid in topo.CreaseEdges)
                {
                    var ev = mesh.GetEdgeV(eid);
                    Segments.Add((mesh.GetVertex(ev.a), mesh.GetVertex(ev.b)));
                    CreaseEdgeIds.Add(eid);
                }

                _cellSize = Math.Max(diag * 0.04, 1e-12);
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
                        if (!_grid.TryGetValue(key, out var list))
                        {
                            list = new List<int>();
                            _grid[key] = list;
                        }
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
                var seen = new HashSet<int>();
                double bestSq = maxDist * maxDist;
                bool found = false;
                for (int x = cx - r; x <= cx + r; x++)
                for (int y = cy - r; y <= cy + r; y++)
                for (int z = cz - r; z <= cz + r; z++)
                {
                    if (!_grid.TryGetValue((x, y, z), out var list)) continue;
                    foreach (int si in list)
                    {
                        if (!seen.Add(si)) continue;
                        var (a, b) = Segments[si];
                        Vector3d q = ClosestPointOnSegment(p, a, b);
                        double dsq = (q - p).LengthSquared;
                        if (dsq < bestSq)
                        {
                            bestSq = dsq;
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

            // Build incidence from vertices to hex corner tets
            var vtxTets = new List<TetRef>[nv];
            for (int i = 0; i < nv; i++) vtxTets[i] = new List<TetRef>(8);
            var isBoundaryVtx = new bool[nv];
            var vtxBoundaryNeighbors = new List<int>[nv];
            var vtxAllNeighbors = new HashSet<int>[nv];
            for (int i = 0; i < nv; i++) vtxAllNeighbors[i] = new HashSet<int>();

            var faceCounts = new Dictionary<QuadKey, int>();
            for (int hid = 0; hid < nh; hid++)
            {
                var h = hexMesh.Hexes[hid];
                for (int c = 0; c < 8; c++)
                {
                    var ct = SpikeHexMesh.CornerTets[c];
                    vtxTets[h[ct[0]]].Add(new TetRef { HexId = hid, CornerId = c, Role = 0 });
                    vtxTets[h[ct[1]]].Add(new TetRef { HexId = hid, CornerId = c, Role = 1 });
                    vtxTets[h[ct[2]]].Add(new TetRef { HexId = hid, CornerId = c, Role = 2 });
                    vtxTets[h[ct[3]]].Add(new TetRef { HexId = hid, CornerId = c, Role = 3 });
                }
                for (int e = 0; e < 12; e++)
                {
                    var le = SpikeHexMesh.LocalEdges[e];
                    int a = h[le[0]], b = h[le[1]];
                    vtxAllNeighbors[a].Add(b);
                    vtxAllNeighbors[b].Add(a);
                }
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    faceCounts[fk] = faceCounts.TryGetValue(fk, out int cnt) ? cnt + 1 : 1;
                }
            }

            var bEdgeSet = new HashSet<EdgeKey>();
            var vtxBQuads = new List<int[]>[nv];
            for (int hid = 0; hid < nh; hid++)
            {
                var h = hexMesh.Hexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faceCounts[fk] != 1) continue;
                    var q = new[] { h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]] };
                    for (int k = 0; k < 4; k++)
                    {
                        int u = q[k], v = q[(k + 1) & 3];
                        isBoundaryVtx[u] = true;
                        bEdgeSet.Add(new EdgeKey(u, v));
                        vtxBQuads[u] ??= new List<int[]>(4);
                        vtxBQuads[u].Add(q);
                    }
                }
            }
            foreach (var ek in bEdgeSet)
            {
                vtxBoundaryNeighbors[ek.A] ??= new List<int>(4);
                vtxBoundaryNeighbors[ek.B] ??= new List<int>(4);
                vtxBoundaryNeighbors[ek.A].Add(ek.B);
                vtxBoundaryNeighbors[ek.B].Add(ek.A);
            }

            var boundaryVids = new List<int>();
            var interiorVids = new List<int>();
            for (int i = 0; i < nv; i++)
            {
                if (vtxTets[i].Count == 0) continue;
                if (isBoundaryVtx[i]) boundaryVids.Add(i);
                else interiorVids.Add(i);
            }

            // Compute local edge length per vertex for clamping and crease search
            var localEdge = new double[nv];
            for (int i = 0; i < nv; i++)
            {
                double minLen = double.MaxValue;
                foreach (int nb in vtxAllNeighbors[i])
                {
                    double len = (hexMesh.Vertices[nb] - hexMesh.Vertices[i]).Length;
                    if (len > 0 && len < minLen) minLen = len;
                }
                localEdge[i] = minLen < double.MaxValue ? minLen : targetDiag * 0.05;
            }

            // Helper: nearest point on target surface
            Vector3d ProjectToSurface(in Vector3d p)
            {
                int tid = targetTree.FindNearestTriangle(p, out double distSq);
                if (tid == DMesh3.InvalidID) return p;
                Vector3d v0 = default, v1 = default, v2 = default;
                targetTree.Mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                var tri = new Triangle3d(v0, v1, v2);
                var q = new DistPoint3Triangle3(p, tri).Compute();
                return q.TriangleClosest;
            }

            double DistanceToSurface(in Vector3d p)
            {
                int tid = targetTree.FindNearestTriangle(p, out double distSq);
                return tid == DMesh3.InvalidID ? 0.0 : Math.Sqrt(Math.Max(0.0, distSq));
            }

            bool AllIncidentTetsPositive(int vid, in Vector3d pos)
            {
                Vector3d saved = hexMesh.Vertices[vid];
                hexMesh.Vertices[vid] = pos;
                bool ok = true;
                var list = vtxTets[vid];
                for (int i = 0; i < list.Count; i++)
                {
                    var tr = list[i];
                    var h = hexMesh.Hexes[tr.HexId];
                    var ct = SpikeHexMesh.CornerTets[tr.CornerId];
                    Vector3d pa = hexMesh.Vertices[h[ct[0]]];
                    Vector3d pb = hexMesh.Vertices[h[ct[1]]];
                    Vector3d pc = hexMesh.Vertices[h[ct[2]]];
                    Vector3d pd = hexMesh.Vertices[h[ct[3]]];
                    if (ExactPredicates.Orient3d(pd, pa, pb, pc) <= 0)
                    {
                        ok = false;
                        break;
                    }
                }
                hexMesh.Vertices[vid] = saved;
                return ok;
            }

            double MinScaledTetDet(int vid, in Vector3d pos)
            {
                Vector3d saved = hexMesh.Vertices[vid];
                hexMesh.Vertices[vid] = pos;
                double minDet = double.MaxValue;
                var list = vtxTets[vid];
                for (int i = 0; i < list.Count; i++)
                {
                    var tr = list[i];
                    var h = hexMesh.Hexes[tr.HexId];
                    var ct = SpikeHexMesh.CornerTets[tr.CornerId];
                    double s = hexRestEdgeLen[tr.HexId];
                    Vector3d e0 = (hexMesh.Vertices[h[ct[0]]] - hexMesh.Vertices[h[ct[3]]]) / s;
                    Vector3d e1 = (hexMesh.Vertices[h[ct[1]]] - hexMesh.Vertices[h[ct[3]]]) / s;
                    Vector3d e2 = (hexMesh.Vertices[h[ct[2]]] - hexMesh.Vertices[h[ct[3]]]) / s;
                    double d = e0.Dot(e1.Cross(e2));
                    if (d < minDet) minDet = d;
                }
                hexMesh.Vertices[vid] = saved;
                return minDet;
            }

            // Detect sharp boundary vertices on the hex skin (dihedral > creaseAngle) to attract to input creases
            var creaseIndex = new CreaseIndex(targetSurface, targetTree, settings.CreaseAngleDeg, targetDiag);
            var isHexCreaseVtx = new bool[nv];
            if (creaseIndex.Segments.Count > 0)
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
                        Vector3d n = (hexMesh.Vertices[q[1]] - hexMesh.Vertices[q[0]])
                            .Cross(hexMesh.Vertices[q[2]] - hexMesh.Vertices[q[0]]);
                        double nl = n.Length;
                        norms[i] = nl > 0 ? n / nl : Vector3d.AxisZ;
                    }
                    for (int i = 0; i < norms.Length && !sharp; i++)
                        for (int j = i + 1; j < norms.Length; j++)
                            if (norms[i].Dot(norms[j]) < cosThresh) { sharp = true; break; }
                    isHexCreaseVtx[vid] = sharp;
                }
            }

            // Precompute current target position per boundary vertex (updated each outer iteration)
            var bTarget = new Dictionary<int, Vector3d>(boundaryVids.Count);
            void RefreshTargets(bool includeCreases)
            {
                int snapped = 0;
                foreach (int vid in boundaryVids)
                {
                    Vector3d p = hexMesh.Vertices[vid];
                    Vector3d sp = ProjectToSurface(p);
                    if (includeCreases && isHexCreaseVtx[vid] &&
                        creaseIndex.FindNearestCreasePoint(sp, localEdge[vid] * 0.75, out Vector3d cp, out _))
                    {
                        // Only snap if close to the surface projection (avoid pulling far across thin features)
                        if ((cp - sp).Length <= localEdge[vid] * 0.65)
                        {
                            bTarget[vid] = cp;
                            snapped++;
                            continue;
                        }
                    }
                    bTarget[vid] = sp;
                }
                result.CreaseVerticesSnapped = snapped;
            }

            // Smooth + surface-pull vertex update using Garanzha (2021) regularized barrier energy
            void SweepVertices(List<int> vids, double eps, bool strictExactGuard, double surfWeight, bool projectAfter)
            {
                double theta = settings.ShapeWeight;
                foreach (int vid in vids)
                {
                    var tets = vtxTets[vid];
                    if (tets.Count == 0) continue;

                    Vector3d p = hexMesh.Vertices[vid];
                    double curE = 0.0;
                    Vector3d grad = Vector3d.Zero;
                    double hessDiag = 0.0;

                    for (int i = 0; i < tets.Count; i++)
                    {
                        EvalTetEnergyAndGrad(hexMesh, tets[i], hexRestEdgeLen[tets[i].HexId], eps, theta,
                            out double eTet, out Vector3d gTet, out double hTet);
                        curE += eTet;
                        grad += gTet;
                        hessDiag += hTet;
                    }

                    if (surfWeight > 0.0 && bTarget.TryGetValue(vid, out Vector3d tgt))
                    {
                        double invS2 = 1.0 / (localEdge[vid] * localEdge[vid] + 1e-30);
                        Vector3d diff = p - tgt;
                        curE += 0.5 * surfWeight * diff.LengthSquared * invS2;
                        grad += surfWeight * diff * invS2;
                        hessDiag += surfWeight * invS2;
                    }

                    double gLen = grad.Length;
                    if (!double.IsFinite(gLen) || gLen <= 1e-14 || !double.IsFinite(hessDiag) || hessDiag <= 1e-14)
                        continue;

                    Vector3d step = -grad / hessDiag;
                    double maxMove = 0.45 * localEdge[vid];
                    double sLen = step.Length;
                    if (sLen > maxMove) step *= (maxMove / sLen);

                    double alpha = 1.0;
                    bool accepted = false;
                    for (int ls = 0; ls < 8; ls++)
                    {
                        Vector3d cand = p + alpha * step;
                        if (projectAfter && isBoundaryVtx[vid])
                            cand = bTarget.TryGetValue(vid, out Vector3d t) ? (0.5 * cand + 0.5 * t) : cand;

                        if (!double.IsFinite(cand.x) || !double.IsFinite(cand.y) || !double.IsFinite(cand.z))
                        {
                            alpha *= 0.5;
                            continue;
                        }
                        if (strictExactGuard && !AllIncidentTetsPositive(vid, cand))
                        {
                            alpha *= 0.5;
                            continue;
                        }

                        // Evaluate candidate energy
                        hexMesh.Vertices[vid] = cand;
                        double newE = 0.0;
                        bool ok = true;
                        for (int i = 0; i < tets.Count; i++)
                        {
                            double eTet = EvalTetEnergyOnly(hexMesh, tets[i], hexRestEdgeLen[tets[i].HexId], eps, theta);
                            if (!double.IsFinite(eTet)) { ok = false; break; }
                            newE += eTet;
                        }
                        if (ok && surfWeight > 0.0 && bTarget.TryGetValue(vid, out Vector3d t2))
                        {
                            double invS2 = 1.0 / (localEdge[vid] * localEdge[vid] + 1e-30);
                            newE += 0.5 * surfWeight * (cand - t2).LengthSquared * invS2;
                        }

                        if (ok && newE <= curE + 1e-12)
                        {
                            accepted = true;
                            break;
                        }
                        hexMesh.Vertices[vid] = p;
                        alpha *= 0.5;
                    }
                    if (!accepted) hexMesh.Vertices[vid] = p;
                }
            }

            int CountInvalidCorners(out double minSigma)
            {
                int bad = 0;
                minSigma = double.MaxValue;
                for (int hid = 0; hid < nh; hid++)
                {
                    var h = hexMesh.Hexes[hid];
                    double s = hexRestEdgeLen[hid];
                    for (int c = 0; c < 8; c++)
                    {
                        var ct = SpikeHexMesh.CornerTets[c];
                        Vector3d pa = hexMesh.Vertices[h[ct[0]]];
                        Vector3d pb = hexMesh.Vertices[h[ct[1]]];
                        Vector3d pc = hexMesh.Vertices[h[ct[2]]];
                        Vector3d pd = hexMesh.Vertices[h[ct[3]]];
                        int o = ExactPredicates.Orient3d(pd, pa, pb, pc);
                        if (o <= 0) bad++;
                        Vector3d e0 = (pa - pd) / s, e1 = (pb - pd) / s, e2 = (pc - pd) / s;
                        double d = e0.Dot(e1.Cross(e2));
                        if (d < minSigma) minSigma = d;
                    }
                }
                return bad;
            }

            // Phase 1: Softly pull boundary vertices toward the target surface in progressive steps,
            // interleaved with interior + boundary Garanzha barrier smoothing.
            // Using progressive steps prevents deep inversions when dual hexes lie across curved faces.
            int badStart = CountInvalidCorners(out double minSigStart);
            if (badStart > 0)
            {
                // Untangle raw mesh first (rare, e.g. from pinched/warped transition geometry)
                double eps = Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -minSigStart)) * 0.5);
                for (int stage = 0; stage < settings.MaxUntangleStages; stage++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    result.UntangleStagesUsed++;
                    for (int sw = 0; sw < settings.UntangleSweepsPerStage; sw++)
                    {
                        SweepVertices(interiorVids, eps, strictExactGuard: false, surfWeight: 0.0, projectAfter: false);
                        SweepVertices(boundaryVids, eps, strictExactGuard: false, surfWeight: 0.0, projectAfter: false);
                    }
                    int badNow = CountInvalidCorners(out double minSigNow);
                    if (badNow == 0) break;
                    eps = Math.Max(1e-6, Math.Min(eps * 0.5, Math.Sqrt(Math.Max(0.0, -minSigNow)) * 0.25 + 1e-6));
                }
            }

            // Phase 2: Iterative boundary projection + crease snapping + exact-guarded Garanzha smoothing
            bool isAllValid = CountInvalidCorners(out _) == 0;
            for (int iter = 0; iter < settings.FitOuterIterations; iter++)
            {
                if (settings.TimedOut != null && settings.TimedOut()) break;
                result.FitIterationsUsed++;
                bool snapCreases = iter >= 1;
                RefreshTargets(snapCreases);

                // Direct guarded projection pass (attempts full snap, falls back to 0.75, 0.5, 0.25, 0.1)
                double blendTarget = (iter < 2) ? 0.65 : 1.0;
                foreach (int vid in boundaryVids)
                {
                    Vector3d p = hexMesh.Vertices[vid];
                    Vector3d tgt = bTarget[vid];
                    Vector3d goal = p + blendTarget * (tgt - p);
                    double[] alphas = { 1.0, 0.7, 0.45, 0.25, 0.1 };
                    foreach (double a in alphas)
                    {
                        Vector3d cand = p + a * (goal - p);
                        if (!isAllValid || AllIncidentTetsPositive(vid, cand))
                        {
                            // Avoid dropping quality catastrophically during early passes
                            if (isAllValid && iter < settings.FitOuterIterations - 2)
                            {
                                double minD = MinScaledTetDet(vid, cand);
                                if (minD <= 0.01) continue;
                            }
                            hexMesh.Vertices[vid] = cand;
                            break;
                        }
                    }
                }

                // If any step introduced inversions (only possible if isAllValid was false), run barrier untangle
                int badNow = CountInvalidCorners(out double minSigNow);
                if (badNow > 0)
                {
                    isAllValid = false;
                    double eps = Math.Max(1e-4, Math.Sqrt(Math.Max(0.0, -minSigNow)) * 0.5);
                    for (int st = 0; st < 4 && badNow > 0; st++)
                    {
                        result.UntangleStagesUsed++;
                        for (int sw = 0; sw < 4; sw++)
                        {
                            SweepVertices(interiorVids, eps, false, 0.0, false);
                            SweepVertices(boundaryVids, eps, false, 2.0, false);
                        }
                        badNow = CountInvalidCorners(out minSigNow);
                        eps *= 0.35;
                    }
                    isAllValid = (badNow == 0);
                }

                // Relax interior vertices freely (strictly exact-guarded once valid)
                double epsSmooth = isAllValid ? 0.0 : 1e-3;
                for (int sw = 0; sw < settings.SmoothSweepsPerIter; sw++)
                {
                    SweepVertices(interiorVids, epsSmooth, isAllValid, 0.0, false);
                }

                // Tangential boundary smoothing with moderate surface attraction so quads spread evenly
                if (iter < settings.FitOuterIterations - 1)
                {
                    double swWeight = 2.0;
                    SweepVertices(boundaryVids, epsSmooth, isAllValid, swWeight, false);
                    // Re-project moved boundary vertices onto surface while protecting positive/decent corner dets
                    RefreshTargets(snapCreases);
                    double minDetFloor = (iter < settings.FitOuterIterations - 3) ? 0.05 : 0.02;
                    foreach (int vid in boundaryVids)
                    {
                        Vector3d p = hexMesh.Vertices[vid];
                        Vector3d tgt = bTarget[vid];
                        double[] alphas = { 1.0, 0.75, 0.5, 0.25, 0.1 };
                        foreach (double a in alphas)
                        {
                            Vector3d cand = p + a * (tgt - p);
                            if (!isAllValid)
                            {
                                hexMesh.Vertices[vid] = cand;
                                break;
                            }
                            if (!AllIncidentTetsPositive(vid, cand)) continue;
                            double curMin = MinScaledTetDet(vid, p);
                            double candMin = MinScaledTetDet(vid, cand);
                            if (candMin >= minDetFloor || candMin >= curMin * 0.85)
                            {
                                hexMesh.Vertices[vid] = cand;
                                break;
                            }
                        }
                    }
                }
            }

            // Phase 3: Final strict quality optimization on interior vertices + final untangle rescue if needed
            if (CountInvalidCorners(out double msFinal) > 0)
            {
                double eps = Math.Max(1e-3, Math.Sqrt(Math.Max(0.0, -msFinal)) * 0.5);
                for (int st = 0; st < settings.MaxUntangleStages; st++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    result.UntangleStagesUsed++;
                    for (int sw = 0; sw < settings.UntangleSweepsPerStage; sw++)
                    {
                        SweepVertices(interiorVids, eps, false, 0.0, false);
                        SweepVertices(boundaryVids, eps, false, 1.5, false);
                    }
                    int b = CountInvalidCorners(out double ms);
                    if (b == 0) break;
                    eps = Math.Max(1e-7, eps * 0.4);
                }
            }

            // Final exact-guarded quality polish: lift worst corners by alternating interior & tangential boundary sweeps
            bool validEnd = CountInvalidCorners(out _) == 0;
            if (validEnd)
            {
                for (int pass = 0; pass < 3; pass++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    SweepVertices(interiorVids, 0.0, true, 0.0, false);
                    RefreshTargets(true);
                    SweepVertices(boundaryVids, 0.0, true, 4.0, false);
                    foreach (int vid in boundaryVids)
                    {
                        Vector3d p = hexMesh.Vertices[vid];
                        Vector3d tgt = bTarget[vid];
                        double curMin = MinScaledTetDet(vid, p);
                        double[] alphas = { 1.0, 0.5, 0.25 };
                        foreach (double a in alphas)
                        {
                            Vector3d cand = p + a * (tgt - p);
                            if (AllIncidentTetsPositive(vid, cand) && MinScaledTetDet(vid, cand) >= Math.Min(curMin, 0.12))
                            {
                                hexMesh.Vertices[vid] = cand;
                                break;
                            }
                        }
                    }
                }
                for (int sw = 0; sw < 4; sw++)
                {
                    if (settings.TimedOut != null && settings.TimedOut()) break;
                    SweepVertices(interiorVids, 0.0, true, 0.0, false);
                }
            }

            double maxSurfDist = 0.0;
            foreach (int vid in boundaryVids)
            {
                double d = DistanceToSurface(hexMesh.Vertices[vid]);
                if (d > maxSurfDist) maxSurfDist = d;
            }
            result.MaxSurfaceDistance = maxSurfDist;
            result.ValidAfterFit = CountInvalidCorners(out _) == 0;
            return result;
        }

        static double EvalTetEnergyOnly(SpikeHexMesh mesh, in TetRef tr, double restLen, double eps, double theta)
        {
            var h = mesh.Hexes[tr.HexId];
            var ct = SpikeHexMesh.CornerTets[tr.CornerId];
            double invS = 1.0 / restLen;
            Vector3d po = mesh.Vertices[h[ct[3]]];
            Vector3d e0 = (mesh.Vertices[h[ct[0]]] - po) * invS;
            Vector3d e1 = (mesh.Vertices[h[ct[1]]] - po) * invS;
            Vector3d e2 = (mesh.Vertices[h[ct[2]]] - po) * invS;

            double det = e0.Dot(e1.Cross(e2));
            if (eps <= 0.0 && det <= 0.0) return double.PositiveInfinity;
            double chi = (eps <= 0.0) ? det : 0.5 * (det + Math.Sqrt(det * det + 4.0 * eps * eps));
            if (chi <= 1e-30) return double.PositiveInfinity;

            double frob2 = e0.LengthSquared + e1.LengthSquared + e2.LengthSquared;
            double chi23 = Math.Pow(chi, 2.0 / 3.0);
            double fShape = frob2 / (3.0 * chi23);
            double fVol = (1.0 + det * det) / (2.0 * chi);
            return theta * fShape + (1.0 - theta) * fVol;
        }

        static void EvalTetEnergyAndGrad(SpikeHexMesh mesh, in TetRef tr, double restLen, double eps, double theta,
                                         out double energy, out Vector3d grad, out double hessDiag)
        {
            var h = mesh.Hexes[tr.HexId];
            var ct = SpikeHexMesh.CornerTets[tr.CornerId];
            double invS = 1.0 / restLen;
            Vector3d po = mesh.Vertices[h[ct[3]]];
            Vector3d e0 = (mesh.Vertices[h[ct[0]]] - po) * invS;
            Vector3d e1 = (mesh.Vertices[h[ct[1]]] - po) * invS;
            Vector3d e2 = (mesh.Vertices[h[ct[2]]] - po) * invS;

            Vector3d c0 = e1.Cross(e2);
            Vector3d c1 = e2.Cross(e0);
            Vector3d c2 = e0.Cross(e1);
            double det = e0.Dot(c0);

            if (eps <= 0.0 && det <= 0.0)
            {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                hessDiag = 1.0;
                return;
            }

            double r = (eps <= 0.0) ? det : Math.Sqrt(det * det + 4.0 * eps * eps);
            double chi = (eps <= 0.0) ? det : 0.5 * (det + r);
            if (chi <= 1e-30)
            {
                energy = double.PositiveInfinity;
                grad = Vector3d.Zero;
                hessDiag = 1.0;
                return;
            }
            double dchi_dd = (eps <= 0.0) ? 1.0 : (chi / r);

            double frob2 = e0.LengthSquared + e1.LengthSquared + e2.LengthSquared;
            double chi23 = Math.Pow(chi, 2.0 / 3.0);
            double fShape = frob2 / (3.0 * chi23);
            double fVol = (1.0 + det * det) / (2.0 * chi);
            energy = theta * fShape + (1.0 - theta) * fVol;

            double dE_dF = theta / (3.0 * chi23);
            double dE_dd =
                theta * (-(2.0 / 9.0) * frob2 / (chi23 * chi) * dchi_dd)
                + (1.0 - theta) * (det / chi - (1.0 + det * det) / (2.0 * chi * chi) * dchi_dd);

            Vector3d g0 = (2.0 * dE_dF * e0 + dE_dd * c0) * invS;
            Vector3d g1 = (2.0 * dE_dF * e1 + dE_dd * c1) * invS;
            Vector3d g2 = (2.0 * dE_dF * e2 + dE_dd * c2) * invS;

            grad = tr.Role switch
            {
                0 => g0,
                1 => g1,
                2 => g2,
                _ => -(g0 + g1 + g2),
            };

            // Positive-definite diagonal Hessian approximation (Laplacian + Gauss-Newton barrier curvature)
            double scaleFactor = (tr.Role == 3) ? 3.0 : 1.0;
            double cNorm2 = tr.Role switch
            {
                0 => c0.LengthSquared,
                1 => c1.LengthSquared,
                2 => c2.LengthSquared,
                _ => (c0 + c1 + c2).LengthSquared,
            };
            double d2E_dd2 =
                theta * ((10.0 / 27.0) * frob2 / (chi23 * chi * chi) * dchi_dd * dchi_dd)
                + (1.0 - theta) * (1.0 / chi + (1.0 + det * det) / (chi * chi * chi) * dchi_dd * dchi_dd);
            hessDiag = Math.Max(0.0, 2.0 * dE_dF * scaleFactor * invS * invS + Math.Max(0.0, d2E_dd2) * cNorm2 * invS * invS);
        }
    }
}
