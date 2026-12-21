// Option B: Adaptive strongly-balanced, paired octree-dual all-hex mesher.
// Stage 0 Round 2 standalone spike (zero library changes).
// Inward pillowing ported from mlivesu/cinolib (include/cinolib/padding.cpp, MIT License,
// commit b042a267eb4d9da309e836cdad9c969cd674734d).
//
// Copyright(C) 2016: Marco Livesu (MIT License)
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NON INFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

namespace HexMeshSpike
{
    public enum HexMeshStatus
    {
        Success,
        NotCleanInput,
        DualizationFailed,
        ManifoldRepairFailed,
        TopologyMismatch,
        HexBudgetExceeded,
        UntangleFailed,
        OracleFailed,
        Timeout,
    }

    public sealed class OctreeDualOptions
    {
        public int MaxOctreeDepth = 9;
        public int BaseDepth = 3;
        public int SurfaceDepth = 5;
        public bool UniformGrid = false;
        public int UniformCellsPerAxis = 4;
        public int MaxHexes = 250_000;
        public double TimeoutSeconds = 60.0;
        public bool AllowDepthRetry = true;
        public bool EnableFitting = true;
        public bool ForcePillow = false;
        public bool DebugLog = false;
        public bool AdaptiveErrorRefine = false;
        public double AdaptiveErrorThreshold = 0.005;
        public int AdaptiveMaxRounds = 3;
        public int AdaptiveMaxHexes = 60_000;
        public int AdaptiveMaxDepth = 8;
        public int HardFinalHexCap = 0;
        public Func<SpikeHexMesh, DMesh3, double, Func<double>, (bool valid, int folds, double minSJ, double hdPct, bool timedOut, Vector3d worstPt, Vector3d worstClosest)> AdaptiveFitter = null;
    }

    public sealed class OctreeDualResult
    {
        public HexMeshStatus Status;
        public string Reason = "";
        public SpikeHexMesh HexMesh;
        public HexQualityReport Quality;
        public SurfaceTopologyStats InputTopo;
        public double InputVolume;
        public double HexVolume;
        public double RelVolumeError;
        public double HausdorffDist;
        public double HausdorffRelDiag;
        public double WallSeconds;
        public int DepthUsed;
        public int OctreeLeaves;
        public int SchemesInstalled;
        public int NonHexDualCells;
        public bool Pillowed;
        public bool FitValid;
        public int UntangleStages;
        public int FitIterations;
        public int CreaseVerticesSnapped;
        public string OracleReason;
        public double Diagonal;
        public double PrepBvhMs;
        public double PrepSurfaceSamplingMs;
        public double PrepOctreeMs;
    }

    sealed class PrepPhaseTimings
    {
        public double BvhMs;
        public double SamplingMs;
    }

    public sealed class OctreeNode
    {
        public int X, Y, Z;
        public int Size;
        public int Depth;
        public int ParentId = -1;
        public int ChildIdx = -1;
        public int[] Children;
        public int[] Tris;
        public bool NearSurface;
        public bool IsLeaf => Children == null;
    }

    public static class OctreeDualMesher
    {
        sealed class TriFeatureCache
        {
            public readonly int[] TriIds;
            public readonly Vector3d[] Min;
            public readonly Vector3d[] Max;
            public readonly Vector3d[] Normal;
            public readonly Vector3d[] Centroid;
            public readonly int[] V0, V1, V2;
            public readonly bool[] HasCrease;
            public readonly bool[] HasCorner;
            public readonly int NumCreaseEdges;

            public TriFeatureCache(DMesh3 mesh, double creaseAngleDeg = 30.0)
            {
                var topo = new MeshTopology(mesh) { CreaseAngle = creaseAngleDeg };
                topo.Compute();
                NumCreaseEdges = topo.CreaseEdges.Count;

                // Identify crease vertices and sharp corners (>=3 incident crease edges or bend < 145 deg)
                var vtxCreaseNeighbors = new Dictionary<int, List<int>>();
                foreach (int eid in topo.CreaseEdges)
                {
                    var ev = mesh.GetEdgeV(eid);
                    if (!vtxCreaseNeighbors.TryGetValue(ev.a, out var la)) vtxCreaseNeighbors[ev.a] = la = new List<int>(2);
                    la.Add(ev.b);
                    if (!vtxCreaseNeighbors.TryGetValue(ev.b, out var lb)) vtxCreaseNeighbors[ev.b] = lb = new List<int>(2);
                    lb.Add(ev.a);
                }

                var cornerVerts = new HashSet<int>();
                double cosCorner = Math.Cos(145.0 * Math.PI / 180.0); // bent sharper than 145 deg
                foreach (var kv in vtxCreaseNeighbors)
                {
                    if (kv.Value.Count != 2) { cornerVerts.Add(kv.Key); continue; }
                    Vector3d p = mesh.GetVertex(kv.Key);
                    Vector3d d0 = (mesh.GetVertex(kv.Value[0]) - p).Normalized;
                    Vector3d d1 = (mesh.GetVertex(kv.Value[1]) - p).Normalized;
                    if (d0.Dot(d1) > cosCorner) cornerVerts.Add(kv.Key);
                }

                int nt = mesh.TriangleCount;
                TriIds = new int[nt];
                Min = new Vector3d[nt];
                Max = new Vector3d[nt];
                Normal = new Vector3d[nt];
                Centroid = new Vector3d[nt];
                V0 = new int[nt];
                V1 = new int[nt];
                V2 = new int[nt];
                HasCrease = new bool[nt];
                HasCorner = new bool[nt];

                int k = 0;
                foreach (int tid in mesh.TriangleIndices())
                {
                    Index3i tv = mesh.GetTriangle(tid);
                    Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                    TriIds[k] = tid;
                    V0[k] = tv.a; V1[k] = tv.b; V2[k] = tv.c;
                    Min[k] = new Vector3d(
                        Math.Min(a.x, Math.Min(b.x, c.x)),
                        Math.Min(a.y, Math.Min(b.y, c.y)),
                        Math.Min(a.z, Math.Min(b.z, c.z)));
                    Max[k] = new Vector3d(
                        Math.Max(a.x, Math.Max(b.x, c.x)),
                        Math.Max(a.y, Math.Max(b.y, c.y)),
                        Math.Max(a.z, Math.Max(b.z, c.z)));
                    Centroid[k] = (a + b + c) / 3.0;
                    Vector3d n = (b - a).Cross(c - a);
                    double nl = n.Length;
                    Normal[k] = nl > 0 ? n / nl : Vector3d.AxisZ;

                    Index3i te = mesh.GetTriEdges(tid);
                    HasCrease[k] = topo.CreaseEdges.Contains(te.a) || topo.CreaseEdges.Contains(te.b) || topo.CreaseEdges.Contains(te.c);
                    HasCorner[k] = cornerVerts.Contains(tv.a) || cornerVerts.Contains(tv.b) || cornerVerts.Contains(tv.c);
                    k++;
                }
            }
        }

        public static OctreeDualResult Mesh(DMesh3 input, OctreeDualOptions opts = null)
        {
            opts ??= new OctreeDualOptions();
            var sw = Stopwatch.StartNew();
            var res = new OctreeDualResult();

            string dirty = MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true);
            if (!string.IsNullOrEmpty(dirty))
            {
                res.Status = HexMeshStatus.NotCleanInput;
                res.Reason = dirty;
                res.WallSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            var mesh = new DMesh3(input);
            double inputVol = MeshStatsHelper.ComputeSignedVolume(mesh);
            if (inputVol < 0)
            {
                mesh.ReverseOrientation();
                inputVol = -inputVol;
            }
            res.InputVolume = inputVol;
            res.InputTopo = MeshStatsHelper.ComputeSurfaceStats(mesh);

            AxisAlignedBox3d origBounds = mesh.CachedBounds;
            double origSpan = Math.Max(origBounds.Width, Math.Max(origBounds.Height, origBounds.Depth));
            res.Diagonal = origBounds.DiagonalLength;
            if (origSpan <= 0 || !double.IsFinite(origSpan))
            {
                res.Status = HexMeshStatus.NotCleanInput;
                res.Reason = "degenerate bounding box";
                res.WallSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            bool TimedOut() => sw.Elapsed.TotalSeconds > opts.TimeoutSeconds;
            double RemainingSeconds() => opts.TimeoutSeconds - sw.Elapsed.TotalSeconds;

            OctreeDualResult bestResult;
            if (res.InputTopo.Components > 1 && !opts.UniformGrid)
            {
                bestResult = MeshMultiComponent(mesh, res.InputTopo, opts, TimedOut);
            }
            else
            {
                bestResult = MeshSingleComponent(mesh, res.InputTopo, opts, TimedOut, computeHausdorff: true, remainingSeconds: RemainingSeconds);
            }

            if (bestResult == null)
            {
                res.Status = HexMeshStatus.Timeout;
                res.WallSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            // Recompute global metrics & oracle on final merged result
            if (bestResult.HexMesh != null && bestResult.HexMesh.NumHexes > 0)
            {
                bestResult.HexVolume = bestResult.HexMesh.TotalVolume();
                bestResult.RelVolumeError = inputVol > 0
                    ? Math.Abs(bestResult.HexVolume - inputVol) / inputVol
                    : 0.0;
                bestResult.Quality = HexQualityMetrics.Evaluate(bestResult.HexMesh);
                bestResult.OracleReason = HexMeshOracle.NotValidReason(bestResult.HexMesh, res.InputTopo);

                if (bestResult.Status == HexMeshStatus.Success && bestResult.OracleReason != null)
                {
                    bestResult.Status = HexMeshStatus.OracleFailed;
                    bestResult.Reason = bestResult.OracleReason;
                }

                if (bestResult.Status == HexMeshStatus.Success && bestResult.HausdorffDist == 0.0 && bestResult.Pillowed
                    && !(opts.AdaptiveErrorRefine && opts.AdaptiveFitter != null))
                {
                    ComputeHausdorff(bestResult, mesh, res.Diagonal, TimedOut);
                }
            }

            bestResult.InputTopo = res.InputTopo;
            bestResult.InputVolume = inputVol;
            bestResult.Diagonal = res.Diagonal;
            bestResult.WallSeconds = sw.Elapsed.TotalSeconds;
            return bestResult;
        }

        internal static List<DMesh3> DecomposeIntoSolidComponents(DMesh3 mesh)
        {
            // Extract connected surface shells in deterministic order of lowest triangle id
            var tVis = new HashSet<int>();
            var shells = new List<(DMesh3 shell, double signedVol, Vector3d sample, DMeshAABBTree3 tree)>();
            var orderedTids = mesh.TriangleIndices().OrderBy(t => t).ToList();

            foreach (int seed in orderedTids)
            {
                if (!tVis.Add(seed)) continue;
                var compTids = new List<int> { seed };
                var q = new Queue<int>();
                q.Enqueue(seed);
                while (q.Count > 0)
                {
                    int t = q.Dequeue();
                    Index3i te = mesh.GetTriEdges(t);
                    for (int k = 0; k < 3; k++)
                    {
                        var et = mesh.GetEdgeT(te[k]);
                        if (et.a != DMesh3.InvalidID && tVis.Add(et.a)) { compTids.Add(et.a); q.Enqueue(et.a); }
                        if (et.b != DMesh3.InvalidID && tVis.Add(et.b)) { compTids.Add(et.b); q.Enqueue(et.b); }
                    }
                }
                compTids.Sort();

                var sub = new DMesh3();
                var vmap = new Dictionary<int, int>();
                int GetV(int ov)
                {
                    if (!vmap.TryGetValue(ov, out int nv))
                    {
                        nv = sub.AppendVertex(mesh.GetVertex(ov));
                        vmap[ov] = nv;
                    }
                    return nv;
                }
                foreach (int tid in compTids)
                {
                    Index3i tv = mesh.GetTriangle(tid);
                    sub.AppendTriangle(GetV(tv.a), GetV(tv.b), GetV(tv.c));
                }
                double sv = MeshStatsHelper.ComputeSignedVolume(sub);
                Vector3d sample = sub.GetVertex(sub.VertexIndices().First());
                var tr = new DMeshAABBTree3(sub);
                tr.Build();
                shells.Add((sub, sv, sample, tr));
            }

            var outers = shells.Where(s => s.signedVol > 0).ToList();
            var cavities = shells.Where(s => s.signedVol < 0).ToList();
            if (outers.Count <= 1) return new List<DMesh3> { mesh };

            var compMeshes = outers.Select(o => new DMesh3(o.shell)).ToList();
            // Assign each cavity shell to the smallest enclosing outer shell
            foreach (var cav in cavities)
            {
                int bestIdx = -1;
                double bestVol = double.MaxValue;
                for (int i = 0; i < outers.Count; i++)
                {
                    if (outers[i].signedVol < Math.Abs(cav.signedVol)) continue;
                    if (!outers[i].shell.CachedBounds.Contains(cav.sample)) continue;
                    if (outers[i].tree.WindingNumber(cav.sample) > 0.5 && outers[i].signedVol < bestVol)
                    {
                        bestVol = outers[i].signedVol;
                        bestIdx = i;
                    }
                }
                if (bestIdx >= 0)
                    new MeshEditor(compMeshes[bestIdx]).AppendMesh(cav.shell);
            }
            return compMeshes;
        }

        static OctreeDualResult MeshMultiComponent(
            DMesh3 fullMesh,
            SurfaceTopologyStats fullTopo,
            OctreeDualOptions opts,
            Func<bool> timedOut)
        {
            var comps = DecomposeIntoSolidComponents(fullMesh);
            if (comps.Count <= 1)
                return MeshSingleComponent(fullMesh, fullTopo, opts, timedOut, computeHausdorff: true);

            // Compute volume/bbox-weighted budget shares
            var combined = new SpikeHexMesh();
            var totalRes = new OctreeDualResult
            {
                Status = HexMeshStatus.Success,
                InputTopo = fullTopo,
                HexMesh = combined,
            };

            int remainingHexes = opts.MaxHexes;
            for (int i = 0; i < comps.Count; i++)
            {
                if (timedOut())
                {
                    totalRes.Status = HexMeshStatus.Timeout;
                    totalRes.Reason = $"timed out on component {i + 1}/{comps.Count}";
                    return totalRes;
                }
                var cTopo = MeshStatsHelper.ComputeSurfaceStats(comps[i]);
                var cOpts = new OctreeDualOptions
                {
                    MaxOctreeDepth = opts.MaxOctreeDepth,
                    BaseDepth = opts.BaseDepth,
                    SurfaceDepth = opts.SurfaceDepth,
                    MaxHexes = Math.Max(1000, remainingHexes),
                    TimeoutSeconds = opts.TimeoutSeconds,
                    AllowDepthRetry = opts.AllowDepthRetry,
                    EnableFitting = opts.EnableFitting,
                    ForcePillow = opts.ForcePillow,
                    DebugLog = opts.DebugLog,
                    AdaptiveErrorRefine = opts.AdaptiveErrorRefine,
                    AdaptiveErrorThreshold = opts.AdaptiveErrorThreshold,
                    AdaptiveMaxRounds = opts.AdaptiveMaxRounds,
                    AdaptiveMaxHexes = opts.AdaptiveMaxHexes,
                    AdaptiveMaxDepth = opts.AdaptiveMaxDepth,
                    HardFinalHexCap = opts.HardFinalHexCap,
                    AdaptiveFitter = opts.AdaptiveFitter,
                };
                var cr = MeshSingleComponent(comps[i], cTopo, cOpts, timedOut, computeHausdorff: false);
                totalRes.OctreeLeaves += cr.OctreeLeaves;
                totalRes.SchemesInstalled += cr.SchemesInstalled;
                totalRes.NonHexDualCells += cr.NonHexDualCells;
                totalRes.DepthUsed = Math.Max(totalRes.DepthUsed, cr.DepthUsed);
                totalRes.Pillowed |= cr.Pillowed;
                totalRes.UntangleStages += cr.UntangleStages;
                totalRes.FitIterations += cr.FitIterations;
                totalRes.CreaseVerticesSnapped += cr.CreaseVerticesSnapped;
                totalRes.PrepBvhMs += cr.PrepBvhMs;
                totalRes.PrepSurfaceSamplingMs += cr.PrepSurfaceSamplingMs;

                if (cr.Status != HexMeshStatus.Success || cr.HexMesh == null)
                {
                    totalRes.Status = cr.Status;
                    totalRes.Reason = $"comp {i + 1}/{comps.Count}: {cr.Reason}";
                    return totalRes;
                }
                remainingHexes -= cr.HexMesh.NumHexes;
                int vOff = combined.Vertices.Count;
                combined.Vertices.AddRange(cr.HexMesh.Vertices);
                foreach (var h in cr.HexMesh.Hexes)
                {
                    var nh = new int[8];
                    for (int k = 0; k < 8; k++) nh[k] = h[k] + vOff;
                    combined.Hexes.Add(nh);
                }
            }
            totalRes.FitValid = true;
            ComputeHausdorff(totalRes, fullMesh, fullMesh.CachedBounds.DiagonalLength, timedOut);
            return totalRes;
        }

        static void ComputeHausdorff(OctreeDualResult result, DMesh3 inputMesh, double diag, Func<bool> timedOut)
        {
            try
            {
                DMesh3 skin = result.HexMesh.ExtractBoundaryDMesh3(out _, out _);
                var hd = new MeshHausdorffDistance(skin, inputMesh)
                {
                    Symmetric = true,
                    Tolerance = !result.Pillowed && diag > 0 ? 1e-13 * diag : 0,
                    RelativeTolerance = !result.Pillowed ? 1e-12 : 1e-3,
                    MaxSubdivisions = 2_000_000,
                    CancelF = timedOut,
                };
                if (hd.Compute())
                {
                    result.HausdorffDist = hd.UpperBound;
                    result.HausdorffRelDiag = diag > 0 ? hd.UpperBound / diag : 0.0;
                }
            }
            catch (Exception ex)
            {
                result.Reason = $"hausdorff warning: {ex.Message}";
            }
        }

        static OctreeDualResult MeshSingleComponent(
            DMesh3 mesh,
            SurfaceTopologyStats inputTopo,
            OctreeDualOptions opts,
            Func<bool> timedOut,
            bool computeHausdorff,
            Func<double> remainingSeconds = null)
        {
            AxisAlignedBox3d origBounds = mesh.CachedBounds;
            double origSpan = Math.Max(origBounds.Width, Math.Max(origBounds.Height, origBounds.Depth));
            double diag = origBounds.DiagonalLength;

            // Exact power-of-two working frame for 2^k scale bit-identity
            int scaleExp = (int)Math.Ceiling(Math.Log2(origSpan));
            var workMesh = new DMesh3(mesh);
            foreach (int vid in workMesh.VertexIndices())
            {
                Vector3d v = workMesh.GetVertex(vid);
                workMesh.SetVertex(vid, new Vector3d(
                    Math.ScaleB(v.x, -scaleExp),
                    Math.ScaleB(v.y, -scaleExp),
                    Math.ScaleB(v.z, -scaleExp)));
            }
            AxisAlignedBox3d workBounds = workMesh.CachedBounds;
            double shiftX = Math.Floor(workBounds.Min.x);
            double shiftY = Math.Floor(workBounds.Min.y);
            double shiftZ = Math.Floor(workBounds.Min.z);
            if (shiftX != 0.0 || shiftY != 0.0 || shiftZ != 0.0)
            {
                foreach (int vid in workMesh.VertexIndices())
                {
                    Vector3d v = workMesh.GetVertex(vid);
                    workMesh.SetVertex(vid, new Vector3d(v.x - shiftX, v.y - shiftY, v.z - shiftZ));
                }
                workBounds = workMesh.CachedBounds;
            }

            var timings = new PrepPhaseTimings();
            var bvhSw = Stopwatch.StartNew();
            var tree = new DMeshAABBTree3(workMesh);
            tree.Build();
            bvhSw.Stop();
            timings.BvhMs += bvhSw.Elapsed.TotalMilliseconds;
            double workDiag = workBounds.DiagonalLength;

            OctreeDualResult result;
            if (opts.UniformGrid)
            {
                result = RunUniform(workMesh, tree, workBounds, workDiag, inputTopo, opts, timedOut);
            }
            else
            {
                var featSw = Stopwatch.StartNew();
                var features = new TriFeatureCache(workMesh, 30.0);
                featSw.Stop();
                timings.SamplingMs += featSw.Elapsed.TotalMilliseconds;
                result = RunAdaptive(workMesh, tree, features, workBounds, workDiag, inputTopo, opts, timedOut, remainingSeconds,
                    out _, timings);
            }
            result.PrepBvhMs = timings.BvhMs;
            result.PrepSurfaceSamplingMs = timings.SamplingMs;

            if (result.HexMesh != null)
            {
                for (int i = 0; i < result.HexMesh.Vertices.Count; i++)
                {
                    Vector3d p = result.HexMesh.Vertices[i];
                    result.HexMesh.Vertices[i] = new Vector3d(
                        Math.ScaleB(p.x + shiftX, scaleExp),
                        Math.ScaleB(p.y + shiftY, scaleExp),
                        Math.ScaleB(p.z + shiftZ, scaleExp));
                }

                if (computeHausdorff && result.Status == HexMeshStatus.Success)
                {
                    result.OracleReason = HexMeshOracle.NotValidReason(result.HexMesh, inputTopo);
                    if (result.OracleReason != null)
                    {
                        result.Status = HexMeshStatus.OracleFailed;
                        result.Reason = result.OracleReason;
                    }
                    else if (!(opts.AdaptiveErrorRefine && opts.AdaptiveFitter != null))
                    {
                        ComputeHausdorff(result, mesh, diag, timedOut);
                    }
                }
            }
            return result;
        }

        static OctreeDualResult RunUniform(
            DMesh3 mesh,
            DMeshAABBTree3 tree,
            AxisAlignedBox3d bounds,
            double diag,
            SurfaceTopologyStats inputTopo,
            OctreeDualOptions opts,
            Func<bool> timedOut)
        {
            var res = new OctreeDualResult();
            int n = Math.Max(1, opts.UniformCellsPerAxis);
            double span = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
            double finestH = span / n;
            int rootCells = 1;
            int maxDepth = 0;
            while (rootCells < n + 4) { rootCells <<= 1; maxDepth++; }
            Vector3d origin = new Vector3d(
                bounds.Min.x - 1.5 * finestH,
                bounds.Min.y - 1.5 * finestH,
                bounds.Min.z - 1.5 * finestH);

            var nodes = new List<OctreeNode>
            {
                new OctreeNode { X = 0, Y = 0, Z = 0, Size = 1 << maxDepth, Depth = 0 }
            };
            void Split(int nid)
            {
                var node = nodes[nid];
                if (!node.IsLeaf || node.Depth >= maxDepth) return;
                int hs = node.Size >> 1;
                node.Children = new int[8];
                for (int ci = 0; ci < 8; ci++)
                {
                    int cid = nodes.Count;
                    nodes.Add(new OctreeNode
                    {
                        X = node.X + ((ci & 1) != 0 ? hs : 0),
                        Y = node.Y + ((ci & 2) != 0 ? hs : 0),
                        Z = node.Z + ((ci & 4) != 0 ? hs : 0),
                        Size = hs,
                        Depth = node.Depth + 1,
                        ParentId = nid,
                        ChildIdx = ci,
                    });
                    node.Children[ci] = cid;
                }
            }

            var q = new Queue<int>();
            q.Enqueue(0);
            while (q.Count > 0)
            {
                if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
                int nid = q.Dequeue();
                var node = nodes[nid];
                if (node.Depth >= maxDepth) continue;
                double s = node.Size * finestH;
                double pad = 2.0 * finestH;
                double x0 = origin.x + node.X * finestH - pad;
                double y0 = origin.y + node.Y * finestH - pad;
                double z0 = origin.z + node.Z * finestH - pad;
                bool hit = x0 <= bounds.Max.x && x0 + s + 2 * pad >= bounds.Min.x
                        && y0 <= bounds.Max.y && y0 + s + 2 * pad >= bounds.Min.y
                        && z0 <= bounds.Max.z && z0 + s + 2 * pad >= bounds.Min.z;
                if (!hit) continue;
                Split(nid);
                foreach (int c in node.Children) q.Enqueue(c);
            }

            var r = ExtractAndFit(mesh, tree, bounds, diag, inputTopo, opts, nodes, origin, finestH, maxDepth, timedOut,
                out _, out _, out _);
            r.DepthUsed = maxDepth;
            return r;
        }

        static OctreeDualResult RunAdaptive(
            DMesh3 mesh,
            DMeshAABBTree3 tree,
            TriFeatureCache feat,
            AxisAlignedBox3d bounds,
            double diag,
            SurfaceTopologyStats inputTopo,
            OctreeDualOptions opts,
            Func<bool> timedOut,
            Func<double> remainingSeconds,
            out int culledLeavesOut,
            PrepPhaseTimings timings = null)
        {
            culledLeavesOut = 0;
            int maxDepth = Math.Max(opts.SurfaceDepth, opts.MaxOctreeDepth);
            int gridN = 1 << maxDepth;
            double span = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
            double minAxis = Math.Max(1e-12 * span, Math.Min(bounds.Width, Math.Min(bounds.Height, bounds.Depth)));

            // Tight padding (1.12 * span) recovers up to 1.8x resolution vs ceiling power-of-two finestH
            // while remaining 100% bit-identical under 2^k scaling.
            double rootSize = span * 1.12;
            double finestH = rootSize / gridN;
            Vector3d center = bounds.Center;
            Vector3d origin = new Vector3d(
                center.x - 0.5 * rootSize,
                center.y - 0.5 * rootSize,
                center.z - 0.5 * rootSize);

            var allTris = Enumerable.Range(0, feat.TriIds.Length).ToArray();
            var nodes = new List<OctreeNode>
            {
                new OctreeNode { X = 0, Y = 0, Z = 0, Size = gridN, Depth = 0, Tris = allTris }
            };

            bool TriOverlapsNode(int ti, double x0, double y0, double z0, double s, double pad)
            {
                return feat.Min[ti].x <= x0 + s + pad && feat.Max[ti].x >= x0 - pad
                    && feat.Min[ti].y <= y0 + s + pad && feat.Max[ti].y >= y0 - pad
                    && feat.Min[ti].z <= z0 + s + pad && feat.Max[ti].z >= z0 - pad;
            }

            void SplitNode(int nid, bool propagateTris = true)
            {
                var node = nodes[nid];
                if (!node.IsLeaf || node.Depth >= maxDepth) return;
                int hs = node.Size >> 1;
                double sChild = hs * finestH;
                double pad = 0.15 * sChild;
                node.Children = new int[8];
                for (int ci = 0; ci < 8; ci++)
                {
                    int cx = node.X + ((ci & 1) != 0 ? hs : 0);
                    int cy = node.Y + ((ci & 2) != 0 ? hs : 0);
                    int cz = node.Z + ((ci & 4) != 0 ? hs : 0);
                    int[] childTris = null;
                    if (propagateTris && node.Tris != null && node.Tris.Length > 0)
                    {
                        double x0 = origin.x + cx * finestH;
                        double y0 = origin.y + cy * finestH;
                        double z0 = origin.z + cz * finestH;
                        var lst = new List<int>(Math.Min(node.Tris.Length, 16));
                        for (int k = 0; k < node.Tris.Length; k++)
                        {
                            int ti = node.Tris[k];
                            if (TriOverlapsNode(ti, x0, y0, z0, sChild, pad))
                                lst.Add(ti);
                        }
                        if (lst.Count > 0) childTris = lst.ToArray();
                    }
                    int cid = nodes.Count;
                    nodes.Add(new OctreeNode
                    {
                        X = cx, Y = cy, Z = cz,
                        Size = hs,
                        Depth = node.Depth + 1,
                        ParentId = nid,
                        ChildIdx = ci,
                        Tris = childTris,
                        NearSurface = propagateTris ? (childTris != null && childTris.Length > 0) : node.NearSurface,
                    });
                    node.Children[ci] = cid;
                }
                node.Tris = null;
            }

            int FindLeafAt(int x, int y, int z)
            {
                if (x < 0 || y < 0 || z < 0 || x >= gridN || y >= gridN || z >= gridN) return -1;
                int nid = 0;
                while (!nodes[nid].IsLeaf)
                {
                    var n = nodes[nid];
                    int hs = n.Size >> 1;
                    int ci = (x >= n.X + hs ? 1 : 0) | (y >= n.Y + hs ? 2 : 0) | (z >= n.Z + hs ? 4 : 0);
                    nid = n.Children[ci];
                }
                return nid;
            }

            bool BalanceAndPair()
            {
                // O(N) deterministic FIFO work-queue enforcing sibling pairing and 2:1 strong balancing
                // across all 26 face/edge/corner neighbor directions.
                int nodeCap = Math.Min(450_000, opts.MaxHexes * 5);
                var inQueue = new List<bool>(nodes.Count + 1024);
                var qWork = new Queue<int>(nodes.Count);
                void Enqueue(int id)
                {
                    while (inQueue.Count <= id) inQueue.Add(false);
                    if (inQueue[id]) return;
                    inQueue[id] = true;
                    qWork.Enqueue(id);
                }

                int seedCount = nodes.Count;
                for (int nid = 0; nid < seedCount; nid++)
                {
                    var n = nodes[nid];
                    if (n.IsLeaf && n.Depth >= 2) Enqueue(nid);
                    else if (!n.IsLeaf && n.ParentId >= 0) Enqueue(nid);
                }

                int steps = 0;
                while (qWork.Count > 0)
                {
                    if ((steps++ & 4095) == 0 && timedOut()) return false;
                    int nid = qWork.Dequeue();
                    inQueue[nid] = false;
                    var node = nodes[nid];

                    // Sibling pairing: if this node is split and has a parent, all 7 siblings must also be split.
                    if (!node.IsLeaf)
                    {
                        if (node.ParentId >= 0)
                        {
                            var parent = nodes[node.ParentId];
                            foreach (int sib in parent.Children)
                            {
                                if (nodes[sib].IsLeaf)
                                {
                                    SplitNode(sib, propagateTris: false);
                                    if (nodes.Count > nodeCap) return false;
                                    Enqueue(sib);
                                    foreach (int ch in nodes[sib].Children)
                                        if (nodes[ch].Depth >= 2) Enqueue(ch);
                                }
                            }
                        }
                        continue;
                    }

                    if (node.Depth <= 1) continue;
                    int s = node.Size;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int px = dx < 0 ? node.X - 1 : (dx == 0 ? node.X : node.X + s);
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int py = dy < 0 ? node.Y - 1 : (dy == 0 ? node.Y : node.Y + s);
                            for (int dz = -1; dz <= 1; dz++)
                            {
                                if (dx == 0 && dy == 0 && dz == 0) continue;
                                int pz = dz < 0 ? node.Z - 1 : (dz == 0 ? node.Z : node.Z + s);
                                int nbId = FindLeafAt(px, py, pz);
                                if (nbId >= 0 && nodes[nbId].Depth < node.Depth - 1)
                                {
                                    SplitNode(nbId, propagateTris: false);
                                    if (nodes.Count > nodeCap) return false;
                                    Enqueue(nbId); // enforces pairing of nbId's siblings
                                    foreach (int ch in nodes[nbId].Children)
                                        if (nodes[ch].Depth >= 2) Enqueue(ch);
                                }
                            }
                        }
                    }
                }
                return true;
            }

            bool HasMultipleTriComponents(int[] tris)
            {
                if (tris == null || tris.Length < 2 || tris.Length > 32) return false;
                int n = tris.Length;
                var parent = new int[n];
                for (int i = 0; i < n; i++) parent[i] = i;
                int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
                void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[a] = b; }

                var vOwner = new Dictionary<int, int>(n * 2);
                for (int i = 0; i < n; i++)
                {
                    int ti = tris[i];
                    int[] vs = { feat.V0[ti], feat.V1[ti], feat.V2[ti] };
                    foreach (int v in vs)
                    {
                        if (vOwner.TryGetValue(v, out int first)) Union(i, first);
                        else vOwner[v] = i;
                    }
                }
                int root0 = Find(0);
                for (int i = 1; i < n; i++)
                    if (Find(i) != root0) return true;
                return false;
            }

            int baseD = Math.Min(opts.SurfaceDepth, Math.Max(2, opts.BaseDepth));
            int surfD = Math.Min(maxDepth, opts.SurfaceDepth);
            int round0MaxD = Math.Min(maxDepth, surfD + 1);
            bool strictElongated = (span / minAxis) > 3.5;

            // Lean Round 0 octree: uniform SurfaceDepth on surface cells; depth SurfaceDepth+1 ONLY
            // for elongated shapes or small thin-wall / multi-sheet cells (under 80k nodes).
            var q = new Queue<int>();
            q.Enqueue(0);
            while (q.Count > 0)
            {
                if (timedOut()) return new OctreeDualResult { Status = HexMeshStatus.Timeout, Reason = "timeout during octree build" };
                int nid = q.Dequeue();
                var node = nodes[nid];
                if (node.Depth >= round0MaxD) continue;

                bool split = false;
                if (node.Depth < 3)
                {
                    split = true;
                }
                else if (node.Tris != null && node.Tris.Length > 0)
                {
                    if (node.Depth < surfD)
                    {
                        split = true;
                    }
                    else if (node.Depth < round0MaxD && nodes.Count < 80_000)
                    {
                        if (strictElongated)
                        {
                            split = true;
                        }
                        else if (node.Tris.Length <= 32)
                        {
                            bool opposing = false;
                            for (int i = 0; i < node.Tris.Length && !opposing; i++)
                                for (int j = i + 1; j < node.Tris.Length; j++)
                                    if (feat.Normal[node.Tris[i]].Dot(feat.Normal[node.Tris[j]]) < -0.5)
                                    { opposing = true; break; }
                            if (opposing || HasMultipleTriComponents(node.Tris))
                                split = true;
                        }
                    }
                }
                else if (node.Depth < baseD)
                {
                    Vector3d wc = new Vector3d(
                        origin.x + (node.X + 0.5 * node.Size) * finestH,
                        origin.y + (node.Y + 0.5 * node.Size) * finestH,
                        origin.z + (node.Z + 0.5 * node.Size) * finestH);
                    if (bounds.Contains(wc))
                    {
                        var wnSw = Stopwatch.StartNew();
                        bool inside = tree.WindingNumber(wc) > 0.5;
                        wnSw.Stop();
                        if (timings != null) timings.SamplingMs += wnSw.Elapsed.TotalMilliseconds;
                        if (inside) split = true;
                    }
                }

                if (split)
                {
                    SplitNode(nid, propagateTris: true);
                    foreach (int c in node.Children) q.Enqueue(c);
                    if (nodes.Count > opts.MaxHexes * 4)
                    {
                        return new OctreeDualResult
                        {
                            Status = HexMeshStatus.HexBudgetExceeded,
                            Reason = $"octree nodes exceeded budget during refinement ({nodes.Count})",
                        };
                    }
                }
            }

            // Targeted error-driven refinement retry loop (never regressing a valid Success result)
            int maxTopoRetries = opts.AllowDepthRetry ? 4 : 0;
            bool useAdaptiveFitter = opts.AdaptiveErrorRefine && opts.AdaptiveFitter != null && !opts.EnableFitting;
            int maxLoopRounds = maxTopoRetries + (useAdaptiveFitter ? opts.AdaptiveMaxRounds : 0);
            int topoRetriesDone = 0;
            int qualRefinesDone = 0;
            int adaptiveRoundsDone = 0;
            double prevHdPct = double.PositiveInfinity;
            OctreeDualResult bestSuccessRes = null;
            OctreeDualResult bestAdaptiveRes = null;
            (bool valid, int folds, double minSJ, double hdPct) bestAdaptiveScore = (false, int.MaxValue, double.NegativeInfinity, double.PositiveInfinity);
            OctreeDualResult lastRes = null;

            bool IsBetterAdaptive((bool valid, int folds, double minSJ, double hdPct) cand, (bool valid, int folds, double minSJ, double hdPct) cur)
            {
                bool candOk = cand.valid && cand.folds == 0 && cand.minSJ >= 0.10;
                bool curOk = cur.valid && cur.folds == 0 && cur.minSJ >= 0.10;
                if (candOk != curOk) return candOk;
                if (cand.valid != cur.valid) return cand.valid;
                bool candHdOk = cand.hdPct >= 0.0;
                bool curHdOk = cur.hdPct >= 0.0;
                if (candHdOk != curHdOk) return candHdOk;
                if (candHdOk && Math.Abs(cand.hdPct - cur.hdPct) > 1e-6) return cand.hdPct < cur.hdPct;
                if (cand.folds != cur.folds) return cand.folds < cur.folds;
                return cand.minSJ > cur.minSJ;
            }

            for (int round = 0; round <= maxLoopRounds; round++)
            {
                if (timedOut()) return bestAdaptiveRes ?? bestSuccessRes ?? new OctreeDualResult { Status = HexMeshStatus.Timeout, Reason = "timeout before balance/extract" };
                if (!BalanceAndPair())
                {
                    if (bestAdaptiveRes != null) return bestAdaptiveRes;
                    if (bestSuccessRes != null) return bestSuccessRes;
                    if (timedOut()) return new OctreeDualResult { Status = HexMeshStatus.Timeout, Reason = "timeout during octree balance/pair" };
                    return lastRes ?? new OctreeDualResult { Status = HexMeshStatus.HexBudgetExceeded, Reason = $"balanced octree exceeded node budget ({nodes.Count} nodes)" };
                }
                if (nodes.Count > opts.MaxHexes * 5)
                {
                    if (bestAdaptiveRes != null) return bestAdaptiveRes;
                    if (bestSuccessRes != null) return bestSuccessRes;
                    return new OctreeDualResult
                    {
                        Status = HexMeshStatus.HexBudgetExceeded,
                        Reason = $"balanced octree exceeded budget ({nodes.Count} nodes)",
                    };
                }

                int curMaxDepth = 0;
                foreach (var n in nodes) if (n.IsLeaf && n.Depth > curMaxDepth) curMaxDepth = n.Depth;

                lastRes = ExtractAndFit(mesh, tree, bounds, diag, inputTopo, opts, nodes, origin, finestH, maxDepth, timedOut,
                    out SpikeHexMesh rawHexForError, out bool rawTopoOk, out List<Vector3d> topoTroublePts,
                    cullExterior: true, findLeafAt: FindLeafAt, timings: timings);
                lastRes.DepthUsed = curMaxDepth;

                if (lastRes.Status == HexMeshStatus.Success)
                {
                    if (useAdaptiveFitter)
                    {
                        var fit = opts.AdaptiveFitter(lastRes.HexMesh, mesh, diag, remainingSeconds);
                        var candScore = (fit.valid, fit.folds, fit.minSJ, fit.hdPct);
                        lastRes.HausdorffRelDiag = fit.hdPct >= 0.0 ? fit.hdPct / 100.0 : 0.0;
                        lastRes.HausdorffDist = fit.hdPct >= 0.0 ? lastRes.HausdorffRelDiag * diag : 0.0;
                        if (bestAdaptiveRes == null || (!fit.timedOut && IsBetterAdaptive(candScore, bestAdaptiveScore)))
                        {
                            if (!(fit.timedOut && bestAdaptiveRes != null))
                            {
                                bestAdaptiveRes = lastRes;
                                bestAdaptiveScore = candScore;
                            }
                        }
                        double targetHdPct = opts.AdaptiveErrorThreshold * 100.0;
                        bool meetsTarget = fit.valid && fit.folds == 0 && fit.minSJ >= 0.10 && fit.hdPct >= 0.0 && fit.hdPct <= targetHdPct;
                        bool plateau = adaptiveRoundsDone >= 1
                            && bestAdaptiveScore.valid && bestAdaptiveScore.folds == 0 && bestAdaptiveScore.minSJ >= 0.10
                            && fit.hdPct >= prevHdPct * 0.95;
                        int capLimit = opts.HardFinalHexCap > 0 ? Math.Min(opts.AdaptiveMaxHexes, opts.HardFinalHexCap) : opts.AdaptiveMaxHexes;
                        bool canRefineMore = !fit.timedOut && !meetsTarget && !plateau
                            && adaptiveRoundsDone < opts.AdaptiveMaxRounds
                            && lastRes.HexMesh != null
                            && lastRes.HexMesh.NumHexes < capLimit
                            && !timedOut()
                            && (remainingSeconds == null || remainingSeconds() > 8.0);
                        if (canRefineMore)
                        {
                            prevHdPct = fit.hdPct;
                            double errThresh = 0.9 * opts.AdaptiveErrorThreshold * diag;
                            double errThresh2 = errThresh * errThresh;
                            int maxSplits = Math.Min(1500, Math.Max(1, (capLimit - lastRes.HexMesh.NumHexes) / 8));
                            int adaptMaxD = Math.Min(Math.Min(maxDepth, opts.AdaptiveMaxDepth), curMaxDepth + 1);
                            var errPts = FindErrorPointsSorted(lastRes.HexMesh, tree, feat, errThresh, errThresh,
                                maxPts: 2500, maxTriSamples: 16000, inputMeshForVerts: mesh, timings: timings);
                            if (fit.hdPct > targetHdPct
                                && double.IsFinite(fit.worstPt.x) && double.IsFinite(fit.worstPt.y) && double.IsFinite(fit.worstPt.z)
                                && double.IsFinite(fit.worstClosest.x) && double.IsFinite(fit.worstClosest.y) && double.IsFinite(fit.worstClosest.z)
                                && (fit.worstPt - fit.worstClosest).LengthSquared > errThresh2)
                            {
                                errPts.Insert(0, (fit.worstClosest, double.MaxValue * 0.45));
                                errPts.Insert(0, (fit.worstPt, double.MaxValue * 0.50));
                            }
                            errPts.RemoveAll(p => !(p.d2 > errThresh2));

                            // Dual-cell neighborhood expansion: subdivide all 6 face neighbors around top error leaves.
                            int expandCount = Math.Min(errPts.Count, 300);
                            for (int ei = 0; ei < expandCount; ei++)
                            {
                                Vector3d p = errPts[ei].pt;
                                int gx = (int)Math.Floor((p.x - origin.x) / finestH);
                                int gy = (int)Math.Floor((p.y - origin.y) / finestH);
                                int gz = (int)Math.Floor((p.z - origin.z) / finestH);
                                int lid = FindLeafAt(gx, gy, gz);
                                if (lid < 0) continue;
                                double h = nodes[lid].Size * finestH;
                                double nbScore = errPts[ei].d2 * 0.9;
                                errPts.Add((new Vector3d(p.x + h, p.y, p.z), nbScore));
                                errPts.Add((new Vector3d(p.x - h, p.y, p.z), nbScore));
                                errPts.Add((new Vector3d(p.x, p.y + h, p.z), nbScore));
                                errPts.Add((new Vector3d(p.x, p.y - h, p.z), nbScore));
                                errPts.Add((new Vector3d(p.x, p.y, p.z + h), nbScore));
                                errPts.Add((new Vector3d(p.x, p.y, p.z - h), nbScore));
                            }
                            errPts.Sort((a, b) => b.d2.CompareTo(a.d2));

                            int splitCount = errPts.Count > 0 ? RefineLeavesAtPoints(errPts, adaptMaxD, maxSplits) : 0;
                            if (splitCount > 0)
                            {
                                adaptiveRoundsDone++;
                                if (opts.DebugLog)
                                    Console.WriteLine($"  [adaptive round {adaptiveRoundsDone}] split {splitCount} leaves (maxD={adaptMaxD}, hd={fit.hdPct:F3}%, hexes={lastRes.HexMesh.NumHexes}, errPts={errPts.Count})");
                                continue;
                            }
                        }
                        if (opts.DebugLog)
                            Console.WriteLine($"  [adaptive stop] r={adaptiveRoundsDone} hd={fit.hdPct:F3}% meets={meetsTarget} plateau={plateau} hexes={lastRes.HexMesh?.NumHexes ?? 0} nodes={nodes.Count} rem={(remainingSeconds != null ? remainingSeconds().ToString("F1") : "inf")}s");
                        return bestAdaptiveRes;
                    }

                    var qCheck = HexQualityMetrics.Evaluate(lastRes.HexMesh);
                    bool keepThis = bestSuccessRes == null || (qCheck.MinSJ >= 0.12);
                    if (keepThis)
                    {
                        bestSuccessRes = lastRes;
                        if (qualRefinesDone < 1 && topoRetriesDone < maxTopoRetries && lastRes.HexMesh != null &&
                            lastRes.HexMesh.NumHexes < 20_000 && !timedOut() &&
                            (remainingSeconds == null || remainingSeconds() > 20.0))
                        {
                            int qualMaxD = Math.Min(Math.Min(maxDepth, 7), curMaxDepth + 1);
                            var errPts = FindErrorPointsSorted(lastRes.HexMesh, tree, feat, 0.007 * diag, 0.007 * diag, maxPts: 600, maxTriSamples: 8000, timings: timings);
                            double maxErr = errPts.Count > 0 ? Math.Sqrt(errPts[0].d2) : 0.0;
                            if (errPts.Count > 0 && maxErr > 0.008 * diag &&
                                RefineLeavesAtPoints(errPts, qualMaxD, maxLeavesToSplit: 400) > 0)
                            {
                                qualRefinesDone++;
                                topoRetriesDone++;
                                if (opts.DebugLog)
                                    Console.WriteLine($"  [round {round}] quality-refining top {Math.Min(errPts.Count, 400)} leaves (maxD={qualMaxD}, maxErr={maxErr / diag * 100.0:F2}%, hexes={lastRes.HexMesh.NumHexes})");
                                continue;
                            }
                        }
                    }
                    return bestSuccessRes;
                }

                if (bestAdaptiveRes != null) return bestAdaptiveRes;
                if (bestSuccessRes != null) return bestSuccessRes;

                if (lastRes.Status == HexMeshStatus.HexBudgetExceeded || lastRes.Status == HexMeshStatus.Timeout)
                    return lastRes;

                if (topoRetriesDone >= maxTopoRetries) return lastRes;
                topoRetriesDone++;

                int curRoundMaxD = Math.Min(maxDepth, curMaxDepth + 1);
                if (rawHexForError != null && !rawTopoOk)
                {
                    double curCellH = rootSize / (1 << curMaxDepth);
                    var errPts = new List<(Vector3d pt, double d2)>();
                    if (topoTroublePts != null && topoTroublePts.Count > 0)
                    {
                        var seenCells = new HashSet<(int, int, int)>();
                        var uniqueTrouble = new List<Vector3d>();
                        for (int i = 0; i < topoTroublePts.Count; i++)
                        {
                            var pt = topoTroublePts[i];
                            var key = (
                                (int)Math.Floor((pt.x - origin.x) / curCellH),
                                (int)Math.Floor((pt.y - origin.y) / curCellH),
                                (int)Math.Floor((pt.z - origin.z) / curCellH));
                            if (seenCells.Add(key)) uniqueTrouble.Add(pt);
                        }
                        int tStep = Math.Max(1, uniqueTrouble.Count / 1000);
                        int addedTrouble = 0;
                        double troubleScore = double.MaxValue * 0.75;
                        double nbrScore = double.MaxValue * 0.70;
                        for (int i = 0; i < uniqueTrouble.Count && addedTrouble < 1000; i += tStep)
                        {
                            var pt = uniqueTrouble[i];
                            errPts.Add((pt, troubleScore));
                            if (addedTrouble < 500)
                            {
                                errPts.Add((new Vector3d(pt.x + curCellH, pt.y, pt.z), nbrScore));
                                errPts.Add((new Vector3d(pt.x - curCellH, pt.y, pt.z), nbrScore));
                                errPts.Add((new Vector3d(pt.x, pt.y + curCellH, pt.z), nbrScore));
                                errPts.Add((new Vector3d(pt.x, pt.y - curCellH, pt.z), nbrScore));
                                errPts.Add((new Vector3d(pt.x, pt.y, pt.z + curCellH), nbrScore));
                                errPts.Add((new Vector3d(pt.x, pt.y, pt.z - curCellH), nbrScore));
                            }
                            addedTrouble++;
                        }
                    }

                    var geoErrPts = FindErrorPointsSorted(rawHexForError, tree, feat, 0.35 * curCellH, 0.35 * curCellH,
                        maxPts: 4000, includeExtraShells: inputTopo.Shells == 1, maxTriSamples: 16000, timings: timings);
                    errPts.AddRange(geoErrPts);
                    errPts.Sort((a, b) => b.d2.CompareTo(a.d2));

                    int splitCount = errPts.Count > 0 ? RefineLeavesAtPoints(errPts, curRoundMaxD, maxLeavesToSplit: 1200) : 0;
                    if (splitCount < 150)
                        splitCount += RefineAllSurfaceLeaves(curRoundMaxD, maxLeavesToSplit: 1200);
                    if (splitCount == 0) return lastRes;
                }
                else
                {
                    if (RefineAllSurfaceLeaves(curRoundMaxD, maxLeavesToSplit: 1200) == 0) return lastRes;
                }
            }
            return bestAdaptiveRes ?? bestSuccessRes ?? lastRes;

            int RefineLeavesAtPoints(List<(Vector3d pt, double d2)> pts, int allowedMaxD, int maxLeavesToSplit)
            {
                if (nodes.Count >= 280_000) return 0;
                var toSplit = new List<int>();
                var seen = new HashSet<int>();
                for (int i = 0; i < pts.Count && toSplit.Count < maxLeavesToSplit; i++)
                {
                    var p = pts[i].pt;
                    int gx = (int)Math.Floor((p.x - origin.x) / finestH);
                    int gy = (int)Math.Floor((p.y - origin.y) / finestH);
                    int gz = (int)Math.Floor((p.z - origin.z) / finestH);
                    int lid = FindLeafAt(gx, gy, gz);
                    if (lid < 0 || !seen.Add(lid)) continue;
                    if (nodes[lid].Depth < allowedMaxD) toSplit.Add(lid);
                }
                if (toSplit.Count == 0) return 0;
                if (nodes.Count + toSplit.Count * 8 > 280_000 || nodes.Count + toSplit.Count * 8 > opts.MaxHexes * 4) return 0;
                foreach (int lid in toSplit.OrderBy(x => x))
                    SplitNode(lid, propagateTris: false);
                return toSplit.Count;
            }

            int RefineAllSurfaceLeaves(int allowedMaxD, int maxLeavesToSplit)
            {
                if (nodes.Count >= 280_000) return 0;
                var candidates = new List<int>();
                for (int nid = 0; nid < nodes.Count; nid++)
                {
                    var n = nodes[nid];
                    if (n.IsLeaf && (n.NearSurface || (n.Tris != null && n.Tris.Length > 0)) && n.Depth < allowedMaxD)
                        candidates.Add(nid);
                }
                if (candidates.Count == 0) return 0;
                candidates.Sort((a, b) =>
                {
                    int dc = nodes[a].Depth.CompareTo(nodes[b].Depth);
                    return dc != 0 ? dc : a.CompareTo(b);
                });

                List<int> toSplit;
                if (candidates.Count <= maxLeavesToSplit)
                {
                    toSplit = candidates;
                }
                else
                {
                    toSplit = new List<int>(maxLeavesToSplit);
                    int idx = 0;
                    while (idx < candidates.Count && toSplit.Count < maxLeavesToSplit)
                    {
                        int d = nodes[candidates[idx]].Depth;
                        int end = idx;
                        while (end < candidates.Count && nodes[candidates[end]].Depth == d) end++;
                        int levelCount = end - idx;
                        int remaining = maxLeavesToSplit - toSplit.Count;
                        if (levelCount <= remaining)
                        {
                            for (int k = idx; k < end; k++) toSplit.Add(candidates[k]);
                        }
                        else
                        {
                            for (int j = 0; j < remaining; j++)
                            {
                                int pick = idx + (int)((long)j * levelCount / remaining);
                                toSplit.Add(candidates[pick]);
                            }
                        }
                        idx = end;
                    }
                }

                if (nodes.Count + toSplit.Count * 8 > 280_000 || nodes.Count + toSplit.Count * 8 > opts.MaxHexes * 4) return 0;
                foreach (int lid in toSplit)
                    SplitNode(lid, propagateTris: false);
                return toSplit.Count;
            }
        }

        static List<(Vector3d pt, double d2)> FindErrorPointsSorted(
            SpikeHexMesh hexMesh,
            DMeshAABBTree3 inputTree,
            TriFeatureCache feat,
            double inputToHexThresh,
            double hexToInputThresh,
            int maxPts,
            bool includeExtraShells = false,
            int maxTriSamples = 4000,
            DMesh3 inputMeshForVerts = null,
            PrepPhaseTimings timings = null)
        {
            var pts = new List<(Vector3d pt, double d2)>();
            if (hexMesh == null || hexMesh.NumHexes == 0) return pts;

            var feTotalSw = Stopwatch.StartNew();
            DMesh3 skin = hexMesh.ExtractBoundaryDMesh3(out _, out var bQuads);
            var feBvhSw = Stopwatch.StartNew();
            var skinTree = new DMeshAABBTree3(skin);
            skinTree.Build();
            feBvhSw.Stop();
            double feBvhMs = feBvhSw.Elapsed.TotalMilliseconds;
            if (timings != null) timings.BvhMs += feBvhMs;

            if (includeExtraShells && bQuads.Count > 0)
            {
                // Find connected shells of bQuads and prioritize centroids of all non-largest shells
                var edgeToQ = new Dictionary<EdgeKey, List<int>>(bQuads.Count * 2);
                for (int qi = 0; qi < bQuads.Count; qi++)
                {
                    var q = bQuads[qi];
                    for (int k = 0; k < 4; k++)
                    {
                        var ek = new EdgeKey(q[k], q[(k + 1) & 3]);
                        if (!edgeToQ.TryGetValue(ek, out var l)) edgeToQ[ek] = l = new List<int>(2);
                        l.Add(qi);
                    }
                }
                var vis = new bool[bQuads.Count];
                var shells = new List<List<int>>();
                for (int seed = 0; seed < bQuads.Count; seed++)
                {
                    if (vis[seed]) continue;
                    var sh = new List<int> { seed };
                    vis[seed] = true;
                    var bfs = new Queue<int>();
                    bfs.Enqueue(seed);
                    while (bfs.Count > 0)
                    {
                        int cur = bfs.Dequeue();
                        var q = bQuads[cur];
                        for (int k = 0; k < 4; k++)
                        {
                            foreach (int nb in edgeToQ[new EdgeKey(q[k], q[(k + 1) & 3])])
                                if (!vis[nb]) { vis[nb] = true; sh.Add(nb); bfs.Enqueue(nb); }
                        }
                    }
                    shells.Add(sh);
                }
                if (shells.Count > 1)
                {
                    int largest = 0;
                    for (int i = 1; i < shells.Count; i++)
                        if (shells[i].Count > shells[largest].Count) largest = i;
                    double bigScore = double.MaxValue * 0.5;
                    for (int si = 0; si < shells.Count; si++)
                    {
                        if (si == largest) continue;
                        var sh = shells[si];
                        int step = Math.Max(1, sh.Count / 64);
                        for (int j = 0; j < sh.Count; j += step)
                        {
                            var q = bQuads[sh[j]];
                            Vector3d qc = 0.25 * (hexMesh.Vertices[q[0]] + hexMesh.Vertices[q[1]] + hexMesh.Vertices[q[2]] + hexMesh.Vertices[q[3]]);
                            pts.Add((qc, bigScore));
                        }
                    }
                }
            }

            double t2 = inputToHexThresh * inputToHexThresh;
            int stepIn = Math.Max(1, feat.Centroid.Length / Math.Max(1, maxTriSamples));
            for (int i = 0; i < feat.Centroid.Length; i += stepIn)
            {
                Vector3d c = feat.Centroid[i];
                skinTree.FindNearestTriangle(c, out double d2);
                if (d2 > t2) pts.Add((c, d2));
            }

            if (inputMeshForVerts != null)
            {
                int stepV = Math.Max(1, inputMeshForVerts.VertexCount / Math.Max(1, maxTriSamples));
                int vi = 0;
                foreach (int vid in inputMeshForVerts.VertexIndices())
                {
                    if ((vi++ % stepV) != 0) continue;
                    Vector3d vp = inputMeshForVerts.GetVertex(vid);
                    skinTree.FindNearestTriangle(vp, out double vd2);
                    if (vd2 > t2) pts.Add((vp, vd2));
                }

                int creaseChecks = 0;
                for (int i = 0; i < feat.TriIds.Length && creaseChecks < maxTriSamples; i++)
                {
                    if (!feat.HasCrease[i] && !feat.HasCorner[i]) continue;
                    Vector3d a = inputMeshForVerts.GetVertex(feat.V0[i]);
                    Vector3d b = inputMeshForVerts.GetVertex(feat.V1[i]);
                    Vector3d c = inputMeshForVerts.GetVertex(feat.V2[i]);
                    Vector3d m0 = 0.5 * (a + b);
                    Vector3d m1 = 0.5 * (b + c);
                    Vector3d m2 = 0.5 * (c + a);
                    skinTree.FindNearestTriangle(m0, out double d0); if (d0 > t2) pts.Add((m0, d0));
                    skinTree.FindNearestTriangle(m1, out double d1); if (d1 > t2) pts.Add((m1, d1));
                    skinTree.FindNearestTriangle(m2, out double d2m); if (d2m > t2) pts.Add((m2, d2m));
                    creaseChecks += 3;
                }
            }

            double h2 = hexToInputThresh * hexToInputThresh;
            int stepQ = Math.Max(1, bQuads.Count / 4000);
            for (int i = 0; i < bQuads.Count; i += stepQ)
            {
                var q = bQuads[i];
                Vector3d p0 = hexMesh.Vertices[q[0]], p1 = hexMesh.Vertices[q[1]];
                Vector3d p2 = hexMesh.Vertices[q[2]], p3 = hexMesh.Vertices[q[3]];
                Vector3d qc = 0.25 * (p0 + p1 + p2 + p3);
                inputTree.FindNearestTriangle(qc, out double d2);
                if (d2 > h2) pts.Add((qc, d2));

                // Also sample boundary edge midpoints to catch 1D ridge/crease chamfer error directly.
                Vector3d em0 = 0.5 * (p0 + p1), em1 = 0.5 * (p1 + p2);
                Vector3d em2 = 0.5 * (p2 + p3), em3 = 0.5 * (p3 + p0);
                inputTree.FindNearestTriangle(em0, out double ed0); if (ed0 > h2) pts.Add((em0, ed0));
                inputTree.FindNearestTriangle(em1, out double ed1); if (ed1 > h2) pts.Add((em1, ed1));
                inputTree.FindNearestTriangle(em2, out double ed2); if (ed2 > h2) pts.Add((em2, ed2));
                inputTree.FindNearestTriangle(em3, out double ed3); if (ed3 > h2) pts.Add((em3, ed3));
            }

            if (inputMeshForVerts != null && bQuads.Count > 0)
            {
                var seenHexV = new HashSet<int>();
                int checkedHexV = 0;
                for (int i = 0; i < bQuads.Count && checkedHexV < 8000; i++)
                {
                    var q = bQuads[i];
                    for (int k = 0; k < 4 && checkedHexV < 8000; k++)
                    {
                        int hv = q[k];
                        if (!seenHexV.Add(hv)) continue;
                        checkedHexV++;
                        Vector3d vp = hexMesh.Vertices[hv];
                        inputTree.FindNearestTriangle(vp, out double vd2);
                        if (vd2 > h2) pts.Add((vp, vd2));
                    }
                }
            }

            pts.Sort((a, b) => b.d2.CompareTo(a.d2));
            if (pts.Count > maxPts) pts.RemoveRange(maxPts, pts.Count - maxPts);
            feTotalSw.Stop();
            if (timings != null) timings.SamplingMs += Math.Max(0.0, feTotalSw.Elapsed.TotalMilliseconds - feBvhMs);
            return pts;
        }

        static OctreeDualResult ExtractAndFit(
            DMesh3 mesh,
            DMeshAABBTree3 tree,
            AxisAlignedBox3d bounds,
            double diag,
            SurfaceTopologyStats inputTopo,
            OctreeDualOptions opts,
            List<OctreeNode> nodes,
            Vector3d origin,
            double finestH,
            int maxDepth,
            Func<bool> timedOut,
            out SpikeHexMesh rawHexOut,
            out bool rawTopoOk,
            out List<Vector3d> topoTroublePts,
            bool cullExterior = false,
            Func<int, int, int, int> findLeafAt = null,
            PrepPhaseTimings timings = null)
        {
            rawHexOut = null;
            rawTopoOk = false;
            topoTroublePts = new List<Vector3d>();
            var res = new OctreeDualResult();

            var leaves = new List<OctreeNode>();
            var nodeToLeafIdx = cullExterior ? new int[nodes.Count] : null;
            if (nodeToLeafIdx != null) Array.Fill(nodeToLeafIdx, -1);
            for (int nid = 0; nid < nodes.Count; nid++)
            {
                var n = nodes[nid];
                if (n.IsLeaf)
                {
                    if (nodeToLeafIdx != null) nodeToLeafIdx[nid] = leaves.Count;
                    leaves.Add(n);
                }
            }
            res.OctreeLeaves = leaves.Count;

            bool[] keep1 = null;
            bool[] keep2 = null;
            if (cullExterior && findLeafAt != null && leaves.Count > 64)
            {
                int lc = leaves.Count;
                var coreKeep = new bool[lc];
                var cullSw = Stopwatch.StartNew();
                tree.WindingNumber(bounds.Center); // warm ExactWindingCache before parallel reads
                Parallel.For(0, lc, li =>
                {
                    var lf = leaves[li];
                    if (lf.NearSurface || (lf.Tris != null && lf.Tris.Length > 0))
                    {
                        coreKeep[li] = true;
                        return;
                    }
                    Vector3d wc = new Vector3d(
                        origin.x + (lf.X + 0.5 * lf.Size) * finestH,
                        origin.y + (lf.Y + 0.5 * lf.Size) * finestH,
                        origin.z + (lf.Z + 0.5 * lf.Size) * finestH);
                    if (bounds.Contains(wc) && tree.WindingNumber(wc) > 0.5)
                        coreKeep[li] = true;
                });
                cullSw.Stop();
                if (timings != null) timings.SamplingMs += cullSw.Elapsed.TotalMilliseconds;

                void MarkLeafSiblings(int parentNid, bool[] mask, bool[] parentDone)
                {
                    if (parentNid < 0 || parentDone[parentNid]) return;
                    parentDone[parentNid] = true;
                    var ch = nodes[parentNid].Children;
                    for (int ci = 0; ci < 8; ci++)
                    {
                        int cid = ch[ci];
                        if (nodes[cid].IsLeaf)
                        {
                            int li = nodeToLeafIdx[cid];
                            if (li >= 0) mask[li] = true;
                        }
                    }
                }

                bool[] ExpandOneRing(bool[] prev)
                {
                    var next = new bool[lc];
                    var parentDone = new bool[nodes.Count];
                    for (int li = 0; li < lc; li++)
                    {
                        if (!prev[li]) continue;
                        next[li] = true;
                        var lf = leaves[li];
                        MarkLeafSiblings(lf.ParentId, next, parentDone);
                        int x = lf.X, y = lf.Y, z = lf.Z, s = lf.Size;
                        int[] xs = { x - 1, x, x + s - 1, x + s };
                        int[] ys = { y - 1, y, y + s - 1, y + s };
                        int[] zs = { z - 1, z, z + s - 1, z + s };
                        for (int ix = 0; ix < 4; ix++)
                        {
                            int px = xs[ix];
                            bool inX = ix == 1 || ix == 2;
                            for (int iy = 0; iy < 4; iy++)
                            {
                                int py = ys[iy];
                                bool inY = iy == 1 || iy == 2;
                                for (int iz = 0; iz < 4; iz++)
                                {
                                    if (inX && inY && (iz == 1 || iz == 2)) continue;
                                    int pz = zs[iz];
                                    int nbNid = findLeafAt(px, py, pz);
                                    if (nbNid < 0) continue;
                                    int nbLi = nodeToLeafIdx[nbNid];
                                    if (nbLi >= 0)
                                    {
                                        next[nbLi] = true;
                                        MarkLeafSiblings(nodes[nbNid].ParentId, next, parentDone);
                                    }
                                }
                            }
                        }
                    }
                    return next;
                }

                keep1 = ExpandOneRing(coreKeep);
                keep2 = ExpandOneRing(keep1);
            }

            int G = TransitionSchemesData.GridScale;
            var primal = new IntPrimalMesh();
            var polyInKeep1 = keep2 != null ? new List<bool>(leaves.Count) : null;
            for (int li = 0; li < leaves.Count; li++)
            {
                if ((li & 4095) == 0 && timedOut())
                {
                    res.Status = HexMeshStatus.Timeout;
                    res.Reason = "timeout during primal assembly";
                    return res;
                }
                if (keep2 != null && !keep2[li]) continue;
                var lf = leaves[li];
                primal.AddCube(new Int3(lf.X * G, lf.Y * G, lf.Z * G), lf.Size * G, lf.Depth);
                if (polyInKeep1 != null) polyInKeep1.Add(keep1[li]);
            }

            if (timedOut())
            {
                res.Status = HexMeshStatus.Timeout;
                res.Reason = "timeout after primal assembly";
                return res;
            }

            bool[] tVerts = new bool[primal.Verts.Count];
            int tCount = 0;
            int maxCoord = G * (1 << maxDepth);
            for (int vid = 0; vid < primal.Verts.Count; vid++)
            {
                var ps = primal.V2P[vid];
                if (ps.Count == 0) continue;
                int minL = int.MaxValue, maxL = -1;
                bool allInKeep1 = true;
                foreach (int pid in ps)
                {
                    if (polyInKeep1 != null && !polyInKeep1[pid]) { allInKeep1 = false; break; }
                    int lbl = primal.PolyLabels[pid];
                    if (lbl < minL) minL = lbl;
                    if (lbl > maxL) maxL = lbl;
                }
                if (!allInKeep1 || minL == maxL) continue;
                int coarseSize = G * (1 << (maxDepth - minL));
                Int3 p = primal.Verts[vid];
                bool onOuterDomain = p.X == 0 || p.Y == 0 || p.Z == 0 ||
                                     p.X == maxCoord || p.Y == maxCoord || p.Z == maxCoord;
                if (!onOuterDomain && p.X % coarseSize == 0 && p.Y % coarseSize == 0 && p.Z % coarseSize == 0)
                {
                    int oddCount = ((p.X / coarseSize) & 1) + ((p.Y / coarseSize) & 1) + ((p.Z / coarseSize) & 1);
                    if (oddCount == 2)
                    {
                        tVerts[vid] = true;
                        tCount++;
                    }
                }
            }

            IntPrimalMesh conforming = primal;
            if (tCount > 0)
            {
                try
                {
                    conforming = TransitionInstaller.Install(primal, tVerts, out int installed);
                    res.SchemesInstalled = installed;
                }
                catch (Exception ex)
                {
                    res.Status = HexMeshStatus.DualizationFailed;
                    res.Reason = $"transition install failed: {ex.Message}";
                    return res;
                }
            }

            if (timedOut())
            {
                res.Status = HexMeshStatus.Timeout;
                res.Reason = "timeout after transition install";
                return res;
            }

            double unitToWorld = finestH / G;
            int np = conforming.PolyFaces.Count;
            var dualVerts = new Vector3d[np];
            var polyRestEdge = new double[np];
            Parallel.For(0, np, pid =>
            {
                var pv = conforming.P2V[pid];
                double sx = 0, sy = 0, sz = 0;
                int minX = int.MaxValue, maxX = int.MinValue;
                foreach (int vid in pv)
                {
                    Int3 v = conforming.Verts[vid];
                    sx += v.X; sy += v.Y; sz += v.Z;
                    if (v.X < minX) minX = v.X;
                    if (v.X > maxX) maxX = v.X;
                }
                double inv = 1.0 / pv.Count;
                dualVerts[pid] = new Vector3d(
                    origin.x + (sx * inv) * unitToWorld,
                    origin.y + (sy * inv) * unitToWorld,
                    origin.z + (sz * inv) * unitToWorld);
                polyRestEdge[pid] = Math.Max(finestH * 0.25, (maxX - minX) * unitToWorld);
            });

            // Single-pass surface classification + parallel deterministic dualization into per-vertex slots.
            bool[] confVertOnSurface = conforming.ComputeSurfaceVerts();
            int ncv = conforming.Verts.Count;
            var slotHex = new int[ncv][];
            var slotCentroid = new Vector3d[ncv];
            var slotRestEdge = new double[ncv];
            var slotNonHex = new bool[ncv];

            Parallel.For(0, ncv, vid =>
            {
                if (conforming.V2P[vid].Count == 0 || confVertOnSurface[vid]) return;

                var ve = conforming.V2E[vid];
                if (ve.Count != 6 || conforming.V2P[vid].Count != 8) { slotNonHex[vid] = true; return; }

                var quads = new List<int[]>(6);
                bool ok = true;
                foreach (int eid in ve)
                {
                    if (conforming.E2P[eid].Count != 4 || !conforming.TryGetEdgeOrderedPolyRing(eid, out var ring) || ring.Count != 4)
                    { ok = false; break; }
                    quads.Add(ring.ToArray());
                }
                if (!ok || !TryAssembleHexFromQuads(quads, out int[] hex)) { slotNonHex[vid] = true; return; }

                SpikeHexMesh.EnsurePositiveOrientation(hex, dualVerts);
                Vector3d c = Vector3d.Zero;
                double re = 0.0;
                for (int i = 0; i < 8; i++)
                {
                    c += dualVerts[hex[i]];
                    re += polyRestEdge[hex[i]];
                }
                slotHex[vid] = hex;
                slotCentroid[vid] = c * 0.125;
                slotRestEdge[vid] = re * 0.125;
            });

            var candidateHexes = new List<int[]>();
            var candidateRestEdge = new List<double>();
            var candidateCentroids = new List<Vector3d>();
            int nonHexCount = 0;
            for (int vid = 0; vid < ncv; vid++)
            {
                if (slotNonHex[vid]) { nonHexCount++; continue; }
                var hex = slotHex[vid];
                if (hex == null) continue;
                candidateHexes.Add(hex);
                candidateCentroids.Add(slotCentroid[vid]);
                candidateRestEdge.Add(slotRestEdge[vid]);
            }

            res.NonHexDualCells = nonHexCount;
            if (candidateHexes.Count == 0)
            {
                res.Status = HexMeshStatus.DualizationFailed;
                res.Reason = $"no interior dual hexes produced (nonHex={nonHexCount})";
                return res;
            }

            // Inside selection via exact winding number (warm cache once, then parallel-safe)
            var selSw = Stopwatch.StartNew();
            var selected = new bool[candidateHexes.Count];
            tree.WindingNumber(bounds.Center);
            if (candidateHexes.Count >= 512)
            {
                Parallel.For(0, candidateHexes.Count, hid =>
                {
                    if (!timedOut() && bounds.Contains(candidateCentroids[hid]) && tree.WindingNumber(candidateCentroids[hid]) > 0.5)
                        selected[hid] = true;
                });
                if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
            }
            else
            {
                for (int hid = 0; hid < candidateHexes.Count; hid++)
                {
                    if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
                    if (bounds.Contains(candidateCentroids[hid]) && tree.WindingNumber(candidateCentroids[hid]) > 0.5)
                        selected[hid] = true;
                }
            }
            selSw.Stop();
            if (timings != null) timings.SamplingMs += selSw.Elapsed.TotalMilliseconds;
            int selCount = 0;
            for (int hid = 0; hid < selected.Length; hid++) if (selected[hid]) selCount++;

            // Remove disconnected winding-number specks and fill spurious trapped pockets
            int pruneChanged = PruneExtraComponentsAndFillSpuriousCavities(candidateHexes, selected, inputTopo, candidateCentroids, topoTroublePts);
            if (pruneChanged > 0)
            {
                selCount = 0;
                for (int hid = 0; hid < selected.Length; hid++) if (selected[hid]) selCount++;
                if (opts.DebugLog)
                    Console.WriteLine($"[OctreeDual] prune/fill (pre-pinch) modified {pruneChanged} hexes -> {selCount} selected");
            }

            if (selCount == 0)
            {
                res.Status = HexMeshStatus.TopologyMismatch;
                res.Reason = "zero hex centroids inside input surface";
                return res;
            }
            if (selCount > opts.MaxHexes)
            {
                res.Status = HexMeshStatus.HexBudgetExceeded;
                res.Reason = $"selected {selCount} hexes > budget {opts.MaxHexes}";
                return res;
            }

            if (!RepairManifoldPinches(candidateHexes, selected, candidateCentroids, tree, opts.DebugLog, out string pinchFail, topoTroublePts))
            {
                res.Status = HexMeshStatus.ManifoldRepairFailed;
                res.Reason = pinchFail;
                rawHexOut = CompactHexMesh(dualVerts, candidateHexes, selected, candidateRestEdge, out _);
                return res;
            }

            // Re-run prune/fill in case pinch repair detached a speck or trapped a pocket
            int postPruneChanged = PruneExtraComponentsAndFillSpuriousCavities(candidateHexes, selected, inputTopo, candidateCentroids, topoTroublePts);
            if (postPruneChanged > 0)
            {
                selCount = 0;
                for (int hid = 0; hid < selected.Length; hid++) if (selected[hid]) selCount++;
                if (opts.DebugLog)
                    Console.WriteLine($"[OctreeDual] prune/fill (post-pinch) modified {postPruneChanged} hexes -> {selCount} selected");
                if (selCount > 0 && selCount <= opts.MaxHexes)
                {
                    if (!RepairManifoldPinches(candidateHexes, selected, candidateCentroids, tree, opts.DebugLog, out string pinchFail2, topoTroublePts))
                    {
                        res.Status = HexMeshStatus.ManifoldRepairFailed;
                        res.Reason = pinchFail2;
                        rawHexOut = CompactHexMesh(dualVerts, candidateHexes, selected, candidateRestEdge, out _);
                        return res;
                    }
                }
            }

            var hexMesh = CompactHexMesh(dualVerts, candidateHexes, selected, candidateRestEdge, out double[] hexRestEdge);
            rawHexOut = hexMesh;
            if (hexMesh.NumHexes == 0)
            {
                res.Status = HexMeshStatus.TopologyMismatch;
                res.Reason = "zero hexes remain after manifold repair";
                return res;
            }
            if (hexMesh.NumHexes > opts.MaxHexes)
            {
                res.Status = HexMeshStatus.HexBudgetExceeded;
                res.Reason = $"hex count {hexMesh.NumHexes} > budget {opts.MaxHexes}";
                return res;
            }

            string preReason = HexMeshOracle.NotValidReason(hexMesh, inputTopo);
            if (preReason != null)
            {
                res.HexMesh = hexMesh;
                res.Status = HexMeshStatus.TopologyMismatch;
                res.Reason = $"pre-fit oracle: {preReason}";
                return res;
            }
            rawTopoOk = true;

            var rawQual = HexQualityMetrics.Evaluate(hexMesh);
            var mbdSw = Stopwatch.StartNew();
            double maxRawDist = ComputeMaxBoundaryDistance(hexMesh, tree);
            mbdSw.Stop();
            if (timings != null) timings.SamplingMs += mbdSw.Elapsed.TotalMilliseconds;
            bool skipPillow = !opts.ForcePillow && maxRawDist <= 1e-12 * diag && rawQual.MinSJ >= 0.999;

            if (!skipPillow)
            {
                res.Pillowed = true;
                ApplyInwardPillowLayer(hexMesh, hexRestEdge, out double[] newRestEdge);
                hexRestEdge = newRestEdge;
            }

            if (opts.HardFinalHexCap > 0 && hexMesh.NumHexes > opts.HardFinalHexCap)
            {
                res.Status = HexMeshStatus.HexBudgetExceeded;
                res.Reason = $"post-pillow hex count {hexMesh.NumHexes} > hard cap {opts.HardFinalHexCap}";
                return res;
            }

            if (opts.EnableFitting && !skipPillow)
            {
                var fitRes = GaranzhaUntangler3D.FitAndUntangle(
                    hexMesh, mesh, tree, hexRestEdge, diag,
                    new FitterSettings { TimedOut = timedOut });
                res.FitValid = fitRes.ValidAfterFit;
                res.UntangleStages = fitRes.UntangleStagesUsed;
                res.FitIterations = fitRes.FitIterationsUsed;
                res.CreaseVerticesSnapped = fitRes.CreaseVerticesSnapped;

                if (timedOut())
                {
                    res.HexMesh = hexMesh;
                    res.Status = HexMeshStatus.Timeout;
                    res.Reason = "timed out during fitting/untangling";
                    return res;
                }
                if (!fitRes.ValidAfterFit)
                {
                    res.HexMesh = hexMesh;
                    res.Status = HexMeshStatus.UntangleFailed;
                    res.Reason = $"fitting/untangling left invalid hexes after {fitRes.UntangleStagesUsed} stages";
                    return res;
                }
            }
            else
            {
                res.FitValid = true;
            }

            res.HexMesh = hexMesh;
            res.Status = HexMeshStatus.Success;
            return res;
        }

        static bool TryAssembleHexFromQuads(List<int[]> quads, out int[] hex)
        {
            hex = null;
            if (quads.Count != 6) return false;
            int[] q0 = quads[0];
            int v0 = q0[0], v1 = q0[1], v2 = q0[2], v3 = q0[3];

            int FindOpp(int a, int b, out int oppA, out int oppB)
            {
                oppA = oppB = -1;
                for (int qi = 1; qi < 6; qi++)
                {
                    var q = quads[qi];
                    for (int k = 0; k < 4; k++)
                    {
                        if (q[k] == a && q[(k + 1) & 3] == b)
                        { oppB = q[(k + 2) & 3]; oppA = q[(k + 3) & 3]; return qi; }
                        if (q[k] == b && q[(k + 1) & 3] == a)
                        { oppA = q[(k + 2) & 3]; oppB = q[(k + 3) & 3]; return qi; }
                    }
                }
                return -1;
            }

            if (FindOpp(v0, v1, out int v4, out int v5) < 0) return false;
            if (FindOpp(v1, v2, out int v5b, out int v6) < 0 || v5b != v5) return false;
            if (FindOpp(v2, v3, out int v6b, out int v7) < 0 || v6b != v6) return false;
            if (FindOpp(v3, v0, out int v7b, out int v4b) < 0 || v7b != v7 || v4b != v4) return false;

            hex = new[] { v0, v1, v2, v3, v4, v5, v6, v7 };
            return new HashSet<int>(hex).Count == 8;
        }

        static int PruneExtraComponentsAndFillSpuriousCavities(
            List<int[]> candidateHexes,
            bool[] selected,
            SurfaceTopologyStats inputTopo,
            List<Vector3d> centroids = null,
            List<Vector3d> troublePts = null)
        {
            if (inputTopo == null) return 0;
            bool pruneComponents = inputTopo.Components == 1;
            bool fillCavities = inputTopo.Shells == inputTopo.Components;
            if (!pruneComponents && !fillCavities) return 0;

            int n = candidateHexes.Count;
            if (n == 0) return 0;

            // Build face-adjacency between candidate hexes via QuadKey.
            var adj = new int[n * 6];
            Array.Fill(adj, -1);
            var faceOwner = new Dictionary<QuadKey, (int hid, int f)>(n * 3);
            for (int hid = 0; hid < n; hid++)
            {
                var h = candidateHexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faceOwner.TryGetValue(fk, out var other))
                    {
                        adj[hid * 6 + f] = other.hid;
                        adj[other.hid * 6 + other.f] = hid;
                    }
                    else
                    {
                        faceOwner[fk] = (hid, f);
                    }
                }
            }

            int changed = 0;
            var bfs = new Queue<int>();

            if (pruneComponents)
            {
                var comp = new int[n];
                Array.Fill(comp, -1);
                int bestComp = -1;
                int bestSize = 0;
                int compCount = 0;

                for (int hid = 0; hid < n; hid++)
                {
                    if (!selected[hid] || comp[hid] >= 0) continue;
                    int cid = compCount++;
                    int size = 0;
                    comp[hid] = cid;
                    bfs.Enqueue(hid);
                    while (bfs.Count > 0)
                    {
                        int cur = bfs.Dequeue();
                        size++;
                        int baseIdx = cur * 6;
                        for (int f = 0; f < 6; f++)
                        {
                            int nb = adj[baseIdx + f];
                            if (nb >= 0 && selected[nb] && comp[nb] < 0)
                            {
                                comp[nb] = cid;
                                bfs.Enqueue(nb);
                            }
                        }
                    }
                    if (size > bestSize)
                    {
                        bestSize = size;
                        bestComp = cid;
                    }
                }

                if (compCount > 1 && bestComp >= 0)
                {
                    int totalSel = 0;
                    int nonBest = 0;
                    for (int hid = 0; hid < n; hid++)
                    {
                        if (!selected[hid]) continue;
                        totalSel++;
                        if (comp[hid] != bestComp) nonBest++;
                    }
                    if (nonBest <= Math.Max(12, totalSel / 10))
                    {
                        for (int hid = 0; hid < n; hid++)
                        {
                            if (selected[hid] && comp[hid] != bestComp)
                            {
                                selected[hid] = false;
                                if (troublePts != null && centroids != null) troublePts.Add(centroids[hid]);
                                changed++;
                            }
                        }
                    }
                }
            }

            if (fillCavities)
            {
                var extReach = new bool[n];
                for (int hid = 0; hid < n; hid++)
                {
                    if (selected[hid]) continue;
                    int baseIdx = hid * 6;
                    bool onOuter = false;
                    for (int f = 0; f < 6; f++)
                    {
                        if (adj[baseIdx + f] < 0) { onOuter = true; break; }
                    }
                    if (onOuter)
                    {
                        extReach[hid] = true;
                        bfs.Enqueue(hid);
                    }
                }

                while (bfs.Count > 0)
                {
                    int cur = bfs.Dequeue();
                    int baseIdx = cur * 6;
                    for (int f = 0; f < 6; f++)
                    {
                        int nb = adj[baseIdx + f];
                        if (nb >= 0 && !selected[nb] && !extReach[nb])
                        {
                            extReach[nb] = true;
                            bfs.Enqueue(nb);
                        }
                    }
                }

                int totalSel = 0;
                int pocketCount = 0;
                for (int hid = 0; hid < n; hid++)
                {
                    if (selected[hid]) totalSel++;
                    else if (!extReach[hid]) pocketCount++;
                }
                if (pocketCount > 0 && pocketCount <= Math.Max(12, totalSel / 4))
                {
                    for (int hid = 0; hid < n; hid++)
                    {
                        if (!selected[hid] && !extReach[hid])
                        {
                            selected[hid] = true;
                            if (troublePts != null && centroids != null) troublePts.Add(centroids[hid]);
                            changed++;
                        }
                    }
                }
            }

            return changed;
        }

        static bool RepairManifoldPinches(
            List<int[]> hexes,
            bool[] selected,
            List<Vector3d> centroids,
            DMeshAABBTree3 tree,
            bool debug,
            out string failReason,
            List<Vector3d> troublePts = null)
        {
            failReason = "";
            var selVerts = new HashSet<int>();
            for (int hid = 0; hid < hexes.Count; hid++)
            {
                if (!selected[hid]) continue;
                var h = hexes[hid];
                for (int i = 0; i < 8; i++) selVerts.Add(h[i]);
            }

            var edgeToHex = new Dictionary<EdgeKey, List<int>>();
            var vtxToHex = new Dictionary<int, List<int>>();
            for (int hid = 0; hid < hexes.Count; hid++)
            {
                var h = hexes[hid];
                if (!selected[hid])
                {
                    bool touches = false;
                    for (int i = 0; i < 8; i++) if (selVerts.Contains(h[i])) { touches = true; break; }
                    if (!touches) continue;
                }
                for (int e = 0; e < 12; e++)
                {
                    var le = SpikeHexMesh.LocalEdges[e];
                    var ek = new EdgeKey(h[le[0]], h[le[1]]);
                    if (!edgeToHex.TryGetValue(ek, out var l)) edgeToHex[ek] = l = new List<int>(4);
                    l.Add(hid);
                }
                for (int i = 0; i < 8; i++)
                {
                    if (!vtxToHex.TryGetValue(h[i], out var l)) vtxToHex[h[i]] = l = new List<int>(8);
                    l.Add(hid);
                }
            }

            for (int pass = 0; pass < 24; pass++)
            {
                var faceCount = new Dictionary<QuadKey, int>();
                for (int hid = 0; hid < hexes.Count; hid++)
                {
                    if (!selected[hid]) continue;
                    var h = hexes[hid];
                    for (int f = 0; f < 6; f++)
                    {
                        var lf = SpikeHexMesh.LocalFaces[f];
                        var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                        faceCount[fk] = faceCount.TryGetValue(fk, out int c) ? c + 1 : 1;
                    }
                }

                var bQuads = new List<int[]>();
                var edgeBQ = new Dictionary<EdgeKey, List<int>>();
                var vtxBQ = new Dictionary<int, List<int>>();
                for (int hid = 0; hid < hexes.Count; hid++)
                {
                    if (!selected[hid]) continue;
                    var h = hexes[hid];
                    for (int f = 0; f < 6; f++)
                    {
                        var lf = SpikeHexMesh.LocalFaces[f];
                        var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                        if (faceCount[fk] != 1) continue;
                        int qid = bQuads.Count;
                        var q = new[] { h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]] };
                        bQuads.Add(q);
                        for (int k = 0; k < 4; k++)
                        {
                            var ek = new EdgeKey(q[k], q[(k + 1) & 3]);
                            if (!edgeBQ.TryGetValue(ek, out var el)) edgeBQ[ek] = el = new List<int>(4);
                            el.Add(qid);
                            if (!vtxBQ.TryGetValue(q[k], out var vl)) vtxBQ[q[k]] = vl = new List<int>(6);
                            vl.Add(qid);
                        }
                    }
                }

                bool fixedAny = false;
                foreach (var kv in edgeBQ)
                {
                    if (kv.Value.Count == 2) continue;
                    int bestAdd = -1; double bestDist = double.MaxValue;
                    var inc = edgeToHex[kv.Key];
                    foreach (int hid in inc)
                    {
                        if (selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 < bestDist) { bestDist = d2; bestAdd = hid; }
                    }
                    if (bestAdd >= 0) { selected[bestAdd] = true; troublePts?.Add(centroids[bestAdd]); fixedAny = true; continue; }
                    int worstSel = -1; double worstDist = -1;
                    foreach (int hid in inc)
                    {
                        if (!selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 > worstDist) { worstDist = d2; worstSel = hid; }
                    }
                    if (worstSel >= 0) { selected[worstSel] = false; troublePts?.Add(centroids[worstSel]); fixedAny = true; }
                }
                if (fixedAny) continue;

                foreach (var kv in vtxBQ)
                {
                    int vid = kv.Key;
                    var ql = kv.Value;
                    var qset = new HashSet<int>(ql);
                    var vis = new HashSet<int> { ql[0] };
                    var bfs = new Queue<int>();
                    bfs.Enqueue(ql[0]);
                    while (bfs.Count > 0)
                    {
                        int cur = bfs.Dequeue();
                        var q = bQuads[cur];
                        for (int k = 0; k < 4; k++)
                        {
                            int u = q[k], v = q[(k + 1) & 3];
                            if (u != vid && v != vid) continue;
                            foreach (int nb in edgeBQ[new EdgeKey(u, v)])
                                if (qset.Contains(nb) && vis.Add(nb)) bfs.Enqueue(nb);
                        }
                    }
                    if (vis.Count == ql.Count) continue;
                    var inc = vtxToHex[vid];
                    int bestAdd = -1; double bestDist = double.MaxValue;
                    foreach (int hid in inc)
                    {
                        if (selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 < bestDist) { bestDist = d2; bestAdd = hid; }
                    }
                    if (bestAdd >= 0) { selected[bestAdd] = true; troublePts?.Add(centroids[bestAdd]); fixedAny = true; continue; }
                    int worstSel = -1; double worstDist = -1;
                    foreach (int hid in inc)
                    {
                        if (!selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 > worstDist) { worstDist = d2; worstSel = hid; }
                    }
                    if (worstSel >= 0) { selected[worstSel] = false; troublePts?.Add(centroids[worstSel]); fixedAny = true; }
                }
                if (!fixedAny) return true;
            }

            failReason = "manifold pinches remained after 24 repair passes";
            if (debug) Console.WriteLine($"  [pinch] {failReason}");
            return false;
        }

        static SpikeHexMesh CompactHexMesh(
            Vector3d[] allVerts,
            List<int[]> allHexes,
            bool[] selected,
            List<double> allRestEdge,
            out double[] restEdge)
        {
            var mesh = new SpikeHexMesh();
            var vmap = new Dictionary<int, int>();
            var reList = new List<double>();
            int GetV(int oldV)
            {
                if (!vmap.TryGetValue(oldV, out int nv))
                {
                    nv = mesh.Vertices.Count;
                    mesh.Vertices.Add(allVerts[oldV]);
                    vmap[oldV] = nv;
                }
                return nv;
            }
            for (int hid = 0; hid < allHexes.Count; hid++)
            {
                if (!selected[hid]) continue;
                var h = allHexes[hid];
                var nh = new int[8];
                for (int i = 0; i < 8; i++) nh[i] = GetV(h[i]);
                mesh.Hexes.Add(nh);
                reList.Add(allRestEdge[hid]);
            }
            restEdge = reList.ToArray();
            return mesh;
        }

        static double ComputeMaxBoundaryDistance(SpikeHexMesh mesh, DMeshAABBTree3 tree)
        {
            var faceCount = new Dictionary<QuadKey, int>();
            foreach (var h in mesh.Hexes)
            {
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    faceCount[fk] = faceCount.TryGetValue(fk, out int c) ? c + 1 : 1;
                }
            }
            var bVerts = new HashSet<int>();
            foreach (var h in mesh.Hexes)
            {
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var fk = new QuadKey(h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]]);
                    if (faceCount[fk] != 1) continue;
                    for (int k = 0; k < 4; k++) bVerts.Add(h[lf[k]]);
                }
            }
            double maxD = 0.0;
            foreach (int vid in bVerts)
            {
                tree.FindNearestTriangle(mesh.Vertices[vid], out double d2);
                double d = Math.Sqrt(Math.Max(0.0, d2));
                if (d > maxD) maxD = d;
            }
            return maxD;
        }

        /// <summary>
        /// Insert 1 global inward pillow layer (ported from MIT cinolib/padding.cpp).
        /// </summary>
        static void ApplyInwardPillowLayer(SpikeHexMesh mesh, double[] oldRestEdge, out double[] newRestEdge)
        {
            int nvOrig = mesh.NumVertices;
            int nhOrig = mesh.NumHexes;

            var faceMap = new Dictionary<QuadKey, (int count, int[] verts, int hid)>();
            for (int hid = 0; hid < nhOrig; hid++)
            {
                var h = mesh.Hexes[hid];
                for (int f = 0; f < 6; f++)
                {
                    var lf = SpikeHexMesh.LocalFaces[f];
                    var q = new[] { h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]] };
                    var fk = new QuadKey(q[0], q[1], q[2], q[3]);
                    if (faceMap.TryGetValue(fk, out var cur))
                        faceMap[fk] = (cur.count + 1, cur.verts, cur.hid);
                    else
                        faceMap[fk] = (1, q, hid);
                }
            }

            var bQuads = new List<(int[] q, int hid)>();
            var vtxNormal = new Vector3d[nvOrig];
            var vtxMinEdge = new double[nvOrig];
            Array.Fill(vtxMinEdge, double.MaxValue);

            foreach (var h in mesh.Hexes)
            {
                for (int e = 0; e < 12; e++)
                {
                    var le = SpikeHexMesh.LocalEdges[e];
                    int a = h[le[0]], b = h[le[1]];
                    double len = (mesh.Vertices[b] - mesh.Vertices[a]).Length;
                    if (len > 0)
                    {
                        if (len < vtxMinEdge[a]) vtxMinEdge[a] = len;
                        if (len < vtxMinEdge[b]) vtxMinEdge[b] = len;
                    }
                }
            }

            var isBV = new bool[nvOrig];
            var vtxQuadNormals = new List<Vector3d>[nvOrig];
            foreach (var kv in faceMap)
            {
                if (kv.Value.count != 1) continue;
                var q = kv.Value.verts;
                bQuads.Add((q, kv.Value.hid));
                Vector3d p0 = mesh.Vertices[q[0]], p1 = mesh.Vertices[q[1]], p2 = mesh.Vertices[q[2]], p3 = mesh.Vertices[q[3]];
                Vector3d n = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
                double nl = n.Length;
                if (nl > 0) n /= nl;
                for (int k = 0; k < 4; k++)
                {
                    isBV[q[k]] = true;
                    vtxNormal[q[k]] += n;
                    (vtxQuadNormals[q[k]] ??= new List<Vector3d>(4)).Add(n);
                }
            }

            var vmap = new Dictionary<int, int>();
            var innerPos = new Vector3d[nvOrig];
            for (int vid = 0; vid < nvOrig; vid++)
            {
                if (!isBV[vid]) continue;
                Vector3d outer = mesh.Vertices[vid];
                int newVid = mesh.Vertices.Count;
                mesh.Vertices.Add(outer);
                vmap[vid] = newVid;

                Vector3d n = vtxNormal[vid];
                double nl = n.Length;
                if (nl > 0) n /= nl;
                double step = 0.22 * vtxMinEdge[vid];
                innerPos[vid] = outer - step * n;
            }

            var vtxHexes = new List<int>[nvOrig];
            for (int hid = 0; hid < nhOrig; hid++)
            {
                var h = mesh.Hexes[hid];
                for (int i = 0; i < 8; i++)
                    (vtxHexes[h[i]] ??= new List<int>(8)).Add(hid);
            }

            for (int vid = 0; vid < nvOrig; vid++)
            {
                if (!isBV[vid]) continue;
                Vector3d outer = mesh.Vertices[vid];
                Vector3d delta = innerPos[vid] - outer;
                var qns = vtxQuadNormals[vid];
                double[] scales = { 1.0, 0.5, 0.25, 0.1, 0.04, 0.015 };
                Vector3d chosen = outer + 0.005 * delta;
                foreach (double sc in scales)
                {
                    Vector3d cand = outer + sc * delta;
                    bool inwardOk = true;
                    Vector3d inward = outer - cand;
                    for (int qi = 0; qi < qns.Count; qi++)
                    {
                        if (inward.Dot(qns[qi]) <= 0.0) { inwardOk = false; break; }
                    }
                    if (!inwardOk) continue;

                    mesh.Vertices[vid] = cand;
                    bool ok = true;
                    foreach (int hid in vtxHexes[vid])
                    {
                        var h = mesh.Hexes[hid];
                        for (int c = 0; c < 8; c++)
                        {
                            var ct = SpikeHexMesh.CornerTets[c];
                            Vector3d pa = mesh.Vertices[h[ct[0]]], pb = mesh.Vertices[h[ct[1]]];
                            Vector3d pc = mesh.Vertices[h[ct[2]]], pd = mesh.Vertices[h[ct[3]]];
                            if (ExactPredicates.Orient3d(pd, pa, pb, pc) <= 0) { ok = false; break; }
                        }
                        if (!ok) break;
                        Vector3d p0 = mesh.Vertices[h[0]], p1 = mesh.Vertices[h[1]], p2 = mesh.Vertices[h[2]], p3 = mesh.Vertices[h[3]];
                        Vector3d p4 = mesh.Vertices[h[4]], p5 = mesh.Vertices[h[5]], p6 = mesh.Vertices[h[6]], p7 = mesh.Vertices[h[7]];
                        Vector3d x0 = (p1 - p0) + (p2 - p3) + (p5 - p4) + (p6 - p7);
                        Vector3d x1 = (p3 - p0) + (p2 - p1) + (p7 - p4) + (p6 - p5);
                        Vector3d x2 = (p4 - p0) + (p5 - p1) + (p6 - p2) + (p7 - p3);
                        if (ExactPredicates.Orient3d(Vector3d.Zero, x0, x1, x2) <= 0) { ok = false; break; }
                    }
                    if (ok) { chosen = cand; break; }
                }
                mesh.Vertices[vid] = chosen;
            }

            var reList = new List<double>(oldRestEdge.Length + bQuads.Count);
            reList.AddRange(oldRestEdge);
            foreach (var (q, parentHid) in bQuads)
            {
                // Do NOT call EnsurePositiveOrientation here: this ordering guarantees bottom face (0,3,2,1)
                // exactly opposes parent hex's outward boundary quad q = (0,1,2,3). If temporarily inverted,
                // Phase 1 of GaranzhaUntangler3D untangles it while preserving exact quad orientation.
                var ph = new[]
                {
                    q[0], q[1], q[2], q[3],
                    vmap[q[0]], vmap[q[1]], vmap[q[2]], vmap[q[3]]
                };
                mesh.Hexes.Add(ph);
                reList.Add(oldRestEdge[parentHid] * 0.5);
            }
            newRestEdge = reList.ToArray();
        }
    }
}
