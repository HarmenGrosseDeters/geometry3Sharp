// Option B: Adaptive strongly-balanced, paired octree-dual all-hex mesher.
// Stage 0 standalone spike (zero library changes).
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
        public int MaxOctreeDepth = 7;
        public int BaseDepth = 4;            // starting uniform refinement depth inside root
        public int SurfaceDepth = 4;         // target depth at surface (if adaptive)
        public bool UniformGrid = false;     // true for exact uniform cube/L-block canaries
        public int UniformCellsPerAxis = 4;  // used when UniformGrid = true
        public int MaxHexes = 250_000;
        public double TimeoutSeconds = 60.0;
        public bool AllowDepthRetry = true;
        public bool EnableFitting = true;
        public bool ForcePillow = false;     // only for diagnostics; default follows #3092 rule
        public bool DebugLog = false;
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
    }

    public sealed class OctreeNode
    {
        public int X, Y, Z; // integer min corner in units of finest cell (1 unit = GridScale in IntPrimalMesh)
        public int Size;    // integer side length (1 << (maxDepth - Depth))
        public int Depth;
        public int ParentId = -1;
        public int ChildIdx = -1;
        public int[] Children; // null if leaf, else length 8
        public bool IsLeaf => Children == null;
    }

    public static class OctreeDualMesher
    {
        public static OctreeDualResult Mesh(DMesh3 input, OctreeDualOptions opts = null)
        {
            opts ??= new OctreeDualOptions();
            var sw = Stopwatch.StartNew();
            var res = new OctreeDualResult();

            // 1. Clean input gate (v1 honest contract)
            string dirty = MeshRobustRepair.NotCleanReason(input, checkSelfIntersections: true);
            if (!string.IsNullOrEmpty(dirty))
            {
                res.Status = HexMeshStatus.NotCleanInput;
                res.Reason = dirty;
                res.WallSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            // Ensure outward orientation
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

            // 2. Exact power-of-two working frame for 2^k scale bit-identity.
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
            // Shift into origin-local frame ONLY if bounding box is far from origin; wait,
            // shifting by minB would break 2^k bit identity unless minB is exact power of two.
            // Scaling by 2^-scaleExp alone keeps exact mantissa bits and puts span in (0.5, 1.0].
            // To keep coordinates well-conditioned when far from origin, shift by exact power-of-two grid multiple!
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
            // Double-check shift invariant: under x' = 2^k * x, floor(2^-scaleExp * x) is identical!
            // Note: scaleExp = ceil(log2(2^k * span)) = k + ceil(log2(span)), so 2^-scaleExp * x' == 2^-origExp * x BIT FOR BIT.

            var tree = new DMeshAABBTree3(workMesh);
            tree.Build();
            double workDiag = workBounds.DiagonalLength;

            int startDepth = opts.UniformGrid ? opts.SurfaceDepth : opts.SurfaceDepth;
            int maxAttemptDepth = opts.AllowDepthRetry && !opts.UniformGrid
                ? Math.Min(opts.MaxOctreeDepth, Math.Max(startDepth + 2, opts.SurfaceDepth))
                : startDepth;

            bool TimedOut() => sw.Elapsed.TotalSeconds > opts.TimeoutSeconds;

            OctreeDualResult bestResult = null;
            for (int targetDepth = startDepth; targetDepth <= maxAttemptDepth; targetDepth++)
            {
                if (TimedOut())
                {
                    res.Status = HexMeshStatus.Timeout;
                    res.Reason = $"exceeded {opts.TimeoutSeconds:F1}s timeout";
                    break;
                }

                var attempt = RunSingleDepth(workMesh, tree, workBounds, workDiag, res.InputTopo, opts, targetDepth, TimedOut);
                attempt.DepthUsed = targetDepth;
                bestResult = attempt;

                if (attempt.Status == HexMeshStatus.Success ||
                    attempt.Status == HexMeshStatus.HexBudgetExceeded ||
                    attempt.Status == HexMeshStatus.Timeout)
                {
                    break;
                }
                if (opts.DebugLog)
                    Console.WriteLine($"  [depth {targetDepth}] status={attempt.Status} reason={attempt.Reason}");
                if (attempt.Status != HexMeshStatus.TopologyMismatch &&
                    attempt.Status != HexMeshStatus.ManifoldRepairFailed &&
                    attempt.Status != HexMeshStatus.UntangleFailed &&
                    attempt.Status != HexMeshStatus.OracleFailed)
                {
                    break;
                }
            }

            if (bestResult == null)
            {
                res.Status = HexMeshStatus.Timeout;
                res.WallSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            // Unshift and inverse-scale vertices by exact 2^scaleExp
            if (bestResult.HexMesh != null)
            {
                for (int i = 0; i < bestResult.HexMesh.Vertices.Count; i++)
                {
                    Vector3d p = bestResult.HexMesh.Vertices[i];
                    bestResult.HexMesh.Vertices[i] = new Vector3d(
                        Math.ScaleB(p.x + shiftX, scaleExp),
                        Math.ScaleB(p.y + shiftY, scaleExp),
                        Math.ScaleB(p.z + shiftZ, scaleExp));
                }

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

                // Compute symmetric Hausdorff distance on valid output (fast tolerance matching #3092)
                if (bestResult.Status == HexMeshStatus.Success)
                {
                    try
                    {
                        DMesh3 skin = bestResult.HexMesh.ExtractBoundaryDMesh3(out _, out _);
                        var hd = new MeshHausdorffDistance(skin, mesh)
                        {
                            Symmetric = true,
                            Tolerance = !bestResult.Pillowed && res.Diagonal > 0 ? 1e-13 * res.Diagonal : 0,
                            RelativeTolerance = !bestResult.Pillowed ? 1e-12 : 1e-3,
                            MaxSubdivisions = 2_000_000,
                            CancelF = TimedOut,
                        };
                        if (hd.Compute())
                        {
                            bestResult.HausdorffDist = hd.UpperBound;
                            bestResult.HausdorffRelDiag = res.Diagonal > 0 ? hd.UpperBound / res.Diagonal : 0.0;
                        }
                    }
                    catch (Exception ex)
                    {
                        bestResult.Reason = $"hausdorff warning: {ex.Message}";
                    }
                }
            }

            bestResult.InputTopo = res.InputTopo;
            bestResult.InputVolume = inputVol;
            bestResult.Diagonal = res.Diagonal;
            bestResult.WallSeconds = sw.Elapsed.TotalSeconds;
            return bestResult;
        }

        static OctreeDualResult RunSingleDepth(
            DMesh3 mesh,
            DMeshAABBTree3 tree,
            AxisAlignedBox3d bounds,
            double diag,
            SurfaceTopologyStats inputTopo,
            OctreeDualOptions opts,
            int targetDepth,
            Func<bool> timedOut)
        {
            var res = new OctreeDualResult { DepthUsed = targetDepth };

            // Determine octree root origin and finest cell size h
            Vector3d origin;
            double finestH;
            int maxDepth;
            if (opts.UniformGrid)
            {
                int n = Math.Max(1, opts.UniformCellsPerAxis);
                double span = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
                finestH = span / n;
                // Choose root grid large enough to cover object + 1 padding layer on each side
                int rootCells = 1;
                maxDepth = 0;
                while (rootCells < n + 4) { rootCells <<= 1; maxDepth++; }
                // Place primal grid nodes half a cell off bounds.Min so dual cube centroids align EXACTLY to bounds.Min!
                origin = new Vector3d(
                    bounds.Min.x - 1.5 * finestH,
                    bounds.Min.y - 1.5 * finestH,
                    bounds.Min.z - 1.5 * finestH);
            }
            else
            {
                maxDepth = targetDepth;
                int gridN = 1 << maxDepth;
                double span = Math.Max(bounds.Width, Math.Max(bounds.Height, bounds.Depth));
                // Padded root domain = 1.25 * span centered on bbox center
                double rootSize = span * 1.25;
                // Use power-of-two multiple of finestH for exact binary alignment where possible
                double rawH = rootSize / gridN;
                int hExp = (int)Math.Ceiling(Math.Log2(rawH));
                finestH = Math.ScaleB(1.0, hExp);
                rootSize = finestH * gridN;
                Vector3d center = bounds.Center;
                // Align origin relative to center so bbox stays strictly inside root with >= 2 cells margin
                origin = new Vector3d(
                    center.x - 0.5 * rootSize,
                    center.y - 0.5 * rootSize,
                    center.z - 0.5 * rootSize);
            }

            // Build octree nodes
            var nodes = new List<OctreeNode>
            {
                new OctreeNode { X = 0, Y = 0, Z = 0, Size = 1 << maxDepth, Depth = 0 }
            };

            void SplitNode(int nid)
            {
                var node = nodes[nid];
                if (!node.IsLeaf || node.Depth >= maxDepth) return;
                int hs = node.Size >> 1;
                node.Children = new int[8];
                for (int ci = 0; ci < 8; ci++)
                {
                    int childId = nodes.Count;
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
                    node.Children[ci] = childId;
                }
            }

            double NodeCenterDistToSurface(OctreeNode node, out Vector3d wc)
            {
                double s = node.Size * finestH;
                wc = new Vector3d(
                    origin.x + (node.X + 0.5 * node.Size) * finestH,
                    origin.y + (node.Y + 0.5 * node.Size) * finestH,
                    origin.z + (node.Z + 0.5 * node.Size) * finestH);
                int tid = tree.FindNearestTriangle(wc, out double distSq);
                if (tid == DMesh3.InvalidID) return double.MaxValue;
                return Math.Sqrt(Math.Max(0.0, distSq));
            }

            bool NodeNearBBox(OctreeNode node, double padFactor = 1.0)
            {
                double s = node.Size * finestH;
                double pad = padFactor * s;
                double x0 = origin.x + node.X * finestH - pad;
                double y0 = origin.y + node.Y * finestH - pad;
                double z0 = origin.z + node.Z * finestH - pad;
                return x0 <= bounds.Max.x && x0 + s + 2 * pad >= bounds.Min.x
                    && y0 <= bounds.Max.y && y0 + s + 2 * pad >= bounds.Min.y
                    && z0 <= bounds.Max.z && z0 + s + 2 * pad >= bounds.Min.z;
            }

            bool NodeInsideOrNear(OctreeNode node)
            {
                double dist = NodeCenterDistToSurface(node, out Vector3d wc);
                double diagHalf = 0.8660254037844386 * node.Size * finestH;
                if (dist <= diagHalf + 1e-12) return true;
                return tree.WindingNumber(wc) > 0.5;
            }

            // Build initial octree
            if (opts.UniformGrid)
            {
                var q = new Queue<int>();
                q.Enqueue(0);
                while (q.Count > 0)
                {
                    if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
                    int nid = q.Dequeue();
                    var node = nodes[nid];
                    if (node.Depth >= maxDepth) continue;
                    // Refine any node overlapping object bbox + 1 finest cell margin
                    double s = node.Size * finestH;
                    double pad = 2.0 * finestH;
                    double x0 = origin.x + node.X * finestH - pad;
                    double y0 = origin.y + node.Y * finestH - pad;
                    double z0 = origin.z + node.Z * finestH - pad;
                    bool hit = x0 <= bounds.Max.x && x0 + s + 2 * pad >= bounds.Min.x
                            && y0 <= bounds.Max.y && y0 + s + 2 * pad >= bounds.Min.y
                            && z0 <= bounds.Max.z && z0 + s + 2 * pad >= bounds.Min.z;
                    if (!hit) continue;
                    SplitNode(nid);
                    foreach (int c in node.Children) q.Enqueue(c);
                }
            }
            else
            {
                // Adaptive refinement: refine everywhere to BaseDepth inside/near bbox,
                // then refine near the surface up to targetDepth.
                int baseD = Math.Min(targetDepth, Math.Max(2, opts.BaseDepth));
                var q = new Queue<int>();
                q.Enqueue(0);
                while (q.Count > 0)
                {
                    if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
                    int nid = q.Dequeue();
                    var node = nodes[nid];
                    if (node.Depth >= targetDepth) continue;

                    bool shouldSplit = false;
                    if (node.Depth < 2)
                    {
                        shouldSplit = true;
                    }
                    else if (node.Depth < baseD && NodeNearBBox(node, 0.5) && NodeInsideOrNear(node))
                    {
                        shouldSplit = true;
                    }
                    else if (node.Depth < targetDepth && NodeNearBBox(node, 0.5))
                    {
                        double dist = NodeCenterDistToSurface(node, out _);
                        double diagHalf = 0.8660254037844386 * node.Size * finestH;
                        if (dist <= diagHalf * 1.15) shouldSplit = true;
                    }

                    if (shouldSplit)
                    {
                        SplitNode(nid);
                        foreach (int c in node.Children) q.Enqueue(c);
                        if (nodes.Count > opts.MaxHexes * 6)
                        {
                            res.Status = HexMeshStatus.HexBudgetExceeded;
                            res.Reason = $"octree nodes exceeded budget during refinement ({nodes.Count})";
                            return res;
                        }
                    }
                }
            }

            // Enforce strong 2:1 balancing + octree pairing (Livesu-Pitzalis-Cherchi 2021):
            //   1. Strong 2:1 balance: any two leaves sharing a face, edge, or vertex differ in depth by <= 1.
            //   2. Pairing: if ANY sibling (child of parent P) is split (not a leaf), all 8 children of P must be split!
            int FindLeafAt(int x, int y, int z)
            {
                int rootSize = 1 << maxDepth;
                if (x < 0 || y < 0 || z < 0 || x >= rootSize || y >= rootSize || z >= rootSize) return -1;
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

            void BalanceAndPair()
            {
                bool changed = true;
                while (changed)
                {
                    if (timedOut()) return;
                    changed = false;
                    int count = nodes.Count;
                    for (int nid = 0; nid < count; nid++)
                    {
                        var node = nodes[nid];
                        if (!node.IsLeaf)
                        {
                            // Pairing rule: if this node is split (not leaf), all its siblings must also be split!
                            if (node.ParentId >= 0)
                            {
                                var parent = nodes[node.ParentId];
                                foreach (int sib in parent.Children)
                                {
                                    if (nodes[sib].IsLeaf)
                                    {
                                        SplitNode(sib);
                                        changed = true;
                                    }
                                }
                            }
                            continue;
                        }

                        if (node.Depth <= 1) continue;
                        // Strong 2:1 balance: check 26 neighbors just outside [X, X+Size)x[Y, Y+Size)x[Z, Z+Size)
                        int s = node.Size;
                        int[] xs = { node.X - 1, node.X, node.X + s - 1, node.X + s };
                        int[] ys = { node.Y - 1, node.Y, node.Y + s - 1, node.Y + s };
                        int[] zs = { node.Z - 1, node.Z, node.Z + s - 1, node.Z + s };
                        foreach (int px in xs)
                        foreach (int py in ys)
                        foreach (int pz in zs)
                        {
                            if (px >= node.X && px < node.X + s &&
                                py >= node.Y && py < node.Y + s &&
                                pz >= node.Z && pz < node.Z + s) continue;
                            int nbId = FindLeafAt(px, py, pz);
                            if (nbId >= 0 && nodes[nbId].Depth < node.Depth - 1)
                            {
                                SplitNode(nbId);
                                changed = true;
                            }
                        }
                    }
                    if (nodes.Count > opts.MaxHexes * 6) break;
                }
            }

            if (!opts.UniformGrid)
                BalanceAndPair();

            if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }

            // Collect leaves
            var leaves = new List<OctreeNode>();
            foreach (var n in nodes) if (n.IsLeaf) leaves.Add(n);
            res.OctreeLeaves = leaves.Count;

            // Build exact-integer primal polyhedral mesh (coordinates in units of finestH / GridScale)
            int G = TransitionSchemesData.GridScale;
            var primal = new IntPrimalMesh();
            foreach (var lf in leaves)
            {
                primal.AddCube(new Int3(lf.X * G, lf.Y * G, lf.Z * G), lf.Size * G, lf.Depth);
            }

            // Detect transition vertices: vertices incident to polys of >= 2 refinement levels
            // that are corners of coarse cells (not hanging nodes).
            bool[] tVerts = new bool[primal.Verts.Count];
            int tCount = 0;
            for (int vid = 0; vid < primal.Verts.Count; vid++)
            {
                var ps = primal.V2P[vid];
                if (ps.Count == 0) continue;
                int minL = int.MaxValue, maxL = -1;
                foreach (int pid in ps)
                {
                    int lbl = primal.PolyLabels[pid];
                    if (lbl < minL) minL = lbl;
                    if (lbl > maxL) maxL = lbl;
                }
                if (minL == maxL) continue;
                // In a paired strongly-balanced octree, mark ONLY the center vertex of each
                // 2x2 coarse-to-4x4 fine transition face (exact coarse-grid multiples with
                // exactly 2 odd coordinates in units of coarseSize).
                // Do NOT call VertIsOnSurface(vid) here: hanging edges on coarse/fine interfaces
                // have E2P.Count < 4 before transitions are installed.
                int maxCoord = G * (1 << maxDepth);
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

            if (opts.DebugLog)
                Console.WriteLine($"  [depth {targetDepth}] leaves={leaves.Count} primalV={primal.Verts.Count} tVerts={tCount}");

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

            if (opts.DebugLog)
                Console.WriteLine($"  [depth {targetDepth}] schemes={res.SchemesInstalled} conformingV={conforming.Verts.Count} conformingP={conforming.PolyFaces.Count}");

            // Dualize interior primal vertices (with_clipped_cells = false)
            double unitToWorld = finestH / G;
            var dualVerts = new Vector3d[conforming.PolyFaces.Count];
            var polyRestEdge = new double[conforming.PolyFaces.Count];
            for (int pid = 0; pid < conforming.PolyFaces.Count; pid++)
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
            }

            var candidateHexes = new List<int[]>();
            var candidateRestEdge = new List<double>();
            var candidateCentroids = new List<Vector3d>();
            int nonHexCount = 0;

            for (int vid = 0; vid < conforming.Verts.Count; vid++)
            {
                if (conforming.V2P[vid].Count == 0) continue;
                if (conforming.VertIsOnSurface(vid)) continue;

                // Must yield a pure hexahedron: 6 incident edges, each with 4 incident polys, 8 unique polys.
                var ve = conforming.V2E[vid];
                if (ve.Count != 6 || conforming.V2P[vid].Count != 8)
                {
                    nonHexCount++;
                    continue;
                }

                var quads = new List<int[]>(6);
                bool ok = true;
                foreach (int eid in ve)
                {
                    if (conforming.E2P[eid].Count != 4 || !conforming.TryGetEdgeOrderedPolyRing(eid, out var ring) || ring.Count != 4)
                    {
                        ok = false;
                        break;
                    }
                    quads.Add(ring.ToArray());
                }
                if (!ok || !TryAssembleHexFromQuads(quads, out int[] hex))
                {
                    nonHexCount++;
                    continue;
                }

                SpikeHexMesh.EnsurePositiveOrientation(hex, dualVerts);
                Vector3d c = Vector3d.Zero;
                double re = 0.0;
                for (int i = 0; i < 8; i++)
                {
                    c += dualVerts[hex[i]];
                    re += polyRestEdge[hex[i]];
                }
                c *= 0.125;
                re *= 0.125;

                candidateHexes.Add(hex);
                candidateCentroids.Add(c);
                candidateRestEdge.Add(re);
            }

            res.NonHexDualCells = nonHexCount;
            if (nonHexCount > 0 && opts.DebugLog)
                Console.WriteLine($"  [depth {targetDepth}] WARNING: {nonHexCount} non-hex interior dual cells");

            if (candidateHexes.Count == 0)
            {
                res.Status = HexMeshStatus.DualizationFailed;
                res.Reason = $"no interior dual hexes produced (nonHex={nonHexCount})";
                return res;
            }

            // Inside selection via exact winding number (DMeshAABBTree3.ExactWindingCache)
            var selected = new bool[candidateHexes.Count];
            int selCount = 0;
            for (int hid = 0; hid < candidateHexes.Count; hid++)
            {
                if (timedOut()) { res.Status = HexMeshStatus.Timeout; return res; }
                if (tree.WindingNumber(candidateCentroids[hid]) > 0.5)
                {
                    selected[hid] = true;
                    selCount++;
                }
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

            // Manifold pinch repair (add or peel non-manifold edge/vertex pinches)
            bool repaired = RepairManifoldPinches(candidateHexes, selected, candidateCentroids, tree, opts.DebugLog, out string pinchFail);
            if (!repaired)
            {
                res.Status = HexMeshStatus.ManifoldRepairFailed;
                res.Reason = pinchFail;
                return res;
            }

            // Compact selected hexes into SpikeHexMesh
            var hexMesh = CompactHexMesh(dualVerts, candidateHexes, selected, candidateRestEdge, out double[] hexRestEdge);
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

            // Validate raw dual hex mesh topology against input before pillowing/fitting
            string preReason = HexMeshOracle.NotValidReason(hexMesh, inputTopo);
            if (preReason != null)
            {
                res.HexMesh = hexMesh;
                res.Status = HexMeshStatus.TopologyMismatch;
                res.Reason = $"pre-fit oracle: {preReason}";
                return res;
            }

            // Check explicit #3092 pillowing rule:
            // Skip pillowing iff MaxBoundaryDistance <= 1e-12 * workScale (approx diag) AND raw MSJ >= 0.999.
            var rawQual = HexQualityMetrics.Evaluate(hexMesh);
            double maxRawDist = ComputeMaxBoundaryDistance(hexMesh, tree);
            bool skipPillow = !opts.ForcePillow && maxRawDist <= 1e-12 * diag && rawQual.MinSJ >= 0.999;

            if (!skipPillow)
            {
                res.Pillowed = true;
                ApplyInwardPillowLayer(hexMesh, hexRestEdge, out double[] newRestEdge);
                hexRestEdge = newRestEdge;
            }

            // Fitting & 3D Garanzha barrier untangling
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
                    res.Reason = $"fitting/untangling left inverted corner tets after {fitRes.UntangleStagesUsed} stages";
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
                        {
                            oppB = q[(k + 2) & 3];
                            oppA = q[(k + 3) & 3];
                            return qi;
                        }
                        if (q[k] == b && q[(k + 1) & 3] == a)
                        {
                            oppA = q[(k + 2) & 3];
                            oppB = q[(k + 3) & 3];
                            return qi;
                        }
                    }
                }
                return -1;
            }

            if (FindOpp(v0, v1, out int v4, out int v5) < 0) return false;
            if (FindOpp(v1, v2, out int v5b, out int v6) < 0 || v5b != v5) return false;
            if (FindOpp(v2, v3, out int v6b, out int v7) < 0 || v6b != v6) return false;
            if (FindOpp(v3, v0, out int v7b, out int v4b) < 0 || v7b != v7 || v4b != v4) return false;

            hex = new[] { v0, v1, v2, v3, v4, v5, v6, v7 };
            var uniq = new HashSet<int>(hex);
            return uniq.Count == 8;
        }

        static bool RepairManifoldPinches(
            List<int[]> hexes,
            bool[] selected,
            List<Vector3d> centroids,
            DMeshAABBTree3 tree,
            bool debug,
            out string failReason)
        {
            failReason = "";
            // Build adjacency: edge -> list of hexes, vertex -> list of hexes
            var edgeToHex = new Dictionary<EdgeKey, List<int>>();
            var vtxToHex = new Dictionary<int, List<int>>();
            for (int hid = 0; hid < hexes.Count; hid++)
            {
                var h = hexes[hid];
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

                // 1. Edge pinches: boundary edge with != 2 boundary quads
                foreach (var kv in edgeBQ)
                {
                    if (kv.Value.Count == 2) continue;
                    // Try adding an unselected incident hex (preferring closest centroid to surface), else peel
                    int bestAdd = -1;
                    double bestDist = double.MaxValue;
                    var inc = edgeToHex[kv.Key];
                    foreach (int hid in inc)
                    {
                        if (selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 < bestDist) { bestDist = d2; bestAdd = hid; }
                    }
                    if (bestAdd >= 0) { selected[bestAdd] = true; fixedAny = true; continue; }
                    // Peel one selected incident hex (furthest from surface)
                    int worstSel = -1;
                    double worstDist = -1;
                    foreach (int hid in inc)
                    {
                        if (!selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 > worstDist) { worstDist = d2; worstSel = hid; }
                    }
                    if (worstSel >= 0) { selected[worstSel] = false; fixedAny = true; }
                }
                if (fixedAny) continue;

                // 2. Vertex pinches: incident boundary quads split into >= 2 fans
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
                    int bestAdd = -1;
                    double bestDist = double.MaxValue;
                    foreach (int hid in inc)
                    {
                        if (selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 < bestDist) { bestDist = d2; bestAdd = hid; }
                    }
                    if (bestAdd >= 0) { selected[bestAdd] = true; fixedAny = true; continue; }
                    int worstSel = -1;
                    double worstDist = -1;
                    foreach (int hid in inc)
                    {
                        if (!selected[hid]) continue;
                        tree.FindNearestTriangle(centroids[hid], out double d2);
                        if (d2 > worstDist) { worstDist = d2; worstSel = hid; }
                    }
                    if (worstSel >= 0) { selected[worstSel] = false; fixedAny = true; }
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
        /// Duplicates boundary vertices; moves original boundary vertices inward along averaged
        /// outward normal, clamping per-vertex displacement to keep all corner tets strictly positive.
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
                }
            }

            // Duplicate boundary vertices at outer positions; move inner copy inward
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
                double step = 0.15 * vtxMinEdge[vid];
                innerPos[vid] = outer - step * n;
            }

            // Build vertex -> orig hexes map for exact inward step clamping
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
                double[] scales = { 1.0, 0.5, 0.25, 0.1, 0.04, 0.015 };
                Vector3d chosen = outer + 0.005 * delta;
                foreach (double sc in scales)
                {
                    Vector3d cand = outer + sc * delta;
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
                            if (ExactPredicates.Orient3d(pd, pa, pb, pc) <= 0)
                            {
                                ok = false;
                                break;
                            }
                        }
                        if (!ok) break;
                    }
                    if (ok) { chosen = cand; break; }
                }
                mesh.Vertices[vid] = chosen;
            }

            // Append 1 pillow hex per outward boundary quad:
            // inner quad (q[0], q[1], q[2], q[3]) CCW viewed from outside -> put at TOP/BOTTOM so orientation is positive!
            // If inner quad is bottom (0,1,2,3) and outer copy is top (4,5,6,7):
            //   LocalFaces[0] (bottom) = (0,3,2,1) -> opposite of outward q means (0,1,2,3) matches inward!
            //   LocalFaces[1] (top)    = (4,5,6,7) -> outward CCW (vmap[q[0]], vmap[q[1]], vmap[q[2]], vmap[q[3]])!
            var reList = new List<double>(oldRestEdge.Length + bQuads.Count);
            reList.AddRange(oldRestEdge);
            foreach (var (q, parentHid) in bQuads)
            {
                var ph = new[]
                {
                    q[0], q[1], q[2], q[3],
                    vmap[q[0]], vmap[q[1]], vmap[q[2]], vmap[q[3]]
                };
                SpikeHexMesh.EnsurePositiveOrientation(ph, mesh.Vertices);
                mesh.Hexes.Add(ph);
                reList.Add(oldRestEdge[parentHid] * 0.5);
            }
            newRestEdge = reList.ToArray();
        }
    }
}
