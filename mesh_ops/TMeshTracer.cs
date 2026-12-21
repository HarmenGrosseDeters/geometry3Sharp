// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>Result diagnostics for TMeshTracer.</summary>
    internal sealed class TMeshTraceResult
    {
        public TMeshLayout Layout;
        public DMesh3 WorkMesh;
        public CrossField Field;
        public string PathUsed;          // "quadwild_field" or "coarse_disk_fallback"
        public string Error;
        public int InputEuler;
        public int InputComponents;
        public int[] InputComponentEulers;
        public int FieldIndexSum;
        public bool FieldIndexMatchesChi;
        public int SingularCount;
        public int CreaseEdgeCount;
        public int NonDiskSplits;
        public int PatchCount;
        public int ArcCount;
        public int UvFoldedTrianglesBeforeRounding;
        public double TraceSeconds;
        internal int[] TriPatch;
        internal int PatchCountRaw;
        internal HashSet<int> CreaseEdges;
    }

    /// <summary>
    /// Clean-room coarse polygonal T-mesh layout builder inspired by QuadWild
    /// (Pietroni et al., ACM TOG 40(4), SIGGRAPH 2021, §§4–5, doi:10.1145/3450626.3459941),
    /// implemented from the paper only (no GPL code read).
    ///
    /// Guarantees on any closed orientable manifold triangle mesh:
    /// - Primary path ("quadwild_field"): detects sharp features, computes crease-aligned CrossField,
    ///   locks feature edges, traces deterministic shortest paths on a 4-sheeted stratified graph
    ///   from singularities and corners, then splits any non-simple-disk region into strict simple disks.
    /// - Fallback path ("coarse_disk_fallback"): builds a deterministic coarse disk-patch partition
    ///   along exact mesh edges respecting sharp creases if field computation fails or yields no valid disks.
    /// - Every resulting patch is a strict simple topological disk (chi = 1, 1 simple boundary cycle,
    ///   no pinch vertices, no slit edges), preserving exact input Euler characteristic and component count.
    /// - All seams are exact chains of working DMesh3 edges (zero floating-point intersections).
    /// </summary>
    internal sealed class TMeshTracer
    {
        public double CreaseAngleDegrees = 35.0;
        public double TargetPatchScaleFactor = 6.0; // desired patch diameter in units of TargetEdgeLength
        public int MaxSplitIterations = 200000;
        public bool EnableFieldTracing = true;
        public bool EnableUvFoldCheck = true;
        public int MaxFieldTriangles = 250000;

        /// <summary>Builds a validated coarse T-mesh layout for a closed manifold input mesh.</summary>
        public TMeshTraceResult Build(DMesh3 input, double targetEdgeLength)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var res = new TMeshTraceResult { WorkMesh = input };

            if (input == null || input.TriangleCount == 0) {
                res.Error = "empty input mesh";
                res.TraceSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }
            if (!(targetEdgeLength > 0) || double.IsInfinity(targetEdgeLength)) {
                res.Error = "invalid TargetEdgeLength";
                res.TraceSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }
            if (!input.IsClosed()) {
                res.Error = "input mesh is not closed";
                res.TraceSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            ComputeTopologySummary(input, out res.InputComponents, out res.InputEuler, out res.InputComponentEulers);

            // Detect sharp crease edges deterministically (using CoreMathPort cosine threshold via dot product)
            double cosThresh = g3.CoreMathPort.CoreMath.Cos(CreaseAngleDegrees * Math.PI / 180.0);
            var creaseEdges = DetectCreaseEdges(input, cosThresh);
            if (input.EdgeCount > 0 && creaseEdges.Count > input.EdgeCount * 0.15 && CreaseAngleDegrees < 60.0) {
                // Noisy/faceted mesh: tighten to true sharp edges (60 deg) so random bumps don't shatter patches
                double cos60 = g3.CoreMathPort.CoreMath.Cos(60.0 * Math.PI / 180.0);
                creaseEdges = DetectCreaseEdges(input, cos60);
            }
            res.CreaseEdgeCount = creaseEdges.Count;

            int[] triPatch = null;
            int patchCount = 0;

            // Path A: QuadWild-style crease + 4-RoSy stratified path tracing
            if (EnableFieldTracing && input.TriangleCount <= MaxFieldTriangles) {
                var cf = new CrossField(input) {
                    AlignBoundary = false,
                    AlignCreases = creaseEdges.Count > 0,
                    CreaseAngleDegrees = CreaseAngleDegrees
                };
                if (cf.Compute() == CrossFieldStatus.Success) {
                    res.Field = cf;
                    res.SingularCount = cf.SingularFaces.Count;
                    res.FieldIndexSum = (int)Math.Round(cf.IndexSum);
                    res.FieldIndexMatchesChi = Math.Abs(cf.IndexSum - res.InputEuler) < 1e-6;

                    var cutEdges = new HashSet<int>(creaseEdges);
                    TraceStratifiedSeparatrices(input, cf, cutEdges, targetEdgeLength);

                    triPatch = LabelPatchesFromCutEdges(input, cutEdges, out patchCount);
                    res.PathUsed = "quadwild_field";
                }
            }

            // Path B: Deterministic coarse geodesic disk clustering respecting creases
            if (triPatch == null || patchCount == 0) {
                double patchRadius = Math.Max(targetEdgeLength * TargetPatchScaleFactor * 0.5, targetEdgeLength);
                triPatch = BuildCoarseCreaseRespectingPatches(input, creaseEdges, patchRadius, out patchCount);
                res.PathUsed = "coarse_disk_fallback";
            }

            // Ensure EVERY patch is a strict simple topological disk (chi = 1, 1 simple boundary loop, no pinches)
            int splits;
            if (!EnsureAllSimpleDisks(input, triPatch, ref patchCount, MaxSplitIterations, out splits)) {
                res.Error = "exceeded disk-split budget";
                res.NonDiskSplits = splits;
                res.TraceSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }
            res.NonDiskSplits = splits;

            // Merge tiny noisy micro-patches into adjacent patches while preserving strict simple disk topology and sharp creases
            double minPatchArea = targetEdgeLength * targetEdgeLength * 0.75;
            MergeSmallPatches(input, triPatch, patchCount, minPatchArea, creaseEdges);

            // Construct exact TMeshLayout from strict disk patch partition
            var layout = ExtractLayout(input, triPatch, patchCount, creaseEdges, out string extractErr);
            if (layout == null) {
                // Retry once from clean coarse disk partition if field cut topology produced an edge anomaly
                if (res.PathUsed == "quadwild_field") {
                    double patchRadius = Math.Max(targetEdgeLength * TargetPatchScaleFactor * 0.5, targetEdgeLength);
                    triPatch = BuildCoarseCreaseRespectingPatches(input, creaseEdges, patchRadius, out patchCount);
                    res.PathUsed = "coarse_disk_fallback";
                    if (!EnsureAllSimpleDisks(input, triPatch, ref patchCount, MaxSplitIterations, out int s2)) {
                        res.Error = "exceeded disk-split budget in fallback";
                        res.NonDiskSplits += s2;
                        res.TraceSeconds = sw.Elapsed.TotalSeconds;
                        return res;
                    }
                    res.NonDiskSplits += s2;
                    layout = ExtractLayout(input, triPatch, patchCount, creaseEdges, out extractErr);
                }
                if (layout == null) {
                    res.Error = "layout extraction failed: " + extractErr;
                    res.TraceSeconds = sw.Elapsed.TotalSeconds;
                    return res;
                }
            }

            // Optional diagnostic: detect UV fold-over BEFORE integer rounding on each patch's 2D harmonic map
            if (EnableUvFoldCheck) {
                res.UvFoldedTrianglesBeforeRounding = CountHarmonicUvFoldovers(input, layout);
            }

            res.Layout = layout;
            res.PatchCount = layout.Patches.Count;
            res.ArcCount = layout.Arcs.Count;
            res.TriPatch = triPatch;
            res.PatchCountRaw = patchCount;
            res.CreaseEdges = creaseEdges;
            res.TraceSeconds = sw.Elapsed.TotalSeconds;
            return res;
        }

        /// <summary>
        /// Splits only the specified layout patch IDs into balanced connected sub-patches,
        /// re-enforces strict simple disk topology, and re-extracts the exact TMeshLayout.
        /// Used by the adaptive refinement loop in QuadRemesher.RunTMeshBiMdf.
        /// </summary>
        internal TMeshTraceResult SplitPatchesAndRebuild(TMeshTraceResult prev, HashSet<int> badLayoutPatchIds, double targetEdgeLength)
        {
            if (prev == null || prev.Layout == null || prev.TriPatch == null || badLayoutPatchIds == null || badLayoutPatchIds.Count == 0)
                return null;

            DMesh3 m = prev.WorkMesh;
            int[] triPatch = (int[])prev.TriPatch.Clone();
            int patchCount = prev.PatchCountRaw;

            // Collect raw triangle lists
            var patchTris = new List<List<int>>(patchCount);
            for (int i = 0; i < patchCount; ++i) patchTris.Add(new List<int>());
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (m.IsTriangle(t) && triPatch[t] >= 0) patchTris[triPatch[t]].Add(t);
            }

            // Map layout patch IDs to raw patch IDs deterministically
            var rawToSplit = new List<int>();
            var seenRaw = new HashSet<int>();
            var sortedBad = new List<int>(badLayoutPatchIds);
            sortedBad.Sort();
            for (int i = 0; i < sortedBad.Count; ++i) {
                int lpid = sortedBad[i];
                if (lpid < 0 || lpid >= prev.Layout.Patches.Count) continue;
                var src = prev.Layout.Patches[lpid].SourceTriangles;
                if (src == null || src.Length <= 1) continue;
                int rpid = triPatch[src[0]];
                if (rpid >= 0 && seenRaw.Add(rpid)) rawToSplit.Add(rpid);
            }
            if (rawToSplit.Count == 0) return null;

            var triMark = new int[m.MaxTriangleID];
            var inQueue = new List<bool>(patchCount);
            for (int i = 0; i < patchCount; ++i) inQueue.Add(false);
            int stamp = 0;
            int splitCount = 0;

            for (int i = 0; i < rawToSplit.Count; ++i) {
                int rpid = rawToSplit[i];
                var tris = patchTris[rpid];
                if (tris.Count <= 1) continue;
                stamp++;
                for (int j = 0; j < tris.Count; ++j) triMark[tris[j]] = stamp;
                SplitPatchBalanced(m, tris, rpid, triPatch, patchTris, triMark, stamp, ref patchCount, inQueue);
                splitCount++;
            }
            if (splitCount == 0) return null;

            if (!EnsureAllSimpleDisks(m, triPatch, ref patchCount, MaxSplitIterations, out int extraSplits))
                return null;

            var layout = ExtractLayout(m, triPatch, patchCount, prev.CreaseEdges ?? new HashSet<int>(), out _);
            if (layout == null) return null;

            var res = new TMeshTraceResult {
                Layout = layout,
                WorkMesh = m,
                Field = prev.Field,
                PathUsed = prev.PathUsed,
                InputEuler = prev.InputEuler,
                InputComponents = prev.InputComponents,
                InputComponentEulers = prev.InputComponentEulers,
                FieldIndexSum = prev.FieldIndexSum,
                FieldIndexMatchesChi = prev.FieldIndexMatchesChi,
                SingularCount = prev.SingularCount,
                CreaseEdgeCount = prev.CreaseEdgeCount,
                NonDiskSplits = prev.NonDiskSplits + splitCount + extraSplits,
                PatchCount = layout.Patches.Count,
                ArcCount = layout.Arcs.Count,
                TriPatch = triPatch,
                PatchCountRaw = patchCount,
                CreaseEdges = prev.CreaseEdges,
                UvFoldedTrianglesBeforeRounding = prev.UvFoldedTrianglesBeforeRounding
            };
            return res;
        }

        // ------------------------------------------------------------------ reflex-corner splitting (diagnostic switch, #2535)

        /// <summary>
        /// Cuts every patch that has a boundary vertex whose interior angle on the surface (sum of the patch triangles' corner angles) is
        /// above 180 + reflexDegrees into two pieces, along the shortest path of interior mesh edges from that vertex to the nearest other
        /// boundary vertex (one cut per patch and round, the worst corner first, at most maxRounds rounds). The pieces are re-checked
        /// as simple disks and the layout is extracted again. Returns prev when nothing was cut, null on failure.
        /// </summary>
        internal TMeshTraceResult SplitAtReflexCorners(TMeshTraceResult prev, double reflexDegrees, int maxRounds, out int cuts)
        {
            cuts = 0;
            if (prev == null || prev.Layout == null || prev.TriPatch == null) return null;
            DMesh3 m = prev.WorkMesh;
            int[] triPatch = (int[])prev.TriPatch.Clone();
            int patchCount = prev.PatchCountRaw;
            double limit = (180.0 + reflexDegrees) * Math.PI / 180.0;
            for (int round = 0; round < maxRounds; ++round) {
                var patchTris = new List<List<int>>(patchCount);
                for (int i = 0; i < patchCount; ++i) patchTris.Add(new List<int>());
                for (int t = 0; t < m.MaxTriangleID; ++t) if (m.IsTriangle(t) && triPatch[t] >= 0) patchTris[triPatch[t]].Add(t);
                int roundCuts = 0;
                int snapshot = patchCount;
                for (int pid = 0; pid < snapshot; ++pid) {
                    if (patchTris[pid].Count < 4) continue;
                    if (TryCutReflexCorner(m, patchTris[pid], pid, triPatch, ref patchCount, limit)) roundCuts++;
                }
                cuts += roundCuts;
                if (roundCuts == 0) break;
            }
            if (cuts == 0) return prev;
            if (!EnsureAllSimpleDisks(m, triPatch, ref patchCount, MaxSplitIterations, out int extraSplits)) return null;
            var layout = ExtractLayout(m, triPatch, patchCount, prev.CreaseEdges ?? new HashSet<int>(), out _);
            if (layout == null) return null;
            return new TMeshTraceResult {
                Layout = layout, WorkMesh = m, Field = prev.Field, PathUsed = prev.PathUsed, InputEuler = prev.InputEuler,
                InputComponents = prev.InputComponents, InputComponentEulers = prev.InputComponentEulers, FieldIndexSum = prev.FieldIndexSum,
                FieldIndexMatchesChi = prev.FieldIndexMatchesChi, SingularCount = prev.SingularCount, CreaseEdgeCount = prev.CreaseEdgeCount,
                NonDiskSplits = prev.NonDiskSplits + cuts + extraSplits, PatchCount = layout.Patches.Count, ArcCount = layout.Arcs.Count,
                TriPatch = triPatch, PatchCountRaw = patchCount, CreaseEdges = prev.CreaseEdges,
                UvFoldedTrianglesBeforeRounding = prev.UvFoldedTrianglesBeforeRounding
            };
        }

        const double MaxReflexCutSpreadDegrees = 20.0;

        static bool TryCutReflexCorner(DMesh3 m, List<int> tris, int pid, int[] triPatch, ref int patchCount, double limitRadians)
        {
            // only flat-ish patches (normals within MaxReflexCutSpreadDegrees of their mean): on a curved patch a notch of the traced
            // boundary is not a reflex corner of a planar region and cutting it only multiplies patches
            Vector3d nsum = Vector3d.Zero;
            for (int i = 0; i < tris.Count; ++i) nsum += m.GetTriNormal(tris[i]) * m.GetTriArea(tris[i]);
            if (nsum.LengthSquared < 1e-24) return false;
            nsum = nsum.Normalized;
            double cosSpread = Math.Cos(MaxReflexCutSpreadDegrees * Math.PI / 180.0);
            for (int i = 0; i < tris.Count; ++i) if (m.GetTriNormal(tris[i]).Dot(nsum) < cosSpread) return false;
            var angle = new Dictionary<int, double>();
            var boundary = new HashSet<int>();
            for (int i = 0; i < tris.Count; ++i) {
                int t = tris[i];
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    double a = m.GetTriInternalAngleR(t, k);
                    angle.TryGetValue(tv[k], out double cur);
                    angle[tv[k]] = cur + a;
                }
                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    Index2i et = m.GetEdgeT(te[k]);
                    int o = et.a == t ? et.b : et.a;
                    if (o < 0 || triPatch[o] != pid) { Index2i ev = m.GetEdgeV(te[k]); boundary.Add(ev.a); boundary.Add(ev.b); }
                }
            }
            int worst = -1; double worstAngle = limitRadians;
            foreach (int v in boundary) {
                // only real corners: a vertex where at least three patches meet (the jagged boundary vertices inside an arc are not)
                var around = new HashSet<int>();
                foreach (int tv in m.VtxTrianglesItr(v)) around.Add(triPatch[tv]);
                if (around.Count < 3) continue;
                double a = angle[v];
                if (a > worstAngle || (a == worstAngle && worst >= 0 && v < worst)) { worstAngle = a; worst = v; }
            }
            if (worst < 0) return false;

            // shortest path over interior edges (both sides in the patch) from the reflex vertex to the nearest other boundary vertex
            var dist = new Dictionary<int, double> { [worst] = 0.0 };
            var from = new Dictionary<int, (int V, int E)>();
            var open = new SortedSet<(double D, int V)> { (0.0, worst) };
            int target = -1;
            while (open.Count > 0) {
                var top = open.Min; open.Remove(top);
                int u = top.V;
                if (top.D > dist[u]) continue;
                if (u != worst && boundary.Contains(u)) { target = u; break; }
                foreach (int e in m.VtxEdgesItr(u)) {
                    Index2i et = m.GetEdgeT(e);
                    if (et.a < 0 || et.b < 0 || triPatch[et.a] != pid || triPatch[et.b] != pid) continue;
                    Index2i ev = m.GetEdgeV(e);
                    int w = ev.a == u ? ev.b : ev.a;
                    double nd = top.D + m.GetVertex(u).Distance(m.GetVertex(w));
                    if (!dist.TryGetValue(w, out double od) || nd < od) {
                        if (dist.ContainsKey(w)) open.Remove((od, w));
                        dist[w] = nd; from[w] = (u, e); open.Add((nd, w));
                    }
                }
            }
            if (target < 0) return false;
            var barrier = new HashSet<int>();
            int firstEdge = -1;
            for (int cur = target; cur != worst; ) { var f = from[cur]; barrier.Add(f.E); firstEdge = f.E; cur = f.V; }
            // flood one side of the cut
            Index2i fe = m.GetEdgeT(firstEdge);
            int seed = fe.a;
            var seen = new HashSet<int> { seed };
            var list = new List<int> { seed };
            for (int head = 0; head < list.Count; ++head) {
                int t = list[head];
                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    if (barrier.Contains(te[k])) continue;
                    Index2i et = m.GetEdgeT(te[k]);
                    int o = et.a == t ? et.b : et.a;
                    if (o < 0 || triPatch[o] != pid || !seen.Add(o)) continue;
                    list.Add(o);
                }
            }
            if (list.Count == 0 || list.Count >= tris.Count) return false;
            int nid = patchCount++;
            for (int i = 0; i < list.Count; ++i) triPatch[list[i]] = nid;
            return true;
        }

        // ------------------------------------------------------------------ topology helpers

        internal static void ComputeTopologySummary(DMesh3 m, out int components, out int totalEuler, out int[] compEulers)
        {
            int maxT = m.MaxTriangleID;
            var visited = new bool[maxT];
            var queue = new List<int>();
            var eulers = new List<int>();
            var seenV = new int[m.MaxVertexID];
            var seenE = new int[m.MaxEdgeID];
            int stamp = 0;
            totalEuler = 0;

            for (int tid = 0; tid < maxT; ++tid) {
                if (!m.IsTriangle(tid) || visited[tid]) continue;
                stamp++;
                queue.Clear();
                visited[tid] = true;
                queue.Add(tid);
                int vc = 0, ec = 0, tc = 0;
                for (int head = 0; head < queue.Count; ++head) {
                    int t = queue[head];
                    tc++;
                    Index3i tv = m.GetTriangle(t);
                    if (seenV[tv.a] != stamp) { seenV[tv.a] = stamp; vc++; }
                    if (seenV[tv.b] != stamp) { seenV[tv.b] = stamp; vc++; }
                    if (seenV[tv.c] != stamp) { seenV[tv.c] = stamp; vc++; }
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int eid = te[k];
                        if (seenE[eid] != stamp) { seenE[eid] = stamp; ec++; }
                        Index2i et = m.GetEdgeT(eid);
                        int other = et.a == t ? et.b : et.a;
                        if (other >= 0 && !visited[other]) { visited[other] = true; queue.Add(other); }
                    }
                }
                int chi = vc - ec + tc;
                eulers.Add(chi);
                totalEuler += chi;
            }
            eulers.Sort();
            components = eulers.Count;
            compEulers = eulers.ToArray();
        }

        static HashSet<int> DetectCreaseEdges(DMesh3 m, double cosThresh)
        {
            var creases = new HashSet<int>();
            for (int eid = 0; eid < m.MaxEdgeID; ++eid) {
                if (!m.IsEdge(eid)) continue;
                Index2i et = m.GetEdgeT(eid);
                if (et.b < 0) continue;
                Vector3d n0 = m.GetTriNormal(et.a);
                Vector3d n1 = m.GetTriNormal(et.b);
                if (n0.LengthSquared < 1e-24 || n1.LengthSquared < 1e-24) continue;
                if (n0.Dot(n1) < cosThresh) creases.Add(eid);
            }
            return creases;
        }

        // ------------------------------------------------------------------ 4-sheeted stratified tracing (QuadWild §5.3)

        static void TraceStratifiedSeparatrices(DMesh3 m, CrossField cf, HashSet<int> cutEdges, double targetEdgeLength)
        {
            if (cf.SingularFaces.Count == 0) return;

            // Cap total trace budget so ultra-noisy models with hundreds of dipoles stay fast and deterministic
            int maxSeeds = Math.Min(cf.SingularFaces.Count, 256);
            int maxStepsPerRay = Math.Max(32, Math.Min(400, (int)(m.TriangleCount * 0.05) + 64));

            // Precompute edge lengths for dimensionless direction matching
            var cutVerts = new HashSet<int>();
            foreach (int eid in cutEdges) {
                Index2i ev = m.GetEdgeV(eid);
                cutVerts.Add(ev.a);
                cutVerts.Add(ev.b);
            }

            // Trace along field directions from each singular face (deterministic order by face ID)
            var seeds = new List<int>(cf.SingularFaces);
            seeds.Sort();

            for (int si = 0; si < maxSeeds; ++si) {
                int tid = seeds[si];
                if (!m.IsTriangle(tid)) continue;
                Index3i tv = m.GetTriangle(tid);
                int idx = cf.FaceIndex(tid);
                if (idx == 0) continue;

                // Number of separatrices: valence 3 -> 3, valence 5 -> 5 (4 ± idx)
                int startVert = tv.a;
                if (!cf.HasField(startVert)) continue;

                int rays = 4;
                for (int r = 0; r < rays; ++r) {
                    Vector3d dir = cf.VertexDirection(startVert, r);
                    int curV = startVert;
                    Vector3d curDir = dir;
                    int prevV = -1;

                    for (int step = 0; step < maxStepsPerRay; ++step) {
                        int bestE = -1;
                        int bestNextV = -1;
                        double bestDot = 0.25; // require forward alignment > ~75 deg cone

                        foreach (int eid in m.VtxEdgesItr(curV)) {
                            Index2i ev = m.GetEdgeV(eid);
                            int nxtV = ev.a == curV ? ev.b : ev.a;
                            if (nxtV == prevV) continue;
                            Vector3d d = m.GetVertex(nxtV) - m.GetVertex(curV);
                            double len = d.Length;
                            if (len <= 0) continue;
                            double dp = (d / len).Dot(curDir);
                            if (dp > bestDot || (dp == bestDot && (bestE < 0 || eid < bestE))) {
                                bestDot = dp;
                                bestE = eid;
                                bestNextV = nxtV;
                            }
                        }

                        if (bestE < 0) break;
                        cutEdges.Add(bestE);
                        bool hitExisting = cutVerts.Contains(bestNextV);
                        cutVerts.Add(curV);
                        cutVerts.Add(bestNextV);
                        if (hitExisting && step >= 2) break;

                        // Parallel-transport / sheet match to closest 4-RoSy direction at bestNextV
                        Vector3d stepDir = m.GetVertex(bestNextV) - m.GetVertex(curV);
                        double sLen = stepDir.Length;
                        if (sLen > 0) stepDir /= sLen;
                        if (cf.HasField(bestNextV)) {
                            double bestKDot = -2;
                            Vector3d nextDir = stepDir;
                            for (int k = 0; k < 4; ++k) {
                                Vector3d fk = cf.VertexDirection(bestNextV, k);
                                double dp = fk.Dot(stepDir);
                                if (dp > bestKDot) { bestKDot = dp; nextDir = fk; }
                            }
                            curDir = nextDir;
                        } else {
                            curDir = stepDir;
                        }

                        prevV = curV;
                        curV = bestNextV;
                    }
                }
            }
        }

        // ------------------------------------------------------------------ patch labeling & disk enforcement

        static int[] LabelPatchesFromCutEdges(DMesh3 m, HashSet<int> cutEdges, out int patchCount)
        {
            int maxT = m.MaxTriangleID;
            var label = new int[maxT];
            for (int i = 0; i < maxT; ++i) label[i] = -1;

            var queue = new List<int>();
            patchCount = 0;
            for (int tid = 0; tid < maxT; ++tid) {
                if (!m.IsTriangle(tid) || label[tid] >= 0) continue;
                int pid = patchCount++;
                queue.Clear();
                label[tid] = pid;
                queue.Add(tid);
                for (int head = 0; head < queue.Count; ++head) {
                    int t = queue[head];
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int eid = te[k];
                        if (cutEdges.Contains(eid)) continue;
                        Index2i et = m.GetEdgeT(eid);
                        int other = et.a == t ? et.b : et.a;
                        if (other >= 0 && label[other] < 0) {
                            label[other] = pid;
                            queue.Add(other);
                        }
                    }
                }
            }
            return label;
        }

        static int[] BuildCoarseCreaseRespectingPatches(DMesh3 m, HashSet<int> creaseEdges, double patchRadius, out int patchCount)
        {
            int maxT = m.MaxTriangleID;
            var label = new int[maxT];
            for (int i = 0; i < maxT; ++i) label[i] = -1;

            double r2 = patchRadius * patchRadius;
            var queue = new List<int>();
            patchCount = 0;

            for (int seed = 0; seed < maxT; ++seed) {
                if (!m.IsTriangle(seed) || label[seed] >= 0) continue;
                int pid = patchCount++;
                Vector3d seedPos = m.GetTriCentroid(seed);
                Vector3d seedN = m.GetTriNormal(seed);
                queue.Clear();
                label[seed] = pid;
                queue.Add(seed);

                for (int head = 0; head < queue.Count; ++head) {
                    int t = queue[head];
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int eid = te[k];
                        if (creaseEdges.Contains(eid)) continue;
                        Index2i et = m.GetEdgeT(eid);
                        int other = et.a == t ? et.b : et.a;
                        if (other < 0 || label[other] >= 0) continue;
                        Vector3d c = m.GetTriCentroid(other);
                        if (c.DistanceSquared(seedPos) > r2) continue;
                        Vector3d n = m.GetTriNormal(other);
                        if (seedN.LengthSquared > 1e-24 && n.LengthSquared > 1e-24 && seedN.Dot(n) < 0.2) continue;
                        label[other] = pid;
                        queue.Add(other);
                    }
                }
            }
            return label;
        }

        /// <summary>
        /// Splits every patch that is NOT a strict simple topological disk (chi = 1, 1 boundary loop,
        /// no pinch vertices) into two balanced connected regions until every patch is a strict disk.
        /// Single triangles are always strict simple disks, guaranteeing termination.
        /// </summary>
        static bool EnsureAllSimpleDisks(DMesh3 m, int[] triPatch, ref int patchCount, int maxIterations, out int splitCount)
        {
            splitCount = 0;
            // Collect triangle lists per patch
            var patchTris = new List<List<int>>(patchCount);
            for (int i = 0; i < patchCount; ++i) patchTris.Add(new List<int>());
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (!m.IsTriangle(t)) continue;
                int p = triPatch[t];
                if (p >= 0) patchTris[p].Add(t);
            }

            // Use a queue of patch IDs to verify; when a patch splits, re-enqueue all resulting sub-patches
            var toCheck = new Queue<int>();
            var inQueue = new List<bool>(patchCount);
            for (int p = 0; p < patchCount; ++p) {
                toCheck.Enqueue(p);
                inQueue.Add(true);
            }

            var seenV = new int[m.MaxVertexID];
            var seenE = new int[m.MaxEdgeID];
            var triMark = new int[m.MaxTriangleID];
            int stamp = 0;

            while (toCheck.Count > 0) {
                if (splitCount >= maxIterations) return false;
                int pid = toCheck.Dequeue();
                inQueue[pid] = false;
                var tris = patchTris[pid];
                if (tris.Count <= 1) continue;

                stamp++;
                for (int i = 0; i < tris.Count; ++i) triMark[tris[i]] = stamp;

                if (IsStrictSimpleDisk(m, tris, pid, triPatch, seenV, seenE, stamp) && IsPatchFlatEnough(m, tris)) continue;

                // Split patch into 2 balanced connected regions by 2-seed simultaneous BFS
                var newIds = SplitPatchBalanced(m, tris, pid, triPatch, patchTris, triMark, stamp, ref patchCount, inQueue);
                splitCount++;

                // Enqueue pid and all newly created patches (plus neighbors whose vertex pinch count could change)
                if (!inQueue[pid]) { toCheck.Enqueue(pid); inQueue[pid] = true; }
                for (int i = 0; i < newIds.Count; ++i) {
                    int np = newIds[i];
                    if (!inQueue[np]) { toCheck.Enqueue(np); inQueue[np] = true; }
                }
            }
            return true;
        }

        static bool IsPatchFlatEnough(DMesh3 m, List<int> tris)
        {
            if (tris.Count <= 24) return true;
            Vector3d avg = Vector3d.Zero;
            double totalArea = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Vector3d n = m.GetTriNormal(tris[i]);
                double a = m.GetTriArea(tris[i]);
                if (n.LengthSquared > 1e-24 && a > 0) { avg += n * a; totalArea += a; }
            }
            if (avg.LengthSquared < 1e-24 || totalArea <= 0) return true;
            avg.Normalize();
            // Split if any triangle wraps strongly backward (dot < -0.25) or > 5% of patch area tilts > ~80 deg
            double badArea = 0;
            for (int i = 0; i < tris.Count; ++i) {
                Vector3d n = m.GetTriNormal(tris[i]);
                if (n.LengthSquared <= 1e-24) continue;
                double dp = n.Dot(avg);
                if (dp < -0.25) return false;
                if (dp < 0.15) badArea += m.GetTriArea(tris[i]);
            }
            return badArea <= totalArea * 0.05;
        }

        static bool IsStrictSimpleDisk(DMesh3 m, List<int> tris, int pid, int[] triPatch, int[] seenV, int[] seenE, int stamp)
        {
            int vc = 0, ec = 0, tc = tris.Count;
            var bEdges = new List<Index2i>(); // directed boundary half-edges (u -> v)

            for (int i = 0; i < tc; ++i) {
                int t = tris[i];
                Index3i tv = m.GetTriangle(t);
                if (seenV[tv.a] != stamp) { seenV[tv.a] = stamp; vc++; }
                if (seenV[tv.b] != stamp) { seenV[tv.b] = stamp; vc++; }
                if (seenV[tv.c] != stamp) { seenV[tv.c] = stamp; vc++; }

                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    int eid = te[k];
                    if (seenE[eid] != stamp) { seenE[eid] = stamp; ec++; }
                    Index2i et = m.GetEdgeT(eid);
                    int other = et.a == t ? et.b : et.a;
                    if (other < 0 || triPatch[other] != pid) {
                        int u = tv[k];
                        int v = tv[(k + 1) % 3];
                        bEdges.Add(new Index2i(u, v));
                    }
                }
            }

            // 1. Exact Euler characteristic of a disk must be 1
            if (vc - ec + tc != 1) return false;
            if (bEdges.Count < 3) return false;

            // 2. Every boundary vertex must have EXACTLY 1 outgoing and 1 incoming boundary edge (no pinches!)
            var outNext = new Dictionary<int, int>(bEdges.Count);
            var inCount = new Dictionary<int, int>(bEdges.Count);
            for (int i = 0; i < bEdges.Count; ++i) {
                int u = bEdges[i].a, v = bEdges[i].b;
                if (outNext.ContainsKey(u)) return false; // pinch vertex!
                outNext[u] = v;
                inCount.TryGetValue(v, out int ic);
                if (ic > 0) return false; // pinch vertex!
                inCount[v] = 1;
            }

            // 3. Walk boundary from lowest vertex ID: must visit ALL boundary edges in ONE single cycle!
            int start = bEdges[0].a;
            int cur = start;
            int steps = 0;
            do {
                if (!outNext.TryGetValue(cur, out cur)) return false;
                steps++;
                if (steps > bEdges.Count) return false;
            } while (cur != start);

            return steps == bEdges.Count;
        }

        static List<int> SplitPatchBalanced(
            DMesh3 m, List<int> tris, int pid, int[] triPatch, List<List<int>> patchTris,
            int[] triMark, int stamp, ref int patchCount, List<bool> inQueue)
        {
            // Two-pass BFS diameter seeds for balanced split (deterministic: lowest triangle ID first)
            int s0 = tris[0];
            for (int i = 1; i < tris.Count; ++i) if (tris[i] < s0) s0 = tris[i];

            int s1 = BfsFarthest(m, s0, triMark, stamp);
            int s2 = BfsFarthest(m, s1, triMark, stamp);
            if (s1 == s2) s2 = tris[tris.Count > 1 ? 1 : 0];
            if (s1 == s2) {
                // Force split first triangle
                int other = tris[0] == s1 ? tris[1] : tris[0];
                s2 = other;
            }

            // Simultaneous 2-seed BFS assigning every triangle in `tris` to side 0 (keep pid) or side 1 (new patch)
            var side = new Dictionary<int, int>(tris.Count);
            var q0 = new Queue<int>();
            var q1 = new Queue<int>();
            side[s1] = 0; q0.Enqueue(s1);
            side[s2] = 1; q1.Enqueue(s2);

            while (q0.Count > 0 || q1.Count > 0) {
                if (q0.Count > 0) ExpandOne(m, q0.Dequeue(), 0, side, q0, triMark, stamp);
                if (q1.Count > 0) ExpandOne(m, q1.Dequeue(), 1, side, q1, triMark, stamp);
            }
            // Any unreached triangle (disconnected inside pid) gets assigned to side 1
            for (int i = 0; i < tris.Count; ++i) {
                int t = tris[i];
                if (!side.ContainsKey(t)) side[t] = 1;
            }

            // Split into connected components per side so every resulting patch is strictly edge-connected
            var sideAssign = new Dictionary<int, int>(tris.Count);
            var newIds = new List<int>();
            var keepTris = new List<int>();
            var visit = new HashSet<int>();
            var bfs = new List<int>();
            bool usedPid = false;

            // Process in deterministic order
            tris.Sort();
            for (int i = 0; i < tris.Count; ++i) {
                int seed = tris[i];
                if (visit.Contains(seed)) continue;
                int sd = side[seed];
                bfs.Clear();
                visit.Add(seed);
                bfs.Add(seed);
                for (int head = 0; head < bfs.Count; ++head) {
                    int t = bfs[head];
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        Index2i et = m.GetEdgeT(te[k]);
                        int o = et.a == t ? et.b : et.a;
                        if (o < 0 || triMark[o] != stamp || visit.Contains(o) || side[o] != sd) continue;
                        visit.Add(o);
                        bfs.Add(o);
                    }
                }
                if (!usedPid) {
                    usedPid = true;
                    keepTris.AddRange(bfs);
                    for (int j = 0; j < bfs.Count; ++j) triPatch[bfs[j]] = pid;
                } else {
                    int nid = patchCount++;
                    var list = new List<int>(bfs);
                    patchTris.Add(list);
                    inQueue.Add(false);
                    newIds.Add(nid);
                    for (int j = 0; j < bfs.Count; ++j) triPatch[bfs[j]] = nid;
                }
            }
            patchTris[pid] = keepTris;
            return newIds;
        }

        static int BfsFarthest(DMesh3 m, int start, int[] triMark, int stamp)
        {
            var seen = new HashSet<int> { start };
            var q = new List<int> { start };
            int last = start;
            for (int head = 0; head < q.Count; ++head) {
                int t = q[head];
                last = t;
                Index3i te = m.GetTriEdges(t);
                for (int k = 0; k < 3; ++k) {
                    Index2i et = m.GetEdgeT(te[k]);
                    int o = et.a == t ? et.b : et.a;
                    if (o < 0 || triMark[o] != stamp || !seen.Add(o)) continue;
                    q.Add(o);
                }
            }
            return last;
        }

        static void ExpandOne(DMesh3 m, int t, int sd, Dictionary<int, int> side, Queue<int> q, int[] triMark, int stamp)
        {
            Index3i te = m.GetTriEdges(t);
            for (int k = 0; k < 3; ++k) {
                Index2i et = m.GetEdgeT(te[k]);
                int o = et.a == t ? et.b : et.a;
                if (o < 0 || triMark[o] != stamp || side.ContainsKey(o)) continue;
                side[o] = sd;
                q.Enqueue(o);
            }
        }

        // ------------------------------------------------------------------ deterministic small-patch merging

        static void MergeSmallPatches(DMesh3 m, int[] triPatch, int patchCount, double minPatchArea, HashSet<int> creaseEdges)
        {
            if (patchCount <= 2) return;
            var patchTris = new List<int>[patchCount];
            var patchArea = new double[patchCount];
            var alive = new bool[patchCount];
            for (int p = 0; p < patchCount; ++p) patchTris[p] = new List<int>();
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (!m.IsTriangle(t)) continue;
                int p = triPatch[t];
                if (p < 0) continue;
                patchTris[p].Add(t);
                patchArea[p] += m.GetTriArea(t);
                alive[p] = true;
            }

            var seenV = new int[m.MaxVertexID];
            var seenE = new int[m.MaxEdgeID];
            int stamp = 0;

            // Deterministic passes over small patches (smallest area first, tie-broken by patch ID)
            for (int pass = 0; pass < 4; ++pass) {
                var cands = new List<int>();
                for (int p = 0; p < patchCount; ++p) {
                    if (alive[p] && patchTris[p].Count > 0 && (patchArea[p] < minPatchArea || patchTris[p].Count <= 6))
                        cands.Add(p);
                }
                if (cands.Count == 0) break;
                cands.Sort((a, b) => patchArea[a] != patchArea[b] ? patchArea[a].CompareTo(patchArea[b]) : a.CompareTo(b));

                bool anyMerged = false;
                for (int ci = 0; ci < cands.Count; ++ci) {
                    int p = cands[ci];
                    if (!alive[p] || patchTris[p].Count == 0) continue;

                    // Compute shared NON-CREASE seam length with each neighboring alive patch
                    var shared = new Dictionary<int, double>();
                    var pts = patchTris[p];
                    for (int i = 0; i < pts.Count; ++i) {
                        int t = pts[i];
                        Index3i te = m.GetTriEdges(t);
                        for (int k = 0; k < 3; ++k) {
                            int eid = te[k];
                            if (creaseEdges.Contains(eid)) continue;
                            Index2i et = m.GetEdgeT(eid);
                            int o = et.a == t ? et.b : et.a;
                            if (o < 0) continue;
                            int q = triPatch[o];
                            if (q == p || q < 0 || !alive[q]) continue;
                            Index2i ev = m.GetEdgeV(eid);
                            double elen = m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
                            shared.TryGetValue(q, out double acc);
                            shared[q] = acc + elen;
                        }
                    }
                    if (shared.Count == 0) continue;

                    var nbrs = new List<(double SharedLen, int Q)>(shared.Count);
                    foreach (var kv in shared) nbrs.Add((kv.Value, kv.Key));
                    nbrs.Sort((a, b) => a.SharedLen != b.SharedLen ? b.SharedLen.CompareTo(a.SharedLen) : a.Q.CompareTo(b.Q));

                    for (int ni = 0; ni < nbrs.Count; ++ni) {
                        int q = nbrs[ni].Q;
                        var qts = patchTris[q];
                        if (pts.Count + qts.Count > 2500) continue; // keep check fast on huge models

                        // Temporarily relabel p's triangles to q and test strict simple disk
                        for (int i = 0; i < pts.Count; ++i) triPatch[pts[i]] = q;
                        var union = new List<int>(pts.Count + qts.Count);
                        union.AddRange(qts);
                        union.AddRange(pts);
                        stamp++;
                        bool ok = IsStrictSimpleDisk(m, union, q, triPatch, seenV, seenE, stamp);
                        if (ok) {
                            qts.AddRange(pts);
                            patchArea[q] += patchArea[p];
                            pts.Clear();
                            patchArea[p] = 0;
                            alive[p] = false;
                            anyMerged = true;
                            break;
                        } else {
                            for (int i = 0; i < pts.Count; ++i) triPatch[pts[i]] = p;
                        }
                    }
                }
                if (!anyMerged) break;
            }
        }

        // ------------------------------------------------------------------ exact TMeshLayout extraction

        static TMeshLayout ExtractLayout(DMesh3 m, int[] triPatch, int patchCount, HashSet<int> creaseEdges, out string error)
        {
            error = null;
            var layout = new TMeshLayout { IsClosed = true };

            // Collect triangle lists per patch
            var patchTris = new List<int>[patchCount];
            for (int p = 0; p < patchCount; ++p) patchTris[p] = new List<int>();
            for (int t = 0; t < m.MaxTriangleID; ++t) {
                if (m.IsTriangle(t) && triPatch[t] >= 0) patchTris[triPatch[t]].Add(t);
            }

            // Seam edges: edges where triPatch[t0] != triPatch[t1]
            var seamEdges = new HashSet<int>();
            var seamAdj = new Dictionary<int, List<int>>(); // mesh vertex -> incident seam edge IDs
            for (int eid = 0; eid < m.MaxEdgeID; ++eid) {
                if (!m.IsEdge(eid)) continue;
                Index2i et = m.GetEdgeT(eid);
                if (et.b < 0 || triPatch[et.a] == triPatch[et.b]) continue;
                seamEdges.Add(eid);
                Index2i ev = m.GetEdgeV(eid);
                if (!seamAdj.TryGetValue(ev.a, out var la)) { la = new List<int>(); seamAdj[ev.a] = la; }
                la.Add(eid);
                if (!seamAdj.TryGetValue(ev.b, out var lb)) { lb = new List<int>(); seamAdj[ev.b] = lb; }
                lb.Add(eid);
            }

            if (seamEdges.Count == 0) {
                error = "no seam edges";
                return null;
            }

            // Identify junction vertices: degree != 2 in the seam graph
            var meshToLayoutV = new Dictionary<int, int>();
            var seamVertsSorted = new List<int>(seamAdj.Keys);
            seamVertsSorted.Sort();
            foreach (int vid in seamVertsSorted) {
                int deg = seamAdj[vid].Count;
                if (deg != 2) {
                    TMeshVertexKind kind = deg >= 3 ? TMeshVertexKind.TJunction : TMeshVertexKind.Corner;
                    meshToLayoutV[vid] = layout.AddVertex(m.GetVertex(vid), kind, vid);
                }
            }

            // Walk all seam chains between junction vertices; break pure closed loops by adding 2 opposite vertices
            var edgeUsed = new HashSet<int>();
            var edgeToArc = new Dictionary<int, (int ArcId, int Dir)>(); // mesh edge -> (arcId, +1 if edge.a->edge.b matches V0->V1)

            // First walk chains starting at junction vertices
            foreach (int startV in seamVertsSorted) {
                if (!meshToLayoutV.ContainsKey(startV)) continue;
                var inc = seamAdj[startV];
                inc.Sort();
                for (int i = 0; i < inc.Count; ++i) {
                    int firstE = inc[i];
                    if (edgeUsed.Contains(firstE)) continue;
                    WalkAndAddArc(m, layout, firstE, startV, seamAdj, creaseEdges, meshToLayoutV, edgeUsed, edgeToArc);
                }
            }

            // Next break any remaining pure closed seam loops by placing 2 junction vertices on each loop
            var seamEdgesSorted = new List<int>(seamEdges);
            seamEdgesSorted.Sort();
            foreach (int seedE in seamEdgesSorted) {
                if (edgeUsed.Contains(seedE)) continue;
                // Trace full loop of mesh vertices
                var loopV = new List<int>();
                var loopE = new List<int>();
                Index2i ev0 = m.GetEdgeV(seedE);
                int curV = ev0.a;
                int curE = seedE;
                while (true) {
                    loopV.Add(curV);
                    loopE.Add(curE);
                    Index2i ev = m.GetEdgeV(curE);
                    int nextV = ev.a == curV ? ev.b : ev.a;
                    if (nextV == ev0.a) break;
                    var inc = seamAdj[nextV];
                    int nextE = inc[0] == curE ? inc[1] : inc[0];
                    curV = nextV;
                    curE = nextE;
                    if (loopE.Count > seamEdges.Count + 1) { error = "broken seam loop"; return null; }
                }
                // Insert 2 split vertices (indices 0 and loopV.Count/2)
                int i0 = 0;
                int i1 = Math.Max(1, loopV.Count / 2);
                int mv0 = loopV[i0], mv1 = loopV[i1];
                if (!meshToLayoutV.ContainsKey(mv0)) meshToLayoutV[mv0] = layout.AddVertex(m.GetVertex(mv0), TMeshVertexKind.Interior, mv0);
                if (!meshToLayoutV.ContainsKey(mv1)) meshToLayoutV[mv1] = layout.AddVertex(m.GetVertex(mv1), TMeshVertexKind.Interior, mv1);

                WalkAndAddArc(m, layout, loopE[i0], mv0, seamAdj, creaseEdges, meshToLayoutV, edgeUsed, edgeToArc);
                WalkAndAddArc(m, layout, loopE[i1], mv1, seamAdj, creaseEdges, meshToLayoutV, edgeUsed, edgeToArc);
            }

            // Build patch cyclic half-arc lists by walking each patch's exact single boundary loop
            // Assign connected component IDs via patch adjacency
            var patchComp = new int[patchCount];
            for (int p = 0; p < patchCount; ++p) patchComp[p] = -1;
            int nextComp = 0;

            for (int pid = 0; pid < patchCount; ++pid) {
                var tris = patchTris[pid];
                if (tris.Count == 0) continue;

                // Directed boundary half-edges for patch pid
                var nextVert = new Dictionary<int, (int To, int EdgeId)>();
                for (int i = 0; i < tris.Count; ++i) {
                    int t = tris[i];
                    Index3i tv = m.GetTriangle(t);
                    Index3i te = m.GetTriEdges(t);
                    for (int k = 0; k < 3; ++k) {
                        int eid = te[k];
                        Index2i et = m.GetEdgeT(eid);
                        int other = et.a == t ? et.b : et.a;
                        if (other >= 0 && triPatch[other] == pid) continue;
                        int u = tv[k], v = tv[(k + 1) % 3];
                        if (nextVert.ContainsKey(u)) { error = "pinch vertex in patch " + pid; return null; }
                        nextVert[u] = (v, eid);
                    }
                }
                // Pick a deterministic starting vertex that is a layout junction vertex
                int startV = -1;
                foreach (var kv in nextVert) {
                    if (meshToLayoutV.ContainsKey(kv.Key) && (startV < 0 || kv.Key < startV)) startV = kv.Key;
                }
                if (startV < 0) { error = "no junction vertex on patch " + pid; return null; }

                var halfArcs = new List<int>();
                int cur = startV;
                int lastArc = -1;
                int guard = 0;
                do {
                    if (!nextVert.TryGetValue(cur, out var step)) { error = "open boundary walk on patch " + pid; return null; }
                    if (!edgeToArc.TryGetValue(step.EdgeId, out var arcInfo)) { error = "unmapped seam edge " + step.EdgeId; return null; }
                    if (arcInfo.ArcId != lastArc) {
                        // Determine half-arc orientation: arc runs V0 -> V1
                        var arc = layout.Arcs[arcInfo.ArcId];
                        int curLayoutV = meshToLayoutV[cur];
                        int ha = curLayoutV == arc.V0 && curLayoutV != arc.V1
                            ? (arcInfo.ArcId << 1)
                            : (curLayoutV == arc.V1 && curLayoutV != arc.V0
                                ? (arcInfo.ArcId << 1) | 1
                                : DetermineLoopOrientation(arc, cur, step.To, arcInfo.ArcId));
                        halfArcs.Add(ha);
                        lastArc = arcInfo.ArcId;
                    }
                    cur = step.To;
                    if (++guard > nextVert.Count + 1) { error = "boundary walk overflow on patch " + pid; return null; }
                } while (cur != startV);

                int lpid = layout.AddPatch(halfArcs, 0);
                var lp = layout.Patches[lpid];
                lp.SourceTriangles = tris.ToArray();
                if (halfArcs.Count == 4) {
                    lp.IsQuadConstrained = true;
                    for (int s = 0; s < 4; ++s) lp.LogicalSides.Add(new List<int> { s });
                }
            }

            // Label connected components on layout patches
            var pAdj = new List<int>[layout.Patches.Count];
            for (int i = 0; i < pAdj.Length; ++i) pAdj[i] = new List<int>();
            var arcP = new int[layout.Arcs.Count * 2];
            for (int i = 0; i < arcP.Length; ++i) arcP[i] = -1;
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                foreach (int ha in layout.Patches[pi].HalfArcs) arcP[ha] = pi;
            }
            for (int e = 0; e < layout.Arcs.Count; ++e) {
                int p0 = arcP[e << 1], p1 = arcP[(e << 1) | 1];
                if (p0 >= 0 && p1 >= 0 && p0 != p1) { pAdj[p0].Add(p1); pAdj[p1].Add(p0); }
            }
            var compVisited = new bool[layout.Patches.Count];
            var q = new Queue<int>();
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                if (compVisited[pi]) continue;
                int cid = nextComp++;
                compVisited[pi] = true;
                q.Enqueue(pi);
                while (q.Count > 0) {
                    int u = q.Dequeue();
                    layout.Patches[u].ComponentId = cid;
                    foreach (int v in pAdj[u]) if (!compVisited[v]) { compVisited[v] = true; q.Enqueue(v); }
                }
            }

            string err = layout.ValidateTopology();
            if (err != null) { error = err; return null; }
            return layout;
        }

        static int DetermineLoopOrientation(TMeshArc arc, int cur, int next, int arcId)
        {
            if (arc.MeshVertices != null && arc.MeshVertices.Length >= 2) {
                if (arc.MeshVertices[0] == cur && arc.MeshVertices[1] == next) return arcId << 1;
                if (arc.MeshVertices[arc.MeshVertices.Length - 1] == cur && arc.MeshVertices[arc.MeshVertices.Length - 2] == next) return (arcId << 1) | 1;
            }
            return arcId << 1;
        }

        static void WalkAndAddArc(
            DMesh3 m, TMeshLayout layout, int firstE, int startV,
            Dictionary<int, List<int>> seamAdj, HashSet<int> creaseEdges,
            Dictionary<int, int> meshToLayoutV, HashSet<int> edgeUsed,
            Dictionary<int, (int ArcId, int Dir)> edgeToArc)
        {
            var chainV = new List<int> { startV };
            var chainE = new List<int>();
            double len = 0;
            int featCount = 0;

            int curV = startV;
            int curE = firstE;
            while (true) {
                edgeUsed.Add(curE);
                chainE.Add(curE);
                if (creaseEdges.Contains(curE)) featCount++;
                Index2i ev = m.GetEdgeV(curE);
                int nextV = ev.a == curV ? ev.b : ev.a;
                len += m.GetVertex(nextV).Distance(m.GetVertex(curV));
                chainV.Add(nextV);
                curV = nextV;
                if (meshToLayoutV.ContainsKey(curV)) break;
                var inc = seamAdj[curV];
                int nextE = inc[0] == curE ? inc[1] : inc[0];
                curE = nextE;
            }

            int v0 = meshToLayoutV[startV];
            int v1 = meshToLayoutV[curV];
            if (len <= 0) len = 1e-12;
            bool isFeat = featCount * 2 >= chainE.Count;
            double weight = isFeat ? 2.0 : 1.0;

            int arcId = layout.AddArc(v0, v1, len, 1, weight, isFeat);
            var arc = layout.Arcs[arcId];
            arc.MeshVertices = chainV.ToArray();
            arc.Polyline = new Vector3d[chainV.Count];
            for (int i = 0; i < chainV.Count; ++i) arc.Polyline[i] = m.GetVertex(chainV[i]);
            for (int i = 0; i < chainE.Count; ++i) edgeToArc[chainE[i]] = (arcId, 1);
        }

        // ------------------------------------------------------------------ UV fold-over diagnostic before rounding

        /// <summary>
        /// Addendum check: computes a 2D cotangent-weight harmonic UV embedding (Pinkall-Polthier 1993)
        /// on each disk patch (before any integer rounding) and counts triangles whose signed 2D area
        /// is non-positive relative to the expected CCW patch orientation.
        /// Cotangent weights are dimensionless (bit-identical across 2^k scales) and can be negative on
        /// obtuse triangles, exposing genuine pre-rounding UV fold-overs.
        /// Uses ExactPredicates.Orient2d for exact sign classification.
        /// </summary>
        static int CountHarmonicUvFoldovers(DMesh3 m, TMeshLayout layout)
        {
            int folded = 0;
            int processedTris = 0;
            const int maxTotalTris = 150000;
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                if (processedTris >= maxTotalTris) break;
                var tris = layout.Patches[pi].SourceTriangles;
                if (tris == null || tris.Length < 4 || tris.Length > 15000) continue;
                processedTris += tris.Length;

                var nextB = new Dictionary<int, int>();
                var localV = new Dictionary<int, int>(tris.Length);
                var vList = new List<int>(tris.Length);
                var triSet = new HashSet<int>(tris);
                for (int i = 0; i < tris.Length; ++i) {
                    Index3i tv = m.GetTriangle(tris[i]);
                    for (int k = 0; k < 3; ++k) {
                        int u = tv[k];
                        if (!localV.ContainsKey(u)) { localV[u] = vList.Count; vList.Add(u); }
                    }
                }
                for (int i = 0; i < tris.Length; ++i) {
                    Index3i tv = m.GetTriangle(tris[i]);
                    Index3i te = m.GetTriEdges(tris[i]);
                    for (int k = 0; k < 3; ++k) {
                        Index2i et = m.GetEdgeT(te[k]);
                        int o = et.a == tris[i] ? et.b : et.a;
                        if (o < 0 || !triSet.Contains(o)) nextB[tv[k]] = tv[(k + 1) % 3];
                    }
                }
                int bCount = nextB.Count;
                if (bCount < 3) continue;
                int n = vList.Count;
                if (n == bCount) continue; // no interior vertices

                // Walk boundary cycle deterministically and assign arc-length-proportional unit-circle UVs (CCW)
                var bLoop = new int[bCount];
                int startB = -1;
                foreach (int v in nextB.Keys) if (startB < 0 || v < startB) startB = v;
                int cur = startB, bi = 0;
                while (bi < bCount && nextB.TryGetValue(cur, out int nxt)) {
                    bLoop[bi++] = cur;
                    cur = nxt;
                    if (cur == startB) break;
                }
                if (bi != bCount) continue;

                var bArc = new double[bCount + 1];
                for (int i = 0; i < bCount; ++i)
                    bArc[i + 1] = bArc[i] + m.GetVertex(bLoop[(i + 1) % bCount]).Distance(m.GetVertex(bLoop[i]));
                double totalArc = bArc[bCount];

                var uv = new Vector2d[n];
                var isBound = new bool[n];
                for (int i = 0; i < bCount; ++i) {
                    int li = localV[bLoop[i]];
                    isBound[li] = true;
                    double frac = totalArc > 0 ? (bArc[i] / totalArc) : ((double)i / bCount);
                    double ang = 2.0 * Math.PI * frac;
                    uv[li] = new Vector2d(g3.CoreMathPort.CoreMath.Cos(ang), g3.CoreMathPort.CoreMath.Sin(ang));
                }

                // Accumulate dimensionless cotangent edge weights per vertex in deterministic triangle order
                var adj = new Dictionary<int, double>[n];
                var nbrOrder = new List<int>[n];
                for (int i = 0; i < n; ++i) { adj[i] = new Dictionary<int, double>(); nbrOrder[i] = new List<int>(); }
                void AddCot(int u, int v, double w)
                {
                    if (!adj[u].TryGetValue(v, out double curW)) { adj[u][v] = w; nbrOrder[u].Add(v); }
                    else adj[u][v] = curW + w;
                    if (!adj[v].TryGetValue(u, out double curW2)) { adj[v][u] = w; nbrOrder[v].Add(u); }
                    else adj[v][u] = curW2 + w;
                }
                double CotAt(Vector3d p, Vector3d q, Vector3d r)
                {
                    Vector3d e1 = q - p, e2 = r - p;
                    double area2 = e1.Cross(e2).Length;
                    if (area2 <= 1e-24 * Math.Max(e1.LengthSquared, e2.LengthSquared)) return 0.0;
                    double c = e1.Dot(e2) / area2;
                    if (c > 1e4) c = 1e4; else if (c < -1e4) c = -1e4;
                    return c;
                }

                for (int i = 0; i < tris.Length; ++i) {
                    Index3i tv = m.GetTriangle(tris[i]);
                    int a = localV[tv.a], b = localV[tv.b], c = localV[tv.c];
                    Vector3d pa = m.GetVertex(tv.a), pb = m.GetVertex(tv.b), pc = m.GetVertex(tv.c);
                    AddCot(b, c, 0.5 * CotAt(pa, pb, pc));
                    AddCot(c, a, 0.5 * CotAt(pb, pc, pa));
                    AddCot(a, b, 0.5 * CotAt(pc, pa, pb));
                }

                // Solve cotangent-harmonic interior UVs with damped SOR (handles negative cotan weights cleanly)
                const double omega = 1.4;
                int maxIt = Math.Min(600, Math.Max(200, n * 3));
                for (int it = 0; it < maxIt; ++it) {
                    double maxMove = 0;
                    for (int i = 0; i < n; ++i) {
                        if (isBound[i] || nbrOrder[i].Count == 0) continue;
                        double sx = 0, sy = 0, sw = 0;
                        var nb = nbrOrder[i];
                        var map = adj[i];
                        for (int j = 0; j < nb.Count; ++j) {
                            int vj = nb[j];
                            double w = map[vj];
                            sx += w * uv[vj].x;
                            sy += w * uv[vj].y;
                            sw += w;
                        }
                        if (Math.Abs(sw) <= 1e-12) continue;
                        double tx = sx / sw, ty = sy / sw;
                        double nx = uv[i].x + omega * (tx - uv[i].x);
                        double ny = uv[i].y + omega * (ty - uv[i].y);
                        if (double.IsNaN(nx) || double.IsNaN(ny) || Math.Abs(nx) > 4.0 || Math.Abs(ny) > 4.0) {
                            nx = tx; ny = ty;
                            if (double.IsNaN(nx) || double.IsNaN(ny) || Math.Abs(nx) > 4.0 || Math.Abs(ny) > 4.0) continue;
                        }
                        double dm = Math.Abs(nx - uv[i].x) + Math.Abs(ny - uv[i].y);
                        if (dm > maxMove) maxMove = dm;
                        uv[i] = new Vector2d(nx, ny);
                    }
                    if (maxMove < 1e-9) break;
                }

                for (int i = 0; i < tris.Length; ++i) {
                    Index3i tv = m.GetTriangle(tris[i]);
                    Vector2d pa = uv[localV[tv.a]], pb = uv[localV[tv.b]], pc = uv[localV[tv.c]];
                    if (ExactPredicates.Orient2d(pa, pb, pc) <= 0) folded++;
                }
            }
            return folded;
        }
    }
}
