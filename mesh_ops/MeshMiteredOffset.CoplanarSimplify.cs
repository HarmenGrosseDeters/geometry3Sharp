// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the clean-up of coplanar faces that keeps the seams (#2080).
    public partial class MeshMiteredOffset
    {
        // ---- Seam-preserving coplanar cleanup (#2080 Option B) ----
        //
        // Removes redundant vertices inside flat offset faces and along straight creases between two flat faces
        // after the exact boolean, without modifying ExactMesh*. Boundary edges, non-manifold edges, and exact
        // touching-contact vertices (duplicated world positions, #1956) are locked. Every flat patch keeps a fixed
        // plane from its largest-area non-sliver triangle (merged small-to-large only when every vertex of the
        // smaller patch lies within planTol of the larger patch's plane), preventing cumulative drift on curved
        // surfaces. Ear clipping uses exact 2D Orient2d and intra-patch Lawson flips use exact InCircle in the
        // patch's dominant-axis projection. Every simplified candidate is verified closed, clean (when SafeRounding
        // is enabled), volume-consistent, and within the offset distance contract; localized self-intersections lock
        // the offending 1-rings and retry up to 2 times within the same work budget (#2345), and any remaining failure
        // rolls back cleanly to the unsimplified boolean result.
        bool try_simplify_coplanar_faces(ref DMesh3 res, DMesh3 workMesh, List<(Vector3d a, Vector3d b)> boundaryEdgeSegs,
            double dWork, double diagWork)
        {
            if (res == null || res.TriangleCount <= 4)
                return true;

            long budget = SimplifyWorkBudget > 0 ? SimplifyWorkBudget : Math.Max(65536L, 64L * res.TriangleCount);
            long totalWork = 0;
            HashSet<Vector3d> extraLocked = null;
            DMesh3 candidate = null;
            int removed = 0;
            bool preCheckedClean = false;
            bool preCheckedFailed = false;

            const int MaxSelfIntersectionRetries = 2;
            for (int attempt = 0; attempt <= MaxSelfIntersectionRetries; ++attempt) {
                long remBudget = budget - totalWork;
                if (remBudget <= 0) {
                    candidate = null;
                    removed = 0;
                    break;
                }
                candidate = CoplanarSimplifier.Run(res, dWork, diagWork, remBudget, Cancellation, out long workCount, out removed,
                    requireNonDegenerate: SafeRounding, extraLockedPositions: extraLocked);
                totalWork += workCount;
                SimplifyWorkCount = totalWork;

                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification");
                    return false;
                }
                if (candidate == null || removed == 0)
                    break;
                if (SimplifyAttemptHook != null) {
                    candidate = SimplifyAttemptHook(candidate, attempt);
                    if (candidate == null)
                        break;
                }

                if (!SafeRounding || SimplifyResultHook != null || attempt == MaxSelfIntersectionRetries || totalWork >= budget)
                    break;
                if (!ExactMeshBoolean.IsWindingClosed(candidate)) {
                    preCheckedFailed = true;
                    break;
                }

                string attemptReason = MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true);
                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
                if (attemptReason == "" || is_pure_contacts_only(candidate, attemptReason)) {
                    preCheckedClean = true;
                    break;
                }
                if (attemptReason != "self-intersections") {
                    preCheckedFailed = true;
                    break;
                }

                // (#2345) A localized self-intersection (e.g. flattening across a nearby overhang) must not
                // discard valid simplification across the entire mesh: lock the offending triangles' vertices
                // (and their 1-ring neighborhoods in res) and retry within the same work budget.
                // Cap pair enumeration at SolidBooleanPipeline.FinalCheckPairCap so non-localized failures bail out
                // deterministically (SelfIntersectionPairsAtMost returns the complete sorted set when Count <= cap).
                var siPairs = MeshRepairMetrics.SelfIntersectionPairsAtMost(candidate, SolidBooleanPipeline.FinalCheckPairCap);
                if (is_cancelled()) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
                if (siPairs.Count == 0 || siPairs.Count > SolidBooleanPipeline.FinalCheckPairCap) {
                    preCheckedFailed = true;
                    break;
                }
                if (extraLocked == null)
                    extraLocked = new HashSet<Vector3d>();
                int prevLocked = extraLocked.Count;
                for (int i = 0; i < siPairs.Count; ++i) {
                    Index3i fa = candidate.GetTriangle(siPairs[i].a);
                    Index3i fb = candidate.GetTriangle(siPairs[i].b);
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.a)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.b)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fa.c)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.a)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.b)));
                    extraLocked.Add(canon_pos(candidate.GetVertex(fb.c)));
                }
                if (extraLocked.Count == prevLocked) {
                    preCheckedFailed = true;
                    break;
                }
                SimplifySelfIntersectionRetries++;
            }

            if (candidate == null || removed == 0) {
                if (SimplifySelfIntersectionRetries > 0) {
                    SimplifyReverted = true;
                    SimplifyVerticesRemoved = 0;
                }
                return true;
            }

            if (SimplifyResultHook != null) {
                candidate = SimplifyResultHook(candidate);
                preCheckedClean = false;
                preCheckedFailed = false;
            }

            bool ok = !preCheckedFailed && candidate != null && candidate.TriangleCount > 0 && ExactMeshBoolean.IsWindingClosed(candidate);
            if (ok && SafeRounding && !preCheckedClean) {
                string reason = MeshRobustRepair.NotCleanReason(candidate, checkSelfIntersections: true);
                ok = reason == "" || is_pure_contacts_only(candidate, reason);
            }
            if (ok) {
                Vector2d vaBefore = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex);
                Vector2d vaAfter = MeshMeasurements.VolumeArea(candidate, candidate.TriangleIndices(), candidate.GetVertex);
                double areaBefore = Math.Max(0.0, vaBefore.y);
                double volRoundFloor = 64.0 * 1.1102230246251565e-16 * Math.Max(1.0, diagWork) * areaBefore;
                double volTol = Math.Max(1e-6 * dWork * areaBefore, Math.Max(1e-12 * Math.Abs(vaBefore.x), volRoundFloor));
                ok = MathUtil.IsFinite(vaAfter.x) && vaAfter.x > 0.0 && Math.Abs(vaAfter.x - vaBefore.x) <= volTol;
            }
            if (ok) {
                ok = verify_result_distances_core(candidate, workMesh, boundaryEdgeSegs, dWork, Mode, MiterLimit,
                    Cancellation, out OffsetStatus errStatus, out _);
                if (!ok && errStatus == OffsetStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during coplanar simplification verification");
                    return false;
                }
            }

            if (ok) {
                res = candidate;
                SimplifyVerticesRemoved = removed;
            } else {
                SimplifyReverted = true;
                SimplifyVerticesRemoved = 0;
            }
            return true;
        }

        internal sealed class CoplanarSimplifier
        {
            const int MaxVertexRechecks = 32;

            readonly Vector3d[] verts;
            readonly bool[] locked;
            readonly bool[] aliveVert;
            readonly List<Index3i> tris;
            readonly List<bool> aliveTri;
            readonly List<int> triPatch;
            readonly List<int>[] vertTris;
            readonly Dictionary<long, int> dirEdgeTri;
            readonly HashSet<long> lockedEdges;

            readonly List<Vector3d> patchNormal = new List<Vector3d>();
            readonly List<double> patchOffset = new List<double>();
            readonly List<double> patchArea2 = new List<double>();
            readonly List<int> patchProjAxis = new List<int>();
            readonly List<bool> patchProjFlip = new List<bool>();

            readonly double planTol;
            readonly double lineTol;
            readonly double sliverAltTol;
            readonly double minTriArea2;
            readonly long workBudget;
            readonly CancellationToken cancellation;

            long workCount;
            int removed;

            bool consume_work()
            {
                if (workCount >= workBudget)
                    return false;
                workCount++;
                return true;
            }

            CoplanarSimplifier(DMesh3 mesh, double dWork, double diagWork, long workBudget, CancellationToken cancellation,
                bool requireNonDegenerate, HashSet<Vector3d> extraLockedPositions = null)
            {
                this.workBudget = Math.Max(1L, workBudget);
                this.cancellation = cancellation;

                double refDiag = Math.Max(1.0, diagWork);
                // Keep planTol tight enough to preserve curved facets and the offset distance contract (<= 1e-6 * dWork,
                // <= 1e-8 * refDiag), while giving SafeRounding vertex nudges (~1e-9..1e-8 * refDiag) margin so 1-ulp
                // platform differences in input trig coordinates do not split flat offset faces.
                planTol = Math.Min(1e-6 * dWork, 1e-8 * refDiag);
                lineTol = Math.Min(1e-5 * dWork, Math.Max(4.0 * planTol, 1e-8 * refDiag));
                // Keep sliverAltTol tied to a tight rounding floor (not 2e5 * planTol) so real narrow bevel strips are
                // never misclassified as slivers, while micro-slivers whose normal can tilt past CoplanarDotThreshold
                // from rounding noise still bridge into adjacent patches.
                double baseRoundTol = Math.Min(1e-6 * dWork, Math.Max(1e-9 * dWork, 1e-11 * refDiag));
                sliverAltTol = 2e5 * baseRoundTol;
                if (requireNonDegenerate) {
                    double meshDiag = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
                    double dRef = (meshDiag > 0.0 && MathUtil.IsFinite(meshDiag)) ? meshDiag : diagWork;
                    minTriArea2 = 4e-12 * dRef * dRef;
                } else {
                    minTriArea2 = 0.0;
                }

                int nv = mesh.VertexCount;
                int nt = mesh.TriangleCount;
                verts = new Vector3d[nv];
                locked = new bool[nv];
                aliveVert = new bool[nv];
                vertTris = new List<int>[nv];
                var vidToLocal = new Dictionary<int, int>(nv);
                var posCount = new Dictionary<Vector3d, int>(nv);

                int vi = 0;
                foreach (int vid in mesh.VertexIndices()) {
                    Vector3d p = mesh.GetVertex(vid);
                    vidToLocal[vid] = vi;
                    verts[vi] = p;
                    aliveVert[vi] = true;
                    vertTris[vi] = new List<int>(6);
                    Vector3d cp = canon_pos(p);
                    posCount.TryGetValue(cp, out int c);
                    posCount[cp] = c + 1;
                    vi++;
                }
                for (int i = 0; i < nv; ++i) {
                    if (posCount[canon_pos(verts[i])] > 1)
                        locked[i] = true;
                }

                tris = new List<Index3i>(nt + nv);
                aliveTri = new List<bool>(nt + nv);
                triPatch = new List<int>(nt + nv);
                dirEdgeTri = new Dictionary<long, int>(nt * 3, PairKeys.Comparer);
                lockedEdges = new HashSet<long>(PairKeys.Comparer);
                var undirCount = new Dictionary<long, int>(nt * 2, PairKeys.Comparer);
                var badDirEdges = new HashSet<long>(PairKeys.Comparer);

                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i f = mesh.GetTriangle(tid);
                    int a = vidToLocal[f.a], b = vidToLocal[f.b], c = vidToLocal[f.c];
                    int t = tris.Count;
                    tris.Add(new Index3i(a, b, c));
                    aliveTri.Add(true);
                    triPatch.Add(-1);
                    vertTris[a].Add(t);
                    vertTris[b].Add(t);
                    vertTris[c].Add(t);
                    record_initial_edge(a, b, t, undirCount, badDirEdges);
                    record_initial_edge(b, c, t, undirCount, badDirEdges);
                    record_initial_edge(c, a, t, undirCount, badDirEdges);
                }

                // Lock every boundary or non-manifold edge and all vertices of triangles touching them.
                int initialTris = tris.Count;
                for (int t = 0; t < initialTris; ++t) {
                    Index3i f = tris[t];
                    bool touchBad = is_bad_initial_edge(f.a, f.b, undirCount, badDirEdges)
                        || is_bad_initial_edge(f.b, f.c, undirCount, badDirEdges)
                        || is_bad_initial_edge(f.c, f.a, undirCount, badDirEdges);
                    if (touchBad)
                        lock_initial_tri(t);
                }

                // (#2345) On targeted lock-and-retry, lock every initial triangle touching a vertex that
                // participated in a self-intersection on the previous pass.
                if (extraLockedPositions != null && extraLockedPositions.Count > 0) {
                    for (int t = 0; t < initialTris; ++t) {
                        Index3i f = tris[t];
                        if (extraLockedPositions.Contains(canon_pos(verts[f.a]))
                            || extraLockedPositions.Contains(canon_pos(verts[f.b]))
                            || extraLockedPositions.Contains(canon_pos(verts[f.c])))
                            lock_initial_tri(t);
                    }
                }

                // Lock non-sliver triangles touching sharp foldback edges (dihedral > 120 deg, n0 . n1 < -0.5, e.g.
                // microscopic 180-degree pleats produced on rotated offsets) so ear clipping and Lawson flips never
                // modify a folded overhang and introduce self-intersections.
                // Micro-slivers (alt <= sliverAltTol) are excluded so Phase B can still flatten 1-ulp crease slivers
                // (e.g. rotated boxes simplifying to 12 triangles); any rare unlocked overhang that self-intersects is
                // caught and locked locally by the bounded lock-and-retry in try_simplify_coplanar_faces (#2345).
                var initNorm = new Vector3d[initialTris];
                var initValid = new bool[initialTris];
                for (int t = 0; t < initialTris; ++t) {
                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);
                    double len = cr.Length;
                    double maxE = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                    double alt = maxE > 0.0 ? len / maxE : 0.0;
                    if (len > 0.0 && MathUtil.IsFinite(len) && alt > sliverAltTol) {
                        initNorm[t] = cr / len;
                        initValid[t] = true;
                    }
                }
                for (int t = 0; t < initialTris; ++t) {
                    if (!initValid[t]) continue;
                    Index3i f = tris[t];
                    for (int ek = 0; ek < 3; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        if (nb <= t || !initValid[nb]) continue;
                        if (initNorm[t].Dot(initNorm[nb]) < -0.5) {
                            lock_initial_tri(t);
                            lock_initial_tri(nb);
                        }
                    }
                }
            }

            void lock_initial_tri(int t)
            {
                Index3i f = tris[t];
                locked[f.a] = true;
                locked[f.b] = true;
                locked[f.c] = true;
                lockedEdges.Add(edge_key(f.a, f.b));
                lockedEdges.Add(edge_key(f.b, f.c));
                lockedEdges.Add(edge_key(f.c, f.a));
            }

            void record_initial_edge(int u, int v, int tri, Dictionary<long, int> undirCount, HashSet<long> badDirEdges)
            {
                long uk = edge_key(u, v);
                undirCount.TryGetValue(uk, out int c);
                undirCount[uk] = c + 1;
                long dk = dir_edge_key(u, v);
                if (dirEdgeTri.ContainsKey(dk))
                    badDirEdges.Add(uk);
                else
                    dirEdgeTri[dk] = tri;
            }

            bool is_bad_initial_edge(int u, int v, Dictionary<long, int> undirCount, HashSet<long> badDirEdges)
            {
                long uk = edge_key(u, v);
                if (badDirEdges.Contains(uk) || undirCount[uk] != 2)
                    return true;
                return !dirEdgeTri.ContainsKey(dir_edge_key(u, v)) || !dirEdgeTri.ContainsKey(dir_edge_key(v, u));
            }

            public static DMesh3 Run(DMesh3 mesh, double dWork, double diagWork, long workBudget,
                CancellationToken cancellation, out long workCount, out int removed, bool requireNonDegenerate = false,
                HashSet<Vector3d> extraLockedPositions = null)
            {
                var s = new CoplanarSimplifier(mesh, dWork, diagWork, workBudget, cancellation, requireNonDegenerate, extraLockedPositions);
                DMesh3 result = s.execute();
                workCount = s.workCount;
                removed = s.removed;
                return result;
            }

            DMesh3 execute()
            {
                if (cancellation.IsCancellationRequested)
                    return null;

                build_flat_patches();
                if (cancellation.IsCancellationRequested || workCount >= workBudget)
                    return null;

                int firstNewTri = tris.Count;
                remove_redundant_vertices();
                if (cancellation.IsCancellationRequested || removed == 0)
                    return null;

                if (workCount < workBudget)
                    lawson_flip_new_edges(firstNewTri);
                if (cancellation.IsCancellationRequested)
                    return null;

                return build_result_mesh();
            }

            void build_flat_patches()
            {
                int nt = tris.Count;
                var triNormal = new Vector3d[nt];
                var triArea2 = new double[nt];
                var isSliver = new bool[nt];
                var nonSliverOrder = new List<int>(nt);

                for (int t = 0; t < nt; ++t) {
                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);
                    double area2 = cr.Length;
                    double maxE = Math.Max((b - a).Length, Math.Max((c - b).Length, (a - c).Length));
                    double alt = maxE > 0.0 ? area2 / maxE : 0.0;
                    triArea2[t] = area2;
                    if (area2 > 0.0 && MathUtil.IsFinite(area2) && alt > sliverAltTol) {
                        triNormal[t] = cr / area2;
                        nonSliverOrder.Add(t);
                    } else {
                        isSliver[t] = true;
                    }
                }

                // Deterministic seed order: largest non-sliver triangles first (highest plane precision), tie-break by index.
                nonSliverOrder.Sort((i, j) => {
                    int cmp = triArea2[j].CompareTo(triArea2[i]);
                    return cmp != 0 ? cmp : i.CompareTo(j);
                });

                var patchVerts = new List<List<int>>();
                var patchVertSets = new List<HashSet<int>>();
                var bfs = new Queue<int>();

                // Phase A: flood-fill connected non-sliver coplanar patches against each patch's fixed seed plane.
                for (int si = 0; si < nonSliverOrder.Count && workCount < workBudget; ++si) {
                    if ((si & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int seed = nonSliverOrder[si];
                    if (triPatch[seed] >= 0)
                        continue;

                    int pid = patchNormal.Count;
                    Vector3d n = triNormal[seed];
                    Index3i sf = tris[seed];
                    double c = (n.Dot(verts[sf.a]) + n.Dot(verts[sf.b]) + n.Dot(verts[sf.c])) / 3.0;
                    patchNormal.Add(n);
                    patchOffset.Add(c);
                    patchArea2.Add(0.0);
                    var pVerts = new List<int>(8);
                    var pSet = new HashSet<int>();
                    patchVerts.Add(pVerts);
                    patchVertSets.Add(pSet);

                    triPatch[seed] = pid;
                    bfs.Enqueue(seed);
                    double areaSum = 0.0;
                    while (bfs.Count > 0) {
                        if (!consume_work())
                            return;
                        int cur = bfs.Dequeue();
                        areaSum += triArea2[cur];
                        Index3i f = tris[cur];
                        add_patch_vert(f.a, pVerts, pSet);
                        add_patch_vert(f.b, pVerts, pSet);
                        add_patch_vert(f.c, pVerts, pSet);

                        try_flood_non_sliver(f.a, f.b, pid, n, c, isSliver, triNormal, bfs);
                        try_flood_non_sliver(f.b, f.c, pid, n, c, isSliver, triNormal, bfs);
                        try_flood_non_sliver(f.c, f.a, pid, n, c, isSliver, triNormal, bfs);
                    }
                    patchArea2[pid] = areaSum;
                }
                if (workCount >= workBudget)
                    return;

                // Phase B: assign sliver triangles adjacent to assigned patches via bounded BFS so 1-ulp sliver strips
                // do not split a flat face into disconnected patches.
                var sliverQueue = new Queue<int>();
                var inSliverQueue = new bool[nt];
                for (int t = 0; t < nt; ++t) {
                    if (!isSliver[t] || triPatch[t] >= 0) continue;
                    if (has_assigned_manifold_neighbor(t)) {
                        inSliverQueue[t] = true;
                        sliverQueue.Enqueue(t);
                    }
                }
                while (sliverQueue.Count > 0) {
                    if ((workCount & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int t = sliverQueue.Dequeue();
                    inSliverQueue[t] = false;
                    if (triPatch[t] >= 0)
                        continue;
                    if (!consume_work())
                        return;

                    Index3i f = tris[t];
                    Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
                    Vector3d cr = (b - a).Cross(c - a);

                    int bestPid = -1;
                    double bestProj = double.NegativeInfinity;
                    double bestArea = -1.0;
                    bool anyDistinctPlanes = false;
                    int firstCompatPid = -1;

                    for (int ek = 0; ek < 3; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (lockedEdges.Contains(edge_key(u, v))) continue;
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        int npid = triPatch[nb];
                        if (npid < 0) continue;
                        Vector3d pn = patchNormal[npid];
                        double pc = patchOffset[npid];
                        if (!(Math.Abs(pn.Dot(a) - pc) <= planTol)
                            || !(Math.Abs(pn.Dot(b) - pc) <= planTol)
                            || !(Math.Abs(pn.Dot(c) - pc) <= planTol))
                            continue;

                        if (firstCompatPid < 0)
                            firstCompatPid = npid;
                        else if (patchNormal[firstCompatPid].Dot(pn) <= CoplanarDotThreshold)
                            anyDistinctPlanes = true;

                        double proj = cr.Dot(pn);
                        double area = patchArea2[npid];
                        if (bestPid < 0
                            || proj > bestProj
                            || (proj == bestProj && (area > bestArea || (area == bestArea && npid < bestPid)))) {
                            bestPid = npid;
                            bestProj = proj;
                            bestArea = area;
                        }
                    }

                    // When multiple non-coplanar neighbor planes are compatible (sliver on a crease), require
                    // non-negative projected orientation so the sliver joins the face it lies on. When only one
                    // plane is compatible, also admit micro-pleat slivers (within planTol of that single plane,
                    // e.g. 1e-15-thick creases on rotated faces) so vertex removal can flatten them cleanly while
                    // ear-clipping and Lawson CCW guards prevent any folded output.
                    if (bestPid >= 0 && (!anyDistinctPlanes || bestProj >= 0.0)) {
                        triPatch[t] = bestPid;
                        var pv = patchVerts[bestPid];
                        var ps = patchVertSets[bestPid];
                        add_patch_vert(f.a, pv, ps);
                        add_patch_vert(f.b, pv, ps);
                        add_patch_vert(f.c, pv, ps);
                        for (int ek = 0; ek < 3; ++ek) {
                            int u = f[ek], v = f[(ek + 1) % 3];
                            if (lockedEdges.Contains(edge_key(u, v))) continue;
                            if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                            if (isSliver[nb] && triPatch[nb] < 0 && !inSliverQueue[nb]) {
                                inSliverQueue[nb] = true;
                                sliverQueue.Enqueue(nb);
                            }
                        }
                    }
                }
                if (workCount >= workBudget)
                    return;

                // Phase C: small-to-large merging of adjacent coplanar patches (including patches bridged by slivers),
                // verifying every vertex against the larger-area patch's fixed plane (zero drift) and merging vertex
                // sets small-to-large (O(V log V)) with generation-keyed rejected-pair caching.
                int np = patchNormal.Count;
                var parent = new int[np];
                var patchPlaneGen = new int[np];
                for (int p = 0; p < np; ++p) parent[p] = p;
                var rejectedPairs = new HashSet<(int rLo, int rHi, int gLo, int gHi)>();

                for (int t = 0; t < nt && workCount < workBudget; ++t) {
                    if ((t & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int pA = triPatch[t];
                    if (pA < 0) continue;
                    Index3i f = tris[t];
                    for (int ek = 0; ek < 3 && workCount < workBudget; ++ek) {
                        int u = f[ek], v = f[(ek + 1) % 3];
                        if (lockedEdges.Contains(edge_key(u, v))) continue;
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb)) continue;
                        if (nb <= t) continue;
                        int pB = triPatch[nb];
                        if (pB < 0) continue;
                        int rA = dsu_find(parent, pA);
                        int rB = dsu_find(parent, pB);
                        if (rA == rB) continue;

                        int rLo = rA < rB ? rA : rB;
                        int rHi = rA < rB ? rB : rA;
                        var pairKey = (rLo, rHi, patchPlaneGen[rLo], patchPlaneGen[rHi]);
                        if (rejectedPairs.Contains(pairKey))
                            continue;

                        int planeSrc = (patchArea2[rA] > patchArea2[rB] || (patchArea2[rA] == patchArea2[rB] && rA < rB)) ? rA : rB;
                        int other = planeSrc == rA ? rB : rA;
                        if (patchNormal[planeSrc].Dot(patchNormal[other]) <= CoplanarDotThreshold) {
                            rejectedPairs.Add(pairKey);
                            continue;
                        }

                        Vector3d keepN = patchNormal[planeSrc];
                        double keepC = patchOffset[planeSrc];
                        var otherVerts = patchVerts[other];
                        bool allFit = true;
                        for (int k = 0; k < otherVerts.Count; ++k) {
                            if (!consume_work())
                                return;
                            if (!(Math.Abs(keepN.Dot(verts[otherVerts[k]]) - keepC) <= planTol)) {
                                allFit = false;
                                break;
                            }
                        }
                        if (!allFit) {
                            rejectedPairs.Add(pairKey);
                            continue;
                        }

                        // Merge the smaller vertex set into the larger vertex set (O(V log V) total) while keeping
                        // planeSrc's fixed plane parameters on the surviving root.
                        int dstRoot = patchVerts[rA].Count >= patchVerts[rB].Count ? rA : rB;
                        int srcRoot = dstRoot == rA ? rB : rA;
                        parent[srcRoot] = dstRoot;
                        patchPlaneGen[dstRoot]++;
                        patchNormal[dstRoot] = keepN;
                        patchOffset[dstRoot] = keepC;
                        patchArea2[dstRoot] = patchArea2[rA] + patchArea2[rB];
                        var dstVerts = patchVerts[dstRoot];
                        var dstSet = patchVertSets[dstRoot];
                        var srcVerts = patchVerts[srcRoot];
                        for (int k = 0; k < srcVerts.Count; ++k) {
                            if (!consume_work())
                                return;
                            add_patch_vert(srcVerts[k], dstVerts, dstSet);
                        }
                        patchVerts[srcRoot] = null;
                        patchVertSets[srcRoot] = null;
                    }
                }
                if (workCount >= workBudget)
                    return;

                for (int t = 0; t < nt; ++t) {
                    if (triPatch[t] >= 0)
                        triPatch[t] = dsu_find(parent, triPatch[t]);
                }

                for (int p = 0; p < np; ++p) {
                    Vector3d n = patchNormal[p];
                    double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
                    if (ax >= ay && ax >= az) {
                        patchProjAxis.Add(0);
                        patchProjFlip.Add(n.x < 0.0);
                    } else if (ay >= az) {
                        patchProjAxis.Add(1);
                        patchProjFlip.Add(n.y < 0.0);
                    } else {
                        patchProjAxis.Add(2);
                        patchProjFlip.Add(n.z < 0.0);
                    }
                }
            }

            static void add_patch_vert(int v, List<int> list, HashSet<int> set)
            {
                if (set.Add(v))
                    list.Add(v);
            }

            void try_flood_non_sliver(int u, int v, int pid, Vector3d n, double c,
                bool[] isSliver, Vector3d[] triNormal, Queue<int> bfs)
            {
                if (lockedEdges.Contains(edge_key(u, v)))
                    return;
                if (!dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb))
                    return;
                if (isSliver[nb] || triPatch[nb] >= 0)
                    return;
                if (triNormal[nb].Dot(n) <= CoplanarDotThreshold)
                    return;
                Index3i f = tris[nb];
                if (!(Math.Abs(n.Dot(verts[f.a]) - c) <= planTol)
                    || !(Math.Abs(n.Dot(verts[f.b]) - c) <= planTol)
                    || !(Math.Abs(n.Dot(verts[f.c]) - c) <= planTol))
                    return;
                triPatch[nb] = pid;
                bfs.Enqueue(nb);
            }

            bool has_assigned_manifold_neighbor(int t)
            {
                Index3i f = tris[t];
                for (int ek = 0; ek < 3; ++ek) {
                    int u = f[ek], v = f[(ek + 1) % 3];
                    if (lockedEdges.Contains(edge_key(u, v))) continue;
                    if (dirEdgeTri.TryGetValue(dir_edge_key(v, u), out int nb) && triPatch[nb] >= 0)
                        return true;
                }
                return false;
            }

            void remove_redundant_vertices()
            {
                int nv = verts.Length;
                var candidates = new List<int>(nv);
                for (int v = 0; v < nv; ++v) {
                    if (!locked[v] && vertTris[v].Count >= 3)
                        candidates.Add(v);
                }
                candidates.Sort((a, b) => {
                    Vector3d pa = verts[a], pb = verts[b];
                    int c = pa.x.CompareTo(pb.x);
                    if (c != 0) return c;
                    c = pa.y.CompareTo(pb.y);
                    if (c != 0) return c;
                    c = pa.z.CompareTo(pb.z);
                    return c != 0 ? c : a.CompareTo(b);
                });

                var queue = new Queue<int>(candidates.Count);
                var inQueue = new bool[nv];
                var rechecks = new int[nv];
                for (int i = 0; i < candidates.Count; ++i) {
                    int v = candidates[i];
                    inQueue[v] = true;
                    queue.Enqueue(v);
                }

                var fanTris = new List<int>(16);
                var rimVerts = new List<int>(16);
                var newTris0 = new List<Index3i>(16);
                var newTris1 = new List<Index3i>(16);
                var rimStamp = new int[nv];
                int curRimStamp = 0;
                int pops = 0;

                while (queue.Count > 0 && workCount < workBudget) {
                    if ((++pops & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    int v = queue.Dequeue();
                    inQueue[v] = false;
                    if (!aliveVert[v] || locked[v] || vertTris[v].Count < 3)
                        continue;

                    if (try_remove_vertex(v, fanTris, rimVerts, newTris0, newTris1, rimStamp, ref curRimStamp)) {
                        aliveVert[v] = false;
                        removed++;
                        for (int i = 0; i < rimVerts.Count; ++i) {
                            int r = rimVerts[i];
                            if (aliveVert[r] && !locked[r] && !inQueue[r] && rechecks[r] < MaxVertexRechecks) {
                                rechecks[r]++;
                                inQueue[r] = true;
                                queue.Enqueue(r);
                            }
                        }
                    }
                }
            }

            bool try_remove_vertex(int v, List<int> fanTris, List<int> rimVerts,
                List<Index3i> newTris0, List<Index3i> newTris1, int[] rimStamp, ref int curRimStamp)
            {
                var inc = vertTris[v];
                int deg = inc.Count;
                if (deg < 3)
                    return false;

                // Pick deterministic starting triangle (smallest index in inc).
                int startTri = inc[0];
                for (int i = 1; i < deg; ++i) {
                    if (inc[i] < startTri) startTri = inc[i];
                }

                fanTris.Clear();
                rimVerts.Clear();
                curRimStamp++;

                int curTri = startTri;
                for (int step = 0; step < deg; ++step) {
                    if (!consume_work())
                        return false;
                    if (!aliveTri[curTri] || triPatch[curTri] < 0)
                        return false;
                    if (!tri_opposite_edge(tris[curTri], v, out int rCur, out int rNext))
                        return false;
                    if (lockedEdges.Contains(edge_key(v, rCur))
                        || lockedEdges.Contains(edge_key(v, rNext))
                        || lockedEdges.Contains(edge_key(rCur, rNext)))
                        return false;
                    if (rimStamp[rCur] == curRimStamp)
                        return false;
                    rimStamp[rCur] = curRimStamp;
                    fanTris.Add(curTri);
                    rimVerts.Add(rCur);

                    // Next CCW triangle around v shares twin spoke (v -> rNext) opposite curTri's (rNext -> v).
                    if (!dirEdgeTri.TryGetValue(dir_edge_key(v, rNext), out int nextTri))
                        return false;
                    curTri = nextTri;
                }
                if (curTri != startTri || fanTris.Count != deg)
                    return false;

                // Count patch transitions around the cyclic fan.
                int trans0 = -1, trans1 = -1, transCount = 0;
                int prevP = triPatch[fanTris[deg - 1]];
                for (int j = 0; j < deg; ++j) {
                    int curP = triPatch[fanTris[j]];
                    if (curP != prevP) {
                        if (transCount == 0) trans0 = j;
                        else if (transCount == 1) trans1 = j;
                        transCount++;
                        if (transCount > 2)
                            return false;
                    }
                    prevP = curP;
                }

                if (transCount == 0) {
                    // Interior vertex of a single flat patch.
                    if (deg == 3) {
                        // Guard against collapsing a 4-triangle sliver shell into opposite-winding duplicate faces.
                        int r0 = rimVerts[0], r1 = rimVerts[1], r2 = rimVerts[2];
                        if (dirEdgeTri.TryGetValue(dir_edge_key(r1, r0), out int tOut)
                            && aliveTri[tOut]
                            && third_vert(tris[tOut], r1, r0) == r2)
                            return false;
                    }
                    int pid = triPatch[fanTris[0]];
                    newTris0.Clear();
                    if (!try_ear_clip(rimVerts, pid, newTris0))
                        return false;
                    commit_removal(v, fanTris, newTris0, pid, null, -1);
                    return true;
                }

                if (transCount == 2) {
                    // Vertex on a straight crease between two flat patches p0 and p1.
                    int p0 = triPatch[fanTris[trans0]];
                    int p1 = triPatch[fanTris[trans1]];
                    int rA = rimVerts[trans0];
                    int rB = rimVerts[trans1];

                    // Verify v lies strictly on segment (rA, rB) within lineTol.
                    Vector3d pA = verts[rA], pB = verts[rB], pV = verts[v];
                    Vector3d ab = pB - pA;
                    double abLen = ab.Length;
                    if (!(abLen > 4.0 * lineTol))
                        return false;
                    Vector3d dir = ab / abLen;
                    double proj = (pV - pA).Dot(dir);
                    if (!(proj > 0.0 && proj < abLen))
                        return false;
                    Vector3d perp = (pV - pA) - proj * dir;
                    if (!(perp.Length <= lineTol))
                        return false;

                    var arc0 = extract_arc(rimVerts, trans0, trans1);
                    var arc1 = extract_arc(rimVerts, trans1, trans0);
                    if (arc0.Count < 2 || arc1.Count < 2 || (arc0.Count < 3 && arc1.Count < 3))
                        return false;

                    // Validate chord edge (rA, rB) availability and no opposite-winding duplicate collapse.
                    bool chordExists = edge_exists(rA, rB);
                    int outsideOppForSliver0 = -1;
                    int outsideOppForSliver1 = -1;
                    if (arc0.Count >= 3 && arc1.Count >= 3) {
                        if (chordExists)
                            return false;
                    } else if (arc0.Count == 2) {
                        // Arc 0 is the single sliver triangle (v, rA, rB) whose rim edge (rA -> rB) is deleted;
                        // Arc 1's closing half-edge (rA -> rB) will pair with outside twin (rB -> rA).
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(rB, rA), out int tOut) || !aliveTri[tOut])
                            return false;
                        outsideOppForSliver0 = third_vert(tris[tOut], rB, rA);
                        if (outsideOppForSliver0 < 0)
                            return false;
                    } else {
                        // Arc 1 is the single sliver triangle (v, rB, rA) whose rim edge (rB -> rA) is deleted;
                        // Arc 0's closing half-edge (rB -> rA) will pair with outside twin (rA -> rB).
                        if (!dirEdgeTri.TryGetValue(dir_edge_key(rA, rB), out int tOut) || !aliveTri[tOut])
                            return false;
                        outsideOppForSliver1 = third_vert(tris[tOut], rA, rB);
                        if (outsideOppForSliver1 < 0)
                            return false;
                    }

                    newTris0.Clear();
                    newTris1.Clear();
                    if (arc0.Count >= 3) {
                        if (!try_ear_clip(arc0, p0, newTris0))
                            return false;
                        if (outsideOppForSliver1 >= 0 && contains_closing_tri_with_third(newTris0, rB, rA, outsideOppForSliver1))
                            return false;
                    }
                    if (arc1.Count >= 3) {
                        if (!try_ear_clip(arc1, p1, newTris1))
                            return false;
                        if (outsideOppForSliver0 >= 0 && contains_closing_tri_with_third(newTris1, rA, rB, outsideOppForSliver0))
                            return false;
                    }

                    commit_removal(v, fanTris, newTris0, p0, newTris1, p1);
                    return true;
                }

                return false;
            }

            static List<int> extract_arc(List<int> rim, int startIdx, int endIdx)
            {
                int n = rim.Count;
                var arc = new List<int>(n);
                int idx = startIdx;
                while (true) {
                    arc.Add(rim[idx]);
                    if (idx == endIdx) break;
                    idx = (idx + 1) % n;
                }
                return arc;
            }

            static bool contains_closing_tri_with_third(List<Index3i> trisList, int u, int v, int forbiddenThird)
            {
                for (int i = 0; i < trisList.Count; ++i) {
                    int w = third_vert(trisList[i], u, v);
                    if (w == forbiddenThird)
                        return true;
                }
                return false;
            }

            static int third_vert(Index3i f, int u, int v)
            {
                if (f.a == u && f.b == v) return f.c;
                if (f.b == u && f.c == v) return f.a;
                if (f.c == u && f.a == v) return f.b;
                return -1;
            }

            static bool tri_opposite_edge(Index3i f, int v, out int rCur, out int rNext)
            {
                if (f.a == v) { rCur = f.b; rNext = f.c; return true; }
                if (f.b == v) { rCur = f.c; rNext = f.a; return true; }
                if (f.c == v) { rCur = f.a; rNext = f.b; return true; }
                rCur = rNext = -1;
                return false;
            }

            Vector2d project_2d(int vid, int axis, bool flip)
            {
                Vector3d p = verts[vid];
                double u, w;
                if (axis == 0) { u = p.y; w = p.z; }
                else if (axis == 1) { u = p.z; w = p.x; }
                else { u = p.x; w = p.y; }
                return flip ? new Vector2d(w, u) : new Vector2d(u, w);
            }

            bool edge_exists(int u, int v)
            {
                return dirEdgeTri.ContainsKey(dir_edge_key(u, v)) || dirEdgeTri.ContainsKey(dir_edge_key(v, u));
            }

            internal static bool IsSimple2DPolygonForTest(List<Vector2d> p2)
            {
                long w = 0;
                return is_simple_2d_polygon_core(p2, ref w, long.MaxValue);
            }

            bool is_simple_2d_polygon(List<Vector2d> p2)
            {
                return is_simple_2d_polygon_core(p2, ref workCount, workBudget);
            }

            static bool is_simple_2d_polygon_core(List<Vector2d> p2, ref long workCount, long workBudget)
            {
                int m = p2.Count;
                for (int i = 0; i < m; ++i) {
                    Vector2d a = p2[i];
                    Vector2d b = p2[(i + 1) % m];
                    if (a.x == b.x && a.y == b.y)
                        return false;
                    // Reject 180-degree hairpins at adjacent collinear edges via exact multiplication-free sign comparison.
                    Vector2d prev = p2[(i + m - 1) % m];
                    if (ExactPredicates.Orient2d(prev, a, b) == 0
                        && ((prev.x > a.x && b.x > a.x) || (prev.x < a.x && b.x < a.x)
                            || (prev.y > a.y && b.y > a.y) || (prev.y < a.y && b.y < a.y)))
                        return false;
                }
                for (int i = 0; i < m; ++i) {
                    Vector2d a = p2[i];
                    Vector2d b = p2[(i + 1) % m];
                    double minAx = a.x < b.x ? a.x : b.x, maxAx = a.x > b.x ? a.x : b.x;
                    double minAy = a.y < b.y ? a.y : b.y, maxAy = a.y > b.y ? a.y : b.y;
                    for (int j = i + 2; j < m; ++j) {
                        if (i == 0 && j == m - 1)
                            continue;
                        if (workCount >= workBudget)
                            return false;
                        workCount++;
                        Vector2d c = p2[j];
                        Vector2d d = p2[(j + 1) % m];
                        if (maxAx < (c.x < d.x ? c.x : d.x) || (c.x > d.x ? c.x : d.x) < minAx
                            || maxAy < (c.y < d.y ? c.y : d.y) || (c.y > d.y ? c.y : d.y) < minAy)
                            continue;
                        int o1 = ExactPredicates.Orient2d(a, b, c);
                        int o2 = ExactPredicates.Orient2d(a, b, d);
                        int o3 = ExactPredicates.Orient2d(c, d, a);
                        int o4 = ExactPredicates.Orient2d(c, d, b);
                        if (o1 != o2 && o3 != o4)
                            return false;
                        if (o1 == 0 && o2 == 0)
                            return false;
                    }
                }
                return true;
            }

            bool try_ear_clip(List<int> poly, int pid, List<Index3i> outTris)
            {
                int m = poly.Count;
                if (m < 3)
                    return false;

                int axis = patchProjAxis[pid];
                bool flip = patchProjFlip[pid];
                Vector3d patchN = patchNormal[pid];

                var ring = new List<int>(m);
                var p2 = new List<Vector2d>(m);
                for (int i = 0; i < m; ++i) {
                    ring.Add(poly[i]);
                    p2.Add(project_2d(poly[i], axis, flip));
                }

                // Polygon must be strictly simple and positively oriented (exact CCW at its lexicographically smallest vertex).
                if (m > 3 && !is_simple_2d_polygon(p2))
                    return false;
                int minIdx = 0;
                Vector2d minP = p2[0];
                for (int i = 1; i < m; ++i) {
                    Vector2d q = p2[i];
                    if (q.x < minP.x || (q.x == minP.x && q.y < minP.y)) {
                        minIdx = i;
                        minP = q;
                    }
                }
                if (ExactPredicates.Orient2d(p2[(minIdx + m - 1) % m], minP, p2[(minIdx + 1) % m]) <= 0)
                    return false;

                var addedDiags = new HashSet<long>(PairKeys.Comparer);
                int cursor = 0;

                // Clip the first valid ear from a rolling cursor (O(n^2) on convex caps, O(n^3) worst-case,
                // metered by workBudget; subsequent Lawson flips optimize interior edges to exact Delaunay).
                while (ring.Count > 3) {
                    int n = ring.Count;
                    int chosenIdx = -1;

                    for (int offset = 0; offset < n; ++offset) {
                        if (!consume_work())
                            return false;

                        int i = (cursor + offset) % n;
                        int prevIdx = (i + n - 1) % n;
                        int nextIdx = (i + 1) % n;
                        int vPrev = ring[prevIdx], vCurr = ring[i], vNext = ring[nextIdx];
                        if (vPrev == vNext)
                            continue;

                        Vector2d a2 = p2[prevIdx], b2 = p2[i], c2 = p2[nextIdx];
                        if (ExactPredicates.Orient2d(a2, b2, c2) <= 0)
                            continue;

                        long diagKey = edge_key(vPrev, vNext);
                        if (edge_exists(vPrev, vNext) || addedDiags.Contains(diagKey))
                            continue;

                        Vector3d a3 = verts[vPrev], b3 = verts[vCurr], c3 = verts[vNext];
                        if (!(((b3 - a3).Cross(c3 - a3)).Dot(patchN) > minTriArea2))
                            continue;

                        bool blocked = false;
                        for (int j = 0; j < n; ++j) {
                            if (j == prevIdx || j == i || j == nextIdx)
                                continue;
                            if (!consume_work())
                                return false;
                            Vector2d q2 = p2[j];
                            if (ExactPredicates.Orient2d(a2, b2, q2) >= 0
                                && ExactPredicates.Orient2d(b2, c2, q2) >= 0
                                && ExactPredicates.Orient2d(c2, a2, q2) >= 0) {
                                blocked = true;
                                break;
                            }
                        }
                        if (blocked)
                            continue;

                        chosenIdx = i;
                        break;
                    }

                    if (chosenIdx < 0)
                        return false;

                    int bp = (chosenIdx + n - 1) % n;
                    int bn = (chosenIdx + 1) % n;
                    outTris.Add(new Index3i(ring[bp], ring[chosenIdx], ring[bn]));
                    addedDiags.Add(edge_key(ring[bp], ring[bn]));
                    ring.RemoveAt(chosenIdx);
                    p2.RemoveAt(chosenIdx);
                    cursor = chosenIdx % ring.Count;
                }

                // Final triangle.
                if (ExactPredicates.Orient2d(p2[0], p2[1], p2[2]) <= 0)
                    return false;
                Vector3d f0 = verts[ring[0]], f1 = verts[ring[1]], f2 = verts[ring[2]];
                if (!(((f1 - f0).Cross(f2 - f0)).Dot(patchN) > minTriArea2))
                    return false;
                outTris.Add(new Index3i(ring[0], ring[1], ring[2]));
                return true;
            }

            void commit_removal(int v, List<int> fanTris, List<Index3i> newTris0, int p0, List<Index3i> newTris1, int p1)
            {
                for (int i = 0; i < fanTris.Count; ++i)
                    remove_tri(fanTris[i]);
                vertTris[v].Clear();

                if (newTris0 != null) {
                    for (int i = 0; i < newTris0.Count; ++i)
                        add_tri(newTris0[i], p0);
                }
                if (newTris1 != null) {
                    for (int i = 0; i < newTris1.Count; ++i)
                        add_tri(newTris1[i], p1);
                }
            }

            void remove_tri(int t)
            {
                Index3i f = tris[t];
                aliveTri[t] = false;
                dirEdgeTri.Remove(dir_edge_key(f.a, f.b));
                dirEdgeTri.Remove(dir_edge_key(f.b, f.c));
                dirEdgeTri.Remove(dir_edge_key(f.c, f.a));
                swap_remove(vertTris[f.a], t);
                swap_remove(vertTris[f.b], t);
                swap_remove(vertTris[f.c], t);
            }

            static void swap_remove(List<int> list, int value)
            {
                int last = list.Count - 1;
                for (int i = 0; i <= last; ++i) {
                    if (list[i] == value) {
                        if (i != last) list[i] = list[last];
                        list.RemoveAt(last);
                        return;
                    }
                }
            }

            void add_tri(Index3i f, int pid)
            {
                int t = tris.Count;
                tris.Add(f);
                aliveTri.Add(true);
                triPatch.Add(pid);
                dirEdgeTri[dir_edge_key(f.a, f.b)] = t;
                dirEdgeTri[dir_edge_key(f.b, f.c)] = t;
                dirEdgeTri[dir_edge_key(f.c, f.a)] = t;
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
            }

            void remove_tri_edges_only(int t)
            {
                Index3i f = tris[t];
                aliveTri[t] = false;
                dirEdgeTri.Remove(dir_edge_key(f.a, f.b));
                dirEdgeTri.Remove(dir_edge_key(f.b, f.c));
                dirEdgeTri.Remove(dir_edge_key(f.c, f.a));
            }

            void add_tri_edges_only(Index3i f, int pid)
            {
                int t = tris.Count;
                tris.Add(f);
                aliveTri.Add(true);
                triPatch.Add(pid);
                dirEdgeTri[dir_edge_key(f.a, f.b)] = t;
                dirEdgeTri[dir_edge_key(f.b, f.c)] = t;
                dirEdgeTri[dir_edge_key(f.c, f.a)] = t;
            }

            void lawson_flip_new_edges(int firstNewTri)
            {
                var flipQueue = new Queue<(int a, int b)>();
                var queued = new HashSet<long>(PairKeys.Comparer);
                for (int t = firstNewTri; t < tris.Count; ++t) {
                    if (!aliveTri[t]) continue;
                    Index3i f = tris[t];
                    enqueue_flip_edge(f.a, f.b, flipQueue, queued);
                    enqueue_flip_edge(f.b, f.c, flipQueue, queued);
                    enqueue_flip_edge(f.c, f.a, flipQueue, queued);
                }

                int iter = 0;
                while (flipQueue.Count > 0) {
                    if ((++iter & 255) == 0 && cancellation.IsCancellationRequested)
                        return;
                    if (!consume_work())
                        return;
                    var (a, b) = flipQueue.Dequeue();
                    queued.Remove(edge_key(a, b));

                    if (!dirEdgeTri.TryGetValue(dir_edge_key(a, b), out int t0) || !aliveTri[t0])
                        continue;
                    if (!dirEdgeTri.TryGetValue(dir_edge_key(b, a), out int t1) || !aliveTri[t1])
                        continue;
                    int pid = triPatch[t0];
                    if (pid < 0 || triPatch[t1] != pid)
                        continue;

                    int c = third_vert(tris[t0], a, b);
                    int d = third_vert(tris[t1], b, a);
                    if (c < 0 || d < 0 || c == d || edge_exists(c, d))
                        continue;

                    int axis = patchProjAxis[pid];
                    bool flip = patchProjFlip[pid];
                    Vector2d pA = project_2d(a, axis, flip);
                    Vector2d pB = project_2d(b, axis, flip);
                    Vector2d pC = project_2d(c, axis, flip);
                    Vector2d pD = project_2d(d, axis, flip);

                    // Both input triangles must be strictly CCW in the patch projection (required by InCircle and
                    // to prevent flipping folded slivers into self-intersections), as well as both output triangles.
                    if (ExactPredicates.Orient2d(pA, pB, pC) <= 0 || ExactPredicates.Orient2d(pB, pA, pD) <= 0)
                        continue;
                    if (ExactPredicates.Orient2d(pA, pD, pC) <= 0 || ExactPredicates.Orient2d(pB, pC, pD) <= 0)
                        continue;
                    if (ExactPredicates.InCircle(pA, pB, pC, pD) <= 0)
                        continue;

                    Vector3d patchN = patchNormal[pid];
                    if (!(((verts[d] - verts[a]).Cross(verts[c] - verts[a])).Dot(patchN) > minTriArea2)
                        || !(((verts[c] - verts[b]).Cross(verts[d] - verts[b])).Dot(patchN) > minTriArea2))
                        continue;

                    var nf0 = new Index3i(a, d, c);
                    var nf1 = new Index3i(b, c, d);

                    remove_tri_edges_only(t0);
                    remove_tri_edges_only(t1);
                    add_tri_edges_only(nf0, pid);
                    add_tri_edges_only(nf1, pid);

                    enqueue_flip_edge(a, d, flipQueue, queued);
                    enqueue_flip_edge(d, b, flipQueue, queued);
                    enqueue_flip_edge(b, c, flipQueue, queued);
                    enqueue_flip_edge(c, a, flipQueue, queued);
                }
            }

            void enqueue_flip_edge(int a, int b, Queue<(int a, int b)> flipQueue, HashSet<long> queued)
            {
                if (locked[a] && locked[b])
                    return;
                long uk = edge_key(a, b);
                if (lockedEdges.Contains(uk) || !queued.Add(uk))
                    return;
                flipQueue.Enqueue((a, b));
            }

            DMesh3 build_result_mesh()
            {
                int nv = verts.Length;
                var remap = new int[nv];
                for (int i = 0; i < nv; ++i) remap[i] = -1;

                var dst = DMesh3.WithoutNormals();
                for (int t = 0; t < tris.Count; ++t) {
                    if (!aliveTri[t]) continue;
                    Index3i f = tris[t];
                    int a = map_out_vert(dst, remap, f.a);
                    int b = map_out_vert(dst, remap, f.b);
                    int c = map_out_vert(dst, remap, f.c);
                    if (dst.AppendTriangle(a, b, c) < 0)
                        return null;
                }
                return dst;
            }

            int map_out_vert(DMesh3 dst, int[] remap, int v)
            {
                int id = remap[v];
                if (id >= 0) return id;
                id = dst.AppendVertex(verts[v]);
                remap[v] = id;
                return id;
            }
        }
    }
}
