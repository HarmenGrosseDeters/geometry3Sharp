using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // the linear pair path of find_intersections
    internal partial class ExactMeshArrangement
    {
        bool find_intersections_linear(
            List<AxisAlignedBox3d>[] boxes,
            TriangleBoxTree[] trees,
            List<long> pairs,
            out int selfCount,
            out bool[] extraNeeded,
            out List<Index2i> extraPoints,
            out List<Index2i> extraCrossTouches,
            out List<Index2i> extraPointTouches,
            out int extraIntersecting,
            out LinearCoplanarState state,
            out List<AxisAlignedBox3d> meshBoxes,
            out TriangleBoxTree meshTree)
        {
            reset_stage5_diagnostics();
            selfCount = 0;
            extraNeeded = null;
            extraPoints = null;
            extraCrossTouches = null;
            extraPointTouches = null;
            extraIntersecting = 0;
            state = null;
            meshBoxes = null;
            meshTree = null;

            int nT = Triangles.Count;
            int nM = Meshes.Count;
            if (nT < LinearProxyMinSize)
                return false;

            // Broad-phase per-mesh neighbor detection before Step 2:
            // in a multi-mesh scene, an isolated mesh (meshHasNeighbor[m] == false) with <= SmallIsolatedMeshMaxTris
            // triangles never shares a plane with another mesh and is faster on legacy leaf self-pair checks than
            // running flat-edge scan + NormalizedPlaneKey + Theorem E1 certification (per-mesh, never per-run).
            meshBoxes = new List<AxisAlignedBox3d>(nM);
            for (int m = 0; m < nM; ++m) {
                AxisAlignedBox3d mb = AxisAlignedBox3d.Empty;
                List<AxisAlignedBox3d> bList = boxes[m];
                for (int k = 0; k < bList.Count; ++k)
                    mb.Contain(bList[k]);
                meshBoxes.Add(mb);
            }
            meshTree = new TriangleBoxTree(meshBoxes);
            var near = new List<int>();
            var meshHasNeighbor = new bool[nM];
            for (int m = 0; m < nM; ++m) {
                if (boxes[m].Count == 0)
                    continue;
                near.Clear();
                meshTree.Query(meshBoxes[m], near);
                for (int ni = 0; ni < near.Count; ++ni) {
                    if (near[ni] != m) {
                        meshHasNeighbor[m] = true;
                        break;
                    }
                }
            }

            // the path choice (before Step 2): the triangles of the planes that pass; null with gated == false is the path before the choice
            bool[] selected = null;
            bool gated = LinearProxyCostRatio > 0;
            if (gated) {
                var skipMesh = new bool[nM];
                for (int m = 0; m < nM; ++m)
                    skipMesh[m] = nM > 1 && meshHasNeighbor[m] == false && MeshTriangles[m].Count >= LinearProxyMinSize
                        && MeshTriangles[m].Count <= SmallIsolatedMeshMaxTris;
                bool fallback;
                selected = select_proxy_planes(skipMesh, meshBoxes, out fallback);
                if (fallback) {
                    PathChoiceFallback = true;
                    // (#2230) a fallback from the hub triangles: more than LinearProxyMaxCandidatePlanes planes among them are small groups
                    // of a fan (eg a fan cap whose corners were snapped to a grid), and putting them all up makes every proxy query the whole
                    // star of its hub, quadratic in the degree. The legacy path pairs the star by MeshStarIntersections (self_pairs_hubs).
                    // A fallback from planes two meshes share keeps every plane up: there the proxies are the point. The arrangement is the
                    // same either way; only the diagnostics differ (intersecting_pairs counts differently on the two paths, used_linear_coplanar_pairs).
                    if (PathChoiceFallbackHub && NoHubFallbackToLegacyOnThisThread == false)
                        return false;
                    gated = false;
                } else if (selected == null) {
                    PathChoiceEarlyExit = true;
                    return false;
                }
            }

            // Step 2: coarse coplanar components per mesh over non-culled, non-degenerate triangles.
            // Fast path: when mesh mi has no two distinct DMesh3 vertices welded to the same position, every
            // geometric shared edge is a DMesh3 edge -> parallel chunked GetEdge scan with zero hash allocation.
            // Unwelded/duplicate-vertex meshes fall back to a pre-sized Dictionary.
            int[] compParent = null;
            uint[] posBits = null;
            List<int> touchedPosWords = null;
            var meshSkippedIsolated = new bool[nM];
            for (int mi = 0; mi < nM; ++mi) {
                List<int> mtris = MeshTriangles[mi];
                int mCount = mtris.Count;
                if (mCount < LinearProxyMinSize)
                    continue;
                if (nM > 1 && meshHasNeighbor[mi] == false && mCount <= SmallIsolatedMeshMaxTris) {
                    meshSkippedIsolated[mi] = true;
                    stage5MeshesSkippedIsolated++;
                    continue;
                }
                DMesh3 mesh = Meshes[mi];
                if (posBits == null) {
                    posBits = new uint[(inputCoords.Count + 31) >> 5];
                    touchedPosWords = new List<int>(64);
                } else if (touchedPosWords.Count * 4 >= posBits.Length) {
                    Array.Clear(posBits, 0, posBits.Length);
                    touchedPosWords.Clear();
                } else {
                    for (int tw = 0; tw < touchedPosWords.Count; ++tw)
                        posBits[touchedPosWords[tw]] = 0;
                    touchedPosWords.Clear();
                }
                int[] vp = VertexPoints[mi];
                int maxVid = mesh.MaxVertexID;
                bool hasUnweldedDuplicate = false;
                for (int vid = 0; vid < maxVid; ++vid) {
                    if (mesh.IsVertex(vid) == false)
                        continue;
                    int pid = vp[vid];
                    uint mask = 1u << (pid & 31);
                    int word = pid >> 5;
                    uint curWord = posBits[word];
                    if ((curWord & mask) != 0) {
                        hasUnweldedDuplicate = true;
                        break;
                    }
                    if (curWord == 0)
                        touchedPosWords.Add(word);
                    posBits[word] = curWord | mask;
                }

                if (hasUnweldedDuplicate == false) {
                    int maxTid = mesh.MaxTriangleID;
                    int[] tidToTri = null;
                    int triBase = mtris[0];
                    if (maxTid != mCount) {
                        tidToTri = new int[maxTid];
                        for (int t = 0; t < maxTid; ++t) tidToTri[t] = -1;
                        int activeCount = 0;
                        for (int k = 0; k < mCount; ++k) {
                            int ti = mtris[k];
                            if (triDegenerate[ti] || Culled[ti])
                                continue;
                            activeCount++;
                            tidToTri[triTid[ti]] = ti;
                        }
                        if (activeCount < LinearProxyMinSize)
                            continue;
                    }
                    scan_mesh_flat_edges_manifold(mi, triBase, tidToTri, ref compParent, selected);
                } else {
                    int activeCount = 0;
                    for (int k = 0; k < mCount; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] == false && Culled[ti] == false)
                            activeCount++;
                    }
                    if (activeCount < LinearProxyMinSize)
                        continue;
                    var first = new Dictionary<long, int>(activeCount * 2, EdgeKeyComparer.Instance);
                    for (int k = 0; k < mCount; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] || Culled[ti] || (selected != null && selected[ti] == false))
                            continue;
                        Index3i c = triCorners[ti];
                        for (int e = 0; e < 3; ++e) {
                            int a = c[e], b = c[(e + 1) % 3];
                            long key = EdgeKey(a, b);
                            int other, oj;
                            if (first.TryGetValue(key, out other) == false)
                                first[key] = ti;
                            else if (flat_edge(other, ti, a, b, c[(e + 2) % 3], out oj)) {
                                if (compParent == null) {
                                    compParent = new int[nT];
                                    for (int j = 0; j < nT; ++j) compParent[j] = j;
                                }
                                join(compParent, other, ti);
                            }
                        }
                    }
                }
            }

            if (compParent == null)
                return false;

            var compSize = new int[nT];
            bool anyLarge = false;
            for (int ti = 0; ti < nT; ++ti) {
                // (a triangle of no selected plane: no component, as one of a small component on no plane)
                if (triDegenerate[ti] || Culled[ti] || (selected != null && selected[ti] == false))
                    continue;
                int r = ti;
                while (compParent[r] != r) r = compParent[r];
                compParent[ti] = r;
                if (++compSize[r] >= LinearProxyMinSize)
                    anyLarge = true;
            }
            if (anyLarge == false)
                return false;

            // Step 3: exact plane grouping for every plane carrying at least one component with |R| >= LinearProxyMinSize.
            var planeByKey = new Dictionary<NormalizedPlaneKey, int>();
            var planeRepTri = new List<int>();
            var compPlane = new int[nT];
            for (int ti = 0; ti < nT; ++ti) compPlane[ti] = -1;

            for (int r = 0; r < nT; ++r) {
                if (compSize[r] < LinearProxyMinSize)
                    continue;
                NormalizedPlaneKey key = NormalizedPlaneKey.FromPlane(Triangles[r].P);
                int pid;
                if (planeByKey.TryGetValue(key, out pid) == false) {
                    pid = planeRepTri.Count;
                    planeByKey[key] = pid;
                    planeRepTri.Add(r);
                }
                compPlane[r] = pid;
            }

            int nP = planeRepTri.Count;
            // Assign smaller components (including singletons) to candidate planes so Theorem E1 sees ALL triangles of (m, Pi),
            // while keeping Step-2-skipped isolated meshes on legacy leaf handling (so RegionOf/flatMask stay consistent).
            for (int r = 0; r < nT; ++r) {
                if (compSize[r] == 0 || compPlane[r] >= 0 || meshSkippedIsolated[triMesh[r]])
                    continue;
                if (nP <= 32) {
                    for (int p = 0; p < nP; ++p) {
                        if (coplanar_with_ref(planeRepTri[p], r)) {
                            compPlane[r] = p;
                            break;
                        }
                    }
                } else {
                    int pid;
                    if (planeByKey.TryGetValue(NormalizedPlaneKey.FromPlane(Triangles[r].P), out pid))
                        compPlane[r] = pid;
                }
            }

            var triPlane = new int[nT];
            var planeEntries = new List<PlaneMeshEntry>[nP];
            var planeLowestTri = new int[nP];
            for (int p = 0; p < nP; ++p) planeLowestTri[p] = int.MaxValue;
            var localIdx = new int[nT];
            var meshActiveTris = new int[nM];

            for (int m = 0; m < nM; ++m) {
                List<int> mtris = MeshTriangles[m];
                int activeCnt = 0;
                for (int k = 0; k < mtris.Count; ++k) {
                    int ti = mtris[k];
                    localIdx[ti] = k;
                    if (triDegenerate[ti] || Culled[ti]) {
                        triPlane[ti] = -1;
                        continue;
                    }
                    activeCnt++;
                    int r = compParent[ti];
                    int p = compPlane[r];
                    triPlane[ti] = p;
                    if (p < 0)
                        continue;
                    if (ti < planeLowestTri[p])
                        planeLowestTri[p] = ti;
                    List<PlaneMeshEntry> entries = planeEntries[p];
                    if (entries == null)
                        planeEntries[p] = entries = new List<PlaneMeshEntry>(2);
                    PlaneMeshEntry entry;
                    if (entries.Count > 0 && entries[entries.Count - 1].Mesh == m) {
                        entry = entries[entries.Count - 1];
                    } else {
                        entry = new PlaneMeshEntry { Mesh = m, Tris = new List<int>() };
                        entries.Add(entry);
                    }
                    entry.Tris.Add(ti);
                }
                meshActiveTris[m] = activeCnt;
            }

            // Step 4a: Theorem E1 certification for populated (m, p) on candidate planes (CoplanarRegionIndex is built lazily in Step 4b).
            // Exact-plane B1 / large non-fan skip: after exact NormalizedPlaneKey grouping across all meshes:
            //   1) A single-mesh plane (entries.Count == 1) can never become an active coplanar plane; skip E1 + proxying
            //      when (a) it is a small outer face (<= SmallFaceCertSkip) of a multi-mesh object whose box does not overlap
            //      any other mesh, OR (b) it is a large non-fan plane (>= LargeNonFanMinTris with maxVertexDegree * 4 < |tris|),
            //      where legacy BVH pairs are already O(n) (e.g. perforated plates in LongHoleGrid; radial fans stay certified).
            //   2) A 2-mesh plane (entries.Count == 2) where at least one mesh is large (>= LargeNonFanMinTris), neither is a
            //      radial fan, and their overlap box touches only a localized subset (< 25% of one side and kA * kB <= 2 * (|A| + |B|)),
            //      also skips E1 + CoplanarTrapMap because legacy BVH leaf pairs do O(kA * kB) work vs O(|A| + |B|) on the whole plate.
            var isProxied = new bool[nT];
            var triCertified = new bool[nT];
            var proxyOfTri = new int[nT];
            for (int ti = 0; ti < nT; ++ti) proxyOfTri[ti] = -1;
            var meshIsolatedCertified = new bool[nM];
            bool anyCertified = false;
            var proxies = new List<ProxyComponent>();
            var meshProxies = new List<int>[nM];

            var planeRefs = new CoplanarPlaneRef[nP];
            var certJobs = new List<CertEntryJob>();
            int[] degCounts = null;
            List<int> touchedDeg = null;
            bool is_non_fan_entry(List<int> tris)
            {
                if (tris.Count < LargeNonFanMinTris)
                    return true;
                if (degCounts == null) {
                    degCounts = new int[inputCoords.Count];
                    touchedDeg = new List<int>(256);
                }
                int maxDeg = 0;
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i c = triCorners[tris[i]];
                    for (int k = 0; k < 3; ++k) {
                        int v = c[k];
                        int d = degCounts[v];
                        if (d == 0)
                            touchedDeg.Add(v);
                        d++;
                        degCounts[v] = d;
                        if (d > maxDeg) maxDeg = d;
                    }
                }
                for (int i = 0; i < touchedDeg.Count; ++i)
                    degCounts[touchedDeg[i]] = 0;
                touchedDeg.Clear();
                return (long)maxDeg * 4 < tris.Count;
            }

            List<int> overlapHits = null;
            for (int p = 0; p < nP; ++p) {
                List<PlaneMeshEntry> entries = planeEntries[p];
                if (entries == null)
                    continue;
                bool singleOnPlane = entries.Count == 1;
                if (singleOnPlane) {
                    PlaneMeshEntry e0 = entries[0];
                    List<int> tris = e0.Tris;
                    bool skipSingle = false;
                    if (gated) {
                        // (the path choice has decided this plane: the skip rules of #2282 are replaced by it)
                    } else if (tris.Count >= LargeNonFanMinTris) {
                        skipSingle = is_non_fan_entry(tris);
                    } else if (meshHasNeighbor[e0.Mesh] && tris.Count <= SmallFaceCertSkip) {
                        AxisAlignedBox3d fbox = AxisAlignedBox3d.Empty;
                        List<AxisAlignedBox3d> bList = boxes[e0.Mesh];
                        for (int i = 0; i < tris.Count; ++i)
                            fbox.Contain(bList[localIdx[tris[i]]]);
                        near.Clear();
                        meshTree.Query(fbox, near);
                        bool hitsOtherMesh = false;
                        for (int ni = 0; ni < near.Count; ++ni) {
                            if (near[ni] != e0.Mesh) {
                                hitsOtherMesh = true;
                                break;
                            }
                        }
                        if (hitsOtherMesh == false)
                            skipSingle = true;
                    }
                    if (skipSingle) {
                        stage5SingleMeshPlanesSkipped++;
                        for (int i = 0; i < tris.Count; ++i)
                            triPlane[tris[i]] = -1;
                        continue;
                    }
                } else if (entries.Count == 2 && gated == false) {
                    PlaneMeshEntry eA = entries[0], eB = entries[1];
                    int maxN = eA.Tris.Count > eB.Tris.Count ? eA.Tris.Count : eB.Tris.Count;
                    if (maxN >= LargeNonFanMinTris && is_non_fan_entry(eA.Tris) && is_non_fan_entry(eB.Tris)) {
                        AxisAlignedBox3d boxA = AxisAlignedBox3d.Empty, boxB = AxisAlignedBox3d.Empty;
                        List<AxisAlignedBox3d> bA = boxes[eA.Mesh], bB = boxes[eB.Mesh];
                        for (int i = 0; i < eA.Tris.Count; ++i) boxA.Contain(bA[localIdx[eA.Tris[i]]]);
                        for (int i = 0; i < eB.Tris.Count; ++i) boxB.Contain(bB[localIdx[eB.Tris[i]]]);
                        AxisAlignedBox3d interBox = intersect_box(in boxA, in boxB);
                        long kA = 0, kB = 0;
                        if (box_nonempty(in interBox)) {
                            if (overlapHits == null) overlapHits = new List<int>(64);
                            overlapHits.Clear();
                            trees[eA.Mesh].Query(interBox, overlapHits);
                            List<int> mTrisA = MeshTriangles[eA.Mesh];
                            for (int i = 0; i < overlapHits.Count; ++i)
                                if (triPlane[mTrisA[overlapHits[i]]] == p) kA++;
                            overlapHits.Clear();
                            trees[eB.Mesh].Query(interBox, overlapHits);
                            List<int> mTrisB = MeshTriangles[eB.Mesh];
                            for (int i = 0; i < overlapHits.Count; ++i)
                                if (triPlane[mTrisB[overlapHits[i]]] == p) kB++;
                        }
                        bool localized = kA * 4 < eA.Tris.Count || kB * 4 < eB.Tris.Count;
                        long estPairs = kA * kB;
                        if (localized && estPairs <= 2L * ((long)eA.Tris.Count + eB.Tris.Count)) {
                            stage5LocalizedPlanesSkipped++;
                            for (int i = 0; i < eA.Tris.Count; ++i) triPlane[eA.Tris[i]] = -1;
                            for (int i = 0; i < eB.Tris.Count; ++i) triPlane[eB.Tris[i]] = -1;
                            continue;
                        }
                    }
                }
                planeRefs[p] = CoplanarPlaneRef.FromTriangle(this, planeLowestTri[p]);
                for (int ei = 0; ei < entries.Count; ++ei)
                    certJobs.Add(new CertEntryJob(p, entries[ei], singleOnPlane));
            }
            if (certJobs.Count == 0)
                return false;

            stage5EntriesCertified = certJobs.Count;
            var certResults = new CertEntryResult[certJobs.Count];
            certify_plane_entries_parallel(certJobs, certResults, planeRefs, boxes, localIdx, meshHasNeighbor, meshActiveTris, compParent, compSize, isProxied);

            for (int j = 0; j < certJobs.Count; ++j) {
                CertEntryResult res = certResults[j];
                if (res.Embedded == false)
                    continue;
                CertEntryJob job = certJobs[j];
                PlaneMeshEntry entry = job.Entry;
                int p = job.Plane;
                int m = entry.Mesh;
                List<int> tris = entry.Tris;
                entry.Embedded = true;
                anyCertified = true;
                for (int i = 0; i < tris.Count; ++i)
                    triCertified[tris[i]] = true;
                if (res.Isolated) {
                    meshIsolatedCertified[m] = true;
                    continue;
                }
                entry.Embedding = res.Embedding;

                // Create one ProxyComponent per large component (|R| >= LinearProxyMinSize) in ascending root order.
                var proxyByRoot = new Dictionary<int, int>();
                for (int i = 0; i < tris.Count; ++i) {
                    int ti = tris[i];
                    if (isProxied[ti] == false)
                        continue;
                    int r = compParent[ti];
                    int pid;
                    if (proxyByRoot.TryGetValue(r, out pid) == false) {
                        pid = proxies.Count;
                        proxyByRoot[r] = pid;
                        proxies.Add(new ProxyComponent {
                            Mesh = m, PlaneIdx = p, Root = r,
                            PlaneMeshTriCount = tris.Count,
                            Triangles = new List<int>(compSize[r]),
                            Box = AxisAlignedBox3d.Empty
                        });
                        if (meshProxies[m] == null)
                            meshProxies[m] = new List<int>(4);
                        meshProxies[m].Add(pid);
                    }
                    ProxyComponent pc = proxies[pid];
                    pc.Triangles.Add(ti);
                    pc.Box.Contain(boxes[m][localIdx[ti]]);
                    proxyOfTri[ti] = pid;
                }
            }

            if (proxies.Count == 0 && anyCertified == false)
                return false;

            // Step 5: Region-Proxy 3D BVH per mesh (reuses Trees[m] when mesh m has no proxies; skips isolated certified sheets).
            var proxyTrees = new TriangleBoxTree[nM];
            var proxyBoxes = new List<AxisAlignedBox3d>[nM];
            var proxyLeafId = new int[nM][]; // >= 0: triangle index ti; < 0: ~proxyId

            for (int m = 0; m < nM; ++m) {
                if (meshIsolatedCertified[m])
                    continue;
                List<int> mp = meshProxies[m];
                if (mp == null || mp.Count == 0) {
                    proxyTrees[m] = trees[m];
                    proxyBoxes[m] = boxes[m];
                    proxyLeafId[m] = null;
                } else {
                    List<int> mtris = MeshTriangles[m];
                    var pboxes = new List<AxisAlignedBox3d>(mtris.Count);
                    var pids = new List<int>(mtris.Count);
                    for (int k = 0; k < mtris.Count; ++k) {
                        int ti = mtris[k];
                        if (triDegenerate[ti] || Culled[ti] || isProxied[ti])
                            continue;
                        pboxes.Add(boxes[m][k]);
                        pids.Add(ti);
                    }
                    for (int i = 0; i < mp.Count; ++i) {
                        int pid = mp[i];
                        pboxes.Add(proxies[pid].Box);
                        pids.Add(~pid);
                    }
                    proxyBoxes[m] = pboxes;
                    proxyLeafId[m] = pids.ToArray();
                    proxyTrees[m] = new TriangleBoxTree(pboxes);
                }
            }

            // Step 6: Proxy pair search (Commit 3: mark active coplanar planes & skip O(n^2) coplanar proxy pairs;
            // deduplicate non-coplanar walks and record non-coplanar cuts on every candidate plane).
            var neededExtra = new bool[nT];
            var planeActive = new bool[nP];
            var activePlaneCuts = new List<int>[nP];
            var activePlaneCutSets = new HashSet<int>[nP];
            var walkTriPlane = new List<TriPlaneKey>();
            var walkTriPlaneSet = new HashSet<TriPlaneKey>();
            var walkPlanePlane = new List<PlanePlaneTask>();
            var walkPlanePlaneMap = new Dictionary<PlanePlaneKey, int>();
            var tmpHits = new List<int>();
            int putOffFrom = PutOffFromOnThisThread != 0 ? PutOffFromOnThisThread : PutOffFrom;
            int self = 0;

            void record_cut(int pIdx, int wi)
            {
                if (pIdx < 0)
                    return;
                HashSet<int> set = activePlaneCutSets[pIdx];
                if (set == null) {
                    activePlaneCutSets[pIdx] = set = new HashSet<int>();
                    activePlaneCuts[pIdx] = new List<int>();
                }
                if (set.Add(wi))
                    activePlaneCuts[pIdx].Add(wi);
            }

            int leaf_of(int m, int idx)
            {
                int[] ids = proxyLeafId[m];
                return ids == null ? MeshTriangles[m][idx] : ids[idx];
            }

            // a pair of leaves of one mesh that the filter of handle_pair keeps (not degenerate or culled, not E1, not touch_only)
            void commit_self_leaf(int idA, int idB)
            {
                int pa = triPlane[idA], pb = triPlane[idB];
                int lo = idA < idB ? idA : idB, hi = idA < idB ? idB : idA;
                pairs.Add(((long)lo << 32) | (uint)hi);
                self++;
                if (pa != pb) {
                    if (pa >= 0) record_cut(pa, idB);
                    if (pb >= 0) record_cut(pb, idA);
                }
            }

            void handle_pair(int ma, int idA, int mb, int idB)
            {
                bool sameMesh = ma == mb;
                if (idA >= 0 && idB >= 0) {
                    // Leaf vs Leaf
                    if (triDegenerate[idA] || Culled[idA] || triDegenerate[idB] || Culled[idB])
                        return;
                    int pa = triPlane[idA], pb = triPlane[idB];
                    if (sameMesh) {
                        if (pa >= 0 && pa == pb && triCertified[idA])
                            return; // Theorem E1 certified: touch_only == true
                        if (touch_only(Triangles[idA], Triangles[idB]))
                            return;
                        commit_self_leaf(idA, idB);
                    } else {
                        if (drop_corner_contact(idA, idB)) {
                            cornerContactPairs++;
                            return;
                        }
                        if (separated(Triangles[idA], Triangles[idB]))
                            return;
                        pairs.Add(((long)idA << 32) | (uint)idB);
                        if (pa != pb) {
                            if (pa >= 0) record_cut(pa, idB);
                            if (pb >= 0) record_cut(pb, idA);
                        }
                    }
                    return;
                }

                if (idA < 0 && idB < 0) {
                    // Proxy vs Proxy
                    int pA = ~idA, pB = ~idB;
                    ProxyComponent cA = proxies[pA], cB = proxies[pB];
                    if (cA.PlaneIdx == cB.PlaneIdx) {
                        if (sameMesh)
                            return; // same certified (m, Pi): Theorem E1 certified touch_only == true
                        // Commit 3: mark plane active and skip O(n^2) cross-mesh coplanar pairs (Passes 2A-2C + coplanar_stack).
                        planeActive[cA.PlaneIdx] = true;
                        return;
                    }
                    // Non-coplanar Proxy vs Proxy: expand small plane-mesh pairs directly via leaf handle_pair
                    // (keyed on PlaneMeshTriCount so all components on a (mesh, plane) pair agree and never mix
                    // expansion with a PlanePlaneTask walk for the same PlanePlaneKey); otherwise deduplicate walk.
                    AxisAlignedBox3d inter = intersect_box(in cA.Box, in cB.Box);
                    if (box_nonempty(in inter) == false)
                        return;
                    if ((long)cA.PlaneMeshTriCount * cB.PlaneMeshTriCount <= SmallProxyPairExpand) {
                        smallProxyPairsExpanded++;
                        List<int> ta = cA.Triangles, tb = cB.Triangles;
                        for (int i = 0; i < ta.Count; ++i) {
                            int ti = ta[i];
                            AxisAlignedBox3d bt = boxes[ma][localIdx[ti]];
                            if (boxes_overlap_3d(in bt, in inter) == false)
                                continue;
                            for (int j = 0; j < tb.Count; ++j) {
                                int tj = tb[j];
                                AxisAlignedBox3d bu = boxes[mb][localIdx[tj]];
                                if (boxes_overlap_3d(in bt, in bu))
                                    handle_pair(ma, ti, mb, tj);
                            }
                        }
                        return;
                    }
                    int rma = ma, rpa = cA.PlaneIdx, rmb = mb, rpb = cB.PlaneIdx;
                    if (sameMesh && rpa > rpb) {
                        int tmp = rpa; rpa = rpb; rpb = tmp;
                    }
                    var ppKey = new PlanePlaneKey(rma, rpa, rmb, rpb);
                    int idx;
                    if (walkPlanePlaneMap.TryGetValue(ppKey, out idx) == false) {
                        walkPlanePlaneMap[ppKey] = walkPlanePlane.Count;
                        walkPlanePlane.Add(new PlanePlaneTask { Key = ppKey, QueryBox = inter });
                    } else {
                        PlanePlaneTask task = walkPlanePlane[idx];
                        task.QueryBox.Contain(inter);
                        walkPlanePlane[idx] = task;
                    }
                    return;
                }

                // Proxy vs Leaf: normalize so proxy is (mp, pid) and leaf is (mw, wi).
                int mp, pid, mw, wi;
                if (idA < 0) {
                    mp = ma; pid = ~idA; mw = mb; wi = idB;
                } else {
                    mp = mb; pid = ~idB; mw = ma; wi = idA;
                }
                if (triDegenerate[wi] || Culled[wi])
                    return;
                ProxyComponent pc = proxies[pid];
                if (triPlane[wi] == pc.PlaneIdx) {
                    if (sameMesh)
                        return; // same certified (m, Pi): Theorem E1 certified touch_only == true
                    // Commit 3: mark plane active, skip O(n) coplanar pairs, and preserve exact needed[wi] for S_nonemb(Pi).
                    planeActive[pc.PlaneIdx] = true;
                    if (triCertified[wi] == false && neededExtra[wi] == false) {
                        AxisAlignedBox3d boxW = boxes[mw][localIdx[wi]];
                        if (any_in_proxy_needed(mp, pid, wi, in boxW, false, trees[mp], proxyOfTri, tmpHits))
                            neededExtra[wi] = true;
                    }
                    return;
                }

                // Non-coplanar Proxy vs Leaf: N-B5 exact needed[wi] for non-certified wi, then deduplicate walk per (wi, mp, pc.PlaneIdx).
                if (triCertified[wi] == false && neededExtra[wi] == false) {
                    AxisAlignedBox3d boxW = boxes[mw][localIdx[wi]];
                    // (#2492, same mesh: a triangle T of the proxy lies in its plane, so where touch_only(T, W) is false, T meets W
                    // in a point of W in the plane; if W does not cross the plane, that point lies in the hull of W's corners in
                    // the plane, and T's box overlaps their box. The query by that box finds every such T, and by W's box (all
                    // of a cone's base around its axis, for every side triangle: quadratic in the degree of the base's hub) also
                    // others, which touch_only rejects: the same answer)
                    int contact = 2;
                    AxisAlignedBox3d boxC = boxW;
                    if (sameMesh && NoProxyContactBoxOnThisThread == false) {
                        Triangle3d hull;
                        contact = plane_contact_box(Triangles[wi], Triangles[pc.Triangles[0]], out boxC, out hull);
                        if (contact == 2)
                            boxC = boxW;
                    }
                    // (#4050: a proxy whose queries find many more boxes than it has triangles puts the others off)
                    if (contact != 0 && sameMesh && pc.NeededHits > (long)putOffFrom * pc.Triangles.Count) {
                        (pc.PutOff ?? (pc.PutOff = new List<int>())).Add(wi);
                        ProxyLeavesPutOff++;
                    } else if (contact != 0) {
                        if (any_in_proxy_needed(mp, pid, wi, in boxC, sameMesh, trees[mp], proxyOfTri, tmpHits))
                            neededExtra[wi] = true;
                        if (sameMesh)
                            pc.NeededHits += tmpHits.Count;
                    }
                }
                var tpKey = new TriPlaneKey(wi, mp, pc.PlaneIdx);
                if (walkTriPlaneSet.Add(tpKey))
                    walkTriPlane.Add(tpKey);
            }

            // (#2492) the same-mesh self-join of mesh m when its leaves have a hub (a point of degree >= DefaultHubDegree among
            // them): the pairs of two leaves from the hub-star join of the legacy path (self_pairs_hubs, #2230), which pairs
            // the triangles of a star by MeshStarIntersections instead of by their boxes (all boxes of a star contain the hub,
            // so the box join is quadratic in its degree), then handle_pair's filter for leaves (E1; self_pairs_hubs applies
            // the rest: not degenerate, not touch_only; culled leaves are left out here); and the pairs with a proxy from a
            // query of each proxy's box in the proxy tree. Both cover the box pairs of the tree's self-join exactly once (closed
            // boxes, as SelfPairs), so the pairs and the cuts are those of the self-join, in another order (the cuts are
            // sorted where they are used). False (nothing done) where the hub join is off or no leaf point is a hub.
            bool proxy_self_pairs_hubs(int m)
            {
                if (DisableHubJoinOnThisThread)
                    return false;
                int hubDegree = HubDegreeOverrideOnThisThread > 0 ? Math.Max(2, HubDegreeOverrideOnThisThread) : DefaultHubDegree;
                int[] ids = proxyLeafId[m];
                List<AxisAlignedBox3d> pboxes = proxyBoxes[m];
                int count = pboxes.Count;
                var leaves = new List<int>();
                var leafBoxes = new List<AxisAlignedBox3d>();
                for (int k = 0; k < count; ++k) {
                    int id = ids == null ? MeshTriangles[m][k] : ids[k];
                    if (id < 0 || triDegenerate[id] || Culled[id])
                        continue;
                    leaves.Add(id);
                    leafBoxes.Add(pboxes[k]);
                }
                if (leaves.Count < hubDegree)
                    return false;
                int[] hubPoints, hubIndex;
                int minPt;
                if (find_hubs_in_mesh(leaves, null, leaves.Count, hubDegree, out hubPoints, out hubIndex, out minPt) == false)
                    return false;
                var leafPairs = new List<long>();
                self_pairs_hubs(leaves, null, leafBoxes, hubPoints, hubIndex, minPt, leafPairs);
                ProxySelfJoinHubMeshes++;
                foreach (long e in leafPairs) {
                    int idA = (int)(e >> 32), idB = (int)(e & 0xFFFFFFFF);
                    int pa = triPlane[idA], pb = triPlane[idB];
                    if (pa >= 0 && pa == pb && triCertified[idA])
                        continue; // Theorem E1 certified: touch_only == true
                    commit_self_leaf(idA, idB);
                }
                if (ids != null) {
                    var hits = new List<int>();
                    for (int k = 0; k < count; ++k) {
                        if (ids[k] >= 0)
                            continue;
                        hits.Clear();
                        proxyTrees[m].Query(pboxes[k], hits);   // (in an order that depends only on the tree)
                        foreach (int j in hits) {
                            // (each pair once: a proxy pairs with every leaf, and with the proxies after it)
                            if (j == k || (ids[j] < 0 && j < k))
                                continue;
                            int lo = j < k ? j : k, hi = j < k ? k : j;
                            handle_pair(m, ids[lo], m, ids[hi]);
                        }
                    }
                }
                return true;
            }

            // Same-mesh proxy pairs
            var selfBoxPairs = new List<Index2i>();
            var queryHits = new List<int>();
            for (int m = 0; m < nM; ++m) {
                if (proxyBoxes[m] == null)
                    continue;
                int count = proxyBoxes[m].Count;
                if (count < 2)
                    continue;
                if (skip_self_pairs(m)) {
                    SkippedSelfJoins++;
                    continue;
                }
                if (SelfJoin && proxy_self_pairs_hubs(m))
                    continue;
                if (SelfJoin && ParallelProxySelfJoin) {
                    // the tasks in parallel: each keeps, in its box-pair order, the pairs of leaves that handle_pair's filter keeps
                    // and the pairs with a proxy (whose handling writes shared state); then, serially in task order, the kept
                    // pairs are committed and the others handled, so every side effect comes in the order of the serial loop (#2313)
                    List<long>[] found = proxy_self_pairs_parallel(proxyTrees[m], proxyLeafId[m], MeshTriangles[m], triPlane, triCertified);
                    foreach (List<long> list in found) {
                        if (list == null)
                            continue;
                        foreach (long e in list) {
                            int idA = (int)(e >> 32), idB = (int)(e & 0xFFFFFFFF);
                            if (idA >= 0 && idB >= 0)
                                commit_self_leaf(idA, idB);
                            else
                                handle_pair(m, idA, m, idB);
                        }
                    }
                } else if (SelfJoin) {
                    List<Index2i> tasks = proxyTrees[m].SelfPairTasks(SelfJoinTasks);
                    for (int t = 0; t < tasks.Count; ++t) {
                        selfBoxPairs.Clear();
                        proxyTrees[m].SelfPairs(tasks[t], selfBoxPairs);
                        for (int i = 0; i < selfBoxPairs.Count; ++i) {
                            Index2i bp = selfBoxPairs[i];
                            int la = bp.a < bp.b ? bp.a : bp.b;
                            int lb = bp.a < bp.b ? bp.b : bp.a;
                            handle_pair(m, leaf_of(m, la), m, leaf_of(m, lb));
                        }
                    }
                } else {
                    for (int ka = 0; ka < count; ++ka) {
                        queryHits.Clear();
                        proxyTrees[m].Query(proxyBoxes[m][ka], queryHits);
                        for (int i = 0; i < queryHits.Count; ++i) {
                            int kb = queryHits[i];
                            if (kb <= ka)
                                continue;
                            handle_pair(m, leaf_of(m, ka), m, leaf_of(m, kb));
                        }
                    }
                }
            }

            // Cross-mesh proxy pairs (ma < mb)
            for (int ma = 0; ma < nM; ++ma) {
                if (proxyBoxes[ma] == null || proxyBoxes[ma].Count == 0)
                    continue;
                near.Clear();
                meshTree.Query(meshBoxes[ma], near);
                for (int ni = 0; ni < near.Count; ++ni) {
                    int mb = near[ni];
                    if (mb <= ma || proxyBoxes[mb] == null || proxyBoxes[mb].Count == 0)
                        continue;
                    List<AxisAlignedBox3d> boxesA = proxyBoxes[ma];
                    TriangleBoxTree treeB = proxyTrees[mb];
                    for (int ka = 0; ka < boxesA.Count; ++ka) {
                        int idA = leaf_of(ma, ka);
                        queryHits.Clear();
                        treeB.Query(boxesA[ka], queryHits);
                        for (int j = 0; j < queryHits.Count; ++j)
                            handle_pair(ma, idA, mb, leaf_of(mb, queryHits[j]));
                    }
                }
            }

            foreach (ProxyComponent pc in proxies)
                if (pc.PutOff != null)
                    needed_leaves_put_off(pc, neededExtra);

            // Step 4b: lazily build CoplanarRegionIndex only for certified (m, p) entries actually needed by
            // walkTriPlane, walkPlanePlane, or active coplanar planes (planeActive[p] == true).
            for (int i = 0; i < walkTriPlane.Count; ++i) {
                TriPlaneKey k = walkTriPlane[i];
                find_plane_mesh(planeEntries[k.Plane], k.Mesh).NeedsIndex = true;
            }
            for (int i = 0; i < walkPlanePlane.Count; ++i) {
                PlanePlaneKey k = walkPlanePlane[i].Key;
                find_plane_mesh(planeEntries[k.PlaneA], k.MeshA).NeedsIndex = true;
                find_plane_mesh(planeEntries[k.PlaneB], k.MeshB).NeedsIndex = true;
            }
            int activePlaneCount = 0;
            for (int p = 0; p < nP; ++p) {
                if (planeActive[p] == false)
                    continue;
                activePlaneCount++;
                List<PlaneMeshEntry> entries = planeEntries[p];
                for (int ei = 0; ei < entries.Count; ++ei) {
                    if (entries[ei].Embedded)
                        entries[ei].NeedsIndex = true;
                }
            }

            var indexJobs = new List<CertEntryJob>();
            for (int p = 0; p < nP; ++p) {
                List<PlaneMeshEntry> entries = planeEntries[p];
                if (entries == null)
                    continue;
                for (int ei = 0; ei < entries.Count; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    if (entry.NeedsIndex)
                        indexJobs.Add(new CertEntryJob(p, entry, false));
                    else
                        entry.Embedding = default;
                }
            }
            if (indexJobs.Count > 0) {
                if (ReverseLazyIndexBuildOrderForTests)
                    indexJobs.Reverse();
                var indexResults = new CertEntryResult[indexJobs.Count];
                certify_plane_entries_parallel(indexJobs, indexResults, null, null, null, null, null, null, null, isProxied);
                bool anyIndexFailed = false;
                for (int j = 0; j < indexJobs.Count; ++j) {
                    PlaneMeshEntry entry = indexJobs[j].Entry;
                    entry.Embedding = default;
                    if (indexResults[j].Index == null) {
                        anyIndexFailed = true;
                        break;
                    }
                    entry.Index = indexResults[j].Index;
                }
                if (anyIndexFailed) {
                    // Defensive fallback: if any required lazy CoplanarTrapMap exceeds DefaultMaxSeedAttempts (4),
                    // clear partial Stage 5 pairs and fall back deterministically to the legacy pair search.
                    pairs.Clear();
                    cornerContactPairs = 0;
                    selfCount = 0;
                    extraNeeded = null;
                    extraPoints = null;
                    extraCrossTouches = null;
                    extraPointTouches = null;
                    extraIntersecting = 0;
                    state = null;
                    return false;
                }
                stage5IndicesBuilt = indexJobs.Count;
            }

            // Execute deduplicated non-coplanar walks in parallel chunks and merge serially in ascending task order.
            var extraPts = new List<Index2i>();
            List<Index2i> extraCross = null, extraPtTouch = null;
            int extraInter = 0;
            void merge_walk_chunks(WalkChunkResult[] chunks)
            {
                for (int c = 0; c < chunks.Length; ++c) {
                    WalkChunkResult cr = chunks[c];
                    if (cr == null)
                        continue;
                    if (cr.Pairs != null) {
                        for (int j = 0; j < cr.Pairs.Count; ++j)
                            pairs.Add(cr.Pairs[j]);
                    }
                    if (cr.Cuts != null) {
                        for (int j = 0; j < cr.Cuts.Count; ++j)
                            record_cut(cr.Cuts[j].a, cr.Cuts[j].b);
                    }
                    if (cr.ExtraPts != null) {
                        for (int j = 0; j < cr.ExtraPts.Count; ++j)
                            extraPts.Add(cr.ExtraPts[j]);
                    }
                    if (cr.ExtraCrossTouches != null) {
                        var dst = extraCross ?? (extraCross = new List<Index2i>());
                        for (int j = 0; j < cr.ExtraCrossTouches.Count; ++j)
                            dst.Add(cr.ExtraCrossTouches[j]);
                    }
                    if (cr.ExtraPointTouches != null) {
                        var dst = extraPtTouch ?? (extraPtTouch = new List<Index2i>());
                        for (int j = 0; j < cr.ExtraPointTouches.Count; ++j)
                            dst.Add(cr.ExtraPointTouches[j]);
                    }
                    self += cr.Self;
                    extraInter += cr.ExtraInter;
                }
            }
            if (walkTriPlane.Count > 0)
                merge_walk_chunks(run_tri_plane_walks_parallel(walkTriPlane, planeRefs, planeEntries, boxes, localIdx, triPlane, isProxied));
            if (walkPlanePlane.Count > 0)
                merge_walk_chunks(run_plane_plane_walks_parallel(walkPlanePlane, planeRefs, planeEntries, isProxied));

            if (activePlaneCount > 0) {
                var activePlanes = new ActivePlaneState[activePlaneCount];
                int ap = 0;
                for (int p = 0; p < nP; ++p) {
                    if (planeActive[p] == false)
                        continue;
                    activePlanes[ap++] = new ActivePlaneState {
                        LowestTri = planeLowestTri[p],
                        Ref = planeRefs[p],
                        Entries = planeEntries[p].ToArray(),
                        Cuts = activePlaneCuts[p]
                    };
                }
                state = new LinearCoplanarState {
                    CompParent = compParent,
                    TriCertified = triCertified,
                    LocalIdx = localIdx,
                    Boxes = boxes,
                    ActivePlanes = activePlanes
                };
            }

            selfCount = self;
            extraNeeded = neededExtra;
            extraPoints = extraPts.Count > 0 ? extraPts : null;
            extraCrossTouches = extraCross;
            extraPointTouches = extraPtTouch;
            extraIntersecting = extraInter;
            return true;
        }

        // Unify planeRep for every triangle on an active coplanar plane so CanonicalPlane keys match across layers.
        void apply_active_plane_reps(LinearCoplanarState st, int[] rep)
        {
            ActivePlaneState[] planes = st.ActivePlanes;
            for (int ap = 0; ap < planes.Length; ++ap) {
                ActivePlaneState ps = planes[ap];
                int lo = ps.LowestTri;
                PlaneMeshEntry[] entries = ps.Entries;
                for (int ei = 0; ei < entries.Length; ++ei) {
                    List<int> tris = entries[ei].Tris;
                    for (int i = 0; i < tris.Count; ++i)
                        rep[tris[i]] = lo;
                }
            }
        }

        // Populate exact RegionOf, regionClipped = true, and flatMask for every certified (m, p) on an active plane.
        void apply_certified_regions(LinearCoplanarState st)
        {
            ActivePlaneState[] planes = st.ActivePlanes;
            for (int ap = 0; ap < planes.Length; ++ap) {
                PlaneMeshEntry[] entries = planes[ap].Entries;
                for (int ei = 0; ei < entries.Length; ++ei) {
                    PlaneMeshEntry entry = entries[ei];
                    if (entry.Embedded == false)
                        continue;
                    List<int> tris = entry.Tris;
                    CoplanarEmbeddingResult emb = entry.Index.Embedding;
                    var edgeFlatByKey = new Dictionary<long, bool>(emb.Edges.Count * 2, EdgeKeyComparer.Instance);
                    for (int e = 0; e < emb.Edges.Count; ++e) {
                        CoplanarEdge ce = emb.Edges[e];
                        edgeFlatByKey[EdgeKey(ce.P, ce.Q)] = ce.IsFlat;
                    }
                    for (int i = 0; i < tris.Count; ++i) {
                        int ti = tris[i];
                        int r = st.CompParent[ti];
                        RegionOf[ti] = r;
                        regionClipped[r] = true;
                        byte mask = 0;
                        Index3i c = triCorners[ti];
                        for (int k = 0; k < 3; ++k) {
                            if (edgeFlatByKey[EdgeKey(c[k], c[(k + 1) % 3])])
                                mask |= (byte)(1 << k);
                        }
                        flatMask[ti] = mask;
                    }
                }
            }
        }
    }
}
