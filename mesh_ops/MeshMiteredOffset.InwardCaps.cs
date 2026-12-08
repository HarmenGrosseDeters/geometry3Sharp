// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshMiteredOffset
    {
        // ---- Local convex-cap hollow-shell replacement for Inward mode (#1806, Option C) ----
        //
        // On a non-convex solid S with a sharp locally convex protrusion / needle tip K (e.g. a needle cone attached to
        // a flange or sphere), try_convex_inset cannot fire because S as a whole is non-convex. The general Inward path
        // then emits n inward face prisms around the tip whose pairwise overlaps produce O(n^3) arrangement pieces.
        //
        // For any locally convex cap K subset F separated from F \ K by manifold reflex edges and containing an interior
        // high-overlap tip cluster (>= InwardCapMinClusterPatches distinct patches within 2 * dWork of an interior vertex),
        // we find a separating plane a . x = c strictly above the boundary collar dK and all collar prisms/wedges, and
        // replace the upper prisms of K (above c) with ONE closed 2-manifold hollow shell capShell = A_K \ B_K:
        //   A_K = intersection_{p in K} { n_p . x <= base_p + 0.25 * dWork }  cap  { a . x >= c }
        //   B_K = intersection_{p in K} { n_p . x <= base_p - dWork }         cap  { a . x >= c }
        // (or solid A_K when B_K is empty with safety margin, as in try_convex_inset).
        // Lower prisms of K that reach below cPrism = c + InwardCapOverlapFactor * dWork are clipped to a . x <= cPrism;
        // faces of K completely above cPrism are skipped.
        //
        // Every non-needle mesh fails the high-overlap cluster trigger immediately (zero output change, bit-identical).
        // Every geometric check is strictly fail-closed: if any convexity, non-interference, manifoldness, or distance
        // check fails, K falls back to standard per-face prisms.

        /// <summary> Internal A/B switch for local convex-cap hollow-shell replacement in Inward mode (#1806). </summary>
        internal bool InwardCapsEnabled = true;

        /// <summary> Minimum distinct patches within 2 * dWork of an interior vertex of a convex cap to trigger Option C. </summary>
        internal int InwardCapMinClusterPatches = 12;

        /// <summary> Overlap of clipped lower prisms past the cap cut plane, as a multiple of dWork (default 0.25). </summary>
        internal double InwardCapOverlapFactor = 0.25;

        /// <summary> Number of locally convex caps replaced by hollow shells in the last Compute() call. </summary>
        internal int InwardCapCount { get; private set; }

        /// <summary> Number of convex-cap candidates that passed the trigger but fell back to standard prisms. </summary>
        internal int InwardCapFallbackCount { get; private set; }

        /// <summary> Diagnostic reason for the last convex-cap candidate fallback (empty if none). </summary>
        internal string InwardCapLastFallbackReason { get; private set; } = "";

        const double InwardCapOutwardMarginFactor = 0.25;
        const double InwardCapCollarMarginFactor = 0.5;
        const long InwardCapClusterPairBudget = 2_000_000;

        sealed class InwardCapReplacement
        {
            public Vector3d Axis;
            public double CutHeight;
            public double PrismCutHeight;
            public DMesh3 Shell;
        }

        // Attempts to detect high-overlap locally convex caps in Inward mode and build their hollow replacement shells.
        // Returns a per-triangle mapping triCap[t] -> replacement (null for faces using standard prisms) and the list
        // of accepted replacement shells. Returns null if no qualifying cap is found.
        InwardCapReplacement[] try_build_inward_caps(
            Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId,
            List<long> edgeKeys, Dictionary<long, List<HalfEdgeInc>> edgeInc, List<int>[] vertTris,
            DMesh3 workMesh, double dWork, out List<InwardCapReplacement> caps)
        {
            caps = null;
            int nt = tris.Count;
            int nv = workVerts.Length;
            if (nt < InwardCapMinClusterPatches)
                return null;

            double tau = Math.Min(ConvexInsetMaxToleranceFactor * dWork, Math.Max(ConvexInsetTolerance * dWork, ConvexInsetUlps * convexNoiseWork));

            // Step 1: Partition valid faces into connected components across convex or coplanar manifold edges.
            // Strictly reflex edges (orient > 0 with distinct patchId), non-manifold edges, and open edges act as cuts.
            var parent = new int[nt];
            for (int t = 0; t < nt; ++t) parent[t] = t;

            // Also track edges incident to each face that are NOT convex-linked (boundary / reflex / non-manifold).
            var faceHasBadEdge = new bool[nt];
            var reflexCutEdges = new List<(int t0, int t1, int u, int v)>();

            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if (inc.Count != 2 || !(inc[0].u == inc[1].v && inc[0].v == inc[1].u)) {
                    for (int i = 0; i < inc.Count; ++i)
                        faceHasBadEdge[inc[i].tri] = true;
                    continue;
                }
                var e0 = inc[0];
                var e1 = inc[1];
                if (!faceValid[e0.tri] || !faceValid[e1.tri]) {
                    faceHasBadEdge[e0.tri] = true;
                    faceHasBadEdge[e1.tri] = true;
                    continue;
                }
                if (patchId[e0.tri] == patchId[e1.tri]) {
                    dsu_union(parent, e0.tri, e1.tri);
                    continue;
                }
                Vector3d pa = workVerts[e0.u], pb = workVerts[e0.v], pc0 = workVerts[e0.opp], pc1 = workVerts[e1.opp];
                int orient = ExactPredicates.Orient3d(pa, pb, pc0, pc1);
                if (orient <= 0) {
                    // Convex or flat manifold edge: link into same convex-edge component.
                    // Note: exact 180-degree razor fold (orient == 0 && n0.n1 < -0.5) emits an inward wedge on master,
                    // so do not link across a razor fold.
                    if (orient < 0 || faceNormal[e0.tri].Dot(faceNormal[e1.tri]) >= -0.5)
                        dsu_union(parent, e0.tri, e1.tri);
                    else
                        reflexCutEdges.Add((e0.tri, e1.tri, e0.u, e0.v));
                } else {
                    // Nearly flat quad diagonal under UTM/rotation rounding (same tau bound as is_convex_sphere):
                    // link into the convex component so UTM coordinate noise cannot fracture a convex cap.
                    bool withinTau = false;
                    if (tau > 0) {
                        Vector3d nn = (pb - pa).Cross(pc0 - pa);
                        double len = nn.Length;
                        Vector3d va = pc1 - pa;
                        if (len > 0 && nn.Dot(va) / len + 8 * 1.1102230246251565e-16 * va.Length <= tau)
                            withinTau = true;
                    }
                    if (withinTau)
                        dsu_union(parent, e0.tri, e1.tri);
                    else
                        reflexCutEdges.Add((e0.tri, e1.tri, e0.u, e0.v));
                }
            }

            // Group valid faces by component root in deterministic order.
            var compFacesMap = new Dictionary<int, List<int>>();
            var compRoots = new List<int>();
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                int r = dsu_find(parent, t);
                if (!compFacesMap.TryGetValue(r, out List<int> list)) {
                    compFacesMap[r] = list = new List<int>();
                    compRoots.Add(r);
                }
                list.Add(t);
            }
            if (compRoots.Count < 2)
                return null; // Whole mesh is one component (try_convex_inset already handled convex solids).

            // Precompute global maxCoord (homogeneous in work coords) and per-triangle AABBs only if a component qualifies.
            double maxCoord = 0;
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                double m = max_abs(workVerts[v]);
                if (m > maxCoord) maxCoord = m;
            }

            InwardCapReplacement[] triCap = null;
            DMeshAABBTree3 inputTree = null;

            for (int ci = 0; ci < compRoots.Count; ++ci) {
                if (is_cancelled()) return null;
                int root = compRoots[ci];
                var compFaces = compFacesMap[root];
                if (compFaces.Count < InwardCapMinClusterPatches || compFaces.Count >= nt)
                    continue;

                // Reject if any face of K touches a non-manifold, open, or invalid edge.
                bool badEdge = false;
                var inK = new bool[nt];
                var patchSet = new HashSet<int>();
                for (int i = 0; i < compFaces.Count; ++i) {
                    int t = compFaces[i];
                    if (faceHasBadEdge[t]) { badEdge = true; break; }
                    inK[t] = true;
                    patchSet.Add(patchId[t]);
                }
                if (badEdge || patchSet.Count < InwardCapMinClusterPatches)
                    continue;

                // Classify vertices of K into boundary vertices (incident to F \ K) and strictly interior vertices.
                var capVertSet = new HashSet<int>();
                for (int i = 0; i < compFaces.Count; ++i) {
                    Index3i f = tris[compFaces[i]];
                    capVertSet.Add(f.a);
                    capVertSet.Add(f.b);
                    capVertSet.Add(f.c);
                }
                var capVerts = new List<int>(capVertSet);
                capVerts.Sort();

                var bndVerts = new List<int>();
                var intVerts = new List<int>();
                var isBndVert = new bool[nv];
                for (int i = 0; i < capVerts.Count; ++i) {
                    int v = capVerts[i];
                    bool touchesOutside = false;
                    var vt = vertTris[v];
                    for (int j = 0; j < vt.Count; ++j) {
                        if (!inK[vt[j]]) { touchesOutside = true; break; }
                    }
                    if (touchesOutside) {
                        bndVerts.Add(v);
                        isBndVert[v] = true;
                    } else {
                        intVerts.Add(v);
                    }
                }
                if (bndVerts.Count < 3 || intVerts.Count == 0)
                    continue;

                // Step 2: Rotation-invariant high-overlap tip trigger.
                // Find strictly interior vertices of K within distance 2 * dWork of >= InwardCapMinClusterPatches distinct patches.
                if ((long)intVerts.Count * compFaces.Count > InwardCapClusterPairBudget)
                    continue;

                var patchToLocal = new Dictionary<int, int>(patchSet.Count);
                var patchBoxes = new List<AxisAlignedBox3d>(patchSet.Count);
                var patchFaceLists = new List<List<int>>(patchSet.Count);
                for (int i = 0; i < compFaces.Count; ++i) {
                    int t = compFaces[i];
                    int pid = patchId[t];
                    if (!patchToLocal.TryGetValue(pid, out int lp)) {
                        lp = patchBoxes.Count;
                        patchToLocal[pid] = lp;
                        patchBoxes.Add(AxisAlignedBox3d.Empty);
                        patchFaceLists.Add(new List<int>());
                    }
                    Index3i f = tris[t];
                    AxisAlignedBox3d b = patchBoxes[lp];
                    b.Contain(workVerts[f.a]);
                    b.Contain(workVerts[f.b]);
                    b.Contain(workVerts[f.c]);
                    patchBoxes[lp] = b;
                    patchFaceLists[lp].Add(t);
                }

                double rCluster = 2.0 * dWork;
                double rClusterSq = rCluster * rCluster;
                var hotVerts = new List<int>();
                var candidatePatches = new List<int>(patchBoxes.Count);
                for (int i = 0; i < intVerts.Count; ++i) {
                    if ((i & 63) == 0 && is_cancelled()) return null;
                    Vector3d vp = workVerts[intVerts[i]];
                    candidatePatches.Clear();
                    for (int lp = 0; lp < patchBoxes.Count; ++lp) {
                        if (patchBoxes[lp].DistanceSquared(vp) <= rClusterSq)
                            candidatePatches.Add(lp);
                    }
                    if (candidatePatches.Count < InwardCapMinClusterPatches)
                        continue;
                    int nearPatches = 0;
                    for (int cp = 0; cp < candidatePatches.Count; ++cp) {
                        var pfaces = patchFaceLists[candidatePatches[cp]];
                        bool hit = false;
                        for (int fi = 0; fi < pfaces.Count; ++fi) {
                            Index3i f = tris[pfaces[fi]];
                            var tri3 = new Triangle3d(workVerts[f.a], workVerts[f.b], workVerts[f.c]);
                            if (new DistPoint3Triangle3(vp, tri3).GetSquared() <= rClusterSq) {
                                hit = true;
                                break;
                            }
                        }
                        if (hit) {
                            nearPatches++;
                            if (nearPatches >= InwardCapMinClusterPatches)
                                break;
                        }
                    }
                    if (nearPatches >= InwardCapMinClusterPatches)
                        hotVerts.Add(intVerts[i]);
                }
                if (hotVerts.Count == 0)
                    continue;

                // Triggered! From here on, any failure counts as a fail-closed fallback.
                if (!try_build_single_inward_cap(
                    workVerts, tris, faceValid, faceNormal, patchId, compFaces, inK,
                    capVerts, bndVerts, hotVerts, reflexCutEdges, vertTris,
                    workMesh, ref inputTree, dWork, tau, maxCoord, out InwardCapReplacement rep)) {
                    if (is_cancelled()) return null;
                    InwardCapFallbackCount++;
                    continue;
                }

                if (caps == null) {
                    caps = new List<InwardCapReplacement>();
                    triCap = new InwardCapReplacement[nt];
                }
                caps.Add(rep);
                for (int i = 0; i < compFaces.Count; ++i)
                    triCap[compFaces[i]] = rep;
            }

            if (caps != null && caps.Count > 1) {
                caps.Sort((x, y) => {
                    int c1 = compare_vec3(x.Shell.CachedBounds.Min, y.Shell.CachedBounds.Min);
                    if (c1 != 0) return c1;
                    return compare_vec3(x.Shell.CachedBounds.Max, y.Shell.CachedBounds.Max);
                });
            }
            return triCap;
        }

        bool try_build_single_inward_cap(
            Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId,
            List<int> compFaces, bool[] inK, List<int> capVerts, List<int> bndVerts, List<int> hotVerts,
            List<(int t0, int t1, int u, int v)> reflexCutEdges, List<int>[] vertTris,
            DMesh3 workMesh, ref DMeshAABBTree3 inputTree, double dWork, double tau, double maxCoord,
            out InwardCapReplacement rep)
        {
            rep = null;
            int nt = tris.Count;
            bool Fail(string reason) { InwardCapLastFallbackReason = reason; return false; }

            // Step 3: Collect canonical planes of K (same patch-flatness rule as try_convex_inset) before checking
            // convexity so tiny coplanar sub-triangles inside a flat patch use the patch's area-weighted normal
            // rather than amplifying UTM coordinate rounding by 1 / edgeLen.
            if ((long)compFaces.Count * capVerts.Count > ConvexInsetCheckBudget)
                return Fail("convexity_budget");

            var planeNormal = new List<Vector3d>();
            var planeBase = new List<double>();
            var planeMost = new List<double>();
            var planeMinSpan = new List<double>();
            var planeSrc = new List<int[]>();
            var patchTris = new Dictionary<int, List<int>>();
            var patchOrder = new List<int>();
            for (int i = 0; i < compFaces.Count; ++i) {
                int t = compFaces[i];
                int pid = patchId[t];
                if (!patchTris.TryGetValue(pid, out List<int> list)) {
                    patchTris[pid] = list = new List<int>();
                    patchOrder.Add(pid);
                }
                list.Add(t);
            }
            for (int pi = 0; pi < patchOrder.Count; ++pi) {
                var list = patchTris[patchOrder[pi]];
                Vector3d n = faceNormal[list[0]];
                double least = double.MaxValue, most = double.MinValue;
                double maxTriH = 0;
                var srcVerts = new HashSet<int>();
                for (int j = 0; j < list.Count; ++j) {
                    Index3i f = tris[list[j]];
                    Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
                    double area2 = (vb - va).Cross(vc - va).Length;
                    double maxE = Math.Max((vb - va).Length, Math.Max((vc - vb).Length, (va - vc).Length));
                    if (maxE > 0) {
                        double hTri = area2 / maxE;
                        if (hTri > maxTriH) maxTriH = hTri;
                    }
                    int[] vs = new[] { f.a, f.b, f.c };
                    for (int k = 0; k < 3; ++k) {
                        int v = vs[k];
                        srcVerts.Add(v);
                        double h = n.Dot(workVerts[v]);
                        if (h < least) least = h;
                        if (h > most) most = h;
                    }
                }
                if (most - least <= tau) {
                    planeNormal.Add(n);
                    planeBase.Add(least);
                    planeMost.Add(most);
                    planeMinSpan.Add(maxTriH);
                    var sa = new int[srcVerts.Count];
                    srcVerts.CopyTo(sa);
                    planeSrc.Add(sa);
                } else {
                    for (int j = 0; j < list.Count; ++j) {
                        Index3i f = tris[list[j]];
                        Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
                        Vector3d cr = (vb - va).Cross(vc - va);
                        double area2 = cr.Length;
                        double maxE = Math.Max((vb - va).Length, Math.Max((vc - vb).Length, (va - vc).Length));
                        double hTri = maxE > 0 ? area2 / maxE : 0;
                        Vector3d nt1 = cr.Normalized;
                        double da = nt1.Dot(va), db = nt1.Dot(vb), dc = nt1.Dot(vc);
                        planeNormal.Add(nt1);
                        planeBase.Add(Math.Min(da, Math.Min(db, dc)));
                        planeMost.Add(Math.Max(da, Math.Max(db, dc)));
                        planeMinSpan.Add(hTri);
                        planeSrc.Add(new[] { f.a, f.b, f.c });
                    }
                }
            }
            if (planeNormal.Count < 4)
                return Fail("too_few_planes");

            // Merge near-duplicate planes (e.g. two halves of a flat quad split by UTM coordinate rounding
            // whose normals differ by ~1e-5 rad): keeping both creates hair-thin degenerate facets on capA/capB.
            // Two planes merge only if 1 - n1.n2 <= 1e-7 (far tighter than a 128-slice cone's 1.2e-3) and every
            // vertex of both planes lies within tau of the merged plane (verified again by convex_planes_not_too_deep).
            if (tau > 0 && planeNormal.Count > 4) {
                var mNorm = new List<Vector3d>(planeNormal.Count);
                var mBase = new List<double>(planeBase.Count);
                var mMost = new List<double>(planeMost.Count);
                var mSpan = new List<double>(planeMinSpan.Count);
                var mSrc = new List<int[]>(planeSrc.Count);
                for (int i = 0; i < planeNormal.Count; ++i) {
                    Vector3d ni = planeNormal[i];
                    int[] si = planeSrc[i];
                    int mergedInto = -1;
                    for (int j = 0; j < mNorm.Count; ++j) {
                        if (ni.Dot(mNorm[j]) < 1.0 - 1e-7) continue;
                        // Check if all vertices of plane i lie within tau of plane j's [base, most] band.
                        double lo = mBase[j], hi = mMost[j];
                        for (int k = 0; k < si.Length; ++k) {
                            double h = mNorm[j].Dot(workVerts[si[k]]);
                            if (h < lo) lo = h;
                            if (h > hi) hi = h;
                        }
                        if (hi - lo <= tau) {
                            mBase[j] = lo;
                            mMost[j] = hi;
                            if (planeMinSpan[i] > mSpan[j]) mSpan[j] = planeMinSpan[i];
                            var combinedSrc = new HashSet<int>(mSrc[j]);
                            for (int k = 0; k < si.Length; ++k) combinedSrc.Add(si[k]);
                            var arr = new int[combinedSrc.Count];
                            combinedSrc.CopyTo(arr);
                            mSrc[j] = arr;
                            mergedInto = j;
                            break;
                        }
                    }
                    if (mergedInto < 0) {
                        mNorm.Add(ni);
                        mBase.Add(planeBase[i]);
                        mMost.Add(planeMost[i]);
                        mSpan.Add(planeMinSpan[i]);
                        mSrc.Add(si);
                    }
                }
                planeNormal = mNorm;
                planeBase = mBase;
                planeMost = mMost;
                planeMinSpan = mSpan;
                planeSrc = mSrc;
                if (planeNormal.Count < 4)
                    return Fail("too_few_planes");
            }

            // Step 4: Exact local convexity of K against every cap plane within tau (plus bounded normal-tilt
            // uncertainty from input coordinate quantization convexNoiseWork on small sub-triangles, capped at
            // ConvexInsetMaxToleranceFactor * dWork).
            double maxPlaneTol = ConvexInsetMaxToleranceFactor * dWork;
            for (int pi = 0; pi < planeNormal.Count; ++pi) {
                if ((pi & 31) == 0 && is_cancelled()) return false;
                Vector3d pn = planeNormal[pi];
                double pMost = planeMost[pi];
                double span = planeMinSpan[pi];
                Vector3d refP = workVerts[planeSrc[pi][0]];
                for (int vi = 0; vi < capVerts.Count; ++vi) {
                    Vector3d vp = workVerts[capVerts[vi]];
                    double over = pn.Dot(vp) - pMost;
                    if (over > 0) {
                        if (!(tau > 0)) return Fail("not_convex_zero_tau");
                        double distRef = (vp - refP).Length;
                        double errBound = 8 * 1.1102230246251565e-16 * distRef;
                        double tiltNoise = (convexNoiseWork > 0 && span > 0) ? 4.0 * convexNoiseWork * distRef / span : 0.0;
                        double tol = Math.Min(maxPlaneTol, Math.Max(tau, tiltNoise));
                        if (over + errBound > tol)
                            return Fail("not_convex_over_tau");
                    }
                }
            }

            // Step 5: Choose separating axis a (from boundary centroid to hot-tip centroid) and safe cut height c.
            // Sort vertices by 3D position before summing so cBnd, cHot, and axis are permutation-invariant.
            bndVerts.Sort((u, v) => compare_vec3(workVerts[u], workVerts[v]));
            hotVerts.Sort((u, v) => compare_vec3(workVerts[u], workVerts[v]));

            Vector3d cBnd = Vector3d.Zero;
            for (int i = 0; i < bndVerts.Count; ++i) cBnd += workVerts[bndVerts[i]];
            cBnd /= bndVerts.Count;

            Vector3d cHot = Vector3d.Zero;
            for (int i = 0; i < hotVerts.Count; ++i) cHot += workVerts[hotVerts[i]];
            cHot /= hotVerts.Count;

            Vector3d axisDir = cHot - cBnd;
            double axisLen = axisDir.Length;
            if (!(axisLen > dWork))
                return Fail("axis_too_short");
            Vector3d axis = axisDir / axisLen;

            // Safe lower bound for the cut plane: above every boundary vertex, above any external prism touching dK,
            // and above any reflex wedge along dK.
            double hSafe = double.MinValue;
            for (int i = 0; i < bndVerts.Count; ++i) {
                int v = bndVerts[i];
                double hv = axis.Dot(workVerts[v]);
                if (hv > hSafe) hSafe = hv;
                var vt = vertTris[v];
                for (int j = 0; j < vt.Count; ++j) {
                    int gt = vt[j];
                    if (inK[gt] || !faceValid[gt]) continue;
                    // External face g touching boundary vertex v: its inward prism reaches v - dWork * n_g.
                    double hExt = axis.Dot(workVerts[v] - dWork * faceNormal[gt]);
                    if (hExt > hSafe) hSafe = hExt;
                }
            }
            for (int i = 0; i < reflexCutEdges.Count; ++i) {
                var e = reflexCutEdges[i];
                if (inK[e.t0] == inK[e.t1]) continue;
                Vector3d m0 = -faceNormal[e.t0], m1 = -faceNormal[e.t1];
                Vector3d sum = m0 + m1;
                double sl = sum.Length;
                double reach = dWork * MiterLimit;
                if (sl > 1e-12) {
                    Vector3d mid = sum / sl;
                    double cosA = MathUtil.Clamp(mid.Dot(m0), 1e-15, 1.0);
                    double r = Math.Min(MiterLimit, 1.0 / cosA) * dWork;
                    double hu = axis.Dot(workVerts[e.u] + r * mid);
                    double hv = axis.Dot(workVerts[e.v] + r * mid);
                    if (hu > hSafe) hSafe = hu;
                    if (hv > hSafe) hSafe = hv;
                } else {
                    double hu = axis.Dot(workVerts[e.u]) + reach;
                    double hv = axis.Dot(workVerts[e.v]) + reach;
                    if (hu > hSafe) hSafe = hu;
                    if (hv > hSafe) hSafe = hv;
                }
            }

            double c = hSafe + InwardCapCollarMarginFactor * dWork;
            double cPrism = c + InwardCapOverlapFactor * dWork;

            // Verify that hot-tip vertices actually lie strictly above cPrism (otherwise replacing above c won't help).
            double hHotMax = double.MinValue;
            for (int i = 0; i < hotVerts.Count; ++i) {
                double hh = axis.Dot(workVerts[hotVerts[i]]);
                if (hh > hHotMax) hHotMax = hh;
            }
            if (!(hHotMax > cPrism + 0.5 * dWork))
                return Fail("hot_below_cut");

            // Sort planes in deterministic angular order around axis (permutation-invariant and keeps adjacent
            // lateral facets consecutive during sequential clipping & apex welding).
            {
                Vector3d bu = Math.Abs(axis.x) < 0.9 ? axis.Cross(Vector3d.AxisX).Normalized : axis.Cross(Vector3d.AxisY).Normalized;
                Vector3d bv = axis.Cross(bu).Normalized;
                var order = new int[planeNormal.Count];
                var angles = new double[planeNormal.Count];
                var dots = new double[planeNormal.Count];
                for (int i = 0; i < order.Length; ++i) {
                    order[i] = i;
                    Vector3d pn = planeNormal[i];
                    dots[i] = pn.Dot(axis);
                    double px = pn.Dot(bu), py = pn.Dot(bv);
                    angles[i] = (px * px + py * py > 1e-16) ? Math.Atan2(py, px) : 10.0;
                }
                Array.Sort(order, (i, j) => {
                    int c1 = angles[i].CompareTo(angles[j]);
                    if (c1 != 0) return c1;
                    int c2 = dots[i].CompareTo(dots[j]);
                    if (c2 != 0) return c2;
                    return planeBase[i].CompareTo(planeBase[j]);
                });
                var sn = new List<Vector3d>(order.Length);
                var sb = new List<double>(order.Length);
                var ss = new List<int[]>(order.Length);
                for (int i = 0; i < order.Length; ++i) {
                    sn.Add(planeNormal[order[i]]);
                    sb.Add(planeBase[order[i]]);
                    ss.Add(planeSrc[order[i]]);
                }
                planeNormal = sn;
                planeBase = sb;
                planeSrc = ss;
            }
            var normals = planeNormal.ToArray();
            var bases = planeBase.ToArray();
            double slack = tau + ConvexInsetWeldFactor * dWork;
            if (!convex_planes_not_too_deep(workVerts, normals, bases, planeSrc, dWork, slack))
                return Fail("planes_too_deep");

            // Step 6: Build outer cap polyhedron A_K (clipped at a . x >= c first so the polytope stays compact
            // during apex welding, then by each cap plane expanded outward by +0.25*dWork).
            // Box size is homogeneous of degree 1 in (maxCoord, dWork) for exact 2^k scale bit-identity.
            double boxB = 2.0 * maxCoord + 4.0 * dWork;
            double eps = 1e-9 * dWork;
            double rho = ConvexInsetWeldFactor * dWork;
            double outMargin = InwardCapOutwardMarginFactor * dWork;

            var capA = ConvexPolyhedron.CreateBox(boxB);
            if (!capA.Clip(-axis, -c, eps))
                return Fail("capA_clip_bot");
            for (int k = 0; k < normals.Length; ++k) {
                if ((k & 31) == 0 && is_cancelled()) return false;
                if (!capA.Clip(normals[k], bases[k] + outMargin, eps))
                    return Fail("capA_clip_plane_" + k);
                weld_close_vertices(capA, rho);
            }
            int botFaceIdxA = find_unique_plane_face(capA, axis, c, eps * 64.0);
            if (botFaceIdxA < 0)
                return Fail("capA_bot_face");

            // Step 7: External non-interference check — verify NO triangle of F \ K intersects A_K.
            AxisAlignedBox3d boxA = AxisAlignedBox3d.Empty;
            var usedA = capA.CollectUsedVertexIndices();
            for (int i = 0; i < usedA.Count; ++i) boxA.Contain(capA.Verts[usedA[i]]);
            double sepEps = 1e-9 * dWork;
            for (int t = 0; t < nt; ++t) {
                if (inK[t] || !faceValid[t]) continue;
                Index3i f = tris[t];
                Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
                // Fast check 1: strictly below cut plane a . x = c.
                if (axis.Dot(va) <= c - sepEps && axis.Dot(vb) <= c - sepEps && axis.Dot(vc) <= c - sepEps)
                    continue;
                // Fast check 2: AABB disjoint from A_K.
                AxisAlignedBox3d tb = AxisAlignedBox3d.Empty;
                tb.Contain(va); tb.Contain(vb); tb.Contain(vc);
                if (!boxA.Intersects(tb))
                    continue;
                // Fast check 3: separated by any plane of A_K.
                bool separated = false;
                for (int k = 0; k < normals.Length; ++k) {
                    double rhs = bases[k] + outMargin + sepEps;
                    if (normals[k].Dot(va) > rhs && normals[k].Dot(vb) > rhs && normals[k].Dot(vc) > rhs) {
                        separated = true;
                        break;
                    }
                }
                if (!separated)
                    return Fail("external_interference"); // External face could touch A_K: fail closed!
            }

            // Step 8: Build inner inset polyhedron B_K (clipped at a . x >= c first, then shifted inward by dWork).
            var capB = ConvexPolyhedron.CreateBox(boxB);
            bool bEmpty = false;
            if (!capB.Clip(-axis, -c, eps)) {
                if (!capB.LastClipAllOutside)
                    return Fail("capB_clip_bot");
                bEmpty = true;
            }
            if (!bEmpty) {
                for (int k = 0; k < normals.Length; ++k) {
                    if ((k & 31) == 0 && is_cancelled()) return false;
                    if (!capB.Clip(normals[k], bases[k] - dWork, eps)) {
                        if (!capB.LastClipAllOutside)
                            return Fail("capB_clip_plane_" + k);
                        bEmpty = true;
                        break;
                    }
                    weld_close_vertices(capB, rho);
                }
            }
            bool bTouchesCut = false;
            int botFaceIdxB = -1;
            if (!bEmpty) {
                botFaceIdxB = find_unique_plane_face(capB, axis, c, eps * 64.0);
                if (botFaceIdxB >= 0) {
                    bTouchesCut = true;
                } else {
                    // Confirm B_K lies strictly above the cut plane (closed inner cavity) rather than grazing it.
                    var usedBCheck = capB.CollectUsedVertexIndices();
                    for (int i = 0; i < usedBCheck.Count; ++i) {
                        if (axis.Dot(capB.Verts[usedBCheck[i]]) <= c + eps * 64.0)
                            return Fail("capB_bot_face");
                    }
                }
            }
            if (bEmpty) {
                // Confirm emptiness with margin (same rule as try_convex_inset).
                double margin = Math.Max(ConvexInsetEmptyMarginFactor * dWork, tau);
                var capBCheck = ConvexPolyhedron.CreateBox(boxB);
                bool lessEmpty = false;
                if (!capBCheck.Clip(-axis, -c, eps)) {
                    if (capBCheck.LastClipAllOutside) lessEmpty = true;
                    else return Fail("capB_empty_check_bot");
                }
                if (!lessEmpty) {
                    for (int k = 0; k < normals.Length; ++k) {
                        if (!capBCheck.Clip(normals[k], bases[k] - (dWork - margin), eps)) {
                            if (capBCheck.LastClipAllOutside) lessEmpty = true;
                            else return Fail("capB_empty_check_clip");
                            break;
                        }
                        weld_close_vertices(capBCheck, rho);
                    }
                }
                if (!lessEmpty)
                    return Fail("capB_borderline_empty"); // Borderline empty: let general path handle it.
            }

            // Step 9: Assemble ONE closed, positively-oriented 2-manifold shell: capShell = A_K \ B_K.
            var shell = new DMesh3();
            if (bEmpty) {
                if (!capA.EmitScaled(shell, Vector3d.Zero, 1.0, 0.0))
                    return Fail("emit_capA_solid");
            } else if (!bTouchesCut) {
                // B_K is a closed cavity strictly inside A_K above the cut plane.
                if (!emit_poly_faces_to_mesh(capA, shell, flip: false, skipFaceIdx: -1, out _))
                    return Fail("emit_capA_cavity");
                if (!emit_poly_faces_to_mesh(capB, shell, flip: true, skipFaceIdx: -1, out _))
                    return Fail("emit_capB_cavity");
            } else {
                if (!emit_poly_faces_to_mesh(capA, shell, flip: false, skipFaceIdx: botFaceIdxA, out var mapA))
                    return Fail("emit_capA_open");
                if (!emit_poly_faces_to_mesh(capB, shell, flip: true, skipFaceIdx: botFaceIdxB, out var mapB))
                    return Fail("emit_capB_open");

                var faceA = capA.Faces[botFaceIdxA];
                var faceB = capB.Faces[botFaceIdxB];
                var outerPts = new List<(int vid, Vector3d pos)>(faceA.Count);
                for (int i = 0; i < faceA.Count; ++i) {
                    int vi = faceA[i];
                    if (!mapA.TryGetValue(vi, out int nid)) return Fail("missing_mapA");
                    outerPts.Add((nid, capA.Verts[vi]));
                }
                var innerPts = new List<(int vid, Vector3d pos)>(faceB.Count);
                for (int i = 0; i < faceB.Count; ++i) {
                    int vi = faceB[i];
                    if (!mapB.TryGetValue(vi, out int nid)) return Fail("missing_mapB");
                    innerPts.Add((nid, capB.Verts[vi]));
                }
                if (!emit_annular_bottom(shell, outerPts, innerPts, axis, dWork))
                    return Fail("emit_annulus");
            }

            // Step 10: Verify shell cleanliness, positive volume, and inset vertex distances.
            if (shell.TriangleCount < 4)
                return Fail("shell_too_few_tris");
            string shellReason = MeshRobustRepair.NotCleanReason(shell, checkSelfIntersections: true);
            if (shellReason != "")
                return Fail("shell_not_clean:" + shellReason);
            if (signed_volume_dmesh(shell) <= 0)
                return Fail("shell_non_positive");

            if (!bEmpty) {
                if (inputTree == null)
                    inputTree = new DMeshAABBTree3(workMesh, autoBuild: true);
                var usedB = capB.CollectUsedVertexIndices();
                for (int i = 0; i < usedB.Count; ++i) {
                    Vector3d v = capB.Verts[usedB[i]];
                    // Every vertex of B_K (including on the cut plane c) must lie at distance ~dWork from workMesh.
                    inputTree.FindNearestTriangleByClosestPoint(v, out double dist);
                    double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(v))) - 46);
                    if (!(dist <= dWork + slack + ulpSlack) || !(dist >= dWork - slack - ulpSlack))
                        return Fail($"capB_dist:{dist/dWork:F4}*d");
                }
            }

            rep = new InwardCapReplacement {
                Axis = axis,
                CutHeight = c,
                PrismCutHeight = cPrism,
                Shell = shell
            };
            return true;
        }

        static int find_unique_plane_face(ConvexPolyhedron poly, Vector3d axis, double c, double tol)
        {
            int found = -1;
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                if (face.Count < 3) continue;
                bool allOn = true;
                for (int i = 0; i < face.Count; ++i) {
                    if (Math.Abs(axis.Dot(poly.Verts[face[i]]) - c) > tol) {
                        allOn = false;
                        break;
                    }
                }
                if (allOn) {
                    if (found >= 0) return -1;
                    found = fi;
                }
            }
            return found;
        }

        static bool emit_poly_faces_to_mesh(ConvexPolyhedron poly, DMesh3 dst, bool flip, int skipFaceIdx, out Dictionary<int, int> vertMap)
        {
            var map = new Dictionary<int, int>();
            vertMap = map;
            if (poly.Faces.Count < 4)
                return false;
            int Map(int vi)
            {
                if (!map.TryGetValue(vi, out int nid)) {
                    nid = dst.AppendVertex(poly.Verts[vi]);
                    map[vi] = nid;
                }
                return nid;
            }
            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                if (fi == skipFaceIdx) continue;
                var face = poly.Faces[fi];
                if (face.Count < 3) continue;
                int i0 = Map(face[0]);
                for (int i = 1; i + 1 < face.Count; ++i) {
                    int i1 = Map(face[i]);
                    int i2 = Map(face[i + 1]);
                    if (i0 == i1 || i1 == i2 || i2 == i0) continue;
                    int tid = flip ? dst.AppendTriangle(i0, i2, i1) : dst.AppendTriangle(i0, i1, i2);
                    if (tid < 0) return false;
                }
            }
            return true;
        }

        // Triangulates the planar annulus on plane a . x = c (outward normal -axis) between convex outer loop
        // and strictly nested convex inner loop, reusing the exact vertex IDs already emitted in dst.
        static bool emit_annular_bottom(DMesh3 dst, List<(int vid, Vector3d pos)> outerPts, List<(int vid, Vector3d pos)> innerPts,
            Vector3d axis, double dWork)
        {
            if (outerPts.Count < 3 || innerPts.Count < 3)
                return false;

            Vector3d nPlane = -axis;
            Vector3d u = Math.Abs(nPlane.x) < 0.9 ? nPlane.Cross(Vector3d.AxisX).Normalized : nPlane.Cross(Vector3d.AxisY).Normalized;
            Vector3d v = nPlane.Cross(u).Normalized;
            Vector3d org = outerPts[0].pos;
            Vector2d Proj(Vector3d p) { Vector3d r = p - org; return new Vector2d(r.Dot(u), r.Dot(v)); }

            double Area2(List<(int vid, Vector3d pos)> pts)
            {
                double s = 0;
                for (int i = 0; i < pts.Count; ++i) {
                    Vector2d pa = Proj(pts[i].pos);
                    Vector2d pb = Proj(pts[(i + 1) % pts.Count].pos);
                    s += pa.x * pb.y - pa.y * pb.x;
                }
                return s;
            }
            double areaO = Area2(outerPts);
            double areaI = Area2(innerPts);
            if (!(Math.Abs(areaO) > 1e-12 * dWork * dWork) || !(Math.Abs(areaI) > 1e-12 * dWork * dWork))
                return false;
            if (areaO < 0) outerPts.Reverse();
            if (areaI > 0) innerPts.Reverse();

            // Verify every inner vertex lies strictly inside the convex outer loop (positive cross product with every outer edge).
            double strictEps = 1e-9 * dWork * dWork;
            var outer2 = new Vector2d[outerPts.Count];
            for (int i = 0; i < outerPts.Count; ++i) outer2[i] = Proj(outerPts[i].pos);
            for (int ii = 0; ii < innerPts.Count; ++ii) {
                Vector2d pi = Proj(innerPts[ii].pos);
                for (int oi = 0; oi < outer2.Length; ++oi) {
                    Vector2d a = outer2[oi];
                    Vector2d b = outer2[(oi + 1) % outer2.Length];
                    double cr = (b.x - a.x) * (pi.y - a.y) - (b.y - a.y) * (pi.x - a.x);
                    if (!(cr > strictEps))
                        return false;
                }
            }

            // For two strictly nested convex polygons, the closest vertex pair (bestO, bestI) is guaranteed to be
            // mutually visible without crossing either boundary.
            int bestO = 0, bestI = 0;
            double bestD2 = double.MaxValue;
            for (int oi = 0; oi < outerPts.Count; ++oi) {
                for (int ii = 0; ii < innerPts.Count; ++ii) {
                    double d2 = outerPts[oi].pos.DistanceSquared(innerPts[ii].pos);
                    if (d2 < bestD2) { bestD2 = d2; bestO = oi; bestI = ii; }
                }
            }
            if (!(bestD2 > 1e-14 * dWork * dWork))
                return false;

            var poly = new List<(int vid, Vector3d pos)>(outerPts.Count + innerPts.Count + 2);
            for (int k = 0; k <= outerPts.Count; ++k) poly.Add(outerPts[(bestO + k) % outerPts.Count]);
            for (int k = 0; k <= innerPts.Count; ++k) poly.Add(innerPts[(bestI + k) % innerPts.Count]);

            int n = poly.Count;
            var p2 = new Vector2d[n];
            for (int i = 0; i < n; ++i) p2[i] = Proj(poly[i].pos);

            double areaEps = 1e-14 * dWork * dWork;
            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);

            var idx = new List<int>(n);
            for (int i = 0; i < n; ++i) idx.Add(i);

            while (idx.Count > 3) {
                int m = idx.Count;
                int best = -1;
                double bestScore = -1.0;
                for (int i = 0; i < m; ++i) {
                    int ia = idx[(i - 1 + m) % m];
                    int ib = idx[i];
                    int ic = idx[(i + 1) % m];
                    if (poly[ia].vid == poly[ib].vid || poly[ib].vid == poly[ic].vid || poly[ic].vid == poly[ia].vid)
                        continue;
                    double cr = Cross2(p2[ia], p2[ib], p2[ic]);
                    if (!(cr > areaEps)) continue;

                    bool hit = false;
                    for (int j = 0; j < m; ++j) {
                        int k = idx[j];
                        if (k == ia || k == ib || k == ic) continue;
                        if (poly[k].vid == poly[ia].vid || poly[k].vid == poly[ib].vid || poly[k].vid == poly[ic].vid)
                            continue;
                        if (Cross2(p2[ia], p2[ib], p2[k]) >= -areaEps
                            && Cross2(p2[ib], p2[ic], p2[k]) >= -areaEps
                            && Cross2(p2[ic], p2[ia], p2[k]) >= -areaEps) {
                            hit = true;
                            break;
                        }
                    }
                    if (hit) continue;

                    double per = p2[ia].Distance(p2[ib]) + p2[ib].Distance(p2[ic]) + p2[ic].Distance(p2[ia]);
                    double sc = cr / (per * per);
                    if (sc > bestScore) { bestScore = sc; best = i; }
                }
                if (best < 0)
                    return false;
                int ea = idx[(best - 1 + m) % m];
                int eb = idx[best];
                int ec = idx[(best + 1) % m];
                if (dst.AppendTriangle(poly[ea].vid, poly[eb].vid, poly[ec].vid) < 0)
                    return false;
                idx.RemoveAt(best);
            }
            if (idx.Count == 3) {
                int ea = idx[0], eb = idx[1], ec = idx[2];
                if (poly[ea].vid == poly[eb].vid || poly[eb].vid == poly[ec].vid || poly[ec].vid == poly[ea].vid)
                    return false;
                if (dst.AppendTriangle(poly[ea].vid, poly[eb].vid, poly[ec].vid) < 0)
                    return false;
            }
            return true;
        }

        static double signed_volume_dmesh(DMesh3 m)
        {
            double vol6 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                vol6 += m.GetVertex(t.a).Dot(m.GetVertex(t.b).Cross(m.GetVertex(t.c)));
            }
            return vol6 / 6.0;
        }

        // Appends a closed triangular prism clipped to axis . x <= cCut, with canonical per-face triangulation so
        // adjacent coplanar prisms cancel their shared side walls bit-for-bit in CancelExactOppositeTriangles.
        // Returns +1 if emitted, 0 if strictly above the cut plane (safe to skip), -1 if clipping failed numerically.
        static int append_clipped_prism(DMesh3 dst, Vector3d a0, Vector3d b0, Vector3d c0,
            Vector3d a1, Vector3d b1, Vector3d c1, Vector3d axis, double cCut, double dWork, ref bool nonPositivePolyhedron)
        {
            var verts = new List<Vector3d>(10) { a0, b0, c0, a1, b1, c1 };
            var faces = new List<List<int>>(6) {
                new List<int> { 0, 2, 1 },
                new List<int> { 3, 4, 5 },
                new List<int> { 0, 1, 4, 3 },
                new List<int> { 1, 2, 5, 4 },
                new List<int> { 2, 0, 3, 5 }
            };
            double clipEps = 1e-11 * dWork;
            int nv = verts.Count;
            var dist = new double[nv];
            var side = new sbyte[nv];
            bool anyOut = false, anyIn = false;
            for (int i = 0; i < nv; ++i) {
                double distVal = axis.Dot(verts[i]) - cCut;
                dist[i] = distVal;
                if (distVal > clipEps) { side[i] = 1; anyOut = true; }
                else if (distVal < -clipEps) { side[i] = -1; anyIn = true; }
                else { side[i] = 0; }
            }
            if (!anyIn) return 0; // Completely above cut plane: nothing to emit.
            if (!anyOut) {
                return emit_canonical_poly(dst, verts, faces, ref nonPositivePolyhedron) ? 1 : -1;
            }

            var edgeSplit = new Dictionary<long, int>(PairKeys.Comparer);
            int Split(int u, int v)
            {
                int lo = u < v ? u : v;
                int hi = u < v ? v : u;
                long key = ((long)lo << 32) | (uint)hi;
                if (edgeSplit.TryGetValue(key, out int id)) return id;
                // Order endpoints by lexicographic 3D position so adjacent coplanar prisms compute the exact same split point.
                Vector3d pu = verts[u], pv = verts[v];
                double du = dist[u], dv = dist[v];
                if (compare_vec3(pv, pu) < 0) {
                    Vector3d tp = pu; pu = pv; pv = tp;
                    double td = du; du = dv; dv = td;
                }
                double denom = du - dv;
                double t = denom != 0 ? MathUtil.Clamp(du / denom, 0.0, 1.0) : 0.5;
                id = verts.Count;
                verts.Add(pu + t * (pv - pu));
                edgeSplit[key] = id;
                return id;
            }

            var nextFaces = new List<List<int>>(6);
            var planeEdges = new HashSet<long>(PairKeys.Comparer);
            var planeEdgeList = new List<(int a, int b)>();
            for (int fi = 0; fi < faces.Count; ++fi) {
                var f = faces[fi];
                var cl = new List<int>(f.Count + 1);
                bool hasIn = false;
                for (int i = 0; i < f.Count; ++i) {
                    int u = f[i], v = f[(i + 1) % f.Count];
                    if (side[u] <= 0) { cl.Add(u); if (side[u] < 0) hasIn = true; }
                    if ((side[u] < 0 && side[v] > 0) || (side[u] > 0 && side[v] < 0))
                        cl.Add(Split(u, v));
                }
                int w = 0;
                for (int i = 0; i < cl.Count; ++i)
                    if (w == 0 || cl[i] != cl[w - 1]) cl[w++] = cl[i];
                if (w > 1 && cl[w - 1] == cl[0]) w--;
                if (w < cl.Count) cl.RemoveRange(w, cl.Count - w);
                if (cl.Count < 3 || !hasIn) continue;
                nextFaces.Add(cl);
                for (int i = 0; i < cl.Count; ++i) {
                    int a = cl[i], b = cl[(i + 1) % cl.Count];
                    if ((a >= nv || side[a] == 0) && (b >= nv || side[b] == 0)) {
                        long dk = ((long)a << 32) | (uint)b;
                        if (planeEdges.Add(dk)) planeEdgeList.Add((a, b));
                    }
                }
            }

            var capNext = new Dictionary<int, int>();
            var capStarts = new List<int>();
            for (int i = 0; i < planeEdgeList.Count; ++i) {
                int a = planeEdgeList[i].a, b = planeEdgeList[i].b;
                long rev = ((long)b << 32) | (uint)a;
                if (!planeEdges.Contains(rev)) {
                    if (capNext.ContainsKey(b)) return -1;
                    capNext[b] = a;
                    capStarts.Add(b);
                }
            }
            if (capStarts.Count < 3) return -1;
            capStarts.Sort();
            var capLoop = new List<int>(capStarts.Count);
            int cur = capStarts[0], guard = capStarts.Count + 2;
            while (guard-- > 0 && capNext.TryGetValue(cur, out int nxt)) {
                capLoop.Add(cur);
                cur = nxt;
                if (cur == capStarts[0]) break;
            }
            if (cur != capStarts[0] || capLoop.Count != capStarts.Count) return -1;
            nextFaces.Add(capLoop);
            return emit_canonical_poly(dst, verts, nextFaces, ref nonPositivePolyhedron) ? 1 : -1;
        }

        static bool emit_canonical_poly(DMesh3 dst, List<Vector3d> verts, List<List<int>> faces, ref bool nonPositivePolyhedron)
        {
            if (faces.Count < 4) return false;
            int firstTri = dst.MaxTriangleID;
            var vmap = new int[verts.Count];
            for (int i = 0; i < vmap.Length; ++i) vmap[i] = -1;
            int Map(int vi)
            {
                if (vmap[vi] < 0) vmap[vi] = dst.AppendVertex(verts[vi]);
                return vmap[vi];
            }
            Vector3d mid = Vector3d.Zero;
            int usedCount = 0;
            for (int fi = 0; fi < faces.Count; ++fi) {
                var f = faces[fi];
                int m = f.Count;
                if (m < 3) continue;
                // Anchor fan at the lexicographically smallest 3D vertex position so opposite shared walls
                // pick the exact same fan diagonals and cancel bit-for-bit.
                int best = 0;
                for (int i = 1; i < m; ++i)
                    if (compare_vec3(verts[f[i]], verts[f[best]]) < 0) best = i;
                int i0 = Map(f[best]);
                for (int k = 1; k + 1 < m; ++k) {
                    int i1 = Map(f[(best + k) % m]);
                    int i2 = Map(f[(best + k + 1) % m]);
                    if (i0 == i1 || i1 == i2 || i2 == i0) continue;
                    dst.AppendTriangle(i0, i1, i2);
                }
            }
            for (int i = 0; i < vmap.Length; ++i) {
                if (vmap[i] >= 0) { mid += verts[i]; usedCount++; }
            }
            if (usedCount < 4) return false;
            mid /= usedCount;
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid))
                nonPositivePolyhedron = true;
            return true;
        }

        static int compare_vec3(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c != 0) return c;
            c = a.y.CompareTo(b.y);
            if (c != 0) return c;
            return a.z.CompareTo(b.z);
        }
    }
}
