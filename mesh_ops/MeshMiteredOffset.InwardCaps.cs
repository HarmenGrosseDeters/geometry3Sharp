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
        // we find a separating plane a . x = c strictly above the boundary collar dK and all collar prisms/wedges, require
        // every cap plane to face upward relative to a (n_p . a >= -1e-6, so nearest projections onto cap planes never
        // escape below the collar and B_K cannot sever a wider stem), and replace the upper prisms of K above c with
        // ONE closed 2-manifold hollow shell capShell = A_K \ B_K:
        //   A_K = intersection_{p in K} { n_p . x <= base_p + 0.25 * dWork }  cap  { a . x >= c }
        //   B_K = intersection_{p in K} { n_p . x <= base_p - dWork }         cap  { a . x >= c }
        // (or solid A_K when B_K is empty with safety margin, as in try_convex_inset).
        // Lower prisms of K that reach below cPrism = c + InwardCapOverlapFactor * dWork are clipped to a . x <= cPrism
        // and extended outward by +0.25 * dWork (strictly outside S_inward, eliminating 1-ULP split grazing on workMesh);
        // faces of K completely above cPrism are skipped.
        //
        // Every non-needle mesh fails the high-overlap cluster trigger immediately (zero output change, bit-identical).
        // Every geometric check is strictly fail-closed under a global deterministic work budget (InwardCapWorkBudget):
        // if any convexity, upward-normal, non-interference, manifoldness, distance, or budget check fails, K falls back
        // to standard per-face prisms.

        /// <summary> Internal A/B switch for local convex-cap hollow-shell replacement in Inward mode (#1806). </summary>
        internal bool InwardCapsEnabled = true;

        /// <summary> Minimum distinct patches within 2 * dWork of an interior vertex of a convex cap to trigger Option C. </summary>
        internal int InwardCapMinClusterPatches = 12;

        /// <summary> Overlap of clipped lower prisms past the cap cut plane, as a multiple of dWork (default 0.25). </summary>
        internal double InwardCapOverlapFactor = 0.25;

        /// <summary> Global deterministic work budget across all candidate cap probes/checks in one Compute() call. </summary>
        internal long InwardCapWorkBudget = 4_000_000;

        /// <summary> Total work units debited by local convex-cap detection/construction in the last Compute() call. </summary>
        internal long InwardCapWorkCount { get; private set; }

        /// <summary> Number of locally convex caps replaced by hollow shells in the last Compute() call. </summary>
        internal int InwardCapCount { get; private set; }

        /// <summary> Number of convex-cap candidates that passed the trigger but fell back to standard prisms. </summary>
        internal int InwardCapFallbackCount { get; private set; }

        /// <summary> Diagnostic reason for the last convex-cap candidate fallback (empty if none). </summary>
        internal string InwardCapLastFallbackReason { get; private set; } = "";

        /// <summary> Test hook invoked inside try_build_inward_caps to exercise mid-run cancellation. </summary>
        internal Action InwardCapProgressHook;

        const double InwardCapOutwardMarginFactor = 0.25;
        const double InwardCapCollarMarginFactor = 0.5;

        sealed class InwardCapReplacement
        {
            public Vector3d Axis;
            public double CutHeight;
            public double PrismCutHeight;
            public DMesh3 Shell;
        }

        bool debit_inward_cap_work(long units)
        {
            InwardCapWorkCount += units;
            return InwardCapWorkBudget <= 0 || InwardCapWorkCount <= InwardCapWorkBudget;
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
            // Strictly reflex edges (beyond tau or razor folds), non-manifold edges, and open edges act as cuts.
            var parent = new int[nt];
            for (int t = 0; t < nt; ++t) parent[t] = t;

            var faceHasBadEdge = new bool[nt];
            var reflexCutEdges = new List<(int t0, int t1, int u, int v)>();

            for (int ei = 0; ei < edgeKeys.Count; ++ei) {
                if ((ei & 255) == 0 && is_cancelled()) return null;
                var inc = edgeInc[edgeKeys[ei]];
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
                double nDot = faceNormal[e0.tri].Dot(faceNormal[e1.tri]);
                int orient = ExactPredicates.Orient3d(pa, pb, pc0, pc1);
                if (orient <= 0) {
                    // Do not link across an exact 180-degree razor fold (emits an inward wedge on master).
                    if (orient < 0 || nDot >= -0.5)
                        dsu_union(parent, e0.tri, e1.tri);
                    else
                        reflexCutEdges.Add((e0.tri, e1.tri, e0.u, e0.v));
                } else {
                    // Nearly flat quad diagonal under UTM/rotation rounding (same tau bound as is_convex_sphere):
                    // require nDot >= -0.5 so a near-180-degree reflex razor slit is never linked into K.
                    bool withinTau = false;
                    if (tau > 0 && nDot >= -0.5) {
                        Vector3d eA = pb - pa, eB = pc0 - pa;
                        double sMax = Math.Max(max_abs(eA), max_abs(eB));
                        if (sMax > 0) {
                            int eExp = -pow2_exp(sMax);
                            Vector3d seA = scale_pow2(eA, eExp);
                            Vector3d seB = scale_pow2(eB, eExp);
                            Vector3d nn = seA.Cross(seB);
                            double len = nn.Length;
                            Vector3d va = pc1 - pa;
                            if (len > 0 && nn.Dot(va) / len + 8 * 1.1102230246251565e-16 * va.Length <= tau)
                                withinTau = true;
                        }
                    }
                    if (withinTau)
                        dsu_union(parent, e0.tri, e1.tri);
                    else
                        reflexCutEdges.Add((e0.tri, e1.tri, e0.u, e0.v));
                }
            }

            if (!debit_inward_cap_work(edgeKeys.Count)) {
                InwardCapFallbackCount++;
                InwardCapLastFallbackReason = "work_budget";
                return null;
            }

            // Group valid faces by component root in deterministic order, and bucket reflex cut edges by component root.
            var compFacesMap = new Dictionary<int, List<int>>();
            var compRoots = new List<int>();
            var triRoot = new int[nt];
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) { triRoot[t] = -1; continue; }
                int r = dsu_find(parent, t);
                triRoot[t] = r;
                if (!compFacesMap.TryGetValue(r, out List<int> list)) {
                    compFacesMap[r] = list = new List<int>();
                    compRoots.Add(r);
                }
                list.Add(t);
            }
            if (compRoots.Count < 2)
                return null; // Whole mesh is one component (try_convex_inset already handled convex solids).

            var compReflexEdges = new Dictionary<int, List<(int t0, int t1, int u, int v)>>();
            for (int i = 0; i < reflexCutEdges.Count; ++i) {
                var e = reflexCutEdges[i];
                int r0 = triRoot[e.t0], r1 = triRoot[e.t1];
                if (r0 == r1) continue;
                if (r0 >= 0) {
                    if (!compReflexEdges.TryGetValue(r0, out var l0)) compReflexEdges[r0] = l0 = new List<(int, int, int, int)>();
                    l0.Add(e);
                }
                if (r1 >= 0) {
                    if (!compReflexEdges.TryGetValue(r1, out var l1)) compReflexEdges[r1] = l1 = new List<(int, int, int, int)>();
                    l1.Add(e);
                }
            }

            // Precompute global maxCoord (homogeneous in work coords).
            double maxCoord = 0;
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                double m = max_abs(workVerts[v]);
                if (m > maxCoord) maxCoord = m;
            }

            InwardCapReplacement[] triCap = null;
            DMeshAABBTree3 inputTree = null;
            // Reusable O(nt) stamp array (avoids O(C * nt) bool[] allocations across components).
            var faceStamp = new int[nt];
            int stamp = 0;

            for (int ci = 0; ci < compRoots.Count; ++ci) {
                if (is_cancelled()) return null;
                InwardCapProgressHook?.Invoke();
                if (is_cancelled()) return null;

                int root = compRoots[ci];
                var compFaces = compFacesMap[root];
                if (compFaces.Count < InwardCapMinClusterPatches || compFaces.Count >= nt)
                    continue;

                if (!debit_inward_cap_work(compFaces.Count)) {
                    InwardCapFallbackCount++;
                    InwardCapLastFallbackReason = "work_budget";
                    break;
                }

                stamp++;
                bool badEdge = false;
                var patchSet = new HashSet<int>();
                for (int i = 0; i < compFaces.Count; ++i) {
                    int t = compFaces[i];
                    if (faceHasBadEdge[t]) { badEdge = true; break; }
                    faceStamp[t] = stamp;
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
                capVerts.Sort((u, v) => compare_vec3(workVerts[u], workVerts[v]));

                var bndVerts = new List<int>();
                var intVerts = new List<int>();
                for (int i = 0; i < capVerts.Count; ++i) {
                    int v = capVerts[i];
                    bool touchesOutside = false;
                    var vt = vertTris[v];
                    for (int j = 0; j < vt.Count; ++j) {
                        if (faceStamp[vt[j]] != stamp) { touchesOutside = true; break; }
                    }
                    if (touchesOutside)
                        bndVerts.Add(v);
                    else
                        intVerts.Add(v);
                }
                if (bndVerts.Count < 3 || intVerts.Count == 0)
                    continue;

                // Step 2: Rotation-invariant high-overlap tip trigger under the global work budget.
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
                bool budgetHit = false;
                for (int i = 0; i < intVerts.Count; ++i) {
                    if ((i & 31) == 0 && is_cancelled()) return null;
                    if (!debit_inward_cap_work(patchBoxes.Count)) { budgetHit = true; break; }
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
                        if (!debit_inward_cap_work(pfaces.Count)) { budgetHit = true; break; }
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
                    if (budgetHit) break;
                    if (nearPatches >= InwardCapMinClusterPatches)
                        hotVerts.Add(intVerts[i]);
                }
                if (budgetHit) {
                    InwardCapFallbackCount++;
                    InwardCapLastFallbackReason = "work_budget";
                    break;
                }
                if (hotVerts.Count == 0)
                    continue;

                compReflexEdges.TryGetValue(root, out var capReflexEdges);

                // Triggered! From here on, any failure counts as a fail-closed fallback.
                if (!try_build_single_inward_cap(
                    workVerts, tris, faceValid, faceNormal, patchId, compFaces, faceStamp, stamp,
                    capVerts, bndVerts, hotVerts, capReflexEdges, vertTris,
                    workMesh, ref inputTree, dWork, tau, maxCoord, out InwardCapReplacement rep)) {
                    if (is_cancelled()) return null;
                    InwardCapFallbackCount++;
                    if (InwardCapLastFallbackReason == "work_budget")
                        break;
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

        struct CapPlane
        {
            public Vector3d Normal;
            public double Base;
            public double Most;
            public double Span;
            public int[] SrcVerts;
            public Vector3d RefPos;
        }

        bool try_build_single_inward_cap(
            Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId,
            List<int> compFaces, int[] faceStamp, int stamp, List<int> capVerts, List<int> bndVerts, List<int> hotVerts,
            List<(int t0, int t1, int u, int v)> capReflexEdges, List<int>[] vertTris,
            DMesh3 workMesh, ref DMeshAABBTree3 inputTree, double dWork, double tau, double maxCoord,
            out InwardCapReplacement rep)
        {
            rep = null;
            int nt = tris.Count;
            bool Fail(string reason) { InwardCapLastFallbackReason = reason; return false; }

            // Step 3: Collect canonical planes of K (same patch-flatness rule as try_convex_inset).
            var planes = new List<CapPlane>();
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
                if ((pi & 31) == 0 && is_cancelled()) return false;
                var list = patchTris[patchOrder[pi]];
                Vector3d n = faceNormal[list[0]];
                double least = double.MaxValue, most = double.MinValue;
                double maxTriH = 0;
                var srcSet = new HashSet<int>();
                for (int j = 0; j < list.Count; ++j) {
                    Index3i f = tris[list[j]];
                    Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
                    if (try_scaled_tri_normal(va, vb, vc, out _, out double hTri) && hTri > maxTriH)
                        maxTriH = hTri;
                    srcSet.Add(f.a);
                    srcSet.Add(f.b);
                    srcSet.Add(f.c);
                }
                var srcList = new List<int>(srcSet);
                srcList.Sort((u, v) => compare_vec3(workVerts[u], workVerts[v]));
                for (int k = 0; k < srcList.Count; ++k) {
                    double h = n.Dot(workVerts[srcList[k]]);
                    if (h < least) least = h;
                    if (h > most) most = h;
                }
                if (most - least <= tau) {
                    planes.Add(new CapPlane {
                        Normal = n, Base = least, Most = most, Span = maxTriH,
                        SrcVerts = srcList.ToArray(), RefPos = workVerts[srcList[0]]
                    });
                } else {
                    for (int j = 0; j < list.Count; ++j) {
                        Index3i f = tris[list[j]];
                        Vector3d va = workVerts[f.a], vb = workVerts[f.b], vc = workVerts[f.c];
                        if (!try_scaled_tri_normal(va, vb, vc, out Vector3d nt1, out double hTri))
                            return Fail("degenerate_cap_tri");
                        double da = nt1.Dot(va), db = nt1.Dot(vb), dc = nt1.Dot(vc);
                        int[] vs = new[] { f.a, f.b, f.c };
                        Array.Sort(vs, (u, v) => compare_vec3(workVerts[u], workVerts[v]));
                        planes.Add(new CapPlane {
                            Normal = nt1,
                            Base = Math.Min(da, Math.Min(db, dc)),
                            Most = Math.Max(da, Math.Max(db, dc)),
                            Span = hTri,
                            SrcVerts = vs,
                            RefPos = workVerts[vs[0]]
                        });
                    }
                }
            }
            if (planes.Count < 4)
                return Fail("too_few_planes");

            // Sort planes canonically before merging (largest span first, then lexicographic normal/base/refPos)
            // so near-duplicate merge groups and retained normals are 100% independent of input triangle permutation.
            planes.Sort((p, q) => {
                int cSpan = q.Span.CompareTo(p.Span);
                if (cSpan != 0) return cSpan;
                int cN = compare_vec3(p.Normal, q.Normal);
                if (cN != 0) return cN;
                int cB = p.Base.CompareTo(q.Base);
                if (cB != 0) return cB;
                return compare_vec3(p.RefPos, q.RefPos);
            });

            // Merge near-duplicate planes (e.g. two halves of a flat quad split by UTM coordinate rounding
            // whose normals differ by ~1e-5 rad): keeping both creates hair-thin degenerate facets on capA/capB.
            // Two planes merge only if 1 - n1.n2 <= 1e-7 (far tighter than a 128-slice cone's 1.2e-3) and every
            // vertex of both planes lies within tau of the merged plane (verified again by convex_planes_not_too_deep).
            if (tau > 0 && planes.Count > 4) {
                var merged = new List<CapPlane>(planes.Count);
                for (int i = 0; i < planes.Count; ++i) {
                    if ((i & 31) == 0 && is_cancelled()) return false;
                    if (!debit_inward_cap_work(merged.Count + 1))
                        return Fail("work_budget");
                    CapPlane pi = planes[i];
                    int mergedInto = -1;
                    for (int j = 0; j < merged.Count; ++j) {
                        CapPlane pj = merged[j];
                        if (pi.Normal.Dot(pj.Normal) < 1.0 - 1e-7) continue;
                        double lo = pj.Base, hi = pj.Most;
                        for (int k = 0; k < pi.SrcVerts.Length; ++k) {
                            double h = pj.Normal.Dot(workVerts[pi.SrcVerts[k]]);
                            if (h < lo) lo = h;
                            if (h > hi) hi = h;
                        }
                        if (hi - lo <= tau) {
                            var combinedSrc = new HashSet<int>(pj.SrcVerts);
                            for (int k = 0; k < pi.SrcVerts.Length; ++k) combinedSrc.Add(pi.SrcVerts[k]);
                            var arr = new List<int>(combinedSrc);
                            arr.Sort((u, v) => compare_vec3(workVerts[u], workVerts[v]));
                            pj.Base = lo;
                            pj.Most = hi;
                            if (pi.Span > pj.Span) pj.Span = pi.Span;
                            pj.SrcVerts = arr.ToArray();
                            pj.RefPos = workVerts[arr[0]];
                            merged[j] = pj;
                            mergedInto = j;
                            break;
                        }
                    }
                    if (mergedInto < 0)
                        merged.Add(pi);
                }
                planes = merged;
                if (planes.Count < 4)
                    return Fail("too_few_planes");
            }

            // Step 4: Local convexity of K against every cap plane within tau (plus bounded normal-tilt
            // uncertainty from input coordinate quantization convexNoiseWork on small sub-triangles, capped at
            // ConvexInsetMaxToleranceFactor * dWork), debited against the global work budget.
            if (!debit_inward_cap_work((long)planes.Count * capVerts.Count))
                return Fail("work_budget");
            double maxPlaneTol = ConvexInsetMaxToleranceFactor * dWork;
            for (int pi = 0; pi < planes.Count; ++pi) {
                if ((pi & 31) == 0 && is_cancelled()) return false;
                CapPlane pl = planes[pi];
                Vector3d pn = pl.Normal;
                double pMost = pl.Most;
                double span = pl.Span;
                Vector3d refP = pl.RefPos;
                for (int vi = 0; vi < capVerts.Count; ++vi) {
                    Vector3d vp = workVerts[capVerts[vi]];
                    double over = pn.Dot(vp) - pMost;
                    if (over > 0) {
                        if (!(tau > 0)) return Fail("not_convex_zero_tau");
                        double distRef = (vp - refP).Length;
                        // Absolute subtraction pn.Dot(vp) - pMost carries O(ulp(maxCoord)) error (Class 5).
                        double errBound = 8 * 1.1102230246251565e-16 * Math.Max(maxCoord, distRef);
                        double tiltNoise = (convexNoiseWork > 0 && span > 0) ? 4.0 * convexNoiseWork * distRef / span : 0.0;
                        double tol = Math.Min(maxPlaneTol, Math.Max(tau, tiltNoise));
                        if (over + errBound > tol)
                            return Fail("not_convex_over_tau");
                    }
                }
            }

            // Step 5: Choose separating axis a (from boundary centroid to hot-tip centroid) and safe cut height c.
            // capVerts (and therefore bndVerts and hotVerts) are already sorted by 3D position for permutation invariance.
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

            // Soundness precondition: every cap plane must face non-downward relative to axis (n_p . a >= -1e-6).
            // A downward-facing overhang/umbrella underside plane would project points above c back down across the
            // collar or chop horizontally through a wider stem.
            for (int pi = 0; pi < planes.Count; ++pi) {
                if (planes[pi].Normal.Dot(axis) < -1e-6)
                    return Fail("downward_cap_plane");
            }

            // Safe lower bound for the cut plane: above every boundary vertex, above any external prism touching dK,
            // and above all face-offset and miter-tip vertices of every reflex wedge along dK.
            double hSafe = double.MinValue;
            for (int i = 0; i < bndVerts.Count; ++i) {
                int v = bndVerts[i];
                double hv = axis.Dot(workVerts[v]);
                if (hv > hSafe) hSafe = hv;
                var vt = vertTris[v];
                for (int j = 0; j < vt.Count; ++j) {
                    int gt = vt[j];
                    if (faceStamp[gt] == stamp || !faceValid[gt]) continue;
                    double hExt = axis.Dot(workVerts[v] - dWork * faceNormal[gt]);
                    if (hExt > hSafe) hSafe = hExt;
                }
            }
            if (capReflexEdges != null) {
                for (int i = 0; i < capReflexEdges.Count; ++i) {
                    var e = capReflexEdges[i];
                    Vector3d m0 = -faceNormal[e.t0], m1 = -faceNormal[e.t1];
                    Vector3d pu = workVerts[e.u], pv = workVerts[e.v];
                    // Include both face-offset vertices and miter tip of the reflex edge wedge.
                    double hu0 = axis.Dot(pu + dWork * m0), hv0 = axis.Dot(pv + dWork * m0);
                    double hu1 = axis.Dot(pu + dWork * m1), hv1 = axis.Dot(pv + dWork * m1);
                    if (hu0 > hSafe) hSafe = hu0;
                    if (hv0 > hSafe) hSafe = hv0;
                    if (hu1 > hSafe) hSafe = hu1;
                    if (hv1 > hSafe) hSafe = hv1;

                    Vector3d sum = m0 + m1;
                    double sl = sum.Length;
                    if (sl > 1e-12) {
                        Vector3d mid = sum / sl;
                        double cosA = MathUtil.Clamp(mid.Dot(m0), 1e-15, 1.0);
                        double r = Math.Min(MiterLimit, 1.0 / cosA) * dWork;
                        double hum = axis.Dot(pu + r * mid);
                        double hvm = axis.Dot(pv + r * mid);
                        if (hum > hSafe) hSafe = hum;
                        if (hvm > hSafe) hSafe = hvm;
                    } else {
                        double reach = dWork * MiterLimit;
                        double hum = axis.Dot(pu) + reach;
                        double hvm = axis.Dot(pv) + reach;
                        if (hum > hSafe) hSafe = hum;
                        if (hvm > hSafe) hSafe = hvm;
                    }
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

            // Sort planes in deterministic cross-platform azimuthal order around axis (algebraic half-plane + cross
            // comparator, avoiding transcendental Math.Atan2 cross-runtime variance, with full tie-breakers).
            {
                Vector3d bu = Math.Abs(axis.x) < 0.9 ? axis.Cross(Vector3d.AxisX).Normalized : axis.Cross(Vector3d.AxisY).Normalized;
                Vector3d bv = axis.Cross(bu).Normalized;
                var keys = new (int idx, bool isPolar, int half, double px, double py, double dot, double baseVal, Vector3d norm)[planes.Count];
                for (int i = 0; i < planes.Count; ++i) {
                    Vector3d pn = planes[i].Normal;
                    double px = pn.Dot(bu), py = pn.Dot(bv);
                    bool isPolar = (px * px + py * py) <= 1e-16;
                    int half = isPolar ? 2 : (py > 0 || (py == 0 && px >= 0) ? 0 : 1);
                    keys[i] = (i, isPolar, half, px, py, pn.Dot(axis), planes[i].Base, pn);
                }
                Array.Sort(keys, (a, b) => {
                    int ch = a.half.CompareTo(b.half);
                    if (ch != 0) return ch;
                    if (!a.isPolar) {
                        // In the same half-plane, CCW angle order is sign of b.px * a.py - a.px * b.py (a before b iff a x b > 0).
                        double cr = a.px * b.py - a.py * b.px;
                        if (cr > 0) return -1;
                        if (cr < 0) return 1;
                    }
                    int cd = a.dot.CompareTo(b.dot);
                    if (cd != 0) return cd;
                    int cb = a.baseVal.CompareTo(b.baseVal);
                    if (cb != 0) return cb;
                    int cn = compare_vec3(a.norm, b.norm);
                    if (cn != 0) return cn;
                    return a.idx.CompareTo(b.idx);
                });
                var sorted = new List<CapPlane>(planes.Count);
                for (int i = 0; i < keys.Length; ++i) sorted.Add(planes[keys[i].idx]);
                planes = sorted;
            }

            var normals = new Vector3d[planes.Count];
            var bases = new double[planes.Count];
            var planeSrc = new List<int[]>(planes.Count);
            for (int i = 0; i < planes.Count; ++i) {
                normals[i] = planes[i].Normal;
                bases[i] = planes[i].Base;
                planeSrc.Add(planes[i].SrcVerts);
            }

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
                if (!debit_inward_cap_work(capA.Faces.Count + 1))
                    return Fail("work_budget");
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
            if (!debit_inward_cap_work(nt))
                return Fail("work_budget");
            for (int t = 0; t < nt; ++t) {
                if ((t & 255) == 0 && is_cancelled()) return false;
                if (faceStamp[t] == stamp || !faceValid[t]) continue;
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
                if (!debit_inward_cap_work(normals.Length))
                    return Fail("work_budget");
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
                    if (!debit_inward_cap_work(capB.Faces.Count + 1))
                        return Fail("work_budget");
                    if (!capB.Clip(normals[k], bases[k] - dWork, eps)) {
                        if (!capB.LastClipAllOutside)
                            return Fail("capB_clip_plane_" + k);
                        bEmpty = true;
                        break;
                    }
                    weld_close_vertices(capB, rho);
                }
            }
            int botFaceIdxB = -1;
            if (!bEmpty) {
                // Since every cap plane satisfies n_p . axis >= -1e-6, any non-empty B_K must intersect a . x = c.
                botFaceIdxB = find_unique_plane_face(capB, axis, c, eps * 64.0);
                if (botFaceIdxB < 0)
                    return Fail("capB_bot_face");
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
                        if ((k & 31) == 0 && is_cancelled()) return false;
                        if (!debit_inward_cap_work(capBCheck.Faces.Count + 1))
                            return Fail("work_budget");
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
                    return InwardCapLastFallbackReason == "work_budget" ? false : Fail("emit_annulus");
            }

            // Step 10: Verify shell cleanliness, positive anchored volume, and inset vertex distances.
            if (shell.TriangleCount < 4)
                return Fail("shell_too_few_tris");
            string shellReason = MeshRobustRepair.NotCleanReason(shell, checkSelfIntersections: true);
            if (shellReason != "")
                return Fail("shell_not_clean:" + shellReason);
            if (anchored_signed_volume_dmesh(shell) <= 0)
                return Fail("shell_non_positive");

            if (!bEmpty) {
                if (inputTree == null)
                    inputTree = new DMeshAABBTree3(workMesh, autoBuild: true);
                var usedB = capB.CollectUsedVertexIndices();
                for (int i = 0; i < usedB.Count; ++i) {
                    if ((i & 31) == 0 && is_cancelled()) return false;
                    Vector3d v = capB.Verts[usedB[i]];
                    inputTree.FindNearestTriangleByClosestPoint(v, out double dist);
                    double ulpSlack = ExactPoint3.ScaleB(1.0, pow2_exp(Math.Max(1.0, max_abs(v))) - 46);
                    if (!(dist <= dWork + slack + ulpSlack) || !(dist >= dWork - slack - ulpSlack))
                        return Fail($"capB_dist:{dist / dWork:F4}*d");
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

        // Power-of-two rescaled triangle normal and minimum altitude (avoids underflow/zero normal on tiny valid
        // triangles whose raw cross-product magnitude falls below MathUtil.Epsilon).
        static bool try_scaled_tri_normal(Vector3d a, Vector3d b, Vector3d c, out Vector3d normal, out double minHeight)
        {
            normal = Vector3d.Zero;
            minHeight = 0;
            Vector3d e1 = b - a, e2 = c - a, e3 = c - b;
            double sMax = Math.Max(max_abs(e1), Math.Max(max_abs(e2), max_abs(e3)));
            if (!(sMax > 0) || !MathUtil.IsFinite(sMax))
                return false;
            int eExp = -pow2_exp(sMax);
            Vector3d se1 = scale_pow2(e1, eExp);
            Vector3d se2 = scale_pow2(e2, eExp);
            Vector3d cr = se1.Cross(se2);
            double area2Scaled = cr.Length;
            if (!(area2Scaled > 0) || !MathUtil.IsFinite(area2Scaled))
                return false;
            normal = cr / area2Scaled;
            if (!normal.IsFinite)
                return false;
            double maxEdgeScaled = Math.Max(se1.Length, Math.Max(se2.Length, scale_pow2(e3, eExp).Length));
            minHeight = maxEdgeScaled > 0 ? ExactPoint3.ScaleB(area2Scaled / maxEdgeScaled, -eExp) : 0;
            return true;
        }

        static Vector3d scale_pow2(Vector3d v, int exp) =>
            new Vector3d(ExactPoint3.ScaleB(v.x, exp), ExactPoint3.ScaleB(v.y, exp), ExactPoint3.ScaleB(v.z, exp));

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

        // O(nO + nI) advancing-front triangulation of the planar annulus on plane a . x = c (outward normal -axis)
        // between a strictly convex CCW outer loop and a strictly nested convex CCW inner loop, reusing the exact
        // vertex IDs already emitted in dst.
        internal bool emit_annular_bottom(DMesh3 dst, List<(int vid, Vector3d pos)> outerPts, List<(int vid, Vector3d pos)> innerPts,
            Vector3d axis, double dWork)
        {
            int nO = outerPts.Count;
            int nI = innerPts.Count;
            if (nO < 3 || nI < 3)
                return false;
            if (!debit_inward_cap_work((long)nO * nI + nO + nI)) {
                InwardCapLastFallbackReason = "work_budget";
                return false;
            }

            Vector3d nPlane = -axis;
            Vector3d u = Math.Abs(nPlane.x) < 0.9 ? nPlane.Cross(Vector3d.AxisX).Normalized : nPlane.Cross(Vector3d.AxisY).Normalized;
            Vector3d v = nPlane.Cross(u).Normalized;

            // Anchor projection origin at lexicographically smallest outer vertex (permutation-invariant).
            Vector3d org = outerPts[0].pos;
            for (int i = 1; i < nO; ++i)
                if (compare_vec3(outerPts[i].pos, org) < 0) org = outerPts[i].pos;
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
            // Scale-invariant area thresholds (works down to extreme 2^-400 and up to 2^+400 scales).
            double dScale = dWork * dWork;
            if (!(Math.Abs(areaO) > 1e-12 * dScale) || !(Math.Abs(areaI) > 1e-12 * dScale))
                return false;
            // Orient BOTH loops CCW in (u, v) for clean advancing-front predicates.
            if (areaO < 0) outerPts.Reverse();
            if (areaI < 0) innerPts.Reverse();

            var o2 = new Vector2d[nO];
            var i2 = new Vector2d[nI];
            for (int i = 0; i < nO; ++i) o2[i] = Proj(outerPts[i].pos);
            for (int i = 0; i < nI; ++i) i2[i] = Proj(innerPts[i].pos);

            double Cross2(Vector2d a, Vector2d b, Vector2d c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);

            // Verify both loops are convex CCW and every inner vertex lies strictly inside the outer loop.
            double strictEps = 1e-9 * dScale;
            for (int oi = 0; oi < nO; ++oi) {
                if (Cross2(o2[(oi - 1 + nO) % nO], o2[oi], o2[(oi + 1) % nO]) <= 0)
                    return false;
            }
            for (int ii = 0; ii < nI; ++ii) {
                if (Cross2(i2[(ii - 1 + nI) % nI], i2[ii], i2[(ii + 1) % nI]) <= 0)
                    return false;
            }
            for (int ii = 0; ii < nI; ++ii) {
                if ((ii & 31) == 0 && is_cancelled()) return false;
                Vector2d pi = i2[ii];
                for (int oi = 0; oi < nO; ++oi) {
                    if (!(Cross2(o2[oi], o2[(oi + 1) % nO], pi) > strictEps))
                        return false;
                }
            }

            // Pick the globally closest pair (bestO, bestI) with deterministic lexicographic 3D tie-breaking.
            int bestO = 0, bestI = 0;
            double bestD2 = double.MaxValue;
            for (int oi = 0; oi < nO; ++oi) {
                if ((oi & 31) == 0 && is_cancelled()) return false;
                for (int ii = 0; ii < nI; ++ii) {
                    double d2 = outerPts[oi].pos.DistanceSquared(innerPts[ii].pos);
                    if (d2 < bestD2
                        || (d2 == bestD2 && (compare_vec3(outerPts[oi].pos, outerPts[bestO].pos) < 0
                            || (compare_vec3(outerPts[oi].pos, outerPts[bestO].pos) == 0
                                && compare_vec3(innerPts[ii].pos, innerPts[bestI].pos) < 0)))) {
                        bestD2 = d2;
                        bestO = oi;
                        bestI = ii;
                    }
                }
            }
            if (!(bestD2 > 1e-14 * dScale))
                return false;

            // Advance two pointers around O and I from (bestO, bestI) in exactly nO + nI steps (O(nO + nI)).
            // Outer boundary is traversed CCW; inner hole boundary is traversed CCW while keeping the annulus on its right,
            // so outer-step triangle (O[oi], O[oi+1], I[ii]) and inner-step triangle (O[oi], I[ii+1], I[ii]) are both CCW.
            double areaEps = 1e-14 * dScale;
            int oiCur = bestO, iiCur = bestI;
            int remO = nO, remI = nI;
            int totalSteps = nO + nI;
            for (int step = 0; step < totalSteps; ++step) {
                if ((step & 63) == 0 && is_cancelled()) return false;
                int oiNext = (oiCur + 1) % nO;
                int iiNext = (iiCur + 1) % nI;
                int iiPrev = (iiCur - 1 + nI) % nI;

                // Inner advance: emit (O[oiCur], I[iiNext], I[iiCur]), valid iff O[oiCur] lies strictly outside I's edge I[iiCur]->I[iiNext].
                double curNext = Cross2(i2[iiCur], i2[iiNext], o2[oiCur]);
                bool canI = remI > 0 && curNext < -areaEps;

                // Outer advance: emit (O[oiCur], O[oiNext], I[iiCur]), valid iff I[iiCur] is left of O's edge AND
                // the new diagonal I[iiCur]--O[oiNext] stays strictly outside I without sweeping across I[iiNext]
                // (the iiPrev exterior half-space is only valid while O[oiCur] has not passed I[iiCur]->I[iiNext]).
                bool canO = remO > 0
                    && Cross2(o2[oiCur], o2[oiNext], i2[iiCur]) > areaEps
                    && (Cross2(i2[iiCur], i2[iiNext], o2[oiNext]) < -areaEps
                        || (curNext >= 0 && Cross2(i2[iiPrev], i2[iiCur], o2[oiNext]) < -areaEps));

                if (!canI && !canO)
                    return false;

                bool stepO;
                if (canO && !canI) {
                    stepO = true;
                } else if (canI && !canO) {
                    stepO = false;
                } else {
                    double dO = outerPts[oiNext].pos.DistanceSquared(innerPts[iiCur].pos);
                    double dI = outerPts[oiCur].pos.DistanceSquared(innerPts[iiNext].pos);
                    stepO = dO <= dI;
                }

                if (stepO) {
                    if (dst.AppendTriangle(outerPts[oiCur].vid, outerPts[oiNext].vid, innerPts[iiCur].vid) < 0)
                        return false;
                    oiCur = oiNext;
                    remO--;
                } else {
                    if (dst.AppendTriangle(outerPts[oiCur].vid, innerPts[iiNext].vid, innerPts[iiCur].vid) < 0)
                        return false;
                    iiCur = iiNext;
                    remI--;
                }
            }
            return remO == 0 && remI == 0 && oiCur == bestO && iiCur == bestI;
        }

        // Anchored signed volume (immune to catastrophic cancellation when a small cap lies off the work-frame origin).
        static double anchored_signed_volume_dmesh(DMesh3 m)
        {
            if (m.TriangleCount == 0) return 0;
            bool hasAnchor = false;
            Vector3d anchor = Vector3d.Zero;
            double vol6 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a);
                if (!hasAnchor) { anchor = a; hasAnchor = true; }
                vol6 += (a - anchor).Dot((m.GetVertex(t.b) - anchor).Cross(m.GetVertex(t.c) - anchor));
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

        // Validates exact closed edge balance, >= 4 distinct used vertices, and positive anchored volume BEFORE
        // mutating dst, and falls back to append_raw_triangle if AppendTriangle hits a shared-chord non-manifold ID (#2355).
        static bool emit_canonical_poly(DMesh3 dst, List<Vector3d> verts, List<List<int>> faces, ref bool nonPositivePolyhedron)
        {
            if (faces.Count < 4 || faces[0].Count < 3) return false;

            var edgeBalance = new Dictionary<long, int>(faces.Count * 4, PairKeys.Comparer);
            var usedFlags = new bool[verts.Count];
            int usedCount = 0;
            Vector3d anchor = verts[faces[0][0]];
            double vol6 = 0;

            for (int fi = 0; fi < faces.Count; ++fi) {
                var f = faces[fi];
                int m = f.Count;
                if (m < 3) return false;
                for (int i = 0; i < m; ++i) {
                    int a = f[i], b = f[(i + 1) % m];
                    if (a == b) return false;
                    if (!usedFlags[a]) { usedFlags[a] = true; usedCount++; }
                    long key = a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;
                    edgeBalance.TryGetValue(key, out int bal);
                    edgeBalance[key] = bal + (a < b ? 1 : -1);
                }
                Vector3d p0 = verts[f[0]] - anchor;
                for (int k = 1; k + 1 < m; ++k)
                    vol6 += p0.Cross(verts[f[k]] - anchor).Dot(verts[f[k + 1]] - anchor);
            }
            if (usedCount < 4 || !(vol6 > 0))
                return false;
            foreach (var kv in edgeBalance) {
                if (kv.Value != 0)
                    return false;
            }

            // All invariants verified: safe to emit atomically into dst.
            int firstTri = dst.MaxTriangleID;
            var vmap = new int[verts.Count];
            for (int i = 0; i < vmap.Length; ++i) vmap[i] = -1;
            int Map(int vi)
            {
                if (vmap[vi] < 0) vmap[vi] = dst.AppendVertex(verts[vi]);
                return vmap[vi];
            }

            Vector3d mid = Vector3d.Zero;
            for (int fi = 0; fi < faces.Count; ++fi) {
                var f = faces[fi];
                int m = f.Count;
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
                    if (dst.AppendTriangle(i0, i1, i2) < 0)
                        append_raw_triangle(dst, dst.GetVertex(i0), dst.GetVertex(i1), dst.GetVertex(i2));
                }
            }
            for (int i = 0; i < vmap.Length; ++i) {
                if (vmap[i] >= 0) mid += verts[i];
            }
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
