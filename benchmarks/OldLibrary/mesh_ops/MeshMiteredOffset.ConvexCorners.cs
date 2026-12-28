// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// Internal switch for C1 strictly-convex shared-wall corners. Enabled by default; setting to false
        /// forces the legacy overlapping-slab corner path everywhere for A/B verification and benchmarking.
        /// </summary>
        internal bool ConvexC1CornersEnabled = true;

        /// <summary> Number of strictly convex (Tier-1) vertex corners emitted via C1 shared-wall matching in the last Compute(). </summary>
        internal int ConvexC1CornerCount { get; private set; }

        /// <summary> Number of strictly convex candidate corners that failed the C1 cap-match or geometric guards and fell back to legacy. </summary>
        internal int ConvexC1FallbackCount { get; private set; }

        internal const double C1PatchPlanarityUlps = 64.0;

        /// <summary>
        /// Marks every vertex incident to a multi-triangle coplanar patch whose vertices deviate from the
        /// patch's canonical plane by more than <see cref="C1PatchPlanarityUlps"/> * noiseWork.
        /// Single-triangle patches keep their exact triangle normal and never trigger C1 exclusion here.
        /// </summary>
        internal static bool[] compute_c1_non_planar_patch_verts(
            int nv, Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormal,
            int[] patchId, int[] patchFaces, double noiseWork)
        {
            var nonPlanarVert = new bool[nv];
            int nt = tris.Count;
            double tol = C1PatchPlanarityUlps * noiseWork;

            var patchOrder = new List<int>();
            var patchVerts = new Dictionary<int, HashSet<int>>();
            var patchAnchor = new Dictionary<int, Vector3d>();
            var patchNormal = new Dictionary<int, Vector3d>();

            for (int t = 0; t < nt; ++t) {
                int pid = patchId[t];
                if (pid < 0 || patchFaces[t] <= 1)
                    continue;
                Index3i f = tris[t];
                if (!patchVerts.TryGetValue(pid, out HashSet<int> vset)) {
                    vset = new HashSet<int>();
                    patchVerts[pid] = vset;
                    patchOrder.Add(pid);
                    patchNormal[pid] = faceNormal[t];
                    Vector3d anchor = workVerts[f.a];
                    if (lex_compare_vec(workVerts[f.b], anchor) < 0) anchor = workVerts[f.b];
                    if (lex_compare_vec(workVerts[f.c], anchor) < 0) anchor = workVerts[f.c];
                    patchAnchor[pid] = anchor;
                } else {
                    Vector3d anchor = patchAnchor[pid];
                    if (lex_compare_vec(workVerts[f.a], anchor) < 0) anchor = workVerts[f.a];
                    if (lex_compare_vec(workVerts[f.b], anchor) < 0) anchor = workVerts[f.b];
                    if (lex_compare_vec(workVerts[f.c], anchor) < 0) anchor = workVerts[f.c];
                    patchAnchor[pid] = anchor;
                }
                vset.Add(f.a);
                vset.Add(f.b);
                vset.Add(f.c);
            }

            for (int i = 0; i < patchOrder.Count; ++i) {
                int pid = patchOrder[i];
                HashSet<int> vset = patchVerts[pid];
                Vector3d n = patchNormal[pid];
                Vector3d anchor = patchAnchor[pid];
                double least = double.MaxValue, most = double.MinValue;
                foreach (int v in vset) {
                    double h = n.Dot(workVerts[v] - anchor);
                    if (h < least) least = h;
                    if (h > most) most = h;
                }
                if (!(most - least <= tol)) {
                    foreach (int v in vset)
                        nonPlanarVert[v] = true;
                }
            }

            return nonPlanarVert;
        }

        /// <summary>
        /// Emits a zero-overlap Voronoi-cone corner polyhedron C1(v) = P_v cap {n_i . q &lt;= 1} cap bevels cap miter clamp
        /// (edge planes at rhs = 0, no artificial back-stop) at a strictly convex interior manifold vertex v whose
        /// incident non-coplanar edge wedges W(e) are unclipped and match C1(v)'s slab end-caps 1-to-1 with zero
        /// unsnapped slab vertices (unsnapSlab == 0). Fails closed to false without touching dst on any guard miss so
        /// the caller falls back cleanly to emit_vertex_corner_clipped.
        /// </summary>
        internal static bool try_emit_c1_convex_corner(
            DMesh3 dst, int v, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, int[] patchId,
            Dictionary<long, List<HalfEdgeInc>> edgeInc, double side,
            List<ConvexEdgeInfo> convEdgesAtV, List<(Vector3d n, double rhs)> extraPlanes,
            double d, double miterLimit, List<byte> outTriKinds, PatchPlanes pp = null)
        {
            return try_emit_c1_convex_corner(dst, v, umbrella, umbSet, workVerts, tris, faceNormals, patchId,
                edgeInc, side, convEdgesAtV, extraPlanes, d, miterLimit, outTriKinds, pp, null, out _);
        }

        internal static bool try_emit_c1_convex_corner(
            DMesh3 dst, int v, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, int[] patchId,
            Dictionary<long, List<HalfEdgeInc>> edgeInc, double side,
            List<ConvexEdgeInfo> convEdgesAtV, List<(Vector3d n, double rhs)> extraPlanes,
            double d, double miterLimit, List<byte> outTriKinds, PatchPlanes pp,
            CertifiedOctree dropOctree, out bool droppedByOctree)
        {
            droppedByOctree = false;
            if (convEdgesAtV == null || convEdgesAtV.Count < 3)
                return false;

            Vector3d vPos = workVerts[v];

            // 1. Canonicalized, lex-sorted unique face normals {n_i . q <= 1} so permutation/rotation invariance holds bit-for-bit.
            var rawNormals = new List<(Vector3d n, int patch)>(umbrella.Count);
            for (int i = 0; i < umbrella.Count; ++i) {
                int tid = umbrella[i];
                rawNormals.Add((side * faceNormals[tid], patchId[tid]));
            }
            rawNormals.Sort((a, b) => {
                int c = lex_compare_vec(a.n, b.n);
                return c != 0 ? c : a.patch.CompareTo(b.patch);
            });

            var normals = new List<Vector3d>(rawNormals.Count);
            var normalPatches = new List<int>(rawNormals.Count);
            for (int i = 0; i < rawNormals.Count; ++i) {
                Vector3d n = rawNormals[i].n;
                int pid = rawNormals[i].patch;
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j) {
                    if (is_same_offset_plane(normalPatches[j], normals[j], pid, n)) { dup = true; break; }
                }
                if (!dup) {
                    normals.Add(n);
                    normalPatches.Add(pid);
                }
            }
            if (normals.Count < 3)
                return false;
            // (the normals are already in lex order from the sort above, so this keeps the patches paired with them; it guards a future change of the dedup order)
            var normalOrder = new List<(Vector3d n, int patch)>(normals.Count);
            for (int i = 0; i < normals.Count; ++i) normalOrder.Add((normals[i], normalPatches[i]));
            normalOrder.Sort((a, b) => lex_compare_vec(a.n, b.n));
            for (int i = 0; i < normals.Count; ++i) { normals[i] = normalOrder[i].n; normalPatches[i] = normalOrder[i].patch; }

            var planes = new List<(Vector3d n, double rhs)>(normals.Count + 4);
            Vector3d normalSum = Vector3d.Zero;
            for (int i = 0; i < normals.Count; ++i) {
                // (the per-plane rule: the plane of a patch is its shifted plane, #2363)
                planes.Add((normals[i], pp != null && pp.Has(normalPatches[i]) ? pp.CornerRhs(vPos, side * normals[i], normalPatches[i], side, d) : 1.0));
                normalSum += normals[i];
            }

            if (extraPlanes != null && extraPlanes.Count > 0) {
                var sortedExtra = new List<(Vector3d n, double rhs)>(extraPlanes.Count);
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    if (double.IsNaN(extraPlanes[i].rhs))
                        return false; // Cross-shell partner normal never enters C1.
                    sortedExtra.Add(extraPlanes[i]);
                }
                sortedExtra.Sort((a, b) => {
                    int c = lex_compare_vec(a.n, b.n);
                    return c != 0 ? c : a.rhs.CompareTo(b.rhs);
                });
                for (int i = 0; i < sortedExtra.Count; ++i)
                    add_unique_plane_norm(planes, sortedExtra[i].n, sortedExtra[i].rhs / d);
            }

            // 2. Verify every incident umbrella edge is either internal-flat or matches a single unclipped convex W(e).
            var seenVerts = new HashSet<int>();
            var incVerts = new List<int>(umbrella.Count);
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                if (f.a != v && seenVerts.Add(f.a)) incVerts.Add(f.a);
                if (f.b != v && seenVerts.Add(f.b)) incVerts.Add(f.b);
                if (f.c != v && seenVerts.Add(f.c)) incVerts.Add(f.c);
            }

            var nonCoplanarEdges = new List<(Vector3d dir, ConvexEdgeInfo ce)>(incVerts.Count);
            var internalFlatDirs = new List<Vector3d>(4);
            var rawAllEdgeDirs = new List<Vector3d>(incVerts.Count);
            double minEdgeLenNorm = double.PositiveInfinity;

            for (int i = 0; i < incVerts.Count; ++i) {
                int w = incVerts[i];
                if (!edgeInc.TryGetValue(edge_key(v, w), out var inc) || inc == null || inc.Count != 2)
                    return false;
                var e0 = inc[0];
                var e1 = inc[1];
                if (!(e0.u == e1.v && e0.v == e1.u) || !umbSet.Contains(e0.tri) || !umbSet.Contains(e1.tri))
                    return false;
                if (!safe_normalize(workVerts[w] - vPos, out Vector3d dir, out double len))
                    return false;
                double lenNorm = len / d;
                if (lenNorm < minEdgeLenNorm)
                    minEdgeLenNorm = lenNorm;
                rawAllEdgeDirs.Add(dir);

                if (is_same_offset_plane(patchId[e0.tri], faceNormals[e0.tri], patchId[e1.tri], faceNormals[e1.tri])) {
                    internalFlatDirs.Add(dir);
                    continue;
                }

                int matchIdx = -1;
                for (int j = 0; j < convEdgesAtV.Count; ++j) {
                    var ce = convEdgesAtV[j];
                    if (((ce.endU == v && ce.endV == w) || (ce.endV == v && ce.endU == w))
                        && umbSet.Contains(ce.triA) && umbSet.Contains(ce.triB)) {
                        if (matchIdx >= 0)
                            return false;
                        matchIdx = j;
                    }
                }
                if (matchIdx < 0)
                    return false;

                var matched = convEdgesAtV[matchIdx];
                if (matched.wasEndpointClipped || matched.profileWorkOffsets == null || matched.profileWorkOffsets.Length < 4)
                    return false;

                for (int j = 0; j < nonCoplanarEdges.Count; ++j) {
                    if (nonCoplanarEdges[j].dir.Dot(dir) > CoplanarDotThreshold)
                        return false; // Duplicate/collinear distinct edge direction falls back cleanly.
                }
                nonCoplanarEdges.Add((dir, matched));
            }

            if (nonCoplanarEdges.Count < 3 || !MathUtil.IsFinite(minEdgeLenNorm) || !(minEdgeLenNorm > 0.0))
                return false;

            nonCoplanarEdges.Sort((a, b) => lex_compare_vec(a.dir, b.dir));
            internalFlatDirs.Sort(lex_compare_vec);
            rawAllEdgeDirs.Sort(lex_compare_vec);
            var allEdgeDirs = new List<Vector3d>(rawAllEdgeDirs.Count);
            for (int i = 0; i < rawAllEdgeDirs.Count; ++i)
                add_unique_dir(allEdgeDirs, rawAllEdgeDirs[i]);

            // 3. Strict supporting cone axis nAvg for symmetric miter clamping (identical rule to legacy, no back-stop clip).
            bool hasBackStop = try_strict_cone_axis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < allEdgeDirs.Count; ++i)
                    negEdgeSum -= allEdgeDirs[i];
                hasBackStop = try_strict_cone_axis(normals, negEdgeSum, out nAvg);
            }
            if (!hasBackStop) {
                var dualCone = ConvexPolyhedron.CreateBox(1.0);
                bool feasible = true;
                for (int i = 0; i < normals.Count; ++i) {
                    if (!dualCone.Clip(-normals[i], 0.0, 1e-12)) {
                        feasible = false;
                        break;
                    }
                }
                if (feasible) {
                    var coneUsed = dualCone.CollectUsedVertexIndices();
                    Vector3d centroid = Vector3d.Zero;
                    for (int i = 0; i < coneUsed.Count; ++i)
                        centroid += dualCone.Verts[coneUsed[i]];
                    hasBackStop = try_strict_cone_axis(normals, centroid, out nAvg);
                }
            }
            if (!hasBackStop)
                return false;

            // 4. Build C1(v) = P_v cap {n_i . q <= 1} cap bevels cap miter clamp (edge planes at rhs = 0, no back-stop).
            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            const byte outerKind = (byte)OffsetPrimitiveKind.CornerOuter;
            const byte slabKind = (byte)OffsetPrimitiveKind.CornerOverlapSlab;
            var poly = ConvexPolyhedron.CreateBox(B, trackKinds: true, initialKind: outerKind);
            var probePoly = ConvexPolyhedron.CreateBox(B);

            for (int i = 0; i < planes.Count; ++i) {
                if (!poly.Clip(planes[i].n, planes[i].rhs, clipEps, outerKind))
                    return false;
                if (!probePoly.Clip(planes[i].n, planes[i].rhs, clipEps))
                    return false;
            }

            // Replicate legacy Step 2/3a/3b bevel-cap detection on {planes} cap {-nAvg . q <= backStop} before clipping P_v,
            // while keeping C1(v) free of the artificial -nAvg back-stop clip.
            double backStopRhs = Math.Min(0.01, 0.25 * minEdgeLenNorm);
            if (!probePoly.Clip(-nAvg, backStopRhs, clipEps))
                return false;
            var preUsed = probePoly.CollectUsedVertexIndices();
            preUsed.Sort((a, b) => lex_compare_vec(probePoly.Verts[a], probePoly.Verts[b]));

            double clampThresh = miterLimit * (1.0 + 1e-5);
            bool appliedBevelCap = false;
            bool exceedsAlongAxis = false;
            for (int i = 0; i < preUsed.Count; ++i) {
                if (nAvg.Dot(probePoly.Verts[preUsed[i]]) > clampThresh) {
                    exceedsAlongAxis = true;
                    break;
                }
            }
            if (exceedsAlongAxis) {
                if (!poly.Clip(nAvg, miterLimit, clipEps, outerKind))
                    return false;
                add_unique_plane_norm(planes, nAvg, miterLimit);
                appliedBevelCap = true;
            } else {
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = probePoly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                        continue;
                    if (!is_true_outer_apex(normals, planes, p))
                        continue;
                    double plen = p.Length;
                    if (plen > clampThresh)
                        add_unique_dir(clipDirs, p / plen);
                }
                if (clipDirs.Count > 0) {
                    for (int i = 0; i < clipDirs.Count; ++i) {
                        if (!poly.Clip(clipDirs[i], miterLimit, clipEps, outerKind))
                            return false;
                        add_unique_plane_norm(planes, clipDirs[i], miterLimit);
                    }
                    appliedBevelCap = true;
                }
            }

            for (int i = 0; i < nonCoplanarEdges.Count; ++i) {
                if (!poly.Clip(nonCoplanarEdges[i].dir, 0.0, clipEps, slabKind))
                    return false;
            }

            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4)
                return false;
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                    return false;
            }
            used.Sort((a, b) => lex_compare_vec(poly.Verts[a], poly.Verts[b]));

            if (!appliedBevelCap) {
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh)
                        add_unique_dir(clipDirs, p / plen);
                }
                if (clipDirs.Count > 0) {
                    for (int i = 0; i < clipDirs.Count; ++i) {
                        if (!poly.Clip(clipDirs[i], miterLimit, clipEps, outerKind))
                            return false;
                        add_unique_plane_norm(planes, clipDirs[i], miterLimit);
                    }
                    used = poly.CollectUsedVertexIndices();
                    if (used.Count < 4)
                        return false;
                    for (int i = 0; i < used.Count; ++i) {
                        Vector3d p = poly.Verts[used[i]];
                        if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                            return false;
                    }
                    used.Sort((a, b) => lex_compare_vec(poly.Verts[a], poly.Verts[b]));
                }
            }

            // Reject if any corner bevel/face plane cuts an incident W(e) profile point or if any vertex protrudes over an internal flat edge.
            for (int ei = 0; ei < nonCoplanarEdges.Count; ++ei) {
                var pts = nonCoplanarEdges[ei].ce.WorkPointsAt(v, vPos);
                for (int p = 1; p < pts.Length; ++p) {
                    Vector3d pn = (pts[p] - vPos) / d;
                    for (int pi = 0; pi < planes.Count; ++pi) {
                        if (planes[pi].n.Dot(pn) > planes[pi].rhs + 1e-6)
                            return false;
                    }
                }
            }
            for (int fi = 0; fi < internalFlatDirs.Count; ++fi) {
                Vector3d fdir = internalFlatDirs[fi];
                for (int ui = 0; ui < used.Count; ++ui) {
                    if (fdir.Dot(poly.Verts[used[ui]]) > 1e-6)
                        return false;
                }
            }

            // 5. Build shared work-coordinate pool at v strictly by ExactPosKey: [BasePoint(v), exact W(e) profile points].
            var poolLocal = new List<Vector3d>(16);
            var poolWork = new List<Vector3d>(16);
            var seenKeys = new HashSet<ExactPosKey>();
            seenKeys.Add(new ExactPosKey(vPos));
            poolLocal.Add(Vector3d.Zero);
            poolWork.Add(vPos);

            for (int ei = 0; ei < nonCoplanarEdges.Count; ++ei) {
                var pts = nonCoplanarEdges[ei].ce.WorkPointsAt(v, vPos);
                for (int p = 1; p < pts.Length; ++p) {
                    Vector3d work = pts[p];
                    Vector3d offWork = work - vPos;
                    if (seenKeys.Add(new ExactPosKey(work))) {
                        poolLocal.Add(offWork / d);
                        poolWork.Add(work);
                    }
                }
            }

            double minPoolSep = double.PositiveInfinity;
            for (int a = 0; a < poolLocal.Count; ++a) {
                for (int b = a + 1; b < poolLocal.Count; ++b) {
                    double dist = (poolLocal[a] - poolLocal[b]).Length;
                    if (dist < minPoolSep) minPoolSep = dist;
                }
            }
            if (!(minPoolSep > 1e-12))
                return false;
            double snapTol = Math.Min(1e-6, 0.25 * minPoolSep);

            var polyToSnapId = new Dictionary<int, int>(used.Count);
            var snapWorkCoords = new List<Vector3d>(used.Count);
            var snapIsPooled = new List<bool>(used.Count);
            var poolKeyToSnapId = new Dictionary<int, int>(poolLocal.Count);

            for (int i = 0; i < used.Count; ++i) {
                int vid = used[i];
                Vector3d q = poly.Verts[vid];
                int bestPool = -1;
                double bestDist = snapTol;
                for (int pk = 0; pk < poolLocal.Count; ++pk) {
                    double dist = (q - poolLocal[pk]).Length;
                    if (dist <= bestDist) {
                        bestDist = dist;
                        bestPool = pk;
                    }
                }
                if (bestPool >= 0) {
                    if (!poolKeyToSnapId.TryGetValue(bestPool, out int sid)) {
                        sid = snapWorkCoords.Count;
                        snapWorkCoords.Add(poolWork[bestPool]);
                        snapIsPooled.Add(true);
                        poolKeyToSnapId[bestPool] = sid;
                    }
                    polyToSnapId[vid] = sid;
                } else {
                    int sid = snapWorkCoords.Count;
                    snapWorkCoords.Add(vPos + d * q);
                    snapIsPooled.Add(false);
                    polyToSnapId[vid] = sid;
                }
            }

            if (!poolKeyToSnapId.TryGetValue(0, out int baseSnapId))
                return false;

            // 6. Exact cap-match guard:
            //    (a) Zero unsnapped slab vertices (unsnapSlab == 0).
            //    (b) 1-to-1 exact ExactPosKey match between every slabKind face and an incident W(e) end-cap polygon.
            var cleanedLoops = new List<(List<int> loop, byte kind)>(poly.Faces.Count);
            var slabCaps = new List<(int vertCount, HashSet<ExactPosKey> posKeys)>(nonCoplanarEdges.Count);
            ExactPosKey basePosKey = new ExactPosKey(vPos);

            for (int fi = 0; fi < poly.Faces.Count; ++fi) {
                var face = poly.Faces[fi];
                if (face == null || face.Count < 3) continue;
                byte fKind = poly.FaceKinds != null ? poly.FaceKinds[fi] : outerKind;

                var loop = new List<int>(face.Count);
                for (int k = 0; k < face.Count; ++k) {
                    int sid = polyToSnapId[face[k]];
                    if (fKind == slabKind && !snapIsPooled[sid])
                        return false;
                    if (loop.Count == 0 || loop[loop.Count - 1] != sid)
                        loop.Add(sid);
                }
                while (loop.Count > 1 && loop[0] == loop[loop.Count - 1])
                    loop.RemoveAt(loop.Count - 1);
                if (loop.Count < 3) continue;

                cleanedLoops.Add((loop, fKind));
                if (fKind == slabKind) {
                    var posKeys = new HashSet<ExactPosKey>();
                    for (int k = 0; k < loop.Count; ++k)
                        posKeys.Add(new ExactPosKey(snapWorkCoords[loop[k]]));
                    if (loop.Count < 4 || posKeys.Count != loop.Count || !posKeys.Contains(basePosKey))
                        return false;
                    slabCaps.Add((loop.Count, posKeys));
                }
            }

            if (slabCaps.Count != nonCoplanarEdges.Count)
                return false;

            var capMatched = new bool[slabCaps.Count];
            var wedgeKeySet = new HashSet<ExactPosKey>();
            for (int ei = 0; ei < nonCoplanarEdges.Count; ++ei) {
                var pts = nonCoplanarEdges[ei].ce.WorkPointsAt(v, vPos);
                wedgeKeySet.Clear();
                for (int p = 0; p < pts.Length; ++p)
                    wedgeKeySet.Add(new ExactPosKey(pts[p]));
                if (wedgeKeySet.Count != pts.Length)
                    return false;

                int found = -1;
                for (int ci = 0; ci < slabCaps.Count; ++ci) {
                    if (capMatched[ci] || slabCaps[ci].vertCount != pts.Length)
                        continue;
                    if (slabCaps[ci].posKeys.SetEquals(wedgeKeySet)) {
                        found = ci;
                        break;
                    }
                }
                if (found < 0)
                    return false;
                capMatched[found] = true;
            }

            // 7. Canonical V0-priority / lex-min fan triangulation (matches emit_edge_wedge va[0]/vb[0] diagonals bit-for-bit).
            var candTris = new List<(int a, int b, int c, byte kind)>(cleanedLoops.Count * 2);
            for (int fi = 0; fi < cleanedLoops.Count; ++fi) {
                var loop = cleanedLoops[fi].loop;
                byte fKind = cleanedLoops[fi].kind;

                int anchorIdx = -1;
                for (int k = 0; k < loop.Count; ++k) {
                    if (loop[k] == baseSnapId) {
                        anchorIdx = k;
                        break;
                    }
                }
                if (anchorIdx < 0) {
                    anchorIdx = 0;
                    for (int k = 1; k < loop.Count; ++k) {
                        if (lex_compare_vec(snapWorkCoords[loop[k]], snapWorkCoords[loop[anchorIdx]]) < 0)
                            anchorIdx = k;
                    }
                }

                int a0 = loop[anchorIdx];
                for (int step = 1; step < loop.Count - 1; ++step) {
                    int a1 = loop[(anchorIdx + step) % loop.Count];
                    int a2 = loop[(anchorIdx + step + 1) % loop.Count];
                    if (a0 == a1 || a1 == a2 || a2 == a0)
                        return false;
                    candTris.Add((a0, a1, a2, fKind));
                }
            }
            if (candTris.Count < 4)
                return false;

            // 8. Exact half-edge closure & strict positive Orient3d check BEFORE modifying dst.
            var halfEdgeDir = new Dictionary<long, int>(candTris.Count * 2, PairKeys.Comparer);
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                if (!record_c1_half_edge(halfEdgeDir, t.a, t.b)
                    || !record_c1_half_edge(halfEdgeDir, t.b, t.c)
                    || !record_c1_half_edge(halfEdgeDir, t.c, t.a)) {
                    return false;
                }
            }
            foreach (var kv in halfEdgeDir) {
                if (kv.Value != 3)
                    return false;
            }

            if (!is_valid_c1_cell_geometry(snapWorkCoords, candTris, d))
                return false;

            // 9. All guards passed: check DMesh3 per-vertex short refcount cap before mutating dst, then append cell.
            var triIncCount = new int[snapWorkCoords.Count];
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                if (++triIncCount[t.a] >= short.MaxValue
                    || ++triIncCount[t.b] >= short.MaxValue
                    || ++triIncCount[t.c] >= short.MaxValue)
                    return false;
            }

            if (dropOctree != null && try_drop_c1_corner_by_octree(dropOctree, snapWorkCoords, cleanedLoops)) {
                droppedByOctree = true;
                return true;
            }

            var dstVids = new int[snapWorkCoords.Count];
            for (int i = 0; i < snapWorkCoords.Count; ++i)
                dstVids[i] = dst.AppendVertex(snapWorkCoords[i]);
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                int tid = dst.AppendTriangle(dstVids[t.a], dstVids[t.b], dstVids[t.c]);
                Util.gDevAssert(tid >= 0);
                if (outTriKinds != null)
                    outTriKinds.Add(t.kind);
            }
            return true;
        }

        // Steps 4-7 already construct a convex snapped cell from exact half-space clipping, unsnapSlab == 0 cap matching,
        // and canonical fan triangulation; this check is a defence-in-depth guard so a degenerate or inverted C1
        // cell can never enter the single-mesh Outward path (breaking w(C) >= 0) without setting nonPositivePolyhedron.
        internal static bool is_valid_c1_cell_geometry(
            List<Vector3d> snapWorkCoords, List<(int a, int b, int c, byte kind)> candTris, double d)
        {
            Vector3d mid = Vector3d.Zero;
            for (int i = 0; i < snapWorkCoords.Count; ++i)
                mid += snapWorkCoords[i];
            mid /= snapWorkCoords.Count;

            double vol6 = 0.0;
            Vector3d p0Ref = snapWorkCoords[0];
            for (int i = 0; i < candTris.Count; ++i) {
                var t = candTris[i];
                Vector3d pa = snapWorkCoords[t.a], pb = snapWorkCoords[t.b], pc = snapWorkCoords[t.c];
                if (ExactPredicates.Orient3d(pa, pb, pc, mid) >= 0)
                    return false;
                vol6 += (pa - p0Ref).Cross(pb - p0Ref).Dot(pc - p0Ref);
            }
            return vol6 > 1e-12 * d * d * d;
        }

        static bool record_c1_half_edge(Dictionary<long, int> map, int u, int v)
        {
            long key = edge_key(u, v);
            int bit = u < v ? 1 : 2;
            map.TryGetValue(key, out int mask);
            if ((mask & bit) != 0)
                return false;
            map[key] = mask | bit;
            return true;
        }
    }
}
