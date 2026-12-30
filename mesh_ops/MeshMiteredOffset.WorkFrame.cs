// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, one run of the offset in the centred, scaled frame: pieces, booleans, repair and checks.
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// The unit normal of the triangle (a, b, c), or false where the offset cannot use the triangle: it is collinear up to rounding, or its prism of height d on a side that is offset
        /// (doPos: along the normal, doNeg: against it) is not positively oriented. The edges are scaled by a power of two, so that tiny valid components do not underflow.
        /// </summary>
        internal static bool offset_face_normal(Vector3d a, Vector3d b, Vector3d c, double d, bool doPos, bool doNeg, out Vector3d normal)
        {
            normal = Vector3d.Zero;
            Vector3d e1 = b - a, e2 = c - a, e3 = c - b;
            double maxEdgeComp = Math.Max(max_abs(e1), Math.Max(max_abs(e2), max_abs(e3)));
            if (!(maxEdgeComp > 0)) return false;
            int eExp = pow2_exp(maxEdgeComp);
            Vector3d se1 = scale_vec(e1, -eExp), se2 = scale_vec(e2, -eExp), se3 = scale_vec(e3, -eExp);
            double maxEdgeSq = Math.Max(se1.LengthSquared, Math.Max(se2.LengthSquared, se3.LengthSquared));
            Vector3d n = se1.Cross(se2);
            double len = n.Length;
            if (!MathUtil.IsFinite(len) || !(len > 1e-12 * maxEdgeSq))
                return false;
            Vector3d unitN = n / len;
            Vector3d off = d * unitN;
            if (doPos && ExactPredicates.Orient3d(a, b, c, a + off) <= 0)
                return false;
            if (doNeg && ExactPredicates.Orient3d(a - off, b - off, c - off, a) <= 0)
                return false;
            normal = unitN;
            return true;
        }

        bool compute_in_work_frame(Vector3d[] workVerts, List<Index3i> tris, double dWork, bool resolvedSelfOverlap,
            out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges,
            bool allowOctreeDrop = true)
        {
            res = null;
            booleanRoundingClean = false;
            refWorkMesh = null;
            refBoundaryEdges = null;
            ConvexC1CornerCount = 0;
            CutBackCornerCount = 0;
            SpikeCutCornerCount = 0;
            ConvexC1FallbackCount = 0;
            OctreeDroppedPrisms = 0;
            OctreeDroppedWedges = 0;
            OctreeDroppedCorners = 0;
            OctreeFillerBoxes = 0;
            OctreeProvedInwardEmpty = false;
            OctreeNodesVisited = 0;
            OctreeEmptyProbes = 0;
            OctreeHitNodeCap = false;
            OctreeHitEmptyProbeCap = false;

            int nv = workVerts.Length;
            int nt = tris.Count;
            bool doPos = Mode == OffsetModes.Outward || Mode == OffsetModes.DoubleSided;
            bool doNeg = Mode == OffsetModes.Inward || Mode == OffsetModes.DoubleSided;

            // Validate triangles against collinearity/slivers and exact prism orientation before building topology.
            var faceValid = new bool[nt];
            var faceNormal = new Vector3d[nt];
            int validFaces = 0;
            for (int t = 0; t < nt; ++t) {
                Index3i f = tris[t];
                if (!offset_face_normal(workVerts[f.a], workVerts[f.b], workVerts[f.c], dWork, doPos, doNeg, out Vector3d unitN))
                    continue;
                faceNormal[t] = unitN;
                faceValid[t] = true;
                validFaces++;
            }
            if (validFaces == 0) {
                fail(OffsetStatus.InvalidInput, "all triangles are degenerate or too thin for the requested offset");
                return false;
            }

            // For DoubleSided thickening, consistently orient each edge-connected manifold sheet component over
            // valid triangles only so slivers cannot block orientation propagation across creases.
            if (Mode == OffsetModes.DoubleSided)
                orient_manifold_components_deterministically(tris, faceValid, faceNormal);

            // Build workMesh preserving ALL triangles (duplicating vertices on non-manifold edges or >32,766 valence
            // so DMesh3.AppendTriangle never silently drops triangles; ExactMeshBoolean welds by exact position).
            var workMesh = DMesh3.WithoutNormals();
            for (int i = 0; i < nv; ++i) workMesh.AppendVertex(workVerts[i]);
            for (int i = 0; i < nt; ++i)
                append_triangle_preserve_all(workMesh, workVerts, tris[i]);

            // (#3278) DoubleSided: the closed parts of the input (edge-connected, no edge with an odd number of faces) are its solids, whatever open sheets lie beside them.
            // openPart: null if there is no open part
            bool[] openPart = null;
            DMesh3 solids = workMesh;
            List<AxisAlignedBox3d> solidBounds = null;
            if (Mode == OffsetModes.DoubleSided) {
                openPart = find_open_parts(nv, tris, faceValid, out int[] part);
                List<Index3i> solidTris = tris;
                if (openPart != null) {
                    solids = collect_solids(workVerts, tris, faceValid, openPart, part, out solidTris, out solidBounds);
                }
                // The thickening does not depend on which side is called outward: inside-out solids are turned over, so that they count as solids below
                // (an open part is turned over with them, which changes nothing for it; workMesh is only a surface for the distances then)
                if (!plainUnionRun && solids != null && anchored_signed_volume(workVerts, solidTris) < 0 && ExactMeshBoolean.IsWindingClosed(solids)) {
                    for (int i = 0; i < nt; ++i) {
                        tris[i] = new Index3i(tris[i].a, tris[i].c, tris[i].b);
                        faceNormal[i] = -faceNormal[i];
                    }
                    solids.ReverseOrientation(false);
                }
            }

            if (Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) {
                if (!ExactMeshBoolean.IsWindingClosed(workMesh)) {
                    fail(OffsetStatus.NotClosed, "Outward and Inward modes require a mesh closed in the winding sense");
                    return false;
                }
                double vol = anchored_signed_volume(workVerts, tris);
                if (vol < 0) {
                    fail(OffsetStatus.InsideOut, "closed mesh has negative signed volume");
                    return false;
                }
            }

            // Build undirected edge adjacency over valid triangles (deterministic ascending triangle order).
            var edgeInc = new Dictionary<long, List<HalfEdgeInc>>(PairKeys.Comparer);
            var vertTris = new List<int>[nv];
            for (int i = 0; i < nv; ++i) vertTris[i] = new List<int>();
            for (int t = 0; t < nt; ++t) {
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                vertTris[f.a].Add(t);
                vertTris[f.b].Add(t);
                vertTris[f.c].Add(t);
                add_edge_inc(edgeInc, f.a, f.b, f.c, t);
                add_edge_inc(edgeInc, f.b, f.c, f.a, t);
                add_edge_inc(edgeInc, f.c, f.a, f.b, t);
            }

            var edgeKeys = new List<long>(edgeInc.Keys);
            edgeKeys.Sort();

            // In Outward/Inward modes, if degenerate/sliver triangles were filtered out, verify that:
            //   (a) remaining valid faces are still winding-balanced (no broken edge adjacency), AND
            //   (b) all filtered invalid faces cancel in exact opposite-winding pairs (no broken crease or closed sliver shell).
            if ((Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) && validFaces < nt) {
                if (!edges_are_winding_balanced(edgeKeys, edgeInc) || has_uncancelled_invalid_faces(tris, faceValid)) {
                    fail(OffsetStatus.InvalidInput, "closed mesh contains degenerate or sliver triangles that break surface adjacency or drop a component");
                    return false;
                }
            }

            // In DoubleSided mode, refuse any uncancelled degenerate/sliver triangle (adjacent, bowtie-connected, or disjoint;
            // isolated coincident-vertex triangles were already skipped during input collection).
            if (Mode == OffsetModes.DoubleSided && validFaces < nt) {
                if (has_uncancelled_invalid_faces(tris, faceValid)) {
                    string kind = ExactMeshBoolean.IsWindingClosed(workMesh) ? "closed mesh" : "open sheet";
                    fail(OffsetStatus.InvalidInput, kind + " contains uncancelled degenerate or sliver triangles");
                    return false;
                }
            }

            // Canonicalize face normals across coplanar consistently-oriented manifold patches so rotated flat quads
            // share bit-identical offset planes and exact diagonal walls (avoiding 1-ulp coplanar normal drift).
            var patchId = canonicalize_coplanar_normals(nt, workVerts, tris, faceValid, faceNormal, edgeKeys, edgeInc);
            // the number of faces of the patch of each face (once, O(faces); #2062)
            var patchFaces = patch_face_counts(patchId);
            // the per-plane face rule (#2363): one shifted plane per offset plane, read by prisms, wedges and corners
            // mixed vertices: a vertex with a convex and a reflex edge, or a non-manifold edge (the corner polyhedron there meets wedges and prisms of several planes)
            BladeJoins blades = bladeJoinsOff || NoBladeJoinsForTests ? null : new BladeJoins();
            var mixedVert = new bool[nv];
            {
                var hasConvex = new bool[nv];
                var hasReflex = new bool[nv];
                foreach (long key in edgeKeys) {
                    var inc = edgeInc[key];
                    var e0 = inc[0];
                    if (inc.Count != 2 || !(e0.u == inc[1].v && e0.v == inc[1].u)) { mixedVert[e0.u] = true; mixedVert[e0.v] = true; continue; }
                    var e1 = inc[1];
                    if (is_same_offset_plane(patchId[e0.tri], faceNormal[e0.tri], patchId[e1.tri], faceNormal[e1.tri])) continue;
                    // (#2062) at a blade with a patch normal the wedges and corners along the patch lie on top of each other, and planes that differ by the spread of the patch cut each other into slivers
                    if (blades != null && blade_rim_direction(workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], faceNormal[e0.tri], faceNormal[e1.tri], MiterLimit, out _)) {
                        mixedVert[e0.u] = true; mixedVert[e0.v] = true;
                        blades.Used = true;
                    }
                    int orient = manifold_edge_orient(workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], workVerts[e1.opp], faceNormal[e0.tri], faceNormal[e1.tri]);
                    // (an exactly coplanar edge between two planes, a razor fold, marks nothing: it is neither convex nor reflex, and the patches it joins are shifted only through their other vertices)
                    if (orient < 0) { hasConvex[e0.u] = true; hasConvex[e0.v] = true; }
                    else if (orient > 0) { hasReflex[e0.u] = true; hasReflex[e0.v] = true; }
                }
                for (int v = 0; v < nv; ++v) if (hasConvex[v] && hasReflex[v]) mixedVert[v] = true;
            }
            var pplanes = new PatchPlanes(nt, workVerts, tris, faceValid, faceNormal, patchId, vertTris, dWork, PerPlaneFacesEnabled, mixedVert);
            PatchStageHook?.Invoke(new PatchStageInfo { Verts = workVerts, Tris = tris, Valid = faceValid, PatchId = patchId, Normal = faceNormal, Active = pplanes.Has, Spread = pplanes.Spread });

            // #1806: the Inward inset of an exactly convex solid is a convex polytope, computed directly; the general path below would build n
            // overlapping prisms and an arrangement that grows as n^3 at a needle tip.
            if (Mode == OffsetModes.Inward && ConvexInsetEnabled && validFaces == nt
                && try_convex_inset(workVerts, tris, faceNormal, patchId, edgeKeys, edgeInc, vertTris, workMesh, dWork, out DMesh3 convexRes, out bool convexEmpty)) {
                UsedConvexInset = true;
                PolyhedraCount = nt;
                res = convexEmpty ? null : convexRes;
                booleanRoundingClean = true;
                refWorkMesh = workMesh;
                refBoundaryEdges = null;
                return true;
            }

            // Pre-build vertex umbrella links & boundary rim edges BEFORE emitting edge wedges so asymmetric convex
            // edge wedges can clip against adjacent endpoint faces (preventing protrusions on hip roofs / asymmetric vertices).
            var vertTriAdj = new Dictionary<long, List<int>>(PairKeys.Comparer);
            var vertBoundaryEdges = Mode == OffsetModes.DoubleSided ? new List<(int tri, int otherVert, int oppVert)>[nv] : null;
            var boundaryEdgeSegs = Mode == OffsetModes.DoubleSided ? new List<(Vector3d a, Vector3d b)>() : null;
            var rimEdges = boundaryEdgeSegs != null ? new List<HalfEdgeInc>() : null;     // (in the order of the sorted keys: the planes of clip_at_near_rims do not depend on the hashing)
            var nonManifoldSectors = new List<NonManifoldSector>();
            var vertHasNonManifoldEdge = new bool[nv];

            bool hasOpenOrOddEdge = false;
            foreach (long key in edgeKeys) {
                var inc = edgeInc[key];
                if ((inc.Count & 1) != 0)
                    hasOpenOrOddEdge = true;
                if (inc.Count == 1 && vertBoundaryEdges != null) {
                    var e = inc[0];
                    add_boundary_edge(vertBoundaryEdges, e.u, e.tri, e.v, e.opp);
                    add_boundary_edge(vertBoundaryEdges, e.v, e.tri, e.u, e.opp);
                    boundaryEdgeSegs.Add((workVerts[e.u], workVerts[e.v]));
                    rimEdges.Add(e);
                } else if (inc.Count == 2) {
                    var e0 = inc[0];
                    var e1 = inc[1];
                    if (e0.u == e1.v && e0.v == e1.u) {
                        link_umbrella_tris(vertTriAdj, e0.u, e0.tri, e1.tri);
                        link_umbrella_tris(vertTriAdj, e0.v, e0.tri, e1.tri);
                    } else {
                        vertHasNonManifoldEdge[e0.u] = true;
                        vertHasNonManifoldEdge[e0.v] = true;
                    }
                } else if (inc.Count > 2) {
                    vertHasNonManifoldEdge[inc[0].u] = true;
                    vertHasNonManifoldEdge[inc[0].v] = true;
                    if ((inc.Count % 2) == 0) {
                        int uRef = inc[0].u < inc[0].v ? inc[0].u : inc[0].v;
                        int vRef = inc[0].u < inc[0].v ? inc[0].v : inc[0].u;
                        collect_nonmanifold_sectors(workVerts, faceNormal, uRef, vRef, inc, vertTriAdj, nonManifoldSectors);
                    }
                }
            }

            // Partition each vertex into edge-connected umbrellas and map (v, tri) -> umbrella index.
            var vertUmbrellas = new List<List<int>>[nv];
            var vertTriToUmb = new Dictionary<long, int>(PairKeys.Comparer);
            for (int v = 0; v < nv; ++v) {
                if (vertTris[v].Count == 0) continue;
                var umbs = partition_vertex_umbrellas(v, vertTris[v], vertTriAdj);
                vertUmbrellas[v] = umbs;
                for (int ui = 0; ui < umbs.Count; ++ui) {
                    var umb = umbs[ui];
                    for (int j = 0; j < umb.Count; ++j)
                        vertTriToUmb[vt_key(v, umb[j])] = ui;
                }
            }

            // Optional shared-wall bisector-cap cells with bit-exact wall cancellation (#2299, #2464) for closed
            // DoubleSided solids: replaces overlapping face prisms + edge wedges + vertex corners inside qualifying
            // smooth regions whose internal walls cancel bit-for-bit in CancelExactOppositeTriangles.
            // Open meshes (e.g. WaveSheet) and low-yield sharp/saddle meshes are excluded so this path never regresses.
            BisectorCapData bisectorCaps = null;
            if (BisectorCapsEnabled && Mode == OffsetModes.DoubleSided && !hasOpenOrOddEdge) {
                bisectorCaps = build_bisector_caps(workVerts, tris, faceValid, faceNormal, patchId, edgeInc,
                    vertTris, vertUmbrellas, vertTriToUmb, vertBoundaryEdges, dWork, MiterLimit, doPos, doNeg);
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (bisectorCaps != null && bisectorCaps.InteriorCoreVertCount == 0)
                    bisectorCaps = null;
                BisectorCapVertexCount = bisectorCaps != null ? bisectorCaps.InteriorCoreVertCount : 0;
            }

            CertifiedOctree certifiedOctree = null;
            if (allowOctreeDrop && OctreeCertifiedDropEnabled && bisectorCaps == null && !hasOpenOrOddEdge
                && (Mode == OffsetModes.Inward || (Mode == OffsetModes.Outward && OutwardOctreeDrop))) {
                certifiedOctree = build_certified_octree(workMesh, dWork, isOutward: Mode == OffsetModes.Outward);
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (Mode == OffsetModes.Inward && certifiedOctree != null && certifiedOctree.ProvedInwardEmpty) {
                    // Verify workMesh is a valid 0/1-winding solid (never bypass InsideOut or self-overlap resolution).
                    var pre = new_input_check(workMesh);
                    bool preOk = pre.Compute();
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during inward empty pre-check");
                        return false;
                    }
                    bool workInsideOut = (pre.InsideOutCellsOfInput != null && pre.InsideOutCellsOfInput[0] > 0) || pre.InsideOutUndecided > 0;
                    bool workOutside01 = pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0];
                    if (preOk && workInsideOut) {
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (preOk && workOutside01) {
                        double diagIn = safe_diag(workMesh.CachedBounds);
                        double rMax = Math.Min(1e-5, 0.05 * dWork / Math.Max(1.0, diagIn));
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, rMax, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                    }
                    if (preOk) {
                        OctreeProvedInwardEmpty = true;
                        PolyhedraCount = 0;
                        res = null;
                        booleanRoundingClean = true;
                        refWorkMesh = workMesh;
                        refBoundaryEdges = null;
                        return true;
                    }
                }
            }

            var combined = DMesh3.WithoutNormals();
            int polyCount = 0;
            bool nonPositivePolyhedron = false;
            bool trackProv = ArrangementProvenanceHook != null;
            List<byte> combinedKinds = trackProv ? new List<byte>(nt * 12) : null;
            List<int> cornerTriCounts = trackProv ? new List<int>(nv) : null;
            int prismPolyCount = 0, wedgePolyCount = 0, cornerPolyCount = 0, fillerPolyCount = 0;

            // 1. Per-triangle offset prisms (or shared-wall bisector-cap cells for core faces)
            //    with canonical per-edge diagonals so shared walls cancel bit-for-bit.
            // (#3278) DoubleSided of clean closed solids: each side keeps its own polyhedra, so that a corner tip that runs through the surface does not stand out on the other side (see the
            // boolean below). Open parts have no two sides: beside such solids their polyhedra go into a mesh of their own. Where the solids are not clean (they overlap, or the check ran out of
            // MaxPieces) everything goes into one mesh, whose plain union can keep such a tip
            bool twoSided = Mode == OffsetModes.DoubleSided && !plainUnionRun && solids != null && is_clean_solid(solids);
            exactShells = twoSided;
            if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
            bool isOpen(int tri) => openPart != null && openPart[tri];
            bool hasTwoSides(int tri) => twoSided && !isOpen(tri);
            for (int i = 0; i < nonManifoldSectors.Count; ++i)
                touchingSolids |= hasTwoSides(nonManifoldSectors[i].triA);
            DMesh3 combinedNeg = twoSided ? DMesh3.WithoutNormals() : combined;
            List<byte> combinedNegKinds = twoSided && trackProv ? new List<byte>() : combinedKinds;
            DMesh3 combinedOpen = twoSided && openPart != null ? DMesh3.WithoutNormals() : combined;
            List<byte> combinedOpenKinds = combinedOpen != combined && trackProv ? new List<byte>() : combinedKinds;
            DMesh3 posMesh(int tri) => isOpen(tri) ? combinedOpen : combined;
            DMesh3 negMesh(int tri) => isOpen(tri) ? combinedOpen : combinedNeg;

            for (int t = 0; t < nt; ++t) {
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (!faceValid[t]) continue;
                Index3i f = tris[t];
                if (bisectorCaps != null && bisectorCaps.IsCoreFace[t]) {
                    if (doPos) {
                        if (!emit_core_bisector_face_cell(combined, t, f, workVerts, faceNormal[t],
                            bisectorCaps.PosCaps, dWork, isPos: true, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit outward bisector offset cell for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                    if (doNeg) {
                        if (!emit_core_bisector_face_cell(combinedNeg, t, f, workVerts, faceNormal[t],
                            bisectorCaps.NegCaps, dWork, isPos: false, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit inward bisector offset cell for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                    if (!(bisectorCaps.IsMixedBorderVert[f.a] || bisectorCaps.IsMixedBorderVert[f.b] || bisectorCaps.IsMixedBorderVert[f.c]))
                        continue;
                    // (the cell is cut back at a vertex where only a part of the faces has cells: its prism as well, see IsMixedBorderVert)
                    BisectorBorderPrismCount++;
                }

                Vector3d a = workVerts[f.a], b = workVerts[f.b], c = workVerts[f.c];
                Vector3d off = dWork * faceNormal[t];
                Vector3d aT = a + off, bT = b + off, cT = c + off, aB = a - off, bB = b - off, cB = c - off;
                if (pplanes.Has(patchId[t])) {
                    Vector3d n = faceNormal[t]; int pq = patchId[t];
                    aT = pplanes.Shift(a, n, pq, 1, dWork); bT = pplanes.Shift(b, n, pq, 1, dWork); cT = pplanes.Shift(c, n, pq, 1, dWork);
                    aB = pplanes.Shift(a, n, pq, -1, dWork); bB = pplanes.Shift(b, n, pq, -1, dWork); cB = pplanes.Shift(c, n, pq, -1, dWork);
                }
                if (doPos) {
                    if (certifiedOctree != null && try_drop_positive_prism_by_octree(certifiedOctree, a, b, c, aT, bT, cT, f.a, f.b, f.c, faceNormal[t])) {
                        OctreeDroppedPrisms++;
                    } else {
                        if (!append_prism(posMesh(t), a, b, c, aT, bT, cT, f.a, f.b, f.c, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit outward offset prism for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                }
                if (doNeg) {
                    if (certifiedOctree != null && try_drop_positive_prism_by_octree(certifiedOctree, aB, bB, cB, a, b, c, f.a, f.b, f.c, faceNormal[t])) {
                        OctreeDroppedPrisms++;
                    } else {
                        if (!append_prism(negMesh(t), aB, bB, cB, a, b, c, f.a, f.b, f.c, ref nonPositivePolyhedron)) {
                            fail(OffsetStatus.Failed, "failed to emit inward offset prism for a valid face");
                            return false;
                        }
                        polyCount++;
                    }
                }
            }
            if (trackProv) {
                prismPolyCount = polyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.Prism);
            }

            var vertPosConvexEdges = doPos ? new List<ConvexEdgeInfo>[nv] : null;
            var vertNegConvexEdges = doNeg ? new List<ConvexEdgeInfo>[nv] : null;
            var vertPosHasReflex = doPos ? new bool[nv] : null;
            var vertNegHasReflex = doNeg ? new bool[nv] : null;

            // The wedges are planned in a first pass (nothing is emitted: the cap polygons and clip planes of each wedge are collected) and emitted in the second: a clip plane that
            // splits the end cap of a wedge also clips the wedges that share that cap (#2579, see WedgeClipBook)
            var wedgeBook = new WedgeClipBook { Blades = blades };
            for (int wedgePass = 0; wedgePass < 2; ++wedgePass) {
                wedgeBook.Collecting = wedgePass == 0;
                // 2a. Manifold convex edge wedges (clipped against endpoint umbrella faces if an asymmetric corner would protrude).
                foreach (long key in edgeKeys) {
                    if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                    var inc = edgeInc[key];
                    if (inc.Count != 2)
                        continue;
                    var e0 = inc[0];
                    var e1 = inc[1];
                    WedgeEnds endsA = null, endsB = null, endsC = null;
                    if (!(e0.u == e1.v && e0.v == e1.u))
                        continue;
                    if (is_same_offset_plane(patchId[e0.tri], faceNormal[e0.tri], patchId[e1.tri], faceNormal[e1.tri])) {
                        int flatOrient = ExactPredicates.Orient3d(
                            workVerts[e0.u], workVerts[e0.v], workVerts[e0.opp], workVerts[e1.opp]);
                        if (flatOrient > 0 && doPos) {
                            vertPosHasReflex[e0.u] = true;
                            vertPosHasReflex[e0.v] = true;
                        } else if (flatOrient < 0 && doNeg) {
                            vertNegHasReflex[e0.u] = true;
                            vertNegHasReflex[e0.v] = true;
                        }
                        continue;
                    }

                    if (bisectorCaps != null && bisectorCaps.IsCoreFace[e0.tri] && bisectorCaps.IsCoreFace[e1.tri]) {
                        if (!(bisectorCaps.IsMixedBorderVert[e0.u] || bisectorCaps.IsMixedBorderVert[e0.v]))
                            continue;       // (the cells of the two faces cover the wedge)
                        BisectorBorderWedgeCount++;
                    }

                    Vector3d pa = workVerts[e0.u], pb = workVerts[e0.v], pc0 = workVerts[e0.opp], pc1 = workVerts[e1.opp];
                    int orient = manifold_edge_orient(pa, pb, pc0, pc1, faceNormal[e0.tri], faceNormal[e1.tri]);

                    if (orient == 0) {
                        // Exact 180-degree razor fold (opposing coplanar faces sharing a crease edge).
                        if (faceNormal[e0.tri].Dot(faceNormal[e1.tri]) < -0.5) {
                            // (one wedge fills the fold for both sides, unless each side keeps its own polyhedra (#3278))
                            if (doPos && doNeg && !hasTwoSides(e0.tri)) {
                                vertNegHasReflex[e0.u] = true;
                                vertNegHasReflex[e0.v] = true;
                            }
                            if (doPos && emit_edge_wedge(posMesh(e0.tri), pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                                dWork, MiterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                                out var bevelPos, out var profPos, out bool clippedPos, ref nonPositivePolyhedron, patchId, pplanes, endsA = new WedgeEnds(), book: wedgeBook)) {
                                polyCount++;
                                record_vertex_convex_edge(vertPosConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPos, partnerNormal: null, profPos, clippedPos, endsA);
                            }
                            if (doNeg && (!doPos || hasTwoSides(e0.tri)) && emit_edge_wedge(negMesh(e0.tri), pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                                dWork, MiterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                                out var bevelNeg, out var profNeg, out bool clippedNeg, ref nonPositivePolyhedron, patchId, pplanes, endsB = new WedgeEnds(), book: wedgeBook)) {
                                polyCount++;
                                record_vertex_convex_edge(vertNegConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelNeg, partnerNormal: null, profNeg, clippedNeg, endsB);
                            }
                        } else {
                            if (doPos) { vertPosHasReflex[e0.u] = true; vertPosHasReflex[e0.v] = true; }
                            if (doNeg) { vertNegHasReflex[e0.u] = true; vertNegHasReflex[e0.v] = true; }
                        }
                        continue;
                    }

                    if (orient < 0) {
                        if (doNeg) { vertNegHasReflex[e0.u] = true; vertNegHasReflex[e0.v] = true; }
                        bool droppedWedge = false;
                        if (doPos && emit_edge_wedge(posMesh(e0.tri), pa, pb, e0.u, e0.v, pc0, faceNormal[e0.tri], faceNormal[e1.tri],
                            dWork, MiterLimit, isNegSide: false, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                            out var bevelPlane, out var profileWorkOffsets, out bool wasEndpointClipped, ref nonPositivePolyhedron, patchId, pplanes, endsC = new WedgeEnds(), book: wedgeBook,
                            dropOctree: certifiedOctree, droppedByOctree: out droppedWedge)) {
                            if (droppedWedge) OctreeDroppedWedges++;
                            else polyCount++;
                            record_vertex_convex_edge(vertPosConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPlane, partnerNormal: null, profileWorkOffsets, wasEndpointClipped, endsC);
                        }
                    } else {
                        if (doPos) { vertPosHasReflex[e0.u] = true; vertPosHasReflex[e0.v] = true; }
                        bool droppedWedge = false;
                        if (doNeg && emit_edge_wedge(negMesh(e0.tri), pb, pa, e0.v, e0.u, pc0, -faceNormal[e0.tri], -faceNormal[e1.tri],
                            dWork, MiterLimit, isNegSide: true, e0.tri, e1.tri, vertUmbrellas, vertTriToUmb, faceNormal,
                            out var bevelPlane, out var profileWorkOffsets, out bool wasEndpointClipped, ref nonPositivePolyhedron, patchId, pplanes, endsC = new WedgeEnds(), book: wedgeBook,
                            dropOctree: certifiedOctree, droppedByOctree: out droppedWedge)) {
                            if (droppedWedge) OctreeDroppedWedges++;
                            else polyCount++;
                            record_vertex_convex_edge(vertNegConvexEdges, e0.u, e0.v, e0.tri, e1.tri, bevelPlane, partnerNormal: null, profileWorkOffsets, wasEndpointClipped, endsC);
                        }
                    }
                }

                // 2b. Non-manifold edge sectors: > pi interior on -n (Inward), > pi exterior on +n (DoubleSided), and in Outward mode the material sectors < pi, each the
                // convex edge of its own solid (#1956: the union of the offsets of the solids; no wedge across a gap between two solids).
                for (int si = 0; si < nonManifoldSectors.Count; ++si) {
                    if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                    var s = nonManifoldSectors[si];
                    if (is_same_offset_plane(patchId[s.triA], faceNormal[s.triA], patchId[s.triB], faceNormal[s.triB]))
                        continue;
                    if (s.ownConvex) {
                        // Outward: the offset of the input is the union of the offsets of its solids (also where solids touch along an edge): each
                        // material sector of less than pi has the miter wedge of its own two faces, as a manifold convex edge
                        if (Mode == OffsetModes.Outward && doPos
                            && emit_edge_wedge(posMesh(s.triA), workVerts[s.uRef], workVerts[s.vRef], s.uRef, s.vRef, workVerts[s.oppA],
                                faceNormal[s.triA], faceNormal[s.triB], dWork, MiterLimit, isNegSide: false, s.triA, s.triB,
                                vertUmbrellas, vertTriToUmb, faceNormal, out var ownBevel, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            record_vertex_convex_edge(vertPosConvexEdges, s.uRef, s.vRef, s.triA, s.triB, ownBevel, partnerNormal: null);
                        }
                        continue;
                    }
                    // (Outward: no wedge across the gap between two solids, that is the offset of the solids merged, not their union)
                    if (s.isExterior && doPos && Mode != OffsetModes.Outward) {
                        if (emit_edge_wedge(posMesh(s.triA), workVerts[s.uRef], workVerts[s.vRef], s.uRef, s.vRef, workVerts[s.oppA],
                            faceNormal[s.triA], faceNormal[s.triB], dWork, MiterLimit, isNegSide: false, s.triA, s.triB,
                            vertUmbrellas, vertTriToUmb, faceNormal, out var bevelPlane, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            // Record partner face normals so neither touching shell's corner overshoots the cross-shell wedge.
                            record_vertex_convex_edge(vertPosConvexEdges, s.uRef, s.vRef, s.triA, s.triB, bevelPlane,
                                partnerNormal: (faceNormal[s.triA], faceNormal[s.triB]));
                        }
                    } else if (!s.isExterior && doNeg) {
                        if (emit_edge_wedge(negMesh(s.triA), workVerts[s.vRef], workVerts[s.uRef], s.vRef, s.uRef, workVerts[s.oppA],
                            -faceNormal[s.triA], -faceNormal[s.triB], dWork, MiterLimit, isNegSide: true, s.triA, s.triB,
                            vertUmbrellas, vertTriToUmb, faceNormal, out var bevelPlane, ref nonPositivePolyhedron, patchId, pplanes, book: wedgeBook)) {
                            polyCount++;
                            record_vertex_convex_edge(vertNegConvexEdges, s.uRef, s.vRef, s.triA, s.triB, bevelPlane,
                                partnerNormal: (-faceNormal[s.triA], -faceNormal[s.triB]));
                        }
                    }
                }
                if (wedgePass == 0) {
                    wedgeBook.Propagate();
                    taperedWedges = wedgeBook.HasTapers;
                }
            }
            if (trackProv) {
                wedgePolyCount = polyCount - prismPolyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.Wedge);
            }

            bool[] vertOnNonPlanarPatch = (ConvexC1CornersEnabled && bisectorCaps == null)
                ? compute_c1_non_planar_patch_verts(nv, workVerts, tris, faceNormal, patchId, patchFaces, convexNoiseWork)
                : null;

            int cutBackCorners = 0, tipCuts = 0;
            thinRimCornerLost = false;
            // 3. Per-(vertex, umbrella) mitered convex corner polyhedra: strictly convex interior Tier-1 vertices use
            //    C1 Voronoi-cone cells with exact W(e) end-cap matching (unsnapSlab == 0), failing closed to legacy;
            //    all other non-#2424 corners stay on emit_vertex_corner_clipped.
            // the offset of an open sheet ends flat at the rim, so near a rim it does not contain the ball around a vertex that the cells of append_flat_vertex_cells fill
            SegmentBvh rimBvh = boundaryEdgeSegs != null && boundaryEdgeSegs.Count > 0 ? new SegmentBvh(boundaryEdgeSegs) : null;
            OpenRims openRims = rimEdges != null ? new OpenRims(rimEdges, tris, nv) : null;
            bool flatVertexCellsAllowed(int v) => FlatVertexCellsEnabled && (rimBvh == null || rimBvh.MinDistanceSquared(workVerts[v]) > FlatVertexRimClearance * FlatVertexRimClearance * dWork * dWork);
            var planesAt = SpikeCutsEnabled ? new OffsetPlanesAt(workMesh, workVerts, tris, faceNormal, patchId, pplanes, dWork) : null;
            for (int v = 0; v < nv; ++v) {
                if (is_cancelled()) { fail(OffsetStatus.Cancelled, "cancelled"); return false; }
                if (bisectorCaps != null && bisectorCaps.IsInteriorCoreVert[v])
                    continue;
                var umbrellas = vertUmbrellas[v];
                if (umbrellas == null)
                    continue;

                var bndAtV = vertBoundaryEdges != null ? vertBoundaryEdges[v] : null;
                bool c1VertEligible = ConvexC1CornersEnabled && bisectorCaps == null && umbrellas.Count == 1
                    && !vertHasNonManifoldEdge[v] && (bndAtV == null || bndAtV.Count == 0)
                    && !vertOnNonPlanarPatch[v];
                for (int u = 0; u < umbrellas.Count; ++u) {
                    var umb = umbrellas[u];
                    if (umb.Count < 3)
                        continue;

                    var umbSet = new HashSet<int>(umb);
                    bool open = isOpen(umb[0]), shell = Mode == OffsetModes.DoubleSided && !hasTwoSides(umb[0]);
                    DMesh3 cornerPos = posMesh(umb[0]), cornerNeg = negMesh(umb[0]);
                    List<byte> cornerPosKinds = open ? combinedOpenKinds : combinedKinds, cornerNegKinds = open ? combinedOpenKinds : combinedNegKinds;
                    List<(Vector3d n, double rhs)> posExtraPlanes = null, negExtraPlanes = null;
                    int convexPos = doPos ? collect_umbrella_convex_edges(vertPosConvexEdges[v], umbSet, out posExtraPlanes) : 0;
                    if ((convexPos == 1 || (convexPos > 1 && on_two_planes(umb, faceNormal, patchId))) && flatVertexCellsAllowed(v)) {
                        int cells = append_flat_vertex_cells(cornerPos, v, umb, workVerts, tris, faceNormal, patchId, +1.0, dWork, pplanes, vertPosConvexEdges[v], cornerTriCounts, ref FlatVertexCellReach);
                        polyCount += cells;
                        if (trackProv) fill_kinds_to(cornerPosKinds, cornerPos.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                        FlatVertexCellCount += cells;
                    }
                    if (convexPos >= 2) {
                        int preTri = cornerPos.MaxTriangleID;
                        bool droppedCorner = false;
                        bool c1Ok = c1VertEligible && !vertPosHasReflex[v]
                            && try_emit_c1_convex_corner(cornerPos, v, umb, umbSet, workVerts, tris, faceNormal, patchId,
                                edgeInc, +1.0, vertPosConvexEdges[v], posExtraPlanes, dWork, MiterLimit, cornerPosKinds, pplanes,
                                certifiedOctree, out droppedCorner);
                        if (c1Ok) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                ConvexC1CornerCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerPos.MaxTriangleID - preTri);
                            }
                        } else if (emit_vertex_corner_clipped(cornerPos, v, umb, umbSet, workVerts, tris, faceNormal, patchId, +1.0,
                            posExtraPlanes, bndAtV, dWork, MiterLimit, ref nonPositivePolyhedron, cornerPosKinds, pplanes,
                            certifiedOctree, out droppedCorner, edgeInc, ref cutBackCorners, ref tipCuts, sheetTipFactor, shell: shell, openSheet: open && !plainUnionRun, blades: blades, bladeEdges: vertPosConvexEdges[v], rims: openRims, surface: planesAt)) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                if (c1VertEligible && !vertPosHasReflex[v])
                                    ConvexC1FallbackCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerPos.MaxTriangleID - preTri);
                            }
                        } else if (thin_rim_corner_lost(vertPosConvexEdges[v], v, umbSet, workVerts, faceNormal, patchFaces))
                            thinRimCornerLost = true;
                    }
                    int convexNeg = doNeg ? collect_umbrella_convex_edges(vertNegConvexEdges[v], umbSet, out negExtraPlanes) : 0;
                    if ((convexNeg == 1 || (convexNeg > 1 && on_two_planes(umb, faceNormal, patchId))) && flatVertexCellsAllowed(v)) {
                        int cells = append_flat_vertex_cells(cornerNeg, v, umb, workVerts, tris, faceNormal, patchId, -1.0, dWork, pplanes, vertNegConvexEdges[v], cornerTriCounts, ref FlatVertexCellReach);
                        polyCount += cells;
                        if (trackProv) fill_kinds_to(cornerNegKinds, cornerNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                        FlatVertexCellCount += cells;
                    }
                    if (convexNeg >= 2) {
                        int preTri = cornerNeg.MaxTriangleID;
                        bool droppedCorner = false;
                        bool c1Ok = c1VertEligible && !vertNegHasReflex[v]
                            && try_emit_c1_convex_corner(cornerNeg, v, umb, umbSet, workVerts, tris, faceNormal, patchId,
                                edgeInc, -1.0, vertNegConvexEdges[v], negExtraPlanes, dWork, MiterLimit, cornerNegKinds, pplanes,
                                certifiedOctree, out droppedCorner);
                        if (c1Ok) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                ConvexC1CornerCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerNeg.MaxTriangleID - preTri);
                            }
                        } else if (emit_vertex_corner_clipped(cornerNeg, v, umb, umbSet, workVerts, tris, faceNormal, patchId, -1.0,
                            negExtraPlanes, bndAtV, dWork, MiterLimit, ref nonPositivePolyhedron, cornerNegKinds, pplanes,
                            certifiedOctree, out droppedCorner, edgeInc, ref cutBackCorners, ref tipCuts, sheetTipFactor, shell: shell, openSheet: open && !plainUnionRun, blades: blades, bladeEdges: vertNegConvexEdges[v], rims: openRims, surface: planesAt)) {
                            if (droppedCorner) {
                                OctreeDroppedCorners++;
                            } else {
                                if (c1VertEligible && !vertNegHasReflex[v])
                                    ConvexC1FallbackCount++;
                                polyCount++;
                                if (trackProv) cornerTriCounts.Add(cornerNeg.MaxTriangleID - preTri);
                            }
                        } else if (thin_rim_corner_lost(vertNegConvexEdges[v], v, umbSet, workVerts, faceNormal, patchFaces))
                            thinRimCornerLost = true;
                    }
                }
            }
            CutBackCornerCount = cutBackCorners;
            SpikeCutCornerCount = planesAt != null ? planesAt.CutCorners : 0;
            sheetTipCuts = tipCuts;
            bladeJoinsUsed |= blades != null && blades.Used;
            if (trackProv) {
                cornerPolyCount = polyCount - prismPolyCount - wedgePolyCount;
                fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                fill_kinds_to(combinedNegKinds, combinedNeg.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
                fill_kinds_to(combinedOpenKinds, combinedOpen.MaxTriangleID, (byte)OffsetPrimitiveKind.CornerOuter);
            }
            if (certifiedOctree != null && (OctreeDroppedPrisms > 0 || OctreeDroppedWedges > 0 || OctreeDroppedCorners > 0)) {
                if (thinRimCornerLost) {
                    // Never emit 0.992*d cuboid fillers over a missing thin-blade rim corner (#2062), which could
                    // hide the notch from the verification or expose a grid cuboid stub: fall back cleanly to the un-dropped path.
                    OctreeFellBackThinRim = true;
                    return compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap,
                        out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges, allowOctreeDrop: false);
                }
                int fillerBoxes = emit_used_octree_cuboids(combined, certifiedOctree);
                if (Mode == OffsetModes.Outward && (long)OctreeMinDropsPerFiller * fillerBoxes > (long)OctreeDroppedPrisms + OctreeDroppedWedges + OctreeDroppedCorners) {
                    // The fillers would cost more than the drops save: take the un-dropped path.
                    OctreeFellBackNoBenefit = true;
                    return compute_in_work_frame(workVerts, tris, dWork, resolvedSelfOverlap,
                        out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges, allowOctreeDrop: false);
                }
                OctreeFillerBoxes = fillerBoxes;
                fillerPolyCount = fillerBoxes;
                polyCount += fillerBoxes;
                if (trackProv)
                    fill_kinds_to(combinedKinds, combined.MaxTriangleID, (byte)OffsetPrimitiveKind.OctreeFiller);
            }

            if (combinedOpen != combined) {
                append_open_polyhedra(combined, combinedKinds, combinedOpen, combinedOpenKinds, null);
                append_open_polyhedra(combinedNeg, combinedNegKinds, combinedOpen, combinedOpenKinds, solidBounds);
            }
            PolyhedraCount = polyCount;
            PolyhedraHook?.Invoke(combined, twoSided ? 1 : 0);
            if (twoSided)
                PolyhedraHook?.Invoke(combinedNeg, -1);
            if (ExtraComponentForTests != null)
                MeshEditor.Append(combined, ExtraComponentForTests);
            if (combined.TriangleCount == 0) {
                fail(OffsetStatus.Failed, "no valid offset polyhedra were produced");
                return false;
            }

            // Tie SafeRounding's maximum displacement to dWork (<= 5% of dWork, capped at default 1e-5 of diagonal)
            // so rounding repair at small d can never move the surface by multiples of d.
            AxisAlignedBox3d boolBounds = combined.CachedBounds;
            if (Mode != OffsetModes.DoubleSided)
                boolBounds.Contain(workMesh.CachedBounds);
            if (twoSided)   // (the plain union holds the polyhedra of both sides: the same bounds and the same displacement limit)
                boolBounds.Contain(combinedNeg.CachedBounds);
            double diagWork = safe_diag(boolBounds);
            double roundingMaxDisp = Math.Min(1e-5, 0.05 * dWork / Math.Max(1.0, diagWork));
            // relative to the input's diagonal (not the boolean's, which includes the offset polyhedra), so that "d >= 1e-4 of the diagonal keeps
            // the default" holds for the diagonal the user sees
            double diagInputWork = safe_diag(workMesh.CachedBounds);
            double roundingDegArea = smallOffsetFallback ? rounding_degenerate_area(dWork, diagInputWork) : CleanDegenerateArea;
            offsetRatio = dWork / diagInputWork;

            // 4. Exact 2-chain shared-wall cancellation (#2114 Approach A) + exact arrangement/winding boolean.
            //    Every emitted polyhedron P_i whose faces are strictly outward-oriented about its interior centroid
            //    satisfies w(P_i) in {0, 1} everywhere (so w(C) = sum w(P_i) >= 0). By linearity of winding numbers on
            //    PWN 2-cycles (Jacobson et al. 2013; Zhou et al. 2016), removing pairs of triangles with bit-identical
            //    exact vertex coordinates and opposite orientation leaves w(x) unchanged everywhere.
            //    - Outward: x in M U (U P_i) iff w(M) + w(C) >= 1 holds iff w(M) in {0, 1} and w(C) >= 0 everywhere.
            //      If any emitted polyhedron failed the strict positive-orientation check (nonPositivePolyhedron),
            //      fall back directly to the two-mesh Union(workMesh, combined). Otherwise pre-check workMesh alone
            //      (skipping output assembly/rounding): refuse InsideOut directly, jump straight to self-overlap
            //      resolution on WindingOutsideZeroOne (avoiding a wasted two-mesh union), or if clean cancel across
            //      workMesh + combined into a single unwelded 2-cycle (keeping an empty second operand so nm = 2 keeps
            //      the cell graph active). A pre-check above MaxPieces refuses the offset (the boolean below
            //      contains the input too); any other pre-check failure falls back unchanged.
            //    - Inward: keep workMesh as operand 0 of Difference(workMesh, cancelled) and cancel only within combined.
            //    - DoubleSided: cancel within combined alone (shared walls and opposite +/-n prism bottoms).
            bool usedSingleMeshOutward = false;
            int cancelledPairs = 0;
            DeepOverlapsCubed = 0;
            BoxOverlapsCubed = LeaveOutCoveredLines ? box_overlaps_cubed(twoSided ? appended(combined, combinedNeg) : combined, out DeepOverlapsCubed) : 0;
            UsedCoveredLines = LeaveOutCoveredLines && (BoxOverlapsCubed >= (double)MinBoxOverlaps * MinBoxOverlaps * MinBoxOverlaps || DeepOverlapsCubed >= MaxDeepOverlaps);
            // (#3278) set where both surfaces of the shell are computed apart: booleanOp gives the outer one, innerOp the inner one
            ExactMeshBoolean innerOp = null;
            Action surfaces_apart = null;
            void leave_out_covered(ExactMeshBoolean op, DMesh3 covers, OffsetModes surface)
            {
                op.CoverMesh = covers;
                op.CoverMinCrossings = MinCrossings;
                op.CoverMaxCrossings = MaxCrossings;
                op.CoversMayBeNegative = nonPositivePolyhedron;
                // (at an open rim the offset ends flat, nearer than the distance)
                if (CoreFraction > 0 && hasOpenOrOddEdge == false)
                    use_core(op, workMesh, covers, dWork, surface);
            }
            ExactMeshBoolean booleanOp = null;
            byte[] provMesh0Kinds = null;
            byte[] provMesh1Kinds = null;
            byte[] workMeshKinds = trackProv ? new byte[workMesh.MaxTriangleID] : null;
            byte[] combinedKindsArr = trackProv ? combinedKinds.ToArray() : null;
            if (Mode == OffsetModes.Outward) {
                if (nonPositivePolyhedron) {
                    NonPositivePolyhedronFallback = true;
                    OutwardPreCheckFellBack = true;
                    if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                    booleanOp = track_boolean(new ExactMeshBoolean(workMesh, combined, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                        SafeRounding = SafeRounding,
                        StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                        RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                        RoundingDegenerateArea = roundingDegArea,
                        AllowOpenMeshes = false,
                        CountInsideOutCells = true,
                        MaxPieces = MaxPieces,
                        CellGraphMinMeshes = CellGraphMinMeshes,
                        CellGraphMinPatches = CellGraphMinPatches,
                        Cancellation = Cancellation
                    });
                } else {
                    var pre = new_input_check(workMesh);
                    bool preOk = pre.Compute();
                    OutwardPreCheckHook?.Invoke(pre);
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during input winding pre-check");
                        return false;
                    }
                    if (!preOk && pre.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                        OutwardPreCheckFellBack = true;
                        fail_budget(pre);
                        return false;
                    }
                    bool workInsideOut = (pre.InsideOutCellsOfInput != null && pre.InsideOutCellsOfInput[0] > 0) || pre.InsideOutUndecided > 0;
                    bool workOutside01 = pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0];
                    if (preOk && workInsideOut) {
                        OutwardPreCheckFellBack = true;
                        OutwardDirectPreCheckExit = true;
                        UsedCellGraph = pre.UsedCellGraph;
                        BooleanPatches = pre.Patches;
                        BooleanPieces = pre.Counts.TryGetValue("pieces", out long prePieces) ? prePieces : 0;
                        BooleanCoplanarTests = pre.Counts.TryGetValue("coplanar_tests", out long preCop) ? preCop : 0;
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (preOk && workOutside01) {
                        OutwardPreCheckFellBack = true;
                        OutwardDirectPreCheckExit = true;
                        UsedCellGraph = pre.UsedCellGraph;
                        BooleanPatches = pre.Patches;
                        BooleanPieces = pre.Counts.TryGetValue("pieces", out long prePieces) ? prePieces : 0;
                        BooleanCoplanarTests = pre.Counts.TryGetValue("coplanar_tests", out long preCop) ? preCop : 0;
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                    }
                    if (preOk) {
                        List<byte> outKinds = trackProv ? new List<byte>() : null;
                        DMesh3 cancelled = trackProv
                            ? CancelExactOppositeTriangles(workMesh, combined, out cancelledPairs, workMeshKinds, combinedKindsArr, outKinds)
                            : CancelExactOppositeTriangles(workMesh, combined, out cancelledPairs);
                        if (trackProv) provMesh0Kinds = outKinds.ToArray();
                        usedSingleMeshOutward = true;
                        booleanOp = track_boolean(new ExactMeshBoolean(cancelled, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                            SafeRounding = SafeRounding,
                            StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                            RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                            RoundingDegenerateArea = roundingDegArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = false,
                            MaxPieces = MaxPieces,
                            CellGraphMinMeshes = CellGraphMinMeshes,
                            CellGraphMinPatches = CellGraphMinPatches,
                            Cancellation = Cancellation
                        });
                    } else {
                        OutwardPreCheckFellBack = true;
                        if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = combinedKindsArr; }
                        booleanOp = track_boolean(new ExactMeshBoolean(workMesh, combined, ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                            SafeRounding = SafeRounding,
                            StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                            RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                            RoundingDegenerateArea = roundingDegArea,
                            AllowOpenMeshes = false,
                            CountInsideOutCells = true,
                            MaxPieces = MaxPieces,
                            CellGraphMinMeshes = CellGraphMinMeshes,
                            CellGraphMinPatches = CellGraphMinPatches,
                            Cancellation = Cancellation
                        });
                    }
                }
            } else if (Mode == OffsetModes.Inward) {
                List<byte> outKinds = trackProv ? new List<byte>() : null;
                DMesh3 cancelled = trackProv
                    ? CancelExactOppositeTriangles(null, combined, out cancelledPairs, null, combinedKindsArr, outKinds)
                    : CancelExactOppositeTriangles(null, combined, out cancelledPairs);
                if (trackProv) { provMesh0Kinds = workMeshKinds; provMesh1Kinds = outKinds.ToArray(); }
                booleanOp = track_boolean(new ExactMeshBoolean(workMesh, cancelled, ExactMeshBoolean.Operations.Difference) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    CountInsideOutCells = true,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
            } else if (twoSided) {
                // (#3278) the shell is Outward minus Inward: X = M + (polyhedra outside) has winding >= 1 in the outward offset, Y = M - (polyhedra inside) has winding >= 1 in
                // the inward one (M is 0 or 1, the polyhedra are >= 0). In a plain union the part of a corner that lies on the other side of M would stay.
                // The polyhedra S of open parts are in both: X = M + C_out + S, Y = M - C_in - S. Outside M, Y <= 0 and X - Y is C_out or S; inside, Y >= 1 exactly where neither C_in nor S is
                List<byte> xKinds = trackProv ? new List<byte>() : null, yKinds = trackProv ? new List<byte>() : null;
                byte[] solidsKinds = trackProv ? new byte[solids.MaxTriangleID] : null;   // (as workMeshKinds)
                ExactMeshBoolean shell_boolean(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations operation) => track_boolean(new ExactMeshBoolean(a, b, operation) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    CullOutsideA = false,   // (a culled triangle switches the cell graph off, which costs far more here: 101954 took 1.5 times as long)
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                    AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
                DMesh3 polyhedraInside = UsedCoveredLines ? new DMesh3(combinedNeg) : null;
                combinedNeg.ReverseOrientation(false);
                DMesh3 outer = CancelExactOppositeTriangles(solids, combined, out cancelledPairs, solidsKinds, combinedKindsArr, xKinds);
                DMesh3 inner = CancelExactOppositeTriangles(solids, combinedNeg, out int cancelledInner, solidsKinds, trackProv ? combinedNegKinds.ToArray() : null, yKinds);
                cancelledPairs += cancelledInner;
                if (trackProv) { provMesh0Kinds = xKinds.ToArray(); provMesh1Kinds = yKinds.ToArray(); }
                booleanOp = shell_boolean(outer, inner, ExactMeshBoolean.Operations.Difference);
                if (UsedCoveredLines) {
                    // Where covered cut lines are left out (docs/internal/design/MITERED_COVERED_CUT_LINES.md) the two surfaces of the shell come from two booleans: X >= 1 is Outward, and M without
                    // the polyhedra inside and S is Inward. The covers are sound for each of them, but not for X - Y: a corner of C_out that runs through M covers a part of the inner surface,
                    // so that boolean is only asked whether they pay. The outer surface lies outside M and the inner one inside, both about d away from it, so they do not meet
                    booleanOp.OnlyAskCovers = true;
                    surfaces_apart = () => {
                        booleanOp = shell_boolean(outer, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union);
                        if (trackProv)
                            booleanOp.KeepArrangementTouch = true;
                        innerOp = shell_boolean(solids, CancelExactOppositeTriangles(null, polyhedraInside, out _), ExactMeshBoolean.Operations.Difference);
                        // (the shell is judged as a whole, and the inner surface is smaller than the outer one, with a far sheet much smaller)
                        innerOp.RoundingDegenerateDiagonal = safe_diag(outer.CachedBounds);
                        leave_out_covered(booleanOp, combined, OffsetModes.Outward);
                        leave_out_covered(innerOp, polyhedraInside, OffsetModes.Inward);
                        provMesh1Kinds = null;
                    };
                    leave_out_covered(booleanOp, appended(combined, polyhedraInside), OffsetModes.DoubleSided);
                }
            } else {
                List<byte> outKinds = trackProv ? new List<byte>() : null;
                DMesh3 cancelled = trackProv
                    ? CancelExactOppositeTriangles(null, combined, out cancelledPairs, null, combinedKindsArr, outKinds)
                    : CancelExactOppositeTriangles(null, combined, out cancelledPairs);
                if (trackProv) provMesh0Kinds = outKinds.ToArray();
                booleanOp = track_boolean(new ExactMeshBoolean(cancelled, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                    SafeRounding = SafeRounding,
                    StrictRounding = SafeRounding,
                        AcceptThinRemovedThickness = accept_thin_bound(dWork),
                    RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                    RoundingDegenerateArea = roundingDegArea,
                    AllowOpenMeshes = false,
                    MaxPieces = MaxPieces,
                    CellGraphMinMeshes = CellGraphMinMeshes,
                    CellGraphMinPatches = CellGraphMinPatches,
                    Cancellation = Cancellation
                });
            }

            CancelledTrianglePairs = cancelledPairs;
            if (UsedCoveredLines) {
                bool inputChecked = true;
                if (Mode == OffsetModes.Inward || (Mode == OffsetModes.Outward && usedSingleMeshOutward == false)) {
                    // (Outward in one mesh: checked above.) The boolean below no longer sees every cell of the input, so its winding numbers are checked alone
                    ExactMeshBoolean pre = new_input_check(workMesh);
                    inputChecked = pre.Compute();
                    if (inputChecked == false && pre.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                        fail(OffsetStatus.Cancelled, "cancelled during input winding pre-check");
                        return false;
                    }
                    if (inputChecked == false && pre.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                        fail_budget(pre);
                        return false;
                    }
                    if (inputChecked && (pre.InsideOutCellsOfInput[0] > 0 || pre.InsideOutUndecided > 0)) {
                        fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                        return false;
                    }
                    if (inputChecked && pre.WindingOutsideZeroOneOfInput != null && pre.WindingOutsideZeroOneOfInput[0])
                        return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                            out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
                }
                if (inputChecked && !twoSided)
                    leave_out_covered(booleanOp, combined, Mode);
            }
            if (trackProv)
                booleanOp.KeepArrangementTouch = true;
            PiecesStageHook?.Invoke(workMesh, combined);
            bool booleanOk = run_boolean(booleanOp, workMesh, dWork);
            if (!booleanOk && surfaces_apart != null && booleanOp.UsedCovers) {
                surfaces_apart();
                booleanOk = run_boolean(booleanOp, workMesh, dWork);
            }
            CoreCulled = booleanOp.CoreCulled;
            CoreFellBack = booleanOp.CoreFellBack;
            if (trackProv) {
                ArrangementProvenanceHook(new ArrangementProvenanceSnapshot {
                    Boolean = booleanOp,
                    Mesh0Kinds = provMesh0Kinds,
                    Mesh1Kinds = provMesh1Kinds,
                    UsedSingleMeshOutward = usedSingleMeshOutward,
                    PrismPolyCount = prismPolyCount,
                    WedgePolyCount = wedgePolyCount,
                    CornerPolyCount = cornerPolyCount,
                    FillerPolyCount = fillerPolyCount,
                    CombinedPreCancelTris = combined.TriangleCount,
                    CancelledPairs = cancelledPairs,
                    CornerTriCounts = cornerTriCounts
                });
            }
            Crossings = booleanOp.CoverCrossings;
            DeepCrossings = booleanOp.CoverDeepCrossings;
            UsedCoveredLines = booleanOp.UsedCovers;
            UsedCellGraph = booleanOp.UsedCellGraph;
            BooleanPatches = booleanOp.Patches;
            BooleanPieces = booleanOp.Counts.TryGetValue("pieces", out long bp) ? bp : 0;
            BooleanCoplanarTests = booleanOp.Counts.TryGetValue("coplanar_tests", out long bc) ? bc : 0;
            ExactMeshBoolean outerOp = booleanOp;
            if (booleanOk && innerOp != null) {
                booleanOp = innerOp;    // (its refusal is the one reported below)
                booleanOk = run_boolean(innerOp, workMesh, dWork);
                Crossings = Math.Max(Crossings, innerOp.CoverCrossings);
                DeepCrossings = Math.Max(DeepCrossings, innerOp.CoverDeepCrossings);
                UsedCoveredLines |= innerOp.UsedCovers;
                CoreCulled += innerOp.CoreCulled;
                CoreFellBack |= innerOp.CoreFellBack;
                BooleanPatches += innerOp.Patches;
                BooleanPieces += innerOp.Counts.TryGetValue("pieces", out bp) ? bp : 0;
                BooleanCoplanarTests += innerOp.Counts.TryGetValue("coplanar_tests", out bc) ? bc : 0;
            }
            if (!booleanOk && booleanOp.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                fail(OffsetStatus.Cancelled, "cancelled during exact boolean");
                return false;
            }
            if (!booleanOk && booleanOp.Status == ExactMeshBoolean.BooleanStatus.BudgetExceeded) {
                fail_budget(booleanOp);
                return false;
            }

            if ((Mode == OffsetModes.Outward || Mode == OffsetModes.Inward) && !usedSingleMeshOutward
                && ((booleanOp.InsideOutCellsOfInput != null && booleanOp.InsideOutCellsOfInput[0] > 0)
                    || booleanOp.InsideOutUndecided > 0)) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                return false;
            }

            // If a closed input has winding outside {0, 1}:
            //   1) First check whether any cell has negative winding (e.g. a reversed shell that only partly overlaps,
            //      so that the triangle the inside-out count reads lies outside the overlap): always refuse as InsideOut.
            //   2) Otherwise all non-zero cells have winding >= 1 (overlapping or nested same-orientation shells):
            //      resolve once via exact self-union (cells with winding >= 1 become the solid) and re-offset.
            if ((Mode == OffsetModes.Inward || Mode == OffsetModes.Outward) && !usedSingleMeshOutward
                && booleanOp.WindingOutsideZeroOneOfInput != null
                && booleanOp.WindingOutsideZeroOneOfInput[0]) {
                return resolve_self_overlapping_work_mesh(workMesh, dWork, roundingMaxDisp, resolvedSelfOverlap,
                    out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
            }

            if (!booleanOk) {
                refusedForDegenerate = booleanOp.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean;
                plainUnionCanHelp |= refusedForDegenerate && (exactShells || sheetTipCuts > 0);
                refusedBySlivers = refusedForDegenerate && RefusedBySlivers(booleanOp, AcceptThinFraction * dWork);
                if (refusedForDegenerate && booleanOp.Rounding != null) {
                    bool conflictHere = booleanOp.Rounding.RemainingIntersections > 0 || booleanOp.Rounding.RemainingFalseContacts > 0;
                    conflictLeft |= conflictHere;
                    conflictRunCanHelp |= conflictHere || booleanOp.Rounding.RemainingDegenerate > 0;
                }
                fail(OffsetStatus.Failed, "exact boolean failed (" + booleanOp.Status + "): " + booleanOp.Error);
                return false;
            }

            res = booleanOp.Result;
            booleanRoundingClean = booleanOp.RoundingClean;
            AcceptedRemovedVolume += booleanOp.AcceptedRemovedVolume;
            if (booleanOp.Counts.TryGetValue("rounding_accepted_removed", out long acceptedCount))
                AcceptedRemovedComponents += (int)acceptedCount;
            if (innerOp != null) {
                DMesh3 innerSurface = res;
                res = outerOp.Result;
                if (innerSurface != null && innerSurface.TriangleCount > 0) {
                    innerSurface.ReverseOrientation(false);
                    MeshEditor.Append(res, innerSurface);
                }
                booleanRoundingClean &= outerOp.RoundingClean;
                AcceptedRemovedVolume += outerOp.AcceptedRemovedVolume;
                if (outerOp.Counts.TryGetValue("rounding_accepted_removed", out acceptedCount))
                    AcceptedRemovedComponents += (int)acceptedCount;
            }
            refWorkMesh = workMesh;
            refBoundaryEdges = boundaryEdgeSegs;

            if (res != null && res.TriangleCount > 0) {
                if (!verify_result_distances(res, workMesh, boundaryEdgeSegs, dWork)) {
                    plainUnionCanHelp |= touchingSolids || sheetTipCuts > 0 || innerOp != null;
                    return false;
                }
                // (no other run after this refusal: the plain union cuts fewer tips, so its spikes are longer)
                if (!verify_no_spikes(res, planesAt ?? new OffsetPlanesAt(workMesh, workVerts, tris, faceNormal, patchId, pplanes, dWork), dWork))
                    return false;
                if (SimplifyFlatRegions) {
                    if (!try_simplify_coplanar_faces(ref res, workMesh, boundaryEdgeSegs, dWork, diagWork))
                        return false;
                }
            }
            return true;
        }

        // the boolean of the offset polyhedra, or the check of the input alone, has more pieces than MaxPieces
        void fail_budget(ExactMeshBoolean op)
        {
            fail(OffsetStatus.BudgetExceeded, "the exact boolean of the offset polyhedra would have "
                + (op.Counts.TryGetValue("predicted_pieces", out long predicted) ? predicted.ToString(System.Globalization.CultureInfo.InvariantCulture) : "more")
                + " pieces, more than MaxPieces = " + MaxPieces.ToString(System.Globalization.CultureInfo.InvariantCulture));
        }

        // the classification of the closed input alone: inside-out cells and winding numbers outside 0 and 1, no output
        ExactMeshBoolean new_input_check(DMesh3 workMesh)
        {
            return new ExactMeshBoolean(workMesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = false,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                RetainClassification = true,
                SkipMeshOutput = true,
                MaxPieces = MaxPieces,
                CellGraphMinMeshes = CellGraphMinMeshes,
                CellGraphMinPatches = CellGraphMinPatches,
                Cancellation = Cancellation
            };
        }

        bool resolve_self_overlapping_work_mesh(DMesh3 workMesh, double dWork, double roundingMaxDisp, bool resolvedSelfOverlap,
            out DMesh3 res, out bool booleanRoundingClean, out DMesh3 refWorkMesh, out List<(Vector3d a, Vector3d b)> refBoundaryEdges)
        {
            res = null;
            booleanRoundingClean = false;
            refWorkMesh = null;
            refBoundaryEdges = null;
            if (resolvedSelfOverlap) {
                fail(OffsetStatus.InvalidInput, "closed input mesh still contains cells with winding number above 1 after self-union");
                return false;
            }
            var negCheck = new ExactMeshBoolean(new[] { workMesh, DMesh3.WithoutNormals() }, w => w[0] < 0) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = false,
                AllowOpenMeshes = false,
                Cancellation = Cancellation
            };
            if (!negCheck.Compute()) {
                if (negCheck.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during negative-winding check");
                    return false;
                }
                fail(OffsetStatus.InvalidInput, "failed to verify winding sign of closed input (" + negCheck.Status + "): " + negCheck.Error);
                return false;
            }
            if (negCheck.Result != null && negCheck.Result.TriangleCount > 0) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains a negative-winding (inside-out) region");
                return false;
            }

            var selfUnion = track_boolean(new ExactMeshBoolean(workMesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = SafeRounding,
                StrictRounding = SafeRounding,
                AcceptThinRemovedThickness = 0,     // (the self-union rewrites the input: nothing may be dropped from it, #2642)
                RoundingMaxDisplacement = roundingMaxDisp, RoundingRetryOrders = repair_orders(), RoundingConflictSearch = conflictRun, RoundingLastOrders = conflictRun ? 3 : 0,
                AllowOpenMeshes = false,
                CountInsideOutCells = true,
                Cancellation = Cancellation
            });
            if (!selfUnion.Compute()) {
                if (selfUnion.Status == ExactMeshBoolean.BooleanStatus.Cancelled) {
                    fail(OffsetStatus.Cancelled, "cancelled during self-overlap resolution");
                    return false;
                }
                fail(OffsetStatus.InvalidInput, "failed to resolve self-overlapping closed input (" + selfUnion.Status + "): " + selfUnion.Error);
                return false;
            }
            if ((selfUnion.InsideOutCellsOfInput != null && selfUnion.InsideOutCellsOfInput[0] > 0)
                || selfUnion.InsideOutUndecided > 0) {
                fail(OffsetStatus.InsideOut, "closed input mesh contains an inside-out shell");
                return false;
            }
            if (selfUnion.Result == null || selfUnion.Result.TriangleCount == 0) {
                fail(OffsetStatus.InvalidInput, "self-union of closed input produced an empty mesh");
                return false;
            }
            extract_welded_work_mesh(selfUnion.Result, out Vector3d[] resolvedVerts, out List<Index3i> resolvedTris);
            if (resolvedTris.Count == 0) {
                fail(OffsetStatus.InvalidInput, "self-union of closed input produced no valid triangles");
                return false;
            }
            return compute_in_work_frame(resolvedVerts, resolvedTris, dWork, resolvedSelfOverlap: true,
                out res, out booleanRoundingClean, out refWorkMesh, out refBoundaryEdges);
        }

        readonly struct ExactPosKey : IEquatable<ExactPosKey>
        {
            public readonly long X, Y, Z;

            public ExactPosKey(Vector3d v)
            {
                X = BitConverter.DoubleToInt64Bits(v.x == 0.0 ? 0.0 : v.x);
                Y = BitConverter.DoubleToInt64Bits(v.y == 0.0 ? 0.0 : v.y);
                Z = BitConverter.DoubleToInt64Bits(v.z == 0.0 ? 0.0 : v.z);
            }

            public bool Equals(ExactPosKey o) => X == o.X && Y == o.Y && Z == o.Z;
            public override bool Equals(object obj) => obj is ExactPosKey o && Equals(o);

            public override int GetHashCode()
            {
                ulong h = (ulong)X * 0x9E3779B97F4A7C15UL;
                h = (h ^ (ulong)Y) * 0xBF58476D1CE4E5B9UL;
                h = (h ^ (ulong)Z) * 0x94D049BB133111EBUL;
                return (int)(h ^ (h >> 32));
            }
        }

        readonly struct OrientedTriKey : IEquatable<OrientedTriKey>
        {
            public readonly int A, B, C;

            public OrientedTriKey(int a, int b, int c) { A = a; B = b; C = c; }

            public bool Equals(OrientedTriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object obj) => obj is OrientedTriKey o && Equals(o);

            public override int GetHashCode()
            {
                ulong h = ((ulong)(uint)A << 32) | (uint)B;
                h *= 0x9E3779B97F4A7C15UL;
                h = (h ^ (uint)C) * 0xBF58476D1CE4E5B9UL;
                return (int)(h ^ (h >> 32));
            }
        }

        // Exact algebraic 2-chain cancellation: welds vertex positions by bit-exact coordinates (-0 normalized to +0,
        // never any tolerance) and cancels opposite-oriented triangle pairs ((a,b,c) against (a,c,b)) pairwise to zero.
        // Same-orientation duplicates are never cancelled (their multiplicities add). Surviving triangles are emitted
        // unwelded in deterministic original order so non-manifold edges keep balanced half-edge counts under
        // ExactMeshBoolean (AllowOpenMeshes = false).
        static void fill_kinds_to(List<byte> kinds, int targetCount, byte kind)
        {
            while (kinds.Count < targetCount)
                kinds.Add(kind);
        }

        internal static DMesh3 CancelExactOppositeTriangles(DMesh3 meshA, DMesh3 meshB, out int cancelledPairs)
        {
            return CancelExactOppositeTriangles(meshA, meshB, out cancelledPairs, null, null, null);
        }

        internal static DMesh3 CancelExactOppositeTriangles(DMesh3 meshA, DMesh3 meshB, out int cancelledPairs,
            byte[] srcKindsA, byte[] srcKindsB, List<byte> outKinds)
        {
            int estTris = (meshA != null ? meshA.TriangleCount : 0) + (meshB != null ? meshB.TriangleCount : 0);
            var posMap = new Dictionary<ExactPosKey, int>(estTris);
            int nextPosId = 0;
            var entries = new List<(OrientedTriKey key, int sign, Vector3d va, Vector3d vb, Vector3d vc)>(estTris);
            List<byte> entryKinds = outKinds != null ? new List<byte>(estTris) : null;
            var balance = new Dictionary<OrientedTriKey, int>(estTris);

            void Collect(DMesh3 m, byte[] srcKinds)
            {
                if (m == null) return;
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d va = m.GetVertex(t.a), vb = m.GetVertex(t.b), vc = m.GetVertex(t.c);
                    var ka = new ExactPosKey(va);
                    if (!posMap.TryGetValue(ka, out int pa)) { pa = nextPosId++; posMap[ka] = pa; }
                    var kb = new ExactPosKey(vb);
                    if (!posMap.TryGetValue(kb, out int pb)) { pb = nextPosId++; posMap[kb] = pb; }
                    var kc = new ExactPosKey(vc);
                    if (!posMap.TryGetValue(kc, out int pc)) { pc = nextPosId++; posMap[kc] = pc; }
                    if (pa == pb || pb == pc || pc == pa)
                        continue;

                    // Cyclic rotation so the smallest welded position id is first (preserves orientation).
                    int x = pa, y = pb, z = pc;
                    if (pb < pa && pb < pc) { x = pb; y = pc; z = pa; }
                    else if (pc < pa && pc < pb) { x = pc; y = pa; z = pb; }

                    int sign;
                    OrientedTriKey key;
                    if (y < z) { key = new OrientedTriKey(x, y, z); sign = +1; }
                    else { key = new OrientedTriKey(x, z, y); sign = -1; }

                    entries.Add((key, sign, va, vb, vc));
                    if (entryKinds != null)
                        entryKinds.Add(srcKinds != null && tid < srcKinds.Length ? srcKinds[tid] : (byte)0);
                    balance.TryGetValue(key, out int cur);
                    balance[key] = cur + sign;
                }
            }

            Collect(meshA, srcKindsA);
            Collect(meshB, srcKindsB);

            var outMesh = DMesh3.WithoutNormals();
            int kept = 0;
            for (int i = 0; i < entries.Count; ++i) {
                var e = entries[i];
                if (!balance.TryGetValue(e.key, out int bal) || bal == 0)
                    continue;
                if ((bal > 0 && e.sign > 0) || (bal < 0 && e.sign < 0)) {
                    int ia = outMesh.AppendVertex(e.va);
                    int ib = outMesh.AppendVertex(e.vb);
                    int ic = outMesh.AppendVertex(e.vc);
                    outMesh.AppendTriangle(ia, ib, ic);
                    if (outKinds != null)
                        outKinds.Add(entryKinds[i]);
                    balance[e.key] = bal - e.sign;
                    kept++;
                }
            }
            cancelledPairs = (entries.Count - kept) / 2;
            return outMesh;
        }
    }
}
