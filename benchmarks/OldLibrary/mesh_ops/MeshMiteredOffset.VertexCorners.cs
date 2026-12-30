// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, the pieces at vertices: umbrellas, corners, the planes that cut them.
    public partial class MeshMiteredOffset
    {
        static void link_umbrella_tris(Dictionary<long, List<int>> vertTriAdj, int v, int t0, int t1)
        {
            add_vt_link(vertTriAdj, vt_key(v, t0), t1);
            add_vt_link(vertTriAdj, vt_key(v, t1), t0);
        }

        static void add_vt_link(Dictionary<long, List<int>> map, long key, int nbTri)
        {
            if (!map.TryGetValue(key, out var list)) {
                list = new List<int>(2);
                map[key] = list;
            }
            if (!list.Contains(nbTri))
                list.Add(nbTri);
        }

        static long vt_key(int v, int tri)
        {
            return ((long)v << 32) | (uint)tri;
        }

        static void record_vertex_convex_edge(List<ConvexEdgeInfo>[] perVert, int u, int v, int t0, int t1,
            (Vector3d n, double rhs)? bevelPlane, (Vector3d nA, Vector3d nB)? partnerNormal,
            Vector3d[] profileWorkOffsets = null, bool wasEndpointClipped = false, WedgeEnds ends = null)
        {
            var info = new ConvexEdgeInfo {
                triA = t0,
                triB = t1,
                endU = u,
                endV = v,
                bevel = bevelPlane,
                partnerNormals = partnerNormal,
                profileWorkOffsets = profileWorkOffsets,
                wasEndpointClipped = wasEndpointClipped,
                ends = ends != null && ends.AtA != null ? ends : null
            };
            if (perVert[u] == null) perVert[u] = new List<ConvexEdgeInfo>(4);
            if (perVert[v] == null) perVert[v] = new List<ConvexEdgeInfo>(4);
            perVert[u].Add(info);
            perVert[v].Add(info);
        }

        /// <summary>
        /// True where the corner polyhedron of a vertex could not be built (emit_vertex_corner_clipped returned false) and the vertex is a rim vertex of a thin blade:
        /// among its convex edges at least two join faces whose normals are antiparallel within <see cref="NearRazorSumLength"/>, and one of the two faces belongs to a patch of
        /// several coplanar faces. Derivation: the normal of such a patch is the mean of its faces' normals, up to acos(CoplanarDotThreshold) = 1.4e-5 rad off the crease planes of the
        /// faces; for a pair of normals with |n1 + n2| of the same order, the bevel direction u = (n1 + n2) / |n1 + n2| of the wedge is set by that tilt, not by the rim, the corners of the
        /// rim vertices have fewer than three distinct normals (or no strict cone axis) and are dropped, and the offset has a notch at each of them, a result vertex on the input surface.
        /// A vertex in the middle of a straight tip (the two near-antiparallel edges are collinear, a subdivided knife edge) is not a rim vertex: its missing corner is correct, the two collinear wedges share their cap.
        /// </summary>
        internal static bool thin_rim_corner_lost(List<ConvexEdgeInfo> edgesAtV, int v, HashSet<int> umbSet, Vector3d[] workVerts, Vector3d[] faceNormal, int[] patchFaces)
        {
            if (edgesAtV == null)
                return false;
            var nearDirs = new List<Vector3d>(2);
            bool merged = false;
            for (int i = 0; i < edgesAtV.Count; ++i) {
                var e = edgesAtV[i];
                if (!umbSet.Contains(e.triA) && !umbSet.Contains(e.triB))
                    continue;
                if ((faceNormal[e.triA] + faceNormal[e.triB]).Length > NearRazorSumLength)
                    continue;
                // (the direction of the edge away from the vertex)
                Vector3d d = workVerts[e.endU == v ? e.endV : e.endU] - workVerts[v];
                double len = d.Length;
                if (!(len > 0))
                    continue;
                nearDirs.Add(d / len);
                // (a merged patch: the canonical normal was written over the normals of its faces, so it differs from the face's own normal by rounding or more)
                merged |= patchFaces[e.triA] > 1 || patchFaces[e.triB] > 1;
            }
            if (!merged)
                return false;
            // a rim vertex has two such edges that are not the two halves of one straight tip: their directions away from the vertex are not opposite (the vertex of a straight tip, a
            // subdivided knife edge, needs no corner: the two collinear wedges share their cap, #2051)
            for (int i = 0; i < nearDirs.Count; ++i)
                for (int j = i + 1; j < nearDirs.Count; ++j)
                    if (-nearDirs[i].Dot(nearDirs[j]) <= CoplanarDotThreshold)
                        return true;
            return false;
        }

        static int collect_umbrella_convex_edges(List<ConvexEdgeInfo> edgesAtV, HashSet<int> umbSet,
            out List<(Vector3d n, double rhs)> extraPlanes)
        {
            extraPlanes = null;
            if (edgesAtV == null || edgesAtV.Count == 0)
                return 0;
            int count = 0;
            for (int i = 0; i < edgesAtV.Count; ++i) {
                var e = edgesAtV[i];
                bool inA = umbSet.Contains(e.triA);
                bool inB = umbSet.Contains(e.triB);
                if (!inA && !inB)
                    continue;
                count++;
                if (e.bevel.HasValue) {
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    extraPlanes.Add(e.bevel.Value);
                }
                if (!(inA && inB) && e.partnerNormals.HasValue) {
                    // Cross-shell non-manifold convex sector: include the partner face plane (rhs = 1.0 in d-normalized coords)
                    // so neither shell's single-umbrella corner overshoots the cross-shell wedge.
                    if (extraPlanes == null) extraPlanes = new List<(Vector3d, double)>(2);
                    Vector3d partnerN = inA ? e.partnerNormals.Value.nB : e.partnerNormals.Value.nA;
                    extraPlanes.Add((partnerN, double.NaN)); // NaN sentinel signals unit face plane (rhs = d)
                }
            }
            return count;
        }

        /// <summary>
        /// Sorts an even-valence non-manifold edge cyclically using exact Orient3d radial order, arranges same-ray
        /// coplanar opposite-winding ties to alternate cleanly with their cyclic neighbors (handling both touching
        /// exterior solids and cavity-touching-wall edges), links interior umbrella pairs, and collects the &gt; pi sectors and the material sectors &lt; pi (own convex edges).
        /// </summary>
        static void collect_nonmanifold_sectors(Vector3d[] workVerts, Vector3d[] faceNormals, int uRef, int vRef,
            List<HalfEdgeInc> inc, Dictionary<long, List<int>> vertTriAdj, List<NonManifoldSector> sectorsOut)
        {
            int fwd = 0, rev = 0;
            for (int i = 0; i < inc.Count; ++i) {
                if (inc[i].u == uRef && inc[i].v == vRef) fwd++;
                else if (inc[i].u == vRef && inc[i].v == uRef) rev++;
            }
            if (fwd != rev || fwd == 0)
                return;

            Vector3d pa = workVerts[uRef], pb = workVerts[vRef];
            Vector3d refOpp = workVerts[inc[0].opp];
            // Oriented unit half-plane normal of inc[0]: (pb - pa) x (opp - pa) normalized, immune to cancellation/underflow.
            Vector3d refNormal = (inc[0].u == uRef ? 1.0 : -1.0) * faceNormals[inc[0].tri];

            var sorted = new List<HalfEdgeInc>(inc);
            sorted.Sort((a, b) => compare_radial_exact(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a, b));

            // Adjust same-ray coplanar groups (where Orient3d == 0 and same half-plane) so their internal fwd/rev
            // order alternates cleanly with the preceding distinct-ray face (handles both exterior touch & cavity touch).
            // Start traversal from an unbalanced group (e.g. a singleton ray) when one exists so every balanced group
            // inspects an already-finalized predecessor regardless of which ray inc[0] landed on.
            int m = sorted.Count;
            var groupStart = new List<int>();
            for (int i = 0; i < m; ++i) {
                if (i == 0 || !same_radial_ray(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, sorted[i - 1], sorted[i]))
                    groupStart.Add(i);
            }
            int ng = groupStart.Count;
            if (ng > 1) {
                int startG = 0;
                for (int g = 0; g < ng; ++g) {
                    int sIdx = groupStart[g];
                    int eIdx = g + 1 < ng ? groupStart[g + 1] : m;
                    int gf = 0, gr = 0;
                    for (int j = sIdx; j < eIdx; ++j) {
                        if (sorted[j].u == uRef) gf++;
                        else gr++;
                    }
                    if (gf != gr) {
                        startG = g;
                        break;
                    }
                }
                for (int step = 0; step < ng; ++step) {
                    int g = (startG + step) % ng;
                    int sIdx = groupStart[g];
                    int eIdx = g + 1 < ng ? groupStart[g + 1] : m;
                    if (eIdx - sIdx < 2) continue;
                    int prevIdx = (sIdx - 1 + m) % m;
                    bool prevIsFwd = sorted[prevIdx].u == uRef;
                    var fwdList = new List<HalfEdgeInc>();
                    var revList = new List<HalfEdgeInc>();
                    for (int j = sIdx; j < eIdx; ++j) {
                        if (sorted[j].u == uRef) fwdList.Add(sorted[j]);
                        else revList.Add(sorted[j]);
                    }
                    bool wantFwd = !prevIsFwd;
                    int fi = 0, ri = 0;
                    for (int j = sIdx; j < eIdx; ++j) {
                        if ((wantFwd && fi < fwdList.Count) || ri >= revList.Count)
                            sorted[j] = fwdList[fi++];
                        else
                            sorted[j] = revList[ri++];
                        wantFwd = !wantFwd;
                    }
                }
            }

            for (int i = 0; i < m; ++i) {
                var cur = sorted[i];
                var nxt = sorted[(i + 1) % m];
                bool curFwd = cur.u == uRef;
                bool nxtFwd = nxt.u == uRef;
                if (curFwd == nxtFwd)
                    continue;

                int sectorOrient = ExactPredicates.Orient3d(pa, pb, workVerts[cur.opp], workVerts[nxt.opp]);
                bool sectorOverPi = sectorOrient < 0;

                if (!curFwd && nxtFwd) {
                    link_umbrella_tris(vertTriAdj, uRef, cur.tri, nxt.tri);
                    link_umbrella_tris(vertTriAdj, vRef, cur.tri, nxt.tri);
                    if (sectorOverPi) {
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = nxt.tri, triB = cur.tri, oppA = nxt.opp, isExterior = false
                        });
                    } else if (sectorOrient > 0) {
                        // (#1956) a material sector of less than pi: a convex edge of its own solid, as a manifold edge of two faces
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = nxt.tri, triB = cur.tri, oppA = nxt.opp, isExterior = false, ownConvex = true
                        });
                    }
                } else if (curFwd && !nxtFwd) {
                    if (sectorOverPi) {
                        sectorsOut.Add(new NonManifoldSector {
                            uRef = uRef, vRef = vRef, triA = cur.tri, triB = nxt.tri, oppA = cur.opp, isExterior = true
                        });
                    }
                }
            }
        }

        static bool same_radial_ray(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc a, HalfEdgeInc b)
        {
            Vector3d oa = workVerts[a.opp], ob = workVerts[b.opp];
            return radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a)
                == radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, b)
                && ExactPredicates.Orient3d(pa, pb, oa, ob) == 0;
        }

        static int compare_radial_exact(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc a, HalfEdgeInc b)
        {
            if (a.tri == b.tri) return 0;
            Vector3d oa = workVerts[a.opp], ob = workVerts[b.opp];
            int ha = radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, a);
            int hb = radial_half(pa, pb, refOpp, refNormal, uRef, workVerts, faceNormals, b);
            if (ha != hb) return ha.CompareTo(hb);
            int o = ExactPredicates.Orient3d(pa, pb, oa, ob);
            if (o != 0) return o > 0 ? -1 : 1;
            bool aFwd = a.u == uRef;
            bool bFwd = b.u == uRef;
            if (aFwd != bFwd) return aFwd ? -1 : 1;
            return a.tri.CompareTo(b.tri);
        }

        static int radial_half(Vector3d pa, Vector3d pb, Vector3d refOpp, Vector3d refNormal, int uRef,
            Vector3d[] workVerts, Vector3d[] faceNormals, HalfEdgeInc e)
        {
            int o = ExactPredicates.Orient3d(pa, pb, refOpp, workVerts[e.opp]);
            if (o > 0) return 0;
            if (o < 0) return 1;
            Vector3d eNormal = (e.u == uRef ? 1.0 : -1.0) * faceNormals[e.tri];
            return eNormal.Dot(refNormal) >= 0 ? 0 : 1;
        }

        static List<List<int>> partition_vertex_umbrellas(int v, List<int> incTris, Dictionary<long, List<int>> vertTriAdj)
        {
            var result = new List<List<int>>(1);
            var visited = new HashSet<int>();
            var queue = new Queue<int>();
            for (int i = 0; i < incTris.Count; ++i) {
                int seed = incTris[i];
                if (!visited.Add(seed)) continue;
                var comp = new List<int>();
                queue.Enqueue(seed);
                while (queue.Count > 0) {
                    int cur = queue.Dequeue();
                    comp.Add(cur);
                    if (vertTriAdj.TryGetValue(vt_key(v, cur), out var nbrs)) {
                        for (int j = 0; j < nbrs.Count; ++j) {
                            int nb = nbrs[j];
                            if (visited.Add(nb))
                                queue.Enqueue(nb);
                        }
                    }
                }
                comp.Sort();
                result.Add(comp);
            }
            return result;
        }

        /// <summary>
        /// Emits the closed convex mitered corner polyhedron for a vertex umbrella via exact indexed half-space
        /// clipping in normalized local offset coordinates (delta / d). Handles arbitrary vertex valences, sharp
        /// bevel-clamped acute apices, asymmetric convex corners (hip roofs), gently curved surfaces, and open rims.
        /// </summary>
        static bool emit_vertex_corner_clipped(DMesh3 dst, int v, List<int> umbrella, HashSet<int> umbSet,
            Vector3d[] workVerts, List<Index3i> tris, Vector3d[] faceNormals, int[] patchId, double side,
            List<(Vector3d n, double rhs)> extraPlanes, List<(int tri, int otherVert, int oppVert)> bndAtV,
            double d, double miterLimit, ref bool nonPositivePolyhedron, List<byte> outTriKinds, PatchPlanes pp,
            CertifiedOctree dropOctree, out bool droppedByOctree, Dictionary<long, List<HalfEdgeInc>> edgeInc, ref int cutBackCorners, ref int tipCuts, double tipFactor, bool shell = false, bool openSheet = false, BladeJoins blades = null, List<ConvexEdgeInfo> bladeEdges = null, OpenRims rims = null, OffsetPlanesAt surface = null)
        {
            droppedByOctree = false;
            // 1. Collect deduplicated face normals and extra bevel/partner planes for this umbrella.
            var normals = new List<Vector3d>(umbrella.Count);
            var normalPatches = new List<int>(umbrella.Count);
            // Stryker disable once Arithmetic: initial capacity only
            var planes = new List<(Vector3d n, double rhs)>(umbrella.Count * 2 + 4);
            var absRhs = new List<double>();   // per face plane: the shifted rhs in the work frame (NaN: unshifted)
            Vector3d vPos = workVerts[v];
            Vector3d normalSum = Vector3d.Zero;

            for (int i = 0; i < umbrella.Count; ++i) {
                int tid = umbrella[i];
                Vector3d n = side * faceNormals[tid];
                int pid = (patchId != null && tid >= 0 && tid < patchId.Length) ? patchId[tid] : -1;
                bool dup = false;
                for (int j = 0; j < normals.Count; ++j) {
                    if (is_same_offset_plane(normalPatches[j], normals[j], pid, n)) { dup = true; break; }
                }
                if (!dup) {
                    normals.Add(n);
                    normalPatches.Add(pid);
                    planes.Add((n, pp != null && pp.Has(pid) ? pp.CornerRhs(vPos, faceNormals[tid], pid, side, d) : 1.0));
                    absRhs.Add(pp != null && pp.Has(pid) ? side * pp.C(pid, side, d) - n.Dot(vPos) : double.NaN);
                    normalSum += n;
                }
            }
            // (#2062) a corner of a blade may be cut wherever the cut is at least d from the vertex, so it is never dropped (the rim of an open sheet ends flush, it has no such corner)
            bool blade = false;
            if (blades != null && bladeEdges != null && !(shell && bndAtV != null && bndAtV.Count > 0))
                foreach (var e in bladeEdges)
                    blade |= is_blade(faceNormals[e.triA], faceNormals[e.triB], miterLimit);
            if (normals.Count < 3) {
                if (!blade || !has_two_bevels(extraPlanes))
                    return false;
                blades.Used = true;
            }

            // Collect incident edge directions first so they can also supply a strict supporting axis for acute corners.
            // Stryker disable once Arithmetic: initial capacity only
            var rawEdgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(umbrella.Count + 2);
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                add_unique_edge_plane(rawEdgePlanes, vPos, f.a == v ? workVerts[f.b] : workVerts[f.a], d, 0.02);
                add_unique_edge_plane(rawEdgePlanes, vPos, f.c == v ? workVerts[f.b] : workVerts[f.c], d, 0.02);
            }

            // Find a strict supporting axis nAvg of the normal cone (nAvg . n_i > 1e-9 for all i):
            //   1) Try normalized sum of face normals (balanced/curved corners).
            //   2) Fallback to normalized negative sum of incident edge directions (acute asymmetric base corners).
            //   3) Fallback to dual-cone half-space intersection of [-1,1]^3 clipped by (-n_i . x <= 0) and its centroid
            //      (avoids O(k^4) combinatorial search on high-valence non-convex/saddle stars).
            bool hasBackStop = try_strict_cone_axis(normals, normalSum, out Vector3d nAvg);
            if (!hasBackStop) {
                Vector3d negEdgeSum = Vector3d.Zero;
                for (int i = 0; i < rawEdgePlanes.Count; ++i) negEdgeSum -= rawEdgePlanes[i].dir;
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

            if (blade && hasBackStop && back_stop_cuts_vertex_cone(rawEdgePlanes, nAvg, back_stop_rhs(rawEdgePlanes))) {
                hasBackStop = false;
                blades.Used = true;
            }

            // (#2213) Keep rawEdgePlanes' overlap margin min(0.02, 0.25 * lenNorm) on !hasBackStop corners as well.
            // History: 0be3b183 (PR #1763, Round 2) added the -nAvg back-stop for shallow-dome backward spikes
            // (ShallowOpenDome, where hasBackStop is true) and defensively zeroed overlap when !hasBackStop (later
            // refactored in cd9087df, constant tightened 0.05 -> 0.02 in 2e0b3e2e).
            // Bound & safety:
            //   1. Voronoi cone: any x = v + d*p with dir_e . p > 0 along incident edge e = (v, w) is strictly closer
            //      to an interior point of e than to v, so v's Voronoi cone lies in cap_e {dir_e . p <= 0}.
            //   2. Adjacent coverage in the overlap slab 0 <= dir_e . (x - v) <= min(0.02*d, 0.25*|e|): every point
            //      of C(v) satisfies n_a.(x - v) <= d and n_b.(x - v) <= d (plus e's bevel plane when convex).
            //      - Side-convex e: the edge wedge W(e) covers the outward sector {n_a.(x-v) >= 0 or n_b.(x-v) >= 0};
            //        the complement lies on the non-offset side of M (absorbed by M union combined in Outward,
            //        discarded by M \ combined in Inward).
            //      - Side-reflex e (no wedge): in the plane perpendicular to e, the reflex valley {n_a.r >= 0, n_b.r >= 0}
            //        is Cone(u_a, u_b); any nonzero r = alpha*u_a + beta*u_b (alpha, beta >= 0) has r.u_a > 0 or r.u_b > 0,
            //        so with 0 <= n_k.r <= d it projects into face prism Q(f_a) or Q(f_b). Outside the valley lies on the
            //        non-offset side of M.
            //   3. Why positive overlap seals instead of moving the seam: at rhs = 0, C(v)'s side face and W(e)'s end-cap
            //      (or Q(f)'s wall) are nominally coplanar in different frames, opening a ~1-ulp winding-0 air crack;
            //      with rhs > max(clipEps, c * ulp(|vPos|) / dWork) (0.02 clears the ~4.4e-4 floor at d = 1e-12*extent
            //      while capping reach at 0.25*|e|), C(v)'s shifted boundary lies strictly inside W(e) union Q(f)
            //      (winding >= 1) and is discarded as internal by the union.
            //   4. Protrusion reach when !hasBackStop: along each incident edge direction dir_e, reach is at most
            //      min(0.02*d, 0.25*|e|). Along an oblique direction w nearly perpendicular to all incident edges
            //      (max_e(dir_e . w) << 1), the edge-plane slab alone reaches up to m / max_e(dir_e . w) and is
            //      bounded by the incident face planes n_i . p <= 1, Step 5 (boundLimit), and Step 6 (MiterLimit),
            //      with post-boolean distance verification failing closed rather than returning a wrong Success
            //      (tested on thin-walled !hasBackStop saddles next to a neighboring wall in SaddleCorner tests).
            var edgePlanes = rawEdgePlanes;

            if (extraPlanes != null) {
                for (int i = 0; i < extraPlanes.Count; ++i) {
                    double normRhs = double.IsNaN(extraPlanes[i].rhs) ? 1.0 : extraPlanes[i].rhs / d;
                    add_unique_plane_norm(planes, extraPlanes[i].n, normRhs);
                }
            }

            // Collect outward boundary-rim clipping planes for open-sheet umbrellas so convex/curved rims stay flush.
            // Skip any rim plane that cuts into another vertex of the same umbrella (reflex boundary corner).
            List<Vector3d> rimPlanes = null;
            if (bndAtV != null) {
                for (int i = 0; i < bndAtV.Count; ++i) {
                    var be = bndAtV[i];
                    if (!umbSet.Contains(be.tri)) continue;
                    if (!safe_normalize(workVerts[be.otherVert] - vPos, out Vector3d edgeUnit, out _)) continue;
                    Vector3d nFace = side * faceNormals[be.tri];
                    if (!safe_normalize(nFace.Cross(edgeUnit), out Vector3d rimOut, out _)) continue;
                    if (rimOut.Dot(workVerts[be.oppVert] - vPos) > 0)
                        rimOut = -rimOut;
                    if (rim_cuts_umbrella(rimOut, v, vPos, umbrella, workVerts, tris))
                        continue;
                    if (rimPlanes == null) rimPlanes = new List<Vector3d>(2);
                    bool dup = false;
                    for (int j = 0; j < rimPlanes.Count; ++j) {
                        if (rimPlanes[j].Dot(rimOut) > CoplanarDotThreshold) { dup = true; break; }
                    }
                    if (!dup) rimPlanes.Add(rimOut);
                }
            }

            // 2. Build initial box [-B, +B]^3 and clip by face planes, bevel/partner planes, back-stop, and rim planes.
            double B = 16.0;
            while (B < 4.0 * miterLimit) B *= 2.0;
            double clipEps = Math.Max(1e-11, 1e-13 * B);
            double boundLimit = 0.5 * B;

            const byte outerKind = (byte)OffsetPrimitiveKind.CornerOuter;
            const byte slabKind = (byte)OffsetPrimitiveKind.CornerOverlapSlab;
            var poly = ConvexPolyhedron.CreateBox(B, trackKinds: outTriKinds != null, initialKind: outerKind);
            // the clips are recorded to replay them in the absolute frame (CornerAbsoluteFrameEnabled)
            var absOps = CornerAbsoluteFrameEnabled ? new List<(Vector3d n, double rhs, double eps, byte kind, double abs)>() : null;
            int absFace = -1;
            bool clip_corner(Vector3d pn, double prhs, double peps, byte pkind)
            {
                if (absOps != null) absOps.Add((pn, prhs, peps, pkind, absFace >= 0 && absFace < absRhs.Count ? absRhs[absFace] : double.NaN));
                return poly.Clip(pn, prhs, peps, pkind);
            }
            // (#2062) what still reaches the box at a blade is cut at the miter limit, not dropped: every such plane is at least d from the vertex, so the ball the corner has to cover is kept
            bool cut_blade_tips()
            {
                if (!blade || !reaches_box(poly, poly.CollectUsedVertexIndices(), boundLimit))
                    return true;
                blades.Used = true;
                return cut_tips(poly, miterLimit, clip_corner, clipEps, outerKind);
            }
            for (int i = 0; i < planes.Count; ++i) {
                absFace = i;
                if (!clip_corner(planes[i].n, planes[i].rhs, clipEps, outerKind))
                    return false;
            }
            absFace = -1;
            if (hasBackStop) {
                if (!clip_corner(-nAvg, back_stop_rhs(edgePlanes), clipEps, slabKind))
                    return false;
            }
            if (rimPlanes != null) {
                for (int i = 0; i < rimPlanes.Count; ++i) {
                    if (!clip_corner(rimPlanes[i], 0.0, clipEps, outerKind))
                        return false;
                }
            }

            // 3. On strictly pointed cones (hasBackStop):
            //    (a) Pre-clamp symmetrically along +nAvg at MiterLimit BEFORE edgePlanes/boundLimit rejection.
            //        When the symmetric nAvg bevel cap is applied, do NOT apply an asymmetric single-vertex oblique cut
            //        to its tied rim corners (preserving exact symmetry and permutation/rotation invariance).
            //    (b) Otherwise, if oblique true outer apices exceed MiterLimit (e.g. asymmetric hip roof with
            //        nAvg . p <= MiterLimit < |p|), clip ALL oblique true outer apices exceeding MiterLimit simultaneously.
            //    (c) Relax edgePlanes ONLY for true outer shifted-face / bevel-cap apices (strictly in the positive
            //        dual cone n_i . p > 0 for all face normals, with >= 3 active planes), never for sideways pancakes.
            bool appliedBevelCap = false;
            if (hasBackStop) {
                var preUsed = poly.CollectUsedVertexIndices();
                bool exceedsAlongAxis = false;
                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (nAvg.Dot(p) > miterLimit * (1.0 + 1e-5)) {
                        exceedsAlongAxis = true;
                        // Stryker disable once Statement: exceedsAlongAxis is already true; the remaining vertices cannot unset it
                        break;
                    }
                }
                if (exceedsAlongAxis) {
                    if (!clip_corner(nAvg, miterLimit, clipEps, outerKind))
                        return false;
                    add_unique_plane_norm(planes, nAvg, miterLimit);
                    appliedBevelCap = true;
                    preUsed = poly.CollectUsedVertexIndices();
                } else {
                    // Clip all oblique true outer apices exceeding MiterLimit simultaneously (symmetric, no secondary spike).
                    double clampThresh = miterLimit * (1.0 + 1e-5);
                    var clipDirs = new List<Vector3d>(4);
                    for (int i = 0; i < preUsed.Count; ++i) {
                        Vector3d p = poly.Verts[preUsed[i]];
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
                            if (!clip_corner(clipDirs[i], miterLimit, clipEps, outerKind))
                                return false;
                            add_unique_plane_norm(planes, clipDirs[i], miterLimit);
                        }
                        appliedBevelCap = true;
                        preUsed = poly.CollectUsedVertexIndices();
                    }
                }

                for (int i = 0; i < preUsed.Count; ++i) {
                    Vector3d p = poly.Verts[preUsed[i]];
                    if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                        continue;
                    if (!is_true_outer_apex(normals, planes, p))
                        continue;
                    for (int e = 0; e < edgePlanes.Count; ++e) {
                        double proj = edgePlanes[e].dir.Dot(p);
                        if (proj > edgePlanes[e].rhs) {
                            double relaxed = Math.Min(edgePlanes[e].maxLenNorm, proj + 0.02);
                            if (relaxed > edgePlanes[e].rhs) {
                                if (ReferenceEquals(edgePlanes, rawEdgePlanes))
                                    edgePlanes = new List<(Vector3d dir, double rhs, double maxLenNorm)>(rawEdgePlanes);
                                edgePlanes[e] = (edgePlanes[e].dir, relaxed, edgePlanes[e].maxLenNorm);
                            }
                        }
                    }
                }
            }

            // 4. Clip by incident edge half-spaces.
            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (!clip_corner(edgePlanes[i].dir, edgePlanes[i].rhs, clipEps, slabKind))
                    return false;
            }

            // 5. Reject unbounded saddle corners (any surviving vertex reaching the artificial box boundary).
            var used = poly.CollectUsedVertexIndices();
            if (used.Count < 4)
                return false;
            if (reaches_box(poly, used, boundLimit)) {
                // (DoubleSided: a vertex on the rim of an open sheet needs no corner, the sheet ends flush there. It gets here where no rim plane holds the corner, eg at a rim that is reflex by
                // noise, and would stand out past the sheet. Outward and Inward take closed solids only)
                if (shell && bndAtV != null && bndAtV.Exists(be => umbSet.Contains(be.tri)))
                    return false;
                // (#2363) Two kinds of vertex let the polyhedron grow to the box:
                //   - the face normals of the umbrella lie nearly on one great circle (a vertex of a finely faceted cylinder, or of a crease that bends slightly), or a shifted
                //     patch plane meets a nearly parallel one: the common point of three planes lies far out along an edge, and the edge planes were relaxed to reach it;
                //   - two edges of the vertex are nearly opposite (a vertex a little off a straight ridge): the overlap margin of their edge planes opens a long flat tip between them.
                // Without a corner the vertex stays exposed: a gap down to the input surface. Coverage does not need the relaxation (part 2 of the argument above holds at the unrelaxed
                // rhs), so the corner is cut back with the unrelaxed edge planes. A tip that is still longer than the miter limit is cut by the offset plane of the face across the ridge,
                // where the offset ends. Smaller overlap margins also shorten the tip, but a margin below the rounding noise of the patch planes leaves gaps (0.6 to 0.98 d in a sweep).
                for (int i = 0; i < rawEdgePlanes.Count; ++i) {
                    if (!clip_corner(rawEdgePlanes[i].dir, rawEdgePlanes[i].rhs, clipEps, slabKind))
                        return false;
                }
                used = poly.CollectUsedVertexIndices();
                if (max_reach(poly, used) > miterLimit * (1.0 + 1e-5)) {
                    for (int i = 0; i < umbrella.Count; ++i) {
                        if (ridge_plane_across(v, tris[umbrella[i]], umbrella[i], edgeInc, workVerts, faceNormals, side, d, out Vector3d n, out double rhs)
                            && !clip_corner(n, rhs, clipEps, outerKind))
                            return false;
                    }
                    used = poly.CollectUsedVertexIndices();
                }
                if (shell) {
                    // (DoubleSided: the corner ends flush with the rim across, a tip would stand out past the edge of an open sheet. The planes see only the faces next to the umbrella: a tip along
                    // a nearly flat strip runs on past them. What is longer than the natural miter of the corner is such a tip and is cut there. A corner that is
                    // unbounded without that cut stays rejected, except at a reflex rim, where no plane holds it, and where the face normals have a strict cone: a ridge that splits into a
                    // narrow fan, whose tip runs along the ridge up to the box. It ends flush at the rims of its sheet within its reach and at the natural miter, as in the other two modes below. A corner
                    // at a blade is already cut above)
                    bool atReflexRim = false;
                    for (int i = 0; i < umbrella.Count; ++i) {
                        // (#2062: at a blade no plane may be nearer than d to the vertex. The rim plane is that of the whole line of the rim edge, and beside the edge nothing else covers what it cuts)
                        if (rim_plane_across(v, tris[umbrella[i]], umbrella, tris, edgeInc, workVerts, faceNormals[umbrella[i]], d, out Vector3d n, out double rhs, out bool reflex)) {
                            if (blade && rhs < 1.0) {
                                rhs = 1.0;
                                blades.Used = true;
                            }
                            if (!clip_corner(n, rhs, clipEps, outerKind))
                                return false;
                        }
                        atReflexRim |= reflex;
                    }
                    if (!cut_blade_tips())
                        return false;
                    double shellReach = Math.Min(natural_miter(normals), miterLimit);
                    if (!atReflexRim && reaches_box(poly, poly.CollectUsedVertexIndices(), boundLimit)
                        && !(hasBackStop && clip_at_near_rims(v, rims, workVerts, faceNormals, d, shellReach, clip_corner, clipEps, outerKind)))
                        return false;
                    if (!cut_tips(poly, shellReach, clip_corner, clipEps, outerKind))
                        return false;
                    used = poly.CollectUsedVertexIndices();
                }
                else if (!blade && hasBackStop && used.Count >= 4 && reaches_box(poly, used, boundLimit)) {
                    // (Outward, Inward: a convex vertex a little off a straight ridge between faces that belong to larger patches. The planes across the ridge meet the patch planes at a flat
                    // angle, so the tip still reaches the box. It ends at the natural miter as above. Only where the face
                    // normals have a strict cone: at a saddle the corner stays rejected, and at a blade (#2062) the
                    // cut would leave a gap: the one at the miter limit below is for it)
                    if (!cut_tips(poly, Math.Min(natural_miter(normals), miterLimit), clip_corner, clipEps, outerKind))
                        return false;
                    used = poly.CollectUsedVertexIndices();
                }
                if (!cut_blade_tips())
                    return false;
                used = poly.CollectUsedVertexIndices();
                if (used.Count < 4 || reaches_box(poly, used, boundLimit))
                    return false;
                if (shell) {
                    // (DoubleSided: a tip that runs through the wall of a face across (a valley from this side) would come out on its other side; it ends at the offset plane there. After the
                    // box check: these planes must not bound a corner that is unbounded without them)
                    for (int i = 0; i < umbrella.Count; ++i) {
                        if (wall_plane_across(v, tris[umbrella[i]], umbrella[i], edgeInc, workVerts, faceNormals, side, d, out Vector3d n, out double rhs)
                            && !clip_corner(n, rhs, clipEps, outerKind))
                            return false;
                    }
                    used = poly.CollectUsedVertexIndices();
                }
                cutBackCorners++;
            } else if (shell && openSheet) {
                // (#3278) DoubleSided of an open sheet: the same long flat tip that ends before it reaches the box. No solid absorbs it, so it ends at the natural miter here too. Not above
                // MiterLimit: the corners of a bevel cap rightly lie a little beyond the limit
                double natural = hasBackStop ? natural_miter(normals) : double.PositiveInfinity;
                int verts = poly.Verts.Count;
                if (natural < miterLimit && !cut_tips(poly, natural * tipFactor, clip_corner, clipEps, outerKind))
                    return false;
                // The natural miter says nothing about a saddle, nor where a sliver with a stray normal lies among the faces. A tip that comes out on the other side of a face of the vertex is
                // wrong in any case: it ends at the longest miter of the ridges of the vertex
                double ridge = longest_ridge_miter(v, umbrella, tris, edgeInc, workVerts, faceNormals, side);
                if (ridge < miterLimit && !cut_tips(poly, ridge * tipFactor, clip_corner, clipEps, outerKind, through: normals))
                    return false;
                if (poly.Verts.Count > verts) tipCuts++;   // (a clip only adds vertices)
                used = poly.CollectUsedVertexIndices();
                if (used.Count < 4)
                    return false;
            }

            // 6. Final symmetric bevel clamp for corners that did not already receive a bevel cap in Step 3:
            //    clip all protruding directions exceeding MiterLimit simultaneously.
            if (!appliedBevelCap) {
                double clampThresh = miterLimit * (1.0 + 1e-5);
                var clipDirs = new List<Vector3d>(4);
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    double plen = p.Length;
                    if (plen > clampThresh)
                        add_unique_dir(clipDirs, p / plen);
                }
                for (int i = 0; i < clipDirs.Count; ++i) {
                    if (!clip_corner(clipDirs[i], miterLimit, clipEps, outerKind))
                        return false;
                }
            }

            // 7. (#2363) No vertex of the corner lies farther from the faces around v than the envelope sqrt(3) * MiterLimit that the offset promises (the corner of three perpendicular cuts).
            //    Neither step 5 nor the cap of step 3 ensures it: a long flat tip between two nearly opposite edges, which ends before it reaches the box, is almost perpendicular to the axis
            //    of the cap. (The distance from v itself says nothing: a corner may rightly run along a ridge.)
            if (!cut_beyond_envelope(poly, v, umbrella, tris, workVerts, d, miterLimit, clip_corner, clipEps, outerKind))
                return false;

            // 8. No vertex of the corner stands out past the offset of the faces nearest to it: the steps above look at the faces around v only
            if (surface != null && !cut_spikes(poly, v, umbrella, surface, vPos, rawEdgePlanes, d, side, shell, clip_corner, clipEps, outerKind))
                return false;

            if (absOps != null) {
                var ab = ConvexPolyhedron.CreateBox(B * d, trackKinds: outTriKinds != null, initialKind: outerKind);
                for (int i = 0; i < ab.Verts.Count; ++i) ab.Verts[i] = ab.Verts[i] + vPos;
                bool okAbs = true;
                foreach (var op in absOps) {
                    double off = double.IsNaN(op.abs) ? op.rhs * d : op.abs;
                    if (!ab.Clip(op.n, vPos, off, op.eps * d, op.kind)) { okAbs = false; break; }
                }
                if (okAbs)
                    return ab.EmitScaled(dst, Vector3d.Zero, 1.0, ref nonPositivePolyhedron, minVol6: 1e-12 * d * d * d, outTriKinds: outTriKinds,
                        dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
            }
            return poly.EmitScaled(dst, vPos, d, ref nonPositivePolyhedron, minVol6: 1e-12, outTriKinds: outTriKinds,
                dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
        }

        /// <summary>
        /// The offset plane (in units of d, relative to v) of the face across the edge opposite to v in the triangle f, if that edge is a manifold edge and v lies on the inner side of
        /// the face (a ridge as seen from the offset side): the offset of the solid near v ends there. Cutting a corner with it cannot open a gap: v lies on or below the face, so every
        /// point within 1 of v satisfies the plane.
        /// </summary>
        internal static bool ridge_plane_across(int v, Index3i f, int tri, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side, double d,
            out Vector3d n, out double rhs)
        {
            n = Vector3d.Zero;
            rhs = 0;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 2)
                return false;
            n = side * faceNormals[inc[0].tri == tri ? inc[1].tri : inc[0].tri];
            double height = Math.Max(n.Dot(da), n.Dot(db)) / d;
            rhs = 1.0 + height;
            return height >= 0 && n.LengthSquared > 0.5;
        }

        /// <summary>
        /// The flush rim plane (in units of d, relative to v) of the triangle f if its edge opposite to v is a boundary edge: normal to the edge in the plane of the face, away from v.
        /// None if a vertex of the umbrella lies beyond it (a reflex rim: the plane would cut into the sheet's own offset there).
        /// </summary>
        internal static bool rim_plane_across(int v, Index3i f, List<int> umbrella, List<Index3i> tris, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d faceNormal, double d,
            out Vector3d n, out double rhs, out bool reflex)
        {
            n = Vector3d.Zero;
            rhs = 0;
            reflex = false;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 1)
                return false;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!safe_normalize(db - da, out Vector3d along, out _) || !safe_normalize(faceNormal.Cross(along), out n, out _))
                return false;
            if (n.Dot(da) + n.Dot(db) < 0)
                n = -n;
            double far = Math.Max(n.Dot(da), n.Dot(db));
            rhs = far / d;
            if (!(rhs >= 0))
                return false;
            for (int i = 0; i < umbrella.Count; ++i) {
                for (int k = 0; k < 3; ++k) {
                    Vector3d w = workVerts[tris[umbrella[i]][k]] - workVerts[v];
                    if (n.Dot(w) - far > 1e-6 * w.Length) {
                        reflex = true;
                        return false;
                    }
                }
            }
            return true;
        }

        /// <summary> the boundary edges, and which connected part of the mesh each vertex belongs to </summary>
        sealed class OpenRims
        {
            public readonly List<HalfEdgeInc> Edges;
            readonly int[] parent;

            public OpenRims(List<HalfEdgeInc> edges, List<Index3i> tris, int vertexCount)
            {
                Edges = edges;
                parent = new int[vertexCount];
                for (int i = 0; i < vertexCount; ++i)
                    parent[i] = i;
                for (int i = 0; i < tris.Count; ++i) {
                    dsu_union(parent, tris[i].a, tris[i].b);
                    dsu_union(parent, tris[i].b, tris[i].c);
                }
            }

            public bool SamePart(int v, int w) => dsu_find(parent, v) == dsu_find(parent, w);
        }

        /// <summary>
        /// DoubleSided: cuts the corner of v flush with every rim edge of its sheet that lies within its reach (in units of d), also beyond the triangles of its umbrella: past the rim it
        /// would stand out of the shell, and without the corner a slit stays open down to the sheet. The rim of another sheet is not the end of this one. An edge whose sheet does not lie on the
        /// side of v (a rim that turns back, or the far side of a hole) cuts nothing, its plane would leave a slit too.
        /// </summary>
        static bool clip_at_near_rims(int v, OpenRims rims, Vector3d[] workVerts, Vector3d[] faceNormals, double d, double reach, ClipCorner clip, double eps, byte kind)
        {
            double r = CutTipsTolerance * reach * d;
            for (int i = 0; i < rims.Edges.Count; ++i) {
                HalfEdgeInc e = rims.Edges[i];
                Vector3d a = workVerts[e.u] - workVerts[v], b = workVerts[e.v] - workVerts[v];
                if (new Segment3d(a, b).DistanceSquared(Vector3d.Zero) > r * r || !rims.SamePart(e.u, v))
                    continue;
                if (!safe_normalize(b - a, out Vector3d along, out _) || !safe_normalize(faceNormals[e.tri].Cross(along), out Vector3d n, out _))
                    continue;
                if (n.Dot(workVerts[e.opp] - workVerts[e.u]) > 0)
                    n = -n;
                double rhs = Math.Max(n.Dot(a), n.Dot(b)) / d;
                if (rhs > 0 && !clip(n, rhs, eps, kind))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// The counterpart of <see cref="ridge_plane_across"/> for a valley (v lies above the face across, as seen from this side): the offset plane of that face on its other side, in
        /// units of d, relative to v. Every point within 1 of v satisfies it.
        /// </summary>
        internal static bool wall_plane_across(int v, Index3i f, int tri, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side, double d,
            out Vector3d n, out double rhs)
        {
            n = Vector3d.Zero;
            rhs = 0;
            int a = f.a == v ? f.b : f.a, b = f.c == v ? f.b : f.c;
            Vector3d da = workVerts[a] - workVerts[v], db = workVerts[b] - workVerts[v];
            if (!edgeInc.TryGetValue(edge_key(a, b), out var inc) || inc.Count != 2)
                return false;
            n = -side * faceNormals[inc[0].tri == tri ? inc[1].tri : inc[0].tri];
            double depth = Math.Max(n.Dot(da), n.Dot(db)) / d;
            rhs = 1.0 + depth;
            return depth > 0 && n.LengthSquared > 0.5;
        }

        /// <summary>
        /// The natural miter length of a corner in units of d: 1 / cos of the smallest cone around the (unit) face normals, eg sqrt(2) at a right-angled edge and sqrt(3) at a cube corner.
        /// The common point of three planes with nearly coplanar normals lies much farther out, but no face needs it. 1 if no open half space holds all normals (a saddle has no miter).
        /// The smallest cone is found like a smallest enclosing circle: it is held by two or three of the normals.
        /// </summary>
        internal static double natural_miter(List<Vector3d> normals)
        {
            const double inside = 1e-12;
            Vector3d axis = normals[0];
            double cos = 1.0;
            void hold(Vector3d a) { if (safe_normalize(a, out Vector3d u, out _)) axis = u; }
            for (int i = 1; i < normals.Count; ++i) {
                if (axis.Dot(normals[i]) >= cos - inside) continue;
                axis = normals[i];
                cos = 1.0;
                for (int j = 0; j < i; ++j) {
                    if (axis.Dot(normals[j]) >= cos - inside) continue;
                    hold(normals[i] + normals[j]);
                    cos = axis.Dot(normals[i]);
                    for (int k = 0; k < j; ++k) {
                        if (axis.Dot(normals[k]) >= cos - inside) continue;
                        Vector3d a = (normals[j] - normals[i]).Cross(normals[k] - normals[i]);
                        hold(a.Dot(normals[i]) < 0 ? -a : a);
                        cos = axis.Dot(normals[i]);
                    }
                }
            }
            for (int i = 0; i < normals.Count; ++i)
                cos = Math.Min(cos, axis.Dot(normals[i]));
            return cos > 0 ? 1.0 / cos : 1.0;
        }

        const double CutTipsTolerance = 1.005;      // (a corner may be longer than its reach by this factor after cut_tips)

        internal delegate bool ClipCorner(Vector3d n, double rhs, double eps, byte kind);

        /// <summary>
        /// The longest miter length (in units of d) of the edges of v that are ridges as seen from this side: sqrt(2 / (1 + n0 . n1)), 1 if there is none.
        /// </summary>
        internal static double longest_ridge_miter(int v, List<int> umbrella, List<Index3i> tris, Dictionary<long, List<HalfEdgeInc>> edgeInc, Vector3d[] workVerts, Vector3d[] faceNormals, double side)
        {
            double minCos = 1.0;
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                for (int k = 0; k < 3; ++k) {
                    if (f[k] == v || !edgeInc.TryGetValue(edge_key(v, f[k]), out var inc) || inc.Count != 2) continue;
                    if (side * faceNormals[inc[0].tri].Dot(workVerts[inc[1].opp] - workVerts[v]) > 0) continue;
                    minCos = Math.Min(minCos, faceNormals[inc[0].tri].Dot(faceNormals[inc[1].tri]));
                }
            }
            return Math.Sqrt(2.0 / Math.Max(1e-12, 1.0 + minCos));
        }

        /// <summary>
        /// cuts the corner's vertices that lie farther than <paramref name="reach"/> (&gt;= 1) from v, the farthest first, each with the plane at that distance across its direction: the ball of
        /// radius 1 around v is kept. With <paramref name="through"/> only the vertices more than 1 below one of these face planes
        /// </summary>
        static bool cut_tips(ConvexPolyhedron poly, double reach, ClipCorner clip, double eps, byte kind, List<Vector3d> through = null)
        {
            const int MaxTipCuts = 40;
            for (int k = 0; k < MaxTipCuts; ++k) {
                var used = poly.CollectUsedVertexIndices();
                Vector3d tip = Vector3d.Zero;
                for (int i = 0; i < used.Count; ++i)
                    if (poly.Verts[used[i]].LengthSquared > tip.LengthSquared && (through == null || is_below_a_face(through, poly.Verts[used[i]]))) tip = poly.Verts[used[i]];
                double len = tip.Length;
                if (!(len > reach * CutTipsTolerance))
                    return true;
                if (!clip(tip / len, reach, eps, kind))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// cuts the corner's vertices that lie farther than sqrt(3) * <paramref name="limit"/> from the triangles of the umbrella (in units of d, relative to v), the farthest first, each with
        /// the plane at the distance limit (&gt;= 1) from its nearest point q, across the direction n from q. The nearest triangle is convex and v is one of its corners, so all of it lies
        /// on the inner side of the plane through q: whatever is within the limit of that triangle is kept, and so is the ball of radius 1 around v that the corner has to cover
        /// </summary>
        static bool cut_beyond_envelope(ConvexPolyhedron poly, int v, List<int> umbrella, List<Index3i> tris, Vector3d[] workVerts, double d, double limit, ClipCorner clip, double eps, byte kind)
        {
            const int MaxTipCuts = 40;
            double envelope = Math.Sqrt(3.0) * limit * CutTipsTolerance;
            for (int k = 0; k < MaxTipCuts; ++k) {
                var used = poly.CollectUsedVertexIndices();
                double far = envelope;
                Vector3d tip = Vector3d.Zero, foot = Vector3d.Zero;
                for (int i = 0; i < used.Count; ++i) {
                    Vector3d p = poly.Verts[used[i]];
                    if (p.Length <= far) continue;      // (v is a point of the umbrella)
                    double near = double.MaxValue;
                    Vector3d q = Vector3d.Zero;
                    for (int j = 0; j < umbrella.Count && near > far; ++j) {
                        Index3i t = tris[umbrella[j]];
                        var dist = new DistPoint3Triangle3(p, new Triangle3d((workVerts[t.a] - workVerts[v]) / d, (workVerts[t.b] - workVerts[v]) / d, (workVerts[t.c] - workVerts[v]) / d)).Compute();
                        double r = p.Distance(dist.TriangleClosest);
                        if (r < near) { near = r; q = dist.TriangleClosest; }
                    }
                    if (near > far) { far = near; tip = p; foot = q; }
                }
                if (far <= envelope)
                    return true;
                Vector3d n = (tip - foot) / far;
                if (!clip(n, Math.Max(0, n.Dot(foot)) + limit, eps, kind))
                    return false;
            }
            return true;
        }

        static bool is_below_a_face(List<Vector3d> normals, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i)
                if (normals[i].Dot(p) < -1.0 - 1e-6)
                    return true;
            return false;
        }

        static double max_reach(ConvexPolyhedron poly, List<int> used)
        {
            double max = 0;
            for (int i = 0; i < used.Count; ++i)
                max = Math.Max(max, poly.Verts[used[i]].Length);
            return max;
        }

        static bool reaches_box(ConvexPolyhedron poly, List<int> used, double boundLimit)
        {
            for (int i = 0; i < used.Count; ++i) {
                Vector3d p = poly.Verts[used[i]];
                if (Math.Abs(p.x) >= boundLimit || Math.Abs(p.y) >= boundLimit || Math.Abs(p.z) >= boundLimit)
                    return true;
            }
            return false;
        }

        static void add_unique_dir(List<Vector3d> dirs, Vector3d u)
        {
            for (int i = 0; i < dirs.Count; ++i) {
                if (dirs[i].Dot(u) > CoplanarDotThreshold)
                    return;
            }
            dirs.Add(u);
        }

        static bool rim_cuts_umbrella(Vector3d rimOut, int v, Vector3d vPos, List<int> umbrella,
            Vector3d[] workVerts, List<Index3i> tris)
        {
            for (int i = 0; i < umbrella.Count; ++i) {
                Index3i f = tris[umbrella[i]];
                for (int k = 0; k < 3; ++k) {
                    int w = f[k];
                    // Stryker disable once Statement: for w == v the difference is zero, safe_normalize fails and the condition below is false
                    if (w == v) continue;
                    if (safe_normalize(workVerts[w] - vPos, out Vector3d diffUnit, out _) && rimOut.Dot(diffUnit) > 1e-6)
                        return true;
                }
            }
            return false;
        }

        static bool is_true_outer_apex(List<Vector3d> normals, List<(Vector3d n, double rhs)> planes, Vector3d p)
        {
            for (int i = 0; i < normals.Count; ++i) {
                if (normals[i].Dot(p) <= 1e-9)
                    return false;
            }
            int active = 0;
            for (int i = 0; i < planes.Count; ++i) {
                if (Math.Abs(planes[i].n.Dot(p) - planes[i].rhs) <= 1e-4) {
                    if (++active >= 3)
                        return true;
                }
            }
            return false;
        }

        static bool try_strict_cone_axis(List<Vector3d> normals, Vector3d candidate, out Vector3d axis)
        {
            axis = Vector3d.Zero;
            double len = candidate.Length;
            if (!(len > 1e-9) || !MathUtil.IsFinite(len))
                return false;
            Vector3d u = candidate / len;
            for (int i = 0; i < normals.Count; ++i) {
                if (u.Dot(normals[i]) <= 1e-9)
                    return false;
            }
            axis = u;
            return true;
        }

        static void add_unique_edge_plane(List<(Vector3d dir, double rhs, double maxLenNorm)> edgePlanes,
            Vector3d vPos, Vector3d otherPos, double d, double maxOverlap)
        {
            if (!safe_normalize(otherPos - vPos, out Vector3d dir, out double len))
                return;
            double lenNorm = len / d;
            double overlap = maxOverlap > 0 ? Math.Min(maxOverlap, 0.25 * lenNorm) : 0.0;
            for (int i = 0; i < edgePlanes.Count; ++i) {
                if (edgePlanes[i].dir.Dot(dir) > CoplanarDotThreshold) {
                    double rhs = Math.Min(edgePlanes[i].rhs, overlap);
                    double ml = Math.Min(edgePlanes[i].maxLenNorm, lenNorm);
                    edgePlanes[i] = (edgePlanes[i].dir, rhs, ml);
                    return;
                }
            }
            edgePlanes.Add((dir, overlap, lenNorm));
        }

        static void add_unique_plane_norm(List<(Vector3d n, double rhs)> planes, Vector3d n, double rhs)
        {
            for (int i = 0; i < planes.Count; ++i) {
                if (planes[i].n.Dot(n) > CoplanarDotThreshold && Math.Abs(planes[i].rhs - rhs) <= 1e-9)
                    return;
            }
            planes.Add((n, rhs));
        }
    }
}
