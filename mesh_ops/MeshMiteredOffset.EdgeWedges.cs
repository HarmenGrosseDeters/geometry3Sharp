// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    // MeshMiteredOffset, prisms and edge wedges and the planes that cut them.
    public partial class MeshMiteredOffset
    {
        // ---- Geometry & topology helpers ----

        internal struct HalfEdgeInc
        {
            public int tri, u, v, opp;
        }

        struct NonManifoldSector
        {
            public int uRef, vRef, triA, triB, oppA;
            public bool isExterior;
            // a material sector of less than pi between two faces of one solid (Outward mode): the convex edge of that solid alone
            public bool ownConvex;
        }

        internal struct ConvexEdgeInfo
        {
            public int triA, triB;
            public int endU, endV;       // (the two vertices of the edge)
            public (Vector3d n, double rhs)? bevel;
            public (Vector3d nA, Vector3d nB)? partnerNormals;
            public Vector3d[] profileWorkOffsets;
            public bool wasEndpointClipped;
            /// <summary> the wedge's end-cap points in work coordinates at each end (set with <see cref="PatchPlanes"/>), null: vertex + <see cref="profileWorkOffsets"/> </summary>
            public WedgeEnds ends;

            /// <summary> the end-cap polygon of the wedge at vertex <paramref name="v"/> (position <paramref name="vPos"/>) in work coordinates, as the wedge emitted it </summary>
            public Vector3d[] WorkPointsAt(int v, Vector3d vPos)
            {
                if (ends != null)
                    return ends.IdA == v ? ends.AtA : ends.AtB;
                var pts = new Vector3d[profileWorkOffsets.Length];
                for (int i = 0; i < pts.Length; ++i) pts[i] = vPos + profileWorkOffsets[i];
                return pts;
            }
        }

        /// <summary> the end-cap points of one edge wedge, absolute work coordinates: <see cref="AtA"/> at the vertex <see cref="IdA"/>, <see cref="AtB"/> at <see cref="IdB"/> </summary>
        internal sealed class WedgeEnds
        {
            public int IdA, IdB;
            public Vector3d[] AtA, AtB;
        }

        /// <summary> Internal switch for the per-plane face rule (<see cref="PatchPlanes"/>, #2363). Enabled by default; false restores the former offsets (a vertex plus d times the normal) for A/B tests. </summary>
        internal bool PerPlaneFacesEnabled = true;

        /// <summary>
        /// (#2979) After an endpoint clip the new points of a wedge wall are rounded copies on the wall plane, so the wall can tilt by less than an ulp about the hinge (the input edge) against the unclipped
        /// wall of the adjacent face prism, which is the same plane. Tilted outwards, the wall leaves a hair-thin void between the two that the exact union keeps (a result vertex at 0.03 d from the input).
        /// With this switch each new point of a wall is moved, by ulps along the wall normal and away from the wedge, until the exact orientation test puts it on or behind all four triangle planes of the prism wall quad (the quad
        /// is not planar to the last bit and either diagonal is possible). The wall then overlaps the prism, inside the union, and cannot leave a void. Off: the points stay as clipped.
        /// Two limits. A point on the hinge (on both walls) can be moved below the input surface; that is inside the union only because the work mesh (the input) is part of it. A point that also lies on a clip face
        /// can leave the clip plane by up to the move cap (4e-9 of the wall length times the sine of the angle between the move and the plane): the move is along the wall normal only, the clip face is not rechecked.
        /// </summary>
        internal static bool WedgeWallBehindPrismEnabled = true;

        internal static void put_clipped_wall_points_behind_prism_walls(ConvexPolyhedron poly, Vector3d[] ptsA, Vector3d[] ptsB, int k, WedgeClipBook book = null)
        {
            // the two walls of the wedge: the triangle planes of each prism wall quad (either diagonal), the unit normal pointing away from the wedge and the exact side of the wedge
            var wallP = new Vector3d[2][];
            var wallRef = new int[2][];
            var wallDir = new Vector3d[2];
            var wallNrm = new Vector3d[2];
            var wallLen = new double[2];
            for (int w = 0; w < 2; ++w) {
                int o = w == 0 ? 1 : k - 1, r = w == 0 ? k - 1 : 1;
                Vector3d p0 = ptsA[0], p1 = ptsB[0], p2 = ptsB[o], p3 = ptsA[o], refPt = ptsA[r];
                Vector3d nrm = (p1 - p0).Cross(p3 - p0);
                double nl = nrm.Length, len = Math.Max((p1 - p0).Length, (p3 - p0).Length);
                if (!(nl > 0) || !(len > 0))
                    return;
                nrm /= nl;
                wallP[w] = new[] { p0, p1, p2, p3 };
                wallNrm[w] = nrm;
                wallLen[w] = len;
                // (the wedge lies on the side of refPt; behind the prism wall is the other side)
                wallDir[w] = nrm.Dot(refPt - p0) > 0 ? -nrm : nrm;
                wallRef[w] = new[] {
                    ExactPredicates.Orient3d(p0, p1, p2, refPt), ExactPredicates.Orient3d(p0, p2, p3, refPt),
                    ExactPredicates.Orient3d(p0, p1, p3, refPt), ExactPredicates.Orient3d(p1, p2, p3, refPt) };
            }
            for (int vi = 0; vi < poly.Verts.Count; ++vi) {
                Vector3d q = poly.Verts[vi];
                bool original = false;
                for (int i = 0; i < k && !original; ++i)
                    original = q == ptsA[i] || q == ptsB[i];
                if (original)
                    continue;
                // (collinear wedges share an end cap and get the same clip planes, so the same split point; the point is nudged once, for the first wedge that meets it, and every later wedge
                // takes that result as it is, so that the shared cap still cancels bit for bit, #2051 / #2579. Limit: the result is behind the first wedge's wall, a later wedge whose wall
                // would need a further move keeps the first wedge's point, the same hinge tilt as without the nudge, only within the move cap)
                var key = (BitConverter.DoubleToInt64Bits(q.x + 0.0), BitConverter.DoubleToInt64Bits(q.y + 0.0), BitConverter.DoubleToInt64Bits(q.z + 0.0));
                if (book != null && book.NudgeMap.TryGetValue(key, out Vector3d shared)) {
                    poly.Verts[vi] = shared;
                    continue;
                }
                // the walls this new point lies on (a point of the edge between the two walls lies on both and has to be behind both)
                bool onWall0 = Math.Abs(wallNrm[0].Dot(q - wallP[0][0])) <= 1e-9 * wallLen[0];
                bool onWall1 = Math.Abs(wallNrm[1].Dot(q - wallP[1][0])) <= 1e-9 * wallLen[1];
                if (!onWall0 && !onWall1)
                    continue;
                Vector3d dir = (onWall0 ? wallDir[0] : Vector3d.Zero) + (onWall1 ? wallDir[1] : Vector3d.Zero);
                double dl = dir.Length;
                if (!(dl > 0))
                    continue;
                dir /= dl;
                double step = Math.Max(Math.Max(Math.Abs(q.x), Math.Abs(q.y)), Math.Abs(q.z)) * 1.1102230246251565e-16;
                Vector3d moved = q;
                bool ok = false;
                for (int it = 0; it < 80 && !ok; ++it) {
                    ok = true;
                    for (int w = 0; w < 2 && ok; ++w) {
                        if (w == 0 ? !onWall0 : !onWall1)
                            continue;
                        var P = wallP[w];
                        ok = !(wallRef[w][0] != 0 && ExactPredicates.Orient3d(P[0], P[1], P[2], moved) == wallRef[w][0])
                            && !(wallRef[w][1] != 0 && ExactPredicates.Orient3d(P[0], P[2], P[3], moved) == wallRef[w][1])
                            && !(wallRef[w][2] != 0 && ExactPredicates.Orient3d(P[0], P[1], P[3], moved) == wallRef[w][2])
                            && !(wallRef[w][3] != 0 && ExactPredicates.Orient3d(P[1], P[2], P[3], moved) == wallRef[w][3]);
                    }
                    if (!ok) {
                        moved += step * dir;
                        step *= 1.5;
                        // (a point is only within 1e-9 of the wall length of the plane; a move beyond a few times that is not a tilt of the rounding, leave the point as clipped)
                        if ((moved - q).Length > 4e-9 * Math.Max(wallLen[0], wallLen[1])) {
                            ok = false;
                            break;
                        }
                    }
                }
                if (!ok)
                    moved = q;
                else
                    poly.Verts[vi] = moved;
                if (book != null)
                    book.NudgeMap[key] = moved;
            }
        }

        /// <summary> Probe switch (#2363, default off): the miter apex of a wedge whose two faces differ in shift (<c>shiftedA != shiftedB</c>) is moved onto both planes the wedge uses, as for <c>shiftedA &amp;&amp; shiftedB</c>. </summary>
        internal static bool WedgeApexShiftConsistentEnabled = false;

        /// <summary> Probe switch (#2363, default off): the legacy convex corner polyhedron is clipped in the absolute work frame (the plane rhs of a shifted patch exact there), as the wedges are, instead of the normalized frame. </summary>
        internal static bool CornerAbsoluteFrameEnabled = false;

        /// <summary>
        /// One shifted plane per offset plane (#2363, the per-plane face rule): the faces of a patch of nearly coplanar faces share one canonical normal, but their
        /// vertices n . v differ by the rounding of the input (up to about 1e-14 relative). Prism caps, wedge face points and corner planes that each used
        /// <c>v + d n</c> therefore lay on slightly different planes, and the exact boolean kept the gaps between them as membrane slivers. Here the offset plane of a patch is
        /// <c>n . x = c</c> with c the largest n . v of the patch plus d (the smallest minus d inward), and every emitter puts its point of that plane at
        /// <c>p + (c - n . p) n</c>, one function of the point and the plane, so the primitives read the same bits. Patches that share a vertex and have bit-equal canonical normals lie in one
        /// plane (as <see cref="is_same_offset_plane"/> already treats them) and share one c.
        /// </summary>
        internal sealed class PatchPlanes
        {
            readonly int[] root;
            readonly double[] cMax, cMin;
            readonly bool[] active;

            internal PatchPlanes(int nt, Vector3d[] workVerts, List<Index3i> tris, bool[] faceValid, Vector3d[] faceNormal, int[] patchId, List<int>[] vertTris, double d, bool enabled, bool[] mixedVert = null)
            {
                int np = 0;
                for (int t = 0; t < nt; ++t) if (patchId[t] + 1 > np) np = patchId[t] + 1;
                root = new int[np];
                for (int i = 0; i < np; ++i) root[i] = i;
                int find(int x) { while (root[x] != x) { root[x] = root[root[x]]; x = root[x]; } return x; }
                // patches that meet in a vertex with bit-equal normals are one plane
                if (vertTris != null) {
                    for (int v = 0; v < vertTris.Length; ++v) {
                        var list = vertTris[v];
                        if (list == null) continue;
                        for (int i = 0; i < list.Count; ++i) {
                            int ti = list[i];
                            if (!faceValid[ti] || patchId[ti] < 0) continue;
                            for (int j = i + 1; j < list.Count; ++j) {
                                int tj = list[j];
                                if (!faceValid[tj] || patchId[tj] < 0 || patchId[tj] == patchId[ti]) continue;
                                if (faceNormal[ti].x == faceNormal[tj].x && faceNormal[ti].y == faceNormal[tj].y && faceNormal[ti].z == faceNormal[tj].z) {
                                    int ra = find(patchId[ti]), rb = find(patchId[tj]);
                                    if (ra != rb) { if (ra < rb) root[rb] = ra; else root[ra] = rb; }
                                }
                            }
                        }
                    }
                }
                for (int i = 0; i < np; ++i) root[i] = find(i);
                cMax = new double[np]; cMin = new double[np]; active = new bool[np];
                var faceCount = new int[np];
                for (int i = 0; i < np; ++i) { cMax[i] = double.NegativeInfinity; cMin[i] = double.PositiveInfinity; }
                for (int t = 0; t < nt; ++t) {
                    if (!faceValid[t] || patchId[t] < 0) continue;
                    Index3i f = tris[t]; Vector3d n = faceNormal[t]; int r = root[patchId[t]];
                    faceCount[r]++;
                    for (int k = 0; k < 3; ++k) {
                        double h = n.Dot(workVerts[f[k]]);
                        if (h > cMax[r]) cMax[r] = h;
                        if (h < cMin[r]) cMin[r] = h;
                    }
                }
                // The rule applies to a plane whose vertices disagree on it (spread > 0: the rounding of the input) and only by that rounding (spread <= 1e-3 d): a plane on which
                // every vertex has the same n . v keeps v + d n exactly as before, and a bulged patch (a patch is nearly, not exactly, coplanar) keeps the offsets it always had.
                var touchesMixed = new bool[np];
                if (mixedVert != null) {
                    for (int t = 0; t < nt; ++t) {
                        if (!faceValid[t] || patchId[t] < 0) continue;
                        Index3i f = tris[t];
                        if (mixedVert[f.a] || mixedVert[f.b] || mixedVert[f.c]) touchesMixed[root[patchId[t]]] = true;
                    }
                }
                for (int i = 0; i < np; ++i)
                    active[i] = enabled && (mixedVert == null || touchesMixed[i]) && root[i] == i && faceCount[i] > 0 && cMax[i] - cMin[i] > 0.0 && cMax[i] - cMin[i] <= 1e-3 * d;
            }

            /// <summary> whether the plane of the patch <paramref name="pid"/> is shifted (its vertices disagree on the plane by the rounding of the input, and by no more) </summary>
            internal bool Has(int pid) { return pid >= 0 && pid < root.Length && active[root[pid]]; }
            internal double Spread(int pid) { return pid >= 0 && pid < root.Length ? cMax[root[pid]] - cMin[root[pid]] : 0.0; }

            /// <summary> the plane constant n . x = c of the offset plane of the patch, side +1 outward, -1 inward, for the canonical (outward) normal of the patch </summary>
            internal double C(int pid, double side, double d)
            {
                int r = root[pid];
                return side > 0 ? cMax[r] + d : cMin[r] - d;
            }

            /// <summary> the point of the offset plane of the patch that lies along the normal of <paramref name="p"/> </summary>
            internal Vector3d Shift(Vector3d p, Vector3d nFace, int pid, double side, double d)
            {
                return p + (C(pid, side, d) - nFace.Dot(p)) * nFace;
            }

            /// <summary> the right-hand side, in units of d, of the plane of the patch in the local frame at vPos (the plane side * nFace . (x - vPos) &lt;= rhs * d) </summary>
            internal double CornerRhs(Vector3d vPos, Vector3d nFace, int pid, double side, double d)
            {
                return side * (C(pid, side, d) - nFace.Dot(vPos)) / d;
            }
        }

        internal static bool append_prism(DMesh3 dst, Vector3d a0, Vector3d b0, Vector3d c0,
            Vector3d a1, Vector3d b1, Vector3d c1, int idA, int idB, int idC, ref bool nonPositivePolyhedron)
        {
            if (ExactPredicates.Orient3d(a0, b0, c0, a1) <= 0)
                return false;
            int firstTri = dst.MaxTriangleID;
            int ia0 = dst.AppendVertex(a0), ib0 = dst.AppendVertex(b0), ic0 = dst.AppendVertex(c0);
            int ia1 = dst.AppendVertex(a1), ib1 = dst.AppendVertex(b1), ic1 = dst.AppendVertex(c1);
            dst.AppendTriangle(ia0, ic0, ib0);
            dst.AppendTriangle(ia1, ib1, ic1);
            append_canonical_quad(dst, ia0, ib0, ib1, ia1, idA, idB);
            append_canonical_quad(dst, ib0, ic0, ic1, ib1, idB, idC);
            append_canonical_quad(dst, ic0, ia0, ia1, ic1, idC, idA);
            Vector3d mid = (a0 + b0 + c0 + a1 + b1 + c1) * (1.0 / 6.0);
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid))
                nonPositivePolyhedron = true;
            return true;
        }

        /// <summary>
        /// Emits the closed convex mitered (or bevel-clamped) wedge along a convex dihedral edge (pa -> pb).
        /// Fast path emits an explicit extruded convex prism matching the adjacent face prisms bit-for-bit on their
        /// canonical diagonals; when an asymmetric endpoint face plane would be protruded by the miter (e.g. a hip
        /// roof ridge meeting a shallower hip face), the wedge is clipped cleanly against the violating endpoint plane(s).
        /// </summary>
        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, ref bool nonPositivePolyhedron, int[] patchId = null, PatchPlanes planes = null, WedgeClipBook book = null)
        {
            return emit_edge_wedge(dst, pa, pb, idA, idB, pc0, n1, n2, d, miterLimit, isNegSide,
                refTriA, refTriB, vertUmbrellas, vertTriToUmb, faceNormals,
                out bevelPlane, out _, out _, ref nonPositivePolyhedron, patchId, planes, null, book);
        }

        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, out Vector3d[] wedgeProfile, out bool wasEndpointClipped,
            ref bool nonPositivePolyhedron, int[] patchId = null, PatchPlanes planes = null, WedgeEnds ends = null, WedgeClipBook book = null)
        {
            return emit_edge_wedge(dst, pa, pb, idA, idB, pc0, n1, n2, d, miterLimit, isNegSide,
                refTriA, refTriB, vertUmbrellas, vertTriToUmb, faceNormals,
                out bevelPlane, out wedgeProfile, out wasEndpointClipped,
                ref nonPositivePolyhedron, patchId, planes, ends, book, null, out _);
        }

        internal static bool emit_edge_wedge(DMesh3 dst, Vector3d pa, Vector3d pb, int idA, int idB, Vector3d pc0,
            Vector3d n1, Vector3d n2, double d, double miterLimit, bool isNegSide, int refTriA, int refTriB,
            List<List<int>>[] vertUmbrellas, Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals,
            out (Vector3d n, double rhs)? bevelPlane, out Vector3d[] wedgeProfile, out bool wasEndpointClipped,
            ref bool nonPositivePolyhedron, int[] patchId, PatchPlanes planes, WedgeEnds ends, WedgeClipBook book,
            CertifiedOctree dropOctree, out bool droppedByOctree)
        {
            bevelPlane = null;
            wedgeProfile = null;
            wasEndpointClipped = false;
            droppedByOctree = false;

            // Cross-section polygon in cyclic order around (pb - pa): [0, d*n1, miter/bevel..., d*n2].
            var profile = new List<Vector3d>(5) { Vector3d.Zero, d * n1 };

            Vector3d sum = n1 + n2;
            double sumLen = sum.Length;
            Vector3d rim = Vector3d.Zero;
            bool bladeRim = book?.Blades != null && blade_rim_direction(pa, pb, pc0, n1, n2, miterLimit, out rim);
            if (bladeRim) {
                book.Blades.Used = true;
                bevelPlane = (rim, miterLimit * d);
                profile.Add(d * blade_bevel_point(rim, n1, miterLimit));
                profile.Add(d * blade_bevel_point(rim, n2, miterLimit));
            } else if (sumLen > 1e-12) {
                Vector3d u = sum / sumLen;
                // (#2051) the miter and bevel points are computed from the two normals in a fixed order (the lexicographically smaller one first), whichever of them the caller
                // lists first: the wedges of two collinear edges that meet at a vertex (a straight crease of two coplanar patches with a vertex in its middle) list the faces in
                // either order, and u . n1 and u . n2 differ in the last bit; the cap they share at that vertex then differed by an ulp, and the exact union kept the
                // hair-thin membrane between the two caps, a result vertex on the input surface
                bool swapped = n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z)));
                Vector3d m1 = swapped ? n2 : n1;
                double cosAlpha = MathUtil.Clamp(u.Dot(m1), 1e-15, 1.0);
                double miterRatio = 1.0 / cosAlpha;
                if (miterRatio <= miterLimit) {
                    profile.Add((d * miterRatio) * u);
                } else {
                    double sinAlpha = Math.Sqrt(Math.Max(0.0, 1.0 - cosAlpha * cosAlpha));
                    Vector3d w = m1 - cosAlpha * u;
                    double wLen = w.Length;
                    double s = sinAlpha > 1e-12 ? (1.0 - miterLimit * cosAlpha) / sinAlpha : 0.0;
                    if (sinAlpha > 1e-12 && wLen > 1e-12 && s > Math.Min(1e-7 * miterLimit, 1e-6)) {
                        w /= wLen;
                        // (b1 is near the smaller normal, b2 near the other: the profile lists the one near n1 first)
                        Vector3d bSmall = d * (miterLimit * u + s * w);
                        Vector3d bLarge = d * (miterLimit * u - s * w);
                        Vector3d b1 = swapped ? bLarge : bSmall;
                        Vector3d b2 = swapped ? bSmall : bLarge;
                        // Guard against double-precision rounding collapse at either endpoint (pa or pb) when d is near
                        // MinRelativeDistance: check all three fan triangles at both pa and pb symmetrically, falling back
                        // to the single-vertex bevel apex (d * miterLimit) * u instead of dropping the edge wedge.
                        Vector3d a0Chk = pa + profile[0], b0Chk = pb + profile[0];
                        int s0 = ExactPredicates.Orient3d(a0Chk, pa + profile[1], pa + b1, b0Chk);
                        int s1 = ExactPredicates.Orient3d(a0Chk, pa + b1, pa + b2, b0Chk);
                        int s2 = ExactPredicates.Orient3d(a0Chk, pa + b2, pa + d * n2, b0Chk);
                        int s0b = ExactPredicates.Orient3d(b0Chk, pb + b1, pb + profile[1], a0Chk);
                        int s1b = ExactPredicates.Orient3d(b0Chk, pb + b2, pb + b1, a0Chk);
                        int s2b = ExactPredicates.Orient3d(b0Chk, pb + d * n2, pb + b2, a0Chk);
                        bevelPlane = (u, miterLimit * d);
                        if (s0 != 0 && s1 == s0 && s2 == s0 && s0b == s0 && s1b == s0 && s2b == s0) {
                            profile.Add(b1);
                            profile.Add(b2);
                        } else {
                            profile.Add((d * miterLimit) * u);
                        }
                    } else {
                        bevelPlane = (u, miterLimit * d);
                        profile.Add((d * miterLimit) * u);
                    }
                }
            } else {
                // Exact or near-180-degree razor fold (n1 ~ -n2): emit orthogonal bevel cap at MiterLimit * d.
                if (!safe_normalize(pb - pa, out Vector3d edgeUnit, out _))
                    return false;
                // (the same normal whichever of the two the caller lists first, #2051: two collinear wedges share their cap at the vertex between them)
                Vector3d outDir = (n2.x < n1.x || (n2.x == n1.x && (n2.y < n1.y || (n2.y == n1.y && n2.z < n1.z))) ? n2 : n1).Cross(edgeUnit);
                double oLen = outDir.Length;
                if (!(oLen > 1e-12))
                    return false;
                Vector3d u = outDir / oLen;
                if (u.Dot(pc0 - pa) > 0)
                    u = -u;
                Vector3d b1 = d * (n1 + miterLimit * u);
                Vector3d b2 = d * (n2 + miterLimit * u);
                bevelPlane = (u, miterLimit * d);
                profile.Add(b1);
                profile.Add(b2);
            }

            profile.Add(d * n2);

            // Verify consistent strictly non-zero orientation across every fan triangle of the cross-section at both pa and pb.
            int k = profile.Count;
            Vector3d a0 = pa + profile[0], b0 = pb + profile[0];
            int firstSign = ExactPredicates.Orient3d(a0, pa + profile[1], pa + profile[2], b0);
            if (firstSign == 0 || ExactPredicates.Orient3d(b0, pb + profile[2], pb + profile[1], a0) != firstSign)
                return false;
            for (int i = 2; i < k - 1; ++i) {
                if (ExactPredicates.Orient3d(a0, pa + profile[i], pa + profile[i + 1], b0) != firstSign
                    || ExactPredicates.Orient3d(b0, pb + profile[i + 1], pb + profile[i], a0) != firstSign)
                    return false;
            }
            if (firstSign < 0) {
                Vector3d tmpP = pa; pa = pb; pb = tmpP;
                int tmpId = idA; idA = idB; idB = tmpId;
            }

            // The end-cap points at pa and pb. With the per-plane rule (planes != null) the two face points of the cross-section lie on the shifted planes of the two patches
            // (the same function the prism caps use, so the wedge face and the prism cap share their points bit for bit) and a miter apex is moved onto both.
            double sideSign = isNegSide ? -1.0 : +1.0;
            var ptsA = new Vector3d[k];
            var ptsB = new Vector3d[k];
            for (int i = 0; i < k; ++i) { ptsA[i] = pa + profile[i]; ptsB[i] = pb + profile[i]; }
            bool shiftedA = planes != null && patchId != null && refTriA >= 0 && planes.Has(patchId[refTriA]);
            bool shiftedB = planes != null && patchId != null && refTriB >= 0 && planes.Has(patchId[refTriB]);
            if (shiftedA || shiftedB) {
                int pidA = shiftedA ? patchId[refTriA] : -1, pidB = shiftedB ? patchId[refTriB] : -1;
                Vector3d fA = shiftedA ? faceNormals[refTriA] : n1, fB = shiftedB ? faceNormals[refTriB] : n2;
                if (shiftedA) { ptsA[1] = planes.Shift(pa, fA, pidA, sideSign, d); ptsB[1] = planes.Shift(pb, fA, pidA, sideSign, d); }
                if (shiftedB) { ptsA[k - 1] = planes.Shift(pa, fB, pidB, sideSign, d); ptsB[k - 1] = planes.Shift(pb, fB, pidB, sideSign, d); }
                if (bladeRim) {
                    // (#2062) the bevel points of a blade move with their face points onto the shifted planes, along the bevel plane: else the wedge's face is off the prism cap next to it by
                    // the spread of the patch, and the slivers between the two do not survive the rounding
                    for (int e = 0; e < 2; ++e) {
                        Vector3d q = e == 0 ? pa : pb;
                        Vector3d[] pts = e == 0 ? ptsA : ptsB;
                        if (shiftedA) pts[2] = q + (profile[2] + ((planes.Shift(q, fA, pidA, sideSign, d) - q).Dot(n1) - d) * blade_bevel_slide(rim, n1));
                        if (shiftedB) pts[3] = q + (profile[3] + ((planes.Shift(q, fB, pidB, sideSign, d) - q).Dot(n2) - d) * blade_bevel_slide(rim, n2));
                    }
                }
                if (k == 4 && ((shiftedA && shiftedB) || WedgeApexShiftConsistentEnabled)) {
                    double g = n1.Dot(n2), det = 1.0 - g * g;
                    if (det > 1e-6) {
                        for (int e = 0; e < 2; ++e) {
                            Vector3d q = e == 0 ? pa : pb;
                            double d1 = shiftedA ? (planes.Shift(q, fA, pidA, sideSign, d) - q).Dot(n1) - d : 0.0, d2 = shiftedB ? (planes.Shift(q, fB, pidB, sideSign, d) - q).Dot(n2) - d : 0.0;
                            Vector3d corr = ((d1 - g * d2) / det) * n1 + ((d2 - g * d1) / det) * n2;
                            if (e == 0) ptsA[2] = pa + profile[2] + corr; else ptsB[2] = pb + profile[2] + corr;
                        }
                        // (#2607) the cross-section with the moved apex must keep the orientation of the unshifted one at both ends. Where the two patches meet at a shallow angle
                        // and their shifts differ by more than d (1 - cos angle), the apex that is moved onto both shifted planes lies far beyond the two face points and the section is
                        // a bowtie: its inverted triangles stay in the union as a sheet pinched against the offset surface (Success with self-intersections). Then the apex keeps its
                        // miter position (it is off the shifted planes by at most the shift; the face points stay on them, shared with the prism caps)
                        if (!wedge_section_not_inverted(ptsA, ptsB, pa, pb, profile)) {
                            ptsA[2] = pa + profile[2];
                            ptsB[2] = pb + profile[2];
                        }
                    }
                }
                if (ends != null && (book == null || !book.Collecting)) { ends.IdA = idA; ends.IdB = idB; ends.AtA = ptsA; ends.AtB = ptsB; }
            }

            // Check whether any convex capping face plane (distinct from n1, n2, with n . (other - vPos) < 0)
            // in idA's or idB's umbrella(s) is violated by the unclipped wedge miter.
            List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes = null;
            collect_violated_endpoint_planes(idA, refTriA, refTriB, pa, pb, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals, patchId, ref clipPlanes);
            collect_violated_endpoint_planes(idB, refTriA, refTriB, pb, pa, profile, n1, n2, d, sideSign, vertUmbrellas, vertTriToUmb, faceNormals, patchId, ref clipPlanes);

            double clipEps = Math.Max(1e-11 * d, 1e-15 * Math.Max(max_abs(pa), max_abs(pb)));
            List<(Vector3d n, Vector3d origin, double offset, int patch)> ownPlanes = clipPlanes;
            List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> clipTapers = null;
            if (book != null) {
                var bookKey = (isNegSide, refTriA, refTriB);
                if (book.Collecting) {
                    // (first pass: the wedge is only planned, its cap polygons and clip planes are booked and it counts as not emitted)
                    book.Add(bookKey, new WedgeClipPlan { IdA = idA, IdB = idB, PtsA = ptsA, PtsB = ptsB, Eps = clipEps, Own = clipPlanes });
                    return false;
                }
                clipPlanes = book.Merge(bookKey, clipPlanes);
                clipTapers = book.TapersOf(bookKey);
            }

            for (int attempt = 0; attempt < 2 && clipPlanes != null; ++attempt) {
                // Asymmetric convex corner (e.g. hip roof ridge): clip wedge polyhedron directly in work coordinates
                // using origin-shifted plane evaluations so unclipped vertices stay bit-identical to adjacent face prisms
                // while clipEps remains tiny relative to d even at MinRelativeDistance (1e-12).
                var poly = ConvexPolyhedron.CreateExtrudedPrism(ptsA, ptsB, idA, idB, isNegSide);
                bool clippedAll = true;
                for (int i = 0; i < clipPlanes.Count && clippedAll; ++i) {
                    double clipOffset = clipPlanes[i].offset;
                    // (the clip plane of a face is its shifted plane: n . x <= sideSign * c)
                    if (planes != null && planes.Has(clipPlanes[i].patch))
                        clipOffset = sideSign * planes.C(clipPlanes[i].patch, sideSign, d) - clipPlanes[i].n.Dot(clipPlanes[i].origin);
                    double[] lift = clipTapers != null && WedgeClipPlan.TryGetTaper(clipTapers, clipPlanes[i], out var taper) ? taper_lifts(poly, taper, pa, pb, d) : null;
                    clippedAll = poly.Clip(clipPlanes[i].n, clipPlanes[i].origin, clipOffset, clipEps, capKind: 0, lift: lift);
                }
                if (clippedAll && WedgeWallBehindPrismEnabled)
                    put_clipped_wall_points_behind_prism_walls(poly, ptsA, ptsB, k, book);
                if (clippedAll) {
                    wasEndpointClipped = true;
                    return poly.EmitScaled(dst, Vector3d.Zero, 1.0, ref nonPositivePolyhedron, minVol6: 1e-12 * d * d * d,
                        outTriKinds: null, dropOctree: dropOctree, droppedByOctree: out droppedByOctree);
                }
                if (ReferenceEquals(clipPlanes, ownPlanes))
                    return false;
                // (planes inherited from a wedge that shares a cap must not remove this wedge: it goes on with its own planes, or none, as before #2579)
                clipPlanes = ownPlanes;
            }

            wedgeProfile = profile.ToArray();

            if (dropOctree != null && try_drop_wedge_prism_by_octree(dropOctree, ptsA, ptsB)) {
                droppedByOctree = true;
                return true;
            }

            int firstTri = dst.MaxTriangleID;
            var va = new int[k];
            var vb = new int[k];
            Vector3d vSum = Vector3d.Zero;
            for (int i = 0; i < k; ++i) {
                Vector3d pA = ptsA[i];
                Vector3d pB = ptsB[i];
                va[i] = dst.AppendVertex(pA);
                vb[i] = dst.AppendVertex(pB);
                vSum += pA + pB;
            }

            // End caps at pa (outward -edgeDir) and pb (outward +edgeDir)
            for (int i = 1; i < k - 1; ++i) {
                dst.AppendTriangle(va[0], va[i + 1], va[i]);
                dst.AppendTriangle(vb[0], vb[i], vb[i + 1]);
            }

            // Side quads with exact canonical diagonals matching both +n and -n face prisms
            for (int i = 0; i < k; ++i) {
                int j = (i + 1) % k;
                if (i == 0 && isNegSide) {
                    append_canonical_quad(dst, va[1], vb[1], vb[0], va[0], idA, idB);
                } else if (i == k - 1) {
                    if (isNegSide)
                        append_canonical_quad(dst, vb[k - 1], va[k - 1], va[0], vb[0], idB, idA);
                    else
                        append_canonical_quad(dst, va[0], vb[0], vb[k - 1], va[k - 1], idA, idB);
                } else {
                    append_canonical_quad(dst, vb[i], va[i], va[j], vb[j], idB, idA);
                }
            }
            Vector3d mid = vSum / (2.0 * k);
            if (!is_strictly_positive_polyhedron(dst, firstTri, mid))
                nonPositivePolyhedron = true;
            return true;
        }

        /// <summary>
        /// (#2607) false when a fan triangle of the wedge cross-section [apex, face 1, ..., face 2] at either end has the opposite orientation of the unshifted section
        /// (pa/pb + profile; the exact orientation test, a zero is not an inversion). The unshifted section is strictly oriented: emit_edge_wedge checked that before.
        /// A zero cannot matter: it means the moved apex lies on the ray of a face point and on that point's shifted plane, so it is the face point itself, and the degenerate section is not inverted.
        /// </summary>
        static bool wedge_section_not_inverted(Vector3d[] ptsA, Vector3d[] ptsB, Vector3d pa, Vector3d pb, List<Vector3d> profile)
        {
            int k = profile.Count;
            int firstSign = ExactPredicates.Orient3d(pa + profile[0], pa + profile[1], pa + profile[2], pb + profile[0]);
            for (int i = 1; i < k - 1; ++i) {
                if (ExactPredicates.Orient3d(ptsA[0], ptsA[i], ptsA[i + 1], ptsB[0]) == -firstSign
                    || ExactPredicates.Orient3d(ptsB[0], ptsB[i + 1], ptsB[i], ptsA[0]) == -firstSign)
                    return false;
            }
            return true;
        }

        /// <summary>
        /// (#2363) the lift of a tapered clip plane at every vertex of a wedge: zero on the shared cap, <c>farLift</c> on the other, linear between. The points of a cap get its value exactly
        /// (they lie in the cap plane only up to rounding), so the cut of the shared cap has the bits of the unlifted plane.
        /// </summary>
        internal static double[] taper_lifts(ConvexPolyhedron poly, (bool nearA, double farLift) taper, Vector3d pa, Vector3d pb, double d)
        {
            Vector3d near = taper.nearA ? pa : pb, edge = (taper.nearA ? pb : pa) - near;
            double len = edge.Length, tol = Math.Min(1e-3 * d, 0.25 * len);
            var lift = new double[poly.Verts.Count];
            for (int i = 0; i < lift.Length; ++i) {
                double along = edge.Dot(poly.Verts[i] - near) / len;
                lift[i] = Math.Abs(along) <= tol ? 0.0 : Math.Abs(along - len) <= tol ? taper.farLift : taper.farLift * (along / len);
            }
            return lift;
        }

        /// <summary> one planned wedge: its two end cap polygons (the points that are emitted, [apex, face 1, ..., face 2]) and its clip planes </summary>
        internal sealed class WedgeClipPlan
        {
            public int IdA, IdB;
            public Vector3d[] PtsA, PtsB;
            public double Eps;
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Own;
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Extra;
            public bool Shared;
            /// <summary> (#2363) the planes of <see cref="Extra"/> that rise along this wedge, with the end of the shared cap and the lift of the plane at the other end </summary>
            public List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> Tapers;

            internal static bool TryGetTaper(List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> tapers,
                (Vector3d n, Vector3d origin, double offset, int patch) q, out (bool nearA, double farLift) taper)
            {
                if (tapers != null)
                    for (int i = 0; i < tapers.Count; ++i)
                        if (WedgeClipBook.same_plane(tapers[i].plane, q)) { taper = (tapers[i].nearA, tapers[i].farLift); return true; }
                taper = default;
                return false;
            }
        }

        /// <summary>
        /// (#2579) Two wedges of the same two offset planes that meet at a vertex (the two halves of a straight crease with a vertex in its middle) have the same end cap there: the
        /// same points, opposite in orientation, listed in either order (the face order of the two halves decides), fanned from the apex, so the exact union cancels them. The points
        /// of a cap are only coplanar up to the rounding of the input, so the cancellation needs the two caps to be the same polygon. A wedge that a clip plane (a face next to
        /// its other end that the miter would protrude past) also cuts at this cap has a clipped polygon there, the other wedge the whole one: the two triangulations of the nearly
        /// coplanar points enclose a sliver the union keeps, a hair-thin membrane with its apex at the vertex, a result vertex on the input surface. The book plans every wedge
        /// first, then lets each clip plane that splits a cap (points strictly on both sides) clip all wedges that share that cap, until no wedge gets a plane it has not; a wedge
        /// that exchanges planes clips them in one canonical order.
        /// (#2363) A wedge collects a plane only if the plane falls away along its edge, so that every point it removes is more than d from the edge. Along the wedge on the other side
        /// of the shared cap the same plane may rise (a boss whose corner touches the edge of a box: each half of the edge has a face of the boss as clip plane): there it would cut the
        /// miter lower and lower and then the edge itself, down to the input. Such a plane is tapered: at the shared cap it is the same plane, bit for bit, so the caps still cancel, and
        /// toward the other end it is lifted linearly until it is clear of the cap there. The points it removes lie above the cut of the shared cap, so more than d from the edge, and the
        /// other end stays whole, so the plane is not passed on from there.
        /// </summary>
        internal sealed class WedgeClipBook
        {
            public bool Collecting;
            /// <summary> (#2062) the joins at the blades of the mesh, or null: the wedges have the bevel direction of n1 + n2 </summary>
            public BladeJoins Blades;
            /// <summary> (#2979) the result of the wall nudge by the bits of the clipped point, so that wedges that share an end cap move a shared split point alike. </summary>
            public readonly Dictionary<(long, long, long), Vector3d> NudgeMap = new Dictionary<(long, long, long), Vector3d>();
            /// <summary> (#2363) after Propagate: some wedge took over a clip plane that rises along it </summary>
            public bool HasTapers { get { for (int i = 0; i < plans.Count; ++i) if (plans[i].Tapers != null) return true; return false; } }
            public int Count => plans.Count;
            readonly Dictionary<(bool, int, int), WedgeClipPlan> byKey = new Dictionary<(bool, int, int), WedgeClipPlan>();
            readonly List<WedgeClipPlan> plans = new List<WedgeClipPlan>();

            public void Add((bool, int, int) key, WedgeClipPlan plan)
            {
                if (byKey.ContainsKey(key))
                    return;
                byKey[key] = plan;
                plans.Add(plan);
            }

            internal static bool same_plane((Vector3d n, Vector3d origin, double offset, int patch) a, (Vector3d n, Vector3d origin, double offset, int patch) b)
            {
                return a.n == b.n && a.origin == b.origin && a.offset == b.offset && a.patch == b.patch;
            }

            static bool has_plane(WedgeClipPlan p, (Vector3d n, Vector3d origin, double offset, int patch) q)
            {
                if (p.Own != null)
                    for (int i = 0; i < p.Own.Count; ++i) if (same_plane(p.Own[i], q)) return true;
                if (p.Extra != null)
                    for (int i = 0; i < p.Extra.Count; ++i) if (same_plane(p.Extra[i], q)) return true;
                return false;
            }

            // the same polygon: the same points in the same order, or in the reverse order after the apex (the two halves of a crease list their faces in either order)
            internal static bool same_cap(Vector3d[] a, Vector3d[] b)
            {
                if (a.Length != b.Length || a[0] != b[0]) return false;
                bool same = true, reversed = true;
                for (int i = 1; i < a.Length && (same || reversed); ++i) {
                    if (a[i] != b[i]) same = false;
                    if (a[i] != b[a.Length - i]) reversed = false;
                }
                return same || reversed;
            }

            // (the plane has cap points strictly on both sides: the same signed distance as ConvexPolyhedron.Clip)
            static bool splits_cap((Vector3d n, Vector3d origin, double offset, int patch) q, Vector3d[] cap, double eps)
            {
                bool hasOrigin = q.origin != Vector3d.Zero;
                bool outside = false, inside = false;
                for (int i = 0; i < cap.Length; ++i) {
                    double dist = hasOrigin ? q.n.Dot(cap[i] - q.origin) - q.offset : q.n.Dot(cap[i]) - q.offset;
                    if (dist > eps) outside = true;
                    else if (dist < -eps) inside = true;
                }
                return outside && inside;
            }

            public void Propagate()
            {
                // the wedge ends at each vertex, in the order the wedges were planned
                var atVertex = new Dictionary<int, List<(WedgeClipPlan p, bool atA)>>();
                for (int i = 0; i < plans.Count; ++i) {
                    var p = plans[i];
                    if (!atVertex.TryGetValue(p.IdA, out var la)) atVertex[p.IdA] = la = new List<(WedgeClipPlan p, bool atA)>(2);
                    la.Add((p, true));
                    if (!atVertex.TryGetValue(p.IdB, out var lb)) atVertex[p.IdB] = lb = new List<(WedgeClipPlan p, bool atA)>(2);
                    lb.Add((p, false));
                }
                // the groups of wedge ends with the same cap polygon at a vertex, each group listed from its first member
                var groups = new List<List<(WedgeClipPlan p, bool atA)>>();
                for (int i = 0; i < plans.Count; ++i) {
                    for (int side = 0; side < 2; ++side) {
                        var p = plans[i];
                        bool atA = side == 0;
                        var members = atVertex[atA ? p.IdA : p.IdB];
                        if (members.Count < 2)
                            continue;
                        Vector3d[] cap = atA ? p.PtsA : p.PtsB;
                        var g = new List<(WedgeClipPlan p, bool atA)>(members.Count);
                        bool first = true;
                        for (int j = 0; j < members.Count; ++j) {
                            if (!same_cap(members[j].atA ? members[j].p.PtsA : members[j].p.PtsB, cap))
                                continue;
                            if (ReferenceEquals(members[j].p, p) && members[j].atA == atA)
                                first = g.Count == 0;
                            g.Add(members[j]);
                        }
                        if (first && g.Count >= 2)
                            groups.Add(g);
                    }
                }
                bool changed = true;
                while (changed) {
                    changed = false;
                    for (int gi = 0; gi < groups.Count; ++gi) {
                        var g = groups[gi];
                        for (int ai = 0; ai < g.Count; ++ai) {
                            var a = g[ai];
                            int nOwn = a.p.Own != null ? a.p.Own.Count : 0;
                            int count = nOwn + (a.p.Extra != null ? a.p.Extra.Count : 0);
                            for (int qi = 0; qi < count; ++qi) {
                                var q = qi < nOwn ? a.p.Own[qi] : a.p.Extra[qi - nOwn];
                                if (!splits_cap(q, a.atA ? a.p.PtsA : a.p.PtsB, a.p.Eps))
                                    continue;
                                if (WedgeClipPlan.TryGetTaper(a.p.Tapers, q, out var t) && t.nearA != a.atA)
                                    continue;   // (lifted clear of this cap)
                                for (int bi = 0; bi < g.Count; ++bi) {
                                    var b = g[bi].p;
                                    if (bi == ai || ReferenceEquals(b, a.p) || has_plane(b, q))
                                        continue;
                                    if (b.Extra == null) b.Extra = new List<(Vector3d n, Vector3d origin, double offset, int patch)>(2);
                                    b.Extra.Add(q);
                                    Vector3d[] nearCap = g[bi].atA ? b.PtsA : b.PtsB, farCap = g[bi].atA ? b.PtsB : b.PtsA;
                                    if (q.n.Dot(farCap[0] - nearCap[0]) > 0.0) {
                                        if (b.Tapers == null) b.Tapers = new List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)>(2);
                                        b.Tapers.Add((q, g[bi].atA, taper_far_lift(q, farCap)));
                                    }
                                    b.Shared = a.p.Shared = true;
                                    changed = true;
                                }
                            }
                        }
                    }
                }
            }

            // (the highest point of the far cap over the plane, and 1 % of d more: the plane that clips is the shifted one of the patch, up to 0.1 % of d off)
            static double taper_far_lift((Vector3d n, Vector3d origin, double offset, int patch) q, Vector3d[] farCap)
            {
                double max = double.NegativeInfinity;
                for (int i = 0; i < farCap.Length; ++i) max = Math.Max(max, q.n.Dot(farCap[i] - q.origin) - q.offset);
                return max + 0.01 * Math.Abs(q.offset);
            }

            /// <summary> the tapered planes of a wedge (null: none) </summary>
            public List<((Vector3d n, Vector3d origin, double offset, int patch) plane, bool nearA, double farLift)> TapersOf((bool, int, int) key)
            {
                return byKey.TryGetValue(key, out var p) ? p.Tapers : null;
            }

            /// <summary> the clip planes of a wedge in the second pass: its own, with those of the wedges it shares caps with, in one canonical order where planes are exchanged </summary>
            public List<(Vector3d n, Vector3d origin, double offset, int patch)> Merge((bool, int, int) key,
                List<(Vector3d n, Vector3d origin, double offset, int patch)> own)
            {
                if (!byKey.TryGetValue(key, out var p) || !p.Shared)
                    return own;
                var all = new List<(Vector3d n, Vector3d origin, double offset, int patch)>();
                if (own != null) all.AddRange(own);
                if (p.Extra != null)
                    for (int i = 0; i < p.Extra.Count; ++i) {
                        bool dup = false;
                        for (int j = 0; j < all.Count && !dup; ++j) dup = same_plane(all[j], p.Extra[i]);
                        if (!dup) all.Add(p.Extra[i]);
                    }
                all.Sort(compare_planes);
                return all;
            }

            static int compare_planes((Vector3d n, Vector3d origin, double offset, int patch) a, (Vector3d n, Vector3d origin, double offset, int patch) b)
            {
                int c = lex_compare_vec(a.n, b.n);
                if (c != 0) return c;
                c = lex_compare_vec(a.origin, b.origin);
                if (c != 0) return c;
                c = a.offset.CompareTo(b.offset);
                return c != 0 ? c : a.patch.CompareTo(b.patch);
            }
        }

        static void collect_violated_endpoint_planes(int vId, int refTriA, int refTriB, Vector3d vPos, Vector3d otherPos,
            List<Vector3d> profile, Vector3d n1, Vector3d n2, double d, double sideSign, List<List<int>>[] vertUmbrellas,
            Dictionary<long, int> vertTriToUmb, Vector3d[] faceNormals, int[] patchId,
            ref List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes)
        {
            if (vertUmbrellas[vId] == null)
                return;
            if (!safe_normalize(otherPos - vPos, out Vector3d edgeUnit, out _))
                return;

            int patchA = (patchId != null && refTriA >= 0 && refTriA < patchId.Length) ? patchId[refTriA] : -1;
            int patchB = (patchId != null && refTriB >= 0 && refTriB < patchId.Length) ? patchId[refTriB] : -1;
            int uiA = vertTriToUmb.TryGetValue(vt_key(vId, refTriA), out int aIdx) ? aIdx : -1;
            int uiB = (refTriB != refTriA && vertTriToUmb.TryGetValue(vt_key(vId, refTriB), out int bIdx)) ? bIdx : -1;
            if (uiA >= 0)
                collect_violated_umbrella_planes(vertUmbrellas[vId][uiA], vPos, edgeUnit, profile, n1, n2, patchA, patchB, d, sideSign, faceNormals, patchId, ref clipPlanes);
            if (uiB >= 0 && uiB != uiA)
                collect_violated_umbrella_planes(vertUmbrellas[vId][uiB], vPos, edgeUnit, profile, n1, n2, patchA, patchB, d, sideSign, faceNormals, patchId, ref clipPlanes);
        }

        static void collect_violated_umbrella_planes(List<int> umb, Vector3d vPos, Vector3d edgeUnit,
            List<Vector3d> profile, Vector3d n1, Vector3d n2, int patchA, int patchB, double d, double sideSign,
            Vector3d[] faceNormals, int[] patchId, ref List<(Vector3d n, Vector3d origin, double offset, int patch)> clipPlanes)
        {
            // Trigger clipping only for convex endpoint capping planes (n . edgeUnit < 0) that the unclipped
            // miter genuinely protrudes past (> 0.1% of d). Never clip against concave walls rising along the edge.
            double tol = d * (1.0 + 1e-3);
            for (int i = 0; i < umb.Count; ++i) {
                int tid = umb[i];
                int pid = (patchId != null && tid >= 0 && tid < patchId.Length) ? patchId[tid] : -1;
                Vector3d n = sideSign * faceNormals[tid];
                if (is_same_offset_plane(pid, n, patchA, n1) || is_same_offset_plane(pid, n, patchB, n2))
                    continue;
                if (n.Dot(edgeUnit) >= -1e-6)
                    continue;
                bool violated = false;
                for (int p = 1; p < profile.Count; ++p) {
                    if (n.Dot(profile[p]) > tol) {
                        violated = true;
                        // Stryker disable once Statement: violated is already true, so the remaining profile points cannot change it
                        break;
                    }
                }
                if (violated) {
                    if (clipPlanes == null) clipPlanes = new List<(Vector3d, Vector3d, double, int)>(2);
                    bool dup = false;
                    for (int c = 0; c < clipPlanes.Count; ++c) {
                        if (is_same_offset_plane(clipPlanes[c].patch, clipPlanes[c].n, pid, n)
                            && Math.Abs(n.Dot(vPos - clipPlanes[c].origin) + (d - clipPlanes[c].offset)) <= 1e-9 * d) {
                            dup = true;
                            // Stryker disable once Statement: dup is already true; the remaining planes cannot unset it
                            break;
                        }
                    }
                    if (!dup) clipPlanes.Add((n, vPos, d, pid));
                }
            }
        }
    }
}
