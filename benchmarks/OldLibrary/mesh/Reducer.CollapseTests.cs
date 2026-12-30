using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
	public partial class Reducer
	{
        // PreventFoldOver: per vertex, the sum of the area-weighted input normals (cross products) it has absorbed, and
        // the sum of their lengths; taken at the start of each reduction, summed on every collapse (serial, so
        // deterministic)
        Vector3d[] refNormals;
        double[] refLengths;

        // MinCollapseTriangleAreaRelative -> the absolute area bound, from the bounds of the triangles at the start of the reduction
        // (later bounds are never larger: the bound is the stricter one)
        // MinComponentVolumeRelative: the triangles of the closed components of near-zero volume (FlatComponentTriangles) as of the
        // start of the reduction; no collapse removes or moves them. Their orientation is the sign of a volume that is rounding noise, and
        // a collapse can flip it (#3108, PrintPrep 78533). Private state of this reducer, not part of the caller's constraints
        HashSet<int> flatTriangles;
        bool[] flatVertices;

        void freeze_flat_components()
        {
            flatTriangles = FlatComponentTriangles(mesh, MinComponentVolumeRelative);
            flatVertices = null;
            if (flatTriangles == null)
                return;
            flatVertices = new bool[mesh.MaxVertexID];
            foreach (int t in flatTriangles) {
                Index3i tr = mesh.GetTriangle(t);
                flatVertices[tr.a] = flatVertices[tr.b] = flatVertices[tr.c] = true;
            }
        }

        bool is_flat_triangle(int t) => flatTriangles != null && t != DMesh3.InvalidID && flatTriangles.Contains(t);
        bool is_flat_vertex(int v) => flatVertices != null && v < flatVertices.Length && flatVertices[v];

        /// <summary> the triangles of the closed components whose |volume| is below rel times their own box diagonal cubed; null if none or rel is not positive </summary>
        internal static HashSet<int> FlatComponentTriangles(DMesh3 mesh, double rel)
        {
            if (!(rel > 0))
                return null;
            HashSet<int> flat = null;
            var cc = new MeshConnectedComponents(mesh);
            cc.FindConnectedT();
            foreach (var comp in cc.Components) {
                int[] tris = comp.Indices;
                bool closed = true;
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in tris) {
                    Index3i te = mesh.GetTriEdges(t);
                    if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c)) { closed = false; break; }
                    box.Contain(mesh.GetTriBounds(t));
                }
                if (!closed || tris.Length == 0)
                    continue;
                Vector3d o = box.Center;
                double vol = 0;
                foreach (int t in tris) {
                    Index3i tr = mesh.GetTriangle(t);
                    Vector3d a = mesh.GetVertex(tr.a) - o, b = mesh.GetVertex(tr.b) - o, c = mesh.GetVertex(tr.c) - o;
                    vol += a.Dot(b.Cross(c)) / 6.0;
                }
                double d = box.DiagonalLength;
                if (!(Math.Abs(vol) < rel * d * d * d))
                    continue;
                if (flat == null)
                    flat = new HashSet<int>();
                foreach (int t in tris)
                    flat.Add(t);
            }
            return flat;
        }

        void ensure_min_collapse_area()
        {
            MinCollapseTriangleArea = min_area_from_bounds(MinCollapseTriangleAreaRelative);
        }

        void ensure_reference_normals()
        {
            freeze_flat_components();
            ensure_min_collapse_area();
            if (PreventFoldOver == false) {
                refNormals = null; refLengths = null;
                return;
            }
            if (SeedReferenceNormals != null) {
                refNormals = new Vector3d[mesh.MaxVertexID];
                refLengths = new double[mesh.MaxVertexID];
                Array.Copy(SeedReferenceNormals, refNormals, Math.Min(refNormals.Length, SeedReferenceNormals.Length));
                Array.Copy(SeedReferenceLengths, refLengths, Math.Min(refLengths.Length, SeedReferenceLengths.Length));
                return;
            }
            ComputeReferenceNormals(mesh, out refNormals, out refLengths);
        }

        /// <summary>
        /// (PartitionedReduction) PreventFoldOver: these reference normals and lengths per vertex instead of the mesh's own
        /// (a reduction that continues one done in pieces keeps what the vertices absorbed); null: from the mesh
        /// </summary>
        internal Vector3d[] SeedReferenceNormals;
        internal double[] SeedReferenceLengths;
        internal Vector3d[] ReferenceNormals { get { return refNormals; } }
        internal double[] ReferenceLengths { get { return refLengths; } }

        // the reference of PreventFoldOver: per vertex, the sum of the cross products of its triangles and of their lengths
        internal static void ComputeReferenceNormals(DMesh3 mesh, out Vector3d[] normals, out double[] lengths)
        {
            normals = new Vector3d[mesh.MaxVertexID];
            lengths = new double[mesh.MaxVertexID];
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            foreach (int t in mesh.TriangleIndices()) {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                double l = length(n);
                Index3i tv = mesh.GetTriangle(t);
                normals[tv.a] += n; normals[tv.b] += n; normals[tv.c] += n;
                lengths[tv.a] += l; lengths[tv.b] += l; lengths[tv.c] += l;
            }
        }

        // |v| without overflow or underflow (scaled by its largest coordinate first: exact for power-of-2 scalings)
        static double length(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0) || double.IsInfinity(m)) return m > 0 ? double.PositiveInfinity : 0;
            v /= m;
            return m * v.Length;
        }

        // v / (its largest |coordinate|) (exact for power-of-2 scalings of v); v if that is 0 or not finite
        static Vector3d scaled(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            return (m > 0 && !double.IsInfinity(m)) ? v / m : v;
        }

        // v / |v| without overflow or underflow; 0 for v = 0 or not finite
        static Vector3d unit(Vector3d v)
        {
            double m = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            if (!(m > 0) || double.IsInfinity(m)) return Vector3d.Zero;
            v /= m;
            return v / v.Length;
        }

        // the boundary edges of triangle t (around vid) after vid is merged with vother: an edge vid-w becomes the
        // merge of vid-w and vother-w (if that exists, w is a corner of a removed triangle), a boundary edge if either is
        int boundary_edges_after(Index3i t, int vid, int vother)
        {
            int n = 0;
            for (int k = 0; k < 3; ++k) {
                int p = t[k], q = t[(k + 1) % 3];
                if (p != vid && q != vid) {
                    if (is_boundary_edge(p, q)) ++n;
                } else {
                    int w = (p == vid) ? q : p;
                    if (is_boundary_edge(vid, w) || is_boundary_edge(vother, w)) ++n;
                }
            }
            return n;
        }

        bool is_boundary_edge(int p, int q)
        {
            int eid = mesh.FindEdge(p, q);
            return eid != DMesh3.InvalidID && mesh.IsBoundaryEdge(eid);
        }

        // PreventFoldOver: would a triangle around vid (other than tc, td), with vid moved to newv and merged with
        // vother, turn away from its reference normal?
        bool collapse_turns_from_reference(int vid, int vother, ref Vector3d newv, int tc, int td)
        {
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            Vector3d merged = refNormals[vid] + refNormals[vother];
            double mergedLength = refLengths[vid] + refLengths[vother];
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                if (tid == tc || tid == td)
                    continue;
                Index3i t = mesh.GetTriangle(tid);
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                if (t.a == vid) va = newv; else if (t.b == vid) vb = newv; else vc = newv;
                if (turns_from_reference(t, ref va, ref vb, ref vc, vid, vother, ref merged, mergedLength))
                    return true;
            }
            return false;
        }

        // PreventFoldOver for one new triangle t (vid at its new position, so va, vb, vc are the new corners)
        bool turns_from_reference(Index3i t, ref Vector3d va, ref Vector3d vb, ref Vector3d vc, int vid, int vother,
            ref Vector3d merged, double mergedLength)
        {
            Vector3d r = Vector3d.Zero;
            double rl = 0;
            for (int k = 0; k < 3; ++k) {
                int v = t[k];
                if (v == vid) {
                    r += merged; rl += mergedLength;
                } else {
                    r += refNormals[v]; rl += refLengths[v];
                }
            }
            // no reference here (the usual flip check still applies): the absorbed normals nearly cancel, or they
            // have no length (zero-area input) or overflowed
            double lr = length(r);
            if (!(rl > 0) || double.IsInfinity(rl) || double.IsInfinity(lr) || !(lr >= ReferenceNormalMinLength * rl))
                return false;
            // (a new normal that overflowed, at coordinates beyond about 1e154, is left to the usual check too)
            Vector3d n = (vb - va).Cross(vc - va);
            if (!n.IsFinite)
                return false;
            // the sign needs no unit vectors (r scaled by its largest coordinate: no overflow, exact under 2^k
            // scalings); the boundary rule, rarely reached, does
            double sign = n.Dot(scaled(r));
            if (double.IsNaN(sign))
                return false;
            if (!(sign > 0))
                return true;
            return HaveBoundary && BoundaryTriangleMinNormalDot > 0 && !(unit(n).Dot(unit(r)) > BoundaryTriangleMinNormalDot)
                && boundary_edges_after(t, vid, vother) >= 2;
        }

        /// <summary> (tests) one pass over each one-ring for the flip and the PreventFoldOver checks; false: two </summary>
        internal bool FusedFoldCheck = true;

        // collapse_creates_flip_or_invalid and collapse_turns_from_reference in one pass over the one-ring of vid (the
        // same decision: the collapse is refused if either refuses it, and both visit the same triangles)
        bool collapse_creates_flip_invalid_or_fold(int vid, int vother, ref Vector3d newv, int tc, int td)
        {
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            Vector3d merged = refNormals[vid] + refNormals[vother];
            double mergedLength = refLengths[vid] + refLengths[vother];
            foreach (int tid in mesh.VtxTrianglesFast(vid)) {
                if (tid == tc || tid == td)
                    continue;
                Index3i curt = mesh.GetTriangle(tid);
                if (curt.a == vother || curt.b == vother || curt.c == vother)
                    return true;        // invalid nbrhood for collapse
                mesh.GetTriVertices(tid, ref va, ref vb, ref vc);
                // (as collapse_creates_flip_or_invalid)
                double f = flip_edge_scale(ref va, ref vb, ref vc);
                Vector3d ncur = ((vb - va) * f).Cross((vc - va) * f);
                Vector3d nnew;
                if (curt.a == vid) nnew = ((vb - newv) * f).Cross((vc - newv) * f);
                else if (curt.b == vid) nnew = ((newv - va) * f).Cross((vc - va) * f);
                else if (curt.c == vid) nnew = ((vb - va) * f).Cross((newv - va) * f);
                else throw new Exception("should never be here!");
                if (edge_flip_metric(ref ncur, ref nnew) <= edge_flip_tol)
                    return true;
                if (MinCollapseTriangleQuality > 0 || MinCollapseTriangleArea > 0) {
                    Vector3d na = (curt.a == vid) ? newv : va, nb = (curt.b == vid) ? newv : vb, nc = (curt.c == vid) ? newv : vc;
                    if (MinCollapseTriangleQuality > 0 && collapse_quality_rejects(TriangleQuality(ref na, ref nb, ref nc), ref va, ref vb, ref vc))
                        return true;
                    if (MinCollapseTriangleArea > 0 && collapse_area_rejects(ref na, ref nb, ref nc, ref va, ref vb, ref vc))
                        return true;
                }
                if (curt.a == vid) va = newv; else if (curt.b == vid) vb = newv; else vc = newv;
                if (turns_from_reference(curt, ref va, ref vb, ref vc, vid, vother, ref merged, mergedLength))
                    return true;
            }
            return false;
        }

        // Exact edge-pairing templates for a closed, consistently oriented 6-triangle bipyramid (vertices 0=v3, 1=v4, 2=c, 3=d, 4=e)
        // collapsing along (v3, v4) to a 4-triangle tetrahedron (vertices 0=newPos, 1=c, 2=d, 3=e).
        static readonly int[] Bipyramid6Corners = {
            0, 1, 2,
            1, 0, 3,
            0, 2, 3,
            2, 1, 4,
            1, 3, 4,
            3, 2, 4
        };
        static readonly int[] Tet4Corners = {
            0, 1, 2,
            1, 0, 3,
            0, 2, 3,
            2, 1, 3
        };

        static bool tri_has_directed(Index3i t, int u, int v, int w)
        {
            return (t.a == u && t.b == v && t.c == w)
                || (t.b == u && t.c == v && t.a == w)
                || (t.c == u && t.a == v && t.b == w);
        }

        static bool tri_has_directed_edge(Index3i t, int u, int v, out int w)
        {
            if (t.a == u && t.b == v) { w = t.c; return true; }
            if (t.b == u && t.c == v) { w = t.a; return true; }
            if (t.c == u && t.a == v) { w = t.b; return true; }
            w = DMesh3.InvalidID;
            return false;
        }

        /// <summary>
        /// returns true if collapsing interior edge [a, b] (triangles t0, t1) turns a closed, consistently oriented
        /// 6-triangle edge-closed lobe (bipyramid) into a 4-triangle tetrahedron whose exact signed volume sign differs from
        /// before (inverted or flattened to zero volume). Every pair of triangles in a 4-triangle tetrahedron shares an edge, so
        /// pairwise self-intersection checks cannot detect this inversion, and normal-dot/fold checks can miss it once absorbed
        /// reference normals cancel. O(1) and exact via ExactPredicates.VolumeSign (scale-invariant, zero tolerance).
        /// </summary>
        bool collapse_inverts_closed_shell_to_tet(int a, int b, int t0, int t1, ref Vector3d newPos)
        {
            if (!newPos.IsFinite)
                return false;
            int ea = mesh.GetVtxEdgeCount(a), eb = mesh.GetVtxEdgeCount(b);
            if (!((ea == 3 && eb == 4) || (ea == 4 && eb == 3)))
                return false;
            int na = mesh.GetVtxTriangleCount(a), nb = mesh.GetVtxTriangleCount(b);
            if (!((na == 3 && nb == 4) || (na == 4 && nb == 3)))
                return false;

            int v3 = (na == 3) ? a : b;
            int v4 = (na == 3) ? b : a;

            Index3i T0 = mesh.GetTriangle(t0);
            Index3i T1 = mesh.GetTriangle(t1);
            int c, d;
            if (!tri_has_directed_edge(T0, v3, v4, out c)) {
                Index3i tmp = T0; T0 = T1; T1 = tmp;
                if (!tri_has_directed_edge(T0, v3, v4, out c))
                    return false;
            }
            if (!tri_has_directed_edge(T1, v4, v3, out d) || d == c)
                return false;

            // v3 (degree 3) has one surviving triangle t3 = (v3, c, d)
            int t3Id = DMesh3.InvalidID;
            foreach (int tid in mesh.VtxTrianglesFast(v3)) {
                if (tid == t0 || tid == t1) continue;
                t3Id = tid;
                break;
            }
            if (t3Id == DMesh3.InvalidID || !tri_has_directed(mesh.GetTriangle(t3Id), v3, c, d))
                return false;

            // v4 (degree 4) has two surviving triangles t4a = (c, v4, e) and t4b = (v4, d, e)
            int t4aId = DMesh3.InvalidID, t4bId = DMesh3.InvalidID;
            int eA = DMesh3.InvalidID, eB = DMesh3.InvalidID;
            foreach (int tid in mesh.VtxTrianglesFast(v4)) {
                if (tid == t0 || tid == t1) continue;
                Index3i tri = mesh.GetTriangle(tid);
                int w;
                if (t4aId == DMesh3.InvalidID && tri_has_directed_edge(tri, c, v4, out w)) {
                    t4aId = tid; eA = w;
                } else if (t4bId == DMesh3.InvalidID && tri_has_directed_edge(tri, v4, d, out w)) {
                    t4bId = tid; eB = w;
                } else {
                    return false;
                }
            }
            if (t4aId == DMesh3.InvalidID || t4bId == DMesh3.InvalidID || eA != eB)
                return false;
            int e = eA;
            if (e == v3 || e == v4 || e == c || e == d)
                return false;

            // Opposite face across edge (c, d) must close the 6-triangle component as tOpp = (d, c, e)
            int ecd = mesh.FindEdgeFromTri(c, d, t3Id);
            if (ecd == DMesh3.InvalidID)
                return false;
            Index2i ecdT = mesh.GetEdgeT(ecd);
            int tOppId = (ecdT.a == t3Id) ? ecdT.b : (ecdT.b == t3Id ? ecdT.a : DMesh3.InvalidID);
            if (tOppId == DMesh3.InvalidID || tOppId == t0 || tOppId == t1 || tOppId == t3Id || tOppId == t4aId || tOppId == t4bId)
                return false;
            if (!tri_has_directed(mesh.GetTriangle(tOppId), d, c, e))
                return false;

            Vector3d p3 = mesh.GetVertex(v3);
            Vector3d p4 = mesh.GetVertex(v4);
            Vector3d pC = mesh.GetVertex(c);
            Vector3d pD = mesh.GetVertex(d);
            Vector3d pE = mesh.GetVertex(e);

            double[] xyzBefore = {
                p3.x, p3.y, p3.z,
                p4.x, p4.y, p4.z,
                pC.x, pC.y, pC.z,
                pD.x, pD.y, pD.z,
                pE.x, pE.y, pE.z
            };
            int signBefore = ExactPredicates.VolumeSign(xyzBefore, Bipyramid6Corners);
            if (signBefore == 0)
                return false;

            double[] xyzAfter = {
                newPos.x, newPos.y, newPos.z,
                pC.x, pC.y, pC.z,
                pD.x, pD.y, pD.z,
                pE.x, pE.y, pE.z
            };
            int signAfter = ExactPredicates.VolumeSign(xyzAfter, Tet4Corners);
            return signAfter != signBefore;
        }

        protected void ensure_deviation_reference()
        {
            if (MaxDeviation > 0 && deviationTarget == null) {
                SetDeviationReference(mesh);
                if (MaxDeviationTwoSided && (two_sided_asked == true || two_sided_not_supported() == null))
                    ReducerReverseCoverage.TryCreate(deviationTarget.Mesh, mesh, MaxDeviation, out reverseCoverage);
            }
            ensure_two_sided_coverage();
        }

        // the reverse direction of MaxDeviationTwoSided (null if off, or until the first reduction with it)
        internal ReducerReverseCoverage reverseCoverage;
        bool two_sided_active { get { return MaxDeviationTwoSided && MaxDeviation > 0; } }

        // why the settings rule out the second direction; null: they do not
        string two_sided_not_supported()
        {
            if (target != null && ProjectionMode == TargetProjectionMode.AfterRefinement)
                return "a ProjectionTarget projected after the reduction (ProjectionMode AfterRefinement) moves vertices without the check";
            if (PairCoincidentVertices)
                return "PairCoincidentVertices is not supported";
            if (two_sided_asked == null && GetType() != typeof(Reducer))
                return "a derived class may change the mesh in a way the check does not see";
            return null;
        }

        // the cases where the two-sided bound cannot be kept (see MaxDeviationTwoSided): a caller who asked for it gets an
        // exception, the default goes on one-sided
        void ensure_two_sided_coverage()
        {
            if (two_sided_active == false)
                return;
            string why = two_sided_not_supported();
            if (why == null && reverseCoverage == null)
                why = "it needs the deviation reference taken from the mesh at the first reduction with the option set (not one from SetDeviationReference or from a reduction without it)";
            if (why == null && reverseCoverage.Eps != MaxDeviation)
                why = "MaxDeviation changed since the first two-sided reduction";
            if (why == null && reverseCoverage.Stamp != mesh.ShapeTimestamp)
                why = "the mesh was changed since the last two-sided reduction (outside the Reducer, or by a reduction with the option off)";
            if (why == null)
                return;
            if (two_sided_asked == true)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided: " + why);
            reverseCoverage = null;
        }

        int nearest_within_deviation(Vector3d p, TriangleDeviationBounds.QueryCache cache)
        {
            double d;
            if (cache == null) return deviationTarget.FindNearestTriangle(p, MaxDeviation);
            System.Threading.Interlocked.Increment(ref DeviationCacheSampleLookups);
            return deviationBounds.NearestWithin(deviationTarget, p, cache, out d);
        }

        /// <summary> (tests) the shared queries' lookups and hits, summed over the collapses that reached them </summary>
        internal long DeviationCacheLookups, DeviationCacheHits, DeviationCacheIsWithinHits, DeviationCacheSampleLookups;

        // would the triangles around a and b, after collapsing to newPos, stay within MaxDeviation?
        protected bool collapse_within_deviation(int a, int b, Vector3d newPos)
        {
            // the new vertex first: one query, rejects most collapses that go too far
            double newPosSqr;
            int newPosTri = deviationTarget.FindNearestTriangle(newPos, out newPosSqr, MaxDeviation);
            if (newPosTri < 0)
                return false;
            // the tree queries of this collapse, shared: the new vertex is a corner of every new triangle, the
            // other corners and the edge midpoints are shared by two (the samples below are the same points)
            TriangleDeviationBounds.QueryCache cache = null;
            if (ShareDeviationQueries) {
                cache = new TriangleDeviationBounds.QueryCache(deviationTarget, MaxDeviation);
                cache.Put(newPos, newPosTri, newPosSqr);
            }
            List<Triangle3d> tris = new List<Triangle3d>();
            for (int side = 0; side < 2; ++side) {
                int v = side == 0 ? a : b;
                int other = side == 0 ? b : a;
                foreach (int tid in mesh.VtxTrianglesFast(v)) {
                    Index3i t = mesh.GetTriangle(tid);
                    if (t.a == other || t.b == other || t.c == other)
                        continue;      // removed by the collapse
                    tris.Add(new Triangle3d((t.a == v) ? newPos : mesh.GetVertex(t.a),
                        (t.b == v) ? newPos : mesh.GetVertex(t.b), (t.c == v) ? newPos : mesh.GetVertex(t.c)));
                }
            }
            // triangles over a flat face of the reference: one query each, no samples needed
            if (DeviationFlatRegions && deviationBounds.PrepareFlatRegions(MaxDeviation)) {
                tris.RemoveAll((t) => deviationBounds.CoveredByFlatRegion(deviationTarget, t.V0, t.V1, t.V2, MaxDeviation, MaxDeviationDepth, cache));
                if (tris.Count == 0)
                    return true;
            }
            // cheap samples next: most collapses that exceed the tolerance are rejected here, before the
            // (much more expensive) certification of the whole triangles
            foreach (Triangle3d t in tris) {
                Vector3d[] samples = { (t.V0 + t.V1 + t.V2) / 3, 0.5 * (t.V0 + t.V1), 0.5 * (t.V1 + t.V2), 0.5 * (t.V2 + t.V0) };
                foreach (Vector3d p in samples) {
                    if (nearest_within_deviation(p, cache) < 0)
                        return false;
                }
            }
            bool ok = true;
            gParallel.ForRange(tris.Count, (k) => {
                if (ok && deviationBounds.IsWithin(deviationTarget, tris[k].V0, tris[k].V1, tris[k].V2, MaxDeviation, MaxDeviationDepth, cache, ParallelDeviationCheck) == false)
                    ok = false;
            });
            if (cache != null) {
                DeviationCacheLookups += cache.Lookups; DeviationCacheHits += cache.Hits; DeviationCacheIsWithinHits += cache.IsWithinHits;
            }
            return ok;
        }
	}
}
