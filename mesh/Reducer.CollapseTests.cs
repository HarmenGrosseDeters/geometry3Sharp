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

        void ensure_reference_normals()
        {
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
                if (MinCollapseTriangleQuality > 0) {
                    Vector3d na = (curt.a == vid) ? newv : va, nb = (curt.b == vid) ? newv : vb, nc = (curt.c == vid) ? newv : vc;
                    double qNew = TriangleQuality(ref na, ref nb, ref nc);
                    if (collapse_quality_rejects(qNew, ref va, ref vb, ref vc))
                        return true;
                }
                if (curt.a == vid) va = newv; else if (curt.b == vid) vb = newv; else vc = newv;
                if (turns_from_reference(curt, ref va, ref vb, ref vc, vid, vother, ref merged, mergedLength))
                    return true;
            }
            return false;
        }

        protected void ensure_deviation_reference()
        {
            if (MaxDeviation > 0 && deviationTarget == null) {
                SetDeviationReference(mesh);
                if (MaxDeviationTwoSided)
                    ReducerReverseCoverage.TryCreate(deviationTarget.Mesh, mesh, MaxDeviation, out reverseCoverage);
            }
            ensure_two_sided_coverage();
        }

        // the reverse direction of MaxDeviationTwoSided (null if off, or until the first reduction with it)
        internal ReducerReverseCoverage reverseCoverage;
        bool two_sided_active { get { return MaxDeviationTwoSided && MaxDeviation > 0; } }

        // refuse the cases where the two-sided bound could not be kept (see MaxDeviationTwoSided)
        void ensure_two_sided_coverage()
        {
            if (two_sided_active == false)
                return;
            if (target != null && ProjectionMode == TargetProjectionMode.AfterRefinement)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided: a ProjectionTarget projected after the reduction (ProjectionMode AfterRefinement) moves vertices without the check");
            if (reverseCoverage == null)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided needs the deviation reference taken from the mesh at the first reduction with the option set (not one from SetDeviationReference or from a reduction without it)");
            if (reverseCoverage.Eps != MaxDeviation)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided: MaxDeviation changed since the first two-sided reduction");
            if (reverseCoverage.Stamp != mesh.ShapeTimestamp)
                throw new InvalidOperationException("Reducer.MaxDeviationTwoSided: the mesh was changed since the last two-sided reduction (outside the Reducer, or by a reduction with the option off)");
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
