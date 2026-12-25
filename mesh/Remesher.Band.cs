using System;
using System.Collections.Generic;
using System.Collections;
using System.Diagnostics;

namespace g3 {
	public partial class Remesher
    {
        // MaxDeviation: the reference (a copy), its tree and bounds
        DMesh3 deviationReference;
        DMeshAABBTree3 deviationTree;
        TriangleDeviationBounds deviationBounds;

        /// <summary> the surface MaxDeviation is measured from (a copy is kept); default: the mesh at the first pass with MaxDeviation set </summary>
        public void SetDeviationReference(DMesh3 reference)
        {
            deviationReference = reference == null ? null : new DMesh3(reference);
            deviationTree = null; deviationBounds = null;
        }

        /// <summary>
        /// (tests, benchmarks) the MaxDeviation check first asks the flat regions of the reference (TriangleDeviationBounds.PrepareFlatRegions), as
        /// the Reducer's: a triangle on a flat face costs a few border edges of the face instead of all reference triangles below it
        /// </summary>
        internal bool DeviationFlatRegions = true;
        /// <summary>
        /// (tests, benchmarks) the MaxDeviation check looks once at the reference triangles below a new triangle where it can, instead of splitting it
        /// (TriangleDeviationBounds.OneLook); the answers are the same. Read when the reference is set
        /// </summary>
        internal bool DeviationOneLook = true;
        /// <summary> (tests) triangles that a flat region certified </summary>
        internal long DeviationFlatCertified => deviationBounds == null ? 0 : deviationBounds.FlatCertified;
        /// <summary> (tests) pieces that one look certified </summary>
        internal long DeviationLookCertified => deviationBounds == null ? 0 : deviationBounds.LookCertified;
        // has the reference flat regions for the current MaxDeviation (ensure_deviation_reference)?
        bool deviationFlat;

        void ensure_deviation_reference()
        {
            if (deviationReference == null) deviationReference = new DMesh3(mesh);
            if (deviationTree == null) {
                deviationTree = new DMeshAABBTree3(deviationReference, true);
                deviationBounds = new TriangleDeviationBounds(deviationReference) { PatchTouchingEdges = true };
                if (DeviationOneLook) deviationBounds.UseOneLook();
            }
            deviationFlat = DeviationFlatRegions && deviationBounds.PrepareFlatRegions(MaxDeviation);
            deviationBounds.FlatFirst = deviationFlat;
        }

        // MaxDeviation: is every triangle within the band of the reference?
        bool within_band(List<Triangle3d> tris)
        {
            ensure_deviation_reference();
            foreach (Triangle3d t in tris)
                if (!triangle_within_band(t.V0, t.V1, t.V2))
                    return false;
            return true;
        }

        // levels of subdivision of IsWithin
        const int BandDepth = 10;

        // MaxDeviation: IsWithin of one triangle (thread-safe: the buffered moves test in parallel). (A cache of the answers by
        // the corners was measured and dropped: 3 % hits on the 20 Thingi10K meshes, slower than certifying again)
        bool triangle_within_band(Vector3d a, Vector3d b, Vector3d c)
        {
            return (deviationFlat && !deviationBounds.OneLook && deviationBounds.CoveredByFlatRegion(deviationTree, a, b, c, MaxDeviation, BandDepth, null))
                || deviationBounds.IsWithin(deviationTree, a, b, c, MaxDeviation, BandDepth);
        }

        List<Triangle3d> bandTrisList;
        List<Triangle3d> bandTris { get { if (bandTrisList == null) bandTrisList = new List<Triangle3d>(); return bandTrisList; } }

        // MaxDeviation: the triangles around a and b after collapsing edge [a,b] to newPos (those of the edge removed)
        bool collapse_leaves_band(int a, int b, Vector3d newPos)
        {
            bandTris.Clear();
            var seen = new HashSet<int>();
            foreach (int v in new[] { a, b })
                foreach (int tid in mesh.VtxTrianglesFast(v)) {
                    if (!seen.Add(tid)) continue;
                    Index3i t = mesh.GetTriangle(tid);
                    bool hasA = t.a == a || t.b == a || t.c == a, hasB = t.a == b || t.b == b || t.c == b;
                    if (hasA && hasB) continue;
                    Vector3d p0 = (t.a == a || t.a == b) ? newPos : mesh.GetVertex(t.a);
                    Vector3d p1 = (t.b == a || t.b == b) ? newPos : mesh.GetVertex(t.b);
                    Vector3d p2 = (t.c == a || t.c == b) ? newPos : mesh.GetVertex(t.c);
                    bandTris.Add(new Triangle3d(p0, p1, p2));
                }
            return !within_band(bandTris);
        }

        // MaxDeviation: the triangles [c,d,b] and [d,c,a] after flipping edge [a,b]
        bool flip_leaves_band(int a, int b, int c, int d)
        {
            bandTris.Clear();
            bandTris.Add(new Triangle3d(mesh.GetVertex(c), mesh.GetVertex(d), mesh.GetVertex(b)));
            bandTris.Add(new Triangle3d(mesh.GetVertex(d), mesh.GetVertex(c), mesh.GetVertex(a)));
            return !within_band(bandTris);
        }

        // MaxDeviation: after a split, vNew (created at vMid) may have been projected; back to vMid if its triangles leave the band.
        // A vertex with a constraint Target then stays at vMid, off its Target (as check_split_vertex leaves it for a crossing)
        internal void check_split_vertex_band(int vNew, Vector3d vMid)
        {
            if (mesh.GetVertex(vNew) == vMid)
                return;
            bandTris.Clear();
            foreach (int tid in mesh.VtxTrianglesFast(vNew)) {
                Index3i t = mesh.GetTriangle(tid);
                bandTris.Add(new Triangle3d(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c)));
            }
            if (!within_band(bandTris)) {
                DeviationRejected++;
                mesh.SetVertex(vNew, vMid);
                if (PreventSelfIntersections)
                    update_triangle_grid_around(vNew);
            }
        }

        // MaxDeviation, buffered passes: the moves (vModifiedV, vBufferV) of every triangle that would leave the band are
        // reverted (vModifiedV cleared) until every triangle with a moved vertex is within it. Each round tests a set of
        // triangles and reverts a set of vertices (the first round in parallel when the pass is): the result does not depend
        // on the order or the thread timing. The mesh is not changed here
        int count_moved()
        {
            int n = 0;
            foreach (int vid in mesh.VertexIndices()) if (vModifiedV[vid]) n++;
            return n;
        }

        int revert_band_leaving_moves(bool bParallel)
        {
            int reverted = 0;
            ensure_deviation_reference();
            var dirty = new IdBitSet(mesh.MaxTriangleID);
            foreach (int vid in mesh.VertexIndices())
                if (vModifiedV[vid])
                    foreach (int tid in mesh.VtxTrianglesFast(vid))
                        dirty.Add(tid);
            Vector3d pos(int v) { return vModifiedV[v] ? vBufferV[v] : mesh.GetVertex(v); }
            bool first = true;
            while (dirty.Count > 0) {
                int[] tris = dirty.ToArray();
                bool[] fails = new bool[tris.Length];
                Action<int> test = (k) => {
                    Index3i t = mesh.GetTriangle(tris[k]);
                    if (!(vModifiedV[t.a] || vModifiedV[t.b] || vModifiedV[t.c]))
                        return;
                    fails[k] = !triangle_within_band(pos(t.a), pos(t.b), pos(t.c));
                };
                if (bParallel && first)
                    gParallel.ForEach(Interval1i.Range(tris.Length), test);
                else
                    for (int k = 0; k < tris.Length; ++k) test(k);
                first = false;
                var revert = new IdBitSet(mesh.MaxVertexID);
                for (int k = 0; k < tris.Length; ++k) {
                    if (!fails[k]) continue;
                    Index3i t = mesh.GetTriangle(tris[k]);
                    if (vModifiedV[t.a]) revert.Add(t.a);
                    if (vModifiedV[t.b]) revert.Add(t.b);
                    if (vModifiedV[t.c]) revert.Add(t.c);
                }
                dirty.Clear();
                foreach (int vid in revert) {
                    vModifiedV[vid] = false;
                    DeviationRejected++;
                    reverted++;
                    OnVertexMoveRejected(vid);
                }
                foreach (int vid in revert)
                    foreach (int tid in mesh.VtxTrianglesFast(vid))
                        dirty.Add(tid);
            }
            return reverted;
        }

        // MaxDeviation in the later rounds of apply_moves_without_intersections: triangle tid (some vertex still moved, the
        // mesh at the current mix) leaves the band
        bool leaves_band_now(int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            return !triangle_within_band(mesh.GetVertex(t.a), mesh.GetVertex(t.b), mesh.GetVertex(t.c));
        }

        /// <summary>
        /// status: the number of vertices with a NaN or infinite coordinate at the start of the last pass
        /// (BasicRemeshPass, RemesherPro.RemeshIteration, RemesherPro.FastSplitIteration). Such a pass does nothing:
        /// smoothing, splits and projection would spread the value to the neighbouring vertices.
        /// </summary>
        public int NonFiniteVertices = 0;
    }
}
