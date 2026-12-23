// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    // P4: insertion order and triangulation of a touched triangle
    internal partial class ExactMeshArrangement
    {
        /// <summary> #2451: faces with more than this many interior points are inserted in BRIO + Hilbert order (below 0: never; for tests and A/B runs) </summary>
        internal int BrioMinPoints = 64;
        /// <summary> for tests (#2451): faces whose points were inserted in BRIO + Hilbert order </summary>
        internal int BrioFaces;

        // The order in which triangulate_touched inserts the points of a face (sorted by ComparePoints, which is monotone along every
        // line): inserting thousands of nearly collinear points monotonically makes Lawson flips and locate() walks quadratic (#2451).
        // Above BrioMinPoints: the BRIO + Hilbert order of DelaunayKernel2.InsertionOrder (rounds chosen by a hash of the rank in the
        // ComparePoints order, each sorted along a Hilbert curve over the coordinate ranks of the points' approximations in the face's
        // dominant projection). A pure function of the sorted points, so deterministic; any insertion order gives the same
        // triangulation up to the diagonals of cocircular points, and the constraints are inserted afterwards. Returns pts itself
        // (the monotone order) for small faces and for approximations that are not finite
        [MethodImpl(JitHints.Optimize)]
        internal int[] insertion_order(InputTriangle t, int[] pts)
        {
            int m = pts.Length;
            if (BrioMinPoints < 0 || m <= BrioMinPoints)
                return pts;
            Vector3d a = approx[t.Corners[0]], b = approx[t.Corners[1]], c = approx[t.Corners[2]];
            double nx = Math.Abs((b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y));
            double ny = Math.Abs((b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z));
            double nz = Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            int drop = (nx >= ny && nx >= nz) ? 0 : (ny >= nz ? 1 : 2);
            var u = new double[m];
            var v = new double[m];
            for (int k = 0; k < m; ++k) {
                Vector3d p = approx[pts[k]];
                double pu = drop == 0 ? p.y : p.x, pv = drop == 2 ? p.y : p.z;
                if (!(Math.Abs(pu) < double.MaxValue) || !(Math.Abs(pv) < double.MaxValue))
                    return pts;
                u[k] = pu; v[k] = pv;
            }
            int[] order = DelaunayKernel2.InsertionOrder(u, v);
            var result = new int[m];
            for (int k = 0; k < m; ++k)
                result[k] = pts[order[k]];
            System.Threading.Interlocked.Increment(ref BrioFaces);
            return result;
        }

        // (kept out of triangulate so the hot untouched-triangle fast path stays small)
        [MethodImpl(JitHints.Optimize)]
        void triangulate_touched(int ti, InputTriangle t, TriangulateScratch scratch, out List<OutputTriangle> output, out List<long> constraints)
        {
            constraints = null;
            // (the points from predict_pieces, released here)
            int[] pts = touchedPoints != null ? touchedPoints[ti] : null;
            if (pts == null)
                pts = touched_points(t);
            else
                touchedPoints[ti] = null;
            output = new List<OutputTriangle>(Math.Max(1, 2 * pts.Length + 1));
            if (pts.Length == 0 && t.Segments.Count == 0) {
                output.Add(new OutputTriangle() { Mesh = t.Mesh, Source = ti, A = t.Corners[0], B = t.Corners[1], C = t.Corners[2] });
                return;
            }
            constraints = new List<long>();

            scratch.BeginTriangle(t);
            LocalPoints local = scratch.Local;
            ExactTriangulation2 tri = scratch.Tri;
            int[] ordered = pts;
            int[] insertion = insertion_order(t, ordered);
            for (int k = 0; k < insertion.Length; ++k)
                tri.InsertPoint(insertion[k]);
            tri.EnsureDelaunay();

            // segments split at the points on them (the points whose boxes overlap the segment's, from a grid)
            BoxGrid2 grid = scratch.Grid;
            grid.Reset(this, t, ordered.Length);
            for (int k = 0; k < ordered.Length; ++k)
                grid.Add(ordered[k], ordered[k]);
            List<int> candidates = scratch.Candidates;
            List<int> on = scratch.On;
            PointOrderComparer pointOrder = scratch.PointOrder;
            Dictionary<long, List<int>> aliasLines = t.Aliases;
            t.Aliases = null;       // (read once, here: released with the triangulation)
            Dictionary<long, List<int>> edgePlanes = (RecordEdgeLines && t.Coplanar.Count >= EdgeLinesMinCoplanar) ? new Dictionary<long, List<int>>(EdgeKeyComparer.Instance) : null;
            List<long> edgeKeys = edgePlanes != null ? new List<long>() : null;
            for (int si = 0; si < t.Segments.Count; ++si) {
                Segment s = t.Segments[si];
                int sp = Canonical(s.P), sq = Canonical(s.Q);
                on.Clear();
                on.Add(sp);
                on.Add(sq);
                candidates.Clear();
                grid.QueryInto(sp, sq, ordered, candidates);
                candidates.Add(t.Corners[0]); candidates.Add(t.Corners[1]); candidates.Add(t.Corners[2]);
                for (int ci = 0; ci < candidates.Count; ++ci) {
                    int r = candidates[ci];
                    if (r == sp || r == sq) continue;
                    if (Orient(t, sp, sq, r, local) == 0 && strictly_between_points(sp, sq, r))
                        on.Add(r);
                }
                if (on.Count > 2) {
                    on.Sort(pointOrder);
                } else if (ComparePoints(on[0], on[1]) > 0) {
                    int w = on[0]; on[0] = on[1]; on[1] = w;
                }
                List<int> extra = null;
                if (edgePlanes != null && aliasLines != null)
                    aliasLines.TryGetValue(EdgeKey(sp, sq), out extra);
                for (int k = 0; k + 1 < on.Count; ++k) {
                    tri.InsertConstraint(on[k], on[k + 1]);
                    constraints.Add(EdgeKey(on[k], on[k + 1]));
                    if (edgePlanes != null)
                        add_edge_planes(edgePlanes, edgeKeys, EdgeKey(on[k], on[k + 1]), s.Line, extra);
                }
            }
            if (edgePlanes != null && edgeKeys.Count > 0)
                edgeLines[ti] = edge_planes_to_triangles(edgePlanes, edgeKeys);
            System.Threading.Interlocked.Add(ref CandidateTests, grid.Examined);
            tri.EnsureDelaunay();
            System.Threading.Interlocked.Add(ref TriangulationFlips, tri.Flips);
            System.Threading.Interlocked.Add(ref TriangulationLinearSearches, tri.LinearSearches);
            if (local != null) {
                System.Threading.Interlocked.Add(ref LocalFilterDecided, local.Decided);
                System.Threading.Interlocked.Add(ref LocalFilterPoints, local.Count);
                System.Threading.Interlocked.Add(ref ConstructionZeros, local.Zeros);
            }
            int slots = tri.TriangleSlotCount;
            for (int slot = 0; slot < slots; ++slot) {
                Index3i f;
                if (tri.TryGetTriangle(slot, out f))
                    output.Add(new OutputTriangle() { Mesh = t.Mesh, Source = ti, A = f.a, B = f.b, C = f.c });
            }
        }


        // (#1630) the per edge lists of edge planes as sorted arrays of the triangles (line - 1) / 4 of the edge planes (not the triangle planes: line & 3 == 0), the
        // keys in the order they were first seen (the segments are in a sorted order): no enumeration of a dictionary, no sort of the library
        static Dictionary<long, int[]> edge_planes_to_triangles(Dictionary<long, List<int>> edgePlanes, List<long> keys)
        {
            var lines = new Dictionary<long, int[]>(keys.Count, EdgeKeyComparer.Instance);
            var triangles = new List<int>();
            foreach (long key in keys) {
                triangles.Clear();
                foreach (int line in edgePlanes[key]) {
                    if ((line & 3) == 0)
                        continue;
                    int u = (line - 1) >> 2, at = triangles.Count;
                    // (an insertion into the ascending list; a duplicate is skipped)
                    bool present = false;
                    for (int k = 0; k < triangles.Count; ++k)
                        if (triangles[k] == u) { present = true; break; }
                    if (present)
                        continue;
                    triangles.Add(u);
                    while (at > 0 && triangles[at - 1] > u) { triangles[at] = triangles[at - 1]; --at; }
                    triangles[at] = u;
                }
                if (triangles.Count == 0)
                    continue;
                var sorted = new int[triangles.Count];
                for (int k = 0; k < sorted.Length; ++k)
                    sorted[k] = triangles[k];
                lines[key] = sorted;
            }
            return lines;
        }

        // (#1630) the edge planes (4 * triangle + 1 + k: the triangle that the edge belongs to is (line - 1) / 4) of a segment and of the duplicates
        // dropped with it, on one of its sub-edges
        static void add_edge_planes(Dictionary<long, List<int>> map, List<long> keys, long key, int line, List<int> extra)
        {
            List<int> l;
            if (map.TryGetValue(key, out l) == false) { map[key] = l = new List<int>(); keys.Add(key); }
            l.Add(line);
            if (extra != null)
                foreach (int e in extra)
                    l.Add(e);
        }
    }
}
