using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Large empty space of an input that a repair result has filled although the way into it was no gap in the surface (MeshRobustRepair.MeasureFilledSpace), eg an attic that is open from below,
    /// between beams. A point of the input's surface counts if all of this holds for the space in front of it, on one of its sides:
    /// - it is wide: the next triangle in the direction of the normal is at least MinWidth away, and the point q in the middle (at most MaxDepth from the surface) is at least MinClearance from every triangle
    /// - q is solid in the result
    /// - at least MinRays of the rays from q leave the input without a hit, and there run out of the result through new surface that does not close a hole of the input
    /// New surface (farther than NewSurface from the input) is taken in connected patches. A patch closes a hole if at least ClosedRim of the mesh edges that lead out of it end at open edges of the input: a hole of a scan is
    /// closed from edge to edge, a false floor ends in the middle of walls and beams (and may lie at open edges elsewhere, eg where parts meet that share no corners). Lengths are shares of the diagonal of the input's bounding box.
    /// Not seen: narrow gaps, and rooms from which no ray gets out. Seen although it can be right: the solid of a body that is stored without its underside and stands on legs, the same shape as a roof over walls
    /// </summary>
    internal static class MeshRobustRepairFilledOpenings
    {
        internal const double MinWidth = 0.015, MaxDepth = 0.02, MinClearance = 0.0075, NewSurface = 0.002, PatchEdge = 0.005, SamePoint = 1e-6, MinRays = 0.05, ClosedRim = 0.75;
        internal const int Samples = 5000, Directions = 64, MaxAddedTriangles = 600000;

        // the share (0 to 1) of the input's area that counts. NaN if cancelled. cell: of the grid that made the result (0: none), which ends its new surface up to a cell away from an open edge
        // givenTree, resultTree: the trees of the two meshes, if the caller has them
        internal static double Share(DMesh3 given, DMesh3 result, Func<bool> cancelF, double cell = 0, DMeshAABBTree3 givenTree = null, DMeshAABBTree3 resultTree = null)
        {
            AxisAlignedBox3d box = MeshRepairMetrics.TriangleBounds(given);
            double diagonal = box.DiagonalLength;
            if (given.TriangleCount == 0 || result.TriangleCount == 0 || !(diagonal > 0))
                return 0;
            DMeshAABBTree3 input = givenTree ?? new DMeshAABBTree3(given, true), solid = resultTree ?? new DMeshAABBTree3(result, true);
            solid.FastWindingNumber(box.Center);    // (builds its cache before the parallel queries)
            Vector3d[] points, normals;
            sample(given, out points, out normals);
            var middles = new Vector3d[2 * points.Length];
            var filled = new bool[middles.Length];
            // (each writes only its own entries)
            gParallel.ForEach(Interval1i.Range(middles.Length), (k) => {
                Vector3d d = (k & 1) == 0 ? normals[k / 2] : -normals[k / 2], p = points[k / 2];
                // (a triangle without a normal, eg one of zero area, has no side to look at, and a ray must have a direction)
                if (!(d.LengthSquared > 0.5))
                    return;
                double width = hit(input, p + 1e-5 * diagonal * d, d), d2;
                if (width < MinWidth * diagonal)
                    return;
                Vector3d q = p + Math.Min(width / 2, MaxDepth * diagonal) * d;
                middles[k] = q;
                filled[k] = solid.FastWindingNumber(q) > 0.5 && input.FindNearestTriangle(q, out d2, MinClearance * diagonal) == DMesh3.InvalidID;
            });
            if (cancelF != null && cancelF())
                return double.NaN;
            if (Array.IndexOf(filled, true) < 0)
                return 0;
            // (the patches cost most, and few results have a filled place that saw the outside: parts that overlap fill each other)
            Vector3d[] rays = directions();
            int enough = (int)Math.Ceiling(MinRays * rays.Length);
            var outside = new List<int>[middles.Length];
            gParallel.ForEach(Interval1i.Range(middles.Length), (k) => {
                if (filled[k] == false)
                    return;
                var free = new List<int>();
                for (int r = 0; r < rays.Length; ++r)
                    if (input.FindNearestHitTriangle(new Ray3d(middles[k], rays[r])) == DMesh3.InvalidID)
                        free.Add(r);
                if (free.Count >= enough)
                    outside[k] = free;
            });
            if (cancelF != null && cancelF())
                return double.NaN;
            if (Array.TrueForAll(outside, free => free == null))
                return 0;
            DMeshAABBTree3 edges = open_edges(given, diagonal);
            var patches = new Patches(result, input, edges, diagonal, cell);
            if (cancelF != null && cancelF())
                return double.NaN;
            if (patches.AllCloseHoles)
                return 0;
            var counts = new bool[middles.Length];
            gParallel.ForEach(Interval1i.Range(middles.Length), (k) => {
                if (outside[k] == null)
                    return;
                int through = 0;
                foreach (int r in outside[k]) {
                    double exit = hit(solid, middles[k], rays[r]);
                    if (exit < double.MaxValue && patches.ClosesNoHole(middles[k] + exit * rays[r]) && ++through >= enough) {
                        counts[k] = true;
                        return;
                    }
                }
            });
            int n = 0;
            for (int i = 0; i < points.Length; ++i)
                if (counts[2 * i] || counts[2 * i + 1])
                    n++;
            return n / (double)points.Length;
        }

        // points that stand for equal shares of the area: the triangle that holds the middle of each share, there at the place that the rest of the share gives
        static void sample(DMesh3 mesh, out Vector3d[] points, out Vector3d[] normals)
        {
            var triangles = new List<int>(mesh.TriangleCount);
            var upTo = new List<double>(mesh.TriangleCount);
            double total = 0;
            foreach (int t in mesh.TriangleIndices()) {
                triangles.Add(t);
                upTo.Add(total += mesh.GetTriArea(t));
            }
            points = new Vector3d[Samples];
            normals = new Vector3d[Samples];
            int at = 0;
            for (int i = 0; i < Samples; ++i) {
                double share = (i + 0.5) / Samples * total;
                while (at < upTo.Count - 1 && upTo[at] < share)
                    at++;
                // (a low-discrepancy sequence, folded into the triangle)
                double u = (i * 0.7548776662466927) % 1, v = (i * 0.5698402909980532) % 1;
                if (u + v > 1) {
                    u = 1 - u;
                    v = 1 - v;
                }
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(triangles[at], ref a, ref b, ref c);
                points[i] = a + u * (b - a) + v * (c - a);
                normals[i] = mesh.GetTriNormal(triangles[at]);
            }
        }

        // the distance along the ray to the first triangle, double.MaxValue without a hit
        static double hit(DMeshAABBTree3 tree, Vector3d from, Vector3d direction)
        {
            var ray = new Ray3d(from, direction);
            int t = tree.FindNearestHitTriangle(ray);
            if (t == DMesh3.InvalidID)
                return double.MaxValue;
            IntrRay3Triangle3 at = MeshQueries.TriangleIntersection(tree.Mesh, t, ray);
            return at.Result == IntersectionResult.Intersects ? at.RayParameter : 0;
        }

        static double distance(DMeshAABBTree3 tree, Vector3d p, out Vector3d nearest)
        {
            double d2;
            int t = tree.FindNearestTriangle(p, out d2);
            nearest = t == DMesh3.InvalidID ? p : MeshQueries.TriangleDistance(tree.Mesh, t, p).TriangleClosest;
            return t == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(d2);
        }

        static Vector3d[] directions()
        {
            var r = new Vector3d[Directions];
            for (int i = 0; i < r.Length; ++i) {
                double z = 1 - 2 * (i + 0.5) / r.Length, f = i * Math.PI * (3 - Math.Sqrt(5)), s = Math.Sqrt(1 - z * z);
                r[i] = new Vector3d(s * Math.Cos(f), s * Math.Sin(f), z);
            }
            return r;
        }

        // the edges of one triangle only, as slivers for distance queries; null if there are none. Corners within SamePoint are joined (files that place their parts by a matrix leave rounding
        // errors there), repeated triangles count once
        static DMeshAABBTree3 open_edges(DMesh3 mesh, double diagonal)
        {
            var at = new List<Vector3d>();
            var cells = new Dictionary<Vector3i, List<int>>();
            double near = SamePoint * diagonal, cell = 2 * near;
            Vector3d origin = MeshRepairMetrics.TriangleBounds(mesh).Min;
            Func<Vector3d, int> id = (p) => {
                Vector3d q = (p - origin) / cell;
                var low = new Vector3i((int)Math.Floor(q.x - 0.5), (int)Math.Floor(q.y - 0.5), (int)Math.Floor(q.z - 0.5));     // (of the 8 cells that a point within near can lie in)
                List<int> points;
                for (int c = 0; c < 8; ++c) {
                    if (cells.TryGetValue(new Vector3i(low.x + (c & 1), low.y + (c >> 1 & 1), low.z + (c >> 2)), out points) == false)
                        continue;
                    foreach (int i in points)
                        if (at[i].Distance(p) <= near)
                            return i;
                }
                var own = new Vector3i((int)Math.Floor(q.x), (int)Math.Floor(q.y), (int)Math.Floor(q.z));
                if (cells.TryGetValue(own, out points) == false)
                    cells[own] = points = new List<int>();
                points.Add(at.Count);
                at.Add(p);
                return at.Count - 1;
            };
            var triangles = new HashSet<Index3i>();
            var uses = new Dictionary<Index2i, int>();
            var order = new List<Index2i>();
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                int i = id(a), j = id(b), k = id(c);
                if (i == j || j == k || k == i)
                    continue;
                int low = Math.Min(i, Math.Min(j, k)), high = Math.Max(i, Math.Max(j, k)), mid = i + j + k - low - high;
                if (triangles.Add(new Index3i(low, mid, high)) == false)
                    continue;
                foreach (Index2i e in new[] { new Index2i(low, mid), new Index2i(mid, high), new Index2i(low, high) }) {
                    int n;
                    if (uses.TryGetValue(e, out n) == false)
                        order.Add(e);
                    uses[e] = n + 1;
                }
            }
            var slivers = DMesh3.WithoutNormals();
            foreach (Index2i e in order) {
                if (uses[e] != 1)
                    continue;
                Vector3d a = at[e.a], b = at[e.b], along = (b - a).Normalized;
                Vector3d aside = along.Cross(Math.Abs(along.x) < 0.6 ? Vector3d.AxisX : Vector3d.AxisY).Normalized;
                slivers.AppendTriangle(slivers.AppendVertex(a), slivers.AppendVertex(b), slivers.AppendVertex(a + 1e-7 * diagonal * aside));
            }
            return slivers.TriangleCount == 0 ? null : new DMeshAABBTree3(slivers, true);
        }

        // the new surface of the result in connected patches
        sealed class Patches
        {
            readonly DMeshAABBTree3 fine, edges;
            readonly double diagonal;
            readonly int[] patch;               // (of each vertex, -1: not new)
            readonly List<bool> closesHole = new List<bool>();

            internal Patches(DMesh3 result, DMeshAABBTree3 input, DMeshAABBTree3 edges, double diagonal, double cell)
            {
                this.edges = edges;
                this.diagonal = diagonal;
                DMesh3 mesh = split(result, PatchEdge * diagonal);
                fine = new DMeshAABBTree3(mesh, true);
                patch = new int[mesh.MaxVertexID];
                var isNew = new bool[patch.Length];
                var nearest = new Vector3d[patch.Length];
                // (each writes only its own entries)
                gParallel.ForEach(Interval1i.Range(patch.Length), (v) => {
                    patch[v] = -1;
                    if (mesh.IsVertex(v))
                        isNew[v] = distance(input, mesh.GetVertex(v), out nearest[v]) > NewSurface * diagonal;
                });
                double nearEdge = Math.Max(1.5 * (PatchEdge + NewSurface) * diagonal, cell);
                var stack = new Stack<int>();
                for (int first = 0; first < patch.Length; ++first) {
                    if (isNew[first] == false || patch[first] >= 0)
                        continue;
                    int id = closesHole.Count, rim = 0, atEdges = 0;
                    patch[first] = id;
                    stack.Push(first);
                    while (stack.Count > 0) {
                        foreach (int w in mesh.VtxVerticesItr(stack.Pop())) {
                            if (isNew[w] == false) {
                                rim++;
                                if (at_open_edge(nearest[w], nearEdge))
                                    atEdges++;
                            } else if (patch[w] < 0) {
                                patch[w] = id;
                                stack.Push(w);
                            }
                        }
                    }
                    closesHole.Add(rim > 0 && atEdges >= ClosedRim * rim);
                }
            }

            // no new surface, or all of it closes holes
            internal bool AllCloseHoles { get { return closesHole.TrueForAll(c => c); } }

            // p: a point of the result's surface
            internal bool ClosesNoHole(Vector3d p)
            {
                Index3i tri = fine.Mesh.GetTriangle(fine.FindNearestTriangle(p));
                int v = tri.a;
                for (int j = 1; j < 3; ++j)
                    if (fine.Mesh.GetVertex(tri[j]).DistanceSquared(p) < fine.Mesh.GetVertex(v).DistanceSquared(p))
                        v = tri[j];
                return patch[v] >= 0 && closesHole[patch[v]] == false;
            }

            bool at_open_edge(Vector3d p, double within)
            {
                double d2;
                return edges != null && edges.FindNearestTriangle(p, out d2, within) != DMesh3.InvalidID;
            }

            // a copy with edges of at most maxEdge (the first MaxAddedTriangles splits: a coarser rest only makes the patches there coarser)
            static DMesh3 split(DMesh3 result, double maxEdge)
            {
                var mesh = new DMesh3(result, true);
                int limit = mesh.TriangleCount + MaxAddedTriangles;
                var queue = new Queue<int>(mesh.EdgeIndices());
                while (queue.Count > 0 && mesh.TriangleCount < limit) {
                    int e = queue.Dequeue();
                    Index2i ev = mesh.GetEdgeV(e);
                    DMesh3.EdgeSplitInfo s;
                    if (mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b)) <= maxEdge || mesh.SplitEdge(e, out s) != MeshResult.Ok)
                        continue;
                    foreach (int f in mesh.VtxEdgesItr(s.vNew))
                        queue.Enqueue(f);
                }
                return mesh;
            }
        }
    }
}
