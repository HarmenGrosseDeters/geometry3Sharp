using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// The solid of an open or overlapping triangle soup as the boundary between the inside and the outside cells of the space that its
    /// own triangles split (after Zhou, Grinspun, Zorin, Jacobson, "Mesh arrangements for solid geometry", 2016, whose cell labelling
    /// needs a closed winding number; here a cone over the unbalanced edges closes the complex and each cell is labelled by the winding
    /// number of the input alone). A grid of axis-aligned planes keeps a cell from reaching across regions that are partly inside and partly
    /// outside, where no single label is right. MeshRobustRepair.ResolveOpenInputs.
    /// </summary>
    internal static class MeshRobustRepairSheetCells
    {
        /// <summary> planes of the grid across the bounding box, per axis </summary>
        const int GridPlanes = 15;

        /// <summary>
        /// The faces between a cell where the winding number of input is above 1/2 on most of the area and one where it is not, wound
        /// outward, as a soup (no two triangles share a vertex). A file that is inside out as a whole (negative signed volume) is read
        /// reversed. Null if there is nothing to label, if the arrangement would have more than maxPieces pieces (0: no limit), if the
        /// winding number is below -3/4 next to a face (an inside-out part), or if cancel returns true.
        /// </summary>
        public static DMesh3 Surface(DMesh3 input, long maxPieces, Func<bool> cancel)
        {
            var ids = new Dictionary<Vector3d, int>();
            var positions = new List<Vector3d>();
            var tris = new List<Index3i>();
            int Id(Vector3d v)
            {
                if (ids.TryGetValue(v, out int i) == false) {
                    i = positions.Count;
                    ids[v] = i;
                    positions.Add(v);
                }
                return i;
            }
            double volume = 0;
            foreach (int tid in input.TriangleIndices()) {
                Index3i f = input.GetTriangle(tid);
                var x = new Index3i(Id(input.GetVertex(f.a)), Id(input.GetVertex(f.b)), Id(input.GetVertex(f.c)));
                if (x.a == x.b || x.b == x.c || x.a == x.c)
                    continue;
                tris.Add(x);
                // (about a point of the input: about the origin the rounding of far coordinates decides the sign)
                Vector3d o = positions[tris[0].a];
                volume += (positions[x.a] - o).Dot((positions[x.b] - o).Cross(positions[x.c] - o));
            }
            if (tris.Count == 0)
                return null;
            if (volume < 0) {
                for (int i = 0; i < tris.Count; ++i)
                    tris[i] = new Index3i(tris[i].a, tris[i].c, tris[i].b);
            }

            var file = new DMesh3(false);
            foreach (Index3i x in tris)
                append(file, positions[x.a], positions[x.b], positions[x.c]);
            var meshes = new List<DMesh3> { file };
            DMesh3 cones = cone_unbalanced_edges(tris, positions);
            append_grid(cones, file.GetBounds());
            meshes.Add(cones);

            if (cancel())
                return null;

            var arrangement = new ExactMeshArrangement(meshes) { SelfIntersections = true, MaxPieces = maxPieces };
            arrangement.Compute();
            if (arrangement.Stopped != ExactMeshArrangement.StopReason.None || cancel())
                return null;

            // coincident pieces once
            var faces = new List<Index3i>();
            var seen = new HashSet<Index3i>();
            foreach (var piece in arrangement.Output) {
                var f = new Index3i(arrangement.Canonical(piece.A), arrangement.Canonical(piece.B), arrangement.Canonical(piece.C));
                if (f.a == f.b || f.b == f.c || f.a == f.c)
                    continue;
                if (seen.Add(sorted(f)))
                    faces.Add(f);
            }
            var sides = cell_sides(arrangement, faces);

            var corners = new Vector3d[3 * faces.Count];
            for (int t = 0; t < faces.Count; ++t) {
                corners[3 * t] = arrangement.PointToVector(faces[t].a);
                corners[3 * t + 1] = arrangement.PointToVector(faces[t].b);
                corners[3 * t + 2] = arrangement.PointToVector(faces[t].c);
            }

            // label the cells: the winding number of the input just off both sides of every face, weighted by area
            var tree = new DMeshAABBTree3(file, true);
            double eps = 1e-6 * file.GetBounds().DiagonalLength;
            var total = new double[sides.Length];
            var inside = new double[sides.Length];
            for (int t = 0; t < faces.Count; ++t) {
                if ((t & 1023) == 0 && cancel())
                    return null;
                Vector3d a = corners[3 * t], b = corners[3 * t + 1], c = corners[3 * t + 2];
                Vector3d n = (b - a).Cross(c - a);
                double area = n.Normalize();
                if (area == 0)
                    continue;
                Vector3d centroid = (a + b + c) / 3;
                for (int s = 0; s < 2; ++s) {
                    int cell = find(sides, 2 * t + s);
                    total[cell] += area;
                    double w = tree.FastWindingNumber(centroid + (s == 0 ? eps : -eps) * n);
                    // material that only an inside-out shell bounds would be gone (a single open sheet reaches -1/2, not this)
                    if (w < -0.75)
                        return null;
                    if (w > 0.5)
                        inside[cell] += area;
                }
            }

            var result = new DMesh3(false);
            for (int t = 0; t < faces.Count; ++t) {
                int front = find(sides, 2 * t), back = find(sides, 2 * t + 1);
                bool frontInside = 2 * inside[front] > total[front], backInside = 2 * inside[back] > total[back];
                if (frontInside == backInside)
                    continue;
                Vector3d a = corners[3 * t], b = corners[3 * t + 1], c = corners[3 * t + 2];
                if (frontInside)
                    append(result, a, c, b);
                else
                    append(result, a, b, c);
            }
            return result.TriangleCount > 0 ? result : null;
        }

        // GridPlanes rectangles per axis, a little larger than the box and placed unevenly in it, so that no plane falls on a face of
        // a symmetric input
        static void append_grid(DMesh3 mesh, AxisAlignedBox3d box)
        {
            double diagonal = box.DiagonalLength;
            Vector3d lo = box.Min - 0.013 * diagonal * Vector3d.One, hi = box.Max + 0.017 * diagonal * Vector3d.One;
            for (int axis = 0; axis < 3; ++axis) {
                int u = (axis + 1) % 3, v = (axis + 2) % 3;
                for (int i = 1; i <= GridPlanes; ++i) {
                    Vector3d a = lo;
                    a[axis] = lo[axis] + (hi[axis] - lo[axis]) * i / (GridPlanes + 1.0);
                    Vector3d b = a, c = a, d = a;
                    b[u] = c[u] = hi[u];
                    c[v] = d[v] = hi[v];
                    append(mesh, a, b, c);
                    append(mesh, a, c, d);
                }
            }
        }

        static void append(DMesh3 mesh, Vector3d a, Vector3d b, Vector3d c)
        {
            mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(b), mesh.AppendVertex(c));
        }

        static Index3i sorted(Index3i f)
        {
            int lo = Math.Min(f.a, Math.Min(f.b, f.c)), hi = Math.Max(f.a, Math.Max(f.b, f.c));
            return new Index3i(lo, f.a + f.b + f.c - lo - hi, hi);
        }

        // per connected component of the edges whose two directions do not balance, a cone to their centroid: input and cones together
        // are closed
        static DMesh3 cone_unbalanced_edges(List<Index3i> tris, List<Vector3d> positions)
        {
            var keys = new List<Index2i>();
            var net = new Dictionary<Index2i, int>();
            foreach (Index3i x in tris) {
                for (int j = 0; j < 3; ++j) {
                    int a = x[j], b = x[(j + 1) % 3];
                    var k = a < b ? new Index2i(a, b) : new Index2i(b, a);
                    if (net.TryGetValue(k, out int n) == false)
                        keys.Add(k);
                    net[k] = n + (a < b ? 1 : -1);
                }
            }
            var parent = new int[positions.Count];
            for (int i = 0; i < parent.Length; ++i)
                parent[i] = i;
            foreach (Index2i k in keys) {
                if (net[k] != 0)
                    parent[find(parent, k.a)] = find(parent, k.b);
            }
            var sum = new Vector3d[positions.Count];
            var count = new int[positions.Count];
            var added = new bool[positions.Count];
            foreach (Index2i k in keys) {
                if (net[k] == 0)
                    continue;
                for (int j = 0; j < 2; ++j) {
                    int v = k[j];
                    if (added[v])
                        continue;
                    added[v] = true;
                    int r = find(parent, v);
                    sum[r] += positions[v];
                    count[r]++;
                }
            }
            var cones = new DMesh3(false);
            foreach (Index2i k in keys) {
                int n = net[k];
                if (n == 0)
                    continue;
                int a = n > 0 ? k.a : k.b, b = n > 0 ? k.b : k.a;
                int r = find(parent, a);
                Vector3d centre = sum[r] / count[r];
                for (int i = 0; i < Math.Abs(n); ++i)
                    append(cones, positions[b], positions[a], centre);
            }
            return cones;
        }

        // union of the face sides (2 t: the side the normal of face t points to, 2 t + 1: the other) that bound the same cell: around
        // each edge, the two sides between neighbouring faces in the exact radial order
        static int[] cell_sides(ExactMeshArrangement arrangement, List<Index3i> faces)
        {
            var edgeKeys = new List<Index2i>();
            var edges = new Dictionary<Index2i, List<int>>();
            for (int t = 0; t < faces.Count; ++t) {
                for (int j = 0; j < 3; ++j) {
                    int a = faces[t][j], b = faces[t][(j + 1) % 3];
                    var k = a < b ? new Index2i(a, b) : new Index2i(b, a);
                    if (edges.TryGetValue(k, out List<int> list) == false) {
                        edges[k] = list = new List<int>(2);
                        edgeKeys.Add(k);
                    }
                    list.Add(t);
                }
            }
            var sides = new int[2 * faces.Count];
            for (int i = 0; i < sides.Length; ++i)
                sides[i] = i;
            foreach (Index2i k in edgeKeys) {
                List<int> list = edges[k];
                if (list.Count == 1) {
                    sides[find(sides, 2 * list[0])] = find(sides, 2 * list[0] + 1);
                    continue;
                }
                var order = ExactMeshBoolean.radial_order(arrangement, faces, list, k.a, k.b, false);
                for (int i = 0; i < order.Pieces.Length; ++i) {
                    int j = (i + 1) % order.Pieces.Length;
                    // (a piece that runs Low -> High has its normal towards increasing angle)
                    int after = 2 * order.Pieces[i] + (order.Direction[i] == 1 ? 0 : 1);
                    int before = 2 * order.Pieces[j] + (order.Direction[j] == 1 ? 1 : 0);
                    sides[find(sides, after)] = find(sides, before);
                }
            }
            return sides;
        }

        static int find(int[] parent, int x)
        {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        }
    }
}
