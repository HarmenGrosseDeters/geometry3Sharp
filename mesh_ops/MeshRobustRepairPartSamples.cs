using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// How much of the solid of each connected part of a mesh is still solid in a repaired one (#3248, <see cref="MeshRobustRepair"/>). The points lie in the middle of the
    /// part's thickness: from a point on the surface along the normal to the next triangle, half of the way. So a thin wall counts by its whole area, whatever its
    /// thickness, and surface that only moved by less than half of the thickness counts as kept. A point is taken only where the mesh is solid (generalized winding number
    /// above 1/2 in magnitude, so a reversed part has points too), and kept where the other mesh is. The points are deterministic (component and triangle order, a
    /// low-discrepancy sequence); the parallel loops write by index
    /// </summary>
    internal sealed class MeshRobustRepairPartSamples
    {
        internal const int MaxPerPart = 128;
        /// <summary> points in all where there are many parts (at least one for each) </summary>
        internal const int Budget = 1 << 16;
        /// <summary> a part is kept worse if it has fewer points by more than this share of its points </summary>
        internal const double Margin = 0.05;

        /// <summary> per part the points taken (0: the part has no solid) </summary>
        public int[] Count;
        /// <summary> points on the surface that were asked: of a closed part nearly all have solid </summary>
        public int Asked;
        Vector3d[] points;
        int[] partOf;
        // the thickness of the solid at the point, by the diagonal of the part
        double[] depth;

        // per vertex the part: triangles connected by vertices at the same position (loose triangles that fit are one part); n: the number of them
        internal static int[] parts_by_position(DMesh3 mesh, out int n)
        {
            var parent = new int[mesh.MaxVertexID];
            var at = new Dictionary<Vector3d, int>();
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                int first;
                if (at.TryGetValue(p, out first) == false)
                    at[p] = first = v;
                parent[v] = first;
            }
            Func<int, int> find = (v) => { while (parent[v] != v) { parent[v] = parent[parent[v]]; v = parent[v]; } return v; };
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                int ra = find(tv.a), rb = find(tv.b), rc = find(tv.c), r = Math.Min(ra, Math.Min(rb, rc));
                parent[ra] = parent[rb] = parent[rc] = r;
            }
            join_across_cracks(mesh, at, find, parent);
            var index = new Dictionary<int, int>();
            var partOf = new int[mesh.MaxVertexID];
            foreach (int t in mesh.TriangleIndices()) {
                int r = find(mesh.GetTriangle(t).a), c;
                if (index.TryGetValue(r, out c) == false)
                    index[r] = c = index.Count;
                for (int j = 0; j < 3; ++j)
                    partOf[mesh.GetTriangle(t)[j]] = c;
            }
            n = index.Count;
            return partOf;
        }

        /// <summary> of the corners in one cell of the grid of join_across_cracks, at most this many are compared with others </summary>
        internal const int MaxPerCell = 64;

        // Loose triangles beside cracks: two of their corners are one if they are nearer than a quarter of the shortest edge of the loose triangles at either. Without it a
        // small cracked part beside a larger one would be joined to it by the boxes (join_loose), and have no points of its own, as those go by area. No fixed length, so
        // any crack that is small beside its triangles is closed. at: the vertex that stands for a position
        static void join_across_cracks(DMesh3 mesh, Dictionary<Vector3d, int> at, Func<int, int> find, int[] parent)
        {
            var size = new Dictionary<int, int>();
            foreach (int t in mesh.TriangleIndices()) {
                int r = find(mesh.GetTriangle(t).a), k;
                size.TryGetValue(r, out k);
                size[r] = k + 1;
            }
            var reachOf = new Dictionary<int, double>();
            var corners = new List<int>();
            Vector3d origin = Vector3d.MaxValue;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                if (size[find(tv.a)] >= 4)
                    continue;
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                double reach = 0.25 * Math.Min(a.Distance(b), Math.Min(b.Distance(c), c.Distance(a))), old;
                for (int j = 0; j < 3; ++j) {
                    Vector3d p = mesh.GetVertex(tv[j]);
                    int v = at[p];
                    if (reachOf.TryGetValue(v, out old) == false) {
                        corners.Add(v);
                        origin = new Vector3d(Math.Min(origin.x, p.x), Math.Min(origin.y, p.y), Math.Min(origin.z, p.z));
                        old = reach;
                    }
                    reachOf[v] = Math.Min(old, reach);
                }
            }
            // (one grid for each power of two of the reach, with cells of at least twice it, so a corner looks into at most 8 cells of each. The keys are whole numbers held as double: no overflow)
            var cells = new Dictionary<int, Dictionary<Vector3d, List<int>>>();
            foreach (int v in corners) {
                double reach = reachOf[v];
                if (!(reach > 0 && reach < double.PositiveInfinity))
                    continue;
                int level = level_of(reach);
                Dictionary<Vector3d, List<int>> grid;
                if (cells.TryGetValue(level, out grid) == false)
                    cells[level] = grid = new Dictionary<Vector3d, List<int>>();
                Vector3d key = cell_of(mesh.GetVertex(v) - origin, cell_size(level));
                List<int> cell;
                if (grid.TryGetValue(key, out cell) == false)
                    grid[key] = cell = new List<int>();
                if (cell.Count < MaxPerCell)
                    cell.Add(v);
            }
            foreach (int v in corners) {
                double reach = reachOf[v];
                if (!(reach > 0 && reach < double.PositiveInfinity))
                    continue;
                Vector3d p = mesh.GetVertex(v), q = p - origin;
                int level = level_of(reach);
                foreach (KeyValuePair<int, Dictionary<Vector3d, List<int>>> grid in cells) {
                    if (grid.Key < level)       // (the pair is found from the corner with the shorter reach)
                        continue;
                    double side = cell_size(grid.Key);
                    Vector3d lo = cell_of(q - reach * Vector3d.One, side), hi = cell_of(q + reach * Vector3d.One, side);
                    for (int k = 0; k < 8; ++k) {
                        if (((k & 1) != 0 && hi.x == lo.x) || ((k & 2) != 0 && hi.y == lo.y) || ((k & 4) != 0 && hi.z == lo.z))
                            continue;
                        List<int> cell;
                        if (grid.Value.TryGetValue(new Vector3d((k & 1) != 0 ? hi.x : lo.x, (k & 2) != 0 ? hi.y : lo.y, (k & 4) != 0 ? hi.z : lo.z), out cell) == false)
                            continue;
                        foreach (int w in cell)
                            if (w != v && p.Distance(mesh.GetVertex(w)) <= Math.Min(reach, reachOf[w])) {
                                int ra = find(v), rb = find(w);
                                parent[Math.Max(ra, rb)] = Math.Min(ra, rb);
                            }
                    }
                }
            }
        }

        // the binary exponent (biased), and a cell of four times its power of two: read from the bits, so that a scale of 2^k changes no cell
        static int level_of(double reach) { return (int)(BitConverter.DoubleToInt64Bits(reach) >> 52); }
        static double cell_size(int level) { return 4 * BitConverter.Int64BitsToDouble((long)Math.Max(level, 1) << 52); }
        static Vector3d cell_of(Vector3d p, double side) { return new Vector3d(Math.Floor(p.x / side) + 0.0, Math.Floor(p.y / side) + 0.0, Math.Floor(p.z / side) + 0.0); }

        /// <summary> the points of the parts of mesh; null if cancelled </summary>
        public static MeshRobustRepairPartSamples Take(DMesh3 mesh, Func<bool> cancel = null)
        {
            int n;
            int[] componentOf = parts_by_position(mesh, out n);
            var made = new MeshRobustRepairPartSamples() { Count = new int[n] };
            var boxes = new AxisAlignedBox3d[n];
            var tris = new List<int>[n];
            var area = new double[n];
            for (int i = 0; i < n; ++i)
                tris[i] = new List<int>();
            for (int i = 0; i < n; ++i)
                boxes[i] = AxisAlignedBox3d.Empty;
            foreach (int t in mesh.TriangleIndices()) {
                int c = componentOf[mesh.GetTriangle(t).a];
                boxes[c].Contain(mesh.GetTriBounds(t));
                double a = mesh.GetTriArea(t);
                if (a > 0) {
                    tris[c].Add(t);
                    area[c] += a;
                }
            }
            // (fewer than 4 triangles enclose nothing: loose triangles beside cracks. Those whose boxes meet are one part, in the place of the first)
            join_loose(tris, area, boxes);
            int judged = 0;
            for (int i = 0; i < n; ++i) {
                if (tris[i].Count < 4)
                    tris[i].Clear();
                else
                    judged++;
            }
            int per = judged == 0 ? 0 : Math.Max(1, Math.Min(MaxPerPart, Budget / judged));
            var from = new List<Vector3d>();
            var normal = new List<Vector3d>();
            var part = new List<int>();
            for (int c = 0; c < n; ++c) {
                double sum = 0;
                int at = -1;
                for (int k = 0; k < per && tris[c].Count > 0; ++k) {
                    double goal = area[c] * ((k + 0.5) / per);
                    while (at < 0 || (sum < goal && at + 1 < tris[c].Count))
                        sum += mesh.GetTriArea(tris[c][++at]);
                    // (the plastic number's sequence, folded into the triangle)
                    double u = (0.5 + 0.7548776662466927 * (k + 1)) % 1, v = (0.5 + 0.5698402909980532 * (k + 1)) % 1;
                    if (u + v > 1) {
                        u = 1 - u;
                        v = 1 - v;
                    }
                    int t = tris[c][at];
                    Vector3d p = mesh.GetTriVertex(t, 0);
                    from.Add(p + u * (mesh.GetTriVertex(t, 1) - p) + v * (mesh.GetTriVertex(t, 2) - p));
                    normal.Add(mesh.GetTriNormal(t));
                    part.Add(c);
                }
            }
            made.Asked = from.Count;
            var middle = new Vector3d[from.Count];
            var depth = new double[from.Count];
            var solid = new bool[from.Count];
            if (from.Count > 0) {
                var tree = new DMeshAABBTree3(mesh, true);
                tree.WindingNumber(Vector3d.Zero);
                if (each(from.Count, cancel, (i) => {
                    if (!(normal[i].LengthSquared > 0.5))      // (a needle can have an area and no normal)
                        return;
                    // (inward first; outward for a triangle that faces the wrong way)
                    for (int side = -1; side <= 1 && solid[i] == false; side += 2) {
                        Vector3d d = side * normal[i];
                        double step = 1e-9 * boxes[part[i]].DiagonalLength;
                        var ray = new Ray3d(from[i] + step * d, d, true);
                        int hit = tree.FindNearestHitTriangle(ray);
                        if (hit == DMesh3.InvalidID)
                            continue;
                        var tri = new Triangle3d(mesh.GetTriVertex(hit, 0), mesh.GetTriVertex(hit, 1), mesh.GetTriVertex(hit, 2));
                        var cross = new IntrRay3Triangle3(ray, tri);
                        if (cross.Find() == false)
                            continue;
                        middle[i] = from[i] + (step + 0.5 * cross.RayParameter) * d;
                        depth[i] = cross.RayParameter / boxes[part[i]].DiagonalLength;
                        solid[i] = Math.Abs(tree.WindingNumber(middle[i])) > 0.5;
                    }
                }) == false)
                    return null;
            }
            var points = new List<Vector3d>();
            var of = new List<int>();
            var depths = new List<double>();
            for (int i = 0; i < middle.Length; ++i)
                if (solid[i]) {
                    depths.Add(depth[i]);
                    points.Add(middle[i]);
                    of.Add(part[i]);
                    made.Count[part[i]]++;
                }
            made.points = points.ToArray();
            made.partOf = of.ToArray();
            made.depth = depths.ToArray();
            return made;
        }

        static void join_loose(List<int>[] tris, double[] area, AxisAlignedBox3d[] boxes)
        {
            var loose = new List<int>();
            var looseBoxes = new List<AxisAlignedBox3d>();
            for (int i = 0; i < tris.Length; ++i)
                if (tris[i].Count > 0 && tris[i].Count < 4) {
                    loose.Add(i);
                    looseBoxes.Add(boxes[i]);
                }
            // (null: too many boxes lie on top of each other, all of them are one part)
            int count;
            int[] group = MeshRobustRepairSolidifyGuard.group(looseBoxes, MeshRobustRepairLostParts.BoxPadding, out count, MeshRepairMetrics.MaxPartPairs);
            var first = new Dictionary<int, int>();
            for (int k = 0; k < loose.Count; ++k) {
                int g = group == null ? 0 : group[k], i = loose[k], to;
                if (first.TryGetValue(g, out to) == false) {
                    first[g] = i;
                    continue;
                }
                tris[to].AddRange(tris[i]);
                area[to] += area[i];
                boxes[to].Contain(boxes[i]);
                tris[i].Clear();
            }
        }

        /// <summary>
        /// whether each part has at least share of its points in result; false if cancelled. Points in walls thinner than minDepth of the part count only where it has few others: beside a part
        /// that is stored twice with different cracks they are between the two
        /// </summary>
        public bool AllKept(DMesh3 result, double share, double minDepth, Func<bool> cancel = null)
        {
            bool[] solid = solid_in(result, cancel);
            if (solid == null)
                return false;
            var deep = new int[Count.Length];
            var all = new int[Count.Length];
            var deepKept = new int[Count.Length];
            var allKept = new int[Count.Length];
            for (int i = 0; i < points.Length; ++i) {
                int p = partOf[i], k = solid[i] ? 1 : 0, d = depth[i] >= minDepth ? 1 : 0;
                all[p]++;
                allKept[p] += k;
                deep[p] += d;
                deepKept[p] += d * k;
            }
            for (int p = 0; p < all.Length; ++p)
                if (4 * deep[p] >= all[p] ? deepKept[p] < share * deep[p] : allKept[p] < share * all[p])
                    return false;
            return true;
        }

        /// <summary> per part the points that are solid in result; null if cancelled </summary>
        public int[] Kept(DMesh3 result, Func<bool> cancel = null)
        {
            var kept = new int[Count.Length];
            bool[] solid = solid_in(result, cancel);
            if (solid == null)
                return null;
            for (int i = 0; i < points.Length; ++i)
                if (solid[i])
                    kept[partOf[i]]++;
            return kept;
        }

        // per point; null if cancelled
        bool[] solid_in(DMesh3 result, Func<bool> cancel)
        {
            var solid = new bool[points.Length];
            if (points.Length == 0 || result.TriangleCount == 0)
                return solid;
            var tree = new DMeshAABBTree3(result, true);
            tree.WindingNumber(Vector3d.Zero);
            return each(points.Length, cancel, (i) => { solid[i] = Math.Abs(tree.WindingNumber(points[i])) > 0.5; }) ? solid : null;
        }

        /// <summary> the first part of which a keeps less than b, by more than Margin of its points; -1 if none </summary>
        public int FirstWorse(int[] a, int[] b)
        {
            for (int i = 0; i < Count.Length; ++i)
                if (b[i] - a[i] > Margin * Count[i])
                    return i;
            return -1;
        }

        // body for 0 to n - 1 in parallel, in batches with a cancel check between them; false if cancelled
        static bool each(int n, Func<bool> cancel, Action<int> body)
        {
            const int batch = 4096;
            for (int first = 0; first < n; first += batch) {
                if (cancel != null && cancel())
                    return false;
                gParallel.ForEach(new Interval1i(first, Math.Min(n, first + batch) - 1), body);
            }
            return true;
        }
    }
}
