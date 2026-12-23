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
        Vector3d[] points;
        int[] partOf;

        // per vertex the part: triangles connected by vertices at the same position (loose triangles that fit are one part); n: the number of them
        static int[] parts_by_position(DMesh3 mesh, out int n)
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
            var middle = new Vector3d[from.Count];
            var solid = new bool[from.Count];
            if (from.Count > 0) {
                var tree = new DMeshAABBTree3(mesh, true);
                tree.WindingNumber(Vector3d.Zero);
                if (each(from.Count, cancel, (i) => {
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
                        solid[i] = Math.Abs(tree.WindingNumber(middle[i])) > 0.5;
                    }
                }) == false)
                    return null;
            }
            var points = new List<Vector3d>();
            var of = new List<int>();
            for (int i = 0; i < middle.Length; ++i)
                if (solid[i]) {
                    points.Add(middle[i]);
                    of.Add(part[i]);
                    made.Count[part[i]]++;
                }
            made.points = points.ToArray();
            made.partOf = of.ToArray();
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

        /// <summary> per part the points that are solid in result; null if cancelled </summary>
        public int[] Kept(DMesh3 result, Func<bool> cancel = null)
        {
            var kept = new int[Count.Length];
            if (points.Length == 0 || result.TriangleCount == 0)
                return kept;
            var tree = new DMeshAABBTree3(result, true);
            tree.WindingNumber(Vector3d.Zero);
            var solid = new bool[points.Length];
            if (each(points.Length, cancel, (i) => { solid[i] = Math.Abs(tree.WindingNumber(points[i])) > 0.5; }) == false)
                return null;
            for (int i = 0; i < points.Length; ++i)
                if (solid[i])
                    kept[partOf[i]]++;
            return kept;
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
