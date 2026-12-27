using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // PROBE (#4098), not for merging: the connected pieces of the input's surface that one can see and that the result lacks
    public static class MeshRobustRepairLostPatch
    {
        // (all lengths as shares of the diagonal of the input's bounds)
        internal const double Lost = 0.002, Spacing = 0.003, Joined = 0.006;

        public struct Patch
        {
            public bool Inside;         // in the solid of the result: a filled pocket or bore. Else the surface is gone
            public double Area, Extent, Depth, Wide;     // share of the area, diagonal of its bounds, largest distance to the result, area over extent squared
            public int Samples;
            public Vector3d At;
        }

        /// <summary> the largest ones first, by extent, both kinds </summary>
        public static List<Patch> Find(DMesh3 given, DMesh3 result)
        {
            var res = new List<Patch>();
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (!(diagonal > 0) || result.TriangleCount == 0)
                return res;
            var points = new List<Vector3d>();
            var normals = new List<Vector3d>();
            var areas = new List<double>();
            double total = 0;
            foreach (int t in given.TriangleIndices()) {
                double area = given.GetTriArea(t);
                if (!(area > 0))
                    continue;
                total += area;
                int k = (int)Math.Min(150, Math.Ceiling(Math.Sqrt(area) / (Spacing * diagonal)));
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                given.GetTriVertices(t, ref a, ref b, ref c);
                var of = new Vector3d[k * k];
                MeshRobustRepairLostArea.Samples(a, b, c, k, of, 0);
                Vector3d n = given.GetTriNormal(t);
                foreach (Vector3d q in of) {
                    points.Add(q);
                    normals.Add(n);
                    areas.Add(area / of.Length);
                }
            }
            var made = new DMeshAABBTree3(result, true);
            var tree = new DMeshAABBTree3(given, true);
            made.FastWindingNumber(points[0]);
            Vector3d[] rays = MeshRobustRepairWrapVolume.directions();
            var kind = new sbyte[points.Count];
            var far = new double[points.Count];
            gParallel.ForEach(Interval1i.Range(points.Count), (i) => {
                double d2;
                if (made.FindNearestTriangle(points[i], out d2, Lost * diagonal) != DMesh3.InvalidID)
                    return;
                if (!seen(tree, points[i], normals[i], rays, diagonal))
                    return;
                int near = made.FindNearestTriangle(points[i], out d2, 0.05 * diagonal);
                far[i] = near == DMesh3.InvalidID ? 0.05 : Math.Sqrt(d2) / diagonal;
                kind[i] = made.FastWindingNumber(points[i]) > 0.5 ? (sbyte)2 : (sbyte)1;
            });
            for (int which = 1; which <= 2; ++which) {
                double cell = Joined * diagonal;
                var grid = new Dictionary<Vector3i, List<int>>();
                for (int i = 0; i < kind.Length; ++i)
                    if (kind[i] == which) {
                        Vector3i at = of_cell(points[i], cell);
                        List<int> list;
                        if (grid.TryGetValue(at, out list) == false)
                            grid[at] = list = new List<int>();
                        list.Add(i);
                    }
                var done = new HashSet<Vector3i>();
                foreach (Vector3i first in grid.Keys) {
                    if (done.Add(first) == false)
                        continue;
                    var p = new Patch() { Inside = which == 2 };
                    AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                    var next = new Queue<Vector3i>();
                    next.Enqueue(first);
                    while (next.Count > 0) {
                        Vector3i u = next.Dequeue();
                        foreach (int i in grid[u]) {
                            p.Area += areas[i];
                            p.Samples++;
                            if (far[i] > p.Depth) {
                                p.Depth = far[i];
                                p.At = points[i];
                            }
                            box.Contain(points[i]);
                        }
                        for (int x = -1; x <= 1; ++x)
                            for (int y = -1; y <= 1; ++y)
                                for (int z = -1; z <= 1; ++z) {
                                    var v = new Vector3i(u.x + x, u.y + y, u.z + z);
                                    if (grid.ContainsKey(v) && done.Add(v))
                                        next.Enqueue(v);
                                }
                    }
                    p.Extent = box.DiagonalLength / diagonal;
                    p.Wide = p.Area / Math.Max(1e-30, box.DiagonalLengthSquared());
                    p.Area /= total;
                    res.Add(p);
                }
            }
            res.Sort((a, b) => a.Extent != b.Extent ? b.Extent.CompareTo(a.Extent) : b.Area.CompareTo(a.Area));
            return res;
        }

        static double DiagonalLengthSquared(this AxisAlignedBox3d box) { double d = box.DiagonalLength; return d * d; }

        static Vector3i of_cell(Vector3d p, double cell) { return new Vector3i((int)Math.Floor(p.x / cell), (int)Math.Floor(p.y / cell), (int)Math.Floor(p.z / cell)); }

        // at least one ray in the directions of one side leaves the input
        static bool seen(DMeshAABBTree3 tree, Vector3d p, Vector3d n, Vector3d[] rays, double diagonal)
        {
            for (int side = -1; side <= 1; side += 2) {
                Vector3d from = p + side * 1e-5 * diagonal * n;
                foreach (Vector3d r in rays)
                    if (side * r.Dot(n) > 0.05 && tree.FindNearestHitTriangle(new Ray3d(from, r)) == DMesh3.InvalidID)
                        return true;
            }
            return false;
        }
    }
}
