using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A turned block far from the origin and one to four thin small solids at its top, 1e-7 to 1e-2 in size (#3463): the exact union has short
    /// edges in the top and often a small separate part right beside it.
    /// </summary>
    static class ThinPartCases
    {
        static double Sym(Random r) => 2 * r.NextDouble() - 1;

        public static DMesh3[] Make(int seed)
        {
            var r = new Random(seed);
            const double size = 1e-6;
            DMesh3 block = Block(r);
            var at = new Vector3d(2 * (0.2 + 0.6 * r.NextDouble()), 2 * (0.2 + 0.6 * r.NextDouble()), 0);
            DMesh3 thin = null;
            int count = 1 + r.Next(4);
            for (int i = 0; i < count; ++i) {
                double s = size * (r.Next(3) == 0 ? 1 : 0.05);
                var off = new Vector3d(size * Sym(r) * 4, size * Sym(r) * 4, size * Sym(r) * r.Next(2));
                DMesh3 next = Thin(r, 4 * s, at + off, r.Next(4));
                if (thin == null)
                    thin = next;
                else {
                    var u = new ExactMeshBoolean(thin, next, ExactMeshBoolean.Operations.Union) { SafeRounding = false };
                    if (u.Compute())
                        thin = u.Result;
                }
            }
            return Turned(r, block, thin);
        }

        /// <summary>
        /// the block and one thin small solid 1e-9 to 1e-4 below its top (the difference has a hollow space there) or above it (the union has a part there)
        /// </summary>
        public static DMesh3[] Beside(int seed, bool above)
        {
            var r = new Random(seed);
            DMesh3 block = Block(r);
            var at = new Vector3d(0.4 + 1.2 * r.NextDouble(), 0.4 + 1.2 * r.NextDouble(), 0);
            DMesh3 thin = Thin(r, 4e-6 * Math.Pow(10, -2.5 + 3.5 * r.NextDouble()), at, r.Next(9));
            double gap = 1e-6 * Math.Pow(10, -3 + 5 * r.NextDouble()), by = above ? gap - thin.CachedBounds.Min.z : -gap - thin.CachedBounds.Max.z;
            foreach (int v in thin.VertexIndices().ToArray())
                thin.SetVertex(v, thin.GetVertex(v) + by * Vector3d.AxisZ);
            return Turned(r, block, thin);
        }

        // both turned by the same angle about a random axis, and moved away from the origin by 1e3 to 3e8
        static DMesh3[] Turned(Random r, DMesh3 block, DMesh3 thin)
        {
            var turn = new Quaterniond(new Vector3d(Sym(r), Sym(r), Sym(r)).Normalized, r.NextDouble() * 360);
            Vector3d shift = Math.Pow(10, 3 + 5.5 * r.NextDouble()) * new Vector3d(Sym(r), Sym(r), Sym(r));
            foreach (DMesh3 m in new[] { block, thin })
                foreach (int v in m.VertexIndices().ToArray())
                    m.SetVertex(v, turn * m.GetVertex(v) + shift);
            return new[] { block, thin };
        }

        // the block [0, 2] x [0, 2] x [-3, 0], its top and bottom of 2 x 2 squares
        static DMesh3 Block(Random r)
        {
            const int n = 2;
            var m = new DMesh3();
            for (int l = 0; l < 2; ++l)
                for (int y = 0; y <= n; ++y)
                    for (int x = 0; x <= n; ++x)
                        m.AppendVertex(new Vector3d(x, y, l == 0 ? 0 * Sym(r) : -3));
            int low = (n + 1) * (n + 1);
            int id(int x, int y) => y * (n + 1) + x;
            for (int y = 0; y < n; ++y)
                for (int x = 0; x < n; ++x) {
                    int a = id(x, y), b = id(x + 1, y), c = id(x + 1, y + 1), d = id(x, y + 1);
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d);
                    m.AppendTriangle(low + a, low + c, low + b); m.AppendTriangle(low + a, low + d, low + c);
                }
            void side(int a, int b) { m.AppendTriangle(a, low + a, low + b); m.AppendTriangle(a, low + b, b); }
            for (int i = 0; i < n; ++i) {
                side(id(i, 0), id(i + 1, 0)); side(id(n, i), id(n, i + 1));
                side(id(n - i, n), id(n - i - 1, n)); side(id(0, n - i), id(0, n - i - 1));
            }
            return m;
        }

        // a thin tetrahedron (kind 0) or a thin prism of 3 to 5 sides
        static DMesh3 Thin(Random r, double size, Vector3d at, int kind)
        {
            double length = size * Math.Pow(10, 1.3 + 3.5 * r.NextDouble()), width = size * Math.Pow(10, -0.2 + 3 * r.NextDouble()),
                thickness = size * Math.Pow(10, -2.5 + 3 * r.NextDouble());
            double z0 = thickness * (r.NextDouble() - 1) + 0.3 * size * Sym(r), angle = r.NextDouble() * Math.PI;
            Vector3d u = new Vector3d(Math.Cos(angle), Math.Sin(angle), 0), w = new Vector3d(-u.y, u.x, 0), z = Vector3d.AxisZ;
            var p = new List<Vector3d>();
            if (kind == 0) {
                r.NextDouble();
                p.Add(at);
                p.Add(at + length * u + 0.2 * thickness * Sym(r) * z);
                p.Add(at + 0.5 * length * u + width * w + 0.2 * thickness * Sym(r) * z);
                p.Add(at + 0.4 * length * u + 0.3 * width * w + thickness * z);
            } else {
                for (int k = 0; k < 2; ++k)
                    for (int i = 0; i < 2 + kind; ++i) {
                        double a = 2 * Math.PI * i / (2 + kind);
                        p.Add(at + 0.5 * length * Math.Cos(a) * u + 0.5 * width * Math.Sin(a) * w + (k * thickness + 0.1 * thickness * Sym(r)) * z);
                    }
            }
            var hull = new ConvexHull3(p.Select(x => x + z0 * z - at).ToList()) { MergeCoplanarFaces = false };
            hull.Compute();
            var m = new DMesh3(hull.Result, true);
            foreach (int v in m.VertexIndices().ToArray())
                m.SetVertex(v, m.GetVertex(v) + at);
            return m;
        }
    }
}
