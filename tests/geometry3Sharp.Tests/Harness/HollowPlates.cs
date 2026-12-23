using System;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary> hollow plates so thin that the rounding repair of a Boolean removes their outer wall (#3609), and a solid beside, through or around them </summary>
    static class HollowPlates
    {
        static readonly int[] Box = { 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6 };
        static readonly int[] Tetrahedron = { 0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3 };
        static readonly int[] Octahedron = { 0, 4, 2, 2, 4, 1, 1, 4, 3, 3, 4, 0, 2, 5, 0, 1, 5, 2, 3, 5, 1, 0, 5, 3 };

        static void Add(DMesh3 mesh, Vector3d[] corners, int[] triangles, bool solid)
        {
            int n = mesh.MaxVertexID;
            foreach (Vector3d p in corners)
                mesh.AppendVertex(p);
            for (int i = 0; i < triangles.Length; i += 3)
                mesh.AppendTriangle(n + triangles[i], n + triangles[i + (solid ? 1 : 2)], n + triangles[i + (solid ? 2 : 1)]);
        }

        static Vector3d[] Corners(Vector3d lo, Vector3d hi) =>
            Enumerable.Range(0, 8).Select(k => new Vector3d((k & 1) == 0 ? lo.x : hi.x, (k & 2) == 0 ? lo.y : hi.y, (k & 4) == 0 ? lo.z : hi.z)).ToArray();

        static readonly Vector3d[] Corner = { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ };

        /// <summary> a small tetrahedron with its corner at the point, inside out </summary>
        public static DMesh3 InsideOut(Vector3d corner, double edge)
        {
            var mesh = new DMesh3();
            Add(mesh, Corner.Select(c => corner + edge * c).ToArray(), Tetrahedron, false);
            return mesh;
        }

        /// <summary>
        /// the scene of the issue: a box, and apart from it a plate 2^-thickness thick and 2^(2-side) wide with a hollow space in it; levels 3: with a solid in
        /// that hollow space, 4: with a hollow space in that solid; innerFirst: the parts stored from the inside to the outside
        /// </summary>
        public static DMesh3[] Scene(int side, int thickness, int levels = 2, bool innerFirst = false)
        {
            var size = new Vector3d(Math.Pow(2, -thickness - 2), Math.Pow(2, -side), Math.Pow(2, -side));
            Vector3d at(Vector3d p) => new Vector3d(-2, 1, -1) + size * p;
            var plate = new DMesh3();
            for (int k = 0; k < levels; ++k) {
                int level = innerFirst ? levels - 1 - k : k;
                double lo = 1 + 0.125 * (level - 1), edge = level == 1 ? 2 : level == 2 ? 1.25 : 0.5;
                if (level == 0)
                    Add(plate, Corners(at(Vector3d.Zero), at(4 * Vector3d.One)), Box, true);
                else
                    Add(plate, Corner.Select(c => at(lo * Vector3d.One + edge * c)).ToArray(), Tetrahedron, (level & 1) == 0);
            }
            var box = new DMesh3();
            Add(box, Corners(new Vector3d(1, 0, 0), new Vector3d(3, 2, 2)), Box, true);
            return new[] { box, plate };
        }

        /// <summary>
        /// a plate 2^-49 thick, a tetrahedron as its hollow space on four corners of it, and at each of these corners a solid that points away from the plate
        /// (from the review of #3609)
        /// </summary>
        public static DMesh3 HollowBetweenFourSolids()
        {
            var mesh = new DMesh3();
            Vector3d[] c = Corners(Vector3d.One, new Vector3d(1 + Math.Pow(2, -10), 1 + Math.Pow(2, -10), 1 + Math.Pow(2, -49)));
            Add(mesh, c, Box, true);
            void tetrahedron(Vector3d p, Vector3d q, Vector3d r, Vector3d s, bool solid) =>
                Add(mesh, new[] { p, q, r, s }, Tetrahedron, solid == (q - p).Dot((r - p).Cross(s - p)) > 0);
            tetrahedron(c[0], c[3], c[5], c[6], false);
            foreach (int k in new[] { 0, 3, 5, 6 }) {
                double x = (k & 1) == 0 ? -0.25 : 0.25, y = (k & 2) == 0 ? -0.25 : 0.25, z = (k & 4) == 0 ? -0.25 : 0.25;
                tetrahedron(c[k], c[k] + new Vector3d(x, y / 4, z / 4), c[k] + new Vector3d(x / 4, y, z / 4), c[k] + new Vector3d(x / 4, y / 4, z), true);
            }
            return mesh;
        }

        /// <summary>
        /// the other direction (#3609, second variant): a plate 2^-23 thick with a hollow space and a small solid in it, and a prism that passes 8e-14 beside that
        /// solid; the repair of the union removes the wall of the hollow space, and the small solid is then inside the plate
        /// </summary>
        public static DMesh3[] RemovedHollow()
        {
            Vector3d at(double x, double y, double units) => new Vector3d(x, y, 1 + units * Math.Pow(2, -27));
            var plate = new DMesh3();
            Add(plate, Corners(at(1, 0, 0), at(5, 4, 16)), Box, true);
            Add(plate, new[] { at(2, 1, 4), at(4, 1, 4), at(2, 3, 4), at(2, 1, 12) }, new[] { 0, 1, 2, 0, 3, 1, 1, 3, 2, 2, 3, 0 }, true);
            Add(plate, Corners(at(2.25, 1.25, 5), at(2.5, 1.5, 6)), Box, true);
            var prism = new DMesh3();
            double x0 = 2.5000000000000755, x1 = 3.5000000000000755, y0 = -0.7187499999570532, y1 = 1.2812500000429468;
            double z0 = -1.9999999617979947, z1 = 3.820200533688478E-08, z2 = 1.0000000382020053;
            Add(prism, new[] { new Vector3d(x0, y1, z2), new Vector3d(x0, y0, z1), new Vector3d(x0, y1, z0), new Vector3d(x1, y1, z2), new Vector3d(x1, y0, z1), new Vector3d(x1, y1, z0) },
                new[] { 0, 2, 1, 3, 4, 5, 0, 1, 4, 0, 4, 3, 1, 2, 5, 1, 5, 4, 2, 0, 3, 2, 3, 5 }, true);
            return new[] { plate, prism };
        }

        /// <summary> a plate 1e-13 to 1e-7 thick, turned, with 1 to 3 hollow spaces of three shapes, some with a solid inside, and a box apart from it, through it or around it </summary>
        public static DMesh3[] Random(int seed)
        {
            var r = new Random(seed);
            Vector3d direction() => new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized;
            double thickness = Math.Pow(10, -13 + 6 * r.NextDouble()), width = Math.Pow(2, -r.Next(0, 8));
            int count = r.Next(1, 4);
            var plate = new DMesh3();
            Add(plate, Corners(Vector3d.Zero, new Vector3d(1, count, 1)), Box, true);
            for (int c = 0; c < count; ++c) {
                Vector3d at(Vector3d p) => new Vector3d(0.15, c + 0.15, 0.15) + 0.7 * p;
                int shape = r.Next(3);
                if (shape == 0)
                    Add(plate, Corner.Select(at).ToArray(), Tetrahedron, false);
                else if (shape == 1)
                    Add(plate, Corners(at(Vector3d.Zero), at(Vector3d.One)), Box, false);
                else
                    Add(plate, new[] { new Vector3d(0, 0.5, 0.5), new Vector3d(1, 0.5, 0.5), new Vector3d(0.5, 0, 0.5), new Vector3d(0.5, 1, 0.5), new Vector3d(0.5, 0.5, 0), new Vector3d(0.5, 0.5, 1) }.Select(at).ToArray(), Octahedron, false);
                if (r.Next(2) == 0) {
                    if (shape == 0)
                        Add(plate, Corner.Select(p => at(0.1 * Vector3d.One + 0.4 * p)).ToArray(), Tetrahedron, true);
                    else
                        Add(plate, Corners(at(0.35 * Vector3d.One), at(0.65 * Vector3d.One)), Box, true);
                }
            }
            Quaterniond turn = r.Next(4) == 0 ? Quaterniond.Identity : new Quaterniond(direction(), 360 * r.NextDouble());
            Vector3d place = new Vector3d(r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1) * (r.Next(3) == 0 ? 100 : 1);
            foreach (int v in plate.VertexIndices())
                plate.SetVertex(v, place + turn * (new Vector3d(thickness, width, width) * plate.GetVertex(v)));
            double half = r.Next(2) == 0 ? 1 : 4;
            int where = r.Next(3);
            var turnBox = new Quaterniond(direction(), 360 * r.NextDouble());
            Vector3d middle = place + (where == 0 ? new Vector3d(9, 0, 0) : where == 1 ? turnBox * new Vector3d(half, 0, 0) : Vector3d.Zero);
            var box = new DMesh3();
            Add(box, Corners(-half * Vector3d.One, half * Vector3d.One).Select(p => middle + turnBox * p).ToArray(), Box, true);
            return new[] { box, plate };
        }
    }
}
