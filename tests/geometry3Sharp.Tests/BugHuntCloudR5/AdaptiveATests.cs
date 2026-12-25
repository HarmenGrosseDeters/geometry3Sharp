using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.AdaptiveA
{
    public class AdaptiveATests
    {
        class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        // signed distance of a box (center c, half extents h), negative inside
        static double Box(Vector3d p, Vector3d c, Vector3d h)
        {
            double x = Math.Abs(p.x - c.x) - h.x, y = Math.Abs(p.y - c.y) - h.y, z = Math.Abs(p.z - c.z) - h.z;
            double ox = Math.Max(x, 0), oy = Math.Max(y, 0), oz = Math.Max(z, 0);
            return Math.Sqrt(ox * ox + oy * oy + oz * oz) + Math.Min(Math.Max(x, Math.Max(y, z)), 0);
        }

        static AdaptiveDualContouring Make(Func<Vector3d, double> f, double tolerance)
        {
            return new AdaptiveDualContouring() {
                Implicit = new Fn(f), InsideIsLess = true, CellSize = 1, Tolerance = tolerance,
                Bounds = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(16, 16, 16))
            };
        }

        static double Side(Vector3d a, Vector3d b, double x, double y)
        {
            return (a.x - x) * (b.y - y) - (a.y - y) * (b.x - x);
        }

        // triangles crossed by the vertical line through (x, y)
        static int Crossings(DMesh3 m, double x, double y)
        {
            int n = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i it = m.GetTriangle(t);
                Vector3d a = m.GetVertex(it.a), b = m.GetVertex(it.b), c = m.GetVertex(it.c);
                double s0 = Side(a, b, x, y), s1 = Side(b, c, x, y), s2 = Side(c, a, x, y);
                if ((s0 > 0 && s1 > 0 && s2 > 0) || (s0 < 0 && s1 < 0 && s2 < 0)) n++;
            }
            return n;
        }

        // The merge may not change the topology of the uniform contour. A tube (rod, rod on a cube, through hole) of 0.4 x 0.4 cells
        // has all its Hermite planes 0.2 cells from its axis, so with the default tolerance 0.25 each block's ring of it
        // becomes one vertex and every triangle of the tube vanishes: the rod is gone, the hole is closed.
        [Theory]
        [InlineData("rod", 7.313, 5.017, 2)]           // 10 cells long, the whole solid
        [InlineData("rodOnCube", 12.313, 7.017, 2)]    // sticks out of the cube by 6.3 cells
        [InlineData("throughHole", 7.013, 7.027, 0)]   // 8.4 cells deep
        public void TubeThinnerThanTwiceTheTolerance_StaysInTheResult(string shape, double x, double y, int expected)
        {
            Vector3d thin = new Vector3d(3.8, 0.2, 0.2);
            Func<Vector3d, double> f;
            if (shape == "rod")
                f = p => Box(p, new Vector3d(7.5, 5, 5), new Vector3d(5, 0.2, 0.2));
            else if (shape == "rodOnCube")
                f = p => Math.Min(Box(p, new Vector3d(5.3, 7, 7), new Vector3d(3.2, 3.3, 3.4)), Box(p, new Vector3d(11, 7, 7), thin));
            else
                f = p => Math.Max(Box(p, new Vector3d(8, 8, 8.3), new Vector3d(6.3, 6.3, 4.2)), 0.2 - Math.Max(Math.Abs(p.x - 7), Math.Abs(p.y - 7)));

            var uniform = Make(f, 0);
            uniform.Generate();
            Assert.Equal(expected, Crossings(uniform.Mesh, x, y));      // the uniform contour has the feature

            var ad = Make(f, 0.25);
            ad.Generate();
            Assert.Equal(expected, Crossings(ad.Mesh, x, y));
        }

        // An empty contour has no intersecting pair: Tolerance 0 says so, the default tolerance must not say the opposite.
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.25)]
        public void EmptyContour_IsSelfIntersectionFree(double tolerance)
        {
            var ad = Make(p => 1 + p.x, tolerance);     // positive everywhere in the bounds: no surface
            ad.Generate();
            Assert.NotNull(ad.Mesh);
            Assert.Equal(0, ad.Mesh.TriangleCount);
            Assert.True(ad.SelfIntersectionFree);
            Assert.True(ad.BaseSelfIntersectionFree);
        }
    }
}
