using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.AdaptiveB
{
    /// <summary> AdaptiveDualContouring: pieces of the surface that the merge loses without a report, and the flag of an empty result </summary>
    [Trait("BugHunt", "Confirmed")]
    public class AdaptiveBTests
    {
        class Fn : ImplicitFunction3d
        {
            readonly Func<Vector3d, double> f;
            public Fn(Func<Vector3d, double> f) { this.f = f; }
            public double Value(ref Vector3d p) { return f(p); }
        }

        static double Ball(Vector3d p, double x, double r)
        {
            return (p - new Vector3d(x, 5, 5)).Length - r;
        }
        // rod along x from x0 to x1 around the line y = z = 5
        static double Rod(Vector3d p, double r, double x0, double x1)
        {
            double y = p.y - 5, z = p.z - 5;
            return Math.Max(Math.Sqrt(y * y + z * z) - r, Math.Max(x0 - p.x, p.x - x1));
        }
        static double Block(Vector3d p)
        {
            return Math.Max(Math.Abs(p.x - 5) - 2.6, Math.Max(Math.Abs(p.y - 5) - 3.4, Math.Abs(p.z - 5) - 3.3));
        }

        // cell size 1, grid 16 x 10 x 10; tolerance 0.25 is the default
        static AdaptiveDualContouring Contour(Func<Vector3d, double> f, double tolerance)
        {
            var ad = new AdaptiveDualContouring();
            ad.Implicit = new Fn(f);
            ad.InsideIsLess = true;
            ad.Bounds = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(16, 10, 10));
            ad.CellSize = 1;
            ad.Tolerance = tolerance;
            ad.Generate();
            return ad;
        }

        // x range of the triangles (vertices without triangles do not count)
        static void RangeX(DMesh3 m, out double min, out double max)
        {
            min = double.MaxValue; max = double.MinValue;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    double x = m.GetVertex(tv[k]).x;
                    min = Math.Min(min, x); max = Math.Max(max, x);
                }
            }
        }

        // connected components of the triangles, and V - E + F over the vertices that have triangles
        static void Topology(DMesh3 m, out int components, out int euler)
        {
            var parent = new Dictionary<int, int>();
            Func<int, int> find = (v) => { while (parent[v] != v) v = parent[v]; return v; };
            var edges = new HashSet<long>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k)
                    if (parent.ContainsKey(tv[k]) == false) parent[tv[k]] = tv[k];
                for (int k = 0; k < 3; ++k) {
                    int a = tv[k], b = tv[(k + 1) % 3];
                    edges.Add(((long)Math.Min(a, b) << 32) | (long)Math.Max(a, b));
                    int ra = find(a), rb = find(b);
                    if (ra != rb) parent[ra] = rb;
                }
            }
            components = 0;
            foreach (var kv in parent) if (kv.Key == kv.Value) components++;
            euler = parent.Count - edges.Count + m.TriangleCount;
        }

        // A rod of radius 0.2 cells: all its Hermite planes are within 0.25 cells of its axis, so every ring of it merges into one
        // vertex and all its triangles collapse. The cluster vertices are left without triangles, which vertex_bad takes as fine.
        // "wire": the rod alone, x in [1.5, 13.4]: empty mesh. "antenna": on a ball (x from 1.6), tip at 13.4: the rod is cut off.
        [Theory]
        [InlineData("wire", 1.5)]
        [InlineData("antenna", 1.6)]
        public void ThinRod_OfTheUniformContour_IsNotDropped(string shape, double xMin)
        {
            Func<Vector3d, double> f = p => Rod(p, 0.2, 1.5, 13.4);
            if (shape == "antenna") f = p => Math.Min(Ball(p, 4, 2.4), Rod(p, 0.2, 4, 13.4));
            double lo, hi;
            var uniform = Contour(f, 0);
            RangeX(uniform.Mesh, out lo, out hi);
            Assert.InRange(lo, xMin - 1, xMin + 1);
            Assert.InRange(hi, 12.4, 14.4);

            var ad = Contour(f, 0.25);
            Assert.True(ad.Mesh.TriangleCount > 0, "no triangle left of " + ad.UniformTriangles + ", SelfIntersectionFree " + ad.SelfIntersectionFree);
            RangeX(ad.Mesh, out lo, out hi);
            Assert.InRange(lo, xMin - 1, xMin + 1);
            Assert.InRange(hi, 12.4, 14.4);
        }

        // "The topology of the base is kept". Here no vertex is left without triangles (a check for those does not find it):
        // "barbell": two balls joined by a rod of radius 0.2 cells, one body (V - E + F = 2) that falls into two;
        // "drilled": a block with a through hole of radius 0.2 cells (one handle, V - E + F = 0) whose hole is closed.
        [Theory]
        [InlineData("barbell", 1, 2)]
        [InlineData("drilled", 1, 0)]
        public void Merge_KeepsTheTopologyOfTheUniformContour(string shape, int components, int euler)
        {
            Func<Vector3d, double> f = p => Math.Min(Math.Min(Ball(p, 4, 2.4), Ball(p, 11, 2.4)), Rod(p, 0.2, 4, 11));
            if (shape == "drilled") f = p => Math.Max(Block(p), -Rod(p, 0.2, -100, 100));
            int c, chi;
            var uniform = Contour(f, 0);
            Topology(uniform.Mesh, out c, out chi);
            Assert.Equal(components, c);
            Assert.Equal(euler, chi);

            var ad = Contour(f, 0.25);
            Topology(ad.Mesh, out c, out chi);
            Assert.Equal(components, c);
            Assert.Equal(euler, chi);
        }

        // no surface in the grid: an empty mesh has no intersecting pair. Tolerance 0 says so, the default tolerance does not
        // (the early return for 0 triangles copies the flag of a uniform contour that was made without the check)
        [Fact]
        public void EmptyResult_IsSelfIntersectionFree()
        {
            Func<Vector3d, double> f = p => p.Length + 1;
            var uniform = Contour(f, 0);
            Assert.Equal(0, uniform.Mesh.TriangleCount);
            Assert.True(uniform.SelfIntersectionFree);

            var ad = Contour(f, 0.25);
            Assert.Equal(0, ad.Mesh.TriangleCount);
            Assert.True(ad.SelfIntersectionFree);
            Assert.True(ad.BaseSelfIntersectionFree);
        }
    }
}
