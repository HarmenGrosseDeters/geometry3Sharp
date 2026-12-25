using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.AdaptiveB
{
    /// <summary> AdaptiveDualContouring: pieces of the surface that the merge loses without a report, and the flag of an empty result </summary>
    [Trait("BugHunt", "OpenContract")]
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

        // A plane n.p = 0 through a box of half size 1, everything at its default: the merge keeps no triangle, the uniform contour is right.
        [Theory]
        [InlineData(0.3, 0.2, 1.0, 0.2)]
        [InlineData(0.3, 0.2, 1.0, 0.05)]
        [InlineData(0.0, 0.0, 1.0, 0.1)]
        public void PlaneThroughTheBox_DefaultOptions_IsNotDropped(double nx, double ny, double nz, double cellSize)
        {
            Vector3d n = new Vector3d(nx, ny, nz).Normalized;
            double[] area = new double[2];
            int[] count = new int[2];
            for (int k = 0; k < 2; ++k) {
                var dc = new DualContouring() {
                    Implicit = new Fn(p => n.Dot(p)), InsideIsLess = true, CellSize = cellSize,
                    Bounds = new AxisAlignedBox3d(Vector3d.Zero, 1.0)
                };
                if (k == 0)
                    dc.Simplify = false;
                dc.Generate();
                count[k] = dc.Mesh.TriangleCount;
                foreach (int tid in dc.Mesh.TriangleIndices())
                    area[k] += dc.Mesh.GetTriArea(tid);
            }
            Assert.True(Math.Abs(area[1] - area[0]) < 0.05 * area[0], "uniform: " + count[0] + " triangles, area " + area[0]
                + "; default: " + count[1] + " triangles, area " + area[1]);
        }
    }
}
