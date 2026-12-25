using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.DelaunayB
{
    public class DelaunayBTests
    {
        const double S = 1.0 / 524288;      // 2^-19 = 1.9e-6, so all input coordinates are exact

        // S1: three points 2^-19 apart at the origin and one point at (1e4, 7e3, 9e3), the far one first.
        // The normal of the small triangle is (1, -1, 1); centre = t * (1, -1, 1) + O(1e-5) with t * (a.x - a.y + a.z) = |a|^2 / 2:
        // t = 1.15e8 / 1.2e4 = 9583.3333.
        [Fact]
        public void Circumcenter_FarVertexFirst_IsTheCircumcenter()
        {
            Vector3d a = new Vector3d(1e4, 7e3, 9e3), b = Vector3d.Zero, c = new Vector3d(S, 2 * S, S), d = new Vector3d(-S, S, 2 * S);
            double t = 115000000.0 / 12000.0;
            Vector3d cc = Delaunay3.Circumcenter(a, c, b, d);
            Assert.True(cc.Distance(new Vector3d(t, -t, t)) < 1e-3, "center " + cc.x + " " + cc.y + " " + cc.z + ", expected " + t + " " + (-t) + " " + t);
        }

        // S2: the volume of every cell against exact integers (all coordinates are multiples of 2^-19)
        [Fact]
        public void CellVolume_FarVertexFirst_IsTheVolume()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(new Vector3d(-1e4, -7e3, -9e3), new Vector3d(8e3, 1e4, 6e3)));
            Vector3d[] pts = { Vector3d.Zero, new Vector3d(S, 2 * S, S), new Vector3d(-S, S, 2 * S), new Vector3d(2 * S, -S, S) };
            foreach (Vector3d p in pts)
                Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(p, -1, 0, out _));
            Assert.Null(dt.Validate(true));                 // every cell is exactly positive
            foreach (int c in dt.CellIndices()) {
                double exact = ExactVolume(dt.GetVertex(dt.CellVertex(c, 0)), dt.GetVertex(dt.CellVertex(c, 1)),
                    dt.GetVertex(dt.CellVertex(c, 2)), dt.GetVertex(dt.CellVertex(c, 3)));
                Assert.True(exact > 0);
                double v = dt.CellVolume(c);
                Assert.True(Math.Abs(v - exact) <= 1e-6 * exact, "cell " + c + " volume " + v + ", exact " + exact);
            }
        }

        static double ExactVolume(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            BigInteger[] u = Diff(b, a), v = Diff(c, a), w = Diff(d, a);
            BigInteger det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0]);
            return (double)det * S * S * S / 6.0;
        }

        static BigInteger[] Diff(Vector3d p, Vector3d q)
        {
            return new[] { Units(p.x) - Units(q.x), Units(p.y) - Units(q.y), Units(p.z) - Units(q.z) };
        }

        static BigInteger Units(double x) { return new BigInteger(x * 524288.0); }

        // S3: two insertions make the vertices 8 and 9; the id 10 does not exist, so it has no cells and no edges
        [Fact]
        public void IncidentCellsAndIsEdge_OfAnIdThatIsNoVertex_AreEmpty()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)) { RefinementSupport = true };
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(0.3, 0.4, 0.5), -1, 0, out _));
            Assert.Equal(Delaunay3.InsertResult.Inserted, dt.Insert(new Vector3d(0.6, 0.35, 0.55), -1, 0, out _));
            Assert.Equal(10, dt.VertexCount);
            var cells = new List<int>();
            dt.IncidentCells(10, cells);
            bool edge = dt.IsEdge(10, 0, out _);
            Assert.True(cells.Count == 0 && !edge, "id 10: " + cells.Count + " incident cells of " + dt.CellCount + ", IsEdge(10, 0) = " + edge);
        }

        // S4: a vertex and itself are no edge, a triangle with a repeated vertex is no facet
        [Fact]
        public void IsEdgeAndIsFacet_WithARepeatedVertex_AreFalse()
        {
            var dt = new Delaunay3(new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One)) { RefinementSupport = true };
            bool edge = dt.IsEdge(0, 0, out _);
            bool facet = dt.IsFacet(0, 0, 7, out _, out int f);     // 0 and 7 are the ends of the box diagonal
            Assert.True(!edge && !facet, "IsEdge(0, 0) = " + edge + ", IsFacet(0, 0, 7) = " + facet + " with facet index " + f);
        }
    }
}
