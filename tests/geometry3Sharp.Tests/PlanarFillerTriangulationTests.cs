using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // PlanarHoleFiller and PlanarSpansFiller fill with the constrained Delaunay triangulation of the loops
    public class PlanarFillerTriangulationTests
    {
        static Vector2d[] Ring(params double[] xy) =>
            Enumerable.Range(0, xy.Length / 2).Select(i => new Vector2d(xy[2 * i], xy[2 * i + 1])).ToArray();

        static readonly Vector2d[] Square = Ring(0, 0, 4, 0, 4, 4, 0, 4);
        static readonly Vector2d[] Hole = Ring(1, 1, 3, 1, 3, 3, 1, 3);

        // walls of height 1 over the rings, open at both ends; the first ring counterclockwise, holes are turned
        static DMesh3 Walls(params Vector2d[][] rings)
        {
            var mesh = new DMesh3();
            for (int r = 0; r < rings.Length; ++r) {
                Vector2d[] ring = r == 0 ? rings[r] : Enumerable.Reverse(rings[r]).ToArray();
                int n = ring.Length;
                int[] low = ring.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
                int[] high = ring.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 1))).ToArray();
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    mesh.AppendTriangle(low[i], low[j], high[j]);
                    mesh.AppendTriangle(low[i], high[j], high[i]);
                }
            }
            return mesh;
        }

        static PlanarHoleFiller Filler(DMesh3 mesh, double z, double edgeLength)
        {
            var filler = new PlanarHoleFiller(mesh) { FillTargetEdgeLen = edgeLength };
            filler.AddFillLoops(new MeshBoundaryLoops(mesh).Loops
                .Where(loop => Math.Abs(mesh.GetVertex(loop.Vertices[0]).z - z) < 0.5));
            filler.SetPlane(new Vector3d(0, 0, z), z > 0.5 ? Vector3d.AxisZ : -Vector3d.AxisZ);
            return filler;
        }

        static void CloseBothEnds(DMesh3 mesh, double edgeLength = double.MaxValue)
        {
            foreach (double z in new[] { 0.0, 1.0 }) {
                PlanarHoleFiller filler = Filler(mesh, z, edgeLength);
                Assert.True(filler.Fill(), "failed inserts " + filler.FailedInsertions + " merges " + filler.FailedMerges);
            }
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        static double Volume(DMesh3 mesh) => MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;

        [Theory]
        [InlineData(double.MaxValue)]
        [InlineData(0.3)]
        [InlineData(1.0)]
        public void Prism_WithAHole_Closes(double edgeLength)
        {
            // the sides of the squares lie on lines of the grid
            DMesh3 mesh = Walls(Square, Hole);
            CloseBothEnds(mesh, edgeLength);
            Assert.Equal(12, Math.Abs(Volume(mesh)), 9);
        }

        // points along a side are on a line only up to rounding, so the triangulation has slivers there, on either
        // side of it: each belongs inside or outside by the side of the ring, not by where its center rounds to
        [Theory]
        [InlineData(0.1)]
        [InlineData(0.7)]
        [InlineData(1.3)]
        [InlineData(2.9)]
        public void SidesWithManyPoints_AreFilledEdgeForEdge(double angle)
        {
            Vector2d Turn(Vector2d p) => new Vector2d(100 + Math.Cos(angle) * p.x - Math.Sin(angle) * p.y,
                100 + Math.Sin(angle) * p.x + Math.Cos(angle) * p.y);
            Vector2d[] Subdivided(Vector2d[] ring) => Enumerable.Range(0, 50 * ring.Length)
                .Select(i => Turn(Vector2d.Lerp(ring[i / 50], ring[(i / 50 + 1) % ring.Length], (i % 50) / 50.0))).ToArray();
            DMesh3 mesh = Walls(Subdivided(Square), Subdivided(Hole));
            CloseBothEnds(mesh);
            Assert.Equal(12, Math.Abs(Volume(mesh)), 7);
        }

        [Fact]
        public void GriddedFill_HasInnerVerticesClearOfTheLoops()
        {
            Vector2d Turn(Vector2d p) => new Vector2d(Math.Cos(0.3) * p.x - Math.Sin(0.3) * p.y, Math.Sin(0.3) * p.x + Math.Cos(0.3) * p.y);
            Vector2d[] outer = Square.Select(Turn).ToArray(), hole = Hole.Select(Turn).ToArray();
            DMesh3 mesh = Walls(outer, hole);
            int walls = mesh.MaxVertexID;
            CloseBothEnds(mesh, 0.25);
            var inner = mesh.VertexIndices().Where(v => v >= walls).Select(v => mesh.GetVertex(v).xy).ToList();
            Assert.True(inner.Count > 100, inner.Count.ToString());
            // a tenth of the grid step, which is 0.25 here
            var polygons = new[] { new Polygon2d(outer), new Polygon2d(hole) };
            Assert.All(inner, p => Assert.True(polygons.Min(r => Math.Sqrt(r.DistanceSquared(p))) > 0.024, p.ToString()));
        }

        [Fact]
        public void LoopWithAShortEdge_IsFilled()
        {
            // the insertion refused edges below 1e-6 of the size
            DMesh3 mesh = Walls(Ring(0, 0, 4, 0, 4, 4, 2, 4, 2 - 1e-7, 4, 0, 4));
            CloseBothEnds(mesh);
            Assert.Equal(16, Math.Abs(Volume(mesh)), 5);
        }

        [Fact]
        public void LoopThatCrossesItself_IsReported()
        {
            PlanarHoleFiller filler = Filler(Walls(Ring(0, 0, 4, 4, 4, 0, 0, 3)), 1, double.MaxValue);
            Assert.False(filler.Fill());
            Assert.Equal(1, filler.FailedInsertions);
        }

        [Fact]
        public void ManyPoints_AreFilled()
        {
            Vector2d[] Circle(double radius) => Enumerable.Range(0, 2000).Select(i => new Vector2d(
                radius * Math.Cos(2 * Math.PI * i / 2000), radius * Math.Sin(2 * Math.PI * i / 2000))).ToArray();
            DMesh3 mesh = Walls(Circle(2), Circle(1));
            CloseBothEnds(mesh);
            Assert.Equal(3 * Math.PI, Math.Abs(Volume(mesh)), 3);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void Prism_IsClosedInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Walls(Square.Select(s.Apply2d).ToArray(), Hole.Select(s.Apply2d).ToArray());
            CloseBothEnds(mesh, 0.7 * s.Scale);
            // the walls keep a height of 1
            Assert.Equal(12, Math.Abs(Volume(mesh)) / (s.Scale * s.Scale), 5);
        }

        // 2^k frames: the same triangles and, scaled back, the same vertices bit for bit
        [Theory]
        [InlineData(double.MaxValue)]
        [InlineData(0.3)]
        public void Fill_IsBitIdenticalAtPowersOfTwo(double edgeLength)
        {
            Vector2d Turn(Vector2d p) => new Vector2d(Math.Cos(0.3) * p.x - Math.Sin(0.3) * p.y, Math.Sin(0.3) * p.x + Math.Cos(0.3) * p.y);
            (List<Vector3d>, List<Index3i>) Closed(double scale)
            {
                DMesh3 mesh = Walls(Square.Select(p => scale * Turn(p)).ToArray(), Hole.Select(p => scale * Turn(p)).ToArray());
                CloseBothEnds(mesh, edgeLength == double.MaxValue ? edgeLength : scale * edgeLength);
                return (mesh.VertexIndices().Select(v => mesh.GetVertex(v)).Select(v => new Vector3d(v.x / scale, v.y / scale, v.z)).ToList(),
                    mesh.TriangleIndices().Select(mesh.GetTriangle).ToList());
            }
            var (vertices, triangles) = Closed(1);
            foreach (double scale in new[] { 1.0 / 1024, 1024.0 }) {
                var (v, t) = Closed(scale);
                Assert.Equal(vertices, v);
                Assert.Equal(triangles, t);
            }
        }

        static DMesh3 SpansFill(Vector2d[] points, out bool ok)
        {
            var mesh = new DMesh3();
            int[] vertices = points.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
            int apex = mesh.AppendVertex(new Vector3d(0, 0, -5));
            for (int i = 0; i + 1 < vertices.Length; ++i)
                mesh.AppendTriangle(vertices[i], vertices[i + 1], apex);
            var span = EdgeSpan.FromVertices(mesh, vertices);
            var filler = new PlanarSpansFiller(mesh, new List<EdgeSpan> { span });
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);
            int before = mesh.TriangleCount;
            ok = filler.Fill();
            var fill = new DMesh3();
            var editor = new MeshEditor(fill);
            foreach (int tid in mesh.TriangleIndices().Where(t => t >= before)) {
                Index3i t = mesh.GetTriangle(tid);
                fill.AppendTriangle(fill.AppendVertex(mesh.GetVertex(t.a)), fill.AppendVertex(mesh.GetVertex(t.b)),
                    fill.AppendVertex(mesh.GetVertex(t.c)));
            }
            return fill;
        }

        [Fact]
        public void Spans_ThatShareTheirEnds_AreOnePolygon()
        {
            var mesh = new DMesh3();
            int[] v = Square.Select(p => mesh.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
            int apex = mesh.AppendVertex(new Vector3d(0, 0, -5));
            for (int i = 0; i < 4; ++i)
                mesh.AppendTriangle(v[i], v[(i + 1) % 4], apex);
            var spans = new List<EdgeSpan> {
                EdgeSpan.FromVertices(mesh, new[] { v[0], v[1], v[2] }), EdgeSpan.FromVertices(mesh, new[] { v[2], v[3], v[0] })
            };
            var filler = new PlanarSpansFiller(mesh, spans);
            filler.SetPlane(Vector3d.Zero, Vector3d.AxisZ);

            Assert.True(filler.Fill());
            var fill = mesh.TriangleIndices().Where(t => t >= 4).ToList();
            Assert.Equal(16, fill.Sum(t => mesh.GetTriArea(t)), 9);
        }

        [Fact]
        public void Spans_FillTheirPolygon_AndReportCrossingOnes()
        {
            DMesh3 fill = SpansFill(Square, out bool ok);
            Assert.True(ok);
            Assert.Equal(16, MeshMeasurements.VolumeArea(fill, fill.TriangleIndices(), fill.GetVertex).y, 9);

            SpansFill(Ring(0, 0, 4, 4, 4, 0, 0, 3), out ok);
            Assert.False(ok);
        }
    }
}
