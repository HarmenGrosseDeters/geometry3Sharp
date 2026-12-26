using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Bug hunt wave R4b (#3930): the threshold of Segment2d.Intersects on one line, the edge from a vertex to itself, and
    // an edge span of one vertex that is gone
    public class SegmentThresholdAndEdgeSearchTests
    {
        // each segment is extended by the threshold, so a gap of up to twice the threshold counts, on one line and at an angle
        [Theory]
        [InlineData(0.0005, 0.001, true)]
        [InlineData(0.0019, 0.001, true)]
        [InlineData(0.0021, 0.001, false)]
        [InlineData(0.0005, 0, false)]
        [InlineData(0, 0, true)]
        [InlineData(-0.5, 0, true)]
        public void CollinearSegments_WithAGap(double gap, double threshold, bool hit)
        {
            foreach (Similarity s in Similarity.All2D()) {
                if (s == Similarity.RotatedZUtmMillimetre || (gap == 0 && s.IsExact == false))
                    continue;       // (rounding decides)
                Vector2d x = s.Apply2d(new Vector2d(1, 0)) - s.Apply2d(Vector2d.Zero);
                x.Normalize();
                Segment2d segment(double from, double to, int side)
                    { return new Segment2d(s.Apply2d(new Vector2d((from + to) / 2, 0)), side * x, (to - from) / 2 * s.Scale); }
                for (int k = 0; k < 4; ++k) {
                    int side = (k % 2 == 0) ? 1 : -1;
                    Segment2d a = segment(0, 1, side), b = segment(1 + gap, 3, (k < 2) ? 1 : -1);
                    Assert.True(hit == a.Intersects(ref b, 1e-6, threshold * s.Scale), s + ", case " + k);
                    Assert.True(hit == b.Intersects(ref a, 1e-6, threshold * s.Scale), s + ", case " + k);
                    if (threshold > 0)
                        Assert.True(hit == new IntrSegment2Segment2(a, b) { IntervalThreshold = threshold * s.Scale, DotThreshold = 1e-6 }.Find(), s + ", other class");
                }
            }
        }

        [Fact]
        public void FindEdge_FromAVertexToItself_IsInvalid()
        {
            var mesh = new Sphere3Generator_NormalizedCube() { EdgeVertices = 5 }.Generate().MakeDMesh();
            var nt = new NTMesh3();
            foreach (int v in mesh.VertexIndices())
                nt.AppendVertex(mesh.GetVertex(v));
            foreach (Index3i t in mesh.Triangles())
                nt.AppendTriangle(t);
            // a vertex with more edges than the search looks through from one side only
            var fan = new DMesh3();
            for (int i = 0; i < 42; ++i)
                fan.AppendVertex(new Vector3d(Math.Cos(i), Math.Sin(i), i == 20 ? 5 : 0));
            for (int i = 0; i < 41; ++i)
                if (i != 20 && i != 19)
                    Assert.True(fan.AppendTriangle(20, i, i + 1) >= 0);
            foreach (DMesh3 m in new[] { mesh, fan }) {
                foreach (int v in m.VertexIndices())
                    Assert.Equal(DMesh3.InvalidID, m.FindEdge(v, v));
                foreach (int e in m.EdgeIndices()) {
                    Index2i ev = m.GetEdgeV(e);
                    Assert.Equal(e, m.FindEdge(ev.a, ev.b));
                    Assert.Equal(e, m.FindEdge(ev.b, ev.a));
                }
            }
            foreach (int v in nt.VertexIndices())
                Assert.Equal(NTMesh3.InvalidID, nt.FindEdge(v, v));
            foreach (int e in nt.EdgeIndices())
                Assert.Equal(e, nt.FindEdge(nt.GetEdgeV(e).b, nt.GetEdgeV(e).a));
        }

        static DMesh3 Quad()
        {
            var m = new DMesh3();
            foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) })
                m.AppendVertex(new Vector3d(p.x, p.y, 0));
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            return m;
        }

        [Fact]
        public void EdgeSpan_WithARepeatedVertex_IsRefused()
        {
            DMesh3 mesh = Quad();
            Assert.ThrowsAny<Exception>(() => EdgeSpan.FromVertices(mesh, new[] { 0, 2, 2, 3 }));
            Assert.ThrowsAny<Exception>(() => EdgeSpan.FromVertices(mesh, new[] { 1, 0, 0, 3 }));
            Assert.False(new EdgeSpan(mesh, new[] { 0, 2, 2, 3 }, new[] { 2, 1, 3 }, true).CheckValidity(FailMode.ReturnOnly));
            Assert.True(EdgeSpan.FromVertices(mesh, new[] { 1, 0, 3 }).CheckValidity(FailMode.ReturnOnly));
        }

        [Fact]
        public void EdgeSpan_OfOneVertex_IsInvalidWhenTheVertexIsGone()
        {
            DMesh3 mesh = Quad();
            EdgeSpan span = EdgeSpan.FromVertices(mesh, new[] { 1 }), stays = EdgeSpan.FromVertices(mesh, new[] { 2 });
            Assert.True(span.CheckValidity(FailMode.ReturnOnly));
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(0));
            Assert.False(span.CheckValidity(FailMode.ReturnOnly));
            Assert.ThrowsAny<Exception>(() => span.CheckValidity(FailMode.Throw));
            Assert.True(stays.CheckValidity(FailMode.ReturnOnly));
        }
    }
}
