using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    // issue 3947: segment intersections, rays along curves, graph edits and edge loops
    public class SegmentGraphLoopTests
    {
        static IntrSegment2Segment2 Intr(Vector2d a, Vector2d b, Vector2d c, Vector2d d, double threshold = 0)
        {
            var intr = new IntrSegment2Segment2(new Segment2d(a, b), new Segment2d(c, d)) { IntervalThreshold = threshold };
            intr.Find();
            return intr;
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(-1.0)]
        public void Threshold_AlsoForSegmentsOnOneLine(double side)
        {
            foreach (bool turned in new[] { false, true }) {
                Vector2d a = Vector2d.Zero, b = new Vector2d(side, 0);
                Vector2d c = new Vector2d(side * 1.01, 0), d = new Vector2d(side * 2, 0);
                if (turned) (c, d) = (d, c);
                var hit = Intr(a, b, c, d, 0.1);
                Assert.Equal(IntersectionType.Point, hit.Type);
                Assert.Equal(1, hit.Quantity);
                Assert.InRange(hit.Point0.x, side * 1.005 - 1e-12, side * 1.005 + 1e-12);
                Assert.InRange(hit.Point0.Distance(hit.Segment1.PointAt(hit.Parameter0)), 0, 1e-12);
                Assert.Equal(IntersectionType.Point, Intr(a, b, c, d, 0.006).Type);
                Assert.Equal(IntersectionType.Empty, Intr(a, b, c, d, 0.004).Type);
                // and the gap at the other end of the first segment
                var before = Intr(b, a, c, d, 0.1);
                Assert.Equal(IntersectionType.Point, before.Type);
                Assert.InRange(before.Point0.x, side * 1.005 - 1e-12, side * 1.005 + 1e-12);
                Assert.Equal(IntersectionType.Empty, Intr(a, b, c, d, double.Epsilon).Type);
                Assert.Equal(IntersectionType.Empty, Intr(a, b, c, d).Type);
            }
        }

        [Fact]
        public void CrossingWithAVeryShortSegment_FarFromTheOrigin()
        {
            var at = new Vector2d(5e5, 5e5);
            int hits = 0;
            foreach (double angle in new[] { 1e-4, 1e-6, 1e-7 })
                for (int k = 0; k < 1000; ++k) {
                    double phi = 0.1 + 0.00612 * k;
                    var u = new Vector2d(Math.Cos(phi), Math.Sin(phi));
                    var v = new Vector2d(Math.Cos(phi + angle), Math.Sin(phi + angle));
                    Vector2d c = at - 2e-5 * v, d = at + 8e-5 * v;
                    var hit = Intr(at - 10 * u, at + 3 * u, c, d);
                    if (hit.Type != IntersectionType.Point)
                        continue;       // (rounded ends can miss)
                    ++hits;
                    // the crossing lies on the short segment
                    Assert.InRange(hit.Point0.Distance(at), 0, 1e-4);
                    Assert.InRange(hit.Point0.Distance(hit.Segment1.PointAt(hit.Parameter0)), 0, 1e-8);
                }
            Assert.InRange(hits, 500, 3000);
        }

        // one edge of the triangle is far more than 1e155 times as long as the segment
        [Theory]
        [InlineData(1e200)]
        [InlineData(1e305)]
        public void CrossingOfAVeryLongTriangleEdge(double length)
        {
            var intr = new IntrSegment2Triangle2(new Segment2d(new Vector2d(0, -0.001), new Vector2d(0, 0.001)),
                new Triangle2d(new Vector2d(-1, 0), new Vector2d(length, 0), new Vector2d(-1, 1)));
            Assert.True(intr.Find());
            Assert.InRange(intr.Point0.x, -1e-12, 1e-12);
            Assert.InRange(intr.Point0.y, -1e-12, 1e-12);
        }

        [Fact]
        public void SecondUse_DoesNotKeepTheFirstAnswer()
        {
            var intr = Intr(new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(1, 0), new Vector2d(3, 0));
            Assert.Equal(2, intr.Quantity);
            intr.Segment2 = new Segment2d(new Vector2d(double.NaN, 0), new Vector2d(1, 1));
            Assert.False(intr.Find());
            Assert.Equal(0, intr.Quantity);
            Assert.Equal(IntersectionType.Empty, intr.Type);
        }

        [Fact]
        public void SecondUse_OfOtherIntersectionClasses_DoesNotKeepTheCount()
        {
            var nan = new Vector2d(double.NaN, 0);
            var intr = new IntrLine2Segment2(new Line2d(Vector2d.Zero, Vector2d.AxisX), new Segment2d(new Vector2d(1, -1), new Vector2d(1, 1)));
            Assert.True(intr.Find());
            intr.Line = new Line2d(nan, Vector2d.AxisX);
            Assert.False(intr.Find());
            Assert.Equal(0, intr.Quantity);

            var tri = new IntrSegment2Triangle2(new Segment2d(new Vector2d(-1, 0.2), new Vector2d(2, 0.2)),
                new Triangle2d(Vector2d.Zero, Vector2d.AxisX, Vector2d.AxisY));
            Assert.True(tri.Find());
            tri.Segment = new Segment2d(nan, Vector2d.AxisX);
            Assert.False(tri.Find());
            Assert.Equal(0, tri.Quantity);
        }

        [Fact]
        public void RayAlongACurve_HitsTheNearEnd()
        {
            var curve = new IWrappedCurve3d { VertexList = new[] { new Vector3d(20, 0, 0), new Vector3d(10, 0, 0) } };
            foreach (bool turned in new[] { false, true }) {
                if (turned) curve.VertexList = new[] { new Vector3d(10, 0, 0), new Vector3d(20, 0, 0) };
                foreach (var (origin, expect) in new[] { (0.0, 10.0), (15.0, 0.0), (20.0, 0.0) }) {
                    Assert.True(CurveUtils.FindClosestRayIntersection(curve, 0.5, new Ray3d(new Vector3d(origin, 0.1, 0), Vector3d.AxisX), out double t));
                    Assert.InRange(t, expect - 1e-9, expect + 1e-9);
                }
            }
        }

        [Fact]
        public void SmallCurveCases()
        {
            var circle = new Circle2d(new Vector2d(3, 4), 0);
            Assert.Equal(new Vector2d(3, 4), circle.SampleArcLength(0));
            Assert.Equal(0, new IWrappedCurve3d { VertexList = new List<Vector3d>() }.SegmentCount);
            Assert.Equal(0, new IWrappedCurve3d().SegmentCount);
            var v = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(2, 0, 0), new Vector3d(3, 1, 0) };
            CurveUtils.InPlaceSmooth(v, 1, 2, 0.5, 1, false);
            Assert.NotEqual(1, v[1].y);
            Assert.Equal(new Vector3d(2, 0, 0), v[2]);
        }

        [Theory]
        [InlineData(1, 0, 0)]
        [InlineData(0, 1, 0)]
        [InlineData(0, 0, 1)]
        public void CycleIndices_WithARepeatedIndex(int a, int b, int c)
        {
            var t = new Index3i(a, b, c);
            IndexUtil.cycle_indices_minfirst(ref t);
            Assert.Equal(new Index3i(0, 0, 1), t);
            var u = new Index3i(b + 5, c + 5, a + 5);
            IndexUtil.cycle_indices_minfirst(ref u);
            Assert.Equal(new Index3i(5, 5, 6), u);
        }

        [Fact]
        public void Graph_RemovedVertex_AndAppendingItself()
        {
            var g = new DGraph2();
            int a = g.AppendVertex(new Vector2d(0, 0)), b = g.AppendVertex(new Vector2d(1, 0)), c = g.AppendVertex(new Vector2d(2, 0));
            g.AppendEdge(b, c);
            g.RemoveVertex(a, false);
            Assert.Equal(DGraph.InvalidID, g.FindEdge(a, b));
            Assert.Equal(DGraph.InvalidID, g.FindEdge(b, 1000));
            Assert.Equal(MeshResult.Failed_NotAnEdge, g.SplitEdge(a, b, out _));
            g.AppendGraph(g);
            Assert.Equal(4, g.VertexCount);
            Assert.Equal(2, g.EdgeCount);
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));

            var h = new DGraph3();
            a = h.AppendVertex(Vector3d.Zero); b = h.AppendVertex(Vector3d.AxisX); c = h.AppendVertex(Vector3d.AxisY);
            h.AppendEdge(b, c);
            h.RemoveVertex(a, false);
            h.AppendGraph(h);
            Assert.Equal(4, h.VertexCount);
            Assert.Equal(2, h.EdgeCount);
            Assert.True(h.CheckValidity(DGraph.FailMode.ReturnOnly));
        }

        static DMesh3 Disc() { return new TrivialDiscGenerator() { Slices = 12, Radius = 1 }.Generate().MakeDMesh(); }

        [Fact]
        public void EdgeLoop_IsItself_AtAnyTolerance()
        {
            EdgeLoop loop = new MeshBoundaryLoops(Disc())[0];
            foreach (double tolerance in new[] { 0.0, MathUtil.ZeroTolerance, 0.7, 10.0 }) {
                Assert.True(loop.IsSameLoop(loop, false, tolerance), "tolerance " + tolerance);
                // the same loop from another start
                var v = loop.Vertices.Skip(3).Concat(loop.Vertices.Take(3)).ToArray();
                Assert.True(loop.IsSameLoop(new EdgeLoop(loop.Mesh, v, loop.Edges, true), false, tolerance));
                Array.Reverse(v);
                Assert.True(loop.IsSameLoop(new EdgeLoop(loop.Mesh, v, loop.Edges, true), true, tolerance));
            }
            var moved = new DMesh3(loop.Mesh);
            moved.SetVertex(loop.Vertices[2], moved.GetVertex(loop.Vertices[2]) + new Vector3d(0, 0.01, 0));
            var other = new EdgeLoop(moved, loop.Vertices, loop.Edges, true);
            Assert.False(loop.IsSameLoop(other, false, 0));
            Assert.True(loop.IsSameLoop(other, false, 0.02));
        }

        [Fact]
        public void EdgeLoop_MissingEdges_AndSpans()
        {
            DMesh3 mesh = Disc();
            EdgeLoop loop = new MeshBoundaryLoops(mesh)[0];
            int n = loop.VertexCount;
            var span = new int[n];
            Assert.Equal(loop.Vertices.Skip(2).Concat(loop.Vertices.Take(2)), loop.GetVertexSpan(2, n, span));
            Assert.Null(loop.GetVertexSpan(0, -1, span));
            Assert.Null(loop.GetVertexSpan(0, n + 1, span));
            Assert.Null(loop.GetVertexSpan(-1, 1, span));

            // two opposite vertices of the rim have no edge between them
            var broken = new EdgeLoop(mesh, new[] { loop.Vertices[0], loop.Vertices[n / 2], loop.Vertices[1] }, new[] { -1, loop.Edges[0], loop.Edges[0] }, true);
            Assert.False(broken.IsBoundaryLoop());
            Assert.False(broken.IsBoundaryLoop(mesh));
            Assert.False(broken.IsInternalLoop());
            Assert.False(broken.CheckValidity(FailMode.ReturnOnly));
            var gone = new EdgeLoop(mesh, new[] { 1000, 1001, 1002 }, new[] { -1, -1, -1 }, true);
            Assert.False(gone.CheckValidity(FailMode.ReturnOnly));
            Assert.True(loop.CheckValidity(FailMode.ReturnOnly));
            var open = new EdgeSpan(mesh) { Vertices = new[] { loop.Vertices[0], loop.Vertices[n / 2] }, Edges = new[] { -1 } };
            Assert.False(open.CheckValidity(FailMode.ReturnOnly));
        }
    }
}
