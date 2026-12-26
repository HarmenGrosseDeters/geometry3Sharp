using System;
using System.Diagnostics;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The remesh of the new wall leaves the other boundaries of the mesh alone, eg the other end of a short tube (the
    /// cleanup around the loop moved them, #3455). Where it can give nothing, the straight closure is tried before it.
    /// </summary>
    public class MeshLoopClosureMovedBoundaryTests
    {
        static DMesh3 Tube(double rx, double rz, Similarity s, int Around = 16, int Rows = 4)
        {
            var m = new DMesh3();
            for (int y = 0; y <= Rows; ++y)
                for (int i = 0; i < Around; ++i) {
                    double a = 2 * Math.PI * i / Around;
                    m.AppendVertex(s.Apply(new Vector3d(rx * Math.Cos(a), y, rz * Math.Sin(a))));
                }
            for (int y = 0; y < Rows; ++y)
                for (int i = 0; i < Around; ++i) {
                    int p = y * Around + i, q = y * Around + (i + 1) % Around;
                    m.AppendTriangle(p, q, q + Around);
                    m.AppendTriangle(p, q + Around, p + Around);
                }
            return m;
        }

        static MeshLoopClosure Closure(DMesh3 m, double depth, double targetEdgeLen, Similarity s)
        {
            var loop = new MeshBoundaryLoops(m).Loops.First(l => l.Vertices.Contains(0));
            return new MeshLoopClosure(m, loop) {
                FlatClosePlane = new Frame3f((Vector3f)s.Apply(new Vector3d(0, -depth, 0))),
                TargetEdgeLen = s.ApplyLength(targetEdgeLen)
            };
        }

        // (these assert on wall time, so they run alone)
        [Collection(WallClockCollection.Name)]
        public class WallClock
        {
            // the remesh of this wall took 15 s before its result was thrown away
            [Theory]
            [InlineData(1e-7, 1000)]
            [InlineData(100, 1000)]
            public void ShortTube_StraightClosureWithoutTheRemesh(double rz, double depth)
            {
                DMesh3 reference = null;
                foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                    DMesh3 m = Tube(100, rz, s), straight = new DMesh3(m);
                    MeshLoopClosure close = Closure(m, depth, 1, s);
                    var clock = Stopwatch.StartNew();
                    Assert.True(close.Close(), s.Name);
                    // milliseconds; with the remesh it was seconds
                    Assert.True(clock.Elapsed.TotalSeconds < 1.5, $"{s.Name}: {clock.Elapsed.TotalSeconds} s");
                    Assert.Equal(MeshLoopClosure.UnusedLength.RemeshRejected, close.TargetEdgeLenUnused);
                    ResultChecks.AssertValid(m, s.Name);
                    Assert.Equal(1, new MeshBoundaryLoops(m).Count);

                    Assert.True(Closure(straight, depth, 1, s).CloseStraight(), s.Name);
                    Assert.Equal("", Invariance.Difference(straight, m));

                    var back = new DMesh3(m);
                    foreach (int vid in m.VertexIndices())
                        back.SetVertex(vid, s.Inverse(m.GetVertex(vid)));
                    if (reference == null)
                        reference = back;
                    else
                        Assert.Equal("", Invariance.Difference(reference, back));
                }
            }

            // the remesh took 6 s, and its two sides crossed
            [Fact]
            public void VeryNarrowOpening_BuiltInRowsWithoutTheRemesh()
            {
                DMesh3 m = Tube(100, 1e-3, Similarity.Identity);
                MeshLoopClosure close = Closure(m, 100, 1, Similarity.Identity);
                var clock = Stopwatch.StartNew();
                Assert.True(close.Close());
                Assert.True(clock.Elapsed.TotalSeconds < 2.5, $"{clock.Elapsed.TotalSeconds} s");
                Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
                ResultChecks.AssertValid(m);
                Assert.Equal(1, new MeshBoundaryLoops(m).Count);
            }
        }

        // the smoothing after the passes moved the other end, so the length was not used
        [Fact]
        public void TallerTube_GetsTheEdgeLength_AndKeepsTheOtherEnd()
        {
            DMesh3 m = Tube(100, 100, Similarity.Identity, 8, 6), before = new DMesh3(m);
            MeshLoopClosure close = Closure(m, 5, 4, Similarity.Identity);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            Assert.InRange(m.EdgeIndices().Where(e => m.GetEdgePoint(e, 0).y < 0).Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))), 4, 16);
            int[] end = Assert.Single(new MeshBoundaryLoops(m).Loops).Vertices;
            Assert.Equal(Enumerable.Range(48, 8), end.OrderBy(v => v));
            Assert.All(end, v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
        }

        // the sides of a narrow opening cross where the remesh moves edges of this length: straight rows of that length
        [Fact]
        public void NarrowOpening_BuiltInRows()
        {
            DMesh3 m = Tube(100, 0.2, Similarity.Identity), straight = new DMesh3(m), before = new DMesh3(m);
            MeshLoopClosure close = Closure(m, 10, 1, Similarity.Identity);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            Assert.True(Closure(straight, 10, 1, Similarity.Identity).CloseStraight());
            Assert.Equal(MeshMeasurements.VolumeArea(straight, straight.TriangleIndices(), straight.GetVertex).y, MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y, 6);
            Assert.All(before.VertexIndices(), v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
            Assert.InRange(m.EdgeIndices().Where(e => m.GetEdgePoint(e, 0).y < -1e-6 || m.GetEdgePoint(e, 1).y < -1e-6)
                .Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))), 1, 3);
        }

        // a wall vertex that only lies where the corner of another part is may move: the remesh is accepted as before
        [Theory]
        [InlineData(6, 1)]
        [InlineData(-9, 1)]
        [InlineData(-9, 0)]
        public void OtherPartTouchesTheWall_RemeshKept(double y, double targetEdgeLen)
        {
            const int around = 24, rows = 12;
            DMesh3 m = Tube(4, 4, Similarity.Identity, around, rows);
            int a = m.AppendVertex(m.GetVertex(6 * around));
            int b = m.AppendVertex(new Vector3d(7, y, 1)), c = m.AppendVertex(new Vector3d(7, y, -1));
            m.AppendTriangle(a, b, c);
            MeshLoopClosure close = Closure(m, 3, targetEdgeLen, Similarity.Identity);
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        // the other end is moved and the straight closure gives nothing: Close gives up at once, and Close_Flat
        // still remeshes and keeps that result
        [Fact]
        public void ShortTube_NoStraightClosure_CloseFlatStillRemeshes()
        {
            DMesh3 m = Tube(0, 0, Similarity.Identity), before = new DMesh3(m);
            Assert.False(Closure(new DMesh3(m), 5, 1, Similarity.Identity).CloseStraight());

            Assert.False(Closure(m, 5, 1, Similarity.Identity).Close());
            Assert.Equal("", Invariance.Difference(before, m));

            Closure(m, 5, 1, Similarity.Identity).Close_Flat();
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.InRange(m.TriangleCount, 100, 300);      // the remeshed wall, as without the attempt
            Assert.Equal(-5, m.VertexIndices().Min(v => m.GetVertex(v).y), 6);
        }
    }
}
