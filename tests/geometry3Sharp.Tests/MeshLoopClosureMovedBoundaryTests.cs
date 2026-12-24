using System;
using System.Diagnostics;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The remesh around the loop can move another boundary of the mesh, eg the other end of a short tube. No result of
    /// the wall remesh is accepted then, so the straight closure is tried before it (#3455).
    /// </summary>
    public class MeshLoopClosureMovedBoundaryTests
    {
        const int Around = 16, Rows = 4;

        static DMesh3 Tube(double rx, double rz, Similarity s)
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

        // the remesh of this wall took 15 s before its result was thrown away
        [Theory]
        [InlineData(1e-7, 1000)]
        [InlineData(100, 100)]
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

        // the other end is moved and the straight closure gives nothing: the remesh still runs, and Close_Flat keeps
        // its result
        [Fact]
        public void ShortTube_NoStraightClosure_RemeshStillRuns()
        {
            DMesh3 m = Tube(0, 0, Similarity.Identity), before = new DMesh3(m);
            Assert.False(Closure(new DMesh3(m), 5, 1, Similarity.Identity).CloseStraight());

            Assert.False(Closure(m, 5, 1, Similarity.Identity).Close());
            Assert.Equal("", Invariance.Difference(before, m));

            Closure(m, 5, 1, Similarity.Identity).Close_Flat();
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
            Assert.Equal(43, m.TriangleCount);      // the remeshed wall as without the attempt, not a new start
            Assert.Equal(-5, m.VertexIndices().Min(v => m.GetVertex(v).y), 6);
        }
    }
}
