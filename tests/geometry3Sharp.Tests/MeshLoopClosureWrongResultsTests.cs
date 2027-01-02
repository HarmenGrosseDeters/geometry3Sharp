using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshLoopClosure through the upstream API only, so that CI can also run this on the base library. The cases that
    /// need new members are in MeshLoopClosureFallbackTests.
    /// </summary>
    public class MeshLoopClosureWrongResultsTests
    {
        // the remesh of the boundary neighbourhood replaced every edge of the loop, and Close threw
        [Fact]
        public void CoarseTube_CloseSucceeds()
        {
            const int around = 4, rows = 6;
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * i / around;
                    m.AppendVertex(new Vector3d(Math.Cos(a), y * 0.2 + 1, Math.Sin(a)));
                }
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around;
                    m.AppendTriangle(a, a + around, b);
                    m.AppendTriangle(b, a + around, b + around);
                }
            var loops = new MeshBoundaryLoops(m);
            EdgeLoop bottom = m.GetVertex(loops[0].Vertices[0]).y < 1.5 ? loops[0] : loops[1];
            var close = new MeshLoopClosure(m, bottom) { FlatClosePlane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1) };

            Assert.True(close.Close());
            ResultChecks.AssertValid(m, "closed");
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
        }

        // the remesh moved another boundary and the straight closure is not possible (something lies beyond the plane):
        // Close reported success. Now the remesh leaves the mesh alone; it is refused where the triangle is in the way
        [Theory]
        [InlineData(10, -5, true)]
        [InlineData(0.5, -0.5, false)]
        public void PartBeyondThePlaneOrInTheWay_ClosesOrRefuses(double tx, double ty, bool closes)
        {
            const int around = 16, rows = 6;
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i) {
                    double a = 2 * Math.PI * i / around;
                    m.AppendVertex(new Vector3d(Math.Cos(a), y * 0.3 + 1, Math.Sin(a)));
                }
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around;
                    m.AppendTriangle(a, a + around, b);
                    m.AppendTriangle(b, a + around, b + around);
                }
            var loops = new MeshBoundaryLoops(m);
            EdgeLoop bottom = m.GetVertex(loops[0].Vertices[0]).y < 1.5 ? loops[0] : loops[1];
            var close = new MeshLoopClosure(m, bottom) { FlatClosePlane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1) };
            m.AppendTriangle(m.AppendVertex(new Vector3d(tx, ty, 0)), m.AppendVertex(new Vector3d(tx + 1, ty, 0)), m.AppendVertex(new Vector3d(tx + 1, ty, 1)));
            var before = new DMesh3(m);

            Assert.Equal(closes, close.Close());
            Assert.Equal(closes, before.TriangleCount != m.TriangleCount);
            Assert.Equal(closes ? 2 : 3, new MeshBoundaryLoops(m).Count);
            foreach (int vid in before.VertexIndices())
                Assert.Equal(before.GetVertex(vid), m.GetVertex(vid));
        }

        // a triangle of the mesh leans over the opening by a hundredth of its width: the wall crosses it near their common vertex. The check pulled the triangles a little
        // away from their common vertices and missed it (#3930)
        [Theory]
        [InlineData(100, 0.02)]
        [InlineData(100, 0.001)]
        [InlineData(100, 0.05)]
        public void OverhangNearAVertexOfTheLoop_IsNoSuccessWithACrossing(double height, double overhang)
        {
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Large, Similarity.Pow2Small }) {
                var m = new DMesh3();
                foreach (var p in new[] { new Vector3d(0, 0, 10), new Vector3d(10, 0, 10), new Vector3d(10, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, 5, 10), new Vector3d(10, 5, 10),
                                          new Vector3d(10, 5, 0), new Vector3d(-2, 5, -2), new Vector3d(2, -overhang, -1), new Vector3d(2, -overhang, 1) })
                    m.AppendVertex(s.Apply(p + height * Vector3d.AxisY));
                int[] t = { 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 3, 0, 4, 3, 4, 7, 3, 7, 8, 3, 8, 9, 2, 3, 9, 2, 9, 6 };
                for (int i = 0; i < t.Length; i += 3)
                    m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                var before = new DMesh3(m);
                var close = new MeshLoopClosure(m, EdgeLoop.FromVertices(m, new[] { 0, 1, 2, 3 })) { FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1), TargetEdgeLen = s.Scale };
                if (close.Close())
                    Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                else
                    Assert.Equal("", Invariance.Difference(before, m));
            }
        }

        // an open box of a few thousand units in the last place: the pull vanished in the rounding, and its neighbours counted as crossing
        [Theory]
        [InlineData(5e-6)]
        [InlineData(1e-5)]
        [InlineData(1)]
        public void SmallBoxFarFromTheOrigin_IsClosed(double size)
        {
            Vector3d at = new Vector3d(9e6, 0, -9e6);
            var m = new DMesh3();
            for (int i = 0; i < 8; ++i)
                m.AppendVertex(at + size * new Vector3d(i % 4 == 1 || i % 4 == 2 ? 1 : 0, 1 + i / 4, i % 4 / 2));
            int[] t = { 4, 6, 5, 4, 7, 6, 0, 4, 1, 1, 4, 5, 1, 5, 2, 2, 5, 6, 2, 6, 3, 3, 6, 7, 3, 7, 0, 0, 7, 4 };
            for (int i = 0; i < t.Length; i += 3)
                m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            var loops = new MeshBoundaryLoops(m);
            Assert.Equal(1, loops.Count);
            Assert.True(new MeshLoopClosure(m, loops[0]) { FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1) }.Close());
            Assert.True(m.IsClosed());
            Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
            Assert.Equal(0, m.Vertices().Min(v => v.y), 9);
        }

        // the remesh drew the wall in between the opening and the plane: up to a fifth of the volume was missing
        [Theory]
        [InlineData(0, 0)]
        [InlineData(0, 2)]
        [InlineData(1, 0)]
        [InlineData(1, 2)]
        // another part of the mesh reaches beyond the plane
        [InlineData(0, 0, true)]
        [InlineData(1, 5.6, true)]
        public void AnOpeningFarFromThePlane_KeepsItsWidthUpToThePlane(int shape, double edgeLength, bool box = false)
        {
            // an L and a regular hexagon, 6 high, open at y = 0
            var outline = shape == 0 ? new[] { new Vector2d(0, 0), new Vector2d(12, 0), new Vector2d(12, 5), new Vector2d(4, 5), new Vector2d(4, 12), new Vector2d(0, 12) }
                : Enumerable.Range(0, 6).Select(i => 5 * new Vector2d(Math.Cos(i * Math.PI / 3), Math.Sin(i * Math.PI / 3))).ToArray();
            double area = new Polygon2d(outline).SignedArea;
            int n = outline.Length;
            foreach (double distance in new[] { 3, 8, 15, 19.6, 25 }) {
                var m = new DMesh3();
                foreach (double y in new double[] { 0, 6 })
                    foreach (Vector2d p in outline)
                        m.AppendVertex(new Vector3d(p.x, y, -p.y));
                for (int i = 0; i < n; ++i) {
                    int j = (i + 1) % n;
                    m.AppendTriangle(i, j, n + j);
                    m.AppendTriangle(i, n + j, n + i);
                }
                foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4), new Index3i(0, 4, 5) })
                    m.AppendTriangle(n + t.a, n + t.b, n + t.c);
                double beside = 0;
                if (box) {
                    MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(40, 0, 0), new Vector3d(2.5, distance + 5, 2.5)) }.Generate().MakeDMesh());
                    beside = 5 * 5 * 2 * (distance + 5);
                }
                Assert.True(new MeshLoopClosure(m, new MeshBoundaryLoops(m)[0]) { FlatClosePlane = new Frame3f(new Vector3f(0, -distance, 0), Vector3f.AxisY, 1), TargetEdgeLen = edgeLength }.Close());
                Assert.True(m.IsClosed());
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.InRange((Math.Abs(Invariance.Volume(m)) - beside) / (area * (6 + distance)), 0.99, 1.01);
            }
        }

        // a spike pierces FlatClosePlane right inside the cap footprint without touching the walls: the straight closure
        // previously checked only wall triangles against the mesh and returned true with a self-intersecting cap (#4691)
        [Fact]
        public void StraightClosureCapPiercedByMeshSpike_IsRefusedAndMeshUnchanged()
        {
            DMesh3 BuildTubeWithSpike(double planeY, double spikeX, Similarity s, out EdgeLoop openLoop)
            {
                var m = new DMesh3();
                // Open square tube [0, 2] x [2, 4] x [0, 2], closed on top (y = 4), open on bottom (y = 2).
                Vector3d[] pts = {
                    new Vector3d(0, 2, 0), new Vector3d(2, 2, 0), new Vector3d(2, 2, 2), new Vector3d(0, 2, 2),
                    new Vector3d(0, 4, 0), new Vector3d(2, 4, 0), new Vector3d(2, 4, 2), new Vector3d(0, 4, 2)
                };
                foreach (Vector3d p in pts) m.AppendVertex(s.Apply(p));
                int[] tris = {
                    0, 4, 1, 1, 4, 5,
                    1, 5, 2, 2, 5, 6,
                    2, 6, 3, 3, 6, 7,
                    3, 7, 0, 0, 7, 4,
                    4, 6, 5, 4, 7, 6
                };
                for (int i = 0; i < tris.Length; i += 3) m.AppendTriangle(tris[i], tris[i + 1], tris[i + 2]);
                openLoop = EdgeLoop.FromVertices(m, new[] { 0, 1, 2, 3 });
                // Detached triangular fin piercing y = planeY at (spikeX, planeY, 1.0), clear of the walls.
                int s0 = m.AppendVertex(s.Apply(new Vector3d(spikeX - 0.2, planeY - 1.0, 1.0)));
                int s1 = m.AppendVertex(s.Apply(new Vector3d(spikeX + 0.2, planeY - 1.0, 1.0)));
                int s2 = m.AppendVertex(s.Apply(new Vector3d(spikeX, planeY + 1.0, 1.0)));
                m.AppendTriangle(s0, s1, s2);
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                return m;
            }

            // 1. Normal-height closure + power-of-two scale invariance + reuse after refusal.
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 m = BuildTubeWithSpike(0.0, 1.0, s, out EdgeLoop loop);
                DMesh3 before = new DMesh3(m);
                var close = new MeshLoopClosure(m, loop) {
                    FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1)
                };
                Assert.False(close.Close());
                Assert.Equal("", Invariance.Difference(before, m));

                // Moving the plane above the spike on the same MeshLoopClosure instance closes cleanly.
                close.FlatClosePlane = new Frame3f(new Vector3f(0, (float)(1.5 * s.Scale), 0), Vector3f.AxisY, 1);
                Assert.True(close.Close());
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.Equal(1, new MeshBoundaryLoops(m).Count); // only the detached fin remains open
            }

            // 2. Long-wall straight shortcut (TargetEdgeLen = 0, distance > LongWall * avglen): cap crossing still refused.
            {
                DMesh3 m = BuildTubeWithSpike(-1500.0, 1.0, Similarity.Identity, out EdgeLoop loop);
                DMesh3 before = new DMesh3(m);
                var close = new MeshLoopClosure(m, loop) {
                    FlatClosePlane = new Frame3f(new Vector3f(0, -1500f, 0), Vector3f.AxisY, 1)
                };
                Assert.False(close.Close());
                Assert.Equal("", Invariance.Difference(before, m));
            }

            // 3. Same spike placed beside the cap footprint (beyond the plane, not crossing): closes cleanly.
            {
                DMesh3 m = BuildTubeWithSpike(0.0, 10.0, Similarity.Identity, out EdgeLoop loop);
                var close = new MeshLoopClosure(m, loop) {
                    FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1)
                };
                Assert.True(close.Close());
                Assert.Empty(MeshRepairMetrics.SelfIntersectionPairs(m));
                Assert.Equal(1, new MeshBoundaryLoops(m).Count);
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+MeshLoopClosureWrongResultsTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class MeshLoopClosureWrongResultsTests
            {
                // nothing to close: refused at once (the first took a minute, the second threw)
                [Fact]
                public void ATriangleThatIsAPoint_OrAnEmptyLoop_IsRefused()
                {
                    var plane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1);
                    var m = new DMesh3();
                    for (int i = 0; i < 3; ++i)
                        m.AppendVertex(new Vector3d(1, 2, 3));
                    m.AppendTriangle(0, 1, 2);
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    Assert.False(new MeshLoopClosure(m, new MeshBoundaryLoops(m)[0]) { FlatClosePlane = plane }.Close());
                    Assert.True(watch.Elapsed.TotalSeconds < 10, watch.Elapsed.ToString());         // (it is a matter of microseconds)
                    Assert.Equal(1, m.TriangleCount);

                    DMesh3 box = new TrivialBox3Generator().Generate().MakeDMesh(), before = new DMesh3(box);
                    Assert.False(new MeshLoopClosure(box, new EdgeLoop(box, new int[0], new int[0], false)) { FlatClosePlane = plane }.Close());
                    Assert.Equal("", Invariance.Difference(before, box));
                }
            }
        }
    }
}
