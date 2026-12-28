using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshLoopClosure on coarse boundaries, where the remesh of the boundary neighbourhood replaces every edge of the
    /// loop. This threw; it now extrudes the given loop straight to the plane and caps it, if that gives a clean mesh.
    /// </summary>
    public class MeshLoopClosureFallbackTests
    {
        // a prism of 'rows' steps from y = 1, with the given cross section
        static DMesh3 Tube(IList<Vector2d> section, int rows, Similarity s, double step = 0.3)
        {
            int around = section.Count;
            var m = new DMesh3();
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < around; ++i)
                    m.AppendVertex(s.Apply(new Vector3d(section[i].x, y * step + 1, section[i].y)));
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < around; ++i) {
                    int a = y * around + i, b = y * around + (i + 1) % around, c = a + around, d = b + around;
                    m.AppendTriangle(a, c, b);
                    m.AppendTriangle(b, c, d);
                }
            return m;
        }

        // (the same bits on every platform: the last bit decides how a remesh runs)
        static Vector2d[] Circle(int around) =>
            Enumerable.Range(0, around).Select(i => new Vector2d(PortableMath.Cos(2 * Math.PI * i / around), PortableMath.Sin(2 * Math.PI * i / around))).ToArray();

        static MeshLoopClosure Closure(DMesh3 m, bool top, double planeY, Similarity s)
        {
            var loops = new MeshBoundaryLoops(m).Loops.OrderBy(l => s.Inverse(m.GetVertex(l.Vertices[0])).y).ToList();
            var plane = new Frame3f((Vector3f)s.Apply(new Vector3d(0, planeY, 0)), (Vector3f)s.ApplyDirection(Vector3d.AxisY), 1);
            return new MeshLoopClosure(m, loops[top ? 1 : 0]) { FlatClosePlane = plane };
        }

        static void AssertClosedOneEnd(DMesh3 before, DMesh3 m, bool top, double planeY, Similarity s)
        {
            ResultChecks.AssertValid(m, s.Name);
            var loops = new MeshBoundaryLoops(m);
            Assert.Equal(1, loops.Count);
            // the other end is as it was
            var otherEnd = new MeshBoundaryLoops(before).Loops.OrderBy(l => s.Inverse(before.GetVertex(l.Vertices[0])).y).ToList()[top ? 0 : 1];
            Assert.Equal(otherEnd.Vertices.OrderBy(v => v), loops[0].Vertices.OrderBy(v => v));
            foreach (int vid in before.VertexIndices())
                Assert.Equal(before.GetVertex(vid), m.GetVertex(vid));
            var y = m.VertexIndices().Select(v => s.Inverse(m.GetVertex(v)).y).ToList();
            Assert.Equal(planeY, top ? y.Max() : y.Min(), 0.4);        // the float plane origin is rounded at utm
            foreach (int a in m.TriangleIndices())
                foreach (int b in m.TriangleIndices().Where(b => b > a)) {
                    Index3i ta = m.GetTriangle(a), tb = m.GetTriangle(b);
                    if (ta.array.Any(v => v == tb.a || v == tb.b || v == tb.c))
                        continue;
                    Triangle3d x = new Triangle3d(), z = new Triangle3d();
                    m.GetTriVertices(a, ref x.V0, ref x.V1, ref x.V2);
                    m.GetTriVertices(b, ref z.V0, ref z.V1, ref z.V2);
                    Assert.False(new IntrTriangle3Triangle3(x, z).Test(), $"triangles {a} and {b} cross");
                }
        }

        // tubes whose remesh replaced every edge of the loop (around, step, which end)
        public static IEnumerable<object[]> Coarse() =>
            from c in new[] { (3, 1.0, false), (4, 0.2, false), (5, 0.1, false), (7, 0.5, true), (12, 0.3, true), (14, 1.0, false) }
            from s in Similarity.All()
            where s != Similarity.RotatedUtmMillimetre && s != Similarity.RotatedZUtmMillimetre     // the float plane origin is off by 500 units
            select new object[] { c.Item1, c.Item2, c.Item3, s.Name };

        [Theory]
        [MemberData(nameof(Coarse))]
        public void CoarseTube_ClosesThatEnd(int around, double step, bool top, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Tube(Circle(around), 6, s, step), before = new DMesh3(m);
            double planeY = top ? 3 + 6 * step : -1;       // a margin: the float origin of the plane is rounded at utm
            Assert.True(Closure(m, top, planeY, s).Close());
            AssertClosedOneEnd(before, m, top, planeY, s);

            DMesh3 again = new DMesh3(before);
            Closure(again, top, planeY, s).Close();
            Assert.Equal("", Invariance.Difference(m, again));
        }

        // Close returns false and leaves the mesh; Close_Flat keeps the result that Close refuses
        static void AssertRefused(DMesh3 m, MeshLoopClosure close)
        {
            DMesh3 before = new DMesh3(m);
            Assert.False(close.Close());
            Assert.Equal("", Invariance.Difference(before, m));
            close.Close_Flat();
            Assert.NotEqual(before.TriangleCount, m.TriangleCount);
        }

        // the walls would run through the tube
        [Theory]
        [InlineData(0)]
        [InlineData(2)]
        public void PlaneNotBeyondTheMesh_Refused(double planeY)
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            AssertRefused(m, Closure(m, true, planeY, Similarity.Identity));
        }

        // a U-shaped cross section, which a fan from the centre cannot cap: the outline is triangulated as it is
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CloseStraight_ConcaveOutline_Closes(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (s == Similarity.RotatedUtmMillimetre || s == Similarity.RotatedZUtmMillimetre)
                return;
            Vector2d[] u = {
                new Vector2d(0, 0), new Vector2d(3, 0), new Vector2d(3, 3), new Vector2d(2, 3),
                new Vector2d(2, 1), new Vector2d(1, 1), new Vector2d(1, 3), new Vector2d(0, 3)
            };
            foreach (bool top in new[] { false, true }) {
                DMesh3 m = Tube(u, 6, s), before = new DMesh3(m);
                double planeY = top ? 4 : -1;
                Assert.True(Closure(m, top, planeY, s).CloseStraight());
                AssertClosedOneEnd(before, m, top, planeY, s);
                DMesh3 again = new DMesh3(before);
                Assert.True(Closure(again, top, planeY, s).CloseStraight());
                Assert.Equal("", Invariance.Difference(m, again));
            }
        }

        // an outline that crosses itself has no cap
        [Fact]
        public void CloseStraight_CrossingOutline_Refused()
        {
            Vector2d[] bow = { new Vector2d(0, 0), new Vector2d(2, 2), new Vector2d(2, 0), new Vector2d(0, 2) };
            DMesh3 m = Tube(bow, 1, Similarity.Identity, 1), before = new DMesh3(m);
            Assert.False(Closure(m, false, 0, Similarity.Identity).CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // another part of the mesh lies between the loop and the plane
        [Fact]
        public void SomethingInTheWay_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            // a triangle across the wall of the extrusion, above the top loop at y = 2.8
            int a = m.AppendVertex(new Vector3d(0.5, 3.3, 0)), b = m.AppendVertex(new Vector3d(1.5, 3.3, -0.3)),
                c = m.AppendVertex(new Vector3d(1.5, 3.3, 0.3));
            m.AppendTriangle(a, b, c);
            var top = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(6 * 12));
            var close = new MeshLoopClosure(m, top) { FlatClosePlane = new Frame3f(new Vector3f(0, 4, 0), Vector3f.AxisY, 1) };
            AssertRefused(m, close);
        }

        // a set edge length that the wall does not have is reported; the same instance reports none afterwards
        [Theory]
        [InlineData(16, 0.3, 6, 0.001, MeshLoopClosure.UnusedLength.RemeshRejected)]        // millions of triangles
        [InlineData(16, 0.3, 6, 0.1, MeshLoopClosure.UnusedLength.None)]
        [InlineData(3, 1.0, 6, 0.1, MeshLoopClosure.UnusedLength.None)]
        [InlineData(16, 0.3, 6, 0.0, MeshLoopClosure.UnusedLength.None)]
        [InlineData(64, 0.1, 10, 0.1, MeshLoopClosure.UnusedLength.None)]       // the remeshed wall is used
        public void TargetEdgeLenUnused_Reported(int around, double step, int rows, double targetEdgeLen,
            MeshLoopClosure.UnusedLength expected)
        {
            DMesh3 m = Tube(Circle(around), rows, Similarity.Identity, step);
            MeshLoopClosure close = Closure(m, false, -1, Similarity.Identity);
            close.TargetEdgeLen = targetEdgeLen;
            Assert.True(close.Close());
            Assert.Equal(expected, close.TargetEdgeLenUnused);
            DMesh3 fine = Tube(Circle(64), 10, Similarity.Identity, 0.1);
            close.Mesh = fine;
            close.InitialBorderLoop = new MeshBoundaryLoops(fine).Loops.Single(l => l.Vertices.Contains(0));
            close.TargetEdgeLen = 0;
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
        }

        // a section without area has no cap
        [Theory]
        [InlineData(1, 0)]
        [InlineData(1, 0.1)]
        public void SectionWithoutArea_Refused(double width, double targetEdgeLen)
        {
            Vector2d[] line = new Vector2d[16];
            for (int i = 0; i < line.Length; ++i)
                line[i] = new Vector2d(width * Math.Cos(2 * Math.PI * i / line.Length), 0);
            DMesh3 m = Tube(line, 4, Similarity.Identity, 1);
            MeshLoopClosure close = Closure(m, false, -5, Similarity.Identity);
            close.TargetEdgeLen = targetEdgeLen;
            AssertRefused(m, close);
        }

        // the remesh finished, but moved or collapsed the other end of the tube (no exception): the straight closure
        [Theory]
        [InlineData(16, 0.3, false)]
        [InlineData(8, 0.3, true)]
        [InlineData(3, 0.1, false)]
        public void CoarseTube_DamagingRemesh_IsReplaced(int around, double step, bool top)
        {
            DMesh3 m = Tube(Circle(around), 6, Similarity.Identity, step), before = new DMesh3(m);
            double planeY = top ? 3 + 6 * step : -1;
            Assert.True(Closure(m, top, planeY, Similarity.Identity).Close());
            AssertClosedOneEnd(before, m, top, planeY, Similarity.Identity);
        }

        // a result that passes the check is the remeshed one: it has far more vertices than the straight closure
        [Fact]
        public void FineTube_KeepsTheRemeshedResult()
        {
            DMesh3 m = Tube(Circle(48), 16, Similarity.Identity, 0.1875);
            DMesh3 straight = new DMesh3(m);
            Assert.True(Closure(straight, false, -1, Similarity.Identity).CloseStraight());
            DMesh3 before = new DMesh3(m);
            MeshLoopClosure close = Closure(m, false, -1, Similarity.Identity);
            close.Close();
            Assert.True(close.IsAcceptable(before));
            Assert.NotEqual(straight.VertexCount, m.VertexCount);
        }

        // the check, on a straight closure that is then damaged in one way at a time
        [Fact]
        public void IsAcceptable_FindsEachDamage()
        {
            DMesh3 before = Tube(Circle(12), 6, Similarity.Identity);
            DMesh3 m = new DMesh3(before);
            MeshLoopClosure close = Closure(m, false, -1, Similarity.Identity);
            close.InitialBorderLoop = new EdgeLoop(m) {
                Vertices = (int[])close.InitialBorderLoop.Vertices.Clone(), Edges = (int[])close.InitialBorderLoop.Edges.Clone()
            };
            Assert.True(close.CloseStraight());
            Assert.True(close.IsAcceptable(before));
            DMesh3 closed = new DMesh3(m);
            int capVertex = closed.MaxVertexID - 1;
            Assert.Equal(-1, closed.GetVertex(capVertex).y);

            // the other end closed as well
            new SimpleHoleFiller(m, new MeshBoundaryLoops(m).Loops[0]).Fill();
            Assert.False(close.IsAcceptable(before));

            // a vertex in the middle of the tube pushed through the opposite wall
            m.Copy(closed);
            m.SetVertex(3 * 12, new Vector3d(-3, m.GetVertex(3 * 12).y, 0.05));
            Assert.False(close.IsAcceptable(before));

            // a vertex of the other end moved
            m.Copy(closed);
            m.SetVertex(6 * 12, m.GetVertex(6 * 12) + new Vector3d(0, 0.01, 0));
            Assert.False(close.IsAcceptable(before));

            // a hole somewhere else
            m.Copy(closed);
            m.RemoveTriangle(30, false);
            Assert.False(close.IsAcceptable(before));

            // the new part does not reach the plane
            m.Copy(closed);
            foreach (int vid in m.VertexIndices().ToList()) {
                Vector3d v = m.GetVertex(vid);
                if (v.y < 0)
                    m.SetVertex(vid, new Vector3d(v.x, 0, v.z));
            }
            Assert.False(close.IsAcceptable(before));

            // a cap vertex pushed through the wall
            m.Copy(closed);
            m.SetVertex(capVertex, new Vector3d(3, 1.5, 0.05));
            Assert.False(close.IsAcceptable(before));

            // a new triangle without area
            m.Copy(closed);
            m.SetVertex(capVertex, m.GetVertex(capVertex - 1));
            Assert.False(close.IsAcceptable(before));

            // a new two-sided triangle: closed, so only the overlap tells
            m.Copy(closed);
            int a = m.AppendVertex(new Vector3d(5, 0, 0)), b = m.AppendVertex(new Vector3d(6, 0, 0)), c = m.AppendVertex(new Vector3d(5, 0, 1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, b);
            Assert.False(close.IsAcceptable(before));
        }

        // two triangles that cross each other far from the loop were there before: they do not count against the result
        [Fact]
        public void IsAcceptable_IgnoresUntouchedCrossings()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            foreach (Vector3d v in new[] { new Vector3d(9, 1, 0), new Vector3d(11, 1, 0), new Vector3d(10, 3, 0),
                                           new Vector3d(10, 2, -1), new Vector3d(10, 2, 1), new Vector3d(12, 2, 0) })
                m.AppendVertex(v);
            int first = 7 * 12;
            m.AppendTriangle(first, first + 1, first + 2);
            m.AppendTriangle(first + 3, first + 4, first + 5);
            var loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0));
            var close = new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, -1, 0), Vector3f.AxisY, 1) };
            DMesh3 before = new DMesh3(m);
            Assert.True(close.CloseStraight());
            Assert.True(close.IsAcceptable(before));
        }

        // the remesh damaged the result and the straight closure is refused (something lies beyond the plane)
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DamagingRemesh_NoStraightClosure_Refused(string frame)
        {
            if (frame.Contains("utm"))
                return;     // the float plane origin is rounded by more than the tube is long
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Tube(Circle(16), 6, s);
            var close = Closure(m, false, -1, s);
            // through the new wall
            int a = m.AppendVertex(s.Apply(new Vector3d(0.5, -0.5, 0))), b = m.AppendVertex(s.Apply(new Vector3d(1.5, -0.5, 0))),
                c = m.AppendVertex(s.Apply(new Vector3d(1.5, -0.5, 1)));
            m.AppendTriangle(a, b, c);
            DMesh3 before = new DMesh3(m);
            Assert.False(close.Close());
            Assert.Equal("", Invariance.Difference(before, m));
            // the same answer again on the same instance, and Close_Flat keeps the result
            Assert.False(close.Close());
            Assert.Equal("", Invariance.Difference(before, m));
            close.Close_Flat();
            Assert.NotEqual(before.TriangleCount, m.TriangleCount);

            // nothing left in the way: the same instance closes
            m.Copy(before);
            m.RemoveTriangle(before.MaxTriangleID - 1);
            Assert.True(close.Close());
        }

        // a square tube along y, and a triangle flat in the plane of its wall z = 0 that the new wall would cover
        [Fact]
        public void CloseStraight_OverlapInAnAxisPlane_Refused()
        {
            DMesh3 m = Tube(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }, 1, Similarity.Identity, 1);
            var close = Closure(m, false, 0, Similarity.Identity);
            DMesh3 clear = new DMesh3(m);
            Assert.True(Closure(clear, false, 0, Similarity.Identity).CloseStraight());
            // many of them, so that whole nodes of the triangle tree are flat in that plane
            for (int i = 0; i < 40; ++i)
                m.AppendTriangle(m.AppendVertex(new Vector3d(0.02 * i + 0.01, 0.4, 0)), m.AppendVertex(new Vector3d(0.02 * i + 0.02, 0.4, 0)),
                    m.AppendVertex(new Vector3d(0.02 * i + 0.015, 0.6, 0)));
            DMesh3 before = new DMesh3(m);
            Assert.False(close.CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // the loop given against the orientation of the boundary would give an inside-out closure
        [Fact]
        public void CloseStraight_ReversedLoop_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            var close = Closure(m, false, -1, Similarity.Identity);
            close.InitialBorderLoop = EdgeLoop.FromVertices(m, Enumerable.Reverse(close.InitialBorderLoop.Vertices).ToArray());
            DMesh3 before = new DMesh3(m);
            Assert.False(close.CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // a triangle that shares only one vertex with the loop and pierces a new wall
        [Fact]
        public void CloseStraight_NeighbourThroughTheWall_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            var close = Closure(m, false, -1, Similarity.Identity);
            // hangs on loop vertex 0 and reaches through the wall beside it
            m.AppendTriangle(0, m.AppendVertex(new Vector3d(0.5, 0.3, 0.1)), m.AppendVertex(new Vector3d(1.5, 0.3, 0.1)));
            DMesh3 before = new DMesh3(m);
            Assert.False(close.CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // the straight closure leaves no extra triangle group, as the remeshed one
        [Fact]
        public void CloseStraight_WallsInGroupZero()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            m.EnableTriangleGroups(0);
            var close = Closure(m, false, -1, Similarity.Identity);
            close.FillGroup = 5;
            Assert.True(close.CloseStraight());
            Assert.Equal(new[] { 0, 5 }, m.TriangleIndices().Select(m.GetTriangleGroup).Distinct().OrderBy(g => g));
        }

        // something far to the side, beyond the plane: nothing crosses, but the plane is not beyond the mesh
        [Fact]
        public void CloseStraight_PlaneNotBeyondEverything_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            var bottom = Closure(m, false, 0, Similarity.Identity);
            int a = m.AppendVertex(new Vector3d(10, -5, 0)), b = m.AppendVertex(new Vector3d(11, -5, 0)),
                c = m.AppendVertex(new Vector3d(10, -5, 1));
            m.AppendTriangle(a, b, c);
            DMesh3 before = new DMesh3(m);
            Assert.False(bottom.CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // a pyramid-like dent whose tip is in the plane of one wall, between the loop and the closing plane
        [Theory]
        [InlineData(0.5, false)]
        [InlineData(1.5, true)]
        public void CloseStraight_TriangleOnTheWall(double tipHeight, bool closes)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 1, 0), new Vector3d(1, 1, 0), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1), new Vector3d(0.5, tipHeight, 0) })
                m.AppendVertex(v);
            for (int i = 0; i < 4; ++i)
                m.AppendTriangle(i, (i + 1) % 4, 4);
            var close = new MeshLoopClosure(m, new MeshBoundaryLoops(m).Loops[0]) { FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1) };
            Assert.Equal(closes, close.CloseStraight());
        }

        // a wall triangle of the tube reaches up past its loop edge: the new wall would lie on it
        [Fact]
        public void TriangleFoldedOntoTheWall_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            Vector3d v = m.GetVertex(5 * 12);
            m.SetVertex(5 * 12, new Vector3d(v.x, 3.1, v.z));
            AssertRefused(m, Closure(m, true, 4, Similarity.Identity));
        }

        // a vertex of the outline lies on another of its edges: a cap would leave that edge open
        [Fact]
        public void CloseStraight_OutlineTouchingItself_Refused()
        {
            var section = new[] { new Vector2d(3, 0), new Vector2d(-1.5, 1.5), new Vector2d(-3, 0),
                new Vector2d(-0.75, -0.75), new Vector2d(-0.75, 1.25), new Vector2d(2, -2) };
            // shifted by one, the touched edge is the one that closes the loop
            foreach (Vector2d[] outline in new[] { section, section.Skip(1).Append(section[0]).ToArray() })
                for (int degrees = 0; degrees < 360; degrees += 2) {
                    var q = new Quaterniond(Vector3d.AxisY, degrees);
                    DMesh3 m = Tube(outline, 6, Similarity.Identity);
                    foreach (int vid in m.VertexIndices())
                        m.SetVertex(vid, q * m.GetVertex(vid));
                    var top = Closure(m, true, 3.8, Similarity.Identity);
                    if (top.CloseStraight())
                        Assert.Equal(1, new MeshBoundaryLoops(m).Count);
                }
        }

        // Close_Flat keeps a fan there, without what is left of the cap that was tried first
        [Fact]
        public void OutlineTouchingItself_CloseFlatGivesOneCap()
        {
            var section = new[] { new Vector2d(3, 0), new Vector2d(-1.5, 1.5), new Vector2d(-3, 0),
                new Vector2d(-0.75, -0.75), new Vector2d(-0.75, 1.25), new Vector2d(2, -2) };
            DMesh3 m = Tube(section, 6, Similarity.Identity), before = new DMesh3(m);
            Closure(m, true, 3.8, Similarity.Identity).Close_Flat();
            Assert.True(m.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
            Assert.All(before.VertexIndices(), v => Assert.Equal(before.GetVertex(v), m.GetVertex(v)));
        }

        [Theory]
        [InlineData(-60)]
        [InlineData(60)]
        public void CloseStraight_TinyAndHugeScales(int k)
        {
            DMesh3 m = Tube(Circle(6), 6, Similarity.Identity);
            // the top loop turned by half a step, so that no triangle below it lies in the plane of a new wall, and every
            // other vertex lower than the ring below it
            for (int i = 6 * 6; i < 7 * 6; ++i) {
                Vector3d v = new Quaterniond(Vector3d.AxisY, 30) * m.GetVertex(i);
                m.SetVertex(i, i % 2 == 0 ? v * new Vector3d(1.2, 1, 1.2) - new Vector3d(0, 0.35, 0) : v);
            }
            DMesh3 scaled = new DMesh3(m);
            double f = Math.Pow(2, k);
            foreach (int vid in m.VertexIndices())
                scaled.SetVertex(vid, m.GetVertex(vid) * f);
            Assert.True(Closure(m, true, 3, Similarity.Identity).CloseStraight());
            var loop = new MeshBoundaryLoops(scaled).Loops.OrderBy(l => scaled.GetVertex(l.Vertices[0]).y).Last();
            var close = new MeshLoopClosure(scaled, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, (float)(3 * f), 0), Vector3f.AxisY, 1) };
            Assert.True(close.CloseStraight());
            Assert.Equal(m.TriangleCount, scaled.TriangleCount);
            foreach (int vid in m.VertexIndices())
                Assert.Equal(m.GetVertex(vid) * f, scaled.GetVertex(vid));
        }

        [Fact]
        public void CloseStraight_NaNPlane_Refused()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            var close = Closure(m, false, double.NaN, Similarity.Identity);
            DMesh3 before = new DMesh3(m);
            Assert.False(close.CloseStraight());
            Assert.Equal("", Invariance.Difference(before, m));
        }

        // the same fold, turned: rounding takes the two triangles out of one plane, so the overlap test alone misses it
        [Fact]
        public void CloseStraight_TurnedFold_Refused()
        {
            var random = new Random(1);
            for (int k = 0; k < 100; ++k) {
                var q = new Quaterniond(new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized,
                    random.NextDouble() * 360);
                DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
                Vector3d v = m.GetVertex(5 * 12);
                m.SetVertex(5 * 12, new Vector3d(v.x, 3.5, v.z));
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, q * m.GetVertex(vid));
                var top = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(6 * 12));
                var close = new MeshLoopClosure(m, top) {
                    FlatClosePlane = new Frame3f((Vector3f)(q * new Vector3d(0, 5, 0)), (Vector3f)(q * Vector3d.AxisY), 1)
                };
                Assert.False(close.CloseStraight());
            }
        }

        // here the remeshed cap folded onto a wall, between triangles that share a vertex
        [Fact]
        public void ShortWall_RemeshedWithoutAFold()
        {
            DMesh3 m = Tube(Circle(24), 12, Similarity.Identity, 0.1);
            DMesh3 before = new DMesh3(m);
            MeshLoopClosure close = Closure(m, true, 3.2, Similarity.Identity);
            close.TargetEdgeLen = 0.2;
            Assert.True(close.Close());
            Assert.Equal(MeshLoopClosure.UnusedLength.None, close.TargetEdgeLenUnused);
            Assert.True(close.IsAcceptable(before));
            ResultChecks.AssertValid(m);
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
        }

        // two boundary edges in the same place, away from the loop, are no damage
        [Fact]
        public void IsAcceptable_CoincidentBoundaryEdges()
        {
            DMesh3 m = Tube(Circle(12), 6, Similarity.Identity);
            for (int k = 0; k < 2; ++k) {
                int a = m.AppendVertex(new Vector3d(5, 2, 0)), b = m.AppendVertex(new Vector3d(6, 2, 0)),
                    c = m.AppendVertex(new Vector3d(5, 2 + 0.2 * k, 1 - k));
                m.AppendTriangle(a, b, c);
            }
            DMesh3 before = new DMesh3(m);
            MeshLoopClosure close = Closure(m, false, -1, Similarity.Identity);
            var loop = close.InitialBorderLoop;
            close.InitialBorderLoop = new EdgeLoop(m) { Vertices = (int[])loop.Vertices.Clone(), Edges = (int[])loop.Edges.Clone() };
            Assert.True(close.CloseStraight());
            Assert.True(close.IsAcceptable(before));
        }

        // a plane far from the loop: the remesh of the large wall took minutes, it is built straight in rows
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DistantPlane_BuiltInRows(string frame)
        {
            if (frame == "rotated, scale 1e-3, utm")
                return;     // the float plane origin is rounded by more than the tube is long
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = Tube(Circle(64), 16, s, 0.1875);
            DMesh3 before = new DMesh3(m);
            Assert.True(Closure(m, false, -95, s).Close());
            ResultChecks.AssertValid(m, s.Name);
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
            Assert.InRange(m.TriangleCount, 30000, 50000);
            double longest = 0;
            foreach (int eid in m.EdgeIndices()) {
                Index2i e = m.GetEdgeV(eid);
                longest = Math.Max(longest, s.Inverse(m.GetVertex(e.a)).Distance(s.Inverse(m.GetVertex(e.b))));
            }
            Assert.True(longest < 2.5, $"longest edge {longest}");     // the plane is 96 away; the cap spans 2
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = s.Inverse(m.GetVertex(vid));
                if (!before.IsVertex(vid) && v.y > -94.9)     // a wall vertex, on the prism
                    Assert.InRange(Math.Sqrt(v.x * v.x + v.z * v.z), 0.998, 1.001);
            }
        }

        [Theory]
        [InlineData(-10)]
        [InlineData(10)]
        public void DistantPlane_BuiltInRows_ScalesExactly(int exponent)
        {
            double f = Math.Pow(2, exponent);
            DMesh3 m = Tube(Circle(64), 16, Similarity.Identity, 0.1875);
            DMesh3 scaled = new DMesh3(m);
            foreach (int vid in scaled.VertexIndices())
                scaled.SetVertex(vid, scaled.GetVertex(vid) * f);
            Assert.True(Closure(m, false, -95, Similarity.Identity).Close());
            var loops = new MeshBoundaryLoops(scaled).Loops.OrderBy(l => scaled.GetVertex(l.Vertices[0]).y).ToList();
            var plane = new Frame3f(new Vector3f(0, (float)(-95 * f), 0), Vector3f.AxisY, 1);
            Assert.True(new MeshLoopClosure(scaled, loops[0]) { FlatClosePlane = plane }.Close());
            Assert.Equal(m.TriangleCount, scaled.TriangleCount);
            foreach (int vid in m.VertexIndices())
                Assert.Equal(m.GetVertex(vid) * f, scaled.GetVertex(vid));
        }

        // above the triangle limit the wall stays in one row
        [Fact]
        public void VeryDistantPlane_OneRow()
        {
            DMesh3 m = Tube(Circle(64), 16, Similarity.Identity, 0.1875);
            Assert.True(Closure(m, false, -10000, Similarity.Identity).Close());
            Assert.InRange(m.TriangleCount, 2000, 6000);
        }

        // a long wall the straight closure refuses (something lies beyond the plane) is still closed by the remesh
        [Fact]
        public void DistantPlane_StraightRefused_StillRemeshed()
        {
            DMesh3 m = Tube(Circle(16), 2, Similarity.Identity);
            var close = Closure(m, false, -200, Similarity.Identity);     // over 512 mean edge lengths
            m.AppendTriangle(m.AppendVertex(new Vector3d(10, -210, 0)), m.AppendVertex(new Vector3d(11, -210, 0)), m.AppendVertex(new Vector3d(10, -210, 1)));
            int before = m.TriangleCount;
            close.Close_Flat();     // keeps the result also where Close refuses it
            Assert.True(m.TriangleCount > before);
        }

        // a far-away part or an unused vertex does not change what is clean at the loop
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FarGeometry_DoesNotChangeTheResult(bool unused)
        {
            DMesh3 m = Tube(Circle(48), 16, Similarity.Identity, 0.1875);
            var close = Closure(m, false, -1, Similarity.Identity);
            var far = new Vector3d(1e7, 1e7, 0);
            int a = m.AppendVertex(far);
            if (!unused)
                m.AppendTriangle(a, m.AppendVertex(far + new Vector3d(1, 0, 0)), m.AppendVertex(far + new Vector3d(0, 1, 0)));
            DMesh3 without = Tube(Circle(48), 16, Similarity.Identity, 0.1875);
            Assert.True(Closure(without, false, -1, Similarity.Identity).Close());
            Assert.True(close.Close());
            if (unused)
                Assert.Equal(without.TriangleCount, m.TriangleCount);     // a far triangle changes the average edge length
        }

        // the straight closure with far-away parts, unused vertices on both sides of the plane, or a distant plane
        [Theory]
        [InlineData(-1.0)]
        [InlineData(-1e5)]
        public void CloseStraight_FarGeometryAndDistantPlane(double planeY)
        {
            DMesh3 m = Tube(Circle(48), 6, Similarity.Identity);
            var close = Closure(m, false, planeY, Similarity.Identity);
            var far = new Vector3d(1e7, 1e7, 0);
            m.AppendTriangle(m.AppendVertex(far), m.AppendVertex(far + new Vector3d(1, 0, 0)), m.AppendVertex(far + new Vector3d(0, 1, 0)));
            m.AppendVertex(new Vector3d(0, -1e9, 0));
            Assert.True(close.CloseStraight());
        }

        // a refusal of an earlier run on the same instance does not take back a straight closure to a distant plane
        [Fact]
        public void Close_AfterRefusedCloseFlat_DistantPlane()
        {
            DMesh3 m = Tube(Circle(16), 6, Similarity.Identity);
            var close = Closure(m, false, -1, Similarity.Identity);
            DMesh3 before = new DMesh3(m);
            m.AppendTriangle(m.AppendVertex(new Vector3d(10, -5, 0)), m.AppendVertex(new Vector3d(11, -5, 0)), m.AppendVertex(new Vector3d(10, -5, 1)));
            close.Close_Flat();
            m.Copy(before);
            close.FlatClosePlane = new Frame3f(new Vector3f(0, -1000, 0), Vector3f.AxisY, 1);
            Assert.True(close.Close());
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
        }

        // an edge length set by the caller is applied: the wall is remeshed, not built straight
        [Fact]
        public void CallerTargetEdgeLen_DistantPlane_Remeshed()
        {
            DMesh3 m = Tube(Circle(64), 16, Similarity.Identity, 0.1875);
            var close = Closure(m, false, -95, Similarity.Identity);
            MeshQueries.EdgeLengthStats(m, out _, out _, out double mean, 1000);
            DMesh3 direct = new DMesh3(m);
            Assert.True(Closure(direct, false, -95, Similarity.Identity).CloseStraight((int)Math.Ceiling(96 / (2 * mean)), 2 * mean));
            close.TargetEdgeLen = mean;
            Assert.True(close.Close());
            Assert.NotEqual(direct.TriangleCount, m.TriangleCount);
            // the remeshed wall is pulled to the isotropic shape: no long thin triangles
            var lengths = m.EdgeIndices().Select(e => m.GetEdgeV(e))
                .Where(e => m.GetVertex(e.a).y < 0.5 && m.GetVertex(e.b).y < 0.5)
                .Select(e => m.GetVertex(e.a).Distance(m.GetVertex(e.b))).OrderBy(x => x).ToList();
            Assert.True(lengths[lengths.Count / 2] > 0.6 * mean && lengths[lengths.Count * 9 / 10] < 3 * mean,
                $"edges {lengths[lengths.Count / 2]} {lengths[lengths.Count * 9 / 10]} of {mean}");
        }

        // the cap of a large wall gets inner points, clear of the outline; their number is bounded however small the
        // target edge length is against the loop
        [Theory]
        [InlineData(64, 2.0, 800, 27000, 40000)]
        [InlineData(16, 0.02, 40, 100000, 300000)]
        public void LargeWall_CapPoints(int around, double targetEdgeLen, double distance, int minTriangles, int maxTriangles)
        {
            DMesh3 m = Tube(Circle(around).Select(p => p * 100).ToArray(), 2, Similarity.Identity);
            double planeY = -distance;
            var close = Closure(m, false, planeY, Similarity.Identity);
            Assert.True(close.CloseStraight((int)Math.Ceiling((distance + 1) / (2 * targetEdgeLen)), 2 * targetEdgeLen));
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
            Assert.InRange(m.TriangleCount, minTriangles, maxTriangles);
            var inner = m.VertexIndices().Select(v => m.GetVertex(v))
                .Where(v => Math.Abs(v.y - planeY) < 1e-6 && Math.Sqrt(v.x * v.x + v.z * v.z) < 90).ToList();
            Assert.True(inner.Count > 100, $"inner points {inner.Count}");
            foreach (int eid in m.EdgeIndices()) {
                Index2i e = m.GetEdgeV(eid);
                Vector3d a = m.GetVertex(e.a), b = m.GetVertex(e.b);
                if (Math.Abs(a.y - planeY) < 1e-6 && Math.Abs(b.y - planeY) < 1e-6)
                    Assert.True(a.Distance(b) > 0.3 * targetEdgeLen, "a cap point next to another one or to the outline");
            }
        }

        // on a sheared wall the box of a triangle spans many rows of its neighbours: the pairs given to the exact test grew with the square of the rows
        // (11 million at 300 rows, 14 s). Those that are apart are left out, so their number grows with the triangles (#4463)
        [Fact]
        public void TallShearedWall_ExactTests_GrowWithTheTriangles()
        {
            var m = new DMesh3();
            for (int row = 0; row < 3; ++row)
                foreach (Vector2d p in Circle(64))
                    m.AppendVertex(new Vector3d(p.x, 1 + (p.x + 1) * 50 + row * 10, p.y));
            for (int row = 0; row < 2; ++row)
                for (int i = 0; i < 64; ++i) {
                    int a = row * 64 + i, b = row * 64 + (i + 1) % 64;
                    m.AppendTriangle(a, a + 64, b);
                    m.AppendTriangle(b, a + 64, b + 64);
                }
            var loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0));
            var close = new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(Vector3f.Zero, Vector3f.AxisY, 1) };
            Assert.True(close.CloseStraight(150));
            Assert.Single(new MeshBoundaryLoops(m).Loops);     // (the other end of the tube)
            Assert.True(m.TriangleCount > 19000, $"triangles {m.TriangleCount}");
            Assert.True(close.ExactPairTests < 20 * m.TriangleCount, $"{close.ExactPairTests} exact tests for {m.TriangleCount} triangles");
        }

        // rows of a wall column that is shorter than the rounding of its coordinates collapse: the one-row result is kept
        [Fact]
        public void LargeWall_CollapsedRows_OneRow()
        {
            const double Y = 16777216, r = 0.01, gap = 2e-6;
            var m = new DMesh3();
            for (int row = 0; row < 3; ++row)
                foreach (Vector2d p in Circle(64))
                    m.AppendVertex(new Vector3d(p.x * r, Y + gap + (p.x + 1) / 2 + row * 0.1, p.y * r));
            for (int row = 0; row < 2; ++row)
                for (int i = 0; i < 64; ++i) {
                    int a = row * 64 + i, b = row * 64 + (i + 1) % 64;
                    m.AppendTriangle(a, a + 64, b);
                    m.AppendTriangle(b, a + 64, b + 64);
                }
            var loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0));
            var close = new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, (float)Y, 0), Vector3f.AxisY, 1) };
            Assert.True(close.CloseStraight(600, 2.0 / 1200));
            Assert.True(m.TriangleCount < 1000, $"triangles {m.TriangleCount}");
        }

        // a hexagonal cup with the radius 5, 6 high, open at y = 0; a box beside it reaches this far into the way of the straight wall
        static MeshLoopClosure CupBesideABox(double distance, double reach, double targetEdgeLen, Similarity s)
        {
            var m = new DMesh3();
            foreach (double y in new double[] { 0, 6 })
                foreach (Vector2d p in Circle(6))
                    m.AppendVertex(new Vector3d(5 * p.x, y, -5 * p.y));
            for (int i = 0; i < 6; ++i) {
                m.AppendTriangle(i, (i + 1) % 6, 6 + (i + 1) % 6);
                m.AppendTriangle(i, 6 + (i + 1) % 6, 6 + i);
            }
            for (int i = 1; i < 5; ++i)
                m.AppendTriangle(6, 6 + i, 6 + i + 1);
            MeshEditor.Append(m, new TrivialBox3Generator { Box = new Box3d(new Vector3d(6 - reach, -distance / 2, 0), Vector3d.One) }.Generate().MakeDMesh());
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, s.Apply(m.GetVertex(vid)));
            MeshLoopClosure close = Closure(m, false, -distance, s);
            close.TargetEdgeLen = s.ApplyLength(targetEdgeLen);
            return close;
        }

        // the volume of cup and new part, as a share of the volume with straight walls
        static double VolumeShare(DMesh3 m, double distance, Similarity s) =>
            (Math.Abs(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), v => s.Inverse(m.GetVertex(v))).x) - 8) / (37.5 * Math.Sqrt(3) * (6 + distance));

        // the straight wall would cross the box, and the remeshed one is drawn in and passes beside it: it is kept, and VolumeNotKept says so
        // (in these cases the last bits of the hexagon don't matter; with a longer reach or longer edges they decide whether the remeshed wall meets the box)
        [Theory]
        [InlineData(15, 0.1, 2)]
        [InlineData(15, 0.3, 4)]
        [InlineData(25, 0.1, 3)]
        [InlineData(40, 0.1, 2)]
        public void OtherPartInTheWayOfTheStraightWall_DrawnInWallIsReported(double distance, double reach, double targetEdgeLen)
        {
            MeshLoopClosure close = CupBesideABox(distance, reach, targetEdgeLen, Similarity.Identity);
            Assert.True(close.Close());
            Assert.True(close.Mesh.IsClosed());
            Assert.Empty(gs.MeshRepairMetrics.SelfIntersectionPairs(close.Mesh));
            Assert.InRange(VolumeShare(close.Mesh, distance, Similarity.Identity), 0.5, 0.98);
            Assert.True(close.VolumeNotKept);

            // the same object for a cup with nothing in the way, and again for the first one
            foreach (double r in new[] { -2, reach }) {
                MeshLoopClosure other = CupBesideABox(distance, r, targetEdgeLen, Similarity.Identity);
                close.Mesh = other.Mesh;
                close.InitialBorderLoop = other.InitialBorderLoop;
                Assert.True(close.Close());
                Assert.Equal(r > 0, close.VolumeNotKept);
                Assert.Equal(r > 0, Math.Abs(VolumeShare(close.Mesh, distance, Similarity.Identity) - 1) > 0.01);
            }
        }

        // Close refuses the wall, as it crosses the box, and Close_Flat keeps it; only the first one is drawn in
        [Theory]
        [InlineData(15, 2, true)]
        [InlineData(8, 0, false)]
        public void CloseFlat_DrawnInWallThatIsNotClean_IsReported(double distance, double targetEdgeLen, bool drawnIn)
        {
            MeshLoopClosure close = CupBesideABox(distance, 1, targetEdgeLen, Similarity.Identity);
            var before = new DMesh3(close.Mesh);
            Assert.False(close.Close());
            Assert.Equal("", Invariance.Difference(before, close.Mesh));
            close.Close_Flat();
            Assert.NotEmpty(gs.MeshRepairMetrics.SelfIntersectionPairs(close.Mesh));
            Assert.Equal(drawnIn, close.VolumeNotKept);
            Assert.Equal(drawnIn, Math.Abs(VolumeShare(close.Mesh, distance, Similarity.Identity) - 1) > 0.01);
        }

        // the plane at the level of the opening: there is no space to keep, and rounding is no change. Close refuses some of these, as before
        [Fact]
        public void PlaneAtTheLevelOfTheOpening_VolumeIsKept()
        {
            foreach (Similarity s in new[] { Similarity.Identity, Similarity.Pow2Large, Similarity.Pow2Small, Similarity.Rotated, Similarity.Utm })
                foreach (int around in new[] { 4, 5, 7, 12 })
                    foreach (double radius in new[] { 0.7, 2, 5 })
                        foreach (double targetEdgeLen in new[] { 0, 0.5 })
                            foreach (bool flat in new[] { false, true }) {
                                DMesh3 m = Tube(Circle(around).Select(p => radius * p).ToArray(), 1, Similarity.Identity, 2);
                                int middle = m.AppendVertex(new Vector3d(0, 3, 0));
                                for (int i = 0; i < around; ++i)
                                    m.AppendTriangle(middle, around + (i + 1) % around, around + i);
                                foreach (int vid in m.VertexIndices())
                                    m.SetVertex(vid, s.Apply(m.GetVertex(vid)));
                                MeshLoopClosure close = Closure(m, false, 1, s);
                                close.TargetEdgeLen = s.ApplyLength(targetEdgeLen);
                                if (flat)
                                    close.Close_Flat();
                                else
                                    close.Close();
                                Assert.False(close.VolumeNotKept, $"{s.Name}, {around} corners, radius {radius}, length {targetEdgeLen}, Close_Flat {flat}");
                            }
        }

        [Fact]
        public void VolumeNotKept_AllSimilarities()
        {
            foreach (double reach in new[] { -2, 0.1 }) {
                MeshLoopClosure plain = CupBesideABox(15, reach, 2, Similarity.Identity);
                Assert.True(plain.Close());
                int closed = 0;
                foreach (Similarity s in Similarity.All()) {
                    if (s == Similarity.RotatedUtmMillimetre || s == Similarity.RotatedZUtmMillimetre)     // the float plane origin is off by 500 units
                        continue;
                    MeshLoopClosure close = CupBesideABox(15, reach, 2, s);
                    if (!close.Close()) {       // the remesh runs differently in a turned or moved frame, and can meet the box
                        Assert.True(reach > 0 && !s.IsExact, s.Name);
                        continue;
                    }
                    ++closed;
                    Assert.Equal(reach > 0, close.VolumeNotKept);
                    double share = VolumeShare(close.Mesh, 15, s);
                    if (reach > 0)
                        Assert.InRange(share, 0.5, 0.98);
                    else
                        Assert.InRange(share, 0.98, 1.02);     // (the float plane origin is rounded at utm)
                    if (s.IsExact)
                        Assert.Equal(plain.Mesh.Vertices().Select(s.Apply), close.Mesh.Vertices());
                }
                Assert.True(closed >= 5, closed.ToString());
            }
        }
    }
}
