using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Remesher.CheckedPasses (the rerun of GuardedRemesh): a pass without the guard, the exact test of the whole mesh, and the repeat of the pass
    /// with the guard near the crossings. Planted cases for what a test at the end of a pass could miss: whole parts that jump through others.
    /// </summary>
    public class RemesherCheckedPassTests
    {
        static DMesh3 Sphere(Vector3d center, double radius, int n = 6, bool hollow = false)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            if (hollow) m.ReverseOrientation();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) new MeshEditor(m).AppendMesh(p);
            return m;
        }

        // only the smoothing step, which moves every vertex to where(v): no quality or flip rule gets in the way
        static Remesher Mover(DMesh3 m, Func<Vector3d, Vector3d> where)
        {
            var r = new Remesher(m) { MinTriangleQuality = 0, PreventNormalFlips = false, SmoothSpeedT = 1, CustomSmoothF = (mesh, v, t) => where(mesh.GetVertex(v)) };
            r.EnableSplits = r.EnableCollapses = r.EnableFlips = false;
            r.SetTargetEdgeLength(1);
            r.PreventSelfIntersections = true;
            r.CheckedPasses = true;
            return r;
        }

        static int Inside(DMesh3 m) => ShellNesting.Of(m).PairCount;

        static int Parts(DMesh3 m) { var c = new MeshConnectedComponents(m); c.FindConnectedT(); return c.Count; }

        // a shell inside another one (a cavity, or a solid in a hollow) that one pass moves out of it, or into it: no triangles cross afterwards
        [Theory]
        [InlineData(true, 10.0)]
        [InlineData(false, 10.0)]
        [InlineData(false, -10.0)]
        public void PartThatJumpsThroughAnotherOne_IsRolledBack(bool hollow, double jump)
        {
            bool into = jump < 0;
            DMesh3 m = Join(Sphere(Vector3d.Zero, 3), Sphere(new Vector3d(into ? -jump : 0, 0, 0), 0.5, 4, hollow));
            Func<Vector3d, Vector3d> move = v => v.Length < 1 || v.x > 9 ? v + new Vector3d(jump, 0, 0) : v;
            var start = new DMesh3(m);
            var jumped = new DMesh3(m);
            foreach (int v in m.VertexIndices()) jumped.SetVertex(v, move(m.GetVertex(v)));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(jumped));       // (the test for crossings alone would keep it)
            Assert.NotEqual(Inside(start), Inside(jumped));
            Remesher r = Mover(m, move);
            r.BasicRemeshPass();
            Assert.Equal("", Invariance.Difference(start, m));
            Assert.Equal(1, r.InvertingPassesRejected);
            Assert.Equal(1, r.PassesFullyGuarded);
        }

        // the control: the same shell moves inside its hollow, and is not held back
        [Fact]
        public void PartThatMovesInsideItsHollow_IsKept()
        {
            DMesh3 m = Join(Sphere(Vector3d.Zero, 3), Sphere(Vector3d.Zero, 0.5, 4));
            Remesher r = Mover(m, v => v.Length < 1 ? v + new Vector3d(1, 0, 0) : v);
            int inner = m.VertexIndices().First(v => m.GetVertex(v).Length < 1);
            double x = m.GetVertex(inner).x;
            r.BasicRemeshPass();
            Assert.Equal(0, r.InvertingPassesRejected + r.PassesRepeated);
            Assert.Equal(x + 1, m.GetVertex(inner).x, 12);
        }

        // a part that stops halfway through another one crosses it at the rim; the repeated pass leaves no crossing and moves the far part on
        [Fact]
        public void PartHalfwayThroughAnotherOne_IsHeldBack_TheRestOfThePassIsNot()
        {
            DMesh3 m = Join(Sphere(Vector3d.Zero, 3), Sphere(Vector3d.Zero, 0.5, 4), Sphere(new Vector3d(50, 0, 0), 1, 4));
            Remesher r = Mover(m, v => v.Length < 1 ? v + new Vector3d(3, 0, 0) : v.x > 40 ? v + new Vector3d(5, 0, 0) : v);
            double far = m.GetBounds().Max.x;
            r.BasicRemeshPass();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.Equal(1, Inside(m));
            Assert.True(r.PassesRepeated > 0);
            Assert.Equal(far + 5, m.GetBounds().Max.x, 9);
        }

        // every attempt makes crossings at another place: the attempt after the last region attempt is guarded everywhere, and leaves none
        [Fact]
        public void CrossingsAtANewPlaceInEveryAttempt_EndWithTheGuardEverywhere()
        {
            const int N = Remesher.MaxRegionAttempts + 2;
            DMesh3 m = Join(Enumerable.Range(0, N).SelectMany(k => new[] { Sphere(new Vector3d(20 * k, 0, 0), 3), Sphere(new Vector3d(20 * k, 0, 0), 0.5, 4) }).ToArray());
            int attempt = -1;
            var last = new DMesh3(m);
            Remesher r = Mover(m, v => v);
            r.CustomSmoothF = (mesh, vid, t) => {
                if (vid == 0) attempt++;        // (serial: vertex 0 is the first of each attempt)
                Vector3d v = mesh.GetVertex(vid);
                return v.Length < 1 || (v - new Vector3d(20 * attempt, 0, 0)).Length < 1 ? v + new Vector3d(3, 0, 0) : v;
            };
            r.BasicRemeshPass();
            Assert.Equal(N - 1, attempt);
            Assert.Equal(N - 1, r.PassesRepeated);
            Assert.Equal(1, r.PassesFullyGuarded);
            Assert.Equal(0, r.InvertingPassesRejected);     // (the guard held the last part back, not the rollback of the pass)
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.Equal(N, Inside(m));
            // the moves that the undone attempts refused do not count: as many as one pass with the guard everywhere refuses
            Remesher once = Mover(last, v => v.Length < 1 || (v - new Vector3d(20 * (N - 1), 0, 0)).Length < 1 ? v + new Vector3d(3, 0, 0) : v);
            once.CheckedPasses = false;
            once.BasicRemeshPass();
            Assert.True(once.SelfIntersectionsRejected > 0);
            Assert.Equal(once.SelfIntersectionsRejected, r.SelfIntersectionsRejected);
        }

        // EnableSmoothInPlace moves vertices past the guard: the pass is undone, even with the guard everywhere
        [Fact]
        public void CrossingThatTheGuardDoesNotSee_IsRolledBack()
        {
            // (the caps overlap a little, so neither ball counts as inside the other one: only the test for crossings can tell)
            DMesh3 m = Join(Sphere(Vector3d.Zero, 1), Sphere(new Vector3d(5, 0, 0), 1)), start = new DMesh3(m);
            Remesher r = Mover(m, v => v.x > 3 ? v - new Vector3d(3.1, 0, 0) : v);
            r.EnableSmoothInPlace = true;
            r.BasicRemeshPass();
            Assert.Equal(1, r.PassesFullyGuarded);
            Assert.Equal(1, r.InvertingPassesRejected);
            Assert.Equal("", Invariance.Difference(start, m));
        }

        [Fact]
        public void OneCrossingPair_IsEnoughToRepeatThePass()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(-1, -1, 0), new Vector3d(1, -1, 0), new Vector3d(0, 1, 0), new Vector3d(5, 0, -1), new Vector3d(5, 0, 1), new Vector3d(5, 3, 0) })
                m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(3, 4, 5);
            Remesher r = Mover(m, v => v.x > 3 ? v - new Vector3d(5, 0, 0) : v);
            r.SmoothSpeedT = 1;
            r.BasicRemeshPass();
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            Assert.True(r.PassesRepeated > 0);
        }

        // the caller turns a part inside out between two passes: the undone attempt of the next pass must not bring back the old signs of the volumes
        [Fact]
        public void MeshChangedBetweenPasses_IsNotTakenForAnInversion()
        {
            DMesh3 m = Join(Sphere(Vector3d.Zero, 3), Sphere(Vector3d.Zero, 0.5, 4), Sphere(new Vector3d(50, 0, 0), 1, 4));
            double step = 0;
            Remesher r = Mover(m, v => v.Length < 1 ? v + new Vector3d(step, 0, 0) : v);
            r.BasicRemeshPass();
            m.ReverseOrientation();
            step = 3;
            r.BasicRemeshPass();
            Assert.True(r.PassesRepeated > 0);
            Assert.Equal(0, r.InvertingPassesRejected);
        }

        // the splits of the coarse outer sphere use the ids of the vertices that the collapses of the dense inner one removed
        [Fact]
        public void IdsReusedOnAnotherPart_AreNoChangeOfTheNesting()
        {
            DMesh3 m = Join(Sphere(Vector3d.Zero, 1, 24), Sphere(Vector3d.Zero, 3, 3));
            int dense = Sphere(Vector3d.Zero, 1, 24).VertexCount;
            var r = new Remesher(m) { PreventSelfIntersections = true, CheckedPasses = true, EnableSmoothing = false, SeparateSweeps = false, KeepNarrowGaps = false };     // (one walk: splits right after collapses reuse their ids)
            r.SetTargetEdgeLength(0.5);
            r.BasicRemeshPass();
            int outer = m.VertexIndices().Count(v => m.GetVertex(v).Length > 1.5);
            Assert.True(2 * m.VertexIndices().Count(v => v < dense && m.GetVertex(v).Length > 1.5) > outer, "most ids of the outer sphere must be reused ones");
            Assert.Equal(0, r.PassesRepeated + r.InvertingPassesRejected);
        }

        // passes with a fixed region of small boxes: no crossing is left between triangles that both meet it, but some are elsewhere
        [Fact]
        public void PassesWithARegion_LeaveNoCrossingInIt()
        {
            DMesh3 input = Input("double sheet", out double edge);
            var random = new Random(3);
            int outside = 0;
            for (int trial = 0; trial < 40; ++trial) {
                var m = new DMesh3(input);
                Remesher r = Checked(m, input, edge, true);
                r.CheckedPasses = false;
                var region = new Remesher.GuardRegion();
                for (int k = 0; k < 4; ++k)
                    region.Add(new AxisAlignedBox3d(new Vector3d(2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1, 3 * random.NextDouble()), 0.1 + 0.2 * random.NextDouble()));
                r.guardRegion = region;
                for (int pass = 0; pass < 6; ++pass) {
                    r.BasicRemeshPass();
                    foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(m)) {
                        Assert.False(region.Meets(m.GetTriBounds(pair.a)) && region.Meets(m.GetTriBounds(pair.b)), $"trial {trial}, pass {pass}");
                        outside++;
                    }
                }
            }
            Assert.True(outside > 0);
        }

        // the ids that a collapse removed can be in use again on another part: they do not vote for the part they were on
        [Fact]
        public void ShellNesting_ReusedIdsDoNotVote()
        {
            DMesh3 outer = Sphere(Vector3d.Zero, 3), small = Sphere(Vector3d.Zero, 0.5, 4), far = Sphere(new Vector3d(10, 0, 0), 0.5, 4);
            ShellNesting before = ShellNesting.Of(Join(outer, small, far)), swapped = ShellNesting.Of(Join(outer, far, small));
            Assert.Equal(1, before.PairCount);
            Assert.False(swapped.SameAs(before, null));
            var removed = new bool[outer.VertexCount + small.VertexCount + far.VertexCount];
            Assert.False(swapped.SameAs(before, removed));
            for (int v = outer.VertexCount; v < removed.Length; ++v) removed[v] = true;
            Assert.True(swapped.SameAs(before, removed));
            Assert.True(ShellNesting.Of(Join(outer, small, far)).SameAs(before, null));
        }

        [Fact]
        public void ShellNesting_OpenSheetsAndSeparateParts_HaveNoInside()
        {
            DMesh3 open = Sphere(Vector3d.Zero, 0.5, 4);
            open.RemoveTriangle(open.TriangleIndices().First());
            Assert.Equal(0, Inside(Join(Sphere(Vector3d.Zero, 3), open)));
            Assert.Equal(0, Inside(Join(Sphere(Vector3d.Zero, 3), Sphere(new Vector3d(2.8, 2.8, 2.8), 0.1, 3))));      // (in the bounds, not inside)
            Assert.Equal(3, Inside(Join(Sphere(Vector3d.Zero, 3), Sphere(Vector3d.Zero, 2, 5, true), Sphere(Vector3d.Zero, 1, 4))));
        }

        // the region: a box meets it exactly if it meets one of its boxes, also for boxes as large as all of them together
        [Fact]
        public void GuardRegion_IsTheUnionOfItsBoxes()
        {
            var random = new Random(7);
            Vector3d point(double size) => size * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var region = new Remesher.GuardRegion();
            Assert.True(region.IsEmpty);
            Assert.False(region.Meets(new AxisAlignedBox3d(Vector3d.Zero, 5)));
            var boxes = new List<AxisAlignedBox3d>();
            int met = 0, missed = 0;
            for (int round = 0; round < 6; ++round) {
                for (int i = 0; i < 10; ++i) {
                    boxes.Add(new AxisAlignedBox3d(point(8), 0.4 * random.NextDouble()));
                    region.Add(boxes[boxes.Count - 1]);
                }
                for (int i = 0; i < 3000; ++i) {
                    var q = new AxisAlignedBox3d(point(12), (i % 10 == 0 ? 3 : 0.2) * random.NextDouble());
                    bool any = boxes.Any(b => b.Min.x <= q.Max.x && b.Max.x >= q.Min.x && b.Min.y <= q.Max.y && b.Max.y >= q.Min.y && b.Min.z <= q.Max.z && b.Max.z >= q.Min.z);
                    Assert.Equal(any, region.Meets(q));
                    if (any) met++; else missed++;
                }
            }
            Assert.True(met > 500 && missed > 5000, $"{met} {missed}");
            // closed: a flat box on the face of one of them
            AxisAlignedBox3d f = boxes[0];
            Assert.True(region.Meets(new AxisAlignedBox3d(new Vector3d(f.Max.x, f.Min.y, f.Min.z), new Vector3d(f.Max.x, f.Max.y, f.Max.z))));
        }

        [Fact]
        public void GuardRegion_BoxThatIsNotFinite_MeetsEverything()
        {
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) {
                var region = new Remesher.GuardRegion();
                region.Add(new AxisAlignedBox3d(new Vector3d(5, 5, 5), new Vector3d(bad, 6, 6)));
                Assert.True(region.Meets(new AxisAlignedBox3d(new Vector3d(-0.5, 0, 0), 0.1)));
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+RemesherCheckedPassTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class RemesherCheckedPassTests
            {
                // coarse triangles that are not parallel to an axis: their boxes are as large as the mesh. The cost of the region must not grow with
                // the volume of the boxes in edge lengths (as cells of a grid: 0.6 to 7 s and up to 900 MB for one of them)
                [Fact]
                public void CoarseRotatedFaces_CostNoMoreThanTheGuardEverywhere()
                {
                    double edge = 2.0 / 120;
                    DMesh3 input = CubeShell(edge / 16);
                    double[] ms = new double[2];
                    foreach (bool on in new[] { false, true }) {
                        var m = new DMesh3(input);
                        var r = new Remesher(m) { KeepNarrowGaps = false /* (with it this shell does not cross itself, and no pass is repeated) */, SmoothSpeedT = 0.5, PreventSelfIntersections = true, CheckedPasses = on };
                        r.SetTargetEdgeLength(edge);
                        var sw = System.Diagnostics.Stopwatch.StartNew();
                        for (int pass = 0; pass < 4; ++pass) r.BasicRemeshPass();
                        ms[on ? 1 : 0] = sw.Elapsed.TotalMilliseconds;
                        if (on) {
                            Assert.True(r.PassesRepeated > 0);
                            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                        }
                    }
                    Assert.True(ms[1] < 10 * ms[0] + 1000, $"{ms[1]} ms, with the guard everywhere {ms[0]} ms");       // (with the grid of cells: 45 s)
                }

                // many cavities: one traversal per part, not one loop over the outer part for each (1000 cavities, 208000 triangles: 11 s so)
                [Fact]
                public void ShellNesting_ManyCavities_CostsAboutACrossingTest()
                {
                    var parts = new List<DMesh3> { Sphere(Vector3d.Zero, 20, 100) };
                    for (int i = 0; i < 1000; ++i)
                        parts.Add(Sphere(new Vector3d(2 * (i % 10) - 9, 2 * (i / 10 % 10) - 9, 2 * (i / 100) - 9), 0.6, 5, true));
                    DMesh3 m = Join(parts.ToArray());
                    var sw = System.Diagnostics.Stopwatch.StartNew();
                    ShellNesting nesting = ShellNesting.Of(m);
                    Assert.True(nesting.SameAs(ShellNesting.Of(m), null));
                    double ms = sw.Elapsed.TotalMilliseconds;
                    Assert.Equal(1000, nesting.PairCount);
                    Assert.True(ms < 3000, $"{ms} ms for {m.TriangleCount} triangles");
                }

                // no part lies in another one, or each only in its own: rays and box pairs must not go through all parts of the row, plate or grid
                [Theory]
                [InlineData("row x", false)]
                [InlineData("row y", false)]
                [InlineData("plate", false)]
                [InlineData("row x", true)]
                [InlineData("row x in one shell", false)]
                public void ShellNesting_ManySeparateParts_CostsAboutACrossingTest(string name, bool nested)
                {
                    const int n = 3000;
                    var parts = new List<DMesh3>();
                    if (name.EndsWith("shell")) {
                        DMesh3 shell = Sphere(Vector3d.Zero, 1);
                        foreach (int v in shell.VertexIndices().ToArray()) { Vector3d q = shell.GetVertex(v); shell.SetVertex(v, new Vector3d((q.x + 0.5) * 3 * n, 4 * q.y, 4 * q.z)); }
                        parts.Add(shell);
                    }
                    for (int i = 0; i < n; ++i) {
                        Vector3d c = name == "plate" ? new Vector3d(3 * (i % 60), 3 * (i / 60), 0) : name == "row y" ? new Vector3d(0, 3 * i, 0) : new Vector3d(3 * i, 0, 0);
                        parts.Add(Sphere(c, 1, 3));
                        if (nested) parts.Add(Sphere(c, 0.3, 3));
                    }
                    DMesh3 m = Join(parts.ToArray());
                    ShellNesting nesting = null;
                    double ms = double.MaxValue;            // (the best of up to 3 runs: a busy machine can stop one of them for seconds)
                    for (int k = 0; k < 3 && ms >= 1500; ++k) {
                        var sw = System.Diagnostics.Stopwatch.StartNew();
                        nesting = ShellNesting.Of(m);
                        ms = Math.Min(ms, sw.Elapsed.TotalMilliseconds);
                    }
                    Assert.Equal(nested || name.EndsWith("shell") ? n : 0, nesting.PairCount);
                    Assert.True(ms < 1500, $"{ms} ms for {m.TriangleCount} triangles");
                }
            }
        }

        // a cube of side 2 and the same one smaller by the wall and reversed inside it, 24 triangles, turned by 40 degrees about (1, 2, 3)
        static DMesh3 CubeShell(double wall)
        {
            DMesh3 cube(double half) { var gen = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(half, half, half)) }; gen.Generate(); return gen.MakeDMesh(); }
            DMesh3 inner = cube(1 - wall);
            inner.ReverseOrientation();
            DMesh3 m = Join(cube(1), inner);
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 40));
            Assert.True(m.IsClosed());
            return m;
        }

        // the inner part touches the outer one at a vertex they share: that vertex is on both and decides nothing
        static DMesh3 TouchingParts()
        {
            DMesh3 outer = Sphere(Vector3d.Zero, 3, 12), inner = Sphere(Vector3d.Zero, 1.2, 10);
            var m = new DMesh3();
            foreach (int v in outer.VertexIndices()) m.AppendVertex(outer.GetVertex(v));
            Vector3d pole = outer.GetVertex(outer.VertexIndices().OrderByDescending(v => outer.GetVertex(v).x).First());
            int shared = outer.VertexIndices().OrderByDescending(v => outer.GetVertex(v).x).First();
            int tip = inner.VertexIndices().OrderByDescending(v => inner.GetVertex(v).Dot(pole)).First();
            var map = inner.VertexIndices().ToDictionary(v => v, v => v == tip ? shared : m.AppendVertex(inner.GetVertex(v)));
            // (the triangles at the shared vertex first)
            foreach (int t in inner.TriangleIndices().OrderBy(t => inner.GetTriangle(t).a == tip ? 0 : 1)) {
                Index3i q = inner.GetTriangle(t);
                m.AppendTriangle(map[q.a], map[q.b], map[q.c]);
            }
            foreach (int t in outer.TriangleIndices()) m.AppendTriangle(outer.GetTriangle(t));
            Assert.Equal(outer.TriangleCount + inner.TriangleCount, m.TriangleCount);
            return m;
        }

        [Fact]
        public void PartsThatShareAVertex_AreRemeshed()
        {
            DMesh3 touching = TouchingParts(), tube = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(touching));
            Assert.Equal(1, Inside(touching));
            MeshTransforms.Translate(tube, new Vector3d(10, 0, 0));
            DMesh3 input = Join(touching, tube), m = new DMesh3(input);
            Remesher r = Checked(m, input, 0.8, true);
            RemesherSafePresetTests.Run(r, false);
            Assert.True(r.PassesRepeated > 0);
            Assert.Equal(0, r.InvertingPassesRejected);
            Assert.True(2 * m.TriangleCount < input.TriangleCount, $"{input.TriangleCount} to {m.TriangleCount}");
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
        }

        // every vertex of the inner part is one of the outer part too: the middle of a triangle decides
        [Fact]
        public void ShellNesting_AllVerticesShared()
        {
            var m = new DMesh3();
            double[][] p = { new double[] { 0, 0, 0 }, new double[] { 1, 0, 0 }, new double[] { 0, 1, 0 }, new double[] { 0, 0, 1 }, new double[] { -9, -9, -9 }, new double[] { 9, -9, -9 }, new double[] { 0, 9, -9 }, new double[] { 0, 0, 9 } };
            foreach (double[] q in p) m.AppendVertex(new Vector3d(q));
            void tet(int a, int b, int c, int d) { m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); m.AppendTriangle(c, a, d); }
            tet(0, 1, 2, 3);
            // the outer one: the large tetrahedron, joined to each of the four vertices by a thin cone from one of its faces
            int[][] faces = { new[] { 4, 6, 5 }, new[] { 4, 5, 7 }, new[] { 5, 6, 7 }, new[] { 6, 4, 7 } };
            int[] tipOf = { 0, 3, 1, 2 };
            for (int f = 0; f < 4; ++f) {
                Vector3d a = m.GetVertex(faces[f][0]), b = m.GetVertex(faces[f][1]), c = m.GetVertex(faces[f][2]), mid = (a + b + c) / 3;
                int[] ring = faces[f].Select(v => m.AppendVertex(mid + 0.5 * (m.GetVertex(v) - mid))).ToArray();
                for (int k = 0; k < 3; ++k) {
                    int l = (k + 1) % 3;
                    m.AppendTriangle(faces[f][k], faces[f][l], ring[l]); m.AppendTriangle(faces[f][k], ring[l], ring[k]);
                    m.AppendTriangle(ring[k], ring[l], tipOf[f]);
                }
            }
            Assert.Equal(2, Parts(m));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            foreach (DMesh3 r in Turned(m)) Assert.Equal(1, Inside(r));
        }

        // (at a shared vertex the ray starts on one or the other side of it, depending on the direction)
        static IEnumerable<DMesh3> Turned(DMesh3 m)
        {
            var random = new Random(11);
            for (int k = 0; k < 40; ++k) {
                var r = new DMesh3(m);
                MeshTransforms.Rotate(r, Vector3d.Zero, new Quaterniond(new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized, 360 * random.NextDouble()));
                yield return r;
            }
        }

        [Fact]
        public void ShellNesting_SharedVertex_DecidesNothing()
        {
            DMesh3 input = TouchingParts(), swapped = new DMesh3();
            foreach (int v in input.VertexIndices()) swapped.AppendVertex(input.GetVertex(v));
            int inner = Sphere(Vector3d.Zero, 1.2, 10).TriangleCount;       // (now the outer part first, and the inner one again from the shared vertex)
            foreach (int t in input.TriangleIndices().OrderBy(t => t < inner ? 1 : 0)) swapped.AppendTriangle(input.GetTriangle(t));
            foreach (DMesh3 m in Turned(input).Concat(Turned(swapped))) Assert.Equal(1, Inside(m));
        }

        // a triangle of zero area along the ray counts for nothing: a box behind another one, with such a triangle on the edge the ray runs into
        [Fact]
        public void ShellNesting_NeedleAlongTheRay()
        {
            DMesh3 box(double x) { var gen = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }; gen.Generate(); return gen.MakeDMesh(); }
            DMesh3 near = box(-1), far = box(1);
            int e = far.EdgeIndices().First(i => { Vector3d d = far.GetVertex(far.GetEdgeV(i).a) - far.GetVertex(far.GetEdgeV(i).b); return d.y == 0 && d.z == 0; });
            Index2i ev = far.GetEdgeV(e), et = far.GetEdgeT(e);
            int other = far.GetEdgeOpposingV(e).a;
            Index3i old = far.GetTriangle(et.a);
            // [a b other] becomes [a m other], [m b other], and the needle [a b m]
            far.RemoveTriangle(et.a, false);
            int mid = far.AppendVertex(0.5 * (far.GetVertex(ev.a) + far.GetVertex(ev.b)));
            int a = old.a == other ? old.b : old.b == other ? old.c : old.a, b = old.a == other ? old.c : old.b == other ? old.a : old.b;
            Assert.True(far.AppendTriangle(a, mid, other) >= 0 && far.AppendTriangle(mid, b, other) >= 0 && far.AppendTriangle(a, b, mid) >= 0);
            Assert.True(far.IsClosed());
            Vector3d line = far.GetVertex(ev.a);
            // (the first triangle of the near box starts on the line of the needle)
            var turned = new DMesh3();
            foreach (int v in near.VertexIndices()) turned.AppendVertex(near.GetVertex(v));
            int start = near.TriangleIndices().First(t => near.GetTriangle(t).array.Any(v => near.GetVertex(v).y == line.y && near.GetVertex(v).z == line.z));
            Index3i first = near.GetTriangle(start);
            while (!(near.GetVertex(first.a).y == line.y && near.GetVertex(first.a).z == line.z)) first = new Index3i(first.b, first.c, first.a);
            turned.AppendTriangle(first);
            foreach (int t in near.TriangleIndices().Where(t => t != start)) turned.AppendTriangle(near.GetTriangle(t));
            Assert.Equal(near.TriangleCount, turned.TriangleCount);
            Assert.Equal(2, Inside(Join(turned, far, Sphere(Vector3d.Zero, 5))));
        }

        // rays of ShellNesting through edges and vertices, on grids of boxes: against the boxes themselves
        [Fact]
        public void ShellNesting_RaysThroughEdgesAndVertices()
        {
            var random = new Random(5);
            for (int trial = 0; trial < 60; ++trial) {
                var boxes = new List<AxisAlignedBox3d>();
                while (boxes.Count < 8) {
                    var lo = new Vector3d(random.Next(9), random.Next(9), random.Next(9));
                    var box = new AxisAlignedBox3d(lo, lo + new Vector3d(2 * random.Next(1, 5), 2 * random.Next(1, 5), 2 * random.Next(1, 5)));
                    // apart, or strictly inside one another
                    bool within(AxisAlignedBox3d i, AxisAlignedBox3d o) => i.Min.x > o.Min.x && i.Min.y > o.Min.y && i.Min.z > o.Min.z && i.Max.x < o.Max.x && i.Max.y < o.Max.y && i.Max.z < o.Max.z;
                    bool apart(AxisAlignedBox3d i, AxisAlignedBox3d o) => i.Min.x > o.Max.x || i.Min.y > o.Max.y || i.Min.z > o.Max.z || i.Max.x < o.Min.x || i.Max.y < o.Min.y || i.Max.z < o.Min.z;
                    if (boxes.All(o => within(box, o) || within(o, box) || apart(box, o)))
                        boxes.Add(box);
                }
                DMesh3 m = Join(boxes.Select((b, i) => {
                    var gen = new GridBox3Generator { Box = new Box3d(b), EdgeVertices = 3 };
                    gen.Generate();
                    DMesh3 x = gen.MakeDMesh();
                    if (i % 2 == 1) x.ReverseOrientation();
                    return x;
                }).ToArray());
                int expected = boxes.Sum(i => boxes.Count(o => i.Min.x > o.Min.x && i.Min.y > o.Min.y && i.Min.z > o.Min.z && i.Max.x < o.Max.x && i.Max.y < o.Max.y && i.Max.z < o.Max.z));
                Assert.Equal(expected, Inside(m));
            }
        }

        // in the box of the tube, but in its hole: the ray crosses the wall inwards and outwards
        [Fact]
        public void ShellNesting_PartInTheHoleOfATube_IsNotInside()
        {
            DMesh3 tube = RemesherSafePresetTests.Tube(16, 4, 1, 0.2, 3);
            Assert.Equal(0, ShellNesting.Of(Join(tube, Sphere(new Vector3d(0, 0, 1.4), 0.3))).PairCount);
            Assert.Equal(1, ShellNesting.Of(Join(tube, Sphere(new Vector3d(0.9, 0, 1.4), 0.03))).PairCount);
            Assert.Equal(1, ShellNesting.Of(Join(tube, Sphere(new Vector3d(-0.9, 0, 1.4), 0.03), Sphere(new Vector3d(0, 0, 1.4), 0.3))).PairCount);
        }

        // an inner part that touches three faces of the outer one: both boxes start at the same place on every axis, in either order of the parts
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ShellNesting_BoxesThatStartAtTheSamePlace(bool innerFirst)
        {
            DMesh3 outer = new GridBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh();
            var inner = new DMesh3();
            int a = inner.AppendVertex(new Vector3d(1, 1.25, 1.5)), b = inner.AppendVertex(new Vector3d(0, 1, 1)), c = inner.AppendVertex(new Vector3d(1, 0, 1)), d = inner.AppendVertex(new Vector3d(1, 1, 0));
            inner.AppendTriangle(a, c, b); inner.AppendTriangle(a, b, d); inner.AppendTriangle(b, c, d); inner.AppendTriangle(c, a, d);
            DMesh3 m = innerFirst ? Join(inner, outer) : Join(outer, inner);
            Assert.Equal(1, ShellNesting.Of(m).PairCount);
        }

        // a pass that turns a thin part inside out is undone and leaves no crossing: that is no finished pass, or all later ones do nothing either
        [Fact]
        public void PassUndoneAsInverting_IsRepeatedWithTheGuard()
        {
            DMesh3 input = RemesherSafePresetTests.Tube(16, 4, 1, 0.03, 3), m = new DMesh3(input);
            Remesher used = null;
            GuardedRemeshStatus status = GuardedRemesh.Run(m, c => {
                used = new Remesher(c) { SeparateSweeps = false, KeepNarrowGaps = false, SmoothSpeedT = 0.5 };
                used.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                used.SetTargetEdgeLength(0.8);
                return used;
            }, r => { for (int k = 0; k < 20; ++k) r.BasicRemeshPass(); });
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(used.InvertingPassesRejected == 0 && used.PassesFullyGuarded > 0, $"{used.InvertingPassesRejected} undone, {used.PassesFullyGuarded} guarded");
        }

        // the caller moves the part out of the hollow between two passes: the next pass compares with that, not with the state after the pass before
        [Fact]
        public void PartMovedByTheCallerBetweenPasses_IsTheNewState()
        {
            DMesh3 m = Join(Sphere(Vector3d.Zero, 3), Sphere(Vector3d.Zero, 0.5, 4));
            int[] inner = m.VertexIndices().Where(v => m.GetVertex(v).Length < 1).ToArray();
            Remesher r = Mover(m, v => v + new Vector3d(0, 1, 0));
            r.BasicRemeshPass();
            foreach (int v in inner) m.SetVertex(v, m.GetVertex(v) + new Vector3d(10, 0, 0));
            double y = m.GetVertex(inner[0]).y;
            r.BasicRemeshPass();
            Assert.Equal(0, r.PassesRepeated + r.InvertingPassesRejected);
            Assert.Equal(y + 1, m.GetVertex(inner[0]).y, 12);
        }

        // two open sheets at a distance of 1/16 of the edge length, a folded tube wall beside a far box, a small cavity in a ball
        public static IEnumerable<object[]> Cases() => new[] { "double sheet", "tube and box", "small cavity" }.Select(c => new object[] { c });

        static DMesh3 Input(string name, out double edge)
        {
            edge = 0.8;
            DMesh3 tube = RemesherSafePresetTests.Tube(16, 4, 1, 0.05, 3);
            if (name == "double sheet") {
                // (without the two end rings the tube is two open sheets)
                foreach (int t in tube.TriangleIndices().ToArray()) {
                    Index3i v = tube.GetTriangle(t);
                    double r0 = tube.GetVertex(v.a).xy.Length, r1 = tube.GetVertex(v.b).xy.Length, r2 = tube.GetVertex(v.c).xy.Length;
                    if (Math.Max(r0, Math.Max(r1, r2)) - Math.Min(r0, Math.Min(r1, r2)) > 0.01)
                        tube.RemoveTriangle(t);
                }
                return new DMesh3(tube, true);
            }
            if (name == "tube and box") {
                var gen = new GridBox3Generator { Box = new Box3d(new Vector3d(10, 0, 0), new Vector3d(2, 2, 2)), EdgeVertices = 10 };
                gen.Generate();
                return Join(tube, gen.MakeDMesh());
            }
            return Join(Sphere(Vector3d.Zero, 2, 16), Sphere(new Vector3d(1.45, 0, 0), 0.5, 14, true));
        }

        static Remesher Checked(DMesh3 m, DMesh3 input, double edge, bool on, bool parallel = false)
        {
            var r = new Remesher(m) { MinTriangleQuality = 0.2, SeparateSweeps = false, KeepNarrowGaps = false };       // (the old order makes the crossings these cases need)
            RemesherSafePresetTests.Setup(r, input, edge, false, parallel);
            r.PreventSelfIntersections = r.CheckedPasses = on;
            return r;
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void PlantedCases_StayFreeOfCrossings_AndNested(string name)
        {
            DMesh3 input = Input(name, out double edge);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(input));
            var plain = new DMesh3(input);
            RemesherSafePresetTests.Run(Checked(plain, input, edge, false), false);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(plain), "the case must need the guard");
            var m = new DMesh3(input);
            Remesher r = Checked(m, input, edge, true);
            for (int pass = 0; pass < 20; ++pass) {
                r.BasicRemeshPass();
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
                Assert.Equal(Inside(input), Inside(m));
            }
            Assert.True(r.PassesRepeated > 0);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(input.IsClosed(), m.IsClosed());
            Assert.Equal(Parts(input), Parts(m));
            // the constraints refer to the mesh as it is
            for (int e = 0; e < m.MaxEdgeID + 1000; ++e)
                Assert.True(m.IsEdge(e) || !r.Constraints.HasEdgeConstraint(e));
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void SerialParallelAndSimilarities_GiveTheSameResult(string name)
        {
            DMesh3 input = Input(name, out double edge);
            DMesh3 run(DMesh3 inp, double e, bool parallel, out long work) {
                var m = new DMesh3(inp);
                Remesher r = Checked(m, inp, e, true, parallel);
                RemesherSafePresetTests.Run(r, false);
                work = r.GuardWork;
                return m;
            }
            DMesh3 m0 = run(input, edge, false, out long w0);
            Assert.Equal("", Invariance.Difference(m0, run(input, edge, false, out long w1)));
            Assert.Equal("", Invariance.Difference(m0, run(input, edge, true, out long w2)));
            Assert.Equal(w0, w1); Assert.Equal(w0, w2);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = run(Invariance.Transformed(input, s), s.ApplyLength(edge), false, out long w);
                if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(m0, Invariance.MappedBack(m, s)));
                    Assert.Equal(w0, w);
                }
                Assert.False(MeshRepairMetrics.HasSelfIntersections(m), s.Name);
            }
        }

        [Fact]
        public void WorkIsAFractionOfTheGuardEverywhere()
        {
            DMesh3 input = Input("tube and box", out double edge);
            Remesher part = Checked(new DMesh3(input), input, edge, true), full = Checked(new DMesh3(input), input, edge, true);
            full.CheckedPasses = false;
            RemesherSafePresetTests.Run(part, false);
            RemesherSafePresetTests.Run(full, false);
            Assert.True(part.GuardWork > 0 && 2 * part.GuardWork < full.GuardWork, $"{part.GuardWork} of {full.GuardWork}");
        }

        [Fact]
        public void Cancelled_LeavesAValidMesh_AndTheGuardOn()
        {
            DMesh3 input = Input("tube and box", out double edge);
            var m = new DMesh3(input);
            Remesher r = Checked(m, input, edge, true);
            int calls = 0;
            r.Progress = new ProgressCancel(() => ++calls > 700);
            for (int k = 0; k < 20; ++k) r.BasicRemeshPass();
            Assert.True(calls > 700);
            Assert.True(r.PreventSelfIntersections);
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }
    }
}
