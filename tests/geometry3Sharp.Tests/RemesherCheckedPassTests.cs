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
            var r = new Remesher(m) { PreventSelfIntersections = true, CheckedPasses = true, EnableSmoothing = false };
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
                var region = new Remesher.GuardRegion(m.CachedBounds, 0.1 * edge);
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

        // the region: every box that meets one of its boxes meets it, a box farther than a cell from all of them does not
        [Fact]
        public void GuardRegion_IsASupersetOfItsBoxes_ByLessThanACell()
        {
            var random = new Random(7);
            Vector3d point(double size) => size * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, 5);
            var region = new Remesher.GuardRegion(bounds, 0.25);
            Assert.False(region.Meets(bounds));
            var boxes = new List<AxisAlignedBox3d>();
            for (int i = 0; i < 12; ++i) {
                boxes.Add(new AxisAlignedBox3d(point(8), 0.8 * random.NextDouble()));
                region.Add(boxes[i]);
            }
            int met = 0, missed = 0;
            for (int i = 0; i < 20000; ++i) {
                var q = new AxisAlignedBox3d(point(12), 0.2 * random.NextDouble());
                AxisAlignedBox3d wide = q;
                wide.Expand(0.2501);
                bool any = boxes.Any(b => b.Intersects(q)), near = boxes.Any(b => b.Intersects(wide));
                bool meets = region.Meets(q);
                if (any) { met++; Assert.True(meets); }
                if (!near) { missed++; Assert.False(meets); }
            }
            Assert.True(met > 50 && missed > 1000);
        }

        [Fact]
        public void GuardRegion_BoxesBeyondItsRange_MeetEverything()
        {
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, 1);
            var region = new Remesher.GuardRegion(bounds, 1e-9);        // (cells of 2 / 512, not of the edge length)
            region.Add(new AxisAlignedBox3d(new Vector3d(0.5, 0.5, 0.5), 0.1));
            Assert.False(region.Meets(new AxisAlignedBox3d(new Vector3d(-0.5, 0, 0), 0.1)));
            region.Add(new AxisAlignedBox3d(new Vector3d(1e12, 0, 0), 0.1));
            Assert.True(region.Meets(new AxisAlignedBox3d(new Vector3d(-0.5, 0, 0), 0.1)));
            foreach (double bad in new[] { double.NaN, double.PositiveInfinity }) {
                var other = new Remesher.GuardRegion(bounds, 1);
                other.Add(new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(bad, 1, 1)));
                Assert.True(other.Meets(new AxisAlignedBox3d(new Vector3d(-0.5, 0, 0), 0.1)));
            }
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
            var r = new Remesher(m) { MinTriangleQuality = 0.2 };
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
