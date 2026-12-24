using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Check = gs.SolidBooleanPipeline.ResultCheck;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary> The check of a repaired operation where the solid is small in the box of the inputs (#1786): once more, with points only where the solid can be </summary>
    public class SolidBooleanPipelineResultCheckCellsTests
    {
        static DMesh3 Ball(Vector3d centre, double radius = 1)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 12 }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            MeshTransforms.Translate(m, centre);
            return m;
        }
        static DMesh3 Exact(DMesh3 a, DMesh3 b, Ops op)
        {
            var e = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op);
            Assert.True(e.Compute(), e.Error);
            return e.Result;
        }
        static Check Run(DMesh3 a, DMesh3 b, Ops op, DMesh3 result, bool refine = true, bool serial = false)
            => Check.Run(new List<DMesh3> { a, b }, op, result, 0.01, CancellationToken.None, serial, refine: refine);
        // two balls that overlap in a thin lens (gap below 0) or not at all, along the diagonal: their boxes have a large common part
        static DMesh3 Other(double gap) => Ball((2 + gap) / Math.Sqrt(3) * new Vector3d(1, 1, 1));
        static string All(Check c) => string.Join(" ", c.Solid, c.Wrong, c.FileSolid, c.FileWrong, c.FileAny, c.FileClear, c.ClearSolid, c.ClearWrong, c.ClearInsideOut, c.NothingByBoxes, c.LostParts);

        [Fact]
        public void AThinIntersection_IsDecided_AndAFaultInItIsSeen()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(-0.03), lens = Exact(a, b, Ops.Intersection);
            Assert.True(Invariance.Volume(lens) > 0);
            Assert.False(Run(a, b, Ops.Intersection, lens, false).Decides(0.01));       // (without the cells the points are too few)
            Check c = Run(a, b, Ops.Intersection, lens);
            Assert.True(c.Decides(0.01) && !c.Exceeds(0.01), All(c));
            Assert.Equal(0, c.Wrong);
            Assert.True(c.Solid > 900);
            // 3 % of it are missing, or it is gone
            Vector3d n = new Vector3d(1, 1, 1).Normalized, side = n.Cross(Vector3d.AxisZ).Normalized;
            DMesh3 cut = new DMesh3(lens);
            var plane = new MeshPlaneCut(cut, cut.CachedBounds.Center + 0.6 * MaxAlong(cut, side) * side, side);
            Assert.True(plane.Cut());
            plane.FillHoles();
            double missing = 1 - Invariance.Volume(cut) / Invariance.Volume(lens);
            Assert.InRange(missing, 0.02, 0.2);
            Assert.True(Run(a, b, Ops.Intersection, cut).Exceeds(0.01));
            Assert.True(Run(a, b, Ops.Intersection, new DMesh3()).Exceeds(0.01));
        }
        static double MaxAlong(DMesh3 m, Vector3d d) => m.Vertices().Max(v => (v - m.CachedBounds.Center).Dot(d));

        [Fact]
        public void BallsThatDoNotMeet_HaveNoIntersection()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(0.05);
            Assert.False(Run(a, b, Ops.Intersection, new DMesh3(), false).Decides(0.01));
            Check c = Run(a, b, Ops.Intersection, new DMesh3());
            Assert.True(c.NothingByBoxes && c.Decides(0.01) && !c.Exceeds(0.01));
            Assert.Equal(0, c.Share);
            // a result where there should be none
            Assert.True(Run(a, b, Ops.Intersection, Ball(new Vector3d(0.6, 0.6, 0.6), 0.02)).Exceeds(0.01));
        }

        // the same counts in every frame of 2^k, the same answer in all, and in parallel as in turn
        [Fact]
        public void EveryFrame_AndSerial_GiveTheSame()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(-0.03), lens = Exact(a, b, Ops.Intersection);
            string first = All(Run(a, b, Ops.Intersection, lens));
            Assert.Equal(first, All(Run(a, b, Ops.Intersection, lens, true, true)));
            foreach (Similarity s in Similarity.All()) {
                Check c = Run(Invariance.Transformed(a, s), Invariance.Transformed(b, s), Ops.Intersection, Invariance.Transformed(lens, s));
                Assert.True(c.Decides(0.01) && !c.Exceeds(0.01), s + " " + All(c));
                if (s.IsExact)
                    Assert.Equal(first, All(c));
            }
        }

        // where the first points decide nothing changes; a cancel gives no check
        [Fact]
        public void WhereThePointsDecide_TheCellsAreNotAsked()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(-0.6);
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                DMesh3 r = Exact(a, b, op);
                Assert.Equal(All(Run(a, b, op, r, false)), All(Run(a, b, op, r)));
            }
            Assert.Null(Check.Run(new List<DMesh3> { a, b }, Ops.Intersection, new DMesh3(), 0.01, new CancellationToken(true), refine: true));
        }

        // no point of the solid of any operation, or of its result, lies outside the cells, and they are close to it
        [Theory]
        [InlineData(-0.1)] [InlineData(-0.6)] [InlineData(-1.6)]    // (the last: most of the first input lies in the tool of the Difference)
        public void TheCells_HoldTheWholeSolid(double gap)
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(gap), extra = Ball(new Vector3d(-0.5, 1.2, 0.3), 0.1);
            Func<DMesh3, Check.Cells.Body> body = m => {
                var w = new Check.WindingNumber(m);
                return new Check.Cells.Body { Mesh = m, At = p => Check.Cells.KindOf(w.At(p, true), 0) };
            };
            var region = new List<AxisAlignedBox3d> { a.CachedBounds, b.CachedBounds, extra.CachedBounds };
            var bodies = new List<Check.Cells.Body> { body(a), body(b), body(extra) };
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                Check.Cells cells = Check.Cells.Of(bodies, op, region, CancellationToken.None, false);
                var at = new HashSet<Vector3d>(cells.Corners);
                Assert.Equal(at.Count, cells.Corners.Count);
                Assert.InRange(cells.Corners.Count, 100, 8 * Check.Cells.EnoughCells);
                DMesh3 solid = Exact(a, b, op);
                var tree = new DMeshAABBTree3(solid, true);
                var rnd = new Random(7);
                AxisAlignedBox3d box = solid.CachedBounds;
                int inside = 0;
                for (int i = 0; i < 4000; ++i) {
                    var p = new Vector3d(box.Min.x + rnd.NextDouble() * box.Width, box.Min.y + rnd.NextDouble() * box.Height, box.Min.z + rnd.NextDouble() * box.Depth);
                    if (Math.Abs(tree.WindingNumber(p)) < 0.5)
                        continue;
                    ++inside;
                    Assert.True(Held(cells, p), op + " " + p);
                }
                Assert.True(inside > 50, op + " " + inside);
                Assert.All(extra.Vertices(), v => Assert.True(Held(cells, v), "result"));
                double volume = Invariance.Volume(solid) + Invariance.Volume(extra), size = cells.Size;
                Assert.InRange(cells.Corners.Count * size * size * size, volume, 3 * volume);
            }
        }

        // what nobody can say of an open input stays in: the second ball is held also where the first one's winding number is not clear and reads as outside
        [Fact]
        public void TheCells_KeepWhatIsNotClear()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(-0.1);
            Func<DMesh3, bool, Check.Cells.Body> body = (m, clear) => {
                var w = new Check.WindingNumber(m);
                return new Check.Cells.Body { Mesh = m, At = p => clear ? Check.Cells.KindOf(w.At(p, true), 0) : Check.Cells.Kind.Unclear };
            };
            var region = new List<AxisAlignedBox3d> { a.CachedBounds, b.CachedBounds };
            foreach (bool clear in new[] { true, false }) {
                Check.Cells cells = Check.Cells.Of(new List<Check.Cells.Body> { body(a, clear), body(b, true), body(new DMesh3(), true) }, Ops.Intersection, region, CancellationToken.None, false);
                Assert.Equal(!clear, Held(cells, b.CachedBounds.Center));
            }
        }

        // the winding number of a file with many open edges takes nearly all of the time (#1786, 47 s on a real pair): asked once for a cube, not for one that is out already, and no
        // halving is done and thrown away
        [Fact]
        public void TheCells_AskFewPoints()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Subdivided(Other(-0.03));
            var asked = new int[3];
            var bodies = new List<Check.Cells.Body>();
            foreach (DMesh3 m in new[] { b, a, new DMesh3() }) {
                var w = new Check.WindingNumber(m);
                int i = bodies.Count;
                bodies.Add(new Check.Cells.Body { Mesh = m, At = p => { Interlocked.Increment(ref asked[i]); return Check.Cells.KindOf(w.At(p, true), 0); } });
            }
            Check.Cells cells = Check.Cells.Of(bodies, Ops.Intersection, new List<AxisAlignedBox3d> { a.CachedBounds, b.CachedBounds }, CancellationToken.None, false);
            Assert.InRange(cells.Corners.Count, Check.Cells.EnoughCells, 8 * Check.Cells.EnoughCells);
            string counts = cells.Corners.Count + " cubes, asked " + string.Join(" ", asked);
            // (the ball with more triangles is asked last: only for cubes that the other one does not rule out)
            Assert.True(asked[0] + asked[1] < cells.Corners.Count, counts);
            Assert.True(asked[0] < 0.95 * asked[1], counts);
        }

        // a first set that cannot decide even with all points ends early, and the cells give a second one. One with enough points in the solid goes on to the last, and that is all
        [Fact]
        public void TooFewPointsInTheSolid_EndTheFirstSet_EnoughOfThemAreAllThereIs()
        {
            DMesh3 a = Ball(Vector3d.Zero), b = Other(-0.03), lens = Exact(a, b, Ops.Intersection);
            Check few = Run(a, b, Ops.Intersection, lens);
            Assert.True(few.Decides(0.01));
            Assert.InRange(few.Sampled, Check.FirstSamples + 1, Check.MaxSamples);
            Assert.Equal(Check.MaxSamples, Run(a, b, Ops.Intersection, lens, false).Sampled);
            // (a cap of 1 % of the ball is missing: the share is too near to the limit for any number of points)
            DMesh3 cut = WithoutACap(a);
            Check near = Run(a, Ball(new Vector3d(5, 0, 0)), Ops.Difference, cut);
            Assert.Equal(Check.MaxSamples, near.Sampled);
            Assert.True(near.Solid > Check.FirstSamples, All(near));
            // (the same ball beside a much larger one that is taken away: some points hit it, not enough. The cells give more)
            DMesh3 large = Ball(Vector3d.Zero);
            MeshTransforms.Scale(large, 2);
            MeshTransforms.Translate(large, new Vector3d(0, 0, 3.5));
            DMesh3 both = new DMesh3(large);
            new MeshEditor(both).AppendMesh(a);
            Check small = Run(both, large, Ops.Difference, cut);
            Assert.True(small.Sampled > Check.MaxSamples, small.Sampled + " points");
            Assert.True(small.Solid > 1.5 * Run(both, large, Ops.Difference, cut, false).Solid, All(small) + " / " + All(Run(both, large, Ops.Difference, cut, false)));
        }

        // the second set counts anew: its counts are those of its own points, although the first set had some in the solid
        [Fact]
        public void TheSecondSet_DoesNotAddToTheFirst()
        {
            DMesh3 a = Ball(Vector3d.Zero), large = Ball(Vector3d.Zero), cut = WithoutACap(a);
            MeshTransforms.Scale(large, 2);
            MeshTransforms.Translate(large, new Vector3d(0, 0, 3.5));
            DMesh3 both = new DMesh3(large);
            new MeshEditor(both).AppendMesh(a);
            Assert.True(Run(both, large, Ops.Difference, cut, false).Solid > 1000);
            Check c = Run(both, large, Ops.Difference, cut);
            var region = new List<AxisAlignedBox3d>();
            Check.AddBoxes(both, region);
            Check.AddBoxes(cut, region);
            var at = new List<Check.WindingNumber> { new Check.WindingNumber(both), new Check.WindingNumber(large), new Check.WindingNumber(cut) };
            Check.Cells cells = Check.Cells.Of(new List<DMesh3> { both, large, cut }.Select((m, i) => new Check.Cells.Body { Mesh = m, At = p => Check.Cells.KindOf(at[i].At(p, true), 0) }).ToList(),
                Ops.Difference, region, CancellationToken.None, false);
            var rnd = new Random(1);
            int solid = 0;
            for (int k = c.Sampled - Check.MaxSamples; k > 0; --k) {
                Vector3d p = cells.Next(rnd);
                solid += Math.Abs(at[0].At(p)) >= 0.5 && Math.Abs(at[1].At(p)) < 0.5 ? 1 : 0;
            }
            Assert.Equal(solid, c.Solid);
        }

        static DMesh3 WithoutACap(DMesh3 ball)
        {
            DMesh3 cut = new DMesh3(ball);
            var plane = new MeshPlaneCut(cut, new Vector3d(0, 0, 0.88), Vector3d.AxisZ);
            Assert.True(plane.Cut());
            plane.FillHoles();
            double missing = 1 - Invariance.Volume(cut) / Invariance.Volume(ball);
            Assert.True(missing > 0.0095 && missing < 0.0105, missing.ToString());
            return cut;
        }

        [Theory]
        [InlineData(0, 0, Check.Cells.Kind.Empty)] [InlineData(1, 0, Check.Cells.Kind.Solid)] [InlineData(-1.1, 0, Check.Cells.Kind.Solid)] [InlineData(0, 1, Check.Cells.Kind.Solid)]
        [InlineData(0.3, 0, Check.Cells.Kind.Unclear)] [InlineData(0, 0.3, Check.Cells.Kind.Unclear)] [InlineData(1, 0.7, Check.Cells.Kind.Unclear)]
        internal void ACube_IsSolidByOneReading_AndUnclearByOneDoubt(double read, double given, Check.Cells.Kind kind) => Assert.Equal(kind, Check.Cells.KindOf(read, given));

        static DMesh3 Subdivided(DMesh3 m)
        {
            foreach (int e in m.EdgeIndices().Take(20).ToArray())
                m.SplitEdge(e, out _);
            return m;
        }
        static bool Held(Check.Cells cells, Vector3d p)
        {
            const double e = 1e-12;
            return cells.Corners.Exists(c => p.x >= c.x - e && p.y >= c.y - e && p.z >= c.z - e && p.x <= c.x + cells.Size + e && p.y <= c.y + cells.Size + e && p.z <= c.z + cells.Size + e);
        }
    }
}
