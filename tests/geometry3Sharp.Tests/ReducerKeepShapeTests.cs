using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Reducer.KeepShape (#4520): a count that is too small for the shape gives more triangles, not another shape </summary>
    public class ReducerKeepShapeTests
    {
        static DMesh3 Box(Vector3d centre, Vector3d half, int n)
        {
            return new GridBox3Generator { Box = new Box3d(centre, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
        }

        // a top on four legs, each part of 192 triangles
        static DMesh3 Table()
        {
            DMesh3 m = Box(new Vector3d(0, 0, 1), new Vector3d(1, 0.6, 0.05), 5);
            foreach (int x in new[] { -1, 1 })
                foreach (int y in new[] { -1, 1 })
                    MeshEditor.Append(m, Box(new Vector3d(0.9 * x, 0.5 * y, 0.45), new Vector3d(0.05, 0.05, 0.45), 5));
            return m;
        }

        // a wall of 100 bricks, each only 3 % of the wall in size: losing one is seen in the volume, not in the distance. Every other one is stored inside out if asked
        static DMesh3 Bricks(bool insideOut = false, int n = 3)
        {
            var m = new DMesh3(false);
            for (int i = 0; i < 100; ++i) {
                DMesh3 b = Box(new Vector3d(1.1 * (i % 10), 0, 1.1 * (i / 10)), new Vector3d(0.25, 0.1, 0.1), n);
                if (insideOut && i % 2 == 1)
                    b.ReverseOrientation();
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static DMesh3 Balls(int n, double radius)
        {
            var m = new DMesh3(false);
            for (int i = 0; i < 20; ++i) {
                DMesh3 b = Ball(n);
                MeshTransforms.Scale(b, radius);
                MeshTransforms.Translate(b, new Vector3d(i % 10, 0, i / 10));
                MeshEditor.Append(m, b);
            }
            return m;
        }

        static DMesh3 Ball(int n = 12) { return new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = n }.Generate().MakeDMesh(); }

        // a ball with a long thin horn
        static DMesh3 Horned(int n)
        {
            DMesh3 m = Ball(n);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                if (p.z > 0.97)
                    m.SetVertex(v, p + new Vector3d(0, 0, 60 * (p.z - 0.97)));
            }
            return m;
        }

        // (the full distance both ways, not the points that the Reducer looks at)
        static void SameShape(DMesh3 input, DMesh3 result)
        {
            Assert.Equal(input.IsClosed(), result.IsClosed());
            Assert.True(result.CheckValidity());
            double size = input.GetBounds().DiagonalLength;
            var h = new MeshHausdorffDistance(input, result) { Tolerance = 1e-3 * size };
            h.Compute();
            Assert.InRange(h.UpperBound / size, 0, 0.0225);
            if (input.IsClosed())
                Assert.InRange(SimplifiedShape.VolumeOfParts(result) / SimplifiedShape.VolumeOfParts(input), 0.95, 1.05);
        }

        static void SameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.Vertices(), b.Vertices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            Assert.Equal(a.Triangles(), b.Triangles());
        }

        static DMesh3 Reduced(DMesh3 input, int count, bool keepShape = true)
        {
            var m = new DMesh3(input);
            new Reducer(m) { KeepShape = keepShape }.ReduceToTriangleCount(count);
            return m;
        }

        // (only what the base library has too)
        [Fact]
        public void Simplify_TableKeepsItsLegs()
        {
            GeometryResult<DMesh3> r = MeshOps.Simplify(Table(), new SolidSimplifyFacadeOptions { TargetTriangleCount = 24 });
            Assert.True(r.IsSuccess, r.Error);
            SameShape(Table(), r.Value);
            Assert.Contains(r.Warnings, w => w.Contains("24 was not reached"));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void CountTooSmall_KeepsTheShape(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            foreach (DMesh3 start in new[] { Table(), Bricks(), Horned(12) }) {
                int count = start.TriangleCount / 40;
                DMesh3 expected = Reduced(start, count), input = Invariance.Transformed(start, s), m = new DMesh3(input);
                var r = new Reducer(m);
                r.ReduceToTriangleCount(count);
                Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
                Assert.False(r.TargetReached);
                Assert.Contains("too small for the shape", r.ShapeWarning);
                SameShape(input, m);
                Assert.True(m.TriangleCount <= 0.75 * start.TriangleCount, $"{m.TriangleCount} of {start.TriangleCount}");
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(expected, Invariance.MappedBack(m, s)));
            }
        }

        // the same far outside the usual sizes
        [Theory]
        [InlineData(100)]
        [InlineData(-100)]
        public void PowersOfTwo_SameResult(int k)
        {
            DMesh3 start = Table(), expected = Reduced(start, 24), m = Table();
            MeshTransforms.Scale(m, Math.Pow(2, k));
            new Reducer(m).ReduceToTriangleCount(24);
            MeshTransforms.Scale(m, Math.Pow(2, -k));
            SameMesh(expected, m);
        }

        [Fact]
        public void KeepShapeOff_TheCountComesFirst()
        {
            DMesh3 start = Table(), m = new DMesh3(start);
            var r = new Reducer(m) { KeepShape = false };
            r.ReduceToTriangleCount(24);
            Assert.True(r.TargetReached);
            Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            Assert.Null(r.ShapeWarning);
            GeometryResult<DMesh3> f = MeshOps.Simplify(start, new SolidSimplifyFacadeOptions { TargetTriangleCount = 24, KeepShape = false });
            Assert.True(f.Value.TriangleCount <= 24);
            Assert.Contains(f.Warnings, w => w.Contains("lost their shape"));
        }

        // a count that the shape allows: not one bit changes
        [Fact]
        public void ShapeKept_IsTheResultWithoutTheCheck()
        {
            foreach (DMesh3 start in new[] { Ball(), Table(), Horned(12) }) {
                var m = new DMesh3(start);
                var r = new Reducer(m);
                r.ReduceToTriangleCount(start.TriangleCount * 2 / 5);
                Assert.Equal(ReducerShapeStatus.Kept, r.ShapeStatus);
                Assert.Null(r.ShapeWarning);
                Assert.True(r.TargetReached);
                SameMesh(Reduced(start, start.TriangleCount * 2 / 5, false), m);
            }
        }

        // the first result spends its triangles on the wrong places: the second has the shape with as few
        [Fact]
        public void CountCanBeReached_ShapeAndCount()
        {
            DMesh3 start = Table(), m = new DMesh3(start);
            int count = 72;
            Assert.NotNull(SimplifiedShape.Warning(start, Reduced(start, 24, false)));
            var r = new Reducer(m);
            r.ReduceToTriangleCount(count);
            Assert.True(r.TargetReached);
            Assert.Null(r.ShapeWarning);
            SameShape(start, m);
        }

        // no distance above 2 %, but half of the volume gone
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void VolumeLost_IsSeenAndKept(bool insideOut)
        {
            DMesh3 start = Bricks(insideOut), lost = Reduced(start, 400, false), m = new DMesh3(start);
            Assert.True(SimplifiedShape.DistanceFound(start, lost) < 0.02 * start.GetBounds().DiagonalLength);
            Assert.True(SimplifiedShape.VolumeOfParts(lost) < 0.8 * SimplifiedShape.VolumeOfParts(start));
            Assert.Contains("smaller than that of the input", SimplifiedShape.Warning(start, lost));
            var r = new Reducer(m);
            r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameShape(start, m);
            Assert.Equal(1, r.RepeatTries);     // (the volume is held by its own guard, not by a smaller distance)
            Assert.True(m.TriangleCount < start.TriangleCount, "the volume that may go is not used");
            // (stored inside out or not: the same work)
            Assert.Equal(Reduced(Bricks(), 400).TriangleCount, m.TriangleCount);
        }

        [Fact]
        public void VertexCount_KeepsTheShape()
        {
            DMesh3 m = Table();
            var r = new Reducer(m);
            r.ReduceToVertexCount(20);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.False(r.TargetReached);
            SameShape(Table(), m);
        }

        [Fact]
        public void SecondReductionOnOneInstance_IsLikeAFreshOne()
        {
            DMesh3 m = Table();
            var r = new Reducer(m);
            r.ReduceToTriangleCount(24);
            Assert.False(r.HasDeviationReference);
            Assert.False(r.DeviationIsTwoSided);
            Assert.Equal(0, r.MaxDeviation);
            Assert.Null(r.MaxDeviationTwoSidedAsked);
            DMesh3 first = new DMesh3(m);
            m.Copy(Table());
            r.ReduceToTriangleCount(24);
            SameMesh(first, m);
            m.Copy(Bricks());
            r.ReduceToTriangleCount(400);
            SameMesh(Reduced(Bricks(), 400), m);
            // the caller's own limit afterwards
            DMesh3 plain = Table();
            new Reducer(plain) { MaxDeviation = 0.02 }.ReduceToTriangleCount(24);
            m.Copy(Table());
            r.MaxDeviation = 0.02;
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            Assert.True(r.DeviationIsTwoSided);
            SameMesh(plain, m);
        }

        // the caller's reference and its false for the second direction are used by none of the repeats, and are there afterwards
        [Fact]
        public void SettingsOfTheCaller_AreGivenBack()
        {
            DMesh3 m = Table();
            var r = new Reducer(m) { MaxDeviationTwoSided = false };
            r.SetDeviationReference(Ball());
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameMesh(Reduced(Table(), 24), m);
            Assert.True(r.HasDeviationReference);
            Assert.False(r.MaxDeviationTwoSidedAsked);
            Assert.Equal(0, r.MaxDeviation);
        }

        [Fact]
        public void Constraints_HoldInTheRepeat()
        {
            DMesh3 m = Table();
            var cons = new MeshConstraints();
            int[] pinned = m.VertexIndices().Where(v => v % 25 == 0).ToArray();
            foreach (int v in pinned)
                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            var r = new Reducer(m);
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            foreach (int v in pinned) {
                Assert.True(m.IsVertex(v));
                Assert.Equal(Table().GetVertex(v), m.GetVertex(v));
                Assert.True(cons.GetVertexConstraint(v).Fixed);
            }
            SameShape(Table(), m);
        }

        // a cancel at any time leaves a whole mesh; one in the repeat leaves the finished first result
        [Fact]
        public void Cancel_LeavesTheFirstResult()
        {
            DMesh3 lost = Reduced(Table(), 24, false);
            int polls = 0;
            new Reducer(Table()) { KeepShape = false, Progress = new ProgressCancel(() => { ++polls; return false; }) }.ReduceToTriangleCount(24);
            int all = 0;
            new Reducer(Table()) { Progress = new ProgressCancel(() => { ++all; return false; }) }.ReduceToTriangleCount(24);
            Assert.True(all > polls + 100, $"{all}, {polls}");
            int firsts = 0;
            for (int at = polls + 1; at < all; at += Math.Max(1, (all - polls) / 25)) {
                DMesh3 m = Table();
                int n = 0;
                var r = new Reducer(m) { Progress = new ProgressCancel(() => ++n >= at) };
                r.ReduceToTriangleCount(24);
                Assert.True(m.CheckValidity());
                Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
                Assert.Null(r.ShapeWarning);
                Assert.Equal(0, r.MaxDeviation);
                SameMesh(lost, m);
                ++firsts;
            }
            Assert.True(firsts > 20);
        }

        // a large mesh: the repeat starts from a mesh that was reduced without the limit, as long as that one is close to the input
        [Fact]
        public void HeadStart_SameShapeFewerSteps()
        {
            DMesh3 start = Horned(40);
            DMesh3 At(int headStart, out int from)
            {
                var m = new DMesh3(start);
                var r = new Reducer(m) { HeadStartTriangles = headStart };
                r.ReduceToTriangleCount(20);
                Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
                from = r.RepeatStartTriangles;
                SameShape(start, m);
                return m;
            }
            DMesh3 full = At(int.MaxValue, out int all), quick = At(2000, out int few), tooFar = At(60, out int again);
            Assert.Equal(start.TriangleCount, all);
            Assert.InRange(few, 1900, 2000);
            Assert.InRange(quick.TriangleCount, 0.5 * full.TriangleCount, 1.5 * full.TriangleCount);
            Assert.Equal(all, again);
            SameMesh(full, tooFar);

            // the start is the plain reduction, and the rest keeps to what is left of the limit
            start.RemoveTriangle(start.TriangleIndices().First(t => start.GetTriCentroid(t).z < -0.9));      // (open: no guard for the volume)
            DMesh3 m1 = new DMesh3(start), m2 = new DMesh3(start);
            var r = new Reducer(m1) { HeadStartTriangles = 2000, ErrorSamples = 0 };
            r.ReduceToTriangleCount(20);
            var first = new Reducer(m2) { KeepShape = false, ErrorSamples = 0 };
            first.ReduceToTriangleCount(2000);
            double near = SimplifiedShape.DistanceFound(start, m2), limit = 0.02 * start.GetBounds().DiagonalLength;
            Assert.True(near > 0);
            Assert.Equal(limit - near, r.RepeatLimit, 12);
            var second = new Reducer(m2) { MaxDeviation = r.RepeatLimit, ErrorSamples = 0 };
            second.ReduceToTriangleCount(20);
            SameMesh(m2, m1);
            Assert.Equal(first.LargestErrorEstimate + second.LargestErrorEstimate, r.LargestErrorEstimate, 12);
        }

        // the same with everything that the start has to pass on: fixed vertices, the volume that is gone already, the count of vertices, the error
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void HeadStart_PassesOnWhatItDid(bool vertexCount)
        {
            DMesh3 start = Bricks(false, 9), m = new DMesh3(start);
            var cons = new MeshConstraints();
            int[] pinned = m.VertexIndices().Where(v => v % 997 == 0).ToArray();
            foreach (int v in pinned)
                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            var r = new Reducer(m) { HeadStartTriangles = 2400 };
            r.SetExternalConstraints(cons);
            if (vertexCount)
                r.ReduceToVertexCount(200);
            else
                r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.False(r.TargetReached);
            Assert.InRange(r.RepeatStartTriangles, 1200, 2400);
            SameShape(start, m);
            foreach (int v in pinned) {
                Assert.Equal(start.GetVertex(v), m.GetVertex(v));
                Assert.True(cons.GetVertexConstraint(v).Fixed);
            }
            Assert.True(r.LargestErrorEstimate < 0.03 * start.GetBounds().DiagonalLength);
        }

        // small balls: the start has lost a little of the volume, and the rest may lose only what is left
        [Fact]
        public void HeadStart_CountsTheVolumeThatIsGone()
        {
            DMesh3 start = Balls(14, 0.3), m = new DMesh3(start);
            var r = new Reducer(m) { HeadStartTriangles = start.TriangleCount / 2 };
            r.ReduceToTriangleCount(100);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.True(r.RepeatStartTriangles <= start.TriangleCount / 2);
            Assert.Equal(1, r.RepeatTries);
            SameShape(start, m);
        }

        // near in the distance, but too much of the volume is gone: no head start
        [Fact]
        public void HeadStart_NotFromAMeshThatLostTheVolume()
        {
            DMesh3 start = Balls(8, 0.1), m = new DMesh3(start), there = Reduced(start, 800, false);
            Assert.True(SimplifiedShape.DistanceFound(start, there) < 0.004 * start.GetBounds().DiagonalLength);
            Assert.True(SimplifiedShape.VolumeOfParts(there) < 0.95 * SimplifiedShape.VolumeOfParts(start));
            var r = new Reducer(m) { HeadStartTriangles = 800 };
            r.ReduceToTriangleCount(100);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(start.TriangleCount, r.RepeatStartTriangles);
            Assert.Equal(1, r.RepeatTries);
            SameShape(start, m);
        }

        // a constraint that went with its edge in the first reduction is there again in the repeat
        [Theory]
        [InlineData(int.MaxValue)]
        [InlineData(400)]       // (with a head start)
        public void EdgeConstraints_AreThereAgainInTheRepeat(int headStart)
        {
            DMesh3 m = Table(), first = Table();
            int[] line = m.EdgeIndices().Where(e => e % 7 == 0).ToArray();
            MeshConstraints Constrained()
            {
                var c = new MeshConstraints();
                foreach (int e in line)
                    c.SetOrUpdateEdgeConstraint(e, EdgeConstraint.NoFlips);
                return c;
            }
            var before = new Reducer(first) { KeepShape = false };
            before.SetExternalConstraints(Constrained());
            before.ReduceToTriangleCount(24);
            MeshConstraints cons = Constrained();
            var r = new Reducer(m) { HeadStartTriangles = headStart };
            r.SetExternalConstraints(cons);
            r.ReduceToTriangleCount(24);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(headStart == 400, r.RepeatStartTriangles < 480);
            int back = line.Count(e => m.IsEdge(e) && first.IsEdge(e) == false);
            Assert.True(back > 0, $"{back} of {line.Count(m.IsEdge)}, {first.TriangleCount} to {m.TriangleCount}");
            Assert.All(line, e => Assert.True(cons.HasEdgeConstraint(e) == m.IsEdge(e), $"{e}"));
        }

        // the log of the collapses is that of one run on the caller's mesh: no head start then
        [Fact]
        public void HeadStart_NotWithALogOfTheCollapses()
        {
            DMesh3 start = Horned(40), m = new DMesh3(start);
            var r = new Reducer(m) { HeadStartTriangles = 2000, RecordCollapseLog = true };
            r.ReduceToTriangleCount(20);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            Assert.Equal(start.TriangleCount, r.RepeatStartTriangles);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void OtherReductions_AreNotTouched(int which)
        {
            DMesh3 a = Table(), b = Table();
            foreach (DMesh3 m in new[] { a, b }) {
                var r = new Reducer(m) { KeepShape = m == a };
                if (which == 0) { r.MaxDeviation = 1; r.ReduceToTriangleCount(24); }
                if (which == 1) { r.SetProjectionTarget(new MeshProjectionTarget(Ball(), new DMeshAABBTree3(Ball(), true))); r.ReduceToTriangleCount(24); }
                if (which == 4) {
                    var cons = new MeshConstraints();
                    cons.SetOrUpdateVertexConstraint(0, new VertexConstraint(new MeshProjectionTarget(Ball(), new DMeshAABBTree3(Ball(), true))));
                    r.SetExternalConstraints(cons);
                    r.ReduceToTriangleCount(24);
                }
                if (which == 2) r.ReduceToEdgeLength(1);
                if (which == 3) r.ReduceToMaxQuadricError(0.1);
                Assert.Equal(ReducerShapeStatus.NotChecked, r.ShapeStatus);
            }
            SameMesh(a, b);
        }

        // a sheet with two sides has no volume that could be lost
        [Fact]
        public void SheetWithTwoSides_IsJudgedByTheDistance()
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(1, 1, 1e-6), 9), start = new DMesh3(m);
            Assert.Equal(0, new SimplifiedShape(start).Volume);
            var r = new Reducer(m);
            r.ReduceToTriangleCount(12);
            Assert.Equal(ReducerShapeStatus.Kept, r.ShapeStatus);
        }

        // PairCoincidentVertices: a twin edge goes with its edge. There the volume has no guard of its own, and the limits are halved
        [Fact]
        public void PairedVertices_KeepTheShapeToo()
        {
            DMesh3 start = Bricks(), m = new DMesh3(start);
            var r = new Reducer(m) { PairCoincidentVertices = true };
            r.ReduceToTriangleCount(400);
            Assert.Equal(ReducerShapeStatus.KeptByRepeat, r.ShapeStatus);
            SameShape(start, m);

            // (the last try is a reduction of its own: nothing of the tries before is left)
            Assert.True(r.RepeatTries > 1);
            DMesh3 alone = new DMesh3(start);
            new Reducer(alone) { PairCoincidentVertices = true, MaxDeviation = r.RepeatLimit }.ReduceToTriangleCount(400);
            SameMesh(alone, m);
        }
    }
}
