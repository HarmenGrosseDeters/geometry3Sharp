using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Reducer.CheckSelfIntersections (#2229): the plain result where it has no new crossing, else the guarded one bit for bit </summary>
    public class ReducerSelfIntersectionCheckTests
    {
        const string RepeatStage = "repeat with the self-intersection guard";

        static DMesh3 Sphere(int edgeVertices, double radius)
        {
            var gen = new Sphere3Generator_NormalizedCube { EdgeVertices = edgeVertices, Radius = radius };
            return new DMesh3(gen.Generate().MakeDMesh(), false, MeshComponents.None);
        }

        // two walls closer than the sag of a coarse facet: reduced without the guard, they cross
        static DMesh3 ThinShell()
        {
            DMesh3 m = Sphere(14, 1);
            DMesh3 inner = Sphere(9, 0.99);
            inner.ReverseOrientation();
            MeshEditor.Append(m, inner);
            return m;
        }

        // two loose triangles that cross each other, away from the rest: no collapse removes their crossing
        static DMesh3 WithCrossing(DMesh3 m)
        {
            void Add(Vector3d a, Vector3d b, Vector3d c) => m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            Add(new Vector3d(3, -1, 0), new Vector3d(5, -1, 0), new Vector3d(4, 1, 0));
            Add(new Vector3d(4, 0, -1), new Vector3d(4, 0, 1), new Vector3d(4, -2, 0));
            return m;
        }

        static (DMesh3, Reducer) Reduce(DMesh3 input, int triangles, System.Action<Reducer> configure = null)
        {
            var m = new DMesh3(input);
            var r = new Reducer(m);
            configure?.Invoke(r);
            r.ReduceToTriangleCount(triangles);
            return (m, r);
        }

        // the stages a reduction reports
        class Stages : System.IProgress<OperationProgress>
        {
            public readonly List<string> Names = new List<string>();
            public void Report(OperationProgress p) => Names.Add(p.Stage);
        }

        static DMesh3 Plain(DMesh3 input, int triangles) => Reduce(input, triangles, r => r.CheckSelfIntersections = false).Item1;
        static DMesh3 Guarded(DMesh3 input, int triangles) => Reduce(input, triangles, r => r.PreventSelfIntersections = true).Item1;

        [Fact]
        public void ACleanResultIsThePlainOne()
        {
            DMesh3 input = Sphere(12, 1);
            var (m, r) = Reduce(input, 200);
            Assert.True(r.CheckSelfIntersections);
            Assert.Equal(ReducerCheckStatus.Clean, r.CheckStatus);
            Assert.Equal(0, r.CrossingPairsLeft);
            Assert.False(r.PreventSelfIntersections);
            Assert.Equal("", Invariance.Difference(Plain(input, 200), m));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Crossings_AreReducedAgainWithTheGuard(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 input = Invariance.Transformed(ThinShell(), sim);
            int target = input.TriangleCount / 6;
            Assert.True(MeshRepairMetrics.SelfIntersections(Plain(input, target)) > 0);
            var stages = new Stages();
            var (m, r) = Reduce(input, target, x => x.Progress = ProgressCancel.FromProgress(stages));
            Assert.Single(stages.Names.FindAll(n => n == RepeatStage));
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.False(r.PreventSelfIntersections);
            Assert.Equal("", Invariance.Difference(Guarded(input, target), m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            // (the estimate is that of the second reduction, not the larger one of both)
            var guarded = new Reducer(new DMesh3(input)) { PreventSelfIntersections = true };
            guarded.ReduceToTriangleCount(target);
            Assert.Equal((guarded.LargestErrorEstimate, guarded.TargetReached), (r.LargestErrorEstimate, r.TargetReached));
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(Reduce(ThinShell(), target).Item1, Invariance.MappedBack(m, sim)));
        }

        [Fact]
        public void CrossingsOfTheInput_AreReportedWithoutARepeat()
        {
            DMesh3 input = WithCrossing(Sphere(12, 1));
            var stages = new Stages();
            var (m, r) = Reduce(input, 200, x => x.Progress = ProgressCancel.FromProgress(stages));
            Assert.DoesNotContain(RepeatStage, stages.Names);
            Assert.Equal(ReducerCheckStatus.CrossingsLeft, r.CheckStatus);
            Assert.Equal(MeshRepairMetrics.SelfIntersections(input), r.CrossingPairsLeft);
            Assert.Equal("", Invariance.Difference(Plain(input, 200), m));
        }

        [Fact]
        public void NewCrossingsBesideOldOnes_AreReducedAgain_AndTheOldOnesReported()
        {
            DMesh3 input = WithCrossing(ThinShell());
            int target = input.TriangleCount / 6;
            var (m, r) = Reduce(input, target);
            Assert.Equal(ReducerCheckStatus.CrossingsLeft, r.CheckStatus);
            Assert.Equal(MeshRepairMetrics.SelfIntersections(input), r.CrossingPairsLeft);
            Assert.Equal("", Invariance.Difference(Guarded(input, target), m));
        }

        static List<int> ConstrainedEdges(DMesh3 input, MeshConstraints c)
        {
            var edges = new List<int>();
            foreach (int e in input.EdgeIndices())
                if (c.HasEdgeConstraint(e)) edges.Add(e);
            return edges;
        }

        // the repeat starts from the input's constraints, and records only its own collapses
        [Fact]
        public void Repeat_WithConstraintsAndCollapseLog_IsTheGuardedRun()
        {
            DMesh3 input = ThinShell();
            int target = input.TriangleCount / 6;
            MeshConstraints Constraints()
            {
                var c = new MeshConstraints();
                foreach (int v in input.VertexIndices())
                    if (v % 7 == 0) c.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                foreach (int e in input.EdgeIndices())
                    if (e % 11 == 0) c.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip));
                return c;
            }
            MeshConstraints checkedSet = Constraints(), guardedSet = Constraints();
            var (m, r) = Reduce(input, target, x => { x.SetExternalConstraints(checkedSet); x.RecordCollapseLog = true; });
            var (g, rg) = Reduce(input, target, x => { x.SetExternalConstraints(guardedSet); x.RecordCollapseLog = true; x.PreventSelfIntersections = true; });
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.Equal("", Invariance.Difference(g, m));
            Assert.Equal(rg.CollapseLog, r.CollapseLog);
            Assert.Equal(ConstrainedEdges(input, guardedSet), ConstrainedEdges(input, checkedSet));
            Assert.NotEqual(input.EdgeCount, ConstrainedEdges(input, checkedSet).Count);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Repeat_WithMaxDeviation_IsTheGuardedRun_AndCanGoOn(bool twoSided)
        {
            DMesh3 input = ThinShell();
            int target = input.TriangleCount / 6;
            void Limit(Reducer x) { x.MaxDeviation = 0.05; x.MaxDeviationTwoSided = twoSided; }
            Assert.True(MeshRepairMetrics.SelfIntersections(Reduce(input, target, x => { Limit(x); x.CheckSelfIntersections = false; }).Item1) > 0);
            var (m, r) = Reduce(input, target, Limit);
            var (g, _) = Reduce(input, target, x => { Limit(x); x.PreventSelfIntersections = true; });
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.Equal("", Invariance.Difference(g, m));
            var sheet = m;
            r.ReduceToTriangleCount(target / 2);       // (must not throw: the deviation state is the repeat's)
            Assert.Equal(twoSided, r.CheckStatus == ReducerCheckStatus.NotChecked);
            if (!twoSided)
                Assert.Equal(0, MeshRepairMetrics.SelfIntersections(sheet));
        }

        // a cancel during the repeat: the finished first result stays, not checked
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CancelledRepeat_KeepsTheFirstResult(bool twoSided)
        {
            DMesh3 input = ThinShell();
            int target = input.TriangleCount / 6;
            MeshConstraints Constraints()
            {
                var c = new MeshConstraints();
                foreach (int e in input.EdgeIndices())
                    if (e % 11 == 0) c.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip));
                return c;
            }
            MeshConstraints constraints = Constraints(), plainSet = Constraints();
            void Settings(Reducer x) { x.MaxDeviation = 0.05; x.MaxDeviationTwoSided = twoSided; x.RecordCollapseLog = true; }
            var (plain, rp) = Reduce(input, target, x => { Settings(x); x.SetExternalConstraints(plainSet); x.CheckSelfIntersections = false; });
            bool cancel = true;
            var (m, r) = Reduce(input, target, x => {
                Settings(x);
                x.SetExternalConstraints(constraints);
                x.Progress = new ProgressCancel(() => cancel && x.PreventSelfIntersections);
            });
            Assert.Equal(ReducerCheckStatus.NotChecked, r.CheckStatus);
            Assert.False(r.PreventSelfIntersections);
            Assert.Equal("", Invariance.Difference(plain, m));
            Assert.Equal(rp.CollapseLog, r.CollapseLog);
            Assert.Equal(ConstrainedEdges(input, plainSet), ConstrainedEdges(input, constraints));
            Assert.Equal(rp.CollapsePositions, r.CollapsePositions);
            Assert.Equal((rp.LargestErrorEstimate, rp.TargetReached), (r.LargestErrorEstimate, r.TargetReached));
            // the next reduction goes on as after a plain run: the deviation state is the first run's
            cancel = false;
            r.Progress = null;              // (a ProgressCancel stays cancelled)
            r.CheckSelfIntersections = false;
            r.ReduceToTriangleCount(target / 2);
            rp.ReduceToTriangleCount(target / 2);
            Assert.Equal("", Invariance.Difference(plain, m));
        }

        // a reference of the caller's holds for the repeat too
        [Fact]
        public void Repeat_KeepsTheCallersDeviationReference()
        {
            DMesh3 input = ThinShell();
            int target = input.TriangleCount / 6;
            DMesh3 reference = ThinShell();
            MeshTransforms.Scale(reference, 1.04);
            void Limit(Reducer x) { x.MaxDeviation = 0.05; x.SetDeviationReference(reference); }
            var (g, _) = Reduce(input, target, x => { Limit(x); x.PreventSelfIntersections = true; });
            Assert.NotEqual("", Invariance.Difference(Reduce(input, target, x => { x.MaxDeviation = 0.05; x.PreventSelfIntersections = true; }).Item1, g));
            var (m, r) = Reduce(input, target, Limit);
            Assert.Equal(ReducerCheckStatus.Repeated, r.CheckStatus);
            Assert.Equal("", Invariance.Difference(g, m));
        }

        // the count stops at the limit; a clean input is repeated whatever the limit, two meshes above it are not
        [Fact]
        public void CountOfCrossingPairs_StopsAtTheLimit()
        {
            DMesh3 clean = ThinShell();
            int target = clean.TriangleCount / 6;
            Assert.True(MeshRepairMetrics.SelfIntersections(Plain(clean, target)) > 2);
            Assert.Equal(ReducerCheckStatus.Repeated, Reduce(clean, target, x => x.CrossingPairsLimit = 1).Item2.CheckStatus);

            DMesh3 input = Sphere(12, 1);
            for (int i = 0; i < 4; ++i) {
                DMesh3 cross = WithCrossing(new DMesh3());
                MeshTransforms.Translate(cross, new Vector3d(0, 0, 5 * i));
                MeshEditor.Append(input, cross);
            }
            int pairs = MeshRepairMetrics.SelfIntersections(input);
            Assert.True(pairs >= 4);
            var stages = new Stages();
            var (m, r) = Reduce(input, 200, x => { x.CrossingPairsLimit = 2; x.Progress = ProgressCancel.FromProgress(stages); });
            Assert.DoesNotContain(RepeatStage, stages.Names);
            Assert.Equal(ReducerCheckStatus.CrossingsLeft, r.CheckStatus);
            Assert.Equal(3, r.CrossingPairsLeft);
            Assert.Equal(pairs, Reduce(input, 200).Item2.CrossingPairsLeft);
        }

        // thin bars in all directions that do not cross: nearly every pair of triangles is tested
        static DMesh3 Bars(int n)
        {
            var m = new DMesh3();
            var rnd = new System.Random(1);
            Vector3d Next() => new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            for (int i = 0; i < n; ++i) {
                Vector3d d = Next().Normalized, o = Next();
                Vector3d u = d.Cross(new Vector3d(0.3, 0.5, 0.8)).Normalized * 1e-8, w = d.Cross(u);
                var v = new int[6];
                for (int e = 0; e < 2; ++e) {
                    Vector3d c = o + d * (e == 0 ? -1 : 1);
                    v[3 * e] = m.AppendVertex(c + u);
                    v[3 * e + 1] = m.AppendVertex(c - 0.5 * u + 0.866 * w);
                    v[3 * e + 2] = m.AppendVertex(c - 0.5 * u - 0.866 * w);
                }
                m.AppendTriangle(v[0], v[2], v[1]);
                m.AppendTriangle(v[3], v[4], v[5]);
                for (int k = 0; k < 3; ++k) {
                    m.AppendTriangle(v[k], v[(k + 1) % 3], v[3 + (k + 1) % 3]);
                    m.AppendTriangle(v[k], v[3 + (k + 1) % 3], v[3 + k]);
                }
            }
            return m;
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+ReducerSelfIntersectionCheckTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class ReducerSelfIntersectionCheckTests
            {
                // a cancel while the pairs are counted ends the count (the whole one takes seconds), with the finished reduction
                [Theory]
                [InlineData(false)]
                [InlineData(true)]
                public void CancelDuringTheCheck_EndsIt(bool pairCoincident)
                {
                    DMesh3 input = Bars(2000);
                    var clock = new System.Diagnostics.Stopwatch();
                    bool cancel = false;
                    int thread = System.Environment.CurrentManagedThreadId;
                    var m = new DMesh3(input);
                    var r = new Reducer(m) { PairCoincidentVertices = pairCoincident };
                    r.Progress = new ProgressCancel(() => {
                        Assert.Equal(thread, System.Environment.CurrentManagedThreadId);
                        // (no question of the reduction takes this long: the time runs from the first one on)
                        if (!clock.IsRunning) clock.Start();
                        return cancel = clock.ElapsedMilliseconds > 300;
                    });
                    var whole = System.Diagnostics.Stopwatch.StartNew();
                    r.ReduceToTriangleCount(input.TriangleCount);
                    Assert.True(cancel);
                    Assert.Equal(ReducerCheckStatus.NotChecked, r.CheckStatus);
                    Assert.True(whole.Elapsed.TotalSeconds < 2, "the count went on for " + whole.Elapsed.TotalSeconds + " s");
                }
            }
        }

        [Fact]
        public void CancelledFirstRun_IsNotChecked()
        {
            int asked = 0;
            var (m, r) = Reduce(ThinShell(), 100, x => x.Progress = new ProgressCancel(() => ++asked > 50));
            Assert.Equal(ReducerCheckStatus.NotChecked, r.CheckStatus);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        class Subclass : Reducer
        {
            public Subclass(DMesh3 m) : base(m) { }
        }

        [Fact]
        public void Subclass_GuardOn_AndFastCollapse_AreNotChecked()
        {
            DMesh3 input = ThinShell();
            int target = input.TriangleCount / 6;
            var m = new DMesh3(input);
            var sub = new Subclass(m);
            sub.ReduceToTriangleCount(target);
            Assert.Equal(ReducerCheckStatus.NotChecked, sub.CheckStatus);
            Assert.Equal("", Invariance.Difference(Plain(input, target), m));
            Assert.Equal(ReducerCheckStatus.NotChecked, Reduce(input, target, x => x.PreventSelfIntersections = true).Item2.CheckStatus);
            var fast = new Reducer(new DMesh3(input));
            fast.FastCollapsePass(0.3);
            Assert.Equal(ReducerCheckStatus.NotChecked, fast.CheckStatus);
            // after a checked reduction: its answer does not stand for the pass
            foreach (DMesh3 start in new[] { Sphere(12, 1), WithCrossing(Sphere(12, 1)) }) {
                var (_, after) = Reduce(start, start.TriangleCount - 4);
                Assert.NotEqual(ReducerCheckStatus.NotChecked, after.CheckStatus);
                after.FastCollapsePass(0.3);
                Assert.Equal(ReducerCheckStatus.NotChecked, after.CheckStatus);
                Assert.Equal(0, after.CrossingPairsLeft);
            }
        }

        // two sheets that touch in duplicated vertices are one vertex for PairCoincidentVertices, and a touch without it
        [Fact]
        public void PairCoincidentVertices_DoesNotCountTheContact()
        {
            var box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) };
            var other = new TrivialBox3Generator { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(1, 1, 1)) };
            DMesh3 input = new DMesh3(box.Generate().MakeDMesh(), false, MeshComponents.None);
            MeshEditor.Append(input, other.Generate().MakeDMesh());
            Assert.True(MeshRepairMetrics.HasSelfIntersections(input));
            Assert.Equal(ReducerCheckStatus.Clean, Reduce(input, input.TriangleCount, x => x.PairCoincidentVertices = true).Item2.CheckStatus);
            Assert.Equal(ReducerCheckStatus.CrossingsLeft, Reduce(input, input.TriangleCount).Item2.CheckStatus);
        }

        [Fact]
        public void NonFiniteVertex_DoesNotThrow()
        {
            DMesh3 input = Sphere(8, 1);
            input.SetVertex(0, new Vector3d(double.NaN, 0, 0));
            var (m, r) = Reduce(input, 100);
            Assert.Equal(ReducerCheckStatus.NotChecked, r.CheckStatus);
            Assert.Equal(Plain(input, 100).TriangleCount, m.TriangleCount);     // (NaN is not equal to NaN)
        }
    }
}
