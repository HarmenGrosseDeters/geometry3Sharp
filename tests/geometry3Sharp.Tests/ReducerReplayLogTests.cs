using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // the second reduction of a contour that crosses itself after the first: the recorded collapses are applied again, except at the crossings, and only there the reduction goes on (Reducer.ReplayLog, #2429)
    public class ReducerReplayLogTests
    {
        const double Tolerance = 0.08;

        static DMesh3 Sphere(double radius, int n, Vector3d center)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            MeshTransforms.Translate(m, center);
            return m;
        }
        // a hollow sphere with a wall so thin that the reduction crosses it, and round and flat bodies beside it that need nothing
        static DMesh3 Scene(int n = 10, double inner = 0.99)
        {
            DMesh3 m = Sphere(1, n, Vector3d.Zero), hollow = Sphere(inner, n, Vector3d.Zero);
            hollow.ReverseOrientation();
            MeshEditor.Append(m, hollow);
            MeshEditor.Append(m, Sphere(1, 16, new Vector3d(4, 0, 0)));
            DMesh3 box = new GridBox3Generator { Box = new Box3d(new Vector3d(8, 0, 0), Vector3d.One), EdgeVertices = 12 }.Generate().MakeDMesh();
            if (Invariance.Volume(box) < 0) box.ReverseOrientation();
            MeshEditor.Append(m, box);
            return m;
        }
        static Action<Reducer> Settings()
        {
            return r => { r.AreaWeightedQuadrics = false; r.EdgeFlipTolerance = 0.5; r.MinCollapseTriangleQuality = 0.05; };
        }
        static Reducer.LocalizedReplayStats Reduce(DMesh3 m, bool replayLog, double scale = 1, Action<Reducer> more = null)
        {
            return Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(m, scale * scale * Tolerance * Tolerance, r => { Settings()(r); more?.Invoke(r); }, MeshRepairMetrics.SelfIntersectionPairs, 0, replayLog: replayLog);
        }
        static List<long> Bits(DMesh3 m)
        {
            var r = new List<long>();
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); r.Add(v); for (int k = 0; k < 3; ++k) r.Add(BitConverter.DoubleToInt64Bits(p[k])); }
            foreach (int t in m.TriangleIndices()) { Index3i i = m.GetTriangle(t); r.Add(t); r.Add(i.a); r.Add(i.b); r.Add(i.c); }
            return r;
        }
        // the triangles beside the hollow sphere, by their corners
        static HashSet<(Vector3d, Vector3d, Vector3d)> Beside(DMesh3 m)
        {
            return new HashSet<(Vector3d, Vector3d, Vector3d)>(m.TriangleIndices().Select(t => (m.GetTriVertex(t, 0), m.GetTriVertex(t, 1), m.GetTriVertex(t, 2))).Where(t => t.Item1.x > 2));
        }
        static double Farthest(DMesh3 from, DMesh3 to)
        {
            var tree = new DMeshAABBTree3(to, true);
            double d = 0;
            foreach (int v in from.VertexIndices()) { tree.FindNearestTriangle(from.GetVertex(v), out double q); d = Math.Max(d, Math.Sqrt(q)); }
            foreach (int t in from.TriangleIndices()) { tree.FindNearestTriangle(from.GetTriCentroid(t), out double q); d = Math.Max(d, Math.Sqrt(q)); }
            return d;
        }

        [Theory]
        [InlineData(10, 0.99)]
        [InlineData(12, 0.985)]
        [InlineData(16, 0.99)]
        public void AsGoodAsTheWholeAgain_AndTheFirstPassElsewhere(int n, double inner)
        {
            DMesh3 input = Scene(n, inner), first = new DMesh3(input), whole = new DMesh3(input), log = new DMesh3(input);
            var pass = new Reducer(first) { CheckSelfIntersections = false };
            Settings()(pass);
            pass.ReduceToMaxQuadricError(Tolerance * Tolerance);
            Assert.True(MeshRepairMetrics.SelfIntersections(first) > 0);

            Reducer.LocalizedReplayStats a = Reduce(whole, false), b = Reduce(log, true);
            Assert.True(a.Rounds > 0 && a.UsedFullFallback == false && a.ReplayedCollapses == 0);
            Assert.True(b.Rounds > 0 && b.UsedFullFallback == false && b.ReplayedCollapses > 1000, b.Rounds + " rounds, " + b.ReplayedCollapses + " replayed");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(log, true)));
            Assert.True(log.CheckValidity(false, FailMode.ReturnOnly) && Invariance.AllFinite(log));
            Assert.True(log.TriangleCount <= 1.03 * whole.TriangleCount, log.TriangleCount + " and " + whole.TriangleCount);
            Assert.True(Farthest(input, log) <= 1.1 * Farthest(input, whole) && Farthest(log, input) <= 1.1 * Farthest(whole, input),
                Farthest(input, log) + " " + Farthest(input, whole) + " " + Farthest(log, input) + " " + Farthest(whole, input));
            HashSet<(Vector3d, Vector3d, Vector3d)> beside = Beside(log);
            Assert.True(beside.Count > 100 && beside.SetEquals(Beside(first)));
        }

        // a hollow ball whose reduced walls cross
        static DMesh3 HollowBall(int n, double wall, int more)
        {
            DMesh3 m = Sphere(1, n, Vector3d.Zero), hollow = Sphere(1 - wall, n + more, new Vector3d(0.2 * wall, 0, 0));
            hollow.ReverseOrientation();
            MeshEditor.Append(m, hollow);
            return m;
        }
        static Reducer.LocalizedReplayStats ReduceBall(DMesh3 m, double tolerance)
        {
            return Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(m, tolerance * tolerance, Settings(), MeshRepairMetrics.SelfIntersectionPairs, 0, replayLog: true);
        }

        // the vertices of the collapses that are left out are checked for crossings too: one local round is enough
        [Theory]
        [InlineData(18, 0.014, 0, 0.07)]
        [InlineData(18, 0.016, 1, 0.08)]
        [InlineData(20, 0.014, 0, 0.07)]
        [InlineData(20, 0.016, 1, 0.08)]
        public void LeftOutCollapses_AreChecked_OneRoundIsEnough(int n, double wall, int more, double tolerance)
        {
            DMesh3 m = HollowBall(n, wall, more);
            Reducer.LocalizedReplayStats s = ReduceBall(m, tolerance);
            Assert.True(s.Rounds == 1 && s.UsedFullFallback == false, s.Rounds + " rounds, whole again: " + s.UsedFullFallback);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true)));
        }

        // the second round replays the log of the first one, with the positions of the first one
        [Fact]
        public void SecondRound_ReplaysTheFirstRoundsPositions()
        {
            DMesh3 m = HollowBall(18, 0.002, 0);
            Reducer.LocalizedReplayStats s = ReduceBall(m, 0.05);
            Assert.True(s.Rounds == 2 && s.UsedFullFallback == false, s.Rounds + " rounds, whole again: " + s.UsedFullFallback);
            Assert.Equal(s.FinalReducer.ReplayLog.Count, s.FinalReducer.ReplayPositions.Count);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(new DMesh3(m, true)));
        }

        class Quadrics : Reducer
        {
            public Quadrics(DMesh3 m) : base(m) { }
            public double[] Of(int v)
            {
                QuadricError q = vertQuadrics[v];
                return new[] { q.Axx, q.Axy, q.Axz, q.Ayy, q.Ayz, q.Azz, q.bx, q.by, q.bz, q.c };
            }
        }
        // nothing left out: the first pass again, its errors included, without a collapse of its own
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheWholeLog_GivesTheFirstPassAndItsErrors(bool preventFoldOver)
        {
            DMesh3 a = Scene(), b = new DMesh3(a);
            var first = new Quadrics(a) { RecordCollapseLog = true, PreventFoldOver = preventFoldOver, PreventPartJumps = false };
            Settings()(first);
            first.ReduceToMaxQuadricError(Tolerance * Tolerance);
            var again = new Quadrics(b) { RecordCollapseLog = true, PreventFoldOver = preventFoldOver, PreventPartJumps = false, ReplayLog = first.CollapseLog, ReplayPositions = first.CollapsePositions, ReplayWithout = new bool[0] };
            Settings()(again);
            again.ReduceToMaxQuadricError(Tolerance * Tolerance);
            Assert.Equal(first.CollapseLog.Count, again.ReplayedCollapses);
            Assert.Equal(first.CollapseLog, again.CollapseLog);
            Assert.Equal(first.CollapsePositions, again.CollapsePositions);
            Assert.Equal(Bits(a), Bits(b));
            foreach (int v in a.VertexIndices())
                Assert.Equal(first.Of(v), again.Of(v));
            if (preventFoldOver)
                foreach (int v in a.VertexIndices())
                    Assert.True(first.ReferenceNormals[v] == again.ReferenceNormals[v] && first.ReferenceLengths[v] == again.ReferenceLengths[v]);
        }

        // part of the log left out: every collapse that is applied beside the gap passes the checks of a normal one, so no triangle turns over
        [Fact]
        public void BesideTheGap_NoTriangleTurnsOver()
        {
            int triangles = 0, before = 0;
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 input = Sphere(1, 24, Vector3d.Zero), a = new DMesh3(input), b = new DMesh3(input);
                var first = new Reducer(a) { RecordCollapseLog = true, PreventPartJumps = false };
                Settings()(first);
                first.ReduceToMaxQuadricError(0.01);
                var without = new bool[input.MaxVertexID];
                Vector3d middle = input.GetVertex(new Random(seed).Next(input.MaxVertexID));
                foreach (int v in input.VertexIndices()) without[v] = input.GetVertex(v).Distance(middle) < 0.25;
                var rest = new Reducer(b) { RecordCollapseLog = true, PreventPartJumps = false, ReplayLog = first.CollapseLog, ReplayPositions = first.CollapsePositions, ReplayWithout = without };
                Settings()(rest);
                rest.ReduceToMaxQuadricError(0.01);
                Assert.InRange(rest.ReplayedCollapses, 1, first.CollapseLog.Count - 1);
                foreach (int t in b.TriangleIndices())
                    Assert.True(b.GetTriNormal(t).Dot(b.GetTriCentroid(t).Normalized) > 0.5, "seed " + seed);
                triangles += b.TriangleCount; before += a.TriangleCount;
                Assert.True(Farthest(b, input) <= 1.3 * Farthest(a, input), Farthest(b, input) + " and " + Farthest(a, input));
            }
            // (the reduction goes on where collapses were left out)
            Assert.InRange(triangles, 0.95 * before, 1.0 * before);
        }

        [Fact]
        public void InEveryFrame_CleanAndRepeatable()
        {
            DMesh3 input = Scene();
            DMesh3 reference = new DMesh3(input);
            Reduce(reference, true);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, s), twice = new DMesh3(m);
                Reducer.LocalizedReplayStats stats = Reduce(m, true, s.Scale);
                Assert.True(stats.FinalSelfIntersections == 0 && MeshRobustRepair.NotCleanReason(new DMesh3(m, true)) == "", s.ToString());
                Assert.InRange(m.TriangleCount, 0.9 * reference.TriangleCount, 1.1 * reference.TriangleCount);
                Reduce(twice, true, s.Scale);
                Assert.Equal(Bits(m), Bits(twice));
            }
            foreach (double k in new[] { 1.0 / 1024, 1024 }) {
                DMesh3 m = new DMesh3(input);
                MeshTransforms.Scale(m, k);
                Reduce(m, true, k);
                MeshTransforms.Scale(m, 1 / k);
                Assert.Equal(Bits(reference), Bits(m));
            }
        }

        // what the replay doesn't keep up to date: the whole mesh again, as without it
        [Fact]
        public void WithADeviationLimit_TheWholeAgain()
        {
            DMesh3 a = Scene(), b = new DMesh3(a);
            Reduce(a, false, 1, r => r.MaxDeviation = 0.1);
            Assert.Equal(0, Reduce(b, true, 1, r => r.MaxDeviation = 0.1).ReplayedCollapses);
            Assert.Equal(Bits(a), Bits(b));
        }

        [Fact]
        public void Cancelled_Ends()
        {
            int polls = 0;
            DMesh3 m = Scene();
            Reducer.LocalizedReplayStats all = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(new DMesh3(m), Tolerance * Tolerance, Settings(), MeshRepairMetrics.SelfIntersectionPairs, 0,
                cancelF: () => { ++polls; return false; }, replayLog: true);
            Assert.True(all.Rounds > 0);
            for (int stop = 1; stop < polls; stop += Math.Max(1, polls / 40)) {
                int n = 0;
                Reducer.LocalizedReplayStats s = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(new DMesh3(m), Tolerance * Tolerance, Settings(), MeshRepairMetrics.SelfIntersectionPairs, 0,
                    cancelF: () => ++n > stop, replayLog: true);
                Assert.True(n <= stop + 12, n + " polls after " + stop);
            }
        }
    }
}
