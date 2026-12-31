using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A triangle count that can't be reached (#4686): many small parts keep their last triangles, and the Reducer used to spend the large parts instead, down to one triangle for a whole
    /// ground, and missed the count all the same. Now it goes back to where the shape began to go. (With KeepShape = false: else the shape comes before the count anyway, ReducerKeepShapeTests)
    /// </summary>
    public class ReducerMissedCountTests
    {
        static void AddTet(DMesh3 m, Vector3d o, double s)
        {
            int a = m.AppendVertex(o), b = m.AppendVertex(o + new Vector3d(s, 0, 0)), c = m.AppendVertex(o + new Vector3d(0, s, 0)), d = m.AppendVertex(o + new Vector3d(0, 0, s));
            m.AppendTriangle(a, c, b); m.AppendTriangle(a, b, d); m.AppendTriangle(b, c, d); m.AppendTriangle(a, d, c);
        }

        // 200 small tetrahedra above a ball
        static DMesh3 BallAndTets()
        {
            var m = new DMesh3(false);
            for (int i = 0; i < 200; ++i)
                AddTet(m, new Vector3d((i % 20) * 0.05, (i / 20) * 0.05, 1.2), 0.01);
            MeshEditor.Append(m, new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 6 }.Generate().MakeDMesh());
            return m;
        }

        // 200 small tetrahedra above an open square of 16 x 16 cells, uneven or flat
        static DMesh3 GroundAndTets(double uneven = 0)
        {
            var m = new DMesh3(false);
            const int n = 16;
            var random = new Random(5);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    m.AppendVertex(new Vector3d(20.0 * i / n - 10, uneven * random.NextDouble(), 20.0 * j / n - 10));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i;
                    m.AppendTriangle(a, a + n + 1, a + n + 2);
                    m.AppendTriangle(a, a + n + 2, a + 1);
                }
            for (int i = 0; i < 200; ++i)
                AddTet(m, new Vector3d((i % 20 - 9.5) * 0.6, 2, (i / 20 - 4.5) * 0.6), 0.2);
            return m;
        }

        static double Largest(DMesh3 a, DMesh3 b)
        {
            double size = a.GetBounds().DiagonalLength;
            var h = new MeshHausdorffDistance(a, b) { Tolerance = 1e-3 * size };
            h.Compute();
            return h.UpperBound / size;
        }

        static void SameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            Assert.Equal(a.Vertices(), b.Vertices());
            Assert.Equal(a.Triangles(), b.Triangles());
            Assert.Equal((a.HasVertexNormals, a.HasVertexColors, a.HasVertexUVs, a.HasTriangleGroups), (b.HasVertexNormals, b.HasVertexColors, b.HasVertexUVs, b.HasTriangleGroups));
            if (a.HasVertexNormals) Assert.Equal(a.VertexIndices().Select(a.GetVertexNormal), b.VertexIndices().Select(b.GetVertexNormal));
            if (a.HasVertexColors) Assert.Equal(a.VertexIndices().Select(a.GetVertexColor), b.VertexIndices().Select(b.GetVertexColor));
            if (a.HasVertexUVs) Assert.Equal(a.VertexIndices().Select(a.GetVertexUV), b.VertexIndices().Select(b.GetVertexUV));
            if (a.HasTriangleGroups) Assert.Equal(a.TriangleIndices().Select(a.GetTriangleGroup), b.TriangleIndices().Select(b.GetTriangleGroup));
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void LargePartKeepsItsShape(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            foreach (DMesh3 start in new[] { BallAndTets(), GroundAndTets() }) {
                foreach (int v in start.VertexIndices())
                    start.SetVertex(v, s.Apply(start.GetVertex(v)));
                DMesh3 now = new DMesh3(start), old = new DMesh3(start);
                var r = new Reducer(now) { KeepShape = false };
                r.ReduceToTriangleCount(start.TriangleCount / 4);
                new Reducer(old) { KeepShape = false, StepBackError = 0 }.ReduceToTriangleCount(start.TriangleCount / 4);
                double d = Largest(start, now), before = Largest(start, old);
                string what = $"{frame}: {d:P2} off with {now.TriangleCount} triangles, before {before:P2} with {old.TriangleCount}; estimate {r.LargestErrorEstimate / start.GetBounds().DiagonalLength:P2}";
                Assert.True(d < 0.05 && before > 0.1 && before > 3 * d, what);
                Assert.True(r.TargetReached == false && now.TriangleCount <= 1.25 * old.TriangleCount, what);
                Assert.True(now.CheckValidity(eFailMode: FailMode.ReturnOnly), what);
            }
        }

        [Fact]
        public void ScaledByAPowerOfTwo_SameResultBitForBit()
        {
            // (the first stops at 1.25 times the fewest triangles, the others at the error of 1 %)
            foreach (double uneven in new[] { 1, 0.1, 0.03 }) {
                DMesh3 first = null;
                foreach (double scale in new[] { 1, 1, 1024, 1.0 / 1024, Math.Pow(2, 40), Math.Pow(2, -40) }) {
                    DMesh3 m = GroundAndTets(uneven);
                    double size = m.GetBounds().DiagonalLength;
                    MeshTransforms.Scale(m, scale);
                    var r = new Reducer(m) { KeepShape = false, ErrorSamples = 0 };
                    r.ReduceToTriangleCount(m.TriangleCount / 4);
                    Assert.Equal(uneven < 1, r.LargestErrorEstimate / scale <= 0.01 * size);
                    MeshTransforms.Scale(m, 1 / scale);
                    first ??= m;
                    SameMesh(first, m);
                }
            }
        }

        // the default limit: the error stays at or below 1 % of the diagonal, and one collapse more is above it
        [Fact]
        public void StopsAtOnePercent()
        {
            foreach (double uneven in new[] { 1, 0.5 }) {
                DMesh3 now = GroundAndTets(uneven), next = new DMesh3(now);
                double size = now.GetBounds().DiagonalLength;
                var r = new Reducer(now) { KeepShape = false, StepBackTriangles = 100, ErrorSamples = 0 };      // (only the error counts)
                r.ReduceToTriangleCount(1);
                var one = new Reducer(next) { KeepShape = false, StepBackError = 0, ErrorSamples = 0 };
                one.ReduceToTriangleCount(now.TriangleCount - 1);
                string what = $"{now.TriangleCount} triangles {r.LargestErrorEstimate / size:P3}, {next.TriangleCount} {one.LargestErrorEstimate / size:P3}";
                Assert.True(r.LargestErrorEstimate <= 0.01 * size && one.LargestErrorEstimate > 0.01 * size, what);
            }
        }

        // a collapse can end at another point than the queue's best one (a vertex of two sheets, a border): the first large error must not be in the copy of the mesh already
        [Fact]
        public void LargeErrorAtAnotherPointThanTheBest_IsNotKept()
        {
            int byLimit = 0, checkedRuns = 0;
            var wrong = new List<string>();
            for (int seed = 0; seed < 12; ++seed)
                foreach (string mode in new[] { "bowties", "pinned", "projected", "pairs" }) {
                    DMesh3 start = GroundAndTets(seed % 3 == 0 ? 1 : seed % 3 == 1 ? 0.3 : 0.1);
                    var random = new Random(seed);
                    if (mode == "bowties")      // (small tetrahedra that hang on a vertex of the ground)
                        for (int k = 0; k < 60; ++k) {
                            int v = random.Next(17 * 17);
                            Vector3d o = start.GetVertex(v);
                            int b = start.AppendVertex(o + new Vector3d(0.2, -0.2, 0)), c = start.AppendVertex(o + new Vector3d(-0.2, -0.2, 0.1)), d = start.AppendVertex(o + new Vector3d(0, -0.2, -0.3));
                            start.AppendTriangle(v, c, b); start.AppendTriangle(v, b, d); start.AppendTriangle(b, c, d); start.AppendTriangle(v, d, c);
                        }
                    int grounds = start.MaxVertexID;
                    if (mode == "pairs") {      // (one of the two boxes is sheared at the contact line, the first or the second: the bent line costs one of them more than both together)
                        MeshEditor.Append(start, ReducerPairedContactsTests.TouchingBoxes(8, new Vector3d(2, 2, 0)));
                        for (int v = grounds; v < start.MaxVertexID; ++v) {
                            Vector3d p = start.GetVertex(v);
                            if (seed % 2 == 1)
                                p = new Vector3d(2 - p.x, 2 - p.y, p.z);
                            start.SetVertex(v, new Vector3d(p.x + 0.3 * p.z * p.z + (3 + seed / 4) * Math.Max(0, p.y - 1), p.y, p.z));
                        }
                    }
                    double size = start.GetBounds().DiagonalLength;
                    (int count, double error, bool reached) Run(int count, double limit)
                    {
                        var m = new DMesh3(start);
                        var r = new Reducer(m) { KeepShape = false, StepBackError = limit, ErrorSamples = 0, CheckSelfIntersections = false, PairCoincidentVertices = mode == "pairs" };
                        if (mode == "pinned") {
                            var cons = new MeshConstraints();
                            for (int v = seed; v < 17 * 17; v += 23)
                                cons.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                            r.SetExternalConstraints(cons);
                        }
                        if (mode == "projected")
                            r.SetProjectionTarget(MeshProjectionTarget.Auto(start));
                        r.ReduceToTriangleCount(count);
                        return (m.TriangleCount, r.LargestErrorEstimate / size, r.TargetReached);
                    }
                    int least = Run(1, 0).count;
                    foreach (double limit in new[] { 0.0005, 0.002, 0.005, 0.007, 0.01 }) {
                        var now = Run(1, limit);
                        checkedRuns++;
                        if (now.error <= limit)
                            byLimit++;
                        else if (now.count != least && now.count <= 1.25 * least - 4)
                            wrong.Add($"{mode} {seed} {limit}: {now.count} triangles, least {least}, {now.error} off");
                    }
                }
            Assert.True(wrong.Count == 0, $"{wrong.Count} of {checkedRuns}: {string.Join("; ", wrong.Take(5))}");
            Assert.True(byLimit > 20, $"{byLimit}");
        }

        // the limit is a share of the triangles' size: a vertex that no triangle uses may lie anywhere
        [Fact]
        public void UnusedVertexFarAway_ChangesNothing()
        {
            DMesh3 plain = GroundAndTets(0.1), more = GroundAndTets(0.1);
            int far = more.AppendVertex(new Vector3d(1e4, 0, 0));
            new Reducer(plain) { KeepShape = false }.ReduceToTriangleCount(1);
            new Reducer(more) { KeepShape = false }.ReduceToTriangleCount(1);
            more.RemoveVertex(far);
            SameMesh(plain, more);
        }

        class CancelAfter : ProgressCancel
        {
            public CancelAfter(int calls) : base(() => calls-- <= 0) { }
        }

        // a cancelled run leaves nothing for the next one, wherever it was cancelled
        [Fact]
        public void RunAfterACancelledOne_AsOnANewInstance()
        {
            DMesh3 start = GroundAndTets(1);
            int partly = 0;
            for (int calls = 0; calls < 1400; calls += 45) {
                var a = new DMesh3(start);
                var r = new Reducer(a) { KeepShape = false, CheckSelfIntersections = false, Progress = new CancelAfter(calls) };
                r.ReduceToTriangleCount(1);
                if (a.TriangleCount > 900 && a.TriangleCount < start.TriangleCount) partly++;
                Assert.False(r.HoldsStepBackCopy);
                r.Progress = null;
                var b = new DMesh3(a);
                r.ReduceToTriangleCount(1);
                var fresh = new Reducer(b) { KeepShape = false, CheckSelfIntersections = false };
                fresh.ReduceToTriangleCount(1);
                SameMesh(b, a);
                Assert.Equal(fresh.LargestErrorEstimate, r.LargestErrorEstimate);
            }
            Assert.True(partly > 3, $"{partly}");
        }

        // What is given back is a state the run went through: the same as asking for that count at once, with all that belongs to it
        [Theory]
        [InlineData("plain")]
        [InlineData("vertices")]
        [InlineData("guard")]
        [InlineData("fixed")]
        [InlineData("pairs")]
        [InlineData("projected")]
        public void SameAsAskingForThatCount(string mode)
        {
            DMesh3 start = GroundAndTets(1);
            if (mode == "plain" || mode == "guard") {
                start.EnableVertexNormals(Vector3f.AxisY); start.EnableVertexColors(Vector3f.One); start.EnableVertexUVs(Vector2f.Zero); start.EnableTriangleGroups(0);
                foreach (int v in start.VertexIndices()) {
                    start.SetVertexNormal(v, new Vector3f(v, 1, 0).Normalized); start.SetVertexColor(v, new Vector3f(v, 2 * v, 1)); start.SetVertexUV(v, new Vector2f(v, -v));
                }
                foreach (int t in start.TriangleIndices())
                    start.SetTriangleGroup(t, t < 256 ? 1 : 2);
            }
            if (mode == "pairs") {      // (two bent boxes that share a contact line, stored twice; the limit is low so that the line is reduced after it)
                MeshEditor.Append(start, ReducerPairedContactsTests.TouchingBoxes(8, new Vector3d(2, 2, 0)));
                foreach (int v in start.VertexIndices()) {
                    Vector3d p = start.GetVertex(v);
                    start.SetVertex(v, new Vector3d(p.x + 0.3 * p.z * p.z, p.y, p.z));
                }
            }
            (DMesh3 mesh, Reducer r, MeshConstraints c) Run(int count)
            {
                var m = new DMesh3(start);
                var r = new Reducer(m) { KeepShape = false, RecordCollapseLog = true, CheckSelfIntersections = false, PreventSelfIntersections = mode == "guard", PairCoincidentVertices = mode == "pairs" };
                if (mode == "pairs" || mode == "fixed" || mode == "vertices") r.StepBackError = 1e-5;     // (a low limit: many collapses are repeated from the copy)
                if (mode == "fixed") r.StepBackTriangles = 1.02;       // (the fixed vertices leave little to reduce)
                MeshConstraints c = null;
                if (mode == "fixed") {
                    c = new MeshConstraints();
                    for (int v = 20; v < 280; v += 13)
                        c.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
                    for (int v = 24; v < 280; v += 13)
                        for (int k = 0; k < 6; ++k)
                            c.SetOrUpdateVertexConstraint(v + k, new VertexConstraint(true, 7));       // (two of one set may be joined)
                    for (int e = 7; e < start.MaxEdgeID; e += 17)
                        c.SetOrUpdateEdgeConstraint(e, new EdgeConstraint(EdgeRefineFlags.NoFlip));
                    r.SetExternalConstraints(c);
                }
                if (mode == "projected")
                    r.SetProjectionTarget(MeshProjectionTarget.Auto(start));
                if (mode == "vertices") r.ReduceToVertexCount(count);
                else r.ReduceToTriangleCount(count);
                return (m, r, c);
            }
            Func<DMesh3, int> size = m => mode == "vertices" ? m.VertexCount : m.TriangleCount;
            var missed = Run(size(start) / 4);
            var asked = Run(size(missed.mesh));
            Assert.True(missed.r.TargetReached == false && asked.r.TargetReached, $"{size(missed.mesh)}");
            SameMesh(asked.mesh, missed.mesh);
            if (mode == "vertices") {
                var least = new DMesh3(start);
                new Reducer(least) { KeepShape = false, StepBackError = 0 }.ReduceToVertexCount(start.VertexCount / 4);
                Assert.True(size(missed.mesh) <= 1.25 * size(least), $"{size(missed.mesh)}, at least {size(least)}");
            }
            Assert.Equal(asked.r.LargestErrorEstimate, missed.r.LargestErrorEstimate);
            Assert.Equal(asked.r.CollapseLog, missed.r.CollapseLog);
            Assert.Equal(asked.r.CollapsePositions, missed.r.CollapsePositions);
            Assert.Equal(start.VertexCount - missed.mesh.VertexCount, missed.r.CollapseLog.Count);
            if (mode == "fixed") {
                int[] ids = Enumerable.Range(0, start.MaxVertexID).Where(missed.c.HasVertexConstraint).ToArray(), edges = Enumerable.Range(0, start.MaxEdgeID).Where(missed.c.HasEdgeConstraint).ToArray();
                Assert.Equal(Enumerable.Range(0, start.MaxVertexID).Where(asked.c.HasVertexConstraint), ids);
                Assert.Equal(Enumerable.Range(0, start.MaxEdgeID).Where(asked.c.HasEdgeConstraint), edges);
                Assert.True(ids.Length > 0 && ids.All(missed.mesh.IsVertex) && edges.Length > 0 && edges.All(missed.mesh.IsEdge));
            }
            if (mode == "pairs")
                Assert.True(missed.r.PairedCollapses > 0);
        }

        // It goes no farther back than it has to: one collapse more is above the limit, or the count is as high as it may be. Also where a collapse with a large error was
        // refused long before the shape went (the copy of the mesh is made then)
        [Fact]
        public void KeepsNoMoreThanItHasTo()
        {
            int byLimit = 0, byCount = 0;
            foreach (DMesh3 start in new[] { GroundAndTets(1), GroundAndTets(0.3), GroundAndTets(0.1), GroundAndTets(0.03), GroundAndTets(0.01), BallAndTets(), ReducerFarVertexTests.Leaves(60, 4, 2, 0.6) }) {
                const int target = 1;
                (int count, double error, bool reached) Run(int count, double limit)
                {
                    var m = new DMesh3(start);
                    var r = new Reducer(m) { KeepShape = false, StepBackError = limit, ErrorSamples = 0, CheckSelfIntersections = false };
                    r.ReduceToTriangleCount(count);
                    return (m.TriangleCount, r.LargestErrorEstimate / start.GetBounds().DiagonalLength, r.TargetReached);
                }
                int least = Run(target, 0).count;
                foreach (double limit in new[] { 0.0002, 0.0005, 0.001, 0.002, 0.003, 0.005, 0.007, 0.01, 0.014, 0.02, 0.03 }) {
                    var now = Run(target, limit);
                    Assert.False(now.reached);
                    Assert.True(now.count <= 1.25 * least, $"{limit}: {now.count}, at least {least}");
                    if (now.count == least)
                        continue;
                    var next = Run(now.count - 1, 0);
                    if (now.error <= limit) {
                        byLimit++;
                        Assert.True(next.error > limit, $"{limit}: stopped with {now.count} triangles at {now.error}, but {next.count} are {next.error} off");
                    } else {
                        byCount++;
                        Assert.True(now.count > 1.25 * least - 3, $"{limit}: {now.count}, at least {least}");
                    }
                }
            }
            Assert.True(byLimit >= 3 && byCount >= 3, $"{byLimit}, {byCount}");
        }

        [Fact]
        public void ReachedCount_DistanceLimitAndSubclass_AreLeftAlone()
        {
            DMesh3 start = GroundAndTets(1);
            void Same(int count, Action<Reducer> set = null)
            {
                DMesh3 now = new DMesh3(start), old = new DMesh3(start);
                var a = new Reducer(now) { KeepShape = false };
                var b = new Reducer(old) { KeepShape = false, StepBackError = 0 };
                set?.Invoke(a); set?.Invoke(b);
                a.ReduceToTriangleCount(count);
                b.ReduceToTriangleCount(count);
                SameMesh(old, now);
                Assert.Equal(b.LargestErrorEstimate, a.LargestErrorEstimate);
            }
            var least = new DMesh3(start);
            new Reducer(least) { KeepShape = false, StepBackError = 0 }.ReduceToTriangleCount(1);
            // (reached although it costs the shape: that was asked)
            Same(least.TriangleCount);
            Same(least.TriangleCount + 40);
            Same(1, r => r.MaxDeviation = 2);
            Same(1, r => { r.SampleReference = new DMeshAABBTree3(start, true); r.SampleDeviation = 2; });
            DMesh3 plain = new DMesh3(start), derived = new DMesh3(start);
            new Reducer(plain) { KeepShape = false, StepBackError = 0, CheckSelfIntersections = false }.ReduceToTriangleCount(1);
            new Derived(derived).ReduceToTriangleCount(1);
            SameMesh(plain, derived);
        }

        class Derived : Reducer { public Derived(DMesh3 m) : base(m) { } }

        [Fact]
        public void OnePartAskedForLessThanItCanHave_GoesAsFarAsBefore()
        {
            foreach (int count in new[] { 1, 3 }) {
                DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
                var r = new Reducer(m) { KeepShape = false };
                r.ReduceToTriangleCount(count);
                Assert.Equal(4, m.TriangleCount);
                Assert.False(r.TargetReached);
            }
        }

        [Fact]
        public void SecondCallOnOneInstance_AsOnANewOne()
        {
            DMesh3 a = GroundAndTets(1), b;
            var r = new Reducer(a) { KeepShape = false };
            r.ReduceToTriangleCount(a.TriangleCount / 4);
            b = new DMesh3(a);
            r.ReduceToTriangleCount(600);
            var fresh = new Reducer(b) { KeepShape = false };
            fresh.ReduceToTriangleCount(600);
            SameMesh(b, a);
            Assert.Equal(fresh.LargestErrorEstimate, r.LargestErrorEstimate);
        }
    }
}
