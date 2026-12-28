// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The runs of one QuadRemesher.Compute() share their common steps and are made side by side (#3308): the result is that of separate runs, one after the other, bit for bit </summary>
    public class QuadRemesherSharedRunsTests
    {
        // a U of walls of thickness w, extruded by h: long thin triangles, closed
        static DMesh3 Walls(double w, double h)
        {
            var p = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 0.5), new Vector2d(1 - w, 0.5), new Vector2d(1 - w, w), new Vector2d(w, w), new Vector2d(w, 0.5), new Vector2d(0, 0.5) };
            int[] caps = { 0, 1, 4, 1, 2, 4, 2, 3, 4, 0, 4, 5, 0, 5, 7, 5, 6, 7 };
            var m = new DMesh3();
            int n = p.Length;
            foreach (double z in new[] { 0, h })
                foreach (Vector2d v in p) m.AppendVertex(new Vector3d(v.x, v.y, z));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, j, n + j); m.AppendTriangle(i, n + j, n + i);
            }
            for (int k = 0; k < caps.Length; k += 3) {
                m.AppendTriangle(caps[k + 2], caps[k + 1], caps[k]);
                m.AppendTriangle(n + caps[k], n + caps[k + 1], n + caps[k + 2]);
            }
            Assert.True(m.IsClosed());
            return m;
        }

        static QuadRemesher Run(DMesh3 m, double edge, bool share, bool parallel, Action<QuadRemesher> set = null)
        {
            var q = new QuadRemesher(m) { TargetEdgeLength = edge, ShareRuns = share, Parallel = parallel };
            set?.Invoke(q);
            q.Compute();
            return q;
        }

        static string State(QuadRemesher q) =>
            string.Join(" ", q.Status, q.Error, q.NotCleanReason, q.FoldedFaces, BitConverter.DoubleToInt64Bits(q.ResultDistance), q.FinerScale, q.AdaptedEdgeLength, q.AlignCreasesRung, q.RemeshedRun, q.RefinementSplits, q.FallbackFaces, q.DroppedFaces,
                q.CollapsedEdges, q.RemovedValence2, q.PureQuadStatus, q.RemeshedCopyKeepsWalls, q.TargetEdgeLength, q.RemeshRetry, q.RetryNotClean, q.Result?.VertexCount, q.Result?.FaceCount);

        static void AssertSame(QuadRemesher a, QuadRemesher b, string what)
        {
            Assert.True(State(a) == State(b), what + ": " + State(a) + " | " + State(b));
            if (a.Result == null) return;
            for (int v = 0; v < a.Result.VertexCount; ++v) Assert.True(a.Result.GetVertex(v).Equals(b.Result.GetVertex(v)), what);
            for (int f = 0; f < a.Result.FaceCount; ++f) Assert.Equal(a.Result.GetFace(f), b.Result.GetFace(f));
        }
        // a random U and random settings: tight limits of the distance make most results unclean, so that the finer runs and the run without RemeshedCopyKeepsWalls follow
        static QuadRemesher Random(int seed, bool share, bool parallel, double scale = 1)
        {
            var rng = new Random(seed);
            DMesh3 m = Walls(0.05 + 0.08 * rng.NextDouble(), 0.15 + 0.3 * rng.NextDouble());
            MeshTransforms.Scale(m, scale);
            double edge = scale * (0.09 + 0.09 * rng.NextDouble()), limit = new[] { 1, 0.45, 0.3, 0.1 }[rng.Next(4)];
            var mode = new[] { QuadResultCheckMode.RefuseFolded, QuadResultCheckMode.Refuse, QuadResultCheckMode.Report }[rng.Next(3)];
            bool pure = rng.Next(4) == 0, finer = rng.Next(4) == 0, adapted = rng.Next(6) == 0, creases = rng.Next(6) == 0, walls = rng.Next(5) != 0;
            return Run(m, edge, share, parallel, q => {
                q.MaxResultDistance = limit; q.ResultCheck = mode; q.PureQuads = pure; q.RetryFinerScales = finer; q.RetryAdaptedEdge = adapted; q.RetryAlignCreases = creases; q.RemeshedCopyKeepsWalls = walls;
            });
        }

        /// <summary> all three ways give the same result, status, message and counters: separate runs, shared steps on one thread, shared steps on several (seeds of a sweep over 431 with no difference, one for each kind of end) </summary>
        [Theory]
        [InlineData(new[] { 6, 11, 16, 27 })]
        [InlineData(new[] { 46, 53, 56, 90 })]
        [InlineData(new[] { 103, 151, 160, 182 })]
        [InlineData(new[] { 166, 226, 296 })]
        [InlineData(new[] { 269, 275, 310, 345 })]
        [InlineData(new[] { 285, 323, 362, 392 })]
        [InlineData(new[] { 388, 407, 412, 426 })]
        [InlineData(new[] { 418, 380, 276 })]
        public void SharedRuns_GiveTheResultOfSeparateRuns(int[] seeds) => CheckSharedRuns(seeds);

        // (seed 177 is a large scene: its three runs took 10 s in one test, so the two comparisons are one test each, about 7 s)
        [Theory, InlineData(false), InlineData(true)]
        [Trait("Category", "Slow")]
        public void SharedRuns_GiveTheResultOfSeparateRuns_ALargeScene(bool severalThreads)
        {
            QuadRemesher separate = Random(177, false, false), shared = Random(177, true, severalThreads);
            AssertSame(separate, shared, severalThreads ? "several threads" : "one thread");
            Assert.True(separate.SharedSteps == 0 && separate.StepsAhead == 0);
            if (!severalThreads) Assert.True(shared.StepsAhead == 0 && shared.SharedSteps >= 1);
            else if (Environment.ProcessorCount > 1) Assert.True(shared.StepsAhead >= 4, "" + shared.StepsAhead);
        }

        static void CheckSharedRuns(int[] seeds)
        {
            int serial = 0, ahead = 0;
            foreach (int seed in seeds) {
                QuadRemesher separate = Random(seed, false, false), one = Random(seed, true, false), several = Random(seed, true, true);
                AssertSame(separate, one, seed + ", one thread");
                AssertSame(separate, several, seed + ", several threads");
                Assert.True(separate.SharedSteps == 0 && separate.StepsAhead == 0 && one.StepsAhead == 0);
                serial += one.SharedSteps; ahead += several.SharedSteps;
                if (Environment.ProcessorCount > 1) Assert.True(several.StepsAhead >= 4, seed + ": " + several.StepsAhead);     // (both finer edges, and one or two copies of each; none is left running)
            }
            Assert.True(serial >= 1 && (ahead > serial || Environment.ProcessorCount < 2), serial + " " + ahead);
        }

        /// <summary> the opt-in runs with another edge length or another alignment take nothing from the others: RetryFinerScales (45; 36, where all of them fail), RetryAdaptedEdge (37, 41, 372; 659 after RetryFinerScales), RetryAlignCreases (518, 801) </summary>
        [Theory]
        [InlineData(45)] [InlineData(36)] [InlineData(659)] [InlineData(37)] [InlineData(41)] [InlineData(372)] [InlineData(518)] [InlineData(801)]
        public void OptInRuns_AreNotTakenFromOthers(int seed)
        {
            QuadRemesher separate = Random(seed, false, false);
            Assert.True(seed == 36 ? separate.Status == QuadRemeshStatus.NoFaces : separate.Success && (separate.FinerScale != 1 || separate.AdaptedEdgeLength > 0 || separate.AlignCreasesRung > 0));
            AssertSame(separate, Random(seed, true, false), "one thread");
            AssertSame(separate, Random(seed, true, true), "several threads");
        }

        /// <summary> seed 275 makes every run there is: the three starts and the three runs on the plain copy are made once, not twice </summary>
        [Fact]
        public void EveryStepIsMadeOnce()
        {
            QuadRemesher one = Random(275, true, false);
            Assert.True(one.RemeshedCopyKeepsWalls && one.NotCleanReason != null && one.SharedSteps == 4, one.SharedSteps + " " + one.NotCleanReason);
        }

        /// <summary> the same faces at every power of two, and again on one instance with other settings in between </summary>
        [Fact]
        public void SameAtPowersOfTwo_AndOnOneInstance()
        {
            QuadRemesher q = Random(269, true, true), first = Random(269, false, false);
            foreach (double scale in new[] { 1.0 / 1024, 4, 1L << 40 }) {
                QuadRemesher r = Random(269, true, true, scale);
                Assert.True(r.Status == q.Status && r.FoldedFaces == q.FoldedFaces && r.ResultDistance == q.ResultDistance && r.Result.FaceCount == q.Result.FaceCount);
                for (int v = 0; v < q.Result.VertexCount; ++v) Assert.Equal(scale * q.Result.GetVertex(v), r.Result.GetVertex(v));
            }
            double limit = q.MaxResultDistance;
            q.MaxResultDistance = 10; q.TargetEdgeLength *= 1.2; q.Compute(); q.TargetEdgeLength = first.TargetEdgeLength; q.MaxResultDistance = limit;
            q.Compute();
            AssertSame(first, q, "again");
            foreach (int seed in new[] { 177, 426 }) {      // (the result is one of a remeshed copy that was made ahead)
                q = Random(seed, true, true);
                Assert.True(q.FinerScale != 1 && q.RemeshedRun && q.SharedSteps > 1);
                q.Compute();
                AssertSame(Random(seed, false, false), q, "again " + seed);
            }
        }

        /// <summary> the caller's SizeFunction is not called from the runs side by side: it may not be made for several threads </summary>
        [Fact]
        public void WithASizeFunction_NothingRunsAhead()
        {
            DMesh3 m = Walls(0.09, 0.3);
            Action<QuadRemesher> set = q => { double e = q.TargetEdgeLength; q.SizeFunction = p => e * (1 + 0.2 * p.x); q.MaxResultDistance = 0.01; q.ResultCheck = QuadResultCheckMode.Report; };
            QuadRemesher separate = Run(m, 0.12, false, true, set), shared = Run(m, 0.12, true, true, set);
            AssertSame(separate, shared, "size");
            Assert.True(shared.NotCleanReason != null && shared.StepsAhead == 0, shared.StepsAhead + " " + shared.Error);
        }

        /// <summary> the remeshed copy with smoothing and projection on several threads is the serial one, bit for bit </summary>
        [Theory]
        [InlineData(true, 1)]
        [InlineData(false, 1)]
        [InlineData(true, 1e6)]
        public void RemeshedCopy_IsTheSameOnSeveralThreads(bool keepWalls, double scale)
        {
            DMesh3 m = Walls(0.08, 0.3);
            MeshTransforms.Scale(m, scale);
            DMesh3 serial = QuadRemesher.RemeshedCopy(m, 0.025 * scale, -1, keepWalls), parallel = QuadRemesher.RemeshedCopy(m, 0.025 * scale, -1, keepWalls, true);
            Assert.True(serial.TriangleCount > 4000 && serial.IsClosed() && serial.CheckValidity(eFailMode: FailMode.ReturnOnly), serial.TriangleCount.ToString());
            Assert.True(serial.VertexCount == parallel.VertexCount && serial.TriangleCount == parallel.TriangleCount);
            foreach (int v in serial.VertexIndices()) Assert.True(serial.GetVertex(v).Equals(parallel.GetVertex(v)));
            foreach (int t in serial.TriangleIndices()) Assert.Equal(serial.GetTriangle(t), parallel.GetTriangle(t));
        }
    }
}
