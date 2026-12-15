using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2665: the plain contour at 64 cells self-intersected on walls thinner than about a cell and returned true with such a mesh, against the
    /// documented "closed, manifold, self-intersection-free". Now an exact check of the result, one run at half the cell, and else a refusal
    /// (SelfIntersectingResult). The canaries are seeded random thin tilted boxes (walls 0.15 to 1.65 cells, seed 101, 64 cells): scene 12 self-intersects at 64
    /// cells and is clean at half the cell, scene 23 self-intersects at both (a real refusal); other refusal paths use a forced verdict, independent of the contour.
    /// </summary>
    public class SolidifyThinWallSelfIntersectionTests
    {
        static DMesh3 Box(Vector3d c, Vector3d h, Quaterniond q)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, h) }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v) + c);
            return m;
        }

        // scene 'index' of the stream of one Random(seed): up to 5 tilted thin boxes, walls 0.15 to 1.65 cells of a grid of 'res' cells over an extent of 2. The rotations are unit quaternions
        // from random components (sqrt only, no sin / cos): the input is the same on every platform (the first version used axis-angle: its scene 4 differed between Windows and Linux in the input, the solidify itself did not)
        static DMesh3 Scene(int index, int seed = 101, int res = 64)
        {
            var rng = new Random(seed);
            DMesh3 m = null;
            for (int it = 0; it <= index; it++) {
                m = new DMesh3();
                int k = 2 + rng.Next(4);
                double cellw = 2.0 / res;
                for (int i = 0; i < k; i++) {
                    double t = cellw * (0.15 + rng.NextDouble() * 1.5) / 2;
                    var q = new Quaterniond(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized;
                    var c = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5) * (i * 1.2);
                    MeshEditor.Append(m, Box(c, new Vector3d(0.4 + rng.NextDouble() * 0.5, 0.4 + rng.NextDouble() * 0.5, t), q));
                }
            }
            return m;
        }

        const int CleanAfterRetry = 12, RefusedScene = 23, CleanScene = 0, RefiningAdaptiveScene = 6;

        static MeshWindingNumberSolidify Run(DMesh3 m, bool retry = true, int res = 64)
        {
            var s = new MeshWindingNumberSolidify(m) { GridResolution = res, RetryOnSelfIntersections = retry };
            s.Compute();
            return s;
        }

        [Fact]
        public void SelfIntersectingAt64_IsCleanAtHalfTheCell()
        {
            DMesh3 scene = Scene(CleanAfterRetry);
            var old = Run(new DMesh3(scene), false);
            Assert.NotNull(old.Result);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(old.Result, true));      // the defect: true with a self-intersecting mesh
            Assert.False(old.RetriedOnSelfIntersections);

            var s = Run(new DMesh3(scene));
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.NotNull(s.Result);
            Assert.Equal("", s.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(s.Result, true));
            Assert.Equal(old.UsedCellSize / 2, s.UsedCellSize);
        }

        // (the verdict is forced here: the refusal paths do not depend on a contour; a real scene that is refused follows below)
        static T WithVerdict<T>(Func<DMesh3, int, bool> verdict, Func<T> run)
        {
            MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = verdict;
            try { return run(); }
            finally { MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = null; }
        }

        [Fact]
        public void RealSceneThatSelfIntersectsAtBothCells_IsRefused()
        {
            var s = Run(Scene(RefusedScene));
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Null(s.Result);
            Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason);
            Assert.NotNull(Run(Scene(RefusedScene), false).Result);       // the old behaviour: true with an intersecting mesh
        }

        [Fact]
        public void SelfIntersectingAtBothCells_IsRefused()
        {
            var s = WithVerdict((m, attempt) => true, () => Run(Scene(CleanScene)));
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Null(s.Result);
            Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason);
            // only the first attempt intersects: the half cell result is taken
            var t = WithVerdict((m, attempt) => attempt == 0, () => Run(Scene(CleanScene)));
            Assert.True(t.RetriedOnSelfIntersections);
            Assert.NotNull(t.Result);
            Assert.Equal("", t.ResultReason);
            Assert.Equal(Run(Scene(CleanScene), false).UsedCellSize / 2, t.UsedCellSize);
        }

        [Fact]
        public void CleanScene_IsNotRetried_AndBitIdenticalToTheOptionOff()
        {
            DMesh3 scene = Scene(CleanScene);
            var on = Run(new DMesh3(scene)); var off = Run(new DMesh3(scene), false);
            Assert.False(on.RetriedOnSelfIntersections);
            Assert.NotNull(on.Result);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true));
        }

        [Fact]
        public void Similarities_GiveTheSameVerdictAndBits()
        {
            foreach (int index in new[] { CleanAfterRetry, RefusedScene }) {
                DMesh3 scene = Scene(index);
                var r0 = Run(new DMesh3(scene));
                foreach (Similarity sim in Similarity.All()) {
                    if (!sim.IsExact) continue;
                    var r = Run(Invariance.Transformed(scene, sim));
                    Assert.Equal(r0.ResultReason, r.ResultReason);
                    Assert.Equal(r0.RetriedOnSelfIntersections, r.RetriedOnSelfIntersections);
                    Assert.Equal(r0.Result == null, r.Result == null);
                    if (r0.Result != null)
                        Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(r.Result, sim)));
                }
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnOneInstance_GivesTheSame_AndNothingSticks()
        {
            var s = new MeshWindingNumberSolidify(Scene(CleanAfterRetry)) { GridResolution = 64 };
            Assert.True(s.Compute());
            DMesh3 first = new DMesh3(s.Result);
            Assert.True(s.Compute());
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Equal("", Invariance.Difference(first, s.Result));
            // a refusal twice, then the same instance with the retry switched off: the old result, the flag and the reason do not stick
            var t = new MeshWindingNumberSolidify(Scene(CleanScene)) { GridResolution = 64 };
            MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = (m, attempt) => true;
            try { Assert.False(t.Compute()); Assert.False(t.Compute()); }
            finally { MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = null; }
            Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, t.ResultReason);
            Assert.Null(t.Result);
            t.RetryOnSelfIntersections = false;
            Assert.True(t.Compute());
            Assert.False(t.RetriedOnSelfIntersections);
            Assert.Equal("", t.ResultReason);
            Assert.NotNull(t.Result);
        }

        static int CountPolls(DMesh3 scene, Func<DMesh3, int, bool> verdict)
        {
            int n = 0;
            WithVerdict(verdict, () => { var s = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 24, CancelF = () => { n++; return false; } }; s.Compute(); return 0; });
            return n;
        }

        [Fact]
        public void Cancel_InsideTheRetry_IsACancelNotARefusal()
        {
            // the verdict is forced: the first attempt intersects, so the retry runs; cancel after the polls of a run without retry (so inside the retry), and also inside the first attempt
            DMesh3 scene = Scene(CleanScene);
            int first = CountPolls(scene, (m, a) => false);
            int both = CountPolls(scene, (m, a) => a == 0);
            Assert.True(both > first + 2, $"{both} polls with the retry, {first} without");
            foreach (int budget in new[] { 1, first / 2, first + 1, first + (both - first) / 2 }) {
                int n = 0;
                var s = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 24, CancelF = () => ++n > budget };
                bool ok = WithVerdict((m, a) => a == 0, () => s.Compute());
                Assert.False(ok);
                Assert.Null(s.Result);
                Assert.Equal("", s.ResultReason);                 // a cancel is not a self-intersection refusal, in the first attempt or in the retry
                s.CancelF = () => false;                           // and the same instance runs whole afterwards (a stale cancel latch of an earlier Compute() must not stay)
                Assert.True(WithVerdict((m, a) => false, () => s.Compute()));
                Assert.False(s.RetriedOnSelfIntersections);
            }
        }

        [Fact]
        public void RetryThatDoesNotFit_IsRefusedWithTheReason()
        {
            DMesh3 scene = Scene(CleanScene);
            var probe = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 24 };
            Assert.True(probe.Compute());
            AxisAlignedBox3d b = MeshRepairMetrics.TriangleBounds(scene);
            double cell = b.DiagonalLength / 24;
            double nFirst = (b.Width / cell + 16) * (b.Height / cell + 16) * (b.Depth / cell + 16);
            double nHalf = (b.Width / (cell / 2) + 16) * (b.Height / (cell / 2) + 16) * (b.Depth / (cell / 2) + 16);
            Assert.True(nHalf > 2 * nFirst);
            MeshWindingNumberSolidify.GridNodeLimitForTests = (long)((nFirst + nHalf) / 2);
            try {
                var s = WithVerdict((m, a) => a == 0, () => Run(new DMesh3(scene), true, 24));
                Assert.Null(s.Result);
                Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason);    // the half cell grid does not fit: refused, not an empty reason
                Assert.True(s.RetriedOnSelfIntersections);
            } finally { MeshWindingNumberSolidify.GridNodeLimitForTests = 0; }
        }

        // an input already in the unit frame (extent in [1, 2): Compute() runs on it as it is, the same instance throughout): the state of a retry does not stay
        [Fact]
        public void UnitFrameInput_ReuseAfterARetry_LeavesNoState()
        {
            DMesh3 scene = new DMesh3(Scene(CleanScene));
            AxisAlignedBox3d b = MeshRepairMetrics.TriangleBounds(scene);
            double f = 1.5 / Math.Max(b.Width, Math.Max(b.Height, b.Depth));
            foreach (int v in scene.VertexIndices()) scene.SetVertex(v, scene.GetVertex(v) * f);
            var s = new MeshWindingNumberSolidify(scene) { GridResolution = 24 };
            double baseCell = Run(new DMesh3(scene), true, 24).UsedCellSize;
            Assert.True(WithVerdict((m, a) => a == 0, () => s.Compute()));
            Assert.Equal(1.0, s.NormalizationScale);
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Equal(baseCell / 2, s.UsedCellSize);
            // the retry switched off: not retried, the base cell (retryCell does not stay)
            s.RetryOnSelfIntersections = false;
            Assert.True(s.Compute());
            Assert.False(s.RetriedOnSelfIntersections);
            Assert.Equal(baseCell, s.UsedCellSize);
            // on again, a verdict that is clean: not retried, the base cell again
            s.RetryOnSelfIntersections = true;
            Assert.True(WithVerdict((m, a) => false, () => s.Compute()));
            Assert.False(s.RetriedOnSelfIntersections);
            Assert.Equal(baseCell, s.UsedCellSize);
        }

        // the adaptive path (#2665, Thingi10K 38498: a contour that verifies as free, the cleanup made 8 intersecting pairs): the verdict is forced, so the cases are cheap (24 cells) and the same on every platform
        // Slow: the refining scene runs the adaptive contour three times (first attempt, retry, fresh reference run), about 5 s; a coarser scene does not refine and the retry-cell mutant survives
        [Fact]
        [Trait("Category", "Slow")]
        public void Adaptive_CleanedResultIsChecked_AndTheRetryHalvesTheRequestedCell()
        {
            DMesh3 scene = Scene(RefiningAdaptiveScene);
            Func<bool, Func<DMesh3, int, bool>, MeshWindingNumberSolidify> run = (cleanup, verdict) =>
                WithVerdict(verdict, () => { var s = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 24, Adaptive = true, CleanupResult = cleanup }; s.Compute(); return s; });
            // (this scene refines below the requested cell of 24 cells: the case in which halving the finest cell instead of the requested one differs)
            var plain = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 24, Adaptive = true, RetryOnSelfIntersections = false };
            Assert.True(plain.Compute());
            Assert.True(plain.UsedCellSize < scene.GetBounds().DiagonalLength / 24);
            int calls = 0;
            // with the cleanup the check runs although the contour verifies as free: the forced verdict is asked, the retry runs
            var on = run(true, (m, a) => { calls++; return a == 0; });
            Assert.True(calls >= 2);
            Assert.True(on.RetriedOnSelfIntersections);
            Assert.NotNull(on.Result);
            // the retry started from the requested cell halved (not the finest refined cell of the first attempt): the same mesh as a fresh run at that cell
            var fresh = new MeshWindingNumberSolidify(new DMesh3(scene)) { CellSize = scene.GetBounds().DiagonalLength / 24 / 2, Adaptive = true, RetryOnSelfIntersections = false };
            Assert.True(fresh.Compute());
            Assert.Equal(fresh.UsedCellSize, on.UsedCellSize);
            Assert.Equal("", Invariance.Difference(fresh.Result, on.Result));
            // without the cleanup a contour that verifies as free is not checked again (the hook is never asked)
            calls = 0;
            var off = run(false, (m, a) => { calls++; return true; });
            Assert.Equal(0, calls);
            Assert.False(off.RetriedOnSelfIntersections);
            Assert.NotNull(off.Result);
        }

        [Fact]
        public void StopIfSelfIntersecting_IsNotRetried()
        {
            var s = new MeshWindingNumberSolidify(Scene(CleanAfterRetry)) { GridResolution = 64, StopIfSelfIntersecting = true };
            Assert.True(s.Compute());
            Assert.False(s.RetriedOnSelfIntersections);
            Assert.True(s.StoppedOnSelfIntersections);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(s.Result));      // the raw contour, as before
        }
    }
}
