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
    /// (SelfIntersectingResult). The canaries are seeded random thin tilted boxes (walls 0.15 to 1.35 cells), 120 scenes of seed 7: scene 86 self-intersects at
    /// 64 cells and is clean at 128; scene 4 self-intersects at both. Every other scene of the sweep is unchanged.
    /// </summary>
    public class SolidifyThinWallSelfIntersectionTests
    {
        static DMesh3 Box(Vector3d c, Vector3d h, Quaterniond q)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, h) }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) m.SetVertex(v, q * m.GetVertex(v) + c);
            return m;
        }

        // the scene of iteration 'index' of one Random(7) stream (the stream is consumed by every earlier scene, as in the sweep that found them)
        static DMesh3 Scene(int index)
        {
            var rng = new Random(7);
            DMesh3 m = null;
            for (int it = 0; it <= index; it++) {
                m = new DMesh3();
                int k = 2 + rng.Next(4);
                double cellw = 2.0 / 64;
                for (int i = 0; i < k; i++) {
                    double t = cellw * (0.15 + rng.NextDouble() * 1.2) / 2;
                    var q = new Quaterniond(new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized, rng.NextDouble() * 360);
                    var c = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5) * (i * 1.5);
                    MeshEditor.Append(m, Box(c, new Vector3d(0.5 + rng.NextDouble() * 0.5, 0.5 + rng.NextDouble() * 0.5, t), q));
                }
            }
            return m;
        }

        static MeshWindingNumberSolidify Run(DMesh3 m, bool retry = true)
        {
            var s = new MeshWindingNumberSolidify(m) { GridResolution = 64, RetryOnSelfIntersections = retry };
            s.Compute();
            return s;
        }

        [Fact]
        public void SelfIntersectingAt64_IsCleanAtHalfTheCell()
        {
            DMesh3 scene = Scene(86);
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

        // (the verdict is forced: whether a real scene self-intersects at both cells differs between platforms at the margin of the contour, scene 4 of the sweep did not on Windows)
        static T WithVerdict<T>(Func<DMesh3, int, bool> verdict, Func<T> run)
        {
            MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = verdict;
            try { return run(); }
            finally { MeshWindingNumberSolidify.SelfIntersectionVerdictForTests = null; }
        }

        [Fact]
        public void SelfIntersectingAtBothCells_IsRefused()
        {
            var s = WithVerdict((m, attempt) => true, () => Run(Scene(5)));
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Null(s.Result);
            Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason);
            // only the first attempt intersects: the half cell result is taken
            var t = WithVerdict((m, attempt) => attempt == 0, () => Run(Scene(5)));
            Assert.True(t.RetriedOnSelfIntersections);
            Assert.NotNull(t.Result);
            Assert.Equal("", t.ResultReason);
            Assert.Equal(Run(Scene(5), false).UsedCellSize / 2, t.UsedCellSize);
        }

        [Fact]
        public void CleanScene_IsNotRetried_AndBitIdenticalToTheOptionOff()
        {
            DMesh3 scene = Scene(5);
            var on = Run(new DMesh3(scene)); var off = Run(new DMesh3(scene), false);
            Assert.False(on.RetriedOnSelfIntersections);
            Assert.NotNull(on.Result);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Result, true));
        }

        [Fact]
        public void Similarities_GiveTheSameVerdictAndBits()
        {
            foreach (int index in new[] { 86, 5 }) {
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
            var s = new MeshWindingNumberSolidify(Scene(86)) { GridResolution = 64 };
            Assert.True(s.Compute());
            DMesh3 first = new DMesh3(s.Result);
            Assert.True(s.Compute());
            Assert.True(s.RetriedOnSelfIntersections);
            Assert.Equal("", Invariance.Difference(first, s.Result));
            // a refusal twice, then the same instance with the retry switched off: the old result, the flag and the reason do not stick
            var t = new MeshWindingNumberSolidify(Scene(5)) { GridResolution = 64 };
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

        [Fact]
        public void Cancel_InsideTheRuns_IsACancelNotARefusal()
        {
            // cancel at a growing number of polls: whichever attempt it falls into, the result is null, the reason is empty (a cancel is not a refusal), and the next run is whole
            foreach (int budget in new[] { 1, 10, 100, 1000 }) {
                int n = 0;
                var s = new MeshWindingNumberSolidify(Scene(86)) { GridResolution = 64, CancelF = () => ++n > budget };
                bool ok = s.Compute();
                if (!ok) {
                    Assert.Null(s.Result);
                    Assert.NotEqual(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason);
                }
                s.CancelF = () => false;
                Assert.True(s.Compute());
                Assert.True(s.RetriedOnSelfIntersections);
            }
        }

        // the adaptive sweep (seed 21, 40 cells, 2 to 6 tilted boxes of walls 0.15 to 1.65 cells): scene 218 has a contour free of intersections that the cleanup turns into a
        // self-intersecting result (the class of Thingi10K 38498: the contour verifies as free, so the cleaned result must be checked too)
        static DMesh3 AdaptiveScene()
        {
            var rng = new Random(21);
            DMesh3 m = null;
            for (int it = 0; it <= 218; it++) {
                m = new DMesh3();
                int k = 2 + rng.Next(5);
                double cellw = 2.0 / 40;
                for (int i = 0; i < k; i++) {
                    double t = cellw * (0.15 + rng.NextDouble() * 1.5) / 2;
                    var q = new Quaterniond(new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5).Normalized, rng.NextDouble() * 360);
                    var c = new Vector3d(rng.NextDouble() - .5, rng.NextDouble() - .5, rng.NextDouble() - .5) * (i * 1.2);
                    MeshEditor.Append(m, Box(c, new Vector3d(0.4 + rng.NextDouble() * 0.5, 0.4 + rng.NextDouble() * 0.5, t), q));
                }
            }
            return m;
        }

        // (the sweep that found the scene showed with the option off that the cleanup makes the intersections; the old code never retries, so the flag below fails on it)
        [Fact]
        public void Adaptive_CleanupIntroducedIntersections_AreRetriedOrRefused()
        {
            DMesh3 scene = AdaptiveScene();
            var s = new MeshWindingNumberSolidify(new DMesh3(scene)) { GridResolution = 40, Adaptive = true };
            bool ok = s.Compute();
            Assert.True(s.RetriedOnSelfIntersections);
            if (ok) Assert.False(MeshRepairMetrics.HasSelfIntersections(s.Result));
            else { Assert.Null(s.Result); Assert.Equal(MeshWindingNumberSolidify.SelfIntersectingResult, s.ResultReason); }
            // the retry started from the requested cell halved, not from the finest refined one (the diagonal over 40, halved: 1/80 of the diagonal)
            if (ok) Assert.True(s.UsedCellSize <= scene.GetBounds().DiagonalLength / 80 * (1 + 1e-9));
        }

        [Fact]
        public void StopIfSelfIntersecting_IsNotRetried()
        {
            var s = new MeshWindingNumberSolidify(Scene(86)) { GridResolution = 64, StopIfSelfIntersecting = true };
            Assert.True(s.Compute());
            Assert.False(s.RetriedOnSelfIntersections);
            Assert.True(s.StoppedOnSelfIntersections);
            Assert.True(MeshRepairMetrics.HasSelfIntersections(s.Result));      // the raw contour, as before
        }
    }
}
