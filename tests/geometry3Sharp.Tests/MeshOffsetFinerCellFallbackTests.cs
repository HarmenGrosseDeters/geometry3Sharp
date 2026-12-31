using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.FallbackToFinerCell (#2623): a result that is still not band certified is computed again on a grid of half the cell with the tolerance of the requested
    /// cell, and kept if it certifies. A tilted cube with a tolerance below the bound of the plain grid (BandTolerance) is uncertified on its creases; the half cell certifies it.
    /// </summary>
    public class MeshOffsetFinerCellFallbackTests
    {
        const double D = -0.4;

        static DMesh3 TiltedCube()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1.5, -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            return m;
        }

        static MeshOffset Run(DMesh3 m, double d, bool fallback, double tolOverD, bool parallel = true, bool refine = false)
        {
            var o = new MeshOffset(m, d) { FallbackToFinerCell = fallback, RefineUncertified = refine, UseParallel = parallel, BandTolerance = tolOverD * Math.Abs(d) };
            o.Compute();
            return o;
        }

        const double TolOverD = 0.09;

        [Fact]
        public void Fallback_CertifiesWhereThePlainGridDoesNot_AtHalfTheCell()
        {
            DMesh3 m = TiltedCube();
            MeshOffset plain = Run(m, D, false, TolOverD), fb = Run(m, D, true, TolOverD);
            Assert.False(plain.BandCertified);
            Assert.False(plain.FinerCellUsed);
            Assert.Equal(9012, plain.Result.TriangleCount);
            Assert.Equal(0.1, plain.UsedCellSize, 12);

            Assert.True(fb.FinerCellUsed);
            Assert.True(fb.BandCertified);
            Assert.True(fb.BandDeviation <= TolOverD * Math.Abs(D));
            Assert.Equal(0, fb.UncertifiedTriangles);
            Assert.Equal(0.05, fb.UsedCellSize, 12);                      // half the cell
            Assert.Equal(36484, fb.Result.TriangleCount);
            Assert.True(fb.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fb.Result, checkSelfIntersections: true) ?? "");
            Assert.True(fb.PhaseMilliseconds.ContainsKey("fallback"));
        }

        // a block and a plate a little thicker than twice the distance, thinner still at one corner
        static DMesh3 BlockAndPlate(double thickness, double corner)
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-3, -3, -9), new Vector3d(3, 3, -3)), plate = DegenerateFamilies.Box(new Vector3d(-4, -4, 0), new Vector3d(4, 4, thickness));
            foreach (int v in plate.VertexIndices()) { Vector3d p = plate.GetVertex(v); if (p.x > 0 && p.y > 0 && p.z > 1) plate.SetVertex(v, new Vector3d(p.x, p.y, corner)); }
            MeshEditor.Append(m, plate);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            return m;
        }

        // At a small limit of the repair a part of the plate is lost, and half the cell shows more of it, though not all. Where the farthest missing part is at most half as far as before
        // the finer result is kept, and says of itself what is true; else the first one stays
        [Theory]
        [InlineData(2.08, 2.02, true)] [InlineData(2.15, 2.004, false)]
        public void AFinerResultThatIsNotCertified_IsKeptWhereMuchLessIsMissing(double thickness, double corner, bool kept)
        {
            DMesh3 m = BlockAndPlate(thickness, corner);
            Func<bool, bool, MeshOffset> run = (fallback, parallel) => {
                var o = new MeshOffset(m, -1) { MaxMissingRefineCells = 600, FallbackToFinerCell = fallback, UseParallel = parallel };
                Assert.True(o.Compute() || o.ResultStatus == MeshOffset.Status.LargePartMissing);
                return o;
            };
            MeshOffset plain = run(false, true), fb = run(true, true);
            Assert.True(!plain.SurfaceComplete && plain.UncertifiedTriangles == 0 && fb.FinerCellTried);
            Assert.Equal(kept, fb.FinerCellUsed);
            Assert.False(fb.SurfaceComplete || fb.BandCertified);
            if (!kept) { Assert.Equal("", Invariance.Difference(plain.Result, fb.Result)); return; }
            Assert.True(fb.MissingBound <= 0.5 * plain.MissingBound, $"{fb.MissingBound} {plain.MissingBound}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(fb.Result, checkSelfIntersections: true) ?? "");
            double tol = 0.5 * plain.UsedCellSize * (1 + 1e-9);
            var tree = new DMeshAABBTree3(m, true);
            MeshOffset.Cover all = MeshOffset.cover_offset(m, tree, fb.Result, -1, fb.UsedCellSize, tol, true, () => false);
            Assert.True(all.Bound <= fb.MissingBound + 0.01 && all.Missing.Count > 0, $"{all.Bound} {fb.MissingBound}");
            Assert.Equal("", Invariance.Difference(fb.Result, run(true, false).Result));
            DMesh3 first = fb.Result;
            Assert.True(fb.Compute());
            Assert.Equal("", Invariance.Difference(first, fb.Result));
        }

        // the option is on by default (#4492)
        [Fact]
        public void On_IsTheDefault()
        {
            Assert.True(new MeshOffset(TiltedCube(), D).FallbackToFinerCell);
            Assert.False(new MeshOffset(TiltedCube(), D).FinerCellUsed);
        }

        // a result that the plain grid certifies is left alone (no second computation)
        [Fact]
        public void Certified_IsLeftAlone()
        {
            DMesh3 m = TiltedCube();
            MeshOffset off = Run(m, D, false, 0.5), on = Run(m, D, true, 0.5);
            Assert.True(off.BandCertified);
            Assert.False(on.FinerCellUsed);
            Assert.False(on.FinerCellTried);
            Assert.False(on.PhaseMilliseconds.ContainsKey("fallback"));
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        // a tolerance below the floor of the half cell too: the first result is kept, bit for bit
        [Fact]
        public void FinerCellThatDoesNotCertify_KeepsTheFirstResult()
        {
            DMesh3 m = TiltedCube();
            Func<bool, MeshOffset> run = (fb) => { var q = new MeshOffset(m, D) { RefineMissingSurface = false, FallbackToFinerCell = fb, MaxBandSplitDepth = 1, BandTolerance = 0.02 * Math.Abs(D) }; q.Compute(); return q; };
            MeshOffset off = run(false), on = run(true);
            Assert.True(on.FinerCellTried);
            Assert.False(on.BandCertified);
            Assert.False(on.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.BandDeviation, on.BandDeviation);
            Assert.Equal(off.UsedCellSize, on.UsedCellSize);
            Assert.Equal(off.UncertifiedTriangles, on.UncertifiedTriangles);
        }

        // after RefineUncertified certified the result there is nothing to fall back from
        [Fact]
        public void RefinedAndCertified_NoFallback()
        {
            MeshOffset o = Run(TiltedCube(), D, true, TolOverD, true, refine: true);
            Assert.True(o.BandCertified);
            Assert.True(o.RefinedCells > 0);
            Assert.False(o.FinerCellUsed);
            Assert.Equal(0.1, o.UsedCellSize, 12);
        }

        // the finer grid is refused where its stored nodes are over MaxStoredNodes: the first result stays
        [Fact]
        public void FinerGridOverTheNodeLimit_KeepsTheFirstResult()
        {
            DMesh3 m = TiltedCube();
            Func<long, MeshOffset> run = (limit) => {
                var o = new MeshOffset(m, D) { FallbackToFinerCell = true, MaxGridNodes = 1, MaxStoredNodes = limit, BandTolerance = TolOverD * Math.Abs(D) };
                o.Compute();
                return o;
            };
            MeshOffset small = run(70000), big = run(10000000);       // the plain grid stores 33771 nodes
            Assert.Equal(MeshOffset.Status.Success, small.ResultStatus);
            Assert.False(small.FinerCellUsed);
            Assert.True(small.FinerCellTried);
            Assert.Equal(MeshOffset.Status.GridTooLarge, small.FinerCellStatus);
            Assert.False(small.BandCertified);
            Assert.Equal(0.1, small.UsedCellSize, 12);
            Assert.True(big.FinerCellUsed);
            Assert.True(big.FinerCellTried);
            Assert.Equal(MeshOffset.Status.Success, big.FinerCellStatus);
            Assert.True(big.BandCertified);
            Assert.Equal(0.05, big.UsedCellSize, 12);
        }

        [Fact]
        public void Fallback_SerialEqualsParallel()
        {
            DMesh3 m = TiltedCube();
            MeshOffset p = Run(m, D, true, TolOverD, true), s = Run(m, D, true, TolOverD, false);
            Assert.True(p.FinerCellUsed);
            Assert.True(s.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(p.Result, s.Result));
            Assert.Equal(p.BandDeviation, s.BandDeviation);
        }

        // reuse: computing twice on one instance gives the same result, and switching the option off leaves no flag of the earlier runs
        [Fact]
        public void Fallback_ReuseGivesTheSame_AndOptionOffLeavesNoFlag()
        {
            DMesh3 m = TiltedCube();
            var o = new MeshOffset(m, D) { FallbackToFinerCell = true, BandTolerance = TolOverD * Math.Abs(D) };
            o.Compute();
            DMesh3 first = o.Result;
            o.Compute();
            Assert.True(o.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            o.FallbackToFinerCell = false;                               // off again on the same instance: the plain result, no flag left over
            o.Compute();
            Assert.False(o.FinerCellUsed);
            Assert.False(o.FinerCellTried);                              // the flags of the earlier run are reset (F14)
            Assert.Equal(MeshOffset.Status.Success, o.FinerCellStatus);
            Assert.False(o.BandCertified);
            Assert.Equal(9012, o.Result.TriangleCount);
        }

        // the reuse after a run whose finer grid was refused: the flags do not stay (F14)
        [Fact]
        public void Reuse_ResetsTheFinerCellFlagsAfterARefusedFinerGrid()
        {
            var o = new MeshOffset(TiltedCube(), D) { FallbackToFinerCell = true, MaxGridNodes = 1, MaxStoredNodes = 70000, BandTolerance = TolOverD * Math.Abs(D) };
            o.Compute();
            Assert.True(o.FinerCellTried);
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.FinerCellStatus);
            o.FallbackToFinerCell = false;
            o.Compute();
            Assert.False(o.FinerCellTried);
            Assert.Equal(MeshOffset.Status.Success, o.FinerCellStatus);
            Assert.False(o.FinerCellUsed);
        }

        // the default tolerance (BandTolerance 0 = half the used cell, the common case): the finer grid is judged against half the requested cell (F10)
        [Fact]
        public void DefaultTolerance_FallbackCertifiesAtTheToleranceOfTheRequestedCell()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            DMesh3 m = TiltedCube();
            var plain = new MeshOffset(m, D) { MaxBandSplitDepth = 3, FallbackToFinerCell = false };
            plain.Compute();
            var fb = new MeshOffset(m, D) { MaxBandSplitDepth = 3, FallbackToFinerCell = true };
            fb.Compute();
            Assert.False(plain.BandCertified);                           // dev 0.0534 > 0.05 (half the cell 0.1)
            Assert.True(fb.FinerCellUsed);
            Assert.True(fb.BandCertified);
            Assert.Equal(0.05, fb.UsedCellSize, 12);
            Assert.True(fb.BandDeviation <= 0.05);
            Assert.True(fb.BandDeviation > 0.025);                       // a tolerance of a quarter of the requested cell would not have certified it
        }

        // the grid fields of the result are those of the finer grid that was kept (dense or sparse), not those of the first run
        [Fact]
        public void KeptFallback_GridFieldsAreThoseOfTheFinerGrid()
        {
            DMesh3 m = TiltedCube();
            double tol = TolOverD * Math.Abs(D);
            var fb = new MeshOffset(m, D) { FallbackToFinerCell = true, MaxGridNodes = 1000000, BandTolerance = tol };
            fb.Compute();
            var direct = new MeshOffset(m, D) { RelativeCellSize = 0.125, MaxGridNodes = 1000000, BandTolerance = tol };
            direct.Compute();
            Assert.True(fb.FinerCellUsed);
            Assert.Equal(direct.UsedSparseGrid, fb.UsedSparseGrid);
            Assert.Equal(direct.SparseStoredNodes, fb.SparseStoredNodes);
        }

        // a cancel during the finer run returns the first result as a Success, and FinerCellStatus says Cancelled (F9: CancelF reaches the inner run)
        [Fact]
        public void CancelDuringTheFinerRun_KeepsTheFirstResult_AndSaysCancelled()
        {
            DMesh3 m = TiltedCube();
            double tol = TolOverD * Math.Abs(D);
            int n1 = 0;
            var plain = new MeshOffset(m, D) { FallbackToFinerCell = false, UseParallel = false, BandTolerance = tol, CancelF = () => { ++n1; return false; } };
            plain.Compute();
            Assert.False(plain.BandCertified);
            int n = 0;
            var o = new MeshOffset(m, D) { UseParallel = false, BandTolerance = tol, FallbackToFinerCell = true, CancelF = () => ++n > n1 + 1 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.True(o.FinerCellTried);
            Assert.Equal(MeshOffset.Status.Cancelled, o.FinerCellStatus);
            Assert.False(o.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(plain.Result, o.Result));
        }

        // a ball and a plate of which the inset by 0.3 leaves a sheet 0.02 thick. The half cell needs more cells than the plain grid to bring the missing sheet back,
        // so there is a range of MaxMissingRefineCells where only the plain grid is complete (#3930)
        static DMesh3 BallAndPlate()
        {
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 5 };
            DMesh3 m = ball.Generate().MakeDMesh();
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(2.5, 0, 0), new Vector3d(5.5, 3, 0.62)));
            return m;
        }

        static MeshOffset RunPlate(DMesh3 m, double d, int cells, bool fallback, bool parallel = true)
        {
            var o = new MeshOffset(m, d) { RelativeCellSize = 0.5, BandTolerance = 0.05 * Math.Abs(d), MaxMissingRefineCells = cells, FallbackToFinerCell = fallback, UseParallel = parallel, GradedRounds = false };      // (with the steps the finer cell is complete too)
            o.Compute();
            return o;
        }

        [Fact]
        public void FinerCellThatLacksSurface_DoesNotReplaceACompleteResult()
        {
            DMesh3 m = BallAndPlate();
            MeshOffset off = RunPlate(m, -0.3, 8000, false), on = RunPlate(m, -0.3, 8000, true);
            Assert.True(off.SurfaceComplete);
            Assert.False(off.BandCertified);
            Assert.True(on.FinerCellTried);
            Assert.False(on.FinerCellUsed);
            Assert.True(on.SurfaceComplete);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void FinerCellThatLacksSurface_Pow2Frames_KeepTheFirstResult()
        {
            DMesh3 m = BallAndPlate();
            MeshOffset off = RunPlate(m, -0.3, 8000, false);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                MeshOffset r = RunPlate(Invariance.Transformed(m, sim), sim.ApplyLength(-0.3), 8000, true);
                Assert.False(r.FinerCellUsed, sim.Name);
                Assert.Equal("", Invariance.Difference(off.Result, Invariance.MappedBack(r.Result, sim)));
            }
        }

        // both runs lack surface: the finer one, within the band and with the smaller bound, is still kept
        [Fact]
        public void FinerCellThatLacksLess_StillReplacesAnIncompleteResult()
        {
            DMesh3 m = BallAndPlate();
            MeshOffset off = RunPlate(m, -0.3, 2000, false), on = RunPlate(m, -0.3, 2000, true);
            Assert.False(off.SurfaceComplete);
            Assert.True(on.FinerCellUsed);
            Assert.False(on.SurfaceComplete);
            Assert.False(on.BandCertified);
            Assert.True(on.MissingBound <= off.MissingBound);
            Assert.True(on.BandDeviation <= 0.015);
            Assert.Equal("", Invariance.Difference(on.Result, RunPlate(m, -0.3, 2000, true, false).Result));
        }

        // both runs lack surface and the finer one has the far larger bound (4.2 against 0.07): the first result stays (#3930, case from the review)
        [Fact]
        public void FinerCellThatLacksMore_KeepsTheFirstResult()
        {
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1.5, EdgeVertices = 4 };
            DMesh3 m = ball.Generate().MakeDMesh();
            MeshEditor.Append(m, DegenerateFamilies.Box(new Vector3d(2.5, -0.25, 0), new Vector3d(4.75, 3.25, 0.63)));
            Func<bool, MeshOffset> run = (fb) => {
                var q = new MeshOffset(m, -0.3) { RelativeCellSize = 0.5, BandTolerance = 0.02, MaxMissingRefineCells = 1400, FallbackToFinerCell = fb };
                q.Compute();
                return q;
            };
            MeshOffset off = run(false), on = run(true);
            Assert.False(off.SurfaceComplete);
            Assert.True(on.FinerCellTried);
            Assert.False(on.FinerCellUsed);
            Assert.Equal(off.MissingBound, on.MissingBound);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
        }

        [Fact]
        public void Fallback_Pow2Frames_BitIdentical()
        {
            DMesh3 m = TiltedCube();
            MeshOffset r0 = Run(m, D, true, TolOverD);
            Assert.True(r0.FinerCellUsed);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset r = Run(t, sim.ApplyLength(D), true, TolOverD);
                Assert.True(r.FinerCellUsed, sim.Name);
                Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(r.Result, sim)));
                Assert.Equal(r0.BandDeviation, r.BandDeviation / sim.Scale);
            }
        }
    }
}
