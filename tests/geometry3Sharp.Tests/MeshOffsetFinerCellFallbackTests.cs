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

        // the option is off by default and then changes nothing
        [Fact]
        public void Off_IsTheDefault()
        {
            Assert.False(new MeshOffset(TiltedCube(), D).FallbackToFinerCell);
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
            MeshOffset off = Run(m, D, false, 0.02), on = Run(m, D, true, 0.02);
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
        public void Fallback_SerialEqualsParallel_AndReuseGivesTheSame()
        {
            DMesh3 m = TiltedCube();
            MeshOffset p = Run(m, D, true, TolOverD, true), s = Run(m, D, true, TolOverD, false);
            Assert.True(p.FinerCellUsed);
            Assert.True(s.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(p.Result, s.Result));
            Assert.Equal(p.BandDeviation, s.BandDeviation);

            var o = new MeshOffset(m, D) { FallbackToFinerCell = true, BandTolerance = TolOverD * Math.Abs(D) };
            o.Compute();
            DMesh3 first = o.Result;
            o.Compute();
            Assert.True(o.FinerCellUsed);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            o.FallbackToFinerCell = false;                               // off again on the same instance: the plain result, no flag left over
            o.Compute();
            Assert.False(o.FinerCellUsed);
            Assert.False(o.BandCertified);
            Assert.Equal(9012, o.Result.TriangleCount);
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
