using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.AllowCoarserCell (#2623/#2624): after a GridTooLarge the offset is computed once more with the cell half of |Distance|; a Success result replaces
    /// the failure. A tilted cube inset by 0.4 stores 33771 nodes at the cell 0.1 (MaxGridNodes 1 forces the sparse grid); with MaxStoredNodes 20000 that grid is
    /// refused and the coarse grid (cell 0.2) fits.
    /// </summary>
    public class MeshOffsetCoarserCellTests
    {
        const double D = -0.4;

        static DMesh3 TiltedCube()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1.5, -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            return m;
        }

        static MeshOffset Run(DMesh3 m, double d, bool allow, long storedLimit = 20000, bool parallel = true, double relCell = 0)
        {
            var o = new MeshOffset(m, d) { AllowCoarserCell = allow, MaxGridNodes = 1, MaxStoredNodes = storedLimit, UseParallel = parallel };
            if (relCell > 0) o.RelativeCellSize = relCell;
            o.Compute();
            return o;
        }

        [Fact]
        public void Off_IsTheDefault_AndGridTooLargeStays()
        {
            Assert.False(new MeshOffset(TiltedCube(), D).AllowCoarserCell);
            MeshOffset o = Run(TiltedCube(), D, false);
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
            Assert.Null(o.Result);
            Assert.False(o.CoarserCellTried);
            Assert.False(o.CoarserCellUsed);
        }

        [Fact]
        public void On_GridTooLarge_BecomesASuccessAtHalfOfTheDistance()
        {
            MeshOffset o = Run(TiltedCube(), D, true);
            Assert.Equal(MeshOffset.Status.Success, o.ResultStatus);
            Assert.True(o.CoarserCellTried);
            Assert.True(o.CoarserCellUsed);
            Assert.Equal(MeshOffset.Status.Success, o.CoarserCellStatus);
            Assert.Equal(0.2, o.UsedCellSize, 12);                          // half of |D|
            Assert.True(o.Result.IsClosed());
            Assert.Equal(0, o.NonManifoldTriangles);
            Assert.True(o.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
            Assert.True(o.BandCertified);                                    // tolerance: half of the coarse cell, 0.1
            Assert.True(o.BandDeviation <= 0.1);
            Assert.True(o.PhaseMilliseconds.ContainsKey("coarser"));
            // the coarse result is the one a direct run with that cell gives (the same code path, same grid)
            var direct = new MeshOffset(TiltedCube(), D) { RelativeCellSize = 0.5, MaxGridNodes = 1, MaxStoredNodes = 20000 };
            direct.Compute();
            Assert.Equal("", Invariance.Difference(direct.Result, o.Result));
            Assert.Equal(direct.BandDeviation, o.BandDeviation);
        }

        [Fact]
        public void UserTolerance_IsKept()
        {
            using var loose = new CentreBoundsOnly();     // (the case needs triangles that this bound does not certify)
            // reference run at the default tolerance, then a requested tolerance on the other side of its bound:
            // the coarse run must be judged against the requested one (a retry that drops it gives the reference verdict)
            MeshOffset Coarse(double tol)
            {
                var o = new MeshOffset(TiltedCube(), D) { AllowCoarserCell = true, MaxGridNodes = 1, MaxStoredNodes = 20000, BandTolerance = tol, MaxBandSplitDepth = 1 };
                o.Compute();
                Assert.True(o.CoarserCellUsed);
                return o;
            }
            MeshOffset reference = Coarse(0);
            double bound = reference.BandDeviation;
            MeshOffset other = Coarse(reference.BandCertified ? 0.5 * bound : 2 * bound);
            Assert.NotEqual(reference.BandCertified, other.BandCertified);
        }

        [Fact]
        public void CellAlreadyHalfTheDistance_IsNotRetried()
        {
            MeshOffset o = Run(TiltedCube(), D, true, storedLimit: 100, relCell: 0.5);
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
            Assert.False(o.CoarserCellTried);
            Assert.False(o.CoarserCellUsed);
        }

        [Fact]
        public void CoarseGridOverTheLimitToo_KeepsGridTooLarge()
        {
            MeshOffset o = Run(TiltedCube(), D, true, storedLimit: 100);
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
            Assert.True(o.CoarserCellTried);
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.CoarserCellStatus);
            Assert.False(o.CoarserCellUsed);
            Assert.Null(o.Result);
        }

        // another first failure (an open input here) is not a GridTooLarge: no retry, the status stays
        [Fact]
        public void OtherFirstFailure_IsNotRetried()
        {
            DMesh3 m = TiltedCube();
            m.RemoveTriangle(0);                                              // open: NotClosed
            var o = new MeshOffset(m, D) { AllowCoarserCell = true, MaxGridNodes = 1, MaxStoredNodes = 20000 };
            o.Compute();
            Assert.Equal(MeshOffset.Status.NotClosed, o.ResultStatus);
            Assert.False(o.CoarserCellTried);
            Assert.False(o.CoarserCellUsed);
            Assert.Null(o.Result);
        }

        [Fact]
        public void SuccessfulFirstRun_IsLeftAlone()
        {
            DMesh3 m = TiltedCube();
            MeshOffset off = Run(m, D, false, storedLimit: 10000000), on = Run(m, D, true, storedLimit: 10000000);
            Assert.False(on.CoarserCellTried);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.BandDeviation, on.BandDeviation);
        }

        [Fact]
        public void SerialEqualsParallel()
        {
            DMesh3 m = TiltedCube();
            MeshOffset p = Run(m, D, true, parallel: true), s = Run(m, D, true, parallel: false);
            Assert.True(p.CoarserCellUsed);
            Assert.True(s.CoarserCellUsed);
            Assert.Equal("", Invariance.Difference(p.Result, s.Result));
            Assert.Equal(p.BandDeviation, s.BandDeviation);
        }

        // reuse: twice on one instance gives the same; switching the option off on that instance leaves GridTooLarge and no flag
        [Fact]
        public void Reuse_GivesTheSame_AndFlagsAreReset()
        {
            var o = new MeshOffset(TiltedCube(), D) { AllowCoarserCell = true, MaxGridNodes = 1, MaxStoredNodes = 20000 };
            o.Compute();
            DMesh3 first = o.Result;
            o.Compute();
            Assert.True(o.CoarserCellUsed);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            o.AllowCoarserCell = false;
            o.Compute();
            Assert.Equal(MeshOffset.Status.GridTooLarge, o.ResultStatus);
            Assert.False(o.CoarserCellUsed);
            Assert.False(o.CoarserCellTried);
            Assert.Null(o.Result);
        }

        [Fact]
        public void Pow2Frames_BitIdentical()
        {
            DMesh3 m = TiltedCube();
            MeshOffset r0 = Run(m, D, true);
            Assert.True(r0.CoarserCellUsed);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset r = Run(t, sim.ApplyLength(D), true);
                Assert.True(r.CoarserCellUsed, sim.Name);
                Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(r.Result, sim)));
                Assert.Equal(r0.BandDeviation, r.BandDeviation / sim.Scale);
            }
        }

        [Fact]
        public void CancelledRun_IsNotRetried()
        {
            int calls = 0;
            var o = new MeshOffset(TiltedCube(), D) { AllowCoarserCell = true, MaxGridNodes = 1, MaxStoredNodes = 20000 };
            o.CancelF = () => false;
            o.Compute();
            Assert.True(o.CoarserCellUsed);
            var c = new MeshOffset(TiltedCube(), D) { AllowCoarserCell = true, MaxGridNodes = 1, MaxStoredNodes = 20000 };
            c.CancelF = () => ++calls > 0;                                  // cancelled from the start
            c.Compute();
            Assert.False(c.CoarserCellUsed);
            Assert.NotEqual(MeshOffset.Status.Success, c.ResultStatus);
        }
    }
}
