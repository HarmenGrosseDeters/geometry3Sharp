using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.RefineUncertified (#2623, docs/design/MESH_OFFSET_CREASE_BAND.md): the cells around the uncertified triangles are contoured once at half the
    /// cell and the result is kept if its band bound is lower. The tolerance is set below the bound of the plain grid (BandTolerance) so that a rotated cube is
    /// band-uncertified on its creases; refining brings it down. Off by default, so nothing changes unless it is on.
    /// </summary>
    public class MeshOffsetRefineUncertifiedTests
    {
        const double D = -0.4, TolOverD = 0.09;

        static DMesh3 TiltedCube()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1.5, -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 53));
            return m;
        }

        static MeshOffset Run(DMesh3 m, double d, bool refine, bool parallel = true, double tolOverD = TolOverD)
        {
            var o = new MeshOffset(m, d) { RefineUncertified = refine, UseParallel = parallel, BandTolerance = tolOverD * Math.Abs(d) };
            o.Compute();
            return o;
        }

        [Fact]
        public void TiltedCube_Refined_CertifiesWhereThePlainGridDoesNot_AndIsClean()
        {
            DMesh3 m = TiltedCube();
            MeshOffset plain = Run(m, D, false), refined = Run(m, D, true);
            Assert.Equal(MeshOffset.Status.Success, plain.ResultStatus);
            Assert.False(plain.BandCertified);          // fails on master's grid: the tolerance is below its bound
            Assert.True(plain.UncertifiedTriangles > 0);
            Assert.Equal(0, plain.RefinedCells);
            Assert.Equal(0, plain.RefineFlaggedCells);

            Assert.Equal(MeshOffset.Status.Success, refined.ResultStatus);
            Assert.True(refined.BandCertified);
            Assert.True(refined.BandDeviation <= TolOverD * Math.Abs(D));
            Assert.True(refined.RefinedCells > 0);
            Assert.True(refined.RefineFlaggedCells >= refined.RefinedCells);
            Assert.Equal(0, refined.UncertifiedTriangles);
            Assert.True(refined.SelfIntersectionFree);
            Assert.Equal(0, refined.NonManifoldTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(refined.Result, checkSelfIntersections: true) ?? "");
            // only the flagged cells carry more triangles
            Assert.True(refined.Result.TriangleCount > plain.Result.TriangleCount);
            Assert.True(refined.Result.TriangleCount < 1.5 * plain.Result.TriangleCount);   // measured 1.10
        }

        [Fact]
        public void TiltedCube_TightTolerance_NeedsTheSecondRound()
        {
            DMesh3 m = TiltedCube();
            // 0.07 d: a half cell leaves 3 triangles (bound 0.074 d), the quarter cell around them is tried (kept: a lower bound), 0.08 d: the quarter cell round certifies
            MeshOffset one = Run(m, D, true, true, 0.09), two = Run(m, D, true, true, 0.08);
            Assert.Equal(1, one.RefineRounds);
            Assert.True(one.BandCertified);
            Assert.Equal(MeshOffset.Status.Success, two.ResultStatus);
            Assert.True(two.RefineRounds >= 1);
            Assert.True(two.BandCertified);
            MeshOffset tight = Run(m, D, true, true, 0.07);
            Assert.Equal(2, tight.RefineRounds);                    // a second round kept: lower bound than after the first
            Assert.True(tight.BandDeviation < Run(m, D, false, true, 0.07).BandDeviation);
            Assert.Equal(0, Run(m, D, false, true, 0.07).RefineRounds);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tight.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void Off_IsTheDefault_AndOnWithACertifiedResultChangesNothing()
        {
            Assert.False(new MeshOffset(TiltedCube(), D).RefineUncertified);
            DMesh3 m = TiltedCube();
            // a tolerance the plain grid meets: nothing to refine, the same bits
            MeshOffset off = Run(m, D, false, true, 0.5), on = Run(m, D, true, true, 0.5);
            Assert.True(off.BandCertified);
            Assert.Equal(0, on.RefineFlaggedCells);
            Assert.Equal("", Invariance.Difference(off.Result, on.Result));
            Assert.Equal(off.BandDeviation, on.BandDeviation);
        }

        [Fact]
        public void Refined_SerialEqualsParallel_AndReuseGivesTheSame()
        {
            DMesh3 m = TiltedCube();
            MeshOffset p = Run(m, D, true, true), s = Run(m, D, true, false);
            Assert.True(p.RefinedCells > 0);
            Assert.Equal("", Invariance.Difference(p.Result, s.Result));
            Assert.Equal(p.BandDeviation, s.BandDeviation);
            Assert.Equal(p.RefinedCells, s.RefinedCells);

            var o = new MeshOffset(m, D) { RefineUncertified = true, BandTolerance = TolOverD * Math.Abs(D) };
            o.Compute();
            DMesh3 first = o.Result; int refined = o.RefinedCells;
            o.Compute();
            Assert.Equal(refined, o.RefinedCells);
            Assert.Equal("", Invariance.Difference(first, o.Result));
            // the option off again on the same instance: the plain result, no refinement left over
            o.RefineUncertified = false;
            o.Compute();
            Assert.Equal(0, o.RefinedCells);
            Assert.Equal(0, o.RefineFlaggedCells);
            Assert.False(o.BandCertified);
        }

        [Fact]
        public void Refined_Pow2Frames_BitIdentical()
        {
            DMesh3 m = TiltedCube();
            MeshOffset r0 = Run(m, D, true);
            Assert.True(r0.RefinedCells > 0);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset r = Run(t, sim.ApplyLength(D), true);
                Assert.Equal(r0.RefinedCells, r.RefinedCells);
                Assert.Equal("", Invariance.Difference(r0.Result, Invariance.MappedBack(r.Result, sim)));
                Assert.Equal(r0.BandDeviation, r.BandDeviation / sim.Scale);
            }
        }

        [Fact]
        public void Refined_OtherFrames_NoWorseThanThePlainGrid_AndClean()
        {
            DMesh3 m = TiltedCube();
            foreach (Similarity sim in Similarity.All()) {
                if (sim.IsExact) continue;
                DMesh3 t = Invariance.Transformed(m, sim);
                MeshOffset plain = Run(t, sim.ApplyLength(D), false), r = Run(t, sim.ApplyLength(D), true);
                Assert.Equal(MeshOffset.Status.Success, r.ResultStatus);
                Assert.True(r.BandDeviation <= plain.BandDeviation, sim.Name);      // (the exact frames certify; here the rounding of the frame may leave a triangle)
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Result, checkSelfIntersections: true) ?? "");
            }
        }
    }
}
