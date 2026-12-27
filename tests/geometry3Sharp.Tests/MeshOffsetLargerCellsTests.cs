using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshOffset.LargerCells (#3201): cells up to four times as large where the offset surface is nearly flat, with the certificate, the check and the repair of the grid of one size.
    /// </summary>
    [Collection("LargeCellContour switches")]
    public class MeshOffsetLargerCellsTests
    {
        const double Ad = 0.1, H = 0.025;

        // a block with a plate that is 2 |d| + cells cells thick, turned so that nothing lies along the grid: inwards a sheet of that many cells is left of the plate
        static DMesh3 BlockWithPlate(double cells, double size = 1)
        {
            DMesh3 a = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(0.35 * size * Vector3d.One, 0.35 * size * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 b = new TrivialBox3Generator { NoSharedVertices = false, Box = new Box3d(new Vector3d(0.8 * size, 0.36 * size, 0.35 * size), new Vector3d(0.35 * size, 0.25 * size, Ad + 0.5 * cells * H)) }.Generate().MakeDMesh();
            var u = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(u.Compute());
            MeshTransforms.Rotate(u.Result, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25));
            return u.Result;
        }

        static MeshOffset Run(DMesh3 m, double d, bool larger, Action<MeshOffset> set = null)
        {
            var o = new MeshOffset(m, d) { RelativeCellSize = 0.25, LargerCells = larger };
            set?.Invoke(o);
            Assert.True(o.Compute(), o.ResultStatus.ToString());
            return o;
        }

        static void AssertGood(MeshOffset o)
        {
            Assert.True(o.UsedLargerCells, o.LargerReason);
            Assert.True(o.BandCertified && o.SurfaceComplete && o.SelfIntersectionFree, $"{o.UncertifiedTriangles} uncertified, deviation {o.BandDeviation / o.UsedCellSize} cells, {o.MissingPoints} missing, bound {o.MissingBound / o.UsedCellSize}, crossing free {o.SelfIntersectionFree} {o.RefineRejectReason}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "");
        }

        [Fact]
        public void OffByDefault()
        {
            var o = new MeshOffset(BlockWithPlate(3), Ad);
            Assert.False(o.LargerCells);
            Assert.True(o.Compute());
            Assert.False(o.UsedLargerCells);
        }

        [Theory]
        [InlineData(Ad)] [InlineData(-Ad)]
        public void FlatParts_GetFewerTriangles_AndTheSameCertificate(double d)
        {
            DMesh3 m = BlockWithPlate(4, 2);
            MeshOffset one = Run(m, d, false), larger = Run(m, d, true);
            AssertGood(larger);
            Assert.True(one.BandCertified);
            Assert.True(1.5 * larger.Result.TriangleCount < one.Result.TriangleCount, $"{larger.Result.TriangleCount} of {one.Result.TriangleCount}");
            Assert.True(larger.BandDeviation <= larger.BandTolerance || larger.BandDeviation <= 0.5 * H * (1 + 1e-9));
            double volume = MeshMeasurements.VolumeArea(one.Result, one.Result.TriangleIndices(), one.Result.GetVertex).x;
            Assert.Equal(volume, MeshMeasurements.VolumeArea(larger.Result, larger.Result.TriangleIndices(), larger.Result.GetVertex).x, 2);
        }

        // a sheet thinner than a cell: found missing, and brought back as on the grid of one size. Only the part around it is contoured again
        [Theory]
        [InlineData(0.4)] [InlineData(0.2)]
        public void AMissingSheet_IsRepaired(double cells)
        {
            DMesh3 m = BlockWithPlate(cells);
            Assert.False(Run(m, -Ad, true, o => o.RefineMissingSurface = false).SurfaceComplete);
            MeshOffset one = Run(m, -Ad, false), larger = Run(m, -Ad, true);
            Assert.True(one.SurfaceComplete);
            AssertGood(larger);
            Assert.True(larger.MissingRefineFactor > 1);
            Assert.Equal(1, larger.LargerJoined);
            Assert.Equal(0, larger.LargerWholeAgain);
            Assert.True(larger.Result.TriangleCount < one.Result.TriangleCount);

            // the same with everything contoured again
            MeshOffset whole = Run(m, -Ad, true, o => o.LargerWholeForTests = true);
            AssertGood(whole);
            Assert.Equal(1, whole.LargerWholeAgain);
            Assert.Equal(whole.MissingRefineFactor, larger.MissingRefineFactor);
            Assert.Equal(whole.BandDeviation, larger.BandDeviation);
        }

        // the certificate of a mesh that was put together is that of the mesh as a whole, measured from the beginning
        [Fact]
        public void TheReusedDeviations_AreThoseOfTheWholeMesh()
        {
            DMesh3 m = BlockWithPlate(0.4);
            MeshOffset o = Run(m, -Ad, true);
            Assert.Equal(1, o.LargerJoined);
            int uncertified;
            double again = MeshOffset.band_deviation(m, new DMeshAABBTree3(m, true), o.Result, -Ad, o.BandDeviation * (1 + 1e-9), 12, true, out uncertified, null, 0, () => false);
            Assert.Equal(0, uncertified);
            Assert.True(again <= o.BandDeviation * (1 + 1e-9), $"{again} above {o.BandDeviation}");
        }

        [Theory]
        [InlineData(4, Ad)] [InlineData(0.4, -Ad)]
        public void EveryRun_GivesTheSame(double cells, double d)
        {
            DMesh3 m = BlockWithPlate(cells);
            MeshOffset o = Run(m, d, true), serial = Run(m, d, true, x => x.UseParallel = false);
            AssertGood(o);
            var first = new DMesh3(o.Result);
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal(o.BandDeviation, serial.BandDeviation);
            Assert.Equal(o.MissingBound, serial.MissingBound);
            Assert.True(o.Compute());      // (once more with the same instance)
            Assert.Equal("", Invariance.Difference(first, o.Result));
            Assert.True(o.UsedLargerCells);
            o.LargerCells = false;
            Assert.True(o.Compute());
            Assert.False(o.UsedLargerCells);
            Assert.Equal("", Invariance.Difference(Run(m, d, false).Result, o.Result));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EveryFrame_IsCertifiedAsWithOneSize_AndPowersOfTwoGiveTheSameBits(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (var (cells, d) in new[] { (4.0, Ad), (0.4, -Ad) }) {
                DMesh3 m = BlockWithPlate(cells);
                MeshOffset o = Run(Invariance.Transformed(m, sim), sim.ApplyLength(d), true);
                MeshOffset one = Run(Invariance.Transformed(m, sim), sim.ApplyLength(d), false);
                // (far from the origin the repair may not fit to the grid with larger cells, or the way back costs the certificate, with cells of one size too)
                if (o.UsedLargerCells && one.BandCertified) AssertGood(o);
                else {
                    Assert.True(sim.Translation != Vector3d.Zero, o.LargerReason);
                    Assert.True(o.SurfaceComplete && o.SelfIntersectionFree && o.UncertifiedTriangles == 0 && o.BandDeviation <= 0.501 * o.UsedCellSize, $"{o.BandDeviation / o.UsedCellSize} cells");
                }
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(Run(m, d, true).Result, Invariance.MappedBack(o.Result, sim)));
            }
        }

        // where nearly every cell has to be small the larger ones save nothing: the grid of one size, with the same result as without the option
        [Fact]
        public void TooFewLargerCells_GiveTheGridOfOneSize()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 0.3, EdgeVertices = 12 }.Generate().MakeDMesh();
            MeshOffset o = Run(m, Ad, true, x => x.MaxLargerShare = 0.1);
            Assert.False(o.UsedLargerCells);
            Assert.Equal("too few larger cells", o.LargerReason);
            Assert.Equal("", Invariance.Difference(Run(m, Ad, false).Result, o.Result));
        }

        // the points on the edges of the grid leave nearly no thin triangles
        [Fact]
        public void ThinTriangles_AreRare()
        {
            int thin = 0, all = 0, found = 0;
            foreach (int k in Enumerable.Range(0, 6)) {
                DMesh3 m = BlockWithPlate(3);
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(3, 1, 2).Normalized, 11 * k));
                MeshOffset o = Run(m, Ad, true);
                AssertGood(o);
                found += o.LargerMaker.ThinFound;
                foreach (int t in o.Result.TriangleIndices()) {
                    Index3i v = o.Result.GetTriangle(t);
                    ++all;
                    for (int j = 0; j < 3; ++j) {
                        Vector3d p = o.Result.GetVertex(v[j]);
                        if ((o.Result.GetVertex(v[(j + 1) % 3]) - p).Normalized.AngleD((o.Result.GetVertex(v[(j + 2) % 3]) - p).Normalized) < 1) { ++thin; break; }
                    }
                }
            }
            Assert.True(found > 5, found + " before");
            Assert.True(thin <= 0.0002 * all + 1, $"{thin} of {all}");
        }

        [Fact]
        public void Cancelled_AtAnyPlace_SaysSo()
        {
            DMesh3 m = BlockWithPlate(0.4);
            int asked = 0;
            Run(m, -Ad, true, o => { o.UseParallel = false; o.CancelF = () => { ++asked; return false; }; });
            for (int k = 1; k <= 6; ++k) {
                int left = (int)(asked * (long)k / 7);
                var o = new MeshOffset(m, -Ad) { RelativeCellSize = 0.25, LargerCells = true, UseParallel = false };
                o.CancelF = () => --left < 0;
                o.Compute();
                Assert.True(o.ResultStatus == MeshOffset.Status.Cancelled || (o.Result != null && o.RefineRejectReason == "cancelled"), $"{k}: {o.ResultStatus} {o.RefineRejectReason}");
            }
        }
    }
}
