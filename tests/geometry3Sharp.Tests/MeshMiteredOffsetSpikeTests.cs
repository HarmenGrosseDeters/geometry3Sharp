using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using static gs.MeshMiteredOffset;
namespace geometry3Sharp.Tests
{
    // (#3134) A mitered offset could be a Success with a spike of several d on a flat or smooth face: a corner piece ran past the edges of its vertex, where nothing cut it at the offset planes of the
    // faces there. The distance check allows sqrt(3) * MiterLimit everywhere and does not see it. Public API only. The checks here do not use the library's own cut or check
    public class MeshMiteredOffsetSpikeTests
    {
        static DMesh3 Offset(DMesh3 m, OffsetModes mode, double d, double miterLimit, string label)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = d, MiterLimit = miterLimit };
            op.Compute();
            Assert.True(op.Status == OffsetStatus.Success, label + ": " + op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            return op.Result;
        }

        static DMesh3 OffsetWithoutSpikes(DMesh3 m, OffsetModes mode, double d, double miterLimit, string label)
        {
            DMesh3 result = Offset(m, mode, d, miterLimit, label);
            double spike = MiterPieces.LargestSpike(m, result, mode, d, miterLimit);
            Assert.True(spike == 0, label + ": a spike of " + spike + " d");
            var oracle = MiteredOffsetOracle.CheckSampledContainment(m, result, mode, d, miterLimit);
            Assert.True(oracle.Passed, label + ": " + oracle.FailureSummary);
            return result;
        }

        // the bar of the report: a vertex on its chamfer edge, moved by at most 1e-4 d, changed the offset by a spike of 3.8 d (MiterLimit 2: 1.9 d)
        [Theory]
        [InlineData(OffsetModes.Outward, 4)]
        [InlineData(OffsetModes.DoubleSided, 4)]
        [InlineData(OffsetModes.Outward, 2)]
        [InlineData(OffsetModes.DoubleSided, 2)]
        public void AVertexMovedByAHair_DoesNotChangeTheOffset(OffsetModes mode, double miterLimit)
        {
            DMesh3 straight = Offset(SpikeShapes.ChamferedBar(0, 0), mode, 1, miterLimit, "straight");
            foreach (double along in new[] { 0, 0.25, 1 })
                foreach (double into in new[] { -1e-6, -1e-4 })
                {
                    string label = along + " " + into;
                    DMesh3 moved = Offset(SpikeShapes.ChamferedBar(along, into), mode, 1, miterLimit, label);
                    AxisAlignedBox3d a = straight.CachedBounds, b = moved.CachedBounds;
                    Assert.True(a.Min.Distance(b.Min) < 1e-3 && a.Max.Distance(b.Max) < 1e-3, label + ": " + b);
                    Assert.Equal(Invariance.Volume(straight), Invariance.Volume(moved), 2e-3);
                }
        }

        // a convex solid with needle faces: two nearly opposite edges at a vertex left a long flat tip between them (2.4 to 2.8 d)
        [Theory]
        [InlineData(2, 55.40100)]
        [InlineData(16, 129.04832)]
        [InlineData(40, 101.51887)]
        [InlineData(42, 49.95481)]
        public void ConvexSolidWithNeedles_HasNoSpikeAndKeepsItsMiters(int seed, double volume) =>
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(SpikeShapes.Hull(seed, thin: true), OffsetModes.Outward, 1, 4, "hull " + seed)), 5e-4);

        // the miters of a sharp convex solid stay whole: the offset of a regular tetrahedron is the tetrahedron scaled about its centre, with corners at 3 d. Halving one edge changes nothing
        [Fact]
        public void TrueMitersStay()
        {
            var m = new DMesh3();
            foreach (var (x, y, z) in new[] { (1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1) }) m.AppendVertex(new Vector3d(x, y, z));
            foreach (var (a, b, c) in new[] { (0, 1, 2), (0, 3, 1), (0, 2, 3), (1, 3, 2) }) m.AppendTriangle(a, b, c);
            double inner = 1 / Math.Sqrt(3), volume = 8.0 / 3 * Math.Pow((inner + 0.5) / inner, 3);
            Assert.Equal(8.0 / 3, Invariance.Volume(m), 1e-12);
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(m, OffsetModes.Outward, 0.5, 4, "tetrahedron")), 1e-6);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(0, 1, out DMesh3.EdgeSplitInfo _));
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(new DMesh3(m, true), OffsetModes.Outward, 0.5, 4, "with a split edge")), 1e-6);
        }

        // vertices with convex and concave edges. The volumes: what the cut leaves next to a spike, above all the miters over the ridges of the vertex, stays
        [Theory]
        [InlineData(7, 107.87284)]
        [InlineData(13, 134.31183)]
        [InlineData(21, 95.23383)]
        [InlineData(27, 129.25162)]
        [InlineData(37, 139.33721)]
        public void Shell_HasNoSpikeAndKeepsItsMiters(int seed, double volume) =>
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(SpikeShapes.Shell(seed, 0.5), OffsetModes.Outward, 1, 4, "shell " + seed)), 5e-4);

        // the corners of one side of a sheet came out on its other side
        [Theory]
        [InlineData(49, 54.26994)]
        [InlineData(105, 77.39623)]
        [InlineData(142, 42.24522)]
        [InlineData(272, 36.89690)]
        [InlineData(597, 46.75452)]
        public void OpenSheet_HasNoSpikeAndKeepsItsMiters(int seed, double volume) =>
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(SpikeShapes.OpenSheet(seed, thin: true), OffsetModes.DoubleSided, 1, 4, "sheet " + seed)), 5e-4);

        // a sheet ends flat at its rim. Where a fold runs into the rim, the corner of one side ran on past it (1.8 to 2.9 d), held by the planes of the folded faces only
        [Theory]
        [InlineData(0, 75.89393)]
        [InlineData(21, 37.38974)]
        [InlineData(26, 43.06472)]
        [InlineData(33, 69.07581)]
        [InlineData(40, 47.56975)]
        [InlineData(129, 50.26801)]
        public void FoldsAtTheRimOfASheet_DoNotRunPastIt(int seed, double volume) =>
            Assert.Equal(volume, Invariance.Volume(OffsetWithoutSpikes(SpikeShapes.HeightField(seed, 0), OffsetModes.DoubleSided, 1, 4, "height field " + seed)), 5e-4);

        // a corner is convex and covers its ridges, so a flat bulge between two of them can stay. That is no reason to refuse the result
        [Fact]
        public void ASmallBulgeBetweenTwoRidges_IsNotRefused()
        {
            DMesh3 m = SpikeShapes.HeightField(136, 0);
            Assert.InRange(MiterPieces.LargestSpike(m, Offset(m, OffsetModes.DoubleSided, 1, 4, "height field 136"), OffsetModes.DoubleSided, 1, 4), 1.05, 1.1);
        }

        // the corner under a thin plate came out of its top: 2.03 d for a plate of 1.5 d
        [Theory]
        [InlineData(16, 1.0)]
        [InlineData(16, 1.5)]
        public void CornerUnderAThinPlate_DoesNotComeOutOfItsTop(int sides, double thickness)
        {
            DMesh3 m = SpikeShapes.FootedPlate(sides, 0.015, thickness);
            foreach (var mode in new[] { OffsetModes.Outward, OffsetModes.DoubleSided })
                Assert.Equal(thickness + 1, OffsetWithoutSpikes(m, mode, 1, 4, "plate " + mode).CachedBounds.Max.z, 1e-6);
        }

        [Theory]
        [InlineData("bar")]
        [InlineData("hull")]
        [InlineData("sheet")]
        [InlineData("rim")]
        public void InvarianceAndReuse(string shape)
        {
            DMesh3 m = shape == "bar" ? SpikeShapes.ChamferedBar(0.25, -1e-4) : shape == "hull" ? SpikeShapes.Hull(16, thin: true)
                : shape == "rim" ? SpikeShapes.HeightField(26, 0) : SpikeShapes.OpenSheet(142, thin: true);
            OffsetModes mode = shape == "sheet" || shape == "rim" ? OffsetModes.DoubleSided : OffsetModes.Outward;
            DMesh3 first = OffsetWithoutSpikes(m, mode, 1, 4, "first");
            double v = Invariance.Volume(first);
            foreach (Similarity sim in Similarity.All())
            {
                DMesh3 back = Invariance.MappedBack(Offset(Invariance.Transformed(m, sim), mode, sim.ApplyLength(1), 4, sim.Name), sim);
                Assert.True(Math.Abs(Invariance.Volume(back) - v) < 1e-4 * v, sim.Name + ": " + Invariance.Volume(back) + " instead of " + v);
                double spike = MiterPieces.LargestSpike(m, back, mode, 1, 4);
                Assert.True(spike == 0, sim.Name + ": a spike of " + spike + " d");
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(first, back));
            }
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = mode, Distance = 1 };
            Assert.True(op.Compute() && op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }
    }
}
