using System;
using g3;
using gs;
using Xunit;
namespace geometry3Sharp.Tests
{
    // (#2363) The pieces added where a region of shared cells ends (MeshMiteredOffset.BisectorCaps.cs, find_mixed_border_verts)
    public class MeshMiteredOffsetSharedCellBorderInternalTests
    {
        static MeshMiteredOffset Shell(DMesh3 m, double d, bool cells = true)
        {
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d, BisectorCapsEnabled = cells };
            op.Compute();
            Assert.True(op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Status + " " + op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
            return op;
        }

        [Fact]
        public void MixedBorder_AddsPiecesOnlyThere_AndKeepsTheShellOfTheOrdinaryPieces()
        {
            const double d = 0.2;
            DMesh3 m = MeshMiteredOffsetSharedCellBorderTests.Barrel(14, 8, 13, 0.3, true);
            MeshMiteredOffset with = Shell(m, d), without = Shell(m, d, cells: false);
            Assert.True(with.BisectorCapVertexCount > 0);
            // (the prisms: no generated shape was found that needs them, a real model with almost coplanar triangle pairs does, #2363)
            Assert.InRange(with.BisectorBorderPrismCount, 1, m.TriangleCount - 1);
            Assert.InRange(with.BisectorBorderWedgeCount, 1, m.EdgeCount - 1);
            Assert.True(with.PolyhedraCount < without.PolyhedraCount, with.PolyhedraCount + " pieces against " + without.PolyhedraCount);
            Assert.Equal((0, 0), (without.BisectorBorderPrismCount, without.BisectorBorderWedgeCount));
            double v = Invariance.Volume(without.Result);
            Assert.True(Math.Abs(Invariance.Volume(with.Result) - v) < 1e-6 * v);
        }

        // a barrel without noise: the region ends at the rims of the flat ends, whose vertices have only convex edges. Nothing is added
        [Fact]
        public void ConvexBorder_AddsNothing()
        {
            DMesh3 m = MeshMiteredOffsetSharedCellBorderTests.Barrel(3, 12, 13, 0, true);
            MeshMiteredOffset op = Shell(m, 0.1);
            Assert.True(op.BisectorCapVertexCount > 0);
            Assert.Equal((0, 0), (op.BisectorBorderPrismCount, op.BisectorBorderWedgeCount));
        }

        [Fact]
        public void AllFrames_GiveTheSameShell()
        {
            const double d = 0.2;
            DMesh3 m = MeshMiteredOffsetSharedCellBorderTests.Barrel(14, 8, 13, 0.3, true);
            MeshMiteredOffset first = Shell(m, d);
            double v = Invariance.Volume(first.Result);
            foreach (Similarity sim in Similarity.All())
            {
                MeshMiteredOffset op = Shell(Invariance.Transformed(m, sim), sim.ApplyLength(d));
                Assert.Equal((first.BisectorBorderPrismCount, first.BisectorBorderWedgeCount), (op.BisectorBorderPrismCount, op.BisectorBorderWedgeCount));
                DMesh3 back = Invariance.MappedBack(op.Result, sim);
                Assert.True(Math.Abs(Invariance.Volume(back) - v) < 1e-6 * v, sim.Name);
                if (sim.IsExact) Assert.Equal("", Invariance.Difference(first.Result, back));
            }
        }

        [Fact]
        public void Reuse_AndRepeatedRuns_AreIdentical()
        {
            DMesh3 m = MeshMiteredOffsetSharedCellBorderTests.Barrel(14, 8, 13, 0.3, true);
            MeshMiteredOffset op = Shell(m, 0.2);
            DMesh3 first = new DMesh3(op.Result);
            var pieces = (op.BisectorBorderPrismCount, op.BisectorBorderWedgeCount);
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(pieces, (op.BisectorBorderPrismCount, op.BisectorBorderWedgeCount));
            Assert.Equal("", Invariance.Difference(first, Shell(m, 0.2).Result));
        }
    }
}
