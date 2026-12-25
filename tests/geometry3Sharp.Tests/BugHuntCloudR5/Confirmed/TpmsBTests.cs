using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.TpmsB
{
    [Trait("BugHunt", "Confirmed")]
    public class TpmsBTests
    {
        // the Schwarz P function at a position in periods, written out here
        static double P(double x, double y, double z)
        {
            return Math.Cos(2 * Math.PI * x) + Math.Cos(2 * Math.PI * y) + Math.Cos(2 * Math.PI * z);
        }

        // Every node of this grid has cosines +-0.7071, so |f| >= 0.7071 there, above the level 0.522 of a 30 % sheet:
        // marching cubes loses the whole wall. The box is two periods wide and 30 % of it is wall.
        [Fact]
        public void SheetThatLostAllOfItsWall_IsNotResolved_NotAnEmptyDomain()
        {
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1, Divisions = 4, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
            };
            t.Compute();
            Assert.True(t.Status == TpmsStatus.NotResolved, t.Status + ": " + t.Message);
        }

        // The fraction is NaN in a small ball (radius 0.05) or at its centre only (0/0 at the centre of a radial grading). The nodes of the
        // first grid are at (i - 3.5) / 8, so 0.5625 is one. The helper throws there, and Compute takes the throw for a bad grid and moves on.
        [Theory]
        [InlineData(0.05)]
        [InlineData(0.0)]
        public void TwoLevelSheet_VolumeFractionNaNAtANode_IsContouringFailed(double nanRadius)
        {
            var c = new Vector3d(0.5625, 0.5625, 0.5625);
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1, Divisions = 8, TwoLevelSheet = true, ParallelCompute = false,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)),
                VolumeFractionAt = p => (p - c).Length <= nanRadius ? double.NaN : 0.3
            };
            t.Compute();
            Assert.True(t.Status == TpmsStatus.ContouringFailed, t.Status + " after " + t.GridShiftsUsed + " grid shifts: " + t.Message);
        }
    }
}
