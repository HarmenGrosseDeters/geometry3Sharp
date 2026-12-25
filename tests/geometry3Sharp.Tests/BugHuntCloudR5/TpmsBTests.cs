using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.TpmsB
{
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

        // The fraction is NaN at one node of the first grid (0/0 at the centre of a radial grading). The nodes of the first grid
        // are at (i - 3.5) / 8, so 0.5625 is one. The helper throws there, and Compute takes the throw for a bad grid and moves on.
        [Fact]
        public void TwoLevelSheet_VolumeFractionNaNAtANode_IsContouringFailed()
        {
            var c = new Vector3d(0.5625, 0.5625, 0.5625);
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1, Divisions = 8, TwoLevelSheet = true, ParallelCompute = false,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)),
                VolumeFractionAt = p => { double d = (p - c).LengthSquared; return 0.3 * (d / d); }
            };
            t.Compute();
            Assert.True(t.Status == TpmsStatus.ContouringFailed, t.Status + " after " + t.GridShiftsUsed + " grid shifts: " + t.Message);
        }

        // A wall of 1e-4 periods is a fraction of 2.3451 * 1e-4 (2.3451: the area of the Schwarz P surface per period). The level is taken for
        // the fraction 0.001 instead. The share of the period within the level is counted on a low-discrepancy sequence.
        [Fact]
        public void ThinWallThickness_IsNotSilentlyThickened()
        {
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1, Divisions = 16, WallThickness = 1e-4, TwoLevelSheet = true,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1))
            };
            t.Compute();
            if (t.Status == TpmsStatus.InvalidOptions) return;       // a refusal would be fine
            const int n = 1000000;
            const double g = 1.2207440846057596;
            double a1 = 1 / g, a2 = 1 / (g * g), a3 = 1 / (g * g * g);
            int count = 0;
            for (int i = 0; i < n; ++i)
                if (Math.Abs(P(0.5 + i * a1, 0.5 + i * a2, 0.5 + i * a3)) <= t.Level) ++count;
            double share = (double)count / n, asked = 2.3451e-4;
            Assert.True(share <= 2 * asked, "wall fraction " + share + ", asked " + asked + ", status " + t.Status);
        }

        // A box of 0.62 periods around a void of Schwarz P: the exact lattice fills 11.6 % of it, less than half of the 30 % of the
        // infinite lattice. At 96 divisions the wall is 12 cubes thick and nothing is lost, but the result is refused as lost.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void ResolvedSheetInASmallBox_IsNotRefusedAsLost()
        {
            const double a = 0.31;
            // the level of 30 %, from sorted samples of one period
            const int m = 40;
            var values = new List<double>();
            for (int i = 0; i < m; ++i) for (int j = 0; j < m; ++j) for (int k = 0; k < m; ++k)
                values.Add(Math.Abs(P((i + 0.5) / m, (j + 0.5) / m, (k + 0.5) / m)));
            values.Sort();
            double level = values[(int)(0.3 * values.Count)];
            const int n = 80;
            int inside = 0;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k)
                if (Math.Abs(P(a * (2 * (i + 0.5) / n - 1), a * (2 * (j + 0.5) / n - 1), a * (2 * (k + 0.5) / n - 1))) <= level) ++inside;
            double exact = (double)inside / ((double)n * n * n);

            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, CellSize = 1, Divisions = 96, VolumeFraction = 0.3,
                Box = new AxisAlignedBox3d(new Vector3d(-a, -a, -a), new Vector3d(a, a, a))
            };
            t.Compute();
            Assert.InRange(t.RealizedVolumeFraction, 0.85 * exact, 1.15 * exact);    // the wall is all there
            Assert.True(t.Status == TpmsStatus.Ok, "exact " + exact + ", " + t.Status + ": " + t.Message);
        }

        // In this box f <= 3 cos(135 degrees) = -2.12, far below the level 0: the exact lattice has no void in it, so the solid box is
        // the right enclosure, and no number of divisions changes that.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void EnclosureOfABoxWithoutVoids_IsNotRefusedAsUnresolved()
        {
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1, Divisions = 64, VolumeFraction = 0.5, Enclosure = true,
                Box = new AxisAlignedBox3d(new Vector3d(0.375, 0.375, 0.375), new Vector3d(0.625, 0.625, 0.625))
            };
            t.Compute();
            Assert.True(t.Status == TpmsStatus.Ok, t.Status + ": " + t.Message);
        }

        // Two overlapping boxes as one domain mesh: the inside has the volume 8 + 6.48 - 4.86 = 9.62, the sum of the two is 14.48.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void DomainOfTwoOverlappingParts_CountsTheirOverlapOnce()
        {
            DMesh3 domain = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            DMesh3 second = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1.5, 1, 1), new Vector3d(1, 0.9, 0.9)) }.Generate().MakeDMesh();
            new MeshEditor(domain).AppendMesh(second);
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1, Divisions = 16, VolumeFraction = 0.5, DomainMesh = domain
            };
            t.Compute();
            if (t.Status == TpmsStatus.InvalidDomain) return;        // a refusal would be fine
            Assert.True(t.Status == TpmsStatus.Ok, t.Status + ": " + t.Message);
            // the level is 0 (f changes its sign under a shift of half a period): the share of f <= 0 in the union
            const int n = 100;
            int inside = 0, solid = 0;
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k) {
                double x = 2.5 * (i + 0.5) / n, y = 2 * (j + 0.5) / n, z = 2 * (k + 0.5) / n;
                bool inA = x <= 2, inB = x >= 0.5 && y >= 0.1 && y <= 1.9 && z >= 0.1 && z <= 1.9;
                if (!inA && !inB) continue;
                ++inside;
                if (P(x, y, z) <= 0) ++solid;
            }
            double exact = (double)solid / inside;                   // 0.511
            Assert.InRange(t.RealizedVolumeFraction, exact - 0.08, exact + 0.08);
        }

        // The period goes from 1 to 2 between z = 0.3 and 0.45 (slope 6.67), in a box with |x|, |y| <= 1. At a box edge just above z = 0.3 the phase
        // changes along z by sqrt(1 + 2 * 6.67^2) = 9.5 periods per unit: the smallest local period is 0.106, and a cube of 1/16 is more
        // than a quarter of it. The samples along z are 0.25 apart and miss the ramp.
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void GradeWithAShortRamp_SeesItsSmallestLocalPeriod()
        {
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, CellSize = 1, Divisions = 16, VolumeFraction = 0.5,
                Box = new AxisAlignedBox3d(new Vector3d(-1, -1, 0), new Vector3d(1, 1, 2)),
                Grade = TpmsLattice.LinearGrade(2, 0.3, 1, 0.45, 2, 1.25)
            };
            t.Compute();
            Assert.True(t.MinLocalCellSize < 0.2, "MinLocalCellSize " + t.MinLocalCellSize + ", " + t.Status);
        }
    }
}
