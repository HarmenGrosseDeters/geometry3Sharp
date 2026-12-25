using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.TpmsB
{
    [Trait("BugHunt", "OpenContract")]
    public class TpmsBTests
    {
        // the Schwarz P function at a position in periods, written out here
        static double P(double x, double y, double z)
        {
            return Math.Cos(2 * Math.PI * x) + Math.Cos(2 * Math.PI * y) + Math.Cos(2 * Math.PI * z);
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

        // In this box f <= 3 cos(135 degrees) = -2.12, far below the level 0: the exact lattice has no void in it, so the solid box is
        // the right enclosure, and no number of divisions changes that.
        [Fact]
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
