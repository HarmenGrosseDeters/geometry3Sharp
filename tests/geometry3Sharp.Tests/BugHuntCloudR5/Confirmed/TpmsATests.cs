using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.Confirmed.TpmsA
{
    [Trait("BugHunt", "Confirmed")]
    public class TpmsATests
    {
        // the floor 1/16 of the sliver guard. With a LinearGrade whose derived Jacobian bound is much larger than the real phase gradient
        // the normalised field (g - c) / Lw is so flat that every node of the box is within Snap of the level: the solid box comes back as Ok.
        // Case 1: period 1 to 2 over z 0..4, a generous transverse extent. Case 2: a tight extent, but the box lies at the coarse end of the grade
        // (the bound uses the smallest period of the whole grade).
        // Expected: the target 0.3 (midpoint sampling of the exact field in the box: 0.302 and 0.301); by hand the code gives 0.924 and 0.954.
        [Theory]
        [InlineData(1.0, 4.0, 1e5, 1.0, 0.0, 4.0, 1.0)]
        [InlineData(0.01, 20.0, 5.0, 2.0, 14.0, 18.0, 1.4)]
        public void LinearGrade_LooseJacobianBound_StillGivesTheLattice(double period0, double z1, double extent, double half, double boxZ0, double boxZ1, double cellSize)
        {
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.SkeletalLow, VolumeFraction = 0.3, CellSize = cellSize, Divisions = 16,
                Grade = TpmsLattice.LinearGrade(2, 0, period0, z1, 2, extent),
                Box = new AxisAlignedBox3d(new Vector3d(-half, -half, boxZ0), new Vector3d(half, half, boxZ1)),
                VerifySelfIntersections = false
            };
            t.Compute();
            Assert.True(t.Status == TpmsStatus.Ok, t.Status + ": " + t.Message);

            // the exact fraction of {f <= c} in the box: own phase integral, own level (quantile 0.3 of the gyroid over one period)
            double c = Quantile(0.3, 48, (x, y, z) => Gyroid(x, y, z));
            double slope = (2 - period0) / z1;
            const int n = 50;
            int inside = 0;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        double x = -half + 2 * half * (i + 0.5) / n, y = -half + 2 * half * (j + 0.5) / n, z = boxZ0 + (boxZ1 - boxZ0) * (k + 0.5) / n;
                        double period = period0 + slope * z;                      // the box lies inside [0, z1]
                        double phase = Math.Log(period / period0) / slope;
                        if (Gyroid(2 * Math.PI * x / period, 2 * Math.PI * y / period, 2 * Math.PI * phase) <= c) ++inside;
                    }
            double exact = (double)inside / (n * n * n);
            Assert.InRange(exact, 0.27, 0.33);
            Assert.InRange(t.RealizedVolumeFraction, exact - 0.1, exact + 0.1);
        }

        // after the contouring CancelF is asked a second time instead of keeping the first true. A CancelF that reports the request once
        // (an event that is consumed) stops marching cubes half way, and the half mesh is judged as the result.
        [Fact]
        public void CancelF_TrueOnceInsideTheContouring_GivesCancelled()
        {
            int calls = 0;
            var t = new TpmsLattice {
                Type = TpmsType.Gyroid, Style = TpmsStyle.SkeletalLow, VolumeFraction = 0.3, CellSize = 1, Divisions = 16,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 1)), ParallelCompute = false
            };
            t.CancelF = () => { ++calls; return calls == 244; };      // 22 x 22 rows: the middle slab
            t.Compute();
            Assert.True(calls >= 244, "the contouring polled CancelF only " + calls + " times");
            Assert.Null(t.Mesh);
            Assert.True(t.Status == TpmsStatus.Cancelled, t.Status + ": " + t.Message);
        }

        static double Gyroid(double x, double y, double z)
        {
            return Math.Sin(x) * Math.Cos(y) + Math.Sin(y) * Math.Cos(z) + Math.Sin(z) * Math.Cos(x);
        }

        // the value below which the given part of one period lies (midpoint samples)
        static double Quantile(double fraction, int n, Func<double, double, double, double> g)
        {
            var values = new double[n * n * n];
            double step = 2 * Math.PI / n;
            int at = 0;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k)
                        values[at++] = g((i + 0.5) * step, (j + 0.5) * step, (k + 0.5) * step);
            Array.Sort(values);
            return values[(int)(fraction * values.Length)];
        }

        // Two separate posts, one above the other (height 0..1 and 1..2). A single true between them ends marching cubes after the first post,
        // which is closed, so the half lattice passes the check and comes back as Ok.
        [Fact]
        public void CancelF_TrueOnceBetweenTwoParts_DoesNotReturnHalfTheLattice()
        {
            Func<TpmsLattice> make = () => new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.SkeletalLow, VolumeFraction = 0.15, CellSize = 1, Divisions = 10,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(1, 1, 2)), ParallelCompute = false, VerifySelfIntersections = false
            };
            int polls = 0;
            TpmsLattice full = make();
            full.CancelF = () => { ++polls; return false; };
            full.Compute();
            Assert.Equal(TpmsStatus.Ok, full.Status);

            int half = 0;
            double worst = full.RealizedVolumeFraction;
            for (int at = 1; at <= polls; ++at) {
                int calls = 0;
                TpmsLattice t = make();
                t.CancelF = () => ++calls == at;
                t.Compute();
                if (t.Status == TpmsStatus.Ok && t.RealizedVolumeFraction < 0.99 * full.RealizedVolumeFraction) {
                    ++half;
                    worst = Math.Min(worst, t.RealizedVolumeFraction);
                }
            }
            Assert.True(half == 0, half + " of " + polls + " cancelled runs returned Ok with a part of the lattice, volume fraction "
                + worst + " instead of " + full.RealizedVolumeFraction);
        }
    }
}
