using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.TpmsA
{
    public class TpmsATests
    {
        // Cause 1: the floor 1/16 of the sliver guard. With a LinearGrade whose derived Jacobian bound is much larger than the real phase gradient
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

        // Cause 2: SheetRefusalRatio compares the clipped result with the fraction of the infinite lattice. A box smaller than a period can hold
        // much less than that; the wall here is at least 6 cubes thick (2 t / (2 pi sqrt 3) = 0.096) and the mesh is right, but it is refused as "thinner than about two cubes".
        [Fact]
        public void Sheet_InABoxSmallerThanAPeriod_WellResolved_IsNotRefused()
        {
            const double size = 0.3;
            var t = new TpmsLattice {
                Type = TpmsType.SchwarzP, Style = TpmsStyle.Sheet, VolumeFraction = 0.3, CellSize = 1, Divisions = 64,
                Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(size, size, size))
            };
            t.Compute();

            double level = Quantile(0.3, 48, (x, y, z) => Math.Abs(Math.Cos(x) + Math.Cos(y) + Math.Cos(z)));
            const int n = 60;
            int inside = 0;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    for (int k = 0; k < n; ++k) {
                        double s = 2 * Math.PI * size / n;
                        if (Math.Abs(Math.Cos((i + 0.5) * s) + Math.Cos((j + 0.5) * s) + Math.Cos((k + 0.5) * s)) <= level) ++inside;
                    }
            double exact = (double)inside / (n * n * n);      // 0.089
            Assert.InRange(exact, 0.08, 0.10);
            Assert.InRange(t.RealizedVolumeFraction, exact - 0.02, exact + 0.02);     // the contoured wall is there (about 0.081)
            Assert.True(t.Status == TpmsStatus.Ok, t.Status + ": " + t.Message);
        }

        // Cause 3: after the contouring CancelF is asked a second time instead of keeping the first true. A CancelF that reports the request once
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
    }
}
