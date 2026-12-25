using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.TpmsA
{
    [Trait("BugHunt", "OpenContract")]
    public class TpmsATests
    {

        // SheetRefusalRatio compares the clipped result with the fraction of the infinite lattice. A box smaller than a period can hold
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
