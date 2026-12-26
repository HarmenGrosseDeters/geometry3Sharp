using System;
using System.Collections.Generic;
using System.Linq;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Generated cadastral parcels, in place of the daily run on downloaded ALKIS tiles (owner 2026-12-25): large map
    /// coordinates (UTM size, on millimetres), neighbours with shared borders, T-junctions (the columns of one row end on the
    /// border of the next), borders that are straight only up to the rounding, a parcel a few centimetres wide, building
    /// corners millimetres beside the outer border, and no outer ring: the domain is the convex hull, meshed with snap 0.01.
    /// Fails on the hull-grid fault of #315.
    /// </summary>
    public class QualityMesh2ParcelTests
    {
        static Mesh2Input Parcels(double angle, bool constrained)
        {
            var rnd = new Random(315);
            var x = new List<double>(); var y = new List<double>();
            var segments = new List<SegmentInput>();
            const double width = 60, height = 12, slope = 0.0073;
            double Mm(double v) => Math.Round(v * 1000) / 1000;
            int Point(double px, double py) { x.Add(Mm(360000 + px)); y.Add(Mm(5640000 + py)); return x.Count - 1; }
            void Edge(int a, int b) => segments.Add(new SegmentInput(a, b));

            const int rows = 3;
            var columns = new double[rows][];
            for (int r = 0; r < rows; ++r) {
                var c = new List<double> { 0, width };
                for (int i = 1; i < 5; ++i) c.Add(Mm(i * width / 5 + (rnd.NextDouble() - 0.5) * 6));
                if (r == 1) c.Add(c[3] + 0.04);      // a parcel 4 cm wide
                c.Sort();
                columns[r] = c.ToArray();
            }
            // the border lines between the rows, each through the column ends of the rows on both sides
            var lines = new Dictionary<double, int>[rows + 1];
            for (int k = 0; k <= rows; ++k) {
                lines[k] = new Dictionary<double, int>();
                var at = new SortedSet<double>();
                if (k > 0) at.UnionWith(columns[k - 1]);
                if (k < rows) at.UnionWith(columns[k]);
                int last = -1;
                foreach (double px in at) {
                    int p = Point(px, k * height + slope * px);
                    lines[k][px] = p;
                    if (last >= 0) Edge(last, p);
                    last = p;
                }
            }
            for (int r = 0; r < rows; ++r)
                foreach (double px in columns[r])
                    Edge(lines[r][px], lines[r + 1][px]);
            // buildings at the lower outer border, their front corners 2 to 9 mm inside it
            for (int i = 0; i < 4; ++i) {
                double left = 4 + 14 * i + rnd.NextDouble() * 3, right = left + 5;
                double Front(double px) => slope * px + 0.002 + 0.007 * rnd.NextDouble();
                int a = Point(left, Front(left)), b = Point(right, Front(right)), c = Point(right, slope * right + 4), d = Point(left, slope * left + 4);
                Edge(a, b); Edge(b, c); Edge(c, d); Edge(d, a);
            }
            return new Mesh2Input { X = x.ToArray(), Y = y.ToArray(), Segments = segments, MinAngleDeg = angle, ConstrainedQuality = constrained,
                Conforming = !constrained, SnapTolerance = 0.01, SteinerLimit = 200000 };
        }

        [Theory]
        [InlineData(20, false)]
        [InlineData(30, false)]
        [InlineData(20, true)]
        [InlineData(30, true)]
        public void UtmParcelsOnAHullDomain_PassTheOracle(double angle, bool constrained)
        {
            Mesh2Input input = Parcels(angle, constrained);
            Mesh2Output output = new QualityMesh2Candidate().Run(input);
            Assert.Equal(Mesh2Status.Success, output.Status);
            Assert.False(output.SteinerLimitReached);
            OracleReport report = Oracle.Check(input, output, new OracleExpect { Milestone = Milestone.M3 });
            Assert.True(report.Ok, report.ToString());
        }
    }
}
