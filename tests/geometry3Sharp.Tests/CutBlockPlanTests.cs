using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary> Step B of docs/design/LIGNITE_CUT_AND_FLOW_CONCEPT.md (section 8): planned cut blocks with a column cutter and a plan-time reach check. </summary>
    public class CutBlockPlanTests
    {
        readonly ITestOutputHelper _out;
        public CutBlockPlanTests(ITestOutputHelper o) { _out = o; }

        /// <summary> one 1 km tile whose heights are <paramref name="f"/>(x, y) at the sample points, plus <paramref name="datum"/> </summary>
        static DgmTileStore Terrain(Func<int, int, double> f, double datum = 0.0)
        {
            int n = DgmTileStore.TileSize;
            var raw = new float[n * n];
            for (int row = 0; row < n; ++row)
                for (int x = 0; x < n; ++x)
                    raw[row * n + x] = (float)(f(x, n - 1 - row) + datum);
            var s = DgmTileStore.FromRasterTiles(1, 1, new[] { raw }, 0, 0, "procedural");
            s.DigMode = DigMode.ExactBoolean;
            return s;
        }

        /// <summary> the top surface of the chunk solids at a plan point, from the grid samples and the chunks' triangle split, independent of the mesh code </summary>
        static double GroundAt(DgmTileStore s, double x, double y)
        {
            double u = x - 0.5, v = y - 0.5;
            int i = (int)Math.Floor(u), j = (int)Math.Floor(v);
            double fx = u - i, fy = v - j;
            double zb = s.ZMin + 0.5;
            double H(int a, int b) => Math.Max(zb, s.CellHeight(a, b));
            double h00 = H(i, j), h10 = H(i + 1, j), h11 = H(i + 1, j + 1), h01 = H(i, j + 1);
            return fx >= fy ? h00 + fx * (h10 - h00) + fy * (h11 - h10) : h00 + fx * (h11 - h01) + fy * (h01 - h00);
        }

        // B1: a ridge 0.2 m above the reach top, inside the reach tolerance: the old cutter (top at the reach) is refused, the column cutter is accepted and leaves no roof
        [Fact]
        public void B1_RidgeJustAboveReach_ColumnCutterAccepted_OldCutterRefused()
        {
            const double floor = 30, reach = 50, rIn = 5, rOut = 40, tanB = 1.0;
            Func<int, int, double> f = (x, y) => x >= 548 && x <= 552 ? reach + 0.2 : 45.0;
            var old = Terrain(f);
            old.Carve(500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, floor, reach - floor, tanB, out _);
            Assert.True(old.DigLog[^1].Refused, "canary: the old cutter must see the roof: " + old.DigLog[^1]);

            var s = Terrain(f);
            var chk = CutBlockPlan.CheckBlock(s, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 25.0, tanB);
            _out.WriteLine($"slice max z {string.Join(", ", chk.SliceMaxZ)}");
            Assert.True(chk.Accepted);
            foreach (double fl in chk.SliceFloors) {
                s.Carve(500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, fl, CutBlockPlan.ColumnWindow(fl, reach), tanB, out _);
                var rec = s.DigLog[^1];
                _out.WriteLine(rec.ToString());
                Assert.False(rec.Refused, rec.Reason);
                Assert.False(rec.FellBack, rec.Reason);
                Assert.True(rec.ExactRemovedM3 > 0);
            }
            Assert.Equal(0, s.ExactWorld.WorldOverhangColumns());
            // the ridge at r = 50 lies over the batter face, which rises from rOut at tanB: it is cut down to that plane, and nothing above the reach remains in the footprint
            Assert.True(GroundAt(s, 550.5, 500.5) <= floor + (50.0 - rOut) * tanB + 0.01, "the ridge is cut down to the batter plane");
        }

        // B2: strips that share their edges cut the same volume as one cut of the whole slice and leave nothing above the floor
        [Fact]
        public void B2_StripsTileTheSlice()
        {
            const double floor = 40, reach = 50, rIn = 5, rOut = 40, tanB = 1.0, a0 = -0.4, a1 = 0.4;
            var whole = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            whole.Carve(500.5, 500.5, 0.0, -a0, a1, rIn, rOut, floor, CutBlockPlan.ColumnWindow(floor, reach), tanB, out _);
            double vWhole = whole.DigLog[^1].ExactRemovedM3;

            var strips = DgmTileStore.CreateFlatForTest(-300, 150, 50, tiles: 1, digMode: DigMode.ExactBoolean);
            double[] e = CutBlockPlan.StripEdges(a0, a1, 4);
            double sum = 0;
            for (int i = 0; i + 1 < e.Length; ++i) {
                // axis 0, lo = -start, hi = e[i+1]; every strip after the first starts StripOverlapRad before its edge, inside the ground the previous strip removed
                double start = i == 0 ? e[i] : e[i] - CutBlockPlan.StripOverlapRad;
                strips.Carve(500.5, 500.5, 0.0, -start, e[i + 1], rIn, rOut, floor, CutBlockPlan.ColumnWindow(floor, reach), tanB, out _);
                var rec = strips.DigLog[^1];
                Assert.True(rec.Clean && !rec.Refused && !rec.FellBack, rec.ToString());
                sum += rec.ExactRemovedM3;
            }
            _out.WriteLine($"whole {vWhole:R} strips {sum:R} rel {(sum - vWhole) / vWhole:E2}");
            // both cutters are chord polygons with segments of at most 2 degrees; the strips' shorter intervals get finer chords, so they cut slightly more,
            // by at most the chord loss of a 2-degree segment (relative theta^2 / 12, about 1.0e-4). The pre-registered 1e-9 ignored the chords (doc section 8).
            double chordLoss = Math.Pow(2.0 * Math.PI / 180.0, 2) / 12.0;
            Assert.InRange((sum - vWhole) / vWhole, 0.0, chordLoss);
            Assert.Equal(0, strips.ExactWorld.WorldOverhangColumns());
            // nothing above the floor inside the ring; the grid view interpolates between 1 m samples, so stay 2 m inside every edge
            for (double r = rIn + 2; r <= rOut - 2; r += 1.0)
                for (double a = a0 + 2.0 / r; a <= a1 - 2.0 / r; a += 0.01) {
                    double x = 500.5 + r * Math.Cos(a), y = 500.5 + r * Math.Sin(a);
                    Assert.True(strips.SampleHeight(x, y) <= floor + 0.01, $"left above the floor at r {r} a {a}");
                }
        }

        // B3: the footprint maximum equals a brute-force maximum over the vertices inside and 1 cm samples along the boundary, and is never below it
        [Fact]
        public void B3_FootprintMaxZ_MatchesBruteForce()
        {
            var rnd = new Random(12345);
            var s = Terrain((x, y) => 50 + 6 * Math.Sin(x * 0.37) * Math.Cos(y * 0.23) + 3 * Math.Sin((x + 2 * y) * 0.71));
            int vertexOnly = 0;
            for (int trial = 0; trial < 50; ++trial) {
                double px = 300 + rnd.NextDouble() * 400, py = 300 + rnd.NextDouble() * 400;
                double axis = rnd.NextDouble() * 2 * Math.PI, half = 0.05 + rnd.NextDouble() * 0.5;
                double rIn = 1 + rnd.NextDouble() * 3, rOut = rIn + 1 + rnd.NextDouble() * 8;
                var poly = CutBlockPlan.CutterFootprint(px, py, axis, half, half, rIn, rOut, 40, 2.0, 1.5, s.ZMin);
                double got = CutBlockPlan.FootprintMaxZ(s, poly);
                Assert.Equal(got, CutBlockPlan.FootprintMaxZ(s, poly));   // repeatable

                double brute = double.NegativeInfinity, vertBest = double.NegativeInfinity;
                double xmin = double.MaxValue, xmax = double.MinValue, ymin = double.MaxValue, ymax = double.MinValue;
                foreach (var p in poly) { xmin = Math.Min(xmin, p.x); xmax = Math.Max(xmax, p.x); ymin = Math.Min(ymin, p.y); ymax = Math.Max(ymax, p.y); }
                for (int gx = (int)Math.Floor(xmin - 0.5); gx <= (int)Math.Ceiling(xmax - 0.5); ++gx)
                    for (int gy = (int)Math.Floor(ymin - 0.5); gy <= (int)Math.Ceiling(ymax - 0.5); ++gy) {
                        var q = new Vector2d(gx + 0.5, gy + 0.5);
                        if (!InsidePoly(poly, q)) continue;
                        double z = GroundAt(s, q.x, q.y);
                        brute = Math.Max(brute, z); vertBest = Math.Max(vertBest, z);
                    }
                for (int i = 0; i < poly.Count; ++i) {
                    Vector2d a = poly[i], c = poly[(i + 1) % poly.Count];
                    int steps = Math.Max(1, (int)Math.Ceiling(a.Distance(c) / 0.01));
                    for (int k = 0; k <= steps; ++k) {
                        Vector2d q = a + (c - a) * ((double)k / steps);
                        brute = Math.Max(brute, GroundAt(s, q.x, q.y));
                    }
                }
                if (brute > vertBest + 0.01) vertBest = double.NaN;   // this footprint has its maximum on the boundary
                if (double.IsNaN(vertBest)) vertexOnly++;
                Assert.True(got >= brute - 1e-9, $"trial {trial}: {got} below brute force {brute}");
                Assert.True(got <= brute + 0.05, $"trial {trial}: {got} above brute force {brute}");   // slope below 10 m/m, samples 1 cm apart
            }
            _out.WriteLine($"footprints whose maximum lies on the boundary: {vertexOnly} of 50");
            Assert.True(vertexOnly >= 10, "the trials must reach boundary maxima, or a vertex-only mutant survives");
        }

        static bool InsidePoly(List<Vector2d> poly, Vector2d p)
        {
            bool inside = false;
            for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++) {
                Vector2d a = poly[i], c = poly[j];
                if ((a.y > p.y) != (c.y > p.y) && p.x < (c.x - a.x) * (p.y - a.y) / (c.y - a.y) + a.x) inside = !inside;
            }
            return inside;
        }

        // B4: a face 15 m above the reach is rejected at plan time and nothing is dug; the lower slices are flagged too
        [Fact]
        public void B4_TallFaceAboveReach_RejectedAtPlanTime()
        {
            const double floor = 30, reach = 50, rIn = 5, rOut = 40, tanB = 1.0;
            var s = Terrain((x, y) => x >= 555 ? 65.0 : 45.0);
            var chk = CutBlockPlan.CheckBlock(s, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 10.0, tanB);
            _out.WriteLine($"floors {string.Join(", ", chk.SliceFloors)} max {string.Join(", ", chk.SliceMaxZ)}");
            Assert.False(chk.Accepted);
            // the upper slice's footprint ends before the face; the lower slice's batter reaches under it
            Assert.Equal(1, chk.FirstUnreachableSlice);
            Assert.True(chk.SliceMaxZ[0] <= reach + CutBlockPlan.ReachToleranceM && chk.SliceMaxZ[1] > reach + CutBlockPlan.ReachToleranceM);
            Assert.Empty(s.DigLog);
            // the same face 0.3 m above the reach (inside the tolerance) is accepted
            var low = Terrain((x, y) => x >= 555 ? reach + 0.3 : 45.0);
            Assert.True(CutBlockPlan.CheckBlock(low, 500.5, 500.5, 0.0, 0.3, 0.3, rIn, rOut, reach, floor, 10.0, tanB).Accepted);
        }

        // B5: translation by whole chunks plus a 500 m datum shift gives the same decision and the same maximum (shifted)
        [Fact]
        public void B5_TranslationAndDatumShift_SameResult()
        {
            Func<int, int, double> f = (x, y) => 50 + 6 * Math.Sin(x * 0.37) * Math.Cos(y * 0.23) + (x >= 560 ? 12 : 0);
            int shift = 2 * ExactDigWorld.ChunkCells;
            var a = Terrain(f);
            var b = Terrain((x, y) => f(x - shift, y - shift), 500.0);
            foreach (double reach in new[] { 52.0, 70.0 }) {
                var ca = CutBlockPlan.CheckBlock(a, 500.5, 500.5, 0.1, 0.3, 0.3, 5, 40, reach, 35, 10.0, 1.0);
                var cb = CutBlockPlan.CheckBlock(b, 500.5 + shift, 500.5 + shift, 0.1, 0.3, 0.3, 5, 40, reach + 500, 535, 10.0, 1.0);
                Assert.Equal(ca.Accepted, cb.Accepted);
                Assert.Equal(ca.FirstUnreachableSlice, cb.FirstUnreachableSlice);
                // the stores pack heights in 15 bits over their own height range, so a height can differ by up to one quantum
                double quantum = Math.Max(a.ZMax - a.ZMin, b.ZMax - b.ZMin) / 32767.0;
                for (int i = 0; i < ca.SliceMaxZ.Length; ++i)
                    Assert.InRange(cb.SliceMaxZ[i] - 500 - ca.SliceMaxZ[i], -quantum, quantum);
            }
        }

        [Fact]
        public void SliceFloorsAndStripEdges_AreExactAtTheEnds()
        {
            var f = CutBlockPlan.SliceFloors(50, 20, 10.8);
            Assert.Equal(3, f.Length);
            Assert.Equal(20.0, f[^1]);
            Assert.True(50 - f[0] <= 10.8 && f[0] - f[1] <= 10.8 && f[1] - f[2] <= 10.8);
            var e = CutBlockPlan.StripEdges(-0.37, 0.41, 7);
            Assert.Equal(-0.37, e[0]);
            Assert.Equal(0.41, e[^1]);
        }
    }
}
