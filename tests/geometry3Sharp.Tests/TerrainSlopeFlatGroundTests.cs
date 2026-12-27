// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign on flat ground (docs/internal/design/TERRAIN.md 5.5): a lateral limit through terrain vertices on an
    /// edge along y = 0 or x = 0 (#3817), and terrain at the height of the toe (#3818).
    /// </summary>
    public class TerrainSlopeFlatGroundTests
    {
        const double ToeZ = 91.0;

        // n x n vertices at unit spacing from (x0, y0)
        static DMesh3 Grid(int n, double x0, double y0, Func<int, int, double> z)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(x0 + i, y0 + j, z(i, j)));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) {
                    int a = j * n + i;
                    m.AppendTriangle(a, a + 1, a + n + 1);
                    m.AppendTriangle(a, a + n + 1, a + n);
                }
            return m;
        }

        static TerrainSlopeDesign Design(DMesh3 terrain, IEnumerable<Vector3d> toe, SlopeToe.Sides side,
                                         TerrainSlopeDesign.Directions direction, Similarity s)
        {
            foreach (int v in terrain.VertexIndices().ToList()) terrain.SetVertex(v, s.Apply(terrain.GetVertex(v)));
            return new TerrainSlopeDesign() {
                Toes = { SlopeToe.Constant(toe.Select(s.Apply).ToList(), false, side, SlopeSpec.Ratio(1.5)) },
                Terrain = terrain, Direction = direction, Tolerance = s.ApplyLength(0.05), BuildComposite = true
            };
        }

        // the zigzag toe of #3817 around the origin, 1.5 below a flat terrain; transposed: x and y swapped, so the terrain
        // edges at issue run along x = 0 in place of y = 0
        static TerrainSlopeDesign Below(double origin_x, double origin_y, bool transposed, TerrainSlopeDesign.Directions direction, Similarity s)
        {
            var toe = new[] { new Vector3d(-12, -2, 98.5), new Vector3d(-4, 2, 98.5), new Vector3d(4, -2, 98.5), new Vector3d(12, 2, 98.5) }
                .Select(p => transposed ? new Vector3d(p.y, p.x, p.z) : p)
                .Select(p => new Vector3d(p.x + origin_x, p.y + origin_y, p.z));
            return Design(Grid(41, origin_x - 20, origin_y - 20, (i, j) => 100.0), toe,
                transposed ? SlopeToe.Sides.Right : SlopeToe.Sides.Left, direction, s);
        }

        // the toe of #3818 at height ToeZ on a terrain of one height, 'above' over the toe
        static TerrainSlopeDesign Level(double above, TerrainSlopeDesign.Directions direction, Similarity s)
        {
            var toe = new[] { new Vector3d(8, 18, ToeZ), new Vector3d(16, 22, ToeZ), new Vector3d(24, 18, ToeZ), new Vector3d(32, 22, ToeZ) };
            return Design(Grid(41, 0, 0, (i, j) => ToeZ + above), toe, SlopeToe.Sides.Left, direction, s);
        }

        // the stepped basin of #3818: the toe on the basin floor, at its height, into the foot of the wall at x = 52
        static TerrainSlopeDesign Basin(double floor, TerrainSlopeDesign.Directions direction, Similarity s)
        {
            var terrain = Grid(81, 0, 0, (i, j) => {
                if (i >= 28 && i < 52 && j >= 28 && j < 52) return floor;
                if ((i >= 15 && i < 65 && j >= 15 && j < 65) || (j == 40 && i >= 65)) return 96.0;
                return 100.0;
            });
            var toe = new[] { new Vector3d(28, 38, ToeZ), new Vector3d(36, 42, ToeZ), new Vector3d(44, 38, ToeZ), new Vector3d(52, 42, ToeZ) };
            return Design(terrain, toe, SlopeToe.Sides.Left, direction, s);
        }

        static void Computes(TerrainSlopeDesign d)
        {
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, d.Status);
            // (Direction Auto: the cut's and the fill's toe step are each their own run's λ, less the rounding of a height)
            double step = d.Direction == TerrainSlopeDesign.Directions.Auto
                ? 0.5 * Math.Min(d.AutoCut.UsedToeLowering, d.AutoFill.UsedToeLowering) : double.NaN;
            TerrainSlopeCatchLineTests.AssertComposite(d, false, step);
        }

        [Theory]
        [InlineData(350020.0, 5680020.0, true, false, TerrainSlopeDesign.Directions.Cut)]
        [InlineData(350020.0, 5680020.0, true, false, TerrainSlopeDesign.Directions.Auto)]
        [InlineData(350020.0, 5680020.0, true, true, TerrainSlopeDesign.Directions.Cut)]
        [InlineData(0.0, 0.0, false, false, TerrainSlopeDesign.Directions.Cut)]
        [InlineData(0.0, 0.0, false, true, TerrainSlopeDesign.Directions.Auto)]
        public void LateralLimitThroughVerticesOnAnAxis(double x, double y, bool local, bool transposed, TerrainSlopeDesign.Directions direction)
        {
            var d = Below(x, y, transposed, direction, Similarity.Identity);
            d.LocalFrame = local;
            Computes(d);
            Assert.False(d.LocalFrameFallback);
            Assert.True(d.CutVolume > 0 || direction == TerrainSlopeDesign.Directions.Cut && d.Volume > 0);
        }

        // nothing to cut and nothing to fill (also within the rounding of the toe's height): the terrain stays
        [Theory]
        [InlineData(0.0, TerrainSlopeDesign.Directions.Cut, false)]
        [InlineData(0.0, TerrainSlopeDesign.Directions.Fill, false)]
        [InlineData(0.0, TerrainSlopeDesign.Directions.Auto, false)]
        [InlineData(0.0, TerrainSlopeDesign.Directions.Auto, true)]
        [InlineData(5e-13, TerrainSlopeDesign.Directions.Cut, false)]
        [InlineData(-5e-13, TerrainSlopeDesign.Directions.Fill, false)]
        [InlineData(1e-11, TerrainSlopeDesign.Directions.Auto, false)]
        [InlineData(-1e-11, TerrainSlopeDesign.Directions.Auto, false)]
        public void TerrainAtTheToeHeight_StaysAsItIs(double above, TerrainSlopeDesign.Directions direction, bool local)
        {
            var d = Level(above, direction, Similarity.Identity);
            d.LocalFrame = local;
            Computes(d);
            Assert.Equal(0, d.SlopeRegion.TriangleCount);
            Assert.Equal(0.0, d.Volume);
            Assert.Equal(d.Terrain.TriangleCount, d.Composite.TriangleCount);
        }

        // the floor at the toe's height changes nothing of the cut into the wall: the volume of a floor 1e-6 higher, which
        // needs no toe band (the two differ by at most 1e-6 over the plan area)
        [Theory]
        [InlineData(TerrainSlopeDesign.Directions.Cut)]
        [InlineData(TerrainSlopeDesign.Directions.Auto)]
        public void BasinFloorAtTheToeHeight_CutsTheWallOnly(TerrainSlopeDesign.Directions direction)
        {
            var d = Basin(ToeZ, direction, Similarity.Identity);
            Computes(d);
            var lower = Basin(ToeZ + 1e-6, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            Computes(lower);
            Assert.Equal(0.0, lower.UsedToeBand);
            Assert.True(lower.CutVolume > 0 || lower.Volume > 0);
            Assert.Equal(lower.Volume, d.Volume, 3);
        }

        // the catch points can end up to the band off the terrain: the certificate's budget and the height slack of the
        // catch-line bound count it
        [Fact]
        public void ToeBand_IsCountedInTheBudgetAndTheCatchLineBound()
        {
            var d = Basin(ToeZ, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            Computes(d);
            Assert.True(d.UsedToeBand > 0);
            Assert.True(d.SnapBudget - d.budget_without_snap() >= 0.99 * d.UsedToeBand, $"budget {d.SnapBudget - d.budget_without_snap():R}");
            Assert.True(d.CatchLineBandSlack >= d.UsedToeBand, $"slack {d.CatchLineBandSlack:R} band {d.UsedToeBand:R}");
        }

        // rough ground (heights in centimetres, as scanned terrain is stored) and a toe at a height the ground crosses,
        // Direction Auto: the cut and the fill region meet at the crossings, where they were slivers (#3817, #3818)
        static TerrainSlopeDesign Rough(int seed)
        {
            var r = new Random(seed);
            double amplitude = new[] { 0.3, 1.0, 4.0 }[seed % 3];
            var coarse = new double[11, 11];
            for (int j = 0; j < 11; ++j)
                for (int i = 0; i < 11; ++i) coarse[i, j] = amplitude * r.NextDouble();
            const int n = 81;
            var z = new double[n, n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = Math.Min(i / 8, 9), b = Math.Min(j / 8, 9);
                    double s = i / 8.0 - a, t = j / 8.0 - b;
                    z[i, j] = Math.Round(100 + (1 - s) * (1 - t) * coarse[a, b] + s * (1 - t) * coarse[a + 1, b]
                        + (1 - s) * t * coarse[a, b + 1] + s * t * coarse[a + 1, b + 1] + 0.02 * r.NextDouble(), 2);
                }
            var at = new[] { (28, 38), (36, 42), (44, 38), (52, 42) };
            var heights = at.Select(p => z[p.Item1, p.Item2]).OrderBy(h => h).ToList();
            double level = 0.5 * (heights[1] + heights[2]);
            var d = Design(Grid(n, 350000, 5680000, (i, j) => z[i, j]),
                at.Select(p => new Vector3d(350000 + p.Item1, 5680000 + p.Item2, level)),
                SlopeToe.Sides.Left, TerrainSlopeDesign.Directions.Auto, Similarity.Identity);
            d.LocalFrame = true;
            return d;
        }

        // (on the code before: 0 and 96 non-manifold, 2, 42, 69, 89 and 149 "not simple after rounding", 22 the
        // certificate, 112 and 136 the exact check)
        [Theory]
        [InlineData(0)]
        [InlineData(2)]
        [InlineData(22)]
        [InlineData(42)]
        [InlineData(69)]
        [InlineData(89)]
        [InlineData(96)]
        [InlineData(112)]
        [InlineData(136)]
        [InlineData(149)]
        public void RoughGroundAroundTheToe(int seed) => Computes(Rough(seed));

        // what the first rerun cures keeps its narrow band: the wider one of #3870 is not tried
        [Fact]
        public void RoughGround_CuredByTheFirstRerun()
        {
            int builds = 0;
            SlopeComposite.ThrowOnMixedBuildForTests = () => { ++builds; return false; };
            try { Computes(Rough(0)); } finally { SlopeComposite.ThrowOnMixedBuildForTests = null; }
            Assert.Equal(2, builds);
        }

        // a FanTolerance named by the refused first run does not stay on the result of the second one (the next round of
        // RequiredCatchLineAccuracy took it for its own and ended in an internal error)
        [Fact]
        public void ToeBand_NoFanToleranceLeft()
        {
            var d = Basin(ToeZ, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            d.RequiredCatchLineAccuracy = 0.03;
            Assert.False(d.Compute());
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.CatchLineAccuracyNotReached, d.Status + " " + d.Message);
        }

        // a plane that rises across the toe, 1:2, with its composite of cut and fill refused also by both reruns with a toe band (on request of
        // the test: #3870 cured this design): everything reported is that of the first run (the cut volume differed: 0.239362183 for
        // 0.239362079, beside the first run's Volume)
        [Fact]
        public void MixedStillRefused_ReportsTheFirstRun()
        {
            Func<bool, TerrainSlopeDesign> run = (without) => {
                const int n = 41;
                var terrain = new DMesh3();
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i) terrain.AppendVertex(new Vector3d(i, j, ToeZ + (i - 30) * 0.05));
                for (int j = 0; j < n - 1; ++j)
                    for (int i = 0; i < n - 1; ++i) {
                        int v = j * n + i;
                        bool up = ((i + j) & 1) == 0;
                        terrain.AppendTriangle(v, v + 1, up ? v + n + 1 : v + n);
                        terrain.AppendTriangle(up ? v : v + 1, v + n + 1, v + n);
                    }
                var d = new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(new List<Vector3d>() { new Vector3d(9, 29, ToeZ), new Vector3d(17, 29, ToeZ), new Vector3d(22, 34, ToeZ), new Vector3d(28, 28, ToeZ), new Vector3d(36, 34, ToeZ) },
                                               false, SlopeToe.Sides.Right, SlopeSpec.Ratio(2)) },
                    Terrain = terrain, Direction = TerrainSlopeDesign.Directions.Auto, Tolerance = 0.01, BuildComposite = true, DisableToeBand = without
                };
                int builds = 0;
                SlopeComposite.ThrowOnMixedBuildForTests = () => { ++builds; return true; };
                try { Assert.False(d.Compute()); } finally { SlopeComposite.ThrowOnMixedBuildForTests = null; }
                Assert.Equal(without ? 1 : 3, builds);
                Assert.Equal(TerrainSlopeDesign.Statuses.CompositeFailed, d.Status);
                return d;
            };
            TerrainSlopeDesign a = run(true), b = run(false);
            Assert.Equal((a.Volume, a.PlanArea, a.CutVolume, a.FillVolume, a.CutArea, a.FillArea), (b.Volume, b.PlanArea, b.CutVolume, b.FillVolume, b.CutArea, b.FillArea));
            Assert.Equal((a.UsedSlopeMargin, a.UsedToeLowering, a.UsedMinFeatureSize, a.MaxSlopeRatio), (b.UsedSlopeMargin, b.UsedToeLowering, b.UsedMinFeatureSize, b.MaxSlopeRatio));
            Assert.Equal(a.CatchLineBandSlack, b.CatchLineBandSlack);
        }

        // the toe starts at the foot of the basin's wall. With the floor at the toe's height or above, the floor lies beyond
        // the slope (which starts λ below the toe) and joins the wall to the toe: the wall is cut, also where the second run
        // counts the floor's sliver as no work (#3870). With the floor below, nothing joins them: the wall stays, and is named
        [Theory]
        [InlineData(0.0, false)]
        [InlineData(-1e-5, true)]
        [InlineData(-1e-3, true)]
        [InlineData(1e-5, false)]
        public void WallLeftAtTheToeStart_IsNamed(double floor, bool left)
        {
            foreach (TerrainSlopeDesign.Directions direction in new[] { TerrainSlopeDesign.Directions.Cut, TerrainSlopeDesign.Directions.Auto }) {
                var d = Basin(ToeZ + floor, direction, Similarity.Identity);
                Computes(d);
                double cut = direction == TerrainSlopeDesign.Directions.Auto ? d.CutVolume : d.Volume;
                if (left) {
                    Assert.True(cut < 2, $"cut {cut:R}");
                    Vector3d p = Assert.Single(d.TerrainLeftAtToe);
                    // (on the wall west of the start, above the toe)
                    Assert.True(p.x < 28 && p.x >= 26 && p.z > ToeZ + 1, p.ToString());
                    // (the furthest place of the whole part, not of the face at the toe: the top of the wall)
                    Assert.Equal(96.0, p.z, 1e-6);
                    Assert.Equal("terrain next to the toe is beyond the slope and was left as it is at 1 place (TerrainLeftAtToe): there is a step steeper than specified", d.Message);
                } else {
                    Assert.True(cut > 12, $"cut {cut:R}");
                    Assert.Empty(d.TerrainLeftAtToe);
                    Assert.DoesNotContain("TerrainLeftAtToe", d.Message);
                }
                string message = d.Message;
                var again = new List<Vector3d>(d.TerrainLeftAtToe);
                Assert.True(d.Compute());
                Assert.Equal(again, d.TerrainLeftAtToe);
                Assert.Equal(message, d.Message);
            }
        }

        // a wall at the start and one at the end: both are named as left at the toe, neither as a pocket too
        [Fact]
        public void WallsLeftAtBothToeEnds_AreNoPockets()
        {
            var terrain = Grid(41, 0, 0, (i, j) => i < 10 || i > 30 ? ToeZ + 3 : ToeZ - 1e-3);
            var d = Design(terrain, new[] { new Vector3d(10, 10, ToeZ), new Vector3d(16, 16, ToeZ), new Vector3d(24, 16, ToeZ), new Vector3d(30, 10, ToeZ) }, SlopeToe.Sides.Left, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            d.Compute();
            Assert.True(d.TerrainLeftAtToe.Count == 2, $"{d.Status} {d.TerrainLeftAtToe.Count} {d.Message}");
            Assert.Empty(d.TerrainPockets);
        }

        // a toe that starts at the foot of one wall and ends under another one too high for the terrain's size (no daylight): the message says both, each once
        [Theory]
        [InlineData(TerrainSlopeDesign.Directions.Cut)]
        [InlineData(TerrainSlopeDesign.Directions.Auto)]
        public void WallLeftAtTheToeStart_SaidOnceWithoutDaylight(TerrainSlopeDesign.Directions direction)
        {
            var terrain = Grid(41, 0, 0, (i, j) => i < 10 || i > 24 ? ToeZ + 60 : ToeZ - 1e-3);
            var d = Design(terrain, new[] { new Vector3d(10, 10, ToeZ), new Vector3d(20, 12, ToeZ), new Vector3d(30, 10, ToeZ) }, SlopeToe.Sides.Left, direction, Similarity.Identity);
            d.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.NoDaylight, d.Status);
            Assert.NotEmpty(d.TerrainLeftAtToe);
            Assert.Equal(d.Message.IndexOf("TerrainLeftAtToe", StringComparison.Ordinal), d.Message.LastIndexOf("TerrainLeftAtToe", StringComparison.Ordinal));
            Assert.True(d.Message.IndexOf("; terrain next to the toe", StringComparison.Ordinal) > 0, d.Message);
        }

        // a floor at the toe's height with one block on it: the second run cuts what a toe a little below the floor cuts,
        // which needs no toe band. Each scene goes wrong when one part of what joins the toe is taken from the lowered
        // terrain (the signs at the slope's vertices, those at the terrain's, the seeds), or when the signs or the kind of
        // an edge are ignored
        [Theory]
        [InlineData(16, 16, 21, 19, 3, new[] { 19, 15, 11, 3, 5, 17 }, false, 1.8293)]
        [InlineData(12, 14, 17, 18, 2, new[] { 13, 9, 10, 15 }, false, 2.1346)]
        [InlineData(9, 17, 11, 22, 3, new[] { 9, 16, 20, 9 }, true, 4.0099)]
        [InlineData(11, 12, 12, 17, 3, new[] { 9, 16, 10, 9 }, true, 0.0)]
        public void BlockBesideTheToe_CutAsWithTheToeBelowTheFloor(int x0, int y0, int x1, int y1, int height, int[] toeXY, bool left, double volume)
        {
            var volumes = new List<double>();
            foreach (double below in new[] { 0, 1e-5 }) {
                var terrain = Grid(25, 0, 0, (i, j) => i >= x0 && i <= x1 && j >= y0 && j <= y1 ? ToeZ + height : ToeZ);
                var toe = Enumerable.Range(0, toeXY.Length / 2).Select(i => new Vector3d(toeXY[2 * i], toeXY[2 * i + 1], ToeZ - below));
                var d = Design(terrain, toe, left ? SlopeToe.Sides.Left : SlopeToe.Sides.Right, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
                Assert.True(d.Compute(), d.Status + " " + d.Message);
                // (the toe step is λ, less the rounding of a height)
                TerrainSlopeCatchLineTests.AssertComposite(d, false, 0.5 * d.UsedToeLowering);
                Assert.Equal(below == 0, d.UsedToeBand > 0);
                Assert.Empty(d.TerrainLeftAtToe);
                volumes.Add(d.Volume);
            }
            Assert.Equal(volume, volumes[1], 1e-3);
            Assert.Equal(volumes[1], volumes[0], 1e-3);
        }

        // a toe that starts on level ground at its own height and leaves it where the ground falls, turned, at map coordinates with LocalFrame: the
        // lowering is above ToeBand there, so the level ground is out of the first band, and only the wider one leaves it alone
        static TerrainSlopeDesign HalfLevel(double degrees, Similarity s, double length)
        {
            double c = Math.Cos(degrees * Math.PI / 180), n = Math.Sin(degrees * Math.PI / 180);
            Func<double, double, double, Vector3d> place = (x, y, z) => s.Apply(new Vector3d(0.7 * 5712000 + c * x - n * y, 5712000 + n * x + c * y, z));
            var ground = new DMesh3();
            for (int x = 0; x <= 24; ++x)
                for (int y = 0; y <= 24; ++y) ground.AppendVertex(place(x, y, 100 - 0.25 * Math.Max(0, x - 9)));
            for (int x = 0; x < 24; ++x)
                for (int y = 0; y < 24; ++y) {
                    int p = x * 25 + y, q = p + 25;
                    ground.AppendTriangle(p, q, q + 1); ground.AppendTriangle(p, q + 1, p + 1);
                }
            var d = new TerrainSlopeDesign { Terrain = ground, Tolerance = 0.01 * length, BuildComposite = true, LocalFrame = true, Direction = TerrainSlopeDesign.Directions.Fill };
            d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { place(5, 6, 100), place(19, 6, 100) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(0.5)));
            return d;
        }

        [Fact]
        public void HalfLevelGround_CuredByTheWiderBand()
        {
            // (the step at the toe is λ less the rounding of a height)
            Action<TerrainSlopeDesign, double> computes = (x, length) => {
                Assert.True(x.Compute(), x.Status + " " + x.Message);
                TerrainSlopeCatchLineTests.AssertComposite(x, true, x.UsedToeLowering - 1e-13 * length);
            };
            var plain = HalfLevel(0, Similarity.ByName("identity"), 1);
            computes(plain, 1);
            foreach (double degrees in new[] { 9.65, 51.65, 123.65, 225.65, 330.65 }) {
                var d = HalfLevel(degrees, Similarity.ByName("identity"), 1);
                computes(d, 1);
                Assert.Equal(plain.Volume, d.Volume, 1e-3 * plain.Volume);
                Assert.True(d.UsedToeBand > 1e-9 && d.UsedToeBand >= 2 * d.UsedToeLowering, $"{degrees}: band {d.UsedToeBand:R} lowering {d.UsedToeLowering:R}");     // (ToeBand is 3e-10)
                Assert.True(d.SnapBudget - d.budget_without_snap() >= 0.99 * d.UsedToeBand);
                Assert.True(d.CatchLineBandSlack >= d.UsedToeBand);

                double volume = d.Volume, band = d.UsedToeBand;
                int attempts = d.Attempts;
                DMesh3 first = d.Composite;
                computes(d, 1);
                Assert.Equal(volume, d.Volume); Assert.Equal(band, d.UsedToeBand); Assert.Equal(attempts, d.Attempts);
                Assert.Equal("", Invariance.Difference(first, d.Composite));
                foreach (string name in new[] { "scale 2^-10", "scale 2^10" }) {
                    Similarity s = Similarity.ByName(name);
                    var e = HalfLevel(degrees, s, s.Scale);
                    computes(e, s.Scale);
                    Assert.Equal(volume * s.Scale * s.Scale * s.Scale, e.Volume); Assert.Equal(attempts, e.Attempts);
                    Assert.Equal("", Invariance.Difference(first, Invariance.MappedBack(e.Composite, s)));
                }
            }
        }

        // (that the cases above reach the second run)
        [Fact]
        public void WithoutTheToeBand_Refused()
        {
            var d = Level(0.0, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            d.DisableToeBand = true;
            Assert.False(d.Compute());
            Assert.Equal(TerrainSlopeDesign.Statuses.SlopeViolation, d.Status);
        }

        [Fact]
        public void Reuse()
        {
            var d = Level(0.0, TerrainSlopeDesign.Directions.Cut, Similarity.Identity);
            Computes(d);
            var first = new DMesh3(d.Composite);
            double band = d.UsedToeBand;
            Assert.True(band > 0);
            Computes(d);
            Assert.Equal("", Invariance.Difference(first, d.Composite));
            Assert.Equal(band, d.UsedToeBand);
            d.Terrain = Level(1.0, TerrainSlopeDesign.Directions.Cut, Similarity.Identity).Terrain;
            Computes(d);
            Assert.Equal(0.0, d.UsedToeBand);
            Assert.True(d.Volume > 0);
        }

        static TerrainSlopeDesign Make(int kind, Similarity s)
        {
            return kind == 0 ? Below(0, 0, false, TerrainSlopeDesign.Directions.Cut, s)
                             : Basin(ToeZ, TerrainSlopeDesign.Directions.Auto, s);
        }

        public static IEnumerable<object[]> Frames() =>
            from kind in new[] { 0, 1 } from name in Similarity.Names() select new[] { kind, name[0] };

        [Theory]
        [MemberData(nameof(Frames))]
        public void Similarities(int kind, string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation);
            var d = Make(kind, s);
            // (far from the origin in a local frame: in the input's frame the basin with Direction Auto ends in
            // CompositeFailed there, with or without the toe band)
            d.LocalFrame = s.Translation != Vector3d.Zero;
            Computes(d);
            if (s.IsExact) {
                var r = Make(kind, Similarity.Identity);
                Computes(r);
                Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
                Assert.Equal("", Invariance.Difference(r.SlopeRegion, Invariance.MappedBack(d.SlopeRegion, s)));
            }
        }
    }
}
