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
    /// TerrainSlopeDesign.TerrainPockets: a slope ends where it first meets the terrain, so a ridge some mm high keeps a fill out of the
    /// hollow behind it (found on lidar ground: 8 m³ behind 7 mm). The design was right and did not say so.
    /// </summary>
    public class TerrainSlopePocketTests
    {
        const double Tolerance = 0.05;

        // A fill of 1:2 from a straight toe at x = -0.5, z = 10, from y = 0.3 to 10.3, over ground that is the same along y: at x = 1, 2, 3, ..
        // it is beyond[0], beyond[1], .. below the slope (above it where negative), 1 below it up to x = 0 and far above it after the last.
        // cut: the same upside down. low: this much below the slope at the terrain vertex (3, 5) only. leaves: from y = 9 on
        // the ground stays 1 below the slope as far as it goes, behind a ridge along y = 8, so the slope leaves the terrain there. s moves everything
        static TerrainSlopeDesign Design(double[] beyond, bool cut = false, TerrainSlopeDesign.Directions? direction = null, double low = double.NaN, Similarity s = null, bool localFrame = false,
                                         bool composite = true, bool leaves = false)
        {
            s = s ?? Similarity.Identity;
            Func<double, double, double, Vector3d> at = (x, y, z) => s.Apply(new Vector3d(x, y, cut ? 20 - z : z));
            var t = new DMesh3();
            const int x0 = -4, y0 = -8, ny = 26;
            int nx = beyond.Length + 12;
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) {
                    int x = x0 + i, y = y0 + j, k = x - 1;
                    double slope = 10 - (Math.Max(x, 0) + 0.5) / 2, d = k < 0 ? 1 : k < beyond.Length ? beyond[k] : -2;
                    if (leaves && x >= 3 && y >= 8) d = y == 8 ? -1 : 1;
                    if (x == 3 && y == 5 && double.IsNaN(low) == false) d = low;
                    t.AppendVertex(at(x, y, slope - d));
                }
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    int p = i * (ny + 1) + j, r = p + ny + 1;
                    t.AppendTriangle(p, r, r + 1); t.AppendTriangle(p, r + 1, p + 1);
                }
            var d0 = new TerrainSlopeDesign() {
                Terrain = t, Tolerance = s.ApplyLength(Tolerance), BuildComposite = composite, LocalFrame = localFrame,
                Direction = direction ?? (cut ? TerrainSlopeDesign.Directions.Cut : TerrainSlopeDesign.Directions.Fill)
            };
            d0.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(-0.5, 0.3, 10), at(-0.5, 10.3, 10) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(2)));
            d0.Compute();
            return d0;
        }

        // the cross section beyond the slope between the terrain vertices a and b (as in beyond)
        static double Section(double[] beyond, int a, int b)
        {
            double sum = 0;
            for (int i = a; i < b; ++i) {
                double p = beyond[i], q = beyond[i + 1];
                if (p > 0 && q > 0) sum += (p + q) / 2;
                else if (p > 0 || q > 0) { double h = Math.Max(p, q), l = Math.Min(p, q); sum += h * h / (h - l) / 2; }
            }
            return sum;
        }

        static void Good(TerrainSlopeDesign d, string what)
        {
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, $"{what}: {d.Status} {d.Message}");
            if (d.BuildComposite) Assert.True(d.Composite.CheckValidity(true, FailMode.ReturnOnly) && d.Composite.IsClosed() == false, $"{what}: composite");
        }

        static void Pocket(TerrainPocket p, bool fill, double volume, double area, double strip, double x, double z, string what)
        {
            Assert.Equal(fill, p.Fill);
            Assert.True(Math.Abs(p.Volume - volume) < 2e-3, $"{what}: volume {p.Volume} instead of {volume}");
            Assert.True(Math.Abs(p.PlanArea - area) < 2e-2, $"{what}: area {p.PlanArea} instead of {area}");
            Assert.True(Math.Abs(p.StripHeight - strip) < 1e-4, $"{what}: strip {p.StripHeight} instead of {strip}");
            Assert.True(Math.Abs(p.Point.x - x) < 1e-6 && Math.Abs(p.Point.z - z) < 1e-6 && p.Point.y > 0.29 && p.Point.y < 10.31, $"{what}: {p.Point}");
        }

        [Fact]
        public void AHollowBehindASmallRidgeIsNamed()
        {
            foreach (bool cut in new[] { false, true })
                foreach (bool auto in new[] { false, true })
                    foreach (double ridge in new[] { 0.002, 0.01, 0.045 }) {
                        string what = $"cut {cut}, auto {auto}, ridge {ridge}";
                        double[] beyond = { 1, 0.5, -ridge, 0.6, 0.7, -1 };
                        TerrainSlopeDesign d = Design(beyond, cut, auto ? TerrainSlopeDesign.Directions.Auto : (TerrainSlopeDesign.Directions?)null);
                        Good(d, what);
                        TerrainPocket p = Assert.Single(d.TerrainPockets);
                        double z = 10 - 5.5 / 2 - 0.7, width = 1 + 0.6 / (0.6 + ridge) + 0.7 / 1.7;
                        Pocket(p, cut == false, 10 * Section(beyond, 2, 5), 10 * width, ridge, 5, cut ? 20 - z : z, what);
                        Assert.Contains("1 pocket of terrain beyond the slope", d.Message);
                        Assert.Contains("TerrainPockets", d.Message);
                        // it is not part of the result
                        Assert.True(Math.Abs(d.Volume - 10 * (Section(beyond, 0, 2) + (1.25 + 1) / 2 * 0.5 + 1)) < 2e-3, $"{what}: {d.Volume}");
                    }
        }

        [Fact]
        public void OnlyPocketsWithinToleranceAndDeeperThanItAreNamed()
        {
            // a ridge above Tolerance, a hollow not deeper than Tolerance, no hollow, and a ridge below the slope, where the hollow is filled
            foreach (var beyond in new[] { new double[] { 1, 0.5, -0.06, 0.6, 0.7, -1 }, new double[] { 1, 0.5, -0.01, 0.03, 0.04, -1 }, new double[] { 1, 0.5, -0.01, -0.5, -1, -1 }, new double[] { 1, 0.5, 0.002, 0.6, 0.7, -1 } }) {
                TerrainSlopeDesign d = Design(beyond);
                Good(d, string.Join(" ", beyond));
                Assert.Empty(d.TerrainPockets);
                Assert.Equal("", d.Message);
            }
            Assert.True(Design(new double[] { 1, 0.5, 0.002, 0.6, 0.7, -1 }).Volume > Design(new double[] { 1, 0.5, -0.002, 0.6, 0.7, -1 }).Volume + 10);
        }

        // hollows that are joined to each other before one of them is joined to the slope: each has the height of the highest ridge on its way
        [Fact]
        public void SeveralHollowsInARow_EachHasTheHighestRidgeOnItsWay()
        {
            foreach (var (ridges, strips) in new[] {
                (new[] { 0.03, 0.01, 0.02 }, new[] { 0.03, 0.03, 0.03 }), (new[] { 0.01, 0.03, 0.02 }, new[] { 0.01, 0.03, 0.03 }),
                (new[] { 0.02, 0.01, 0.03 }, new[] { 0.02, 0.02, 0.03 }), (new[] { 0.02, 0.02, 0.02 }, new[] { 0.02, 0.02, 0.02 }), (new[] { 0.01, 0.06, 0.02 }, new[] { 0.01 }) }) {
                TerrainSlopeDesign d = Design(new double[] { 1, 0.5, -ridges[0], 0.6, -ridges[1], 0.7, -ridges[2], 0.8, -1 });
                Good(d, string.Join(" ", ridges));
                double[] found = d.TerrainPockets.OrderBy(p => p.Point.x).Select(p => p.StripHeight).ToArray();
                Assert.True(found.Length == strips.Length && found.Zip(strips, (f, e) => Math.Abs(f - e)).Max() < 1e-4, $"{string.Join(" ", ridges)}: {string.Join(" ", found)}");
            }
        }

        [Fact]
        public void TheMessageHasTheVolumeOfAllPockets()
        {
            TerrainSlopeDesign d = Design(new double[] { 1, 0.5, -0.01, 0.6, -0.01, 0.7, -1 });
            Good(d, "two pockets");
            Assert.Equal(2, d.TerrainPockets.Count);
            Assert.Contains(FormattableString.Invariant($"2 pockets of terrain beyond the slope (volume {d.TerrainPockets.Sum(p => p.Volume):G3})"), d.Message);
        }

        [Fact]
        public void APartialDesignNamesItsPocketOnce()
        {
            foreach (bool auto in new[] { false, true }) {
                TerrainSlopeDesign d = Design(new double[] { 1, 0.5, -0.01, 0.6, 0.7, -1 }, direction: auto ? TerrainSlopeDesign.Directions.Auto : (TerrainSlopeDesign.Directions?)null, leaves: true);
                Assert.True(d.Status == TerrainSlopeDesign.Statuses.NoDaylight, $"{d.Status} {d.Message}");
                Assert.True(Math.Abs(Assert.Single(d.TerrainPockets).StripHeight - 0.01) < 1e-4);
                Assert.Equal(2, d.Message.Split(new[] { "TerrainPockets" }, StringSplitOptions.None).Length);
            }
        }

        [Fact]
        public void TheStripIsTakenAtItsBestPlaceAndOverOtherPockets()
        {
            // the ridge is 0.2 high, at one terrain vertex 0.01
            TerrainSlopeDesign d = Design(new double[] { 1, 0.5, -0.2, 0.6, 0.7, -1 }, low: -0.01);
            Good(d, "low place");
            Assert.True(Math.Abs(Assert.Single(d.TerrainPockets).StripHeight - 0.01) < 1e-4);

            // two hollows, one behind the other: the way to the second goes over both ridges
            foreach (var ridges in new[] { (0.01, 0.03), (0.03, 0.01), (0.03, 0.07) }) {
                double[] beyond = { 1, 0.5, -ridges.Item1, 0.6, -ridges.Item2, 0.5, -1 };
                string what = ridges.ToString();
                d = Design(beyond);
                Good(d, what);
                Assert.Equal(ridges.Item2 > Tolerance ? 1 : 2, d.TerrainPockets.Count);
                List<TerrainPocket> p = d.TerrainPockets.OrderBy(q => q.Point.x).ToList();
                Assert.True(Math.Abs(p[0].StripHeight - ridges.Item1) < 1e-4 && Math.Abs(p[0].Volume - 10 * Section(beyond, 2, 4)) < 2e-3, what);
                if (p.Count == 1) continue;
                Assert.True(Math.Abs(p[1].StripHeight - Math.Max(ridges.Item1, ridges.Item2)) < 1e-4 && Math.Abs(p[1].Volume - 10 * Section(beyond, 4, 6)) < 2e-3, what);
                Assert.Contains("2 pockets of terrain", d.Message);
            }
        }

        // the 2^k scales give the same pockets bit for bit; turned (about z, the slope is a height field) and moved ones up to rounding
        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void ThePocketsMoveWithTheInput(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, PortableMath.AxisAngleMatrixD(Vector3d.AxisZ, 31), s.Translation);
            double[] beyond = { 1, 0.5, -0.02, 0.6, 0.7, -1 };
            foreach (bool localFrame in new[] { false, true }) {
                TerrainSlopeDesign a = Design(beyond, localFrame: localFrame), b = Design(beyond, s: s, localFrame: localFrame);
                Good(a, name); Good(b, name);
                TerrainPocket p = Assert.Single(a.TerrainPockets), q = Assert.Single(b.TerrainPockets);
                double k = s.Scale;
                if (s.IsExact && localFrame == false) {
                    Assert.Equal(p.Volume * k * k * k, q.Volume);
                    Assert.Equal(p.PlanArea * k * k, q.PlanArea);
                    Assert.Equal(p.StripHeight * k, q.StripHeight);
                    Assert.Equal(s.Apply(p.Point), q.Point);
                } else {
                    Assert.Equal(1, q.Volume / (k * k * k * p.Volume), 3);
                    Assert.True(Math.Abs(q.StripHeight / k - 0.02) < 1e-3, $"{name}: {q.StripHeight / k}");
                    Assert.Equal(p.Point.z, s.Inverse(q.Point + new Vector3d(b.UsedOrigin.x, b.UsedOrigin.y, 0)).z, 3);
                }
            }
        }

        [Fact]
        public void ASecondComputeAndADesignWithoutCompositeNameTheSame()
        {
            double[] beyond = { 1, 0.5, -0.02, 0.6, -0.01, 0.7, -1 };
            TerrainSlopeDesign d = Design(beyond), bare = Design(beyond, composite: false);
            Assert.Equal(2, d.TerrainPockets.Count);
            Func<TerrainSlopeDesign, string> all = (x) => string.Join("; ", x.TerrainPockets.Select(p => FormattableString.Invariant($"{p.Fill} {p.Point.x:R} {p.Point.y:R} {p.Point.z:R} {p.Volume:R} {p.PlanArea:R} {p.StripHeight:R}")));
            string first = all(d), message = d.Message;
            Assert.Equal(first, all(bare));
            d.Compute();
            Assert.Equal(first, all(d));
            Assert.Equal(message, d.Message);
            d.Terrain = Design(new double[] { 1, 0.5, -0.5, -1, -1 }).Terrain;
            d.Compute();
            Good(d, "other terrain");
            Assert.Empty(d.TerrainPockets);
        }
    }
}
