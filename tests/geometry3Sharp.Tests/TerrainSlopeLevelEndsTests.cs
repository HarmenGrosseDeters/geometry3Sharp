using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TerrainSlopeDesign with toes whose end lines lie on one line: in turned or moved coordinates only up to rounding, with a strip
    /// between them that is narrower than a rounding. The same design as the axis-parallel one (review of #4045).
    /// </summary>
    public class TerrainSlopeLevelEndsTests
    {
        const double Up = 1, Down = -1;

        // toes parallel to x, each from x0 to x1 at (y, z), sloping up towards +y (Up) or -y (Down)
        struct Toe { public double X0, X1, Y, Z, Side; }
        static Toe T(double x0, double x1, double y, double z, double side) => new Toe { X0 = x0, X1 = x1, Y = y, Z = z, Side = side };

        static Toe[] Layout(string name, double off = 0)
        {
            switch (name) {
                case "facing": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 0.5, 0, Down) };
                case "facing, far": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 1.25, 0, Down) };
                case "one above the other": return new[] { T(-4, 0, 0, 0, Up), T(-4, off, 0.5, 0, Up) };
                case "one above the other, one plane": return new[] { T(-4, 0, 0, 0, Up), T(-4, off, 0.5, 0.5, Up) };
                case "side by side": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 0.5, 0, Up) };
                case "side by side, one plane": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 0.5, 0.5, Up) };
                case "opposite": return new[] { T(-4, 0, 0, 0, Up), T(-4, off, 0.5, 0, Down) };
                case "three": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 0.4, 0, Up), T(-4, 2 * off, 0.7, 0.1, Up) };
                case "three, one between": return new[] { T(-4, 0, 0, 0, Up), T(off - 1e-5, 4, 0.4, 0, Up), T(0, 4, 1.1, 0, Down) };
                case "three, one facing": return new[] { T(-4, 0, 0, 0, Up), T(off, 4, 0.4, 0, Up), T(0, 4, 1.1, 0, Down) };
            }
            throw new ArgumentException(name);
        }

        public static IEnumerable<object[]> Layouts() =>
            new[] { "facing", "facing, far", "one above the other", "one above the other, one plane", "side by side", "side by side, one plane", "opposite", "three", "three, one facing", "three, one between" }.Select(s => new object[] { s });

        // wavy ground around z = 1 (mirrored: a fill)
        static TerrainSlopeDesign Design(IEnumerable<Toe> toes, Func<Vector3d, Vector3d> place, bool fill = false, bool local = false, double length = 1)
        {
            Func<double, double, double, Vector3d> at = (x, y, z) => place(new Vector3d(x, y, fill ? -z : z));
            const int nx = 27, ny = 19;
            var m = new DMesh3();
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double x = i - 13 + 0.37, y = j - 8 + 0.21;
                    m.AppendVertex(at(x, y, 1 + 0.3 * Math.Sin(0.9 * x) * Math.Cos(0.7 * y)));
                }
            for (int j = 0; j + 1 < ny; ++j)
                for (int i = 0; i + 1 < nx; ++i) {
                    int a = j * nx + i, d = a + nx;
                    m.AppendTriangle(a, a + 1, d + 1); m.AppendTriangle(a, d + 1, d);
                }
            var r = new TerrainSlopeDesign { Terrain = m, Tolerance = 0.02 * length, BuildComposite = true, LocalFrame = local,
                                             Direction = fill ? TerrainSlopeDesign.Directions.Fill : TerrainSlopeDesign.Directions.Cut };
            foreach (Toe t in toes)
                r.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(t.X0, t.Y, t.Z), at(t.X1, t.Y, t.Z) }, false, t.Side > 0 ? SlopeToe.Sides.Left : SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
            return r;
        }

        static Func<Vector3d, Vector3d> Turned(double degrees, double origin)
        {
            double c = Math.Cos(degrees * Math.PI / 180), s = Math.Sin(degrees * Math.PI / 180);
            return v => new Vector3d(0.7 * origin + c * v.x - s * v.y, origin + s * v.x + c * v.y, v.z);
        }

        static double Built(TerrainSlopeDesign d, string what)
        {
            Assert.True(d.Compute(), $"{what}: {d.Status} {d.Message}");
            TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            return d.Volume;
        }

        [Theory]
        [MemberData(nameof(Layouts))]
        public void Turned_TheSameSlopes(string layout)
        {
            double expected = Built(Design(Layout(layout), p => p), layout);
            Assert.True(expected > 1);
            foreach (double origin in new[] { 0, 300.0, 5712000 })
                foreach (int degrees in new[] { 10, 27, 45, 90, 133, 200, 270, 311 }) {
                    string what = $"{layout}, {degrees} degrees at {origin}";
                    bool fill = degrees % 2 == 0, local = origin > 0 && degrees % 10 == 0;
                    Assert.Equal(expected, Built(Design(Layout(layout), Turned(degrees, origin), fill, local), what), 1e-4 * expected);
                }
        }

        // the ends miss each other's lines by up to twice MinFeatureSize, on both sides
        [Theory]
        [MemberData(nameof(Layouts))]
        public void AlmostLevel_TheSameSlopes(string layout)
        {
            double expected = Built(Design(Layout(layout), p => p), layout);
            foreach (double off in new[] { 1e-14, 1e-13, 1e-12, 1e-10, 1e-8, 2e-8, 1e-7 })
                foreach (int sign in new[] { -1, 1 })
                    foreach (int degrees in new[] { 0, 27, 270 })
                        Assert.Equal(expected, Built(Design(Layout(layout, sign * off), Turned(degrees, 0)), $"{layout}, off {sign * off}, {degrees} degrees"), 1e-4 * expected);
        }

        [Theory]
        [MemberData(nameof(Layouts))]
        public void OrderAndDirectionOfTheToes_DoNotMatter(string layout)
        {
            var d = Design(Layout(layout), Turned(27, 0));
            double expected = Built(d, layout);
            Assert.Equal(expected, Built(Design(Enumerable.Reverse(Layout(layout)), Turned(27, 0)), layout + ", other order"), 1e-7);
            var r = Design(new Toe[0], Turned(27, 0));
            foreach (SlopeToe t in d.Toes)
                r.Toes.Add(SlopeToe.Constant(Enumerable.Reverse(t.Points).ToList(), false, t.Side == SlopeToe.Sides.Left ? SlopeToe.Sides.Right : SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
            Assert.Equal(expected, Built(r, layout + ", reversed"), 1e-7);
        }

        [Fact]
        public void Reuse_GivesTheSame()
        {
            var d = Design(Layout("facing"), Turned(27, 0));
            Built(d, "first");
            var first = d.Composite;
            Built(d, "second");
            Assert.Equal("", Invariance.Difference(first, d.Composite));
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation);
            Func<Vector3d, Vector3d> own = Turned(27, 0);
            foreach (string layout in new[] { "facing, far", "three" }) {
                var r = Design(Layout(layout), own); var d = Design(Layout(layout), p => s.Apply(own(p)), length: s.Scale);
                double expected = Built(r, layout), cube = s.Scale * s.Scale * s.Scale;
                Assert.Equal(expected, Built(d, layout + ", " + name) / cube, 1e-4 * expected);
                if (s.IsExact == false) continue;
                Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
                Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
                Assert.Equal(expected * cube, d.Volume);
            }
        }

        // another toe between the two ends, or another pair of such ends across them
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SomethingBetweenTheEnds_TheSameSlopes(bool pair)
        {
            Func<Func<Vector3d, Vector3d>, TerrainSlopeDesign> make = place => {
                var d = Design(new[] { T(-4, 0, 0, 0, Up), T(0, 4, 3, 0, Down) }, place);
                Func<double, double, double, Vector3d> at = (x, y, z) => place(new Vector3d(x, y, z));
                if (pair) {
                    // (toes along y with their ends level at y = 1.5, on both sides)
                    d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(-1.5, 1.5, 0), at(-1.5, 2.8, 0) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
                    d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(1.5, 0.2, 0), at(1.5, 1.5, 0) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                } else
                    d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { at(-1, 1.4, 0.2), at(1.2, 1.7, 0.2) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                return d;
            };
            double expected = Built(make(p => p), "axis-parallel");
            foreach (int degrees in new[] { 27, 45, 90, 200 })
                Assert.Equal(expected, Built(make(Turned(degrees, 0)), $"{degrees} degrees"), 1e-4 * expected);
        }

        // a U with level ends and the slope inside, whose mouth lies on the end line of another toe
        [Fact]
        public void AlongTheMouthOfAU_TheSameSlopes()
        {
            Func<Func<Vector3d, Vector3d>, TerrainSlopeDesign> make = place => {
                var d = Design(new[] { T(-4, 0, 0, 0, Up) }, place);
                d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { new Vector3d(0, 0.4, 0), new Vector3d(3, 0.4, 0), new Vector3d(3, 2.4, 0), new Vector3d(0, 2.4, 0) }.Select(place).ToList(),
                                             false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                return d;
            };
            double expected = Built(make(p => p), "axis-parallel");
            Assert.True(expected > 4);
            foreach (int degrees in new[] { 10, 27, 45, 90, 133, 200, 270, 311 })
                Assert.Equal(expected, Built(make(Turned(degrees, 0)), $"{degrees} degrees"), 1e-4 * expected);
        }

        // half a micrometre is no rounding, also not where the toe's last segment is short: each limit stays on its own normal
        [Fact]
        public void EndsHalfAMicrometreApart_AreNotJoined()
        {
            Action<TerrainSlopeDesign> left = d => d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { new Vector3d(-4, 0, 0), new Vector3d(-0.1, 0, 0), new Vector3d(0, 0, 0) },
                                                                                false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
            Action<TerrainSlopeDesign> right = d => d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { new Vector3d(5e-7, 3, 0), new Vector3d(0.1, 3, 0), new Vector3d(4, 3, 0) },
                                                                                 false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
            Func<Action<TerrainSlopeDesign>[], double> volume = add => {
                var d = Design(new Toe[0], p => p);
                foreach (var a in add) a(d);
                return Built(d, "short ends");
            };
            // (3 apart, the slopes do not meet)
            Assert.Equal(volume(new[] { left }) + volume(new[] { right }), volume(new[] { left, right }), 1e-9);
        }

        // the end of another toe on the end line, but that toe runs at an angle: its own end line is another one, and the first toe's
        // end line goes straight on (moving the end off the line by a hair changes nothing). At -30 degrees the two slopes touch in that end only,
        // 0.5 and 0.3 high
        [Theory]
        [InlineData(30)]
        [InlineData(-30)]
        public void AnEndOfAToeAtAnAngle_DoesNotBendTheEndLine(int angle)
        {
            double c = Math.Cos(angle * Math.PI / 180), s = Math.Sin(angle * Math.PI / 180);
            Func<double, double> volume = off => {
                var d = Design(new[] { T(-4, 0, 0, 0, Up) }, p => p);
                d.Toes.Add(SlopeToe.Constant(new List<Vector3d> { new Vector3d(off, 0.5, 0.3), new Vector3d(4 * c, 0.5 + 4 * s, 0.3) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                return Built(d, $"{angle} degrees, {off}");
            };
            double expected = volume(0);
            Assert.Equal(volume(1e-4), expected, 1e-3);
            for (int k = 0; k < 36; ++k)
                foreach (double origin in new[] { 0, 5712000.0 }) {
                    var place = Turned(10 * k, origin);
                    var d = Design(new[] { T(-4, 0, 0, 0, Up) }, place, k % 2 == 1);
                    double z = k % 2 == 1 ? -0.3 : 0.3;
                    d.Toes.Add(SlopeToe.Constant(new[] { new Vector3d(0, 0.5, z), new Vector3d(4 * c, 0.5 + 4 * s, z) }.Select(place).ToList(), false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                    Assert.Equal(expected, Built(d, $"{angle}, turned by {10 * k} degrees at {origin}"), 1e-3 * expected);
                }
        }

        // last segments of 5 mm: at UTM coordinates the rounding turns them, and with them the end lines, by up to 2e-7
        [Fact]
        public void ShortLastSegmentsAtUtm()
        {
            for (int k = 0; k < 72; ++k) {
                var place = Turned(5 * k, 5712000);
                var d = Design(new Toe[0], place);
                d.Toes.Add(SlopeToe.Constant(new[] { new Vector3d(-4, 0, 0), new Vector3d(-0.005, 0, 0), new Vector3d(0, 0, 0) }.Select(place).ToList(), false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                d.Toes.Add(SlopeToe.Constant(new[] { new Vector3d(0, 1.25, 0), new Vector3d(0.005, 1.25, 0), new Vector3d(4, 1.25, 0) }.Select(place).ToList(), false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1)));
                Built(d, $"{5 * k} degrees");
            }
        }

        // the surface steps along x = 0, with vertices at y = 0, 1, 1 + 1e-9 and 3 on the left side and, "same", on the right one too; else that
        // side ends at 1. The short edge goes, and what is at its removed end goes with it on both sides, in a realization at another
        // height again
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AShortEdgeAtAStep_GoesOnBothSides(bool same)
        {
            double[] ys = { 0, 1, 1 + 1e-9, 3 };
            var labels = new List<List<int>>();
            var onBarrier = new List<bool>();
            Func<double, DMesh3> make = z => {
                labels.Clear(); onBarrier.Clear();
                var m = new DMesh3(false, false, false, true);
                Func<double, double, double, int[], bool, int> v = (x, y, h, l, bar) => { labels.Add(l.ToList()); onBarrier.Add(bar); return m.AppendVertex(new Vector3d(x, y, h)); };
                int far = v(-2, 1.5, z, new[] { 0 }, false), near = v(2, 0.5, z + 1, new[] { 1 }, false);
                // (the kept end lies on one plane more)
                int[] left = ys.Select((y, i) => v(0, y, z, i == 2 ? new[] { 0, 2 } : new[] { 0 }, true)).ToArray();
                int[] right = (same ? ys : ys.Take(2)).Select((y, i) => v(0, y, z + 1, i == 2 ? new[] { 1, 2 } : new[] { 1 }, true)).ToArray();
                for (int i = 0; i + 1 < left.Length; ++i) m.AppendTriangle(far, left[i], left[i + 1], 0);
                for (int i = 0; i + 1 < right.Length; ++i) m.AppendTriangle(near, right[i + 1], right[i], 1);
                return m;
            };
            var made = new List<Vector2d[]>();
            DMesh3 a = make(0);
            Assert.Equal(1, SlopeMap.CollapseShortEdges(a, labels, onBarrier, 1e-6, made, v => a.GetVertex(v).z));
            DMesh3 b = make(-1e-7);
            Assert.Equal(1, SlopeMap.ReplayCollapses(b, made, v => b.GetVertex(v).z));
            foreach (DMesh3 m in new[] { a, b }) {
                Func<int, double[]> side = l => m.VertexIndices().Where(v => m.GetVertex(v).x == 0 && labels[v].Contains(l)).Select(v => m.GetVertex(v).y).OrderBy(y => y).ToArray();
                Assert.Equal(new[] { 0, 1 + 1e-9, 3 }, side(0));
                Assert.Equal(same ? new[] { 0, 1 + 1e-9, 3 } : new[] { 0, 1 + 1e-9 }, side(1));
            }
            // (without heights nothing can move: nothing goes)
            if (same == false) Assert.Equal(0, SlopeMap.CollapseShortEdges(make(0), labels, onBarrier, 1e-6, null));
        }

        // a corner of the slope area on two barriers goes only onto a vertex on both, or over at most cornerMove
        [Theory]
        [InlineData(1e-7, new[] { 5 }, 0)]
        [InlineData(1e-7, new[] { 5, 6 }, 1)]
        [InlineData(1e-6, new[] { 5 }, 1)]
        public void AShortEdgeAtACorner_KeepsTheCorner(double cornerMove, int[] barriersOfKept, int collapses)
        {
            var m = new DMesh3(false, false, false, true);
            int o = m.AppendVertex(new Vector3d(-2, 1, 0)), a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(0, 1, 0)), c = m.AppendVertex(new Vector3d(0, 1 + 5e-7, 0));
            m.AppendTriangle(o, a, b, 0); m.AppendTriangle(o, b, c, 0);
            var labels = new List<List<int>> { new List<int> { 0 }, new List<int> { 0 }, new List<int> { 0, 1 }, new List<int> { 0 } };
            var at = new Dictionary<Vector2d, List<int>> { { m.GetVertex(b).xy, barriersOfKept.ToList() }, { m.GetVertex(c).xy, new List<int> { 5, 6 } } };
            Assert.Equal(collapses, SlopeMap.CollapseShortEdges(m, labels, new List<bool> { false, true, true, true }, 1e-6, null, null, at, cornerMove));
        }

        // ends of two toes 1 cm apart at UTM coordinates without LocalFrame, where the smallest feature is 1.5 cm: the repair moved corners of
        // the slope area by that much, and the volumes were up to 0.4 % off
        [Fact]
        public void EndsACentimetreApartAtUtm_TheVolumeOfTheLocalFrame()
        {
            for (int k = 0; k < 24; ++k) {
                Func<bool, double> volume = local => {
                    var place = Turned(15 * k + 5, 5712000);
                    var d = Design(new[] { T(-4, 0, 0, 0, Up), T(0.01, 4, 0.5, 0.1, Down) }, place, false, local);
                    return Built(d, $"{15 * k + 5} degrees, {local}");
                };
                double expected = volume(true);
                Assert.Equal(expected, volume(false), 3e-4 * expected);
            }
        }

        // a toe that lies on the end line of another one, beyond the reach of that one's slope: the end line and the toe are one line up to
        // rounding only, and each slope is the one of its toe alone
        [Theory]
        [InlineData(1.0)]
        [InlineData(-1.0)]
        public void AToeOnTheEndLineOfAnother_KeepsItsSlope(double side)
        {
            for (int k = 0; k < 36; ++k)
                foreach (double origin in new[] { 0, 5712000.0 }) {
                    var place = Turned(10 * k + 3, origin);
                    Func<bool, bool, double> volume = (a, b) => {
                        var d = Design(a ? new[] { T(-4, 0, 0, 0, Up) } : new Toe[0], place);
                        if (b) d.Toes.Add(SlopeToe.Constant(new[] { new Vector3d(0, 2, 0), new Vector3d(0, 4, 0) }.Select(place).ToList(), false,
                                                            side > 0 ? SlopeToe.Sides.Right : SlopeToe.Sides.Left, SlopeSpec.Ratio(1)));
                        return Built(d, $"{10 * k + 3} degrees at {origin}");
                    };
                    double expected = volume(true, false) + volume(false, true);
                    Assert.Equal(expected, volume(true, true), 1e-3 * expected);
                }
        }

        // four ends that miss one line by 2.4e-8, at UTM coordinates: a limit of 1e-9 of the size leaves strips between their end lines
        [Fact]
        public void FourEndsAlmostOnOneLineAtUtm()
        {
            const double off = 2.4e-8;
            var toes = new[] { T(0, 3.87, -1.66, -0.15, Down), T(-1.02, -off, -0.82, -0.03, Up), T(-3.83, 0, -0.48, 0, Down), T(-2.82, -off, -1.74, -0.12, Up) };
            double expected = Built(Design(toes, p => p), "axis-parallel");
            for (int k = 0; k < 24; ++k)
                Assert.Equal(expected, Built(Design(toes, Turned(15 * k + 7, 5712000)), $"{15 * k + 7} degrees"), 1e-3 * expected);
        }
    }
}
