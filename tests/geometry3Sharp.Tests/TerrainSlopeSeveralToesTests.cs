using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Several toes in one design: each toe's slope ends at that toe's own end lines (#3891). The judge is the design of each
    /// toe alone: on a grid of points the terrain with all slopes is the lowest (cut) or highest (fill) of the terrains with one.
    /// </summary>
    public class TerrainSlopeSeveralToesTests
    {
        static DMesh3 Ground(int n, Func<int, int, double> z, Similarity s)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) m.AppendVertex(s.Apply(new Vector3d(i, j, z(i, j))));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int k = j * n + i; m.AppendTriangle(k, k + 1, k + n + 1); m.AppendTriangle(k, k + n + 1, k + n); }
            return m;
        }

        static TerrainSlopeDesign Design(DMesh3 terrain, bool cut, Similarity s, params SlopeToe[] toes)
        {
            var d = new TerrainSlopeDesign { Terrain = terrain, Tolerance = s.ApplyLength(0.05), BuildComposite = true,
                Direction = cut ? TerrainSlopeDesign.Directions.Cut : TerrainSlopeDesign.Directions.Fill };
            d.Toes.AddRange(toes);
            return d;
        }

        static SlopeToe Toe(SlopeToe.Sides side, double z, Similarity s, params double[] xy)
        {
            var p = Enumerable.Range(0, xy.Length / 2).Select(i => s.Apply(new Vector3d(xy[2 * i], xy[2 * i + 1], z))).ToList();
            return SlopeToe.Constant(p, side == SlopeToe.Sides.Inside || side == SlopeToe.Sides.Outside, side, SlopeSpec.Ratio(1));
        }

        // two or three toes of random shape in flat or waving ground of 40 m
        static TerrainSlopeDesign Random(int seed, bool rough)
        {
            var r = new Random(seed * 131 + (rough ? 1 : 0));
            Func<double, double, double> u = (a, b) => a + (b - a) * r.NextDouble();
            double phase = u(0, 6), height = u(0.2, 1);
            DMesh3 terrain = Ground(41, (i, j) => rough ? 91 + height * Math.Sin(i / 6.0 + phase) * Math.Cos(j / 7.0) + u(0, 0.1) : 91, Similarity.Identity);
            bool cut = r.Next(2) == 0;
            double level = u(0.8, 3) * (cut ? -1 : 1);
            bool whole = r.Next(2) == 0;
            double ratio = new[] { 1, 1.5, 2 }[r.Next(3)];
            var d = Design(terrain, cut, Similarity.Identity);
            int toes = 2 + r.Next(2);
            for (int q = 0; q < toes; ++q) {
                int style = r.Next(6);
                double cx = u(10, 30), cy = u(10, 30), z = Math.Round(91 + level + (r.Next(2) == 0 ? 0 : u(-0.4, 0.4)), 2);
                double angle = whole ? r.Next(4) * Math.PI / 2 : u(0, 6.28), w = u(3, 8), e = u(2, 6);
                var p = new List<Vector2d>();
                if (style == 0) { p.Add(new Vector2d(-w, 0)); p.Add(new Vector2d(w, 0)); }
                else if (style == 1) { p.Add(new Vector2d(-w, 0)); p.Add(Vector2d.Zero); p.Add(new Vector2d(0, e)); }
                else if (style == 2) { p.Add(new Vector2d(-w, 0)); p.Add(Vector2d.Zero); p.Add(new Vector2d(0, e)); p.Add(new Vector2d(w, e)); p.Add(new Vector2d(w, 2 * e)); }
                else if (style == 3) { p.Add(new Vector2d(-w, 0)); p.Add(new Vector2d(-w / 3, u(-e, e))); p.Add(new Vector2d(w / 3, u(-e, e))); p.Add(new Vector2d(w, 0)); }
                else if (style == 4) { p.Add(new Vector2d(-w, e)); p.Add(new Vector2d(-w, 0)); p.Add(new Vector2d(w, 0)); p.Add(new Vector2d(w, e * u(0.5, 1.5))); }
                else { p.Add(new Vector2d(-w, -e)); p.Add(new Vector2d(w, -e)); p.Add(new Vector2d(w, e)); p.Add(new Vector2d(-w, e)); }
                bool closed = style == 5;
                int digits = whole ? 0 : 2;
                double c = Math.Cos(angle), s = Math.Sin(angle);
                var points = p.Select(v => new Vector3d(Math.Round(cx + v.x * c - v.y * s, digits), Math.Round(cy + v.x * s + v.y * c, digits), z)).ToList();
                for (int i = points.Count - 1; i > 0; --i) if (points[i] == points[i - 1]) points.RemoveAt(i);
                var side = closed ? SlopeToe.Sides.Outside : (r.Next(2) == 0 ? SlopeToe.Sides.Left : SlopeToe.Sides.Right);
                d.Toes.Add(SlopeToe.Constant(points, closed, side, SlopeSpec.Ratio(ratio)));
            }
            return d;
        }

        // the heights of a height field at n x n points of the box (NaN: none)
        static double[,] Heights(DMesh3 m, AxisAlignedBox3d box, int n)
        {
            var z = new double[n, n];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) z[i, j] = double.NaN;
            double step = box.Width / n;
            Vector2d o = box.Min.xy + new Vector2d(0.37 * step, 0.41 * step);
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                Vector2d p = (a.xy - o) / step, q = (b.xy - o) / step, r = (c.xy - o) / step;
                double area = (q - p).DotPerp(r - p);
                if (Math.Abs(area) < 1e-12) continue;
                int i1 = Math.Min(n - 1, (int)Math.Floor(Math.Max(p.x, Math.Max(q.x, r.x)))), j1 = Math.Min(n - 1, (int)Math.Floor(Math.Max(p.y, Math.Max(q.y, r.y))));
                for (int i = Math.Max(0, (int)Math.Ceiling(Math.Min(p.x, Math.Min(q.x, r.x)))); i <= i1; ++i)
                    for (int j = Math.Max(0, (int)Math.Ceiling(Math.Min(p.y, Math.Min(q.y, r.y)))); j <= j1; ++j) {
                        var x = new Vector2d(i, j);
                        double wa = (q - x).DotPerp(r - x) / area, wb = (r - x).DotPerp(p - x) / area, wc = 1 - wa - wb;
                        if (wa >= -1e-9 && wb >= -1e-9 && wc >= -1e-9) z[i, j] = wa * a.z + wb * b.z + wc * c.z;
                    }
            }
            return z;
        }

        // the volume between the design's composite and that of its toes one by one, each deviation above 0.1 m
        static double AgainstEachAlone(TerrainSlopeDesign d)
        {
            const int n = 200;
            bool cut = d.Direction == TerrainSlopeDesign.Directions.Cut;
            var box = d.Terrain.GetBounds();
            var expected = Heights(d.Terrain, box, n);
            foreach (SlopeToe toe in d.Toes) {
                var one = Design(d.Terrain, cut, Similarity.Identity, toe);
                one.Compute();
                Assert.NotNull(one.Composite);
                var z = Heights(one.Composite, box, n);
                for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) expected[i, j] = cut ? Math.Min(expected[i, j], z[i, j]) : Math.Max(expected[i, j], z[i, j]);
            }
            var all = Heights(d.Composite, box, n);
            double sum = 0, cell = box.Width / n * box.Width / n;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    double e = Math.Abs(all[i, j] - expected[i, j]);
                    if (e > 0.1) sum += e * cell;
                }
            return sum;
        }

        static void AssertClean(TerrainSlopeDesign d, string what)
        {
            Assert.True(d.Compute(), $"{what}: {d.Status} {d.Message}");
            TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            double off = AgainstEachAlone(d);
            Assert.True(off <= 0.05 + 0.01 * d.Volume, $"{what}: {off} of {d.Volume}");
        }

        static TerrainSlopeDesign Issue(double dy, Similarity s) =>
            Design(Ground(41, (i, j) => 91, s), true, s,
                Toe(SlopeToe.Sides.Right, 90, s, 16, 14, 20, 14, 20, 16),
                Toe(SlopeToe.Sides.Left, 90, s, 17, 21 + dy, 25, 21 + dy, 25, 19 + dy, 32, 19 + dy, 32, 16 + dy));

        // #3891: the round end of the second toe's slope went across that toe's end line into the first one's area (13.987, by hand 13.452)
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.001)]
        [InlineData(0.3)]
        public void SlopeEndsAtItsOwnEndLine(double dy)
        {
            var d = Issue(dy, Similarity.Identity);
            AssertClean(d, "dy " + dy);
            Assert.InRange(d.Volume, 13.45, 13.47);
            // (the slope surface and the composite are one surface there: neither has a slope beyond the line y = 16 + dy)
            var spatial = new DMeshAABBTree3(d.SlopeSurface, true);
            Assert.Equal(DMesh3.InvalidID, spatial.FindNearestHitTriangle(new Ray3d(new Vector3d(32.2, 15.5, 200), -Vector3d.AxisZ)));
        }

        // designs whose slope was too large (up to 27 %), or refused because a slope beyond its end undercut another toe
        [Theory]
        [InlineData(1249, false)]
        [InlineData(2327, false)]
        [InlineData(1197, false)]
        [InlineData(785, false)]
        [InlineData(1365, false)]
        [InlineData(2229, false)]
        [InlineData(2662, false)]
        [InlineData(1835, true)]
        [InlineData(1690, true)]
        [InlineData(2124, true)]
        [InlineData(2063, true)]
        [InlineData(4917, true)]
        public void SeveralToes_AreEachToeAlone(int seed, bool rough) { AssertClean(Random(seed, rough), "seed " + seed); }

        // a toe that turns back so far that the line of its first end limit, extended backwards, crosses its slope beyond the second
        // one: the limit goes outwards only
        [Fact]
        public void HookedToe_KeepsItsWholeSlope()
        {
            Similarity s = Similarity.Identity;
            var d = Design(Ground(41, (i, j) => 91, s), true, s,
                Toe(SlopeToe.Sides.Left, 85, s, 18, 18, 23, 24, 17, 13, 13, 20, 12, 22), Toe(SlopeToe.Sides.Outside, 90, s, 4, 4, 6, 4, 6, 6));
            AssertClean(d, "hook");
        }

        // an open toe inside a closed one: the slope outside the closed toe stays outside, it does not come up through the pad
        [Fact]
        public void SlopeOfAClosedToe_StaysOnItsSide()
        {
            Similarity s = Similarity.Identity;
            var d = Design(Ground(41, (i, j) => 91, s), false, s,
                Toe(SlopeToe.Sides.Left, 94, s, 27, 12, 27, 26, 15, 26), Toe(SlopeToe.Sides.Outside, 94, s, 30, 10, 30, 28, 12, 28, 12, 10));
            AssertClean(d, "nested");
        }

        // two toes in line with a gap, and turned: each slope ends at the gap, nothing is left over between them
        [Theory]
        [InlineData(0.01, 0)]
        [InlineData(0.01, 15)]
        [InlineData(0.5, 0)]
        [InlineData(0.5, 90)]
        public void ToesThatContinueEachOther(double gap, double turn)
        {
            Similarity s = Similarity.Identity;
            double c = Math.Cos(turn * MathUtil.Deg2Rad), q = Math.Sin(turn * MathUtil.Deg2Rad);
            var d = Design(Ground(41, (i, j) => 91, s), true, s, Toe(SlopeToe.Sides.Right, 89, s, 10, 20, 20, 20),
                Toe(SlopeToe.Sides.Right, 89, s, 20 + gap * c, 20 + gap * q, 20 + (gap + 10) * c, 20 + (gap + 10) * q));
            Assert.True(d.Compute(), d.Message);
            Assert.InRange(d.Volume, 40 - 1e-3, 40 + 1e-3);     // (two walls of 10 m, 2 m deep, 1:1)
        }

        // one toe, or closed toes apart, as before: the volumes of master
        [Fact]
        public void SeparateClosedToes_AreEachToeAlone()
        {
            Similarity s = Similarity.Identity;
            var a = Toe(SlopeToe.Sides.Outside, 89, s, 5, 5, 12, 5, 12, 12, 5, 12); var b = Toe(SlopeToe.Sides.Outside, 89.5, s, 25, 24, 34, 25, 30, 33);
            var both = Design(Ground(41, (i, j) => 91, s), true, s, a, b);
            AssertClean(both, "closed");
            double sum = 0;
            foreach (SlopeToe t in new[] { a, b }) { var one = Design(both.Terrain, true, s, t); Assert.True(one.Compute()); sum += one.Volume; }
            Assert.InRange(both.Volume, sum - 0.01, sum + 0.01);
        }

        static Similarity ZUp(string name)
        {
            Similarity s = Similarity.ByName(name);
            return s.IsRotated ? new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation) : s;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Similarities(string name)
        {
            Similarity s = ZUp(name);
            var r = Issue(0.3, Similarity.Identity); var d = Issue(0.3, s);
            d.LocalFrame = s.Scale < 0.01 && s.Translation != Vector3d.Zero;    // (a design of millimetres at map coordinates)
            Assert.True(r.Compute(), r.Message);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.InRange(d.Volume / (s.Scale * s.Scale * s.Scale), 13.45, 13.47);
            if (s.IsExact == false) return;
            Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
            Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
            Assert.Equal(r.Volume * s.Scale * s.Scale * s.Scale, d.Volume);
        }

        [Fact]
        public void ComputeTwice_AndTheToesInAnotherOrder()
        {
            var d = Issue(0.3, Similarity.Identity);
            Assert.True(d.Compute(), d.Message);
            var surface = d.SlopeSurface; var composite = d.Composite;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal("", Invariance.Difference(surface, d.SlopeSurface));
            Assert.Equal("", Invariance.Difference(composite, d.Composite));
            double volume = d.Volume;
            d.Toes.Reverse();
            Assert.True(d.Compute(), d.Message);
            Assert.InRange(d.Volume, volume - 1e-3, volume + 1e-3);
        }

        // the slopes are the same whatever the order their pieces go in, and with merging in between
        [Fact]
        public void PiecesInAnotherOrder_TheSameVolume()
        {
            var d = Issue(0, Similarity.Identity);
            Assert.True(d.Compute(), d.Message);
            for (int seed = 0; seed < 4; ++seed) {
                var o = Issue(0, Similarity.Identity);
                o.InsertionSeed = (ulong)(seed + 5); o.CompactDuringInsert = seed % 2 == 1;
                Assert.True(o.Compute(), o.Message);
                Assert.InRange(o.Volume, d.Volume - 1e-6, d.Volume + 1e-6);
                o.ReinsertAfterSimplify = true;     // (the same pieces again change nothing)
                Assert.True(o.Compute(), o.Message);
                Assert.InRange(o.Volume, d.Volume - 1e-6, d.Volume + 1e-6);
            }
        }

        // two toes whose ends are 1 cm apart at map coordinates, nearer than UsedMinFeatureSize: the short edge between the end of the first toe
        // and the limit there collapses onto the limit's point, and the edge along the toe has to stay known as a toe, or its slope is lost
        [Theory]
        [InlineData(true, 412357.0, 5654331.84, 412361.62, 5654332.0, 412361.63, 5654332.0, 412367.0, 5654330.67)]
        [InlineData(true, 412357.12, 5654330.4, 412361.34, 5654331.94, 412361.35, 5654331.94, 412367.15, 5654330.44)]
        [InlineData(false, 412365.12, 5654327.98, 412361.65, 5654332.68, 412361.65, 5654332.69, 412360.5, 5654336.84)]
        public void EndsNearerThanTheSmallestFeature_KeepBothSlopes(bool cut, params double[] xy)
        {
            var map = new Vector3d(412350, 5654320, 0);
            Func<DMesh3> ground = () => {
                var m = Ground(13, (i, j) => 0, Similarity.Identity);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    m.SetVertex(v, map + new Vector3d(2 * p.x, 2 * p.y, cut ? 1.5 : -1.5));
                }
                return m;
            };
            Func<int, SlopeToe> toe = k => SlopeToe.Constant(new List<Vector3d> { new Vector3d(xy[4 * k], xy[4 * k + 1], 0), new Vector3d(xy[4 * k + 2], xy[4 * k + 3], 0) },
                false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1.5));
            Func<SlopeToe[], TerrainSlopeDesign> run = toes => {
                var d = Design(ground(), cut, Similarity.Identity, toes);
                d.Tolerance = 0.02;
                Assert.True(d.Compute(), d.Status + " " + d.Message);
                return d;
            };
            double each = run(new[] { toe(0) }).Volume + run(new[] { toe(1) }).Volume;
            TerrainSlopeDesign both = run(new[] { toe(0), toe(1) });
            Assert.True(both.UsedMinFeatureSize > 0.01);
            Assert.InRange(both.Volume, 0.9 * each, 1.02 * each);
        }

        // the same toes in the other direction: the end line that counts is the first one of its toe
        [Theory]
        [InlineData(0.0)]
        [InlineData(0.001)]
        [InlineData(0.3)]
        public void SlopeEndsAtItsOwnEndLine_ToesReversed(double dy)
        {
            Similarity s = Similarity.Identity;
            var d = Design(Ground(41, (i, j) => 91, s), true, s,
                Toe(SlopeToe.Sides.Left, 90, s, 20, 16, 20, 14, 16, 14),
                Toe(SlopeToe.Sides.Right, 90, s, 32, 16 + dy, 32, 19 + dy, 25, 19 + dy, 25, 21 + dy, 17, 21 + dy));
            AssertClean(d, "dy " + dy);
            Assert.InRange(d.Volume, 13.45, 13.47);
        }
    }
}
