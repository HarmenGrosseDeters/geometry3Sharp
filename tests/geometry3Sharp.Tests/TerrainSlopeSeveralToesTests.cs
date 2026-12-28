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

        // the volume between the design's composite and that of its toes one by one, each deviation above 0.1 m. (No slope passes a closed
        // toe: beyond it that of another toe alone does not count)
        internal static double AgainstEachAlone(TerrainSlopeDesign d)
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
                double step = box.Width / n;
                foreach (SlopeToe other in d.Toes.Where(t => t.Closed && t != toe)) {
                    var pad = new Polygon2d(other.Points.Select(p => p.xy));
                    bool within = pad.Contains(toe.Points[0].xy);
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j)
                            if (pad.Contains(box.Min.xy + new Vector2d((i + 0.37) * step, (j + 0.41) * step)) != within) z[i, j] = double.NaN;
                }
                for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) if (double.IsNaN(z[i, j]) == false) expected[i, j] = cut ? Math.Min(expected[i, j], z[i, j]) : Math.Max(expected[i, j], z[i, j]);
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

        // #4045: the end lines of an open toe cut off the slopes of the other toes (184.10 of 226.82 at x = 9.9). The two slopes do not touch
        [Theory]
        [InlineData(5)]
        [InlineData(8)]
        [InlineData(9)]
        [InlineData(9.9)]
        public void EndLines_LimitTheirOwnToeOnly(double x)
        {
            var d = EndLines(x, Similarity.Identity);
            AssertClean(d, "x " + x);
            double sum = d.Toes.Sum(t => { var one = Design(d.Terrain, true, Similarity.Identity, t); Assert.True(one.Compute()); return one.Volume; });
            Assert.InRange(d.Volume, sum - 1e-6 * sum, sum + 1e-6 * sum);
            Assert.Empty(d.SlopesAcrossToes);
            Assert.Equal("", d.Message);
            // (toe 1's end line leaves no edge in the slope of toe 0, y from 6 to 20)
            if (x == 9.9) Assert.DoesNotContain(d.Composite.EdgeIndices(), e => {
                Index2i v = d.Composite.GetEdgeV(e);
                Vector3d a = d.Composite.GetVertex(v.a), b = d.Composite.GetVertex(v.b);
                return Math.Abs(a.x - x) < 1e-6 && Math.Abs(b.x - x) < 1e-6 && a.y < 20;
            });
        }

        // random designs: too small by up to 38 % before (the first five), or refused; across: a slope runs across an open toe
        [Theory]
        [InlineData(3610, false, true)]
        [InlineData(3460, false, true)]
        [InlineData(6954, false, false)]
        [InlineData(5497, true, true)]
        [InlineData(4476, true, true)]
        [InlineData(605, false, false)]
        [InlineData(830, false, false)]
        [InlineData(602, true, false)]
        [InlineData(631, false, true)]
        [InlineData(640, false, true)]
        [InlineData(608, true, true)]
        [InlineData(1953, true, true)]
        public void EndLinesOfOtherToes_DoNotLimitASlope(int seed, bool rough, bool across)
        {
            var d = Random(seed, rough);
            AssertClean(d, "seed " + seed);
            Assert.Equal(across, d.SlopesAcrossToes.Count > 0);
        }

        static TerrainSlopeDesign EndLines(double x, Similarity s) =>
            Design(Ground(41, (i, j) => 91 + (i * 7 + j * 3) % 5 * 0.2, s), true, s,
                Toe(SlopeToe.Sides.Outside, 88, s, 10, 10, 20, 10, 20, 16, 10, 16), Toe(SlopeToe.Sides.Right, 88, s, x, 28, 22, 28));

        // an end line inside the slope of another toe: the surface steps there, and the terrain is joined to both sides of the step. The
        // composite stays one surface: an edge with one triangle only at the toes, the end lines and the border
        [Theory]
        [InlineData("identity", true)]
        [InlineData("identity", false)]
        [InlineData("utm", true)]
        [InlineData("scale 2^10", true)]
        public void StepInsideTheSlope_HasNoGap(string frame, bool cut)
        {
            Similarity s = ZUp(frame);
            var d = Step(s, cut);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            TerrainSlopeCatchLineTests.AssertRegionNeverSteeper(d);
            if (s.Scale == 1 && s.Translation == Vector3d.Zero) AssertClean(d, "step");
            AssertOpenOnlyAtToesAndLimits(d, s);
        }

        // toe 1 lies below the slope of toe 0 and ends there: its slope goes deeper up to its end lines
        static TerrainSlopeDesign Step(Similarity s, bool cut)
        {
            double k = cut ? -1 : 1;
            return Design(Ground(41, (i, j) => 91 + (i * 7 + j * 3) % 5 * 0.2, s), cut, s,
                Toe(SlopeToe.Sides.Left, 91 + 6 * k, s, 5.3, 10.3, 35.3, 10.3), Toe(SlopeToe.Sides.Left, 91 + 3.5 * k, s, 15.3, 13.8, 25.3, 13.8));
        }

        static void AssertOpenOnlyAtToesAndLimits(TerrainSlopeDesign d, Similarity s)
        {
            // (segments: the toes, and each open toe's end lines)
            var lines = new List<Segment2d>();
            foreach (SlopeToe t in d.Toes) {
                int n = t.Points.Count;
                for (int i = 0; i < t.SegmentCount; ++i) lines.Add(new Segment2d(t.Points[i].xy, t.Points[(i + 1) % n].xy));
                if (t.Closed) continue;
                double sign = t.Side == SlopeToe.Sides.Left ? 1 : -1;
                foreach (var (p, q) in new[] { (t.Points[0].xy, t.Points[1].xy - t.Points[0].xy), (t.Points[n - 1].xy, t.Points[n - 1].xy - t.Points[n - 2].xy) })
                    lines.Add(new Segment2d(p, p + s.ApplyLength(60) * sign * new Vector2d(-q.y, q.x).Normalized));
            }
            var box = d.Terrain.GetBounds();
            double near = Math.Max(1e-6 * s.Scale, 2 * d.UsedMinFeatureSize);
            int steps = 0;
            foreach (int e in d.Composite.BoundaryEdgeIndices()) {
                Index2i ev = d.Composite.GetEdgeV(e);
                Vector2d a = d.Composite.GetVertex(ev.a).xy, b = d.Composite.GetVertex(ev.b).xy;
                if (d.Terrain.IsBoundaryVertex(0) && s.IsRotated == false && (a.x == b.x && (a.x == box.Min.x || a.x == box.Max.x) || a.y == b.y && (a.y == box.Min.y || a.y == box.Max.y))) continue;
                Assert.True(lines.Any(l => l.DistanceSquared(a) <= near * near && l.DistanceSquared(b) <= near * near), $"open edge {a} {b}");
                ++steps;
            }
            Assert.True(steps > 0);
        }

        // the deeper slope of toe 1 crosses that of toe 0 over its whole width and ends in a step: the part of toe 0's slope beyond the step
        // belongs to the slope, though it meets the rest only there
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void SlopeBeyondAStep_BelongsToIt(bool cut)
        {
            double k = cut ? -1 : 1;
            Similarity s = Similarity.Identity;
            var d = Design(Ground(41, (i, j) => 91 + (i * 7 + j * 3) % 5 * 0.2, s), cut, s,
                Toe(SlopeToe.Sides.Left, 91 + 10 * k, s, 8.25, 10.25, 14.25, 10.25), Toe(SlopeToe.Sides.Right, 91 + 12 * k, s, 7.25, 16.25, 7.25, 18.25));
            AssertClean(d, "beyond");
            Assert.Contains(d.SlopeRegion.Vertices(), v => v.y > 19.5);
        }

        // toe 1 closes the whole way between the end lines of toe 0 and slopes towards it: the slope of toe 0 goes on across toe 1, which lies
        // below it, or on it (then the same slope is on both sides of toe 1 and joined there)
        [Theory]
        [InlineData(true, 1)]
        [InlineData(false, 1)]
        [InlineData(true, 0)]
        [InlineData(false, 0)]
        public void OpenToeAcrossTheWholeSlope_DoesNotStopIt(bool cut, double below)
        {
            double k = cut ? -1 : 1;
            Similarity s = Similarity.Identity;
            var d = Design(Ground(41, (i, j) => 91 + (i * 7 + j * 3) % 5 * 0.2, s), cut, s,
                Toe(SlopeToe.Sides.Left, 91 + 6 * k, s, 8.25, 10.25, 28.25, 10.25), Toe(SlopeToe.Sides.Right, 91 + (3 + below) * k, s, 3.25, 13.25, 33.25, 13.25));
            AssertClean(d, "across");
            Assert.Contains(new Index2i(0, 1), d.SlopesAcrossToes);
            if (below == 0) foreach (DMesh3 mesh in new[] { d.SlopeSurface, d.Composite }) foreach (int e in mesh.BoundaryEdgeIndices()) {
                Vector3d m = mesh.GetEdgePoint(e, 0.5);
                Assert.False(Math.Abs(m.y - 13.25) < 1e-6 && m.x > 8.5 && m.x < 28, "gap at " + m);
            }
        }

        // a closed toe stops the slope of another toe that comes from its design side: nothing runs across it, so nothing is named
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ClosedToe_StopsASlope_NotNamed(bool turnsLeft)
        {
            Similarity s = Similarity.Identity;
            var pit = turnsLeft ? new double[] { 12.3, 13.3, 28.3, 13.3, 28.3, 27.3, 12.3, 27.3 } : new double[] { 12.3, 13.3, 12.3, 27.3, 28.3, 27.3, 28.3, 13.3 };
            var d = Design(Ground(41, (i, j) => 91 + (i * 7 + j * 3) % 5 * 0.2, s), true, s,
                Toe(SlopeToe.Sides.Left, 85, s, 8.3, 10.3, 32.3, 10.3), Toe(SlopeToe.Sides.Inside, 87, s, pit));
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Empty(d.SlopesAcrossToes);
            Assert.Equal("", d.Message);
            // (the slope of toe 0 reaches the closed toe, 1 m above it)
            Assert.Contains(d.Composite.Vertices(), v => Math.Abs(v.y - 13.3) < 1e-6 && Math.Abs(v.z - 88) < 1e-4);
        }

        // the slope of toe 0 lies over the design side of toe 1, which does not say how far that goes: built, and both toes named
        [Fact]
        public void SlopeAcrossAnotherToe_IsNamed()
        {
            Similarity s = Similarity.Identity;
            var pair = new[] { new Index2i(0, 1) };
            var d = Step(s, true);
            for (int i = 0; i < 2; ++i) {
                Assert.True(d.Compute(), d.Message);
                Assert.Equal(pair, d.SlopesAcrossToes);
                Assert.Equal("the slope of toe 0 runs across toe 1 onto its design side", d.Message);
            }
            d.Toes.Reverse();
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(new[] { new Index2i(1, 0) }, d.SlopesAcrossToes);
            // (mixed cut and fill: from the cut's run)
            d = Step(s, true); d.Direction = TerrainSlopeDesign.Directions.Auto;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(pair, d.SlopesAcrossToes);
            Assert.Contains("toe 0 runs across toe 1", d.Message);
            // (and from the fill's)
            d = Step(s, false); d.Direction = TerrainSlopeDesign.Directions.Auto;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(pair, d.SlopesAcrossToes);
            // (without daylight, on a wall higher than the terrain is wide: after that message, and once)
            foreach (var direction in new[] { TerrainSlopeDesign.Directions.Cut, TerrainSlopeDesign.Directions.Auto }) {
                d = Step(s, true); d.Direction = direction;
                foreach (int v in d.Terrain.VertexIndices()) { Vector3d p = d.Terrain.GetVertex(v); if (p.x > 28) d.Terrain.SetVertex(v, new Vector3d(p.x, p.y, 160)); }
                d.Compute();
                Assert.Equal(TerrainSlopeDesign.Statuses.NoDaylight, d.Status);
                Assert.Equal(pair, d.SlopesAcrossToes);
                Assert.True(d.Message.IndexOf("; the slope of toe 0 runs", StringComparison.Ordinal) > 0, d.Message);
                Assert.Equal(d.Message.IndexOf("runs across", StringComparison.Ordinal), d.Message.LastIndexOf("runs across", StringComparison.Ordinal));
            }
            // (without a terrain: wherever the slope lies)
            d = Step(s, true); d.Terrain = null; d.BuildComposite = false; d.HeightLimit = 92;
            Assert.True(d.Compute(), d.Message);
            Assert.Equal(pair, d.SlopesAcrossToes);
            // (the ground at toe 1 is below the slope of toe 0: nothing is cut across toe 1)
            d = Step(s, true);
            foreach (int v in d.Terrain.VertexIndices()) { Vector3d p = d.Terrain.GetVertex(v); if (p.y >= 13) d.Terrain.SetVertex(v, new Vector3d(p.x, p.y, 88.2)); }
            Assert.True(d.Compute(), d.Message);
            Assert.True(d.Volume > 0);
            Assert.Empty(d.SlopesAcrossToes);
            Assert.Equal("", d.Message);
            // (a refused design has no such list)
            d = Step(s, true); d.Toes[1].Points[1] = new Vector3d(25.3, 5, 87.5);
            Assert.False(d.Compute());
            Assert.Empty(d.SlopesAcrossToes);
        }

        [Theory]
        [MemberData(nameof(Similarity.NamesExceptExtremeFrame), MemberType = typeof(Similarity))]
        public void Similarities_WithAStep(string name)
        {
            Similarity s = ZUp(name);
            var r = Step(Similarity.Identity, true); var d = Step(s, true);
            d.LocalFrame = s.Scale < 0.01 && s.Translation != Vector3d.Zero;    // (a design of millimetres at map coordinates)
            Assert.True(r.Compute(), r.Message);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(r.SlopesAcrossToes, d.SlopesAcrossToes);
            Assert.InRange(d.Volume / (s.Scale * s.Scale * s.Scale), r.Volume * (1 - 1e-3), r.Volume * (1 + 1e-3));
            if (s.IsExact == false) return;
            Assert.Equal("", Invariance.Difference(r.SlopeSurface, Invariance.MappedBack(d.SlopeSurface, s)));
            Assert.Equal("", Invariance.Difference(r.Composite, Invariance.MappedBack(d.Composite, s)));
            Assert.Equal(r.Volume * s.Scale * s.Scale * s.Scale, d.Volume);
        }

        static TerrainSlopeDesign Built(DMesh3 terrain, double angle, params SlopeToe[] toes)
        {
            Func<Vector3d, Vector3d> turn = p => angle == 0 ? p : new Vector3d(p.x * Math.Cos(angle) - p.y * Math.Sin(angle), p.x * Math.Sin(angle) + p.y * Math.Cos(angle), p.z);
            var m = new DMesh3(terrain);
            foreach (int v in m.VertexIndices().ToArray()) m.SetVertex(v, turn(m.GetVertex(v)));
            var d = new TerrainSlopeDesign { Terrain = m, Tolerance = 0.02, BuildComposite = true, Direction = TerrainSlopeDesign.Directions.Cut };
            foreach (SlopeToe t in toes)
                d.Toes.Add(SlopeToe.Constant(t.Points.Select(turn).ToList(), t.Closed, t.Side, t.CutStart[0]));
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, d.Status);
            return d;
        }

        // a grid of the given lines, height 'z', and one vertex at 'raised'
        static DMesh3 Lines(double[] xs, double[] ys, double z, Vector3d? raised = null)
        {
            var m = new DMesh3();
            foreach (double y in ys)
                foreach (double x in xs) m.AppendVertex(new Vector3d(x, y, raised.HasValue && raised.Value.x == x && raised.Value.y == y ? raised.Value.z : z));
            for (int j = 0; j + 1 < ys.Length; ++j)
                for (int i = 0; i + 1 < xs.Length; ++i) {
                    int a = j * xs.Length + i, d = a + xs.Length;
                    m.AppendTriangle(a, a + 1, d + 1); m.AppendTriangle(a, d + 1, d);
                }
            return m;
        }

        // toe 0 along y = -1 (slope 1:1 from height 0), toe 1 on its slope along y = 0 for x < 0 (height 0.9, 2:1): a step along x = 0,
        // cut on both sides, on the left farther than on the right
        static SlopeToe[] FlatterSlopeInsideASlope()
        {
            return new[] {
                SlopeToe.Constant(new List<Vector3d>() { new Vector3d(-4, -1, 0), new Vector3d(4, -1, 0) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1)),
                SlopeToe.Constant(new List<Vector3d>() { new Vector3d(-4, 0, 0.9), new Vector3d(0, 0, 0.9) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(2)) };
        }

        [Theory]
        [InlineData(0)]
        [InlineData(0.5)]
        public void AStep_CutFartherOnOneSide_HasTheRightVolume(double angle)
        {
            // (the hill in the corner keeps the slopes in one piece past both catch lines)
            DMesh3 flat = Lines(new[] { -12.0, 5, 12 }, new[] { -12.0, 5, 14 }, 3, new Vector3d(5, 14, 9));
            // right: 4 * 3 * 3 / 2, left: 4 * (2.5 + 2.1 * 4.2 / 2)
            Assert.Equal(45.64, Built(flat, angle, FlatterSlopeInsideASlope()).Volume, 2);
        }

        // a hill that only the flatter slope left of the step reaches stays on the right: the ground at the step is below the slope there
        [Fact]
        public void AStep_WithTheGroundBelowOneSide_DoesNotCarryTheCutAcross()
        {
            var top = new Vector3d(1.5, 3.4, 4.6);
            DMesh3 hill = Lines(new[] { -12.0, -6, -3, -1, 1.5, 3, 7, 12 }, new[] { -12.0, -5, -2, 2.2, 3.4, 4.6, 8, 14 }, 3, top);
            TerrainSlopeDesign d = Built(hill, 0, FlatterSlopeInsideASlope());
            Assert.Contains(top, d.Composite.Vertices());
        }

        // two slopes that face each other and end on one line: each is cut to its own catch line, also where the two overlap along the line
        [Theory]
        [InlineData(1.25, 0)]
        [InlineData(3, 0)]
        [InlineData(1.25, 0.5)]
        public void SlopesFacingEachOtherAcrossAnEndLine_HaveTheirOwnVolumes(double apart, double angle)
        {
            DMesh3 flat = Lines(new[] { -8.0, 20 }, new[] { -8.0, 10 }, 1);
            var a = SlopeToe.Constant(new List<Vector3d>() { new Vector3d(-4, 0, 0), new Vector3d(0, 0, 0) }, false, SlopeToe.Sides.Left, SlopeSpec.Ratio(1));
            var b = SlopeToe.Constant(new List<Vector3d>() { new Vector3d(0, apart, 0), new Vector3d(4, apart, 0) }, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1));
            Assert.Equal(4, Built(flat, angle, a, b).Volume, 3);
        }
    }
}
