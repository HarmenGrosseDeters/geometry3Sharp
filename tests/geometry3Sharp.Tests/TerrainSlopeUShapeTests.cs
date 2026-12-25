using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainSlopeUShapeTests
    {
        // issue 3889: an open U with the slope inside and level ends. The limits at its two ends are one line, the segment
        // between the ends, and the design was refused ("the sides of the toes do not agree")
        static TerrainSlopeDesign Design(Similarity s, double[] p, SlopeToe.Sides side = SlopeToe.Sides.Left, double[] second = null, bool closedSecond = false)
        {
            const int n = 25;
            var terrain = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) terrain.AppendVertex(s.Apply(new Vector3d(i, j, 91)));
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int a = j * n + i; terrain.AppendTriangle(a, a + 1, a + n + 1); terrain.AppendTriangle(a, a + n + 1, a + n); }
            var d = new TerrainSlopeDesign() { Terrain = terrain, Tolerance = s.ApplyLength(0.05), BuildComposite = true };
            foreach (var t in new[] { p, second }.Where(x => x != null))
                d.Toes.Add(SlopeToe.Constant(Enumerable.Range(0, t.Length / 2).Select(i => s.Apply(new Vector3d(t[2 * i], t[2 * i + 1], 90))).ToList(),
                    closedSecond && t == second, (closedSecond && t == second) ? SlopeToe.Sides.Inside : side, SlopeSpec.Ratio(1)));
            d.Compute();
            return d;
        }

        static readonly double[] Level = { 8, 16, 8, 10, 16, 10, 16, 16 };

        // the integral of max(0, 1 - distance to the toe) over the inside: three strips of half a metre, less the overlap
        // of two strips in each of the two corners
        const double LevelCut = 28.0 / 3;

        static void AssertLevel(Similarity s, TerrainSlopeDesign d)
        {
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, s.Name + " " + d.Status + " " + d.Message);
            double scale = s.Scale;
            // (millimetres at UTM coordinates: the toe lowering follows the coordinates' rounding there)
            Assert.InRange(d.CutVolume / (scale * scale * scale), LevelCut - 0.01, LevelCut + 0.01);
            Assert.Equal(0, d.FillVolume / (scale * scale * scale), 6);
            Assert.True(d.Composite.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void LevelEnds_SlopeInside_IsBuilt()
        {
            AssertLevel(Similarity.Identity, Design(Similarity.Identity, Level));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LevelEnds_SlopeInside_MovedScaledAndTurned(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (s.IsRotated) s = new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation);
            AssertLevel(s, Design(s, Level));
        }

        [Theory]
        [InlineData(2.0)]
        [InlineData(1.0 / 1024)]
        public void LevelEnds_PowersOfTwo_GiveTheSameMesh(double c)
        {
            var at1 = Design(Similarity.Identity, Level);
            var at = Design(new Similarity("2^k", c, Matrix3d.Identity, Vector3d.Zero), Level);
            Func<TerrainSlopeDesign, double, string> text = (d, k) => string.Join(";", d.Composite.VertexIndices().Select(v => d.Composite.GetVertex(v) / k)
                .Select(q => FormattableString.Invariant($"{q.x:R},{q.y:R},{q.z:R}")).OrderBy(x => x, StringComparer.Ordinal));
            Assert.Equal(text(at1, 1), text(at, c));
        }

        // the limit from the higher end passes over the lower one and nothing stops it: the slope has no boundary there
        [Fact]
        public void EndsNotLevel_IsRefused_AndSaysWhatToDo()
        {
            var d = Design(Similarity.Identity, new double[] { 8, 16, 8, 10, 16, 10, 16, 15 });
            Assert.Equal(TerrainSlopeDesign.Statuses.InvalidInput, d.Status);
            Assert.Contains("end both arms level", d.Message);
        }

        // the limit of one end only is the segment between the ends
        [Theory]
        [InlineData(new double[] { 8, 16, 8, 10, 16, 10, 18, 16 })]
        [InlineData(new double[] { 6, 16, 8, 10, 16, 10, 16, 16 })]
        [InlineData(new double[] { 8, 13, 8, 9, 20, 9, 20, 17, 16, 17, 16, 13 })]      // (a hook: the last arm comes from the other side)
        public void EndsThatDoNotFaceEachOther_AreRefused(double[] toe)
        {
            Assert.Equal(TerrainSlopeDesign.Statuses.InvalidInput, Design(Similarity.Identity, toe).Status);
        }

        [Fact]
        public void LevelEnds_SlopeOutside_KeepsBothLimits()
        {
            var d = Design(Similarity.Identity, Level, SlopeToe.Sides.Right);
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Message);
            Assert.InRange(d.CutVolume, 10 + Math.PI / 6 - 0.05, 10 + Math.PI / 6 + 0.05);      // (three strips and two quarter cones)
        }

        [Fact]
        public void ToeCrossesItsOwnOpening_IsRefused()
        {
            var d = Design(Similarity.Identity, new double[] { 8, 16, 8, 12, 12, 20, 16, 12, 16, 16 });
            Assert.Equal(TerrainSlopeDesign.Statuses.InvalidInput, d.Status);
        }

        // another toe does not change where the U's own slope ends (#4045): each slope is that of its toe alone
        static void AssertBuilt(TerrainSlopeDesign d)
        {
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Status + " " + d.Message);
            Assert.InRange(TerrainSlopeSeveralToesTests.AgainstEachAlone(d), 0, 0.05 + 0.01 * d.Volume);
        }

        // a closed toe that reaches into the opening
        [Fact]
        public void ClosedToeAcrossTheOpening_IsBuilt()
        {
            AssertBuilt(Design(Similarity.Identity, Level, SlopeToe.Sides.Left, new double[] { 11, 19, 14, 19, 14, 17, 11, 15 }, closedSecond: true));
        }

        // coordinates in millimetres, as they come from a file: the ends are level only to within their rounding
        [Fact]
        public void LevelEnds_TurnedAndRoundedToMillimetres_AreBuilt()
        {
            for (int degrees = 1; degrees < 90; degrees += 4) {
                double a = degrees * MathUtil.Deg2Rad;
                double[] toe = Enumerable.Range(0, 4).SelectMany(i => {
                    double x = Level[2 * i] - 12, y = Level[2 * i + 1] - 13;
                    return new[] { Math.Round(12 + x * Math.Cos(a) - y * Math.Sin(a), 3), Math.Round(13 + x * Math.Sin(a) + y * Math.Cos(a), 3) };
                }).ToArray();
                var d = Design(Similarity.Identity, toe);
                Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, degrees + " " + d.Status + " " + d.Message);
                Assert.InRange(d.CutVolume, LevelCut - 0.02, LevelCut + 0.02);
            }
        }

        // one arm square to the opening, the other a millimetre off, either way
        [Theory]
        [InlineData(8, 16.001)] [InlineData(8, 15.999)] [InlineData(8.001, 16)] [InlineData(7.999, 16)]
        public void OneArmAMillimetreOff_IsBuilt(double left, double right)
        {
            var d = Design(Similarity.Identity, new double[] { left, 16, 8, 10, 16, 10, right, 16 });
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Status + " " + d.Message);
            Assert.InRange(d.CutVolume, LevelCut - 0.02, LevelCut + 0.02);
        }

        // arms that open a little: each limit passes the other end, so they bound the slope themselves and are not
        // replaced by the segment between the ends, however small the miss
        [Fact]
        public void ArmsThatOpenALittle_KeepTheirOwnLimits()
        {
            var d = Design(Similarity.Identity, new double[] { 8, 16, 8.002, 10, 15.998, 10, 16, 16 });
            Assert.True(d.Status == TerrainSlopeDesign.Statuses.Success, d.Message);
            Assert.True(d.SlopeSurface.VertexIndices().Max(v => d.SlopeSurface.GetVertex(v).y) > 16.0002);
        }

        // another toe lying on the opening, or ending on it
        [Theory]
        [InlineData(new double[] { 10, 16, 14, 16 })]
        [InlineData(new double[] { 12, 19, 12, 16 })]
        public void ToeOnTheOpening_IsBuilt(double[] other) { AssertBuilt(Design(Similarity.Identity, Level, SlopeToe.Sides.Left, other)); }

        // another toe across the opening
        [Fact]
        public void ToeAcrossTheOpening_IsBuilt() { AssertBuilt(Design(Similarity.Identity, Level, SlopeToe.Sides.Left, new double[] { 12, 19, 12, 13 })); }
    }
}
