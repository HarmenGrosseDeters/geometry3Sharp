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
        static TerrainSlopeDesign Design(Similarity s, double[] p, SlopeToe.Sides side = SlopeToe.Sides.Left, double[] second = null)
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
                    false, side, SlopeSpec.Ratio(1)));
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

        // another toe across the opening: the two ends are not one limit then
        [Fact]
        public void ToeAcrossTheOpening_IsRefused()
        {
            var d = Design(Similarity.Identity, Level, SlopeToe.Sides.Left, new double[] { 12, 19, 12, 13 });
            Assert.Equal(TerrainSlopeDesign.Statuses.InvalidInput, d.Status);
        }
    }
}
