using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The samples of the check for lost pieces: no gaps, and not many more than the area and the longest edges ask for (halving made 3^k samples of a needle of 2^k spacings: 8 million, and 43 s, for a file of 6,236 triangles) </summary>
    public class MeshRobustRepairLostPiecesSamplesTests
    {
        static DMesh3 One(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
            return m;
        }

        // the corner across from the longest edge at foot, height above it; first: which corner comes first
        static DMesh3 Triangle(double foot, double height, int first)
        {
            var c = new[] { Vector3d.Zero, Vector3d.AxisX, new Vector3d(foot, height, 0) };
            return One(c[first % 3], c[(first + 1) % 3], c[(first + 2) % 3]);
        }

        // all samples of all triangles
        static double Samples(DMesh3 m, double diagonal, List<Vector3d> points, List<double> areas)
        {
            double spacing = MeshRobustRepairLostPieces.spacing_of(m, new bool[m.MaxTriangleID], diagonal);
            foreach (int t in m.TriangleIndices()) {
                MeshRobustRepairLostPieces.Rows r = MeshRobustRepairLostPieces.rows_of(m, t, MeshRobustRepairLostPieces.Pitch * spacing);
                for (int i = 0; i < r.Strips; ++i)
                    for (int k = r.First[i]; k < r.First[i + 1]; ++k) {
                        points.Add(r.Sample(i, k));
                        areas.Add(r.AreaIn(i));
                    }
            }
            return spacing;
        }

        public static IEnumerable<object[]> Shapes()
        {
            foreach (double foot in new[] { 0, 0.001, 0.3, 0.5, 1 })
                foreach (double height in new[] { 1e-5, 1e-3, 0.01, 0.1, 0.8 })
                    yield return new object[] { foot, height };
        }

        [Theory]
        [MemberData(nameof(Shapes))]
        public void NoGaps_AndNotTooMany(double foot, double height)
        {
            foreach (Similarity s in Similarity.All())
                for (int first = 0; first < 3; ++first) {
                    DMesh3 m = Invariance.Transformed(Triangle(foot, height, first), s);
                    double diagonal = m.CachedBounds.DiagonalLength;
                    var points = new List<Vector3d>();
                    var areas = new List<double>();
                    double spacing = Samples(m, diagonal, points, areas);
                    Assert.Equal(MeshRobustRepairLostPieces.Spacing * diagonal, spacing);
                    Assert.Equal(points.Count, areas.Count);
                    double area = m.GetTriArea(0), length = m.TriangleEdgesLongest();
                    Assert.InRange(points.Count, 1, 1 + 14 * (area / (spacing * spacing) + length / spacing));
                    Assert.InRange(areas.Sum(), 0.98 * area, 1.02 * area);
                    // (every place of the triangle has a sample closer than the spacing, so neighbours share a cell or lie in cells side by side)
                    var rnd = new Random(1);
                    for (int i = 0; i < 60; ++i) {
                        double u = rnd.NextDouble(), v = rnd.NextDouble();
                        if (u + v > 1) { u = 1 - u; v = 1 - v; }
                        Vector3d p = m.GetVertex(0) + u * (m.GetVertex(1) - m.GetVertex(0)) + v * (m.GetVertex(2) - m.GetVertex(0));
                        Assert.InRange(points.Min(q => q.Distance(p)) / spacing, 0, 0.45);
                    }
                }
        }

        [Fact]
        public void ScalesOfTwo_GiveTheSameSamples()
        {
            var list = new List<List<Vector3d>>();
            foreach (double scale in new[] { 1.0, 1048576.0, 1.0 / 1048576 }) {
                DMesh3 m = Triangle(0.3, 0.07, 1);
                MeshTransforms.Scale(m, scale);
                var points = new List<Vector3d>();
                Samples(m, m.CachedBounds.DiagonalLength, points, new List<double>());
                list.Add(points.Select(p => p / scale).ToList());
            }
            Assert.Equal(list[0], list[1]);
            Assert.Equal(list[0], list[2]);
        }

        [Fact]
        public void ManyNeedles_StayWithinTheLimit()
        {
            var m = new DMesh3();
            for (int i = 0; i < 6000; ++i) {
                double z = i / 6000.0;
                m.AppendTriangle(m.AppendVertex(new Vector3d(0, 0, z)), m.AppendVertex(new Vector3d(1, 0, z)), m.AppendVertex(new Vector3d(1, 1e-6, z)));
            }
            var points = new List<Vector3d>();
            Samples(m, m.CachedBounds.DiagonalLength, points, new List<double>());
            Assert.InRange(points.Count, 6000 * 100, 2 * MeshRobustRepairLostPieces.MaxSamples);
        }
    }

    static class LongestEdge
    {
        public static double TriangleEdgesLongest(this DMesh3 m)
        {
            return Math.Max(m.GetVertex(0).Distance(m.GetVertex(1)), Math.Max(m.GetVertex(1).Distance(m.GetVertex(2)), m.GetVertex(2).Distance(m.GetVertex(0))));
        }
    }
}
