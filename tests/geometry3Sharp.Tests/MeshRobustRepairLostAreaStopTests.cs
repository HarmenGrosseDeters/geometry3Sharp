using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using LostArea = gs.MeshRobustRepairLostArea;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The search for the surface near a sample stops at the first triangle that is surely within the tolerance (MeshBatchQueries, StopDistance). The reports are those of the search for
    /// the nearest triangle, bit for bit
    /// </summary>
    public class MeshRobustRepairLostAreaStopTests
    {
        static string Text(LostArea.Report r)
        {
            return string.Join(" ", new[] { r.InputArea, r.LostArea, r.LostOutsideArea, r.LostOpenArea, r.MovedArea, r.LayerArea, r.MaxDistance }.Select(d => BitConverter.DoubleToInt64Bits(d).ToString("x")))
                + $" {r.Samples} {r.Distances}: " + string.Join(",", r.LostTriangles);
        }

        static LostArea.Report Measured(bool nearest, DMesh3 input, DMesh3 result, double tolerance, bool classify, double moved, bool outside, bool parallel = true)
        {
            LostArea.SearchNearestOnThisThread = nearest;
            try {
                return LostArea.Measure(input, result, tolerance, parallel, null, classify, moved, outside, farthest: false);
            } finally {
                LostArea.SearchNearestOnThisThread = false;
            }
        }

        // boxes at places of a coarse lattice, so that many samples lie at the same distance, some of them exactly the tolerance; with rough, their corners are moved
        static DMesh3 Boxes(Random r, int n, double rough)
        {
            var parts = new List<DMesh3>();
            for (int i = 0; i < n; ++i)
                parts.Add(MeshRobustRepairResolvesTests.Box(new Vector3d(r.Next(-4, 5), r.Next(-4, 5), r.Next(-4, 5)) / 4, r.Next(1, 4) / 8.0, r.Next(1, 5)));
            DMesh3 m = MeshRobustRepairResolvesTests.Joined(parts.ToArray());
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) + rough * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
            return m;
        }

        [Fact]
        public void TheReport_IsThatOfTheNearestTriangle()
        {
            int lost = 0, none = 0;
            for (int seed = 0; seed < 120; ++seed) {
                var r = new Random(seed);
                double rough = r.Next(2) == 0 ? 0 : 0.02;
                DMesh3 input = Boxes(r, 3, rough), result = Boxes(r, 2, rough);
                MeshEditor.Append(result, input);
                foreach (int t in result.TriangleIndices().ToList())
                    if (r.Next(8) == 0) result.RemoveTriangle(t, false);
                double tolerance = new[] { 0, 1e-7, 1e-3, 0.03125, 0.125, 0.25 }[seed % 6], moved = r.Next(3) * 0.0625;
                Similarity s = Similarity.All().ElementAt(seed % Similarity.All().Count());
                input = Invariance.Transformed(input, s); result = Invariance.Transformed(result, s);
                foreach (bool classify in new[] { false, true })
                    foreach (bool outside in classify ? new[] { true } : new[] { false, true }) {
                        string expected = Text(Measured(true, input, result, tolerance * s.Scale, classify, moved * s.Scale, outside));
                        LostArea.Report now = Measured(false, input, result, tolerance * s.Scale, classify, moved * s.Scale, outside);
                        Assert.Equal(expected, Text(now));
                        Assert.Equal(expected, Text(Measured(false, input, result, tolerance * s.Scale, classify, moved * s.Scale, outside, parallel: false)));
                        if (now.LostArea > 0) ++lost; else ++none;
                    }
            }
            Assert.True(lost > 60 && none > 20, lost + " " + none);
        }

        // a sample exactly at the tolerance is not lost, one a rounding farther is
        [Fact]
        public void AtTheTolerance_NothingIsLost()
        {
            DMesh3 input = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, 0.5, 2), larger = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, 0.75, 2);
            Assert.Equal(0, Measured(false, input, larger, 0.25, false, 0, false).LostArea);
            LostArea.Report r = Measured(false, input, larger, 0.25 - 1e-15, false, 0, false);
            Assert.Equal(r.InputArea, r.LostArea, 12);
        }

        [Fact]
        public void TheBatch_StopsAtATriangleThatIsNearEnough()
        {
            var r = new Random(3);
            DMesh3 m = Boxes(r, 4, 0.02);
            var tree = new DMeshAABBTree3(m, true);
            Vector3d[] points = Enumerable.Range(0, 3000).Select(_ => new Vector3d(r.NextDouble() * 3 - 1.5, r.NextDouble() * 3 - 1.5, r.NextDouble() * 3 - 1.5)).ToArray();
            NearestPointResult[] nearest = new NearestPointResult[points.Length], found = new NearestPointResult[points.Length], filtered = new NearestPointResult[points.Length];
            const double Stop = 0.2, Farthest = 0.5;
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, points, nearest, null, new BatchOptions() { MaxDistance = Farthest }));
            Assert.Equal(BatchStatus.Ok, MeshBatchQueries.NearestPointBatch(tree, points, found, null, new BatchOptions() { MaxDistance = Farthest, StopDistance = Stop }));
            int other = 0;
            for (int i = 0; i < points.Length; ++i) {
                if (nearest[i].Triangle == DMesh3.InvalidID || nearest[i].Distance > Stop) {
                    Assert.Equal((nearest[i].Triangle, nearest[i].Distance, nearest[i].Point), (found[i].Triangle, found[i].Distance, found[i].Point));
                    continue;
                }
                Assert.InRange(found[i].Distance, nearest[i].Distance, Stop);
                Assert.Equal(found[i].Distance, points[i].Distance(found[i].Point), 12);
                other += found[i].Triangle != nearest[i].Triangle ? 1 : 0;
            }
            Assert.True(other > 100, other.ToString());
            // (a filter is asked, so the nearest triangle that it lets through is searched)
            tree.TriangleFilterF = t => t % 2 == 0;
            MeshBatchQueries.NearestPointBatch(tree, points, nearest, null, new BatchOptions());
            MeshBatchQueries.NearestPointBatch(tree, points, filtered, null, new BatchOptions() { StopDistance = Stop });
            Assert.Equal(nearest.Select(q => q.Triangle), filtered.Select(q => q.Triangle));
        }
    }
}
