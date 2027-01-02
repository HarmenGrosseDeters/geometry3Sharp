using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Verifies that <see cref="MeshRobustRepair.with_hollow_walls"/> returns counts identical (every field and point list) to a fresh
    /// <see cref="MeshRobustRepair.hollow_counts"/> on the returned mesh (or the input result when null), covering scenes A, B, and C
    /// from the review of PR #4846 (mutants 8, 10, 12, and 13).
    /// </summary>
    public class MeshRobustRepairHollowWallsCountTests
    {
        static readonly int[][] Sides = {
            new[] { 1, 0, 0 }, new[] { -1, 0, 0 },
            new[] { 0, 1, 0 }, new[] { 0, -1, 0 },
            new[] { 0, 0, 1 }, new[] { 0, 0, -1 }
        };

        static Vector3i At(int x, int y, int z) => new Vector3i(x, y, z);

        static DMesh3 BuildBlock(int n, string stored, params Vector3i[][] groups) => BuildBlock(n, stored == "mixed" ? 3 : (int?)null, groups);

        static DMesh3 BuildBlock(int n, int? shuffleSeed, params Vector3i[][] groups)
        {
            var empty = new Dictionary<Vector3i, int>();
            for (int g = 0; g < groups.Length; ++g)
                foreach (Vector3i c in groups[g])
                    empty[c] = g;
            bool Inside(Vector3i c) => c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < n && c.y < n && c.z < n;
            int What(Vector3i c) => Inside(c) == false ? -2 : empty.TryGetValue(c, out int g) ? g : -1;

            var tris = new List<Vector3d[]>();
            for (int x = 0; x < n; ++x)
                for (int y = 0; y < n; ++y)
                    for (int z = 0; z < n; ++z)
                        for (int side = 0; side < 6; ++side) {
                            Vector3i c = At(x, y, z), other = At(x + Sides[side][0], y + Sides[side][1], z + Sides[side][2]);
                            int here = What(c), there = What(other);
                            if (here == there || (here >= 0 && there < 0))
                                continue;
                            int a = side / 2, b = (a + 1) % 3, e = (a + 2) % 3;
                            var v = new Vector3d[4];
                            for (int k = 0; k < 4; ++k) {
                                var p = new Vector3d(x, y, z);
                                if (side % 2 == 0) p[a] += 1;
                                if (k == 1 || k == 2) p[b] += 1;
                                if (k >= 2) p[e] += 1;
                                v[k] = p;
                            }
                            if (side % 2 == 1) Array.Reverse(v);
                            tris.Add(new[] { v[0], v[1], v[2] });
                            tris.Add(new[] { v[0], v[2], v[3] });
                        }
            if (shuffleSeed.HasValue) {
                var r = new Random(shuffleSeed.Value);
                tris = tris.OrderBy(_ => r.Next()).ToList();
            }
            var m = new DMesh3();
            foreach (Vector3d[] t in tris)
                m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
            return m;
        }

        static DMesh3 OutwardBox(Vector3d min, Vector3d max)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d half = 0.5 * (max - min);
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(center, half), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        static void AssertShellPointsEqual(List<MeshRobustRepairHollows.ShellPoints> expected, List<MeshRobustRepairHollows.ShellPoints> actual)
        {
            if (expected == null) {
                Assert.Null(actual);
                return;
            }
            Assert.NotNull(actual);
            Assert.Equal(expected.Count, actual.Count);
            for (int i = 0; i < expected.Count; ++i) {
                Assert.Equal(expected[i].Box.Min, actual[i].Box.Min);
                Assert.Equal(expected[i].Box.Max, actual[i].Box.Max);
                Assert.Equal(expected[i].Area, actual[i].Area);
                Assert.Equal(expected[i].Inside, actual[i].Inside);
            }
        }

        static void AssertCountsEqual(MeshRobustRepairHollows.Counts expected, MeshRobustRepairHollows.Counts actual)
        {
            Assert.Equal(expected.Filled, actual.Filled);
            Assert.Equal(expected.Thin, actual.Thin);
            Assert.Equal(expected.Unclear, actual.Unclear);
            Assert.Equal(expected.Cancelled, actual.Cancelled);
            Assert.Equal(expected.UnderHole, actual.UnderHole);
            if (expected.ThinBoxes == null) {
                Assert.Null(actual.ThinBoxes);
            } else {
                Assert.NotNull(actual.ThinBoxes);
                Assert.Equal(expected.ThinBoxes.Count, actual.ThinBoxes.Count);
                for (int i = 0; i < expected.ThinBoxes.Count; ++i) {
                    Assert.Equal(expected.ThinBoxes[i].Min, actual.ThinBoxes[i].Min);
                    Assert.Equal(expected.ThinBoxes[i].Max, actual.ThinBoxes[i].Max);
                }
            }
            AssertShellPointsEqual(expected.UnclearPoints, actual.UnclearPoints);
            AssertShellPointsEqual(expected.OtherFilledPoints, actual.OtherFilledPoints);
        }

        static void CheckWithHollowWalls(DMesh3 input, DMesh3 result)
        {
            var r = new MeshRobustRepair(new DMesh3(input));
            r.givenWelded = r.welded_reading(input, r.CancelF, false, out bool touching);
            r.givenHollows = touching ? r.hollow_reading(input, r.givenWelded) : null;
            Assert.NotNull(r.givenHollows);
            DMesh3 walled = r.with_hollow_walls(r.givenHollows, input, result, false, out MeshRobustRepairHollows.Counts? counted, out bool cancelled);
            Assert.False(cancelled);
            if (counted.HasValue) {
                MeshRobustRepairHollows.Counts fresh = r.hollow_counts(r.givenHollows, input, walled ?? result);
                AssertCountsEqual(fresh, counted.Value);
            }
        }

        [Theory]
        [InlineData("loose")]
        [InlineData("mixed")]
        public void WithHollowWalls_SceneA_CountsAndPointsMatchFreshCount(string stored)
        {
            // Scene A (PR #4846 review): no wall put back; secondCounts wins over firstCounts and carries its probe points (kills mutants 8 and 13).
            DMesh3 input = BuildBlock(5, stored,
                new[] { At(3, 2, 3), At(4, 2, 3) },
                new[] { At(2, 1, 3), At(3, 1, 3) });
            DMesh3 result = OutwardBox(new Vector3d(-0.1, -0.1, -0.1), new Vector3d(2.85622074, 5.1, 5.1));
            CheckWithHollowWalls(input, result);
        }

        [Theory]
        [InlineData("loose")]
        [InlineData("mixed")]
        public void WithHollowWalls_SceneB_OtherOrderCountsMatchFreshCount(string stored)
        {
            // Scene B (PR #4846 review): exchanged order (givenWelded before givenHollows) leaves fewer filled hollows and wins (kills mutant 10).
            DMesh3 input = BuildBlock(7, stored,
                new[] { At(3, 2, 5) },
                new[] { At(2, 1, 5), At(2, 1, 6) },
                new[] { At(1, 1, 5), At(2, 2, 5) },
                new[] { At(3, 5, 1), At(3, 6, 1) });
            DMesh3 result = OutwardBox(Vector3d.Zero, new Vector3d(7, 7, 7));
            CheckWithHollowWalls(input, result);
        }

        [Theory]
        [InlineData(null)]
        [InlineData(3)]
        [InlineData(12)]
        public void WithHollowWalls_SceneC_FirstCountPointsMatchFreshCount(int? shuffleSeed)
        {
            // Scene C (PR #4846 review): with shuffleSeed 12 no wall is put back, firstCounts wins and must carry its probe points (kills mutant 12).
            DMesh3 input = BuildBlock(6, shuffleSeed,
                new[] { At(3, 2, 3), At(3, 2, 4) },
                new[] { At(2, 1, 3), At(2, 2, 3), At(2, 2, 4) },
                new[] { At(3, 2, 5) });
            DMesh3 result = BuildBlock(6, "loose", new[] { At(3, 2, 4) });
            new MergeCoincidentEdges(result).Apply();
            CheckWithHollowWalls(input, result);
        }
    }
}
