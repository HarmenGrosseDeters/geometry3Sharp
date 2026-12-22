using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // the nodes of the narrow-band grid of MeshOffset, stored by rows and runs, against the plain forms: the nodes in the order a pass over
    // the cells meets them, and one flood fill per connected set of far nodes
    public class MeshOffsetSparseNodesTests
    {
        const int N = 40;

        static long Pack(int i, int j, int l) { return ((long)l << 42) | ((long)j << 21) | (long)i; }

        // random cells: blobs and single cells, some at the border of the grid
        static long[] Cells(int seed)
        {
            var rnd = new Random(seed);
            var set = new HashSet<long>();
            for (int b = 0; b < 40; ++b) {
                int i = rnd.Next(N - 1), j = rnd.Next(N - 1), l = rnd.Next(N - 1), size = 1 + rnd.Next(6);
                if (b < 3) i = j = l = 0;
                for (int c = 0; c < size * size * size; ++c) {
                    int x = i + c % size, y = j + c / size % size, z = l + c / size / size;
                    if (x < N - 1 && y < N - 1 && z < N - 1 && rnd.Next(4) != 0) set.Add(Pack(x, y, z));
                }
            }
            long[] cells = set.ToArray();
            Array.Sort(cells);
            return cells;
        }

        // the nodes in the order of first meeting, with 8 * cell + corner
        static List<(Vector3i Node, int Rank)> Met(long[] cells)
        {
            var seen = new HashSet<Vector3i>();
            var met = new List<(Vector3i, int)>();
            for (int q = 0; q < cells.Length; ++q) {
                int i = (int)(cells[q] & 0x1fffff), j = (int)((cells[q] >> 21) & 0x1fffff), l = (int)(cells[q] >> 42);
                for (int c = 0; c < 8; ++c) {
                    var node = new Vector3i(i + (c & 1), j + ((c >> 1) & 1), l + ((c >> 2) & 1));
                    if (seen.Add(node)) met.Add((node, 8 * q + c));
                }
            }
            return met;
        }

        static readonly Vector3i[] Steps = {
            new Vector3i(1, 0, 0), new Vector3i(-1, 0, 0), new Vector3i(0, 1, 0), new Vector3i(0, -1, 0), new Vector3i(0, 0, 1), new Vector3i(0, 0, -1) };

        [Theory]
        [InlineData(1, false)]
        [InlineData(2, true)]
        [InlineData(3, true)]
        public void Rows_HoldEveryCornerNodeOnce_WithTheRankOfItsFirstMeeting(int seed, bool parallel)
        {
            long[] cells = Cells(seed);
            var met = Met(cells);
            var offset = new MeshOffset(new DMesh3(), 0.1) { UseParallel = parallel };
            var rows = MeshOffset.NodeRows.Build(offset, cells, met.Count, out int[] rank);
            Assert.Equal(met.Count, rows.Count);
            var index = new HashSet<int>();
            foreach (var (node, first) in met) {
                int s = rows.Find(node.x, node.y, node.z);
                Assert.True(s >= 0 && index.Add(s));
                Assert.Equal(first, rank[s]);
            }
            var stored = new HashSet<Vector3i>(met.Select(m => m.Node));
            for (int l = 0; l < N; ++l)
                for (int j = 0; j < N; ++j)
                    for (int i = 0; i < N; ++i)
                        Assert.Equal(stored.Contains(new Vector3i(i, j, l)), rows.Find(i, j, l) >= 0);
            // one node more than allowed: refused
            Assert.Null(MeshOffset.NodeRows.Build(offset, cells, met.Count - 1, out _));
        }

        [Theory]
        [InlineData(1, false)]
        [InlineData(1, true)]
        [InlineData(2, true)]
        [InlineData(5, true)]
        public void Sides_AreThoseOfAFloodFillFromTheFirstNodeOfEachSet(int seed, bool parallel)
        {
            long[] cells = Cells(seed);
            var met = Met(cells);
            var offset = new MeshOffset(new DMesh3(), 0.1) { UseParallel = parallel };
            var rows = MeshOffset.NodeRows.Build(offset, cells, met.Count, out int[] rank);
            // far and near nodes mixed; the inside test depends on the node, as on an open input, so the node that is tested matters
            var rnd = new Random(seed + 100);
            var far = new Dictionary<Vector3i, bool>();
            for (int l = -1; l <= N; ++l)
                for (int j = -1; j <= N; ++j)
                    for (int i = -1; i <= N; ++i)
                        far[new Vector3i(i, j, l)] = rnd.Next(5) < 2;
            Func<int, int, int, bool> inside = (i, j, l) => ((i * 7 + j * 11 + l * 13) & 3) == 0;
            Func<int, int, int, double> uAt = (i, j, l) => far[new Vector3i(i, j, l)] ? 2.0 : 0.5;

            var side = new Dictionary<Vector3i, sbyte>();
            var nodes = new HashSet<Vector3i>(met.Select(m => m.Node));
            var stack = new Stack<Vector3i>();
            foreach (var (seedNode, _) in met) {
                if (side.ContainsKey(seedNode) || !far[seedNode]) continue;
                side[seedNode] = inside(seedNode.x, seedNode.y, seedNode.z) ? (sbyte)-1 : (sbyte)1;
                stack.Push(seedNode);
                while (stack.Count > 0) {
                    Vector3i at = stack.Pop();
                    foreach (var step in Steps) {
                        Vector3i next = at + step;
                        if (!nodes.Contains(next) || side.ContainsKey(next)) continue;
                        side[next] = side[at];
                        if (far[next]) stack.Push(next);
                    }
                }
            }

            double[] u = new double[rows.Count];
            foreach (var (node, _) in met) u[rows.Find(node.x, node.y, node.z)] = uAt(node.x, node.y, node.z);
            sbyte[] sides = offset.node_sides(rows, rank, u, 1.0, N, N, N, uAt, inside, out var nearSide);
            int lone = 0;
            foreach (var (node, _) in met) {
                if (!side.TryGetValue(node, out sbyte expected)) {
                    ++lone;
                    expected = 0;
                    foreach (var step in Steps) {
                        Vector3i next = node + step;
                        if (Math.Min(next.x, Math.Min(next.y, next.z)) < 0 || Math.Max(next.x, Math.Max(next.y, next.z)) >= N) continue;
                        if (far[next]) { expected = inside(next.x, next.y, next.z) ? (sbyte)-1 : (sbyte)1; break; }
                    }
                }
                Assert.Equal(expected, sides[rows.Find(node.x, node.y, node.z)]);
            }
            Assert.True(lone > 0 && side.ContainsValue((sbyte)-1) && side.ContainsValue((sbyte)1));
        }
    }
}
