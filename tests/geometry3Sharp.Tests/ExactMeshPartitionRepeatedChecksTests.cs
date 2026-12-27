using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The checks of a rounded partition run again after each repair step. What they remember, and the tree that finds the walls ahead of a point, must not
    /// change an answer (#3982).
    /// </summary>
    public class ExactMeshPartitionRepeatedChecksTests
    {
        sealed class Audited
        {
            public List<int> Degenerate;
            public List<Index2i> Crossing;
            public List<ExactMeshPartition.SharedThreeHit> Double;

            public static Audited Of(Vector3d[] pos, Index3i[] tris, ExactMeshPartition.CrossingMemory memory)
            {
                var a = new Audited();
                ExactMeshPartition.audit_global(pos, tris, new int[tris.Length], new List<Index2i> { new Index2i(0, 1) }, new int[pos.Length], new[] { 10.0 }, memory,
                    out a.Degenerate, out a.Crossing, out a.Double);
                return a;
            }
        }

        // a net of triangles over a square, with loose triangles through it
        static void Net(Random r, int n, int loose, out Vector3d[] pos, out Index3i[] tris)
        {
            var p = new List<Vector3d>();
            var t = new List<Index3i>();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) p.Add(new Vector3d(i, j, r.Next(-1, 2)));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j;
                    t.Add(new Index3i(a, a + n + 1, a + 1));
                    t.Add(new Index3i(a + 1, a + n + 1, a + n + 2));
                }
            for (int k = 0; k < loose; ++k) {
                var at = new Vector3d(r.Next(n), r.Next(n), 0);
                t.Add(new Index3i(p.Count, p.Count + 1, p.Count + 2));
                for (int c = 0; c < 3; ++c) p.Add(at + new Vector3d(r.Next(3), r.Next(3), r.Next(-1, 2)));
            }
            pos = p.ToArray();
            tris = t.ToArray();
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void AnAuditThatRemembersTheLastOne_FindsTheSame(int seed)
        {
            var r = new Random(seed);
            Net(r, 9, 12, out Vector3d[] pos, out Index3i[] tris);
            var memory = new ExactMeshPartition.CrossingMemory();
            int before = -1, changes = 0;
            for (int step = 0; step < 150; ++step) {
                Audited fresh = Audited.Of(pos, tris, null), again = Audited.Of(pos, tris, memory);
                Assert.Equal(fresh.Degenerate, again.Degenerate);
                Assert.Equal(fresh.Crossing, again.Crossing);
                Assert.Equal(fresh.Double.Select(x => new Index2i(x.Tri1, x.Tri2)), again.Double.Select(x => new Index2i(x.Tri1, x.Tri2)));
                if (before >= 0 && fresh.Crossing.Count != before) ++changes;
                before = fresh.Crossing.Count;

                // the arrays are changed in place, as the repairs do
                int what = r.Next(6);
                int v = r.Next(pos.Length);
                if (what < 3) pos[v] += new Vector3d(r.Next(-1, 2), r.Next(-1, 2), r.Next(-1, 2));
                else if (what == 3) {        // a corner takes the place of another one in all triangles
                    int w = tris[r.Next(tris.Length)].a;
                    tris = tris.Select(t => new Index3i(t.a == v ? w : t.a, t.b == v ? w : t.b, t.c == v ? w : t.c)).Where(t => t.a != t.b && t.b != t.c && t.c != t.a).ToArray();
                } else if (what == 4) {      // a double triangle, turned or not
                    Index3i t = tris[r.Next(tris.Length)];
                    tris = tris.Concat(new[] { r.Next(2) == 0 ? new Index3i(t.b, t.a, t.c) : t }).ToArray();
                } else {                     // another order, and one triangle fewer
                    tris = tris.Skip(1).Reverse().ToArray();
                }
            }
            Assert.True(changes > 20, changes + " changes");
        }

        [Fact]
        public void ATriangleThatGetsAnotherCorner_IsNew_ThoughNoCornerMoves()
        {
            Vector3d[] pos = { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, -4, 0), new Vector3d(0, 4, 0), new Vector3d(1, 1, -1), new Vector3d(1, 1, 1), new Vector3d(9, 9, 0) };
            var through = new Index3i(4, 5, 6);
            var memory = new ExactMeshPartition.CrossingMemory();
            Assert.Empty(Audited.Of(pos, new[] { new Index3i(0, 1, 2), through }, memory).Crossing);
            Assert.Single(Audited.Of(pos, new[] { new Index3i(0, 1, 3), through }, memory).Crossing);
            Assert.Empty(Audited.Of(pos, new[] { new Index3i(0, 1, 2), through }, memory).Crossing);
        }

        [Fact]
        public void AnAuditThatRemembersTheLastOne_TestsOnlyWhatIsNearAChange()
        {
            Net(new Random(5), 40, 0, out Vector3d[] pos, out Index3i[] tris);
            var memory = new ExactMeshPartition.CrossingMemory();
            Assert.Empty(Audited.Of(pos, tris, memory).Crossing);
            Assert.Equal(tris.Length, memory.Tested);
            Audited.Of(pos, tris, memory);
            Assert.Equal(0, memory.Tested);
            pos[20 * 41 + 20].z += 0.25;
            Audited.Of(pos, tris, memory);
            Assert.InRange(memory.Tested, 6, 40);
            for (int i = 0; i < pos.Length; ++i) pos[i].z += 0.25;
            Audited.Of(pos, tris, memory);
            Assert.Equal(tris.Length, memory.Tested);
        }

        [Fact]
        public void TheWallsAheadOfAPoint_AreTheSameWithATree()
        {
            var r = new Random(7);
            Net(r, 9, 300, out Vector3d[] pos, out Index3i[] tris);
            foreach (Vector3d scale in new[] { new Vector3d(1, 1, 1), new Vector3d(-1, 1, 1) }) {
                Vector3d[] at = pos.Select(p => p * scale).ToArray();
                var walls = new ExactMeshPartition.ShellWalls(at, tris.ToList());
                Assert.Equal(tris.SelectMany(t => new[] { t.a, t.b, t.c }).Distinct().OrderBy(x => x), walls.Corners.OrderBy(x => x));
                for (int k = 0; k < 250; ++k) {      // (a tree is made after some questions)
                    var about = new AxisAlignedBox3d(new Vector3d(r.Next(-1, 11), r.Next(-1, 11), r.Next(-2, 3)) * scale);
                    if (k % 2 == 0) about.Contain(about.Min + new Vector3d(r.Next(2), r.Next(2), 0.5 * r.Next(3)));
                    List<int> expected = Enumerable.Range(0, tris.Length).Where(i => {
                        var box = new AxisAlignedBox3d(at[tris[i].a]);
                        box.Contain(at[tris[i].b]);
                        box.Contain(at[tris[i].c]);
                        return box.Max.x >= about.Min.x && box.Max.y >= about.Min.y && box.Min.y <= about.Max.y && box.Max.z >= about.Min.z && box.Min.z <= about.Max.z;
                    }).ToList();
                    Assert.Equal(expected, walls.AheadOf(about).OrderBy(i => i));
                }
                Assert.True(walls.HasTree);
            }
        }
    }
}
