using System.Collections.Generic;
using System.Linq;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    // Rule (2c) of ExactDigWorld.SeamsAgreeWorld (#3003): a pair with an open wall may be cut further, but the cut opens no new piece of wall. The walls are drawn as cells of a
    // grid in the plane x = 0.5: three columns, three rows (bottom row first); '#' is wall, '.' is none. The outer columns are equally wide, the upper two rows equally high
    public class SeamWallCutFurtherTests
    {
        static readonly double[] U = { 0.5, 4.5, 12.5, 16.5 }, Z = { -10, -8, -4, 0 };

        static DMesh3 Wall(string cells, bool reverse = false, double shift = 0)
        {
            var m = new DMesh3();
            var id = new Dictionary<(int, int), int>();
            int V(int i, int j) { if (!id.TryGetValue((i, j), out int v)) id[(i, j)] = v = m.AppendVertex(new Vector3d(0.5, U[i], Z[j] + (i == 1 && j == 2 ? shift : 0))); return v; }
            string[] rows = cells.Split('/');
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    if (rows[j][i] != '#') continue;
                    int a = V(i, j), b = V(i + 1, j), c = V(i + 1, j + 1), d = V(i, j + 1);
                    if (reverse) { m.AppendTriangle(a, c, b); m.AppendTriangle(a, d, c); } else { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
                }
            return m;
        }

        static readonly ExactDigWorld World = LigniteCutFuzzTests.World().Store.EnsureExactWorld();

        static bool Agree(DMesh3 a, DMesh3 b, DMesh3 preA, DMesh3 preB) => World.SeamsAgreeWorld(a, b, preA, preB, true, 0.5, 0, 0, 16, null, null, out _);

        [Theory]
        // the larger wall before, the smaller one before, both after
        [InlineData("###/###/###", "###/###/...", "###/#.#/#.#", "###/#.#/...", true)]    // both lose the middle column
        [InlineData("###/###/###", "###/###/...", "###/###/#.#", "###/###/...", true)]    // the cut takes a piece of the open wall only
        [InlineData("###/###/###", "###/###/...", "###/#.#/..#", "###/#.#/...", true)]    // both together
        [InlineData("###/###/###", "###/###/...", "###/###/###", "###/#.#/...", false)]   // only the smaller side loses wall: a new open piece
        [InlineData("###/###/###", "###/###/...", "###/#.#/###", "###/###/...", false)]   // only the larger side loses wall: the smaller one sticks out
        [InlineData("###/###/###", "###/###/...", "###/#.#/###", "###/##./...", false)]   // different pieces
        [InlineData("###/###/###", "###/###/...", "###/.##/###", "###/##./...", false)]   // different pieces of the same area
        [InlineData("###/###/###", "###/###/...", "#.#/###/###", "#.#/.##/#..", false)]   // the smaller wall loses a piece and gains one of the same area
        [InlineData("###/##./###", "###/###/...", "###/##./###", "###/##./...", true)]    // the smaller wall stuck out before, the cut takes that piece: what is open now was open before
        [InlineData("###/###/###", "###/###/###", "###/###/###", "###/###/##.", false)]   // no open wall before
        [InlineData("###/###/##.", "###/###/...", "###/###/###", "###/###/...", false)]   // the larger wall has grown: beyond the open piece of before
        public void OnlyAPieceThatWasOpenBefore_MayBeOpen(string preLarge, string preSmall, string large, string small, bool agree)
        {
            Assert.Equal(agree, Agree(Wall(large), Wall(small, true), Wall(preLarge), Wall(preSmall, true)));
            Assert.Equal(agree, Agree(Wall(small, true), Wall(large), Wall(preSmall, true), Wall(preLarge)));     // (either side first)
        }

        [Theory]
        [InlineData(1e-3)]
        [InlineData(-1e-3)]
        [InlineData(0.5)]
        [InlineData(1e-9)]
        public void AMovedVertexOfOneWall_IsReported(double shift)
        {
            DMesh3 preLarge = Wall("###/###/###"), preSmall = Wall("###/###/...", true);
            Assert.True(Agree(Wall("###/#.#/#.#"), Wall("###/#.#/...", true), preLarge, preSmall));
            Assert.False(Agree(Wall("###/#.#/#.#"), Wall("###/#.#/...", true, shift), preLarge, preSmall));
            Assert.False(Agree(Wall("###/#.#/#.#", false, shift), Wall("###/#.#/...", true), preLarge, preSmall));
        }

        // a wall of 7,000 m2 with one vertex set in by 12 micrometres on one side: the open piece is a sliver of 6e-9 m2 (78 h dig record, hour 47, #2904). A cut takes the top off; each
        // side's border is hit at its own place, micrometres apart
        static DMesh3 Tall(bool slanted, double top, bool reverse, double extra = 0)
        {
            const double z0 = 0, z1 = 1e-3, wide = 12e-6, u0 = 7104.5, u1 = u0 + 16;      // (coordinates as in the record: areas about the world's origin would lose the sliver)
            double at = u1 + (slanted ? wide * (1 - top / z1) : 0) + extra;      // the border where the cut hits it
            var p = new List<Vector3d> { new(0.5, u0, -440), new(0.5, u1 + wide, -440), new(0.5, u1 + wide, z0), new(0.5, u1, z0), new(0.5, at, top), new(0.5, u0, top) };
            var m = new DMesh3();
            foreach (Vector3d q in p) m.AppendVertex(q);
            foreach (var (a, b, c) in new[] { (0, 1, 3), (1, 2, 3), (0, 3, 5), (3, 4, 5) }) { if (reverse) m.AppendTriangle(a, c, b); else m.AppendTriangle(a, b, c); }
            if (slanted) { if (reverse) m.AppendTriangle(3, 4, 2); else m.AppendTriangle(3, 2, 4); }
            return m;
        }

        [Theory]
        [InlineData(5e-4)]
        [InlineData(1.1e-4)]
        [InlineData(3e-4)]
        [InlineData(7e-4)]
        public void ASliverOfOpenWallInALargeWall_MayBeCut(double cut)
        {
            DMesh3 Large(double top, double extra = 0) { DMesh3 m = Tall(true, top, false, extra); m.AppendVertex(new Vector3d(0.5, 7120.5, top)); Split(m); return m; }
            void Split(DMesh3 m)      // (as UnifySeams: the other side's vertex goes into the top edge)
            {
                if (m.GetVertex(4).y == 7120.5) return;
                m.RemoveTriangle(m.FindTriangle(3, 4, 5)); m.AppendTriangle(3, 4, 6); m.AppendTriangle(3, 6, 5);
            }
            DMesh3 preLarge = Tall(true, 1e-3, false), preSmall = Tall(false, 1e-3, true), small = Tall(false, cut, true);
            Assert.True(Agree(Large(cut), small, preLarge, preSmall));
            Assert.True(Agree(small, Large(cut), preSmall, preLarge));
            Assert.False(Agree(Large(cut, 1e-4), small, preLarge, preSmall));      // the sliver has grown
            Assert.False(Agree(Large(cut), small, preSmall, preSmall));            // there was none before
        }

        // a second layer of wall over a part of the first, turned over: a folded wall is never accepted, neither where both sides have a wall nor in the open piece
        [Theory]
        [InlineData(-9)]
        [InlineData(-3)]
        public void AFoldedWall_IsReported(double z)
        {
            DMesh3 large = Wall("###/#.#/#.#");
            int a = large.AppendVertex(new Vector3d(0.5, 1, z)), b = large.AppendVertex(new Vector3d(0.5, 2, z)), c = large.AppendVertex(new Vector3d(0.5, 2, z + 0.5));
            large.AppendTriangle(a, c, b);
            Assert.False(Agree(large, Wall("###/#.#/...", true), Wall("###/###/###"), Wall("###/###/...", true)));
        }

        // no open wall before the cut: even a difference within the tolerance (a vertex of one side only, 1e-13 m above the other side's edge) is reported, as before the rule
        [Fact]
        public void WithoutAnOpenWallBefore_TheComparisonStaysStrict()
        {
            DMesh3 pre = Wall("###/###/###"), preOther = Wall("###/###/###", true), large = Wall("#.#/###/###");
            int a = large.VertexIndices().First(v => large.GetVertex(v) == new Vector3d(0.5, U[1], 0)), b = large.VertexIndices().First(v => large.GetVertex(v) == new Vector3d(0.5, U[2], 0));
            int c = large.AppendVertex(new Vector3d(0.5, 8, 1e-13));
            large.AppendTriangle(a, b, c);
            Assert.False(Agree(large, Wall("#.#/###/###", true), pre, preOther));
        }

        [Fact]
        public void WithoutTheRule_TheSameCutIsReported()
        {
            var w = LigniteCutFuzzTests.World().Store.EnsureExactWorld();
            w.AcceptCutOpenWallForTests = false;
            Assert.False(w.SeamsAgreeWorld(Wall("###/#.#/#.#"), Wall("###/#.#/...", true), Wall("###/###/###"), Wall("###/###/...", true), true, 0.5, 0, 0, 16, null, null, out _));
        }
    }
}
