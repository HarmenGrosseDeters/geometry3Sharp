using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Hollow spaces of a block that touch the outside or each other at a point, along edges or over a face stay empty in the result of MeshRobustRepair (#4098: a web file had one filled without a mark)
    /// </summary>
    public class MeshRobustRepairTouchingSpacesTests
    {
        static readonly int[][] Sides = { new[] { 1, 0, 0 }, new[] { -1, 0, 0 }, new[] { 0, 1, 0 }, new[] { 0, -1, 0 }, new[] { 0, 0, 1 }, new[] { 0, 0, -1 } };
        static Vector3i At(int x, int y, int z) => new Vector3i(x, y, z);

        // a block of n cells per side without the cells of empty; between empty cells of different groups stands a wall without a thickness
        sealed class Block
        {
            public readonly int N;
            readonly Dictionary<Vector3i, int> empty = new Dictionary<Vector3i, int>();
            readonly Matrix3d turn = Matrix3d.Identity;
            readonly Vector3d shift = Vector3d.Zero;

            public Block(int n, int turned, params Vector3i[][] groups)
            {
                N = n;
                for (int g = 0; g < groups.Length; ++g)
                    foreach (Vector3i c in groups[g])
                        empty[c] = g;
                if (turned > 0) {
                    var r = new Random(turned);
                    turn = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized, 360 * r.NextDouble()).ToRotationMatrix();
                    shift = new Vector3d(9 * r.NextDouble(), 9 * r.NextDouble(), 9 * r.NextDouble());
                }
            }

            bool Inside(Vector3i c) => c.x >= 0 && c.y >= 0 && c.z >= 0 && c.x < N && c.y < N && c.z < N;
            // -1: solid, -2: outside
            int What(Vector3i c) => Inside(c) == false ? -2 : empty.TryGetValue(c, out int g) ? g : -1;

            /// <summary> every triangle with corners of its own, as most web files store them; mixed: in random order; joined: with shared corners </summary>
            public DMesh3 Mesh(string stored)
            {
                var tris = new List<Vector3d[]>();
                for (int x = 0; x < N; ++x)
                    for (int y = 0; y < N; ++y)
                        for (int z = 0; z < N; ++z)
                            for (int side = 0; side < 6; ++side) {
                                Vector3i c = At(x, y, z), other = At(x + Sides[side][0], y + Sides[side][1], z + Sides[side][2]);
                                int here = What(c), there = What(other);
                                if (here == there || (here >= 0 && there < 0))
                                    continue;
                                // (between two empty cells each of them gives the side that faces the other one)
                                int a = side / 2, b = (a + 1) % 3, e = (a + 2) % 3;
                                var v = new Vector3d[4];
                                for (int k = 0; k < 4; ++k) {
                                    var p = new Vector3d(x, y, z);
                                    if (side % 2 == 0) p[a] += 1;
                                    if (k == 1 || k == 2) p[b] += 1;
                                    if (k >= 2) p[e] += 1;
                                    v[k] = turn * p + shift;
                                }
                                if (side % 2 == 1) Array.Reverse(v);
                                tris.Add(new[] { v[0], v[1], v[2] });
                                tris.Add(new[] { v[0], v[2], v[3] });
                            }
                if (stored == "mixed") {
                    var r = new Random(3);
                    tris = tris.OrderBy(t => r.Next()).ToList();
                }
                var m = new DMesh3();
                foreach (Vector3d[] t in tris)
                    m.AppendTriangle(m.AppendVertex(t[0]), m.AppendVertex(t[1]), m.AppendVertex(t[2]));
                if (stored == "joined")
                    new MergeCoincidentEdges(m).Apply();
                return m;
            }

            /// <summary> the cells that m has the other way than the block, eg "filled 1 1 2" </summary>
            public string Wrong(DMesh3 m)
            {
                var tree = new DMeshAABBTree3(m, true);
                string wrong = "";
                for (int x = 0; x < N; ++x)
                    for (int y = 0; y < N; ++y)
                        for (int z = 0; z < N; ++z) {
                            bool solid = tree.WindingNumber(turn * new Vector3d(x + 0.47, y + 0.52, z + 0.55) + shift) > 0.5;
                            if (solid != (What(At(x, y, z)) == -1))
                                wrong += (solid ? " filled " : " lost ") + x + " " + y + " " + z;
                        }
                return wrong;
            }
        }

        static Vector3i[] One(int x, int y, int z) => new[] { At(x, y, z) };
        static Block Make(string kind, int turned)
        {
            switch (kind) {
                case "edge, outside": return new Block(5, turned, One(0, 0, 2), One(1, 1, 2));
                case "edge, two spaces": return new Block(5, turned, One(1, 1, 2), One(2, 2, 2));
                case "point, outside": return new Block(5, turned, One(0, 0, 0), One(1, 1, 1));
                case "point, two spaces": return new Block(5, turned, One(1, 1, 1), One(2, 2, 2));
                case "chain of edges, outside": return new Block(5, turned, new[] { At(0, 0, 1), At(0, 0, 2), At(0, 0, 3) }, new[] { At(1, 1, 1), At(1, 1, 2), At(1, 1, 3) });
                case "chain round a corner": return new Block(6, turned, new[] { At(0, 0, 2), At(1, 0, 2) }, One(1, 1, 3), One(0, 1, 1), One(1, 2, 2));
                case "three in a row": return new Block(6, turned, One(1, 1, 2), One(2, 2, 2), One(3, 3, 2));
                case "ring": return new Block(7, turned, One(2, 2, 2), One(3, 3, 2), One(2, 4, 2), One(1, 3, 2));
                case "beside a tunnel": return new Block(5, turned, new[] { At(1, 1, 0), At(1, 1, 1), At(1, 1, 2), At(1, 1, 3), At(1, 1, 4) }, new[] { At(2, 2, 2), At(2, 2, 3) });
                default: throw new ArgumentException(kind);
            }
        }

        public static IEnumerable<object[]> Kinds() => new[] { "edge, outside", "edge, two spaces", "point, outside", "point, two spaces", "chain of edges, outside", "chain round a corner", "three in a row", "ring",
            "beside a tunnel" }.Select(kind => new object[] { kind });

        [Theory]
        [MemberData(nameof(Kinds))]
        public void SpacesThatTouch_StayEmpty(string kind)
        {
            for (int turned = 0; turned < 3; ++turned)
                foreach (string stored in new[] { "loose", "mixed", "joined" }) {
                    Block block = Make(kind, turned);
                    string of = kind + ", turned " + turned + ", " + stored + ": ";
                    var r = new MeshRobustRepair(block.Mesh(stored));
                    Assert.True(r.Apply(), of + r.ResultReason);
                    Assert.Equal(of, of + block.Wrong(r.Mesh));
                    Assert.Equal(of, of + MeshRobustRepair.NotCleanReason(r.Mesh));
                    Assert.Equal(0, r.HollowSpacesFilled);
                }
        }

        // a wall without a thickness, with a space on either side or with a notch in front of it: the file does not say whether it is there, so the result is marked
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ASpaceBehindAWallWithoutThickness_StaysEmpty_AndIsMarked(bool inside)
        {
            int x = inside ? 2 : 0;
            for (int turned = 0; turned < 3; ++turned)
                foreach (string stored in new[] { "loose", "mixed" }) {
                    var block = new Block(6, turned, One(x, 2, 2), new[] { At(x + 1, 2, 2), At(x + 1, 3, 2) });
                    var r = new MeshRobustRepair(block.Mesh(stored));
                    Assert.True(r.Apply(), r.ResultReason);
                    Assert.Equal("", block.Wrong(r.Mesh));
                    Assert.NotEqual(MeshRobustRepair.Losses.None, r.ResultLosses);
                }
        }

        [Fact]
        public void BlocksWithManySpaces_AreRight_OrRefused()
        {
            int right = 0;
            for (int seed = 0; seed < 24; ++seed) {
                var r = new Random(seed);
                var empty = new List<Vector3i>();
                for (int x = 0; x < 5; ++x)
                    for (int y = 0; y < 5; ++y)
                        for (int z = 0; z < 5; ++z)
                            if (r.NextDouble() < 0.12) empty.Add(At(x, y, z));
                var block = new Block(5, seed, empty.ToArray());
                var repair = new MeshRobustRepair(block.Mesh(seed % 2 == 0 ? "loose" : "mixed"));
                if (repair.Apply() == false)
                    continue;
                Assert.Equal("", block.Wrong(repair.Mesh));
                ++right;
            }
            Assert.True(right >= 22, right + " of 24");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheSpaceStaysEmpty_InEveryFrame(string name)
        {
            Similarity sim = Similarity.ByName(name);
            DMesh3 m = Make("edge, outside", 0).Mesh("loose");
            var r = new MeshRobustRepair(new DMesh3(m));
            var s = new MeshRobustRepair(Invariance.Transformed(m, sim));
            Assert.True(r.Apply() && s.Apply());
            DMesh3 back = Invariance.MappedBack(s.Mesh, sim);
            Assert.Equal(123, Invariance.Volume(r.Mesh), 2);
            Assert.Equal(123, Invariance.Volume(back), 2);
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(r.Mesh, back));
        }

        [Fact]
        public void TheSameTwice_AndOnTheSameInstance()
        {
            DMesh3 m = Make("chain round a corner", 1).Mesh("mixed");
            var a = new MeshRobustRepair(new DMesh3(m));
            var b = new MeshRobustRepair(Make("point, outside", 0).Mesh("loose"));
            Assert.True(a.Apply() && b.Apply());
            b.Mesh = new DMesh3(m);
            Assert.True(b.Apply());
            Assert.Equal("", Invariance.Difference(a.Mesh, b.Mesh));
        }

        static DMesh3 Separated(DMesh3 m)
        {
            return MeshRobustRepairTouchingWalls.Separated(MeshRobustRepair.OrientedReference(m, true) ?? m, MeshRobustRepair.OrientedReference(m, false) ?? m);
        }

        [Fact]
        public void Separated_GivesEverySpaceItsOwnWall()
        {
            foreach (string stored in new[] { "loose", "mixed" })
                for (int turned = 0; turned < 3; ++turned) {
                    DMesh3 apart = Separated(Make("chain round a corner", turned).Mesh(stored));
                    Assert.True(apart.IsClosed());
                    var parts = new MeshConnectedComponents(apart);
                    parts.FindConnectedT();
                    // (the outside with its two notches, and two spaces of one cell)
                    Assert.Equal(new[] { 0, 12, 12 }, parts.Components.Select(c => c.Indices.Length).OrderBy(n => n).Select(n => n == 12 ? n : 0).OrderBy(n => n));
                }
        }

        [Fact]
        public void Separated_LeavesCrossingBodies_AndLooseTriangles_AsTheyAre()
        {
            Assert.Null(Separated(Make("point, outside", 0).Mesh("joined")));
            // (two boxes with an edge in common, and a free space in one of them, which the welded reading shows)
            var pair = new DMesh3();
            foreach (double at in new[] { 0.0, 2.0 })
                MeshEditor.Append(pair, new TrivialBox3Generator { Box = new Box3d(new Vector3d(at, at, 0), Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh());
            DMesh3 space = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, 0.5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            space.ReverseOrientation();
            MeshEditor.Append(pair, space);
            Assert.Null(Separated(pair));
            // (a fin on an edge: three triangles)
            DMesh3 box = Make("point, outside", 0).Mesh("joined");
            int e = box.EdgeIndices().First(), a = box.GetEdgeV(e).a, b = box.GetEdgeV(e).b;
            box.AppendTriangle(box.AppendVertex(box.GetVertex(a)), box.AppendVertex(box.GetVertex(b)), box.AppendVertex(new Vector3d(-3, -4, -5)));
            Assert.Null(Separated(box));
            // (two boxes in each other with an edge and two planes in common: walls that lie on each other and run the same way)
            var two = new DMesh3();
            foreach (double size in new[] { 1.0, 2.0 }) {
                DMesh3 part = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.5 * size, 0.5 * size, 0.5), new Vector3d(0.5 * size, 0.5 * size, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
                MeshEditor.Append(two, part);
            }
            Assert.Null(Separated(two));
        }

        // (at an edge of both blocks more sides are left beside the pair in the common face than with_sheets can order)
        [Fact]
        public void TwoBlocksWithAFaceInCommon_KeepTheirSpaces()
        {
            DMesh3 m = new Block(2, 0, One(0, 0, 0)).Mesh("loose"), other = new Block(2, 0, One(1, 1, 1)).Mesh("loose");
            MeshTransforms.Translate(other, 2 * Vector3d.AxisX);
            MeshEditor.Append(m, other);
            Assert.Null(Separated(m));
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal(14, Invariance.Volume(repair.Mesh), 6);
        }
    }
}
