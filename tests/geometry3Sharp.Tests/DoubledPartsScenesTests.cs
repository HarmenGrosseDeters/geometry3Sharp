using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// DoubledParts (#3729) in random scenes of unit cells: a body with hollow spaces, and solids in and outside it that are stored once or with both sides and touch each other and the walls at
    /// faces, edges and corners. The cells say what is solid. A reading is right, or marked (Unclear), never wrong in silence
    /// </summary>
    public class DoubledPartsScenesTests
    {
        static readonly Vector3i[] Axes = { new Vector3i(1, 0, 0), new Vector3i(0, 1, 0), new Vector3i(0, 0, 1) };

        // the surface of a set of cells, each square with the same diagonal from both sides
        static DMesh3 Surface(HashSet<Vector3i> cells, bool inward = false)
        {
            var m = new DMesh3();
            foreach (Vector3i c in cells)
                for (int axis = 0; axis < 3; ++axis)
                    foreach (int s in new[] { 0, 1 }) {
                        if (cells.Contains(c + (2 * s - 1) * Axes[axis]))
                            continue;
                        Vector3i o = c + s * Axes[axis], u = Axes[(axis + 1) % 3], v = Axes[(axis + 2) % 3];
                        int[] q = new[] { o, o + u, o + u + v, o + v }.Select(p => m.AppendVertex(new Vector3d(p.x, p.y, p.z))).ToArray();
                        if ((s == 1) != inward) {
                            m.AppendTriangle(q[0], q[1], q[2]);
                            m.AppendTriangle(q[0], q[2], q[3]);
                        } else {
                            m.AppendTriangle(q[0], q[2], q[1]);
                            m.AppendTriangle(q[0], q[3], q[2]);
                        }
                    }
            return m;
        }

        static HashSet<Vector3i> Block(int from, int to)
        {
            int[] r = Enumerable.Range(from, to - from).ToArray();
            return new HashSet<Vector3i>(from x in r from y in r from z in r select new Vector3i(x, y, z));
        }

        sealed class Scene
        {
            public readonly HashSet<Vector3i> Solid;
            readonly List<DMesh3> parts = new List<DMesh3>();
            public Scene(HashSet<Vector3i> body) { Solid = new HashSet<Vector3i>(body); parts.Add(Surface(body)); }
            public Scene Hollow(HashSet<Vector3i> cells) { Solid.ExceptWith(cells); parts.Add(Surface(cells, true)); return this; }
            public Scene Put(HashSet<Vector3i> cells, bool bothSides)
            {
                Solid.UnionWith(cells);
                parts.Add(Surface(cells));
                if (bothSides)
                    parts.Add(Surface(cells, true));
                return this;
            }

            public DMesh3 File(Random order = null)
            {
                var m = new DMesh3();
                foreach (DMesh3 p in order == null ? parts : parts.OrderBy(_ => order.Next()).ToList())
                    new MeshEditor(m).AppendMesh(p);
                return m;
            }

            // the cells where the reading is not what the scene says
            public int Wrong(DMesh3 file, DoubledParts d) => WrongCells(file, d).Count;

            // the cells that are right in the file as given and wrong in the reading
            public int Harmed(DMesh3 file, DoubledParts d) => d == null ? 0 : WrongCells(file, d).Except(WrongCells(file, null)).Count();

            HashSet<Vector3i> WrongCells(DMesh3 file, DoubledParts d)
            {
                var winding = new SolidBooleanPipeline.ResultCheck.WindingNumber(new DMesh3(d == null ? file : d.OneSide(file)));
                AxisAlignedBox3d box = file.GetBounds();
                var wrong = new HashSet<Vector3i>();
                for (int x = (int)box.Min.x; x < box.Max.x; ++x)
                    for (int y = (int)box.Min.y; y < box.Max.y; ++y)
                        for (int z = (int)box.Min.z; z < box.Max.z; ++z)
                            if (Math.Abs(winding.At(new Vector3d(x + 0.5, y + 0.5, z + 0.5))) > 0.5 != Solid.Contains(new Vector3i(x, y, z)))
                                wrong.Add(new Vector3i(x, y, z));
                return wrong;
            }
        }

        static HashSet<Vector3i> Set(params int[] xyz) => new HashSet<Vector3i>(Enumerable.Range(0, xyz.Length / 3).Select(i => new Vector3i(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2])));

        // every one of these is read right
        public static IEnumerable<object[]> Fixed => new[] {
            "one edge on the inner edge of an L-shaped space", "an edge of a plain post", "loose", "on the floor", "two on the floor, one on the other", "two that touch at a corner", "between two walls",
            "a block of 27 cubes on the edge of a post", "on a wall without thickness", "two back to back on a wall without thickness", "on the floor and on a wall without thickness",
            "from the floor through a wall without thickness"
        }.Select(n => new object[] { n });

        static Scene TwoRooms(Scene s, HashSet<Vector3i> room, int cut) => s.Hollow(room.Where(c => c.x < cut).ToHashSet()).Hollow(room.Where(c => c.x >= cut).ToHashSet());

        [Theory]
        [MemberData(nameof(Fixed))]
        public void ASolidInAHollowSpace_IsRead(string name)
        {
            HashSet<Vector3i> room = Block(0, 4), body = Block(-1, 5);
            var s = new Scene(body);
            switch (name) {
                case "one edge on the inner edge of an L-shaped space":
                    room.RemoveWhere(c => c.x < 2 && c.y < 2);
                    s.Hollow(room).Put(Set(2, 2, 1), true);
                    break;
                case "an edge of a plain post": s.Hollow(room).Put(Set(1, 1, 0, 1, 1, 1, 1, 1, 2, 1, 1, 3), false).Put(Set(2, 2, 1), true); break;
                case "loose": s.Hollow(room).Put(Set(1, 1, 1), true); break;
                case "on the floor": s.Hollow(room).Put(Set(1, 1, 0), true); break;
                case "two on the floor, one on the other": s.Hollow(room).Put(Set(1, 1, 0), true).Put(Set(1, 1, 1), true); break;
                case "two that touch at a corner": s.Hollow(room).Put(Set(1, 1, 1), true).Put(Set(2, 2, 2), true); break;
                case "between two walls": s.Hollow(room).Put(Set(0, 1, 1, 1, 1, 1, 2, 1, 1, 3, 1, 1), true); break;
                // (two hollow spaces side by side, their common wall is there twice)
                case "on a wall without thickness": TwoRooms(s, room, 2).Put(Set(2, 1, 1), true); break;
                case "two back to back on a wall without thickness": TwoRooms(s, room, 2).Put(Set(2, 1, 1), true).Put(Set(1, 1, 1), true); break;
                case "on the floor and on a wall without thickness": TwoRooms(s, room, 2).Put(Set(2, 1, 0), true); break;
                case "from the floor through a wall without thickness": TwoRooms(s, room, 2).Put(Set(1, 1, 0, 1, 1, 1, 2, 1, 1), true); break;
                case "a block of 27 cubes on the edge of a post":
                    // (the cube in the middle has cubes around it only)
                    s = new Scene(Block(-1, 6)).Hollow(Block(0, 5)).Put(Set(0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0, 3, 0, 0, 4), false);
                    foreach (Vector3i c in Block(1, 4))
                        s.Put(Set(c.x, c.y, c.z), true);
                    break;
                default: throw new ArgumentException(name);
            }
            foreach (bool insideOut in new[] { false, true }) {
                DMesh3 file = s.File();
                if (insideOut)
                    file.ReverseOrientation();
                DoubledParts d = DoubledParts.Find(file, 0.45);
                Assert.Equal(0, s.Wrong(file, d));
                Assert.False(d.Unclear);
                if (insideOut)
                    continue;
                var far = Surface(Set(20, 0, 0));
                foreach (bool repair in new[] { false, true }) {
                    var p = new SolidBooleanPipeline(file, far, ExactMeshBoolean.Operations.Union) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.ReadOneSide, RepairOnRefusal = repair };
                    Assert.True(p.Compute(), p.Status + ": " + p.Error);
                    Assert.Equal(s.Solid.Count + 1, Invariance.Volume(p.Result), 9);
                    Assert.True(p.Result.IsClosed() && (p.Report.Clean || p.Report.OnlyContacts), p.Report.NotCleanReason);
                    Assert.Equal(d.Unclear, p.Report.RepairVolumeNotConfirmed);
                }
            }
        }

        [Fact]
        public void ASpaceStoredThreeTimes_StaysHollow_AndIsMarked()
        {
            // also with another space at one of its edges
            Scene two = new Scene(Block(-1, 5)).Hollow(Set(2, 2, 1)).Hollow(Set(1, 1, 1)).Put(Set(1, 1, 1), true);
            DoubledParts r = DoubledParts.Find(two.File(), 0.45);
            Assert.Equal((0, 0, true, 0), (r.Parts, r.Drop.Count, r.Unclear, two.Harmed(two.File(), r)));
            // twice inward and once outward: that is also a solid with both sides that fills the space. The winding number of the file as given is 0 there, so it stays as it is
            DMesh3 file = new Scene(Block(-1, 4)).Hollow(Set(1, 1, 1)).Put(Set(1, 1, 1), true).File(), far = Surface(Set(20, 0, 0));
            for (int turned = 0; turned < 2; ++turned) {
                DoubledParts d = DoubledParts.Find(file, 0.45);
                Assert.Equal((0, 0, true), (d.Parts, d.Drop.Count, d.Unclear));
                file.ReverseOrientation();
            }
            var p = new SolidBooleanPipeline(file, far, ExactMeshBoolean.Operations.Union) { DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.ReadOneSide };
            Assert.True(p.Compute(), p.Status + ": " + p.Error);
            Assert.Equal(125 - 1 + 1, Invariance.Volume(p.Result), 9);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            // a body that is stored three times by itself is a solid, and a flat sheet that is stored three times is nothing: no mark
            DMesh3 thrice = new Scene(Set(0, 0, 0)).Put(Set(0, 0, 0), true).File();
            Assert.Null(DoubledParts.Find(thrice, 0.45));
            var sheet = new DMesh3();
            for (int copy = 0; copy < 3; ++copy) {
                int[] v = new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) }.Select(sheet.AppendVertex).ToArray();
                foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 1), new Index3i(1, 3, 2) })
                    sheet.AppendTriangle(v[t.a], v[copy == 2 ? t.c : t.b], v[copy == 2 ? t.b : t.c]);
            }
            Assert.Null(DoubledParts.Find(sheet, 0.45));
        }

        [Fact]
        public void ASolidThroughAWallWithoutThickness_IsMarked()
        {
            // its two halves are the same triangles as two hollow cells
            Scene s = TwoRooms(new Scene(Block(-1, 5)), Block(0, 4), 2).Put(Set(1, 1, 1, 2, 1, 1), true);
            Assert.True(DoubledParts.Find(s.File(), 0.45).Unclear);
            // through the walls of three rooms
            s = new Scene(Block(-1, 6)).Hollow(Block(0, 5).Where(c => c.x < 2).ToHashSet()).Hollow(Block(0, 5).Where(c => c.x == 2).ToHashSet()).Hollow(Block(0, 5).Where(c => c.x > 2).ToHashSet());
            Assert.True(DoubledParts.Find(s.Put(Set(1, 1, 1, 2, 1, 1, 3, 1, 1), true).File(), 0.45).Unclear);
            // hollow cells in the middle of others are not marked
            s = new Scene(Block(-1, 4));
            foreach (Vector3i c in Block(0, 3))
                s.Hollow(Set(c.x, c.y, c.z));
            DMesh3 file = s.File();
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.Equal(0, s.Wrong(file, d));
            Assert.True(d == null || d.Unclear == false);
        }

        [Fact]
        public void ARoomBetweenOthers_WithASolidAgainstItsWall_StaysHollow()
        {
            // 3 x 3 x 3 rooms with walls without thickness, and a solid in one of them against the room in the middle. That wall is there four times: which side is the solid, the file does not say
            var s = new Scene(Block(-1, 7));
            foreach (Vector3i r in Block(0, 3))
                s.Hollow(Block(0, 2).Select(c => c + 2 * r).ToHashSet());
            s.Put(Set(1, 2, 2), true);
            DMesh3 file = s.File();
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.Equal(0, s.Wrong(file, d));
            Assert.Equal((1, true), (d.Parts, d.Unclear));
        }

        [Fact]
        public void TouchingSolidsStoredOnce_InAnInsideOutPart_AreNotDoubled()
        {
            // the common wall of two cubes is there with both sides, and the file as given is empty in them (1 - 1), but nothing is stored with both sides. A large body says which way is out
            DMesh3 file = new Scene(Block(20, 30)).Put(Set(1, 1, 1), false).Put(Set(2, 1, 1), false).File();
            new MeshEditor(file).AppendMesh(Surface(Block(0, 4), true));
            Assert.Null(DoubledParts.Find(file, 0.45));
        }

        [Fact]
        public void ARoomWithSheetsOnItsWalls_IsMarked()
        {
            // a hollow cell beside another one. Four of its other walls have a sheet with both sides on them, like the walls of a solid in it, and one has none, which speaks for a room
            Scene s = new Scene(Block(-1, 4)).Hollow(Set(1, 1, 1)).Hollow(Set(2, 1, 1));
            DMesh3 file = s.File(), cell = Surface(Set(1, 1, 1)), back = Surface(Set(1, 1, 1), true);
            foreach (DMesh3 side in new[] { cell, back }) {
                foreach (int t in side.TriangleIndices().ToArray())
                    if (Math.Abs(side.GetTriCentroid(t).x - 2) < 1e-9 || Math.Abs(side.GetTriCentroid(t).z - 1) < 1e-9)
                        side.RemoveTriangle(t);
                Assert.Equal(8, side.TriangleCount);
                new MeshEditor(file).AppendMesh(side);
            }
            Assert.True(DoubledParts.Find(file, 0.45).Unclear);
        }

        // solids in two rooms with a wall without thickness between them (-1), also through that wall; solids in a hollow space or two; several hollow spaces side by side; solids outside; both
        [Theory]
        [InlineData(-1, false, 90)] [InlineData(1, false, 69)] [InlineData(2, false, 28)] [InlineData(0, true, 100)] [InlineData(2, true, 27)]
        public void RandomScenes_AreRight_OrMarked(int spaces, bool outside, int rightWithoutMark)
        {
            var random = new Random(3742 + spaces);
            // a walk from cell to cell over faces, or also over edges and corners
            HashSet<Vector3i> Walk(HashSet<Vector3i> free, int length, bool faces)
            {
                var got = new HashSet<Vector3i>();
                if (free.Count == 0)
                    return got;
                Vector3i c = free.OrderBy(q => q.x).ThenBy(q => q.y).ThenBy(q => q.z).ElementAt(random.Next(free.Count));
                got.Add(c);
                for (int i = 0; i < length; ++i) {
                    var step = new Vector3i(random.Next(3) - 1, random.Next(3) - 1, random.Next(3) - 1);
                    if ((faces == false || Math.Abs(step.x) + Math.Abs(step.y) + Math.Abs(step.z) == 1) && free.Contains(c + step))
                        got.Add(c = c + step);
                }
                free.ExceptWith(got);
                return got;
            }
            int right = 0, wrong = 0;
            for (int i = 0; i < 100; ++i) {
                int n = 3 + i % 3;
                HashSet<Vector3i> free = Block(0, n), around = Block(n + 1, n + 4);
                around.UnionWith(Block(0, n).Where(c => c.x < 2).Select(c => new Vector3i(c.x + n + 1, c.y, c.z)));
                var s = new Scene(Block(-1, n + 1));
                if (spaces == -1) {
                    TwoRooms(s, free, 1 + random.Next(n - 1));
                    for (int k = 1 + random.Next(5); k > 0 && free.Count > 0; --k)
                        s.Put(Walk(free, random.Next(6), true), random.Next(3) > 0);
                }
                for (int h = 0; h < (spaces == 2 ? 2 + random.Next(4) : spaces); ++h) {
                    HashSet<Vector3i> room = Walk(free, 4 + random.Next(40), true);
                    if (room.Count == 0)
                        continue;
                    s.Hollow(room);
                    for (int k = random.Next(4); k > 0 && room.Count > 0; --k)
                        s.Put(Walk(room, random.Next(6), i % 2 == 0), random.Next(3) > 0);
                }
                for (int k = outside ? 1 + random.Next(4) : 0; k > 0; --k)
                    s.Put(Walk(around, random.Next(8), false), random.Next(3) > 0);
                DMesh3 file = s.File(random);
                if (i % 4 == 3)
                    file.ReverseOrientation();
                DoubledParts d = DoubledParts.Find(file, 0.45);
                bool isWrong = s.Wrong(file, d) > 0, marked = d != null && d.Unclear;
                Assert.True(isWrong == false || marked, "scene " + i + " is wrong without a mark");
                Assert.True(s.Harmed(file, d) == 0, "scene " + i + ": a guess has made a right cell wrong");
                right += isWrong || marked ? 0 : 1;
                wrong += isWrong ? 1 : 0;
            }
            // (solids that the file does not tell from hollow cells stay missing, with a mark. Most of them have no free side: walls of the hollow space and other solids with both sides are all around them,
            // which are the same triangles as a cell that was cut out, filled and cut out again)
            Assert.InRange(wrong, 0, spaces == 2 ? 67 : spaces == 1 ? 31 : 4);
            Assert.True(right >= rightWithoutMark, right + " right without a mark");
        }
    }
}
