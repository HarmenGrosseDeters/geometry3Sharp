using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Touching blocks stored with both sides of every wall (#3729), where a triangle without area closes a T-junction on an edge that several walls share (#3930):
    /// the direction in which such a triangle leaves the edge is rounding, so it must not decide which walls make a chamber
    /// </summary>
    public class DoubledPartsFlatTrianglesTests
    {
        // the walls of the unit cells, each wall once: its lower corner and its axis
        static List<Vector3d[]> Walls(ICollection<Vector3i> cells)
        {
            var walls = new List<Vector3d[]>();
            for (int i = 0; i < 4 * 4 * 4 * 3; ++i) {
                var c = new Vector3i(i / 3 % 4, i / 12 % 4, i / 48);
                int k = i % 3;
                Vector3i below = c;
                below[k] -= 1;
                if (cells.Contains(c) == false && cells.Contains(below) == false)
                    continue;
                Vector3d p = new Vector3d(c.x, c.y, c.z), u = Vector3d.Zero, v = Vector3d.Zero;
                u[(k + 1) % 3] = 1;
                v[(k + 2) % 3] = 1;
                walls.Add(new[] { p, p + u, p + u + v, p + v });
            }
            return walls;
        }

        static bool Same(Vector3d a, Vector3d b) => a.Distance(b) < 1e-9;
        static bool HasEdge(Vector3d[] wall, Vector3d a, Vector3d b) => wall.Any(p => Same(p, a)) && wall.Any(p => Same(p, b));

        // the walls as a file with both sides of each triangle. On an edge of one wall that 3 or more walls share, points split the wall's side: triangles without
        // area close the gap to the others, the first of them from end to end
        static DMesh3 File(List<Vector3d[]> walls, Func<Vector3d, Vector3d> place, Random random, int points)
        {
            var shared = new List<(int wall, int k)>();
            for (int i = 0; i < walls.Count; ++i)
                for (int k = 0; k < 4; ++k)
                    if (walls.Count(w => HasEdge(w, walls[i][k], walls[i][(k + 1) % 4])) > 2)
                        shared.Add((i, k));
            if (shared.Count == 0)
                return null;
            (int at, int side) = shared[random.Next(shared.Count)];
            var m = new DMesh3();
            Action<Vector3d, Vector3d, Vector3d> add = (a, b, c) => {
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                m.AppendTriangle(m.AppendVertex(b), m.AppendVertex(a), m.AppendVertex(c));
            };
            for (int i = 0; i < walls.Count; ++i) {
                Vector3d[] p = Enumerable.Range(0, 4).Select(k => place(walls[i][(k + side) % 4])).ToArray();
                if (i != at) {
                    add(p[0], p[1], p[2]);
                    add(p[0], p[2], p[3]);
                    continue;
                }
                var on = new List<Vector3d> { p[0] };
                for (int k = 0; k < points; ++k)
                    on.Add(p[0] + (points == 1 ? 0.2 + 0.6 * random.NextDouble() : (k + 0.5) / points) * (p[1] - p[0]));
                on.Add(p[1]);
                for (int k = 0; k <= points; ++k)
                    add(on[k], on[k + 1], p[3]);
                add(p[1], p[2], p[3]);
                AddFlat(on, 0, points + 1, add);
            }
            return m;
        }

        // from end to end, then the same for the two halves: with 3 points both other sides of the first triangle belong to triangles without area
        static void AddFlat(List<Vector3d> on, int from, int to, Action<Vector3d, Vector3d, Vector3d> add)
        {
            if (to - from < 2)
                return;
            int mid = (from + to) / 2;
            add(on[from], on[to], on[mid]);
            AddFlat(on, from, mid, add);
            AddFlat(on, mid, to, add);
        }

        static void AssertVolume(DMesh3 m, double volume, double size, Vector3d far)
        {
            Assert.True(DoubledParts.Find(m, 0.45).Any);
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(far, 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
            var o = new SolidBooleanPipeline(m, box, ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Status.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result));
            Assert.InRange((Invariance.Volume(o.Result) - Invariance.Volume(box)) / volume, 1 - 1e-6, 1 + 1e-6);
        }

        [Theory]
        [InlineData(1, 100)]
        [InlineData(1, 0.01)]
        [InlineData(2, 64)]
        [InlineData(4, 1)]
        [InlineData(3, 2)]
        public void TouchingBlocks_WithATJunctionOnASharedEdge_KeepTheirVolume(int points, double size)
        {
            var random = new Random(11);
            for (int n = 0; n < 40; ) {
                var cells = new HashSet<Vector3i>();
                for (int i = 0; i < 8; ++i)
                    if (random.NextDouble() < 0.75) cells.Add(new Vector3i(i % 2, i / 2 % 2, i / 4));
                // (several points on one edge only where they are exactly on it: rounded ones make flat triangles that cross each other, a fault of the file)
                Vector3d axis = new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5).Normalized;
                var turn = points == 1 ? Matrix3d.AxisAngleD(axis, 360 * random.NextDouble()) : Matrix3d.Identity;
                Vector3d s = new Vector3d(random.Next(1, 4), random.Next(1, 4), random.Next(1, 4));
                // (blocks that touch in an edge or a corner only are several parts, and no clean result)
                if (cells.Count < 2 || Connected(cells) == false)
                    continue;
                DMesh3 m = File(Walls(cells), p => size * (turn * new Vector3d(p.x * s.x, p.y * s.y, p.z * s.z)), random, points);
                if (m == null)
                    continue;
                n++;
                AssertVolume(m, cells.Count * s.x * s.y * s.z * size * size * size, size, -20 * size * Vector3d.One);
            }
        }

        // no two cells that touch in an edge or a corner without a cell between them that shares a side with both
        static bool Connected(HashSet<Vector3i> cells)
        {
            foreach (Vector3i a in cells)
                foreach (Vector3i b in cells) {
                    int apart = Math.Abs(a.x - b.x) + Math.Abs(a.y - b.y) + Math.Abs(a.z - b.z);
                    if (apart == 2 && cells.Count(c => Math.Abs(a.x - c.x) + Math.Abs(a.y - c.y) + Math.Abs(a.z - c.z) == 1 && Math.Abs(b.x - c.x) + Math.Abs(b.y - c.y) + Math.Abs(b.z - c.z) == 1) == 0)
                        return false;
                    if (apart == 3 && cells.Count < 7)
                        return false;
                }
            return true;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TouchingBlocks_WithATJunction_KeepTheirVolume_InEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            var cells = new List<Vector3i> { new Vector3i(0, 0, 0), new Vector3i(1, 0, 0), new Vector3i(0, 1, 0), new Vector3i(1, 1, 0), new Vector3i(0, 0, 1), new Vector3i(1, 0, 1), new Vector3i(1, 1, 1) };
            for (int seed = 0; seed < 8; ++seed)
                AssertVolume(File(Walls(cells), p => s.Apply(3 * p), new Random(seed), 1), 7 * 27 * s.Scale * s.Scale * s.Scale, s.Scale, s.Apply(new Vector3d(-20, -20, -20)));
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void ATriangleWithoutArea_BetweenTwoPairsOfWalls_GivesNoWrongResult(int first)
        {
            // four blocks around an edge: two of its walls run from end to end, two are split, and a triangle without area lies between the pairs. It belongs to none of the walls
            var cells = new List<Vector3i> { new Vector3i(0, 0, 0), new Vector3i(1, 0, 0), new Vector3i(0, 1, 0), new Vector3i(1, 1, 0) };
            Vector3d a = new Vector3d(1, 1, 0), b = new Vector3d(1, 1, 1);
            var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 40);
            for (int second = first + 1; second < 4; ++second) {
                var m = new DMesh3();
                Action<Vector3d, Vector3d, Vector3d> add = (p, q, r) => {
                    m.AppendTriangle(m.AppendVertex(turn * p), m.AppendVertex(turn * q), m.AppendVertex(turn * r));
                    m.AppendTriangle(m.AppendVertex(turn * q), m.AppendVertex(turn * p), m.AppendVertex(turn * r));
                };
                Vector3d mid = new Vector3d(1, 1, 0.3);
                int at = 0;
                foreach (Vector3d[] w in Walls(cells)) {
                    int k = Enumerable.Range(0, 4).FirstOrDefault(i => (Same(w[i], a) && Same(w[(i + 1) % 4], b)) || (Same(w[i], b) && Same(w[(i + 1) % 4], a)));
                    bool split = HasEdge(w, a, b) && (at == first || at == second);
                    if (HasEdge(w, a, b)) at++;
                    if (split) {
                        add(w[k], mid, w[(k + 3) % 4]);
                        add(mid, w[(k + 1) % 4], w[(k + 2) % 4]);
                        add(mid, w[(k + 2) % 4], w[(k + 3) % 4]);
                    } else {
                        add(w[0], w[1], w[2]);
                        add(w[0], w[2], w[3]);
                    }
                }
                Assert.Equal(4, at);
                add(a, b, mid);
                DMesh3 box = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
                var o = new SolidBooleanPipeline(m, box, ExactMeshBoolean.Operations.Union);
                if (o.Compute())
                    Assert.InRange(Invariance.Volume(o.Result), 5 - 1e-6, 5 + 1e-6);
            }
        }

        // prisms around the z axis on levels of height 1, 8 sectors of the square [-1, 1]^2: which block a sector belongs to (0: none). The walls before the sectors unsplit[k] are not
        // split where the levels k and k + 1 meet: triangles whose corners are all on the axis close them (one for all walls that end at the same corners, or one for each), with the
        // walls of both levels beside them, and they start at the upper end for the odd sectors. thin moves the corners between the levels off the axis
        static DMesh3 Sectors(string[] levels, string[] unsplit, Func<Vector3d, Vector3d> place, int order, double thin, bool oneForEach = false)
        {
            int n = levels.Length;
            Vector3d rim(int i, double z) => new[] { new Vector3d(1, 0, z), new Vector3d(1, 1, z), new Vector3d(0, 1, z), new Vector3d(-1, 1, z), new Vector3d(-1, 0, z), new Vector3d(-1, -1, z), new Vector3d(0, -1, z), new Vector3d(1, -1, z) }[i & 7];
            Vector3d axis(int z) => new Vector3d(z > 0 && z < n ? -thin : 0, 0, z);
            var walls = new List<Vector3d[]>();
            var closed = new HashSet<Vector2i>();
            for (int i = 0; i < 8; ++i) {
                int before = (i + 7) & 7;
                for (int z = 0; z <= n; ++z)
                    if ((z == 0 ? '0' : levels[z - 1][i]) != (z == n ? '0' : levels[z][i]))
                        walls.Add(new[] { axis(z), rim(i, z), rim(i + 1, z) });
                for (int z = 0; z < n; ++z)
                    if (levels[z][i] != '0') {
                        walls.Add(new[] { rim(i, z), rim(i + 1, z), rim(i + 1, z + 1) });
                        walls.Add(new[] { rim(i, z), rim(i + 1, z + 1), rim(i, z + 1) });
                    }
                for (int z = 0, end; z < n; z = end) {
                    end = z + 1;
                    if (levels[z][i] == levels[z][before])
                        continue;
                    while (end < n && unsplit[end - 1].Contains((char)('0' + i)))
                        end++;
                    walls.Add(new[] { axis(z), rim(i, z), rim(i, z + 1) });
                    walls.Add(new[] { axis(z), rim(i, z + 1), axis(end) });
                    for (int k = z + 1; k < end; ++k)
                        walls.Add(new[] { axis(end), rim(i, k + 1), rim(i, k) });
                    bool down = i % 2 == 1 && end - z > 2;
                    if (closed.Add(down ? new Vector2i(end, z) : new Vector2i(z, end)) || oneForEach)
                        for (int k = z + 1; k < end; ++k)
                            walls.Add(down ? new[] { axis(end), axis(k - 1), axis(k) } : new[] { axis(z), axis(k), axis(k + 1) });
                }
            }
            var random = new Random(order);
            var m = new DMesh3();
            foreach (Vector3d[] t in walls.OrderBy(_ => random.Next()).ToList()) {
                Vector3d a = place(t[0]), b = place(t[1]), c = place(t[2]);
                int first = random.Next(3);
                (a, b, c) = first == 0 ? (a, b, c) : first == 1 ? (b, c, a) : (c, a, b);
                m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                m.AppendTriangle(m.AppendVertex(b), m.AppendVertex(a), m.AppendVertex(c));
            }
            return m;
        }

        [Theory]
        // 5 sectors below and 3 above, and one more block above that touches them in the axis only
        [InlineData("22222000", "22200030", "0", 4.5)]
        // two L-shaped blocks side by side
        [InlineData("11112222", "11000022", "0", 6)]
        // the long wall belongs to three blocks: its other side changes with the level
        [InlineData("11112222", "11333322", "0", 8)]
        // two walls that are not split, and behind the triangle another wall on each level: the walls around the long edge change at its middle
        [InlineData("11223333", "44445566", "04", 8)]
        public void AWallThatIsNotSplit_BesideWallsThatEndAtTheMiddle_KeepsAllBlocks_InEveryOrder(string low, string high, string unsplit, double volume)
        {
            // the triangle on the axis has two neighbours at the wall's end: the one that covers the edge shows where the wall goes, the other one only touches it
            var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 40);
            // (1e-5 off the axis is a wall of its own: it lies on the one before sector 4 if that is not split either, and has no place in the order)
            foreach (double thin in unsplit == "0" ? new[] { 0, 1e-12, 1e-8, 1.5e-7, 1e-5 } : new[] { 0, 1e-12, 1e-8, 1.5e-7 })
                foreach (bool turned in new[] { false, true })
                    for (int order = 0; order < 12; ++order) {
                        DMesh3 m = Sectors(new[] { low, high }, new[] { unsplit }, p => turned ? turn * p : p, order, thin), box = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
                        var o = new SolidBooleanPipeline(m, box, ExactMeshBoolean.Operations.Union);
                        Assert.True(o.Compute(), $"thin {thin}, turned {turned}, order {order}: {o.Status}");
                        Assert.InRange(Invariance.Volume(o.Result) - 1, volume - 1e-4, volume + 1e-4);
                    }
        }

        [Theory]
        // two walls that are not split, and two that end behind the triangle: it belongs to none of the four, and lies between them
        [InlineData("30012222 30002222", "01", true)]
        // the same with walls behind it on one level only
        [InlineData("11223333 11222222", "04", true)]
        // walls that stay and walls between two blocks are beside the triangle, and it closes the edges of some of them only
        [InlineData("00001121 00001221", "47")]
        [InlineData("32222110 32121110", "17")]
        [InlineData("00211222 00221222", "25")]
        // three levels
        [InlineData("11110000 21122000 21111200", "- 01")]
        [InlineData("00000021 00001121 00001121", "7 067")]
        [InlineData("11110022 11110032 22122032", "4 67")]
        // two triangles that only have edges with each other and with several walls: one of them has to start
        [InlineData("13333333 03223333 03223333 03223223", "- 14 014")]
        [InlineData("22200011 12210113 11210003 11210113", "- 03 0234")]
        // and the next one follows from it
        [InlineData("22332110 21332110 33332110 33332110", "0457 457 045")]
        public void ATriangleOnTheLine_BesideSeveralWallsOnEachSide_ClosesTheirEdges(string levels, string unsplit, bool once = false)
        {
            // stored once for each of the walls, or once with both sides where that is enough: as many copies stay as the walls that stay need
            var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 40);
            double volume = 0.5 * levels.Count(c => c != '0' && c != ' ');
            DMesh3 far = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (bool oneForEach in once ? new[] { false, true } : new[] { true })
                foreach (double thin in new[] { 0, 1e-12 })
                    foreach (bool turned in new[] { false, true })
                        for (int order = 0; order < 8; ++order) {
                            DMesh3 m = Sectors(levels.Split(' '), unsplit.Split(' '), p => turned ? turn * p : p, order, thin, oneForEach);
                            List<int> drop = DoubledParts.Find(m, 0.45).Drop;
                            Assert.Equal(drop.Count, drop.Distinct().Count());
                            var o = new SolidBooleanPipeline(m, far, ExactMeshBoolean.Operations.Union);
                            Assert.True(o.Compute(), $"one for each {oneForEach}, thin {thin}, turned {turned}, order {order}: {o.Status}");
                            Assert.Equal("", MeshRobustRepair.NotCleanReason(o.Result));
                            Assert.InRange(Invariance.Volume(o.Result) - 1, volume - 1e-6, volume + 1e-6);
                        }
        }

        [Theory]
        // the floor of a block ends at the middle of the wall that is not split: it has an opening there
        [InlineData("11001122", "11000000")]
        [InlineData("22112211", "00110011")]
        // two such floors that meet there
        [InlineData("00221122", "11000000")]
        [InlineData("00001122", "22000000")]
        public void AFloorThatEndsAtTheMiddleOfAWall_IsNoSuccessWithoutTheBlock(string low, string high)
        {
            DMesh3 far = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            foreach (bool oneForEach in new[] { false, true })
                for (int order = 0; order < 4; ++order) {
                    var o = new SolidBooleanPipeline(Sectors(new[] { low, high }, new[] { "0" }, p => p, order, 0, oneForEach), far, ExactMeshBoolean.Operations.Union);
                    if (o.Compute())
                        Assert.InRange(Invariance.Volume(o.Result) - 1, 0.5 * (low + high).Count(c => c != '0') - 1e-6, 0.5 * (low + high).Count(c => c != '0') + 1e-6);
                }
        }

        [Theory]
        // below the middle of the wall that is not split a block lies on one side of it, above it another block on the other side: the wall faces both ways
        [InlineData("20000000", "00112222", "0")]
        [InlineData("00000011", "01111100", "6")]
        [InlineData("23333220", "00000002", "07")]
        // two such blocks of the same size: read as one surface they hold nothing
        [InlineData("00022200", "22200000", "3")]
        // the triangle on the axis is a patch of its own
        [InlineData("11111100", "00000011", "06")]
        [InlineData("22200000", "00011111", "03")]
        public void AWallThatFacesBothWays_IsRefused(string low, string high, string unsplit)
        {
            foreach (Similarity s in Similarity.All())
                for (int order = 0; order < 4; ++order) {
                    DMesh3 m = Sectors(new[] { low, high }, new[] { unsplit }, p => s.Apply(p), order, 0);
                    Assert.True(DoubledParts.Find(m, 0.45).Unclear, s.Name);
                    var o = new SolidBooleanPipeline(m, Sectors(new[] { "11110000", "00000000" }, new[] { "" }, p => s.Apply(p + new Vector3d(-20, 0, 0)), 0, 0), ExactMeshBoolean.Operations.Union);
                    Assert.False(o.Compute(), $"{s.Name}, order {order}");
                    Assert.Contains(o.Status, new[] { SolidBooleanPipeline.PipelineStatus.OpenInput, SolidBooleanPipeline.PipelineStatus.InconsistentOrientation });
                }
        }

        [Theory]
        [InlineData("10100000", "00200000", "23")]
        [InlineData("11330032", "12220022", "04")]
        [InlineData("22211211", "02211211", "35")]
        public void BlocksThatAreAllRead_AreNotUnclear(string low, string high, string unsplit)
        {
            // (the triangle on the axis is a patch without a wall there, and no block)
            for (int order = 0; order < 12; ++order)
                Assert.False(DoubledParts.Find(Sectors(new[] { low, high }, new[] { unsplit }, p => p, order, 0), 0.45).Unclear, $"order {order}");
            // a sheet on an edge of a block is no block either
            List<Vector3d[]> walls = Walls(new[] { new Vector3i(0, 0, 0) });
            walls.Add(new[] { new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), new Vector3d(-1, -1, 1), new Vector3d(-1, -1, 0) });
            DMesh3 m = File(walls, p => p, new Random(1), 0);
            Assert.Equal(1, DoubledParts.Find(m, 0.45).Volume, 12);
            Assert.False(DoubledParts.Find(m, 0.45).Unclear);
        }

        [Theory]
        // beside the wall that is not split the block is thinner on the upper level than the step to the point that is asked
        [InlineData("11000000", "10000000", 0.50001)]
        // or the gap before the wall is, on the lower one
        [InlineData("01111111", "00000001", 4)]
        public void AWallBesideAThinBlockOrGap_FacesOneWay(string low, string high, double volume)
        {
            DMesh3 far = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            for (int order = 0; order < 12; ++order) {
                // (the first sector is 1e-5 wide)
                DMesh3 m = Sectors(new[] { low, high }, new[] { "0" }, p => p.x == 1 && p.y == 1 ? new Vector3d(1, 1e-5, p.z) : p, order, 0);
                Assert.False(DoubledParts.Find(m, 0.45).Unclear);
                var o = new SolidBooleanPipeline(m, far, ExactMeshBoolean.Operations.Union);
                Assert.True(o.Compute(), $"order {order}: {o.Status}");
                Assert.InRange(Invariance.Volume(o.Result) - 1, volume - 1e-6, volume + 1e-6);
            }
        }

        [Theory]
        // the block of one sector above that ends at the middle of the wall has an opening of half its walls
        [InlineData("00001110", "11121111", "4", 5.5)]
        [InlineData("00111112", "00011110", "7", 5)]
        public void ABlockWithALargeOpening_IsMissing_AndTheReadingSaysSo(string low, string high, string unsplit, double volume)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Sectors(new[] { low, high }, new[] { unsplit }, p => s.Apply(p), 0, 0);
                DoubledParts found = DoubledParts.Find(m, 0.45);
                double scale = s.Apply(new Vector3d(0, 0, 1)).Distance(s.Apply(Vector3d.Zero));
                Assert.InRange(found.Volume / (scale * scale * scale), 1, volume - 0.4);
                Assert.True(found.Unclear, s.Name);
            }
            // (without a solid beside it a sheet with such a triangle is no sign of a missing one)
            var sheet = new DMesh3();
            foreach (Vector3d[] t in new[] { new[] { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 1, 0) }, new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0) },
                new[] { new Vector3d(1, 0, 0), new Vector3d(0, 0, 0), new Vector3d(0, -1, 0) } }) {
                sheet.AppendTriangle(sheet.AppendVertex(t[0]), sheet.AppendVertex(t[1]), sheet.AppendVertex(t[2]));
                sheet.AppendTriangle(sheet.AppendVertex(t[1]), sheet.AppendVertex(t[0]), sheet.AppendVertex(t[2]));
            }
            Assert.Null(DoubledParts.Find(sheet, 0.45));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]         // (only that triangle is there with both sides then, three times)
        [InlineData(false, true)]  // (the second cube is stored with both sides, and is read beside its walls, not beside that triangle)
        public void TouchingCubesStoredOnce_WithATJunction_StayAsTheyAre(bool edgeOnly, bool doubled = false)
        {
            // nothing is stored with both sides here but the wall between them and the triangle that closes the T-junction. Turned, that triangle has the area of the rounding
            DMesh3 far = new TrivialBox3Generator { Box = new Box3d(-20 * Vector3d.One, 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            int read = 0;
            foreach (int split in new[] { 1, 2, 4, 3, 5, 6, 7 })            // (1: the walls between them, 2 and 4: the other wall of a cube at that edge)
                foreach (double angle in new double[] { 0, 10, 30, 40, 50, 70 })
                    foreach (double h in new[] { 0.5, 0.3 }) {
                        var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle);
                        Vector3d s = new Vector3d(1, 0, 0), e = new Vector3d(1, 0, 1), mid = new Vector3d(1, 0, h);
                        var m = new DMesh3();
                        for (int cube = 0; cube < 2; ++cube)
                            for (int k = 0; k < 6; ++k) {
                                Vector3d p = new Vector3d(cube, edgeOnly ? -cube : 0, 0), u = Vector3d.Zero, v = Vector3d.Zero;
                                int axis = k / 2, side = k % 2, wall = axis == 0 && cube + side == 1 ? 1 : 2 << cube;
                                p[axis] += side;
                                u[(axis + 1) % 3] = v[(axis + 2) % 3] = 1;
                                Vector3d[] q = { p, p + u, p + u + v, p + v };
                                Action<Vector3d, Vector3d, Vector3d> add = (a, b, c) => {
                                    foreach (bool turned in doubled && cube == 1 ? new[] { false, true } : new[] { false })
                                        m.AppendTriangle(m.AppendVertex(turn * ((side == 1) != turned ? a : b)), m.AppendVertex(turn * ((side == 1) != turned ? b : a)), m.AppendVertex(turn * c));
                                };
                                for (int i = 0; i < 4; ++i) {
                                    Vector3d a = q[i], b = q[(i + 1) % 4], center = 0.5 * (q[0] + q[2]);
                                    if ((split & wall) != 0 && ((Same(a, s) && Same(b, e)) || (Same(a, e) && Same(b, s)))) {
                                        add(a, mid, center);
                                        add(mid, b, center);
                                        add(a, b, mid);
                                    } else
                                        add(a, b, center);
                                }
                            }
                        var o = new SolidBooleanPipeline(m, far, ExactMeshBoolean.Operations.Union);
                        bool ok = o.Compute();
                        // (at an edge only, the rounding can turn the space between the wall and that triangle inside out. That is refused unless RepairOnRefusal is set)
                        if (edgeOnly && o.Status == SolidBooleanPipeline.PipelineStatus.InsideOutInput)
                            continue;
                        ++read;
                        Assert.True(ok, $"split {split}, angle {angle}, h {h}: {o.Status}");
                        Assert.InRange(Invariance.Volume(o.Result) - 1, 2 - 1e-9, 2 + 1e-9);
                        Assert.False(o.Report.RepairVolumeNotConfirmed, $"split {split}, angle {angle}, h {h}");
                    }
            Assert.InRange(read, edgeOnly ? 50 : 84, 84);
        }

        [Theory]
        [InlineData(1, 9e-8)]
        [InlineData(1, 1e-8)]
        [InlineData(1, 2e7)]
        // the walls at y = 0 are split at 1/16 of their lower edge: the triangle from there to the far corner has that point between the others, 1/16 of the height off the line. So only the height
        // tells it from the triangle that closes the edge
        [InlineData(1, 3e-6, true)]
        [InlineData(1, 1e-5, true)]
        public void ThinLayersAndLongRods_KeepTheirWalls(double width, double height, bool split = false)
        {
            // the walls of the layers are as low, as a share of their length, as a triangle that closes a T-junction with corners in single precision
            var turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 40);
            foreach (int layers in new[] { 2, 3, 4 })
                foreach (bool turned in new[] { false, true }) {
                    var m = new DMesh3();
                    for (int i = 0; i < layers; ++i)
                        for (int k = 0; k < 6; ++k) {
                            // (layers above each other, rods beside each other)
                            Vector3d p = height < width ? new Vector3d(0, 0, i * height) : new Vector3d(i * width, 0, 0), u = Vector3d.Zero, v = Vector3d.Zero;
                            var size = new Vector3d(width, width, height);
                            int axis = k / 2;
                            p[axis] += (k % 2) * size[axis];
                            u[(axis + 1) % 3] = size[(axis + 1) % 3];
                            v[(axis + 2) % 3] = size[(axis + 2) % 3];
                            if (k % 2 == 0 && i > 0 && axis == (height < width ? 2 : 0))
                                continue;           // (the wall to the one before is there already)
                            var point = new Vector3d(width / 16, 0, p.z);
                            foreach (Vector3d[] t in split && k == 2 ? new[] { new[] { p, p + u, p + u + v }, new[] { p, p + u + v, point }, new[] { point, p + u + v, p + v }, new[] { p, point, p + v } }
                                : new[] { new[] { p, p + u, p + u + v }, new[] { p, p + u + v, p + v } })
                                foreach (int first in new[] { 0, 2 })
                                    m.AppendTriangle(m.AppendVertex(turned ? turn * t[first] : t[first]), m.AppendVertex(turned ? turn * t[1] : t[1]), m.AppendVertex(turned ? turn * t[2 - first] : t[2 - first]));
                        }
                    DoubledParts found = DoubledParts.Find(m, 0.45);
                    Assert.Equal(layers, found.Parts);
                    Assert.Equal(0, found.Open);
                    Assert.InRange(found.Volume / (layers * width * width * height), 1 - 1e-3, 1 + 1e-3);      // (the rods end at 2e7)
                }
        }

        [Fact]
        public void Join_AWallWhosePointIsOnTheEdge_HasNoOrder()
        {
            Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(6, 10, 14);
            foreach (Similarity s in Similarity.All())
                foreach (double t in new[] { 0.5, 0.3, 0.7, -0.4, 1.8 })
                    foreach (int at in new[] { 0, 1, 2 }) {
                        var around = new List<DoubledPartChambers.Wall> {
                            new DoubledPartChambers.Wall { Patch = 0, Third = s.Apply(new Vector3d(1, 0, 0)), Along = true },
                            new DoubledPartChambers.Wall { Patch = 1, Third = s.Apply(new Vector3d(0, 1, 0)), Along = true }
                        };
                        Assert.True(new DoubledPartChambers(3).Join(s.Apply(a), s.Apply(b), around));
                        around.Insert(at, new DoubledPartChambers.Wall { Patch = 2, Third = s.Apply(a + t * (b - a)), Along = true });
                        Assert.False(new DoubledPartChambers(3).Join(s.Apply(a), s.Apply(b), around));
                    }
        }

        [Fact]
        public void Join_AThinWall_IsStillOrdered()
        {
            // (its third corner is 1e-9 of its length off the edge: a direction, not rounding)
            foreach (double scale in new[] { 1e-20, 1, 1e20 }) {
                var chambers = new DoubledPartChambers(3);
                Vector3d a = Vector3d.Zero, b = scale * Vector3d.AxisZ;
                Func<double, double, double, Vector3d> at = (x, y, z) => scale * new Vector3d(x, y, z);
                Assert.True(chambers.Join(a, b, new List<DoubledPartChambers.Wall> {
                    new DoubledPartChambers.Wall { Patch = 0, Third = at(1, 0, 0), Along = true },
                    new DoubledPartChambers.Wall { Patch = 1, Third = at(0, 1, 0), Along = true },
                    new DoubledPartChambers.Wall { Patch = 2, Third = at(-1e-9, 0, 0.5), Along = true } }));
                // (each front faces the back of the wall before it: three chambers)
                Assert.Equal(3, chambers.Count);
            }
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+DoubledPartsFlatTrianglesTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class DoubledPartsFlatTrianglesTests
            {
                [Fact]
                public void ManyPointsOnOneLine_AreReadInAWalkAlongIt()
                {
                    // four walls at the z axis: two that go through, one that is split at all points and one at every second point. Triangles on the axis close them
                    const int n = 1024;
                    Vector3d at(double x, double y, int i) => new Vector3d(x, y, i / 1024.0);
                    Vector2d[] d = { new Vector2d(1, 0), new Vector2d(0, 1), new Vector2d(-1, 0), new Vector2d(0, -1) };
                    var m = new DMesh3();
                    Action<Vector3d, Vector3d, Vector3d> add = (a, b, c) => {
                        m.AppendTriangle(m.AppendVertex(a), m.AppendVertex(b), m.AppendVertex(c));
                        m.AppendTriangle(m.AppendVertex(b), m.AppendVertex(a), m.AppendVertex(c));
                    };
                    for (int s = 0; s < 4; ++s) {
                        Vector2d p = d[s], q = d[(s + 1) % 4];
                        foreach (int z in new[] { 0, n })
                            add(at(0, 0, z), at(p.x, p.y, z), at(q.x, q.y, z));
                        add(at(p.x, p.y, 0), at(q.x, q.y, 0), at(q.x, q.y, n));
                        add(at(p.x, p.y, 0), at(q.x, q.y, n), at(p.x, p.y, n));
                        add(at(0, 0, n), at(p.x, p.y, 0), at(p.x, p.y, n));
                        int step = s == 1 ? 1 : s == 2 ? 2 : n;
                        for (int i = 0; i < n; i += step) {
                            add(at(0, 0, i), at(0, 0, i + step), at(p.x, p.y, 0));
                            if (i > 0)
                                add(at(0, 0, 0), at(0, 0, i), at(0, 0, i + step));
                        }
                    }
                    var watch = System.Diagnostics.Stopwatch.StartNew();
                    DoubledParts found = DoubledParts.Find(m, 0.45);
                    Assert.True(watch.Elapsed.TotalSeconds < 3, watch.Elapsed.ToString());         // (0.1 s; half a minute when each edge was walked along by itself)
                    Assert.Equal(4, found.Parts);
                    Assert.InRange(found.Volume, 2 - 1e-9, 2 + 1e-9);
                }
            }
        }
    }
}
