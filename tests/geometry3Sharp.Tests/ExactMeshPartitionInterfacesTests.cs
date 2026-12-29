// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>The walls between the materials of an ExactMeshPartition: Interfaces, NeighborsOf and ExtractInterface.</summary>
    public class ExactMeshPartitionInterfacesTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            var lo = new Vector3d(x0, y0, z0); var hi = new Vector3d(x1, y1, z1);
            return new TrivialBox3Generator { Box = new Box3d(0.5 * (lo + hi), 0.5 * (hi - lo)) }.Generate().MakeDMesh();
        }

        // two overlapping cubes, a block that touches the first with a whole face, and a small cube inside the first
        static DMesh3[] KnownScene() => new[] { Box(0, 0, 0, 2, 2, 2), Box(1, 1, 1, 3, 3, 3), Box(-2, 0, 0, 0, 2, 2), Box(0.25, 0.25, 0.25, 0.75, 0.75, 0.75) };

        // boxes and a ball in general position: walls that end at third materials, on slanted planes
        static DMesh3[] MixedScene()
        {
            var ball = new Sphere3Generator_NormalizedCube { Radius = 1.1, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 turned = Box(-1.2, -0.7, -0.9, 0.9, 1.3, 0.6), other = Box(0.1, -1.1, -0.4, 1.7, 0.5, 1.5);
            Turn(turned, 1, 2, 3, 4);
            Turn(ball, 1, 0, 2, 3);
            Turn(other, 2, -1, 1, 4);
            return new[] { turned, ball, other };
        }

        static void Turn(DMesh3 mesh, int x, int y, int z, int w)
        {
            var q = new Quaterniond(x, y, z, w);
            q.Normalize();
            MeshTransforms.Rotate(mesh, Vector3d.Zero, q);
        }

        // the triangle a, b, c (counterclockwise from above), one unit high
        static DMesh3 Wedge(Vector3d a, Vector3d b, Vector3d c)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { a, b, c, a + Vector3d.AxisZ, b + Vector3d.AxisZ, c + Vector3d.AxisZ }) m.AppendVertex(v);
            foreach (var (i, j, k) in new[] { (0, 2, 1), (3, 4, 5), (0, 1, 4), (0, 4, 3), (1, 2, 5), (1, 5, 4), (2, 0, 3), (2, 3, 5) }) m.AppendTriangle(i, j, k);
            return m;
        }

        static ExactMeshPartition Run(DMesh3[] inputs, PartitionMaterialRule rule)
        {
            var p = new ExactMeshPartition(inputs) { Rule = rule };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            return p;
        }

        static double Area(DMesh3 m) => m.TriangleIndices().Sum(t => m.GetTriArea(t));

        static List<(Vector3d, Vector3d, Vector3d)> Triangles(DMesh3 m)
        {
            var list = new List<(Vector3d, Vector3d, Vector3d)>();
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                m.GetTriVertices(t, ref a, ref b, ref c);
                // the smallest corner first, the direction kept
                list.Add(a.CompareTo(b) < 0 && a.CompareTo(c) < 0 ? (a, b, c) : (b.CompareTo(c) < 0 ? (b, c, a) : (c, a, b)));
            }
            list.Sort((s, t) => { int k = s.Item1.CompareTo(t.Item1); if (k == 0) k = s.Item2.CompareTo(t.Item2); return k != 0 ? k : s.Item3.CompareTo(t.Item3); });
            return list;
        }

        [Fact]
        public void KnownAreasAndNeighbors()
        {
            ExactMeshPartition p = Run(KnownScene(), PartitionMaterialRule.HighestIndexWins);
            var expected = new (int, int, double)[] { (1, 0, 17), (2, 0, 21), (2, 1, 3), (3, 0, 20), (3, 1, 4), (4, 1, 1.5) };
            MaterialInterface[] walls = p.Interfaces();
            Assert.Equal(expected.Select(e => (e.Item1, e.Item2)), walls.Select(w => (w.Material, w.Other)));
            for (int i = 0; i < walls.Length; ++i)
                Assert.Equal(expected[i].Item3, walls[i].Area, 12);
            Assert.Equal(p.Complex.TriangleCount, walls.Sum(w => w.TriangleCount));
            Assert.Equal(new[] { 2, 3, 4 }, p.NeighborsOf(1));
            Assert.Equal(new[] { 1 }, p.NeighborsOf(2));
            Assert.Equal(new[] { 1 }, p.NeighborsOf(3));
            Assert.Equal(new[] { 1 }, p.NeighborsOf(4));
            Assert.Equal(new[] { 1, 2, 3 }, p.NeighborsOf(0));
        }

        [Fact]
        public void WallPointsFromTheFirstMaterialToTheOther()
        {
            ExactMeshPartition p = Run(KnownScene(), PartitionMaterialRule.HighestIndexWins);
            // the block (3) lies on the side -x of the first cube (1), their wall is x = 0
            foreach (var (from, to, sign) in new[] { (3, 1, 1.0), (1, 3, -1.0) }) {
                DMesh3 wall = p.ExtractInterface(from, to);
                Assert.True(wall.TriangleCount > 0 && wall.CheckValidity(eFailMode: FailMode.ReturnOnly));
                foreach (int t in wall.TriangleIndices()) {
                    Assert.Equal(sign, wall.GetTriNormal(t).x, 12);
                    Assert.Equal(0.0, wall.GetTriCentroid(t).x);
                }
                Assert.False(wall.IsClosed());
                Assert.Single(new MeshBoundaryLoops(wall).Loops);
            }
            // from the outside into the first cube: inward normals
            Assert.True(p.ExtractInterface(0, 1).TriangleIndices().Count() > 0);
            DMesh3 inner = p.ExtractInterface(1, 4);
            Assert.True(inner.IsClosed());
            Assert.Equal(-0.125, MeshMeasurements.VolumeArea(inner, inner.TriangleIndices(), inner.GetVertex).x, 12);
        }

        [Theory]
        [InlineData(PartitionMaterialRule.LowestIndexWins)]
        [InlineData(PartitionMaterialRule.HighestIndexWins)]
        [InlineData(PartitionMaterialRule.ExactOccupancyMask)]
        public void TheWallsOfAMaterialAreItsSurface(PartitionMaterialRule rule)
        {
            ExactMeshPartition p = Run(MixedScene(), rule);
            MaterialInterface[] walls = p.Interfaces();
            Assert.Contains(walls, w => w.Other > 0);
            foreach (int m in p.MaterialIds) {
                DMesh3 solid = p.ExtractMaterial(m);
                var pieces = new DMesh3();
                foreach (int other in p.NeighborsOf(m).Prepend(0)) {
                    DMesh3 wall = p.ExtractInterface(m, other), back = p.ExtractInterface(other, m);
                    MaterialInterface[] entry = walls.Where(w => w.Material == Math.Max(m, other) && w.Other == Math.Min(m, other)).ToArray();
                    if (other == 0 && entry.Length == 0) { Assert.Equal(0, wall.TriangleCount); continue; }
                    Assert.Single(entry);
                    Assert.Equal(entry[0].TriangleCount, wall.TriangleCount);
                    Assert.True(Math.Abs(entry[0].Area - Area(wall)) <= 1e-12 * entry[0].Area);
                    back.ReverseOrientation();
                    Assert.Equal(Triangles(wall), Triangles(back));
                    MeshEditor.Append(pieces, wall);
                }
                // bit for bit the triangles of the closed mesh, turned the same way
                Assert.Equal(Triangles(solid), Triangles(pieces));
            }
        }

        [Fact]
        public void ContactsAlongAnEdgeOrAtACornerAreNoWalls()
        {
            ExactMeshPartition p = Run(new[] { Box(0, 0, 0, 1, 1, 1), Box(1, 1, 0, 2, 2, 1), Box(2, 2, 1, 3, 3, 2) }, PartitionMaterialRule.LowestIndexWins);
            Assert.Equal(new[] { (1, 0), (2, 0), (3, 0) }, p.Interfaces().Select(w => (w.Material, w.Other)));
            Assert.All(p.Interfaces(), w => Assert.Equal(6.0, w.Area, 12));
            Assert.Empty(p.NeighborsOf(1));
            Assert.Equal(0, p.ExtractInterface(1, 2).TriangleCount);
        }

        [Fact]
        public void AWallThatTouchesItselfIsSeparatedThere()
        {
            // two cubes of one material that share an edge, inside a block of another
            DMesh3 cubes = Box(0, 0, 0, 1, 1, 1);
            MeshEditor.Append(cubes, Box(1, 1, 0, 2, 2, 1));
            ExactMeshPartition p = Run(new[] { cubes, Box(-1, -1, -1, 3, 3, 2) }, PartitionMaterialRule.LowestIndexWins);
            DMesh3 wall = p.ExtractInterface(1, 2);
            Assert.True(wall.IsClosed() && wall.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.All(wall.VertexIndices(), v => Assert.False(wall.IsBowtieVertex(v)));
            Assert.Equal(12.0, Area(wall), 12);
            Assert.Equal(12.0, p.Interfaces().Single(w => w.Material == 2 && w.Other == 1).Area, 12);
        }

        [Fact]
        public void ThreeSheetsOfOneWallAtAnEdge()
        {
            // around the z axis: material 1, 2, 1, 2 in the quadrants, half of the last one is material 3. Three sheets of the wall 1|2 end at the axis: two of
            // them go on into each other, one ends there
            DMesh3 ones = Box(0, 0, 0, 1, 1, 1), twos = Box(-1, 0, 0, 0, 1, 1);
            MeshEditor.Append(ones, Box(-1, -1, 0, 0, 0, 1));
            MeshEditor.Append(twos, Box(0, -1, 0, 1, 0, 1));
            DMesh3 wedge = Wedge(Vector3d.Zero, new Vector3d(1, -1, 0), new Vector3d(1, 0, 0));
            ExactMeshPartition p = Run(new[] { ones, twos, wedge }, PartitionMaterialRule.HighestIndexWins);
            DMesh3 wall = p.ExtractInterface(1, 2);
            Assert.True(wall.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.All(wall.VertexIndices(), v => Assert.False(wall.IsBowtieVertex(v)));
            Assert.Equal(3.0, Area(wall), 12);
            Assert.Equal(2, MeshConnectedComponents.Separate(wall).Count());
            Assert.Equal(new[] { (1, 0), (2, 0), (2, 1), (3, 0), (3, 1), (3, 2) }, p.Interfaces().Select(w => (w.Material, w.Other)));
            Assert.Equal(Math.Sqrt(2), p.Interfaces().Single(w => w.Material == 3 && w.Other == 2).Area, 12);
        }

        // every wall of every pair: a valid mesh without bowties that has the area of the wall
        static void CheckWalls(ExactMeshPartition p)
        {
            foreach (MaterialInterface w in p.Interfaces())
                foreach (var (from, to) in new[] { (w.Material, w.Other), (w.Other, w.Material) }) {
                    DMesh3 wall = p.ExtractInterface(from, to);
                    Assert.True(wall.CheckValidity(eFailMode: FailMode.ReturnOnly), $"{from} to {to}");
                    Assert.All(wall.VertexIndices(), v => Assert.False(wall.IsBowtieVertex(v)));
                    Assert.True(Math.Abs(Area(wall) - w.Area) <= 1e-12 * w.Area, $"{from} to {to}: {Area(wall)} for {w.Area}");
                }
        }

        [Fact]
        public void ASheetThatEndsWhereTwoOthersGoOn()
        {
            // two cubes of material 1 that meet at a corner and one of material 2 beside both, turned. At one edge three sheets of the wall 0|1 meet, two go
            // on into each other, and the wall runs around both ends of the edge: the third had the same two corners there
            DMesh3 ones = Box(0, 0, 1, 1, 1, 2), two = Box(0, 1, 1, 1, 2, 2);
            MeshEditor.Append(ones, Box(1, 1, 1, 2, 2, 2));
            Turn(ones, 1, 2, 3, 4);
            Turn(two, 1, 2, 3, 4);
            CheckWalls(Run(new[] { ones, two }, PartitionMaterialRule.LowestIndexWins));
        }

        [Fact]
        public void WallsOfRandomCellsAreValid()
        {
            // cubes of a grid with random materials, on the grid and turned: many edges with three and four sheets
            for (int seed = 0; seed < 20; ++seed) {
                var random = new Random(seed);
                var inputs = new[] { new DMesh3(), new DMesh3(), new DMesh3() };
                for (int i = 0; i < 27; ++i)
                    if (random.Next(4) > 0) {
                        int x = i % 3, y = i / 3 % 3, z = i / 9;
                        MeshEditor.Append(inputs[random.Next(3)], Box(x, y, z, x + 1, y + 1, z + 1));
                    }
                if (seed % 2 == 1)
                    foreach (DMesh3 m in inputs) Turn(m, 1, 2, 3, 1 + seed);
                CheckWalls(Run(inputs, PartitionMaterialRule.LowestIndexWins));
            }
        }

        // corners around the z axis
        static readonly (int, int)[] Ring = { (2, 0), (2, 2), (0, 2), (-2, 2), (-2, 0), (-2, -2), (0, -2), (2, -2) };

        // wedges around the z axis in three layers: the material (1 to 3, or 0) of each, from below
        static DMesh3[] Wedges(int[] material)
        {
            var inputs = new[] { new DMesh3(), new DMesh3(), new DMesh3() };
            int n = material.Length / 3;
            for (int i = 0; i < material.Length; ++i) {
                if (material[i] == 0) continue;
                int z = i / n;
                var (x0, y0) = Ring[i % n * 8 / n]; var (x1, y1) = Ring[(i + 1) % n * 8 / n];
                MeshEditor.Append(inputs[material[i] - 1], Wedge(new Vector3d(0, 0, z), new Vector3d(x0, y0, z), new Vector3d(x1, y1, z)));
            }
            return inputs.Where(m => m.TriangleCount > 0).ToArray();
        }

        [Fact]
        public void AWallThatGoesOnIsNotCut()
        {
            // around the axis the sheets of the wall 1|2 do not alternate in their direction: two of them are between two others that belong together
            int[] material = Enumerable.Repeat(1, 8).Concat(new[] { 1, 2, 3, 1, 2, 1, 3, 2 }).Concat(Enumerable.Repeat(1, 8)).ToArray();
            ExactMeshPartition p = Run(Wedges(material), PartitionMaterialRule.LowestIndexWins);
            CheckWalls(p);
            foreach (DMesh3 wall in new[] { p.ExtractInterface(1, 2), p.ExtractInterface(2, 1) }) {
                Assert.Equal(p.Interfaces().Single(w => w.Material == 2 && w.Other == 1).TriangleCount, wall.TriangleCount);
                Assert.Equal(14, wall.BoundaryEdgeIndices().Count());
            }
        }

        [Fact]
        public void SheetsAroundAnEdgeAreJoinedLikeBrackets()
        {
            // up to 12 sheets around the z axis, each running up or down there. From below (the solid is on the side the angle comes from) a sheet that runs up
            // closes what the last open one that runs down has opened, also past those joined already
            int deepest = 0;
            for (int seed = 0; seed < 2000; ++seed) {
                var random = new Random(seed);
                int n = 3 + random.Next(10);
                double[] angle = Enumerable.Range(0, n).Select(_ => 2 * Math.PI * random.NextDouble()).ToArray();
                bool[] up = Enumerable.Range(0, n).Select(_ => random.Next(2) == 0).ToArray();

                var corners = new NTMesh3();
                int u = corners.AppendVertex(Vector3d.Zero), v = corners.AppendVertex(Vector3d.AxisZ);
                var tris = new List<Index3i>();
                for (int i = 0; i < n; ++i) {
                    double r = 0.5 + random.NextDouble();
                    int w = corners.AppendVertex(new Vector3d(r * Math.Cos(angle[i]), r * Math.Sin(angle[i]), random.NextDouble()));
                    tris.Add(up[i] ? new Index3i(u, v, w) : new Index3i(v, u, w));
                }

                int[] order = Enumerable.Range(0, n).OrderBy(i => angle[i]).ToArray();
                var expected = new SortedSet<(int, int)>();
                var open = new Stack<int>();
                var closed = new HashSet<int>();
                for (int k = 0; k < 2 * n; ++k) {
                    int i = order[k % n];
                    if (!up[i]) {
                        if (k < n) open.Push(i);
                    } else if (open.Count > 0 && closed.Add(i)) {
                        deepest = Math.Max(deepest, open.Count);
                        expected.Add((i, open.Pop()));
                    }
                }

                var pairs = new List<Index2i>();
                int[] slots = Enumerable.Range(0, 3 * n).ToArray();
                ExactMeshPartition.pair_nonmanifold_rounded_edge(corners, tris, Enumerable.Range(0, n).ToList(), u, v, slots, pairs, false);
                Assert.Equal(expected, new SortedSet<(int, int)>(pairs.Select(p => (p.a, p.b))));
                Assert.Equal(expected.Count, pairs.Count);
            }
            Assert.True(deepest > 4);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(3)]
        public void SheetsAroundAnEdge_RoundedAndExactPointsGiveTheSamePairs(int extent)
        {
            // integer corners close to the edge: many sheets at one angle, opposite each other, or flat on the edge itself. The judge sorts by the angle in doubles
            // (two different angles are far apart here); sheets at one angle go by their place in the triangle list
            int joined = 0, sameAngle = 0, flat = 0, opposite = 0;
            for (int seed = 0; seed < 3000; ++seed) {
                var random = new Random(seed);
                Vector3d Corner() => new Vector3d(random.Next(-extent, extent + 1), random.Next(-extent, extent + 1), random.Next(-extent, extent + 1));
                Vector3d pu = Corner(), pv = Corner();
                if (pu.x > pv.x || pu.x == pv.x && (pu.y > pv.y || pu.y == pv.y && pu.z >= pv.z)) continue;      // u -> v is the direction of both the coordinates and the ids
                int n = 2 + random.Next(9);
                var pos = new List<Vector3d> { pu, pv };
                var tris = new List<Index3i>();
                var up = new bool[n];
                for (int i = 0; i < n; ++i) {
                    pos.Add(Corner());
                    up[i] = random.Next(2) == 0;
                    int a = up[i] ? 0 : 1, b = 1 - a, c = i + 2;
                    tris.Add(random.Next(3) switch { 0 => new Index3i(a, b, c), 1 => new Index3i(b, c, a), _ => new Index3i(c, a, b) });
                }

                Vector3d axis = (pv - pu).Normalized;
                Vector3d[] away = Enumerable.Range(0, n).Select(i => pos[i + 2] - pu - axis * axis.Dot(pos[i + 2] - pu)).ToArray();
                // the sheets in any order; the angles start at the first one that is not flat on the edge, and the flat ones lie there
                List<int> list = Enumerable.Range(0, n).OrderBy(_ => random.Next()).ToList();
                int first = list.FindIndex(i => away[i].Length > 1e-9);
                Vector3d x = first < 0 ? Vector3d.AxisX : away[list[first]].Normalized, y = axis.Cross(x);
                double[] angle = away.Select(d => {
                    if (d.Length <= 1e-9) return 0;
                    double t = Math.Atan2(d.Dot(y), d.Dot(x));
                    return Math.Abs(t) < 1e-9 ? 0 : Math.Round(t < 0 ? t + 2 * Math.PI : t, 9);
                }).ToArray();
                flat += away.Count(d => d.Length <= 1e-9);
                sameAngle += n - angle.Distinct().Count();
                opposite += angle.Count(t => t == Math.Round(Math.PI, 9));

                int[] order = Enumerable.Range(0, n).OrderBy(i => angle[i]).ThenBy(i => i).ToArray();
                var expected = new List<Index2i>();
                for (int k = 0; k < n; ++k) {
                    int before = order[(k - 1 + n) % n];
                    if (up[order[k]] && !up[before]) expected.Add(new Index2i(order[k], before));
                }
                joined += expected.Count;

                var corners = new NTMesh3();
                foreach (Vector3d p in pos) corners.AppendVertex(p);
                // (a pair of another edge is in the list already: it is not joined again here)
                var other = new Index2i(n - 1, 0);
                var rounded = new List<Index2i> { other };
                int[] slots = Enumerable.Range(0, 3 * n).ToArray();
                ExactMeshPartition.pair_nonmanifold_rounded_edge(corners, tris, list, 1, 0, slots, rounded, true);
                Assert.Equal(expected.Prepend(other), rounded);
                Assert.Equal(3 * n - 2 * expected.Count, slots.Where((p, i) => p == i).Count());

                var shell = new List<Index2i>();
                int[] parts = Enumerable.Range(0, n).ToArray();
                ExactMeshPartition.pair_nonmanifold_shell_edge(pos.ToArray(), tris, list, 0, 1, parts, shell);
                Assert.Equal(expected, shell);
                Assert.Equal(n - expected.Count, parts.Where((p, i) => p == i).Count());

                // the same points with weights other than 1
                ExactPoint3[] exact = pos.Select(p => {
                    int w = 1 + random.Next(4);
                    return ExactPoint3.CreateUnreduced(new BigInteger(p.x) * w, new BigInteger(p.y) * w, new BigInteger(p.z) * w, w);
                }).ToArray();
                var onExact = new List<Index2i>();
                var fans = new ExactMeshPartition.ExactComplexFans(exact, tris, new int[n], new List<Index2i>());
                ExactMeshPartition.pair_nonmanifold_exact_edge(fans, tris, list, 1, 0, onExact);
                Assert.Equal(expected, onExact);
            }
            Assert.True(joined > 1000 && sameAngle > 300 && flat > 50 && opposite > 50, $"{joined} {sameAngle} {flat} {opposite}");
        }

        // the rounded edge runs by the coordinates of its ends where their ids say the opposite, and by the order given where the ends coincide
        [Theory]
        [InlineData(1, 0, 1, 1, 0)]
        [InlineData(1, 2, 0, 1, 0)]
        [InlineData(0, 0, 1, 2, 1)]
        public void SheetsAroundAnEdge_RoundedEdgeRunsByItsCoordinates(double height, double lastY, double lastSide, int sheet, int partner)
        {
            var pos = new[] { new Vector3d(0, 0, height), Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, new Vector3d(-lastSide, lastY, 0) };
            var tris = new List<Index3i> { new Index3i(0, 1, 2), new Index3i(1, 0, 3), new Index3i(0, 1, 4) };
            var corners = new NTMesh3();
            foreach (Vector3d p in pos) corners.AppendVertex(p);
            var list = new List<int> { 0, 1, 2 };
            var expected = new List<Index2i> { new Index2i(sheet, partner) };

            var rounded = new List<Index2i>();
            ExactMeshPartition.pair_nonmanifold_rounded_edge(corners, tris, list, 0, 1, Enumerable.Range(0, 9).ToArray(), rounded, true);
            Assert.Equal(expected, rounded);
            var shell = new List<Index2i>();
            ExactMeshPartition.pair_nonmanifold_shell_edge(pos, tris, list, 0, 1, new[] { 0, 1, 2 }, shell);
            Assert.Equal(expected, shell);
        }

        [Fact]
        public void RandomOpenTriangleListsGiveValidMeshes()
        {
            // random triangles on a few corners: many edges where sheets end beside others that go on. In the last three two sheets end at one edge and only
            // the second has the corners of a pair
            foreach (int seed in Enumerable.Range(0, 2000).Concat(new[] { 16643, 25425, 37731 })) {
                var random = new Random(seed);
                var corners = new NTMesh3();
                int nv = 5 + random.Next(4);
                for (int i = 0; i < nv; ++i)
                    corners.AppendVertex(new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()));

                var seen = new HashSet<(int, int, int)>();
                var tris = new List<Index3i>();
                int nt = 6 + random.Next(14);
                for (int i = 0; i < nt; ++i) {
                    int a = random.Next(nv), b = random.Next(nv), c = random.Next(nv);
                    if (a == b || b == c || c == a) continue;
                    int[] sorted = { a, b, c };
                    Array.Sort(sorted);
                    if (seen.Add((sorted[0], sorted[1], sorted[2]))) tris.Add(new Index3i(a, b, c));
                }

                DMesh3 mesh = ExactMeshPartition.build_manifold(corners, tris);
                double area = tris.Sum(t => MathUtil.Area(corners.GetVertex(t.a), corners.GetVertex(t.b), corners.GetVertex(t.c)));
                Assert.True(mesh.CheckValidity(eFailMode: FailMode.ReturnOnly), $"seed {seed}");
                Assert.All(mesh.VertexIndices(), v => Assert.False(mesh.IsBowtieVertex(v), $"seed {seed}"));
                Assert.True(Math.Abs(Area(mesh) - area) <= 1e-9 * area, $"seed {seed}: {Area(mesh)} for {area}");
            }
        }

        [Fact]
        public void WallsOfRandomWedgesAreValid()
        {
            // edges with up to eight sheets, also several that end there; in half of the scenes one material above and below, so that the walls run around both ends
            // (in 52 and 1754 two sheets end at one edge)
            foreach (int seed in Enumerable.Range(0, 60).Append(1754)) {
                var random = new Random(seed);
                int n = 4 + seed % 5;
                int[] material = Enumerable.Range(0, 3 * n).Select(i => seed % 4 < 2 && i / n != 1 && random.Next(8) > 0 ? 1 : random.Next(4)).ToArray();
                DMesh3[] inputs = Wedges(material);
                if (inputs.Length > 1)
                    CheckWalls(Run(inputs, PartitionMaterialRule.LowestIndexWins));
            }
        }

        [Fact]
        public void MaterialsStayClosedWhenTheRoundingIsNotClean()
        {
            // two tetrahedra so far out that the rounding turns sheets past each other at an edge: marked, but the materials are closed
            double far = Math.Pow(2, 52);
            DMesh3 Tetrahedron(params int[] x)
            {
                var m = new DMesh3();
                for (int i = 0; i < 12; i += 3) m.AppendVertex(new Vector3d(far + x[i], far + x[i + 1], far + x[i + 2]));
                Vector3d a = m.GetVertex(1) - m.GetVertex(0), b = m.GetVertex(2) - m.GetVertex(0), c = m.GetVertex(3) - m.GetVertex(0);
                bool even = a.Cross(b).Dot(c) > 0;
                foreach (var (i, j, k) in new[] { (0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3) }) m.AppendTriangle(i, even ? j : k, even ? k : j);
                return m;
            }
            var p = new ExactMeshPartition(new[] { Tetrahedron(0, 0, 1, 0, 2, 2, 1, 1, 0, 1, 2, 1), Tetrahedron(0, 2, 0, 1, 1, 1, 0, 2, 1, 1, 2, 2) }) { SafeRounding = false };
            Assert.True(p.Compute(), p.Error);
            Assert.False(p.RoundingClean);
            foreach (int m in p.MaterialIds) {
                DMesh3 solid = p.ExtractMaterial(m);
                Assert.True(solid.IsClosed() && solid.CheckValidity(eFailMode: FailMode.ReturnOnly), $"material {m}");
            }
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void AreasScaleWithTheInput(string name)
        {
            Similarity sim = Similarity.ByName(name);
            MaterialInterface[] reference = Run(MixedScene(), PartitionMaterialRule.ExactOccupancyMask).Interfaces();
            DMesh3[] moved = MixedScene();
            foreach (DMesh3 m in moved)
                foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
            MaterialInterface[] walls = Run(moved, PartitionMaterialRule.ExactOccupancyMask).Interfaces();
            Assert.Equal(reference.Select(w => (w.Material, w.Other)), walls.Select(w => (w.Material, w.Other)));
            double total = reference.Sum(w => w.Area);
            for (int i = 0; i < walls.Length; ++i) {
                double area = walls[i].Area / (sim.Scale * sim.Scale);
                if (sim.IsExact) Assert.Equal(reference[i].Area, area);
                else Assert.True(Math.Abs(reference[i].Area - area) <= 1e-9 * total + 100 * sim.Resolution(3) * 3, $"{walls[i].Material}, {walls[i].Other}: {area} for {reference[i].Area}");
            }
        }

        [Fact]
        public void TinyCoordinatesKeepTheirAreas()
        {
            double s = Math.Pow(2, -190);
            MaterialInterface[] walls = Run(new[] { Box(0, 0, 0, s, s, s), Box(s, 0, 0, 2 * s, s, s) }, PartitionMaterialRule.LowestIndexWins).Interfaces();
            Assert.Equal(new[] { 5 * s * s, 5 * s * s, s * s }, walls.Select(w => w.Area));
        }

        [Fact]
        public void EmptyWithoutAResultAndTheSameAfterASecondCompute()
        {
            var p = new ExactMeshPartition(KnownScene());
            Assert.Empty(p.Interfaces());
            Assert.Empty(p.NeighborsOf(1));
            Assert.Equal(0, p.ExtractInterface(1, 0).TriangleCount);
            Assert.True(p.Compute());
            MaterialInterface[] first = p.Interfaces();
            Assert.Empty(p.NeighborsOf(99));
            Assert.Empty(p.NeighborsOf(-1));
            Assert.Equal(0, p.ExtractInterface(1, 1).TriangleCount);
            Assert.Equal(0, p.ExtractInterface(0, 0).TriangleCount);
            Assert.Equal(0, p.ExtractInterface(1, 99).TriangleCount);
            Assert.True(p.Compute());
            Assert.Equal(first, p.Interfaces());
            p.MaxPieces = 1;
            Assert.False(p.Compute());
            Assert.Empty(p.Interfaces());
        }
    }
}
