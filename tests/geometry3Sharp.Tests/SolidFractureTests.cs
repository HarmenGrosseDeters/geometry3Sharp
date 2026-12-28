using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class SolidFractureTests
    {
        readonly ITestOutputHelper output;
        public SolidFractureTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(Vector3d center, double half)
        {
            var gen = new TrivialBox3Generator { Box = new Box3d(center, new Vector3d(half, half, half)) };
            gen.Generate();
            return gen.MakeDMesh();
        }

        // a closed upright cylinder, radius 1, height 4, with 2 * slices * (rings + 1) triangles
        static DMesh3 Pillar(int slices, int rings)
        {
            var mesh = new DMesh3();
            for (int r = 0; r <= rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    double a = 2 * Math.PI * s / slices;
                    mesh.AppendVertex(new Vector3d(Math.Cos(a), 4.0 * r / rings, Math.Sin(a)));
                }
            }
            int bottom = mesh.AppendVertex(new Vector3d(0, 0, 0)), top = mesh.AppendVertex(new Vector3d(0, 4, 0));
            for (int r = 0; r < rings; ++r) {
                for (int s = 0; s < slices; ++s) {
                    int a = r * slices + s, b = r * slices + (s + 1) % slices, c = a + slices, d = b + slices;
                    mesh.AppendTriangle(a, c, d);
                    mesh.AppendTriangle(a, d, b);
                }
            }
            for (int s = 0; s < slices; ++s) {
                int t = (s + 1) % slices;
                mesh.AppendTriangle(bottom, s, t);
                mesh.AppendTriangle(top, rings * slices + t, rings * slices + s);
            }
            return mesh;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static double NearestSqr(DMeshAABBTree3 tree, Vector3d q)
        {
            tree.FindNearestTriangle(q, out double d);
            return d;
        }

        // tolerance: relative volume and surface distance; a rounding repair may move vertices by 1e-5 of the diagonal
        static void CheckPieces(DMesh3 solid, SolidFracture f, double surface = 1e-7, double volume = 1e-9)
        {
            Assert.True(f.Status == SolidFractureStatus.Success, f.Status + " " + f.Error);
            double total = Volume(solid);
            var faces = new Dictionary<string, int>();
            var tree = new DMeshAABBTree3(solid, true);
            double diag = solid.GetBounds().DiagonalLength;
            static string Key(Vector3d a, Vector3d b, Vector3d c)
            {
                string[] v = { a.ToString("R"), b.ToString("R"), c.ToString("R") };
                int first = 0;
                for (int i = 1; i < 3; ++i)
                    if (string.CompareOrdinal(v[i], v[first]) < 0) first = i;
                return v[first] + "|" + v[(first + 1) % 3] + "|" + v[(first + 2) % 3];
            }
            foreach (var p in f.Pieces) {
                Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Mesh) ?? "");
                Assert.True(p.Volume > 0);
                foreach (int tid in p.Mesh.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    p.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    faces.Add(Key(a, b, c), p.Mesh.GetTriangleGroup(tid));
                }
            }
            foreach (var p in f.Pieces) {
                foreach (int tid in p.Mesh.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    p.Mesh.GetTriVertices(tid, ref a, ref b, ref c);
                    if (p.Mesh.GetTriangleGroup(tid) == f.InteriorGroup) {
                        Assert.True(faces.ContainsKey(Key(a, c, b)), "inner triangle without its twin");
                    } else {
                        Assert.False(faces.ContainsKey(Key(a, c, b)), "a common triangle with a surface group");
                        Vector3d q = p.Mesh.GetTriCentroid(tid);
                        Assert.True(Math.Sqrt(NearestSqr(tree, q)) <= surface * diag, "outer triangle off the surface");
                    }
                }
            }
            Assert.True(Math.Abs(f.Pieces.Sum(p => p.Volume) - total) <= volume * total, "volume off by " + (f.Pieces.Sum(p => p.Volume) - total) / total + " moved " + f.SeedsMoved);
            foreach (var c in f.Contacts) {
                var op = new ExactMeshBoolean(f.Pieces[c.PieceA].Mesh, f.Pieces[c.PieceB].Mesh, ExactMeshBoolean.Operations.Intersection);
                Assert.True(op.Compute(), op.Error);
                Assert.True(op.Result.TriangleCount == 0 || Math.Abs(Volume(op.Result)) <= 1e-12 * total, "pieces overlap");
            }
        }

        static SolidFracture Run(DMesh3 solid, IReadOnlyList<Vector3d> seeds, double minPiece = 0.01)
        {
            var f = new SolidFracture(solid, seeds) { MinPieceFraction = minPiece };
            f.Compute();
            return f;
        }

        // every point of a piece's inside is nearer to the piece's seed than to any other one
        static void CheckNearestSeed(SolidFracture f)
        {
            Assert.True(f.Status == SolidFractureStatus.Success, f.Status + " " + f.Error);
            var trees = f.Pieces.Select(p => new DMeshAABBTree3(p.Mesh, true)).ToList();
            AxisAlignedBox3d box = f.Solid.GetBounds();
            var random = new Random(11);
            for (int n = 0; n < 400; ++n) {
                var q = new Vector3d(box.Min.x + random.NextDouble() * box.Width, box.Min.y + random.NextDouble() * box.Height,
                    box.Min.z + random.NextDouble() * box.Depth);
                var d = f.Seeds.Select(s => s.Distance(q)).ToList();
                double nearest = d.Min();
                for (int i = 0; i < trees.Count; ++i) {
                    if (trees[i].WindingNumber(q) > 0.5)
                        Assert.True(d[f.Pieces[i].SeedIndex] <= nearest + 1e-9, $"{q} is in a piece of a farther seed");
                }
            }
        }

        static List<Vector3d> RotatedGrid(int nx, int ny, int nz, double step, double aDegrees, double bDegrees)
        {
            double a = aDegrees * MathUtil.Deg2Rad, b = bDegrees * MathUtil.Deg2Rad;
            double c = Math.Cos(a), s = Math.Sin(a), c2 = Math.Cos(b), s2 = Math.Sin(b);
            var seeds = new List<Vector3d>();
            for (int x = 0; x < nx; ++x)
                for (int y = 0; y < ny; ++y)
                    for (int z = 0; z < nz; ++z) {
                        double X = step * (x - (nx - 1) / 2.0), Y = step * (y - (ny - 1) / 2.0), Z = step * (z - (nz - 1) / 2.0);
                        double Y1 = s * X + c * Y;
                        seeds.Add(new Vector3d(c * X - s * Y, c2 * Y1 - s2 * Z, s2 * Y1 + c2 * Z));
                    }
            return seeds;
        }

        // seeds on common spheres with rounding noise: the circumcentres of the flat tetrahedra must be exact
        [Theory]
        [InlineData(2, 2, 3, 5, 10)]
        [InlineData(3, 3, 3, 20, 35)]
        [InlineData(4, 4, 4, 40, 15)]
        public void RotatedGridSeeds_GiveTheSeedsCells(int nx, int ny, int nz, double a, double b)
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, RotatedGrid(nx, ny, nz, 0.9 / Math.Max(nz, 3), a, b), 0);
            CheckPieces(box, f);
            CheckNearestSeed(f);
            Assert.False(f.Joined);
        }

        [Theory]
        [InlineData(1e4)]
        [InlineData(1e6)]
        public void AFarSeed_DoesNotMoveTheCells(double far)
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = new[] { new Vector3d(far, 0, 0), Vector3d.Zero, new Vector3d(.1, .1, 0),
                new Vector3d(-.2, .3, .1), new Vector3d(-.1, -.2, .3) };
            var f = Run(box, seeds, 0);
            CheckPieces(box, f);
            CheckNearestSeed(f);
            Assert.Equal(4, f.Pieces.Count);
        }

        [Theory]
        [InlineData(1e7)]
        [InlineData(1e14)]
        public void ASeedBeyondTheLimit_IsRefused(double far)
        {
            var f = Run(Box(Vector3d.Zero, 0.5), new[] { new Vector3d(.1, .13, .07), new Vector3d(-.2, -.11, .23),
                new Vector3d(far, .31 * far, -.7 * far) });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
        }

        // unions of small pieces: none is left below the limit, the contacts are those of the final pieces
        [Theory]
        [InlineData(0)]
        [InlineData(4)]
        [InlineData(5)]
        public void RepeatedMerging_LeavesNoSmallPiece(int sweep)
        {
            var random = new Random(sweep);
            var seeds = Enumerable.Range(0, 12).Select(i => new Vector3d(random.Next(-3, 4), random.Next(-3, 4),
                random.Next(-3, 4)) / 6.0).Distinct().ToList();
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds, 1);
            CheckPieces(box, f);
            Assert.All(f.Pieces, p => Assert.True(p.Volume >= 1.0 / seeds.Count - 1e-9));
            CheckContacts(f);
        }

        // the contacts against the common triangles, counted anew
        static void CheckContacts(SolidFracture f)
        {
            var sets = f.Pieces.Select(p => p.Mesh.TriangleIndices().Select(t => {
                Index3i i = p.Mesh.GetTriangle(t);
                return (string.Join("|", new[] { i.a, i.b, i.c }.Select(v => p.Mesh.GetVertex(v).ToString("R")).OrderBy(x => x, StringComparer.Ordinal)),
                    p.Mesh.GetTriArea(t));
            }).ToList()).ToList();
            var expected = new List<(int, int, double)>();
            for (int a = 0; a < sets.Count; ++a) {
                var keys = new HashSet<string>(sets[a].Select(x => x.Item1));
                for (int b = a + 1; b < sets.Count; ++b) {
                    double area = sets[b].Where(x => keys.Contains(x.Item1)).Sum(x => x.Item2);
                    if (area > 0)
                        expected.Add((a, b, area));
                }
            }
            Assert.Equal(expected.Count, f.Contacts.Count);
            for (int k = 0; k < expected.Count; ++k) {
                Assert.Equal((expected[k].Item1, expected[k].Item2), (f.Contacts[k].PieceA, f.Contacts[k].PieceB));
                Assert.InRange(f.Contacts[k].Area, expected[k].Item3 - 1e-9, expected[k].Item3 + 1e-9);
            }
        }

        [Fact]
        public void SeedsNearlyTogether()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, new[] { new Vector3d(.1, .1, .1), new Vector3d(.1 + 1e-15, .1, .1),
                new Vector3d(-.2, .3, 0), new Vector3d(.1, .1 + 1e-15, .1) }, 0);
            CheckPieces(box, f);
        }

        [Fact]
        public void InsideOutParts_AreRefused()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            box.ReverseOrientation();
            Assert.Equal(SolidFractureStatus.InvalidInput, Run(box, new[] { Vector3d.Zero }).Status);
            DMesh3 two = Box(Vector3d.Zero, 0.5);
            DMesh3 other = Box(new Vector3d(3, 0, 0), 0.5);
            other.ReverseOrientation();
            MeshEditor.Append(two, other);
            var f = Run(two, new[] { Vector3d.Zero, new Vector3d(3, 0, 0) });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            Assert.Empty(f.Pieces);
        }

        [Fact]
        public void UnusedVertices_ChangeNothing()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = SolidFracture.RandomSeeds(box, 12, 4);
            var expected = Positions(Run(box, seeds, 0));
            box.AppendVertex(new Vector3d(1e10, 0, 0));
            box.AppendVertex(new Vector3d(double.NaN, 0, 0));
            Assert.Equal(seeds, SolidFracture.RandomSeeds(box, 12, 4));
            Assert.Equal(expected, Positions(Run(box, seeds, 0)));
            Assert.Equal(10, box.VertexCount);
        }

        [Fact]
        public void ThinPlate_AndFlatSeedCircle_KeepTheSurfaceGroup()
        {
            DMesh3 plate = Box(Vector3d.Zero, 1);
            foreach (int v in plate.VertexIndices()) {
                Vector3d p = plate.GetVertex(v);
                plate.SetVertex(v, new Vector3d(p.x, p.y * 1e-7, p.z));
            }
            CheckPieces(plate, Run(plate, SolidFracture.RandomSeeds(plate, 20, 1)));
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var circle = Enumerable.Range(0, 16).Select(i => new Vector3d(
                0.3 * Math.Cos(i * Math.PI / 8), 0.3 * Math.Sin(i * Math.PI / 8), 0)).ToList();
            CheckPieces(box, Run(box, circle));
        }

        [Fact]
        public void TwoSurfaceGroups_AreKept()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            box.EnableTriangleGroups();
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, box.GetTriNormal(tid).y > 0.5 ? 1 : 2);
            var f = Run(box, SolidFracture.RandomSeeds(box, 4, 1));
            var area = new double[4];
            foreach (var p in f.Pieces)
                foreach (int tid in p.Mesh.TriangleIndices())
                    area[p.Mesh.GetTriangleGroup(tid)] += p.Mesh.GetTriArea(tid);
            Assert.InRange(area[1], 1 - 1e-9, 1 + 1e-9);
            Assert.InRange(area[2], 5 - 1e-9, 5 + 1e-9);
            // used again with the solid's groups changed, the inner group follows
            Assert.Equal(3, f.InteriorGroup);
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, 7);
            Assert.True(f.Compute());
            Assert.Equal(8, f.InteriorGroup);
        }

        [Fact]
        public void Merging_TakesTheLargestContact_AndTheSeedWithTheMostVolume()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, new[] { new Vector3d(-.3, 0, 0), new Vector3d(.2, 0, 0), new Vector3d(.45, .42, 0) }, 0.5);
            CheckPieces(box, f);
            Assert.Equal(2, f.Pieces.Count);
            Assert.InRange(f.Pieces[0].Volume, 0.44, 0.46);
            var one = Run(box, new[] { new Vector3d(-.1, 0, 0), new Vector3d(.4, 0, 0) }, 0.9);
            Assert.Equal(0, Assert.Single(one.Pieces).SeedIndex);
        }

        // a cavity goes with the part around it, not with the largest part of its cell
        [Fact]
        public void ACavityStaysWithItsOwnPart()
        {
            DMesh3 solid = Box(new Vector3d(.5, .5, .5), 1);
            DMesh3 hole = Box(new Vector3d(.5, .5, .5), 0.1);
            hole.ReverseOrientation();
            MeshEditor.Append(solid, hole);
            MeshEditor.Append(solid, Box(new Vector3d(5, 0, 0), 2));
            var f = Run(solid, new[] { Vector3d.Zero });
            CheckPieces(solid, f);
            Assert.Equal(2, f.Pieces.Count);
        }

        // here a union of two pieces would touch itself without a common vertex
        [Fact]
        public void Merging_GivesOnlyCleanPieces()
        {
            int[] q = { 1,2,1, -1,-2,1, -2,0,0, -2,-1,1, 0,2,1, 0,1,0, 2,2,-2, -2,2,2, 0,0,0, 1,2,-1, -2,2,-2 };
            var seeds = Enumerable.Range(0, q.Length / 3).Select(i => new Vector3d(q[3 * i], q[3 * i + 1], q[3 * i + 2]) / 4).ToList();
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            CheckPieces(box, Run(box, seeds, 1));
        }

        // a cut that only touches the tip of a cavity: the piece touches itself, so the seeds are moved a little
        [Fact]
        public void ACutThatTouchesACavity_MovesTheSeeds()
        {
            DMesh3 solid = Box(Vector3d.Zero, 0.5);
            var hole = new DMesh3();
            var tips = new[] { new Vector3d(.2, 0, 0), new Vector3d(0, 0, 0), new Vector3d(.1, .1, 0),
                new Vector3d(.1, -.1, 0), new Vector3d(.1, 0, .1), new Vector3d(.1, 0, -.1) };
            foreach (Vector3d v in tips)
                hole.AppendVertex(v);
            foreach (var f0 in new[] { new Index3i(0, 2, 4), new Index3i(2, 1, 4), new Index3i(1, 3, 4), new Index3i(3, 0, 4),
                new Index3i(2, 0, 5), new Index3i(1, 2, 5), new Index3i(3, 1, 5), new Index3i(0, 3, 5) })
                hole.AppendTriangle(f0);
            Assert.True(Volume(hole) > 0);
            hole.ReverseOrientation();
            MeshEditor.Append(solid, hole);
            var f = Run(solid, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) });
            CheckPieces(solid, f, 1e-5, 1e-5);
            Assert.True(f.SeedsMoved);
            Assert.False(Run(Box(Vector3d.Zero, 0.5), new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) }).SeedsMoved);
            // the flag is that of the last result
            f.Solid.Copy(Box(Vector3d.Zero, 0.5));
            Assert.True(f.Compute());
            Assert.False(f.SeedsMoved);
        }

        // a cut through the tip of a cavity makes Compute() move the seeds; seeds near each other, or far away and side by
        // side, must not turn that small move into a cut in another place
        [Theory]
        [InlineData(1e-2, 0)]    // a factor between 1e-3 and 1: one factor for all seeds
        [InlineData(1e-3, 0)]
        [InlineData(1e-6, 0)]
        [InlineData(1e-9, 0)]
        [InlineData(1e-15, 0)]
        [InlineData(0, 1e5)]
        [InlineData(0, 8e5)]
        public void MovedSeeds_KeepTheCutsInPlace(double gap, double far)
        {
            DMesh3 solid = Box(Vector3d.Zero, 0.5);
            var hole = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(.2, 0, 0), new Vector3d(0, 0, 0), new Vector3d(.1, .1, 0),
                new Vector3d(.1, -.1, 0), new Vector3d(.1, 0, .1), new Vector3d(.1, 0, -.1) })
                hole.AppendVertex(v);
            foreach (var t in new[] { new Index3i(2, 0, 4), new Index3i(1, 2, 4), new Index3i(3, 1, 4), new Index3i(0, 3, 4),
                new Index3i(0, 2, 5), new Index3i(2, 1, 5), new Index3i(1, 3, 5), new Index3i(3, 0, 5) })
                hole.AppendTriangle(t);
            MeshEditor.Append(solid, hole);
            var seeds = far == 0
                ? new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0), new Vector3d(-.25, gap, 0) }
                : new[] { new Vector3d(-far, .8, 0), new Vector3d(-far, -.2, 0), new Vector3d(far, .8, 0), new Vector3d(far, -.2, 0) };
            var f = Run(solid, seeds, 0);
            CheckPieces(solid, f, 1e-5, 1e-5);
            Assert.True(f.SeedsMoved);
            // every corner of a piece lies on its own side of the middle planes, up to the rounding (1e-5)
            foreach (var p in f.Pieces) {
                Vector3d own = seeds[p.SeedIndex];
                foreach (Vector3d q in p.Mesh.Vertices()) {
                    foreach (Vector3d s in seeds.Where(s => s != own)) {
                        double beyond = (s - own).Dot((q - s) + (q - own)) / (2 * s.Distance(own));
                        Assert.True(beyond <= 1e-5, $"{q} is {beyond} beyond the cut of its seed");
                    }
                }
            }
        }

        // a union that is still small goes to the neighbour it shares the most area with, counting both of its parts
        [Fact]
        public void Merging_AddsTheContactsOfAUnion()
        {
            var seeds = new[] { new Vector3d(-4, 1, 2), new Vector3d(0, -2, 2), new Vector3d(-1, -2, -1), new Vector3d(-4, 2, 0),
                new Vector3d(1, 0, -4) }.Select(s => s / 10).ToList();
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds, 0.9);
            CheckPieces(box, f);
            Assert.Equal(new[] { 1, 4 }, f.Pieces.Select(p => p.SeedIndex));
            Assert.InRange(f.Pieces[0].Volume, 0.7482, 0.7483);
        }

        [Fact]
        public void GridSeeds_FarFromTheOrigin()
        {
            var offset = new Vector3d(1e7, -1e7, 3.3e6);
            DMesh3 box = Box(offset, 0.5);
            var seeds = new List<Vector3d>();
            for (int x = -1; x <= 1; ++x)
                for (int y = -1; y <= 1; ++y)
                    for (int z = -1; z <= 1; ++z)
                        seeds.Add(offset + new Vector3d(x, y, z) / 3.0);
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var f = Run(box, seeds);
            output.WriteLine($"grid at an offset: {f.Status} {f.Error} {f.Pieces.Count} pieces, {watch.ElapsedMilliseconds} ms");
            Assert.Equal(SolidFractureStatus.Success, f.Status);
            Assert.Equal(27, f.Pieces.Count);
        }

        // all cells meet on the circle's axis: the faces there are slivers and edges lie on each other (#3586). The split of
        // the cell surfaces as computed took up to 100 s or could not be rounded
        [Theory]
        [InlineData(12, 0, 0.0, 0.3)]
        [InlineData(24, 1, 0.0, 0.3)]
        [InlineData(16, 2, 0.0, 0.3)]
        [InlineData(24, 1, 1e-10, 0.3)]
        [InlineData(24, 1, 0.0, 2)]
        [InlineData(24, 1, 0.0, 30)]
        public void SeedsOnACircle_ArePartitionedAsGiven(int n, int tilt, double noise, double radius)
        {
            var u = new Vector3d(1, .3 * tilt, .2 * tilt).Normalized;
            var w = u.UnitCross(new Vector3d(0, .1, 1));
            var random = new Random(7);
            var seeds = Enumerable.Range(0, n).Select(i =>
                radius * (Math.Cos(2 * Math.PI * i / n) * u + Math.Sin(2 * Math.PI * i / n) * w)
                + noise * new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5)).ToList();
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds);
            CheckPieces(box, f);
            CheckNearestSeed(f);
            Assert.True(f.Joined);
            Assert.False(f.SeedsMoved);
            Assert.Equal(n, f.Pieces.Count);
            // ordinary seeds keep the cells as computed, also on the same instance
            Assert.False(Run(box, SolidFracture.RandomSeeds(box, 200, 1)).Joined);
        }

        // joined cells that touch a cavity's tip: the seeds are moved, and moved seeds keep their cells as computed. Only
        // where that fails too are the moved cells joined
        [Theory]
        [InlineData(15, -5, -3, 5, true, true)]
        [InlineData(16, -2, 3, 4, true, true)]
        // (the last step of the partition's rounding makes these clean with the seeds as given; they were moved before, #3982)
        [InlineData(9, -1, 2, 1, false, true)]
        [InlineData(15, 3, 3, 4, false, true)]
        [InlineData(11, -2, 4, 5, false, true)]
        // (a cut tried first at a crossing would leave that crossing)
        [InlineData(11, -1, -3, 5, false, true)]
        public void SeedsOnACircle_ThroughTheTipOfACavity_AreMovedWhereNeeded(int n, double x, double y, double z, bool moved, bool joined)
        {
            DMesh3 solid = Box(Vector3d.Zero, 0.5);
            var hole = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(.2, 0, 0), new Vector3d(0, 0, 0), new Vector3d(.1, .1, 0),
                new Vector3d(.1, -.1, 0), new Vector3d(.1, 0, .1), new Vector3d(.1, 0, -.1) })
                hole.AppendVertex(v);
            foreach (var t in new[] { new Index3i(2, 0, 4), new Index3i(1, 2, 4), new Index3i(3, 1, 4), new Index3i(0, 3, 4),
                new Index3i(0, 2, 5), new Index3i(2, 1, 5), new Index3i(1, 3, 5), new Index3i(3, 0, 5) })
                hole.AppendTriangle(t);
            MeshEditor.Append(solid, hole);
            Vector3d axis = new Vector3d(x, y, z).Normalized, u = axis.UnitCross(new Vector3d(0, .1, 1)), w = axis.Cross(u);
            var seeds = Enumerable.Range(0, n).Select(i =>
                .3 * (Math.Cos(2 * Math.PI * i / n) * u + Math.Sin(2 * Math.PI * i / n) * w)).ToList();
            var f = Run(solid, seeds, 0);
            CheckPieces(solid, f, 1e-5, moved ? 1e-5 : 1e-9);
            Assert.Equal(moved, f.SeedsMoved);
            Assert.Equal(joined, f.Joined);
            Assert.Equal(n, f.Pieces.Count);
        }

        // with a little more noise some corners stay just beyond the reach: the slivers have a width, and joining only
        // part of them left the split running for minutes. The seeds are moved instead
        [Fact]
        public void SeedsNearACircle_WithSliversThatHaveAWidth_AreMoved()
        {
            var u = new Vector3d(1, 0, 0);
            var w = u.UnitCross(new Vector3d(0, .1, 1));
            var random = new Random(7);
            var seeds = Enumerable.Range(0, 24).Select(i =>
                .3 * (Math.Cos(Math.PI * i / 12) * u + Math.Sin(Math.PI * i / 12) * w)
                + 1e-8 * new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5)).ToList();
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds);
            CheckPieces(box, f, 1e-5, 1e-5);
            Assert.False(f.JoinedAsGiven);
            Assert.True(f.SeedsMoved);
            Assert.Equal(24, f.Pieces.Count);
        }

        // a seed almost on one of a circle's seeds: only these two are held back when the seeds are moved. With all seeds
        // held back the moved cells were the cells as given, shifted, and both retries ran for a minute and failed (#3586)
        [Theory]
        [InlineData(7e-12)]
        [InlineData(1e-9)]
        public void ANearlyRepeatedSeedOnACircle_DoesNotHoldTheOthersBack(double gap)
        {
            var u = new Vector3d(1, 0, 0);
            var w = u.UnitCross(new Vector3d(0, .1, 1));
            var seeds = Enumerable.Range(0, 24).Select(i =>
                .3 * (Math.Cos(Math.PI * i / 12) * u + Math.Sin(Math.PI * i / 12) * w)).ToList();
            var random = new Random(1);
            seeds.Add(seeds[random.Next(24)]
                + gap * new Vector3d(random.NextDouble() - .5, random.NextDouble() - .5, random.NextDouble() - .5).Normalized);
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds);
            CheckPieces(box, f, 1e-5, 1e-5);
            Assert.True(f.SeedsMoved);
            Assert.Equal(25, f.Pieces.Count);
        }

        [Fact]
        public void Cancelled_HasNoPieces()
        {
            var source = new System.Threading.CancellationTokenSource();
            source.Cancel();
            var f = new SolidFracture(Box(Vector3d.Zero, 0.5), new[] { Vector3d.Zero }) { Cancellation = source.Token };
            Assert.False(f.Compute());
            Assert.Equal(SolidFractureStatus.Cancelled, f.Status);
            Assert.Empty(f.Pieces);
        }

        [Fact]
        public void TwoSeeds_CutABoxInHalves()
        {
            var f = Run(Box(Vector3d.Zero, 0.5), new[] { new Vector3d(-0.25, 0, 0), new Vector3d(0.25, 0, 0) });
            CheckPieces(Box(Vector3d.Zero, 0.5), f);
            Assert.Equal(2, f.Pieces.Count);
            Assert.InRange(f.Pieces[0].Volume, 0.5 - 1e-12, 0.5 + 1e-12);
            Assert.InRange(f.Pieces[1].Volume, 0.5 - 1e-12, 0.5 + 1e-12);
            Assert.InRange(Assert.Single(f.Contacts).Area, 1 - 1e-12, 1 + 1e-12);
        }

        [Fact]
        public void Pillar_ThirtyPieces()
        {
            DMesh3 pillar = Pillar(40, 24);
            var seeds = SolidFracture.RandomSeeds(pillar, 30, 7);
            var watch = System.Diagnostics.Stopwatch.StartNew();
            var f = Run(pillar, seeds);
            output.WriteLine($"{pillar.TriangleCount} triangles, {f.Pieces.Count} pieces, {watch.ElapsedMilliseconds} ms");
            CheckPieces(pillar, f);
            Assert.InRange(f.Pieces.Count, 25, 40);
        }

        [Fact]
        public void GridSeeds_CosphericalSites()
        {
            var seeds = new List<Vector3d>();
            for (int x = 0; x < 3; ++x)
                for (int y = 0; y < 3; ++y)
                    for (int z = 0; z < 3; ++z)
                        seeds.Add(new Vector3d((x - 1) / 3.0, (y - 1) / 3.0, (z - 1) / 3.0));
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, seeds);
            CheckPieces(box, f);
            Assert.Equal(27, f.Pieces.Count);
        }

        [Fact]
        public void HollowBox_AndSecondPart()
        {
            DMesh3 solid = Box(Vector3d.Zero, 1);
            DMesh3 hole = Box(Vector3d.Zero, 0.6);
            hole.ReverseOrientation();
            MeshEditor.Append(solid, hole);
            MeshEditor.Append(solid, Box(new Vector3d(4, 0, 0), 0.5));
            var seeds = SolidFracture.RandomSeeds(solid, 12, 3);
            CheckPieces(solid, Run(solid, seeds));
            // one seed: the hollow box stays one piece with its cavity, the other part is a second one
            var one = Run(solid, new[] { Vector3d.Zero });
            CheckPieces(solid, one);
            Assert.Equal(2, one.Pieces.Count);
        }

        [Fact]
        public void SmallPieces_AreJoinedWithANeighbour()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = new[] { new Vector3d(-0.2, 0, 0), new Vector3d(0.2, 0, 0), new Vector3d(0.74, 0.74, 0.74) };
            var kept = Run(box, seeds, 0);
            CheckPieces(box, kept);
            Assert.Equal(3, kept.Pieces.Count);
            double smallest = kept.Pieces.Min(p => p.Volume);
            Assert.True(smallest < 0.1 / 3, "the corner piece is small: " + smallest);
            var joined = Run(box, seeds, 0.1);
            CheckPieces(box, joined);
            Assert.Equal(2, joined.Pieces.Count);
        }

        [Fact]
        public void Groups_KeepTheSurfaceAndMarkTheInside()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            box.EnableTriangleGroups();
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, 5);
            var f = Run(box, SolidFracture.RandomSeeds(box, 4, 1));
            CheckPieces(box, f);
            Assert.Equal(6, f.InteriorGroup);
            var groups = f.Pieces.SelectMany(p => p.Mesh.TriangleIndices().Select(t => p.Mesh.GetTriangleGroup(t))).Distinct();
            Assert.Equal(new[] { 5, 6 }, groups.OrderBy(g => g));
        }

        [Fact]
        public void ImpactSeeds_MakeSmallPiecesAtTheImpact()
        {
            DMesh3 pillar = Pillar(24, 8);
            var impact = new Vector3d(1, 1, 0);
            var seeds = SolidFracture.ImpactSeeds(pillar, impact, 3, 40, 2);
            Assert.Equal(40, seeds.Count);
            Assert.True(seeds.Count(s => s.Distance(impact) < 0.75) >= 15);
            CheckPieces(pillar, Run(pillar, seeds, 0));
        }

        [Fact]
        public void Refusals()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Run(box, new Vector3d[0]);
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            f = Run(box, new[] { Vector3d.Zero, Vector3d.Zero });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            f = Run(box, new[] { new Vector3d(double.NaN, 0, 0) });
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
            DMesh3 open = Box(Vector3d.Zero, 0.5);
            open.RemoveTriangle(0);
            f = Run(open, new[] { Vector3d.Zero });
            Assert.Equal(SolidFractureStatus.OpenInput, f.Status);
            Assert.Empty(f.Pieces);
        }

        // ---- rough break faces (#3739) ----

        static SolidFracture Rough(DMesh3 solid, IReadOnlyList<Vector3d> seeds, double roughness = 0.04, double size = 0.4, int seed = 0)
        {
            var f = new SolidFracture(solid, seeds) { Roughness = roughness, RoughnessSize = size, RoughnessSeed = seed };
            f.Compute();
            return f;
        }

        static double InnerArea(SolidFracture f)
        {
            double area = 0;
            foreach (var p in f.Pieces) {
                foreach (int tid in p.Mesh.TriangleIndices()) {
                    if (p.Mesh.GetTriangleGroup(tid) == f.InteriorGroup)
                        area += p.Mesh.GetTriArea(tid);
                }
            }
            return area;
        }

        // no piece reaches out of the solid
        static void CheckInside(DMesh3 solid, SolidFracture f)
        {
            var tree = new DMeshAABBTree3(solid, true);
            double diag = solid.GetBounds().DiagonalLength;
            foreach (var p in f.Pieces) {
                foreach (Vector3d q in p.Mesh.Vertices())
                    Assert.True(tree.WindingNumber(q) > 0.5 || Math.Sqrt(NearestSqr(tree, q)) <= 1e-7 * diag, $"{q} is outside");
            }
        }

        // a box with a hollow, and a thin plate
        static DMesh3 RoughSolid(int kind)
        {
            if (kind == 2) {
                var plate = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(.5, .5, .02)) };
                return plate.Generate().MakeDMesh();
            }
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            if (kind == 1) {
                DMesh3 hollow = Box(Vector3d.Zero, 0.2);
                hollow.ReverseOrientation();
                MeshEditor.Append(box, hollow);
            }
            return box;
        }

        [Theory]
        [InlineData(0, 0.04)]
        [InlineData(1, 0.04)]
        [InlineData(2, 0.04)]
        [InlineData(0, 0.3)]     // far too rough: faces that would cross stay flatter
        [InlineData(1, 0.3)]
        [InlineData(2, 1.0)]     // a thin plate: no vertex goes past the other side
        public void RoughFaces_FitAndKeepTheSurface(int kind, double roughness)
        {
            DMesh3 solid = RoughSolid(kind);
            var seeds = SolidFracture.RandomSeeds(solid, 8, 3);
            SolidFracture flat = Run(solid, seeds), f = Rough(solid, seeds, roughness);
            CheckPieces(solid, f);
            CheckInside(solid, f);
            Assert.Equal(flat.Pieces.Count, f.Pieces.Count);
            Assert.True(InnerArea(f) > (kind == 0 ? 1.05 : 1.001) * InnerArea(flat), InnerArea(f) / InnerArea(flat) + " times the flat area");
        }

        // the outline of a break on a flat side of the solid is not straight
        [Fact]
        public void RoughFaces_JagTheOutlineOnAFlatSide()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var f = Rough(box, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) });
            CheckPieces(box, f);
            Assert.Contains(f.Pieces[0].Mesh.Vertices(), q => Math.Abs(q.z - .5) < 1e-12 && Math.Abs(q.x) > 1e-3 && Math.Abs(q.x) < .3);
        }

        // a hollow just behind a break face belongs to one piece: the rough face of the other one must not reach into it
        [Fact]
        public void RoughFaces_DoNotReachIntoAHollowBehindThem()
        {
            DMesh3 solid = Box(Vector3d.Zero, 0.5);
            DMesh3 hollow = Box(new Vector3d(0.011, 0, 0), 0.01);
            hollow.ReverseOrientation();
            MeshEditor.Append(solid, hollow);
            var f = Rough(solid, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) }, 0.04);
            CheckPieces(solid, f);
            CheckInside(solid, f);
        }

        // a pore smaller than a triangle of the rough face: the face must not jump over it (review of #3747)
        [Theory]
        [InlineData(0.001, 0.2, 1.05)]
        [InlineData(0.001, 0.2, 2)]
        [InlineData(0.001, 0.2, 4)]
        [InlineData(0.004, 1.0, 2)]
        public void RoughFaces_DoNotJumpOverAPore(double radius, double size, double radii)
        {
            for (int place = 0; place < 10; ++place) {
                DMesh3 solid = Box(Vector3d.Zero, 0.5);
                var pore = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 4 }.Generate().MakeDMesh();
                if (Volume(pore) > 0)
                    pore.ReverseOrientation();
                MeshTransforms.Translate(pore, new Vector3d(radii * radius, -.4 + .083 * place, .35 - .071 * place));
                MeshEditor.Append(solid, pore);
                var f = Rough(solid, new[] { new Vector3d(-.25, 0, 0), new Vector3d(.25, 0, 0) }, 0.03, size);
                Assert.True(f.Status == SolidFractureStatus.Success, place + ": " + f.Error);
                CheckPieces(solid, f);
                CheckInside(solid, f);
            }
        }

        [Fact]
        public void RoughFaces_AreTheSameAgainAndChangeWithTheSeed()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = SolidFracture.RandomSeeds(box, 8, 3);
            var f = Rough(box, seeds);
            var first = Positions(f);
            f.Compute();
            Assert.Equal(first, Positions(f));
            Assert.NotEqual(first, Positions(Rough(box, seeds, seed: 1)));
        }

        [Fact]
        public void RoughFaces_AreInvariant()
        {
            DMesh3 box = Box(Vector3d.Zero, 0.5);
            var seeds = SolidFracture.RandomSeeds(box, 8, 3);
            var expected = Positions(Rough(box, seeds));
            foreach (Similarity t in Similarity.All()) {
                var moved = new DMesh3(box);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, t.Apply(moved.GetVertex(v)));
                var f = Rough(moved, seeds.Select(t.Apply).ToList());
                Assert.True(f.Status == SolidFractureStatus.Success, t + " " + f.Error);
                if (t.IsExact) {
                    Assert.Equal(expected, Positions(f).Select(t.Inverse).ToList());
                } else {
                    // the noise is fixed to the axes, so a turned solid gets other bumps; the fit does not depend on them
                    double volume = f.Pieces.Sum(p => p.Volume) / Math.Pow(t.Scale, 3);
                    Assert.True(Math.Abs(volume - 1) < 1e-5, t + " volume " + volume);
                }
            }
        }

        [Theory]
        [InlineData(-1, 0.2)]
        [InlineData(2, 0.2)]
        [InlineData(double.NaN, 0.2)]
        [InlineData(0.05, 0)]
        [InlineData(0.05, double.PositiveInfinity)]
        public void RoughFaces_RefuseBadSettings(double roughness, double size)
        {
            var f = Rough(Box(Vector3d.Zero, 0.5), new[] { new Vector3d(.1, 0, 0) }, roughness, size);
            Assert.Equal(SolidFractureStatus.InvalidInput, f.Status);
        }

        static List<Vector3d> Positions(SolidFracture f) =>
            f.Pieces.SelectMany(p => p.Mesh.TriangleIndices().SelectMany(t => {
                Index3i i = p.Mesh.GetTriangle(t);
                return new[] { p.Mesh.GetVertex(i.a), p.Mesh.GetVertex(i.b), p.Mesh.GetVertex(i.c) };
            })).ToList();

        [Fact]
        public void SameResultAgain_AndInPowerOfTwoFrames()
        {
            DMesh3 pillar = Pillar(20, 6);
            var seeds = SolidFracture.RandomSeeds(pillar, 12, 5);
            var f = Run(pillar, seeds);
            var first = Positions(f);
            Assert.True(f.Compute());
            Assert.Equal(first, Positions(f));
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(pillar);
                foreach (int v in moved.VertexIndices())
                    moved.SetVertex(v, s.Apply(moved.GetVertex(v)));
                var g = Run(moved, seeds.Select(s.Apply).ToList());
                if (s.IsExact) {
                    CheckPieces(moved, g);
                    Assert.Equal(first.Select(s.Apply), Positions(g));
                } else {
                    Assert.True(g.Status == SolidFractureStatus.Success, s.Name + " " + g.Error);
                    Assert.Equal(f.Pieces.Count, g.Pieces.Count);
                    double scale = s.Scale * s.Scale * s.Scale;
                    for (int i = 0; i < f.Pieces.Count; ++i)
                        Assert.InRange(g.Pieces[i].Volume / scale, f.Pieces[i].Volume - 1e-3, f.Pieces[i].Volume + 1e-3);
                }
            }
        }
    }
}
