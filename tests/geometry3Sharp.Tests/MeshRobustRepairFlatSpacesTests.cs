using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4680: files of loose triangles with two walls nearer to each other than 1 % of the median edge. The reading of the file that MeshRobustRepair compares its result with welded one wall onto the other,
    /// so a hollow space between them was filled without a mark
    /// </summary>
    public class MeshRobustRepairFlatSpacesTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, bool inward)
        {
            DMesh3 m = new DMesh3(new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
            if (inward) m.ReverseOrientation();
            return m;
        }

        // a cube of side 20 with a hollow space: all of it but a wall of that thickness, or a flat one of 10 x 10 and that height
        static DMesh3 Cube(string space, double size)
        {
            DMesh3 m = Box(Vector3d.Zero, 20 * Vector3d.One, false);
            MeshEditor.Append(m, space == "wall" ? Box(size * Vector3d.One, (20 - size) * Vector3d.One, true) : Box(new Vector3d(5, 5, 10), new Vector3d(15, 15, 10 + size), true));
            return m;
        }
        static double Volume(string space, double size) => space == "wall" ? 8000 - Math.Pow(20 - 2 * size, 3) : 8000 - 100 * size;

        // each triangle with corners of its own, moved by up to noise; without the triangles of missing
        static DMesh3 Loose(DMesh3 m, double noise = 0, params int[] missing)
        {
            var r = new Random(1);
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                if (Array.IndexOf(missing, t) >= 0) continue;
                Vector3d p(int j) => m.GetTriVertex(t, j) + noise * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble());
                loose.AppendTriangle(loose.AppendVertex(p(0)), loose.AppendVertex(p(1)), loose.AppendVertex(p(2)));
            }
            return loose;
        }

        static MeshRobustRepair Repaired(DMesh3 m)
        {
            var repair = new MeshRobustRepair(new DMesh3(m));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            return repair;
        }

        [Theory]
        [InlineData("wall", 0.0003)]
        [InlineData("wall", 0.03)]
        [InlineData("wall", 0.1)]
        [InlineData("wall", 0.2)]
        [InlineData("flat", 0.0001)]
        [InlineData("flat", 0.001)]
        [InlineData("flat", 0.02)]
        [InlineData("flat", 0.1)]
        public void TheSpaceStaysEmpty_InEveryFrame(string space, double size)
        {
            DMesh3 m = Loose(Cube(space, size));
            MeshRobustRepair plain = Repaired(m);
            Assert.Equal("", Invariance.Difference(plain.Mesh, Repaired(m).Mesh));
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair repair = Repaired(Invariance.Transformed(m, s));
                DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
                Assert.InRange(Invariance.Volume(back) - Volume(space, size), -0.1 * Math.Abs(8000 - Volume("flat", size)) - 2400 * s.Resolution(20), 0.1 * Math.Abs(8000 - Volume("flat", size)) + 2400 * s.Resolution(20));
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(plain.Mesh, back));
            }
        }

        [Theory]
        [InlineData("wall", 0.1, 1e-5, new int[0])]     // (corners that lie farther apart than rounding)
        [InlineData("wall", 0.1, 0, new[] { 0 })]
        [InlineData("wall", 0.1, 0, new[] { 13 })]
        [InlineData("flat", 0.02, 0, new[] { 13 })]
        public void TheSpaceStaysEmpty_WithNoiseOrATriangleMissing(string space, double size, double noise, int[] missing)
        {
            MeshRobustRepair repair = Repaired(Loose(Cube(space, size), noise, missing));
            Assert.Equal(Volume(space, size), Invariance.Volume(repair.Mesh), 1);
        }

        // corners apart by noise are still welded, up to a hundredth of the edges
        [Theory]
        [InlineData(1e-9)]
        [InlineData(1e-5)]
        [InlineData(1e-3)]
        [InlineData(0.05)]
        public void TheReading_ClosesALooseCube(double noise)
        {
            DMesh3 read = MeshRobustRepair.OrientedReference(Loose(Box(Vector3d.Zero, 20 * Vector3d.One, false), noise));
            Assert.True(read.IsClosed());
            Assert.Equal(8, read.VertexCount);
            Assert.Equal(12, read.TriangleCount);
        }

        // a thin plate of which some triangles are stored a second time, where one is turned or missing. The copies took the place of other triangles in the reading, and the right result was refused for its volume
        // and replaced by a wrap 13 times as thick
        [Theory]
        [InlineData(5, 1e-11, 0, -1)]
        [InlineData(5, 1e-11, -1, 9)]
        [InlineData(4, 0, -1, 9)]
        public void AThinPlateWithTrianglesStoredTwice_KeepsItsThickness(int every, double apart, int turned, int missing)
        {
            DMesh3 plate = new DMesh3(new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 0.004)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
            MeshRobustRepair repair = Repaired(WithCopies(plate, every, apart, turned, missing));
            Assert.Equal(0.128, Math.Abs(Invariance.Volume(repair.Mesh)), 6);
            Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
        }

        // A thin plate of loose triangles without one of them. Where a side triangle was missing, the top and the bottom were welded to each other: the corner that stood for its place knew only the long edges of its own triangle
        [Theory]
        [InlineData(0.004)]
        [InlineData(0.02)]
        public void AThinPlateWithoutOneTriangle_KeepsItsThickness(double half)
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(4, 4, 2 * half), false);
            for (int missing = 0; missing < 12; ++missing) {
                MeshRobustRepair repair = Repaired(WithCopies(plate, 0, 0, -1, missing));
                Assert.Equal(32 * half, Math.Abs(Invariance.Volume(repair.Mesh)), 6);
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
            }
        }

        // Loose triangles stored twice, whose corners lie farther from those of their neighbours than from their copies: a triangle and its copy did not count as an open edge, and nothing was welded to its neighbours
        [Theory]
        [InlineData(0.12)]
        [InlineData(5)]
        public void EveryTriangleStoredTwice_AndNoiseAtTheCorners(double wall)
        {
            DMesh3 body = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            if (wall < 5) MeshEditor.Append(body, Box(wall * Vector3d.One, (10 - wall) * Vector3d.One, true));
            double want = Invariance.Volume(body);
            foreach (double noise in new[] { 1e-6, 3e-5, 1e-3 }) {
                MeshRobustRepair repair = Repaired(Doubled(body, t => true, 1e-9, noise, t => false, false));
                Assert.InRange(Math.Abs(Invariance.Volume(repair.Mesh)), 0.99 * want, 1.01 * want);
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
            }
        }

        // Copies farther from the originals than the first step of the weld: the originals were closed by then, and the copies stayed as loose sheets. The reading is that of the file without them. Those that run the other way are known up to a millionth of the edge
        [Theory]
        [InlineData(1e-6, false)]
        [InlineData(3.5e-3, false)]
        [InlineData(1e-2, false)]
        [InlineData(5e-6, true)]
        public void CopiesFartherAway_AreLeftOut(double apart, bool turned)
        {
            DMesh3 body = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            for (int one = 0; one < 12; ++one)
                for (int other = one; other < 12; ++other) {
                    Func<int, bool> gone = t => t == one || t == other;
                    DMesh3 with = MeshRobustRepair.OrientedReference(Doubled(body, t => t % 5 < 2, apart, 0, gone, turned)), without = MeshRobustRepair.OrientedReference(Doubled(body, t => false, 0, 0, gone, false));
                    Assert.Equal((without.TriangleCount, without.BoundaryEdgeIndices().Count()), (with.TriangleCount, with.BoundaryEdgeIndices().Count()));
                    Assert.InRange(Invariance.Volume(with), Invariance.Volume(without) - 0.1, Invariance.Volume(without) + 0.1);
                }
            MeshRobustRepair repair = Repaired(Doubled(body, t => t % 5 < 2, apart, 0, t => t == 0, turned));
            Assert.InRange(Math.Abs(Invariance.Volume(repair.Mesh)), 999, 1001);
            Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
        }

        // the triangles of m as loose ones, those of twice a second time, apart from the first
        static DMesh3 Doubled(DMesh3 m, Func<int, bool> twice, double apart, double noise, Func<int, bool> missing, bool turned)
        {
            var random = new Random(3);
            Vector3d move() => new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                if (missing(t)) continue;
                Vector3d a = m.GetTriVertex(t, 0) + noise * move(), b = m.GetTriVertex(t, 1) + noise * move(), c = m.GetTriVertex(t, 2) + noise * move(), by = apart * move().Normalized;
                loose.AppendTriangle(loose.AppendVertex(a), loose.AppendVertex(b), loose.AppendVertex(c));
                if (twice(t) == false) continue;
                if (turned) (a, b) = (b, a);
                for (int first = t % 3; first > 0; --first) (a, b, c) = (b, c, a);      // (a copy can begin at another corner)
                loose.AppendTriangle(loose.AppendVertex(a + by), loose.AppendVertex(b + by), loose.AppendVertex(c + by));
            }
            return loose;
        }

        // the triangles of m as loose ones, every n-th stored twice (0: none)
        static DMesh3 WithCopies(DMesh3 m, int every, double apart, int turned, int missing)
        {
            var loose = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                if (t == missing) continue;
                for (int copy = 0; copy < (every > 0 && t % every == 0 ? 2 : 1); ++copy) {
                    Vector3d p(int j) => m.GetTriVertex(t, j) + copy * apart * Vector3d.One;
                    int a = loose.AppendVertex(p(0)), b = loose.AppendVertex(p(1)), c = loose.AppendVertex(p(2));
                    if (t == turned && copy == 0) loose.AppendTriangle(a, c, b); else loose.AppendTriangle(a, b, c);
                }
            }
            return loose;
        }

        // of walls that lie close behind each other every second one runs the same way: a wall that is open in the file (corners a little apart, or without one triangle) is still no copy of the next but one
        [Theory]
        [InlineData(1e-5, -1, false)]
        [InlineData(0, 3, true)]        // (refused at every thickness of the walls: a hole in one of the outer two leaves the nesting open)
        [InlineData(0, 51, true)]
        [InlineData(0, 100, false)]
        [InlineData(0, 150, false)]
        public void AThinBoxInAThinBox_KeepsAllItsWalls(double noise, int missing, bool refused)
        {
            var walls = new DMesh3();
            double volume = 0;
            for (int i = 0; i < 4; ++i) {       // (48 triangles each)
                double half = 5 - 0.005 * i;
                var box = new DMesh3(new GridBox3Generator { Box = new Box3d(Vector3d.Zero, half * Vector3d.One), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
                Assert.Equal(48, box.TriangleCount);
                if (Invariance.Volume(box) < 0 != (i % 2 == 1)) box.ReverseOrientation();
                MeshEditor.Append(walls, box);
                volume += (i % 2 == 0 ? 8 : -8) * half * half * half;
            }
            var repair = new MeshRobustRepair(Loose(walls, noise, missing));
            Assert.Equal(refused == false, repair.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.InRange(Invariance.Volume(repair.Mesh), volume - 0.05, volume + 0.05);
        }

        // and the ids that the reading gives are still those of its triangles
        [Theory]
        [InlineData(1e-9)]      // (left out by without_repeats)
        [InlineData(1e-3)]      // (by find_copies)
        public void TheReading_LeavesOutCopies_AndKnowsItsTriangles(double apart)
        {
            DMesh3 input = WithCopies(Box(Vector3d.Zero, 20 * Vector3d.One, false), 3, apart, -1, -1);
            DMesh3 read = MeshRobustRepair.OrientedReference(input, out int[] ids);
            Assert.True(read.IsClosed());
            Assert.Equal(12, read.TriangleCount);
            foreach (int t in read.TriangleIndices())
                Assert.True(read.GetTriCentroid(t).Distance(input.GetTriCentroid(ids[t])) < 1e-6 + 2 * apart);
        }

        // nothing to weld in the closed body: the copy beside it is left out all the same
        [Fact]
        public void ACopyBesideABodyWithSharedCorners_IsLeftOut()
        {
            DMesh3 input = Box(Vector3d.Zero, 20 * Vector3d.One, false);
            Vector3d by = new Vector3d(1e-3, 2e-3, 1e-3);
            input.AppendTriangle(input.AppendVertex(input.GetTriVertex(5, 0) + by), input.AppendVertex(input.GetTriVertex(5, 1) + by), input.AppendVertex(input.GetTriVertex(5, 2) + by));
            DMesh3 read = MeshRobustRepair.OrientedReference(input);
            Assert.Equal(12, read.TriangleCount);
            Assert.True(read.IsClosed());
        }

        // how near a copy lies goes by its own size: the last triangles of the file are those of a small open box
        [Fact]
        public void ALargeCopyInAFileThatEndsWithSmallTriangles_IsLeftOut()
        {
            DMesh3 input = Doubled(Box(Vector3d.Zero, 20 * Vector3d.One, false), t => t == 4, 0.1, 0, t => false, false);
            MeshEditor.Append(input, Loose(Box(new Vector3d(30, 0, 0), new Vector3d(30.5, 0.5, 0.5), false), 0, 3));
            Assert.Equal(12 + 11, MeshRobustRepair.OrientedReference(input).TriangleCount);
        }

        // copies that are left out do not say what is still open: their corners would draw those of the hole's rim to the other wall
        [Theory]
        [InlineData(4)]
        [InlineData(1)]
        public void CopiesBesideAHoleInAThinWall_MoveNothing(int every)
        {
            DMesh3 cube = Cube("wall", 0.05);
            Func<int, bool> gone = t => t == 13 || t == 14;
            DMesh3 read = MeshRobustRepair.OrientedReference(Doubled(cube, t => t % every == 0, 1e-3, 1e-5, gone, false));
            Assert.Equal(22, read.TriangleCount);
            Assert.Equal(Invariance.Volume(MeshRobustRepair.OrientedReference(Doubled(cube, t => false, 0, 1e-5, gone, false))), Invariance.Volume(read), 1);
        }

        // two walls that run the same way are near enough to be the one that is repeated, and the nearer of them is
        [Fact]
        public void ACopyBesideSeveralWalls_IsThatOfTheNearest()
        {
            var walls = new DMesh3();
            for (int i = 0; i < 4; ++i)
                MeshEditor.Append(walls, Box(0.04 * i * Vector3d.One, (20 - 0.04 * i) * Vector3d.One, i % 2 == 1));
            Assert.Equal(48, MeshRobustRepair.OrientedReference(Doubled(walls, t => t < 12, 0.01, 0, t => false, false)).TriangleCount);
        }

        static DMesh3 LooseIf(bool loose, DMesh3 m) => loose ? Doubled(m, t => false, 0, 0, t => false, false) : m;

        // both walls close, and none of them is the wall of the space if both are read: the space came out filled
        [Theory]
        [InlineData(1e-6, true)]
        [InlineData(1e-6, false)]
        [InlineData(0.02, true)]
        [InlineData(0.02, false)]
        [InlineData(-0.02, true)]
        [InlineData(-0.02, false)]
        public void AHollowSpaceWhoseWallIsStoredTwice_StaysHollow(double apart, bool loose)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
                MeshEditor.Append(m, Box(Vector3d.One, 9 * Vector3d.One, true));
                MeshEditor.Append(m, Box((1 + apart) * Vector3d.One, (9 - apart) * Vector3d.One, true));
                MeshRobustRepair repair = Repaired(Invariance.Transformed(LooseIf(loose, m), s));
                Assert.InRange(Invariance.Volume(Invariance.MappedBack(repair.Mesh, s)), 487.9, 488.1);
                Assert.Equal((12, MeshRobustRepair.Losses.None), (repair.RepeatedTrianglesDropped, repair.ResultLosses));
            }
        }

        // the reading knows the copy by itself, also where nothing is open after the first weld (the repair leaves the copy out before it asks for the reading)
        [Theory]
        [InlineData(1e-6)]
        [InlineData(0.02)]
        public void TheReadingLeavesOutAWallThatIsStoredTwice(double apart)
        {
            DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            MeshEditor.Append(m, Box(Vector3d.One, 9 * Vector3d.One, true));
            MeshEditor.Append(m, Box((1 + apart) * Vector3d.One, (9 - apart) * Vector3d.One, true));
            DMesh3 read = MeshRobustRepair.OrientedReference(LooseIf(true, m));
            Assert.Equal(24, read.TriangleCount);
            Assert.InRange(Invariance.Volume(read), 487.9, 488.1);
        }

        // both walls doubled: with only the inner one left out the space lay in two bodies and one wall, and was filled
        [Theory]
        [InlineData(1e-6, true)]
        [InlineData(1e-6, false)]
        [InlineData(0.01, true)]
        [InlineData(0.01, false)]
        [InlineData(-0.01, false)]
        public void AWholeHollowBodyStoredTwice_StaysHollow(double apart, bool loose)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
                MeshEditor.Append(m, Box(Vector3d.One, 9 * Vector3d.One, true));
                var moved = new DMesh3(m);
                MeshTransforms.Translate(moved, apart * new Vector3d(1, 0.7, 0.3));
                MeshEditor.Append(m, moved);
                MeshRobustRepair repair = Repaired(Invariance.Transformed(LooseIf(loose, m), s));
                Assert.InRange(Invariance.Volume(Invariance.MappedBack(repair.Mesh, s)), 487.9, 488.1);
                Assert.Equal((24, MeshRobustRepair.Losses.None), (repair.RepeatedTrianglesDropped, repair.ResultLosses));
            }
        }

        // the wall of the space is doubled in one body, and the outer one of another body
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ADoubledHollowSpaceBesideADoubledBody_StaysHollow(bool loose)
        {
            DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            foreach (double apart in new[] { 0, 0.01 }) {
                MeshEditor.Append(m, Box((1 + apart) * Vector3d.One, (9 - apart) * Vector3d.One, true));
                MeshEditor.Append(m, Box((12 + apart) * Vector3d.One, (20 - apart) * Vector3d.One, false));
            }
            MeshRobustRepair repair = Repaired(LooseIf(loose, m));
            Assert.InRange(Invariance.Volume(repair.Mesh), 999.9, 1000.1);
            Assert.Equal((24, MeshRobustRepair.Losses.None), (repair.RepeatedTrianglesDropped, repair.ResultLosses));
        }

        [Theory]
        [InlineData(0.02)]
        [InlineData(-0.02)]
        public void ABodyWhoseOuterWallIsStoredTwice_IsRight(double apart)
        {
            DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            MeshEditor.Append(m, Box(apart * Vector3d.One, (10 - apart) * Vector3d.One, false));
            MeshEditor.Append(m, Box(3 * Vector3d.One, 7 * Vector3d.One, true));
            MeshRobustRepair repair = Repaired(LooseIf(true, m));
            Assert.InRange(Invariance.Volume(repair.Mesh), 935.9, 936.1);
            Assert.Equal((12, MeshRobustRepair.Losses.None), (repair.RepeatedTrianglesDropped, repair.ResultLosses));
        }

        // with shared corners the union of the two is exact, and one of them alone would be too small or too large
        [Fact]
        public void TwoBodiesThatNearlyCoincide_AreUnited()
        {
            DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            MeshEditor.Append(m, Box(0.02 * Vector3d.One, 10.02 * Vector3d.One, false));
            MeshRobustRepair repair = Repaired(m);
            Assert.Equal(0, repair.RepeatedTrianglesDropped);
            Assert.InRange(Invariance.Volume(repair.Mesh), 1005.98, 1006);
        }

        // one triangle is stored twice bit for bit, and the wall a little apart
        [Fact]
        public void BothKindsOfCopies_AreLeftOut()
        {
            DMesh3 m = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            MeshEditor.Append(m, Box(Vector3d.One, 9 * Vector3d.One, true));
            MeshEditor.Append(m, Box(1.02 * Vector3d.One, 8.98 * Vector3d.One, true));
            MeshRobustRepair repair = Repaired(Doubled(m, t => t == 0, 0, 0, t => false, false));
            Assert.InRange(Invariance.Volume(repair.Mesh), 487.9, 488.1);
            Assert.Equal((13, MeshRobustRepair.Losses.None), (repair.RepeatedTrianglesDropped, repair.ResultLosses));
        }

        // the reading knows them, but in the mesh they can be the other side of a sheet
        [Fact]
        public void CopiesThatRunTheOtherWay_StayInTheMesh()
        {
            MeshRobustRepair repair = Repaired(Doubled(Box(Vector3d.Zero, 10 * Vector3d.One, false), t => t < 3, 1e-6, 0, t => false, true));
            Assert.InRange(Invariance.Volume(repair.Mesh), 999.9, 1000.1);
            Assert.Equal(0, repair.RepeatedTrianglesDropped);
        }

        // the same box and as many triangles, and most of them have a near one in the other body
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AClosedBodyThatIsPartlyLikeAnother_IsNoCopy(bool loose)
        {
            DMesh3 grid(double inset, double dent)
            {
                DMesh3 g = new DMesh3(new GridBox3Generator { Box = new Box3d(5 * Vector3d.One, (5 - inset) * Vector3d.One), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
                int top = g.VertexIndices().First(v => g.GetVertex(v).Distance(new Vector3d(5, 5, 10 - inset)) < 1e-9);
                g.SetVertex(top, g.GetVertex(top) - dent * Vector3d.AxisZ);
                return g;
            }
            DMesh3 m = grid(0, 2);
            MeshEditor.Append(m, grid(0.01, 0));
            if (loose)
                Assert.Equal(m.TriangleCount, MeshRobustRepair.OrientedReference(LooseIf(true, m)).TriangleCount);
            var repair = new MeshRobustRepair(LooseIf(loose, m));
            repair.Apply();
            Assert.Equal(0, repair.RepeatedTrianglesDropped);
            Assert.InRange(Invariance.Volume(repair.Mesh), 990, 1000);
        }

        // a body that fills the space, two bodies of which one is longer, and a thin shell are no copies
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AClosedBodyBesideAnother_IsNoCopy(bool loose)
        {
            DMesh3 filled = Box(Vector3d.Zero, 10 * Vector3d.One, false), shell = Box(Vector3d.Zero, 10 * Vector3d.One, false), partly = Box(Vector3d.Zero, 10 * Vector3d.One, false);
            MeshEditor.Append(filled, Box(Vector3d.One, 9 * Vector3d.One, true));
            MeshEditor.Append(filled, Box(1.000001 * Vector3d.One, 8.999999 * Vector3d.One, false));
            MeshEditor.Append(shell, Box(0.02 * Vector3d.One, 9.98 * Vector3d.One, true));
            MeshEditor.Append(shell, Box(0.04 * Vector3d.One, 9.96 * Vector3d.One, false));
            MeshEditor.Append(partly, Box(new Vector3d(0.001, 0.001, 0.001), new Vector3d(9.999, 9.999, 12), false));
            foreach (DMesh3 m in new[] { filled, shell, partly }) {
                if (loose)
                    Assert.Equal(36 - (m == partly ? 12 : 0), MeshRobustRepair.OrientedReference(LooseIf(true, m)).TriangleCount);
                var repair = new MeshRobustRepair(LooseIf(loose, m));
                repair.Apply();
                Assert.Equal(0, repair.RepeatedTrianglesDropped);
            }
        }

        // two cubes that touch along a face, loose triangles with noise at their corners, some stored twice a little apart
        static DMesh3 TouchingCubes(int cells, int every, double apart, double noise)
        {
            DMesh3 cube(double from) => new DMesh3(new GridBox3Generator { Box = new Box3d(new Vector3d(5, 5, from + 5), 5 * Vector3d.One), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
            DMesh3 cubes = cube(0);
            MeshEditor.Append(cubes, cube(10));
            return Doubled(cubes, t => t % every == 0, apart, noise, t => false, false);
        }

        // with the copies in the repaired mesh, the grid had to be used, and 13 % of the solid were lost
        [Theory]
        [InlineData(2, 2, 1e-3, 1e-4)]
        [InlineData(2, 5, 1e-2, 1e-5)]
        [InlineData(3, 2, 1e-4, 1e-4)]
        public void CubesThatTouch_WithCopies_ComeOutExact(int cells, int every, double apart, double noise)
        {
            DMesh3 loose = TouchingCubes(cells, every, apart, noise);
            MeshRobustRepair repair = Repaired(loose);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
            Assert.InRange(Invariance.Volume(repair.Mesh), 1999.8, 2000.2);
            int copies = loose.TriangleCount - 2 * 12 * cells * cells;
            Assert.InRange(repair.RepeatedTrianglesDropped, 0.8 * copies, copies);
        }

        static readonly Lazy<MeshRobustRepair> TouchingCubesPlain = new Lazy<MeshRobustRepair>(() => Repaired(TouchingCubes(2, 5, 1e-2, 1e-5)));
        public static IEnumerable<object[]> Frames() { return Similarity.All().Select(s => new object[] { s.Name }); }

        [Theory]
        [MemberData(nameof(Frames))]
        public void CubesThatTouch_WithCopies_InEveryFrame(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            MeshRobustRepair plain = TouchingCubesPlain.Value, repair = Repaired(Invariance.Transformed(TouchingCubes(2, 5, 1e-2, 1e-5), s));
            DMesh3 back = Invariance.MappedBack(repair.Mesh, s);
            Assert.InRange(Invariance.Volume(back), 1999.8, 2000.2);
            Assert.Equal(plain.RepeatedTrianglesDropped, repair.RepeatedTrianglesDropped);
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(plain.Mesh, back));
        }

        [Fact]
        public void CubesThatTouch_WithCopies_Twice()
        {
            MeshRobustRepair plain = TouchingCubesPlain.Value, again = new MeshRobustRepair(TouchingCubes(2, 5, 1e-2, 1e-5));
            for (int run = 0; run < 2; ++run) {
                again.Mesh = TouchingCubes(2, 5, 1e-2, 1e-5);
                Assert.True(again.Apply());
                Assert.Equal("", Invariance.Difference(plain.Mesh, again.Mesh));
                Assert.Equal(plain.RepeatedTrianglesDropped, again.RepeatedTrianglesDropped);
            }
        }

        // the copies are left out of another mesh: a cancelled repair gives back the file
        [Fact]
        public void ACancelledRepair_KeepsTheCopies()
        {
            DMesh3 loose = TouchingCubes(2, 5, 1e-2, 1e-5);
            int asked = 0;
            var repair = new MeshRobustRepair(new DMesh3(loose)) { CancelF = () => ++asked > 3 };
            Assert.False(repair.Apply());
            Assert.Equal(loose.TriangleCount, repair.Mesh.TriangleCount);
            Assert.True(repair.RepeatedTrianglesDropped > 0);
        }

        // a wall that runs the other way is a copy only within a millionth of the edges: this one is at 4 millionths
        [Fact]
        public void AWallAgainstAnother_IsNoCopy()
        {
            Assert.Equal(23, MeshRobustRepair.OrientedReference(Loose(Cube("wall", 5e-5), 0, 13)).TriangleCount);
        }

        // the wall between two that run the same way can be of the same open plate, or of a smaller open piece
        [Fact]
        public void TheWallBetween_CountsAlsoInAnOpenPiece()
        {
            DMesh3 plates = Box(Vector3d.Zero, new Vector3d(20, 20, 0.02), false);
            MeshEditor.Append(plates, Box(new Vector3d(0, 0, 0.04), new Vector3d(20, 20, 0.06), false));
            foreach (int t in plates.TriangleIndices().Where(t => t >= 12 && Math.Abs(plates.GetTriNormal(t).z) > 0.9))
                Assert.Equal(23, MeshRobustRepair.OrientedReference(Loose(plates, 0, t)).TriangleCount);
            // (a plate close under the top of a body: its other side, here cut into the same triangles, is nearer than that, though not between the two)
            DMesh3 under = Box(Vector3d.Zero, 20 * Vector3d.One, false), plate = Box(new Vector3d(0, 0, 19.89), new Vector3d(20, 20, 19.94), false);
            foreach (int t in plate.TriangleIndices().ToArray()) {
                if (plate.GetTriNormal(t).z < -0.9) plate.RemoveTriangle(t);
                if (plate.IsTriangle(t) == false || plate.GetTriNormal(t).z < 0.9) continue;
                Vector3d down = new Vector3d(0, 0, -0.05);
                plate.AppendTriangle(plate.AppendVertex(plate.GetTriVertex(t, 0) + down), plate.AppendVertex(plate.GetTriVertex(t, 2) + down), plate.AppendVertex(plate.GetTriVertex(t, 1) + down));
            }
            MeshEditor.Append(under, plate);
            Assert.Equal(23, MeshRobustRepair.OrientedReference(Loose(under, 0, under.TriangleIndices().First(t => t >= 12 && Math.Abs(under.GetTriNormal(t).x) > 0.9))).TriangleCount);
            // (three walls, the second without its top, the third without half its bottom: only behind the missing top nothing shows that the third is no copy of the first)
            DMesh3 walls = Cube("wall", 0.01);
            MeshEditor.Append(walls, Box(0.02 * Vector3d.One, 19.98 * Vector3d.One, false));
            int[] missing = walls.TriangleIndices().Where(t => t >= 12 && t < 24 && walls.GetTriCentroid(t).z > 19.9).Append(walls.TriangleIndices().First(t => t >= 24 && walls.GetTriCentroid(t).z < 0.1)).ToArray();
            Assert.Equal(12 + 10 + 9, MeshRobustRepair.OrientedReference(Loose(walls, 0, missing)).TriangleCount);
            // with a fourth wall, open too, there is one that runs against the third as near on its other side (the fourth itself has none behind the half that the third lacks)
            MeshEditor.Append(walls, Box(0.03 * Vector3d.One, 19.97 * Vector3d.One, true));
            missing = missing.Concat(walls.TriangleIndices().Where(t => t >= 36 && walls.GetTriCentroid(t).x < 0.1)).ToArray();
            Assert.Equal(12 + 10 + 11 + 9, MeshRobustRepair.OrientedReference(Loose(walls, 0, missing)).TriangleCount);
        }

        // and it can be cut into other triangles, some of them missing in front of the middle or everywhere else
        [Theory]
        [InlineData(0, 2, 0)]
        [InlineData(2, 99, 1)]      // (nothing is left before the other half of the top)
        public void TheWallBetween_CountsAlsoWithOtherTriangles(double from, double to, int lost)
        {
            DMesh3 walls = Box(Vector3d.Zero, 20 * Vector3d.One, false), second = new GridBox3Generator { Box = new Box3d(10 * Vector3d.One, 9.99 * Vector3d.One), EdgeVertices = 5, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(second) > 0) second.ReverseOrientation();
            MeshEditor.Append(walls, second);
            int first = walls.TriangleCount;
            MeshEditor.Append(walls, Box(0.02 * Vector3d.One, 19.98 * Vector3d.One, false));
            Vector3d middle = walls.GetTriCentroid(walls.TriangleIndices().First(t => t >= first && walls.GetTriCentroid(t).z > 19.9));
            int[] missing = walls.TriangleIndices().Where(t => t >= 12 && t < first && walls.GetTriCentroid(t).z > 19.9 && walls.GetTriCentroid(t).Distance(middle) >= from && walls.GetTriCentroid(t).Distance(middle) < to).Append(walls.TriangleIndices().First(t => t >= first && walls.GetTriCentroid(t).z < 0.1)).ToArray();
            Assert.InRange(missing.Length, 2, first - 13);
            Assert.Equal(walls.TriangleCount - missing.Length - lost, MeshRobustRepair.OrientedReference(Loose(walls, 0, missing)).TriangleCount);
        }

        // nor does a sheet that runs across count, eg a rib
        [Fact]
        public void ACopyBesideARib_IsLeftOut()
        {
            DMesh3 input = Loose(Box(Vector3d.Zero, 20 * Vector3d.One, false));
            int top = input.TriangleIndices().First(t => input.GetTriCentroid(t).z > 19.9);
            Vector3d by = new Vector3d(0.1, 0, 0), c = input.GetTriCentroid(top) + 0.5 * by;
            input.AppendTriangle(input.AppendVertex(input.GetTriVertex(top, 0) + by), input.AppendVertex(input.GetTriVertex(top, 1) + by), input.AppendVertex(input.GetTriVertex(top, 2) + by));
            input.AppendTriangle(input.AppendVertex(c + new Vector3d(0, -3, -3)), input.AppendVertex(c + new Vector3d(0, 3, -3)), input.AppendVertex(c + new Vector3d(0, 0, 3)));
            Assert.Equal(12 + 1, MeshRobustRepair.OrientedReference(input).TriangleCount);
        }

        // a face of a second body that touches there is no wall between a triangle and its copy
        [Fact]
        public void ACopyWhereAnotherBodyTouches_IsLeftOut()
        {
            DMesh3 two = Box(Vector3d.Zero, 20 * Vector3d.One, false);
            MeshEditor.Append(two, Box(new Vector3d(20, 0, 0), new Vector3d(40, 20, 20), false));
            Assert.Equal(MeshRobustRepair.OrientedReference(Loose(two)).TriangleCount, MeshRobustRepair.OrientedReference(Doubled(two, t => t < 12, 0.01, 0, t => false, false)).TriangleCount);
        }

        // farther apart than a hundredth of the edges two walls that run the same way are two walls, also without one between them
        [Fact]
        public void AWallFartherAwayThanAHundredth_IsNoCopy()
        {
            DMesh3 two = Box(Vector3d.Zero, 20 * Vector3d.One, false);
            MeshEditor.Append(two, Box(0.3 * Vector3d.One, 19.7 * Vector3d.One, false));
            Assert.Equal(23, MeshRobustRepair.OrientedReference(Loose(two, 0, 13)).TriangleCount);
        }
    }
}
