using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #4680: walls that lie nearer to each other than the weld of the repair's reading become one, and the space between them is filled. The surface is all there, so only the volume shows it </summary>
    public class MeshRobustRepairCloseWallsTests
    {
        static DMesh3 Box(double half, int n, bool inward = false)
        {
            var m = new DMesh3(new GridBox3Generator { Box = new Box3d(Vector3d.Zero, half * Vector3d.One), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
            if (inward) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Shell(double wall, int n)
        {
            DMesh3 m = Box(5, n);
            MeshEditor.Append(m, Box(5 - wall, n, true));
            return m;
        }
        // every triangle by itself, with noise on its corners, the first ones missing, and a copy of every so many a little apart
        static DMesh3 Loose(DMesh3 m, double noise = 0, int missing = 0, int every = 0, double apart = 0)
        {
            var random = new Random(3);
            Func<double, Vector3d> any = r => r * new Vector3d(2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1, 2 * random.NextDouble() - 1);
            var l = new DMesh3();
            foreach (int t in m.TriangleIndices().Skip(missing))
                for (int k = 0; k < (every > 0 && t % every == 0 ? 2 : 1); ++k) {
                    Vector3d move = k * apart * new Vector3d(0.6, -0.5, 0.62);
                    l.AppendTriangle(l.AppendVertex(m.GetTriVertex(t, 0) + move + any(noise)), l.AppendVertex(m.GetTriVertex(t, 1) + move + any(noise)), l.AppendVertex(m.GetTriVertex(t, 2) + move + any(noise)));
                }
            return l;
        }
        static MeshRobustRepair Repaired(DMesh3 m, bool mark = true)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { MarkLostSurface = mark };
            Assert.True(r.Apply(), r.ResultReason);
            return r;
        }

        [Theory]
        [InlineData(0.012)]
        [InlineData(0.003)]
        public void AThinShellThatIsFilled_HasAMark(double wall)
        {
            DMesh3 m = Loose(Shell(wall, 1), 3e-7);
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair r = Repaired(Invariance.Transformed(m, s));
                Assert.InRange(Invariance.Volume(Invariance.MappedBack(r.Mesh, s)), 990, 2000);     // (its own volume is 7.2 or 1.8: if this fails, the shell is not filled any more. Small and far from the origin both walls become solids)
                Assert.Equal(MeshRobustRepair.Losses.NarrowSpace, r.ResultLosses);
            }
            // (only the mark differs)
            MeshRobustRepair marked = Repaired(m), plain = Repaired(m, false);
            Assert.Equal(MeshRobustRepair.Losses.None, plain.ResultLosses);
            Assert.Equal((plain.ResultPath, plain.Mesh.TriangleCount, Invariance.Volume(plain.Mesh)), (marked.ResultPath, marked.Mesh.TriangleCount, Invariance.Volume(marked.Mesh)));
        }

        // right results: a solid, a solid stored twice, a shell whose walls the repair keeps apart, a hollow space, each with a triangle missing or not
        [Theory]
        [InlineData(0, 1, 1)]
        [InlineData(0, 1, 0)]
        [InlineData(0, 0, 1)]
        [InlineData(1, 0, 0)]
        [InlineData(1, 0, 1)]
        [InlineData(1, 5, 0)]
        [InlineData(3, 5, 0)]
        public void ARightResult_HasNone(double wall, int every, int missing)
        {
            MeshRobustRepair r = Repaired(Loose(wall > 0 ? Shell(wall, 2) : Box(5, 2), 1e-7, missing, every, 1e-4));
            Assert.InRange(Invariance.Volume(r.Mesh) / (1000 - (wall > 0 ? Math.Pow(10 - 2 * wall, 3) : 0)), 0.98, 1.02);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses & (MeshRobustRepair.Losses.NarrowSpace | MeshRobustRepair.Losses.ThickenedSurface));
        }

        [Fact]
        public void TheReadingKeepsBothWalls_AndNoCopy()
        {
            DMesh3 shell = Shell(0.012, 2);
            foreach (DMesh3 m in new[] { Loose(shell), Loose(shell, 3e-7), Loose(shell, 0, 0, 3, 1e-5), Loose(shell, 1e-6, 0, 1, 1e-3) }) {
                DMesh3 read = MeshRobustRepairCloseWalls.Read(m);
                Assert.Equal((96, true), (read.TriangleCount, read.IsClosed()));
                Assert.InRange(Invariance.Volume(read), 7.1, 7.3);
            }
            Assert.Equal((96, 7.1827), (MeshRobustRepairCloseWalls.Read(shell).TriangleCount, Math.Round(Invariance.Volume(MeshRobustRepairCloseWalls.Read(shell)), 4)));
            Assert.Null(MeshRobustRepairCloseWalls.Read(new DMesh3()));
        }

        // a hollow body and a copy of it a little apart; other: the squares of the copy's inner wall are cut along the other diagonal; split: one of its triangles is three
        static DMesh3 HollowBodyTwice(double wall, double apart, bool other = false, bool split = false)
        {
            DMesh3 body = Shell(wall, 2), inner = Box(5 - wall, 2, true), copy = Box(5, 2);
            if (other)
                foreach (int e in inner.EdgeIndices().ToArray()) {
                    Index2i ev = inner.GetEdgeV(e);
                    Vector3d along = inner.GetVertex(ev.a) - inner.GetVertex(ev.b);
                    if ((Math.Abs(along.x) < 1e-9 ? 1 : 0) + (Math.Abs(along.y) < 1e-9 ? 1 : 0) + (Math.Abs(along.z) < 1e-9 ? 1 : 0) == 1)
                        Assert.Equal(MeshResult.Ok, inner.FlipEdge(e, out _));
                }
            if (split)
                Assert.Equal(MeshResult.Ok, inner.PokeTriangle(0, out _));
            MeshEditor.Append(copy, inner);
            MeshTransforms.Translate(copy, apart * new Vector3d(1, 0.7, 0.3));
            MeshEditor.Append(body, copy);
            return body;
        }

        // the repair takes the hollow walls of the two for a wall and its copy and fills the space. Shared corners: nothing is open, and the file itself seems to hold twice as much
        [Fact]
        public void AHollowBodyStoredTwice_ThatIsFilled_HasAMark()
        {
            MeshRobustRepair r = Repaired(HollowBodyTwice(1, 1e-6));
            Assert.InRange(Invariance.Volume(r.Mesh), 990, 1010);       // (its own volume is 488: if this fails, it is not filled any more)
            Assert.Equal(MeshRobustRepair.Losses.NarrowSpace, r.ResultLosses);
        }

        [Theory]
        [InlineData(1e-4, true)]
        [InlineData(3e-3, true)]
        [InlineData(3e-3, false)]
        public void AHollowBodyStoredTwice_ThatIsRight_HasNone(double apart, bool other)
        {
            MeshRobustRepair r = Repaired(Loose(HollowBodyTwice(1, apart, other)));
            Assert.InRange(Invariance.Volume(r.Mesh), 480, 496);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        // all closed copies are left out, or none: without the outer wall alone the file would seem to hold less than one body
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheReadingLeavesOutClosedWalls_AllOrNone(bool loose)
        {
            DMesh3 same = HollowBodyTwice(1, 1e-4), other = HollowBodyTwice(1, 1e-4, true);
            Assert.Equal(96, MeshRobustRepairCloseWalls.Read(loose ? Loose(same) : same).TriangleCount);
            // (the two walls of a thin shell have the same box too, but run against each other: no pair)
            DMesh3 thin = HollowBodyTwice(0.012, 1e-5);
            Assert.Equal(96, MeshRobustRepairCloseWalls.Read(loose ? Loose(thin) : thin).TriangleCount);
            foreach (DMesh3 m in new[] { other, HollowBodyTwice(1, 1e-4, split: true) }) {
                DMesh3 read = MeshRobustRepairCloseWalls.Read(loose ? Loose(m) : m);
                Assert.Equal(m.TriangleCount, read.TriangleCount);
            }
        }

        // the reading turns the triangles of a part the same way: else those that run the wrong way take from its volume, and a right result seems too large
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TrianglesThatRunTheWrongWay_AreTurnedInTheReading(bool loose)
        {
            DMesh3 m = loose ? Loose(Box(5, 4)) : Box(5, 4);
            foreach (int t in m.TriangleIndices().Where(t => t % 5 == 0).ToArray())
                m.ReverseTriOrientation(t);
            DMesh3 read = MeshRobustRepairCloseWalls.Read(m);
            Assert.Equal((192, true), (read.TriangleCount, read.IsClosed()));
            Assert.InRange(Math.Abs(Invariance.Volume(read)), 999.999, 1000.001);
            Assert.False(MeshRobustRepairThickened.IsMuchThicker(read, Box(5, 1)));
        }

        // three thin plates on each other, the bottom of the middle one with a hole: through it its top sees the top of the plate below, which runs the same way. The bottom of the plate above is nearer and runs against it, so it is a wall and no copy
        [Fact]
        public void AWallSeenThroughAHole_IsNoCopy()
        {
            const double u = 0.002;
            var m = new DMesh3();
            for (int k = 0; k < 3; ++k) {
                var plate = new DMesh3(new GridBox3Generator { Box = new Box3d(new Vector3d(0, 0, 2 * k * u), new Vector3d(1, 1, u / 2)), EdgeVertices = 3, NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);
                if (k == 1)
                    foreach (int t in plate.TriangleIndices().Where(t => plate.GetTriNormal(t).z < -0.5 && plate.GetTriCentroid(t).x < 0 && plate.GetTriCentroid(t).y < 0).ToArray())
                        Assert.Equal(MeshResult.Ok, plate.RemoveTriangle(t));
                if (k == 2)
                    MeshTransforms.Rotate(plate, Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 90));        // (its bottom is cut along the same diagonals as the top below it)
                MeshEditor.Append(m, plate);
            }
            DMesh3 read = MeshRobustRepairCloseWalls.Read(Loose(m));
            Assert.Equal(m.TriangleCount, read.TriangleCount);
        }

        // one body stored twice, once inside out: neither is a hollow space in the other
        [Fact]
        public void ABodyAndItsInsideOutCopy_AreNoHollowSpace()
        {
            DMesh3 m = Box(5, 2), turned = Box(5, 1, true), result = Box(5, 1);
            MeshEditor.Append(m, turned);
            Assert.False(MeshRobustRepairThickened.IsMuchThicker(m, result));
            m = Box(5, 2);
            MeshEditor.Append(m, Box(4.999, 1, true));
            Assert.True(MeshRobustRepairThickened.IsMuchThicker(m, result));
        }

        // a band bent to an eight: its halves run against each other, and its volume says nearly nothing
        [Fact]
        public void APartWhoseHalvesCancelOut_HoldsBoth()
        {
            var eight = new DMesh3();
            for (int i = 0; i < 16; ++i)
                for (int j = 0; j < 2; ++j)
                    eight.AppendVertex(new Vector3d(2 * Math.Cos((i + 0.5) * Math.PI / 8), j, Math.Sin((i + 0.5) * Math.PI / 4)));
            int front = eight.AppendVertex(Vector3d.Zero), back = eight.AppendVertex(Vector3d.AxisY);
            for (int i = 0; i < 16; ++i) {
                int a = 2 * i, b = 2 * ((i + 1) % 16);
                eight.AppendTriangle(a, a + 1, b + 1);
                eight.AppendTriangle(a, b + 1, b);
                eight.AppendTriangle(front, a, b);
                eight.AppendTriangle(back, b + 1, a + 1);
            }
            Assert.True(eight.IsClosed());
            Assert.InRange(Invariance.Volume(eight), -0.01, 0.01);
            DMesh3 same = Box(0.83, 1), large = Box(1, 1);      // (4.6 and 8: each half holds about 2.4, so both are needed)
            Assert.False(MeshRobustRepairThickened.IsMuchThicker(eight, same));
            Assert.True(MeshRobustRepairThickened.IsMuchThicker(eight, large));
        }

        // the surface of unit cells in the plane, one high
        static DMesh3 Cells(params (int x, int y)[] cells)
        {
            var m = new DMesh3();
            var at = new System.Collections.Generic.Dictionary<Vector3d, int>();
            int V(double x, double y, double z)
            {
                var p = new Vector3d(x, y, z);
                return at.TryGetValue(p, out int v) ? v : at[p] = m.AppendVertex(p);
            }
            void Quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            foreach ((int x, int y) in cells) {
                Quad(V(x, y, 1), V(x + 1, y, 1), V(x + 1, y + 1, 1), V(x, y + 1, 1));
                Quad(V(x, y, 0), V(x, y + 1, 0), V(x + 1, y + 1, 0), V(x + 1, y, 0));
                if (!cells.Contains((x, y - 1))) Quad(V(x, y, 0), V(x + 1, y, 0), V(x + 1, y, 1), V(x, y, 1));
                if (!cells.Contains((x + 1, y))) Quad(V(x + 1, y, 0), V(x + 1, y + 1, 0), V(x + 1, y + 1, 1), V(x + 1, y, 1));
                if (!cells.Contains((x, y + 1))) Quad(V(x + 1, y + 1, 0), V(x, y + 1, 0), V(x, y + 1, 1), V(x + 1, y + 1, 1));
                if (!cells.Contains((x - 1, y))) Quad(V(x, y + 1, 0), V(x, y, 0), V(x, y, 1), V(x, y + 1, 1));
            }
            Assert.True(m.IsClosed());
            return m;
        }

        // an inside-out box in the notch of a U: its box lies in that of the U, but the U is not around it. The repair turns it
        [Fact]
        public void AnInsideOutPartInANotch_IsNoHollowSpace()
        {
            DMesh3 u = Cells((0, 0), (1, 0), (2, 0), (0, 1), (2, 1), (0, 2), (2, 2)), file = new DMesh3(u), right = new DMesh3(u), box = Cells((0, 0));
            MeshTransforms.Scale(box, new Vector3d(0.8, 1.8, 0.8), Vector3d.Zero);
            MeshTransforms.Translate(box, new Vector3d(1.1, 1.1, 0.1));
            MeshEditor.Append(right, box);
            box.ReverseOrientation();
            MeshEditor.Append(file, box);
            Assert.False(MeshRobustRepairThickened.IsMuchThicker(file, right));     // (7 + 1.15)
            MeshRobustRepair r = Repaired(Loose(file));
            Assert.InRange(Invariance.Volume(r.Mesh), 8.1, 8.2);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }
    }
}
