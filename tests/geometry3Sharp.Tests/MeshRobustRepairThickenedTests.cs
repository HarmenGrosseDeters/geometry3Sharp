using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #3838: a flat sheet that the wrap or the grid step turned into a thin plate is marked (Losses.ThickenedSurface), a true thin wall is not </summary>
    public class MeshRobustRepairThickenedTests
    {
        const MeshRobustRepair.Losses Thickened = MeshRobustRepair.Losses.ThickenedSurface;

        static DMesh3 Box(Vector3d center, Vector3d half, int n = 6) => new GridBox3Generator { Box = new Box3d(center, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();

        static DMesh3 Sheet(Vector3d o, Vector3d u, Vector3d v, int n = 4)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    m.AppendVertex(o + u * i / n + v * j / n);
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j, b = a + n + 1;
                    m.AppendTriangle(a, b, b + 1);
                    m.AppendTriangle(a, b + 1, a + 1);
                }
            }
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        static DMesh3 Without(DMesh3 m, Func<int, bool> gone)
        {
            m = new DMesh3(m);
            foreach (int t in m.TriangleIndices().Where(gone).ToArray())
                m.RemoveTriangle(t);
            return m;
        }

        // two solids and a flat sheet beside them, 4 % of the area
        static DMesh3 SolidsAndSheet() =>
            Join(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), Box(new Vector3d(0, 14, 0), new Vector3d(3, 3, 3)), Sheet(new Vector3d(9, -3, -3), new Vector3d(6, 0, 0), new Vector3d(0, 6, 1)));

        static double SheetShare(DMesh3 m) => m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 8).Sum(m.GetTriArea) / m.TriangleIndices().Sum(m.GetTriArea);

        // (a coarser wrap of the same shape takes a tenth of the time)
        static MeshRobustRepair Repair(DMesh3 m) => new MeshRobustRepair(new DMesh3(m)) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300, SolidifyResolution = 48 };

        [Fact]
        public void SolidsBesideOneSheet_AreMarked_AndTheMeshIsTheSame()
        {
            DMesh3 m = SolidsAndSheet();
            MeshRobustRepair r = Repair(m), off = Repair(m);
            off.MarkLostSurface = false;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(Thickened, r.ResultLosses);
            Assert.InRange(r.ThickenedSurfaceShare, 0.85 * SheetShare(m), 1.02 * SheetShare(m));
            Assert.True(off.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, off.ResultLosses);
            Assert.True(double.IsNaN(off.ThickenedSurfaceShare));
            Assert.True(r.Mesh.IsSameMesh(off.Mesh, true));
            Assert.Equal(off.ResultPath, r.ResultPath);
        }

        // a thin wafer with an open flat space inside became a plate hundreds of times as thick, without a mark (#4681)
        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        [InlineData(0.25)]
        public void AWaferThatTheWrapMakesThick_IsMarked(double scale)
        {
            DMesh3 space = Box(new Vector3d(5.1, 5.1, 0.0005), new Vector3d(5, 5, 0.0002), 2);
            space.ReverseOrientation();
            DMesh3 m = Join(Box(new Vector3d(5.1, 5.1, 0.0005), new Vector3d(5.1, 5.1, 0.0005), 2), Without(space, t => space.GetTriCentroid(t).z > 0.00069));
            MeshTransforms.Scale(m, scale);
            var r = new MeshRobustRepair(m);
            if (r.Apply() && Math.Abs(Invariance.Volume(r.Mesh)) > 0.2 * scale * scale * scale)
                Assert.Equal(Thickened, r.ResultLosses & Thickened);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
        }

        // the volume of the solids is that of the closed parts, a rim closed flat, without the hollow spaces, whichever way the parts run
        [Fact]
        public void MuchThicker_IsMoreThanAQuarterOverTheSolids()
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(5, 5, 0.5)), space = Box(Vector3d.Zero, new Vector3d(4, 4, 0.25));      // 100 and 32
            DMesh3 around = new DMesh3(space);
            around.ReverseOrientation();
            DMesh3 shell = Join(plate, around), turned = new DMesh3(shell), beside = Join(plate, Box(new Vector3d(20, 0, 0), new Vector3d(5, 5, 0.5)));
            turned.ReverseOrientation();
            bool thicker(DMesh3 read, double volume) => MeshRobustRepairThickened.IsMuchThicker(read, Box(Vector3d.Zero, new Vector3d(5, 5, volume / 200)));
            foreach ((DMesh3 read, double solid) in new[] { (plate, 100.0), (shell, 68.0), (turned, 68.0), (beside, 200.0),
                (Without(plate, t => plate.GetTriCentroid(t).z > 0.49 && plate.GetTriCentroid(t).x > 0), 100.0),      // half of the top gone, 20 % of the area
                (Without(plate, t => plate.GetTriCentroid(t).z > 0.49 && plate.GetTriCentroid(t).x > 3 || plate.GetTriCentroid(t).z < -0.49 && plate.GetTriCentroid(t).x < -3), 100.0),      // two openings: each has its own middle
                (Without(beside, t => Math.Abs(beside.GetTriCentroid(t).x - 20) < 4 && beside.GetTriCentroid(t).z > 0.49 || beside.GetTriCentroid(t).z < -0.49 && beside.GetTriCentroid(t).x < 0), 200.0) }) {
                Assert.False(thicker(read, 1.2 * solid));
                Assert.True(thicker(read, 1.3 * solid));
            }
            // of a second cube only three faces are left: it can be a whole one. Its volume is not known, but it is at most that of its box, in every direction
            DMesh3 two = Join(Box(Vector3d.Zero, 2 * Vector3d.One), Box(new Vector3d(9, 0, 0), 2 * Vector3d.One));
            DMesh3 corner = Without(two, t => two.GetTriCentroid(t).x > 10.99 || two.GetTriCentroid(t).x > 5 && Math.Max(two.GetTriCentroid(t).y, two.GetTriCentroid(t).z) > 1.99);
            foreach (double angle in new[] { 0.0, 37 }) {
                DMesh3 m = new DMesh3(corner);
                MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, angle));
                Assert.False(thicker(m, 1.2 * 128));
                Assert.True(thicker(m, 1.6 * 128));
            }
            // a part in a larger one is a hollow space only if it runs against it and its openings are small, and one beside it never is
            DMesh3 against = new DMesh3(plate), lidless = Without(around, t => around.GetTriCentroid(t).z > 0.24), aside = new DMesh3(around);
            against.ReverseOrientation();
            MeshTransforms.Translate(aside, new Vector3d(20, 0, 0));
            DMesh3 oblong = Box(Vector3d.Zero, new Vector3d(5, 2.5, 0.5)), leaning = Without(oblong, t => oblong.GetTriCentroid(t).z > 0.49), pyramid = Box(Vector3d.Zero, 5 * Vector3d.One, 11);
            MeshTransforms.Rotate(leaning, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            MeshTransforms.Translate(leaning, new Vector3d(20, 0, 0));
            foreach (int v in pyramid.VertexIndices()) {
                Vector3d p = pyramid.GetVertex(v);
                pyramid.SetVertex(v, new Vector3d(p.x * (5 - p.z) / 10, p.y * (5 - p.z) / 10, p.z));
            }
            double whole = Invariance.Volume(pyramid);      // (a third of its box; a tenth of its surface is open)
            pyramid = Without(pyramid, t => pyramid.GetTriCentroid(t).z < -4.99 && Math.Max(Math.Abs(pyramid.GetTriCentroid(t).x), Math.Abs(pyramid.GetTriCentroid(t).y)) < 3);
            foreach ((DMesh3 read, double solid) in new[] { (Join(plate, space), 132.0), (Join(plate, aside), 132.0), (Join(plate, lidless), 132.0), (Join(against, lidless), 132.0), (Join(plate, leaning), 150.0), (pyramid, whole) }) {
                Assert.False(thicker(read, 1.2 * solid));
                Assert.True(thicker(read, 1.3 * solid));
            }
            // (a sheet has no volume to compare with; neither has the plate without its top and bottom: three quarters of it are guessed)
            Assert.False(thicker(Sheet(Vector3d.Zero, new Vector3d(5, 0, 0), new Vector3d(0, 5, 0)), 10));
            Assert.False(thicker(Without(plate, t => Math.Abs(plate.GetTriCentroid(t).z) > 0.49), 1000));
        }

        // Loose triangles, all of them stored twice, some copies running the other way: a plate 0.012 thick (110), and a shell 0.003 thick with a triangle missing and one turned (118). The wrap makes them two to three times as thick.
        [Theory]
        [InlineData(110)]
        [InlineData(118)]
        public void AThinSolidStoredTwice_ThatTheWrapMakesThick_IsMarked(int seed)
        {
            DMesh3 m = StoredTwice(seed, out double volume);
            var r = new MeshRobustRepair(m) { WrapInput = MeshRobustRepair.InputWraps.None, SolidifyResolution = 16, WrapRelativeAlpha = 80, WrapRelativeOffset = 800 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(Math.Abs(Invariance.Volume(r.Mesh)) > 1.5 * volume);
            Assert.Equal(Thickened, r.ResultLosses & Thickened);
        }

        // cubes (kind 0), shells (1) and plates (2) of 10, as loose triangles with rounding, copies, missing and turned ones
        static DMesh3 StoredTwice(int seed, out double volume)
        {
            var random = new Random(seed * 31 + 7);
            int n = 1 + random.Next(3), kind = seed % 3;
            double wall = new[] { 0.003, 0.012, 0.12, 1 }[random.Next(4)], edge = 10.0 / n;
            double noise = edge * new[] { 0, 1e-10, 1e-7, 3e-6, 1e-4, 1e-3 }[random.Next(6)], apart = edge * new[] { 1e-10, 1e-7, 1e-5, 3.5e-4, 3e-3 }[random.Next(5)], share = new[] { 0, 0.1, 0.4, 1 }[random.Next(4)];
            int missing = random.Next(3), turned = random.Next(4) == 0 ? 1 : 0;
            DMesh3 body = Box(Vector3d.Zero, new Vector3d(5, 5, kind == 2 ? wall / 2 : 5), n + 1);
            volume = kind == 2 ? 100 * wall : 1000;
            if (kind == 1) {
                DMesh3 inner = Box(Vector3d.Zero, (5 - wall) * Vector3d.One, n + 1);
                inner.ReverseOrientation();
                MeshEditor.Append(body, inner);
                volume -= Math.Pow(10 - 2 * wall, 3);
            }
            if (kind > 0) noise = Math.Min(noise, 1e-3 * wall);
            if (seed % 2 == 1) MeshTransforms.Rotate(body, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37));
            Vector3d move() => 2 * new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            int[] ids = body.TriangleIndices().ToArray();
            int other = turned == 0 ? -1 : ids[random.Next(ids.Length)];
            int[] gone = ids.OrderBy(t => random.Next()).Take(missing).ToArray();
            var loose = new DMesh3();
            foreach (int t in ids) {
                Vector3d[] p = Enumerable.Range(0, 3).Select(j => body.GetTriVertex(t, j) + noise * move()).ToArray();
                if (t == other) (p[0], p[1]) = (p[1], p[0]);
                bool twice = random.NextDouble() < share;
                Vector3d by = twice ? apart * move().Normalized : Vector3d.Zero;
                if (gone.Contains(t)) continue;
                loose.AppendTriangle(loose.AppendVertex(p[0]), loose.AppendVertex(p[1]), loose.AppendVertex(p[2]));
                if (twice == false) continue;
                int a = loose.AppendVertex(p[0] + by), b = loose.AppendVertex(p[1] + by), c = loose.AppendVertex(p[2] + by);
                if (seed % 5 == 0 && t % 2 == 0) loose.AppendTriangle(b, a, c); else loose.AppendTriangle(a, b, c);
            }
            return loose;
        }

        // under 1 % of the area: in the number, without a mark
        [Fact]
        public void ASmallSheet_IsInTheNumberOnly()
        {
            DMesh3 m = Join(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), Sheet(new Vector3d(9, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), 2));
            var r = new MeshRobustRepair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            Assert.InRange(r.ThickenedSurfaceShare, 0.4 * SheetShare(m), 1.6 * SheetShare(m));
        }

        // the grid step: a tray with a wall of 0.7 % of the diagonal and no lid has no solid to speak of; two crossing solids with holes and a box with a decal have
        [Fact]
        public void TheGridStep_IsAskedToo()
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(5, 5, 0.05));
            var r = new MeshRobustRepair(Without(plate, t => plate.GetTriCentroid(t).z > 0.0499)) { ExactResolve = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.Equal(Thickened, r.ResultLosses & Thickened);
            Assert.True(r.ThickenedSurfaceShare > 0.9, r.ThickenedSurfaceShare.ToString());

            DMesh3 crossing = Join(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), Box(new Vector3d(4, 4, 4), new Vector3d(5, 5, 5)));
            foreach (DMesh3 solid in new[] { Without(crossing, t => t % 40 == 0), Join(Without(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), t => t % 40 == 0), Sheet(new Vector3d(-2, -2, 5.001), new Vector3d(4, 0, 0), new Vector3d(0, 4, 0))) }) {
                r = new MeshRobustRepair(solid) { ExactResolve = false, SolidifyResolution = 48 };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
                Assert.Equal(0, r.ThickenedSurfaceShare);
                Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            }
        }

        static double Share(DMesh3 given, DMesh3 result) => MeshRobustRepairThickened.Share(given, result, null);

        // the measure by itself, on results made by hand
        [Fact]
        public void OnlyASheetInAPlate_Counts()
        {
            DMesh3 sheet = Sheet(new Vector3d(-5, -5, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0));
            // (diagonal 14.1: 2 % are 0.28, 0.5 % are 0.07)
            Assert.Equal(1, Share(sheet, Box(Vector3d.Zero, new Vector3d(5.1, 5.1, 0.1))));
            Assert.Equal(1, Share(sheet, Box(new Vector3d(0, 0, 0.15), new Vector3d(5.1, 5.1, 0.1))));       // (the grid can run a little beside the sheet)
            Assert.Equal(0, Share(sheet, Box(new Vector3d(0, 0, 0.18), new Vector3d(5.1, 5.1, 0.1))));
            Assert.Equal(0, Share(sheet, Box(new Vector3d(0, 0, -0.18), new Vector3d(5.1, 5.1, 0.1))));
            Assert.Equal(0, Share(sheet, Box(Vector3d.Zero, new Vector3d(5.1, 5.1, 0.3))));                 // (no thin plate)
            Assert.Equal(0, Share(sheet, Box(new Vector3d(0, 0, -5), new Vector3d(5.1, 5.1, 5))));           // (the lid of a solid)
            Assert.Equal(0.5, Share(sheet, Box(new Vector3d(2.6, 0, 0), new Vector3d(2.6, 5.1, 0.1))), 2);   // (half of it became one)
            // (two plates, the sheet in one of them: the other is passed on the way)
            Assert.Equal(1, Share(sheet, Join(Box(Vector3d.Zero, new Vector3d(5.1, 5.1, 0.05)), Box(new Vector3d(0, 0, 0.2), new Vector3d(5.1, 5.1, 0.05)))));
            Assert.Equal(0, Share(sheet, new DMesh3()));
            // (a tiny one counts as the large one does, #4412; triangles too small to have a normal are not measured, and nothing throws)
            foreach (int exponent in new[] { -40, -95, -300 }) {
                DMesh3 tiny = new DMesh3(sheet), madeTiny = Box(Vector3d.Zero, new Vector3d(5.1, 5.1, 0.1));
                MeshTransforms.Scale(tiny, Math.Pow(2, exponent));
                MeshTransforms.Scale(madeTiny, Math.Pow(2, exponent));
                Assert.Equal(exponent == -300 ? 0 : 1, Share(tiny, madeTiny));
            }

            // a closed plate bounds a solid, however thin and whichever way it is turned. So does one with holes: the wall behind a hole has the plate around it
            foreach (double half in new[] { 0.05, 0.12 }) {
                DMesh3 plate = Box(Vector3d.Zero, new Vector3d(5, 5, half), 12), made = Box(Vector3d.Zero, new Vector3d(5.01, 5.01, half + 0.01)), turned = new DMesh3(plate);
                turned.ReverseOrientation();
                Assert.Equal(0, Share(plate, made));
                Assert.Equal(0, Share(turned, made));
                Assert.InRange(Share(Without(plate, t => t % 100 == 0), made), 0, 0.005);
                Assert.InRange(Share(Without(plate, t => t % 25 == 0), made), 0, 0.005);
            }
        }

        // the wall behind a small hole looks like a sheet, but it is part of a thin solid: many such holes give no mark
        [Fact]
        public void AThinSolidWithManyHoles_IsNoSheet()
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(5, 5, 0.05), 16), made = Box(Vector3d.Zero, new Vector3d(5.01, 5.01, 0.06));
            var rnd = new Random(1);
            Assert.InRange(Share(Without(plate, t => rnd.Next(10) == 0), made), 0, 0.01);
            // (a sheet with as many holes stays one)
            DMesh3 sheet = Sheet(new Vector3d(-5, -5, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0), 15);
            Assert.Equal(1, Share(Without(sheet, t => rnd.Next(10) == 0), made));
            // (nor does the solid that a low fin stands on make the fin a part of it: only parallel surface is asked)
            DMesh3 fin = Join(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), Sheet(new Vector3d(-5, 0, 5), new Vector3d(10, 0, 0), new Vector3d(0, 0, 0.5)));
            Assert.InRange(Share(fin, Join(Box(Vector3d.Zero, new Vector3d(5.01, 5.01, 5.01)), Box(new Vector3d(0, 0, 5.3), new Vector3d(5.05, 0.05, 0.25)))), 0.006, 0.01);      // (5 of 605)
        }

        // a sheet joined to a solid along an edge is no part of its own, but a sheet all the same
        [Fact]
        public void ASheetJoinedToASolid_Counts()
        {
            // (two vertices of the box's top edge, and a flag of the same height as the box is wide)
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(5, 5, 5), 2);
            int[] top = m.VertexIndices().Where(v => m.GetVertex(v).x > 4 && m.GetVertex(v).z > 4).OrderBy(v => m.GetVertex(v).y).ToArray();
            int edge = m.FindEdge(top[0], top[1]);
            m.RemoveTriangle(m.GetEdgeT(edge).a);
            int a = m.AppendVertex(new Vector3d(5, -5, 15)), b = m.AppendVertex(new Vector3d(5, 5, 15));
            Assert.True(m.AppendTriangle(top[0], top[1], b) >= 0 && m.AppendTriangle(top[0], b, a) >= 0);
            DMesh3 made = Join(Box(Vector3d.Zero, new Vector3d(5.05, 5.05, 5.05)), Box(new Vector3d(5, 0, 10.2), new Vector3d(0.05, 5.05, 5)));
            double flag = 100 / m.TriangleIndices().Sum(m.GetTriArea);
            Assert.InRange(Share(m, made), 0.8 * flag, 1.05 * flag);
        }

        // also where it lies close above the solid, like an awning: the solid's surface is not in its plane
        [Fact]
        public void AnAwning_Counts()
        {
            // (joined along a short piece of the box's top edge, 2 long, in place of a triangle of the top: then the box under it is read as a solid as before)
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(5, 5, 5), 6);
            int[] top = m.VertexIndices().Where(v => m.GetVertex(v).x > 4.9 && m.GetVertex(v).z > 4.9 && Math.Abs(m.GetVertex(v).y) < 1.1).OrderBy(v => m.GetVertex(v).y).ToArray();
            Index2i sides = m.GetEdgeT(m.FindEdge(top[0], top[1]));
            m.RemoveTriangle(m.GetTriNormal(sides.a).z > 0.5 ? sides.a : sides.b);
            int a = m.AppendVertex(new Vector3d(5, -1, 5.42)), b = m.AppendVertex(new Vector3d(5, 1, 5.42)), c = m.AppendVertex(new Vector3d(-5, -5, 5.42)), d = m.AppendVertex(new Vector3d(-5, 5, 5.42));
            Assert.True(m.AppendTriangle(top[0], top[1], b) >= 0 && m.AppendTriangle(top[0], b, a) >= 0 && m.AppendTriangle(a, b, d) >= 0 && m.AppendTriangle(a, d, c) >= 0);
            DMesh3 made = Join(Box(Vector3d.Zero, new Vector3d(5.05, 5.05, 5.05)), Box(new Vector3d(0, 0, 5.42), new Vector3d(5.05, 5.05, 0.05)));
            double awning = 60 / m.TriangleIndices().Sum(m.GetTriArea);
            Assert.InRange(Share(m, made), 0.8 * awning, 1.05 * awning);
        }

        // a large backdrop of which the grid keeps only a scrap is a sheet, whatever became of the rest
        [Fact]
        public void AScrapOfASheet_Counts()
        {
            DMesh3 sheet = Sheet(new Vector3d(-5, -5, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0), 1);
            Assert.InRange(Share(sheet, Box(new Vector3d(-4, 0, 0), new Vector3d(0.3, 5, 0.1))), 0.05, 0.07);
        }

        // a narrow plate without its rim: its two walls bound a thin solid, although the winding number between them is low
        [Fact]
        public void ASecondWallInThePlate_IsAThinSolid()
        {
            DMesh3 box = Box(Vector3d.Zero, new Vector3d(5, 0.18, 0.08)), walls = Without(box, t => Math.Abs(box.GetTriNormal(t).z) < 0.5), made = Box(Vector3d.Zero, new Vector3d(5.01, 0.19, 0.09));
            Assert.Equal(0, Share(walls, made));
            Assert.Equal(1, Share(Without(walls, t => walls.GetTriCentroid(t).z > 0), made));
            // (and holes in them make no sheet of it)
            Assert.InRange(Share(Without(walls, t => t % 12 == 0), made), 0, 0.02);
        }

        // a solid that came back hollow has lost its inside, but its wall was no sheet
        [Fact]
        public void TheWallOfASolid_IsNoSheet()
        {
            DMesh3 box = Box(Vector3d.Zero, new Vector3d(5, 5, 5)), inner = Box(Vector3d.Zero, new Vector3d(4.9, 4.9, 4.9));
            inner.ReverseOrientation();
            Assert.Equal(0, Share(box, Join(Box(Vector3d.Zero, new Vector3d(5.01, 5.01, 5.01)), inner)));
        }

        [Fact]
        public void AClosedInput_IsNotMeasured()
        {
            var r = new MeshRobustRepair(Join(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), Box(new Vector3d(4, 4, 4), new Vector3d(5, 5, 5)))) { ExactResolve = false, SolidifyResolution = 48 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.True(double.IsNaN(r.ThickenedSurfaceShare));
        }

        // a front and a back joined at the rim: closed, but a sheet
        [Fact]
        public void AClosedSheetOfTwoSides_IsMeasured()
        {
            const int n = 8;
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(5, 5, 5));
            int[,] front = new int[n + 1, n + 1], back = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i) {
                for (int j = 0; j <= n; ++j) {
                    var p = new Vector3d(9, i - 4, j - 4);
                    front[i, j] = m.AppendVertex(p);
                    back[i, j] = i % n == 0 || j % n == 0 ? front[i, j] : m.AppendVertex(p);
                }
            }
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(front[i, j], front[i + 1, j], front[i + 1, j + 1]);
                    m.AppendTriangle(front[i, j], front[i + 1, j + 1], front[i, j + 1]);
                    m.AppendTriangle(back[i, j], back[i, j + 1], back[i + 1, j]);
                    m.AppendTriangle(back[i + 1, j], back[i, j + 1], back[i + 1, j + 1]);
                }
            }
            Assert.True(m.IsClosed());
            MeshRobustRepair r = Repair(m);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal(Thickened, r.ResultLosses);
            Assert.True(r.ThickenedSurfaceShare > 0.05, r.ThickenedSurfaceShare.ToString());
        }

        // parts far apart are repaired one by one: the mark asks for the whole
        [Fact]
        public void PartsRepairedOneByOne_AreAskedToo()
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.005)), tray = Without(plate, t => plate.GetTriCentroid(t).z > 0.00499), far = new DMesh3(tray);
            MeshTransforms.Translate(far, new Vector3d(80, 0, 0));
            var r = new MeshRobustRepair(Join(tray, far)) { ExactResolve = false, SolidifyResolution = 32, WrapRelativeAlpha = 60, WrapRelativeOffset = 600, MaxClusterCountedWorkForTests = 100000000 };
            Assert.True(r.Apply(), r.ResultReason + r.ClusterStop);
            Assert.Equal(2, r.ClusterCount);
            Assert.Equal(Thickened, r.ResultLosses);
            Assert.True(r.ThickenedSurfaceShare > 0.9, r.ThickenedSurfaceShare.ToString());
        }

        // the same sheet stored with loose triangles, both ways round, or twice
        [Fact]
        public void HowTheSheetIsStored_DoesNotMatter()
        {
            DMesh3 sheet = Sheet(new Vector3d(-5, -5, 0), new Vector3d(10, 0, 0), new Vector3d(0, 10, 0)), made = Box(Vector3d.Zero, new Vector3d(5.1, 5.1, 0.1));
            var loose = new DMesh3();
            var rnd = new Random(1);
            for (int copy = 0; copy < 2; ++copy) {
                foreach (int t in sheet.TriangleIndices()) {
                    Vector3d a = Vector3d.Zero, b = a, c = a;
                    sheet.GetTriVertices(t, ref a, ref b, ref c);
                    bool turn = rnd.Next(2) == 0;
                    loose.AppendTriangle(loose.AppendVertex(a), loose.AppendVertex(turn ? c : b), loose.AppendVertex(turn ? b : c));
                }
            }
            Assert.Equal(1, Share(loose, made));
        }

        public static TheoryData<string> Frames() { var d = new TheoryData<string>(); foreach (Similarity s in Similarity.All()) d.Add(s.Name); return d; }

        [Theory, MemberData(nameof(Frames))]
        public void InEveryFrame_AndTwice(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = SolidsAndSheet(), moved = Invariance.Transformed(m, s);
            MeshRobustRepair first = Repair(m), r = Repair(moved);
            Assert.True(first.Apply());
            for (int run = 0; run < 2; ++run) {
                r.Mesh = new DMesh3(moved);
                Assert.True(r.Apply(), r.ResultReason);
                if (frame.StartsWith("scale 2^") || frame == "identity") {
                    Assert.Equal(Thickened, r.ResultLosses);
                    Assert.Equal(first.ThickenedSurfaceShare, r.ThickenedSurfaceShare);
                } else if (r.ResultPath == first.ResultPath) {
                    Assert.Equal(Thickened, r.ResultLosses);
                    Assert.Equal(first.ThickenedSurfaceShare, r.ThickenedSurfaceShare, 2);
                } else      // (by the rounding of the turned or moved corners the flat sheet can be dropped before the wrap: it is lost then, and that is marked)
                    Assert.Equal(MeshRobustRepair.Losses.OpenSurface, r.ResultLosses);
            }
            // (nothing stays for the next input)
            r.Mesh = Invariance.Transformed(Box(Vector3d.Zero, new Vector3d(5, 5, 5)), s);
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.ThickenedSurfaceShare));
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void ParallelEqualsSerial_AndACancelIsNaN()
        {
            DMesh3 m = SolidsAndSheet();
            MeshRobustRepair r = Repair(m);
            Assert.True(r.Apply());
            double serial = MeshRobustRepairThickened.Share(m, r.Mesh, null, parallel: false);
            for (int i = 0; i < 3; ++i)
                Assert.Equal(serial, MeshRobustRepairThickened.Share(m, r.Mesh, null));
            Assert.True(double.IsNaN(MeshRobustRepairThickened.Share(m, r.Mesh, () => true)));
        }

        // the phase is the mark's own time, not that of the repair before it (a file that stores each triangle twice is repaired in copies). A stall of the machine is in one run only
        [Fact]
        public void ThePhase_IsTheMarksOwnTime()
        {
            DMesh3 m = Join(SolidsAndSheet(), SolidsAndSheet());
            string runs = "";
            for (int run = 0; run < 3; ++run) {
                MeshRobustRepair r = Repair(m);
                var clock = System.Diagnostics.Stopwatch.StartNew();
                Assert.True(r.Apply(), r.ResultReason);
                long all = clock.ElapsedMilliseconds, mark = r.PhaseMilliseconds["thickened_surface"];
                if (mark < 0.35 * all)
                    return;
                runs += $"{mark} of {all} ms; ";
            }
            Assert.Fail(runs);
        }

        // a cancel while the mark is made ends the mark only
        [Fact]
        public void ACancelInTheMark_KeepsTheSuccess()
        {
            DMesh3 m = SolidsAndSheet();
            MeshRobustRepair r = Repair(m);
            r.CancelF = () => r.PhaseMilliseconds.ContainsKey("lost_surface");
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(double.IsNaN(r.ThickenedSurfaceShare));
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
        }
    }
}
