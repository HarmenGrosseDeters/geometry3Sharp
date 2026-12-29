using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshAutoRepair.HoleFillCount / LargestHoleFillArea and MeshRobustRepair.HoleFillCount / LargestHoleFillShare (#4494): how much of a result closes holes </summary>
    public class MeshRobustRepairHoleFillReportTests
    {
        // a box without its top face (two triangles): one hole, a sixth of a cube's surface
        static DMesh3 OpenBox(Similarity s)
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            foreach (int tid in m.TriangleIndices()) {
                if (m.GetTriNormal(tid).z > 0.5)
                    m.RemoveTriangle(tid, true, false);
            }
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, s.Apply(m.GetVertex(v)));
            return m;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OneHole_IsReportedWithItsShare(string name)
        {
            Similarity s = Similarity.ByName(name);
            var auto = new MeshAutoRepair(OpenBox(s));
            Assert.True(auto.Apply());
            Assert.Equal(1, auto.HoleFillCount);
            Assert.InRange(auto.LargestHoleFillArea / (s.ApplyLength(1) * s.ApplyLength(1)), 3.999, 4.001);

            var robust = new MeshRobustRepair(OpenBox(s));
            for (int run = 0; run < 2; ++run) {
                if (run == 1) robust.Mesh = OpenBox(s);
                Assert.True(robust.Apply(), robust.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.Repair, robust.ResultPath);
                Assert.Equal(1, robust.HoleFillCount);
                Assert.InRange(robust.LargestHoleFillShare, 0.1999, 0.2001);      // 4 of the 20 that the open box has
                Assert.Equal("", MeshRobustRepair.NotCleanReason(robust.Mesh));
            }
        }

        // a cube of side 4 with faces of 4 x 4 cells of side 1; holes: (face, first cell, cells across) squares of cells that are left out; cells = 0: one triangle of the cell
        static DMesh3 GridCube(params (int face, int at, int cells)[] holes)
        {
            var m = new DMesh3();
            var ids = new System.Collections.Generic.Dictionary<Vector3d, int>();
            int id(Vector3d p) => ids.TryGetValue(p, out int v) ? v : ids[p] = m.AppendVertex(p);
            for (int face = 0; face < 6; ++face) {
                int axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
                Vector3d at(int i, int j) { var p = new Vector3d(); p[axis] = face % 2 == 0 ? 0 : 4; p[u] = i; p[w] = j; return p; }
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 4; ++j) {
                        bool all = false, one = false;
                        foreach (var h in holes) {
                            if (h.face != face) continue;
                            all |= i >= h.at && i < h.at + h.cells && j >= h.at && j < h.at + h.cells;
                            one |= h.cells == 0 && i == h.at && j == h.at;
                        }
                        if (all) continue;
                        int a = id(at(i, j)), b = id(at(i + 1, j)), c = id(at(i + 1, j + 1)), d = id(at(i, j + 1));
                        if (face % 2 == 0) { int t = b; b = d; d = t; }
                        if (one == false) m.AppendTriangle(a, b, c);
                        m.AppendTriangle(a, c, d);
                    }
            }
            return m;
        }

        static (int, double) Auto(DMesh3 m, MeshAutoRepair.HoleFillModes? mode = null)
        {
            var repair = new MeshAutoRepair(m);
            if (mode.HasValue) repair.HoleFillMode = mode.Value;
            Assert.True(repair.Apply());
            return (repair.HoleFillCount, repair.LargestHoleFillArea);
        }

        [Theory]
        [InlineData(MeshAutoRepair.HoleFillModes.Minimal)]
        [InlineData(MeshAutoRepair.HoleFillModes.Liepa)]
        [InlineData(MeshAutoRepair.HoleFillModes.Smoothed)]
        public void HolesOfThreeFourAndMoreCorners_AreCounted_AndTheLargestIsReported(MeshAutoRepair.HoleFillModes mode)
        {
            var (count, area) = Auto(GridCube((0, 1, 0)), mode);      // 3 corners
            Assert.Equal(1, count);
            Assert.InRange(area, 0.499, 0.501);
            (count, area) = Auto(GridCube((0, 1, 1)), mode);          // 4 corners
            Assert.Equal(1, count);
            Assert.InRange(area, 0.999, 1.001);
            (count, area) = Auto(GridCube((0, 1, 2)), mode);          // 8 corners
            Assert.Equal(1, count);
            Assert.InRange(area, 3.9, 4.1);      // (the smoothed fill bulges a little)
            // two sizes of holes with more than 4 corners (8 and 12, areas 4 and 9), the larger one first and last
            foreach (var holes in new[] { new[] { (0, 0, 3), (5, 1, 2) }, new[] { (0, 1, 2), (5, 0, 3) } }) {
                (count, area) = Auto(GridCube(holes), mode);
                Assert.Equal(2, count);
                Assert.InRange(area, 8.8, 10);      // (the smoothed fill bulges)
            }
        }

        [Fact]
        public void AnObjectUsedAgain_ReportsTheSecondFileOnly()
        {
            var auto = new MeshAutoRepair(GridCube((0, 1, 2), (5, 1, 1)));
            var robust = new MeshRobustRepair(GridCube((0, 1, 2), (5, 1, 1)));
            Assert.True(auto.Apply());
            Assert.True(robust.Apply());
            auto.Mesh = GridCube((3, 1, 1));
            robust.Mesh = GridCube((3, 1, 1));
            Assert.True(auto.Apply());
            Assert.True(robust.Apply());
            Assert.Equal(1, auto.HoleFillCount);
            Assert.InRange(auto.LargestHoleFillArea, 0.999, 1.001);
            Assert.Equal(1, robust.HoleFillCount);
            Assert.InRange(robust.LargestHoleFillShare * 95, 0.999, 1.001);
        }

        // a fill that is replaced counts with the area of the one in the result: a fill that covers an opening twice (a door frame, #4098) and one that cuts
        // through the surface (#3810)
        [Fact]
        public void AReplacedFill_IsMeasuredAfterItsReplacement()
        {
            foreach (DMesh3 input in new[] { MeshAutoRepairFoldsTests.Frame(0.5, 2, 0.3), MeshAutoRepairFoldsTests.Frame(0.1, 2, 0), MeshAutoRepairIntersectingFillTests.IndentedOpenBox() }) {
                double before = SurfaceArea(input);
                var auto = new MeshAutoRepair(input);
                Assert.True(auto.Apply());
                Assert.Equal(1, auto.HoleFillCount);
                double added = SurfaceArea(auto.Mesh) - before;
                Assert.InRange(auto.LargestHoleFillArea, added * 0.999, added * 1.001);
            }
        }

        static double SurfaceArea(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).y;

        static DMesh3 Box(double x0, double x1) => DegenerateFamilies.Box(new Vector3d(x0, x0, x0), new Vector3d(x1, x1, x1));

        static DMesh3 WithoutTop(DMesh3 m)
        {
            double top = m.GetBounds().Max.z;
            foreach (int tid in new System.Collections.Generic.List<int>(m.TriangleIndices()))
                if (m.GetTriCentroid(tid).z > top - 1e-9) m.RemoveTriangle(tid, true, false);
            return m;
        }

        static DMesh3 Join(DMesh3 a, DMesh3 b)
        {
            var m = new DMesh3();
            MeshEditor.Append(m, a);
            MeshEditor.Append(m, b);
            return m;
        }

        // the share is of the whole file, not of what is left beside a clean part that passes through
        [Fact]
        public void TheShare_IsOfTheWholeFile()
        {
            var robust = new MeshRobustRepair(Join(Box(0, 10), WithoutTop(Box(20, 20.1))));
            Assert.True(robust.Apply(), robust.ResultReason);
            Assert.True(robust.PassedThroughTriangles > 0);
            Assert.Equal(1, robust.HoleFillCount);
            Assert.InRange(robust.LargestHoleFillShare, 0.01 / 600.05 * 0.999, 0.01 / 600.05 * 1.001);
        }

        // CapCurvedSheets: the lid put on an open box that crosses the wall of a cube
        [Fact]
        public void ALidOnACurvedSheet_Counts()
        {
            var sheet = WithoutTop(DegenerateFamilies.Box(new Vector3d(-0.5, 4, 4), new Vector3d(0.5, 5, 5)));
            var robust = new MeshRobustRepair(Join(Box(0, 10), sheet));
            Assert.True(robust.Apply(), robust.ResultReason);
            Assert.Equal(1, robust.CurvedSheetsCapped);
            Assert.Equal(1, robust.HoleFillCount);
            Assert.InRange(robust.LargestHoleFillShare, 1.0 / 605 * 0.999, 1.0 / 605 * 1.001);
            // the same object again, on its own result: nothing left to close
            Assert.True(robust.Apply(), robust.ResultReason);
            Assert.Equal(0, robust.HoleFillCount);
            Assert.Equal(0.0, robust.LargestHoleFillShare);
        }

        static DMesh3 HoledOverlap()
        {
            DMesh3 big = Box(0, 10);
            foreach (int tid in big.TriangleIndices()) { big.RemoveTriangle(tid, true, false); break; }
            return Join(big, Box(5, 12));
        }

        // an exact result of the repair step, and a solidify made from its mesh, have its fills
        [Theory]
        [InlineData(true, MeshRobustRepair.ResultPaths.ExactResolve)]
        [InlineData(false, MeshRobustRepair.ResultPaths.Solidify)]
        public void ResultsMadeFromTheRepairedMesh_ReportItsFills(bool exact, MeshRobustRepair.ResultPaths path)
        {
            var robust = new MeshRobustRepair(HoledOverlap()) { ExactResolve = exact };
            Assert.True(robust.Apply(), robust.ResultReason);
            Assert.Equal(path, robust.ResultPath);
            Assert.False(robust.UsedInput);
            Assert.Equal(1, robust.HoleFillCount);
            Assert.InRange(robust.LargestHoleFillShare, 50.0 / 844 * 0.999, 50.0 / 844 * 1.001);
        }

        static DMesh3 CrossingOpenBoxes() => Join(WithoutTop(Box(-1, 1)),
            WithoutTop(DegenerateFamilies.Box(new Vector3d(0.2, 0.3, -0.5), new Vector3d(2.2, 2.3, 1.5))));

        [Fact]
        public void ASolidifyFromTheInput_SaysNotKnown_AndARefusedRepairReportsTheMeshItKeeps()
        {
            var made = new MeshRobustRepair(CrossingOpenBoxes());
            Assert.True(made.Apply(), made.ResultReason);
            Assert.True(made.UsedSolidify && made.UsedInput);
            Assert.Equal(0, made.HoleFillCount);
            Assert.True(double.IsNaN(made.LargestHoleFillShare));
            var refused = new MeshRobustRepair(CrossingOpenBoxes()) { ExactResolve = false, NewSurfaceFallback = false };
            Assert.False(refused.Apply());
            Assert.Equal(2, refused.HoleFillCount);
            Assert.InRange(refused.LargestHoleFillShare, 0.0999, 0.1001);
        }

        // two or three unit boxes stored as loose triangles with corners moved by 1e-7: the exact resolve of the input is the result, the fills of the repair step are not in it
        [Theory]
        [InlineData(1)]
        [InlineData(5)]
        public void AnExactResultOfTheInput_HasNoFill(int seed)
        {
            var rnd = new System.Random(seed);
            var m = new DMesh3();
            int n = 2 + rnd.Next(2);
            double jitter = new[] { 1e-7, 1e-5, 1e-3 }[rnd.Next(3)];
            for (int b = 0; b < n; ++b) {
                var p = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * 1.5;
                var box = DegenerateFamilies.Box(p, p + new Vector3d(1, 1, 1));
                foreach (int tid in box.TriangleIndices()) {
                    Index3i tv = box.GetTriangle(tid);
                    int corner(int v) => m.AppendVertex(box.GetVertex(v) + new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * jitter);
                    m.AppendTriangle(corner(tv.a), corner(tv.b), corner(tv.c));
                }
            }
            var robust = new MeshRobustRepair(m);
            Assert.True(robust.Apply(), robust.ResultReason);
            Assert.True(robust.UsedExactResolve && robust.UsedInput);
            Assert.Equal(0, robust.HoleFillCount);
            Assert.Equal(0, robust.LargestHoleFillShare);
        }

        [Fact]
        public void ClosedInput_ReportsNoFill()
        {
            DMesh3 m = DegenerateFamilies.Box(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            var auto = new MeshAutoRepair(new DMesh3(m));
            Assert.True(auto.Apply());
            Assert.Equal(0, auto.HoleFillCount);
            Assert.Equal(0, auto.LargestHoleFillArea);
            var robust = new MeshRobustRepair(m);
            Assert.True(robust.Apply());
            Assert.Equal(0, robust.HoleFillCount);
            Assert.True(double.IsNaN(robust.LargestHoleFillShare) || robust.LargestHoleFillShare == 0);
        }
    }
}
