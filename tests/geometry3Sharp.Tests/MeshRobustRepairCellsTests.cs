using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.ResolveOpenInputs, cells: thin boxes that share an edge, one of them with a face missing, and a loose sheet. The repair's
    /// welded copy cannot hold the four triangles on the shared edge and the open input has no closed winding number, so the exact path is
    /// refused; the faces between the inside and outside cells of the input are the two boxes.
    /// </summary>
    public class MeshRobustRepairCellsTests
    {
        const double Thickness = 0.002, Expected = 2 * 0.25 * Thickness;

        static void Box(DMesh3 m, Vector3d a, Vector3d b, int skip = -1, bool insideOut = false)
        {
            var v = new Vector3d[8];
            for (int i = 0; i < 8; ++i)
                v[i] = new Vector3d((i & 1) != 0 ? b.x : a.x, (i & 2) != 0 ? b.y : a.y, (i & 4) != 0 ? b.z : a.z);
            int[] f = { 0,2,1, 1,2,3, 4,5,6, 5,7,6, 0,1,4, 1,5,4, 2,6,3, 3,6,7, 0,4,2, 2,4,6, 1,3,5, 3,7,5 };
            for (int k = 0; k < f.Length; k += 3) {
                if (k / 6 == skip)
                    continue;
                m.AppendTriangle(m.AppendVertex(v[f[k]]), m.AppendVertex(v[f[k + (insideOut ? 2 : 1)]]), m.AppendVertex(v[f[k + (insideOut ? 1 : 2)]]));
            }
        }

        // face 4 (x = a.x) of the first box is missing
        static DMesh3 OpenStair()
        {
            var m = new DMesh3();
            Box(m, new Vector3d(0, 0, 0), new Vector3d(0.25, 1, Thickness), skip: 4);
            Box(m, new Vector3d(0.25, 0, Thickness), new Vector3d(0.5, 1, 2 * Thickness));
            m.AppendTriangle(m.AppendVertex(new Vector3d(0.6, 0, 0)), m.AppendVertex(new Vector3d(0.9, 0, 0)), m.AppendVertex(new Vector3d(0.9, 0.5, 0.1)));
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static MeshRobustRepair Repair(DMesh3 m)
        {
            var repair = new MeshRobustRepair(m) { ResolveOpenInputs = true, MeasureResultVolumeIoU = true };
            Assert.True(repair.Apply(), repair.ResultReason);
            return repair;
        }

        [Fact]
        public void ThinOpenWallsAreRecoveredExactly()
        {
            var repair = Repair(OpenStair());
            Assert.True(repair.UsedCells, $"path={repair.ResultPath} exact={repair.ExactResolveReason}");
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, repair.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.InRange(Volume(repair.Mesh), 0.999 * Expected, 1.001 * Expected);
            Assert.True(repair.ResultVolumeIoU > 0.99, repair.ResultVolumeIoU.ToString());
        }

        [Fact]
        public void OffByDefault()
        {
            var repair = new MeshRobustRepair(OpenStair());
            repair.Apply();
            Assert.False(repair.UsedCells);
            Assert.False(repair.ResultPath == MeshRobustRepair.ResultPaths.ExactResolve, repair.ExactResolveReason);
        }

        static DMesh3 Cells(DMesh3 m) => MeshRobustRepairSheetCells.Surface(m, 0, () => false);

        // a part that crosses the walls: the faces are split where they cross, and the surface is that of the union
        [Fact]
        public void CrossingPartsAreUnited()
        {
            var m = OpenStair();
            // (the centroids of its side faces lie inside the wall: unsplit, those faces would be dropped)
            Box(m, new Vector3d(0.1, 0.2, -0.0002), new Vector3d(0.15, 0.8, 0.0022));
            DMesh3 cells = Cells(m);
            double united = Expected + 0.05 * 0.6 * 0.0004;
            Assert.InRange(Volume(cells), 0.999999 * united, 1.000001 * united);
        }

        // a file that is inside out as a whole is read reversed
        [Fact]
        public void InsideOutFileIsReadReversed()
        {
            var m = OpenStair();
            m.ReverseOrientation();
            Assert.InRange(Volume(Cells(m)), 0.999999 * Expected, 1.000001 * Expected);
        }

        // the grid splits a cell that reaches from inside to outside: here a box that lacks a whole side, whose inside and surroundings
        // are one cell without the grid and the cone
        [Fact]
        public void GridFacesAreOnlyKeptBetweenInsideAndOutside()
        {
            var m = new DMesh3();
            Box(m, Vector3d.Zero, Vector3d.One);
            DMesh3 cells = Cells(m);
            Assert.InRange(Volume(cells), 0.999999, 1.000001);
            AxisAlignedBox3d bounds = cells.GetBounds();
            Assert.Equal(Vector3d.Zero, bounds.Min);
            Assert.Equal(Vector3d.One, bounds.Max);
        }

        // a flap on the rim of a hole draws the cone's tip far out: without the grid the whole cone is one cell with the box (volume 1.13)
        [Fact]
        public void GridSplitsACellThatIsPartlyInside()
        {
            var m = new DMesh3();
            Box(m, Vector3d.Zero, Vector3d.One, skip: 5);
            m.AppendTriangle(m.AppendVertex(new Vector3d(1, 1, 0)), m.AppendVertex(new Vector3d(1, 0, 0)), m.AppendVertex(new Vector3d(3, 0.5, 0.3)));
            Assert.InRange(Volume(Cells(m)), 0.9, 1.05);
        }

        // the cells keep where the winding number is positive: an inside-out part would be gone
        [Theory]
        [InlineData(0.5, 0.0, 0.004, 0.2)]     // shares an edge with the stair
        [InlineData(0.0, 0.0, 0.3, 0.2)]       // apart from it
        [InlineData(0.25, 1.0, 0.004, 0.002)]
        public void NotTakenWithAnInsideOutPart(double x, double y, double z, double height)
        {
            var m = OpenStair();
            Box(m, new Vector3d(x, y, z), new Vector3d(x + 0.25, y + 1, z + height), insideOut: true);
            AssertAsWithout(m);
        }

        // a sheet far from the walls: the cells drop it, which Apply() refuses as a lost part, so they are not taken
        [Fact]
        public void NotTakenWhereApplyWouldRefuseThem()
        {
            var m = OpenStair();
            m.AppendTriangle(m.AppendVertex(new Vector3d(1e5, 0, 0)), m.AppendVertex(new Vector3d(1e5 + 0.3, 0, 0)), m.AppendVertex(new Vector3d(1e5, 0.5, 0.1)));
            AssertAsWithout(m);
        }

        // a small part far away: the cells are clean only relative to the largest part, which leaves nothing behind for the fallbacks
        [Fact]
        public void ScaleDisparityOfTheCellsLeavesNoTrace()
        {
            var m = OpenStair();
            Box(m, new Vector3d(1e7, 0, 0), new Vector3d(1e7 + 0.001, 0.001, 0.001));
            AssertAsWithout(m);
        }

        static void AssertAsWithout(DMesh3 m)
        {
            var plain = new MeshRobustRepair(new DMesh3(m));
            var repair = new MeshRobustRepair(new DMesh3(m)) { ResolveOpenInputs = true };
            bool expected = plain.Apply(), actual = repair.Apply();
            string state = $"{expected} {plain.ResultPath} '{plain.ResultReason}' vs {actual} {repair.ResultPath} '{repair.ResultReason}' exact='{repair.ExactResolveReason}'";
            Assert.False(repair.UsedCells, state);
            Assert.True(expected == actual && plain.ResultPath == repair.ResultPath && plain.ResultReason == repair.ResultReason, state);
            Assert.Equal(plain.Mesh.TriangleCount, repair.Mesh.TriangleCount);
        }

        // the pair limit of the exact resolve counts the neighbours of a soup: the cells are not held to it, only to a piece budget
        [Theory]
        [InlineData(10000, true)]
        [InlineData(6600, true)]     // fewer than the pairs of neighbours in the cells' soup
        [InlineData(1000, false)]
        public void PieceBudgetFromThePairLimit(int maxPairs, bool taken)
        {
            var repair = new MeshRobustRepair(OpenStair()) { ResolveOpenInputs = true, ExactResolveMaxPairs = maxPairs };
            repair.Apply();
            Assert.True(repair.UsedCells == taken, $"path={repair.ResultPath} exact={repair.ExactResolveReason}");
        }

        [Fact]
        public void SameResultEveryRun()
        {
            DMesh3 first = Cells(OpenStair());
            for (int run = 0; run < 3; ++run)
                AssertSame(first, Cells(OpenStair()), Similarity.Identity);
        }

        static void AssertSame(DMesh3 expected, DMesh3 actual, Similarity s)
        {
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            Assert.Equal(expected.VertexIndices().Select(v => expected.GetVertex(v)), actual.VertexIndices().Select(v => s.Inverse(actual.GetVertex(v))));
        }

        [Fact]
        public void InvariantUnderSimilarities()
        {
            DMesh3 first = Cells(OpenStair());
            foreach (Similarity s in Similarity.All()) {
                var m = OpenStair();
                foreach (int v in m.VertexIndices().ToArray())
                    m.SetVertex(v, s.Apply(m.GetVertex(v)));
                DMesh3 cells = Cells(m);
                if (s.IsExact)
                    AssertSame(first, cells, s);
                // (far from the origin the wall's thickness itself is rounded)
                if (s.Translation == Vector3d.Zero)
                    Assert.InRange(Volume(cells) / (s.Scale * s.Scale * s.Scale), 0.999 * Expected, 1.001 * Expected);
            }
        }
    }
}
