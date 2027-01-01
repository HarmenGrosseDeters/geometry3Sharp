using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #4785: the repair closed a long crack around a bore with a sheet across the bore, and said nothing </summary>
    public class MeshRobustRepairThinNewWallTests
    {
        const MeshRobustRepair.Losses Thin = MeshRobustRepair.Losses.ThinNewWall;

        static DMesh3 Brick(Vector3d min, Vector3d max, int n = 2)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        // two blocks with a wide gap between them, and a wall of this size and thickness in the gap
        static readonly DMesh3 Blocks = Join(Brick(Vector3d.Zero, new Vector3d(10, 10, 3)), Brick(new Vector3d(0, 0, 7), new Vector3d(10, 10, 10)));
        static DMesh3 Wall(double size, double thickness, double z = 5) => Brick(new Vector3d(1, 1, z), new Vector3d(1 + size, 1 + size, z + thickness));
        static double Area(DMesh3 m) => MeshMeasurements.AreaT(m, m.TriangleIndices());
        static double Share(DMesh3 given, DMesh3 result, Func<bool> cancel = null) => MeshRepairThinNewWalls.Share(given, result, 0.005 * given.GetBounds().DiagonalLength, cancel);

        [Fact]
        public void TheShareIsThatOfTheThinNewWall_InEveryFrame()
        {
            DMesh3 result = Join(Blocks, Wall(4, 0.02));
            double expected = 2 * 16 / Area(result), first = Share(Blocks, result);
            Assert.InRange(first, expected - 5e-4, expected + 2e-3);        // (its narrow sides count where they are near an edge)
            Assert.Equal(first, Share(Blocks, result));
            foreach (Similarity sim in Similarity.All()) {
                double share = MeshRepairThinNewWalls.Share(Invariance.Transformed(Blocks, sim), Invariance.Transformed(result, sim), 0.005 * Blocks.GetBounds().DiagonalLength * sim.Scale, null);
                if (sim.Name == Similarity.Pow2Small.Name || sim.Name == Similarity.Pow2Large.Name)
                    Assert.Equal(first, share);
                else
                    Assert.InRange(share, first - 1e-3, first + 1e-3);
            }
        }

        [Fact]
        public void OnlyWhatIsNewAndThinCounts()
        {
            Assert.Equal(0, Share(Blocks, Blocks));
            // (the thickness asked for is 0.087)
            Assert.InRange(Share(Blocks, Join(Blocks, Wall(4, 1))), 0, 1e-3);
            Assert.True(Share(Blocks, Join(Blocks, Wall(4, 0.07))) > 0.03);
            Assert.InRange(Share(Blocks, Join(Blocks, Wall(4, 0.1))), 0, 2e-3);
            // a thin wall that the input has, with other triangles; and one that lies on a face of the input
            Assert.Equal(0, Share(Join(Blocks, Wall(4, 0.02)), Join(Blocks, Brick(new Vector3d(1, 1, 5), new Vector3d(5, 5, 5.02), 5))));
            Assert.Equal(0, Share(Blocks, Join(Blocks, Wall(4, 0.02, 3.01))));
        }

        // one wall of two large triangles, whose other side is near for x below 2, 4 and 6 of 8 only: the places inside a triangle are spread evenly, whichever corner comes first
        [Theory]
        [InlineData(2, false)] [InlineData(4, false)] [InlineData(6, false)] [InlineData(2, true)] [InlineData(4, true)] [InlineData(6, true)]
        public void ThePlacesInALargeTriangleAreSpreadEvenly(double near, bool turned)
        {
            var result = new DMesh3(Blocks);
            int at(double x, double y, double z) => result.AppendVertex(new Vector3d(x, y, z));
            int a = at(1, 1, 5), b = at(9, 1, 5), c = at(9, 9, 5), d = at(1, 9, 5), e = at(1, 1, 5.02), f = at(1 + near, 1, 5.02), g = at(1 + near, 9, 5.02), h = at(1, 9, 5.02);
            if (turned) { result.AppendTriangle(c, b, a); result.AppendTriangle(a, d, c); }
            else { result.AppendTriangle(a, c, b); result.AppendTriangle(a, d, c); }
            result.AppendTriangle(e, f, g); result.AppendTriangle(e, g, h);
            double expected = 2 * 8 * near / Area(result);
            Assert.InRange(Share(Blocks, result), expected - 1e-3, expected + 1e-3);
        }

        // (its bounds would make everything near)
        [Fact]
        public void AnUnusedVertexFarAway_ChangesNothing()
        {
            var given = new DMesh3(Blocks);
            given.AppendVertex(new Vector3d(1e5, 0, 0));
            var r = new MeshRobustRepair(Join(Blocks, Wall(4, 0.02)));
            r.mark_thin_new_walls(given);
            Assert.Equal((Share(Blocks, Join(Blocks, Wall(4, 0.02))), Thin), (r.ThinNewWallShare, r.ResultLosses));
        }

        [Theory]
        [InlineData(0.65, false)] [InlineData(0.75, true)]        // (0.13 and 0.17 % of the area)
        public void TheMarkIsSetAboveFifteenTenThousandths(double size, bool marked)
        {
            var r = new MeshRobustRepair(Join(Blocks, Wall(size, 0.001)));
            r.mark_thin_new_walls(Blocks);
            Assert.InRange(r.ThinNewWallShare, 0.0011, 0.0019);
            Assert.Equal(marked ? Thin : MeshRobustRepair.Losses.None, r.ResultLosses);
        }

        [Fact]
        public void ACancelEndsTheMeasure()
        {
            Assert.Equal(double.NaN, Share(Blocks, Join(Blocks, Wall(4, 0.02)), () => true));
            Assert.Equal(double.NaN, Share(Blocks, new DMesh3()));
        }

        /// <summary> how often the mark asks for a cancel: whether to look, and its own questions </summary>
        internal static int Questions(DMesh3 given, DMesh3 result)
        {
            int n = 1;
            MeshRepairThinNewWalls.Share(given, result, MeshRobustRepair.AddedSurfaceTolerance * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, () => { ++n; return false; });
            return n;
        }

        // the thread of a screw jar with a crack along it: the exact result has a sheet across the bore, 1.11 and 1.01 times the right area
        [Theory]
        [InlineData(48, 13, 8.91, 0.044)] [InlineData(119, 19, 3.32, 0.021)]
        public void ASheetAcrossABore_IsMarked_AndTheResultStaysAsItIs(int n, int rows, double turns, double width)
        {
            DMesh3 slit = MeshAutoRepairFoldsTests.ThreadSlit(n, rows, turns, width);
            var r = new MeshRobustRepair(new DMesh3(slit));
            var off = new MeshRobustRepair(new DMesh3(slit)) { MarkLostSurface = false };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(Thin, r.ResultLosses);
            Assert.InRange(r.ThinNewWallShare, 0.005, 0.2);
            Assert.True(off.Apply(), off.ResultReason);
            Assert.Equal((MeshRobustRepair.Losses.None, double.NaN), (off.ResultLosses, off.ThinNewWallShare));
            Assert.Equal((off.ResultPath, off.ResultReason, off.NextStep), (r.ResultPath, r.ResultReason, r.NextStep));
            Assert.True(r.Mesh.IsSameMesh(off.Mesh, true));
        }

        [Fact]
        public void ASecondRunWithAnotherFile_ForgetsTheMark()
        {
            const int n = 119, rows = 19;
            var r = new MeshRobustRepair(MeshAutoRepairFoldsTests.ThreadSlit(n, rows, 3.32, 0.021));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(Thin, r.ResultLosses);
            r.Mesh.Copy(MeshAutoRepairFoldsTests.ThreadSlit(n, rows, 3.32, 0));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
            r.MarkLostSurface = false;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(double.NaN, r.ThinNewWallShare);
        }

        [Fact]
        public void ALidOnAThickBody_IsNotMarked()
        {
            DMesh3 open = Brick(Vector3d.Zero, 10 * Vector3d.One, 6);
            foreach (int t in open.TriangleIndices().ToArray())
                if (open.GetTriCentroid(t) is var p && p.z > 9.99 && Math.Abs(p.x - 5) < 3 && Math.Abs(p.y - 5) < 3) open.RemoveTriangle(t);
            var r = new MeshRobustRepair(open) { MeasureAddedSurface = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.AddedSurfaceShare > 0.03);
            Assert.Equal((MeshRobustRepair.Losses.None, 0.0), (r.ResultLosses, r.ThinNewWallShare));
        }

        // the surface of the grid step is new and has thin edges everywhere
        [Fact]
        public void AResultOfTheGridStep_IsNotAsked()
        {
            var r = new MeshRobustRepair(Join(Blocks, Brick(new Vector3d(5, 5, 2), new Vector3d(12, 12, 8)))) { ExactResolve = false, AlphaWrapFallback = false, SolidifyResolution = 32 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal((MeshRobustRepair.ResultPaths.Solidify, double.NaN), (r.ResultPath, r.ThinNewWallShare));
        }

        [Fact]
        public void ARefusedResult_IsNotAsked()
        {
            DMesh3 repaired(DMesh3 m) => Join(Brick(Vector3d.Zero, new Vector3d(10, 10, 3)), Wall(4, 0.02));
            var r = new MeshRobustRepair(new DMesh3(Blocks)) { RepairF = repaired, PassThroughCleanParts = false, ExactResolve = false, CheckLostComponents = false, MinVolumeIoU = 0, WrapInput = MeshRobustRepair.InputWraps.None, MaxLostSurfaceShare = 1 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ThinNewWallShare > 0.05 && r.ResultLosses.HasFlag(Thin));
            r.Mesh.Copy(Blocks);
            r.MaxLostSurfaceShare = 0.1;
            Assert.False(r.Apply());
            Assert.Equal((MeshRobustRepair.SurfaceLost, double.NaN), (r.ResultReason, r.ThinNewWallShare));
        }

        [Fact]
        public void AWrapOfTheFileAsGiven_IsNotAsked()
        {
            var sheet = new DMesh3();
            sheet.AppendVertex(Vector3d.Zero); sheet.AppendVertex(Vector3d.AxisX); sheet.AppendVertex(Vector3d.AxisY);
            sheet.AppendTriangle(0, 1, 2);
            var r = new MeshRobustRepair(sheet) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.NotEqual("", r.InputWrapReason);
            Assert.Equal((double.NaN, MeshRobustRepair.Losses.None), (r.ThinNewWallShare, r.ResultLosses & Thin));
        }
    }
}
