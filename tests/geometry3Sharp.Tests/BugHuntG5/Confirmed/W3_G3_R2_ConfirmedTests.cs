using System;
using System.Threading;
using Xunit;
using g3;
using gs;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W3_G3_R2_ConfirmedTests
    {
        private static void AppendBoxToMesh(
            DMesh3 mesh,
            double minX, double minY, double minZ,
            double maxX, double maxY, double maxZ,
            bool includeMinXFace)
        {
            int v0 = mesh.AppendVertex(new Vector3d(minX, minY, minZ));
            int v1 = mesh.AppendVertex(new Vector3d(maxX, minY, minZ));
            int v2 = mesh.AppendVertex(new Vector3d(maxX, maxY, minZ));
            int v3 = mesh.AppendVertex(new Vector3d(minX, maxY, minZ));
            int v4 = mesh.AppendVertex(new Vector3d(minX, minY, maxZ));
            int v5 = mesh.AppendVertex(new Vector3d(maxX, minY, maxZ));
            int v6 = mesh.AppendVertex(new Vector3d(maxX, maxY, maxZ));
            int v7 = mesh.AppendVertex(new Vector3d(minX, maxY, maxZ));

            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v0, v2, v1);

            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);

            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);

            mesh.AppendTriangle(v3, v7, v6);
            mesh.AppendTriangle(v3, v6, v2);

            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);

            if (includeMinXFace)
            {
                mesh.AppendTriangle(v0, v4, v7);
                mesh.AppendTriangle(v0, v7, v3);
            }
        }

        private static DMesh3 BuildBoxMesh(
            double minX, double minY, double minZ,
            double maxX, double maxY, double maxZ,
            bool includeMinXFace)
        {
            DMesh3 mesh = new DMesh3();
            AppendBoxToMesh(mesh, minX, minY, minZ, maxX, maxY, maxZ, includeMinXFace);
            return mesh;
        }

        private static double BruteForceWinding(DMesh3 mesh, Vector3d p)
        {
            double sum = 0.0;
            foreach (int tid in mesh.TriangleIndices())
            {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a) - p;
                Vector3d b = mesh.GetVertex(tv.b) - p;
                Vector3d c = mesh.GetVertex(tv.c) - p;
                double la = a.Length;
                double lb = b.Length;
                double lc = c.Length;
                double num = a.x * (b.y * c.z - c.y * b.z)
                           - a.y * (b.x * c.z - c.x * b.z)
                           + a.z * (b.x * c.y - c.x * b.y);
                double den = la * lb * lc
                           + (a.x * b.x + a.y * b.y + a.z * b.z) * lc
                           + (b.x * c.x + b.y * c.y + b.z * c.z) * la
                           + (c.x * a.x + c.y * a.y + c.z * a.z) * lb;
                sum += 2.0 * Math.Atan2(num, den);
            }
            return sum / (4.0 * Math.PI);
        }

        [Fact]
        public void NarrowBand_OpenBoxMissingMinXFace_Iso020_CenterShouldMatchAnalyticSide()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, false);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            double expectedCenter = 5.0 / 6.0;
            double expectedLeft = Math.Atan(4.0 / 3.0) / Math.PI;
            Assert.True(Math.Abs(BruteForceWinding(mesh, new Vector3d(0.5, 0.5, 0.5)) - expectedCenter) < 1e-12);
            Assert.True(Math.Abs(BruteForceWinding(mesh, new Vector3d(-0.25, 0.5, 0.5)) - expectedLeft) < 1e-12);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.125);
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            grid.WindingIsoValue = 0.2f;
            grid.UseFastWindingNumber = false;
            grid.Compute();

            Assert.True(grid[0, 6, 6] > 0.2f);
            Assert.True(grid[6, 6, 6] > 0.2f);
        }

        [Fact]
        public void NarrowBand_OpenBoxMissingMinXFace_Iso020_FastWinding_CenterShouldMatchAnalyticSide()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, false);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            double expectedCenter = 5.0 / 6.0;
            Assert.True(Math.Abs(BruteForceWinding(mesh, new Vector3d(0.5, 0.5, 0.5)) - expectedCenter) < 1e-12);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.125);
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            grid.WindingIsoValue = 0.2f;
            grid.UseFastWindingNumber = true;
            grid.Compute();

            Assert.True(grid[0, 6, 6] > 0.2f);
            Assert.True(grid[6, 6, 6] > 0.2f);
        }

        [Fact]
        public void NarrowBand_TwoConcentricOpenBoxes_AllDefaults_Iso050_CenterShouldBeInside()
        {
            DMesh3 mesh = new DMesh3();
            AppendBoxToMesh(mesh, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, false);
            AppendBoxToMesh(mesh, 0.0625, 0.0625, 0.0625, 0.9375, 0.9375, 0.9375, false);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            double expectedCenter = 5.0 / 3.0;
            Assert.True(Math.Abs(BruteForceWinding(mesh, new Vector3d(0.5, 0.5, 0.5)) - expectedCenter) < 1e-12);
            Assert.True(BruteForceWinding(mesh, new Vector3d(-0.125, 0.5, 0.5)) > 0.65);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.0625);
            grid.Compute();

            Assert.True(grid[0, 10, 10] > 0.5f);
            Assert.True(grid[10, 10, 10] > 0.5f);
        }

        [Fact]
        public void FullGrid_FastWinding_PreCancelled_SmallGrid_ShouldInvokeCancelFAndSkipWork()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            int cancelCalls = 0;
            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.5);
            grid.BufferCells = 0;
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            grid.UseFastWindingNumber = true;
            grid.CancelF = () =>
            {
                Interlocked.Increment(ref cancelCalls);
                return true;
            };
            grid.Compute();

            Assert.True(cancelCalls > 0);
            Assert.Equal(0, grid.WindingEvaluations);
        }

        [Fact]
        public void FullGrid_FastWinding_PreCancelled_LargerGrid_ShouldStopBeforeEvaluating100Samples()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.5);
            grid.BufferCells = 1;
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            grid.UseFastWindingNumber = true;
            grid.CancelF = () => true;
            grid.Compute();

            Assert.Equal(0, grid.WindingEvaluations);
        }

        [Fact]
        public void NarrowBand_PreCancelled_ShouldPerformZeroWindingEvaluations()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.5);
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            grid.CancelF = () => true;
            grid.Compute();

            Assert.Equal(0, grid.WindingEvaluations);
        }

        [Fact]
        public void Compute_Reuse_DisablingWantMeshSDFGridOrSwitchingToFullGrid_ShouldClearSDFGrid()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.5);
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            grid.WantMeshSDFGrid = true;
            grid.Compute();
            Assert.NotNull(grid.SDFGrid);

            grid.WantMeshSDFGrid = false;
            grid.CellSize = 0.25;
            grid.Compute();
            Assert.Null(grid.SDFGrid);

            grid.WantMeshSDFGrid = true;
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;
            grid.Compute();
            Assert.NotNull(grid.SDFGrid);

            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;
            grid.Compute();
            Assert.Null(grid.SDFGrid);
        }

        [Fact]
        public void Compute_NegativeBufferCells_NarrowBand_ShouldThrowArgumentException()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.125);
            grid.BufferCells = -1;
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.NarrowBand;

            Assert.Throws<ArgumentException>(() => grid.Compute());
        }

        [Fact]
        public void Compute_NegativeBufferCells_FullGrid_ShouldThrowArgumentException()
        {
            DMesh3 mesh = BuildBoxMesh(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, true);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);

            MeshWindingNumberGrid grid = new MeshWindingNumberGrid(mesh, spatial, 0.125);
            grid.BufferCells = -1;
            grid.ComputeMode = MeshWindingNumberGrid.ComputeModes.FullGrid;

            Assert.Throws<ArgumentException>(() => grid.Compute());
        }
}
}
