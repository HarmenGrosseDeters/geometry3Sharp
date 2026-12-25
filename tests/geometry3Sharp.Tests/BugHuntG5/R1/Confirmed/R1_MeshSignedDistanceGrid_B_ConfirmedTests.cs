using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_MeshSignedDistanceGrid_B_ConfirmedTests
    {
        private static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);
            return m;
        }

        [Fact]
        public void S1_FullGrid_Unsigned_SweepsDistancesOutsideNarrowBand()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 0.5);
            sdf.ExactBandWidth = 1;
            sdf.ExpandBounds = new Vector3d(2.0, 2.0, 2.0);
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid;
            sdf.ComputeSigns = false;
            sdf.UseParallel = false;
            sdf.Compute();

            double expected = Math.Sqrt(27.0);
            Assert.True(Math.Abs(sdf[0, 0, 0] - expected) < 1e-3);
        }

        [Fact]
        public void S2_ParallelSpatial_ComputesExactDistanceAtSurfaceVoxelCorner()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(box, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 1.0, spatial);
            sdf.ExactBandWidth = 1;
            sdf.ExpandBounds = new Vector3d(0.95, 0.95, 0.95);
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBandOnly;
            sdf.UseParallel = true;
            sdf.Compute();

            double expected = 0.95 * Math.Sqrt(3.0);
            Assert.True(Math.Abs(sdf[2, 2, 2] - expected) < 1e-3);
        }

        [Fact]
        public void S3_SpatialFloodFill_NegativeMaxDistance_Throws()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(box, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 0.5, spatial);
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill;
            sdf.NarrowBandMaxDistance = -1.0;
            sdf.UseParallel = true;

            Assert.ThrowsAny<Exception>(() => sdf.Compute());
        }

        [Fact]
        public void S4_SpatialFloodFill_VertexOnlyMesh_DoesNotCrash()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(Vector3d.Zero);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(mesh, 0.5, spatial);
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill;
            sdf.NarrowBandMaxDistance = 1.0;
            sdf.UseParallel = true;

            sdf.Compute();

            Assert.True(sdf[0, 0, 0] > 0.0f);
        }

        [Fact]
        public void S5_SpatialFloodFill_ReachesInteriorFaceSampleAtZeroDistance()
        {
            DMesh3 m = new DMesh3();
            Vector3d u = new Vector3d(2.0, -1.0, 0.0);
            Vector3d v = new Vector3d(0.0, 2.0, -1.0);
            Vector3d w = new Vector3d(1.0, 2.0, 4.0);
            Vector3d p00 = -2.0 * u - 2.0 * v;
            Vector3d p10 = 2.0 * u - 2.0 * v;
            Vector3d p11 = 2.0 * u + 2.0 * v;
            Vector3d p01 = -2.0 * u + 2.0 * v;
            int v0 = m.AppendVertex(p00 - w);
            int v1 = m.AppendVertex(p10 - w);
            int v2 = m.AppendVertex(p11 - w);
            int v3 = m.AppendVertex(p01 - w);
            int v4 = m.AppendVertex(p00);
            int v5 = m.AppendVertex(p10);
            int v6 = m.AppendVertex(p11);
            int v7 = m.AppendVertex(p01);
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6);
            m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5);
            m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v3, v7, v6);
            m.AppendTriangle(v3, v6, v2);
            m.AppendTriangle(v0, v4, v7);
            m.AppendTriangle(v0, v7, v3);
            m.AppendTriangle(v1, v2, v6);
            m.AppendTriangle(v1, v6, v5);

            DMeshAABBTree3 spatial = new DMeshAABBTree3(m, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(m, 1.0, spatial);
            sdf.ExactBandWidth = 1;
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill;
            sdf.NarrowBandMaxDistance = 0.2;
            sdf.UseParallel = true;
            sdf.Compute();

            Assert.True(Math.Abs(sdf[7, 10, 8]) < 1e-3f);
        }

        [Fact]
        public void S6_FullGrid_PlanarSingleSliceGrid_SweepsInPlaneDistances()
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = m.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            m.AppendTriangle(v0, v1, v2);

            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(m, 0.5);
            sdf.ExactBandWidth = 0;
            sdf.ExpandBounds = new Vector3d(2.0, 2.0, 0.0);
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid;
            sdf.ComputeSigns = true;
            sdf.UseParallel = false;
            sdf.Compute();

            double expected = Math.Sqrt(8.0);
            Assert.True(Math.Abs(sdf[0, 0, 0] - expected) < 1e-3);
        }

        [Fact]
        public void S7_ClosedManifoldPrism_OutsideSamplesHavePositiveSign()
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = m.AppendVertex(new Vector3d(0.0, 9.0, 3.0));
            int v2 = m.AppendVertex(new Vector3d(0.0, 9.0, 0.0));
            int v3 = m.AppendVertex(new Vector3d(2.0, 0.0, 0.0));
            int v4 = m.AppendVertex(new Vector3d(2.0, 9.0, 3.0));
            int v5 = m.AppendVertex(new Vector3d(2.0, 9.0, 0.0));
            int v6 = m.AppendVertex(new Vector3d(0.0, 3.0, 1.0));
            m.AppendTriangle(v0, v6, v2);
            m.AppendTriangle(v6, v1, v2);
            m.AppendTriangle(v3, v5, v4);
            m.AppendTriangle(v0, v2, v5);
            m.AppendTriangle(v0, v5, v3);
            m.AppendTriangle(v2, v1, v4);
            m.AppendTriangle(v2, v4, v5);
            m.AppendTriangle(v0, v3, v6);
            m.AppendTriangle(v3, v4, v6);
            m.AppendTriangle(v6, v4, v1);

            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(m, 0.1);
            sdf.ExactBandWidth = 1;
            sdf.ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBandOnly;
            sdf.InsideMode = MeshSignedDistanceGrid.InsideModes.ParityCount;
            sdf.UseParallel = false;
            sdf.Compute();

            Vector3i dims = sdf.Dimensions;
            int lastI = dims.x - 1;
            for (int k = 0; k < dims.z; ++k) {
                for (int j = 0; j < dims.y; ++j) {
                    Assert.True(sdf[lastI, j, k] > 0.0f);
                }
            }
        }

        [Fact]
        public void S8_PointTriangleDistance_InteriorPointOfNarrowTriangle_IsNearZero()
        {
            Vector3d x3 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d x1 = new Vector3d(1.0, 0.0, 0.0);
            Vector3d x2 = new Vector3d(1.0, 2e-6, 0.0);
            Vector3d x0 = new Vector3d(0.9, 9e-7, 0.0);
            double dd = MeshSignedDistanceGrid.point_triangle_distance(ref x0, ref x1, ref x2, ref x3);
            Assert.True(dd < 1e-10);

            Vector3f f3 = new Vector3f(0.0f, 0.0f, 0.0f);
            Vector3f f1 = new Vector3f(1.0f, 0.0f, 0.0f);
            Vector3f f2 = new Vector3f(1.0f, 5e-4f, 0.0f);
            Vector3f f0 = new Vector3f(0.9f, 2.25e-4f, 0.0f);
            float df = MeshSignedDistanceGrid.point_triangle_distance(ref f0, ref f1, ref f2, ref f3);
            Assert.True(df < 1e-5f);
        }

        [Fact]
        public void S9_Reuse_ComputeWithoutSigns_DoesNotRetainStaleIntersectionsGrid()
        {
            DMesh3 smallBox = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMesh3 largeBox = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(smallBox, 0.5);
            sdf.ComputeSigns = true;
            sdf.WantIntersectionsGrid = true;
            sdf.UseParallel = false;
            sdf.Compute();

            sdf.Mesh = largeBox;
            sdf.ComputeSigns = false;
            sdf.Compute();

            DenseGrid3i ig = sdf.IntersectionsGrid;
            Vector3i dims = sdf.Dimensions;
            Assert.True(ig == null || (ig.ni == dims.x && ig.nj == dims.y && ig.nk == dims.z));
        }
    }
}
