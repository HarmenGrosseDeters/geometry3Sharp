using System;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.R1.Confirmed
{
    public class R1_MeshSignedDistanceGrid_A_ConfirmedTests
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

            m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v0, v2, v1);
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
        public void FullGrid_Unsigned_SweepsOutsideNarrowBand()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 1.0)
            {
                ExactBandWidth = 1,
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid,
                ComputeSigns = false,
                UseParallel = false,
                WantClosestTriGrid = true
            };
            sdf.Compute();

            float centerDist = sdf[7, 7, 7];
            Assert.True(Math.Abs(centerDist - 5.0f) < 1e-3f,
                "Expected unsigned FullGrid distance 5.0 at (5,5,5), got " + centerDist);
            Assert.True(sdf.ClosestTriGrid[7, 7, 7] >= 0,
                "Expected ClosestTriGrid at (7,7,7) to be populated by sweeping");
        }

        [Fact]
        public void ComputeSigns_XParallelFace_DoesNotInvertOutsideSign()
        {
            DMesh3 prism = new DMesh3();
            int v0 = prism.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = prism.AppendVertex(new Vector3d(0.0, 6.0, 0.0));
            int v2 = prism.AppendVertex(new Vector3d(0.0, 4.0, 6.0));
            int v3 = prism.AppendVertex(new Vector3d(2.0, 0.0, 0.0));
            int v4 = prism.AppendVertex(new Vector3d(2.0, 6.0, 0.0));
            int v5 = prism.AppendVertex(new Vector3d(2.0, 4.0, 6.0));
            int v6 = prism.AppendVertex(new Vector3d(1.0, 2.0, 3.0));

            prism.AppendTriangle(v0, v2, v1);
            prism.AppendTriangle(v3, v4, v5);
            prism.AppendTriangle(v0, v1, v4);
            prism.AppendTriangle(v0, v4, v3);
            prism.AppendTriangle(v1, v2, v5);
            prism.AppendTriangle(v1, v5, v4);
            prism.AppendTriangle(v2, v0, v6);
            prism.AppendTriangle(v0, v3, v6);
            prism.AppendTriangle(v3, v5, v6);
            prism.AppendTriangle(v5, v2, v6);

            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(prism, 0.2)
            {
                ExactBandWidth = 1,
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBandOnly,
                InsideMode = MeshSignedDistanceGrid.InsideModes.ParityCount,
                ComputeSigns = true,
                UseParallel = false
            };
            sdf.Compute();

            int iMax = sdf.Dimensions.x - 1;
            float val = sdf[iMax, 4, 5];
            Assert.True(val > 0.0f,
                "Expected positive distance outside prism at (" + iMax + ",4,5), got " + val);
        }

        [Fact]
        public void ParallelSpatial_NarrowBand_ComputesAllCornersOfSurfaceCell()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 2.1, 2.1, 2.1);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(box, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 1.0, spatial)
            {
                ExactBandWidth = 1,
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBandOnly,
                ComputeSigns = true,
                UseParallel = true
            };
            sdf.Compute();

            float expected = (float)(0.9 * Math.Sqrt(3.0));
            float actual = sdf[5, 5, 5];
            Assert.True(Math.Abs(actual - expected) < 1e-3f,
                "Expected exact distance " + expected + " at surface-cell corner (5,5,5), got " + actual);
        }

        [Fact]
        public void SpatialFloodFill_ComputesSurfaceSampleInsideTiltedFace()
        {
            DMesh3 tet = new DMesh3();
            int v0 = tet.AppendVertex(new Vector3d(16.0, 0.0, 0.0));
            int v1 = tet.AppendVertex(new Vector3d(0.0, 8.0, 0.0));
            int v2 = tet.AppendVertex(new Vector3d(0.0, 0.0, 4.0));
            int v3 = tet.AppendVertex(new Vector3d(9.0, 5.0, 5.0));

            tet.AppendTriangle(v0, v2, v1);
            tet.AppendTriangle(v0, v1, v3);
            tet.AppendTriangle(v1, v2, v3);
            tet.AppendTriangle(v2, v0, v3);

            DMeshAABBTree3 spatial = new DMeshAABBTree3(tet, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(tet, 1.0, spatial)
            {
                ExactBandWidth = 1,
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = 0.2,
                ComputeSigns = true,
                UseParallel = true
            };
            sdf.Compute();

            float actual = sdf[6, 4, 4];
            Assert.True(Math.Abs(actual) < 1e-3f,
                "Expected distance 0.0 on face sample (6,4,4) at (4,2,2), got " + actual);
        }

        [Fact]
        public void SpatialFloodFill_NegativeMaxDistance_Throws()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(box, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 0.5, spatial)
            {
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = -1.0,
                UseParallel = true
            };

            Assert.ThrowsAny<Exception>(() => sdf.Compute());
        }

        [Fact]
        public void SpatialFloodFill_VertexOnlyMesh_DoesNotCrash()
        {
            DMesh3 pts = new DMesh3();
            pts.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            DMeshAABBTree3 spatial = new DMeshAABBTree3(pts, true);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(pts, 1.0, spatial)
            {
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.NarrowBand_SpatialFloodFill,
                NarrowBandMaxDistance = 1.0,
                ComputeSigns = false,
                UseParallel = true
            };

            sdf.Compute();
            Assert.True(sdf.Dimensions.x > 0 && sdf[0, 0, 0] > 0.0f);
        }

        [Fact]
        public void PointTriangleDistance_SkinnyTriangle_InteriorPointHasZeroDistance()
        {
            Vector3d x1 = new Vector3d(0.0, 0.0, 0.0);
            Vector3d x2 = new Vector3d(0.0, 1.5, 0.0);
            Vector3d x3 = new Vector3d(1e6, 0.0, 0.0);
            Vector3d x0 = new Vector3d(3e5, 0.5, 0.0);
            double d = MeshSignedDistanceGrid.point_triangle_distance(ref x0, ref x1, ref x2, ref x3);
            Assert.True(d < 1e-3, "Expected double distance ~0 for interior point, got " + d);

            Vector3f f1 = new Vector3f(0.0f, 0.0f, 0.0f);
            Vector3f f2 = new Vector3f(0.0f, 1.2f, 0.0f);
            Vector3f f3 = new Vector3f(1000.0f, 0.0f, 0.0f);
            Vector3f f0 = new Vector3f(300.0f, 0.4f, 0.0f);
            float df = MeshSignedDistanceGrid.point_triangle_distance(ref f0, ref f1, ref f2, ref f3);
            Assert.True(df < 1e-2f, "Expected float distance ~0 for interior point, got " + df);
        }

        [Fact]
        public void FullGrid_SingleSlicePlanarMesh_SweepsInPlane()
        {
            DMesh3 tri = new DMesh3();
            int v0 = tri.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = tri.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = tri.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            tri.AppendTriangle(v0, v1, v2);

            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(tri, 1.0)
            {
                ExactBandWidth = 0,
                ExpandBounds = new Vector3d(4.0, 4.0, 0.0),
                ComputeMode = MeshSignedDistanceGrid.ComputeModes.FullGrid,
                ComputeSigns = true,
                UseParallel = false
            };
            sdf.Compute();

            float expected = (float)(4.0 * Math.Sqrt(2.0));
            float actual = sdf[0, 0, 0];
            Assert.True(Math.Abs(actual - expected) < 1e-3f,
                "Expected swept distance " + expected + " at (-4,-4,0) on single-slice grid, got " + actual);
        }

        [Fact]
        public void Reuse_ComputeWithoutSigns_ClearsStaleIntersectionsGrid()
        {
            DMesh3 box = MakeBox(0.0, 0.0, 0.0, 2.0, 2.0, 2.0);
            MeshSignedDistanceGrid sdf = new MeshSignedDistanceGrid(box, 0.5)
            {
                WantIntersectionsGrid = true,
                ComputeSigns = true,
                UseParallel = false
            };
            sdf.Compute();
            Assert.NotNull(sdf.IntersectionsGrid);

            sdf.CellSize = 1.0f;
            sdf.ComputeSigns = false;
            sdf.Compute();

            Assert.Null(sdf.IntersectionsGrid);
        }
    }
}
