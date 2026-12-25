using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_WindingNumberOctree_B_Tests
    {
        private static DMesh3 MakeClosedCube(Vector3d min, Vector3d max)
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = mesh.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = mesh.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = mesh.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = mesh.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = mesh.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = mesh.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = mesh.AppendVertex(new Vector3d(min.x, max.y, max.z));

            mesh.AppendTriangle(v0, v3, v2);
            mesh.AppendTriangle(v0, v2, v1);
            mesh.AppendTriangle(v4, v5, v6);
            mesh.AppendTriangle(v4, v6, v7);
            mesh.AppendTriangle(v0, v1, v5);
            mesh.AppendTriangle(v0, v5, v4);
            mesh.AppendTriangle(v2, v3, v7);
            mesh.AppendTriangle(v2, v7, v6);
            mesh.AppendTriangle(v0, v4, v7);
            mesh.AppendTriangle(v0, v7, v3);
            mesh.AppendTriangle(v1, v2, v6);
            mesh.AppendTriangle(v1, v6, v5);
            return mesh;
        }

        [Fact]
        public void Build_EmptyMesh_ThrowsArgumentException()
        {
            DMesh3 mesh = new DMesh3();
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            WindingNumberOctree octree = new WindingNumberOctree(mesh, spatial);

            Assert.Throws<ArgumentException>(() => octree.Build());
        }

        [Fact]
        public void TriangleBoxOverlap_VertexAtBoxCenter_ReturnsTrue()
        {
            Vector3d v0 = new Vector3d(7.141592653589793e6, 5.718281828459045e6, 3.414213562373095e6);
            Vector3d v1 = Vector3d.Zero;
            Vector3d v2 = new Vector3d(v0.x + 10.0, v0.y - 7.3, v0.z + 13.7);

            Assert.True(WindingNumberOctree.TriangleBoxOverlap(v0, v1, v2, 1e-5));
        }

        [Fact]
        public void Build_NegativeMaxDepth_ThrowsArgumentException()
        {
            DMesh3 mesh = MakeClosedCube(Vector3d.Zero, Vector3d.One);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            WindingNumberOctree octree = new WindingNumberOctree(mesh, spatial);
            octree.MaxDepth = -29;

            Assert.Throws<ArgumentException>(() => octree.Build());
        }

        [Fact]
        public void Build_AfterFailedBuildOnGrid_DoesNotReuseOldGridCache()
        {
            DMesh3 mesh = MakeClosedCube(Vector3d.Zero, Vector3d.One);
            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            WindingNumberOctree octree = new WindingNumberOctree(mesh, spatial);

            Vector3d insideOrigin = new Vector3d(0.25, 0.25, 0.25);
            octree.BuildOnGrid(insideOrigin, 0.125, 2);
            Assert.True(octree.NodeValue(Vector3i.Zero) > 0.9);

            mesh.AppendVertex(Vector3d.Zero);
            Assert.Throws<Exception>(() => octree.BuildOnGrid(insideOrigin, 0.125, 2));

            spatial.Build();
            octree.TargetLeafCellSize = 0.25;
            octree.PaddingCells = 2;
            octree.Build();

            Assert.True(octree.NodeValue(Vector3i.Zero) < 0.1);
        }

        [Fact]
        public void BuildOnGrid_ChangedCombineF_InvalidatesCache()
        {
            DMesh3 meshA = MakeClosedCube(Vector3d.Zero, Vector3d.One);
            DMesh3 meshB = MakeClosedCube(new Vector3d(2.0, 2.0, 2.0), new Vector3d(3.0, 3.0, 3.0));
            DMeshAABBTree3 spatialA = new DMeshAABBTree3(meshA, true);
            DMeshAABBTree3 spatialB = new DMeshAABBTree3(meshB, true);

            WindingNumberOctree octree = new WindingNumberOctree(
                new DMesh3[] { meshA, meshB },
                new DMeshAABBTree3[] { spatialA, spatialB },
                w => Math.Max(w[0], w[1]));

            Vector3d gridOrigin = new Vector3d(0.25, 0.25, 0.25);
            octree.BuildOnGrid(gridOrigin, 0.125, 2);
            Assert.True(octree.NodeValue(Vector3i.Zero) > 0.9);

            octree.CombineF = w => Math.Min(w[0], w[1]);
            octree.BuildOnGrid(gridOrigin, 0.125, 2);

            Assert.True(octree.NodeValue(Vector3i.Zero) < 0.1);
        }

        [Fact]
        public void Build_CollapsedTriangleAwayFromOrigin_HasDistinctGridNodesOrThrows()
        {
            DMesh3 mesh = new DMesh3();
            Vector3d p = new Vector3d(5.0, 5.0, 5.0);
            int a = mesh.AppendVertex(p);
            int b = mesh.AppendVertex(p);
            int c = mesh.AppendVertex(p);
            mesh.AppendTriangle(a, b, c);

            DMeshAABBTree3 spatial = new DMeshAABBTree3(mesh, true);
            WindingNumberOctree octree = new WindingNumberOctree(mesh, spatial);
            octree.MaxDepth = 3;
            octree.PaddingCells = 2;
            octree.TargetLeafCellSize = 0.0;

            bool threw = false;
            try {
                octree.Build();
            } catch (ArgumentException) {
                threw = true;
            }

            if (threw == false) {
                Assert.True(octree.Origin.x + octree.LeafCellSize > octree.Origin.x);
                Assert.DoesNotContain(Vector3i.Zero, octree.SurfaceCells);
            }
        }
    }
}
