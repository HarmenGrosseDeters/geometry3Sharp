using System;
using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_WindingNumberOctree_A_Tests
    {
        static DMesh3 MakeClosedBox(Vector3d min, Vector3d max)
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(min.x, min.y, min.z));
            int v1 = m.AppendVertex(new Vector3d(max.x, min.y, min.z));
            int v2 = m.AppendVertex(new Vector3d(max.x, max.y, min.z));
            int v3 = m.AppendVertex(new Vector3d(min.x, max.y, min.z));
            int v4 = m.AppendVertex(new Vector3d(min.x, min.y, max.z));
            int v5 = m.AppendVertex(new Vector3d(max.x, min.y, max.z));
            int v6 = m.AppendVertex(new Vector3d(max.x, max.y, max.z));
            int v7 = m.AppendVertex(new Vector3d(min.x, max.y, max.z));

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
        public void BuildOnGrid_ChangedCombineF_InvalidatesCachedNodeValues()
        {
            DMesh3 boxA = MakeClosedBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMesh3 boxB = MakeClosedBox(new Vector3d(0.75, 0.75, 0.75), new Vector3d(1.75, 1.75, 1.75));
            DMeshAABBTree3 treeA = new DMeshAABBTree3(boxA, true);
            DMeshAABBTree3 treeB = new DMeshAABBTree3(boxB, true);

            WindingNumberOctree octree = new WindingNumberOctree(
                new DMesh3[] { boxA, boxB },
                new DMeshAABBTree3[] { treeA, treeB },
                w => Math.Max(w[0], w[1]));

            Vector3d origin = new Vector3d(-0.5, -0.5, -0.5);
            double cellSize = 0.25;
            int depth = 4;

            octree.BuildOnGrid(origin, cellSize, depth);
            Vector3i insideAOutsideB = new Vector3i(3, 3, 3);
            Assert.True(octree.NodeValue(insideAOutsideB) > 0.5);

            octree.CombineF = w => Math.Min(w[0], w[1]);
            octree.BuildOnGrid(origin, cellSize, depth);

            double intersectionValue = octree.NodeValue(insideAOutsideB);
            Assert.True(intersectionValue < 0.5, "Expected intersection value 0 at (0.25, 0.25, 0.25), got " + intersectionValue);
        }

        [Fact]
        public void Build_NegativeMaxDepth_ThrowsArgumentException()
        {
            DMesh3 box = MakeClosedBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMeshAABBTree3 tree = new DMeshAABBTree3(box, true);
            WindingNumberOctree octree = new WindingNumberOctree(box, tree) {
                TargetLeafCellSize = 0,
                PaddingCells = 2,
                MaxDepth = -25
            };

            Assert.Throws<ArgumentException>(() => octree.Build());
        }

        [Fact]
        public void Build_CollapsedTriangleAwayFromOrigin_DoesNotProduceCoincidingNodes()
        {
            DMesh3 collapsed = new DMesh3();
            int v0 = collapsed.AppendVertex(new Vector3d(10, 10, 10));
            int v1 = collapsed.AppendVertex(new Vector3d(10, 10, 10));
            int v2 = collapsed.AppendVertex(new Vector3d(10, 10, 10));
            collapsed.AppendTriangle(v0, v1, v2);
            DMeshAABBTree3 tree = new DMeshAABBTree3(collapsed, true);

            WindingNumberOctree octree = new WindingNumberOctree(collapsed, tree) {
                TargetLeafCellSize = 0,
                PaddingCells = 2,
                MaxDepth = 4
            };

            bool threw = false;
            try {
                octree.Build();
            } catch (ArgumentException) {
                threw = true;
            }

            if (!threw) {
                Assert.True(octree.Origin.x + octree.LeafCellSize > octree.Origin.x);
                Assert.True(octree.SurfaceCells.Count < octree.LeafCount * octree.LeafCount * octree.LeafCount);
            }
        }

        [Fact]
        public void Build_ZeroPaddingWithFractionalGridOffset_CoversMeshSurface()
        {
            DMesh3 box = MakeClosedBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            DMeshAABBTree3 tree = new DMeshAABBTree3(box, true);
            WindingNumberOctree octree = new WindingNumberOctree(box, tree) {
                TargetLeafCellSize = 0,
                MaxDepth = 3,
                PaddingCells = 0,
                GridOffset = new Vector3d(0.5, 0.5, 0.5)
            };

            octree.Build();

            Vector3d gridMax = octree.Origin + octree.LeafCount * octree.LeafCellSize * Vector3d.One;
            Assert.True(gridMax.x >= 1.0 - 1e-9);
            Assert.True(gridMax.y >= 1.0 - 1e-9);
            Assert.True(gridMax.z >= 1.0 - 1e-9);

            Vector3d posXFaceCenter = new Vector3d(1.0, 0.5, 0.5);
            bool covered = false;
            double h = octree.LeafCellSize;
            foreach (Vector3i c in octree.SurfaceCells) {
                Vector3d cMin = octree.Origin + h * new Vector3d(c.x, c.y, c.z);
                Vector3d cMax = cMin + h * Vector3d.One;
                if (posXFaceCenter.x >= cMin.x - 1e-9 && posXFaceCenter.x <= cMax.x + 1e-9
                    && posXFaceCenter.y >= cMin.y - 1e-9 && posXFaceCenter.y <= cMax.y + 1e-9
                    && posXFaceCenter.z >= cMin.z - 1e-9 && posXFaceCenter.z <= cMax.z + 1e-9) {
                    covered = true;
                    break;
                }
            }
            Assert.True(covered);
        }
    }
}
