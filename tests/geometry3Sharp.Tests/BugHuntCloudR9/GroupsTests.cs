using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Groups
{
    public class GroupsTests
    {
        class Collector : IMeshComponentManager
        {
            public List<MeshDecomposition.Component> Components = new List<MeshDecomposition.Component>();
            public void AddComponent(MeshDecomposition.Component C) { Components.Add(C); }
            public void ClearAllComponents() { Components.Clear(); }
        }

        // Open strip: triangle i is (i, i+1, i+2), its neighbours are i-1 and i+1; one group id per triangle.
        static DMesh3 Strip(params int[] groups)
        {
            var mesh = new DMesh3(false, false, false, true);
            for (int i = 0; i < groups.Length + 2; ++i)
                mesh.AppendVertex(new Vector3d(i, (i % 2) * 2.0, 0));
            for (int i = 0; i < groups.Length; ++i) {
                int tid = (i % 2 == 0) ? mesh.AppendTriangle(i, i + 2, i + 1, groups[i])
                                       : mesh.AppendTriangle(i, i + 1, i + 2, groups[i]);
                Assert.Equal(i, tid);
            }
            return mesh;
        }

        // Triangle soup whose vertex count reaches exactly MaxComponentSize-2 (62000-2 = 3*20666, 5-2 = 3*1):
        // no flush there, and the next triangle brings 3 new vertices, one more than the limit.
        [Theory]
        [InlineData(5, 2)]
        [InlineData(62000, 20667)]      // 62000 is the default
        public void MeshDecomposition_TriangleSoup_StaysWithinTheVertexLimit(int maxSize, int nTris)
        {
            var mesh = new DMesh3(false);
            for (int i = 0; i < nTris; ++i) {
                int a = mesh.AppendVertex(new Vector3d(2.0 * i, 0, 0));
                int b = mesh.AppendVertex(new Vector3d(2.0 * i + 1, 0, 0));
                int c = mesh.AppendVertex(new Vector3d(2.0 * i, 1, 0));
                mesh.AppendTriangle(a, b, c);
            }
            var collector = new Collector();
            var decomp = new MeshDecomposition(mesh, collector);
            if (maxSize != 62000)
                decomp.MaxComponentSize = maxSize;
            Assert.Equal(maxSize, decomp.MaxComponentSize);

            Exception thrown = Record.Exception(() => decomp.BuildLinear());
            Assert.Null(thrown);

            int total = 0;
            foreach (MeshDecomposition.Component c in collector.Components) {
                Assert.True(c.source_vertices.Length <= maxSize);
                total += c.tri_count;
            }
            Assert.Equal(nTris, total);
        }

        // Triangle 0 is background, has two mesh boundary edges, and its only neighbour is in group 1.
        [Fact]
        public void FillEars_TwoBoundaryEdges_SwapsToTheOnlyNeighbourGroup()
        {
            DMesh3 mesh = Strip(0, 1, 1, 1);
            int filled = new FaceGroupOptimizer(mesh).FillEars(false);
            Assert.Equal(1, mesh.GetTriangleGroup(0));
            Assert.Equal(1, filled);
        }

        // Middle triangle in group 1, two neighbours in the background, one in group 1: an ear of the background.
        // With background id 0 it is swapped; -1 (AppendTriangle's default group) must give the same.
        [Fact]
        public void FillEars_BackgroundIdMinusOne_SwapsAnEarToTheBackground()
        {
            var mesh = new DMesh3(false, false, false, true);
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(1, 2, 0));
            int ab = mesh.AppendVertex(new Vector3d(1, -2, 0));
            int bc = mesh.AppendVertex(new Vector3d(3, 2, 0));
            int ca = mesh.AppendVertex(new Vector3d(-1, 2, 0));
            int mid = mesh.AppendTriangle(a, b, c, 1);
            int t0 = mesh.AppendTriangle(b, a, ab);         // no group given: -1
            int t1 = mesh.AppendTriangle(c, b, bc);
            int t2 = mesh.AppendTriangle(a, c, ca, 1);
            Assert.Equal(-1, mesh.GetTriangleGroup(t0));
            Assert.Equal(-1, mesh.GetTriangleGroup(t1));
            Assert.Equal(1, mesh.GetTriangleGroup(t2));

            // only the middle triangle is visited, so the result does not depend on the visiting order
            var opt = new FaceGroupOptimizer(mesh) { BackgroundGroupID = -1 };
            opt.GetEnumeratorF = () => new int[] { mid };
            int filled = opt.FillEars(false);
            Assert.Equal(-1, mesh.GetTriangleGroup(mid));
            Assert.Equal(1, filled);
        }

        // Groups 0 0 1 1: contracting by one ring changes triangle 2 only. The count also includes triangles 0 and 1,
        // which already are background (DilateAllGroups counts changed triangles only).
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void ContractAllGroups_CountsOnlyChangedTriangles()
        {
            DMesh3 mesh = Strip(0, 0, 1, 1);
            int count = new FaceGroupOptimizer(mesh).ContractAllGroups(1, true);
            Assert.Equal(0, mesh.GetTriangleGroup(2));
            Assert.Equal(1, mesh.GetTriangleGroup(3));
            Assert.Equal(1, count);
        }
    }
}
