using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.Groups
{
    [Trait("BugHunt", "OpenContract")]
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

        // Groups 0 0 1 1: contracting by one ring changes triangle 2 only. The count also includes triangles 0 and 1,
        // which already are background (DilateAllGroups counts changed triangles only).
        [Fact]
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
