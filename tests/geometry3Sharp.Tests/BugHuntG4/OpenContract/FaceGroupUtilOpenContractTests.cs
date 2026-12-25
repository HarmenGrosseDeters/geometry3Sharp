using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class FaceGroupUtilOpenContractTests
    {
        private static DMesh3 BuildSeparateTrianglesMesh(int count, bool wantGroups, int[] groups = null)
        {
            DMesh3 mesh = new DMesh3(bWantNormals: true, bWantColors: false, bWantUVs: false, bWantTriGroups: wantGroups);
            for (int i = 0; i < count; ++i)
            {
                double x = i * 3.0;
                int v0 = mesh.AppendVertex(new Vector3d(x, 0.0, 0.0));
                int v1 = mesh.AppendVertex(new Vector3d(x + 1.0, 0.0, 0.0));
                int v2 = mesh.AppendVertex(new Vector3d(x, 1.0, 0.0));
                int tid = (groups != null)
                    ? mesh.AppendTriangle(v0, v1, v2, groups[i])
                    : mesh.AppendTriangle(v0, v1, v2);
                Assert.True(tid >= 0);
            }
            return mesh;
        }

        // mesh/FaceGroupUtil.cs: SeparateMeshByGroups does not check mesh.HasTriangleGroups and fabricates
        // a phantom group ID -1, contradicting FindAllGroups, CountAllGroups, FindTriangleSetsByGroup, and FindTrianglesByGroup.
        [Fact]
        public void SeparateMeshByGroups_OutGroupIDs_WithoutTriangleGroups_ReturnsEmpty()
        {
            DMesh3 mesh = BuildSeparateTrianglesMesh(3, wantGroups: false);
            Assert.False(mesh.HasTriangleGroups);
            Assert.Empty(FaceGroupUtil.FindAllGroups(mesh));
            Assert.Empty(FaceGroupUtil.FindTriangleSetsByGroup(mesh));
            Assert.Empty(FaceGroupUtil.FindTrianglesByGroup(mesh, -1));

            DMesh3[] subs = FaceGroupUtil.SeparateMeshByGroups(mesh, out int[] groupIDs);

            Assert.Empty(subs);
            Assert.Empty(groupIDs);
        }

        // mesh/FaceGroupUtil.cs: FindTriangleSetsByGroup defaults ignoreGID to int.MinValue, so the 1-arg call
        // silently drops triangles with valid group ID int.MinValue.
        [Fact]
        public void FindTriangleSetsByGroup_DefaultIgnoreGID_PreservesIntMinValueGroup()
        {
            DMesh3 mesh = BuildSeparateTrianglesMesh(3, wantGroups: true, groups: new int[] { int.MinValue, 0, int.MinValue });
            HashSet<int> allGroups = FaceGroupUtil.FindAllGroups(mesh);
            Assert.Contains(int.MinValue, allGroups);
            Assert.Contains(0, allGroups);

            int[][] sets = FaceGroupUtil.FindTriangleSetsByGroup(mesh);

            Assert.Equal(2, sets.Length);
            Assert.Equal(new int[] { 0, 2 }, sets[0]);
            Assert.Equal(new int[] { 1 }, sets[1]);
        }

        // mesh/FaceGroupUtil.cs: SetGroupID(mesh, triangles, to) mutates earlier valid triangles before throwing on an invalid ID.
        [Fact]
        public void SetGroupID_SubsetWithInvalidTriangleID_DoesNotPartiallyMutate()
        {
            DMesh3 mesh = BuildSeparateTrianglesMesh(3, wantGroups: true, groups: new int[] { 1, 1, 1 });
            int origMaxGroup = mesh.MaxGroupID;

            Assert.ThrowsAny<Exception>(() => FaceGroupUtil.SetGroupID(mesh, new int[] { 0, -1, 2 }, 5));

            Assert.Equal(1, mesh.GetTriangleGroup(0));
            Assert.Equal(1, mesh.GetTriangleGroup(1));
            Assert.Equal(1, mesh.GetTriangleGroup(2));
            Assert.Equal(origMaxGroup, mesh.MaxGroupID);
        }

        // mesh/FaceGroupUtil.cs: SetGroupID(mesh, triangles, to) does not check mesh.IsTriangle(tid); on a non-compact mesh,
        // a deleted triangle ID is silently accepted in Release (writing to the deleted slot) or partially mutates before throwing in Debug.
        [Fact]
        public void SetGroupID_SubsetWithDeletedTriangleID_RejectsWithoutPartialMutation()
        {
            DMesh3 mesh = BuildSeparateTrianglesMesh(3, wantGroups: true, groups: new int[] { 1, 1, 1 });
            MeshResult res = mesh.RemoveTriangle(1);
            Assert.Equal(MeshResult.Ok, res);
            Assert.False(mesh.IsTriangle(1));
            Assert.False(mesh.IsCompactT);

            bool threw = false;
            try
            {
                FaceGroupUtil.SetGroupID(mesh, new int[] { 0, 1, 2 }, 5);
            }
            catch (Exception)
            {
                threw = true;
            }

            Assert.True(threw);
            Assert.Equal(1, mesh.GetTriangleGroup(0));
            Assert.Equal(1, mesh.GetTriangleGroup(2));
        }
    }
}
