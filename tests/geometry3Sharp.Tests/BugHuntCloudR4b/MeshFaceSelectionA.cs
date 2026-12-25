using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b
{
    // Strip used below: vertices p_i = (i, i%2, 0), triangle t_i on p_i, p_i+1, p_i+2 (consistent orientation).
    // t_i shares edge (i,i+1) with t_i-1 and edge (i+1,i+2) with t_i+1; edge (i,i+2) is a boundary edge.
    // t_i and t_j share a vertex exactly if |i-j| <= 2.
    internal static class FaceSelA_Meshes
    {
        public static DMesh3 Strip(int nTris)
        {
            DMesh3 mesh = new DMesh3();
            for (int i = 0; i < nTris + 2; ++i)
                mesh.AppendVertex(new Vector3d(i, i % 2, 0));
            for (int i = 0; i < nTris; ++i) {
                int tid = (i % 2 == 0) ? mesh.AppendTriangle(i + 1, i, i + 2) : mesh.AppendTriangle(i, i + 1, i + 2);
                Assert.Equal(i, tid);
            }
            return mesh;
        }

        public static string Str(IEnumerable<int> ids)
        {
            return "{" + string.Join(",", ids.OrderBy(x => x).Select(x => x.ToString()).ToArray()) + "}";
        }
    }


    public class FaceSelA_01_ExpandRingsAfterDeselect
    {
        // Promise: "Expand selection by N vertex one-rings. This is *significantly* faster than calling
        //   ExpandToOnering() multiple times", so the same result as N single expansions.
        // Input: strip of 12 triangles. Select t0, expand by 2 rings; DeselectAll; select t0, expand by 2 rings again.
        // Exact: ring 1 of {0} is {0,1,2}, ring 2 is {0,1,2,3,4} (|i-j| <= 2), both times.
        // Code: the second call returns {0}: the bits of the first call are never cleared, so 1..4 count as visited.
        [Fact]
        public void SecondExpansionOnSameObject()
        {
            DMesh3 mesh = FaceSelA_Meshes.Strip(12);
            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(0);
            sel.ExpandToOneRingNeighbours(2);
            Assert.Equal("{0,1,2,3,4}", FaceSelA_Meshes.Str(sel));   // the first call is right

            sel.DeselectAll();
            sel.Select(0);
            sel.ExpandToOneRingNeighbours(2);
            string actual = FaceSelA_Meshes.Str(sel);
            Assert.True(actual == "{0,1,2,3,4}", "second expansion by 2 rings: expected {0,1,2,3,4}, actual " + actual);
        }
    }


    public class FaceSelA_02_RemoveBowtiesClosedFans
    {
        // Promise: "Find any "bowtie" vertices - ie vertex v such [that] there is multiple spans of triangles selected in v's
        //   triangle one-ring - and deselect those one-rings. Returns true if selection was modified."
        // Input: two tetrahedra (0,1,2,3) and (0,4,5,6) that share only vertex 0, all 8 triangles selected.
        // Exact: the one-ring of vertex 0 has two spans of 3 triangles each without a common edge, so it is a bowtie: these 6
        //   are deselected. The two triangles opposite vertex 0 stay (each of their vertices has one selected triangle). True, 2 left.
        // Code: a closed span has no border edge, border_edges = 0 at vertex 0: returns false, 8 left.
        [Fact]
        public void TwoTetrahedraSharingAVertex()
        {
            DMesh3 mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 1));
            mesh.AppendVertex(new Vector3d(0, 1, 1));
            mesh.AppendVertex(new Vector3d(-1, -1, 1));
            mesh.AppendVertex(new Vector3d(1, 0, -1));
            mesh.AppendVertex(new Vector3d(-1, -1, -1));
            mesh.AppendVertex(new Vector3d(0, 1, -1));
            int[] opposite = new int[2];
            for (int k = 0; k < 2; ++k) {
                int a = 1 + 3 * k, b = 2 + 3 * k, c = 3 + 3 * k;
                Assert.True(mesh.AppendTriangle(0, b, a) >= 0);
                Assert.True(mesh.AppendTriangle(0, c, b) >= 0);
                Assert.True(mesh.AppendTriangle(0, a, c) >= 0);
                opposite[k] = mesh.AppendTriangle(a, b, c);
                Assert.True(opposite[k] >= 0);
            }
            Assert.True(mesh.IsBowtieVertex(0));

            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(mesh.TriangleIndices());
            Assert.Equal(8, sel.Count);

            bool modified = sel.RemoveBowties();
            string expected = FaceSelA_Meshes.Str(opposite);
            string actual = FaceSelA_Meshes.Str(sel);
            Assert.True(modified && actual == expected,
                "expected true and " + expected + ", actual " + modified + " and " + actual);
        }
    }


    public class FaceSelA_03_FindNeighbourTrisDuplicates
    {
        // Promise: "find set of tris just outside border of selection". A set holds each triangle once.
        // Input: strip of 3 triangles, t0 and t2 selected.
        // Exact: the only triangle outside is t1, so 1 entry.
        // Code: t1 is added once from t0 and once from t2: [1, 1].
        [Fact]
        public void TriangleBetweenTwoSelected()
        {
            DMesh3 mesh = FaceSelA_Meshes.Strip(3);
            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(0);
            sel.Select(2);
            List<int> nbrs = sel.FindNeighbourTris();
            Assert.True(nbrs.Count == 1 && nbrs[0] == 1,
                "expected {1}, actual " + FaceSelA_Meshes.Str(nbrs));
        }
    }


    public class FaceSelA_04_ClipLonersAtMeshBoundary
    {
        // OpenContract (no comment in MeshFaceSelection defines a loner). ClipFins(bool bClipLoners): "return true if we clipped
        //   something". MeshEditor: "'loner' triangles that have no connected neighbours".
        // Input: strip of 7 triangles, only t3 selected.
        // Expected: t3 has no selected neighbour (0 in, 2 out, 1 boundary edge), so it is a loner: true, 0 left.
        // Code: a loner needs nbr_out == 3, a triangle at the mesh boundary has at most 2: returns false, 1 left.
        [Fact]
        public void SingleSelectedTriangleAtBoundary()
        {
            DMesh3 mesh = FaceSelA_Meshes.Strip(7);
            MeshFaceSelection sel = new MeshFaceSelection(mesh);
            sel.Select(3);
            bool clipped = sel.ClipFins(true);
            Assert.True(clipped && sel.Count == 0,
                "expected true and 0 triangles, actual " + clipped + " and " + sel.Count);
        }
    }
}
