using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.Confirmed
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

    public class Everyday_04_NeighbourTrisOfAnyRegion
    {
        // Grid of 8 x 8 squares, an L of squares selected: the outside triangle in the corner of the L touches two selected ones.
        [Fact] public void ListHasNoTriangleTwice()
        {
            var m = new DMesh3(); int n = 8;
            for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) m.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { int a = j * (n + 1) + i; m.AppendTriangle(a, a + 1, a + n + 2); m.AppendTriangle(a, a + n + 2, a + n + 1); }
            var sel = new MeshFaceSelection(m);
            sel.Select(t => { var c = m.GetTriCentroid(t); return c.x < 2 || c.y > 6; });
            var nb = sel.FindNeighbourTris();
            Assert.True(nb.Count == nb.Distinct().Count(), nb.Count + " entries, " + nb.Distinct().Count() + " different triangles");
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
}
