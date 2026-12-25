using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR4b.OpenContract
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
