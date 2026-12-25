using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_BiharmonicMeshDeformer_B_OpenContractTests
    {
        // Promise (docs/design/BIHARMONIC_DEFORMATION.md, Behaviour): "DegenerateTriangle (exact zero-area test)",
        // "Mesh is null unless Success".
        // By hand: A = (0,0,0), M = (1,3,0), B = 3 M = (3,9,0), so the triangle (B, A, M) has twice the area
        // |1*9 - 3*3| = 0 exactly (small integers, no rounding in the input). The status must be DegenerateTriangle.
        // The code tests the area of the coordinates divided by the component size 10: in doubles
        // 0.1*0.9 - 0.3*0.3 = 1.4e-17 > 0, so it goes on with cotangents of about 1e16 and reports Success.
        [Fact]
        public void CollinearTriangleOnASlantedEdge_IsReportedAsSuccess()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(3, 9, 0));
            int d = mesh.AppendVertex(new Vector3d(0, 10, 0));
            int e = mesh.AppendVertex(new Vector3d(3, 0, 0));
            int m = mesh.AppendVertex(new Vector3d(1, 3, 0));
            Assert.True(mesh.AppendTriangle(a, b, d) >= 0, "premise: triangle A B D");
            Assert.True(mesh.AppendTriangle(b, a, m) >= 0, "premise: collinear triangle B A M");
            Assert.True(mesh.AppendTriangle(a, e, m) >= 0, "premise: triangle A E M");
            Assert.True(mesh.AppendTriangle(e, b, m) >= 0, "premise: triangle E B M");
            Assert.Equal(4, mesh.TriangleCount);

            var handles = new Dictionary<int, Vector3d>();
            handles[a] = mesh.GetVertex(a);
            handles[b] = mesh.GetVertex(b);
            handles[d] = mesh.GetVertex(d);
            handles[e] = mesh.GetVertex(e) + new Vector3d(0, 0, 1);

            // premise: with every vertex a handle the class itself calls this mesh degenerate
            var all = new Dictionary<int, Vector3d>(handles);
            all[m] = mesh.GetVertex(m);
            var control = new BiharmonicMeshDeformer(mesh).Compute(all);
            Assert.True(control.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle,
                "premise: all vertices as handles gives DegenerateTriangle, got " + control.Status);

            var result = new BiharmonicMeshDeformer(mesh).Compute(handles);
            Assert.True(result.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle,
                "exactly collinear triangle (0,0) (1,3) (3,9): expected DegenerateTriangle, got " + result.Status);
        }
    }
}
