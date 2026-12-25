using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_A_OpenContractTests
    {
        // Two triangles, all six vertices are handles (every pose is exactly linear in the handle fraction): a wall at z = 0
        // and a small tilted plate above its inside whose lowest corner is at z = 1. The plate moves by (0, 0, -1.2).
        static DMesh3 WallAndPlate(out Dictionary<int, Vector3d> target)
        {
            var m = new DMesh3();
            int w0 = m.AppendVertex(new Vector3d(-10, -10, 0)), w1 = m.AppendVertex(new Vector3d(10, -10, 0)), w2 = m.AppendVertex(new Vector3d(0, 15, 0));
            int p0 = m.AppendVertex(new Vector3d(-1, -1, 1)), p1 = m.AppendVertex(new Vector3d(1, -1, 1.04)), p2 = m.AppendVertex(new Vector3d(0, 1, 1.08));
            m.AppendTriangle(w0, w1, w2);
            m.AppendTriangle(p0, p1, p2);
            target = new Dictionary<int, Vector3d>();
            foreach (int v in new[] { w0, w1, w2 }) target[v] = m.GetVertex(v);
            foreach (int v in new[] { p0, p1, p2 }) target[v] = m.GetVertex(v) + new Vector3d(0, 0, -1.2);
            return m;
        }

        // Promise: Status.DegenerateTriangle; ARAP_DEFORMATION.md: "Validate finite coordinates, triangle geometry and handles";
        // the comment at HasRepresentableArea: "The three projected orientations decide collinearity exactly".
        // (0,0,0), (1,3,0), (3,9,0) are on the line y = 3x: 1 * 9 - 3 * 3 = 0, area exactly 0. With all vertices as handles the class
        // says DegenerateTriangle. With a free vertex the test runs on coordinates divided by 10, where rounding gives the triangle an area of
        // about 1e-17 and cotangents of about 1e16, and the solve reports Success (energy about 1e-16 for a strongly bent mesh).
        [Fact]
        public void CollapsedTriangle_WithAFreeVertex_IsSuccessInsteadOfDegenerateTriangle()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0)), b = mesh.AppendVertex(new Vector3d(1, 3, 0));
            int c = mesh.AppendVertex(new Vector3d(3, 9, 0)), d = mesh.AppendVertex(new Vector3d(10, 0, 0));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(c, d, a);
            Assert.Equal(2, mesh.TriangleCount);
            var handles = new Dictionary<int, Vector3d> { [a] = mesh.GetVertex(a), [c] = mesh.GetVertex(c), [d] = new Vector3d(15, 0, 5) };

            var all = new Dictionary<int, Vector3d>(handles);
            all[b] = mesh.GetVertex(b);
            Assert.Equal(ArapMeshDeformer.Status.DegenerateTriangle, new ArapMeshDeformer(mesh).Compute(all).Status);

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.True(result.Status == ArapMeshDeformer.Status.DegenerateTriangle,
                "a triangle of area exactly 0: expected DegenerateTriangle, got " + result.Status + " with energy " + result.Energy.ToString("R"));
        }
    }
}
