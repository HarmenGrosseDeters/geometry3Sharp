using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntrinsicCommonSubdivision_A_ConfirmedTests
    {
        // IntrinsicCommonSubdivision.ToMesh: "the subdivision as a triangle mesh (each face fanned from its first corner)".
        // Flat two-sided triangle A (0,0,0), B (4,0,0), C (2,1,0): two mesh triangles, area 4 * 1 / 2 = 2 each, 4 in all.
        // The angle at C is 126.87 degrees on both sides, so FlipToDelaunay replaces AB by the loop C-C, which crosses AB at
        // X = (2,0,0). The common subdivision has the four faces AXC, XBC (front) and ACX, CBX (back), area 1 each: 4 in all.
        // Both sides have an edge C-X. ToMesh ignores that DMesh3.AppendTriangle refuses (NonManifoldID) the third and the
        // fourth triangle on C-X: the mesh has 2 of the 4 triangles and the area 2, without any sign of it.
        [Fact]
        public void ToMesh_DropsFaces_OfAFlatTwoSidedObtuseTriangle()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(4, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(2, 1, 0));
            Assert.True(mesh.AppendTriangle(a, b, c) >= 0, "premise: front triangle");
            Assert.True(mesh.AppendTriangle(a, c, b) >= 0, "premise: back triangle");
            Assert.True(mesh.IsClosed(), "premise: the input is closed");

            var T = new IntrinsicTriangulation(mesh);
            Assert.True(T.FlipToDelaunay() == 1, "premise: one flip");
            IntrinsicCommonSubdivision cs = T.ExtractCommonSubdivision();
            Assert.True(cs.Status == CommonSubdivisionStatus.Success, "premise: Success, but " + cs.Error);
            Assert.True(cs.Faces.Count == 4, "premise: four faces, got " + cs.Faces.Count);
            double faceArea = 0;
            foreach (IntrinsicCommonSubdivision.Face f in cs.Faces) faceArea += f.Area;
            Assert.True(Math.Abs(faceArea - 4) < 1e-9, "premise: the faces have the area 4, got " + faceArea);

            DMesh3 sub = cs.ToMesh();
            double area = 0;
            foreach (int tid in sub.TriangleIndices()) area += sub.GetTriArea(tid);
            Assert.True(Math.Abs(area - 4) < 1e-6,
                "ToMesh has the area " + area + " and " + sub.TriangleCount + " triangles; the subdivision has the area 4 and four triangles");
        }
    }
}
