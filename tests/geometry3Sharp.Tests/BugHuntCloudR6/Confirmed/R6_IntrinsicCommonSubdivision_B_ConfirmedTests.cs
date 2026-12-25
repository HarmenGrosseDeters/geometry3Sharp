using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntrinsicCommonSubdivision_B_ConfirmedTests
    {
        // Promise: IntrinsicCommonSubdivision.ToMesh "the subdivision as a triangle mesh (each face fanned from its first corner)",
        // and the class comment "The face areas sum to the input triangle areas".
        // Input: a closed surface of two triangles back to back, a = (0,1,0), b = (-3,0,0), c = (4,0,0), obtuse at a. Each triangle has
        // the area 7 * 1 / 2 = 3.5, both together 7. The angles opposite b-c sum to 2 * 147.5 > 180 degrees, so FlipToDelaunay flips
        // b-c once, to the loop a -> a of length 2 through the foot p = (0,0,0) of the height. The subdivision has the four triangles
        // a b p and a p c, front and back, of areas 1.5, 2, 2, 1.5. The front and the back piece a-p join the same two points, so the edge
        // a-p has four faces: DMesh3.AppendTriangle refuses the last two (NonManifoldID), and ToMesh ignores that: half the surface is lost.
        [Fact]
        public void ToMesh_SilentlyDropsHalfTheSurface_OfTwoTrianglesBackToBack()
        {
            foreach (bool integers in new[] { false, true }) {
                string route = integers ? "integer route" : "traced route";
                var mesh = new DMesh3();
                int a = mesh.AppendVertex(new Vector3d(0, 1, 0));
                int b = mesh.AppendVertex(new Vector3d(-3, 0, 0));
                int c = mesh.AppendVertex(new Vector3d(4, 0, 0));
                Assert.True(mesh.AppendTriangle(a, b, c) >= 0, "premise: front triangle");
                Assert.True(mesh.AppendTriangle(a, c, b) >= 0, "premise: back triangle");
                Assert.True(mesh.IsClosed(), "premise: the input is closed");

                var T = new IntrinsicTriangulation(mesh);
                if (integers) Assert.True(T.EnableIntegerCoordinates(), "premise: integer coordinates on");
                int flips = T.FlipToDelaunay();
                Assert.True(flips == 1, "premise: one flip, got " + flips);
                Assert.True(T.HasIntegerCoordinates == integers, "premise: " + route);

                IntrinsicCommonSubdivision cs = T.ExtractCommonSubdivision();
                Assert.True(cs.Status == CommonSubdivisionStatus.Success, "premise: " + route + ": " + cs.Error);
                Assert.True(cs.Points.Count == 4, "premise: one crossing, points " + cs.Points.Count);
                Assert.True(cs.Points[3].Length < 1e-9, "premise: the crossing is the foot of the height, got " + cs.Points[3]);
                double faceArea = 0;
                int fan = 0;
                foreach (IntrinsicCommonSubdivision.Face f in cs.Faces) { faceArea += f.Area; fan += f.Corners.Length - 2; }
                Assert.True(cs.Faces.Count == 4 && fan == 4, "premise: four triangular faces, got " + cs.Faces.Count);
                Assert.True(Math.Abs(faceArea - 7) < 1e-9, "premise: the faces have the area 7, got " + faceArea);

                DMesh3 sub = cs.ToMesh();
                double area = 0;
                foreach (int tid in sub.TriangleIndices()) area += sub.GetTriArea(tid);
                Assert.True(Math.Abs(area - 7) < 1e-6,
                    route + ": ToMesh of a Success with 4 faces of area 7 has " + sub.TriangleCount + " triangles of area " + area);
            }
        }
    }
}
