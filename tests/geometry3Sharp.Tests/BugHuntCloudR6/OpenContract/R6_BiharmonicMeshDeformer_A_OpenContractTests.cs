using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_BiharmonicMeshDeformer_A_OpenContractTests
    {
        // Twice the area of a triangle with small integer coordinates in the plane z = 0: exact in double.
        static double TwiceArea(DMesh3 mesh, int tid)
        {
            Index3i t = mesh.GetTriangle(tid);
            Vector3d a = mesh.GetVertex(t.a), b = mesh.GetVertex(t.b), c = mesh.GetVertex(t.c);
            return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        }

        // Promise (docs/design/BIHARMONIC_DEFORMATION.md, Behaviour): "`DegenerateTriangle` (exact zero-area test)";
        // `NumericalRange` is only for overflow, underflow and non-finite intermediates.
        // Hand calculation: (0,0,0), (3,5,0), (9,15,0) lie on one line, twice the area = 3*15 - 5*9 = 0 exactly.
        // Compute() tests the coordinates after the division by the size 15: (1/5, 1/3) and (3/5, 1) are rounded, their
        // cross product is 2.8e-17 instead of 0, and the triangle passes as one with an area.
        [Fact]
        public void ExactlyCollinearTriangle_IsNotReportedAsDegenerateTriangle()
        {
            // One triangle, one free vertex.
            var single = new DMesh3(MeshComponents.None);
            single.AppendVertex(new Vector3d(0, 0, 0));
            single.AppendVertex(new Vector3d(3, 5, 0));
            single.AppendVertex(new Vector3d(9, 15, 0));
            int flat = single.AppendTriangle(0, 1, 2);
            Assert.True(flat >= 0, "premise: the triangle was not appended");
            Assert.True(TwiceArea(single, flat) == 0, "premise: the triangle is not collinear");

            // The same triangle with every vertex a handle takes the exact test and is refused as documented.
            var all = new Dictionary<int, Vector3d>();
            foreach (int v in single.VertexIndices()) all[v] = single.GetVertex(v);
            var allFixed = new BiharmonicMeshDeformer(single).Compute(all);
            Assert.True(allFixed.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle,
                "premise: with every vertex a handle the status is " + allFixed.Status);

            // A 15 x 9 rectangle cut along its diagonal, with the point (5,3) of the diagonal used on one side only (T-junction)
            // and closed by the flat triangle (0,2,1): 15*3 - 9*5 = 0.
            var rectangle = new DMesh3(MeshComponents.None);
            rectangle.AppendVertex(new Vector3d(0, 0, 0));
            rectangle.AppendVertex(new Vector3d(15, 9, 0));
            rectangle.AppendVertex(new Vector3d(5, 3, 0));
            rectangle.AppendVertex(new Vector3d(0, 9, 0));
            rectangle.AppendVertex(new Vector3d(15, 0, 0));
            int t0 = rectangle.AppendTriangle(0, 1, 3);
            int t1 = rectangle.AppendTriangle(0, 2, 1);
            int t2 = rectangle.AppendTriangle(0, 4, 2);
            int t3 = rectangle.AppendTriangle(2, 4, 1);
            Assert.True(t0 >= 0 && t1 >= 0 && t2 >= 0 && t3 >= 0, "premise: a triangle was not appended");
            Assert.True(TwiceArea(rectangle, t0) > 0 && TwiceArea(rectangle, t1) == 0 &&
                TwiceArea(rectangle, t2) > 0 && TwiceArea(rectangle, t3) > 0, "premise: only the triangle (0,2,1) is flat");

            var singleResult = new BiharmonicMeshDeformer(single).Compute(new Dictionary<int, Vector3d> {
                [0] = single.GetVertex(0), [2] = single.GetVertex(2) + Vector3d.AxisZ });
            var rectangleResult = new BiharmonicMeshDeformer(rectangle).Compute(new Dictionary<int, Vector3d> {
                [3] = rectangle.GetVertex(3), [4] = rectangle.GetVertex(4) + Vector3d.AxisZ });
            Assert.True(singleResult.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle &&
                rectangleResult.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle,
                "expected DegenerateTriangle for both, got " + singleResult.Status + " for the single flat triangle and " +
                rectangleResult.Status + " for the rectangle with a flat triangle");
        }
    }
}
