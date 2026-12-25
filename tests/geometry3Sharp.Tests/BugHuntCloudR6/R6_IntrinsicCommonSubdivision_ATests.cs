using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntrinsicCommonSubdivision_ATests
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

        // CommonSubdivisionStatus.Inconsistent: "the traced intrinsic edges are not consistent". Here they are consistent.
        // Open cone over an octagon of radius about 1, apex 50 above it; one base edge is split and nothing else is changed.
        // The common subdivision is the triangulation itself: 7 whole input triangles and 2 parts of the eighth, 9 faces.
        // The new edge from the split point m to the apex lies inside one input triangle. Its trace arrives at the apex, but
        // passes it at a distance of about 1e-10 and goes around it through the edges there: a straight line that passes the
        // tip of a cone of angle sum w turns by pi, that is n pi / w = 8 * 3.1416 / 0.1218 = about 206 edges. The walk stops after
        // 6 * 8 + 20 = 68 steps, and the extraction reports "does not reach its head", although the trace is at its head.
        // The integer route gives the 9 faces for the same triangulation.
        [Fact]
        public void Extract_ReportsInconsistent_WhereTheTraceIsAtTheApexOfASteepCone()
        {
            const int n = 8;
            double[] x = { 1, 0.7, 0, -0.7, -1, -0.7, 0, 0.7 };
            double[] y = { 0, 0.7, 1, 0.7, 0, -0.7, -1, -0.7 };
            var mesh = new DMesh3();
            for (int i = 0; i < n; ++i) mesh.AppendVertex(new Vector3d(x[i], y[i], 0));
            int apex = mesh.AppendVertex(new Vector3d(0, 0, 50));
            double area = 0;
            for (int i = 0; i < n; ++i) {
                int tid = mesh.AppendTriangle(i, (i + 1) % n, apex);
                Assert.True(tid == i, "premise: triangle " + i);
                area += mesh.GetTriArea(tid);
            }

            int refused = 0, total = 0;
            string firstError = null;
            foreach (double s in new[] { 0.25, 0.5, 0.75 })
                for (int i = 0; i < n; ++i) {
                    string where = "base edge " + i + " split at " + s;
                    // halfedge 3 i runs along base edge i, on the boundary
                    var exact = new IntrinsicTriangulation(mesh);
                    Assert.True(exact.EnableIntegerCoordinates(), "premise: integer coordinates");
                    Assert.True(exact.Twin(3 * i) < 0 && exact.SplitEdge(3 * i, s) == n + 1, "premise: " + where);
                    IntrinsicCommonSubdivision ec = exact.ExtractCommonSubdivision();
                    Assert.True(ec.Status == CommonSubdivisionStatus.Success && ec.Faces.Count == n + 1 && ec.MaxIntrinsicAreaError < 1e-9,
                        "premise: 9 faces from the integers, " + where);

                    var T = new IntrinsicTriangulation(mesh);
                    Assert.True(T.SplitEdge(3 * i, s) == n + 1, "premise: " + where);
                    string err;
                    Assert.True(T.CheckConsistency(out err), "premise: consistent triangulation, " + err);
                    // every trace ends at the head of its edge (the edges are up to 50 long)
                    for (int h = 0; h < T.HalfedgeCount; ++h) {
                        List<Vector3d> path = T.TraceEdge(h);
                        double off = path[path.Count - 1].Distance(T.VertexPosition(T.Head(h)));
                        Assert.True(off < 1e-7, "premise: the trace of halfedge " + h + " ends " + off + " from its head, " + where);
                    }
                    IntrinsicCommonSubdivision cs = T.ExtractCommonSubdivision();
                    total++;
                    if (cs.Status != CommonSubdivisionStatus.Success) {
                        refused++;
                        if (firstError == null) firstError = where + ": " + cs.Error;
                        continue;
                    }
                    double sum = 0;
                    foreach (IntrinsicCommonSubdivision.Face f in cs.Faces) sum += f.Area;
                    Assert.True(cs.Faces.Count == n + 1 && Math.Abs(sum - area) < 1e-6 * area, "premise: 9 faces with the area of the cone, " + where);
                }
            Assert.True(refused == 0, refused + " of " + total + " correct triangulations are reported as Inconsistent, first " + firstError);
        }
    }
}
