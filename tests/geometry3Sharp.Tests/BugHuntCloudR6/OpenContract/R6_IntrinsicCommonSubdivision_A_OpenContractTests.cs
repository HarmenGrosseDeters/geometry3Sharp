using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_IntrinsicCommonSubdivision_A_OpenContractTests
    {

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
