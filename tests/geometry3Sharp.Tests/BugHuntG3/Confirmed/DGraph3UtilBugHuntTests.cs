using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.Confirmed
{
    public class DGraph3UtilBugHuntTests
    {
        [Fact]
        public void ExtractCurves_CurveOrientationF_RespectsGetEdgeVDirectionRegardlessOfStartVertex()
        {
            var failures = new List<string>();

            // 1) Open path where interior vertex has smaller ID than both boundary endpoints:
            //    v1(-1,0,0) --e0-- v0(0,0,0) --e1-- v2(1,0,0)
            //    DGraph3 stores GetEdgeV(e0)=(0,1) and GetEdgeV(e1)=(0,2), so BOTH boundary
            //    vertices start with start_vid == ev.b.
            //    Desired orientation is +X: v1 -> v0 -> v2:
            //      e0=(0,1) goes 0->1 (-X) => ShouldReverse = true
            //      e1=(0,2) goes 0->2 (+X) => ShouldReverse = false
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = g.AppendVertex(new Vector3d(-1, 0, 0));
                int v2 = g.AppendVertex(new Vector3d(1, 0, 0));
                int e0 = g.AppendEdge(v0, v1);
                int e1 = g.AppendEdge(v0, v2);

                Func<int, bool> orientPlusX = (eid) => {
                    Index2i ev = g.GetEdgeV(eid);
                    return g.GetVertex(ev.b).x < g.GetVertex(ev.a).x;
                };
                Assert.True(orientPlusX(e0));
                Assert.False(orientPlusX(e1));

                DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(g, true, orientPlusX);
                Assert.Single(curves.Paths);
                Assert.Single(curves.PathEdges);
                DCurve3 p = curves.Paths[0];
                List<int> pe = curves.PathEdges[0];
                if (p.Start.x > p.End.x || pe[0] != e0 || pe[1] != e1) {
                    failures.Add(
                        "BoundaryPath(+X): expected Start=(-1,0,0)->End=(1,0,0) edges [e0,e1], actual Start=" +
                        p.Start + "->End=" + p.End + " edges [" + pe[0] + "," + pe[1] + "]");
                }
            }

            // 2) End-to-end with MeshIsoCurves.ShouldReverseGraphEdge (documented specifically for
            //    DGraph3Util.ExtractCurves): 2-triangle square [0,2]x[0,2] sliced by x - 1 = 0.
            //    Triangle (0,2,3) is processed first so diagonal crossing (1,1,0) gets vid=0,
            //    top boundary crossing (1,2,0) gets vid=1, bottom boundary crossing (1,0,0) gets vid=2.
            {
                var mesh = new DMesh3();
                int m0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
                int m1 = mesh.AppendVertex(new Vector3d(2, 0, 0));
                int m2 = mesh.AppendVertex(new Vector3d(2, 2, 0));
                int m3 = mesh.AppendVertex(new Vector3d(0, 2, 0));
                mesh.AppendTriangle(m0, m2, m3);
                mesh.AppendTriangle(m0, m1, m2);

                var iso = new MeshIsoCurves(mesh, (v) => v.x - 1.0);
                iso.WantGraphEdgeInfo = true;
                iso.Compute();
                Assert.Equal(2, iso.Graph.EdgeCount);

                // Verify MeshIsoCurves oriented every graph edge consistently along +Y
                foreach (int eid in iso.Graph.EdgeIndices()) {
                    Index2i ord = iso.GraphEdges[eid].order;
                    Assert.True(iso.Graph.GetVertex(ord.b).y > iso.Graph.GetVertex(ord.a).y);
                }

                DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(iso.Graph, true, iso.ShouldReverseGraphEdge);
                Assert.Single(curves.Paths);
                DCurve3 p = curves.Paths[0];
                if (p.End.y <= p.Start.y) {
                    failures.Add(
                        "MeshIsoCurves(+Y): expected Start.y < End.y, actual Start=" + p.Start + " End=" + p.End);
                }
            }

            // 3) Junction-to-junction path where interior vertex v0=0 has smaller ID than both
            //    junctions J1=1 and J2=2. Desired orientation is +X: J1(-1,0,0) -> v0(0,0,0) -> J2(1,0,0).
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int j1 = g.AppendVertex(new Vector3d(-1, 0, 0));
                int j2 = g.AppendVertex(new Vector3d(1, 0, 0));
                int s1a = g.AppendVertex(new Vector3d(-2, 1, 0));
                int s1b = g.AppendVertex(new Vector3d(-2, -1, 0));
                int s2a = g.AppendVertex(new Vector3d(2, 1, 0));
                int s2b = g.AppendVertex(new Vector3d(2, -1, 0));
                int e0 = g.AppendEdge(v0, j1);
                int e1 = g.AppendEdge(v0, j2);
                g.AppendEdge(j1, s1a);
                g.AppendEdge(j1, s1b);
                g.AppendEdge(j2, s2a);
                g.AppendEdge(j2, s2b);

                Func<int, bool> orientPlusX = (eid) => {
                    Index2i ev = g.GetEdgeV(eid);
                    return g.GetVertex(ev.b).x < g.GetVertex(ev.a).x;
                };

                DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(g, true, orientPlusX);
                DCurve3 midPath = null;
                for (int i = 0; i < curves.PathEdges.Count; ++i) {
                    if (curves.PathEdges[i].Count == 2) {
                        midPath = curves.Paths[i];
                        break;
                    }
                }
                Assert.NotNull(midPath);
                if (midPath.Start.x > midPath.End.x) {
                    failures.Add(
                        "JunctionPath(+X): expected Start=(-1,0,0)->End=(1,0,0), actual Start=" +
                        midPath.Start + "->End=" + midPath.End);
                }
            }

            // 4) Junction loop (lasso) where junction vertex j=2 has larger ID than both loop
            //    neighbors v0=0 and v1=1. Desired orientation is CCW (+Z signed area): v0 -> v1 -> j -> v0.
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
                int j = g.AppendVertex(new Vector3d(0, 1, 0));
                int spur = g.AppendVertex(new Vector3d(0, 2, 0));
                int e01 = g.AppendEdge(v0, v1); // GetEdgeV=(0,1): CCW is 0->1 => false
                int e1j = g.AppendEdge(v1, j);  // GetEdgeV=(1,2): CCW is 1->2 => false
                int ej0 = g.AppendEdge(j, v0);  // GetEdgeV=(0,2): CCW is 2->0 => true
                g.AppendEdge(j, spur);

                Func<int, bool> orientCCW = (eid) => {
                    if (eid == ej0) return true;
                    return false;
                };
                Assert.False(orientCCW(e01));
                Assert.False(orientCCW(e1j));
                Assert.True(orientCCW(ej0));

                DGraph3Util.Curves curves = DGraph3Util.ExtractCurves(g, true, orientCCW);
                Assert.Single(curves.Loops);
                DCurve3 loop = curves.Loops[0];
                // Compute 2*signed area in XY plane (positive for CCW, negative for CW)
                double area2 = 0.0;
                for (int i = 0; i < loop.VertexCount; ++i) {
                    Vector3d a = loop[i];
                    Vector3d b = loop[(i + 1) % loop.VertexCount];
                    area2 += a.x * b.y - a.y * b.x;
                }
                if (area2 <= 0.0) {
                    failures.Add(
                        "JunctionLoop(CCW): expected positive signed area (+1), actual 2*area=" + area2);
                }
            }

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        [Fact]
        public void DisconnectJunction_PreservesEdgesToValenceOneNeighborsAndBetweenAdjacentJunctions()
        {
            var failures = new List<string>();

            // 1) Simple 3-edge Y-junction star: center v0 connected to 3 valence-1 endpoints.
            //    Doc: "foreach edge [vid,b] connected to junction vertex vid, remove, add new vertex c,
            //    and then add new edge [b,c]. Optionally move c a bit back along edge from vid."
            //    Expected: 3 disconnected edges [v1,c1], [v2,c2], [v3,c3] (EdgeCount == 3, VertexCount == 6).
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = g.AppendVertex(new Vector3d(0, 1, 0));
                int v3 = g.AppendVertex(new Vector3d(0, 0, 1));
                g.AppendEdge(v0, v1);
                g.AppendEdge(v0, v2);
                g.AppendEdge(v0, v3);

                DGraph3Util.DisconnectJunction(g, v0, 0.9);
                if (g.EdgeCount != 3 || g.VertexCount != 6) {
                    failures.Add(
                        "YStar: expected VertexCount=6, EdgeCount=3; actual VertexCount=" +
                        g.VertexCount + ", EdgeCount=" + g.EdgeCount);
                }
            }

            // 2) T-junction: two 2-edge branches (v4-v1-v0 and v5-v2-v0) plus one 1-edge leg (v0-v3).
            //    Expected: all 5 edges preserved (EdgeCount == 5), v3 still valid with 1 edge.
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = g.AppendVertex(new Vector3d(-1, 0, 0));
                int v2 = g.AppendVertex(new Vector3d(1, 0, 0));
                int v3 = g.AppendVertex(new Vector3d(0, 1, 0));
                int v4 = g.AppendVertex(new Vector3d(-2, 0, 0));
                int v5 = g.AppendVertex(new Vector3d(2, 0, 0));
                g.AppendEdge(v4, v1);
                g.AppendEdge(v1, v0);
                g.AppendEdge(v0, v2);
                g.AppendEdge(v2, v5);
                g.AppendEdge(v0, v3);

                DGraph3Util.DisconnectJunction(g, v0, 0.9);
                if (g.EdgeCount != 5 || !g.IsVertex(v3)) {
                    failures.Add(
                        "TJunction: expected EdgeCount=5 and IsVertex(v3)=true; actual EdgeCount=" +
                        g.EdgeCount + ", IsVertex(v3)=" + g.IsVertex(v3));
                }
            }

            // 3) Closed tetrahedron (all 4 vertices have valence 3; ZERO valence-1 vertices initially).
            //    Disconnecting every junction should turn the 6 edges into 6 separate disconnected segments
            //    (EdgeCount == 6, VertexCount == 12), not delete the entire graph.
            {
                var g = new DGraph3();
                int a = g.AppendVertex(new Vector3d(0, 0, 0));
                int b = g.AppendVertex(new Vector3d(1, 0, 0));
                int c = g.AppendVertex(new Vector3d(0, 1, 0));
                int d = g.AppendVertex(new Vector3d(0, 0, 1));
                g.AppendEdge(a, b);
                g.AppendEdge(a, c);
                g.AppendEdge(a, d);
                g.AppendEdge(b, c);
                g.AppendEdge(b, d);
                g.AppendEdge(c, d);

                int[] junctions = new int[] { a, b, c, d };
                for (int i = 0; i < junctions.Length; ++i)
                    DGraph3Util.DisconnectJunction(g, junctions[i], 0.9);

                if (g.EdgeCount != 6 || g.VertexCount != 12) {
                    failures.Add(
                        "Tetrahedron: expected VertexCount=12, EdgeCount=6; actual VertexCount=" +
                        g.VertexCount + ", EdgeCount=" + g.EdgeCount);
                }
            }

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }
    }
}
