using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG3.OpenContract
{
    public class DGraph3UtilOpenContractTests
    {
        [Fact]
        public void ErodeOpenSpurs_ForkedSpurAndTree_LeavesNoOpenBoundarySpurs()
        {
            var failures = new List<string>();

            // 1) Closed triangle loop (v0-v1-v2-v0) with a Y-forked open spur (v0-v3, v3-v4, v3-v5).
            //    After eroding open spurs, only the closed triangle loop should remain (3 edges, 0 boundary vertices).
            {
                var g = new DGraph3();
                int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
                int v2 = g.AppendVertex(new Vector3d(0, 1, 0));
                int v3 = g.AppendVertex(new Vector3d(-1, 0, 0));
                int v4 = g.AppendVertex(new Vector3d(-2, 1, 0));
                int v5 = g.AppendVertex(new Vector3d(-2, -1, 0));
                g.AppendEdge(v0, v1);
                g.AppendEdge(v1, v2);
                g.AppendEdge(v2, v0);
                g.AppendEdge(v0, v3);
                g.AppendEdge(v3, v4);
                g.AppendEdge(v3, v5);

                DGraph3Util.ErodeOpenSpurs(g);

                int boundaryCount = 0;
                foreach (int vid in g.VertexIndices()) {
                    if (g.IsBoundaryVertex(vid))
                        boundaryCount++;
                }
                if (g.EdgeCount != 3 || boundaryCount != 0) {
                    failures.Add(
                        "LoopWithForkedSpur: expected EdgeCount=3, BoundaryCount=0; actual EdgeCount=" +
                        g.EdgeCount + ", BoundaryCount=" + boundaryCount);
                }
            }

            // 2) Acyclic H-tree (two degree-3 junctions joined by trunk j0-j1, each with two leaf edges).
            //    Contains no cycles; full open-spur erosion should leave 0 edges and 0 boundary vertices.
            {
                var g = new DGraph3();
                int j0 = g.AppendVertex(new Vector3d(0, 0, 0));
                int j1 = g.AppendVertex(new Vector3d(1, 0, 0));
                int l0 = g.AppendVertex(new Vector3d(-1, 1, 0));
                int l1 = g.AppendVertex(new Vector3d(-1, -1, 0));
                int r0 = g.AppendVertex(new Vector3d(2, 1, 0));
                int r1 = g.AppendVertex(new Vector3d(2, -1, 0));
                g.AppendEdge(j0, j1);
                g.AppendEdge(j0, l0);
                g.AppendEdge(j0, l1);
                g.AppendEdge(j1, r0);
                g.AppendEdge(j1, r1);

                DGraph3Util.ErodeOpenSpurs(g);

                int boundaryCount = 0;
                foreach (int vid in g.VertexIndices()) {
                    if (g.IsBoundaryVertex(vid))
                        boundaryCount++;
                }
                if (g.EdgeCount != 0 || boundaryCount != 0) {
                    failures.Add(
                        "HTree: expected EdgeCount=0, BoundaryCount=0; actual EdgeCount=" +
                        g.EdgeCount + ", BoundaryCount=" + boundaryCount);
                }
            }

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }

        [Fact]
        public void DisconnectJunction_PreservesEdgeGroupsAndVertexColors()
        {
            var g = new DGraph3();
            g.EnableVertexColors(new Vector3f(0.0f, 0.0f, 0.0f));
            var junctionColor = new Vector3f(0.2f, 0.4f, 0.8f);
            var branchColor = new Vector3f(0.5f, 0.5f, 0.5f);

            // Junction v0 with 3 branches of length 2 so every neighbor of v0 has valence 2 (survives RemoveEdge).
            int v0 = g.AppendVertex(new Vector3d(0, 0, 0), junctionColor);
            int v1 = g.AppendVertex(new Vector3d(1, 0, 0), branchColor);
            int v2 = g.AppendVertex(new Vector3d(0, 1, 0), branchColor);
            int v3 = g.AppendVertex(new Vector3d(0, 0, 1), branchColor);
            int v4 = g.AppendVertex(new Vector3d(2, 0, 0), branchColor);
            int v5 = g.AppendVertex(new Vector3d(0, 2, 0), branchColor);
            int v6 = g.AppendVertex(new Vector3d(0, 0, 2), branchColor);

            g.AppendEdge(v0, v1, 101);
            g.AppendEdge(v0, v2, 102);
            g.AppendEdge(v0, v3, 103);
            g.AppendEdge(v1, v4, 201);
            g.AppendEdge(v2, v5, 202);
            g.AppendEdge(v3, v6, 203);

            DGraph3Util.DisconnectJunction(g, v0, 0.9);
            Assert.Equal(6, g.EdgeCount);

            var failures = new List<string>();
            int[] nbrs = new int[] { v1, v2, v3 };
            int[] expectedGroups = new int[] { 101, 102, 103 };
            int[] outerVerts = new int[] { v4, v5, v6 };

            for (int i = 0; i < 3; ++i) {
                int newEdge = -1;
                int newVert = -1;
                foreach (int eid in g.VtxEdgesItr(nbrs[i])) {
                    Index2i ev = g.GetEdgeV(eid);
                    int other = (ev.a == nbrs[i]) ? ev.b : ev.a;
                    if (other != outerVerts[i]) {
                        newEdge = eid;
                        newVert = other;
                        break;
                    }
                }
                Assert.True(newEdge >= 0 && newVert >= 0);
                int actualGroup = g.GetEdgeGroup(newEdge);
                if (actualGroup != expectedGroups[i]) {
                    failures.Add("branch " + i + " group=" + actualGroup + " (expected " + expectedGroups[i] + ")");
                }
                Vector3f actualColor = g.GetVertexColor(newVert);
                if (actualColor != junctionColor) {
                    failures.Add("branch " + i + " color=" + actualColor + " (expected " + junctionColor + ")");
                }
            }

            Assert.True(failures.Count == 0, string.Join("; ", failures));
        }
    }
}
