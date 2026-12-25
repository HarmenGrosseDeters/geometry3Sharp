using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_10_IsoCurveOrientation
    {
        // MeshIsoCurves.ShouldReverseGraphEdge: "true if ... the vertex pair returned by Graph.GetEdgeV(graph_eid) should be reversed to be
        // consistent with mesh orientation. Mainly intended to be passed to DGraph3Util.ExtractCurves". On a flat, consistently oriented mesh
        // every level line then has the larger values on the same side, whatever the convention is. f = x^2 - 0.3 has the open
        // lines x = -c and x = +c, larger values outside, so they run in opposite y directions for any order of the triangles.
        [Fact]
        public void OpenLevelLines_HaveTheLargerValuesOnTheSameSide()
        {
            const int n = 7;
            var wrong = new List<int>();
            for (int seed = 0; seed < 10; ++seed) {
                var mesh = new DMesh3();
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        mesh.AppendVertex(new Vector3d(-1 + 2.0 * i / (n - 1), -1 + 2.0 * j / (n - 1), 0));
                var tris = new List<Index3i>();
                for (int j = 0; j + 1 < n; ++j)
                    for (int i = 0; i + 1 < n; ++i) {
                        int v = j * n + i;
                        tris.Add(new Index3i(v, v + 1, v + n + 1)); tris.Add(new Index3i(v, v + n + 1, v + n));
                    }
                var rnd = new Random(seed);
                foreach (Index3i t in tris.OrderBy(_ => rnd.Next()).ToArray())
                    mesh.AppendTriangle(t);
                var iso = new MeshIsoCurves(mesh, p => p.x * p.x - 0.3) { WantGraphEdgeInfo = true };
                iso.Compute();
                var paths = DGraph3Util.ExtractCurves(iso.Graph, false, iso.ShouldReverseGraphEdge).Paths;
                Assert.Equal(2, paths.Count);
                if (Math.Sign(paths[0].End.y - paths[0].Start.y) != -Math.Sign(paths[1].End.y - paths[1].Start.y))
                    wrong.Add(seed);
            }
            Assert.True(wrong.Count == 0, "both lines run the same way for triangle orders " + string.Join(", ", wrong));
        }
    }
}
