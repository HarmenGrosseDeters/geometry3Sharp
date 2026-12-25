using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M2_09_OpenPathOrientation
    {
        // MeshIsoCurves.ShouldReverseGraphEdge, "mainly intended to be passed to DGraph3Util.ExtractCurves": true if the pair returned by
        // Graph.GetEdgeV(eid) should be reversed to follow the wanted direction. Here the wanted direction is that of growing x.
        static bool AgainstX(DGraph3 g, int eid)
        {
            Index2i ev = g.GetEdgeV(eid);
            return g.GetVertex(ev.a).x > g.GetVertex(ev.b).x;
        }

        [Fact]
        public void ExtractCurves_OpenPath_FollowsTheEdgeOrientation()
        {
            var g = new DGraph3();
            int mid = g.AppendVertex(new Vector3d(1, 0, 0));
            int left = g.AppendVertex(new Vector3d(0, 0, 0)), right = g.AppendVertex(new Vector3d(2, 0, 0));
            g.AppendEdge(left, mid); g.AppendEdge(mid, right);
            DCurve3 path = DGraph3Util.ExtractCurves(g, false, e => AgainstX(g, e)).Paths.Single();
            Assert.Equal(new[] { 0.0, 1.0, 2.0 }, path.Vertices.Select(v => v.x).ToArray());
        }

        // the same for paths between two junctions
        [Fact]
        public void ExtractCurves_PathBetweenJunctions_FollowsTheEdgeOrientation()
        {
            var g = new DGraph3();
            int m = g.AppendVertex(new Vector3d(1, 0, 0));
            int a = g.AppendVertex(new Vector3d(0, 0, 0)), b = g.AppendVertex(new Vector3d(2, 0, 0));
            g.AppendEdge(a, m); g.AppendEdge(m, b);
            for (int k = 0; k < 2; ++k) {
                int m2 = g.AppendVertex(new Vector3d(1, k + 1, 0));
                g.AppendEdge(a, m2); g.AppendEdge(m2, b);
            }
            var paths = DGraph3Util.ExtractCurves(g, false, e => AgainstX(g, e)).Paths;
            Assert.Equal(3, paths.Count);
            foreach (DCurve3 p in paths)
                Assert.Equal(new[] { 0.0, 1.0, 2.0 }, p.Vertices.Select(v => v.x).ToArray());
        }
    }
}
