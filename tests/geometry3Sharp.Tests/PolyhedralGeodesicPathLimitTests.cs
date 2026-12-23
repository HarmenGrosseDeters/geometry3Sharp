using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> What paths and edges prove about the error of a finished run's distances (GEODESICS.md A.15, #3492): the bounds get smaller and still hold </summary>
    public class PolyhedralGeodesicPathLimitTests
    {
        static DMesh3 Grid(int n, Random r)
        {
            var m = new DMesh3(); double[] x = new double[n], y = new double[n]; for (int i = 1; i < n; ++i) { x[i] = x[i - 1] + 0.2 + r.NextDouble(); y[i] = y[i - 1] + 0.2 + r.NextDouble(); }
            for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(x[i], y[j], 0));
            for (int j = 0; j + 1 < n; ++j) for (int i = 0; i + 1 < n; ++i) { int a = j * n + i; m.AppendTriangle(a, a + 1, a + n + 1); m.AppendTriangle(a, a + n + 1, a + n); }
            return m;
        }

        // Errors of known size are put into right distances, with bounds that hold: just so at some vertices, 10 to 1000 times too large at others. Afterwards every bound still holds, and many
        // of the large ones have become small. A limit that forgets the bound of the vertex the path comes from claims too little here
        [Fact]
        public void PlantedErrors_StayWithinTheirBounds_AndLargeBoundsShrink()
        {
            int shorter = 0, longer = 0, large = 0;
            for (int seed = 0; seed < 300; ++seed) {
                var r = new Random(seed); DMesh3 m = Grid(6, r); int source = r.Next(m.VertexCount); double scale = 0; double[] right = null, xi0 = null, cov0 = null;
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                g.AroundLimit = (after, dist, xi, cov) => {
                    if (!after) {
                        right = (double[])dist.Clone(); scale = dist[source == 0 ? 1 : 0] / m.GetVertex(source).Distance(m.GetVertex(source == 0 ? 1 : 0));
                        for (int v = 0; v < dist.Length; ++v) {
                            Assert.InRange(m.GetVertex(v).Distance(m.GetVertex(source)) * scale - dist[v], -1e-13, 1e-13);
                            if (v == source) continue;
                            double e = 1e-3 * (r.NextDouble() - 0.5), loose = r.Next(3) == 0 ? g3.CoreMathPort.CoreMath.Exp(2.3 + 4.6 * r.NextDouble()) : 1; dist[v] += e;
                            xi[v] += Math.Max(0, -e) + (loose > 1 ? loose * 1e-3 : 0); cov[v] += Math.Max(0, e) + (loose > 1 ? loose * 1e-3 : 0);
                            if (loose > 1) ++large;
                        }
                        xi0 = (double[])xi.Clone(); cov0 = (double[])cov.Clone(); return;
                    }
                    for (int v = 0; v < dist.Length; ++v) {
                        Assert.True(right[v] - dist[v] <= xi[v] + 1e-13, $"seed {seed} vertex {v}: too short by {right[v] - dist[v]}, stated {xi[v]}"); Assert.True(dist[v] - right[v] <= cov[v] + 1e-13, $"seed {seed} vertex {v}: too long by {dist[v] - right[v]}, stated {cov[v]}");
                        Assert.True(xi[v] <= xi0[v] && cov[v] <= cov0[v]);
                        if (xi0[v] >= 1e-2 && xi[v] < 0.2 * xi0[v]) ++shorter; if (cov0[v] >= 1e-2 && cov[v] < 0.5 * cov0[v]) ++longer;
                    }
                };
                g.Compute(new[] { source }); Assert.NotNull(xi0);
            }
            Assert.True(shorter > 0.8 * large && longer > 0.02 * large, $"of {large} large bounds {shorter} and {longer} shrank");
        }

        [Fact]
        public void PointOfAPath_LiesOnTheFace_OrTheTraceProvesNothing()
        {
            DMesh3 m = Grid(3, new Random(1)); var g = new PolyhedralGeodesicDistance(m); int e = m.FindEdge(0, 1), t = m.GetEdgeT(e).a, other = m.TriangleCount - 1;
            SurfacePathPoint At(int edge, double s) => new SurfacePathPoint { Vertex = -1, Edge = edge, T = s };
            Assert.True(g.OnFace(At(e, 0), t)); Assert.True(g.OnFace(At(e, 1), t)); Assert.False(g.OnFace(At(e, 1 + 1e-15), t)); Assert.False(g.OnFace(At(e, -1e-300), t)); Assert.False(g.OnFace(At(e, double.NaN), t));
            Assert.False(g.OnFace(At(e, 0.5), other)); Assert.False(g.OnFace(At(e, 0.5), -1)); Assert.False(g.OnFace(At(-1, 0.5), t));
            var v = new SurfacePathPoint { Vertex = 1, Edge = -1 }; Assert.True(g.OnFace(v, t)); Assert.False(g.OnFace(v, other));
        }
    }
}
