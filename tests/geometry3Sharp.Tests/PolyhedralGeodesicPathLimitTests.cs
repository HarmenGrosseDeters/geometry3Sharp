using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> What paths and edges prove about the error of a finished run's distances (GEODESICS_PROOFS.md A.15, #3492): the bounds get smaller and still hold </summary>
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

        // next to needles the trace of a path left out a crossing and so stepped off its face; its length then proved nothing, and the first mesh stated 1e-6. Since the crossing is kept (#3930)
        // the path lies on the surface and bounds the error; the distance is right to 4e-16 there (measured in 113 bits). The second mesh was refused for the same reason (without the joined copies of #3346)
        [Fact]
        public void TraceAcrossANeedle_StaysOnItsFaces_AndBoundsTheError()
        {
            DMesh3 m = PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0, 0, 1.2499803314218205), (0.6234898018587336, 0.7818314824680298, 0.6515657005606059), (-0.22252093395631434, 0.9749279121818236, 0), (-0.900968867902419, 0.43388373911755823, 0.18313542910997543), (0.6234897942469712, 0.7818314342766883, 0.6515656989224775), (0.6234895159596207, 0.7818311239618816, 0.6515659749615851) },
                new[] { (0, 1, 2), (0, 2, 3), (1, 0, 5), (0, 4, 5), (4, 1, 5) });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 4 })); Assert.InRange(g.MaxErrorBound, 4e-16, 1e-11);
            m = NeedleFan();
            g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, AbsorbCopies = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { 13 }));
            var second = new PolyhedralGeodesicDistance(m) { MaxWindows = 1, WorkFollowsMaxWindows = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, second.Compute(new[] { 13 })); Assert.True(second.Proven);
            foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(g.Distance[v] - second.Distance[v]) <= g.MaxErrorBound + second.MaxErrorBound, $"vertex {v}");
        }

        internal static DMesh3 NeedleFan() => PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (1, 0, 0.35), (0.65, 0, 4.286263797015736E-17), (0.5, 0.8660254037844385, -0.35), (-0.6750000000000006, -1.1691342951089918, 0), (-0.5000000000000003, -0.8660254037844383, -0.35), (0.6750000000000002, -1.1691342951089922, 0), (0.5000000000000001, -0.8660254037844386, 0.35), (0.32500000000000007, -0.562916512459885, 4.286263797015736E-17), (0.6500000000000116, 0, 1.1583630978948657E-14), (0.6500000000000116, 0, 1.1583630899596626E-14), (0.6089714727155763, 0.23687831271299878, -0.09573323032559378), (0.499999999964439, 0.8660254032823534, -0.34999999967455997), (0.500000000000177, 0.8660254037837388, -0.349999999999773), (0.6089714727140615, 0.23687831271474374, -0.09573323032508649) },
            new[] { (9, 2, 1), (2, 9, 10), (1, 2, 12), (3, 5, 6), (4, 5, 3), (5, 0, 6), (6, 9, 1), (6, 1, 7), (8, 6, 0), (9, 6, 8), (2, 10, 11), (12, 7, 1), (11, 10, 13) });

        // Ok means a stated error of at most 1e-4 of the extent: a bound planted just below and just above it, for either error
        [Theory]
        [InlineData(0.99e-4, true)]
        [InlineData(1.01e-4, false)]
        public void LimitOfTheStatedError_IsOneTenThousandthOfTheExtent(double bound, bool answered)
        {
            DMesh3 m = Grid(4, new Random(3)); double extent = m.CachedBounds.MaxDim;
            foreach (bool tooShort in new[] { true, false }) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, CountLost = false };
                g.AroundLimit = (after, dist, xi, cov) => { if (after) (tooShort ? xi : cov)[5] = bound * extent * dist[1] / m.GetVertex(0).Distance(m.GetVertex(1)); };      // (in the units of the run)
                Assert.Equal(answered ? PolyhedralGeodesicStatus.Ok : PolyhedralGeodesicStatus.DegenerateTriangles, g.Compute(new[] { 0 }));
                if (answered) Assert.InRange(g.MaxErrorBound / extent, bound * (1 - 1e-9), bound * (1 + 1e-9));
            }
        }
    }
}
