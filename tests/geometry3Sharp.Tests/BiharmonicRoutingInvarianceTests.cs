using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The route of BiharmonicMeshDeformer.Compute (fast Cholesky, refined, Schur, SparseQR) and its status must not
    /// depend on vertex or triangle numbering (K2, #2829, #2841): the gates read rounded sums, so the sums must be
    /// formed in an order that the numbering does not change.
    /// </summary>
    public class BiharmonicRoutingInvarianceTests
    {
        // Torus nu x nv, all vertices of degree 6, with a 2 x 2 pinched patch (i in {4,5}, j in {0,1}) and handles on rings i = 0 and i = 8.
        static DMesh3 BuildSliverTorus(int nu, int nv, double eps, out Dictionary<int, Vector3d> handles)
        {
            const double R = 200, r = 80;
            var m = new DMesh3();
            int Vid(int i, int j) => (i % nu) * nv + (j % nv);
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                    if (j <= 1 && (i == 4 || i == 5)) u = 2 * Math.PI * 3 / nu + (i - 3) * eps;
                    m.AppendVertex(new Vector3d((R + r * Math.Cos(u)) * Math.Cos(v), (R + r * Math.Cos(u)) * Math.Sin(v), r * Math.Sin(u)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    m.AppendTriangle(Vid(i, j), Vid(i + 1, j), Vid(i + 1, j + 1));
                    m.AppendTriangle(Vid(i, j), Vid(i + 1, j + 1), Vid(i, j + 1));
                }
            handles = new Dictionary<int, Vector3d>();
            for (int j = 0; j < nv; ++j) {
                handles[Vid(0, j)] = m.GetVertex(Vid(0, j));
                handles[Vid(8, j)] = m.GetVertex(Vid(8, j)) + new Vector3d(0, 0, 10);
            }
            return m;
        }

        static string Route(DMesh3 mesh, Dictionary<int, Vector3d> handles, long maxContributions, out DMesh3 result)
        {
            var d = new BiharmonicMeshDeformer(mesh);
            d.Options.MaxMatrixContributions = maxContributions;
            var r = d.Compute(handles);
            result = r.Mesh;
            return d.LastSolvePath + "/" + d.LastQrWork + "/" + r.Status;
        }

        [Fact]
        public void SliverTorus_RouteAndStatusAreIdenticalUnderNumberingAndFrames()
        {
            DMesh3 mesh = BuildSliverTorus(16, 36, 2e-7, out var handles);
            foreach (long cap in new[] { 10_000_000L, 40_670L, 40_671L }) {
                DMesh3 baseResult;
                string baseline = Route(mesh, handles, cap, out baseResult);
                var seen = new List<string>();
                var perms = new List<(DMesh3 res, int[] map)>();
                for (int p = 0; p < 6; ++p) {
                    DMesh3 mP = BiharmonicSolvePathTests.PermuteMesh(mesh, handles, new Random(100 * p + 1), p == 0, out var h2, out int[] oldToNew);
                    string route = Route(mP, h2, cap, out DMesh3 res);
                    seen.Add("perm" + p + ":" + route);
                    perms.Add((res, oldToNew));
                }
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 mT = Invariance.Transformed(mesh, s);
                    var hT = new Dictionary<int, Vector3d>();
                    foreach (var kv in handles) hT[kv.Key] = s.Apply(kv.Value);
                    seen.Add(s.Name + ":" + Route(mT, hT, cap, out DMesh3 _));
                }
                foreach (string r in seen)
                    Assert.True(r.Substring(r.IndexOf(':') + 1) == baseline,
                        $"cap {cap}: baseline {baseline}, got {r}\nall: {string.Join("; ", seen)}");
                foreach (var (res, map) in perms) {
                    Assert.Equal(baseResult == null, res == null);
                    if (res == null) continue;
                    foreach (int v in mesh.VertexIndices()) {
                        Vector3d a = baseResult.GetVertex(v), b = res.GetVertex(map[v]);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
                    }
                }
            }
        }

        // A jittered grid (no symmetry, all-distinct coordinates) with a clean fast-path solve: the numbering must not change a bit of the
        // result. Guards the vertex relabel and the triangle order, which the sliver torus above does not (its origin choice alone fixes the route).
        [Fact]
        public void JitteredGrid_FastPathBitsAreIdenticalUnderNumbering()
        {
            const int nx = 24, ny = 18;
            var rng = new Random(5);
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d(i + 0.3 * rng.NextDouble(), 1.7 * j + 0.3 * rng.NextDouble(), 0.2 * rng.NextDouble()));
            int V(int i, int j) => i * (ny + 1) + j;
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    mesh.AppendTriangle(V(i, j), V(i + 1, j), V(i + 1, j + 1));
                    mesh.AppendTriangle(V(i, j), V(i + 1, j + 1), V(i, j + 1));
                }
            var handles = new Dictionary<int, Vector3d>();
            for (int j = 0; j <= ny; ++j) {
                handles[V(0, j)] = mesh.GetVertex(V(0, j));
                handles[V(nx, j)] = mesh.GetVertex(V(nx, j)) + new Vector3d(0.5, -0.25, 3.0);
            }
            var d0 = new BiharmonicMeshDeformer(mesh);
            var r0 = d0.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, r0.Status);
            for (int p = 0; p < 6; ++p) {
                DMesh3 mP = BiharmonicSolvePathTests.PermuteMesh(mesh, handles, new Random(40 + p), p == 0, out var hP, out int[] map);
                var dP = new BiharmonicMeshDeformer(mP);
                var rP = dP.Compute(hP);
                Assert.Equal(d0.LastSolvePath, dP.LastSolvePath);
                Assert.Equal(r0.Status, rP.Status);
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0.Residual), BitConverter.DoubleToInt64Bits(rP.Residual));
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d a = r0.Mesh.GetVertex(v), b = rP.Mesh.GetVertex(map[v]);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
                }
            }
        }
    }
}
