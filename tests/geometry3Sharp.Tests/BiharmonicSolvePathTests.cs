using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    public class BiharmonicSolvePathTests
    {
        static int Vid(int ny, int i, int j) => i * (ny + 1) + j;

        static double[] UniformAxis(int n, double step = 1.0)
        {
            var a = new double[n + 1];
            for (int i = 0; i <= n; ++i) a[i] = i * step;
            return a;
        }

        static DMesh3 BuildGrid(double[] xs, double[] ys)
        {
            int nx = xs.Length - 1, ny = ys.Length - 1;
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d(xs[i], ys[j], 0.0));
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int v00 = Vid(ny, i, j);
                    int v10 = Vid(ny, i + 1, j);
                    int v01 = Vid(ny, i, j + 1);
                    int v11 = Vid(ny, i + 1, j + 1);
                    mesh.AppendTriangle(v00, v10, v01);
                    mesh.AppendTriangle(v10, v11, v01);
                }
            }
            return mesh;
        }

        static DMesh3 BuildSymmetricGrid(double[] xs, double[] ys)
        {
            int nx = xs.Length - 1, ny = ys.Length - 1;
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d(xs[i], ys[j], 0.0));
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int v00 = Vid(ny, i, j);
                    int v10 = Vid(ny, i + 1, j);
                    int v01 = Vid(ny, i, j + 1);
                    int v11 = Vid(ny, i + 1, j + 1);
                    if (i < nx / 2) {
                        mesh.AppendTriangle(v00, v10, v01);
                        mesh.AppendTriangle(v10, v11, v01);
                    } else {
                        mesh.AppendTriangle(v00, v10, v11);
                        mesh.AppendTriangle(v00, v11, v01);
                    }
                }
            }
            return mesh;
        }

        static DMesh3 BuildSliverStripGrid(int nx, double dx, double eps, double outerY = 2.0)
        {
            double[] xs = UniformAxis(nx, dx);
            double[] ys = { 0.0, eps, 2.0 * eps, outerY, 2.0 * outerY };
            return nx % 2 == 0 ? BuildSymmetricGrid(xs, ys) : BuildGrid(xs, ys);
        }

        static DMesh3 BuildInteriorSliverGrid(int nx, double dx, double eps, double outerY = 2.0)
        {
            double[] xs = UniformAxis(nx, dx);
            double[] ys = { 0.0, outerY, outerY + eps, outerY + 2.0 * eps, 2.0 * outerY };
            return nx % 2 == 0 ? BuildSymmetricGrid(xs, ys) : BuildGrid(xs, ys);
        }

        static DMesh3 BuildCenteredInteriorSliverGrid(int nx, double dx, double eps, double outerY = 2.0)
        {
            double[] xs = UniformAxis(nx, dx);
            double[] ys = { -outerY, 0.0, eps, 2.0 * eps, outerY };
            return nx % 2 == 0 ? BuildSymmetricGrid(xs, ys) : BuildGrid(xs, ys);
        }

        static DMesh3 BuildInteriorSliverMesh(int nx, int ny, double eps)
        {
            var mesh = new DMesh3();
            int mid = ny / 2;
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) {
                    double y = j <= mid ? (double)j : (j == mid + 1 ? mid + eps : (double)(j - 1));
                    mesh.AppendVertex(new Vector3d((double)i, y, 0.0));
                }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int v00 = Vid(ny, i, j);
                    int v10 = Vid(ny, i + 1, j);
                    mesh.AppendTriangle(v00, v10, v00 + 1);
                    mesh.AppendTriangle(v10, v10 + 1, v00 + 1);
                }
            }
            return mesh;
        }

        static void AssertValidDeformedOutput(
            DMesh3 source,
            BiharmonicMeshDeformer.ResultInfo res,
            IReadOnlyDictionary<int, Vector3d> handles,
            double maxResidual = 1e-8,
            bool allowNonManifoldVertices = false)
        {
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, res.Status);
            Assert.NotNull(res.Mesh);
            Assert.Equal(source.VertexCount, res.Mesh.VertexCount);
            Assert.Equal(source.TriangleCount, res.Mesh.TriangleCount);
            Assert.True(res.Mesh.CheckValidity(allowNonManifoldVertices, FailMode.ReturnOnly),
                "Deformed mesh failed CheckValidity");
            Assert.True(Invariance.AllFinite(res.Mesh), "Deformed mesh contains non-finite vertices");
            Assert.True(MathUtil.IsFinite(res.Residual) && res.Residual <= maxResidual,
                $"Unexpected Residual {res.Residual:E3} > {maxResidual:E3}");
            foreach (var h in handles) {
                Vector3d p = res.Mesh.GetVertex(h.Key);
                Assert.Equal(BitConverter.DoubleToInt64Bits(h.Value.x), BitConverter.DoubleToInt64Bits(p.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(h.Value.y), BitConverter.DoubleToInt64Bits(p.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(h.Value.z), BitConverter.DoubleToInt64Bits(p.z));
            }
        }

        static void AssertTranslationAccuracy(DMesh3 source, DMesh3 deformed, Vector3d shift, double maxErr)
        {
            double worst = 0.0;
            foreach (int v in source.VertexIndices())
                worst = Math.Max(worst, (deformed.GetVertex(v) - (source.GetVertex(v) + shift)).Length);
            Assert.True(worst <= maxErr, $"Translation error {worst:E3} > {maxErr:E3}");
        }

        [Fact]
        public void FastCholeskyPath_IsUsedForWellConditionedGrid()
        {
            const int N = 8;
            DMesh3 mesh = BuildGrid(UniformAxis(N), UniformAxis(N));
            var handles = new Dictionary<int, Vector3d>();
            Func<double, double, double> zExact = (x, y) => 0.05 * ((x - 4.0) * (x - 4.0) + (y - 4.0) * (y - 4.0));
            for (int i = 0; i <= N; ++i) {
                for (int j = 0; j <= N; ++j) {
                    if (i <= 1 || i >= N - 1 || j <= 1 || j >= N - 1) {
                        int v = Vid(N, i, j);
                        Vector3d p = mesh.GetVertex(v);
                        handles[v] = new Vector3d(p.x, p.y, zExact(p.x, p.y));
                    }
                }
            }

            var deformer = new BiharmonicMeshDeformer(mesh);
            var res = deformer.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholesky, deformer.LastSolvePath);
            Assert.Equal(0L, deformer.LastQrWork);
        }

        [Fact]
        public void StationaryEscalatedComponent_LeavesLastSolvePathNone()
        {
            // qOverflow triggers escalation while motionScale == 0 skips component solvers,
            // so LastSolvePath must stay None rather than misreporting FastCholesky (#3).
            const int nx = 4, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, 1e-103);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                handles[v0] = mesh.GetVertex(v0);
                handles[vN] = mesh.GetVertex(vN);
            }

            var deformer = new BiharmonicMeshDeformer(mesh);
            var res = deformer.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles);
            AssertTranslationAccuracy(mesh, res.Mesh, Vector3d.Zero, 0.0);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.None, deformer.LastSolvePath);
        }

        [Theory]
        [InlineData(1e-8)]
        [InlineData(1e-14)]
        public void ExtremeSliverAndSubEpsilonTolerance_RouteThroughEscalatedSchur(double eps)
        {
            const int nx = 4, ny = 4;
            DMesh3 mesh = BuildCenteredInteriorSliverGrid(nx, 1.0, eps);
            double diag = mesh.GetBounds().Diagonal.Length;
            Vector3d shift = new Vector3d(-0.1 * diag, 0.25 * diag, 0.18 * diag);
            var transHandles = new Dictionary<int, Vector3d>();
            var bendHandles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                transHandles[v0] = mesh.GetVertex(v0) + shift;
                transHandles[vN] = mesh.GetVertex(vN) + shift;
                bendHandles[v0] = mesh.GetVertex(v0);
                bendHandles[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * diag);
            }

            var dTrans = new BiharmonicMeshDeformer(mesh);
            var rTrans = dTrans.Compute(transHandles);
            AssertValidDeformedOutput(mesh, rTrans, transHandles);
            AssertTranslationAccuracy(mesh, rTrans.Mesh, shift, Math.Max(1.0, diag) * 1e-10);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, dTrans.LastSolvePath);

            var dBend = new BiharmonicMeshDeformer(mesh);
            var rBend = dBend.Compute(bendHandles);
            AssertValidDeformedOutput(mesh, rBend, bendHandles);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, dBend.LastSolvePath);

            DMesh3 tightMesh = BuildCenteredInteriorSliverGrid(4, 1.0, 1e-4);
            double tightDiag = tightMesh.GetBounds().Diagonal.Length;
            var tightHandles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 4; ++i) {
                int v0 = Vid(4, i, 0);
                int vN = Vid(4, i, 4);
                tightHandles[v0] = tightMesh.GetVertex(v0);
                tightHandles[vN] = tightMesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * tightDiag);
            }
            var tightDeformer = new BiharmonicMeshDeformer(tightMesh);
            tightDeformer.Options.RelativeTolerance = 1e-15;
            var rTight = tightDeformer.Compute(tightHandles);
            AssertValidDeformedOutput(tightMesh, rTight, tightHandles, maxResidual: 1e-15);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, tightDeformer.LastSolvePath);
        }

        [Fact]
        public void LargeHandleAndExtremeSliver_RouteThroughEscalatedSparseQR()
        {
            const int nx = 36, ny = 4;
            DMesh3 mesh = BuildCenteredInteriorSliverGrid(nx, 1.0, 1e-6);
            double diag = mesh.GetBounds().Diagonal.Length;
            Vector3d shift = new Vector3d(0.15 * diag, -0.05 * diag, 0.2 * diag);
            var h = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                h[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                h[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
            }
            var d = new BiharmonicMeshDeformer(mesh);
            var r = d.Compute(h);
            AssertValidDeformedOutput(mesh, r, h);
            AssertTranslationAccuracy(mesh, r.Mesh, shift, Math.Max(1.0, diag) * 1e-10);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, d.LastSolvePath);
            Assert.True(d.LastQrWork > 0);

            // Interior sliver escalation across Similarity.All() for both Schur and SparseQR
            foreach (var spec in new[] {
                (nx: 4, expected: BiharmonicMeshDeformer.SolvePath.EscalatedSchur),
                (nx: 35, expected: BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR)
            }) {
                DMesh3 g = BuildInteriorSliverGrid(spec.nx, 25.0, 5e-4, 100.0);
                foreach (Similarity s in Similarity.All()) {
                    DMesh3 mT = Invariance.Transformed(g, s);
                    Vector3d sh = s.Scale * s.ApplyDirection(new Vector3d(15.0, -8.0, 20.0));
                    var hs = new Dictionary<int, Vector3d>();
                    for (int i = 0; i <= spec.nx; ++i) {
                        hs[Vid(ny, i, 0)] = mT.GetVertex(Vid(ny, i, 0)) + sh;
                        hs[Vid(ny, i, ny)] = mT.GetVertex(Vid(ny, i, ny)) + sh;
                    }
                    var defT = new BiharmonicMeshDeformer(mT);
                    var rT = defT.Compute(hs);
                    AssertValidDeformedOutput(mT, rT, hs);
                    AssertTranslationAccuracy(mT, rT.Mesh, sh, sh.Length * 1e-8);
                    Assert.Equal(spec.expected, defT.LastSolvePath);
                }
            }
        }

        [Fact]
        public void TinySubregion_RoutesThroughExpectedEscalatedPaths()
        {
            foreach (int nx in new[] { 4, 36 }) {
                const int ny = 4;
                double totalW = 1e-144, dySliver = 1e-152, totalH = 1e-144;
                DMesh3 mesh = BuildSymmetricGrid(UniformAxis(nx, totalW / nx),
                    new[] { 0.0, dySliver, 2.0 * dySliver, 0.5 * totalH, totalH });
                int anchor0 = mesh.AppendVertex(new Vector3d(0.0, -1.0, 0.0));
                int anchor1 = mesh.AppendVertex(new Vector3d(1.0, -1.0, 0.0));
                mesh.AppendTriangle(anchor0, anchor1, Vid(ny, 0, 0));

                Vector3d shift = new Vector3d(0.0, 0.0, 0.25);
                var h = new Dictionary<int, Vector3d> {
                    [anchor0] = mesh.GetVertex(anchor0) + shift,
                    [anchor1] = mesh.GetVertex(anchor1) + shift
                };
                for (int i = 0; i <= nx; ++i) {
                    h[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                    h[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
                }
                var d = new BiharmonicMeshDeformer(mesh);
                var r = d.Compute(h);
                AssertValidDeformedOutput(mesh, r, h, allowNonManifoldVertices: true);
                AssertTranslationAccuracy(mesh, r.Mesh, shift, 1e-10);
                Assert.Equal(
                    nx == 4 ? BiharmonicMeshDeformer.SolvePath.EscalatedSchur : BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR,
                    d.LastSolvePath);
            }
        }

        [Fact]
        public void SchurAbsScaledInverse_PreventsMixedSignCancellationUnderestimate()
        {
            // 2-free / 2-handle SPD graph Laplacian with W = -L_ff^-1 L_fc >= 0 so S has strictly positive
            // off-diagonal S[0,1] and S^-1 has mixed signs: solving S * dys = +ec cancels 7 orders of magnitude.
            double[,] W = {
                { 1.0, 0.0 },
                { 258.9 / 1.094e6, 1.0 }
            };
            double[] mf = { 2e-4, 0.401 };
            double[] mc = { 2.25e-6, 5.82e-8 };
            var S = new double[2, 2];
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2; ++b)
                    S[a, b] = (a == b ? mc[a] : 0.0) + mf[0] * W[0, a] * W[0, b] + mf[1] * W[1, a] * W[1, b];

            var ds = new double[2];
            for (int i = 0; i < 2; ++i) {
                int exp = MathUtil.FloorLog2(S[i, i]);
                ds[i] = ExactPoint3.ScaleB(1.0, -(exp >> 1));
            }
            var LS = new double[2, 2];
            LS[0, 0] = Math.Sqrt(ds[0] * S[0, 0] * ds[0]);
            LS[1, 0] = (ds[1] * S[1, 0] * ds[0]) / LS[0, 0];
            LS[1, 1] = Math.Sqrt(ds[1] * S[1, 1] * ds[1] - LS[1, 0] * LS[1, 0]);

            Assert.True(BiharmonicMeshDeformer.ComputeAbsScaledInverse(LS, 2, out double[,] absInv));

            // Row 0 of S^-1 and row 1 of S^-1 must produce positive upper bounds (no sign cancellation).
            double detS = S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0];
            double[] invRow0 = { S[1, 1] / detS, -S[0, 1] / detS };
            double[] invRow1 = { -S[1, 0] / detS, S[0, 0] / detS };

            double[] ec = { 1.714e-6 + 258.9, 1.094e6 }; // exact |L_fc|_row column sums
            double[] absBound = new double[2];
            double[] signedSolve = new double[2];
            for (int i = 0; i < 2; ++i) {
                double s = 0;
                for (int k = 0; k < 2; ++k) s += absInv[i, k] * (ds[k] * ec[k]);
                absBound[i] = s * ds[i];
            }
            signedSolve[0] = invRow0[0] * ec[0] + invRow0[1] * ec[1];
            signedSolve[1] = invRow1[0] * ec[0] + invRow1[1] * ec[1];
            double exactWorst0 = Math.Abs(invRow0[0]) * ec[0] + Math.Abs(invRow0[1]) * ec[1];
            double exactWorst1 = Math.Abs(invRow1[0]) * ec[0] + Math.Abs(invRow1[1]) * ec[1];

            Assert.True(Math.Abs(absBound[0] - exactWorst0) <= 1e-10 * exactWorst0,
                $"absBound[0]={absBound[0]:E6} vs exact={exactWorst0:E6}");
            Assert.True(Math.Abs(absBound[1] - exactWorst1) <= 1e-10 * exactWorst1,
                $"absBound[1]={absBound[1]:E6} vs exact={exactWorst1:E6}");
            Assert.True(absBound[0] > 1e7 * Math.Abs(signedSolve[0]),
                $"Expected >1e7x mixed-sign cancellation on row 0; abs={absBound[0]:E3}, signed={signedSolve[0]:E3}");

            // Same mixed-sign 2-free / 2-handle SPD graph Laplacian evaluated end-to-end through TrySolveComponentSchur:
            // at tight relTol between signed S^-1(+ec) error (~1e-26) and |S^-1| ec (~1e-20), TrySolveComponentSchur
            // must reject rather than silently masking sensitivity via S^-1 off-diagonal cancellation.
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[4];
            var rowsExact = new Dictionary<int, double>[4];
            for (int i = 0; i < 4; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            void SetSym(int a, int b, double v)
            {
                rowsDD[a][b] = new BiharmonicMeshDeformer.DD(v);
                rowsDD[b][a] = new BiharmonicMeshDeformer.DD(v);
                rowsExact[a][b] = v;
                rowsExact[b][a] = v;
            }
            SetSym(0, 2, -1.714e-6);
            SetSym(1, 2, -258.9);
            SetSym(1, 3, -1.094e6);
            for (int i = 0; i < 4; ++i) {
                var s = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in rowsDD[i]) s = s + kv.Value;
                var d = new BiharmonicMeshDeformer.DD(-s.Hi, -s.Lo);
                rowsDD[i][i] = d;
                rowsExact[i][i] = d.Hi;
            }
            var compVerts = new List<int> { 0, 1, 2, 3 };
            var fixedV = new[] { false, false, true, true };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0) };
            Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mf_mc(mf, mc), disp, 1e-26));
        }

        static double[] mf_mc(double[] mf, double[] mc) => new[] { mf[0], mf[1], mc[0], mc[1] };

        [Fact]
        public void SchurSensitivity_ObtuseLff_PreventsInverseSignCancellationUnderestimate()
        {
            // Two obtuse triangles sharing free edge (0,1): L_ff is SPD but non-M-matrix (positive off-diagonal),
            // so L_ff^-1 has mixed signs and applying L_ff^-1 to non-negative bd cancels ~5e6x-1e11x vs Z[c].
            foreach (var cfg in new[] {
                (eps: 1e-7, shift: 1e-10, relTol: 1e-15),
                (eps: 3e-8, shift: 1e-11, relTol: 1e-14)
            }) {
                var mesh = new DMesh3(MeshComponents.None);
                mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
                mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
                mesh.AppendVertex(new Vector3d(0.5 + cfg.shift, cfg.eps, 0.0));
                mesh.AppendVertex(new Vector3d(0.5, -cfg.eps, 0.0));
                mesh.AppendTriangle(0, 1, 2);
                mesh.AppendTriangle(0, 3, 1);

                var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[4];
                var rowsExact = new Dictionary<int, double>[4];
                var mass = new double[4];
                for (int i = 0; i < 4; ++i) {
                    rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                    rowsExact[i] = new Dictionary<int, double>();
                }
                foreach (int tid in mesh.TriangleIndices()) {
                    Index3i tri = mesh.GetTriangle(tid);
                    Vector3d pa = mesh.GetVertex(tri.a), pb = mesh.GetVertex(tri.b), pc = mesh.GetVertex(tri.c);
                    Vector3d ab = pb - pa, ac = pc - pa;
                    double twiceArea = ab.Cross(ac).Length;
                    double area = 0.5 * twiceArea;
                    mass[tri.a] += area / 3.0; mass[tri.b] += area / 3.0; mass[tri.c] += area / 3.0;
                    double wa = 0.5 * ab.Dot(ac) / twiceArea;
                    double wb = 0.5 * (-ab).Dot(ac - ab) / twiceArea;
                    double wc = 0.5 * (-ac).Dot(ab - ac) / twiceArea;
                    void AddEdge(int u, int v, double w)
                    {
                        BiharmonicMeshDeformer.DD curU, curV;
                        rowsDD[u].TryGetValue(v, out curU); rowsDD[u][v] = curU + new BiharmonicMeshDeformer.DD(-w);
                        rowsDD[v].TryGetValue(u, out curV); rowsDD[v][u] = curV + new BiharmonicMeshDeformer.DD(-w);
                    }
                    AddEdge(tri.b, tri.c, wa);
                    AddEdge(tri.a, tri.c, wb);
                    AddEdge(tri.a, tri.b, wc);
                }
                for (int i = 0; i < 4; ++i) {
                    var sum = new BiharmonicMeshDeformer.DD(0);
                    foreach (var kv in rowsDD[i]) {
                        sum = sum + kv.Value;
                        rowsExact[i][kv.Key] = kv.Value.Hi;
                    }
                    var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                    rowsDD[i][i] = diag;
                    rowsExact[i][i] = diag.Hi;
                }

                var compVerts = new List<int> { 0, 1, 2, 3 };
                var fixedV = new[] { false, false, true, true };
                var dispBoth = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0) };
                Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, dispBoth, cfg.relTol));

                var dispOne = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), Vector3d.Zero };
                Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, dispOne, cfg.relTol));
            }
        }

        [Fact]
        public void SchurSensitivity_TinyMassSubregion_DoesNotUnderflowToZero()
        {
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[4];
            var rowsExact = new Dictionary<int, double>[4];
            for (int i = 0; i < 4; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            void SetSym(int a, int b, double v)
            {
                rowsDD[a][b] = new BiharmonicMeshDeformer.DD(v);
                rowsDD[b][a] = new BiharmonicMeshDeformer.DD(v);
                rowsExact[a][b] = v;
                rowsExact[b][a] = v;
            }
            SetSym(0, 2, -0.5e-305);
            SetSym(0, 3, -0.5e-305);
            SetSym(1, 2, -1.0);
            SetSym(1, 3, -1.0);
            for (int i = 0; i < 4; ++i) {
                var sum = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in rowsDD[i]) sum = sum + kv.Value;
                var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                rowsDD[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }

            var compVerts = new List<int> { 0, 1, 2, 3 };
            var fixedV = new[] { false, false, true, true };
            var mass = new[] { 1e-297, 1.0, 1e-2, 1.0 };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), new Vector3d(1.0, 0.0, 0.0) };
            Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-25));
        }

        [Fact]
        public void SubMachineEpsilonBelow1e15_EscalatesMonotonicallyWithoutJumpingTo1e14()
        {
            DMesh3 mesh = BuildCenteredInteriorSliverGrid(4, 1.0, 1e-4);
            double diag = mesh.GetBounds().Diagonal.Length;
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 4; ++i) {
                handles[Vid(4, i, 0)] = mesh.GetVertex(Vid(4, i, 0));
                handles[Vid(4, i, 4)] = mesh.GetVertex(Vid(4, i, 4)) + new Vector3d(0, 0, 0.1 * diag);
            }

            var dTight = new BiharmonicMeshDeformer(mesh);
            dTight.Options.RelativeTolerance = 5e-16;
            var resTight = dTight.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, dTight.LastSolvePath);
            Assert.True(
                resTight.Status == BiharmonicMeshDeformer.Status.Success ||
                resTight.Status == BiharmonicMeshDeformer.Status.LinearSolveFailed);
        }

        [Fact]
        public void SchurNearSingularS_RejectedAndFallsBackToSparseQR()
        {
            foreach (var cfg in new[] {
                (w1: -1.0, w2: -1.0, mc: 1e-15),
                (w1: -3.0, w2: -7.0, mc: 1e-20)
            }) {
                var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[3];
                var rowsExact = new Dictionary<int, double>[3];
                for (int i = 0; i < 3; ++i) {
                    rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                    rowsExact[i] = new Dictionary<int, double>();
                }
                void SetSym(int a, int b, double v)
                {
                    rowsDD[a][b] = new BiharmonicMeshDeformer.DD(v);
                    rowsDD[b][a] = new BiharmonicMeshDeformer.DD(v);
                    rowsExact[a][b] = v;
                    rowsExact[b][a] = v;
                }
                SetSym(0, 1, cfg.w1);
                SetSym(0, 2, cfg.w2);
                for (int i = 0; i < 3; ++i) {
                    var sum = new BiharmonicMeshDeformer.DD(0);
                    foreach (var kv in rowsDD[i]) sum = sum + kv.Value;
                    var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                    rowsDD[i][i] = diag;
                    rowsExact[i][i] = diag.Hi;
                }

                var compVerts = new List<int> { 0, 1, 2 };
                var fixedV = new[] { false, true, true };
                var mass = new[] { 1.0, cfg.mc, cfg.mc };
                var disp = new[] { Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), Vector3d.Zero };
                Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8));
            }
        }

        [Fact]
        public void BeyondDoubleDoubleSliver_RejectedByTrySolveComponentSchurAndRoutesToSparseQR()
        {
            const int nx = 8, ny = 4;
            DMesh3 meshExtreme = BuildSliverStripGrid(nx, 1.0 / nx, 1e-80, outerY: 0.5);
            var hExtreme = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                hExtreme[Vid(ny, i, 0)] = meshExtreme.GetVertex(Vid(ny, i, 0));
                hExtreme[Vid(ny, i, ny)] = meshExtreme.GetVertex(Vid(ny, i, ny)) + new Vector3d(0, 0, 0.1);
            }
            var dExtreme = new BiharmonicMeshDeformer(meshExtreme);
            var res = dExtreme.Compute(hExtreme);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, res.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dExtreme.LastSolvePath);
            Assert.True(dExtreme.LastQrWork > 0);
        }

        [Fact]
        public void MildSliverAndNonConstantCancellation_ConvergeViaFastCholeskyRefined()
        {
            // 1. 9-vertex non-constant sliver cancellation (M12) refines directly via FastCholeskyRefined
            double eps = Math.Pow(2.0, -44);
            var patch = new DMesh3();
            patch.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            patch.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            patch.AppendVertex(new Vector3d(1.0, 1.0, 0.0));
            patch.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            patch.AppendVertex(new Vector3d(0.5, 0.5, 0.0));
            patch.AppendVertex(new Vector3d(0.5, -eps, 0.0));
            patch.AppendVertex(new Vector3d(0.5, 1.0 + eps, 0.0));
            patch.AppendVertex(new Vector3d(2.0, 0.5, 0.0));
            patch.AppendVertex(new Vector3d(-1.0, 0.5, 0.0));
            patch.AppendTriangle(4, 0, 1);
            patch.AppendTriangle(4, 1, 2);
            patch.AppendTriangle(4, 2, 3);
            patch.AppendTriangle(4, 3, 0);
            patch.AppendTriangle(0, 5, 1);
            patch.AppendTriangle(2, 6, 3);
            patch.AppendTriangle(1, 7, 2);
            patch.AppendTriangle(3, 8, 0);
            var hp = new Dictionary<int, Vector3d>();
            foreach (int h in new[] { 0, 1, 2, 3, 7, 8 })
                hp[h] = patch.GetVertex(h) + new Vector3d(0.0, 0.0, 0.3);
            hp[5] = patch.GetVertex(5) + new Vector3d(0.0, 0.0, 1.0);
            hp[6] = patch.GetVertex(6) + new Vector3d(0.0, 0.0, -0.4);
            var dp = new BiharmonicMeshDeformer(patch);
            var rp = dp.Compute(hp);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, rp.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, dp.LastSolvePath);
            Assert.Equal(0L, dp.LastQrWork);
            Assert.True(Math.Abs(rp.Mesh.GetVertex(4).z - 0.3) < 1e-12);

            // 2. Large-handle strip (nc=74) with eps=1e-8 refines via FastCholeskyRefined without SparseQR
            const int nx = 36, ny = 4;
            DMesh3 strip = BuildSliverStripGrid(nx, 1.0, 1e-8);
            double diag = strip.GetBounds().Diagonal.Length;
            Vector3d sh = new Vector3d(0.15 * diag, -0.05 * diag, 0.2 * diag);
            var hs = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                hs[Vid(ny, i, 0)] = strip.GetVertex(Vid(ny, i, 0)) + sh;
                hs[Vid(ny, i, ny)] = strip.GetVertex(Vid(ny, i, ny)) + sh;
            }
            var ds = new BiharmonicMeshDeformer(strip);
            var rs = ds.Compute(hs);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, rs.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, ds.LastSolvePath);
            Assert.Equal(0L, ds.LastQrWork);

            // 3. Similarity.All() bit-identity on FastCholeskyRefined (boundary strip eps=2e-6, dx=100, nx=4)
            DMesh3 g = BuildSliverStripGrid(4, 100.0, 2e-6, 100.0);
            Vector3d shiftG = new Vector3d(-15.0, 8.0, 20.0);
            var hg = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 4; ++i) {
                hg[Vid(4, i, 0)] = g.GetVertex(Vid(4, i, 0)) + shiftG;
                hg[Vid(4, i, 4)] = g.GetVertex(Vid(4, i, 4)) + shiftG;
            }
            var dRef = new BiharmonicMeshDeformer(g);
            var rRef = dRef.Compute(hg);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, rRef.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, dRef.LastSolvePath);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 gT = Invariance.Transformed(g, s);
                Vector3d shT = s.Scale * s.ApplyDirection(shiftG);
                var hT = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= 4; ++i) {
                    hT[Vid(4, i, 0)] = gT.GetVertex(Vid(4, i, 0)) + shT;
                    hT[Vid(4, i, 4)] = gT.GetVertex(Vid(4, i, 4)) + shT;
                }
                var dT = new BiharmonicMeshDeformer(gT);
                var rT = dT.Compute(hT);
                Assert.Equal(BiharmonicMeshDeformer.Status.Success, rT.Status);
                if (s.IsExact) {
                    foreach (int v in g.VertexIndices()) {
                        Vector3d back = s.Inverse(rT.Mesh.GetVertex(v));
                        Vector3d expected = rRef.Mesh.GetVertex(v);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(back.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(back.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected.z), BitConverter.DoubleToInt64Bits(back.z));
                    }
                }
            }
        }

        [Fact]
        public void SchurPartitionOfUnityGate_RejectsCancellationBetweenU0AndDu()
        {
            // Symmetric SPD L = [[2, -1], [-1, 1.5]] (v0 free, v1 handle):
            // free row sum = 2 + (-1) = +1 != 0, so W[0][0] = -1/2 (-1) and poErr = 0.5 > 1e-8.
            // Without the poErr gate, axis==3 gives u0 = 0.5, du = +0.5 => u0+du = 1.0 exact,
            // worstDx == 0, and sStepErr == 0, so Schur would silently accept broken L_ff.
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[2];
            var rowsExact = new Dictionary<int, double>[2];
            for (int i = 0; i < 2; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            rowsDD[0][0] = new BiharmonicMeshDeformer.DD(2.0); rowsExact[0][0] = 2.0;
            rowsDD[0][1] = new BiharmonicMeshDeformer.DD(-1.0); rowsExact[0][1] = -1.0;
            rowsDD[1][0] = new BiharmonicMeshDeformer.DD(-1.0); rowsExact[1][0] = -1.0;
            rowsDD[1][1] = new BiharmonicMeshDeformer.DD(1.5); rowsExact[1][1] = 1.5;

            var compVerts = new List<int> { 0, 1 };
            var fixedV = new[] { false, true };
            var mass = new[] { 1.0, 0.25 };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero };
            Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8));
        }

        [Fact]
        public void SchurAxis3TranslationProbe_RejectsPerturbedHandleDiagonal()
        {
            // v0 free, v1 & v2 handles. Free row L[0,*] has exact zero sum (+2, -1, -1 => poErr == 0),
            // and disp == Zero makes axis = 0..2 pass trivially with u0 = du = 0, worstDx == 0, sStepErr == 0.
            // Only handle row L[1,1] = 1 + 1e-4 violates L*1 = 0, which only the axis==3 probe & schurTransErr gate catch.
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[3];
            var rowsExact = new Dictionary<int, double>[3];
            for (int i = 0; i < 3; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            void Set(int r, int c, double v)
            {
                rowsDD[r][c] = new BiharmonicMeshDeformer.DD(v);
                rowsExact[r][c] = v;
            }
            Set(0, 0, 2.0); Set(0, 1, -1.0); Set(0, 2, -1.0);
            Set(1, 0, -1.0); Set(1, 1, 1.0 + 1e-4);
            Set(2, 0, -1.0); Set(2, 2, 1.0);

            var compVerts = new List<int> { 0, 1, 2 };
            var fixedV = new[] { false, true, true };
            var mass = new[] { 1.0, 1.0, 1.0 };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero, Vector3d.Zero };
            Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8));

            long qrWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.NumericalFailure,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8, 1000, ref qrWork, 100000));
        }

        [Fact]
        public void SparseQR_WorkBudget_ExactPinSizeSeriesSimilarityAndGlobalCap()
        {
            // 1. Exact == work pin on procedural escalated SparseQR strip (Class 16)
            const int ny = 4;
            const long expectedPinWork = 8591L;
            DMesh3 pinMesh = BuildInteriorSliverGrid(35, 25.0, 5e-4, 100.0);
            Vector3d pinShift = new Vector3d(15.0, -8.0, 20.0);
            var hPin = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 35; ++i) {
                hPin[Vid(ny, i, 0)] = pinMesh.GetVertex(Vid(ny, i, 0)) + pinShift;
                hPin[Vid(ny, i, ny)] = pinMesh.GetVertex(Vid(ny, i, ny)) + pinShift;
            }
            var dPin = new BiharmonicMeshDeformer(pinMesh);
            var rPin = dPin.Compute(hPin);
            AssertValidDeformedOutput(pinMesh, rPin, hPin);
            AssertTranslationAccuracy(pinMesh, rPin.Mesh, pinShift, 1e-9);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dPin.LastSolvePath);
            Assert.Equal(expectedPinWork, dPin.LastQrWork);

            // 2. Frame invariance of LastQrWork across ALL Similarity.All() frames plus 90-deg rotation, mirror, and x/y swap
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mT = Invariance.Transformed(pinMesh, s);
                Vector3d shT = s.Scale * s.ApplyDirection(pinShift);
                var hT = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= 35; ++i) {
                    hT[Vid(ny, i, 0)] = mT.GetVertex(Vid(ny, i, 0)) + shT;
                    hT[Vid(ny, i, ny)] = mT.GetVertex(Vid(ny, i, ny)) + shT;
                }
                var dT = new BiharmonicMeshDeformer(mT);
                var rT = dT.Compute(hT);
                AssertValidDeformedOutput(mT, rT, hT);
                AssertTranslationAccuracy(mT, rT.Mesh, shT, shT.Length * 1e-8);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dT.LastSolvePath);
                Assert.Equal(expectedPinWork, dT.LastQrWork);
            }
            Func<Vector3d, Vector3d>[] frameOps = {
                p => new Vector3d(-p.y, p.x, p.z), // 90-deg Z rotation
                p => new Vector3d(-p.x, p.y, p.z), // mirror across X
                p => new Vector3d(p.y, p.x, p.z),  // exact x/y coordinate swap
            };
            foreach (var xf in frameOps) {
                var mF = new DMesh3(pinMesh);
                foreach (int v in pinMesh.VertexIndices()) mF.SetVertex(v, xf(pinMesh.GetVertex(v)));
                Vector3d shF = xf(pinShift);
                var hF = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= 35; ++i) {
                    hF[Vid(ny, i, 0)] = mF.GetVertex(Vid(ny, i, 0)) + shF;
                    hF[Vid(ny, i, ny)] = mF.GetVertex(Vid(ny, i, ny)) + shF;
                }
                var dF = new BiharmonicMeshDeformer(mF);
                var rF = dF.Compute(hF);
                AssertValidDeformedOutput(mF, rF, hF);
                AssertTranslationAccuracy(mF, rF.Mesh, shF, 1e-9);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dF.LastSolvePath);
                Assert.Equal(expectedPinWork, dF.LastQrWork);
            }

            // 3. Deterministic ID renumbering invariance (shifted non-compact IDs preserve exact work charge)
            var shiftedMesh = new DMesh3();
            for (int pad = 0; pad < 50; ++pad) shiftedMesh.AppendVertex(Vector3d.Zero);
            var idMap = new Dictionary<int, int>();
            foreach (int v in pinMesh.VertexIndices())
                idMap[v] = shiftedMesh.AppendVertex(pinMesh.GetVertex(v));
            for (int pad = 0; pad < 50; ++pad) shiftedMesh.RemoveVertex(pad, false, false);
            foreach (int t in pinMesh.TriangleIndices()) {
                Index3i tri = pinMesh.GetTriangle(t);
                shiftedMesh.AppendTriangle(idMap[tri.a], idMap[tri.b], idMap[tri.c]);
            }
            var hShifted = new Dictionary<int, Vector3d>();
            foreach (var kv in hPin) hShifted[idMap[kv.Key]] = kv.Value;
            var dShifted = new BiharmonicMeshDeformer(shiftedMesh);
            var rShifted = dShifted.Compute(hShifted);
            AssertValidDeformedOutput(shiftedMesh, rShifted, hShifted);
            AssertTranslationAccuracy(shiftedMesh, rShifted.Mesh, pinShift, 1e-9);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dShifted.LastSolvePath);
            Assert.Equal(expectedPinWork, dShifted.LastQrWork);

            // 4. Size series over 3 growing sizes (Class 14): near-linear growth along strip, and reuse resets work to 0
            long[] seriesWork = new long[3];
            int[] nxSeries = { 35, 51, 71 };
            for (int si = 0; si < nxSeries.Length; ++si) {
                int nx = nxSeries[si];
                DMesh3 g = BuildInteriorSliverGrid(nx, 25.0, 5e-4, 100.0);
                var hg = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= nx; ++i) {
                    hg[Vid(ny, i, 0)] = g.GetVertex(Vid(ny, i, 0)) + pinShift;
                    hg[Vid(ny, i, ny)] = g.GetVertex(Vid(ny, i, ny)) + pinShift;
                }
                var dg = new BiharmonicMeshDeformer(g);
                var rg = dg.Compute(hg);
                AssertValidDeformedOutput(g, rg, hg);
                AssertTranslationAccuracy(g, rg.Mesh, pinShift, 1e-9);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dg.LastSolvePath);
                seriesWork[si] = dg.LastQrWork;
            }
            Assert.Equal(8591L, seriesWork[0]);
            Assert.Equal(12511L, seriesWork[1]);
            Assert.Equal(17411L, seriesWork[2]);
            Assert.True((double)seriesWork[2] / seriesWork[0] < 3.0);

            // Reusing same deformer on a fast-path grid resets LastQrWork to 0
            DMesh3 fastMesh = BuildGrid(UniformAxis(4), UniformAxis(4));
            var hFast = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 4; ++i) {
                hFast[Vid(4, i, 0)] = fastMesh.GetVertex(Vid(4, i, 0));
                hFast[Vid(4, i, 4)] = fastMesh.GetVertex(Vid(4, i, 4)) + new Vector3d(0, 0, 0.1);
            }
            dPin.Mesh = fastMesh;
            var rFast = dPin.Compute(hFast);
            AssertValidDeformedOutput(fastMesh, rFast, hFast);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholesky, dPin.LastSolvePath);
            Assert.Equal(0L, dPin.LastQrWork);

            // 5. Exact off-by-one boundary test (used vs used - 1) on TrySolveComponentSparseQR
            int nv = pinMesh.VertexCount;
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[nv];
            var rowsExact = new Dictionary<int, double>[nv];
            var mass = new double[nv];
            for (int i = 0; i < nv; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            Vector3d o = pinMesh.GetVertex(0);
            double scale = 0;
            foreach (int v in pinMesh.VertexIndices()) {
                Vector3d dv = pinMesh.GetVertex(v) - o;
                scale = Math.Max(scale, Math.Max(Math.Abs(dv.x), Math.Max(Math.Abs(dv.y), Math.Abs(dv.z))));
            }
            var rest = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) rest[i] = (pinMesh.GetVertex(i) - o) / scale;
            foreach (int tid in pinMesh.TriangleIndices()) {
                Index3i tri = pinMesh.GetTriangle(tid);
                Vector3d ab = rest[tri.b] - rest[tri.a], ac = rest[tri.c] - rest[tri.a];
                double twiceArea = ab.Cross(ac).Length;
                double wa = 0.5 * ab.Dot(ac) / twiceArea;
                double wb = 0.5 * (-ab).Dot(ac - ab) / twiceArea;
                double wc = 0.5 * (-ac).Dot(ab - ac) / twiceArea;
                void AddOff(int u, int v, double w)
                {
                    BiharmonicMeshDeformer.DD curU, curV;
                    rowsDD[u].TryGetValue(v, out curU); rowsDD[u][v] = curU + new BiharmonicMeshDeformer.DD(-w);
                    rowsDD[v].TryGetValue(u, out curV); rowsDD[v][u] = curV + new BiharmonicMeshDeformer.DD(-w);
                }
                AddOff(tri.b, tri.c, wa); AddOff(tri.a, tri.c, wb); AddOff(tri.a, tri.b, wc);
                double share = twiceArea / 6.0;
                mass[tri.a] += share; mass[tri.b] += share; mass[tri.c] += share;
            }
            for (int i = 0; i < nv; ++i) {
                var s = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in rowsDD[i]) { s = s + kv.Value; rowsExact[i][kv.Key] = kv.Value.Hi; }
                var d = new BiharmonicMeshDeformer.DD(-s.Hi, -s.Lo);
                rowsDD[i][i] = d; rowsExact[i][i] = d.Hi;
            }
            var compVerts = new List<int>(nv);
            for (int i = 0; i < nv; ++i) compVerts.Add(i);
            var fixedV = new bool[nv];
            var dispArr = new Vector3d[nv];
            foreach (var kv in hPin) { fixedV[kv.Key] = true; dispArr[kv.Key] = new Vector3d(1.0, -0.5, 0.5); }

            long usedWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(compVerts, fixedV, rowsDD, rowsExact, mass,
                    (Vector3d[])dispArr.Clone(), 1e-8, 10000000L, ref usedWork, long.MaxValue));
            Assert.True(usedWork > 0);

            long exactWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(compVerts, fixedV, rowsDD, rowsExact, mass,
                    (Vector3d[])dispArr.Clone(), 1e-8, 10000000L, ref exactWork, usedWork));
            Assert.Equal(usedWork, exactWork);

            long minusOneWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.ResourceLimit,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(compVerts, fixedV, rowsDD, rowsExact, mass,
                    (Vector3d[])dispArr.Clone(), 1e-8, 10000000L, ref minusOneWork, usedWork - 1));
            Assert.Equal(usedWork, minusOneWork);

            // 6. Global budget across components (not per-component): 1 component fits under MaxMatrixContributions=200k
            // (used=6,116,692 <= 8_000_000), while 2 identical components exceed maxQrWork and return Status.ResourceLimit.
            DMesh3 oneComp = BuildInteriorSliverMesh(60, 24, 1e-8);
            var hOne = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 60; ++i) {
                hOne[Vid(24, i, 0)] = oneComp.GetVertex(Vid(24, i, 0)) + new Vector3d(1, 2, 3);
                hOne[Vid(24, i, 24)] = oneComp.GetVertex(Vid(24, i, 24)) + new Vector3d(1, 2, 3);
            }
            var dOne = new BiharmonicMeshDeformer(oneComp);
            dOne.Options.MaxMatrixContributions = 200000L;
            var rOne = dOne.Compute(hOne);
            AssertValidDeformedOutput(oneComp, rOne, hOne);
            AssertTranslationAccuracy(oneComp, rOne.Mesh, new Vector3d(1, 2, 3), 1e-9);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dOne.LastSolvePath);
            Assert.True(dOne.LastQrWork > 0 && dOne.LastQrWork <= 200000L * BiharmonicMeshDeformer.QrWorkPerContribution);

            var twoComp = new DMesh3(oneComp);
            var hTwo = new Dictionary<int, Vector3d>(hOne);
            var map2 = new Dictionary<int, int>();
            foreach (int v in oneComp.VertexIndices())
                map2[v] = twoComp.AppendVertex(oneComp.GetVertex(v) + new Vector3d(0, 0, 50.0));
            foreach (int t in oneComp.TriangleIndices()) {
                Index3i tri = oneComp.GetTriangle(t);
                twoComp.AppendTriangle(map2[tri.a], map2[tri.b], map2[tri.c]);
            }
            foreach (var kv in hOne) hTwo[map2[kv.Key]] = kv.Value;

            var dTwo = new BiharmonicMeshDeformer(twoComp);
            dTwo.Options.MaxMatrixContributions = 200000L;
            var rTwo = dTwo.Compute(hTwo);
            Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, rTwo.Status);
            Assert.Null(rTwo.Mesh);
            Assert.True(double.IsNaN(rTwo.Residual));
            Assert.True(dTwo.LastQrWork > 200000L * BiharmonicMeshDeformer.QrWorkPerContribution);
        }

        [Fact]
        public void MildInteriorSliverMediumGrid_FastCholeskyRefined_TimingPin()
        {
            const int nx = 100, ny = 63;
            DMesh3 mesh = BuildInteriorSliverMesh(nx, ny, 1e-4);
            Vector3d shift = new Vector3d(1.0, 2.0, 3.0);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                handles[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                handles[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
            }
            var d = new BiharmonicMeshDeformer(mesh);
            var res = d.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles);
            AssertTranslationAccuracy(mesh, res.Mesh, shift, 1e-10);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, d.LastSolvePath);
            Assert.Equal(0L, d.LastQrWork);
        }

        // 51k-vertex mild-sliver grid pinning FastCholeskyRefined without escalating to SparseQR (#2772, #2841): half the size of the 101k grid
        // that took 8.7-9.8 s in CI against the 10 s cap; the escalated SparseQR route (work ~N^1.5) needs ~10 s here, so a lost refinement still
        // fails the path assertion, and the 101k severe case below keeps pinning the budget abort at full scale.
        [Fact]
        [Trait("Category", "Slow")]
        public void LargeGrid51k_MildInteriorSliver_RefinesFastUnderTimeRule()
        {
            const int nx = 286, ny = 176;
            DMesh3 mesh = BuildInteriorSliverMesh(nx, ny, 1e-2);
            Vector3d shift = new Vector3d(1.0, 2.0, 3.0);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                handles[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                handles[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
            }
            var d = new BiharmonicMeshDeformer(mesh);
            var res = d.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles);
            AssertTranslationAccuracy(mesh, res.Mesh, shift, 1e-10);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, d.LastSolvePath);
            Assert.Equal(0L, d.LastQrWork);
        }

        // Slow: 101k-vertex severe-sliver grid (~6.2 s alone) pinning deterministic SparseQR Class B work-budget abort (#2787).
        [Fact]
        [Trait("Category", "Slow")]
        public void LargeGrid101k_SevereInteriorSliver_HitsResourceLimitUnderTimeRule()
        {
            const int nx = 400, ny = 252;
            DMesh3 mesh = BuildInteriorSliverMesh(nx, ny, 1e-8);
            Vector3d shift = new Vector3d(1.0, 2.0, 3.0);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                handles[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                handles[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
            }
            var d = new BiharmonicMeshDeformer(mesh);
            var res = d.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, res.Status);
            Assert.Null(res.Mesh);
            Assert.True(double.IsNaN(res.Residual));
            long maxQrWork = d.Options.MaxMatrixContributions * BiharmonicMeshDeformer.QrWorkPerContribution;
            Assert.True(d.LastQrWork > maxQrWork && d.LastQrWork <= maxQrWork + 10000L,
                $"Unexpected LastQrWork {d.LastQrWork} for limit {maxQrWork}");
        }

        [Fact]
        public void FastResidualEscalationGate_EscalatesWhenForwardChecksPassButResidualExceedsTolerance()
        {
            const int k = 600;
            var mesh = new DMesh3();
            int center = mesh.AppendVertex(Vector3d.Zero);
            var ring = new int[k];
            for (int i = 0; i < k; ++i) {
                double a = 2.0 * Math.PI * i / k;
                double r = (i % 2 == 0) ? 1.0 : 1.37;
                ring[i] = mesh.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0.0));
            }
            for (int i = 0; i < k; ++i)
                mesh.AppendTriangle(center, ring[i], ring[(i + 1) % k]);

            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i < k; ++i)
                handles[ring[i]] = mesh.GetVertex(ring[i]) + new Vector3d(0.0, 0.0, (i % 2 == 0) ? 1.0 : -1.0);

            // At relTol = 1e-14, transErr and stepErr already pass <= 1e-14 so FastCholesky stays active;
            // at relTol = 1e-15, escalateTol stays 1e-14 while residualEscalateTol tightens to 1e-15,
            // so only the fast Residual > residualEscalateTol gate escalates (M3).
            var d = new BiharmonicMeshDeformer(mesh);
            d.Options.RelativeTolerance = 1e-15;
            var res = d.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles, maxResidual: 1e-15);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholeskyRefined, d.LastSolvePath);
        }

        [Fact]
        public void SchurStepErrorGate_RejectsStalledSchurRefinementBelowSInvInfLimit()
        {
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[3];
            var rowsExact = new Dictionary<int, double>[3];
            for (int i = 0; i < 3; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            void SetSym(int a, int b, double v)
            {
                rowsDD[a][b] = new BiharmonicMeshDeformer.DD(v);
                rowsDD[b][a] = new BiharmonicMeshDeformer.DD(v);
                rowsExact[a][b] = v;
                rowsExact[b][a] = v;
            }
            SetSym(0, 1, -3.0);
            SetSym(0, 2, -7.0);
            for (int i = 0; i < 3; ++i) {
                var sum = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in rowsDD[i]) sum = sum + kv.Value;
                var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                rowsDD[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }

            var compVerts = new List<int> { 0, 1, 2 };
            var fixedV = new[] { false, true, true };
            var mass = new[] { 1.0, 1e-9, 1e-9 };
            var disp = new[] { Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), Vector3d.Zero };
            Assert.False(BiharmonicMeshDeformer.TrySolveComponentSchur(compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8));
        }

        [Fact]
        public void SparseQrStepErrorGate_RejectsNonConvergentCsneWhenTranslationIsExact()
        {
            // Overdetermined inconsistent system with handle columns pure in (1,1) and ||r|| ~ O(1) while
            // free mode (1,-1) has eigenvalue 2*eps: constant-1 has r == 0 (qrTransErr <= 1e-8), whereas
            // Bjorck (1967) CSNE stalls/diverges at kappa^2 * eps_mach * ||r|| >> 1 (qrStepErr > 1e-8, M24).
            const double eps = 1e-12;
            var rowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[4];
            var rowsExact = new Dictionary<int, double>[4];
            for (int i = 0; i < 4; ++i) {
                rowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
            }
            void SetSym(int a, int b, double v)
            {
                rowsDD[a][b] = new BiharmonicMeshDeformer.DD(v);
                rowsDD[b][a] = new BiharmonicMeshDeformer.DD(v);
                rowsExact[a][b] = v;
                rowsExact[b][a] = v;
            }
            SetSym(0, 1, 1.0 - eps);
            SetSym(0, 2, -1.0);
            SetSym(1, 2, -1.0);
            SetSym(0, 3, -1.0);
            SetSym(1, 3, -1.0);
            for (int i = 0; i < 4; ++i) {
                var sum = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in rowsDD[i]) sum = sum + kv.Value;
                var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                rowsDD[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }

            var compVerts = new List<int> { 0, 1, 2, 3 };
            var fixedV = new[] { false, false, true, true };
            var mass = new[] { 1.0, 1.0, 1.0, 1.0 };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero, new Vector3d(1.0, 0.0, 0.0), new Vector3d(-0.99, 0.0, 0.0) };
            long qrWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.NumericalFailure,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compVerts, fixedV, rowsDD, rowsExact, mass, disp, 1e-8,
                    10000000L, ref qrWork, 10000000L * BiharmonicMeshDeformer.QrWorkPerContribution));
        }

        internal static DMesh3 PermuteMesh(DMesh3 src, IReadOnlyDictionary<int, Vector3d> handles,
            Random rng, bool reverseIds, out Dictionary<int, Vector3d> permHandles, out int[] oldToNew)
        {
            int nV = src.MaxVertexID;
            var vids = new List<int>(src.VertexCount);
            foreach (int vid in src.VertexIndices()) vids.Add(vid);
            if (reverseIds) {
                vids.Reverse();
            } else {
                for (int i = vids.Count - 1; i > 0; --i) {
                    int j = rng.Next(i + 1);
                    int tmp = vids[i]; vids[i] = vids[j]; vids[j] = tmp;
                }
            }
            oldToNew = new int[nV];
            for (int i = 0; i < nV; ++i) oldToNew[i] = -1;
            var dst = new DMesh3();
            for (int i = 0; i < vids.Count; ++i)
                oldToNew[vids[i]] = dst.AppendVertex(src.GetVertex(vids[i]));

            var tids = new List<int>(src.TriangleCount);
            foreach (int tid in src.TriangleIndices()) tids.Add(tid);
            if (reverseIds) {
                tids.Reverse();
            } else {
                for (int i = tids.Count - 1; i > 0; --i) {
                    int j = rng.Next(i + 1);
                    int tmp = tids[i]; tids[i] = tids[j]; tids[j] = tmp;
                }
            }
            for (int i = 0; i < tids.Count; ++i) {
                Index3i tri = src.GetTriangle(tids[i]);
                int rot = reverseIds ? (i % 3) : rng.Next(3);
                dst.AppendTriangle(oldToNew[tri[rot]], oldToNew[tri[(rot + 1) % 3]], oldToNew[tri[(rot + 2) % 3]]);
            }

            permHandles = new Dictionary<int, Vector3d>(handles.Count);
            foreach (var kv in handles)
                permHandles[oldToNew[kv.Key]] = kv.Value;
            return dst;
        }

        static void AssembleExactTestLaplacian(DMesh3 mesh, IReadOnlyDictionary<int, Vector3d> handles,
            out List<int> compVerts, out bool[] fixedV, out Dictionary<int, BiharmonicMeshDeformer.DD>[] rowsDD,
            out Dictionary<int, double>[] rowsExact, out double[] mass, out Vector3d[] disp)
        {
            int n = mesh.VertexCount;
            compVerts = new List<int>(n);
            fixedV = new bool[n];
            var dd = new Dictionary<int, BiharmonicMeshDeformer.DD>[n];
            rowsExact = new Dictionary<int, double>[n];
            mass = new double[n];
            disp = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                compVerts.Add(i);
                dd[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
                rowsExact[i] = new Dictionary<int, double>();
                Vector3d tgt;
                if (handles.TryGetValue(i, out tgt)) {
                    fixedV[i] = true;
                    disp[i] = tgt - mesh.GetVertex(i);
                }
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                Vector3d p0 = mesh.GetVertex(tri.a), p1 = mesh.GetVertex(tri.b), p2 = mesh.GetVertex(tri.c);
                Vector3d ab = p1 - p0, ac = p2 - p0;
                double twiceArea = ab.Cross(ac).Length;
                double wa = 0.5 * ab.Dot(ac) / twiceArea;
                double wb = 0.5 * (-ab).Dot(ac - ab) / twiceArea;
                double wc = 0.5 * (-ac).Dot(ab - ac) / twiceArea;
                void AddOff(int u, int v, double val)
                {
                    BiharmonicMeshDeformer.DD cur; dd[u].TryGetValue(v, out cur);
                    dd[u][v] = cur + new BiharmonicMeshDeformer.DD(val);
                }
                AddOff(tri.b, tri.c, -wa); AddOff(tri.c, tri.b, -wa);
                AddOff(tri.a, tri.c, -wb); AddOff(tri.c, tri.a, -wb);
                AddOff(tri.a, tri.b, -wc); AddOff(tri.b, tri.a, -wc);
                double share = twiceArea / 6.0;
                mass[tri.a] += share; mass[tri.b] += share; mass[tri.c] += share;
            }
            for (int i = 0; i < n; ++i) {
                var sum = new BiharmonicMeshDeformer.DD(0);
                foreach (var kv in dd[i]) {
                    sum = sum + kv.Value;
                    rowsExact[i][kv.Key] = kv.Value.Hi;
                }
                var diag = new BiharmonicMeshDeformer.DD(-sum.Hi, -sum.Lo);
                dd[i][i] = diag;
                rowsExact[i][i] = diag.Hi;
            }
            rowsDD = dd;
        }

        [Fact]
        public void SparseQR_WorkBudget_IsInvariantUnderRandomVertexAndTrianglePermutations()
        {
            // Case A: MinimumDegree ordering (nf < 5000) across reversed and 5 random permutations
            const int nxA = 35, nyA = 4;
            DMesh3 meshA = BuildInteriorSliverGrid(nxA, 25.0, 5e-4, 100.0);
            Vector3d shiftA = new Vector3d(15.0, -8.0, 20.0);
            var handlesA = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nxA; ++i) {
                int v0 = Vid(nyA, i, 0), vN = Vid(nyA, i, nyA);
                handlesA[v0] = meshA.GetVertex(v0);
                handlesA[vN] = meshA.GetVertex(vN) + shiftA;
            }
            var dRefA = new BiharmonicMeshDeformer(meshA);
            var resRefA = dRefA.Compute(handlesA);
            AssertValidDeformedOutput(meshA, resRefA, handlesA);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dRefA.LastSolvePath);
            long refWorkA = dRefA.LastQrWork;

            for (int p = 0; p < 6; ++p) {
                bool rev = p == 0;
                var rng = new Random(100 + p);
                Dictionary<int, Vector3d> hP; int[] oldToNew;
                DMesh3 mP = PermuteMesh(meshA, handlesA, rng, rev, out hP, out oldToNew);
                var dP = new BiharmonicMeshDeformer(mP);
                var resP = dP.Compute(hP);
                AssertValidDeformedOutput(mP, resP, hP);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dP.LastSolvePath);
                Assert.Equal(refWorkA, dP.LastQrWork);
                foreach (int v in meshA.VertexIndices()) {
                    Vector3d p0 = resRefA.Mesh.GetVertex(v);
                    Vector3d p1 = resP.Mesh.GetVertex(oldToNew[v]);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.x), BitConverter.DoubleToInt64Bits(p1.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.y), BitConverter.DoubleToInt64Bits(p1.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.z), BitConverter.DoubleToInt64Bits(p1.z));
                }
            }

            // Case B: CholeskyNestedDissection ordering (nf = 5271 >= 5000) across reversed and random permutations
            const int nxB = 250, nyB = 22;
            DMesh3 meshB = BuildInteriorSliverMesh(nxB, nyB, 1e-8);
            Vector3d shiftB = new Vector3d(1.0, 2.0, 3.0);
            var handlesB = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nxB; ++i) {
                int v0 = Vid(nyB, i, 0), vN = Vid(nyB, i, nyB);
                handlesB[v0] = meshB.GetVertex(v0) + shiftB;
                handlesB[vN] = meshB.GetVertex(vN) + shiftB;
            }
            var dRefB = new BiharmonicMeshDeformer(meshB);
            var resRefB = dRefB.Compute(handlesB);
            AssertValidDeformedOutput(meshB, resRefB, handlesB);
            AssertTranslationAccuracy(meshB, resRefB.Mesh, shiftB, 1e-12);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dRefB.LastSolvePath);
            long refWorkB = dRefB.LastQrWork;

            long qpc = BiharmonicMeshDeformer.QrWorkPerContribution;
            long passCap = (refWorkB + qpc - 1) / qpc;
            long failCap = (refWorkB - 1) / qpc;

            for (int p = 0; p < 2; ++p) {
                bool rev = p == 0;
                var rng = new Random(200 + p);
                Dictionary<int, Vector3d> hP; int[] oldToNew;
                DMesh3 mP = PermuteMesh(meshB, handlesB, rng, rev, out hP, out oldToNew);
                var dP = new BiharmonicMeshDeformer(mP);
                dP.Options.MaxMatrixContributions = passCap;
                var resP = dP.Compute(hP);
                AssertValidDeformedOutput(mP, resP, hP);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dP.LastSolvePath);
                Assert.Equal(refWorkB, dP.LastQrWork);
                foreach (int v in meshB.VertexIndices()) {
                    Vector3d p0 = resRefB.Mesh.GetVertex(v);
                    Vector3d p1 = resP.Mesh.GetVertex(oldToNew[v]);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.x), BitConverter.DoubleToInt64Bits(p1.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.y), BitConverter.DoubleToInt64Bits(p1.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(p0.z), BitConverter.DoubleToInt64Bits(p1.z));
                }
            }

            {
                Dictionary<int, Vector3d> hFail; int[] _;
                DMesh3 mFail = PermuteMesh(meshB, handlesB, new Random(209), false, out hFail, out _);
                var dFail = new BiharmonicMeshDeformer(mFail);
                dFail.Options.MaxMatrixContributions = failCap;
                var resFail = dFail.Compute(hFail);
                Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, resFail.Status);
                Assert.Null(resFail.Mesh);
                Assert.True(double.IsNaN(resFail.Residual));
            }
        }

        // #2787: the assembly bound grows with the input, the sparse-QR limits do not.
        [Fact]
        public void SparseQR_Limits_DoNotGrowWithTheAssemblyBound()
        {
            const int nx = 35, ny = 4;
            DMesh3 mesh = BuildInteriorSliverGrid(nx, 25.0, 5e-4, 100.0);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0), vN = Vid(ny, i, ny);
                handles[v0] = mesh.GetVertex(v0);
                handles[vN] = mesh.GetVertex(vN) + new Vector3d(15.0, -8.0, 20.0);
            }
            var reference = new BiharmonicMeshDeformer(mesh);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, reference.Compute(handles).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, reference.LastSolvePath);
            long cap = (reference.LastQrWork - 1) / BiharmonicMeshDeformer.QrWorkPerContribution;
            var d = new BiharmonicMeshDeformer(mesh) { DefaultAssemblyFloor = cap };
            d.Options.MaxMatrixContributions = cap;
            var result = d.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, result.Status);
            Assert.Equal(0, result.RequiredMatrixContributions);      // (assembly passed: the QR limit refused)
            // the fill limit (2 * cap) refuses here, before the work limit is reached
            Assert.True(d.LastQrWork <= BiharmonicMeshDeformer.QrWorkPerContribution * cap);
        }

        [Fact]
        public void SparseQR_WorkLimit_DoesNotGrowWithTheAssemblyBound()
        {
            DMesh3 mesh = BuildInteriorSliverMesh(60, 24, 1e-8);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 60; ++i) {
                int v0 = Vid(24, i, 0), vN = Vid(24, i, 24);
                handles[v0] = mesh.GetVertex(v0);
                handles[vN] = mesh.GetVertex(vN) + new Vector3d(1.0, 2.0, 3.0);
            }
            var reference = new BiharmonicMeshDeformer(mesh);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, reference.Compute(handles).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, reference.LastSolvePath);
            // half the work the solve needs: the work limit refuses while the fill is still far below 2 * cap
            long cap = reference.LastQrWork / (2 * BiharmonicMeshDeformer.QrWorkPerContribution);
            var d = new BiharmonicMeshDeformer(mesh) { DefaultAssemblyFloor = cap };
            d.Options.MaxMatrixContributions = cap;
            Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, d.Compute(handles).Status);
            long limit = BiharmonicMeshDeformer.QrWorkPerContribution * cap;
            Assert.InRange(d.LastQrWork, limit + 1, limit + limit / 8);
        }

        [Fact]
        public void SparseQR_WorkBudget_FrameInvariance_CholeskyNestedDissection()
        {
            const int nxB = 250, nyB = 22;
            const long refWorkB = 23141738L;
            DMesh3 meshB = BuildInteriorSliverMesh(nxB, nyB, 1e-8);
            Vector3d shiftB = new Vector3d(1.0, 2.0, 3.0);
            long qpc = BiharmonicMeshDeformer.QrWorkPerContribution;
            long passCap = (refWorkB + qpc - 1) / qpc;
            long failCap = (refWorkB - 1) / qpc;

            // Frame invariance on CholeskyNestedDissection (nf = 5271 >= 5000): rot90, mirror, x/y swap, Similarity.Rotated
            Matrix3d rot3B = Similarity.Rotated.Rotation;
            Func<Vector3d, Vector3d>[] frameOpsB = {
                p => new Vector3d(-p.y, p.x, p.z),
                p => new Vector3d(-p.x, p.y, p.z),
                p => new Vector3d(p.y, p.x, p.z),
                p => rot3B * p,
            };
            for (int fi = 0; fi < frameOpsB.Length; ++fi) {
                var xf = frameOpsB[fi];
                var mF = new DMesh3(meshB);
                foreach (int v in meshB.VertexIndices()) mF.SetVertex(v, xf(meshB.GetVertex(v)));
                Vector3d shF = xf(shiftB);
                var hF = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= nxB; ++i) {
                    int v0 = Vid(nyB, i, 0), vN = Vid(nyB, i, nyB);
                    hF[v0] = mF.GetVertex(v0) + shF;
                    hF[vN] = mF.GetVertex(vN) + shF;
                }
                var dF = new BiharmonicMeshDeformer(mF);
                dF.Options.MaxMatrixContributions = passCap;
                var resF = dF.Compute(hF);
                AssertValidDeformedOutput(mF, resF, hF);
                AssertTranslationAccuracy(mF, resF.Mesh, shF, 1e-11);
                Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dF.LastSolvePath);
                Assert.Equal(refWorkB, dF.LastQrWork);

                if (fi < 2) {
                    var dFFail = new BiharmonicMeshDeformer(mF);
                    dFFail.Options.MaxMatrixContributions = failCap;
                    var resFFail = dFFail.Compute(hF);
                    Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, resFFail.Status);
                    Assert.Null(resFFail.Mesh);
                    Assert.True(double.IsNaN(resFFail.Residual));
                }
            }
        }

        [Fact]
        public void FastCholeskyRefined_ResidualToleranceGate_RejectsResidualAboveRelTol()
        {
            const int nx = 6, ny = 4;
            DMesh3 mesh = BuildInteriorSliverMesh(nx, ny, 3e-4);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0), vN = Vid(ny, i, ny);
                handles[v0] = mesh.GetVertex(v0);
                handles[vN] = mesh.GetVertex(vN) + new Vector3d(0.0, 0.0, 0.05 * i);
            }
            var d = new BiharmonicMeshDeformer(mesh);
            d.Options.RelativeTolerance = 1e-16;
            var res = d.Compute(handles);
            AssertValidDeformedOutput(mesh, res, handles, maxResidual: 1e-16);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, d.LastSolvePath);
        }

        [Fact]
        public void SparseQR_FillCap_EnforcesTwoTimesMaxContributionsBoundary()
        {
            const int nx = 15, ny = 4;
            DMesh3 mesh = BuildInteriorSliverGrid(nx, 25.0, 5e-4, 100.0);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                handles[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0));
                handles[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + new Vector3d(15.0, -8.0, 20.0);
            }
            List<int> compVerts; bool[] fixedV;
            Dictionary<int, BiharmonicMeshDeformer.DD>[] rowsDD;
            Dictionary<int, double>[] rowsExact;
            double[] mass; Vector3d[] disp;
            AssembleExactTestLaplacian(mesh, handles, out compVerts, out fixedV, out rowsDD, out rowsExact, out mass, out disp);

            const long hugeQrWork = long.MaxValue / 4;
            const long exactFillThreshold = 157L;
            long workTiny = 0, wFail = 0, wPass = 0;
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.ResourceLimit,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compVerts, fixedV, rowsDD, rowsExact, mass, (Vector3d[])disp.Clone(),
                    1e-8, 1L, ref workTiny, hugeQrWork));
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.ResourceLimit,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compVerts, fixedV, rowsDD, rowsExact, mass, (Vector3d[])disp.Clone(),
                    1e-8, exactFillThreshold - 1, ref wFail, hugeQrWork));
            Assert.True(workTiny > 0 && workTiny < wFail);
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compVerts, fixedV, rowsDD, rowsExact, mass, (Vector3d[])disp.Clone(),
                    1e-8, exactFillThreshold, ref wPass, hugeQrWork));

            // Zero-merge diagonal free block (m=4, nf=3): every row lands in an empty rCols[j] slot with zero merges,
            // ensuring the initial-insert `curRNnz > maxRNnz` guard is uniquely exercised (maxRNnz = 2 fails on row 3).
            var diagVerts = new List<int> { 0, 1, 2, 3 };
            var diagFixed = new[] { false, false, false, true };
            var diagRowsDD = new Dictionary<int, BiharmonicMeshDeformer.DD>[4];
            var diagRowsEx = new Dictionary<int, double>[4];
            for (int i = 0; i < 3; ++i) {
                diagRowsDD[i] = new Dictionary<int, BiharmonicMeshDeformer.DD> {
                    { i, new BiharmonicMeshDeformer.DD(1.0) },
                    { 3, new BiharmonicMeshDeformer.DD(-1.0) }
                };
                diagRowsEx[i] = new Dictionary<int, double> { { i, 1.0 }, { 3, -1.0 } };
            }
            diagRowsDD[3] = new Dictionary<int, BiharmonicMeshDeformer.DD>();
            diagRowsEx[3] = new Dictionary<int, double>();
            var diagMass = new[] { 1.0, 1.0, 1.0, 1.0 };
            var diagDisp = new Vector3d[4];
            long wDiagFail = 0, wDiagPass = 0;
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.ResourceLimit,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    diagVerts, diagFixed, diagRowsDD, diagRowsEx, diagMass, (Vector3d[])diagDisp.Clone(),
                    1e-8, 1L, ref wDiagFail, hugeQrWork));
            Assert.Equal(3L, wDiagFail);
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    diagVerts, diagFixed, diagRowsDD, diagRowsEx, diagMass, (Vector3d[])diagDisp.Clone(),
                    1e-8, 2L, ref wDiagPass, hugeQrWork));

            var compShuf = new List<int>(compVerts);
            var rng = new Random(77);
            for (int i = compShuf.Count - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                int tmp = compShuf[i]; compShuf[i] = compShuf[j]; compShuf[j] = tmp;
            }
            var canonRank = new int[compVerts.Count];
            for (int i = 0; i < canonRank.Length; ++i) canonRank[i] = i;
            long wShuf = 0;
            Assert.Equal(BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compShuf, fixedV, rowsDD, rowsExact, mass, (Vector3d[])disp.Clone(),
                    1e-8, exactFillThreshold, ref wShuf, hugeQrWork, canonRank));
            Assert.Equal(wPass, wShuf);
        }

        [Fact]
        public void EscalationFailureAfterFiniteFastFactor_ResetsResidualToNaN()
        {
            const int nx = 60, ny = 40;
            DMesh3 mesh = BuildInteriorSliverMesh(nx, ny, 1e-6);
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                handles[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0));
                handles[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + new Vector3d(0.0, 0.0, 0.05 * i);
            }
            var d = new BiharmonicMeshDeformer(mesh);
            d.Options.MaxMatrixContributions = 120000L;
            var res = d.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.Status.ResourceLimit, res.Status);
            Assert.Null(res.Mesh);
            Assert.True(double.IsNaN(res.Residual));
            Assert.True(d.LastQrWork > 120000L * BiharmonicMeshDeformer.QrWorkPerContribution);
        }

        [Fact]
        public void SparseQrStructuralZeroPivot_ZeroOverZeroGuard_DoesNotProduceNaN()
        {
            // m=3, nf=1 (rows 0 and 1 have structural 0.0 at free col 0, row 2 supplies pivot 1.0):
            // merging row 1 into row 0 hits rjj == 0.0 && wj == 0.0, which must stay finite rather than computing 0/0 = NaN.
            var compVerts = new List<int> { 0, 1, 2 };
            var fixedV = new[] { false, true, true };
            var rowsDD = new[] {
                new Dictionary<int, BiharmonicMeshDeformer.DD> {
                    { 0, new BiharmonicMeshDeformer.DD(0.0) },
                    { 1, new BiharmonicMeshDeformer.DD(1.0) },
                    { 2, new BiharmonicMeshDeformer.DD(-1.0) }
                },
                new Dictionary<int, BiharmonicMeshDeformer.DD> {
                    { 0, new BiharmonicMeshDeformer.DD(0.0) },
                    { 1, new BiharmonicMeshDeformer.DD(1.0) },
                    { 2, new BiharmonicMeshDeformer.DD(-1.0) }
                },
                new Dictionary<int, BiharmonicMeshDeformer.DD> {
                    { 0, new BiharmonicMeshDeformer.DD(1.0) },
                    { 1, new BiharmonicMeshDeformer.DD(-0.5) },
                    { 2, new BiharmonicMeshDeformer.DD(-0.5) }
                }
            };
            var rowsEx = new[] {
                new Dictionary<int, double> { { 0, 0.0 }, { 1, 1.0 }, { 2, -1.0 } },
                new Dictionary<int, double> { { 0, 0.0 }, { 1, 1.0 }, { 2, -1.0 } },
                new Dictionary<int, double> { { 0, 1.0 }, { 1, -0.5 }, { 2, -0.5 } }
            };
            var mass = new[] { 1.0, 1.0, 1.0 };
            var disp = new[] { Vector3d.Zero, Vector3d.Zero, Vector3d.Zero };
            long qrWork = 0;
            Assert.Equal(
                BiharmonicMeshDeformer.QrOutcome.Success,
                BiharmonicMeshDeformer.TrySolveComponentSparseQR(
                    compVerts, fixedV, rowsDD, rowsEx, mass, disp, 1e-8, 100L, ref qrWork, 1000L));
            Assert.Equal(5L, qrWork);
        }

        // #2841 M22a / M21: the SparseQR work budget aborts only when the charge is strictly above the budget, at both charge sites
        // (first row of a column and Givens merge). The site of the last charge decides which comparison a case can pin, so the cases
        // below end on different sites; the budget equal to the total work must succeed, one less must abort with a charge above it.
        static (List<int> verts, bool[] fixedV, Dictionary<int, BiharmonicMeshDeformer.DD>[] dd, Dictionary<int, double>[] ex, double[] mass, Vector3d[] disp)
            PathSystem(int nVerts, int firstFixedAtEnd)
        {
            // path graph 0-1-...-(n-1) with the last firstFixedAtEnd vertices fixed; symmetric weights, diagonal = row sum
            var dd = new Dictionary<int, BiharmonicMeshDeformer.DD>[nVerts]; var ex = new Dictionary<int, double>[nVerts];
            for (int i = 0; i < nVerts; ++i) { dd[i] = new Dictionary<int, BiharmonicMeshDeformer.DD>(); ex[i] = new Dictionary<int, double>(); }
            for (int i = 0; i + 1 < nVerts; ++i) {
                double w = 1.0 + 0.125 * i;
                dd[i][i + 1] = new BiharmonicMeshDeformer.DD(-w); dd[i + 1][i] = new BiharmonicMeshDeformer.DD(-w);
                ex[i][i + 1] = -w; ex[i + 1][i] = -w;
            }
            for (int i = 0; i < nVerts; ++i) {
                double sum = 0; foreach (var kv in ex[i]) sum += kv.Value;
                dd[i][i] = new BiharmonicMeshDeformer.DD(-sum); ex[i][i] = -sum;
            }
            var fixedV = new bool[nVerts]; var verts = new List<int>(); var mass = new double[nVerts]; var disp = new Vector3d[nVerts];
            for (int i = 0; i < nVerts; ++i) {
                verts.Add(i); mass[i] = 1.0;
                if (i >= nVerts - firstFixedAtEnd) { fixedV[i] = true; disp[i] = new Vector3d(1.0, 0.5, -0.25); }
            }
            return (verts, fixedV, dd, ex, mass, disp);
        }

        [Fact]
        public void SparseQrWorkBudget_AbortsOnlyStrictlyAboveTheBudget_AtBothChargeSites()
        {
            Assert.Equal(400_000_000L, BiharmonicMeshDeformer.QrWorkPerContribution * 10_000_000L);   // M21: the 400M default is pinned by value, not by the constant's name
            Assert.Equal(10_000_000L, new BiharmonicMeshDeformer(new DMesh3()).Options.MaxMatrixContributions);
            Assert.Equal(40L, BiharmonicMeshDeformer.QrWorkPerContribution);

            var cases = new List<(string name, int n, int fixedCount)> { ("path4_1", 4, 1), ("path5_2", 5, 2), ("path6_1", 6, 1), ("path7_3", 7, 3) };
            foreach (var c in cases) {
                var sys = PathSystem(c.n, c.fixedCount);
                long total = 0;
                var full = BiharmonicMeshDeformer.TrySolveComponentSparseQR(sys.verts, sys.fixedV, sys.dd, sys.ex, sys.mass, (Vector3d[])sys.disp.Clone(), 1e-8, 1000L, ref total, long.MaxValue);
                Assert.Equal(BiharmonicMeshDeformer.QrOutcome.Success, full);
                Assert.True(total > 0, c.name);
                long atTotal = 0;
                Assert.Equal(BiharmonicMeshDeformer.QrOutcome.Success,
                    BiharmonicMeshDeformer.TrySolveComponentSparseQR(sys.verts, sys.fixedV, sys.dd, sys.ex, sys.mass, (Vector3d[])sys.disp.Clone(), 1e-8, 1000L, ref atTotal, total));
                Assert.Equal(total, atTotal);
                for (long cap = 0; cap < total; ++cap) {
                    long w = 0;
                    var o = BiharmonicMeshDeformer.TrySolveComponentSparseQR(sys.verts, sys.fixedV, sys.dd, sys.ex, sys.mass, (Vector3d[])sys.disp.Clone(), 1e-8, 1000L, ref w, cap);
                    Assert.True(o == BiharmonicMeshDeformer.QrOutcome.ResourceLimit, $"{c.name} cap {cap} of {total}: {o}");
                    Assert.True(w > cap, $"{c.name} cap {cap}: aborted with charge {w} that is not above the budget");
                }
            }
        }
    }
}

