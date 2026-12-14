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
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, res.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.FastCholesky, deformer.LastSolvePath);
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
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, res.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.None, deformer.LastSolvePath);
        }

        [Theory]
        [InlineData(1e-8)]
        [InlineData(1e-14)]
        public void ExtremeSliverAndSubEpsilonTolerance_RouteThroughEscalatedSchur(double eps)
        {
            const int nx = 4, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, eps);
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
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, dTrans.Compute(transHandles).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, dTrans.LastSolvePath);

            var dBend = new BiharmonicMeshDeformer(mesh);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, dBend.Compute(bendHandles).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, dBend.LastSolvePath);

            DMesh3 tightMesh = BuildSliverStripGrid(4, 1.0, 1e-4);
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
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, tightDeformer.Compute(tightHandles).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, tightDeformer.LastSolvePath);
        }

        [Fact]
        public void LargeHandleAndExtremeSliver_RouteThroughEscalatedSparseQR()
        {
            const int nx = 36, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, 1e-8);
            double diag = mesh.GetBounds().Diagonal.Length;
            Vector3d shift = new Vector3d(0.15 * diag, -0.05 * diag, 0.2 * diag);
            var h = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                h[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0)) + shift;
                h[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + shift;
            }
            var d = new BiharmonicMeshDeformer(mesh);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, d.Compute(h).Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, d.LastSolvePath);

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
                    Assert.Equal(BiharmonicMeshDeformer.Status.Success, defT.Compute(hs).Status);
                    Assert.Equal(spec.expected, defT.LastSolvePath);
                }
            }
        }

        [Fact]
        public void TinySubregion_RoutesThroughExpectedEscalatedPaths()
        {
            foreach (int nx in new[] { 4, 36 }) {
                const int ny = 4;
                double totalW = 1e-144, dySliver = 1e-151, totalH = 1e-144;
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
                Assert.Equal(BiharmonicMeshDeformer.Status.Success, d.Compute(h).Status);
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
            DMesh3 mesh = BuildSliverStripGrid(4, 1.0, 1e-4);
            double diag = mesh.GetBounds().Diagonal.Length;
            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= 4; ++i) {
                handles[Vid(4, i, 0)] = mesh.GetVertex(Vid(4, i, 0));
                handles[Vid(4, i, 4)] = mesh.GetVertex(Vid(4, i, 4)) + new Vector3d(0, 0, 0.1 * diag);
            }

            var dTight = new BiharmonicMeshDeformer(mesh);
            dTight.Options.RelativeTolerance = 5e-16;
            var resTight = dTight.Compute(handles);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSchur, dTight.LastSolvePath);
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
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0 / nx, 1e-28, outerY: 0.5);
            var hBend = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                hBend[Vid(ny, i, 0)] = mesh.GetVertex(Vid(ny, i, 0));
                hBend[Vid(ny, i, ny)] = mesh.GetVertex(Vid(ny, i, ny)) + new Vector3d(0, 0, 0.1);
            }
            var dBend = new BiharmonicMeshDeformer(mesh);
            var res = dBend.Compute(hBend);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, res.Status);
            Assert.Equal(BiharmonicMeshDeformer.SolvePath.EscalatedSparseQR, dBend.LastSolvePath);
        }
    }
}
