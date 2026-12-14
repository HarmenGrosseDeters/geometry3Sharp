using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    public class BiharmonicDefectTriageTests
    {
        static void AssertBitEqual(double expected, double actual)
        {
            Assert.Equal(
                BitConverter.DoubleToInt64Bits(expected),
                BitConverter.DoubleToInt64Bits(actual));
        }

        static void AssertBitEqual(Vector3d expected, Vector3d actual)
        {
            AssertBitEqual(expected.x, actual.x);
            AssertBitEqual(expected.y, actual.y);
            AssertBitEqual(expected.z, actual.z);
        }

        static double MeshDiag(DMesh3 mesh)
        {
            AxisAlignedBox3d b = mesh.GetBounds();
            return b.Diagonal.Length;
        }

        static int Vid(int ny, int i, int j) => i * (ny + 1) + j;

        // Planar triangulated grid with uniform right-isosceles diagonals.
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

        static double[] UniformAxis(int n, double step = 1.0)
        {
            var a = new double[n + 1];
            for (int i = 0; i <= n; ++i) a[i] = i * step;
            return a;
        }

        static DMesh3 BuildSliverStripGrid(int nx, double dx, double eps, double outerY = 2.0)
        {
            double[] xs = UniformAxis(nx, dx);
            double[] ys = new[] { 0.0, eps, 2.0 * eps, outerY, 2.0 * outerY };
            return nx % 2 == 0 ? BuildSymmetricGrid(xs, ys) : BuildGrid(xs, ys);
        }

        static DMesh3 BuildInteriorSliverGrid(int nx, double dx, double eps, double outerY = 2.0)
        {
            double[] xs = UniformAxis(nx, dx);
            double[] ys = new[] { 0.0, outerY, outerY + eps, outerY + 2.0 * eps, 2.0 * outerY };
            return nx % 2 == 0 ? BuildSymmetricGrid(xs, ys) : BuildGrid(xs, ys);
        }

        static double MaxTranslationError(DMesh3 source, DMesh3 result, Vector3d shift)
        {
            double maxErr = 0;
            foreach (int v in source.VertexIndices()) {
                double err = (result.GetVertex(v) - (source.GetVertex(v) + shift)).Length;
                maxErr = Math.Max(maxErr, err);
            }
            return maxErr;
        }

        static void AssertValidDeformedMesh(DMesh3 input, BiharmonicMeshDeformer.ResultInfo result,
            IReadOnlyDictionary<int, Vector3d> handles, double maxResidual = 1e-8, bool allowNonManifoldVertices = false)
        {
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, result.Status);
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity(bAllowNonManifoldVertices: allowNonManifoldVertices));
            Assert.True(Invariance.AllFinite(result.Mesh));
            Assert.True(MathUtil.IsFinite(result.Residual) && result.Residual <= maxResidual,
                $"Unexpected deformer residual {result.Residual:E3} (limit {maxResidual:E3})");
            if (input.IsClosed()) Assert.True(result.Mesh.IsClosed());
            Assert.Equal(input.VertexCount, result.Mesh.VertexCount);
            Assert.Equal(input.TriangleCount, result.Mesh.TriangleCount);
            foreach (var h in handles)
                AssertBitEqual(h.Value, result.Mesh.GetVertex(h.Key));
        }

        static void AssertBendSymmetryAndBound(DMesh3 rest, DMesh3 deformed, int nx, int ny, double diag, double maxDispMultiple = 2.0)
        {
            double maxDisp = 0.0;
            double maxSymErr = 0.0;
            for (int i = 0; i <= nx; ++i) {
                for (int j = 0; j <= ny; ++j) {
                    int vL = Vid(ny, i, j);
                    int vR = Vid(ny, nx - i, j);
                    Vector3d uL = deformed.GetVertex(vL) - rest.GetVertex(vL);
                    Vector3d uR = deformed.GetVertex(vR) - rest.GetVertex(vR);
                    maxDisp = Math.Max(maxDisp, uL.Length);
                    maxSymErr = Math.Max(maxSymErr, (uL - uR).Length);
                }
            }
            Assert.True(maxDisp < maxDispMultiple * diag, $"Bounded bend displacement violated: {maxDisp:E3} vs {maxDispMultiple * diag:E3}");
            Assert.True(maxSymErr < 1e-7 * diag, $"Mirror symmetry violated on bend: {maxSymErr:E3} vs {(1e-7 * diag):E3}");
        }

        [Fact]
        public void AnalyticCanary_ParaboloidOnUniformGrid_ReproducedToMachinePrecision()
        {
            // u(x,y) = (0, 0, c * ((x - cx)^2 + (y - cy)^2)) has Delta u = 4c != 0 and Delta^2 u = 0.
            // With uniform right-isosceles grid and outer two boundary rings clamped, discrete L^T M^-1 L u = 0 identically.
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

            var res = new BiharmonicMeshDeformer(mesh).Compute(handles);
            AssertValidDeformedMesh(mesh, res, handles);

            double maxZErr = 0, maxXYErr = 0;
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p0 = mesh.GetVertex(v);
                Vector3d p1 = res.Mesh.GetVertex(v);
                maxZErr = Math.Max(maxZErr, Math.Abs(p1.z - zExact(p0.x, p0.y)));
                maxXYErr = Math.Max(maxXYErr, Math.Max(Math.Abs(p1.x - p0.x), Math.Abs(p1.y - p0.y)));
            }
            Assert.True(maxZErr < 1e-12, $"Paraboloid biharmonic canary Z error {maxZErr:E3}");
            Assert.True(maxXYErr < 1e-12, $"Paraboloid biharmonic canary XY drift {maxXYErr:E3}");
        }

        [Theory]
        [InlineData(1e-5)]
        [InlineData(1e-6)]
        [InlineData(1e-7)]
        public void SliverMesh_TranslationReproducedWithoutSilentError(double eps)
        {
            // Reproduces #2656: master returns Status.Success with large translation error on eps ~ 1e-5..1e-7 slivers.
            const int nx = 4, ny = 4;
            DMesh3[] variants = { BuildInteriorSliverGrid(nx, 1.0, eps), BuildSliverStripGrid(nx, 1.0, eps) };
            for (int vi = 0; vi < variants.Length; ++vi) {
                DMesh3 mesh = variants[vi];
                double diag = MeshDiag(mesh);
                Vector3d shift = new Vector3d(0.2 * diag, -0.15 * diag, 0.3 * diag);

                var transHandles = new Dictionary<int, Vector3d>();
                var bendHandles = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= nx; ++i) {
                    int v0 = Vid(ny, i, 0);
                    int vN = Vid(ny, i, ny);
                    transHandles[v0] = mesh.GetVertex(v0) + shift;
                    transHandles[vN] = mesh.GetVertex(vN) + shift;
                    bendHandles[v0] = mesh.GetVertex(v0);
                    bendHandles[vN] = mesh.GetVertex(vN) + 0.1 * shift;
                }

                var resTrans = new BiharmonicMeshDeformer(mesh).Compute(transHandles);
                AssertValidDeformedMesh(mesh, resTrans, transHandles);
                double tErr = MaxTranslationError(mesh, resTrans.Mesh, shift) / diag;
                Assert.True(tErr < 1e-8, $"variant={vi} translation error on eps={eps:E0} sliver was {tErr:E3} * diag");

                var resBend = new BiharmonicMeshDeformer(mesh).Compute(bendHandles);
                AssertValidDeformedMesh(mesh, resBend, bendHandles);
                AssertBendSymmetryAndBound(mesh, resBend.Mesh, nx, ny, diag);
            }
        }

        [Theory]
        [InlineData(1e-8)]
        [InlineData(1e-10)]
        [InlineData(1e-12)]
        [InlineData(1e-14)]
        public void ExtremeSliverMesh_PreviouslyLinearSolveFailed_NowSucceeds(double eps)
        {
            // Reproduces #2656 LinearSolveFailed: Q = L^T M^-1 L loses all digits (or overflows double),
            // whereas un-squared Schur(L_ff) with DD row sums and refinement recovers full accuracy.
            const int nx = 4, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, eps);
            double diag = MeshDiag(mesh);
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

            var resTrans = new BiharmonicMeshDeformer(mesh).Compute(transHandles);
            AssertValidDeformedMesh(mesh, resTrans, transHandles);
            double tErr = MaxTranslationError(mesh, resTrans.Mesh, shift) / diag;
            Assert.True(tErr < 1e-9, $"Translation error on eps={eps:E0} extreme sliver was {tErr:E3} * diag");

            var resBend = new BiharmonicMeshDeformer(mesh).Compute(bendHandles);
            AssertValidDeformedMesh(mesh, resBend, bendHandles);
            AssertBendSymmetryAndBound(mesh, resBend.Mesh, nx, ny, diag);
        }

        [Fact]
        public void LargeHandleCountSliverMesh_EscalatesToSparseQRAndSucceeds()
        {
            // nc = 74 handles (> MaxSchurHandles = 64) forces escalation past Schur to TrySolveComponentSparseQR.
            const int nx = 36, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, 1e-8);
            double diag = MeshDiag(mesh);
            Vector3d shift = new Vector3d(0.15 * diag, -0.05 * diag, 0.2 * diag);

            var transHandles = new Dictionary<int, Vector3d>();
            var bendHandles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                transHandles[v0] = mesh.GetVertex(v0) + shift;
                transHandles[vN] = mesh.GetVertex(vN) + shift;
                bendHandles[v0] = mesh.GetVertex(v0);
                bendHandles[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0.05 * diag, 0.1 * diag);
            }
            Assert.Equal(74, transHandles.Count);

            var resTrans = new BiharmonicMeshDeformer(mesh).Compute(transHandles);
            AssertValidDeformedMesh(mesh, resTrans, transHandles);
            double tErr = MaxTranslationError(mesh, resTrans.Mesh, shift) / diag;
            Assert.True(tErr < 1e-8, $"SparseQR nc=74 translation error was {tErr:E3} * diag");

            var resBend = new BiharmonicMeshDeformer(mesh).Compute(bendHandles);
            AssertValidDeformedMesh(mesh, resBend, bendHandles);
            AssertBendSymmetryAndBound(mesh, resBend.Mesh, nx, ny, diag);
        }

        [Theory]
        [InlineData(1e-16)]
        [InlineData(1e-17)]
        public void UnsolvableExtremeSliver_NeverReturnsSilentBadSuccess(double eps)
        {
            const int nx = 4, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, eps);
            double diag = MeshDiag(mesh);
            Vector3d shift = new Vector3d(0.3 * diag, -0.2 * diag, 0.1 * diag);

            var handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                handles[v0] = mesh.GetVertex(v0) + shift;
                handles[vN] = mesh.GetVertex(vN) + shift;
            }

            var res = new BiharmonicMeshDeformer(mesh).Compute(handles);
            if (res.Status == BiharmonicMeshDeformer.Status.Success) {
                AssertValidDeformedMesh(mesh, res, handles);
                double tErr = MaxTranslationError(mesh, res.Mesh, shift) / diag;
                Assert.True(tErr < 1e-6, $"Returned Success on eps={eps:E0} with silent error {tErr:E3} * diag");
            } else {
                Assert.True(
                    res.Status == BiharmonicMeshDeformer.Status.LinearSolveFailed ||
                    res.Status == BiharmonicMeshDeformer.Status.NumericalRange ||
                    res.Status == BiharmonicMeshDeformer.Status.DegenerateTriangle,
                    $"Unexpected refusal status {res.Status}");
                Assert.Null(res.Mesh);
            }
        }

        [Fact]
        public void MultiComponentMixedConditioning_CleanAndSliverComponentsIndependent()
        {
            // Component A: well-conditioned grid (translated).
            // Component B: eps=1e-9 sliver grid (bent + escalated).
            // Component C: stationary anchored component (motionScale == 0).
            // Isolated vertex: fixed single vertex with no incident triangles (rowsDD[v].Count == 0).
            DMesh3 mesh = BuildGrid(UniformAxis(3), UniformAxis(3));
            var compAVerts = new List<int>(mesh.VertexIndices());

            DMesh3 sliver = BuildSliverStripGrid(4, 1.0, 1e-9);
            var compBVerts = new List<int>();
            var bMap = new Dictionary<int, int>();
            foreach (int v in sliver.VertexIndices()) {
                int nv = mesh.AppendVertex(sliver.GetVertex(v) + new Vector3d(10, 0, 0));
                bMap[v] = nv;
                compBVerts.Add(nv);
            }
            foreach (int t in sliver.TriangleIndices()) {
                Index3i tri = sliver.GetTriangle(t);
                mesh.AppendTriangle(bMap[tri.a], bMap[tri.b], bMap[tri.c]);
            }

            DMesh3 still = BuildGrid(UniformAxis(2), UniformAxis(2));
            var compCVerts = new List<int>();
            var cMap = new Dictionary<int, int>();
            foreach (int v in still.VertexIndices()) {
                int nv = mesh.AppendVertex(still.GetVertex(v) + new Vector3d(-10, 0, 0));
                cMap[v] = nv;
                compCVerts.Add(nv);
            }
            foreach (int t in still.TriangleIndices()) {
                Index3i tri = still.GetTriangle(t);
                mesh.AppendTriangle(cMap[tri.a], cMap[tri.b], cMap[tri.c]);
            }

            int iso = mesh.AppendVertex(new Vector3d(0, -10, 0));

            var handles = new Dictionary<int, Vector3d>();
            Vector3d shiftA = new Vector3d(0.5, 0.25, -0.5);
            foreach (int v in compAVerts) {
                Vector3d p = mesh.GetVertex(v);
                if (p.y == 0 || p.y == 3) handles[v] = p + shiftA;
            }
            Vector3d shiftB = new Vector3d(-0.3, 0.4, 0.2);
            for (int i = 0; i <= 4; ++i) {
                int v0 = bMap[Vid(4, i, 0)];
                int vN = bMap[Vid(4, i, 4)];
                handles[v0] = mesh.GetVertex(v0) + shiftB;
                handles[vN] = mesh.GetVertex(vN) + shiftB;
            }
            handles[cMap[0]] = mesh.GetVertex(cMap[0]);
            handles[iso] = mesh.GetVertex(iso);

            var res = new BiharmonicMeshDeformer(mesh).Compute(handles);
            AssertValidDeformedMesh(mesh, res, handles);

            double maxErrA = 0, maxErrB = 0, maxErrC = 0;
            foreach (int v in compAVerts)
                maxErrA = Math.Max(maxErrA, (res.Mesh.GetVertex(v) - (mesh.GetVertex(v) + shiftA)).Length);
            foreach (int v in compBVerts)
                maxErrB = Math.Max(maxErrB, (res.Mesh.GetVertex(v) - (mesh.GetVertex(v) + shiftB)).Length);
            foreach (int v in compCVerts)
                maxErrC = Math.Max(maxErrC, (res.Mesh.GetVertex(v) - mesh.GetVertex(v)).Length);

            Assert.True(maxErrA < 1e-12, $"Clean component A drifted by {maxErrA:E3}");
            Assert.True(maxErrB < 1e-10, $"Sliver component B error was {maxErrB:E3}");
            Assert.True(maxErrC < 1e-13, $"Stationary component C drifted by {maxErrC:E3}");
            AssertBitEqual(mesh.GetVertex(iso), res.Mesh.GetVertex(iso));
        }

        [Fact]
        public void EscalatedPaths_SimilarityAll_BitIdenticalReuseAndDeterminism()
        {
            // Scale x=25, y=5e-4, outerY=100 keeps min triangle height 5e-4 well above RotatedUtmMillimetre ULP (~1e-9),
            // while cotangent ratio (25/5e-4)^2 / (5e-4) triggers escalation to both Schur (nc<=64) and SparseQR (nc=72).
            RunEscalationInvarianceCase(nx: 4, eps: 5e-4, label: "Schur");
            RunEscalationInvarianceCase(nx: 35, eps: 5e-4, label: "SparseQR");
        }

        static void RunEscalationInvarianceCase(int nx, double eps, string label)
        {
            const int ny = 4;
            DMesh3 mesh = BuildInteriorSliverGrid(nx, 25.0, eps, 100.0);
            double diag = MeshDiag(mesh);
            Vector3d shiftA = new Vector3d(15.0, -8.0, 20.0);
            Vector3d shiftB = new Vector3d(-5.0, 12.0, -10.0);

            Dictionary<int, Vector3d> MakeHandles(DMesh3 targetMesh, Vector3d shift)
            {
                var dict = new Dictionary<int, Vector3d>();
                for (int i = 0; i <= nx; ++i) {
                    int v0 = Vid(ny, i, 0);
                    int vN = Vid(ny, i, ny);
                    dict[v0] = targetMesh.GetVertex(v0) + shift;
                    dict[vN] = targetMesh.GetVertex(vN) + shift;
                }
                return dict;
            }

            var hA = MakeHandles(mesh, shiftA);
            var hB = MakeHandles(mesh, shiftB);

            // Determinism + Reuse
            var deformer1 = new BiharmonicMeshDeformer(mesh);
            var rA1 = deformer1.Compute(hA);
            var rB = deformer1.Compute(hB);
            var rA2 = deformer1.Compute(hA);
            var rFresh = new BiharmonicMeshDeformer(mesh).Compute(hA);

            AssertValidDeformedMesh(mesh, rA1, hA);
            AssertValidDeformedMesh(mesh, rB, hB);
            AssertValidDeformedMesh(mesh, rA2, hA);
            AssertValidDeformedMesh(mesh, rFresh, hA);

            foreach (int v in mesh.VertexIndices()) {
                AssertBitEqual(rA1.Mesh.GetVertex(v), rA2.Mesh.GetVertex(v));
                AssertBitEqual(rA1.Mesh.GetVertex(v), rFresh.Mesh.GetVertex(v));
            }
            Assert.True(MaxTranslationError(mesh, rA1.Mesh, shiftA) / diag < 1e-10, $"{label} ref trans err");

            // Similarity.All()
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mT = Invariance.Transformed(mesh, s);
                Vector3d shiftT = s.Scale * s.ApplyDirection(shiftA);
                var hT = MakeHandles(mT, shiftT);
                var rT = new BiharmonicMeshDeformer(mT).Compute(hT);
                AssertValidDeformedMesh(mT, rT, hT);

                double mappedBackErr = MaxTranslationError(mesh, Invariance.MappedBack(rT.Mesh, s), shiftA) / diag;
                if (s.IsExact) {
                    foreach (int v in mesh.VertexIndices()) {
                        Vector3d back = s.Inverse(rT.Mesh.GetVertex(v));
                        AssertBitEqual(rA1.Mesh.GetVertex(v), back);
                    }
                } else {
                    Assert.True(mappedBackErr < 1e-4, $"{label} {s.Name} mappedBackErr={mappedBackErr:E3}");
                }
            }
        }

        [Fact]
        public void HandleRowCancellation_RequiresConstantProbeEscalation()
        {
            // Handle-only sliver triangle (h0, h1, h_sliver) appended before the regular patch inflates
            // rows[h0][h0] ~ 1/eps before adding O(1) weights to free vertex v0, breaking double row sums on
            // the handle row. Coupling the patch to a distant well-conditioned handle moved by 1.0 while
            // sliver handles shift by alpha = 1e-6 keeps stepErr (~3e-11) below 1e-8, so only ConstantProbeError
            // detects the forward cancellation error and escalates to preserve linear superposition.
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.3, 0.7, 0));     // 0: free interior vertex
            mesh.AppendVertex(new Vector3d(0.0, 0.0, 0));     // 1: h0
            mesh.AppendVertex(new Vector3d(1.0, 0.0, 0));     // 2: h1
            mesh.AppendVertex(new Vector3d(1.0, 1.0, 0));     // 3: h2
            mesh.AppendVertex(new Vector3d(0.0, 1.0, 0));     // 4: h3
            mesh.AppendVertex(new Vector3d(0.5, -1e-12, 0));  // 5: h_sliver
            mesh.AppendVertex(new Vector3d(2.0, 0.5, 0));     // 6: h_far
            mesh.AppendTriangle(1, 5, 2);
            mesh.AppendTriangle(0, 1, 2);
            mesh.AppendTriangle(0, 2, 3);
            mesh.AppendTriangle(0, 3, 4);
            mesh.AppendTriangle(0, 4, 1);
            mesh.AppendTriangle(2, 6, 3);

            const double alpha = 1e-6;
            Vector3d unitZ = new Vector3d(0.0, 0.0, 1.0);
            var hA = new Dictionary<int, Vector3d>();
            var hB = new Dictionary<int, Vector3d>();
            var hSum = new Dictionary<int, Vector3d>();
            for (int i = 1; i <= 6; ++i) {
                Vector3d p = mesh.GetVertex(i);
                Vector3d aMove = (i == 6) ? unitZ : Vector3d.Zero;
                hA[i] = p + aMove;
                hB[i] = p + unitZ;
                hSum[i] = p + aMove + alpha * unitZ;
            }

            var rA = new BiharmonicMeshDeformer(mesh).Compute(hA);
            var rB = new BiharmonicMeshDeformer(mesh).Compute(hB);
            var rSum = new BiharmonicMeshDeformer(mesh).Compute(hSum);
            AssertValidDeformedMesh(mesh, rA, hA);
            AssertValidDeformedMesh(mesh, rB, hB);
            AssertValidDeformedMesh(mesh, rSum, hSum);

            double tErrB = MaxTranslationError(mesh, rB.Mesh, unitZ);
            Assert.True(tErrB < 1e-10, $"Translation drift on handle-row cancellation fan was {tErrB:E3}");
            double linErr = ((rSum.Mesh.GetVertex(0) - rA.Mesh.GetVertex(0)) / alpha - (rB.Mesh.GetVertex(0) - mesh.GetVertex(0))).Length;
            Assert.True(linErr < 1e-7, $"Superposition drift under ConstantProbeError bypass was {linErr:E3}");
        }

        [Theory]
        [InlineData(4, 50)]
        [InlineData(4, 52)]
        [InlineData(35, 48)]
        [InlineData(35, 50)]
        public void ExtremeInteriorSliver_UnsolvableConditioning_NeverReturnsSilentBadSuccess(int nx, int negPow2)
        {
            const int ny = 4;
            double eps = Math.Pow(2.0, -negPow2);
            DMesh3 mesh = BuildInteriorSliverGrid(nx, 1.0 / nx, eps, outerY: 0.5);
            double diag = MeshDiag(mesh);
            Vector3d shift = new Vector3d(0.0, 0.0, 0.25);

            var hTrans = new Dictionary<int, Vector3d>();
            var hBend = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                hTrans[v0] = mesh.GetVertex(v0) + shift;
                hTrans[vN] = mesh.GetVertex(vN) + shift;
                hBend[v0] = mesh.GetVertex(v0);
                hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * diag);
            }

            var rTrans = new BiharmonicMeshDeformer(mesh).Compute(hTrans);
            if (rTrans.Status == BiharmonicMeshDeformer.Status.Success) {
                AssertValidDeformedMesh(mesh, rTrans, hTrans);
                double tErr = MaxTranslationError(mesh, rTrans.Mesh, shift) / diag;
                Assert.True(tErr < 1e-6, $"Returned Success on interior eps=2^-{negPow2} with silent error {tErr:E3}");
            } else {
                Assert.Equal(BiharmonicMeshDeformer.Status.LinearSolveFailed, rTrans.Status);
                Assert.Null(rTrans.Mesh);
            }

            var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
            if (rBend.Status == BiharmonicMeshDeformer.Status.Success) {
                AssertValidDeformedMesh(mesh, rBend, hBend);
            } else {
                Assert.Equal(BiharmonicMeshDeformer.Status.LinearSolveFailed, rBend.Status);
                Assert.Null(rBend.Mesh);
            }
        }

        [Fact]
        public void SparseQR_ExtremeSliverBend_SucceedsWithDiagonalEquilibration()
        {
            const int nx = 36, ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0 / nx, 1e-28, outerY: 0.5);
            var hTrans = new Dictionary<int, Vector3d>();
            var hBend = new Dictionary<int, Vector3d>();
            Vector3d shift = new Vector3d(0.0, 0.0, 0.25);
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                hTrans[v0] = mesh.GetVertex(v0) + shift;
                hTrans[vN] = mesh.GetVertex(vN) + shift;
                hBend[v0] = mesh.GetVertex(v0);
                hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1);
            }
            var rTrans = new BiharmonicMeshDeformer(mesh).Compute(hTrans);
            AssertValidDeformedMesh(mesh, rTrans, hTrans);
            double tErr = MaxTranslationError(mesh, rTrans.Mesh, shift);
            Assert.True(tErr < 1e-8, $"SparseQR eps=1e-28 translation error was {tErr:E3}");

            var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
            AssertValidDeformedMesh(mesh, rBend, hBend);
            AssertBendSymmetryAndBound(mesh, rBend.Mesh, nx, ny, MeshDiag(mesh));
        }

        [Fact]
        public void SparseQR_TinySubregionWithFarHandle_NeedsPow2ScaleEquilibration()
        {
            // A normalized 1.0 component with a tiny 1e-144 sub-grid attached to a far anchor
            // produces |M^{-1/2} L| ~ 1e156 whose unscaled CSNE products exceed double.MaxValue (~1.8e308).
            // Pow2Scale brings the column norms back into IEEE range without changing 2^k bit identity.
            const int nx = 35, ny = 4;
            double totalW = 1e-144, dySliver = 1e-152, totalH = 1e-144;
            double dx = totalW / nx;
            var xs = UniformAxis(nx, dx);
            double[] ys = { 0.0, dySliver, 2.0 * dySliver, 0.5 * totalH, totalH };
            DMesh3 mesh = BuildGrid(xs, ys);
            int v00 = Vid(ny, 0, 0), v10 = Vid(ny, 1, 0);
            int farHandle = mesh.AppendVertex(new Vector3d(0.5 * dx, -1.0, 0.0));
            mesh.AppendTriangle(v10, v00, farHandle);

            var hBend = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                hBend[v0] = mesh.GetVertex(v0);
                hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, i == 17 ? 0.1 : 0.0);
            }
            hBend[farHandle] = mesh.GetVertex(farHandle);

            var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
            AssertValidDeformedMesh(mesh, rBend, hBend);

            var hFar = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                if (i != 1) hFar[v0] = mesh.GetVertex(v0);
                hFar[vN] = mesh.GetVertex(vN);
            }
            hFar[farHandle] = mesh.GetVertex(farHandle) + new Vector3d(0, 0, 1.0);
            var rFar = new BiharmonicMeshDeformer(mesh).Compute(hFar);
            AssertValidDeformedMesh(mesh, rFar, hFar);
        }

        [Fact]
        public void StationarityScaled_OverflowingWeights_DetectsZeroAndCorruptSolutions()
        {
            var rows = new Dictionary<int, double>[4];
            for (int i = 0; i < 4; ++i) rows[i] = new Dictionary<int, double>();
            rows[0][0] = 1e10; rows[0][1] = -1e10; rows[1][0] = -1e10; rows[1][1] = 1e10;
            rows[2][2] = 1.0; rows[2][3] = -1.0; rows[3][2] = -1.0; rows[3][3] = 1.0;
            var mass = new[] { 1e-300, 1e-300, 1.0, 1.0 };
            var free = new[] { -1, 0, -1, 1 };
            var u = new[] { Vector3d.Zero, new Vector3d(0.5, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 0, 0) };
            Assert.True(BiharmonicMeshDeformer.Stationarity(rows, mass, free, u) > 0.1);
            u[1] = Vector3d.Zero;
            Assert.Equal(0.0, BiharmonicMeshDeformer.Stationarity(rows, mass, free, u));

            foreach (int nx in new[] { 4, 36 }) {
                const int ny = 4;
                double totalW = 1e-144, dySliver = 1e-151, totalH = 1e-144;
                double[] xs = UniformAxis(nx, totalW / nx);
                double[] ys = { 0.0, dySliver, 2.0 * dySliver, 0.5 * totalH, totalH };
                DMesh3 mesh = BuildSymmetricGrid(xs, ys);
                int v00 = Vid(ny, 0, 0);
                int anchor0 = mesh.AppendVertex(new Vector3d(0.0, -1.0, 0.0));
                int anchor1 = mesh.AppendVertex(new Vector3d(1.0, -1.0, 0.0));
                mesh.AppendTriangle(anchor0, anchor1, v00);

                Vector3d shift = new Vector3d(0.0, 0.0, 0.25);
                var hTrans = new Dictionary<int, Vector3d> {
                    [anchor0] = mesh.GetVertex(anchor0) + shift,
                    [anchor1] = mesh.GetVertex(anchor1) + shift,
                };
                var hBend = new Dictionary<int, Vector3d> {
                    [anchor0] = mesh.GetVertex(anchor0),
                    [anchor1] = mesh.GetVertex(anchor1),
                };
                for (int i = 0; i <= nx; ++i) {
                    int v0 = Vid(ny, i, 0);
                    int vN = Vid(ny, i, ny);
                    hTrans[v0] = mesh.GetVertex(v0) + shift;
                    hTrans[vN] = mesh.GetVertex(vN) + shift;
                    hBend[v0] = mesh.GetVertex(v0);
                    hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * totalH);
                }

                var rTrans = new BiharmonicMeshDeformer(mesh).Compute(hTrans);
                AssertValidDeformedMesh(mesh, rTrans, hTrans, allowNonManifoldVertices: true);
                Assert.True(MaxTranslationError(mesh, rTrans.Mesh, shift) < 1e-8);

                var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
                AssertValidDeformedMesh(mesh, rBend, hBend, allowNonManifoldVertices: true);
            }
        }

        [Theory]
        [InlineData(4, 1e-35)]
        [InlineData(4, 1e-103)]
        [InlineData(35, 1e-103)]
        public void ExtremeSliver_BeyondDoubleDoubleConditioning_NeverReturnsSilentBadSuccess(int nx, double eps)
        {
            const int ny = 4;
            DMesh3 mesh = BuildSliverStripGrid(nx, 1.0, eps);
            double diag = MeshDiag(mesh);
            Vector3d shift = new Vector3d(0.0, 0.0, 0.25 * diag);

            var hTrans = new Dictionary<int, Vector3d>();
            var hBend = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                hTrans[v0] = mesh.GetVertex(v0) + shift;
                hTrans[vN] = mesh.GetVertex(vN) + shift;
                hBend[v0] = mesh.GetVertex(v0);
                hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * diag);
            }

            var rTrans = new BiharmonicMeshDeformer(mesh).Compute(hTrans);
            if (rTrans.Status == BiharmonicMeshDeformer.Status.Success) {
                AssertValidDeformedMesh(mesh, rTrans, hTrans);
                double tErr = MaxTranslationError(mesh, rTrans.Mesh, shift) / diag;
                Assert.True(tErr < 1e-6, $"Returned Success on nx={nx}, eps={eps:E0} with silent error {tErr:E3}");
            } else {
                Assert.True(
                    rTrans.Status == BiharmonicMeshDeformer.Status.LinearSolveFailed ||
                    rTrans.Status == BiharmonicMeshDeformer.Status.NumericalRange,
                    $"Unexpected refusal status {rTrans.Status}");
                Assert.Null(rTrans.Mesh);
            }

            var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
            if (rBend.Status == BiharmonicMeshDeformer.Status.Success) {
                AssertValidDeformedMesh(mesh, rBend, hBend);
            } else {
                Assert.True(
                    rBend.Status == BiharmonicMeshDeformer.Status.LinearSolveFailed ||
                    rBend.Status == BiharmonicMeshDeformer.Status.NumericalRange,
                    $"Unexpected refusal status {rBend.Status}");
                Assert.Null(rBend.Mesh);
            }
        }

        [Fact]
        public void SubMachineEpsilonTolerance_EscalatesWhenFastResidualExceedsFloor()
        {
            DMesh3 tightMesh = BuildSliverStripGrid(4, 1.0, 1e-4);
            double tightDiag = MeshDiag(tightMesh);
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
            AssertValidDeformedMesh(tightMesh, rTight, tightHandles, maxResidual: 1e-15);
            AssertBendSymmetryAndBound(tightMesh, rTight.Mesh, 4, 4, tightDiag);
        }

        [Fact]
        public void NonConstantSliverCancellation_RequiresRefinementStepError()
        {
            // Symmetric 9-vertex patch with opposing handle-only sliver pairs (eps = 2^-44):
            // constant translation handles cancel identically on Q (transErr == 0) and
            // Stationarity <= 2e-16, while non-constant sliver handle motions (+0.7 / -0.7)
            // swamp double RHS summation so vertex 4 drifts by ~3.9e-5 unless RefinementStepError triggers.
            double eps = Math.Pow(2.0, -44);
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));       // 0: handle bottom-left
            mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));       // 1: handle bottom-right
            mesh.AppendVertex(new Vector3d(1.0, 1.0, 0.0));       // 2: handle top-right
            mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));       // 3: handle top-left
            mesh.AppendVertex(new Vector3d(0.5, 0.5, 0.0));       // 4: free interior center
            mesh.AppendVertex(new Vector3d(0.5, -eps, 0.0));      // 5: handle bottom sliver
            mesh.AppendVertex(new Vector3d(0.5, 1.0 + eps, 0.0)); // 6: handle top sliver
            mesh.AppendVertex(new Vector3d(2.0, 0.5, 0.0));       // 7: handle right symmetry cap
            mesh.AppendVertex(new Vector3d(-1.0, 0.5, 0.0));      // 8: handle left symmetry cap
            mesh.AppendTriangle(4, 0, 1);
            mesh.AppendTriangle(4, 1, 2);
            mesh.AppendTriangle(4, 2, 3);
            mesh.AppendTriangle(4, 3, 0);
            mesh.AppendTriangle(0, 5, 1);
            mesh.AppendTriangle(2, 6, 3);
            mesh.AppendTriangle(1, 7, 2);
            mesh.AppendTriangle(3, 8, 0);

            var handles = new Dictionary<int, Vector3d>();
            foreach (int h in new[] { 0, 1, 2, 3, 7, 8 })
                handles[h] = mesh.GetVertex(h) + new Vector3d(0.0, 0.0, 0.3);
            handles[5] = mesh.GetVertex(5) + new Vector3d(0.0, 0.0, 1.0);
            handles[6] = mesh.GetVertex(6) + new Vector3d(0.0, 0.0, -0.4);

            var res = new BiharmonicMeshDeformer(mesh).Compute(handles);
            AssertValidDeformedMesh(mesh, res, handles);
            double zErr = Math.Abs(res.Mesh.GetVertex(4).z - 0.3);
            Assert.True(zErr < 1e-12, $"Non-constant sliver cancellation drifted center z by {zErr:E3}");
        }

        [Fact]
        public void MildInteriorSliverGrid_RefinesAccurately()
        {
            const int nx = 60, ny = 32, mid = 16;
            const double eps = 1e-4;
            var mesh = new DMesh3();
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j)
                    mesh.AppendVertex(new Vector3d((double)i, j <= mid ? (double)j : (j == mid + 1 ? mid + eps : (double)(j - 1)), 0.0));
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    int v00 = Vid(ny, i, j);
                    int v10 = Vid(ny, i + 1, j);
                    int v01 = v00 + 1;
                    int v11 = v10 + 1;
                    mesh.AppendTriangle(v00, v10, v01);
                    mesh.AppendTriangle(v10, v11, v01);
                }
            }

            double diag = MeshDiag(mesh);
            Vector3d shift = new Vector3d(0.1 * diag, -0.05 * diag, 0.2 * diag);
            var hTrans = new Dictionary<int, Vector3d>();
            var hBend = new Dictionary<int, Vector3d>();
            for (int i = 0; i <= nx; ++i) {
                int v0 = Vid(ny, i, 0);
                int vN = Vid(ny, i, ny);
                hTrans[v0] = mesh.GetVertex(v0) + shift;
                hTrans[vN] = mesh.GetVertex(vN) + shift;
                hBend[v0] = mesh.GetVertex(v0);
                hBend[vN] = mesh.GetVertex(vN) + new Vector3d(0, 0, 0.1 * diag);
            }

            var rTrans = new BiharmonicMeshDeformer(mesh).Compute(hTrans);
            AssertValidDeformedMesh(mesh, rTrans, hTrans);
            double tErr = MaxTranslationError(mesh, rTrans.Mesh, shift) / diag;
            Assert.True(tErr < 1e-10, $"60x32 mild interior sliver translation error was {tErr:E3} * diag");

            var rBend = new BiharmonicMeshDeformer(mesh).Compute(hBend);
            AssertValidDeformedMesh(mesh, rBend, hBend);
        }
    }
}
