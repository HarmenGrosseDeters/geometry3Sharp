using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, fallback, invariance, determinism, and concurrency tests for per-component Procrustes rigid
    /// initialization + harmonic residual interpolation in ArapMeshDeformer (#2655).
    /// Rigid-rotation tests fail on origin/master (which starts from unrotated harmonic displacement interpolation).
    /// </summary>
    public class ArapProcrustesInitTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static DMesh3 MakeSphere(double radius = 2.5)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = 6 };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 MakeSubdividedBox(double sx = 3.0, double sy = 2.0, double sz = 1.5)
        {
            var gen = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(sx, sy, sz)),
                EdgeVertices = 5
            };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3 MakeTwoComponentMesh(out List<int> compA, out List<int> compB)
        {
            DMesh3 a = MakeSphere(radius: 1.5);
            DMesh3 b = MakeSubdividedBox(1.2, 0.9, 0.7);
            MeshTransforms.Translate(b, new Vector3d(10.0, -4.0, 3.0));
            compA = new List<int>(a.VertexIndices());
            compB = new List<int>();
            var combined = new DMesh3(a);
            int[] mapV = new int[b.MaxVertexID];
            for (int i = 0; i < mapV.Length; ++i) mapV[i] = DMesh3.InvalidID;
            foreach (int v in b.VertexIndices()) {
                int nv = combined.AppendVertex(b.GetVertex(v));
                mapV[v] = nv;
                compB.Add(nv);
            }
            foreach (int t in b.TriangleIndices()) {
                Index3i tri = b.GetTriangle(t);
                combined.AppendTriangle(mapV[tri.a], mapV[tri.b], mapV[tri.c]);
            }
            return combined;
        }

        // Deterministic farthest-point sampling of k handles on a vertex subset.
        static List<int> PickFpsHandles(DMesh3 mesh, IReadOnlyList<int> verts, int k)
        {
            var pick = new List<int> { verts[0] };
            double[] dmin = verts.Select(v => (mesh.GetVertex(v) - mesh.GetVertex(pick[0])).LengthSquared).ToArray();
            while (pick.Count < Math.Min(k, verts.Count)) {
                int best = 0;
                for (int i = 1; i < verts.Count; ++i) if (dmin[i] > dmin[best]) best = i;
                pick.Add(verts[best]);
                Vector3d pb = mesh.GetVertex(verts[best]);
                for (int i = 0; i < verts.Count; ++i) dmin[i] = Math.Min(dmin[i], (mesh.GetVertex(verts[i]) - pb).LengthSquared);
            }
            return pick;
        }

        static double MaxPosErrOverDiag(DMesh3 actual, DMesh3 rest, Func<int, Vector3d> expected, double diag)
        {
            double maxErr = 0;
            foreach (int v in rest.VertexIndices())
                maxErr = Math.Max(maxErr, (actual.GetVertex(v) - expected(v)).Length);
            return maxErr / diag;
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            foreach (int v in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                Assert.Equal(Bits(pa.x), Bits(pb.x));
                Assert.Equal(Bits(pa.y), Bits(pb.y));
                Assert.Equal(Bits(pa.z), Bits(pb.z));
            }
        }

        static void AssertExactHandles(DMesh3 actual, IReadOnlyDictionary<int, Vector3d> handles)
        {
            foreach (var h in handles) {
                Vector3d p = actual.GetVertex(h.Key);
                Assert.Equal(Bits(h.Value.x), Bits(p.x));
                Assert.Equal(Bits(h.Value.y), Bits(p.y));
                Assert.Equal(Bits(h.Value.z), Bits(p.z));
            }
        }

        // Computes the exact legacy harmonic displacement interpolation (R_0 = I) using cotangent weights,
        // matching ArapMeshDeformer's fallback path on power-of-two-scaled meshes with origin at vertex 0.
        static Dictionary<int, Vector3d> ComputeLegacyHarmonicStart(DMesh3 mesh, IReadOnlyDictionary<int, Vector3d> handles)
        {
            var ids = new List<int>(mesh.VertexIndices());
            int n = ids.Count;
            var toIdx = new Dictionary<int, int>(n);
            var rest = new Vector3d[n];
            var fixedV = new bool[n];
            for (int i = 0; i < n; ++i) { toIdx[ids[i]] = i; rest[i] = mesh.GetVertex(ids[i]); }
            foreach (int id in handles.Keys) fixedV[toIdx[id]] = true;

            var origins = new Vector3d[n]; var scales = new double[n];
            var visited = new bool[n]; var q = new Queue<int>();
            for (int root = 0; root < n; ++root) {
                if (visited[root]) continue;
                var comp = new List<int>(); visited[root] = true; q.Enqueue(root);
                while (q.Count > 0) {
                    int v = q.Dequeue(); comp.Add(v);
                    foreach (int nb in mesh.VtxVerticesItr(ids[v])) { int u = toIdx[nb]; if (!visited[u]) { visited[u] = true; q.Enqueue(u); } }
                }
                Vector3d orig = rest[root]; double sc = 0;
                foreach (int v in comp) {
                    Vector3d d = rest[v] - orig;
                    sc = Math.Max(sc, Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z))));
                }
                if (sc == 0) sc = 1;
                foreach (int v in comp) { origins[v] = orig; scales[v] = sc; rest[v] = (rest[v] - orig) / sc; }
            }

            var weights = new Dictionary<Index2i, double>();
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(tid);
                int a = toIdx[tri.a], b = toIdx[tri.b], c = toIdx[tri.c];
                Vector3d ab = rest[b] - rest[a], ac = rest[c] - rest[a];
                AddW(weights, b, c, Cotan(ab, ac));
                AddW(weights, a, c, Cotan(-ab, ac - ab));
                AddW(weights, a, b, Cotan(-ac, ab - ac));
            }

            var free = new int[n]; int count = 0;
            for (int i = 0; i < n; ++i) free[i] = fixedV[i] ? -1 : count++;
            var chol = new SparseCholesky(count);
            var diagArr = new double[count];
            var pos = new Vector3d[n];
            for (int i = 0; i < n; ++i) pos[i] = rest[i];
            foreach (var h in handles) { int i = toIdx[h.Key]; pos[i] = (h.Value - origins[i]) / scales[i]; }

            var ix = new double[count]; var iy = new double[count]; var iz = new double[count];
            foreach (var kv in weights) {
                double w = Math.Max(0, kv.Value);
                if (w == 0) continue;
                int a = kv.Key.a, b = kv.Key.b;
                int fa = free[a], fb = free[b];
                if (fa >= 0) diagArr[fa] += w;
                if (fb >= 0) diagArr[fb] += w;
                if (fa >= 0 && fb >= 0) chol.Add(fa, fb, -w);
                if (fa >= 0 && fixedV[b]) { Vector3d d = w * (pos[b] - rest[b]); ix[fa] += d.x; iy[fa] += d.y; iz[fa] += d.z; }
                if (fb >= 0 && fixedV[a]) { Vector3d d = w * (pos[a] - rest[a]); ix[fb] += d.x; iy[fb] += d.y; iz[fb] += d.z; }
            }
            for (int i = 0; i < count; ++i) chol.Add(i, i, diagArr[i]);
            Assert.True(chol.Factorize());
            var dx = new double[count]; var dy = new double[count]; var dz = new double[count];
            chol.Solve(ix, dx); chol.Solve(iy, dy); chol.Solve(iz, dz);

            var start = new Dictionary<int, Vector3d>(n);
            for (int i = 0; i < n; ++i) {
                if (free[i] >= 0) {
                    Vector3d p = rest[i] + new Vector3d(dx[free[i]], dy[free[i]], dz[free[i]]);
                    start[ids[i]] = origins[i] + scales[i] * p;
                } else {
                    start[ids[i]] = handles[ids[i]];
                }
            }
            return start;
        }

        static double Cotan(Vector3d u, Vector3d v)
        {
            double su = Math.Max(Math.Abs(u.x), Math.Max(Math.Abs(u.y), Math.Abs(u.z)));
            double sv = Math.Max(Math.Abs(v.x), Math.Max(Math.Abs(v.y), Math.Abs(v.z)));
            Vector3d a = u / su, b = v / sv;
            return 0.5 * a.Dot(b) / a.Cross(b).Length;
        }

        static void AddW(Dictionary<Index2i, double> w, int a, int b, double val)
        {
            if (a > b) { int t = a; a = b; b = t; }
            var key = new Index2i(a, b);
            w.TryGetValue(key, out double old);
            w[key] = old + val;
        }

        static DMesh3 MakePowerOfTwoOriginBox()
        {
            DMesh3 mesh = MakeSubdividedBox(2.0, 2.0, 2.0);
            Vector3d v0 = mesh.GetVertex(0);
            MeshTransforms.Translate(mesh, -v0); // origin = (0,0,0), max extent = 4.0 (exact 2^2 round-trip)
            return mesh;
        }

        [Theory]
        [InlineData("sphere", 30.0)]
        [InlineData("sphere", 45.0)]
        [InlineData("sphere", 60.0)]
        [InlineData("box", 30.0)]
        [InlineData("box", 45.0)]
        [InlineData("box", 60.0)]
        public void RigidRotation_SphereAndBox_ConvergesInAtMostTwoIterations(string shape, double angleDeg)
        {
            DMesh3 mesh = shape == "sphere" ? MakeSphere() : MakeSubdividedBox();
            double diag = mesh.GetBounds().DiagonalLength;
            Vector3d center = mesh.GetBounds().Center;
            List<int> handleIds = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 6);

            Vector3d axis = new Vector3d(1.0, -2.0, 1.5).Normalized;
            Matrix3d R = new Quaterniond(axis, angleDeg).ToRotationMatrix();
            Vector3d tr = new Vector3d(0.35, -0.25, 0.4) * diag;
            Func<int, Vector3d> expected = v => R * (mesh.GetVertex(v) - center) + center + tr;

            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) handles[v] = expected(v);

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.True(result.Iterations <= 2, $"{shape} {angleDeg} deg took {result.Iterations} iterations");
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity());
            Assert.True(result.Energy < 1e-20, $"energy={result.Energy:E3}");
            double errOverDiag = MaxPosErrOverDiag(result.Mesh, mesh, expected, diag);
            Assert.True(errOverDiag <= 1e-12, $"{shape} {angleDeg} deg err/diag={errOverDiag:E3}");
            AssertExactHandles(result.Mesh, handles);
        }

        [Fact]
        public void RigidRotation_CoplanarHandlesOn3DBox_ConvergesInAtMostTwoIterations()
        {
            // Rank-2 covariance (coplanar handles on one box face) still uniquely determines the proper 3D rotation in SO(3).
            DMesh3 mesh = MakeSubdividedBox();
            var box = mesh.GetBounds();
            double diag = box.DiagonalLength;
            Vector3d center = box.Center;

            var faceVerts = mesh.VertexIndices()
                .Where(v => Math.Abs(mesh.GetVertex(v).z - box.Min.z) < 1e-9)
                .ToList();
            List<int> handleIds = PickFpsHandles(mesh, faceVerts, 4);

            Matrix3d R = new Quaterniond(new Vector3d(0.4, -0.8, 0.5).Normalized, 45.0).ToRotationMatrix();
            Vector3d tr = new Vector3d(-0.6, 0.9, 1.1);
            Func<int, Vector3d> expected = v => R * (mesh.GetVertex(v) - center) + center + tr;

            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) handles[v] = expected(v);

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.True(result.Iterations <= 2, $"coplanar 3D rotation took {result.Iterations} iterations");
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity());
            Assert.True(result.Energy < 1e-20, $"energy={result.Energy:E3}");
            double errOverDiag = MaxPosErrOverDiag(result.Mesh, mesh, expected, diag);
            Assert.True(errOverDiag <= 1e-12, $"coplanar 3D rotation err/diag={errOverDiag:E3}");
            AssertExactHandles(result.Mesh, handles);
        }

        [Fact]
        public void RigidRotation_WithLargeTranslation_StillUsesProcrustesInitialization()
        {
            // A small part rotated 45 deg and shifted by ~1.75e12 * scale must not be misclassified as pure translation.
            // At ~1.75e12 * scale, double rounding in the world coordinates and Cholesky solve is ~1.4e-3 of the box
            // diagonal, so we verify both that a single iteration already recovers the rotated pose (err/diag < 1e-2,
            // whereas falling back to R_0 = I leaves err/diag > 0.15) and that the default solve succeeds.
            DMesh3 mesh = MakeSubdividedBox(1e-6, 1e-6, 1e-6);
            double diag = mesh.GetBounds().DiagonalLength;
            Vector3d center = mesh.GetBounds().Center;
            List<int> handleIds = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 6);

            Matrix3d R = new Quaterniond(new Vector3d(1.0, -1.0, 2.0).Normalized, 45.0).ToRotationMatrix();
            Vector3d bigShift = new Vector3d(2.0e6, -3.5e6, 1.5e6); // ~1.75e12 * scale (1 um part at UTM coordinates)
            Func<int, Vector3d> expected = v => R * (mesh.GetVertex(v) - center) + center + bigShift;

            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) handles[v] = expected(v);

            var oneIter = new ArapMeshDeformer(mesh); oneIter.Options.MaxIterations = 1;
            var res1 = oneIter.Compute(handles);
            Assert.NotNull(res1.Mesh);
            Assert.True(res1.Mesh.CheckValidity());
            double err1 = MaxPosErrOverDiag(res1.Mesh, mesh, expected, diag);
            Assert.True(err1 <= 1e-2, $"large-translation 1-iter err/diag={err1:E3}");

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity());
            double errOverDiag = MaxPosErrOverDiag(result.Mesh, mesh, expected, diag);
            Assert.True(errOverDiag <= 1e-2, $"large-translation err/diag={errOverDiag:E3}");
            AssertExactHandles(result.Mesh, handles);
        }

        [Fact]
        public void RigidRotation_TwoComponentsWithDifferentRotations_ConvergesInAtMostTwoIterations()
        {
            DMesh3 mesh = MakeTwoComponentMesh(out List<int> compA, out List<int> compB);
            double diag = mesh.GetBounds().DiagonalLength;

            List<int> hA = PickFpsHandles(mesh, compA, 6);
            List<int> hB = PickFpsHandles(mesh, compB, 6);
            var setA = new HashSet<int>(compA);

            Vector3d cA = Vector3d.Zero; foreach (int v in compA) cA += mesh.GetVertex(v); cA /= compA.Count;
            Vector3d cB = Vector3d.Zero; foreach (int v in compB) cB += mesh.GetVertex(v); cB /= compB.Count;

            Matrix3d rA = new Quaterniond(new Vector3d(0.3, 1.0, -0.4).Normalized, 35.0).ToRotationMatrix();
            Matrix3d rB = new Quaterniond(new Vector3d(-0.7, 0.2, 0.9).Normalized, 58.0).ToRotationMatrix();
            Vector3d tA = new Vector3d(1.2, -0.8, 0.5);
            Vector3d tB = new Vector3d(-2.5, 1.7, -1.1);

            Func<int, Vector3d> expected = v => setA.Contains(v)
                ? rA * (mesh.GetVertex(v) - cA) + cA + tA
                : rB * (mesh.GetVertex(v) - cB) + cB + tB;

            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in hA) handles[v] = expected(v);
            foreach (int v in hB) handles[v] = expected(v);

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.True(result.Iterations <= 2, $"two-component rigid took {result.Iterations} iterations");
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity());
            Assert.True(result.Energy < 1e-20, $"energy={result.Energy:E3}");
            double errOverDiag = MaxPosErrOverDiag(result.Mesh, mesh, expected, diag);
            Assert.True(errOverDiag <= 1e-12, $"two-component err/diag={errOverDiag:E3}");
            AssertExactHandles(result.Mesh, handles);
        }

        [Theory]
        [InlineData(3.25, -1.75, 2.5)]
        [InlineData(1.3, -2.7, 0.9)]
        [InlineData(1e6, -2.5e6, 5e5)]
        public void PureTranslation_IsBitIdenticalToLegacyHarmonicPath(double tx, double ty, double tz)
        {
            DMesh3 mesh = MakePowerOfTwoOriginBox();
            List<int> handleIds = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 6);
            Vector3d shift = new Vector3d(tx, ty, tz);
            var handles = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) handles[v] = mesh.GetVertex(v) + shift;

            // Default Compute must take the R_0 = I fallback on pure translation, giving the exact bits of master's
            // harmonic start (and exact translated positions).
            var result = new ArapMeshDeformer(mesh).Compute(handles);
            var legacyStart = ComputeLegacyHarmonicStart(mesh, handles);
            var legacyResult = new ArapMeshDeformer(mesh).Compute(handles, legacyStart);

            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.True(result.Mesh.CheckValidity());
            AssertExactHandles(result.Mesh, handles);
            Assert.Equal(legacyResult.Status, result.Status);
            Assert.Equal(legacyResult.Iterations, result.Iterations);
            Assert.Equal(Bits(legacyResult.Residual), Bits(result.Residual));
            Assert.Equal(Bits(legacyResult.Energy), Bits(result.Energy));
            AssertSameBits(legacyResult.Mesh, result.Mesh);

            double diag = mesh.GetBounds().DiagonalLength;
            double err = MaxPosErrOverDiag(result.Mesh, mesh, v => mesh.GetVertex(v) + shift, diag);
            double tol = Math.Max(1e-12, 64.0 * MathUtil.Epsilon * shift.Length / diag);
            Assert.True(err <= tol, $"translation err/diag={err:E3}");
        }

        [Fact]
        public void CollinearAndUnderconstrainedHandles_FallBackToIdentityRotation()
        {
            // Collinear handles: pick all vertices along one edge of the box (y == min.y, z == min.z).
            DMesh3 mesh = MakePowerOfTwoOriginBox();
            var box = mesh.GetBounds();
            var edgeVerts = mesh.VertexIndices()
                .Where(v => Math.Abs(mesh.GetVertex(v).y - box.Min.y) < 1e-9 &&
                            Math.Abs(mesh.GetVertex(v).z - box.Min.z) < 1e-9)
                .OrderBy(v => mesh.GetVertex(v).x)
                .ToList();
            Assert.True(edgeVerts.Count >= 4, "expected at least 4 collinear edge vertices");

            // Apply a 45-degree rotation plus translation to the collinear edge handles:
            // rotation around the handle line is undetermined, so Procrustes must fall back to R_0 = I.
            Matrix3d R = new Quaterniond(new Vector3d(0.2, 1.0, 0.3).Normalized, 45.0).ToRotationMatrix();
            Vector3d tr = new Vector3d(0.5, -0.3, 0.7);
            var collinearHandles = new Dictionary<int, Vector3d>();
            foreach (int v in edgeVerts) collinearHandles[v] = R * mesh.GetVertex(v) + tr;

            var d1 = new ArapMeshDeformer(mesh); d1.Options.MaxIterations = 10;
            var resDefault = d1.Compute(collinearHandles);

            // Explicit legacy harmonic start (R_0 = I) must match Compute bit-for-bit if fallback was taken.
            var legacyStart = ComputeLegacyHarmonicStart(mesh, collinearHandles);
            var d2 = new ArapMeshDeformer(mesh); d2.Options.MaxIterations = 10;
            var resLegacy = d2.Compute(collinearHandles, legacyStart);

            Assert.Equal(resLegacy.Status, resDefault.Status);
            Assert.Equal(resLegacy.Iterations, resDefault.Iterations);
            Assert.Equal(Bits(resLegacy.Residual), Bits(resDefault.Residual));
            Assert.Equal(Bits(resLegacy.Energy), Bits(resDefault.Energy));
            AssertSameBits(resLegacy.Mesh, resDefault.Mesh);

            // Degenerate target handles (non-collinear rest handles collapsed onto a single line) must also fall back.
            List<int> nonCollinear = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 4);
            var collapsedTarget = new Dictionary<int, Vector3d>();
            for (int i = 0; i < nonCollinear.Count; ++i)
                collapsedTarget[nonCollinear[i]] = new Vector3d(i, 0, 0);
            var resCollDefault = d1.Compute(collapsedTarget);
            var resCollLegacy = d2.Compute(collapsedTarget, ComputeLegacyHarmonicStart(mesh, collapsedTarget));
            Assert.Equal(resCollLegacy.Status, resCollDefault.Status);
            Assert.Equal(resCollLegacy.Iterations, resCollDefault.Iterations);
            AssertSameBits(resCollLegacy.Mesh, resCollDefault.Mesh);

            // Coincident target handles (pScale == 0) must also take the R_0 = I fallback cleanly.
            var coincidentTarget = new Dictionary<int, Vector3d>();
            foreach (int v in nonCollinear) coincidentTarget[v] = new Vector3d(1.0, 2.0, 3.0);
            var resCoinDefault = d1.Compute(coincidentTarget);
            var resCoinLegacy = d2.Compute(coincidentTarget, ComputeLegacyHarmonicStart(mesh, coincidentTarget));
            Assert.Equal(resCoinLegacy.Status, resCoinDefault.Status);
            Assert.Equal(resCoinLegacy.Iterations, resCoinDefault.Iterations);
            AssertSameBits(resCoinLegacy.Mesh, resCoinDefault.Mesh);

            // Fewer than 3 handles (2 handles rotated) must also take the R_0 = I fallback.
            var twoHandles = new Dictionary<int, Vector3d> {
                [edgeVerts[0]] = R * mesh.GetVertex(edgeVerts[0]) + tr,
                [edgeVerts[edgeVerts.Count - 1]] = R * mesh.GetVertex(edgeVerts[edgeVerts.Count - 1]) + tr
            };
            var resTwoDefault = d1.Compute(twoHandles);
            var resTwoLegacy = d2.Compute(twoHandles, ComputeLegacyHarmonicStart(mesh, twoHandles));
            Assert.Equal(resTwoLegacy.Status, resTwoDefault.Status);
            Assert.Equal(resTwoLegacy.Iterations, resTwoDefault.Iterations);
            AssertSameBits(resTwoLegacy.Mesh, resTwoDefault.Mesh);
        }

        [Fact]
        public void NonCollinearHandlesWithRankOneCovariance_FallsBackViaSvdRankGuard()
        {
            // Four corners of one box face (non-collinear) mapped to non-collinear targets where two opposite
            // rest corners share the same target point, yielding an exact rank-1 cross-covariance (svd.S.y == 0).
            // Kills deleting the SVD rank-2 guard independently of AreCollinear.
            DMesh3 mesh = MakePowerOfTwoOriginBox();
            var box = mesh.GetBounds();
            int v00 = mesh.VertexIndices().First(v => mesh.GetVertex(v).Distance(new Vector3d(box.Min.x, box.Min.y, box.Min.z)) < 1e-9);
            int v10 = mesh.VertexIndices().First(v => mesh.GetVertex(v).Distance(new Vector3d(box.Max.x, box.Min.y, box.Min.z)) < 1e-9);
            int v11 = mesh.VertexIndices().First(v => mesh.GetVertex(v).Distance(new Vector3d(box.Max.x, box.Max.y, box.Min.z)) < 1e-9);
            int v01 = mesh.VertexIndices().First(v => mesh.GetVertex(v).Distance(new Vector3d(box.Min.x, box.Max.y, box.Min.z)) < 1e-9);

            var handles = new Dictionary<int, Vector3d> {
                [v00] = new Vector3d(0, 0, 0),
                [v10] = new Vector3d(4, 0, 0),
                [v11] = new Vector3d(0, 4, 0),
                [v01] = new Vector3d(4, 0, 0)
            };

            var d1 = new ArapMeshDeformer(mesh); d1.Options.MaxIterations = 10;
            var resDefault = d1.Compute(handles);
            var d2 = new ArapMeshDeformer(mesh); d2.Options.MaxIterations = 10;
            var resLegacy = d2.Compute(handles, ComputeLegacyHarmonicStart(mesh, handles));

            Assert.Equal(resLegacy.Status, resDefault.Status);
            Assert.Equal(resLegacy.Iterations, resDefault.Iterations);
            Assert.Equal(Bits(resLegacy.Residual), Bits(resDefault.Residual));
            Assert.Equal(Bits(resLegacy.Energy), Bits(resDefault.Energy));
            AssertSameBits(resLegacy.Mesh, resDefault.Mesh);
        }

        [Fact]
        public void NearCollinearHandlesWithFullRankNormalizedCovariance_FallsBackViaAreCollinearGuard()
        {
            // Well-shaped manifold mesh (all edges >= 1, origin at v0 = (0,0,0), scale = 2.0) whose 4 handles
            // sit near a line (maxPerp = 1e-7 <= 1e-6), paired with non-collinear targets whose primary-axis
            // contributions cancel in the covariance so normalizing cov produces svd.S.y / svd.S.x == 1.
            // Kills deleting AreCollinear independently of the SVD rank-2 guard.
            var mesh = new DMesh3();
            int q0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int q1 = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int q2 = mesh.AppendVertex(new Vector3d(1, 1e-7, 0));
            int q3 = mesh.AppendVertex(new Vector3d(1, -1e-7, 0));
            int uTop = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int uBot = mesh.AppendVertex(new Vector3d(1, -1, 0));
            int uFront = mesh.AppendVertex(new Vector3d(1, 0, 1));
            mesh.AppendTriangle(q0, q2, uTop);
            mesh.AppendTriangle(q2, q1, uTop);
            mesh.AppendTriangle(q0, uBot, q3);
            mesh.AppendTriangle(q3, uBot, q1);
            mesh.AppendTriangle(q0, uFront, q2);
            mesh.AppendTriangle(q2, uFront, q1);
            mesh.AppendTriangle(q0, q3, uFront);
            mesh.AppendTriangle(q3, q1, uFront);

            var handles = new Dictionary<int, Vector3d> {
                [q0] = new Vector3d(1, -1e-7, 1),
                [q1] = new Vector3d(1, 1e-7, 1),
                [q2] = new Vector3d(2, 0, -1),
                [q3] = new Vector3d(0, 0, -1)
            };

            var d1 = new ArapMeshDeformer(mesh); d1.Options.MaxIterations = 10;
            var resDefault = d1.Compute(handles);
            var d2 = new ArapMeshDeformer(mesh); d2.Options.MaxIterations = 10;
            var resLegacy = d2.Compute(handles, ComputeLegacyHarmonicStart(mesh, handles));

            Assert.Equal(resLegacy.Status, resDefault.Status);
            Assert.Equal(resLegacy.Iterations, resDefault.Iterations);
            Assert.Equal(Bits(resLegacy.Residual), Bits(resDefault.Residual));
            Assert.Equal(Bits(resLegacy.Energy), Bits(resDefault.Energy));
            AssertSameBits(resLegacy.Mesh, resDefault.Mesh);
        }

        [Fact]
        public void ReflectingHandlesAndHugeCoordinates_ProduceValidOrExplicitNumericalRange()
        {
            DMesh3 mesh = MakeSubdividedBox();
            List<int> handleIds = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 6);

            // Mirror reflection (det = -1): Procrustes must still pick a proper rotation (det = +1) and finish cleanly.
            var reflected = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) {
                Vector3d p = mesh.GetVertex(v);
                reflected[v] = new Vector3d(-p.x, p.y, p.z);
            }
            var reflRes = new ArapMeshDeformer(mesh).Compute(reflected);
            Assert.True(reflRes.Status == ArapMeshDeformer.Status.Success || reflRes.Status == ArapMeshDeformer.Status.MaxIterations);
            Assert.NotNull(reflRes.Mesh);
            Assert.True(reflRes.Mesh.CheckValidity());
            Assert.True(MathUtil.IsFinite(reflRes.Energy));
            AssertExactHandles(reflRes.Mesh, reflected);

            // Huge handle coordinates (~1e308): must report NumericalRange with Mesh == null, never NaN/Infinity.
            var huge = new Dictionary<int, Vector3d>();
            for (int i = 0; i < handleIds.Count; ++i)
                huge[handleIds[i]] = new Vector3d(i % 2 == 0 ? 1e308 : -1e308, 1e308, 0);
            var hugeRes = new ArapMeshDeformer(mesh).Compute(huge);
            Assert.Equal(ArapMeshDeformer.Status.NumericalRange, hugeRes.Status);
            Assert.Null(hugeRes.Mesh);
        }

        [Fact]
        public void SerialAndParallelSolves_AreBitIdentical()
        {
            DMesh3 mesh = MakeTwoComponentMesh(out List<int> compA, out List<int> compB);
            List<int> hA = PickFpsHandles(mesh, compA, 6);
            List<int> hB = PickFpsHandles(mesh, compB, 6);

            var allHandleIds = hA.Concat(hB).ToList();
            var sharedDeformer = new ArapMeshDeformer(mesh);
            var prep = sharedDeformer.Prepare(allHandleIds);
            Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);

            // Build 8 distinct handle poses (rigid rotations + bends) and compare serial Compute vs parallel Solve.
            var poses = new Dictionary<int, Vector3d>[8];
            for (int k = 0; k < poses.Length; ++k) {
                double ang = 30.0 + 4.0 * k;
                Matrix3d rA = new Quaterniond(new Vector3d(1, k + 1, -2).Normalized, ang).ToRotationMatrix();
                Matrix3d rB = new Quaterniond(new Vector3d(-2, 1, k + 1).Normalized, ang + 5.0).ToRotationMatrix();
                var h = new Dictionary<int, Vector3d>();
                for (int i = 0; i < hA.Count; ++i) {
                    Vector3d p = rA * mesh.GetVertex(hA[i]) + new Vector3d(0.2 * k, -0.1 * k, 0.05 * k);
                    if (k % 2 == 1 && i >= 3) p += new Vector3d(0, 0.25, 0); // non-rigid bend on odd poses
                    h[hA[i]] = p;
                }
                for (int i = 0; i < hB.Count; ++i) {
                    Vector3d p = rB * mesh.GetVertex(hB[i]) + new Vector3d(-0.15 * k, 0.2 * k, -0.1 * k);
                    h[hB[i]] = p;
                }
                poses[k] = h;
            }

            var serial = new ArapMeshDeformer.ResultInfo[poses.Length];
            for (int k = 0; k < poses.Length; ++k)
                serial[k] = new ArapMeshDeformer(mesh).Compute(poses[k]);

            var parallelPrepared = new ArapMeshDeformer.ResultInfo[poses.Length];
            var parallelFresh = new ArapMeshDeformer.ResultInfo[poses.Length];
            Parallel.For(0, poses.Length, k => {
                parallelPrepared[k] = sharedDeformer.Solve(prep, poses[k]);
                parallelFresh[k] = new ArapMeshDeformer(mesh).Compute(poses[k]);
            });

            for (int k = 0; k < poses.Length; ++k) {
                Assert.Equal(serial[k].Status, parallelPrepared[k].Status);
                Assert.Equal(serial[k].Iterations, parallelPrepared[k].Iterations);
                Assert.Equal(Bits(serial[k].Residual), Bits(parallelPrepared[k].Residual));
                Assert.Equal(Bits(serial[k].Energy), Bits(parallelPrepared[k].Energy));
                AssertSameBits(serial[k].Mesh, parallelPrepared[k].Mesh);

                Assert.Equal(serial[k].Status, parallelFresh[k].Status);
                Assert.Equal(serial[k].Iterations, parallelFresh[k].Iterations);
                Assert.Equal(Bits(serial[k].Residual), Bits(parallelFresh[k].Residual));
                Assert.Equal(Bits(serial[k].Energy), Bits(parallelFresh[k].Energy));
                AssertSameBits(serial[k].Mesh, parallelFresh[k].Mesh);
            }
        }

        [Fact]
        public void RigidRotation_SimilarityAll_IsInvariantAndPowerOfTwoBitIdentical()
        {
            DMesh3 mesh = MakeSubdividedBox();
            List<int> handleIds = PickFpsHandles(mesh, mesh.VertexIndices().ToList(), 6);
            Vector3d center = mesh.GetBounds().Center;
            Matrix3d R = new Quaterniond(new Vector3d(1, 2, -1).Normalized, 42.0).ToRotationMatrix();
            Vector3d tr = new Vector3d(1.5, -0.75, 0.5);

            var baseHandles = new Dictionary<int, Vector3d>();
            foreach (int v in handleIds) baseHandles[v] = R * (mesh.GetVertex(v) - center) + center + tr;
            var reference = new ArapMeshDeformer(mesh).Compute(baseHandles);
            Assert.Equal(ArapMeshDeformer.Status.Success, reference.Status);
            Assert.True(reference.Iterations <= 2);
            Assert.True(reference.Mesh.CheckValidity());
            AssertExactHandles(reference.Mesh, baseHandles);

            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mappedHandles = new Dictionary<int, Vector3d>();
                foreach (var h in baseHandles) mappedHandles[h.Key] = s.Apply(h.Value);

                var res = new ArapMeshDeformer(moved).Compute(mappedHandles);
                Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
                Assert.True(res.Iterations <= 2, $"{s.Name}: {res.Iterations} iters");
                Assert.True(res.Mesh.CheckValidity(), s.Name);
                AssertExactHandles(res.Mesh, mappedHandles);
                if (s.IsExact) {
                    Assert.Equal(reference.Iterations, res.Iterations);
                    Assert.Equal(Bits(reference.Energy), Bits(res.Energy));
                    Assert.Equal(Bits(reference.Residual), Bits(res.Residual));
                }
                double tol = Math.Max(1e-10, 64 * s.Resolution(mesh.GetBounds().DiagonalLength));
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d back = s.Inverse(res.Mesh.GetVertex(v));
                    if (s.IsExact) Assert.Equal(reference.Mesh.GetVertex(v), back);
                    else Assert.True(reference.Mesh.GetVertex(v).Distance(back) <= tol, $"{s.Name}: diff={reference.Mesh.GetVertex(v).Distance(back):E3}");
                }
            }
        }
    }
}
