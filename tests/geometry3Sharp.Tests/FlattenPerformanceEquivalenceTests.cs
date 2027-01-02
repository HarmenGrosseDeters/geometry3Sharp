using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Bit-identity, determinism, scale-invariance, and edge-case tests for the parallelized and
    /// fast-path flattening pipeline (MeshDiscCut, UVOverlap, ParamMesh, ParameterizationDistortion,
    /// SparseCholesky, BoundaryFirstFlattening, SLIMParameterization, and UVAtlasGenerator).
    /// </summary>
    public class FlattenPerformanceEquivalenceTests
    {
        static long B(double d) => BitConverter.DoubleToInt64Bits(d);

        static T RunWithParallelMode<T>(bool serial, int order, Func<T> fn)
        {
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            gParallel.SerialOnThisThread = serial;
            gParallel.SerialOrderOnThisThread = order;
            try {
                return fn();
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
        }

        static DMesh3 MakeGridDisc(int nx, int ny, double bumpAmp = 0.0, bool scanOrderVerts = false, double scale = 1.0)
        {
            var src = new DMesh3();
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) {
                    double x = (double)i / nx - 0.5;
                    double y = (double)j / ny - 0.5;
                    double z = bumpAmp * Math.Sin(4.0 * Math.PI * x) * Math.Cos(3.0 * Math.PI * y);
                    src.AppendVertex(new Vector3d(x * scale, y * scale, z * scale));
                }
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                    src.AppendTriangle(a, b, d);
                    src.AppendTriangle(a, d, c);
                }
            if (!scanOrderVerts)
                return src;
            var dst = new DMesh3();
            var map = new int[src.MaxVertexID];
            for (int i = 0; i < map.Length; ++i) map[i] = -1;
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    if (map[t[k]] < 0) map[t[k]] = dst.AppendVertex(src.GetVertex(t[k]));
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            return dst;
        }

        static DMesh3 MakeMultiComponentDiscs(int nx, int ny, bool scanOrderVerts)
        {
            var src = new DMesh3();
            for (int comp = 0; comp < 2; ++comp) {
                int v0 = src.MaxVertexID;
                double ox = comp * 2.0;
                for (int j = 0; j <= ny; ++j)
                    for (int i = 0; i <= nx; ++i)
                        src.AppendVertex(new Vector3d(ox + (double)i / nx, (double)j / ny, 0.15 * Math.Sin(i * 0.3 + comp)));
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        int a = v0 + j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                        src.AppendTriangle(a, b, d);
                        src.AppendTriangle(a, d, c);
                    }
            }
            if (!scanOrderVerts) return src;
            var dst = new DMesh3();
            var map = new int[src.MaxVertexID];
            for (int i = 0; i < map.Length; ++i) map[i] = -1;
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    if (map[t[k]] < 0) map[t[k]] = dst.AppendVertex(src.GetVertex(t[k]));
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            return dst;
        }

        static DMesh3 MakeTorus(int nu, int nv, double jitter = 0.0, int seed = 1, double scale = 1.0)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                    double r = 0.35 * (1 + jitter * (rnd.NextDouble() - 0.5));
                    m.AppendVertex(new Vector3d(
                        scale * (1 + r * Math.Cos(v)) * Math.Cos(u),
                        scale * (1 + r * Math.Cos(v)) * Math.Sin(u),
                        scale * r * Math.Sin(v)));
                }
            int id(int i, int j) => (i % nu) * nv + (j % nv);
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1));
                    m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1));
                }
            return m;
        }

        static DMesh3 MakeCylinder(int nu, int nv)
        {
            var m = new DMesh3();
            for (int j = 0; j <= nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    double a = 2 * Math.PI * i / nu;
                    m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 2.0 * j / nv - 1.0));
                }
            for (int j = 0; j < nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    int a = j * nu + i, b = j * nu + (i + 1) % nu, c = (j + 1) * nu + i, d = (j + 1) * nu + (i + 1) % nu;
                    m.AppendTriangle(a, b, d);
                    m.AppendTriangle(a, d, c);
                }
            return m;
        }

        static long[] DistortionBits(ParameterizationDistortion d)
        {
            return new[] {
                d.Triangles, d.FlippedTriangles, d.DegenerateUVTriangles,
                B(d.AreaScale), B(d.MaxConformal), B(d.MeanConformal),
                B(d.MaxAngleError), B(d.MeanAngleError),
                B(d.MaxAreaDistortion), B(d.MeanAreaDistortion),
                B(d.SymmetricDirichlet), B(d.ScaledSymmetricDirichlet), B(d.ARAPEnergy)
            };
        }

        static void AssertUVEqual(Vector2d[] expected, Vector2d[] actual)
        {
            Assert.Equal(expected.Length, actual.Length);
            for (int i = 0; i < expected.Length; ++i) {
                Assert.Equal(B(expected[i].x), B(actual[i].x));
                Assert.Equal(B(expected[i].y), B(actual[i].y));
            }
        }

        static void AssertCutEqual(MeshDiscCut a, MeshDiscCut b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Error, b.Error);
            Assert.Equal(a.Components, b.Components);
            Assert.Equal(a.Genus, b.Genus);
            Assert.Equal(a.InputBoundaryLoops, b.InputBoundaryLoops);
            Assert.Equal(a.InconsistentWindingEdges, b.InconsistentWindingEdges);
            Assert.Equal(B(a.SeamLength), B(b.SeamLength));
            Assert.Equal(a.SeamEdges.Count, b.SeamEdges.Count);
            for (int i = 0; i < a.SeamEdges.Count; ++i)
                Assert.Equal(a.SeamEdges[i], b.SeamEdges[i]);
            if (a.CutMesh == null) {
                Assert.Null(b.CutMesh);
                return;
            }
            Assert.NotNull(b.CutMesh);
            Assert.Equal(a.CutMesh.VertexCount, b.CutMesh.VertexCount);
            Assert.Equal(a.CutMesh.TriangleCount, b.CutMesh.TriangleCount);
            Assert.Equal(a.CutToInputVertex, b.CutToInputVertex);
            Assert.Equal(a.CutToInputTriangle, b.CutToInputTriangle);
            for (int v = 0; v < a.CutMesh.MaxVertexID; ++v)
                Assert.Equal(a.CutMesh.GetVertex(v), b.CutMesh.GetVertex(v));
            for (int t = 0; t < a.CutMesh.MaxTriangleID; ++t)
                Assert.Equal(a.CutMesh.GetTriangle(t), b.CutMesh.GetTriangle(t));
        }

        [Fact]
        public void MeshDiscCut_FastPaths_And_ParallelCosts_MatchSerial()
        {
            // Fast path A: compact scan-ordered single disc and multi-component discs
            var cases = new List<(DMesh3 mesh, IList<int> req)> {
                (MakeGridDisc(36, 36, 0.2, scanOrderVerts: true), null),
                (MakeMultiComponentDiscs(24, 24, scanOrderVerts: true), null),
                // Fast path B: non-scan-ordered single disc
                (MakeGridDisc(30, 30, 0.2, scanOrderVerts: false), null),
                // Required vertices force cut graph on a disc
                (MakeGridDisc(24, 24, 0.2, scanOrderVerts: true), new[] { 10, 200 }),
                // Genus-1 torus (needs defect & cuts)
                (MakeTorus(36, 24, 0.15, 7), null),
                // Cylinder (2 boundary loops, no defect needed)
                (MakeCylinder(36, 20), null),
            };

            // Sparse mesh with deleted corner triangle (non-compact)
            DMesh3 sparse = MakeGridDisc(20, 20, 0.1, scanOrderVerts: false);
            sparse.RemoveTriangle(0, bRemoveIsolatedVertices: false, bPreserveManifold: false);
            cases.Add((sparse, null));

            // Mesh with one flipped triangle (inconsistent winding)
            DMesh3 flipped = MakeGridDisc(20, 20, 0.1, scanOrderVerts: false);
            flipped.ReverseTriOrientation(5);
            cases.Add((flipped, null));

            // Bowtie vertex (two triangles touching at origin vertex)
            DMesh3 bowtie = new DMesh3();
            int bv0 = bowtie.AppendVertex(new Vector3d(0, 0, 0));
            int bv1 = bowtie.AppendVertex(new Vector3d(1, 0, 0));
            int bv2 = bowtie.AppendVertex(new Vector3d(0, 1, 0));
            int bv3 = bowtie.AppendVertex(new Vector3d(-1, 0, 0));
            int bv4 = bowtie.AppendVertex(new Vector3d(0, -1, 0));
            bowtie.AppendTriangle(bv0, bv1, bv2);
            bowtie.AppendTriangle(bv0, bv3, bv4);
            cases.Add((bowtie, null));

            foreach (var (mesh, req) in cases) {
                var par = RunWithParallelMode(false, 0, () => {
                    var c = new MeshDiscCut(mesh) { FeatureWeight = 0.5, RequiredVertices = req };
                    Assert.True(c.Compute(), c.Error);
                    return c;
                });
                var ser = RunWithParallelMode(true, 0, () => {
                    var c = new MeshDiscCut(mesh) { FeatureWeight = 0.5, RequiredVertices = req };
                    Assert.True(c.Compute(), c.Error);
                    return c;
                });
                var rev = RunWithParallelMode(true, -1, () => {
                    var c = new MeshDiscCut(mesh) { FeatureWeight = 0.5, RequiredVertices = req };
                    Assert.True(c.Compute(), c.Error);
                    return c;
                });
                AssertCutEqual(ser, par);
                AssertCutEqual(ser, rev);
                // Oracle check for disc fast paths: vertex/triangle numbering matches SplitAlongEdges
                if (req == null && par.InconsistentWindingEdges == 0 && par.Genus == 0 && par.InputBoundaryLoops == par.Components) {
                    int[] refToV, refToT;
                    var refMesh = MeshDiscCut.SplitAlongEdges(mesh, eid => false, out refToV, out refToT);
                    Assert.NotNull(refMesh);
                    Assert.Equal(refToV, par.CutToInputVertex);
                    Assert.Equal(refToT, par.CutToInputTriangle);
                }
                // Independence check: modifying CutMesh must not mutate input
                if (par.CutMesh.VertexCount > 0) {
                    int vid = par.CutMesh.VertexIndices().First();
                    Vector3d orig = mesh.GetVertex(par.CutToInputVertex[vid]);
                    par.CutMesh.SetVertex(vid, orig + new Vector3d(10, 0, 0));
                    Assert.Equal(orig, mesh.GetVertex(par.CutToInputVertex[vid]));
                }
            }
        }

        [Fact]
        public void UVOverlap_FlatGrid_Parallel_MatchesSerial()
        {
            // > 4096 triangles with mixed sizes, overlaps, inverted, and degenerate triangles
            DMesh3 m = MakeGridDisc(50, 50, 0.0, scanOrderVerts: true);
            var uv = new Vector2d[m.MaxVertexID];
            for (int v = 0; v < m.MaxVertexID; ++v) {
                Vector3d p = m.GetVertex(v);
                uv[v] = new Vector2d(p.x + 0.5, p.y + 0.5);
            }
            // Create overlapping region by folding a block of vertices
            for (int v = 0; v < 40; ++v)
                uv[v] = new Vector2d(uv[v].x + 0.35, uv[v].y + 0.35);
            // Create a degenerate triangle
            Index3i dt = m.GetTriangle(1200);
            uv[dt.b] = 0.5 * (uv[dt.a] + uv[dt.c]);
            // Create a large triangle spanning multiple grid levels
            Index3i lt = m.GetTriangle(2500);
            uv[lt.a] = new Vector2d(-1.0, -1.0);
            uv[lt.b] = new Vector2d(2.0, -1.0);
            uv[lt.c] = new Vector2d(0.5, 2.0);

            int prevThr = UVOverlap.ParallelTriangleThreshold;
            try {
                UVOverlap.ParallelTriangleThreshold = 1;
                var par = RunWithParallelMode(false, 0, () => UVOverlap.Compute(m, uv, 50));
                var rnd = RunWithParallelMode(true, 42, () => UVOverlap.Compute(m, uv, 50));
                var rev = RunWithParallelMode(true, -1, () => UVOverlap.Compute(m, uv, 50));
                UVOverlap.ParallelTriangleThreshold = int.MaxValue;
                var ser = RunWithParallelMode(true, 0, () => UVOverlap.Compute(m, uv, 50));

                Assert.True(par.OverlappingPairs > 0);
                Assert.True(par.InvertedTriangles > 0);
                Assert.True(par.DegenerateTriangles > 0);
                Assert.Equal(ser.OverlappingPairs, par.OverlappingPairs);
                Assert.Equal(ser.InvertedTriangles, par.InvertedTriangles);
                Assert.Equal(ser.DegenerateTriangles, par.DegenerateTriangles);
                Assert.Equal(ser.InvertedTriangleIds, par.InvertedTriangleIds);
                Assert.Equal(ser.DegenerateTriangleIds, par.DegenerateTriangleIds);
                Assert.Equal(ser.Pairs, par.Pairs);
                Assert.Equal(ser.Pairs, rnd.Pairs);
                Assert.Equal(ser.Pairs, rev.Pairs);

                // Filter path stays safe and exact
                UVOverlap.ParallelTriangleThreshold = 1;
                var filtered = UVOverlap.Compute(m, uv, 100, (a, b) => (a + b) % 2 == 0);
                Assert.True(filtered.OverlappingPairs < par.OverlappingPairs);
                Assert.All(filtered.Pairs, p => Assert.Equal(0, (p.a + p.b) % 2));
            } finally {
                UVOverlap.ParallelTriangleThreshold = prevThr;
            }
        }

        [Fact]
        public void ParamMesh_And_Distortion_MatchSerial()
        {
            DMesh3 m = MakeGridDisc(40, 40, 0.25, scanOrderVerts: true);
            m.RemoveTriangle(10, bRemoveIsolatedVertices: false, bPreserveManifold: false);
            m.RemoveTriangle(250, bRemoveIsolatedVertices: true, bPreserveManifold: false);
            // Make one triangle degenerate
            Index3i deg = m.GetTriangle(500);
            m.SetVertex(deg.b, 0.5 * (m.GetVertex(deg.a) + m.GetVertex(deg.c)));

            var uv = new Vector2d[m.MaxVertexID];
            for (int v = 0; v < m.MaxVertexID; ++v)
                if (m.IsVertex(v)) {
                    Vector3d p = m.GetVertex(v);
                    uv[v] = new Vector2d(p.x * 1.3, p.y * 0.8 + 0.1 * p.z);
                }

            var pmPar = RunWithParallelMode(false, 0, () => new ParamMesh(m));
            var pmSer = RunWithParallelMode(true, 0, () => new ParamMesh(m));
            Assert.True(pmPar.Valid);
            Assert.Equal(pmSer.EulerCharacteristic, pmPar.EulerCharacteristic);
            Assert.Equal(pmSer.Components, pmPar.Components);
            Assert.Equal(pmSer.BoundaryLoops.Count, pmPar.BoundaryLoops.Count);
            for (int i = 0; i < pmSer.BoundaryLoops.Count; ++i)
                Assert.Equal(pmSer.BoundaryLoops[i], pmPar.BoundaryLoops[i]);
            Assert.Equal(pmSer.IsBoundary, pmPar.IsBoundary);

            int prevDistThr = ParameterizationDistortion.ParallelTriangleThreshold;
            try {
                ParameterizationDistortion.ParallelTriangleThreshold = 1;
                var dPar = RunWithParallelMode(false, 0, () => ParameterizationDistortion.Compute(m, uv));
                var dRev = RunWithParallelMode(true, -1, () => ParameterizationDistortion.Compute(m, uv));
                ParameterizationDistortion.ParallelTriangleThreshold = int.MaxValue;
                var dSer = RunWithParallelMode(true, 0, () => ParameterizationDistortion.Compute(m, uv));
                Assert.Equal(DistortionBits(dSer), DistortionBits(dPar));
                Assert.Equal(DistortionBits(dSer), DistortionBits(dRev));
            } finally {
                ParameterizationDistortion.ParallelTriangleThreshold = prevDistThr;
            }

            // Boundary bowtie error still caught
            var bt = new DMesh3();
            int v0 = bt.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = bt.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = bt.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = bt.AppendVertex(new Vector3d(-1, 0, 0));
            int v4 = bt.AppendVertex(new Vector3d(0, -1, 0));
            bt.AppendTriangle(v0, v1, v2);
            bt.AppendTriangle(v0, v3, v4);
            var pmBt = new ParamMesh(bt);
            Assert.Equal(ParameterizationStatus.InvalidMesh, pmBt.Status);
            Assert.Contains("bowtie", pmBt.Error);
        }

        [Fact]
        public void SparseCholesky_ParallelCompress_And_Precompressed_BitIdentical()
        {
            const int N = 1600;
            var entries = new List<(int r, int c, double v)>();
            var rnd = new Random(12345);
            for (int i = 0; i < N; ++i) {
                entries.Add((i, i, 10.0 + rnd.NextDouble()));
                if (i + 1 < N) {
                    double w = -0.5 - 0.1 * rnd.NextDouble();
                    entries.Add((i + 1, i, w));
                    // Duplicate entries in shuffled order to verify exact ascending-e sum order
                    entries.Add((i + 1, i, 1e-16 * (i % 7 + 1)));
                    entries.Add((i, i, 0.5));
                }
                if (i + 40 < N)
                    entries.Add((i + 40, i, -0.3 - 0.05 * rnd.NextDouble()));
            }
            // Add enough entries to exceed m >= 8192
            for (int i = 0; i < N; ++i) {
                entries.Add((i, i, 1.0));
                entries.Add((i, i, 2e-15 * ((i * 13) % 11)));
                entries.Add((i, i, 3e-16));
            }
            Assert.True(entries.Count >= 8192);

            SparseCholesky Build(bool serial, int order)
            {
                return RunWithParallelMode(serial, order, () => {
                    var s = new SparseCholesky(N);
                    s.Reserve(entries.Count);
                    foreach (var e in entries) s.Add(e.r, e.c, e.v);
                    Assert.True(s.Factorize(), s.Error);
                    return s;
                });
            }

            int prevMinN = SparseCholesky.ParallelCompressMinN;
            int prevMinM = SparseCholesky.ParallelCompressMinM;
            SparseCholesky ser, par, rev;
            try {
                SparseCholesky.ParallelCompressMinN = int.MaxValue;
                SparseCholesky.ParallelCompressMinM = int.MaxValue;
                ser = Build(true, 0);
                SparseCholesky.ParallelCompressMinN = 1;
                SparseCholesky.ParallelCompressMinM = 1;
                par = Build(false, 0);
                rev = Build(true, -1);
            } finally {
                SparseCholesky.ParallelCompressMinN = prevMinN;
                SparseCholesky.ParallelCompressMinM = prevMinM;
            }

            Assert.Equal(ser.FactorValues.Length, par.FactorValues.Length);
            for (int i = 0; i < ser.FactorValues.Length; ++i) {
                Assert.Equal(B(ser.FactorValues[i]), B(par.FactorValues[i]));
                Assert.Equal(B(ser.FactorValues[i]), B(rev.FactorValues[i]));
            }

            double[] rhs = Enumerable.Range(0, N).Select(i => Math.Sin(i * 0.17)).ToArray();
            double[] xSer = new double[N], xPar = new double[N];
            ser.Solve(rhs, xSer);
            par.Solve(rhs, xPar);
            for (int i = 0; i < N; ++i)
                Assert.Equal(B(xSer[i]), B(xPar[i]));

            // FactorizePrecompressed must match Clear/Add/Factorize bit-for-bit
            int nnz = par.CompressedRow.Length;
            double[] newVal = new double[nnz];
            int[] slotOf = par.EntrySlots;
            var newEntries = new double[entries.Count];
            for (int e = 0; e < entries.Count; ++e) {
                newEntries[e] = entries[e].v * (entries[e].r == entries[e].c ? 1.5 : 0.9);
                newVal[slotOf[e]] += newEntries[e];
            }
            var refChol = new SparseCholesky(N);
            foreach (var e in entries) refChol.Add(e.r, e.c, e.v);
            Assert.True(refChol.Factorize());
            refChol.Clear();
            for (int e = 0; e < entries.Count; ++e) refChol.Add(entries[e].r, entries[e].c, newEntries[e]);
            Assert.True(refChol.Factorize());

            Assert.True(par.FactorizePrecompressed(newVal));
            for (int i = 0; i < refChol.FactorValues.Length; ++i)
                Assert.Equal(B(refChol.FactorValues[i]), B(par.FactorValues[i]));

            // Non-finite entry rejected cleanly by FactorizePrecompressed
            newVal[0] = double.NaN;
            Assert.False(par.FactorizePrecompressed(newVal));
            Assert.Contains("not finite", par.Error);
        }

        [Fact]
        public void BoundaryFirstFlattening_AllModes_BitIdentical()
        {
            DMesh3 m = MakeGridDisc(36, 36, 0.35, scanOrderVerts: true);
            // Make one degenerate triangle to exercise cached MollifiedCotangents
            Index3i deg = m.GetTriangle(300);
            m.SetVertex(deg.b, 0.5 * (m.GetVertex(deg.a) + m.GetVertex(deg.c)));

            var modes = new[] {
                (BoundaryFirstFlattening.BoundaryModes.MinimalAreaDistortion, BoundaryFirstFlattening.ExtensionModes.Conformal),
                (BoundaryFirstFlattening.BoundaryModes.MinimalAreaDistortion, BoundaryFirstFlattening.ExtensionModes.Harmonic),
                (BoundaryFirstFlattening.BoundaryModes.Disk, BoundaryFirstFlattening.ExtensionModes.Conformal),
                (BoundaryFirstFlattening.BoundaryModes.TargetScaleFactors, BoundaryFirstFlattening.ExtensionModes.Conformal),
                (BoundaryFirstFlattening.BoundaryModes.TargetAngles, BoundaryFirstFlattening.ExtensionModes.Conformal),
            };

            foreach (var (bm, em) in modes) {
                Dictionary<int, double> ts = null, ta = null;
                if (bm == BoundaryFirstFlattening.BoundaryModes.TargetScaleFactors) {
                    ts = new Dictionary<int, double>();
                    foreach (int v in m.VertexIndices())
                        if (m.IsBoundaryVertex(v)) ts[v] = 0.1 * Math.Sin(v * 0.2);
                } else if (bm == BoundaryFirstFlattening.BoundaryModes.TargetAngles) {
                    ta = new Dictionary<int, double>();
                    int[] bverts = m.VertexIndices().Where(v => m.IsBoundaryVertex(v)).ToArray();
                    foreach (int v in bverts) ta[v] = 2.0 * Math.PI / bverts.Length;
                }

                ParameterizationResult Run(bool serial, int order) => RunWithParallelMode(serial, order, () => {
                    var bff = new BoundaryFirstFlattening(m) {
                        BoundaryMode = bm, Extension = em,
                        TargetScaleFactors = ts, TargetAngles = ta, ScaleToSurfaceArea = true
                    };
                    return bff.Compute();
                });

                var ser = Run(true, 0);
                var par = Run(false, 0);
                var rev = Run(true, -1);
                Assert.Equal(ser.Status, par.Status);
                Assert.Equal(ser.Status, rev.Status);
                Assert.NotNull(ser.UV);
                AssertUVEqual(ser.UV, par.UV);
                AssertUVEqual(ser.UV, rev.UV);
                Assert.Equal(DistortionBits(ser.Distortion), DistortionBits(par.Distortion));
                Assert.Equal(DistortionBits(ser.Distortion), DistortionBits(rev.Distortion));
            }
        }

        [Fact]
        public void SLIM_LargeDisc_BitIdentical_And_DegenerateHandled()
        {
            DMesh3 m = MakeGridDisc(34, 34, 0.55, scanOrderVerts: true);
            // Add a degenerate triangle to exercise ProxyPlan degenerate branch
            Index3i deg = m.GetTriangle(100);
            m.SetVertex(deg.b, 0.5 * (m.GetVertex(deg.a) + m.GetVertex(deg.c)));

            ParameterizationResult Run(bool serial, int order) => RunWithParallelMode(serial, order, () => {
                var slim = new SLIMParameterization(m) {
                    StartMap = SLIMParameterization.StartMaps.Tutte,
                    MaxIterations = 35,
                    ReuseFactorization = true
                };
                return slim.Compute();
            });

            int prevSlimThr = SLIMParameterization.ParallelTriangleThreshold;
            ParameterizationResult ser, par, rev, rnd;
            try {
                SLIMParameterization.ParallelTriangleThreshold = int.MaxValue;
                ser = Run(true, 0);
                SLIMParameterization.ParallelTriangleThreshold = 1;
                par = Run(false, 0);
                rev = Run(true, -1);
                rnd = Run(true, 99);
            } finally {
                SLIMParameterization.ParallelTriangleThreshold = prevSlimThr;
            }
            Assert.True(ser.Succeeded, ser.Error);
            Assert.Equal(ser.Iterations, par.Iterations);
            Assert.Equal(ser.Converged, par.Converged);
            Assert.Equal(B(ser.Energy), B(par.Energy));
            Assert.Equal(B(ser.Energy), B(rev.Energy));
            Assert.Equal(B(ser.Energy), B(rnd.Energy));
            AssertUVEqual(ser.UV, par.UV);
            AssertUVEqual(ser.UV, rev.UV);
            AssertUVEqual(ser.UV, rnd.UV);
            Assert.Equal(DistortionBits(ser.Distortion), DistortionBits(par.Distortion));
            Assert.All(par.UV, p => Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y)));
            Assert.Equal(0, par.Distortion.FlippedTriangles);
        }

        [Fact]
        public void UVAtlasGenerator_EndToEnd_BitIdentical_ScaleInvariant_And_Reusable()
        {
            DMesh3 m1 = MakeTorus(64, 48, 0.12, 11, scale: 1.0);
            DMesh3 mScaled = MakeTorus(64, 48, 0.12, 11, scale: 256.0);
            DMesh3 mDown = MakeTorus(64, 48, 0.12, 11, scale: 1.0 / 256.0);

            UVAtlasGenerator Run(DMesh3 mesh, bool serial, int order) => RunWithParallelMode(serial, order, () => {
                var g = new UVAtlasGenerator(mesh) { Pack = true, Padding = 0.005, Method = UVAtlasGenerator.Methods.Charts };
                Assert.True(g.Compute(), g.Error);
                return g;
            });

            var ser = Run(m1, true, 0);
            var par = Run(m1, false, 0);
            var rev = Run(m1, true, -1);

            Assert.Equal(UVAtlasStatus.Success, par.Status);
            Assert.Equal(0, par.Overlap.OverlappingPairs);
            Assert.Equal(0, par.Overlap.InvertedTriangles);
            Assert.Equal(ser.ChartCount, par.ChartCount);
            Assert.Equal(B(ser.Coverage), B(par.Coverage));
            Assert.Equal(B(ser.Coverage), B(rev.Coverage));
            AssertUVEqual(ser.UV, par.UV);
            AssertUVEqual(ser.UV, rev.UV);
            Assert.Equal(DistortionBits(ser.Distortion), DistortionBits(par.Distortion));

            // 2^k scale invariance
            var up = Run(mScaled, false, 0);
            var dn = Run(mDown, false, 0);
            Assert.Equal(par.ChartCount, up.ChartCount);
            Assert.Equal(par.ChartCount, dn.ChartCount);
            AssertUVEqual(par.UV, up.UV);
            AssertUVEqual(par.UV, dn.UV);

            // Reuse same generator instance
            var gReuse = new UVAtlasGenerator(m1) { Pack = true, Padding = 0.005, Method = UVAtlasGenerator.Methods.Charts };
            Assert.True(gReuse.Compute(), gReuse.Error);
            Vector2d[] firstUV = (Vector2d[])gReuse.UV.Clone();
            Assert.True(gReuse.Compute(), gReuse.Error);
            AssertUVEqual(firstUV, gReuse.UV);
        }
    }
}
