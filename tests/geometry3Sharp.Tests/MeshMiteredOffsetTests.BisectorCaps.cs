// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, topology, invariance, reuse, and determinism tests for #2299 / #2464
    /// (shared-wall bisector-cap cells with bit-exact wall cancellation in <see cref="MeshMiteredOffset"/>
    /// closed DoubleSided mode). Uses public APIs only so tools/new_tests_on_base.py can compile and
    /// run this file directly against origin/master and observe the piece-budget and off-plane regressions fail.
    /// </summary>
    public class MeshMiteredOffsetTests_BisectorCaps
    {
        static DMesh3 MakeSingleSphere(int edgeVertices, double radius = 0.6)
        {
            return new Sphere3Generator_NormalizedCube {
                Radius = radius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeOpenWaveSheet(int nx, int ny)
        {
            var m = new DMesh3();
            var v = new int[nx + 1, ny + 1];
            for (int i = 0; i <= nx; ++i) {
                double x = -1.0 + 2.0 * i / nx;
                for (int j = 0; j <= ny; ++j) {
                    double y = -1.0 + 2.0 * j / ny;
                    double z = 0.25 * Math.Sin(Math.PI * x) * Math.Cos(Math.PI * y);
                    v[i, j] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    m.AppendTriangle(v[i, j], v[i + 1, j], v[i + 1, j + 1]);
                    m.AppendTriangle(v[i, j], v[i + 1, j + 1], v[i, j + 1]);
                }
            }
            return m;
        }

        static DMesh3 MakeTwoIntersectingSpheres(int edgeVertices)
        {
            DMesh3 s1 = MakeSingleSphere(edgeVertices, 0.6);
            DMesh3 s2 = MakeSingleSphere(edgeVertices, 0.5);
            MeshTransforms.Translate(s2, new Vector3d(0.7, 0.2, 0.1));
            var eb = new ExactMeshBoolean(s1, s2, ExactMeshBoolean.Operations.Union);
            Assert.True(eb.Compute() && eb.Status == ExactMeshBoolean.BooleanStatus.Success, eb.Error);
            return eb.Result;
        }

        static DMesh3 MakeIcosphere(int subdivisions, double radius = 0.6)
        {
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            Vector3d[] raw = {
                new Vector3d(-1,  phi, 0), new Vector3d( 1,  phi, 0), new Vector3d(-1, -phi, 0), new Vector3d( 1, -phi, 0),
                new Vector3d( 0, -1,  phi), new Vector3d( 0,  1,  phi), new Vector3d( 0, -1, -phi), new Vector3d( 0,  1, -phi),
                new Vector3d( phi, 0, -1), new Vector3d( phi, 0,  1), new Vector3d(-phi, 0, -1), new Vector3d(-phi, 0,  1)
            };
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            var verts = new List<Vector3d>(raw.Length);
            for (int i = 0; i < raw.Length; ++i)
                verts.Add(raw[i].Normalized * radius);
            var tris = new List<Index3i>(20);
            for (int i = 0; i < 20; ++i)
                tris.Add(new Index3i(faces[i, 0], faces[i, 1], faces[i, 2]));

            for (int s = 0; s < subdivisions; ++s) {
                var midCache = new Dictionary<(int, int), int>();
                int Mid(int a, int b)
                {
                    var k = a < b ? (a, b) : (b, a);
                    if (midCache.TryGetValue(k, out int id)) return id;
                    Vector3d p = (verts[a] + verts[b]).Normalized * radius;
                    id = verts.Count;
                    verts.Add(p);
                    midCache[k] = id;
                    return id;
                }
                var next = new List<Index3i>(tris.Count * 4);
                for (int i = 0; i < tris.Count; ++i) {
                    Index3i f = tris[i];
                    int ab = Mid(f.a, f.b), bc = Mid(f.b, f.c), ca = Mid(f.c, f.a);
                    next.Add(new Index3i(f.a, ab, ca));
                    next.Add(new Index3i(f.b, bc, ab));
                    next.Add(new Index3i(f.c, ca, bc));
                    next.Add(new Index3i(ab, bc, ca));
                }
                tris = next;
            }

            var mesh = new DMesh3();
            for (int i = 0; i < verts.Count; ++i) mesh.AppendVertex(verts[i]);
            for (int i = 0; i < tris.Count; ++i) mesh.AppendTriangle(tris[i]);
            return mesh;
        }

        static DMesh3 MakeTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.35)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j;
                    int b = i1 * minorSegs + j;
                    int c = i1 * minorSegs + j1;
                    int d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static DMesh3 MakeOpenHemisphere(int edgeVertices, double radius = 0.6)
        {
            DMesh3 sphere = MakeSingleSphere(edgeVertices, radius);
            var hemi = new DMesh3();
            var vmap = new Dictionary<int, int>();
            int MapV(int vid)
            {
                if (!vmap.TryGetValue(vid, out int nid)) {
                    nid = hemi.AppendVertex(sphere.GetVertex(vid));
                    vmap[vid] = nid;
                }
                return nid;
            }
            foreach (int tid in sphere.TriangleIndices()) {
                Index3i f = sphere.GetTriangle(tid);
                Vector3d c = (sphere.GetVertex(f.a) + sphere.GetVertex(f.b) + sphere.GetVertex(f.c)) / 3.0;
                if (c.z >= 0.0)
                    hemi.AppendTriangle(MapV(f.a), MapV(f.b), MapV(f.c));
            }
            return hemi;
        }

        static double SignedVolume(DMesh3 mesh)
        {
            double v = 0.0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(tid);
                v += mesh.GetVertex(f.a).Dot(mesh.GetVertex(f.b).Cross(mesh.GetVertex(f.c)));
            }
            return v / 6.0;
        }

        static void AssertCleanClosedFinite(DMesh3 mesh, string context)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, $"{context}: empty mesh");
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z),
                    $"{context}: non-finite vertex {vid}");
            }
            string reason = MeshRobustRepair.NotCleanReason(mesh, true);
            Assert.True(string.IsNullOrEmpty(reason), $"{context}: NotCleanReason='{reason}'");
            Assert.True(SignedVolume(mesh) > 0.0, $"{context}: non-positive volume");
        }

        static void AssertContainmentOraclePasses(DMesh3 input, DMesh3 result, double d, double miterLimit, string context)
        {
            var report = MiteredOffsetOracle.CheckSampledContainment(
                input, result, MeshMiteredOffset.OffsetModes.DoubleSided, d, miterLimit);
            Assert.True(report.Passed, $"{context}: containment oracle failed: {report.FailureSummary}");
        }

        static double MaxOffShiftedFacePlaneDistance(DMesh3 input, DMesh3 result, double d)
        {
            var planes = new List<(Vector3d n, Vector3d p0)>(input.TriangleCount);
            foreach (int tid in input.TriangleIndices()) {
                Index3i f = input.GetTriangle(tid);
                Vector3d a = input.GetVertex(f.a), b = input.GetVertex(f.b), c = input.GetVertex(f.c);
                Vector3d cr = (b - a).Cross(c - a);
                double len = cr.Length;
                if (len > 1e-18)
                    planes.Add((cr / len, a));
            }
            double maxErr = 0.0;
            foreach (int tid in result.TriangleIndices()) {
                Index3i f = result.GetTriangle(tid);
                Vector3d a = result.GetVertex(f.a), b = result.GetVertex(f.b), c = result.GetVertex(f.c);
                double best = double.PositiveInfinity;
                for (int i = 0; i < planes.Count; ++i) {
                    var (n, p0) = planes[i];
                    double da = n.Dot(a - p0), db = n.Dot(b - p0), dc = n.Dot(c - p0);
                    double errPos = Math.Max(Math.Abs(da - d), Math.Max(Math.Abs(db - d), Math.Abs(dc - d)));
                    if (errPos < best) best = errPos;
                    double errNeg = Math.Max(Math.Abs(da + d), Math.Max(Math.Abs(db + d), Math.Abs(dc + d)));
                    if (errNeg < best) best = errNeg;
                }
                if (best > maxErr) maxErr = best;
            }
            return maxErr;
        }

        static double MaxVertexToSurfaceDistance(DMesh3 a, DMesh3 b)
        {
            var tree = new DMeshAABBTree3(b, autoBuild: true);
            double maxD = 0.0;
            foreach (int vid in a.VertexIndices()) {
                Vector3d p = a.GetVertex(vid);
                int nearT = tree.FindNearestTriangle(p);
                Assert.True(nearT != DMesh3.InvalidID);
                double d = Math.Sqrt(MeshQueries.TriDistanceSqr(b, nearT, p));
                if (d > maxD) maxD = d;
            }
            return maxD;
        }

        [Fact]
        public void DoubleSided_SingleSphere_FitsTightPieceBudget_AndProducesCleanShell()
        {
            // On origin/master without bisector-cap cells, SingleSphere(ev=6) DoubleSided
            // emits > 120,000 arrangement pieces; with bisector caps it emits ~2,184 pieces.
            DMesh3 sphere = MakeSingleSphere(edgeVertices: 6, radius: 0.6);
            var op = new MeshMiteredOffset {
                Mesh = sphere,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                MaxPieces = 10_000,
                SafeRounding = true
            };
            Assert.True(op.Compute(), $"status={op.Status} error={op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanClosedFinite(op.Result, "SingleSphere ev=6 DoubleSided");
            AssertContainmentOraclePasses(sphere, op.Result, 0.02, op.MiterLimit, "SingleSphere ev=6 DoubleSided");

            double vol = SignedVolume(op.Result);
            double analytic = (4.0 / 3.0) * Math.PI * (Math.Pow(0.62, 3) - Math.Pow(0.58, 3));
            Assert.True(Math.Abs(vol - analytic) / analytic < 0.03,
                $"shell volume {vol:F6} drifted from sphere shell {analytic:F6}");
        }

        [Fact]
        public void DoubleSided_ClosedSmoothSphere_ZeroOffPlaneNotchFacets_FailsOnMaster()
        {
            // Coordinator N1: on closed smooth spheres in DoubleSided mode, bisector-cap cells eliminate the
            // legacy overlapping-prism off-plane corner-slab notch facets; every result triangle lies on an
            // input face plane shifted by +/-d within 1e-6 * d. Fails on origin/master where notch facets remain.
            foreach (var (ev, radius, d) in new[] { (6, 0.6, 0.06), (8, 1.0, 0.02) }) {
                DMesh3 sphere = MakeSingleSphere(edgeVertices: ev, radius: radius);
                var op = new MeshMiteredOffset {
                    Mesh = sphere,
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = d,
                    SafeRounding = true
                };
                Assert.True(op.Compute(), $"ev={ev} d={d}: status={op.Status} error={op.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
                AssertCleanClosedFinite(op.Result, $"CubeSphere ev={ev} d={d}");
                AssertContainmentOraclePasses(sphere, op.Result, d, op.MiterLimit, $"CubeSphere ev={ev} d={d}");

                double maxOffPlane = MaxOffShiftedFacePlaneDistance(sphere, op.Result, d);
                Assert.True(maxOffPlane < 1e-6 * d,
                    $"CubeSphere ev={ev} d={d}: off-plane facet error {maxOffPlane:E3} >= 1e-6*d ({1e-6 * d:E3})");
            }
        }

        [Fact]
        public void DoubleSided_CollapsedInwardSphere_FallsBackCleanly_KillsM12()
        {
            // Coordinator N3: on a regular icosahedron (20 faces, all 12 vertices pass Step 1 smooth-cone and
            // cap checks), d > inradius (r=0.4, inradius~0.318, d=0.33) flips every inward bisector polygon inside-out in
            // validate_core_bisector_face; Step 2 must reject those faces and fall back cleanly to the standard
            // path instead of failing in emit_core_bisector_face_cell (kills M12).
            DMesh3 ico = MakeIcosphere(subdivisions: 0, radius: 0.4);
            double d = 0.33;
            var op = new MeshMiteredOffset {
                Mesh = ico,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                SafeRounding = true
            };
            Assert.True(op.Compute(), $"status={op.Status} error={op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanClosedFinite(op.Result, "CollapsedInwardIcosahedron r=0.4 d=0.33");
            AssertContainmentOraclePasses(ico, op.Result, d, op.MiterLimit, "CollapsedInwardIcosahedron r=0.4 d=0.33");
        }

        [Fact]
        public void DoubleSided_OpenWaveSheet_ProducesCleanShell_AndPassesOracle()
        {
            // #2464 Option C: open sheets skip bisector caps cleanly and pass the containment oracle.
            DMesh3 sheet = MakeOpenWaveSheet(8, 8);
            double d = 0.05;
            var op = new MeshMiteredOffset {
                Mesh = sheet,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                SafeRounding = true
            };
            Assert.True(op.Compute(), $"status={op.Status} error={op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanClosedFinite(op.Result, "WaveSheet 8x8 DoubleSided");
            AssertContainmentOraclePasses(sheet, op.Result, d, op.MiterLimit, "WaveSheet 8x8 DoubleSided");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void DoubleSided_TwoIntersectingSpheres_Ev6_FitsTightPieceBudget_AndProducesCleanShell()
        {
            // #2299 reproducer at ev=6: origin/master emits ~288,236 pieces (exceeding MaxPieces=150,000);
            // bisector-cap cells cut it below 150,000 pieces (~3.4 s).
            DMesh3 twoSpheres = MakeTwoIntersectingSpheres(edgeVertices: 6);
            var op = new MeshMiteredOffset {
                Mesh = twoSpheres,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                MaxPieces = 150_000,
                SafeRounding = true
            };
            Assert.True(op.Compute(), $"status={op.Status} error={op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanClosedFinite(op.Result, "TwoSpheres ev=6 DoubleSided");
            AssertContainmentOraclePasses(twoSpheres, op.Result, 0.02, op.MiterLimit, "TwoSpheres ev=6 DoubleSided");
            Assert.InRange(SignedVolume(op.Result), 0.252, 0.254);
        }

        [Fact]
        public void DoubleSided_CurvedTopologies_Icosphere_Torus_OpenHemisphere_AndHybridBoxSphere()
        {
            // 1. Subdivided icosphere (strictly convex smooth mesh)
            DMesh3 ico = MakeIcosphere(subdivisions: 2, radius: 0.6);
            var icoOp = new MeshMiteredOffset {
                Mesh = ico,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                MaxPieces = 10_000
            };
            Assert.True(icoOp.Compute(), $"icosphere: {icoOp.Status} {icoOp.Error}");
            AssertCleanClosedFinite(icoOp.Result, "Icosphere DoubleSided");
            AssertContainmentOraclePasses(ico, icoOp.Result, 0.02, icoOp.MiterLimit, "Icosphere DoubleSided");

            // 2. Torus (hyperbolic saddle region + elliptic outer region)
            DMesh3 torus = MakeTorus(majorSegs: 12, minorSegs: 10);
            var torusOp = new MeshMiteredOffset {
                Mesh = torus,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(torusOp.Compute(), $"torus: {torusOp.Status} {torusOp.Error}");
            AssertCleanClosedFinite(torusOp.Result, "Torus DoubleSided");
            AssertContainmentOraclePasses(torus, torusOp.Result, 0.02, torusOp.MiterLimit, "Torus DoubleSided");

            // 3. Open curved hemisphere (open mesh: stays on standard path)
            DMesh3 hemi = MakeOpenHemisphere(edgeVertices: 4, radius: 0.6);
            var hemiOp = new MeshMiteredOffset {
                Mesh = hemi,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(hemiOp.Compute(), $"hemisphere: {hemiOp.Status} {hemiOp.Error}");
            AssertCleanClosedFinite(hemiOp.Result, "OpenHemisphere DoubleSided");
            AssertContainmentOraclePasses(hemi, hemiOp.Result, 0.02, hemiOp.MiterLimit, "OpenHemisphere DoubleSided");

            // 4. Hybrid sharp box unioned with smooth sphere
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.45, 0, 0), new Vector3d(0.4, 0.4, 0.4)) }
                .Generate().MakeDMesh();
            DMesh3 sphere = MakeSingleSphere(edgeVertices: 4, radius: 0.55);
            var unionOp = new ExactMeshBoolean(sphere, box, ExactMeshBoolean.Operations.Union);
            Assert.True(unionOp.Compute(), unionOp.Error);
            var hybridOp = new MeshMiteredOffset {
                Mesh = unionOp.Result,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(hybridOp.Compute(), $"hybrid: {hybridOp.Status} {hybridOp.Error}");
            AssertCleanClosedFinite(hybridOp.Result, "HybridBoxSphere DoubleSided");
            AssertContainmentOraclePasses(unionOp.Result, hybridOp.Result, 0.02, hybridOp.MiterLimit, "HybridBoxSphere DoubleSided");
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void DoubleSided_BisectorCaps_SimilarityInvariance_AllFrames()
        {
            DMesh3 sphere = MakeSingleSphere(edgeVertices: 4, radius: 0.6);
            double d = 0.02;
            var baseline = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(baseline.Compute(), baseline.Error);
            AssertCleanClosedFinite(baseline.Result, "sphere baseline");
            AssertContainmentOraclePasses(sphere, baseline.Result, d, baseline.MiterLimit, "sphere baseline");
            double v0 = SignedVolume(baseline.Result);

            foreach (Similarity sim in Similarity.All()) {
                var op = new MeshMiteredOffset {
                    Mesh = Invariance.Transformed(sphere, sim),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = sim.ApplyLength(d)
                };
                Assert.True(op.Compute(), $"{sim.Name}: {op.Status} {op.Error}");
                AssertCleanClosedFinite(op.Result, $"sphere {sim.Name}");
                DMesh3 back = Invariance.MappedBack(op.Result, sim);
                AssertContainmentOraclePasses(sphere, back, d, op.MiterLimit, $"sphere {sim.Name}");
                double volRel = Math.Abs(SignedVolume(back) - v0) / v0;
                Assert.True(volRel < 1e-5, $"{sim.Name}: volume relDiff={volRel:E3}");
                double surfDist = Math.Max(
                    MaxVertexToSurfaceDistance(baseline.Result, back),
                    MaxVertexToSurfaceDistance(back, baseline.Result));
                Assert.True(surfDist < 1e-4 * d, $"{sim.Name}: surface drift={surfDist:E3}");
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(baseline.Result, back));
            }
        }

        [Fact]
        public void DoubleSided_BisectorCaps_Permutation_Reuse_Determinism_AndCancellation()
        {
            DMesh3 sphere = MakeSingleSphere(edgeVertices: 4, radius: 0.6);
            double d = 0.02;
            var baseline = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(baseline.Compute(), baseline.Error);
            AssertCleanClosedFinite(baseline.Result, "sphere baseline");
            AssertContainmentOraclePasses(sphere, baseline.Result, d, baseline.MiterLimit, "sphere baseline");
            double v0 = SignedVolume(baseline.Result);

            // 1. Vertex and triangle ID permutation invariance
            var permOp = new MeshMiteredOffset {
                Mesh = Invariance.Permuted(sphere, seed: 42),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(permOp.Compute(), permOp.Error);
            AssertCleanClosedFinite(permOp.Result, "sphere permuted");
            AssertContainmentOraclePasses(sphere, permOp.Result, d, permOp.MiterLimit, "sphere permuted");
            Assert.True(Math.Abs(SignedVolume(permOp.Result) - v0) / v0 < 1e-7);
            Assert.True(Math.Max(
                MaxVertexToSurfaceDistance(baseline.Result, permOp.Result),
                MaxVertexToSurfaceDistance(permOp.Result, baseline.Result)) < 1e-9);

            // 2. Instance reuse across modes & meshes (verifies clean state reset + exact repeat)
            var reuse = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(reuse.Compute(), reuse.Error);
            DMesh3 firstRun = reuse.Result;
            Assert.Equal("", Invariance.Difference(baseline.Result, firstRun));

            reuse.Mesh = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            reuse.Mode = MeshMiteredOffset.OffsetModes.Outward;
            reuse.Distance = 0.05;
            Assert.True(reuse.Compute(), reuse.Error);
            AssertCleanClosedFinite(reuse.Result, "reuse outward box");

            reuse.Mesh = new DMesh3(sphere);
            reuse.Mode = MeshMiteredOffset.OffsetModes.DoubleSided;
            reuse.Distance = d;
            Assert.True(reuse.Compute(), reuse.Error);
            Assert.Equal("", Invariance.Difference(firstRun, reuse.Result));

            // 3. Determinism on two fresh instances
            var det1 = new MeshMiteredOffset { Mesh = new DMesh3(sphere), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d };
            var det2 = new MeshMiteredOffset { Mesh = new DMesh3(sphere), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d };
            Assert.True(det1.Compute(), det1.Error);
            Assert.True(det2.Compute(), det2.Error);
            AssertCleanClosedFinite(det1.Result, "sphere det1");
            Assert.Equal("", Invariance.Difference(det1.Result, det2.Result));

            // 4. Cancellation (pre-cancelled and mid-run) stops cleanly before emitting a result,
            //    and clearing Cancellation recovers bit-identically.
            var cancelled = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                Cancellation = new System.Threading.CancellationToken(canceled: true)
            };
            Assert.False(cancelled.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, cancelled.Status);
            Assert.Null(cancelled.Result);

            using (var cts = new System.Threading.CancellationTokenSource()) {
                var midCancel = new MeshMiteredOffset {
                    Mesh = MakeSingleSphere(edgeVertices: 12, radius: 1.0),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = 0.02,
                    Cancellation = cts.Token
                };
                cts.CancelAfter(1);
                bool finished = midCancel.Compute();
                if (!finished) {
                    Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, midCancel.Status);
                    Assert.Null(midCancel.Result);
                } else {
                    Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, midCancel.Status);
                    AssertCleanClosedFinite(midCancel.Result, "mid-cancel race completion");
                }
            }

            cancelled.Cancellation = System.Threading.CancellationToken.None;
            Assert.True(cancelled.Compute(), cancelled.Error);
            AssertCleanClosedFinite(cancelled.Result, "post-cancel recovery");
            Assert.Equal("", Invariance.Difference(baseline.Result, cancelled.Result));
        }
    }
}
