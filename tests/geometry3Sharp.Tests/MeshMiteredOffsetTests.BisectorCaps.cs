// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, topology, invariance, reuse, and determinism tests for #2299
    /// (exact distributive-law bisector-cap decomposition in <see cref="MeshMiteredOffset"/>
    /// DoubleSided mode). Uses public APIs only so tools/new_tests_on_base.py can compile and
    /// run this file directly against origin/master and observe the piece-budget regressions fail.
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
            // On origin/master without bisector-cap decomposition, SingleSphere(ev=6) DoubleSided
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

            double vol = SignedVolume(op.Result);
            double analytic = (4.0 / 3.0) * Math.PI * (Math.Pow(0.62, 3) - Math.Pow(0.58, 3));
            Assert.True(Math.Abs(vol - analytic) / analytic < 0.03,
                $"shell volume {vol:F6} drifted from sphere shell {analytic:F6}");
        }

        [Fact]
        public void DoubleSided_TwoIntersectingSpheres_Ev6_FitsTightPieceBudget_AndProducesCleanShell()
        {
            // #2299 reproducer at ev=6: origin/master emits ~288,236 pieces (exceeding MaxPieces=150,000);
            // bisector-cap decomposition cuts it below 100,000 pieces.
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
            Assert.InRange(SignedVolume(op.Result), 0.252, 0.254);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void DoubleSided_TwoIntersectingSpheres_Ev12_FitsPieceBudget_AndProducesCleanShell()
        {
            // Exact #2299 reproducer (ev=12): origin/master emits ~1,645,228 pieces (~36 s);
            // bisector-cap decomposition emits ~248,248 pieces (~6 s).
            DMesh3 twoSpheres = MakeTwoIntersectingSpheres(edgeVertices: 12);
            var op = new MeshMiteredOffset {
                Mesh = twoSpheres,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02,
                MaxPieces = 400_000,
                SafeRounding = true
            };
            Assert.True(op.Compute(), $"status={op.Status} error={op.Error}");
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanClosedFinite(op.Result, "TwoSpheres ev=12 DoubleSided");
            Assert.InRange(SignedVolume(op.Result), 0.255, 0.257);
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

            // 2. Torus (hyperbolic saddle region + elliptic outer region)
            DMesh3 torus = MakeTorus(majorSegs: 12, minorSegs: 10);
            var torusOp = new MeshMiteredOffset {
                Mesh = torus,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(torusOp.Compute(), $"torus: {torusOp.Status} {torusOp.Error}");
            AssertCleanClosedFinite(torusOp.Result, "Torus DoubleSided");

            // 3. Open curved hemisphere (interior bisector caps + standard open-rim border)
            DMesh3 hemi = MakeOpenHemisphere(edgeVertices: 6, radius: 0.6);
            var hemiOp = new MeshMiteredOffset {
                Mesh = hemi,
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = 0.02
            };
            Assert.True(hemiOp.Compute(), $"hemisphere: {hemiOp.Status} {hemiOp.Error}");
            AssertCleanClosedFinite(hemiOp.Result, "OpenHemisphere DoubleSided");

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
        }

        [Fact]
        public void DoubleSided_BisectorCaps_SimilarityInvariance_Permutation_Reuse_AndDeterminism()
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
            double v0 = SignedVolume(baseline.Result);

            // 1. Similarity.All() (exact 2^k scale/translation/axis-rotation/mirror + arbitrary rigid frames)
            foreach (Similarity sim in Similarity.All()) {
                var op = new MeshMiteredOffset {
                    Mesh = Invariance.Transformed(sphere, sim),
                    Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                    Distance = sim.ApplyLength(d)
                };
                Assert.True(op.Compute(), $"{sim.Name}: {op.Status} {op.Error}");
                AssertCleanClosedFinite(op.Result, $"sphere {sim.Name}");
                DMesh3 back = Invariance.MappedBack(op.Result, sim);
                double volRel = Math.Abs(SignedVolume(back) - v0) / v0;
                Assert.True(volRel < 1e-5, $"{sim.Name}: volume relDiff={volRel:E3}");
                double surfDist = Math.Max(
                    MaxVertexToSurfaceDistance(baseline.Result, back),
                    MaxVertexToSurfaceDistance(back, baseline.Result));
                Assert.True(surfDist < 1e-4 * d, $"{sim.Name}: surface drift={surfDist:E3}");
                if (sim.IsExact)
                    Assert.Equal("", Invariance.Difference(baseline.Result, back));
            }

            // 2. Vertex and triangle ID permutation invariance
            var permOp = new MeshMiteredOffset {
                Mesh = Invariance.Permuted(sphere, seed: 42),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d
            };
            Assert.True(permOp.Compute(), permOp.Error);
            AssertCleanClosedFinite(permOp.Result, "sphere permuted");
            Assert.True(Math.Abs(SignedVolume(permOp.Result) - v0) / v0 < 1e-7);
            Assert.True(Math.Max(
                MaxVertexToSurfaceDistance(baseline.Result, permOp.Result),
                MaxVertexToSurfaceDistance(permOp.Result, baseline.Result)) < 1e-9);

            // 3. Instance reuse across modes & meshes (verifies clean state reset + exact repeat)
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

            // 4. Determinism on two intersecting spheres
            DMesh3 two = MakeTwoIntersectingSpheres(edgeVertices: 4);
            var det1 = new MeshMiteredOffset { Mesh = new DMesh3(two), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d };
            var det2 = new MeshMiteredOffset { Mesh = new DMesh3(two), Mode = MeshMiteredOffset.OffsetModes.DoubleSided, Distance = d };
            Assert.True(det1.Compute(), det1.Error);
            Assert.True(det2.Compute(), det2.Error);
            AssertCleanClosedFinite(det1.Result, "two spheres det1");
            Assert.Equal("", Invariance.Difference(det1.Result, det2.Result));

            // 5. Cancellation stops cleanly before emitting a result
            var cancelled = new MeshMiteredOffset {
                Mesh = new DMesh3(sphere),
                Mode = MeshMiteredOffset.OffsetModes.DoubleSided,
                Distance = d,
                Cancellation = new System.Threading.CancellationToken(canceled: true)
            };
            Assert.False(cancelled.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, cancelled.Status);
            Assert.Null(cancelled.Result);
        }
    }
}
