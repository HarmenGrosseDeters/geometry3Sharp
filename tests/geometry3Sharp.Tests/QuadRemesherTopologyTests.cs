using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2535 (reflection PR #3074 rank 6): behavioral tests for QuadRemesher closed-input topology refusal
    /// (Euler characteristic and connected-component count), using only symbols present on origin/master so
    /// tools/new_tests_on_base.py can compile and verify failure on base.
    /// </summary>
    public class QuadRemesherTopologyTests
    {
        static DMesh3 Sphere(double radius, Vector3d center, int n = 4)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n * 4 };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Torus(double majorR, double minorR, int major, int minor, Vector3d center)
        {
            var m = new DMesh3();
            var id = new int[major, minor];
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                    id[i, j] = m.AppendVertex(center + new Vector3d(
                        (majorR + minorR * Math.Cos(v)) * Math.Cos(u),
                        (majorR + minorR * Math.Cos(v)) * Math.Sin(u),
                        minorR * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int i2 = (i + 1) % major, j2 = (j + 1) % minor;
                    m.AppendTriangle(id[i, j], id[i2, j], id[i, j2]);
                    m.AppendTriangle(id[i2, j], id[i2, j2], id[i, j2]);
                }
            return m;
        }

        static DPolyMesh QuadCube(Vector3d origin, double size, int skipFace = -1)
        {
            var p = new DPolyMesh();
            for (int i = 0; i < 8; ++i)
                p.AppendVertex(origin + new Vector3d((i & 1) * size, ((i >> 1) & 1) * size, ((i >> 2) & 1) * size));
            int[][] faces = {
                new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 },
                new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 },
                new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 },
            };
            for (int f = 0; f < faces.Length; ++f)
                if (f != skipFace) p.AppendFace(faces[f], 0);
            return p;
        }

        static int InputComponents(DMesh3 m)
        {
            var mcc = new MeshConnectedComponents(m);
            mcc.FindConnectedT();
            return mcc.Count;
        }

        static int OutputComponents(DPolyMesh r)
        {
            DMesh3 tris = r.ToDMesh3(out int[] _);
            var mcc = new MeshConnectedComponents(tris);
            mcc.FindConnectedT();
            return mcc.Count;
        }

        static int UsedEuler(DMesh3 m)
        {
            int usedV = 0;
            foreach (int v in m.VertexIndices())
                if (m.GetVtxEdgeCount(v) > 0) ++usedV;
            return usedV - m.EdgeCount + m.TriangleCount;
        }

        // Procedural sphere (chi = 2) + tiny torus (chi = 0): closed, C = 2, total chi = 2 (mirrors Thingi10K 84623).
        static DMesh3 SpherePlusTinyTorus()
        {
            DMesh3 m = Sphere(1.0, Vector3d.Zero, n: 4);
            MeshEditor.Append(m, Torus(0.05, 0.015, 16, 8, new Vector3d(1.6, 0, 0)));
            Assert.True(m.IsClosed());
            Assert.Equal(2, InputComponents(m));
            Assert.Equal(2, UsedEuler(m));
            return m;
        }

        // Procedural sphere with narrow through-pinhole (genus 1, C = 1, chi = 0; mirrors Thingi10K 79241).
        static DMesh3 SphereWithMicroPinhole()
        {
            DMesh3 sp = Sphere(1.0, Vector3d.Zero, n: 4);
            var cg = new CappedCylinderGenerator { BaseRadius = 0.01f, TopRadius = 0.01f, Height = 3.0f, Slices = 16 };
            cg.Generate();
            DMesh3 cyl = cg.MakeDMesh();
            MeshTransforms.Translate(cyl, new Vector3d(0, -1.5, 0));
            var b = new ExactMeshBoolean(sp, cyl, ExactMeshBoolean.Operations.Difference);
            Assert.True(b.Compute());
            DMesh3 m = b.Result;
            Assert.True(m.IsClosed());
            Assert.Equal(1, InputComponents(m));
            Assert.Equal(0, UsedEuler(m));
            return m;
        }

        static ulong HashPoly(DPolyMesh r)
        {
            ulong h = 14695981039346656037UL;
            Action<ulong> add = x => { h ^= x; h *= 1099511628211UL; };
            add((ulong)r.VertexCount); add((ulong)r.FaceCount);
            foreach (int o in r.FaceOffsets) add((ulong)o);
            foreach (int i in r.FaceIndices) add((ulong)i);
            for (int v = 0; v < r.VertexCount; ++v) {
                Vector3d p = r.GetVertex(v);
                add((ulong)BitConverter.DoubleToInt64Bits(p.x));
                add((ulong)BitConverter.DoubleToInt64Bits(p.y));
                add((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            return h;
        }

        static void AssertValidClosed(QuadRemesher qr, int expectedEuler, int expectedComps, string label)
        {
            Assert.True(qr.Status == QuadRemeshStatus.Success, label + ": " + qr.Status + " " + qr.Error);
            Assert.NotNull(qr.Result);
            Assert.True(qr.Result.FaceCount > 0, label);
            for (int v = 0; v < qr.Result.VertexCount; ++v)
                Assert.True(qr.Result.GetVertex(v).IsFinite, label);
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(pm.IsManifold, label + ": not manifold");
            Assert.Equal(0, pm.BoundaryVertices);
            Assert.Null(QuadRemesher.OpenReason(qr.Result));
            Assert.Equal(expectedEuler, pm.EulerCharacteristic);
            Assert.Equal(expectedComps, OutputComponents(qr.Result));
        }

        [Fact]
        public void DefaultPath_RefusesDroppedComponentWithMatchingEuler()
        {
            DMesh3 m = SpherePlusTinyTorus();
            double edge = 0.25;

            var unguarded = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, ClosedOutputGuard = false };
            Assert.Equal(QuadRemeshStatus.Success, unguarded.Compute());
            Assert.Null(QuadRemesher.OpenReason(unguarded.Result));
            Assert.Equal(2, PolyMeshMetrics.Compute(unguarded.Result).EulerCharacteristic);
            Assert.Equal(1, OutputComponents(unguarded.Result));

            var guarded = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
            Assert.Equal(QuadRemeshStatus.NoFaces, guarded.Compute());
            Assert.NotNull(guarded.Result);
            Assert.Contains("connected components", guarded.Error);
        }

        [Fact]
        public void DefaultPath_RefusesWrongGenusClosedOutput()
        {
            DMesh3 m = SphereWithMicroPinhole();
            double edge = 0.15;

            var unguarded = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, ClosedOutputGuard = false };
            Assert.Equal(QuadRemeshStatus.Success, unguarded.Compute());
            Assert.Null(QuadRemesher.OpenReason(unguarded.Result));
            Assert.Equal(2, PolyMeshMetrics.Compute(unguarded.Result).EulerCharacteristic);
            Assert.Equal(1, OutputComponents(unguarded.Result));

            var guarded = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
            Assert.Equal(QuadRemeshStatus.NoFaces, guarded.Compute());
            Assert.NotNull(guarded.Result);
            Assert.Contains("Euler characteristic 2 instead of 0", guarded.Error);
        }

        [Fact]
        public void DefaultPath_WithSuppliedField_StillRefusesWrongTopology()
        {
            // Supplied Field disables retries (guarded = false) but must NOT exempt closed outputs from the topology backstop.
            DMesh3 m = SpherePlusTinyTorus();
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var q = new QuadRemesher(m) { Field = cf, TargetEdgeLength = 0.25 };
            Assert.Equal(QuadRemeshStatus.NoFaces, q.Compute());
            Assert.NotNull(q.Result);
            Assert.Contains("connected components", q.Error);
        }

        [Fact]
        public void RemeshedRefusal_AndQuadHoleFill_RefuseComponentCountMismatchWithMatchingEuler()
        {
            DMesh3 cubeSurface = QuadCube(Vector3d.Zero, 1.0).ToDMesh3(out int[] _);
            DMesh3 input = new DMesh3(cubeSurface);
            MeshEditor.Append(input, Torus(0.05, 0.015, 16, 8, new Vector3d(3, 0, 0)));
            Assert.True(input.IsClosed());
            Assert.Equal(2, UsedEuler(input));
            Assert.Equal(2, InputComponents(input));

            DPolyMesh closedCube = QuadCube(Vector3d.Zero, 1.0);
            string remRefusal = QuadRemesher.RemeshedRefusal(closedCube, input, null);
            Assert.NotNull(remRefusal);
            Assert.Contains("1 connected components instead of 2", remRefusal);

            DPolyMesh openCube = QuadCube(Vector3d.Zero, 1.0, skipFace: 0);
            DPolyMesh filled = QuadHoleFill.TryClose(openCube, input, 6, out int _, out string why);
            Assert.Null(filled);
            Assert.Contains("1 connected components instead of 2", why);
        }

        [Theory]
        [InlineData(true, false, false)]
        [InlineData(false, true, false)]
        [InlineData(false, false, true)]
        [InlineData(true, true, true)]
        public void DefaultPath_WithRetryOptionsEnabled_StillRefusesWrongTopology(bool finer, bool adapted, bool alignCreases)
        {
            // Opt-in retry tiers must not disable or bypass the closed-output topology backstop (kills mutant F).
            var qGenus = new QuadRemesher(SphereWithMicroPinhole()) {
                TargetEdgeLength = 0.15,
                RetryFinerScales = finer,
                RetryAdaptedEdge = adapted,
                RetryAlignCreases = alignCreases
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, qGenus.Compute());
            Assert.NotNull(qGenus.Result);
            Assert.Contains("Euler characteristic 2 instead of 0", qGenus.Error);

            var qComp = new QuadRemesher(SpherePlusTinyTorus()) {
                TargetEdgeLength = 0.25,
                RetryFinerScales = finer,
                RetryAdaptedEdge = adapted,
                RetryAlignCreases = alignCreases
            };
            Assert.Equal(QuadRemeshStatus.NoFaces, qComp.Compute());
            Assert.NotNull(qComp.Result);
            Assert.Contains("connected components", qComp.Error);
        }

        [Fact]
        public void RemeshedRefusal_AndQuadHoleFill_RefuseLowerOutputEulerThanInput()
        {
            // Output Euler strictly lower than input Euler (e.g. added handle: torus chi = 0 vs sphere chi = 2; kills mutant D2: != mutated to >).
            DMesh3 sphereInput = Sphere(1.0, Vector3d.Zero, n: 2);
            DMesh3 torusTri = Torus(1.0, 0.3, 16, 8, Vector3d.Zero);
            var closedTorus = new DPolyMesh();
            var vmap = new Dictionary<int, int>();
            foreach (int v in torusTri.VertexIndices()) vmap[v] = closedTorus.AppendVertex(torusTri.GetVertex(v));
            foreach (int t in torusTri.TriangleIndices()) {
                Index3i tv = torusTri.GetTriangle(t);
                closedTorus.AppendTriangle(vmap[tv.a], vmap[tv.b], vmap[tv.c]);
            }
            Assert.Equal(0, PolyMeshMetrics.Compute(closedTorus).EulerCharacteristic);

            string remRefusal = QuadRemesher.RemeshedRefusal(closedTorus, sphereInput, null);
            Assert.NotNull(remRefusal);
            Assert.Contains("Euler characteristic 0 instead of 2", remRefusal);

            var openTorus = new DPolyMesh();
            for (int v = 0; v < closedTorus.VertexCount; ++v) openTorus.AppendVertex(closedTorus.GetVertex(v));
            for (int f = 1; f < closedTorus.FaceCount; ++f) openTorus.AppendFace(closedTorus.GetFace(f), 0);
            DPolyMesh filled = QuadHoleFill.TryClose(openTorus, sphereInput, 6, out int _, out string why);
            Assert.Null(filled);
            Assert.Contains("Euler characteristic 0 instead of 2", why);
        }

        [Fact]
        public void RemeshedRefusal_IgnoresIsolatedInputVertices()
        {
            DMesh3 cubeSurface = QuadCube(Vector3d.Zero, 1.0).ToDMesh3(out int[] _);
            cubeSurface.AppendVertex(new Vector3d(50, 50, 50));
            DPolyMesh closedCube = QuadCube(Vector3d.Zero, 1.0);
            Assert.Null(QuadRemesher.RemeshedRefusal(closedCube, cubeSurface, null));
        }

        [Fact]
        public void DefaultPath_AcceptsValidTorusAndTwoDisjointSpheres()
        {
            DMesh3 torus = Torus(1.0, 0.35, 32, 16, Vector3d.Zero);
            var qTorus = new QuadRemesher(torus) { TargetEdgeLength = 0.2 };
            qTorus.Compute();
            AssertValidClosed(qTorus, expectedEuler: 0, expectedComps: 1, "torus");

            DMesh3 twoSpheres = Sphere(1.0, Vector3d.Zero, n: 4);
            MeshEditor.Append(twoSpheres, Sphere(1.0, new Vector3d(3.0, 0, 0), n: 4));
            var qTwo = new QuadRemesher(twoSpheres) { TargetEdgeLength = 0.25 };
            qTwo.Compute();
            AssertValidClosed(qTwo, expectedEuler: 4, expectedComps: 2, "two-spheres");
        }

        [Fact]
        public void DefaultPath_OpenInput_NotAffectedByClosedTopologyGuard()
        {
            DMesh3 openPatch = CrossFieldShapes.OpenPatch(24);
            Assert.False(openPatch.IsClosed());
            var q = new QuadRemesher(openPatch) { TargetEdgeLength = 0.08 };
            Assert.Equal(QuadRemeshStatus.Success, q.Compute());
            Assert.NotNull(q.Result);
            Assert.True(q.Result.FaceCount > 0);
        }

        static DMesh3 TwoDisjointSpheres()
        {
            DMesh3 m = Sphere(1.0, Vector3d.Zero, n: 4);
            MeshEditor.Append(m, Sphere(1.0, new Vector3d(3.0, 0, 0), n: 4));
            return m;
        }

        [Fact]
        public void TopologyGuard_Parallel_Reuse_AndDeterminism()
        {
            DMesh3 twoBase = TwoDisjointSpheres();
            var q1 = new QuadRemesher(new DMesh3(twoBase)) { TargetEdgeLength = 0.25 };
            Assert.Equal(QuadRemeshStatus.Success, q1.Compute());
            AssertValidClosed(q1, 4, 2, "two-spheres base");
            ulong h1 = HashPoly(q1.Result);

            // Serial vs parallel bit-identity
            var qSerial = new QuadRemesher(new DMesh3(twoBase)) { TargetEdgeLength = 0.25, Parallel = false };
            Assert.Equal(QuadRemeshStatus.Success, qSerial.Compute());
            Assert.Equal(h1, HashPoly(qSerial.Result));

            // Fresh instance determinism
            var q2 = new QuadRemesher(new DMesh3(twoBase)) { TargetEdgeLength = 0.25 };
            Assert.Equal(QuadRemeshStatus.Success, q2.Compute());
            Assert.Equal(h1, HashPoly(q2.Result));

            // Cross-outcome reuse: Success -> NoFaces -> Success (verifying clean Error reset and bit-identity)
            DMesh3 badBase = SpherePlusTinyTorus();
            q1.Mesh = new DMesh3(badBase);
            Assert.Equal(QuadRemeshStatus.NoFaces, q1.Compute());
            Assert.Contains("connected components", q1.Error);
            q1.Mesh = new DMesh3(twoBase);
            Assert.Equal(QuadRemeshStatus.Success, q1.Compute());
            Assert.Null(q1.Error);
            Assert.Equal(h1, HashPoly(q1.Result));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        static readonly Lazy<ulong> TwoSpheresIdentityHash = new Lazy<ulong>(() => {
            var q = new QuadRemesher(TwoDisjointSpheres()) { TargetEdgeLength = 0.25 };
            Assert.Equal(QuadRemeshStatus.Success, q.Compute());
            return HashPoly(q.Result);
        });

        [Theory]
        [MemberData(nameof(Frames))]
        public void TopologyGuard_SimilarityAll(string frameName)
        {
            Similarity sim = Similarity.ByName(frameName);

            DMesh3 mGood = TwoDisjointSpheres();
            foreach (int v in mGood.VertexIndices()) mGood.SetVertex(v, sim.Apply(mGood.GetVertex(v)));
            var qg = new QuadRemesher(mGood) { TargetEdgeLength = 0.25 * sim.Scale };
            Assert.Equal(QuadRemeshStatus.Success, qg.Compute());
            AssertValidClosed(qg, 4, 2, "two-spheres " + sim.Name);
            if (sim.IsExact) {
                var unscaled = new DPolyMesh();
                for (int v = 0; v < qg.Result.VertexCount; ++v)
                    unscaled.AppendVertex(qg.Result.GetVertex(v) / sim.Scale);
                for (int f = 0; f < qg.Result.FaceCount; ++f)
                    unscaled.AppendFace(qg.Result.GetFace(f), 0);
                Assert.Equal(TwoSpheresIdentityHash.Value, HashPoly(unscaled));
            }

            DMesh3 mBad = SpherePlusTinyTorus();
            foreach (int v in mBad.VertexIndices()) mBad.SetVertex(v, sim.Apply(mBad.GetVertex(v)));
            var qb = new QuadRemesher(mBad) { TargetEdgeLength = 0.25 * sim.Scale };
            Assert.Equal(QuadRemeshStatus.NoFaces, qb.Compute());
            if (sim.IsExact || (qb.Result != null && QuadRemesher.OpenReason(qb.Result) == null))
                Assert.Contains("connected components", qb.Error);
            else
                Assert.False(string.IsNullOrEmpty(qb.Error));
        }
    }
}
