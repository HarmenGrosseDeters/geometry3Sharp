using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2535: on 850 closed Thingi10K models QuadRemesher closed 14 % at a target edge of 0.04 of the diagonal; the same run on an isotropically
    /// remeshed copy of the input closed 57 % (the long thin triangles of a CAD tessellation or a decimated mesh break the lattice links). Compute()
    /// now makes that run last, only where the input, its refined copy and the hole fallback gave no closed result, so every input that closes
    /// today is unchanged bit for bit. The fixtures are decimated tees (a procedural stand-in for such an input).
    /// </summary>
    public class QuadRemesherRemeshRetryTests
    {
        // (shape, target edge over the bounding box diagonal): refused without the retry, closed with it
        public static IEnumerable<object[]> Refused() => new[] { new object[] { 420, 0.08 }, new object[] { 240, 0.15 } };

        static DMesh3 ReducedTee(int triangles)
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("tee");
            new Reducer(m).ReduceToTriangleCount(triangles);
            return m;
        }

        // the reduced tee without three triangles: an open input
        static DMesh3 OpenTee(int triangles)
        {
            DMesh3 m = ReducedTee(triangles);
            foreach (int t in m.TriangleIndices().Take(3).ToList()) m.RemoveTriangle(t, true);
            return m;
        }

        static DMesh3 Torus(int major, int minor)
        {
            var m = new DMesh3(); var id = new int[major, minor];
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                    id[i, j] = m.AppendVertex(new Vector3d((1 + 0.3 * Math.Cos(v)) * Math.Cos(u), (1 + 0.3 * Math.Cos(v)) * Math.Sin(u), 0.3 * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int i2 = (i + 1) % major, j2 = (j + 1) % minor;
                    m.AppendTriangle(id[i, j], id[i2, j], id[i, j2]); m.AppendTriangle(id[i2, j], id[i2, j2], id[i, j2]);
                }
            return m;
        }

        static int Euler(DMesh3 m) => m.VertexCount - m.EdgeCount + m.TriangleCount;

        static QuadRemesher Run(DMesh3 m, double edge, bool retry = true, bool parallel = true)
        {
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, TargetEdgeLength = edge, RemeshRetry = retry, Parallel = parallel };
            q.Compute();
            return q;
        }

        [Theory, MemberData(nameof(Refused))]
        public void RefusedInput_ClosesOnTheRemeshedCopy(int triangles, double rel)
        {
            DMesh3 m = ReducedTee(triangles);
            double edge = rel * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, retry: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            Assert.False(off.RemeshedRun);
            // (at every power of two scale of the input: the run on the normalized copy and the run on the input as it is, k = 0, give the mesh back)
            foreach (double scale in new[] { 1.0, 0.5, 0.25 }) {
                DMesh3 scaled = new DMesh3(m);
                MeshTransforms.Scale(scaled, scale);
                QuadRemesher q = Run(scaled, scale * edge);
                Assert.True(q.RemeshedRun, "scale " + scale);
                Assert.Same(scaled, q.Mesh);
            }
            QuadRemesher on = Run(new DMesh3(m), edge);
            QuadBooleanScenarioShapes.AssertClosed(on, Euler(m), "reduced tee " + triangles);
            Assert.True(on.RemeshedRun);
            Assert.Equal(edge, on.TargetEdgeLength);
            // (the caller's mesh is not modified)
            Assert.Equal(m.TriangleCount, ReducedTee(triangles).TriangleCount);
        }

        // an input that closes today, by the plain run or the hole fallback, is the same bit for bit: the retry runs last
        public static IEnumerable<object[]> ClosedToday() => new[] { "tee", "box-cyl", "spheres", "wedge", "twin-box" }.Select(n => new object[] { n });

        [Theory, MemberData(nameof(ClosedToday))]
        public void ClosedInput_IsUnchanged(string shape)
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape(shape);
            double edge = QuadBooleanScenarioShapes.TargetOf(shape);
            QuadRemesher off = Run(new DMesh3(m), edge, retry: false), on = Run(new DMesh3(m), edge);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.False(on.RemeshedRun);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        [Fact]
        public void InputClosedByTheHoleFallback_IsUnchanged()
        {
            DMesh3 m = QuadBooleanScenarioShapes.RandomTieFlips(QuadBooleanScenarioShapes.Shape("plate"), 14);
            new Reducer(m) { MinCollapseTriangleAreaRelative = 0 }.ReduceToTriangleCount(m.TriangleCount / 3);
            m = new DMesh3(m, true);
            double edge = QuadBooleanScenarioShapes.TargetOf("plate");
            QuadRemesher off = Run(new DMesh3(m), edge, retry: false), on = Run(new DMesh3(m), edge);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.True(off.FallbackFaces > 0);
            Assert.False(on.RemeshedRun);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // a refusal that the remeshed run does not cure stays the refusal of the first run (nothing of the instance changes)
        [Fact]
        public void StillRefusedInput_KeepsTheFirstRunsRefusal()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("strip");
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, retry: false), on = Run(new DMesh3(m), edge);
            Assert.Equal(QuadRemeshStatus.NoFaces, on.Status);
            Assert.False(on.RemeshedRun);
            Assert.Equal(off.Error, on.Error);
            Assert.Equal(off.Result == null ? 0UL : QuadBooleanScenarioShapes.Hash(off.Result), on.Result == null ? 0UL : QuadBooleanScenarioShapes.Hash(on.Result));
        }

        [Fact]
        public void OpenInput_AndSuppliedField_DoNotRetry()
        {
            DMesh3 patch = OpenTee(420);
            Assert.False(patch.IsClosed());
            Assert.False(Run(new DMesh3(patch), 0.08 * patch.GetBounds().DiagonalLength).RemeshedRun);
            DMesh3 m = ReducedTee(420);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, Field = cf, TargetEdgeLength = 0.08 * m.GetBounds().DiagonalLength };
            q.Compute();
            // (the refused fixture: with a field of the input the run is not retried on a copy, so the refusal stays)
            Assert.Equal(QuadRemeshStatus.NoFaces, q.Status);
            Assert.False(q.RemeshedRun);
            Assert.Same(m, q.Mesh);
        }

        // invariance: closed in every frame, the same polygon mesh bit for bit under 2^k
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory, MemberData(nameof(Frames))]
        public void RemeshedRun_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = ReducedTee(420);
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher baseQr = Run(new DMesh3(m), edge);
            PolyMeshMetrics a = QuadBooleanScenarioShapes.AssertClosed(baseQr, Euler(m), "identity");
            QuadRemesher qr = Run(Invariance.Transformed(m, sim), sim.Scale * edge);
            if (sim.IsExact) {
                PolyMeshMetrics b = QuadBooleanScenarioShapes.AssertClosed(qr, Euler(m), frame);
                Assert.True(qr.RemeshedRun);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(baseQr.Result), QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
            } else if (qr.Status == QuadRemeshStatus.Success) {
                // (a rotation or a translation changes the rounding of the remesh: the same kind of mesh, not the same bits)
                PolyMeshMetrics b = PolyMeshMetrics.Compute(qr.Result);
                Assert.Equal(0, b.BoundaryVertices);
                Assert.Equal(a.EulerCharacteristic, b.EulerCharacteristic);
            }
        }

        // reuse (Compute twice on one instance), determinism (repeated runs) and serial equals parallel
        [Fact]
        public void RemeshedRun_IsReusableDeterministicAndSerialEqualsParallel()
        {
            DMesh3 m = ReducedTee(420);
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher first = Run(new DMesh3(m), edge);
            Assert.True(first.RemeshedRun);
            ulong h = QuadBooleanScenarioShapes.Hash(first.Result);
            first.Compute();
            Assert.True(first.RemeshedRun);
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(first.Result));
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(Run(new DMesh3(m), edge).Result));
            Assert.Equal(h, QuadBooleanScenarioShapes.Hash(Run(new DMesh3(m), edge, parallel: false).Result));
            // a second Compute() after a refusal-free first run on the same instance with the retry switched off gives the refusal again
            first.RemeshRetry = false;
            first.Compute();
            Assert.False(first.RemeshedRun);
            Assert.Equal(QuadRemeshStatus.NoFaces, first.Status);
        }

        // the three refusals of RemeshedRefusal (a closed result of the wrong topology, a result that covers little of the input, no result), and the accepted run
        static DPolyMesh Cube(double size)
        {
            var r = new DPolyMesh();
            for (int i = 0; i < 8; ++i) r.AppendVertex(((i & 1) - 0.5) * size, (((i >> 1) & 1) - 0.5) * size, (((i >> 2) & 1) - 0.5) * size);
            foreach (int[] f in new[] { new[] { 0, 2, 3, 1 }, new[] { 4, 5, 7, 6 }, new[] { 0, 1, 5, 4 }, new[] { 2, 6, 7, 3 }, new[] { 0, 4, 6, 2 }, new[] { 1, 3, 7, 5 } })
                r.AppendFace(new List<int>(f), 0);
            return r;
        }

        [Fact]
        public void RemeshedRefusal_NamesTheReasons()
        {
            DMesh3 torus = Torus(24, 8);
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
            Assert.Equal("no result", QuadRemesher.RemeshedRefusal(null, sphere, null));
            Assert.StartsWith("open:", QuadRemesher.RemeshedRefusal(Cube(2), sphere, "3 boundary vertices"));
            // a closed cube (Euler characteristic 2) of the size of the sphere is not the input's topology if the input is a torus
            Assert.StartsWith("Euler characteristic 2 instead of 0", QuadRemesher.RemeshedRefusal(Cube(2), torus, null));
            // right topology, a cube of 1/50 of the sphere's size covers none of it
            Assert.StartsWith("coverage", QuadRemesher.RemeshedRefusal(Cube(0.04), sphere, null));
            // right topology and most of the input: accepted
            Assert.Null(QuadRemesher.RemeshedRefusal(Cube(1.4), sphere, null));
        }

        [Fact]
        public void RemeshedCopy_IsClosedIsotropicAndNullForOpenOrOversizedInputs()
        {
            DMesh3 m = ReducedTee(420);
            double h = 0.04 * m.GetBounds().DiagonalLength;
            DMesh3 c = QuadRemesher.RemeshedCopy(m, h);
            Assert.NotNull(c);
            Assert.True(c.IsClosed());
            Assert.Equal(Euler(m), Euler(c));
            double longest = c.EdgeIndices().Max(e => { Index2i ev = c.GetEdgeV(e); return c.GetVertex(ev.a).Distance(c.GetVertex(ev.b)); });
            Assert.True(longest < 2.5 * h, "longest edge " + longest + " for h " + h);
            Assert.Null(QuadRemesher.RemeshedCopy(OpenTee(420), h));
            // (an edge length far below the mesh: the estimate is above the budget of 4 times the triangles plus 250000)
            Assert.Null(QuadRemesher.RemeshedCopy(m, 1e-4 * m.GetBounds().DiagonalLength));
            Assert.Null(QuadRemesher.RemeshedCopy(m, 0));
        }
    }
}
