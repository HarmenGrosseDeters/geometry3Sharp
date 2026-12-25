using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryFinerScales (#2535): opt-in last runs of a refused closed input at 0.85 and 0.7 times the target edge </summary>
    public class QuadRemesherFinerScaleTests
    {
        // (input, target edge over the bounding box diagonal, the factor that closes): refused by the default run, closed by the finer one
        public static IEnumerable<object[]> Refused() => new[] { new object[] { "torus", 0.1, 0.85 }, new object[] { "box-cyl", 0.06, 0.7 } };

        // the box with a cylinder, reduced to 200 triangles and not compacted (compaction changes the outcome)
        static DMesh3 BoxCyl200()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("box-cyl");
            new Reducer(m) { MinCollapseTriangleAreaRelative = 0 }.ReduceToTriangleCount(200);
            return m;
        }

        // refused at 0.1 of the diagonal, closes at 0.85 times that
        static DMesh3 ThinTorus() => Torus(32, 8, 0.13);

        static int Euler(DMesh3 m) => m.VertexCount - m.EdgeCount + m.TriangleCount;

        static QuadRemesher Run(DMesh3 m, double edge, bool finer, bool parallel = true)
        {
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, TargetEdgeLength = edge, RetryFinerScales = finer, Parallel = parallel };
            q.Compute();
            return q;
        }

        static ulong HashOf(QuadRemesher q) => q.Result == null ? 0UL : QuadBooleanScenarioShapes.Hash(q.Result);

        [Fact]
        public void TheOptionIsOffByDefault() => Assert.False(new QuadRemesher(BoxCyl200()).RetryFinerScales);

        // Slow: each row is a refused run and its finer retry (the default run, then 0.85 and 0.7 times the edge) at every power of two scale, 6 s alone (#1928)
        [Trait("Category", "Slow")]
        [Theory, MemberData(nameof(Refused))]
        public void RefusedInput_ClosesAtAFinerScale(string input, double rel, double scale)
        {
            DMesh3 m = input == "torus" ? ThinTorus() : BoxCyl200();
            double edge = rel * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, finer: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            Assert.Equal(1.0, off.FinerScale);
            // at every power of two scale of the input (the run on the normalized copy and the run on the input as it is, k = 0)
            foreach (double k in new[] { 1.0, 0.5, 0.25 }) {
                DMesh3 scaled = new DMesh3(m);
                foreach (int v in scaled.VertexIndices().ToList()) scaled.SetVertex(v, scaled.GetVertex(v) * k);
                QuadRemesher on = Run(scaled, k * edge, finer: true);
                Assert.Equal(QuadRemeshStatus.Success, on.Status);
                Assert.Equal(scale, on.FinerScale);
                Assert.Same(scaled, on.Mesh);
                Assert.Equal(edge * k, on.TargetEdgeLength);
                QuadBooleanScenarioShapes.AssertClosed(on, Euler(m), "scale " + k);
            }
        }

        static DMesh3 Torus(int major, int minor, double r)
        {
            var m = new DMesh3(); var id = new int[major, minor];
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    double u = 2 * Math.PI * i / major, v = 2 * Math.PI * j / minor;
                    id[i, j] = m.AppendVertex(new Vector3d((1 + r * Math.Cos(v)) * Math.Cos(u), (1 + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
                }
            for (int i = 0; i < major; ++i)
                for (int j = 0; j < minor; ++j) {
                    int i2 = (i + 1) % major, j2 = (j + 1) % minor;
                    m.AppendTriangle(id[i, j], id[i2, j], id[i, j2]); m.AppendTriangle(id[i2, j], id[i2, j2], id[i, j2]);
                }
            return m;
        }

        // tori of tube radius r (genus 1, Euler characteristic 0) and target edge over the diagonal: refused by the default run, closed by one of the two finer
        // runs (which one can differ between platforms for a case near the threshold, as the windows run of #2619 showed for r 0.15: so not pinned here)
        public static IEnumerable<object[]> Tori() => new[] { new object[] { 0.1, 0.08 }, new object[] { 0.15, 0.12 }, new object[] { 0.3, 0.2 } };

        [Theory, MemberData(nameof(Tori))]
        public void RefusedTorus_ClosesAtAFinerScaleWithItsGenus(double r, double rel)
        {
            DMesh3 m = Torus(32, 8, r);
            double edge = rel * m.GetBounds().DiagonalLength;
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(new DMesh3(m), edge, finer: false).Status);
            QuadRemesher on = Run(new DMesh3(m), edge, finer: true);
            Assert.Contains(on.FinerScale, new[] { 0.85, 0.7 });
            QuadBooleanScenarioShapes.AssertClosed(on, 0, "torus");
        }

        // the finer scale and the remeshed copy combine: these tori are refused at 1.0 and close only on a remeshed copy at a finer scale
        // (RemeshedRun and FinerScale < 1). Note: the remeshed run inherits RetryFinerScales, so it is the finer run INSIDE the remeshed copy
        // that closes them; the outer finer run (clones with their own remeshed copy) is reached only when that fails, and no procedural
        // fixture was found that separates the two (hand mutant "outer finer clone without RemeshRetry" survives, see PR #2619)
        [Theory]
        [InlineData(0.04, 0.03)]
        [InlineData(0.06, 0.04)]
        public void FinerRun_UsesItsOwnRemeshedCopy(double r, double rel)
        {
            DMesh3 m = Torus(32, 8, r);
            double edge = rel * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, finer: false);
            Assert.Equal(QuadRemeshStatus.NoFaces, off.Status);
            QuadRemesher on = Run(new DMesh3(m), edge, finer: true);
            Assert.True(on.FinerScale < 1, "FinerScale " + on.FinerScale);
            Assert.True(on.RemeshedRun);
            QuadBooleanScenarioShapes.AssertClosed(on, 0, "torus");
        }

        [Fact]
        public void TheFinerRunHasMoreFacesThanTheTarget()
        {
            DMesh3 m = ThinTorus();
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            QuadRemesher on = Run(new DMesh3(m), edge, finer: true);
            double area = 0; foreach (int t in m.TriangleIndices()) area += m.GetTriArea(t);
            // (about 1 / 0.85^2 times the faces of the target, and not as few as the target)
            Assert.True(on.Result.FaceCount > 1.2 * area / (edge * edge), on.Result.FaceCount + " faces");
        }

        public static IEnumerable<object[]> Closed() => new[] { "tee", "box-cyl", "wedge", "twin-box" }.Select(s => new object[] { s });

        [Theory, MemberData(nameof(Closed))]
        public void ClosedInput_IsUnchangedByTheOption(string shape)
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape(shape);
            double edge = QuadBooleanScenarioShapes.TargetOf(shape);
            QuadRemesher off = Run(new DMesh3(m), edge, finer: false), on = Run(new DMesh3(m), edge, finer: true);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(1.0, on.FinerScale);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        [Fact]
        public void InputClosedByTheRemeshedCopy_IsUnchangedByTheOption()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("tee");
            new Reducer(m).ReduceToTriangleCount(500);
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, finer: false), on = Run(new DMesh3(m), edge, finer: true);
            Assert.True(off.RemeshedRun);
            Assert.True(on.RemeshedRun);
            Assert.Equal(1.0, on.FinerScale);
            Assert.Equal(HashOf(off), HashOf(on));
        }

        // a refusal that no finer run cures stays the refusal of the first run
        [Fact]
        public void StillRefusedInput_KeepsTheFirstRunsRefusal()
        {
            DMesh3 m = QuadBooleanScenarioShapes.Shape("strip");
            double edge = 0.08 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, finer: false), on = Run(new DMesh3(m), edge, finer: true);
            Assert.Equal(QuadRemeshStatus.NoFaces, on.Status);
            Assert.Equal(1.0, on.FinerScale);
            Assert.Equal(off.Error, on.Error);
            Assert.Equal(HashOf(off), HashOf(on));
        }

        [Fact]
        public void OpenInput_AndSuppliedField_DoNotRetry()
        {
            DMesh3 m = ThinTorus();
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            DMesh3 patch = new DMesh3(m);
            foreach (int t in patch.TriangleIndices().Take(3).ToList()) patch.RemoveTriangle(t, true);
            Assert.False(patch.IsClosed());
            Assert.Equal(1.0, Run(patch, edge, finer: true).FinerScale);
            var cf = new CrossField(m);
            Assert.Equal(CrossFieldStatus.Success, cf.Compute());
            var q = new QuadRemesher(m) { ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false, Field = cf, TargetEdgeLength = edge, RetryFinerScales = true };
            q.Compute();
            Assert.Equal(1.0, q.FinerScale);
            Assert.NotEqual(QuadRemeshStatus.Success, q.Status);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // Slow: 3-6.5 s a frame alone (the quad finer-scale ladder runs the refused input at the finer scale once per frame; #1928)
        [Theory, MemberData(nameof(Frames))]
        [Trait("Category", "Slow")]
        public void FinerRun_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = ThinTorus();
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            QuadRemesher baseQr = Run(new DMesh3(m), edge, finer: true);
            QuadBooleanScenarioShapes.AssertClosed(baseQr, Euler(m), "identity");
            QuadRemesher qr = Run(Invariance.Transformed(m, sim), sim.Scale * edge, finer: true);
            if (sim.IsExact) {
                QuadBooleanScenarioShapes.AssertClosed(qr, Euler(m), frame);
                Assert.Equal(baseQr.FinerScale, qr.FinerScale);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(baseQr.Result), QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
            } else if (qr.Status == QuadRemeshStatus.Success) {
                PolyMeshMetrics b = PolyMeshMetrics.Compute(qr.Result);
                Assert.Equal(0, b.BoundaryVertices);
                Assert.Equal(Euler(m), b.EulerCharacteristic);
            }
        }

        // reuse (Compute twice on one instance), determinism (repeated runs) and serial equals parallel
        // Slow: the finer run repeated, serial and parallel, and (below) twice on one instance; one remesh each (#1928)
        [Trait("Category", "Slow")]
        [Fact]
        public void FinerRun_IsDeterministicAndSerialEqualsParallel()
        {
            DMesh3 m = BoxCyl200();
            double edge = 0.05 * m.GetBounds().DiagonalLength;
            QuadRemesher first = Run(new DMesh3(m), edge, finer: true);
            Assert.Equal(0.85, first.FinerScale);
            ulong h = HashOf(first);
            Assert.Equal(h, HashOf(Run(new DMesh3(m), edge, finer: true)));
            Assert.Equal(h, HashOf(Run(new DMesh3(m), edge, finer: true, parallel: false)));
        }

        [Trait("Category", "Slow")]
        [Fact]
        public void FinerRun_IsReusable()
        {
            DMesh3 m = ThinTorus();
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            QuadRemesher first = Run(new DMesh3(m), edge, finer: true);
            Assert.Equal(0.85, first.FinerScale);
            ulong h = HashOf(first);
            first.Compute();
            Assert.Equal(0.85, first.FinerScale);
            Assert.Equal(h, HashOf(first));
            // a second Compute() with the option off gives the refusal again and the scale of the target as asked
            first.RetryFinerScales = false;
            first.Compute();
            Assert.Equal(1.0, first.FinerScale);
            Assert.Equal(QuadRemeshStatus.NoFaces, first.Status);
        }
    }
}
