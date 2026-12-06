using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2210: RemeshQualityPass must not make a triangle below the degenerate area of MeshRobustRepair.NotCleanReason
    /// (1e-12 of the diagonal squared). The inputs are clean solids with slivers just above that area, from the pipeline
    /// fuzzer's nightly chains (the outputs of MeshMiteredOffset and of near-degenerate Booleans); a split halved such a
    /// sliver without lowering its smallest angle.
    /// </summary>
    public class RemeshQualityDegenerateTests
    {
        // the nightly chains of 2026-12-03 to 12-06, shrunk by the fuzzer (the last step is the RemeshQuality that failed)
        public static readonly string[] Chains = {
            "sphere 3 0 | MiteredOffset 812900 | RemeshQuality 34658",
            "sphere 3 6 | MiteredOffset 299845 | RemeshQuality 446524",
            "cylinder 15 97 | MiteredOffset 956622 | RemeshQuality 974985",
            "patch 5 20 | Reduce 737522 | Reduce 107001 | MiteredOffset 713503 | RemeshQuality 258350",
            "torus 6 0 | NearDegenerateSolidBoolean 774606 | RemeshQuality 385271",
            "profile 6 0 | NearDegenerateExactBoolean 253695 | RemeshQuality 301459",
        };

        public static TheoryData<string> ChainData() { var d = new TheoryData<string>(); foreach (string c in Chains) d.Add(c); return d; }

        [Theory]
        [MemberData(nameof(ChainData))]
        public void NightlyChain_StaysClean(string chain)
        {
            PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse(chain), new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        [Fact]
        [Trait("Category", "Slow")]     // (3.5 to 6 s: the mitered offset of the torus, then the pass on its 4,858 triangles)
        public void NightlyChain_Torus_StaysClean()
        {
            PipelineFailure f = PipelineFuzzer.Run(PipelineChain.Parse("torus 6 0 | MiteredOffset 115338 | RemeshQuality 875108"), new PipelineOptions { InvarianceRate = 0 });
            Assert.True(f == null, f?.ToString());
        }

        // the input of the last step of a chain, and the MaxDeviation its RemeshQuality step uses
        static DMesh3 InputOf(string chain, out double maxDeviation)
        {
            PipelineChain c = PipelineChain.Parse(chain);
            DMesh3 m = PipelineFuzzer.BuildInput(c);
            for (int i = 0; i < c.Steps.Count - 1; ++i) {
                FuzzStepResult r = PipelineFuzzer.FindStep(c.Steps[i].Name, PipelineFuzzer.AllSteps).Run(new DMesh3(m), new Random(c.Steps[i].Seed));
                if (r.Mesh != null) m = r.Mesh;
            }
            maxDeviation = m.CachedBounds.MaxDim * (0.002 + 0.008 * new Random(c.Steps.Last().Seed).NextDouble());
            return m;
        }

        [Fact]
        public void SliverInput_ResultIsClean_InvariantAndReusable()
        {
            // the torus of a near-degenerate Boolean: 256 triangles, the smallest at 2e-12 of the diagonal squared
            DMesh3 input = InputOf(Chains[4], out double dev);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(input));
            DMesh3 baseline = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, s), work = new DMesh3(m);
                RemeshQualityResult r = new RemeshQualityPass(work, m) { MaxDeviation = s.ApplyLength(dev) }.Compute();
                Assert.True(r.Status == RemeshQualityStatus.Improved || r.Status == RemeshQualityStatus.Unchanged, s.Name + ": " + r.Status);
                Assert.True(work.IsClosed(), s.Name);
                // (a frame far from the origin rounds the sliver itself below the degenerate area: then the input is not
                // clean, and nothing is promised; the exact frames keep it clean)
                if (MeshRobustRepair.NotCleanReason(m) == "")
                    Assert.True(MeshRobustRepair.NotCleanReason(work) == "", s.Name + ": " + MeshRobustRepair.NotCleanReason(work));
                else
                    Assert.False(s.IsExact, s.Name + ": the transformed input is not clean");
                DMesh3 back = Invariance.MappedBack(work, s);
                if (baseline == null) baseline = back;
                else if (s.IsExact) Assert.Equal("", Invariance.Difference(baseline, back));
            }
            // reuse: a second Compute on the same instance keeps the result clean
            DMesh3 w2 = new DMesh3(input);
            var pass = new RemeshQualityPass(w2, input) { MaxDeviation = dev };
            pass.Compute();
            RemeshQualityResult again = pass.Compute();
            Assert.True(again.Status == RemeshQualityStatus.Improved || again.Status == RemeshQualityStatus.Unchanged, again.Status.ToString());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(w2));
        }

        [Fact]
        public void OrdinaryInput_SameAsWithoutTheGuard()
        {
            // a sphere without slivers: no operation makes a triangle near the degenerate area, so the guard never decides
            // (the same mesh with the guard switched off)
            DMesh3 sphere = Defects.Sphere(Vector3d.Zero, 1, 6);
            var rnd = new Random(3);
            foreach (int v in sphere.VertexIndices().ToList())
                sphere.SetVertex(v, sphere.GetVertex(v) * (1 + 0.05 * (rnd.NextDouble() - 0.5)));
            DMesh3 a = new DMesh3(sphere), b = new DMesh3(sphere);
            new RemeshQualityPass(a, sphere) { MaxDeviation = 0.01 }.Compute();
            new RemeshQualityPass(b, sphere) { MaxDeviation = 0.01, DegenerateGuard = false }.Compute();
            Assert.Equal("", Invariance.Difference(a, b));
        }
    }
}
