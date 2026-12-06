using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2227: QuadRemesher's refined copy (the retry for a closed input, RefinedCopy) of a mesh with needle triangles, whose edges are left
    /// as they are, kept regenerating long edges: 130,000 triangles and 40 s for an input of 52 triangles in the frame "rotated, scale 1e-3,
    /// utm" (the estimate says 4,500), where the same mesh in other frames needed 1,858 splits. The copy is now given up once it has more than
    /// 4 times the estimate plus 1000 triangles, as one over the size budget (the run keeps the first run's result).
    /// </summary>
    public class QuadRemesherRefinementCapTests
    {
        // the input of the nightly chain "cylinder 3 0 | NearDegenerateExactBoolean 981154 | SimilarityTransform 405773 | QuadRemesh 24729":
        // the mesh before the last step, and the target edge length of that step
        static DMesh3 ChainInput(out double edge)
        {
            var c = PipelineChain.Parse("cylinder 3 0 | NearDegenerateExactBoolean 981154 | SimilarityTransform 405773 | QuadRemesh 24729");
            DMesh3 m = PipelineFuzzer.BuildInput(c);
            for (int i = 0; i < 2; ++i) {
                var spec = c.Steps[i];
                var r = PipelineFuzzer.FindStep(spec.Name, PipelineFuzzer.AllSteps).Run(new DMesh3(m), new Random(spec.Seed));
                if (r.Mesh != null) m = r.Mesh;
            }
            edge = m.GetBounds().MaxDim * (0.06 + 0.08 * new Random(c.Steps[2].Seed).NextDouble());
            return m;
        }

        static readonly TimeSpan Budget = TimeSpan.FromSeconds(4);

        [Fact]
        public void RefinedCopy_OfTheNeedleChainInput_IsBoundedByTheEstimate_InEveryFrame()
        {
            DMesh3 input = ChainInput(out double edge);
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, sim);
                double maxEdge = 0.5 * sim.ApplyLength(edge), area = m.TriangleIndices().Sum(t => m.GetTriArea(t));
                double estimate = m.TriangleCount + 8 * area / (maxEdge * maxEdge);
                DMesh3 fine = null;
                bool done = Timed.Finishes(() => { fine = QuadRemesher.RefinedCopy(m, maxEdge, out int _); }, Budget);
                Assert.True(done, sim.Name + ": the refinement did not finish");
                Assert.True(fine == null || fine.TriangleCount <= 4 * estimate + 1000, sim.Name + ": " + fine?.TriangleCount + " triangles, estimate " + estimate);
            }
        }

        [Fact]
        public void Compute_OfTheNeedleChainInput_InTheFrameThatRanAway_FinishesAndIsNotASuccessWithAHole()
        {
            DMesh3 input = ChainInput(out double edge);
            Similarity sim = Similarity.RotatedUtmMillimetre;
            DMesh3 m = Invariance.Transformed(input, sim);
            QuadRemeshStatus status = QuadRemeshStatus.NotComputed;
            QuadRemesher q = null;
            bool done = Timed.Finishes(() => { q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = sim.ApplyLength(edge) }; status = q.Compute(); }, TimeSpan.FromSeconds(8));
            Assert.True(done, "Compute did not finish");
            if (status == QuadRemeshStatus.Success)
                Assert.True(PolyMeshMetrics.Compute(q.Result).BoundaryVertices == 0);
        }

        [Fact]
        public void RefinedCopy_OfAnOrdinaryMesh_IsAsBefore_AndInvariant()
        {
            // a box of 12 triangles, edges refined to 0.1 of its size: far below the cap, the copy is the same as without it
            Func<Similarity, DMesh3> make = s => Invariance.Transformed(new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh(), s);
            DMesh3 baseline = QuadRemesher.RefinedCopy(make(Similarity.Identity), 0.1, out int baseSplits);
            Assert.NotNull(baseline);
            Assert.True(baseline.IsClosed());
            Assert.Equal(PINNED_SPLITS, baseSplits);
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                DMesh3 fine = QuadRemesher.RefinedCopy(make(s), s.ApplyLength(0.1), out int splits);
                Assert.NotNull(fine);
                Assert.Equal(baseSplits, splits);
                Assert.Equal(baseline.TriangleCount, fine.TriangleCount);
            }
        }
        const int PINNED_SPLITS = 1530;     // (measured on master)
    }
}
