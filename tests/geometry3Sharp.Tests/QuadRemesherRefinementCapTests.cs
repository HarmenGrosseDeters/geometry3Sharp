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
    /// 4 times the larger of two estimates (8 triangles per maxEdge^2 of area; the input's triangles plus 4 per maxEdge of edge length, for
    /// meshes of needles) plus 1000 triangles, as one over the size budget (the run keeps the first run's result).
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

        // (only a hang guard, in CPU time: the bound of the work is the triangle count below, which does not depend on the load of the runner, #2290)
        static readonly TimeSpan HangGuard = TimeSpan.FromSeconds(20);

        [Fact]
        public void RefinedCopy_OfTheNeedleChainInput_IsBoundedByTheEstimate_InEveryFrame()
        {
            DMesh3 input = ChainInput(out double edge);
            int exactCount = int.MinValue;
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(input, sim);
                double maxEdge = 0.5 * sim.ApplyLength(edge), area = m.TriangleIndices().Sum(t => m.GetTriArea(t));
                double estimate = m.TriangleCount + 8 * area / (maxEdge * maxEdge);
                DMesh3 fine = null;
                int work = 0;
                bool done = Timed.Finishes(() => { fine = QuadRemesher.RefinedCopy(m, maxEdge, out int _, out work); }, HangGuard);
                Assert.True(done, sim.Name + ": the refinement did not finish");
                // the work done, also by a copy that is given up (a split adds 2 triangles at most past the cap)
                Assert.True(work <= 4 * estimate + 1002, sim.Name + ": the working copy reached " + work + " triangles, estimate " + estimate);
                Assert.True(fine == null || fine.TriangleCount <= 4 * estimate + 1000, sim.Name + ": " + fine?.TriangleCount + " triangles, estimate " + estimate);
                // (the same outcome at every power of two scale: the cap is a ratio of the same bits)
                if (sim.IsExact) {
                    int count = fine == null ? -1 : fine.TriangleCount;
                    if (exactCount == int.MinValue) exactCount = count;
                    Assert.True(count == exactCount, sim.Name + ": " + count + " triangles, first " + exactCount);
                }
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

        [Theory]
        [InlineData("torus 6 0 | Remesh 478013 | QuadRemesh 4579", true)]
        // (this input is self-intersecting: on Windows the run drops a face instead, the old rule's NoFaces, and on Linux it gives the closed result over 0.235)
        [InlineData("cylinder 19 31 | NearDegenerateSolidBoolean 564107 | NearDegenerateSolidBoolean 75665 | RemeshQuality 852361 | Smooth 479316 | RobustRepair 351073 | Smooth 411894 | QuadRemesh 251255", false)]
        public void Compute_ClosedResultThatCoversALittle_IsNotASuccess(string chain, bool byTheCoverageRule)
        {
            // nightly chains whose closed result had 8 to 15 faces over 0.23 of the area of the closed input (parts or components of the
            // input are missing)
            var c = PipelineChain.Parse(chain);
            int last = c.Steps.Count - 1;
            DMesh3 m = PipelineFuzzer.BuildInput(c);
            for (int i = 0; i < last; ++i) {
                var spec = c.Steps[i];
                var r = PipelineFuzzer.FindStep(spec.Name, PipelineFuzzer.AllSteps).Run(new DMesh3(m), new Random(spec.Seed));
                if (r.Mesh != null) m = r.Mesh;
            }
            double edge = m.GetBounds().MaxDim * (0.06 + 0.08 * new Random(c.Steps[last].Seed).NextDouble());
            Assert.True(m.IsClosed());
            var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
            QuadRemeshStatus status = q.Compute();
            // (the result is closed, over less than half of the input: the rule's message, with those faces in Result)
            Assert.Equal(QuadRemeshStatus.NoFaces, status);
            Assert.NotNull(q.Result);
            if (byTheCoverageRule || q.Error.Contains("below MinOpenCoverage")) {
                Assert.Contains("below MinOpenCoverage", q.Error);
                QuadRemesher.Coverage(q.Result, m, out double total);
                Assert.False(QuadRemesher.CoversEnough(total));
            }
        }

        [Fact]
        public void Compute_ClosedCoverageRule_GivesTheSameStatusAtEveryPowerOfTwoScale()
        {
            var c = PipelineChain.Parse("torus 6 0 | Remesh 478013 | QuadRemesh 4579");
            DMesh3 m = PipelineFuzzer.BuildInput(c);
            var spec = c.Steps[0];
            var r = PipelineFuzzer.FindStep(spec.Name, PipelineFuzzer.AllSteps).Run(new DMesh3(m), new Random(spec.Seed));
            if (r.Mesh != null) m = r.Mesh;
            double edge = m.GetBounds().MaxDim * (0.06 + 0.08 * new Random(c.Steps[1].Seed).NextDouble());
            QuadRemeshStatus baseline = QuadRemeshStatus.NotComputed;
            int baselineFaces = -1;
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                var q = new QuadRemesher(Invariance.Transformed(m, s)) { TargetEdgeLength = s.ApplyLength(edge) };
                QuadRemeshStatus st = q.Compute();
                if (baselineFaces < 0) { baseline = st; baselineFaces = q.Result?.FaceCount ?? 0; }
                Assert.True(st == baseline && (q.Result?.FaceCount ?? 0) == baselineFaces, s.Name + ": " + st + " " + q.Result?.FaceCount + " faces, first " + baseline + " " + baselineFaces);
            }
        }

        const int PINNED_SPLITS = 1530;     // (measured on master)
    }
}
