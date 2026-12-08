using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2338 (M3): QuadRemesher's closed guard judged the polygon mesh only. A closed polygon mesh can fail to triangulate closed: a face folded
    /// over an edge that two other faces share has every ear blocked, DPolyMesh.ToDMesh3 cuts that edge anyway and DMesh3 refuses the triangles
    /// of one face. On master such a result was a silent Success with open triangles (the pipeline fuzzer judges the triangles). Now the guard also
    /// judges the triangulation: such a result is not taken from the refined retry, and is NoFaces with the reason where it is the last result.
    /// These tests use the API of master only (RefinedCopy is internal there too), so that they run against the old library (CI "New tests on base").
    /// </summary>
    public class QuadRemesherTriangulatedResultTests
    {
        // the input found by a sweep of the pipeline fuzzer's procedural inputs (5 kinds, sizes 4 to 16, 4 variants, targets 0.06 to 0.15 of the
        // extent) and the scenario shapes (raw, reduced, 4 tie-breaks, 5 targets), each with and without PreserveCreases: 1360 runs on master
        // 44e1dc41 (2026-12-07), one M3. The extruded profile "profile 16 2" (a 2D outline with a hole, QualityMesh2, extruded: 172 triangles,
        // Euler characteristic 0) with PreserveCreases at a target of 0.15 of its extent. On master its first run has 49 boundary vertices, the
        // run on the refined copy (756 splits) is closed as polygons but its triangulation skips 1 face and has 4 open edges, and that run was taken:
        // Success
        const double F = 0.15;

        // (the fuzzer's "profile 16 2" with the portable sine and cosine: the same points on every platform, and on Linux the same as the fuzzer's)
        static DMesh3 Profile() => ProfileInput.Build(16, 2, portable: true);

        static double TargetOf(DMesh3 m) => F * m.GetBounds().MaxDim;

        // the copy the retry runs on: as its input, the M3 result is the first run's, and the retry has nothing to refine (no edge above half the target)
        static DMesh3 RefinedProfile(out double target)
        {
            DMesh3 m = Profile();
            target = TargetOf(m);
            DMesh3 fine = QuadRemesher.RefinedCopy(m, 0.5 * target, out int splits);
            Assert.Equal(756, splits);
            return fine;
        }

        static QuadRemesher Run(DMesh3 m, double target)
        {
            var qr = new QuadRemesher(m) { TargetEdgeLength = target, PreserveCreases = true };
            qr.Compute();
            return qr;
        }

        // the result is closed as polygons, and its triangulation is not
        static void AssertFoldedResult(DPolyMesh r, string what)
        {
            Assert.NotNull(r);
            PolyMeshMetrics pm = PolyMeshMetrics.Compute(r);
            Assert.True(pm.BoundaryVertices == 0, what + ": " + pm.BoundaryVertices + " boundary vertices");
            Assert.False(QuadBooleanScenarioShapes.TriangulatesClosed(r), what + ": the result triangulates closed");
        }

        // the backstop: the last result is closed as polygons but not as triangles, so it is NoFaces with that reason and the mesh in Result (the
        // backstop alone: the fallback of #2338 option A splits the blocked face, QuadHoleFillTests.BlockedFace_IsSplitByTheFallback)
        [Fact]
        public void ClosedPolygonsThatDoNotTriangulateClosed_AreNotASuccess()
        {
            DMesh3 fine = RefinedProfile(out double target);
            Assert.True(fine.IsClosed());
            string before = PortableMath.Hash(fine);
            var qr = new QuadRemesher(fine) { TargetEdgeLength = target, PreserveCreases = true, HoleFallback = false };
            qr.Compute();
            Assert.True(qr.Status == QuadRemeshStatus.NoFaces, qr.Status + " " + qr.Error);
            Assert.False(qr.Success);
            Assert.Contains("do not close up", qr.Error);
            Assert.Contains("closed as polygons, but their triangulation (DPolyMesh.ToDMesh3) is open: skipped faces 1, open edges 4", qr.Error);
            Assert.Equal(0, qr.RefinementSplits);
            AssertFoldedResult(qr.Result, "refined profile");
            Assert.Equal(before, PortableMath.Hash(fine));          // the caller's mesh is not modified
        }

        // the retry: a refined run whose triangles are open is not taken over the first run (it was taken on master, a Success); the first run's
        // open mesh stays, NoFaces with its reason
        [Fact]
        public void RefinedRunWithOpenTriangles_IsNotTakenOverTheFirstRun()
        {
            DMesh3 m = Profile();
            Assert.True(m.IsClosed());
            QuadRemesher qr = Run(m, TargetOf(m));
            Assert.True(qr.Status == QuadRemeshStatus.NoFaces, qr.Status + " " + qr.Error);
            Assert.Contains("do not close up (49 boundary vertices", qr.Error);
            Assert.Equal(0, qr.RefinementSplits);
            Assert.Equal(49, PolyMeshMetrics.Compute(qr.Result).BoundaryVertices);
        }

        // the retry trigger: a first run that is closed as polygons but not as triangles is retried on the refined copy like a run with a boundary,
        // and that run closes. Found by a second sweep (2026-12-07): the contoured torus "torus 4 0" (at this size 4 closed components) refined to 0.065 of its extent (RefinedCopy at
        // half of 0.13 of it), remeshed at 0.8 of 0.13 of it. On master the first run was taken: Success, its triangulation open
        [Fact]
        public void FoldedFirstRun_IsRetriedOnTheRefinedCopy_AndCloses()
        {
            DMesh3 m = PipelineFuzzer.BuildInput(PipelineChain.Parse("torus 4 0"));
            double f = 0.13 * m.GetBounds().MaxDim;
            DMesh3 fine = QuadRemesher.RefinedCopy(m, 0.5 * f, out int _);
            Assert.True(fine.IsClosed());
            var qr = new QuadRemesher(fine) { TargetEdgeLength = 0.8 * f };
            qr.Compute();
            // (at size 4 the contour of the torus is 4 closed components, Euler characteristic 8; the result has the input's)
            int euler = fine.VertexCount - fine.EdgeCount + fine.TriangleCount;
            Assert.Equal(8, euler);
            QuadBooleanScenarioShapes.AssertClosed(qr, euler, "torus 4 0, refined");
            Assert.True(qr.RefinementSplits > 0, "the first run was taken");
        }

        // invariance over Similarity.All(): the same status in every frame; under the 2^k scales the same polygon mesh bit for bit (scaled) and the
        // same Error; in the other frames the contract (closed as polygons and as triangles, or NoFaces with a reason)
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the identity run, shared by the frames (one PreserveCreases run per case)
        static readonly Lazy<QuadRemesher> IdentityRun = new Lazy<QuadRemesher>(() => { DMesh3 fine = RefinedProfile(out double t); return Run(fine, t); });

        [Theory, MemberData(nameof(Frames))]
        public void FoldedResult_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 fine = RefinedProfile(out double target);
            QuadRemesher baseQr = IdentityRun.Value;
            QuadRemesher qr = Run(Invariance.Transformed(fine, sim), sim.Scale * target);
            if (sim.IsExact) {
                Assert.Equal(baseQr.Status, qr.Status);
                Assert.Equal(baseQr.Error, qr.Error);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(baseQr.Result), QuadBooleanScenarioShapes.Hash(qr.Result, sim.Scale));
                return;
            }
            if (qr.Status == QuadRemeshStatus.Success) {
                QuadBooleanScenarioShapes.AssertClosed(qr, 0, frame);
                return;
            }
            Assert.True(qr.Status == QuadRemeshStatus.NoFaces, frame + ": " + qr.Status + " " + qr.Error);
            Assert.Contains("do not close up", qr.Error);
            Assert.NotNull(qr.Result);
        }

        // reuse: one instance computes the folded case, the profile (another path through the retry) and the folded case again, each equal to a
        // fresh instance
        [Fact]
        public void FoldedResult_ReusedInstance_EqualsFreshInstance()
        {
            DMesh3 fine = RefinedProfile(out double target);
            DMesh3 m = Profile();
            QuadRemesher fresh = Run(fine, target), freshProfile = Run(m, target);
            var qr = new QuadRemesher(fine) { TargetEdgeLength = target, PreserveCreases = true };
            foreach (var step in new[] { (fine, fresh), (m, freshProfile), (fine, fresh) }) {
                qr.Mesh = step.Item1;
                qr.Compute();
                Assert.Equal(step.Item2.Status, qr.Status);
                Assert.Equal(step.Item2.Error, qr.Error);
                Assert.Equal(step.Item2.RefinementSplits, qr.RefinementSplits);
                Assert.Equal(QuadBooleanScenarioShapes.Hash(step.Item2.Result), QuadBooleanScenarioShapes.Hash(qr.Result));
            }
        }
    }
}
