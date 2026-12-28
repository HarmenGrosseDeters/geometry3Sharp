using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The opt-in self-intersection check and backtracking of <see cref="ArapMeshDeformer"/> (#2708): the verdict is the exact check of the
    /// returned mesh, the option is off by default and then changes nothing, backtracking returns a clean mesh at a fraction of the handle motion.
    /// Scene: two cubes with a gap, all vertices of the first one are handles and move by `shift` towards the second, whose first 8 vertices are anchored.
    /// </summary>
    public class ArapSelfIntersectionCheckTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static DMesh3 TwoCubes(out double gap)
        {
            var g = new GridBox3Generator { EdgeVertices = 4 }; g.Generate(); DMesh3 a = g.MakeDMesh();
            var g2 = new GridBox3Generator { EdgeVertices = 4 }; g2.Generate(); DMesh3 b = g2.MakeDMesh();
            double width = a.GetBounds().Width;
            MeshTransforms.Translate(b, new Vector3d(2 * width, 0, 0));
            gap = b.GetBounds().Min.x - a.GetBounds().Max.x;
            MeshEditor.Append(a, b);
            return a;
        }


        /// <summary>A bar of 8 x 1 x 1: the left tenth is anchored, the right tenth moves by (dx, 0, dz) times the length. Unlike the cube scene the trials need many iterations (50 at the default), so an iteration limit is observable.</summary>
        static DMesh3 Bar(out double length, double dx, double dz, out Dictionary<int, Vector3d> handles)
        {
            var g = new GridBox3Generator { EdgeVertices = 12 }; g.Generate(); DMesh3 a = g.MakeDMesh();
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v); a.SetVertex(v, new Vector3d(p.x * 8, p.y, p.z)); }
            var box = a.GetBounds(); length = box.Width; double L = length;
            handles = new Dictionary<int, Vector3d>();
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v);
                if (p.x <= box.Min.x + 0.1 * L) handles[v] = p;
                else if (p.x >= box.Max.x - 0.1 * L) handles[v] = p + new Vector3d(dx * L, 0, dz * L);
            }
            return a;
        }

        static Dictionary<int, Vector3d> Handles(DMesh3 mesh, double shiftX)
        {
            int na = mesh.VertexCount / 2;
            var h = new Dictionary<int, Vector3d>();
            for (int v = 0; v < na; ++v) h[v] = mesh.GetVertex(v) + new Vector3d(shiftX, 0, 0);
            foreach (int v in mesh.VertexIndices().Where(v => v >= na).Take(8)) h[v] = mesh.GetVertex(v);
            return h;
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            foreach (int v in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                Assert.Equal(Bits(pa.x), Bits(pb.x)); Assert.Equal(Bits(pa.y), Bits(pb.y)); Assert.Equal(Bits(pa.z), Bits(pb.z));
            }
        }

        [Fact]
        public void Scene_InputIsCleanAndTheLargeShiftCrosses()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            Assert.True(gap > 0);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(mesh));
            var res = new ArapMeshDeformer(mesh).Compute(Handles(mesh, 1.5 * gap));   // oracle for the tests below: the full motion intersects
            Assert.True(MeshRepairMetrics.HasSelfIntersections(res.Mesh));
        }

        [Fact]
        public void OffByDefault_ReportsNotCheckedAndFractionOne()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var res = new ArapMeshDeformer(mesh).Compute(Handles(mesh, 1.5 * gap));
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.NotChecked, res.SelfIntersections);
            Assert.Equal(1.0, res.HandleFraction);
            Assert.False(new ArapMeshDeformer(mesh).Options.CheckSelfIntersections);
            Assert.False(new ArapMeshDeformer(mesh).Options.BacktrackToClean);
        }

        [Fact]
        public void Check_CleanResultIsReportedCleanAndUnchanged()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var h = Handles(mesh, 0.3 * gap);
            var plain = new ArapMeshDeformer(mesh).Compute(h);
            var d = new ArapMeshDeformer(mesh); d.Options.CheckSelfIntersections = true;
            var res = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
            Assert.Equal(1.0, res.HandleFraction);
            Assert.Equal(plain.Status, res.Status);
            AssertSameBits(plain.Mesh, res.Mesh);
        }

        [Fact]
        public void Check_CrossingIsReportedAndTheMeshIsTheUncheckedOne()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var h = Handles(mesh, 1.5 * gap);
            var plain = new ArapMeshDeformer(mesh).Compute(h);
            var d = new ArapMeshDeformer(mesh); d.Options.CheckSelfIntersections = true;
            var res = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Intersects, res.SelfIntersections);
            Assert.Equal(1.0, res.HandleFraction);
            AssertSameBits(plain.Mesh, res.Mesh);
        }

        [Fact]
        public void Check_IntersectingInputIsNotBlamedOnTheDeformation()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            // overlapping input: the first cube sits half inside the second one
            var overlapped = new DMesh3(mesh);
            int na = mesh.VertexCount / 2;
            for (int v = 0; v < na; ++v) overlapped.SetVertex(v, mesh.GetVertex(v) + new Vector3d(1.5 * gap, 0, 0));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(overlapped));
            var d = new ArapMeshDeformer(overlapped); d.Options.BacktrackToClean = true;
            var res = d.Compute(Handles(overlapped, 0.1 * gap));
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, res.SelfIntersections);
            Assert.Equal(1.0, res.HandleFraction);
        }

        [Fact]
        public void Backtrack_ReturnsACleanMeshAtAFractionOfTheMotion()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            double shift = 1.5 * gap;
            var h = Handles(mesh, shift);
            var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true;
            var res = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(res.Mesh));
            Assert.Equal(42.0 / 64, res.HandleFraction);                 // the cubes touch at 2/3 of the shift: 1/2, 3/4, 5/8, 11/16, 21/32, 43/64 -> 42/64 is the largest clean one of 6 steps
            // the handles are at the scaled positions, not at the requested ones
            Assert.Equal(mesh.GetVertex(0).x + res.HandleFraction * shift, res.Mesh.GetVertex(0).x, 12);
            Assert.True(res.Mesh.CheckValidity());
        }

        [Theory]
        [InlineData(1, 0.5)]            // only t = 1/2 is tried and it is clean
        [InlineData(2, 0.5)]
        [InlineData(3, 0.625)]
        [InlineData(4, 0.625)]
        [InlineData(5, 0.65625)]
        public void Backtrack_StepCountSetsTheExactFraction(int steps, double expected)
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackSteps = steps;
            var res = d.Compute(Handles(mesh, 1.5 * gap));
            Assert.Equal(expected, res.HandleFraction);
        }

        [Fact]
        public void Backtrack_NoCleanFractionGivesACopyOfTheInput()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackSteps = 1;   // only t = 1/2 is tried
            var res = d.Compute(Handles(mesh, 3.0 * gap));                                                          // and it intersects
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
            Assert.Equal(0.0, res.HandleFraction);
            Assert.NotSame(mesh, res.Mesh);
            AssertSameBits(mesh, res.Mesh);
        }

        [Fact]
        public void InvalidBacktrackSteps_AreInvalidInput()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            foreach (int steps in new[] { 0, 21, -1 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.BacktrackSteps = steps; d.Options.BacktrackToClean = true;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, d.Compute(Handles(mesh, 0.1 * gap)).Status);
                var unused = new ArapMeshDeformer(mesh); unused.Options.BacktrackSteps = steps;                    // validated only when it is used
                Assert.Equal(ArapMeshDeformer.Status.Success, unused.Compute(Handles(mesh, 0.1 * gap)).Status);
            }
        }

        [Fact]
        public void PrepareSolve_WithBacktrack_EqualsCompute_AndIsRepeatableAcrossThreads()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var h = Handles(mesh, 1.5 * gap);
            var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true;
            var reference = d.Compute(h);
            var prep = d.Prepare(h.Keys);
            var results = new ArapMeshDeformer.ResultInfo[6];
            Parallel.For(0, results.Length, i => results[i] = d.Solve(prep, h));
            foreach (var r in results) {
                Assert.Equal(reference.HandleFraction, r.HandleFraction);
                Assert.Equal(reference.SelfIntersections, r.SelfIntersections);
                AssertSameBits(reference.Mesh, r.Mesh);
            }
            var again = d.Compute(h);                                                                                // reuse of one instance
            Assert.Equal(reference.HandleFraction, again.HandleFraction);
            AssertSameBits(reference.Mesh, again.Mesh);
        }

        [Fact]
        public void Backtrack_SimilarityAll_GivesTheSameFractionAndPowerOfTwoBitIdenticalMeshes()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var h = Handles(mesh, 1.5 * gap);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.BacktrackToClean = true;
            var reference = d0.Compute(h);
            Assert.InRange(reference.HandleFraction, 0.1, 0.99);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mapped = new Dictionary<int, Vector3d>();
                foreach (var kv in h) mapped[kv.Key] = s.Apply(kv.Value);
                var d = new ArapMeshDeformer(moved); d.Options.BacktrackToClean = true;
                var res = d.Compute(mapped);
                Assert.Equal(reference.HandleFraction, res.HandleFraction);
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
                double tol = Math.Max(1e-5, 64 * s.Resolution(mesh.GetBounds().DiagonalLength));
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d back = s.Inverse(res.Mesh.GetVertex(v));
                    if (s.IsExact) Assert.Equal(reference.Mesh.GetVertex(v), back);
                    else Assert.True(reference.Mesh.GetVertex(v).Distance(back) <= tol, $"{s.Name}: {reference.Mesh.GetVertex(v).Distance(back):E3}");
                }
            }
        }

        [Fact]
        public void TrialIterations_ZeroAndTheFullLimitAreBitIdenticalToTheDefault()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var h);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.BacktrackToClean = true;
            var reference = d0.Compute(h);
            foreach (int limit in new[] { 0, d0.Options.MaxIterations }) {
                var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackTrialIterations = limit;
                var res = d.Compute(h);
                Assert.Equal(reference.HandleFraction, res.HandleFraction);
                Assert.Equal(reference.Status, res.Status);
                AssertSameBits(reference.Mesh, res.Mesh);
            }
        }

        [Fact]
        public void TrialIterations_LimitedTrialsStayExactlyCleanAndRespectTheLimit()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var h);
            var full = new ArapMeshDeformer(mesh).Compute(h);
            Assert.True(full.Iterations > 20 && MeshRepairMetrics.HasSelfIntersections(full.Mesh));   // oracle: the full motion crosses and a solve needs many iterations
            foreach (int limit in new[] { 1, 3, 20 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackTrialIterations = limit;
                var res = d.Compute(h);
                Assert.True(res.HandleFraction > 0 && res.HandleFraction < 1, $"limit {limit}: fraction {res.HandleFraction}");
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.Clean, res.SelfIntersections);
                Assert.False(MeshRepairMetrics.HasSelfIntersections(res.Mesh));   // the guarantee is the exact check, not the iteration count
                Assert.Equal(limit, res.Iterations);
                Assert.Equal(ArapMeshDeformer.Status.MaxIterations, res.Status);
            }
        }

        [Fact]
        public void TrialIterations_TheRequestedMotionStillUsesMaxIterations()
        {
            DMesh3 mesh = Bar(out _, -0.5, 0.3, out var h);   // no crossing: no trial, so the limit must not apply
            var d0 = new ArapMeshDeformer(mesh); d0.Options.BacktrackToClean = true;
            var reference = d0.Compute(h);
            Assert.Equal(1.0, reference.HandleFraction); Assert.True(reference.Iterations > 20);
            var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackTrialIterations = 1;
            var res = d.Compute(h);
            Assert.Equal(1.0, res.HandleFraction);
            Assert.Equal(reference.Iterations, res.Iterations);
            AssertSameBits(reference.Mesh, res.Mesh);
        }

        [Fact]
        public void TrialIterations_AboveMaxIterationsRaisesTheTrialBudget()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var h);
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 5; d.Options.BacktrackToClean = true; d.Options.BacktrackTrialIterations = 30;
            var res = d.Compute(h);
            Assert.InRange(res.HandleFraction, 0.01, 0.99);
            Assert.Equal(30, res.Iterations);   // the trials replace MaxIterations (5), also upwards
            Assert.False(MeshRepairMetrics.HasSelfIntersections(res.Mesh));
        }

        [Fact]
        public void TrialIterations_BacktrackStepsAreStillValidated()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            foreach (int steps in new[] { 0, 21 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.BacktrackToClean = true; d.Options.BacktrackSteps = steps; d.Options.BacktrackTrialIterations = 5;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, d.Compute(Handles(mesh, 0.1 * gap)).Status);
            }
        }

        [Fact]
        public void TrialIterations_NegativeIsInvalidOnlyWhenBacktracking()
        {
            DMesh3 mesh = TwoCubes(out double gap);
            var h = Handles(mesh, 0.1 * gap);
            var off = new ArapMeshDeformer(mesh); off.Options.BacktrackTrialIterations = -1;
            Assert.NotEqual(ArapMeshDeformer.Status.InvalidInput, off.Compute(h).Status);
            var on = new ArapMeshDeformer(mesh); on.Options.BacktrackToClean = true; on.Options.BacktrackTrialIterations = -1;
            Assert.Equal(ArapMeshDeformer.Status.InvalidInput, on.Compute(h).Status);
        }

        [Fact]
        public void TrialIterations_SimilarityAll_GivesTheSameFractionAndPowerOfTwoBitIdenticalMeshes()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var h);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.BacktrackToClean = true; d0.Options.BacktrackTrialIterations = 3;
            var reference = d0.Compute(h);
            Assert.InRange(reference.HandleFraction, 0.05, 0.99); Assert.Equal(3, reference.Iterations);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mapped = new Dictionary<int, Vector3d>();
                foreach (var kv in h) mapped[kv.Key] = s.Apply(kv.Value);
                var d = new ArapMeshDeformer(moved); d.Options.BacktrackToClean = true; d.Options.BacktrackTrialIterations = 3;
                var res = d.Compute(mapped);
                Assert.Equal(reference.HandleFraction, res.HandleFraction);
                if (s.IsExact) foreach (int v in mesh.VertexIndices()) Assert.Equal(reference.Mesh.GetVertex(v), s.Inverse(res.Mesh.GetVertex(v)));
            }
        }

        [Fact]
        public void PrepareSolve_ReusesChecker_AndMatchesExactHasSelfIntersectionsAcrossCleanAndCrossingPoses()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var hCross);
            var d = new ArapMeshDeformer(mesh);
            d.Options.CheckSelfIntersections = true;
            var prep = d.Prepare(hCross.Keys);
            Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);

            var hClean = hCross.ToDictionary(kv => kv.Key, kv => mesh.GetVertex(kv.Key));
            foreach (var h in new[] { hClean, hCross, hClean, hCross }) {
                var res = d.Solve(prep, h);
                bool hasSi = MeshRepairMetrics.HasSelfIntersections(res.Mesh);
                var expected = hasSi ? ArapMeshDeformer.SelfIntersectionStatus.Intersects : ArapMeshDeformer.SelfIntersectionStatus.Clean;
                Assert.Equal(expected, res.SelfIntersections);
            }
        }

        [Fact]
        public void PrepareSolve_ConcurrentCallsWithCheckSelfIntersections_AreRaceFreeAndDeterministic()
        {
            DMesh3 mesh = Bar(out _, -0.8, 0.3, out var hCross);
            var d = new ArapMeshDeformer(mesh);
            d.Options.CheckSelfIntersections = true;
            var prep = d.Prepare(hCross.Keys);
            var hClean = hCross.ToDictionary(kv => kv.Key, kv => mesh.GetVertex(kv.Key));
            var verdicts = new ArapMeshDeformer.SelfIntersectionStatus[16];
            System.Threading.Tasks.Parallel.For(0, verdicts.Length, i => {
                var res = d.Solve(prep, (i % 2 == 0) ? hClean : hCross);
                verdicts[i] = res.SelfIntersections;
            });
            for (int i = 0; i < verdicts.Length; i++) {
                var expected = (i % 2 == 0) ? ArapMeshDeformer.SelfIntersectionStatus.Clean : ArapMeshDeformer.SelfIntersectionStatus.Intersects;
                Assert.Equal(expected, verdicts[i]);
            }
        }

        [Fact]
        public void PrepareSolve_ConcurrentCallsWithVerifyContinuousPath_AreRaceFree()
        {
            // Clean input: moving cube A straight past cube B -> discrete end pose is Clean, continuous path crosses (PathIntersects).
            DMesh3 cleanMesh = TwoCubes(out double gap);
            var hCleanCross = Handles(cleanMesh, 4.0 * gap);
            var dClean = new ArapMeshDeformer(cleanMesh);
            dClean.Options.VerifyContinuousPath = true;
            var prepClean = dClean.Prepare(hCleanCross.Keys);
            var refClean = dClean.Solve(prepClean, hCleanCross);
            Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, refClean.SelfIntersections);

            // Crossing input: overlapping cubes -> discrete or continuous check must always attribute to InputIntersects.
            DMesh3 crossingMesh = TwoCubes(out double gap2);
            int na = crossingMesh.VertexCount / 2;
            for (int v = 0; v < na; ++v)
                crossingMesh.SetVertex(v, crossingMesh.GetVertex(v) + new Vector3d(1.5 * gap2, 0, 0));
            Assert.True(MeshRepairMetrics.HasSelfIntersections(crossingMesh));
            var hCrossMove = Handles(crossingMesh, 0.2 * gap2);
            var dCross = new ArapMeshDeformer(crossingMesh);
            dCross.Options.VerifyContinuousPath = true;
            var prepCross = dCross.Prepare(hCrossMove.Keys);

            var cleanResults = new ArapMeshDeformer.ResultInfo[24];
            var crossResults = new ArapMeshDeformer.ResultInfo[24];
            Parallel.For(0, 24, i => {
                cleanResults[i] = dClean.Solve(prepClean, hCleanCross);
                crossResults[i] = dCross.Solve(prepCross, hCrossMove);
            });
            for (int i = 0; i < 24; i++) {
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.PathIntersects, cleanResults[i].SelfIntersections);
                AssertSameBits(refClean.Mesh, cleanResults[i].Mesh);
                Assert.Equal(ArapMeshDeformer.SelfIntersectionStatus.InputIntersects, crossResults[i].SelfIntersections);
            }
        }
    }
}
