using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, determinism, and concurrency tests for skipping Anderson extrapolation
    /// (without clearing history) when ||f_k||_2 grows over the previous iterate (#2655).
    /// </summary>
    public class ArapAndersonSaddleStallTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static readonly Matrix3d Frame = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
        static readonly Vector3d FrameShift = new Vector3d(5.0, -3.0, 2.0);

        static DMesh3 MakeBentCylinder(out Dictionary<int, Vector3d> handles)
        {
            var mesh = new DMesh3();
            int radial = 16, rings = 7;
            for (int r = 0; r < rings; ++r)
                for (int i = 0; i < radial; ++i) {
                    double a = 2.0 * Math.PI * i / radial;
                    Vector3d p = Frame * new Vector3d(Math.Cos(a), Math.Sin(a), 0.3 * r) + FrameShift;
                    mesh.AppendVertex(p);
                }
            for (int r = 0; r + 1 < rings; ++r)
                for (int i = 0; i < radial; ++i) {
                    int j = (i + 1) % radial;
                    int a = r * radial + i, b = r * radial + j, c = (r + 1) * radial + j, d = (r + 1) * radial + i;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }

            Vector3d pivot = Frame * new Vector3d(0, 0, 1.8) + FrameShift;
            Matrix3d bendRot = Matrix3d.AxisAngleD(Vector3d.AxisX, 35.0);
            handles = new Dictionary<int, Vector3d>();
            for (int i = 0; i < radial; ++i) {
                handles[i] = mesh.GetVertex(i);
                int top = (rings - 1) * radial + i;
                handles[top] = bendRot * (mesh.GetVertex(top) - pivot) + pivot;
            }
            return mesh;
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.MaxVertexID, b.MaxVertexID);
            foreach (int v in a.VertexIndices()) {
                Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
                Assert.Equal(Bits(pa.x), Bits(pb.x));
                Assert.Equal(Bits(pa.y), Bits(pb.y));
                Assert.Equal(Bits(pa.z), Bits(pb.z));
            }
        }

        static void AssertExactHandles(DMesh3 actual, IReadOnlyDictionary<int, Vector3d> handles)
        {
            foreach (var h in handles) {
                Vector3d p = actual.GetVertex(h.Key);
                Assert.Equal(Bits(h.Value.x), Bits(p.x));
                Assert.Equal(Bits(h.Value.y), Bits(p.y));
                Assert.Equal(Bits(h.Value.z), Bits(p.z));
            }
        }

        [Fact]
        public void ResidualGrowth_SkipsExtrapolationWithoutClearingHistory()
        {
            // Fails on origin/master, which attempts Anderson extrapolation on every iteration >= 1 even when
            // ||f_k||_2 grows, and wipes history on every fallback.
            DMesh3 mesh = MakeBentCylinder(out var handles);
            var probeCalls = new List<(int iter, int history)>();
            var deformer = new ArapMeshDeformer(mesh);
            deformer.CandidateProbe = (iter, history, _) => probeCalls.Add((iter, history));

            var result = deformer.Compute(handles);
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            Assert.NotNull(result.Mesh);
            Assert.True(result.Mesh.CheckValidity());
            AssertExactHandles(result.Mesh, handles);
            Assert.True(MathUtil.IsFinite(result.Energy) && result.Energy >= 0);

            // At least one iteration must be skipped (gap > 1 between consecutive CandidateProbe calls) while
            // keeping the secant history intact (history after the gap > 1 and strictly larger than before, up to depth).
            int depth = deformer.Options.AccelerationDepth;
            bool sawSkipKeepingHistory = false;
            for (int i = 1; i < probeCalls.Count; ++i) {
                int gap = probeCalls[i].iter - probeCalls[i - 1].iter;
                if (gap > 1) {
                    int expectedMin = Math.Min(depth, probeCalls[i - 1].history + gap);
                    if (probeCalls[i].history == expectedMin && probeCalls[i].history > 1) {
                        sawSkipKeepingHistory = true;
                        break;
                    }
                }
            }
            Assert.True(sawSkipKeepingHistory, "expected at least one skipped extrapolation preserving history; calls=" +
                string.Join(", ", probeCalls.ConvertAll(c => $"({c.iter}:{c.history})")));
            Assert.True(probeCalls.Count >= 4, "Anderson acceleration must still propose candidates on shrinking residuals");
        }

        [Fact]
        public void Energy_RemainsMonotoneAcrossBudgets_WhenExtrapolationIsSkipped()
        {
            DMesh3 mesh = MakeBentCylinder(out var handles);
            double prevEnergy = double.PositiveInfinity;
            for (int budget = 1; budget <= 30; ++budget) {
                var d = new ArapMeshDeformer(mesh);
                d.Options.MaxIterations = budget;
                var r = d.Compute(handles);
                Assert.NotNull(r.Mesh);
                Assert.True(r.Mesh.CheckValidity());
                AssertExactHandles(r.Mesh, handles);
                Assert.True(MathUtil.IsFinite(r.Energy) && r.Energy >= 0);
                Assert.True(r.Energy <= prevEnergy, $"budget {budget}: {r.Energy:R} > {prevEnergy:R}");
                prevEnergy = r.Energy;
            }
        }

        [Fact]
        public void BendTriggeringSkips_SerialAndParallelPrepareSolve_AreBitIdentical()
        {
            DMesh3 mesh = MakeBentCylinder(out var baseHandles);
            var shared = new ArapMeshDeformer(mesh);
            var prep = shared.Prepare(baseHandles.Keys);
            Assert.Equal(ArapMeshDeformer.Status.Success, prep.Status);

            Vector3d pivot = Frame * new Vector3d(0, 0, 1.8) + FrameShift;
            int radial = 16, rings = 7;
            var poses = new Dictionary<int, Vector3d>[6];
            for (int k = 0; k < poses.Length; ++k) {
                double angle = 25.0 + 5.0 * k;
                Matrix3d rot = new Quaterniond(new Vector3d(1, 1 + 0.1 * k, 0).Normalized, angle).ToRotationMatrix();
                var h = new Dictionary<int, Vector3d>();
                for (int i = 0; i < radial; ++i) {
                    h[i] = mesh.GetVertex(i);
                    int top = (rings - 1) * radial + i;
                    h[top] = rot * (mesh.GetVertex(top) - pivot) + pivot;
                }
                poses[k] = h;
            }

            var serial = new ArapMeshDeformer.ResultInfo[poses.Length];
            for (int k = 0; k < poses.Length; ++k)
                serial[k] = new ArapMeshDeformer(mesh).Compute(poses[k]);

            var parallelPrepared = new ArapMeshDeformer.ResultInfo[poses.Length];
            var parallelFresh = new ArapMeshDeformer.ResultInfo[poses.Length];
            Parallel.For(0, poses.Length, k => {
                parallelPrepared[k] = shared.Solve(prep, poses[k]);
                parallelFresh[k] = new ArapMeshDeformer(mesh).Compute(poses[k]);
            });

            for (int k = 0; k < poses.Length; ++k) {
                Assert.Equal(ArapMeshDeformer.Status.Success, serial[k].Status);
                Assert.NotNull(serial[k].Mesh);
                Assert.True(serial[k].Mesh.CheckValidity());
                AssertExactHandles(serial[k].Mesh, poses[k]);
                Assert.Equal(serial[k].Status, parallelPrepared[k].Status);
                Assert.Equal(serial[k].Iterations, parallelPrepared[k].Iterations);
                Assert.Equal(Bits(serial[k].Residual), Bits(parallelPrepared[k].Residual));
                Assert.Equal(Bits(serial[k].Energy), Bits(parallelPrepared[k].Energy));
                AssertSameBits(serial[k].Mesh, parallelPrepared[k].Mesh);

                Assert.Equal(serial[k].Status, parallelFresh[k].Status);
                Assert.Equal(serial[k].Iterations, parallelFresh[k].Iterations);
                Assert.Equal(Bits(serial[k].Residual), Bits(parallelFresh[k].Residual));
                Assert.Equal(Bits(serial[k].Energy), Bits(parallelFresh[k].Energy));
                AssertSameBits(serial[k].Mesh, parallelFresh[k].Mesh);
            }
        }

        [Fact]
        public void BendTriggeringSkips_SimilarityAll_IsInvariantAndPowerOfTwoBitIdentical()
        {
            DMesh3 mesh = MakeBentCylinder(out var baseHandles);
            var refCalls = new List<(int iter, int history)>();
            var refDef = new ArapMeshDeformer(mesh);
            refDef.CandidateProbe = (iter, history, _) => refCalls.Add((iter, history));
            var reference = refDef.Compute(baseHandles);
            Assert.Equal(ArapMeshDeformer.Status.Success, reference.Status);
            Assert.True(reference.Mesh.CheckValidity());
            AssertExactHandles(reference.Mesh, baseHandles);

            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mappedHandles = new Dictionary<int, Vector3d>();
                foreach (var h in baseHandles) mappedHandles[h.Key] = s.Apply(h.Value);

                var calls = new List<(int iter, int history)>();
                var d = new ArapMeshDeformer(moved);
                d.CandidateProbe = (iter, history, _) => calls.Add((iter, history));
                var res = d.Compute(mappedHandles);

                Assert.Equal(ArapMeshDeformer.Status.Success, res.Status);
                Assert.True(res.Mesh.CheckValidity(), s.Name);
                AssertExactHandles(res.Mesh, mappedHandles);
                if (s.IsExact) {
                    Assert.Equal(reference.Iterations, res.Iterations);
                    Assert.Equal(Bits(reference.Energy), Bits(res.Energy));
                    Assert.Equal(Bits(reference.Residual), Bits(res.Residual));
                    Assert.Equal(refCalls, calls);
                }
                double tol = Math.Max(1e-5, 64 * s.Resolution(mesh.GetBounds().DiagonalLength));
                foreach (int v in mesh.VertexIndices()) {
                    Vector3d back = s.Inverse(res.Mesh.GetVertex(v));
                    if (s.IsExact) Assert.Equal(reference.Mesh.GetVertex(v), back);
                    else Assert.True(reference.Mesh.GetVertex(v).Distance(back) <= tol,
                        $"{s.Name}: diff={reference.Mesh.GetVertex(v).Distance(back):E3}");
                }
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnOneDeformer_OnSkipTriggeringBend_IsBitIdentical()
        {
            DMesh3 mesh = MakeBentCylinder(out var handles);
            DMesh3 snapshot = new DMesh3(mesh);

            // Second distinct bend pose to ensure no state leaks between solves on the same deformer instance.
            Vector3d pivot = Frame * new Vector3d(0, 0, 1.8) + FrameShift;
            Matrix3d otherRot = Matrix3d.AxisAngleD(Vector3d.AxisY, 40.0);
            var otherHandles = new Dictionary<int, Vector3d>();
            int radial = 16, rings = 7;
            for (int i = 0; i < radial; ++i) {
                otherHandles[i] = mesh.GetVertex(i);
                int top = (rings - 1) * radial + i;
                otherHandles[top] = otherRot * (mesh.GetVertex(top) - pivot) + pivot;
            }

            var callsFirst = new List<(int iter, int history)>();
            var callsSecond = new List<(int iter, int history)>();
            var deformer = new ArapMeshDeformer(mesh);

            deformer.CandidateProbe = (iter, history, _) => callsFirst.Add((iter, history));
            var first = deformer.Compute(handles);

            deformer.CandidateProbe = (iter, history, _) => callsSecond.Add((iter, history));
            var second = deformer.Compute(handles);

            deformer.CandidateProbe = null;
            var other = deformer.Compute(otherHandles);
            var third = deformer.Compute(handles);

            Assert.Equal(ArapMeshDeformer.Status.Success, first.Status);
            Assert.Equal(ArapMeshDeformer.Status.Success, other.Status);
            Assert.NotNull(first.Mesh);
            Assert.True(first.Mesh.CheckValidity());
            AssertExactHandles(first.Mesh, handles);
            AssertSameBits(snapshot, mesh);

            // Confirm the skip guard actually fired during this solve and fired identically on reuse.
            Assert.Equal(callsFirst, callsSecond);
            bool sawSkip = false;
            for (int i = 1; i < callsFirst.Count; ++i)
                if (callsFirst[i].iter - callsFirst[i - 1].iter > 1) { sawSkip = true; break; }
            Assert.True(sawSkip, "expected residual-growth skip during reuse test");

            foreach (var repeat in new[] { second, third }) {
                Assert.Equal(first.Status, repeat.Status);
                Assert.Equal(first.Iterations, repeat.Iterations);
                Assert.Equal(Bits(first.Residual), Bits(repeat.Residual));
                Assert.Equal(Bits(first.Energy), Bits(repeat.Energy));
                AssertSameBits(first.Mesh, repeat.Mesh);
            }
        }
    }
}
