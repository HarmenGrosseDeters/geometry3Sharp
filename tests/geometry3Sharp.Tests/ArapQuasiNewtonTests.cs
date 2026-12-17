using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The opt-in preconditioned L-BFGS step of <see cref="ArapMeshDeformer"/> (#2655): off by default and then bit for bit the old iteration; on, the energy never rises,
    /// the result is the same minimum, the two-loop recursion equals a dense BFGS update, and the result is invariant under the similarities of the harness.
    /// Scene: a bar of 8 x 1 x 1 whose left tenth is anchored and whose right tenth is moved (a bend that needs many iterations).
    /// </summary>
    public class ArapQuasiNewtonTests
    {
        static long Bits(double x) => BitConverter.DoubleToInt64Bits(x);

        static DMesh3 Bar(out Dictionary<int, Vector3d> handles, int edgeVertices = 7)
        {
            var g = new GridBox3Generator { EdgeVertices = edgeVertices }; g.Generate(); DMesh3 a = g.MakeDMesh();
            foreach (int v in a.VertexIndices()) { Vector3d p = a.GetVertex(v); a.SetVertex(v, new Vector3d(p.x * 8, p.y, p.z)); }
            var box = a.GetBounds(); double L = box.Width;
            handles = new Dictionary<int, Vector3d>();
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v);
                if (p.x <= box.Min.x + 0.1 * L) handles[v] = p;
                else if (p.x >= box.Max.x - 0.1 * L) handles[v] = p + new Vector3d(-0.5 * L, 0, 0.3 * L);
            }
            return a;
        }

        static ArapMeshDeformer.ResultInfo Run(DMesh3 m, Dictionary<int, Vector3d> h, int iters, int quasi, int halvings = 4, double energyTol = 0)
        {
            var d = new ArapMeshDeformer(m);
            d.Options.MaxIterations = iters; d.Options.EnergyTolerance = energyTol; d.Options.QuasiNewtonHistory = quasi; d.Options.QuasiNewtonHalvings = halvings;
            return d.Compute(h);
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
        public void Off_IsBitIdenticalToTheDefaultAndTheHalvingsAreIgnored()
        {
            DMesh3 mesh = Bar(out var h);
            var d0 = new ArapMeshDeformer(mesh); d0.Options.MaxIterations = 40;
            var reference = d0.Compute(h);
            var d1 = new ArapMeshDeformer(mesh); d1.Options.MaxIterations = 40; d1.Options.QuasiNewtonHistory = 0; d1.Options.QuasiNewtonHalvings = 99;
            var res = d1.Compute(h);
            Assert.Equal(reference.Status, res.Status); Assert.Equal(reference.Iterations, res.Iterations);
            Assert.Equal(Bits(reference.Energy), Bits(res.Energy));
            AssertSameBits(reference.Mesh, res.Mesh);
            Assert.Equal(0, res.QuasiNewtonLocalSteps); Assert.Equal(0, res.QuasiNewtonFallbacks); Assert.Equal(0, res.QuasiNewtonSkippedPairs);
        }

        [Fact]
        public void InvalidValues_AreInvalidInput_AndHalvingsOnlyWhenOn()
        {
            DMesh3 mesh = Bar(out var h);
            foreach (int q in new[] { -1, 33 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.QuasiNewtonHistory = q;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, d.Compute(h).Status);
            }
            foreach (int hv in new[] { -1, 17 }) {
                var on = new ArapMeshDeformer(mesh); on.Options.QuasiNewtonHistory = 5; on.Options.QuasiNewtonHalvings = hv;
                Assert.Equal(ArapMeshDeformer.Status.InvalidInput, on.Compute(h).Status);
                var off = new ArapMeshDeformer(mesh); off.Options.MaxIterations = 3; off.Options.QuasiNewtonHalvings = hv;
                Assert.NotEqual(ArapMeshDeformer.Status.InvalidInput, off.Compute(h).Status);
            }
            foreach (int q in new[] { 1, 32 }) {
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 3; d.Options.QuasiNewtonHistory = q;
                Assert.NotEqual(ArapMeshDeformer.Status.InvalidInput, d.Compute(h).Status);
            }
        }

        [Fact]
        public void EnergyNeverRisesWithTheIterationBudget_AndBeatsPlainLocalGlobal()
        {
            DMesh3 mesh = Bar(out var h);
            double prev = double.MaxValue;
            foreach (int it in new[] { 3, 6, 10, 20, 40 }) {
                var q = Run(mesh, h, it, 5);
                Assert.True(q.Energy <= prev, $"{it}: {q.Energy:R} > {prev:R}"); prev = q.Energy;
                var plain = new ArapMeshDeformer(mesh); plain.Options.MaxIterations = it; plain.Options.EnergyTolerance = 0; plain.Options.AccelerationDepth = 0;
                Assert.True(q.Energy < plain.Compute(h).Energy, $"{it}");
                Assert.True(q.QuasiNewtonLocalSteps > 0 || it <= 1);
            }
        }

        [Fact]
        public void ConvergesToTheSameEnergyAsTheDefault_AndReturnsAValidClosedMesh()
        {
            DMesh3 mesh = Bar(out var h);
            var a = Run(mesh, h, 3000, 0); var q = Run(mesh, h, 3000, 5);
            Assert.Equal(ArapMeshDeformer.Status.Success, q.Status);
            Assert.True(Math.Abs(a.Energy - q.Energy) <= 1e-6 * a.Energy, $"{a.Energy:R} {q.Energy:R}");
            Assert.True(q.Mesh.CheckValidity(eFailMode: FailMode.ReturnOnly) && q.Mesh.IsClosed());
            foreach (int v in q.Mesh.VertexIndices()) Assert.True(q.Mesh.GetVertex(v).IsFinite);
            // handles stay exact
            foreach (var kv in h) { Vector3d p = q.Mesh.GetVertex(kv.Key); Assert.Equal(kv.Value.x, p.x, 6); Assert.Equal(kv.Value.z, p.z, 6); }
        }

        [Fact]
        public void ReuseGivesTheSameBits_AndTheCountersAreConsistent()
        {
            DMesh3 mesh = Bar(out var h);
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 40; d.Options.EnergyTolerance = 0; d.Options.QuasiNewtonHistory = 5;
            var r1 = d.Compute(h); var r2 = d.Compute(h);
            Assert.Equal(Bits(r1.Energy), Bits(r2.Energy)); Assert.Equal(r1.Iterations, r2.Iterations);
            AssertSameBits(r1.Mesh, r2.Mesh);
            Assert.Equal(r1.QuasiNewtonLocalSteps, r2.QuasiNewtonLocalSteps);
            Assert.True(r1.QuasiNewtonLocalSteps >= 1 && r1.QuasiNewtonFallbacks <= r1.Iterations && r1.QuasiNewtonSkippedPairs <= r1.Iterations);
        }

        [Fact]
        public void ZeroHalvings_StillNeverRaisesTheEnergy()
        {
            DMesh3 mesh = Bar(out var h);
            double prev = double.MaxValue;
            foreach (int it in new[] { 2, 4, 8, 16, 32 }) { var q = Run(mesh, h, it, 3, halvings: 0); Assert.True(q.Energy <= prev); prev = q.Energy; }
        }

        [Fact]
        public void SimilarityAll_ExactScalesAreBitIdentical_OthersAgree()
        {
            DMesh3 mesh = Bar(out var h);
            var reference = Run(mesh, h, 100, 5);
            foreach (Similarity s in Similarity.All()) {
                var moved = new DMesh3(mesh);
                foreach (int v in moved.VertexIndices()) moved.SetVertex(v, s.Apply(mesh.GetVertex(v)));
                var mapped = new Dictionary<int, Vector3d>(); foreach (var kv in h) mapped[kv.Key] = s.Apply(kv.Value);
                var res = Run(moved, mapped, 100, 5);
                if (s.IsExact) { Assert.Equal(reference.Status, res.Status); Assert.Equal(reference.Iterations, res.Iterations); Assert.Equal(Bits(reference.Energy), Bits(res.Energy)); Assert.Equal(reference.QuasiNewtonLocalSteps, res.QuasiNewtonLocalSteps); }
                // RotatedUtmMillimetre is the documented extreme frame: ARAP (also the default solver) can end at another stationary point there (#2655)
                else if (s != Similarity.RotatedUtmMillimetre) Assert.True(Math.Abs(res.Energy - reference.Energy) <= 1e-6 * reference.Energy, s.Name);
            }
        }

        // Dense reference of the limited-memory inverse update: H0 = L^-1, then for every stored pair H = (I - rho s y^T) H (I - rho y s^T) + rho s s^T.
        static double[,] Dense(double[,] a) => (double[,])a.Clone();
        static double[,] Mul(double[,] a, double[,] b)
        {
            int n = a.GetLength(0); var c = new double[n, n];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) { double t = 0; for (int k = 0; k < n; ++k) t += a[i, k] * b[k, j]; c[i, j] = t; }
            return c;
        }
        static double[] Mul(double[,] a, double[] x)
        {
            int n = x.Length; var y = new double[n];
            for (int i = 0; i < n; ++i) { double t = 0; for (int k = 0; k < n; ++k) t += a[i, k] * x[k]; y[i] = t; }
            return y;
        }
        static double[,] Inverse(double[,] a)
        {
            int n = a.GetLength(0); var m = new double[n, 2 * n];
            for (int i = 0; i < n; ++i) { for (int j = 0; j < n; ++j) m[i, j] = a[i, j]; m[i, n + i] = 1; }
            for (int c = 0; c < n; ++c) {
                int piv = c; for (int r = c + 1; r < n; ++r) if (Math.Abs(m[r, c]) > Math.Abs(m[piv, c])) piv = r;
                for (int j = 0; j < 2 * n; ++j) { double t = m[c, j]; m[c, j] = m[piv, j]; m[piv, j] = t; }
                double d = m[c, c]; for (int j = 0; j < 2 * n; ++j) m[c, j] /= d;
                for (int r = 0; r < n; ++r) if (r != c) { double f = m[r, c]; for (int j = 0; j < 2 * n; ++j) m[r, j] -= f * m[c, j]; }
            }
            var inv = new double[n, n]; for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) inv[i, j] = m[i, n + j]; return inv;
        }

        [Fact]
        public void TwoLoopRecursion_EqualsTheDenseBfgsInverse_AlsoAfterTheRingWraps()
        {
            const int n = 7, capacity = 3, pairs = 8;
            var rng = new Random(12345);
            double R() => rng.NextDouble() - 0.5;
            var G = new double[n, n]; for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) G[i, j] = R();
            var L = Mul(G, Transpose(G)); for (int i = 0; i < n; ++i) L[i, i] += 1.0;       // SPD "Laplacian"
            var Bm = new double[n, n]; { var C = new double[n, n]; for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) C[i, j] = R(); Bm = Mul(C, Transpose(C)); for (int i = 0; i < n; ++i) Bm[i, i] += 0.5; }
            var Linv = Inverse(L);
            var memory = new ArapMeshDeformer.QuasiNewtonMemory(capacity, n);
            var storedS = new List<double[]>(); var storedY = new List<double[]>();
            for (int p = 0; p < pairs; ++p) {
                var s = new double[n]; for (int i = 0; i < n; ++i) s[i] = R();
                var y = Mul(Bm, s);                                  // s^T y > 0 (Bm SPD)
                var df = Mul(Linv, y); for (int i = 0; i < n; ++i) df[i] = -df[i];     // y = -L df
                Assert.True(memory.TryAdd(s, Mul(L, s), df, Mul(L, df)));
                storedS.Add(s); storedY.Add(y);
            }
            Assert.Equal(capacity, memory.Count);
            // dense: the last `capacity` pairs applied to H0 = L^-1, oldest first
            var H = Dense(Linv);
            for (int p = pairs - capacity; p < pairs; ++p) {
                var s = storedS[p]; var y = storedY[p]; double rho = 1.0 / y.Zip(s, (a, b) => a * b).Sum();
                var Vm = new double[n, n]; for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) Vm[i, j] = (i == j ? 1 : 0) - rho * s[i] * y[j];   // I - rho s y^T
                var Hn = Mul(Mul(Vm, H), Transpose(Vm)); for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) Hn[i, j] += rho * s[i] * s[j];
                H = Hn;
            }
            var f = new double[n]; for (int i = 0; i < n; ++i) f[i] = R();
            var qt = new double[n]; memory.Direction(f, qt);
            var gamma = Mul(L, f); for (int i = 0; i < n; ++i) gamma[i] = -gamma[i];             // gradient = -L f
            var expected = Mul(H, gamma);
            for (int i = 0; i < n; ++i) Assert.Equal(expected[i], qt[i], 9);
        }

        static double[,] Transpose(double[,] a) { int n = a.GetLength(0); var t = new double[n, n]; for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) t[j, i] = a[i, j]; return t; }

        [Fact]
        public void CurvatureTest_RejectsNonPositiveAndDegeneratePairs()
        {
            const int n = 4; var memory = new ArapMeshDeformer.QuasiNewtonMemory(2, n);
            var s = new[] { 1.0, 0, 0, 0 }; var zero = new double[n]; var ls = new[] { 1.0, 0, 0, 0 };
            Assert.False(memory.TryAdd(s, ls, zero, zero));                       // y = 0
            Assert.False(memory.TryAdd(s, ls, new[] { 1.0, 0, 0, 0 }, new[] { 1.0, 0, 0, 0 }));   // y = -ldf = -e1: s^T y < 0
            Assert.True(memory.TryAdd(s, ls, new[] { -1.0, 0, 0, 0 }, new[] { -1.0, 0, 0, 0 }));  // y = e1
            Assert.Equal(2, memory.SkippedPairs); Assert.Equal(1, memory.Count);
            memory.Clear(); Assert.Equal(0, memory.Count);
        }
    
        [Fact]
        public void SpoiledCandidates_AreHalvedOrFallBack_AndTheEnergyNeverRises()
        {
            DMesh3 mesh = Bar(out var h);
            // the full step is spoiled by a large smooth offset, the halved steps are left alone: with halvings the iteration recovers, without them every candidate falls back
            Action<int, int, double[]> spoilFirst = (iter, tries, c) => { if (tries == 0 && iter >= 2) for (int k = 0; k < c.Length; ++k) c[k] += 0.5 * Math.Sin(k + 1); };
            ArapMeshDeformer.ResultInfo Go(int halvings, Action<int, int, double[]> probe, int iters)
            {
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = iters; d.Options.EnergyTolerance = 0; d.Options.QuasiNewtonHistory = 5; d.Options.QuasiNewtonHalvings = halvings;
                d.QuasiNewtonCandidateProbe = probe; return d.Compute(h);
            }
            var with4 = Go(4, spoilFirst, 30); var with0 = Go(0, spoilFirst, 30);
            Assert.Equal(0, with4.QuasiNewtonFallbacks);                                 // the first halving is accepted every time
            Assert.True(with4.QuasiNewtonLocalSteps >= 2 * (with4.Iterations - 3), with4.QuasiNewtonLocalSteps.ToString());
            Assert.True(with0.QuasiNewtonFallbacks >= with0.Iterations - 4, with0.QuasiNewtonFallbacks.ToString());
            Assert.True(with4.Energy < with0.Energy);
            // every candidate spoiled at every halving: the energy still never rises with the iteration budget
            Action<int, int, double[]> spoilAll = (iter, tries, c) => { for (int k = 0; k < c.Length; ++k) c[k] += 3.0 * Math.Sin(k + 1 + iter); };
            double prev = double.MaxValue;
            foreach (int it in new[] { 2, 4, 8, 16 }) { var r = Go(2, spoilAll, it); Assert.True(r.Energy <= prev * (1 + 1e-12), $"{it}"); prev = r.Energy; Assert.True(r.QuasiNewtonFallbacks > 0 || it < 4); }
        }
    
        [Fact]
        public void HalvingSequence_IsOneHalfEachTime_AndTheBudgetIsHalvingsPlusOneCandidates()
        {
            DMesh3 mesh = Bar(out var h);
            var seen = new Dictionary<int, List<double[]>>();
            Action<int, int, double[]> record = (iter, tries, c) => {
                if (iter == 6 && tries <= 2) { if (!seen.ContainsKey(tries)) seen[tries] = new List<double[]>(); seen[tries].Add((double[])c.Clone()); }
                if (iter == 6 && tries < 2) for (int k = 0; k < c.Length; ++k) c[k] += 5.0 * Math.Sin(k + 1);    // reject the first two, keep the third
            };
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 8; d.Options.EnergyTolerance = 0; d.Options.QuasiNewtonHistory = 5; d.Options.QuasiNewtonHalvings = 4; d.QuasiNewtonCandidateProbe = record;
            d.Compute(h);
            Assert.True(seen.ContainsKey(0) && seen.ContainsKey(1) && seen.ContainsKey(2));
            double[] c0 = seen[0][0], c1 = seen[1][0], c2 = seen[2][0];
            for (int k = 0; k < c0.Length; ++k) Assert.Equal(c0[k] - c1[k], 2 * (c1[k] - c2[k]), 9);   // x - t s with t = 1, 1/2, 1/4
            Assert.True(Enumerable.Range(0, c0.Length).Any(i => Math.Abs(c0[i] - c1[i]) > 1e-12));
            // the budget: every candidate spoiled, the highest halving index tried equals QuasiNewtonHalvings (0: the full step is still tried)
            foreach (int halvings in new[] { 0, 2 }) {
                int max = -1; int local = 0;
                var d2 = new ArapMeshDeformer(mesh); d2.Options.MaxIterations = 12; d2.Options.EnergyTolerance = 0; d2.Options.QuasiNewtonHistory = 5; d2.Options.QuasiNewtonHalvings = halvings;
                d2.QuasiNewtonCandidateProbe = (iter, tries, c) => { max = Math.Max(max, tries); for (int k = 0; k < c.Length; ++k) c[k] += 5.0 * Math.Sin(k + 1 + iter); };
                var r = d2.Compute(h); local = r.QuasiNewtonLocalSteps;
                Assert.Equal(halvings, max); Assert.True(local >= 1 && r.QuasiNewtonFallbacks >= 1);
            }
        }

        [Fact]
        public void LooseSafeguard_IsNotAccepted_TheEnergyNeverRisesEvenByAFewPercent()
        {
            DMesh3 mesh = Bar(out var h);
            // a small smooth perturbation of the full step raises the energy by well under 1 %: it must still be rejected (the next halving is accepted)
            Action<int, int, double[]> spoil = (iter, tries, c) => { if (tries == 0 && iter >= 10) for (int k = 0; k < c.Length; ++k) c[k] += 1e-4 * Math.Sin(k + 1); };
            double prev = double.MaxValue;
            for (int it = 12; it <= 30; ++it) {
                var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = it; d.Options.EnergyTolerance = 0; d.Options.QuasiNewtonHistory = 5; d.QuasiNewtonCandidateProbe = spoil;
                var r = d.Compute(h); Assert.True(r.Energy <= prev, $"{it}: {r.Energy:R} > {prev:R}"); prev = r.Energy;
                // from iteration 10 on the full step is spoiled and rejected, so every such iteration costs two candidate steps (measured: 1e-4 raises the energy by less than 1 %, a loose 1.01 safeguard would accept it)
                if (it == 24) Assert.True(r.QuasiNewtonLocalSteps >= 2 * (it - 10), r.QuasiNewtonLocalSteps.ToString());
            }
        }

        [Fact]
        public void RejectedPairs_AreCountedAndGiveThePlainIteration_AndAFallbackClearsTheHistory()
        {
            DMesh3 mesh = Bar(out var h);
            // every pair gets a wrong-signed residual change: all are rejected, no quasi-Newton step is taken and the iteration equals the plain local/global one
            var d = new ArapMeshDeformer(mesh); d.Options.MaxIterations = 25; d.Options.EnergyTolerance = 0; d.Options.QuasiNewtonHistory = 5;
            d.QuasiNewtonPairProbe = (iter, count, s, df) => { for (int k = 0; k < df.Length; ++k) df[k] = -df[k] * 1.0 - 0.0; };
            var q = d.Compute(h);
            var plain = new ArapMeshDeformer(mesh); plain.Options.MaxIterations = 25; plain.Options.EnergyTolerance = 0; plain.Options.AccelerationDepth = 0;
            var p = plain.Compute(h);
            Assert.True(q.QuasiNewtonSkippedPairs >= 1, q.QuasiNewtonSkippedPairs.ToString());
            Assert.Equal(q.Iterations - 1, q.QuasiNewtonSkippedPairs); Assert.Equal(0, q.QuasiNewtonLocalSteps);
            Assert.Equal(Bits(p.Energy), Bits(q.Energy)); Assert.Equal(p.Iterations, q.Iterations);
            // a fallback (all candidates of iteration 8 spoiled, no halving) empties the history: the next pair is added to an empty memory
            var counts = new Dictionary<int, int>();
            var d3 = new ArapMeshDeformer(mesh); d3.Options.MaxIterations = 14; d3.Options.EnergyTolerance = 0; d3.Options.QuasiNewtonHistory = 5; d3.Options.QuasiNewtonHalvings = 0;
            d3.QuasiNewtonCandidateProbe = (iter, tries, c) => { if (iter == 8) for (int k = 0; k < c.Length; ++k) c[k] += 5.0 * Math.Sin(k + 1); };
            d3.QuasiNewtonPairProbe = (iter, count, s, df) => counts[iter] = count;
            var r3 = d3.Compute(h);
            Assert.Equal(1, r3.QuasiNewtonFallbacks);
            Assert.Equal(0, counts[9]);            // the history was cleared by the fallback at iteration 8
            Assert.True(counts[8] >= 5 && counts[10] == 1);
        }

        [Fact]
        public void CurvatureTest_RejectsAPairWhoseCurvatureIsFarBelowItsScale()
        {
            const int n = 4; var memory = new ArapMeshDeformer.QuasiNewtonMemory(2, n);
            var s = new[] { 1.0, 0, 0, 0 };
            // y = -ldf = (1e-13, 1, 0, 0): s^T y = 1e-13 > 0, but (s^T y)^2 = 1e-26 < 1e-24 |s|^2 |y|^2
            Assert.False(memory.TryAdd(s, s, new double[n], new[] { -1e-13, -1.0, 0, 0 }));
            Assert.Equal(1, memory.SkippedPairs); Assert.Equal(0, memory.Count);
            Assert.True(memory.TryAdd(s, s, new double[n], new[] { -1e-3, -1.0, 0, 0 }));    // 1e-6 > 1e-24
        }
    }
}
