using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshAlphaWrap.TwoPassBudget (issues #2430, #2226, docs/design/ALPHA_WRAP_BUDGET_CORRECTION.md, option D2): the coarsened first wrap is a pilot,
    /// its real triangle count corrects the coarsening. Off by default.
    /// </summary>
    public class AlphaWrapTwoPassBudgetTests
    {
        static DMesh3 Flat()
        {
            DMesh3 m = Defects.Sphere(Vector3d.Zero, 1);
            foreach (int v in m.VertexIndices().ToList()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x, p.y, 0)); }
            return m;
        }

        static MeshAlphaWrap Wrap(DMesh3 m, int budget, bool twoPass, int threads = 0)
        {
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = budget, TwoPassBudget = twoPass, MaxThreads = threads };
            Assert.True(w.Compute(), w.Error);
            return w;
        }

        static string Hash(MeshAlphaWrap w) => AlphaWrapManifoldStepTests.Hash(w.Result);

        // the budgets of the cases, from the unbudgeted wrap of the input: the real raw size at the requested alpha, and the estimate above it
        static void Sizes(DMesh3 m, out int real, out double estimate, out string hash)
        {
            MeshAlphaWrap off = Wrap(m, 0, false);
            real = off.Result.TriangleCount; estimate = off.EstimatedTriangles; hash = Hash(off);
        }

        [Fact]
        public void Default_IsOff_ReportsNothingAndEqualsTheOnePassBudget()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            MeshAlphaWrap one = Wrap(m, real / 2, false);
            Assert.False(new MeshAlphaWrap(m).TwoPassBudget);
            Assert.False(one.Counts.ContainsKey("budget_pass2"));
            Assert.True(one.AlphaCoarsening > 1);
        }

        // a budget at the real size: the estimate is above it (so the first pass coarsens), the second pass runs at the requested alpha and offset and is the unbudgeted wrap bit for bit
        [Fact]
        public void BudgetAtTheRealSize_IsTheUnbudgetedWrapBitForBit()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out double estimate, out string hash);
            Assert.True(estimate > real, $"precondition: estimate {estimate} real {real}");
            MeshAlphaWrap one = Wrap(m, real, false);
            Assert.True(one.AlphaCoarsening > 1, "the one-pass budget coarsens");
            MeshAlphaWrap two = Wrap(m, real, true);
            Assert.Equal(1.0, two.AlphaCoarsening);
            Assert.Equal(1L, two.Counts["budget_pass2"]);
            Assert.Equal(hash, Hash(two));
        }

        // a budget below the real size: the corrected wrap is finer than the one-pass budget's, within the tolerance of the budget
        [Fact]
        public void BudgetBelowTheRealSize_IsFinerThanOnePassAndWithinTolerance()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out double estimate, out _);
            int budget = real * 6 / 10;
            Assert.True(estimate > budget);
            MeshAlphaWrap one = Wrap(m, budget, false), two = Wrap(m, budget, true);
            Assert.True(two.Counts.ContainsKey("budget_pass2"));
            Assert.True(two.UsedAlpha <= one.UsedAlpha);
            Assert.Equal(1L, two.Counts["budget_pass2"]);
            Assert.InRange(two.Result.TriangleCount, 0.6 * budget, 1.3 * budget);
            Assert.True(two.Result.TriangleCount > one.Result.TriangleCount);
            // the factor is the law of the pilot: k2 = k1 sqrt(N1 / B), from the pilot's own count and coarsening
            Assert.Equal(one.AlphaCoarsening, two.BudgetPass1Coarsening);
            double expectedK2 = two.BudgetPass1Coarsening * Math.Sqrt(two.Counts["budget_pass1_triangles"] / (double)budget);
            Assert.True(expectedK2 > 1.0);
            Assert.Equal(expectedK2, two.AlphaCoarsening, 12);
        }

        // a second pass above the tolerance is rejected: the first wrap is kept, its state and result are those of the one-pass budget
        [Fact]
        public void RejectedSecondPass_KeepsTheFirstWrap()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            MeshAlphaWrap one = Wrap(m, real, false);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = real, TwoPassBudget = true, BudgetPassTolerance = 0.01 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0L, w.Counts["budget_pass2"]);
            Assert.Equal(Hash(one), Hash(w));
            Assert.Equal(one.UsedAlpha, w.UsedAlpha);
            Assert.Equal(one.AlphaCoarsening, w.AlphaCoarsening);
        }

        // a second pass that finishes above the tolerance is rejected, and one retry runs at the geometric mean of the pilot's and the predicted coarsening (#2430)
        [Fact]
        public void RejectedSecondPass_IsRetriedAtTheGeometricMean()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            MeshAlphaWrap one = Wrap(m, real, false);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = real, TwoPassBudget = true, BudgetPassTolerance = 0.9 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0L, w.Counts["budget_pass2"]);
            Assert.Equal(1L, w.Counts["budget_pass3"]);
            Assert.False(w.Counts.ContainsKey("budget_pass3_rejected"));
            // (k2: the law's prediction from the pilot's count)
            double k1 = w.BudgetPass1Coarsening;
            double k2 = Math.Max(1.0, k1 * Math.Sqrt(w.Counts["budget_pass1_triangles"] / (double)real));
            Assert.Equal(Math.Sqrt(k1 * k2), w.AlphaCoarsening, 12);
            Assert.True(w.AlphaCoarsening > k2 && w.AlphaCoarsening < k1);
            Assert.True(w.Result.TriangleCount <= 0.9 * real && w.Result.TriangleCount > one.Result.TriangleCount);
            Assert.NotEqual(Hash(one), Hash(w));
        }

        // a retry that also finishes above the tolerance keeps the pilot
        [Fact]
        public void RejectedRetry_KeepsTheFirstWrap()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            MeshAlphaWrap one = Wrap(m, real, false);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = real, TwoPassBudget = true, BudgetPassTolerance = 0.7 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0L, w.Counts["budget_pass2"]);
            Assert.Equal(0L, w.Counts["budget_pass3"]);
            Assert.Equal(1L, w.Counts["budget_pass3_rejected"]);
            Assert.Equal(Hash(one), Hash(w));
            Assert.Equal(one.AlphaCoarsening, w.AlphaCoarsening);
        }

        [Fact]
        public void NoSecondPass_WhenTheFirstPassIsNotCoarsened()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out double estimate, out string hash);
            MeshAlphaWrap w = Wrap(m, (int)Math.Ceiling(estimate) + 1, true);
            Assert.Equal(1.0, w.AlphaCoarsening);
            Assert.False(w.Counts.ContainsKey("budget_pass2"));
            Assert.Equal(hash, Hash(w));
        }

        [Fact]
        public void Similarities_GiveTheSameTwoPassWrap()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            int budget = real * 6 / 10;
            MeshAlphaWrap w0 = Wrap(m, budget, true);
            foreach (Similarity sim in Similarity.All()) {
                if (!sim.IsExact) continue;
                var c = new DMesh3(m, false);
                foreach (int v in c.VertexIndices()) c.SetVertex(v, sim.Apply(c.GetVertex(v)));
                MeshAlphaWrap w = Wrap(c, budget, true);
                Assert.Equal(w0.Counts["budget_pass2"], w.Counts["budget_pass2"]);
                Assert.Equal(w0.Result.TriangleCount, w.Result.TriangleCount);
                foreach (int v in w0.Result.VertexIndices())
                    Assert.Equal(sim.Apply(w0.Result.GetVertex(v)), w.Result.GetVertex(v));
            }
        }

        [Fact]
        public void Reuse_AndParallelEqualsSerial()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            int budget = real * 6 / 10;
            MeshAlphaWrap serial = Wrap(m, budget, true, 1), parallel = Wrap(m, budget, true, 4);
            Assert.Equal(Hash(serial), Hash(parallel));
            string first = Hash(serial);
            Assert.True(serial.Compute(), serial.Error);
            Assert.Equal(first, Hash(serial));
            Assert.Equal(serial.Counts["budget_pass2"], parallel.Counts["budget_pass2"]);
        }

        // the point stop of the second pass: a tolerance of 0.5 ends it at the stop (not by the count), and the first wrap is kept
        [Fact]
        public void SecondPassStop_IsReportedAndKeepsTheFirstWrap()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = real, TwoPassBudget = true, BudgetPassTolerance = 0.5 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0L, w.Counts["budget_pass2"]);
            Assert.Equal(1L, w.Counts["budget_pass2_stopped"]);
            // (and a pass that is accepted was not stopped: no key, or 0)
            MeshAlphaWrap ok = Wrap(m, real, true);
            Assert.False(ok.Counts.ContainsKey("budget_pass2_stopped"));
        }

        // the requested alpha and offset are used untouched (not offset1 * alpha2 / alpha1): several pairs, UsedAlpha, UsedOffset and the result equal the unbudgeted wrap
        [Theory]
        [InlineData(37.0, 300.0)]
        [InlineData(61.0, 777.0)]
        [InlineData(50.0, 333.0)]
        [InlineData(43.0, 432.1)]
        [InlineData(50.0, 500.0)]
        public void BudgetAtTheRealSize_UsesTheRequestedAlphaAndOffset(double relAlpha, double relOffset)
        {
            DMesh3 m = Flat();
            var off = new MeshAlphaWrap(m) { RelativeAlpha = relAlpha, RelativeOffset = relOffset };
            Assert.True(off.Compute(), off.Error);
            var two = new MeshAlphaWrap(m) { RelativeAlpha = relAlpha, RelativeOffset = relOffset, MaxEstimatedTriangles = off.Result.TriangleCount, TwoPassBudget = true };
            Assert.True(two.Compute(), two.Error);
            Assert.True(two.Counts.ContainsKey("budget_pass1_triangles"), "the budget must have coarsened the first pass");
            Assert.Equal(1L, two.Counts["budget_pass2"]);
            Assert.Equal(off.UsedAlpha, two.UsedAlpha);
            Assert.Equal(off.UsedOffset, two.UsedOffset);
            Assert.Equal(Hash(off), Hash(two));
        }

        // SnapToInput runs once, on the accepted pass
        [Fact]
        public void SnapToInput_RunsOnTheAcceptedPassOnly()
        {
            DMesh3 m = Flat();
            var off = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, SnapToInput = true };
            Assert.True(off.Compute(), off.Error);
            var two = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, SnapToInput = true, MaxEstimatedTriangles = off.Result.TriangleCount, TwoPassBudget = true };
            Assert.True(two.Compute(), two.Error);
            Assert.Equal(1L, two.Counts["budget_pass2"]);
            Assert.Equal(Hash(off), Hash(two));
            Assert.Equal(off.SnapReport.MovedFully, two.SnapReport.MovedFully);
        }

        // a predicted gain below 10 % (k2 / k1 = sqrt(N1 / B) in [0.9, 1)) does not start a second pass: a sphere, budget half the real size, the first
        // pass limited to a coarsening of 1.4 (its count is 0.96 of the budget)
        [Fact]
        public void PredictedGainBelowTenPercent_StartsNoSecondPass()
        {
            DMesh3 m = Defects.Sphere(Vector3d.Zero, 1);
            var off = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500 };
            Assert.True(off.Compute(), off.Error);
            int budget = off.Result.TriangleCount / 2;
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = budget, MaxAlphaCoarsening = 1.4, TwoPassBudget = true };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(1.4, w.AlphaCoarsening);
            double r = Math.Sqrt(w.Counts["budget_pass1_triangles"] / (double)budget);
            Assert.InRange(r, 0.9, 0.999);
            Assert.False(w.Counts.ContainsKey("budget_pass2"));
        }

        // MeshRobustRepair forwards the option to the wrap
        [Fact]
        public void RobustRepair_ForwardsTheOption()
        {
            const int budget = 4000;
            MeshRobustRepair Run(bool two)
            {
                var r = new MeshRobustRepair(Flat()) { WrapMaxEstimatedTriangles = budget, SolidifyResolution = 16, WrapRelativeAlpha = 50, WrapRelativeOffset = 500, WrapTwoPassBudget = two };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.True(r.UsedAlphaWrap, r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                return r;
            }
            MeshRobustRepair off = Run(false), on = Run(true);
            Assert.False(off.AlphaWrap.TwoPassBudget);
            Assert.False(off.AlphaWrap.Counts.ContainsKey("budget_pass2"));
            Assert.True(on.AlphaWrap.TwoPassBudget);
            Assert.Equal(1L, on.AlphaWrap.Counts["budget_pass2"]);
            Assert.Equal(off.AlphaWrapCoarsening, on.AlphaWrap.BudgetPass1Coarsening);
            Assert.True(on.AlphaWrapCoarsening < off.AlphaWrapCoarsening);
            Assert.True(on.AlphaWrapTriangles > off.AlphaWrapTriangles);
        }
    }
}
