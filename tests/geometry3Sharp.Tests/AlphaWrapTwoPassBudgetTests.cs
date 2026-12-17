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

        // a second pass that finishes above the tolerance (the point stop is not reached) is rejected by its count
        [Fact]
        public void SecondPassAboveTheTolerance_IsRejectedByItsCount()
        {
            DMesh3 m = Flat();
            Sizes(m, out int real, out _, out _);
            MeshAlphaWrap one = Wrap(m, real, false);
            var w = new MeshAlphaWrap(m) { RelativeAlpha = 50, RelativeOffset = 500, MaxEstimatedTriangles = real, TwoPassBudget = true, BudgetPassTolerance = 0.9 };
            Assert.True(w.Compute(), w.Error);
            Assert.Equal(0L, w.Counts["budget_pass2"]);
            Assert.Equal(Hash(one), Hash(w));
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
    }
}
