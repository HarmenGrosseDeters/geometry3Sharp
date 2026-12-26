using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // The report fields of ArapMeshDeformer (#3930, package 4): the energy of several components, and the quasi-Newton counters of a stopped path
    public class ArapReportFieldsTests
    {
        static Vector3d V(double x, double y, double z) { return new Vector3d(x, y, z); }

        static int[] AddSquare(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            int[] v = new[] { V(0, 0, 0), V(1, 0, 0), V(1, 1, 0), V(0, 1, 0) }.Select(p => m.AppendVertex(f(p))).ToArray();
            m.AppendTriangle(v[0], v[1], v[2]);
            m.AppendTriangle(v[0], v[2], v[3]);
            return v;
        }

        static Vector3d Turn(double degrees, Vector3d p) { return Matrix3d.AxisAngleD(Vector3d.AxisZ, degrees) * p; }

        static ArapMeshDeformer.ResultInfo Solve(DMesh3 m, Dictionary<int, Vector3d> h)
        {
            var d = new ArapMeshDeformer(m);
            d.Options.EnergyTolerance = 0; d.Options.MaxIterations = 2000;
            ArapMeshDeformer.ResultInfo r = d.Compute(h);
            Assert.Equal(ArapMeshDeformer.Status.Success, r.Status);
            return r;
        }

        // square a with one corner pulled from (1,0) to (1.5,0) and one free, and square b at rest, turned by angle, size times as large
        static double PairEnergy(double angle, double size, Similarity s, out double single)
        {
            var m = new DMesh3();
            int[] a = AddSquare(m, s.Apply), b = AddSquare(m, p => s.Apply(size * Turn(angle, p) + V(10, 0, 0)));
            var h = new Dictionary<int, Vector3d>() { { a[0], m.GetVertex(a[0]) }, { a[1], s.Apply(V(1.5, 0, 0)) }, { a[2], m.GetVertex(a[2]) } };
            var one = new DMesh3();
            AddSquare(one, s.Apply);
            single = Solve(one, new Dictionary<int, Vector3d>(h)).Energy;
            for (int j = 0; j < 3; ++j) h[b[j]] = m.GetVertex(b[j]);
            return Solve(m, h).Energy;
        }

        // the squares are congruent, so the energy of the pair is half of that of the deformed one alone
        [Theory]
        [InlineData(0, 1)]
        [InlineData(45, 1)]
        [InlineData(20, 1)]
        [InlineData(45, 0.01)]
        [InlineData(20, 300)]
        public void Energy_OfTwoSimilarComponents_IsTheirMean(double angle, double size)
        {
            foreach (Similarity s in Similarity.All()) {
                double pair = PairEnergy(angle, size, s, out double single);
                Assert.True(single > 1e-3);
                Assert.True(Math.Abs(pair - 0.5 * single) <= 1e-4 * single, s + ": " + pair + " and " + single);
            }
        }

        [Fact]
        public void Energy_OfTwoComponents_ScaledByAPowerOfTwo_IsTheSameBitForBit()
        {
            double e = PairEnergy(20, 1, Similarity.Identity, out double _);
            Assert.Equal(e, PairEnergy(20, 1, Similarity.Pow2Large, out double _));
            Assert.Equal(e, PairEnergy(20, 1, Similarity.Pow2Small, out double _));
        }

        // documented: a component of handles only is not counted
        [Fact]
        public void Energy_LeavesOutAComponentOfHandlesOnly()
        {
            var m = new DMesh3();
            int[] a = AddSquare(m, p => p), b = AddSquare(m, p => p + V(10, 0, 0));
            var h = new Dictionary<int, Vector3d>() { { a[0], V(0, 0, 0) }, { a[1], V(1.5, 0, 0) }, { a[2], V(1, 1, 0) } };
            foreach (int v in b) h[v] = V(2, 1, 1) * m.GetVertex(v);
            double pair = Solve(m, h).Energy;
            var one = new DMesh3();
            AddSquare(one, p => p);
            foreach (int v in b) h.Remove(v);
            Assert.Equal(Solve(one, h).Energy, pair);
        }

        // a strip whose ends are handles moves through a wall, the right end twisted
        static DMesh3 StripAndWall(out Dictionary<int, Vector3d> h)
        {
            var m = new DMesh3();
            int[] wall = AddSquare(m, p => V(2 * p.x - 1, 2 * p.y - 1, 0));
            var g = new int[5, 3];
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 5; ++i) g[i, j] = m.AppendVertex(V(-0.5 + 0.25 * i, -0.25 + 0.25 * j, 1));
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 4; ++i) {
                    m.AppendTriangle(g[i, j], g[i + 1, j], g[i + 1, j + 1]);
                    m.AppendTriangle(g[i, j], g[i + 1, j + 1], g[i, j + 1]);
                }
            h = wall.ToDictionary(v => v, v => m.GetVertex(v));
            for (int j = 0; j < 3; ++j) {
                h[g[0, j]] = m.GetVertex(g[0, j]) + V(0, 0, -1.5);
                h[g[4, j]] = m.GetVertex(g[4, j]) + V(0, 0, -1.5 + 0.25 * (j - 1));
            }
            return m;
        }

        // the returned mesh is that of an earlier step or trial
        [Theory]
        [InlineData(2, false)]
        [InlineData(3, false)]
        [InlineData(1, true)]
        [InlineData(3, true)]
        public void StoppedPath_KeepsTheQuasiNewtonCountersOfTheReturnedSolve(int steps, bool backtrack)
        {
            DMesh3 m = StripAndWall(out Dictionary<int, Vector3d> h);
            var d = new ArapMeshDeformer(m);
            d.Options.QuasiNewtonHistory = 5; d.Options.BacktrackToClean = backtrack;
            int candidates = 0, sinceStart = 0, last = -1;
            var perSolve = new List<int>();
            d.QuasiNewtonCandidateProbe = (iter, tries, x) => {
                if (iter < last) { perSolve.Add(sinceStart); sinceStart = 0; }
                last = iter; ++sinceStart; ++candidates;
            };
            ArapMeshDeformer.ResultInfo r = d.ComputePath(h, steps);
            perSolve.Add(sinceStart);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, r.Status);
            Assert.True(r.Iterations > 1 && r.HandleFraction > 0);
            Assert.True(r.QuasiNewtonLocalSteps > 0 && perSolve.Contains(r.QuasiNewtonLocalSteps), r.QuasiNewtonLocalSteps + " of " + string.Join(", ", perSolve));
            Assert.InRange(r.QuasiNewtonFallbacks, 0, r.Iterations);
            // the same path again on the same object
            ArapMeshDeformer.ResultInfo again = d.ComputePath(h, steps);
            Assert.Equal((r.QuasiNewtonLocalSteps, r.QuasiNewtonFallbacks, r.QuasiNewtonSkippedPairs, r.Energy),
                         (again.QuasiNewtonLocalSteps, again.QuasiNewtonFallbacks, again.QuasiNewtonSkippedPairs, again.Energy));
        }

        // step 1 of 2 is the path of one step to the half-way handles (dyadic coordinates: the same handles bit for bit)
        [Theory]
        [InlineData(4)]
        [InlineData(0)]
        public void StoppedPath_HasTheCountersOfTheSameSolveAlone(int halvings)
        {
            DMesh3 m = StripAndWall(out Dictionary<int, Vector3d> h);
            var half = h.ToDictionary(p => p.Key, p => m.GetVertex(p.Key) + 0.5 * (p.Value - m.GetVertex(p.Key)));
            var d = new ArapMeshDeformer(m);
            d.Options.QuasiNewtonHistory = 5; d.Options.QuasiNewtonHalvings = halvings; d.Options.RelativeTolerance = 1e-12; d.Options.EnergyTolerance = 0;
            ArapMeshDeformer.ResultInfo a = d.ComputePath(half, 1), b = d.ComputePath(h, 2);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, b.Status);
            Assert.Equal((a.Iterations, a.QuasiNewtonLocalSteps, a.QuasiNewtonFallbacks, a.QuasiNewtonSkippedPairs, a.Energy),
                         (b.Iterations, b.QuasiNewtonLocalSteps, b.QuasiNewtonFallbacks, b.QuasiNewtonSkippedPairs, b.Energy));
            Assert.True(b.QuasiNewtonFallbacks > 0, b.QuasiNewtonFallbacks + " " + b.QuasiNewtonSkippedPairs);
        }

        // the energy that is returned when the iterations run out is weighted like that of a converged solve
        [Theory]
        [InlineData(0)]
        [InlineData(45)]
        public void Energy_WhenTheIterationsRunOut_IsTheMeanToo(double angle)
        {
            Func<bool, double> energy = pair => {
                var m = new DMesh3();
                int[] a = AddSquare(m, p => p);
                var h = new Dictionary<int, Vector3d>() { { a[0], V(0, 0, 0) }, { a[1], V(1.5, 0, 0) }, { a[2], V(1, 1, 0) } };
                if (pair)
                    foreach (int v in AddSquare(m, p => Turn(angle, p) + V(10, 0, 0)).Take(3)) h[v] = m.GetVertex(v);
                var d = new ArapMeshDeformer(m);
                d.Options.MaxIterations = 3; d.Options.EnergyTolerance = 0; d.Options.RelativeTolerance = 1e-15;
                ArapMeshDeformer.ResultInfo r = d.Compute(h);
                Assert.Equal(ArapMeshDeformer.Status.MaxIterations, r.Status);
                return r.Energy;
            };
            double single = energy(false), both = energy(true);
            Assert.True(single > 1e-3 && Math.Abs(both - 0.5 * single) < 1e-9 * single, both + " and " + single);
        }
    }
}
