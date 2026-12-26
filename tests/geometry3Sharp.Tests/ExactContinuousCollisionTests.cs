using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Exact-predicate continuous collision detection tests (<see cref="ExactContinuousCollision"/>,
    /// <see cref="ExactCcdTime"/>, and <see cref="MeshSweepCollision.ExactCertification"/>; docs/internal/design/EXACT_CCD.md).
    /// </summary>
    public class ExactContinuousCollisionTests
    {
        static Vector3d V(double x, double y, double z) => new Vector3d(x, y, z);

        static readonly Vector3d TriA = V(0, 0, 0), TriB = V(1, 0, 0), TriC = V(0, 1, 0);

        static void AssertRationalHit(ExactCcdResult r, BigInteger num, BigInteger den)
        {
            Assert.Equal(ExactCcdStatus.Collision, r.Status);
            Assert.True(r.Time.HasValue);
            Assert.True(r.Time.IsExactRational, $"expected rational time, got {r.Time}");
            Assert.Equal(0, r.Time.CompareTo(ExactCcdTime.FromRational(num, den)));
            Assert.Equal(r.Time.TimeLo, r.TimeLo);
            Assert.Equal(r.Time.TimeHi, r.TimeHi);
            Assert.Equal(r.TimeLo, r.TimeOfImpact);
            Assert.True(r.TimeLo <= r.TimeHi);
            Assert.True(r.TimeHi <= ExactInterval.Up(r.TimeLo));
            Assert.True(ExactCcdTime.FromDouble(r.TimeLo).CompareTo(r.Time) <= 0);
            Assert.True(ExactCcdTime.FromDouble(r.TimeHi).CompareTo(r.Time) >= 0);
        }

        static void AssertExactContainsRoot(ExactCcdTime t, IntPoly poly, double expectedApprox, double tol = 1e-14)
        {
            Assert.True(t.HasValue);
            Assert.True(t.TimeLo <= t.TimeHi);
            Assert.True(t.TimeHi <= ExactInterval.Up(t.TimeLo));
            double near = t.ToDoubleNearest();
            Assert.True(near == t.TimeLo || near == t.TimeHi);
            Assert.True(Math.Abs(near - expectedApprox) <= tol, $"expected ~{expectedApprox:R}, got {near:R}");
            if (t.IsExactRational) {
                Assert.Equal(0, IntPoly.EvalRationalSign(poly, t.RationalNum, t.RationalDen));
            } else {
                int sLo = IntPoly.EvalDyadicSign(poly, t.LoNum, t.Shift);
                int sHi = IntPoly.EvalDyadicSign(poly, t.HiNum, t.Shift);
                Assert.True(sLo != 0 && sHi != 0 && sLo * sHi < 0);
            }
        }

        [Fact]
        public void VertexTriangle_ConstructedContacts_Exact()
        {
            // Interior hit at t = 1/2
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.25, 0.25, 1), TriA, TriB, TriC, V(0.25, 0.25, -1), TriA, TriB, TriC), 1, 2);
            // Edge hit (v = 0) at t = 1/2
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.5, 0, 1), TriA, TriB, TriC, V(0.5, 0, -1), TriA, TriB, TriC), 1, 2);
            // Hypotenuse hit (u + v = 1) at t = 1/2
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.5, 0.5, 1), TriA, TriB, TriC, V(0.5, 0.5, -1), TriA, TriB, TriC), 1, 2);
            // Vertex hit at t = 1/2
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0, 0, 1), TriA, TriB, TriC, V(0, 0, -1), TriA, TriB, TriC), 1, 2);
            // Non-dyadic rational hit at t = 1/3 (z goes from 1 to -2)
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.25, 0.25, 1), TriA, TriB, TriC, V(0.25, 0.25, -2), TriA, TriB, TriC), 1, 3);
            // Exact hit at t = 0 (kills M1)
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.2, 0.2, 0), TriA, TriB, TriC, V(0.2, 0.2, 1), TriA, TriB, TriC), 0, 1);
            // Exact hit at t = 1 (kills M2)
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.2, 0.2, 1), TriA, TriB, TriC, V(0.2, 0.2, 0), TriA, TriB, TriC), 1, 1);
            // Also directly via Stage 2 for t = 0 and t = 1
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(true, V(0.2, 0.2, 0), TriA, TriB, TriC, V(0.2, 0.2, 1), TriA, TriB, TriC, 1.0), 0, 1);
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(true, V(0.2, 0.2, 1), TriA, TriB, TriC, V(0.2, 0.2, 0), TriA, TriB, TriC, 1.0), 1, 1);
            // Zero motion in contact
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(V(0.3, 0.3, 0), TriA, TriB, TriC, V(0.3, 0.3, 0), TriA, TriB, TriC), 0, 1);
        }

        [Fact]
        public void EdgeEdge_ConstructedContacts_Exact()
        {
            // Crossing perpendicular edges at t = 1/2
            AssertRationalHit(ExactContinuousCollision.EdgeEdge(
                V(-1, 0, 1), V(1, 0, 1), V(0, -1, 0), V(0, 1, 0),
                V(-1, 0, -1), V(1, 0, -1), V(0, -1, 0), V(0, 1, 0)), 1, 2);
            // Endpoint-to-endpoint hit at t = 1/3
            AssertRationalHit(ExactContinuousCollision.EdgeEdge(
                V(0, 0, 1), V(1, 0, 1), V(0, 0, 0), V(0, 1, 0),
                V(0, 0, -2), V(1, 0, -2), V(0, 0, 0), V(0, 1, 0)), 1, 3);
            // Contact at t = 0 and t = 1
            AssertRationalHit(ExactContinuousCollision.EdgeEdge(
                V(-1, 0, 0), V(1, 0, 0), V(0, -1, 0), V(0, 1, 0),
                V(-1, 0, 1), V(1, 0, 1), V(0, -1, 0), V(0, 1, 0)), 0, 1);
            AssertRationalHit(ExactContinuousCollision.EdgeEdge(
                V(-1, 0, 1), V(1, 0, 1), V(0, -1, 0), V(0, 1, 0),
                V(-1, 0, 0), V(1, 0, 0), V(0, -1, 0), V(0, 1, 0)), 1, 1);
        }

        [Fact]
        public void GrazingNearMisses_EliminateFalsePositives()
        {
            // Vertex passes 1e-15 outside the triangle edge (misses!): conservative CCD error bound (~7e-15) forces a false positive.
            double eps = 1e-15;
            Vector3d p0 = V(0.5, -eps, 1.0), p1 = V(0.5, -eps, -1.0);
            CcdResult c1 = ContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC);
            Assert.Equal(CcdStatus.Collision, c1.Status); // confirms conservative false positive

            ExactCcdResult ex1 = ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC);
            Assert.Equal(ExactCcdStatus.NoCollision, ex1.Status);
            Assert.False(ex1.Time.HasValue);
            Assert.True(double.IsPositiveInfinity(ex1.TimeOfImpact));
            Assert.True(ex1.UsedExactStage);

            // UTM-shifted 1-ulp grazing miss (edge-edge):
            double ox = 632117.25;
            double gap = ExactInterval.Up(ox) - ox;
            Vector3d a0 = V(ox - 1, 0, 1), b0 = V(ox + 1, 0, 1), c0 = V(ox, -1, 0), d0 = V(ox, 1, 0);
            Vector3d a1 = V(ox - 1, 0, -1), b1 = V(ox + 1, 0, -1), c1e = V(ox, -1, 0), d1 = V(ox, 1, 0);
            // Move edge (a,b) in y so it passes at y = -gap from c0=(ox, -1, 0) while d0=(ox, 1, 0) -> actually miss in x past b:
            Vector3d sa0 = V(ox - 2, 0, 1), sb0 = V(ox - gap, 0, 1);
            Vector3d sa1 = V(ox - 2, 0, -1), sb1 = V(ox - gap, 0, -1);
            CcdResult c2 = ContinuousCollision.EdgeEdge(sa0, sb0, c0, d0, sa1, sb1, c1e, d1);
            Assert.Equal(CcdStatus.Collision, c2.Status); // conservative false positive at UTM offset
            ExactCcdResult ex2 = ExactContinuousCollision.EdgeEdge(sa0, sb0, c0, d0, sa1, sb1, c1e, d1);
            Assert.Equal(ExactCcdStatus.NoCollision, ex2.Status);
            Assert.True(ex2.UsedExactStage);

            // Unused locals guard
            Assert.NotEqual(a0, a1);
            Assert.NotEqual(b0, b1);
        }

        [Fact]
        public void DoubleCrossing_EvenRootParity_StillDetectsEarliestRoot()
        {
            // Triangle in plane z = 0 is fixed; wait: for two roots in z, let p move along parabola-relative motion:
            // Make p stay at (0.25, 0.25, 0) while edge (a,b) moves linearly from z=-1 to z=1, Wait:
            // For VF, det(p-a, b-a, c-a) is cubic in t!
            // Construct exact two crossings at t = 1/4 and t = 3/4 inside the triangle (so parity = 0!):
            // At t = 0: z_p = 1, a=(0,0,0), b=(1,0,0), c=(0,1,0)
            // Let a(t) = (0, 0, 0), b(t) = (1, 0, 0), c(t) = (0, 1, 0) — wait if plane is fixed, p(t) is linear (only 1 root).
            // Rotate the triangle edge via linear interpolation of vertices:
            // p(t) = (0.25, 0.25, 0) stationary!
            // a(t) = (0, 0, -1 + 4t) (crosses z=0 at t=1/4), wait we want (p - a) x (b - a) . (c - a) = 0 at t = 1/4, 3/4.
            // Choose a(t) = (0, 0, 0), b(t) = (1, 0, 0) fixed? Still linear in c(t).
            // Choose b(t) and c(t) moving in z AND x/y:
            // With p(t) = (0.25, 0.25, 0), a(t) = (0, 0, z_a(t)), b(t) = (1, 0, z_b(t)), c(t) = (0, 1, z_c(t)):
            // Plane height at (0.25, 0.25) is 0.5*z_a(t) + 0.25*z_b(t) + 0.25*z_c(t) — still linear!
            // So move p(t) in x/y while tilting the plane!
            // Let plane be z = (2t - 1) * x (so at t=0: z=-x, at t=1: z=+x).
            // Check linear vertex motion for triangle:
            //   a(t) = (0, 0, 0)
            //   b(t) = (1, 0, 2t - 1)  (linear!)
            //   c(t) = (0, 1, 0)
            // Move p(t) linearly along x and z:
            //   x_p(t) = 0.25 + 0.5 * t  (Wait: at t=1/4, x=3/8, z = (-1/2)*(3/8) = -3/16; at t=3/4, x=5/8, z = (+1/2)*(5/8) = +5/16).
            //   Let p(0) = (0.25, 0.25, -0.5), p(1) = (0.75, 0.25, 0.5) => x_p = 0.25 + 0.5t, z_p = -0.5 + t.
            // Check f(t) = z_p(t) - (2t - 1) * x_p(t) = (t - 0.5) - (2t - 1)*(0.25 + 0.5t) = (2t - 1)*(0.5 - 0.25 - 0.5t) = (2t - 1)*(0.25 - 0.5t) = -(t - 0.5)^2! (Wait, that's a double root at t = 0.5!)
            // Shift z_p slightly upward by +1/16 to split the double root into TWO distinct crossings inside (0, 1):
            //   f(t) = -(t - 0.5)^2 + 1/16 = 0 => t = 1/4 and t = 3/4!
            // Check barycentric coords: u = x_p(t), v = y_p = 0.25:
            //   at t = 1/4: u = 3/8, v = 1/4, u + v = 5/8 < 1 (strictly inside!)
            //   at t = 3/4: u = 5/8, v = 1/4, u + v = 7/8 < 1 (strictly inside!)
            // At t = 0: f(0) = -3/16 < 0. At t = 1: f(1) = -3/16 < 0. EVEN PARITY (0)!
            Vector3d a0 = V(0, 0, 0), b0 = V(1, 0, -1), c0 = V(0, 1, 0);
            Vector3d a1 = V(0, 0, 0), b1 = V(1, 0, 1), c1 = V(0, 1, 0);
            Vector3d p0 = V(0.25, 0.25, -0.5 + 0.0625);
            Vector3d p1 = V(0.75, 0.25, 0.5 + 0.0625);

            ExactCcdResult r = ExactContinuousCollision.VertexTriangle(p0, a0, b0, c0, p1, a1, b1, c1);
            AssertRationalHit(r, 1, 4);
            // Also directly bypass Stage 1 to test Sturm isolation of two roots in (0, 1) (kills M6).
            ExactCcdResult r2 = ExactContinuousCollision.SolveExactStage(true, p0, a0, b0, c0, p1, a1, b1, c1, 1.0);
            AssertRationalHit(r2, 1, 4);

            // Tangential grazing double root (shift = 0): f(t) = -(t - 0.5)^2 touches at t = 1/2 only!
            Vector3d pt0 = V(0.25, 0.25, -0.5), pt1 = V(0.75, 0.25, 0.5);
            AssertRationalHit(ExactContinuousCollision.VertexTriangle(pt0, a0, b0, c0, pt1, a1, b1, c1), 1, 2);
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(true, pt0, a0, b0, c0, pt1, a1, b1, c1, 1.0), 1, 2);

            // Shift downward by -1/16: f(t) = -(t - 0.5)^2 - 1/16 < 0 everywhere (miss!)
            Vector3d pm0 = V(0.25, 0.25, -0.5 - 0.0625), pm1 = V(0.75, 0.25, 0.5 - 0.0625);
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.SolveExactStage(true, pm0, a0, b0, c0, pm1, a1, b1, c1, 1.0).Status);
        }

        [Fact]
        public void IrrationalCubic_ExactBracketCompareAndTie()
        {
            // Build an irreducible cubic P(t) = 0 with a real root in (0, 1):
            // Let a(t) = (0,0,0), b(t) = (1, 0, t), c(t) = (0, 1, t) => triangle plane z = t*(x+y).
            // Let p(t) = (0.25 + 0.125*t, 0.25, z_p(t)).
            // Better: construct edge-edge or VF directly from exact determinant:
            //   a = (0,0,0), b = (1, 0, t), c = (t, 1, 0), p = (0.25, 0.25, 0.25 - 0.25*t).
            // Actually, for exact cubic t^3 - 3t + 1 = 0 (irreducible over Q, root ~0.34729635533386063 in (0,1)):
            // Let w1(t) = (1, t, 0), w2(t) = (0, 1, t), so n(t) = w1 x w2 = (t^2, -t, 1).
            // Let r(t) = (0, 3, 1 - 3t) => WAIT: r . n = 0 - 3t + (1 - 3t) = 1 - 6t.
            // To get t^3 - 3t + 1: set r(t) = (t, 3, 1) => r . n = t^3 - 3t + 1!
            // Keep (u, v) in Omega_VF: scale r -> (u0 + ...)*w1 + (v0 + ...)*w2 + delta:
            // Set r(t) = 0.25*w1(t) + 0.25*w2(t) + (t, 3, 1) * (1/16) = (0.25 + t/16, 0.25 + t/4 + 3/16, 0.25*t + 1/16).
            // Check: at t* (~0.3473), r(t*) . n(t*) = 0, and u = 0.25, v = 0.25? Wait:
            // r(t*) = 0.25*w1 + 0.25*w2 + (1/16)*(t*, 3, 1), whose projection onto n(t*) is 0, so (u,v) shift slightly along plane:
            // Wait: if we want r(t*) . n(t*) == 0 AND u(t*) in (0,1), v(t*) in (0,1), u+v <= 1, check:
            // w1 = (1, t, 0), w2 = (0, 1, t), r = (0.25 + 0.0625*t, 0.25 + 0.25*t + 0.1875, 0.25*t + 0.0625).
            // Test with ExactContinuousCollision and verify polynomial P(t) = t^3 - 3t + 1!
            Vector3d a0 = V(0, 0, 0), a1 = V(0, 0, 0);
            Vector3d b0 = V(1, 0, 0), b1 = V(1, 1, 0);
            Vector3d c0 = V(0, 1, 0), c1 = V(0, 1, 1);
            // At t = 0: r(0) = (0.25, 0.4375, 0.0625). At t = 1: r(1) = (0.3125, 0.75, 0.3125).
            // Wait: check if u, v are inside Omega_VF at t* = 0.34729635533386:
            // w1 = (1, 0.3473, 0), w2 = (0, 1, 0.3473), r = (0.2717, 0.5243, 0.1493)
            // u = r.x = 0.2717; v = r.z / t* = 0.1493 / 0.3473 = 0.4299; u + v = 0.7016 < 1! PERFECT!
            Vector3d p0 = V(0.25, 0.4375, 0.0625);
            Vector3d p1 = V(0.3125, 0.6875, 0.3125);

            ExactCcdResult rA = ExactContinuousCollision.VertexTriangle(p0, a0, b0, c0, p1, a1, b1, c1);
            Assert.Equal(ExactCcdStatus.Collision, rA.Status);
            Assert.False(rA.Time.IsExactRational);

            var cubic = new IntPoly(new BigInteger[] { 1, -3, 0, 1 }); // t^3 - 3t + 1
            double approx = 0.34729635533386063;
            AssertExactContainsRoot(rA.Time, cubic, approx);

            // Second distinct primitive pair sharing the EXACT same irreducible cubic root (exact tie!):
            // Scale by 2 and shift x,y,z by a constant +5, AND also test a different (u,v) shift along w1!
            Vector3d shift = V(5, -3, 2);
            ExactCcdResult rB = ExactContinuousCollision.VertexTriangle(
                p0 + 0.125 * (b0 - a0) + shift, a0 + shift, b0 + shift, c0 + shift,
                p1 + 0.125 * (b1 - a1) + shift, a1 + shift, b1 + shift, c1 + shift);
            Assert.Equal(ExactCcdStatus.Collision, rB.Status);
            Assert.False(rB.Time.IsExactRational);
            Assert.Equal(0, rA.Time.CompareTo(rB.Time));
            Assert.True(rA.Time == rB.Time);
            Assert.Equal(rA.Time.GetHashCode(), rB.Time.GetHashCode());

            // Exact comparison of two distinct roots that agree to all double bits or differ by < 1e-18:
            // t^3 - 3t + 1 = 0  vs  (10^20)(t^3 - 3t + 1) - 1 = 0 (slightly smaller root because derivative at t* is 3*t*^2 - 3 < 0, so p(t2) = +1/k > 0 => t2 < t1)
            BigInteger k = BigInteger.Pow(10, 20);
            var cubicSlightlySmaller = new IntPoly(new BigInteger[] { k - 1, -3 * k, BigInteger.Zero, k });
            List<ExactCcdTime> r1 = IntPoly.IsolateRootsInOpenUnitInterval(cubic);
            List<ExactCcdTime> r2 = IntPoly.IsolateRootsInOpenUnitInterval(cubicSlightlySmaller);
            Assert.Single(r1);
            Assert.Single(r2);
            Assert.Equal(r1[0].ToDoubleNearest(), r2[0].ToDoubleNearest()); // indistinguishable in double!
            Assert.True(r2[0].CompareTo(r1[0]) < 0); // distinguished exactly!
            Assert.True(r1[0].CompareTo(r2[0]) > 0);
            Assert.NotEqual(r1[0], r2[0]);
        }

        // these tests assert on wall time: they run while no other test runs (WallClockCollection). The class inside has the
        // name of the outer one, so the name filters of the checks (`+ExactContinuousCollisionTests.`) still select them
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class ExactContinuousCollisionTests
            {
                [Fact]
                public void SignAtRoot_ExactZeroViaGcd_KillsMissingGcdMutant()
                {
                    // At the irreducible root t* of t^3 - 3t + 1 = 0, test that SignAtRoot(s, ..., g) returns 0
                    // when s divides g (e.g., g = (t + 2) * (t^3 - 3t + 1) or g = s), and completes fast (kills M5).
                    var s = new IntPoly(new BigInteger[] { 1, -3, 0, 1 });
                    List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(s);
                    Assert.Single(roots);
                    ExactCcdTime t = roots[0];
                    var gZero = IntPoly.Mul(s, IntPoly.Linear(2, 1));
                    var task = Task.Run(() => IntPoly.SignAtRoot(t.Poly, t.LoNum, t.HiNum, t.Shift, gZero));
                    Assert.True(task.Wait(TimeSpan.FromSeconds(2)), "SignAtRoot hung without exact GCD zero check");
                    Assert.Equal(0, task.Result);

                    // Also test a real geometric query where u(t*) == 0 EXACTLY at an irrational cubic root t* of t^3 - 3t + 1 = 0!
                    // With w1 = (1, t, 0), w2 = (0, 1, t), r = 0.25*w2(t) + (1/16)*(t, 3, 1) => u(t*) = 0 identically at t*!
                    // Wait: u = (r x w2)_z / n_z = r_x = t/16 != 0. Instead compute u = 0 via r = 0.5*w2 + (1/16)*(0, 0, ...):
                    // Choose r(t) = (0, 0.5, 0.5*t) + alpha*(t, 3, 1)? Still shifts x.
                    // To make u(t*) = 0 while n(t*) != 0 AND r(t*) is linear: set w1 = (1, t, 0), w2 = (0, 1, t), r = 0.25 * w2 + lambda * w1? No, we want r = v* w2 at t* with P(t) = r . (w1 x w2) = irreducible cubic!
                    // If r = v* w2 at t* then P(t*) = 0 automatically, and we want P(t) = (t^3 - 3t + 1) while r(t*) x w2(t*) = 0!
                    // Even simpler: w1 = (1, t, 0), w2 = (0, 1, 0), r(t) = (0, 0.5, 0) + (0, 0, t^2)? No, r is linear.
                    // With quadratic n: w1 = (1, t, 0), w2 = (0, 1, t), pick a root t* of t^2 + t - 1 = 0 (~0.6180339887, golden ratio!):
                    // If r(t) = (0, t, 1 - t), then at t* = (-1+sqrt(5))/2: t*^2 = 1 - t*, so r(t*) = (0, t*, t*^2) = t* * (0, 1, t*) = t* * w2(t*)!
                    // EXACT! u(t*) = 0, v(t*) = t* in (0, 1), n(t*) = (t*^2, -t*, 1) != 0, and P(t) = r . n = -t^2 + (1 - t) = -(t^2 + t - 1)!
                    Vector3d a0 = V(0, 0, 0), a1 = V(0, 0, 0);
                    Vector3d b0 = V(1, 0, 0), b1 = V(1, 1, 0);
                    Vector3d c0 = V(0, 1, 0), c1 = V(0, 1, 1);
                    Vector3d p0 = V(0, 0, 1), p1 = V(0, 1, 0);
                    var geomTask = Task.Run(() => ExactContinuousCollision.SolveExactStage(true, p0, a0, b0, c0, p1, a1, b1, c1, 1.0));
                    Assert.True(geomTask.Wait(TimeSpan.FromSeconds(2)), "ExactContinuousCollision hung on exact irrational edge contact (u(t*)=0)");
                    ExactCcdResult res = geomTask.Result;
                    Assert.Equal(ExactCcdStatus.Collision, res.Status);
                    Assert.False(res.Time.IsExactRational);
                    var golden = new IntPoly(new BigInteger[] { -1, 1, 1 }); // t^2 + t - 1
                    AssertExactContainsRoot(res.Time, golden, 0.6180339887498949);
                }

                [Fact]
                public void DeeplySeparatedCloseRoots_IterativeSturm_NoStackOverflow()
                {
                    // F1: valid finite IEEE-754 inputs within CcdSolver.InputRange (2^1000) whose root separation is ~2^-1747.5.
                    // Previously forced ~1,748 recursive frames in IsolateRecursive; iterative stack completes cleanly.
                    double p2m999 = ExactPoint3.ScaleB(1.0, -999);
                    double p2m1000 = ExactPoint3.ScaleB(1.0, -1000);
                    double p2p999 = ExactPoint3.ScaleB(1.0, 999);
                    double p2p500 = ExactPoint3.ScaleB(1.0, 500);
                    var task = Task.Run(() => ExactContinuousCollision.VertexTriangle(
                        V(0, 0.25, p2m1000), V(0, 0, 0), V(1, 0, -p2m999), V(0, 1, 0),
                        V(p2p999, 0.25, p2p500), V(0, 0, 0), V(1, 0, p2p999), V(0, 1, 0)));
                    Assert.True(task.Wait(TimeSpan.FromSeconds(5)), "Deep close-root query timed out");
                    ExactCcdResult res = task.Result;
                    Assert.NotEqual(ExactCcdStatus.InvalidInput, res.Status);
                    if (res.Status == ExactCcdStatus.Collision)
                        Assert.True(res.TimeLo <= res.TimeHi && res.TimeHi <= ExactInterval.Up(res.TimeLo));
                }
            }
        }

        [Fact]
        public void Case2_CoplanarAndCollinear_Exact()
        {
            // Coplanar vertex sliding into fixed triangle in z = 0:
            // Starts at (-1, 0.25, 0), ends at (1, 0.25, 0) => hits x = 0 edge at t = 1/2 (kills M3).
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(-1, 0.25, 0), TriA, TriB, TriC, V(1, 0.25, 0), TriA, TriB, TriC, 1.0), 1, 2);
            // Coplanar vertex slides strictly past triangle above y = 1: miss!
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.SolveExactStage(
                true, V(-1, 1.5, 0), TriA, TriB, TriC, V(1, 1.5, 0), TriA, TriB, TriC, 1.0).Status);
            // Coplanar vertex hits hypotenuse u + v = 1 at (0.5, 0.5, 0): from (1.5, 0.5, 0) to (-0.5, 0.5, 0) => t = 1/2
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(1.5, 0.5, 0), TriA, TriB, TriC, V(-0.5, 0.5, 0), TriA, TriB, TriC, 1.0), 1, 2);
            // Coplanar vertex starts inside triangle at t = 0
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(0.25, 0.25, 0), TriA, TriB, TriC, V(2, 0.25, 0), TriA, TriB, TriC, 1.0), 0, 1);

            // Coplanar translating edge sweeping into a fixed edge in z = 0 (parallel edges, n(t) === 0):
            // Fixed edge c=(0,0,0), d=(1,0,0). Moving edge a=(0.5, -1, 0)->(0.5, 1, 0), b=(1.5, -1, 0)->(1.5, 1, 0): hits at t=1/2.
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                false, V(0.5, -1, 0), V(1.5, -1, 0), V(0, 0, 0), V(1, 0, 0),
                V(0.5, 1, 0), V(1.5, 1, 0), V(0, 0, 0), V(1, 0, 0), 1.0), 1, 2);

            // Always-collinear 1D edge-edge sliding along x-axis (n === 0):
            // [0, 1] fixed, [2, 3] moving to [0, 1] => endpoints meet at t = 1/2 (kills M3, M4).
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                false, V(0, 0, 0), V(1, 0, 0), V(2, 0, 0), V(3, 0, 0),
                V(0, 0, 0), V(1, 0, 0), V(0, 0, 0), V(1, 0, 0), 1.0), 1, 2);
            // Always-collinear non-overlapping miss
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.SolveExactStage(
                false, V(0, 0, 0), V(1, 0, 0), V(3, 0, 0), V(4, 0, 0),
                V(0, 0, 0), V(1, 0, 0), V(2, 0, 0), V(3, 0, 0), 1.0).Status);

            // Always-collinear degenerate triangle (segment) and moving vertex hitting it at t = 1/2 (kills M4)
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(0.5, 1, 0), TriA, TriB, V(0.5, 0, 0),
                V(0.5, -1, 0), TriA, TriB, V(0.5, 0, 0), 1.0), 1, 2);

            // Collapsing triangle (a, b, c all collapse to (0,0,0) at t=1) hitting vertex at (0,0,0) at t = 1 (kills M2, M4)
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(0, 0, 0), V(1, 0, 1), V(2, 0, 1), V(1, 1, 1),
                V(0, 0, 0), V(0, 0, 0), V(0, 0, 0), V(0, 0, 0), 1.0), 1, 1);

            // Always-collapsed triangle vs vertex meeting at t = 1/2
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(1, 0, 0), V(0, 0, 0), V(0, 0, 0), V(0, 0, 0),
                V(-1, 0, 0), V(0, 0, 0), V(0, 0, 0), V(0, 0, 0), 1.0), 1, 2);
        }

        [Fact]
        public void SubnormalAndExtremeCoordinates_Exact()
        {
            // Subnormal contact time: p moves from z = 2^-1070 to z = -1 -> t* = 2^-1070 / (1 + 2^-1070)
            double z0 = ExactPoint3.ScaleB(1.0, -1070);
            ExactCcdResult sub = ExactContinuousCollision.SolveExactStage(
                true, V(0.25, 0.25, z0), TriA, TriB, TriC,
                V(0.25, 0.25, -1.0), TriA, TriB, TriC, 1.0);
            Assert.Equal(ExactCcdStatus.Collision, sub.Status);
            Assert.True(sub.Time.IsExactRational);
            Assert.True(sub.TimeLo <= sub.TimeHi && sub.TimeHi <= ExactInterval.Up(sub.TimeLo));
            Assert.True(sub.Time.ToDoubleNearest() > 0.0 && sub.Time.ToDoubleNearest() <= z0);

            // Subnormal algebraic root < 2^-1075: test ExactCcdTime.FromAlgebraic directly on S(t) = (2^1076 t)^2 - 2
            // Root is sqrt(2) * 2^-1076 < 2^-1075 (Wait: sqrt(2)/2 = 0.707 < 1, so t* = 0.707 * 2^-1075 < 2^-1075!)
            BigInteger c2 = BigInteger.One << 2152;
            var polyTiny = new IntPoly(new BigInteger[] { -2, BigInteger.Zero, c2 });
            List<ExactCcdTime> tinyRoots = IntPoly.IsolateRootsInOpenUnitInterval(polyTiny);
            Assert.Single(tinyRoots);
            Assert.Equal(0.0, tinyRoots[0].TimeLo);
            Assert.Equal(double.Epsilon, tinyRoots[0].TimeHi);
            Assert.Equal(0.0, tinyRoots[0].ToDoubleNearest());

            // Extreme coordinates > 2^1000 (outside Stage 1 InputRange): Stage 2 handles cleanly without overflow!
            double big = ExactPoint3.ScaleB(1.0, 1010);
            ExactCcdResult hugeHit = ExactContinuousCollision.VertexTriangle(
                V(0.25 * big, 0.25 * big, big), V(0, 0, 0), V(big, 0, 0), V(0, big, 0),
                V(0.25 * big, 0.25 * big, -big), V(0, 0, 0), V(big, 0, 0), V(0, big, 0));
            AssertRationalHit(hugeHit, 1, 2);
            Assert.True(hugeHit.UsedExactStage);

            // Mixed scales 2^-300 and 2^300
            double small = ExactPoint3.ScaleB(1.0, -300);
            double med = ExactPoint3.ScaleB(1.0, 300);
            ExactCcdResult mixed = ExactContinuousCollision.VertexTriangle(
                V(0.25 * med, 0.25 * small, med), V(0, 0, 0), V(med, 0, 0), V(0, small, 0),
                V(0.25 * med, 0.25 * small, -med), V(0, 0, 0), V(med, 0, 0), V(0, small, 0));
            AssertRationalHit(mixed, 1, 2);
        }

        [Fact]
        public void Cubic_ThreeRealRootsInOpenUnitInterval_SturmIsolation()
        {
            // 1000 t^3 - 1500 t^2 + 660 t - 79 = 0 has three distinct real irrational roots in (0, 0.3), (0.3, 0.6), (0.6, 1.0).
            var cubic = new IntPoly(new BigInteger[] { -79, 660, -1500, 1000 });
            List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(cubic);
            Assert.Equal(3, roots.Count);
            Assert.True(roots[0] < roots[1] && roots[1] < roots[2]);
            AssertExactContainsRoot(roots[0], cubic, 0.19453, 1e-3);
            AssertExactContainsRoot(roots[1], cubic, 0.51125, 1e-3);
            AssertExactContainsRoot(roots[2], cubic, 0.79422, 1e-3);
            Assert.All(roots, r => Assert.False(r.IsExactRational));
        }

        [Fact]
        public void Subnormal_SiblingRootsBelowHalfEpsilon()
        {
            // u = 2^1077 * t satisfies u^2 - 4u + 2 = 0 => u = 2 +/- sqrt(2) (~0.586 and ~3.414).
            // Wait: 3.414 / 2^1077 = 0.8535 * 2^-1075 < 2^-1075!
            // Both roots are strictly below 2^-1075 and must stay strictly isolated without probing outside (a, b).
            BigInteger s2 = BigInteger.One << 1077;
            var poly = new IntPoly(new BigInteger[] { 2, -4 * s2, s2 * s2 });
            List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(poly);
            Assert.Equal(2, roots.Count);
            Assert.True(roots[0] < roots[1]);
            for (int i = 0; i < 2; ++i) {
                Assert.False(roots[i].IsExactRational);
                Assert.Equal(0.0, roots[i].TimeLo);
                Assert.Equal(double.Epsilon, roots[i].TimeHi);
                Assert.Equal(0.0, roots[i].ToDoubleNearest());
                int sLo = IntPoly.EvalDyadicSign(poly, roots[i].LoNum, roots[i].Shift);
                int sHi = IntPoly.EvalDyadicSign(poly, roots[i].HiNum, roots[i].Shift);
                Assert.True(sLo != 0 && sHi != 0 && sLo * sHi < 0);
            }
        }

        [Fact]
        public void TimeLimit_AndInvalidInput()
        {
            // Hit at t = 1/3
            Vector3d p0 = V(0.25, 0.25, 1), p1 = V(0.25, 0.25, -2);
            ExactCcdResult full = ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC);
            AssertRationalHit(full, 1, 3);

            double oneThirdLo = full.TimeLo; // strictly < 1/3
            double oneThirdHi = full.TimeHi; // strictly > 1/3
            Assert.True(oneThirdLo < oneThirdHi);

            ExactCcdResult before = ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, oneThirdLo);
            Assert.Equal(ExactCcdStatus.NoCollision, before.Status);
            Assert.Equal(oneThirdLo, before.TimeOfImpact);

            ExactCcdResult after = ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, oneThirdHi);
            AssertRationalHit(after, 1, 3);

            ExactCcdResult atZero = ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, 0.0);
            Assert.Equal(ExactCcdStatus.NoCollision, atZero.Status);
            Assert.Equal(0.0, atZero.TimeOfImpact);

            // Closed upper boundary: exact contact at t = 0.5 must be detected when timeLimit == 0.5 (kills M9)
            Vector3d h0 = V(0.25, 0.25, 1), h1 = V(0.25, 0.25, -1);
            ExactCcdResult atExactLimit = ExactContinuousCollision.VertexTriangle(h0, TriA, TriB, TriC, h1, TriA, TriB, TriC, 0.5);
            AssertRationalHit(atExactLimit, 1, 2);
            ExactCcdResult justBeforeLimit = ExactContinuousCollision.VertexTriangle(h0, TriA, TriB, TriC, h1, TriA, TriB, TriC, ExactInterval.Down(0.5));
            Assert.Equal(ExactCcdStatus.NoCollision, justBeforeLimit.Status);

            // Invalid inputs
            Assert.Equal(ExactCcdStatus.InvalidInput, ExactContinuousCollision.VertexTriangle(V(double.NaN, 0, 0), TriA, TriB, TriC, p1, TriA, TriB, TriC).Status);
            Assert.Equal(ExactCcdStatus.InvalidInput, ExactContinuousCollision.EdgeEdge(V(double.PositiveInfinity, 0, 0), TriA, TriB, TriC, p1, TriA, TriB, TriC).Status);
            Assert.Equal(ExactCcdStatus.InvalidInput, ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, -0.1).Status);
            Assert.Equal(ExactCcdStatus.InvalidInput, ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, 1.1).Status);
            Assert.Equal(ExactCcdStatus.InvalidInput, ExactContinuousCollision.VertexTriangle(p0, TriA, TriB, TriC, p1, TriA, TriB, TriC, double.NaN).Status);
        }

        [Fact]
        public void Stage1VsStage2_RandomizedDifferentialOracle()
        {
            var rnd = new Random(42);
            int hits = 0, misses = 0, fpRemoved = 0;
            for (int i = 0; i < 400; ++i) {
                bool vf = (i & 1) == 0;
                var s = new Vector3d[4];
                var e = new Vector3d[4];
                for (int k = 0; k < 4; ++k) {
                    s[k] = V(rnd.NextDouble() * 2 - 1, rnd.NextDouble() * 2 - 1, rnd.NextDouble() * 2 - 1);
                    e[k] = s[k] + V(rnd.NextDouble() * 2 - 1, rnd.NextDouble() * 2 - 1, rnd.NextDouble() * 2 - 1);
                }
                // Bias half the queries toward near-contact crossing
                if (i % 4 < 2) {
                    if (vf) {
                        Vector3d cen = (s[1] + s[2] + s[3]) / 3.0;
                        s[0] = cen + V((rnd.NextDouble() - 0.5) * 0.6, (rnd.NextDouble() - 0.5) * 0.6, 0.5);
                        e[0] = cen + V((rnd.NextDouble() - 0.5) * 0.6, (rnd.NextDouble() - 0.5) * 0.6, -0.5);
                        for (int k = 1; k < 4; ++k) e[k] = s[k] + V((rnd.NextDouble() - 0.5) * 0.2, (rnd.NextDouble() - 0.5) * 0.2, (rnd.NextDouble() - 0.5) * 0.2);
                    } else {
                        Vector3d mid = 0.5 * (s[2] + s[3]);
                        s[0] = mid + V(-0.5, 0, 0.5); s[1] = mid + V(0.5, 0, 0.5);
                        e[0] = s[0] + V(0, (rnd.NextDouble() - 0.5) * 0.3, -1.0);
                        e[1] = s[1] + V(0, (rnd.NextDouble() - 0.5) * 0.3, -1.0);
                    }
                }

                CcdResult cons = vf ? ContinuousCollision.VertexTriangle(s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3])
                                    : ContinuousCollision.EdgeEdge(s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3]);
                ExactCcdResult full = vf ? ExactContinuousCollision.VertexTriangle(s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3])
                                         : ExactContinuousCollision.EdgeEdge(s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3]);
                ExactCcdResult stage2 = ExactContinuousCollision.SolveExactStage(vf, s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3], 1.0);

                // Full two-stage must ALWAYS match forced Stage 2 identically!
                Assert.Equal(stage2.Status, full.Status);
                Assert.Equal(0, stage2.Time.CompareTo(full.Time));

                // Stage 1 conservative guarantee: if exact is Collision, conservative MUST NOT say NoCollision,
                // and conservative TimeOfImpact <= exact TimeHi!
                if (full.Status == ExactCcdStatus.Collision) {
                    hits++;
                    Assert.NotEqual(CcdStatus.NoCollision, cons.Status);
                    Assert.True(cons.TimeOfImpact <= full.TimeHi, $"cons toi {cons.TimeOfImpact:R} > exact hi {full.TimeHi:R}");
                    Assert.True(full.TimeLo <= full.TimeHi && full.TimeHi <= ExactInterval.Up(full.TimeLo));
                    AssertIndependentContactWitness(vf, s, e, full.Time);
                    // Earliest-root check (two-sided): no valid contact may exist strictly before full.TimeLo.
                    if (full.TimeLo > 0.0) {
                        double prev = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(full.TimeLo) - 1);
                        ExactCcdResult earlier = ExactContinuousCollision.SolveExactStage(vf, s[0], s[1], s[2], s[3], e[0], e[1], e[2], e[3], prev);
                        Assert.Equal(ExactCcdStatus.NoCollision, earlier.Status);
                        AssertNoEarlierIndependentContact(vf, s, e, full.TimeLo);
                    }
                } else {
                    misses++;
                    if (cons.Status != CcdStatus.NoCollision) fpRemoved++;
                }
            }
            Assert.True(hits > 20 && misses > 20, $"expected balanced oracle sample: hits={hits}, misses={misses}, fpRemoved={fpRemoved}");
        }

        // Independent 64-subinterval raw-BigInteger sign-change and interior grid-point scan over [0, timeLo].
        // Note: tangential (even-multiplicity) roots are not visible to a sign-change scan and are covered by exact Sturm isolation and SolveExactStage(prev).
        static void AssertNoEarlierIndependentContact(bool vf, Vector3d[] s, Vector3d[] e, double timeLo)
        {
            int eMin = int.MaxValue;
            var sm = new BigInteger[4, 3];
            var se = new int[4, 3];
            var em = new BigInteger[4, 3];
            var ee = new int[4, 3];
            for (int i = 0; i < 4; ++i)
                for (int c = 0; c < 3; ++c) {
                    ExactPoint3.Decompose(s[i][c], out sm[i, c], out se[i, c]);
                    if (!sm[i, c].IsZero && se[i, c] < eMin) eMin = se[i, c];
                    ExactPoint3.Decompose(e[i][c], out em[i, c], out ee[i, c]);
                    if (!em[i, c].IsZero && ee[i, c] < eMin) eMin = ee[i, c];
                }
            var S = new BigInteger[4, 3];
            var D = new BigInteger[4, 3];
            for (int i = 0; i < 4; ++i)
                for (int c = 0; c < 3; ++c) {
                    S[i, c] = sm[i, c].IsZero ? BigInteger.Zero : (sm[i, c] << (se[i, c] - eMin));
                    BigInteger ev = em[i, c].IsZero ? BigInteger.Zero : (em[i, c] << (ee[i, c] - eMin));
                    D[i, c] = ev - S[i, c];
                }

            int EvalDetSign(BigInteger num, BigInteger den)
            {
                var X = new BigInteger[4, 3];
                for (int i = 0; i < 4; ++i)
                    for (int c = 0; c < 3; ++c)
                        X[i, c] = S[i, c] * den + D[i, c] * num;
                BigInteger[] r = new BigInteger[3], w1 = new BigInteger[3], w2 = new BigInteger[3];
                if (vf) {
                    for (int c = 0; c < 3; ++c) { r[c] = X[0, c] - X[1, c]; w1[c] = X[2, c] - X[1, c]; w2[c] = X[3, c] - X[1, c]; }
                } else {
                    for (int c = 0; c < 3; ++c) { r[c] = X[2, c] - X[0, c]; w1[c] = X[1, c] - X[0, c]; w2[c] = X[2, c] - X[3, c]; }
                }
                BigInteger nx = w1[1] * w2[2] - w1[2] * w2[1];
                BigInteger ny = w1[2] * w2[0] - w1[0] * w2[2];
                BigInteger nz = w1[0] * w2[1] - w1[1] * w2[0];
                return (r[0] * nx + r[1] * ny + r[2] * nz).Sign;
            }

            void AssertOutsideOmega(BigInteger num, BigInteger den)
            {
                double td = (double)((num << 53) / den) * 1.1102230246251565e-16;
                Vector3d[] x = new Vector3d[4];
                for (int i = 0; i < 4; ++i) x[i] = s[i] + td * (e[i] - s[i]);
                Vector3d rv = vf ? x[0] - x[1] : x[2] - x[0];
                Vector3d u1 = vf ? x[2] - x[1] : x[1] - x[0];
                Vector3d u2 = vf ? x[3] - x[1] : x[2] - x[3];
                Vector3d nv = u1.Cross(u2);
                double n2 = nv.LengthSquared;
                if (n2 > 1e-18) {
                    double u = rv.Cross(u2).Dot(nv) / n2;
                    double v = u1.Cross(rv).Dot(nv) / n2;
                    bool inside = u >= -1e-9 && v >= -1e-9 && (vf ? u + v <= 1.0 + 1e-9 : (u <= 1.0 + 1e-9 && v <= 1.0 + 1e-9));
                    Assert.False(inside, $"earlier root found at t~{td:R} inside Omega (u={u}, v={v}) before TimeLo={timeLo:R}");
                }
            }

            ExactPoint3.Decompose(timeLo, out BigInteger tLm, out int tLe);
            BigInteger baseDen = tLe < 0 ? (BigInteger.One << (-tLe)) : BigInteger.One;
            BigInteger tLNum = tLe < 0 ? tLm : (tLm << tLe);
            const int N = 64;
            BigInteger den = baseDen * N;
            int prevSign = EvalDetSign(BigInteger.Zero, den);
            for (int k = 1; k <= N; ++k) {
                BigInteger curNum = tLNum * k;
                int curSign = EvalDetSign(curNum, den);
                if (k < N && curSign == 0) {
                    AssertOutsideOmega(curNum, den);
                } else if (prevSign != 0 && curSign != 0 && prevSign != curSign) {
                    BigInteger loN = tLNum * (k - 1), hiN = curNum, bDen = den;
                    int loS = prevSign;
                    for (int it = 0; it < 64; ++it) {
                        loN <<= 1; hiN <<= 1; bDen <<= 1;
                        BigInteger midN = (loN + hiN) >> 1;
                        int mS = EvalDetSign(midN, bDen);
                        if (mS == 0) { loN = hiN = midN; break; }
                        if (mS == loS) loN = midN;
                        else hiN = midN;
                    }
                    BigInteger finalMidN = (loN + hiN) >> 1;
                    AssertOutsideOmega(finalMidN, bDen);
                }
                prevSign = curSign;
            }
        }

        // Independent witness check directly from raw doubles using BigInteger (does not call ExactContinuousCollision.ContainsAtTime or IntPoly).
        static void AssertIndependentContactWitness(bool vf, Vector3d[] s, Vector3d[] e, ExactCcdTime t)
        {
            // Scale all 24 coordinates to a single common power-of-2 integer denominator.
            int eMin = int.MaxValue;
            var sm = new BigInteger[4, 3];
            var se = new int[4, 3];
            var em = new BigInteger[4, 3];
            var ee = new int[4, 3];
            for (int i = 0; i < 4; ++i)
                for (int c = 0; c < 3; ++c) {
                    ExactPoint3.Decompose(s[i][c], out sm[i, c], out se[i, c]);
                    if (!sm[i, c].IsZero && se[i, c] < eMin) eMin = se[i, c];
                    ExactPoint3.Decompose(e[i][c], out em[i, c], out ee[i, c]);
                    if (!em[i, c].IsZero && ee[i, c] < eMin) eMin = ee[i, c];
                }
            var S = new BigInteger[4, 3];
            var D = new BigInteger[4, 3];
            for (int i = 0; i < 4; ++i)
                for (int c = 0; c < 3; ++c) {
                    S[i, c] = sm[i, c].IsZero ? BigInteger.Zero : (sm[i, c] << (se[i, c] - eMin));
                    BigInteger ev = em[i, c].IsZero ? BigInteger.Zero : (em[i, c] << (ee[i, c] - eMin));
                    D[i, c] = ev - S[i, c];
                }

            int EvalDetSign(BigInteger num, BigInteger den)
            {
                var X = new BigInteger[4, 3];
                for (int i = 0; i < 4; ++i)
                    for (int c = 0; c < 3; ++c)
                        X[i, c] = S[i, c] * den + D[i, c] * num;
                BigInteger[] r = new BigInteger[3], w1 = new BigInteger[3], w2 = new BigInteger[3];
                if (vf) {
                    for (int c = 0; c < 3; ++c) { r[c] = X[0, c] - X[1, c]; w1[c] = X[2, c] - X[1, c]; w2[c] = X[3, c] - X[1, c]; }
                } else {
                    for (int c = 0; c < 3; ++c) { r[c] = X[2, c] - X[0, c]; w1[c] = X[1, c] - X[0, c]; w2[c] = X[2, c] - X[3, c]; }
                }
                BigInteger nx = w1[1] * w2[2] - w1[2] * w2[1];
                BigInteger ny = w1[2] * w2[0] - w1[0] * w2[2];
                BigInteger nz = w1[0] * w2[1] - w1[1] * w2[0];
                return (r[0] * nx + r[1] * ny + r[2] * nz).Sign;
            }

            if (t.IsExactRational) {
                Assert.Equal(0, EvalDetSign(t.RationalNum, t.RationalDen));
            } else {
                BigInteger den = BigInteger.One << t.Shift;
                int sLo = EvalDetSign(t.LoNum, den);
                int sHi = EvalDetSign(t.HiNum, den);
                Assert.True(sLo * sHi <= 0, $"independent det did not bracket a root: sLo={sLo}, sHi={sHi}");
            }

            // Verify barycentric coordinates at nearest double directly in double precision (loose 1e-9 tolerance for non-degenerate random oracle hits).
            double td = t.ToDoubleNearest();
            Vector3d[] x = new Vector3d[4];
            for (int i = 0; i < 4; ++i) x[i] = s[i] + td * (e[i] - s[i]);
            Vector3d rv = vf ? x[0] - x[1] : x[2] - x[0];
            Vector3d u1 = vf ? x[2] - x[1] : x[1] - x[0];
            Vector3d u2 = vf ? x[3] - x[1] : x[2] - x[3];
            Vector3d nv = u1.Cross(u2);
            double n2 = nv.LengthSquared;
            if (n2 > 1e-18) {
                double u = rv.Cross(u2).Dot(nv) / n2;
                double v = u1.Cross(rv).Dot(nv) / n2;
                Assert.True(u >= -1e-9 && v >= -1e-9, $"witness out of range: u={u}, v={v}");
                if (vf) Assert.True(u + v <= 1.0 + 1e-9, $"VF witness u+v={u + v}");
                else Assert.True(u <= 1.0 + 1e-9 && v <= 1.0 + 1e-9, $"EE witness u={u}, v={v}");
            }
        }

        [Fact]
        public void Invariance_SimilarityAll()
        {
            // Rational exact contact at t = 1/3.
            Vector3d a0 = V(0, 0, 0), b0 = V(1, 0, 0), c0 = V(0, 1, 0);
            Vector3d p0 = V(0.25, 0.25, 1), p1 = V(0.25, 0.25, -2);
            ExactCcdResult refHit = ExactContinuousCollision.VertexTriangle(p0, a0, b0, c0, p1, a0, b0, c0);
            AssertRationalHit(refHit, 1, 3);

            // Irrational cubic contact: w1=(1,t,0), w2=(0,1,t), r=(t/8, 3/8, 1/8) => P(t) = (t^3 - 3t + 1)/8.
            // Unique root in (0, 1) is t* ~ 0.34729635533386063, strictly inside the triangle.
            Vector3d ia0 = V(0, 0, 0), ia1 = V(0, 0, 0);
            Vector3d ib0 = V(1, 0, 0), ib1 = V(1, 1, 0);
            Vector3d ic0 = V(0, 1, 0), ic1 = V(0, 1, 1);
            Vector3d ip0 = V(0, 0.375, 0.125), ip1 = V(0.125, 0.375, 0.125);
            ExactCcdResult refIrr = ExactContinuousCollision.VertexTriangle(ip0, ia0, ib0, ic0, ip1, ia1, ib1, ic1);
            Assert.Equal(ExactCcdStatus.Collision, refIrr.Status);
            Assert.False(refIrr.Time.IsExactRational);
            AssertExactContainsRoot(refIrr.Time, new IntPoly(new BigInteger[] { 1, -3, 0, 1 }), 0.34729635533386063);

            foreach (Similarity sim in Similarity.All()) {
                ExactCcdResult r = ExactContinuousCollision.VertexTriangle(
                    sim.Apply(p0), sim.Apply(a0), sim.Apply(b0), sim.Apply(c0),
                    sim.Apply(p1), sim.Apply(a0), sim.Apply(b0), sim.Apply(c0));
                ExactCcdResult ri = ExactContinuousCollision.VertexTriangle(
                    sim.Apply(ip0), sim.Apply(ia0), sim.Apply(ib0), sim.Apply(ic0),
                    sim.Apply(ip1), sim.Apply(ia1), sim.Apply(ib1), sim.Apply(ic1));
                if (sim.IsExact) {
                    // Uniform 2^k scales must match bit for bit for both rational and irrational contacts!
                    Assert.Equal(refHit.Status, r.Status);
                    Assert.Equal(0, refHit.Time.CompareTo(r.Time));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refHit.TimeLo), BitConverter.DoubleToInt64Bits(r.TimeLo));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refHit.TimeHi), BitConverter.DoubleToInt64Bits(r.TimeHi));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refHit.Time.ToDoubleNearest()), BitConverter.DoubleToInt64Bits(r.Time.ToDoubleNearest()));

                    Assert.Equal(refIrr.Status, ri.Status);
                    Assert.False(ri.Time.IsExactRational);
                    Assert.Equal(0, refIrr.Time.CompareTo(ri.Time));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refIrr.TimeLo), BitConverter.DoubleToInt64Bits(ri.TimeLo));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refIrr.TimeHi), BitConverter.DoubleToInt64Bits(ri.TimeHi));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(refIrr.Time.ToDoubleNearest()), BitConverter.DoubleToInt64Bits(ri.Time.ToDoubleNearest()));
                } else {
                    // Non-power-of-two similarities still hit within rounding.
                    Assert.Equal(ExactCcdStatus.Collision, r.Status);
                    Assert.True(Math.Abs(r.Time.ToDoubleNearest() - 1.0 / 3.0) < 1e-6);
                    Assert.Equal(ExactCcdStatus.Collision, ri.Status);
                    Assert.True(Math.Abs(ri.Time.ToDoubleNearest() - refIrr.Time.ToDoubleNearest()) < 1e-6);
                }
            }
        }

        [Fact]
        public void MeshSweep_ExactCertification_MultiContactMinimum_CollectAllAndEarliestOnly()
        {
            // Kills mutant J: MeshSweepCollision.record() must keep the exact minimum MinExactTime,
            // never overwrite with last-pair-wins.
            // Unit box at origin moving by (0, 0, -2 + 0.3x + 0.1y) into a wide static box at (0, 0, -2.5)
            // with half-extents (2, 2, 1) produces multiple contacts at distinct exact times.
            DMesh3 moving = new TrivialBox3Generator() { Box = new Box3d(V(0, 0, 0), 0.5 * Vector3d.One) }.Generate().MakeDMesh();
            DMesh3 wall = new TrivialBox3Generator() { Box = new Box3d(V(0, 0, -2.5), V(2, 2, 1)) }.Generate().MakeDMesh();
            Vector3d[] endMoving = Moved(moving, p => p + V(0, 0, -2.0 + 0.3 * p.x + 0.1 * p.y));
            Vector3d[] endWall = Moved(wall, p => p);

            // Confirm the exact rational minimum matches the analytic earliest corner impact:
            // Corner (-0.5, -0.5, -0.5) hits top plane z = -1.5 with dz = -2 - 0.15 - 0.05 = -2.2 => t = 1 / 2.2 = 5 / 11
            // (rounded in IEEE 754 double to 2251799813685248 / 4953959590107545).
            ExactCcdTime analyticMin = ExactCcdTime.FromRational(
                BigInteger.Parse("2251799813685248"), BigInteger.Parse("4953959590107545"));

            // Also run with BlockSize = 1 to split contacts across multiple jobs and kill mutant RB
            // (cross-job reduction in MeshSweepCollision.Compute()).
            foreach (int blockSize in new[] { 128, 1 }) {
                foreach (bool parallel in new[] { false, true }) {
                    var all = new MeshSweepCollision(moving, endMoving, wall, endWall) {
                        ExactCertification = true,
                        CollectAll = true,
                        Parallel = parallel,
                        BlockSize = blockSize
                    };
                    Assert.Equal(MeshSweepStatus.Collision, all.Compute());
                    Assert.True(all.ExactEarliestTimeOfImpact.HasValue);
                    var colliding = all.Contacts.Where(c => c.Result.Status == CcdStatus.Collision).ToList();
                    Assert.True(colliding.Count >= 2, $"expected multiple colliding contacts, got {colliding.Count}");

                    ExactCcdTime minTime = ExactCcdTime.NoContact;
                    ExactCcdTime maxTime = ExactCcdTime.Zero;
                    foreach (SweepContact c in colliding) {
                        Assert.True(c.ExactTime.HasValue);
                        if (c.ExactTime.CompareTo(minTime) < 0) minTime = c.ExactTime;
                        if (c.ExactTime.CompareTo(maxTime) > 0) maxTime = c.ExactTime;
                    }
                    Assert.True(minTime.CompareTo(maxTime) < 0, "expected distinct contact times across box vertices");
                    Assert.Equal(0, all.ExactEarliestTimeOfImpact.CompareTo(minTime));
                    Assert.Equal(0, all.ExactEarliestTimeOfImpact.CompareTo(analyticMin));
                    Assert.Equal(minTime.TimeLo, all.EarliestTimeOfImpact);
                    Assert.Equal(minTime.TimeHi, all.EarliestNearContactTime);

                    // CollectAll = false must report the same exact minimum and keep only earliest contact(s).
                    var earliest = new MeshSweepCollision(moving, endMoving, wall, endWall) {
                        ExactCertification = true,
                        CollectAll = false,
                        Parallel = parallel,
                        BlockSize = blockSize
                    };
                    Assert.Equal(MeshSweepStatus.Collision, earliest.Compute());
                    Assert.Equal(0, earliest.ExactEarliestTimeOfImpact.CompareTo(analyticMin));
                    Assert.NotEmpty(earliest.Contacts);
                    foreach (SweepContact c in earliest.Contacts) {
                        Assert.Equal(CcdStatus.Collision, c.Result.Status);
                        Assert.Equal(0, c.ExactTime.CompareTo(analyticMin));
                    }
                }
            }
        }

        // ---- MeshSweepCollision.ExactCertification tests ----

        static DMesh3 MakeBox(Vector3d center, double size)
            => new TrivialBox3Generator() { Box = new Box3d(center, size * 0.5 * Vector3d.One) }.Generate().MakeDMesh();

        static Vector3d[] Moved(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var e = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices()) e[vid] = f(m.GetVertex(vid));
            return e;
        }

        [Fact]
        public void MeshSweep_ExactCertification_RejectsMinSeparation()
        {
            DMesh3 a = MakeBox(V(-1, 0, 0), 1), b = MakeBox(V(1, 0, 0), 1);
            var sweep = new MeshSweepCollision(a, Moved(a, x => x + V(0.5, 0, 0)), b, Moved(b, x => x)) {
                ExactCertification = true,
                Options = new CcdOptions { MinSeparation = 1e-3 }
            };
            Assert.Equal(MeshSweepStatus.InvalidInput, sweep.Compute());
            Assert.False(sweep.ExactEarliestTimeOfImpact.HasValue);
        }

        [Fact]
        public void MeshSweep_ExactCertification_EliminatesGrazingFalsePositive()
        {
            // Triangle B lies on z = 0 spanning (0,0,0), (1,1,0), (0,1,0); Triangle A moves from z = +1 to z = -1
            // with its vertex at (0.5, 0.5 - gap, z) (gap = 1e-15, strictly inside B's AABB [0,1]x[0,1]x[-1,1],
            // yet strictly outside B's diagonal edge y = x!).
            // Conservative sweep reports false Collision; ExactCertification proves NoCollision.
            double gap = 1e-15;
            var a = new DMesh3();
            int va0 = a.AppendVertex(V(0.5, 0.5 - gap, 1.0));
            int va1 = a.AppendVertex(V(0.6, 0.5 - gap, 1.0));
            int va2 = a.AppendVertex(V(0.5, 0.4 - gap, 1.0));
            a.AppendTriangle(va0, va1, va2);
            var b = new DMesh3();
            int vb0 = b.AppendVertex(V(0.0, 0.0, 0.0));
            int vb1 = b.AppendVertex(V(1.0, 1.0, 0.0));
            int vb2 = b.AppendVertex(V(0.0, 1.0, 0.0));
            b.AppendTriangle(vb0, vb1, vb2);

            Vector3d[] endA = Moved(a, x => x + V(0, 0, -2.0));
            Vector3d[] endB = Moved(b, x => x);

            var cons = new MeshSweepCollision(a, endA, b, endB);
            Assert.Equal(MeshSweepStatus.Collision, cons.Compute());

            var exact = new MeshSweepCollision(a, endA, b, endB) { ExactCertification = true };
            Assert.Equal(MeshSweepStatus.NoCollision, exact.Compute());
            Assert.Empty(exact.Contacts);
            Assert.False(exact.ExactEarliestTimeOfImpact.HasValue);
            Assert.True(double.IsPositiveInfinity(exact.EarliestTimeOfImpact));
        }

        [Fact]
        public void MeshSweep_ExactCertification_ExactTiesReuseDeterminismAndInvariance()
        {
            // Box A moves by dx = 0.75 across gap = 0.25 => exact face contact at t = 1/3 (non-dyadic rational!).
            DMesh3 a = MakeBox(V(-0.5, 0, 0), 1), b = MakeBox(V(0.75, 0.25, 0.125), 1);
            Vector3d[] endA = Moved(a, x => x + V(0.75, 0, 0));
            Vector3d[] endB = Moved(b, x => x);

            // Parallel vs serial determinism (with small AbandonChunk = 1 to exercise chunked AbandonAfter pruning!)
            var sPar = new MeshSweepCollision(a, endA, b, endB) { ExactCertification = true, Parallel = true, AbandonChunk = 1 };
            var sSer = new MeshSweepCollision(a, endA, b, endB) { ExactCertification = true, Parallel = false, AbandonChunk = 1 };
            Assert.Equal(MeshSweepStatus.Collision, sPar.Compute());
            Assert.Equal(MeshSweepStatus.Collision, sSer.Compute());
            Assert.Equal(0, sPar.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.FromRational(1, 3)));
            Assert.Equal(0, sPar.ExactEarliestTimeOfImpact.CompareTo(sSer.ExactEarliestTimeOfImpact));
            Assert.Equal(sPar.Contacts.Count, sSer.Contacts.Count);
            Assert.True(sPar.Contacts.Count >= 2);
            for (int i = 0; i < sPar.Contacts.Count; ++i) {
                Assert.Equal(sSer.Contacts[i].Kind, sPar.Contacts[i].Kind);
                Assert.Equal(sSer.Contacts[i].First, sPar.Contacts[i].First);
                Assert.Equal(sSer.Contacts[i].Second, sPar.Contacts[i].Second);
                Assert.Equal(0, sPar.Contacts[i].ExactTime.CompareTo(ExactCcdTime.FromRational(1, 3)));
                Assert.Equal(sPar.Contacts[i].ExactTime.TimeHi, sPar.Contacts[i].Result.NearContactTime);
                Assert.Equal(0.0, sPar.Contacts[i].Result.ErrorBound);
            }

            // CollectAll = false keeps all simultaneous contacts at t = 1/3; toggling ExactCertification on reuse works cleanly.
            sSer.ExactCertification = false;
            Assert.Equal(MeshSweepStatus.Collision, sSer.Compute());
            Assert.False(sSer.ExactEarliestTimeOfImpact.HasValue);

            sSer.ExactCertification = true;
            sSer.Options = new CcdOptions { MaxIterations = 1 }; // even with tiny Stage-1 budget, exact stage completes!
            Assert.Equal(MeshSweepStatus.Collision, sSer.Compute());
            Assert.Equal(0, sSer.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.FromRational(1, 3)));

            // 2^k scale invariance on MeshSweepCollision
            foreach (Similarity sim in Similarity.All().Where(x => x.IsExact)) {
                DMesh3 sa = new DMesh3(a), sb = new DMesh3(b);
                foreach (int v in sa.VertexIndices()) sa.SetVertex(v, sim.Apply(sa.GetVertex(v)));
                foreach (int v in sb.VertexIndices()) sb.SetVertex(v, sim.Apply(sb.GetVertex(v)));
                var sw = new MeshSweepCollision(sa, Moved(a, x => sim.Apply(x + V(0.75, 0, 0))), sb, Moved(b, sim.Apply)) {
                    ExactCertification = true
                };
                Assert.Equal(MeshSweepStatus.Collision, sw.Compute());
                Assert.Equal(0, sw.ExactEarliestTimeOfImpact.CompareTo(sPar.ExactEarliestTimeOfImpact));
                Assert.Equal(BitConverter.DoubleToInt64Bits(sPar.EarliestTimeOfImpact), BitConverter.DoubleToInt64Bits(sw.EarliestTimeOfImpact));
            }
        }

        [Fact]
        public void ExactCcdTime_FromDouble_BoundariesAndErrors()
        {
            Assert.Equal(0, ExactCcdTime.FromDouble(0.0).CompareTo(ExactCcdTime.Zero));
            Assert.Equal(0, ExactCcdTime.FromDouble(-0.0).CompareTo(ExactCcdTime.Zero));
            Assert.Equal(0, ExactCcdTime.FromDouble(1.0).CompareTo(ExactCcdTime.One));
            ExactCcdTime eps = ExactCcdTime.FromDouble(double.Epsilon);
            Assert.True(eps.IsExactRational);
            Assert.Equal(double.Epsilon, eps.ToDoubleNearest());
            Assert.Equal(double.Epsilon, eps.TimeLo);
            Assert.Equal(double.Epsilon, eps.TimeHi);
            Assert.True(ExactCcdTime.Zero < eps && eps < ExactCcdTime.One && ExactCcdTime.One < ExactCcdTime.NoContact);
            Assert.Equal(0, ExactCcdTime.NoContact.CompareTo(ExactCcdTime.NoContact));
            Assert.True(ExactCcdTime.NoContact.Equals(ExactCcdTime.NoContact));
            Assert.Equal(ExactCcdTime.NoContact.GetHashCode(), default(ExactCcdTime).GetHashCode());

            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCcdTime.FromDouble(double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCcdTime.FromDouble(double.PositiveInfinity));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCcdTime.FromDouble(double.NegativeInfinity));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCcdTime.FromDouble(-1e-300));
            Assert.Throws<ArgumentOutOfRangeException>(() => ExactCcdTime.FromDouble(1.0 + 1e-15));

            // Negative zero timeLimit returns +0.0 TimeOfImpact on NoCollision (F7).
            ExactCcdResult negZero = ExactContinuousCollision.VertexTriangle(
                V(0.25, 0.25, 1), TriA, TriB, TriC, V(0.25, 0.25, -1), TriA, TriB, TriC, -0.0);
            Assert.Equal(ExactCcdStatus.NoCollision, negZero.Status);
            Assert.Equal(0, BitConverter.DoubleToInt64Bits(negZero.TimeOfImpact));
        }

        [Fact]
        public void ReducibleCubic_MidpointRationalHit_AndSubnormalRounding()
        {
            // (2t - 1) * (t^2 + t - 1) = 2t^3 + t^2 - 3t + 1 has exact dyadic root t = 1/2 (hit at midpoint of (0,1)!)
            // and irrational root (sqrt(5)-1)/2 (~0.6180339887498949).
            var red = new IntPoly(new BigInteger[] { 1, -3, 1, 2 });
            List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(red);
            Assert.Equal(2, roots.Count);
            Assert.True(roots[0].IsExactRational);
            Assert.Equal(0, roots[0].CompareTo(ExactCcdTime.FromDouble(0.5)));
            Assert.Equal(roots[0].GetHashCode(), ExactCcdTime.FromDouble(0.5).GetHashCode());
            Assert.False(roots[1].IsExactRational);
            Assert.True(roots[0] < roots[1]);

            // Exact root at 2^-1075 (exact midpoint between 0 and double.Epsilon): ties-to-even rounds to 0.0.
            var midSub = new IntPoly(new BigInteger[] { -BigInteger.One, BigInteger.One << 1075 });
            List<ExactCcdTime> midRoots = IntPoly.IsolateRootsInOpenUnitInterval(midSub);
            Assert.Single(midRoots);
            Assert.True(midRoots[0].IsExactRational);
            Assert.Equal(0.0, midRoots[0].ToDoubleNearest());
            Assert.Equal(0.0, midRoots[0].TimeLo);
            Assert.Equal(double.Epsilon, midRoots[0].TimeHi);

            // Irrational root in (2^-1075, 2^-1074): u = 2^1075 * t, u^2 = 2 => t = sqrt(2) * 2^-1075 in (2^-1075, 2^-1074).
            BigInteger s1075 = BigInteger.One << 1075;
            var aboveMid = new IntPoly(new BigInteger[] { -2, BigInteger.Zero, s1075 * s1075 });
            List<ExactCcdTime> aboveRoots = IntPoly.IsolateRootsInOpenUnitInterval(aboveMid);
            Assert.Single(aboveRoots);
            Assert.False(aboveRoots[0].IsExactRational);
            Assert.Equal(0.0, aboveRoots[0].TimeLo);
            Assert.Equal(double.Epsilon, aboveRoots[0].TimeHi);
            Assert.Equal(double.Epsilon, aboveRoots[0].ToDoubleNearest());

            // Subnormal root in (2^-1074, 2^-1073): u = 2^1074 * t, u^2 = 2 => t = sqrt(2) * 2^-1074 (~1.414 * double.Epsilon).
            BigInteger s1074 = BigInteger.One << 1074;
            var subNormal = new IntPoly(new BigInteger[] { -2, BigInteger.Zero, s1074 * s1074 });
            List<ExactCcdTime> subRoots = IntPoly.IsolateRootsInOpenUnitInterval(subNormal);
            Assert.Single(subRoots);
            Assert.Equal(double.Epsilon, subRoots[0].TimeLo);
            Assert.Equal(ExactInterval.Up(double.Epsilon), subRoots[0].TimeHi);
            Assert.Equal(double.Epsilon, subRoots[0].ToDoubleNearest());

            // Root straddling MinNormal = 2^-1022: u = 2^1023 * t, u^2 = 5 => sqrt(5)/2 * 2^-1022 (~1.118 * 2^-1022).
            BigInteger s1023 = BigInteger.One << 1023;
            var minNorm = new IntPoly(new BigInteger[] { -5, BigInteger.Zero, s1023 * s1023 });
            List<ExactCcdTime> mnRoots = IntPoly.IsolateRootsInOpenUnitInterval(minNorm);
            Assert.Single(mnRoots);
            double mn = ExactPoint3.ScaleB(1.0, -1022);
            Assert.True(mnRoots[0].TimeLo >= mn && mnRoots[0].TimeHi <= ExactInterval.Up(mnRoots[0].TimeLo));
        }

        [Fact]
        public void Degenerate_Case1ZeroNormal_RotatingCoplanar_AndExtremeAxisSpan()
        {
            // Case 1 (copl != 0) where n(t*) == 0 at exact contact time t = 1/2:
            // Triangle collapses to origin at t = 1/2 (a=(0,0,0), b=(1-2t,0,0), c=(0,1-2t,0)) while p=(0,0,1-2t).
            // Check copl(t) = (1-2t)^3 != 0, n(1/2) == 0, and p(1/2) == (0,0,0) -> Hit at t = 1/2!
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                true, V(0, 0, 1), V(0, 0, 0), V(1, 0, 0), V(0, 1, 0),
                V(0, 0, -1), V(0, 0, 0), V(-1, 0, 0), V(0, -1, 0), 1.0), 1, 2);

            // Case 2 genuinely rotating coplanar edges in z = 0 (non-constant n(t) vanishing at t = 1/2):
            // Fixed edge c=(0,0,0), d=(1,0,0). Moving edge pivots from (0, -1, 0)-(1, -3, 0) to (0, 1, 0)-(1, 3, 0):
            // strictly disjoint (y < 0) for t < 1/2, n_z(t) = 4t - 2 vanishes at t = 1/2 where segments coincide on [0, 1].
            AssertRationalHit(ExactContinuousCollision.SolveExactStage(
                false, V(0, -1, 0), V(1, -3, 0), V(0, 0, 0), V(1, 0, 0),
                V(0, 1, 0), V(1, 3, 0), V(0, 0, 0), V(1, 0, 0), 1.0), 1, 2);

            // Extreme within-axis exponent span: 2^-1074 and 2^1020 on the same x-axis!
            double tiny = double.Epsilon;
            double huge = ExactPoint3.ScaleB(1.0, 1020);
            ExactCcdResult span = ExactContinuousCollision.VertexTriangle(
                V(tiny, 0.25, 1), V(0, 0, 0), V(huge, 0, 0), V(0, 1, 0),
                V(tiny, 0.25, -1), V(0, 0, 0), V(huge, 0, 0), V(0, 1, 0));
            AssertRationalHit(span, 1, 2);
        }

        [Fact]
        public void MeshSweep_ExactCertification_CollectAll_TimeLimit_SelfSweep_AndIterLimitMiss()
        {
            // CollectAll = true and Options.TimeLimit < 1
            DMesh3 a = MakeBox(V(-0.5, 0, 0), 1), b = MakeBox(V(0.75, 0.25, 0.125), 1);
            Vector3d[] endA = Moved(a, x => x + V(0.75, 0, 0));
            Vector3d[] endB = Moved(b, x => x);

            var allSweep = new MeshSweepCollision(a, endA, b, endB) { ExactCertification = true, CollectAll = true };
            Assert.Equal(MeshSweepStatus.Collision, allSweep.Compute());
            Assert.True(allSweep.Contacts.Count > 0);
            Assert.Equal(0, allSweep.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.FromRational(1, 3)));

            var limSweep = new MeshSweepCollision(a, endA, b, endB) {
                ExactCertification = true,
                Options = new CcdOptions { TimeLimit = 0.25 }
            };
            Assert.Equal(MeshSweepStatus.NoCollision, limSweep.Compute());
            Assert.Equal(0.25, limSweep.EarliestTimeOfImpact);
            Assert.False(limSweep.ExactEarliestTimeOfImpact.HasValue);

            // Stage-1 IterationLimit certified as NoCollision on a grazing miss
            var gA = new DMesh3();
            int va0 = gA.AppendVertex(V(0.5, 0.5 - 1e-15, 1.0));
            int va1 = gA.AppendVertex(V(0.6, 0.5 - 1e-15, 1.0));
            int va2 = gA.AppendVertex(V(0.5, 0.4 - 1e-15, 1.0));
            gA.AppendTriangle(va0, va1, va2);
            var gB = new DMesh3();
            int vb0 = gB.AppendVertex(V(0, 0, 0));
            int vb1 = gB.AppendVertex(V(1, 1, 0));
            int vb2 = gB.AppendVertex(V(0, 1, 0));
            gB.AppendTriangle(vb0, vb1, vb2);
            var iterMiss = new MeshSweepCollision(gA, Moved(gA, x => x + V(0, 0, -2)), gB, Moved(gB, x => x)) {
                ExactCertification = true,
                Options = new CcdOptions { MaxIterations = 1 }
            };
            Assert.Equal(MeshSweepStatus.NoCollision, iterMiss.Compute());
            Assert.Empty(iterMiss.Contacts);

            // Self-sweep of two disconnected triangles passing through each other at t = 1/2
            var selfMesh = new DMesh3();
            int s0 = selfMesh.AppendVertex(V(0, 0, 0)), s1 = selfMesh.AppendVertex(V(1, 0, 0)), s2 = selfMesh.AppendVertex(V(0, 1, 0));
            int s3 = selfMesh.AppendVertex(V(0.25, 0.25, 1)), s4 = selfMesh.AppendVertex(V(0.75, 0.25, 1)), s5 = selfMesh.AppendVertex(V(0.25, 0.75, 1));
            selfMesh.AppendTriangle(s0, s1, s2);
            selfMesh.AppendTriangle(s3, s4, s5);
            Vector3d[] selfEnd = new Vector3d[selfMesh.MaxVertexID];
            for (int v = 0; v < 3; ++v) selfEnd[v] = selfMesh.GetVertex(v);
            for (int v = 3; v < 6; ++v) selfEnd[v] = selfMesh.GetVertex(v) + V(0, 0, -2);
            var selfSweep = new MeshSweepCollision(selfMesh, selfEnd) { ExactCertification = true };
            Assert.Equal(MeshSweepStatus.Collision, selfSweep.Compute());
            Assert.Equal(0, selfSweep.ExactEarliestTimeOfImpact.CompareTo(ExactCcdTime.FromRational(1, 2)));
        }

        [Fact]
        public void CollinearEdgeEdge_PartialOverlap_KillsN2()
        {
            Vector3d a = V(0, 0, 0), b = V(1, 0, 0);
            ExactCcdResult r = ExactContinuousCollision.EdgeEdge(a, b, V(3, 0, 0), V(2, 0, 0), a, b, V(1.5, 0, 0), V(0.5, 0, 0));
            AssertRationalHit(r, 2, 3);
        }

        [Fact]
        public void AboveInputRange_ContactOnlyAtOne_TimeLimitHalf_KillsN13()
        {
            double big = ExactPoint3.ScaleB(1.0, 1010);
            Vector3d a = V(0, 0, 0), b = V(big, 0, 0), c = V(0, big, 0);
            Vector3d p0 = V(0.25 * big, 0.25 * big, big), p1 = V(0.25 * big, 0.25 * big, 0);
            Assert.Equal(ExactCcdStatus.Collision, ExactContinuousCollision.VertexTriangle(p0, a, b, c, p1, a, b, c).Status);
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.VertexTriangle(p0, a, b, c, p1, a, b, c, 0.5).Status);
        }

        [Fact]
        public void RationalBracket_RoundsUp_KillsN15()
        {
            Vector3d a = V(0, 0, 0), b = V(1, 0, 0), c = V(0, 1, 0);
            ExactCcdResult r = ExactContinuousCollision.VertexTriangle(V(0.25, 0.25, 1), a, b, c, V(0.25, 0.25, -4), a, b, c);
            AssertRationalHit(r, 1, 5);
            Assert.True(ExactCcdTime.FromDouble(r.TimeLo).CompareTo(r.Time) < 0);
            Assert.True(ExactCcdTime.FromDouble(r.TimeHi).CompareTo(r.Time) > 0);
            Assert.Equal(ExactCcdStatus.NoCollision,
                ExactContinuousCollision.VertexTriangle(V(0.25, 0.25, 1), a, b, c, V(0.25, 0.25, -4), a, b, c, r.TimeLo).Status);
        }

        [Fact]
        public void CollapsedTriangle_CollinearPointBeyond_KillsN21()
        {
            Vector3d a = V(0, 0, 0), b = V(1, 0, 0), c = V(0.5, 0, 0);
            Vector3d p = V(1 + ExactPoint3.ScaleB(1.0, -40), 0, 0);
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.SolveExactStage(true, p, a, b, c, p, a, b, c, 1.0).Status);
            Assert.Equal(ExactCcdStatus.NoCollision, ExactContinuousCollision.VertexTriangle(p, a, b, c, p, a, b, c).Status);
        }

        [Fact]
        public void RationalInsideAlgebraicBracket_KillsN26()
        {
            List<ExactCcdTime> roots = IntPoly.IsolateRootsInOpenUnitInterval(new IntPoly(new BigInteger[] { -1, 0, 2 }));
            ExactCcdTime root = Assert.Single(roots);
            Assert.False(root.IsExactRational);
            ExactCcdTime qLo = ExactCcdTime.FromRational(BigInteger.Parse("7071067811865475"), BigInteger.Pow(10, 16));
            ExactCcdTime qHi = ExactCcdTime.FromRational(BigInteger.Parse("70710678118654753"), BigInteger.Pow(10, 17));
            Assert.True(qLo.CompareTo(root) < 0 && root.CompareTo(qLo) > 0);
            Assert.True(qHi.CompareTo(root) > 0 && root.CompareTo(qHi) < 0);
        }
    }
}
