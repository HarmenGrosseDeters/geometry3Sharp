using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2764: an edit of the rounding repair makes no exact test with a triangle that a separating axis proves apart. The reference is NoFarPairsOnThisThread, where
    /// every pair whose boxes overlap is tested, as before: the same edits and the same mesh, for less effort.
    /// </summary>
    public class MeshRoundingRepairFarPairsTests
    {
        static MeshRoundingRepair Run(DMesh3[] m, bool far, out DMesh3 result, bool check = false, long budget = 5000000)
        {
            MeshRoundingRepair.NoFarPairsOnThisThread = far == false;
            MeshRoundingRepair.CheckOnThisThread = check;
            try {
                var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { RoundingMaxPairTests = budget };
                Assert.True(op.Compute(), op.Error);
                result = op.Result;
                return op.Rounding;
            } finally {
                MeshRoundingRepair.NoFarPairsOnThisThread = false;
                MeshRoundingRepair.CheckOnThisThread = false;
            }
        }

        static DMesh3[] Shape(string shape)
        {
            switch (shape) {
                case "fan": return MeshRoundingRepairFanCylinderTests.FanCylZ(240);
                case "clustered fan": return MeshRoundingRepairFanCylinderTests.FanCylZ(300, 0.6);
                case "sideways": return MeshRoundingRepairPartnerListsTests.ShiftedCylinder(130);
                case "blob": return MeshRoundingRepairCountRejectionTests.ShiftedBlob(12);
                default: return MeshRoundingRepairThinTrianglesTests.TurnedPipes();
            }
        }

        static void AssertSameEdits(MeshRoundingRepair every, DMesh3 a, MeshRoundingRepair far, DMesh3 b)
        {
            Assert.Equal("", Invariance.Difference(a, b));
            Assert.Equal(every.Evaluations, far.Evaluations);
            Assert.Equal(every.Collapses, far.Collapses);
            Assert.Equal(every.Flips, far.Flips);
            Assert.Equal(every.Moves, far.Moves);
            Assert.Equal(every.Zips, far.Zips);
            Assert.Equal(every.SmallestRejectedDrift, far.SmallestRejectedDrift);
        }

        // (with the check every pair taken for apart is tested after all)
        [Theory]
        [InlineData("fan")]
        [InlineData("clustered fan")]
        [InlineData("sideways")]
        [InlineData("blob")]
        [InlineData("pipes")]
        public void TheSameEdits_ForLessEffort(string shape)
        {
            DMesh3[] m = Shape(shape);
            MeshRoundingRepair every = Run(m, false, out DMesh3 a), far = Run(m, true, out DMesh3 b), check = Run(m, true, out DMesh3 c, check: true);
            Assert.False(every.EvaluationLimitReached);
            Assert.Equal(0, every.FarPairs);
            Assert.True(far.FarPairs > 0 && far.ExactPairTests < every.ExactPairTests);
            AssertSameEdits(every, a, far, b);
            AssertSameEdits(every, a, check, c);
            Assert.Equal(far.FarPairs, check.FarPairs);
        }

        // a pair that is apart is charged as the box neighbour it is, and an exact test is made for no such pair
        [Fact]
        public void APairThatIsApart_IsChargedAsANeighbour()
        {
            DMesh3[] m = Shape("pipes");
            MeshRoundingRepair every = Run(m, false, out _), far = Run(m, true, out _);
            Assert.True(far.EnumeratedNeighbours >= every.EnumeratedNeighbours);
            Assert.Equal(far.ExactPairTests + far.EnumeratedNeighbours / MeshRoundingRepair.NeighbourWeight + far.ScanUnits / MeshRoundingRepair.ScanWeight, far.PairTests);
            // most of the pairs of long thin triangles askew to the axes are apart
            Assert.True(far.ExactPairTests * 10 < every.ExactPairTests, $"{far.ExactPairTests} exact tests, {every.ExactPairTests} before");
        }

        // the axes of both triangles count, so the order of the two does not matter; no pair that has a common point is taken for apart
        [Fact]
        public void ThePair_InEitherOrder()
        {
            var rng = new Random(11);
            var r = new MeshRoundingRepair(new DMesh3());
            Vector3d P() => new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble());
            int apart = 0, i = 0;
            for (int n = 0; n < 3000; ++n) {
                Triangle3d t = new Triangle3d(P(), P(), P()), u = new Triangle3d(P(), P(), P());
                bool one = r.far_apart(i++, ref t, ref u);
                Assert.Equal(one, r.far_apart(i++, ref u, ref t));
                Assert.False(one && ExactTriangleIntersection.Intersects(ref t, ref u));
                apart += one ? 1 : 0;
            }
            Assert.InRange(apart, 1000, 2900);
            Assert.Equal(2 * apart, r.FarPairs);
        }

        [Fact]
        public void EveryFrame_TheSameEditsAsWithEveryTest_AndThe2kFramesBitForBit()
        {
            DMesh3[] m = Shape("sideways");
            MeshRoundingRepair first = Run(m, true, out DMesh3 at);
            foreach (Similarity sim in Similarity.All()) {
                var t = new[] { Invariance.Transformed(m[0], sim), Invariance.Transformed(m[1], sim) };
                MeshRoundingRepair every = Run(t, false, out DMesh3 a), far = Run(t, true, out DMesh3 b);
                AssertSameEdits(every, a, far, b);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
                if (sim.IsExact == false)
                    continue;
                Assert.Equal("", Invariance.Difference(at, Invariance.MappedBack(b, sim)));
                Assert.Equal(first.PairTests, far.PairTests);
                Assert.Equal(first.FarPairs, far.FarPairs);
            }
        }

        // a second Apply counts from zero, and an instance used for another mesh keeps nothing of the first
        [Fact]
        public void ASecondApply_CountsFromZero()
        {
            DMesh3 Raw(string shape)
            {
                DMesh3[] m = Shape(shape);
                var op = new ExactMeshBoolean(m[0], m[1], Ops.Union) { SafeRounding = false };
                Assert.True(op.Compute(), op.Error);
                return op.Result;
            }
            DMesh3 a = Raw("sideways"), b = Raw("pipes"), b2 = new DMesh3(b);
            var used = new MeshRoundingRepair(a);
            used.Apply();
            used.Mesh = b;
            used.Apply();
            var fresh = new MeshRoundingRepair(b2);
            fresh.Apply();
            Assert.True(fresh.FarPairs > 0);
            Assert.Equal(fresh.FarPairs, used.FarPairs);
            Assert.Equal(fresh.PairTests, used.PairTests);
            Assert.Equal("", Invariance.Difference(b2, b));
        }

        // the late stages (after Apply): a vertex moved alone, by star_crossings of the conflict stage and by a proposal of the joint sample. The same crossings as with every
        // pair tested, and the sample charges each pair that is apart as a test, or as a neighbour where it may go on for longer
        [Fact]
        public void LateStages_TheSameCrossings_AndTheirCharge()
        {
            DMesh3[] m = Shape("pipes");
            MeshRoundingRepair every = Run(m, false, out DMesh3 a), far = Run(m, true, out DMesh3 b);
            Assert.Equal("", Invariance.Difference(a, b));
            var rng = new Random(3);
            List<int> ids = a.VertexIndices().ToList();
            int crossed = 0, apart = 0;
            for (int i = 0; i < 60; ++i) {
                int v = ids[rng.Next(ids.Count)];
                Vector3d p = a.GetVertex(v) + 0.4 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                var one = new HashSet<long>();
                var two = new HashSet<long>();
                far.JointSampleLong = i % 2 == 1;
                // (a call that ends at its first crossing leaves the axes of the first triangle, at another position)
                far.star_crossings(v, a.GetVertex(v) + 0.3 * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5), 0, two);
                bool ok = every.star_crossings(v, p, int.MaxValue, one);
                Assert.Equal(ok, far.star_crossings(v, p, int.MaxValue, two));
                Assert.True(one.SetEquals(two));
                crossed += one.Count;
                long pairs = far.FarPairs, neighbours = far.EnumeratedNeighbours, tests = far.ExactPairTests, testsEvery = every.ExactPairTests;
                var near = new[] { new KeyValuePair<int, Vector3d>(v, a.GetVertex(v) + 1e-9 * (p - a.GetVertex(v))) };
                Assert.Equal(every.SampleForTests(near, 99, 99), far.SampleForTests(near, 99, 99));
                Assert.Equal((far.JointSampleLong ? 1 : MeshRoundingRepair.NeighbourWeight) * (far.FarPairs - pairs), far.EnumeratedNeighbours - neighbours);
                Assert.Equal(every.ExactPairTests - testsEvery, far.ExactPairTests - tests + far.FarPairs - pairs);
                apart += (int)(far.FarPairs - pairs);
            }
            Assert.True(crossed > 100, crossed.ToString());
            Assert.True(apart > 100, apart.ToString());
        }
    }
}
