using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2642: the last run of Compute lets the offset's booleans accept removed slivers of at most 1e-5 d (ExactMeshBoolean.AcceptThinRemovedThickness).
    /// It runs only where the runs before refused with RoundingNotClean (the default run, then the small-offset run of #2145 below 1e-4 of the diagonal),
    /// so every result they give is unchanged. The refusal itself is forced here (ForceRefusedRunsForTests: the first runs count as refused);
    /// the boolean's acceptance is tested in ExactMeshBooleanAcceptThinRemovedTests.
    /// </summary>
    public class MeshMiteredOffsetTests_AcceptThin
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.5, 0.25)) }.Generate().MakeDMesh();

        static MeshMiteredOffset Op(DMesh3 mesh, double d, int forced, Similarity sim = null)
        {
            DMesh3 m = sim == null ? mesh : Invariance.Transformed(mesh, sim);
            return new MeshMiteredOffset {
                Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = sim == null ? d : d * sim.Scale,
                ForceRefusedRunsForTests = forced, AcceptThinSeenForTests = new List<double>()
            };
        }

        static void AssertCleanSolid(DMesh3 res) => Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));

        [Fact]
        public void DefaultRun_GivesTheBooleansNoAcceptance()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 0);
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.NotEmpty(op.AcceptThinSeenForTests);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void LastRun_GetsOneE5OfD_AtEveryBoolean_AndOnlyTheLastRun()
        {
            // d = 0.05 of a box of diagonal about 1.1: no small-offset run, so the second run is the last one
            MeshMiteredOffset op = Op(Box(), 0.05, 1);
            Assert.True(op.Compute());
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.Equal(0, op.SmallOffsetFallbackRuns);
            double[] seen = op.AcceptThinSeenForTests.ToArray();
            Assert.True(seen.Length >= 2);
            int zeros = seen.Count(b => b == 0);
            Assert.True(zeros > 0 && zeros < seen.Length);
            // the zeros are those of the first run, then the same count of bounds for the last run, each 1e-5 of the offset in the work frame (below 1e-4 d)
            Assert.Equal(seen.Length, 2 * zeros);      // (every boolean of the last run is given the bound, as every boolean of the first run is given none)
            double bound = seen.Last();
            Assert.True(bound > 0);
            Assert.All(seen.Skip(zeros), b => Assert.Equal(bound, b));
            double ratio = Math.Log(bound / (1e-5 * 0.05), 2.0);
            Assert.True(Math.Abs(ratio - Math.Round(ratio)) < 1e-9, "bound = " + bound);
            Assert.True(bound < 1e-4 * 0.05 * Math.Pow(2, Math.Round(ratio)));
            AssertCleanSolid(op.Result);
            // (nothing was removed: the result is the one of the plain run)
            MeshMiteredOffset plain = Op(Box(), 0.05, 0);
            Assert.True(plain.Compute());
            Assert.Equal("", Invariance.Difference(plain.Result, op.Result));
        }

        [Fact]
        public void BelowTheSmallOffsetLimit_TheAcceptanceIsTheThirdRun()
        {
            // d = 5e-5 of a diagonal of about 1.1: below 1e-4, so the small-offset run comes before the acceptance
            MeshMiteredOffset op = Op(Box(), 5e-5, 2);
            Assert.True(op.Compute());
            Assert.Equal(1, op.SmallOffsetFallbackRuns);
            Assert.Equal(1, op.AcceptThinRuns);
            Assert.True(op.AcceptThinSeenForTests.Count(b => b > 0) >= 1);
            Assert.True(op.AcceptThinSeenForTests.Take(op.AcceptThinSeenForTests.Count(b => b == 0)).All(b => b == 0));
            AssertCleanSolid(op.Result);
        }

        [Fact]
        public void EveryFrame_SameResult_AndTheBoundScalesWithD()
        {
            MeshMiteredOffset op0 = Op(Box(), 0.05, 1);
            Assert.True(op0.Compute());
            foreach (Similarity sim in Similarity.All()) {
                MeshMiteredOffset op = Op(Box(), 0.05, 1, sim);
                Assert.True(op.Compute(), sim.Name + ": " + op.Error);
                Assert.Equal(1, op.AcceptThinRuns);
                if (sim.IsExact) {
                    double r = Math.Log(op.AcceptThinSeenForTests.Last() / (1e-5 * 0.05 * sim.Scale), 2.0);     // (the work frame is the input scaled by a power of two)
                    Assert.True(Math.Abs(r - Math.Round(r)) < 1e-9, sim.Name);
                    Assert.Equal("", Invariance.Difference(op0.Result, Invariance.MappedBack(op.Result, sim)));
                }
                AssertCleanSolid(op.Result);
            }
        }

        [Fact]
        public void ReusedInstance_ResetsTheRuns()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 1);
            Assert.True(op.Compute());
            Assert.Equal(1, op.AcceptThinRuns);
            op.ForceRefusedRunsForTests = 0;
            op.AcceptThinSeenForTests.Clear();
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }

        [Fact]
        public void WithoutSafeRounding_NoLastRun_NoAcceptance()
        {
            MeshMiteredOffset op = Op(Box(), 0.05, 0);
            op.SafeRounding = false;
            Assert.True(op.Compute());
            Assert.Equal(0, op.AcceptThinRuns);
            Assert.All(op.AcceptThinSeenForTests, b => Assert.Equal(0.0, b));
        }
    }
}
