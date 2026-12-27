using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // The volumes of a Minkowski sum come from an enclosure; the reduced fraction is computed when it is read (issue 4338: 31 of 43 seconds for a fraction that nobody read)
    public class ExactMeshMinkowskiVolumeTests
    {
        static DMesh3 Turned(DMesh3 m, double degrees, Similarity s = null)
        {
            Matrix3d turn = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees);
            var r = new DMesh3(m);
            foreach (int v in r.VertexIndices())
                r.SetVertex(v, (s ?? Similarity.Identity).Apply(turn * r.GetVertex(v)));
            return r;
        }

        static DMesh3 Box(double lo, double hi, bool inward = false)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(lo * Vector3d.One, hi * Vector3d.One)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (inward) m.ReverseOrientation();
            return m;
        }

        // (a turned box is no exactly convex tool)
        static DMesh3 Tetrahedron()
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1) })
                m.AppendVertex(0.2 * p);
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 3, 1); m.AppendTriangle(0, 2, 3); m.AppendTriangle(1, 3, 2);
            return m;
        }

        static DMesh3 Hollow()
        {
            DMesh3 m = Box(-3, 3);
            MeshEditor.Append(m, Box(-1.5, 1.5, true));
            return new DMesh3(m, true, MeshComponents.None);
        }

        static ExactMeshMinkowskiSum Sum(double degrees, Similarity s = null)
        {
            var op = new ExactMeshMinkowskiSum(Turned(Hollow(), degrees, s), Turned(Tetrahedron(), degrees, s));
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        static ExactRational Abs(ExactRational r) => r.Sign < 0 ? ExactRational.Create(-r.Num, r.Den) : r;

        static void AssertDoubles(ExactMeshMinkowskiSum op, string name)
        {
            double volume = op.ExactVolume, difference = op.RoundingVolumeDifference, relative = op.RoundingVolumeRelativeDifference;
            ExactRational exact = op.ExactVolumeRational, diff = Abs(op.RoundedVolumeRational - exact);
            Assert.True(exact.Sign > 0, name);
            Assert.True(exact.ToDouble() == volume, name);
            Assert.True(diff.ToDouble() == difference, name);
            Assert.True(ExactRational.Create(diff.Num * exact.Den, diff.Den * exact.Num).ToDouble() == relative, name);
            Assert.True(op.ExactVolumeNumerator == exact.Num && op.ExactVolumeDenominator == exact.Den, name);
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory, MemberData(nameof(Frames))]
        public void TheDoubles_AreThoseOfTheFraction(string frame)
        {
            Similarity s = Similarity.All().Single(x => x.Name == frame);
            foreach (double degrees in new[] { 0, 20, 71.9 })
                AssertDoubles(Sum(degrees, s), frame + " " + degrees);
        }

        [Fact]
        public void Compute_DoesNotReduceTheFraction()
        {
            ExactMeshMinkowskiSum op = Sum(20);
            Assert.False(op.ExactVolumeIsReduced);
            Assert.True(op.ExactVolume > 0 && op.RoundingVolumeDifference > 0);
            Assert.False(op.ExactVolumeIsReduced);
            var read = new BigInteger[8];
            Parallel.For(0, read.Length, i => read[i] = op.ExactVolumeNumerator);
            Assert.True(op.ExactVolumeIsReduced);
            Assert.All(read, n => Assert.Equal(op.ExactVolumeRational.Num, n));
        }

        [Fact]
        public void ASecondCompute_HasItsOwnFraction()
        {
            ExactMeshMinkowskiSum op = Sum(20), other = Sum(71.9);
            BigInteger before = op.ExactVolumeNumerator;
            op.MeshA = other.MeshA; op.MeshB = other.MeshB;
            Assert.True(op.Compute());
            Assert.NotEqual(before, op.ExactVolumeNumerator);
            Assert.Equal(other.ExactVolumeRational, op.ExactVolumeRational);
            Assert.Equal(other.ExactVolume, op.ExactVolume);
        }

        // ResultExactVertices hands out the array that the sum was measured with: a caller who changes it must not change the exact volume
        [Fact]
        public void AChangedResultExactVertices_LeavesTheFraction()
        {
            ExactMeshMinkowskiSum op = Sum(20);
            for (int i = 0; i < op.ResultExactVertices.Length; ++i)
                op.ResultExactVertices[i] = ExactPoint3.FromInteger(0, 0, 0);
            Assert.False(op.ExactVolumeIsReduced);
            Assert.Equal(Sum(20).ExactVolumeRational, op.ExactVolumeRational);
        }

        // a sum of two convex solids knows its fraction at once: it is not measured against the enclosure of the sum before
        [Fact]
        public void AConvexSumAfterAHollowOne_HasItsOwnDifference()
        {
            ExactMeshMinkowskiSum op = Sum(20);
            op.MeshA = Turned(Tetrahedron(), 20);
            op.MeshB = new DMesh3(op.MeshA);
            MeshTransforms.Scale(op.MeshB, 0.5);
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.ExactVolumeIsReduced);        // (the convex path)
            Assert.True(op.RoundingVolumeRelativeDifference < 1e-14);
            AssertDoubles(op, "convex");
        }

        // a refusal clears the result, not what the fraction is computed from
        [Fact]
        public void ARefusedSum_KeepsItsFraction()
        {
            var op = new ExactMeshMinkowskiSum(Turned(Hollow(), 20), Turned(Tetrahedron(), 20)) { LostInTreeForTests = true, JoinConvexPatches = false, StrictRounding = true,
                UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree };
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, op.Status);
            Assert.False(op.ExactVolumeIsReduced);
            Assert.True(op.ExactVolume > 0);
            Assert.Equal(op.ExactVolume, op.ExactVolumeRational.ToDouble());
        }

        // (the largest term has more bits than the enclosure keeps)
        [Fact]
        public void AHugeSum_HasTheDoublesOfItsFraction()
        {
            double scale = Math.Pow(2, 300);
            DMesh3 a = Turned(Hollow(), 20), b = Turned(Tetrahedron(), 20);
            foreach (DMesh3 m in new[] { a, b })
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, scale * m.GetVertex(v));
            var op = new ExactMeshMinkowskiSum(a, b);
            Assert.True(op.Compute(), op.Error);
            AssertDoubles(op, "huge");
        }

        // the second try with one hull per patch hands its volumes over
        [Fact]
        public void TheSecondTry_GivesItsFractionToo()
        {
            var op = new ExactMeshMinkowskiSum(Turned(Hollow(), 20), Turned(Tetrahedron(), 20)) { LostInTreeForTests = true, UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.Counts["single_patch_retry"]);
            AssertDoubles(op, "retry");
        }

        // a coarse enclosure says that it can't tell, or the right doubles
        [Fact]
        public void AnEnclosureOfAnyWidth_IsNeverWrong()
        {
            ExactMeshMinkowskiSum op = Sum(20);
            ExactRational exact = op.ExactVolumeRational, rounded = op.RoundedVolumeRational;
            int told = 0, toldBoth = 0, open = 0;
            for (int bits = 1; bits <= 160; ++bits) {
                ExactMeshMinkowskiSum.VolumeEnclosure e = ExactMeshMinkowskiSum.EncloseVolume(op.PreRoundingTopology, op.ResultExactVertices, bits);
                Assert.True(e.Inexact > 0);
                // (6 V 2^Bits lies in the enclosure)
                BigInteger v = exact.Num * (new BigInteger(6) << e.Bits);
                Assert.True((e.Sum - e.Inexact) * exact.Den <= v && v <= (e.Sum + e.Inexact) * exact.Den, bits.ToString());
                if (e.Volume(out double volume)) {
                    ++told;
                    Assert.True(op.ExactVolume == volume, bits.ToString());
                } else
                    ++open;
                if (e.Differences(rounded, out double difference, out double relative)) {
                    ++toldBoth;
                    Assert.True(op.RoundingVolumeDifference == difference && op.RoundingVolumeRelativeDifference == relative, bits.ToString());
                } else
                    ++open;
            }
            Assert.True(told > 80 && toldBoth > 30 && open > 100, told + " " + toldBoth + " " + open);
        }

        [Fact]
        public void AnEnclosureAroundABorder_CannotTell()
        {
            BigInteger tie = 6 * ((BigInteger.One << 53) + 1);       // (halfway between two doubles)
            var e = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = tie };
            Assert.True(e.Volume(out double v));        // (exact: the tie goes to the even one)
            Assert.Equal(9007199254740992.0, v);
            e.Inexact = 1;
            Assert.False(e.Volume(out _));
            Assert.False(new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = 1, Bits = 2000, Inexact = 1 }.Volume(out _));       // (0 to a tiny number: both ends are 0 as doubles)
            // the exact difference 0 and the enclosure around it
            ExactRational one = ExactRational.FromInteger(BigInteger.One);
            var six = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = 6 };
            Assert.True(six.Differences(one, out double difference, out double relative));
            Assert.True(difference == 0 && relative == 0);
            six = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = new BigInteger(6) << 2000, Bits = 2000, Inexact = 1 };
            Assert.False(six.Differences(one, out _, out _));
            Assert.False(new ExactMeshMinkowskiSum.VolumeEnclosure { Bits = 2000, Inexact = 1 }.Differences(one, out _, out _));      // (perhaps no volume at all: then the relative one is 0)
            // V = 1.5 within 0.3 units of its last place and r = 3: |r - V| is the double 1.5 at both ends, but |r / V - 1| is below 1 at one and above 1 at the other
            six = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = new BigInteger(9) << 60, Bits = 60, Inexact = 460 };
            Assert.True(six.Volume(out v) && v == 1.5);
            Assert.False(six.Differences(ExactRational.FromInteger(3), out difference, out _));
            Assert.Equal(1.5, difference);
            // a negative volume, V = -1.5: |r - V| = 0.5 and |r - V| / |V| = 1/3 for r = -1
            six = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = -(new BigInteger(9) << 200), Bits = 200, Inexact = 1 };
            Assert.True(six.Differences(ExactRational.FromInteger(BigInteger.MinusOne), out difference, out relative));
            Assert.True(difference == 0.5 && relative == 1.0 / 3);
            // r = 1 - 1 / (12 2^2000) lies in the enclosure 1 +- 1 / (6 2^2000), between its middle and its lower end
            BigInteger twelve = new BigInteger(12) << 2000;
            six = new ExactMeshMinkowskiSum.VolumeEnclosure { Sum = new BigInteger(6) << 2000, Bits = 2000, Inexact = 1 };
            Assert.False(six.Differences(ExactRational.Create(twelve - 1, twelve), out _, out _));
            Assert.True(new ExactMeshMinkowskiSum.VolumeEnclosure().Differences(one, out difference, out relative));       // (no volume at all)
            Assert.True(difference == 1 && relative == 0);
        }
    }
}
