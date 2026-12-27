using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ExactMeshMinkowskiSum: rounding can bring two corners of the sum to one position. The union calls that clean, the sum does not, so a sum that was clean was refused
    /// when both operands were turned. A second repair moves such corners apart.
    /// </summary>
    public class ExactMeshMinkowskiSumCleanTests
    {
        static readonly Vector3d Axis = new Vector3d(1, 2, 3).Normalized;

        static DMesh3 Octahedron(double r)
        {
            var m = new DMesh3();
            foreach (Vector3d d in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) {
                m.AppendVertex(r * d);
                m.AppendVertex(-r * d);
            }
            foreach (int x in new[] { 0, 1 })
                foreach (int y in new[] { 2, 3 })
                    foreach (int z in new[] { 4, 5 })
                        m.AppendTriangle((x + y + z) % 2 == 0 ? new Index3i(x, y, z) : new Index3i(x, z, y));
            return m;
        }

        // an octahedron with one half its size cut out of it
        static DMesh3 Hollow()
        {
            DMesh3 m = Octahedron(3), inner = Octahedron(1.5);
            inner.ReverseOrientation();
            MeshEditor.Append(m, inner);
            return m;
        }

        static DMesh3 Tetrahedron(double s)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(1, 1, 1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(-1, -1, 1) })
                m.AppendVertex(s * v);
            foreach (Index3i t in new[] { new Index3i(0, 1, 2), new Index3i(0, 3, 1), new Index3i(0, 2, 3), new Index3i(1, 3, 2) })
                m.AppendTriangle(t);
            return m;
        }

        static DMesh3 Moved(DMesh3 mesh, double degrees, Similarity s = null)
        {
            var m = new DMesh3(mesh);
            Quaterniond q = Quaterniond.AxisAngleD(Axis, degrees);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, (s ?? Similarity.Identity).Apply(q * m.GetVertex(v)));
            return m;
        }

        static ExactMeshMinkowskiSum Sum(double tool, double degrees, bool strict, Similarity s = null) =>
            new ExactMeshMinkowskiSum(Moved(Hollow(), degrees, s), Moved(Tetrahedron(tool), degrees, s)) { StrictRounding = strict };

        static void AssertClean(ExactMeshMinkowskiSum op)
        {
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, true));
            Assert.Equal(op.Result.VertexCount, op.Result.Vertices().Distinct().Count());       // no two corners at one position: it touches itself nowhere
            // (uniting in steps can leave cavities below 1e-6 of the volume where the rounding of a step opens a gap)
            Assert.Equal(2, MeshConnectedComponents.Separate(op.Result).Count(c => Math.Abs(MeshMeasurements.VolumeArea(c, c.TriangleIndices(), c.GetVertex).x) > 1e-5 * op.ExactVolume));
            Assert.InRange(op.RoundedVolume / op.ExactVolume, 1 - 1e-4, 1 + 1e-4);
            Assert.InRange(op.MaxRoundingDrift, 0, 1e-5 * op.Result.CachedBounds.DiagonalLength * 1.001);
        }

        [Theory]
        [InlineData(0.22, 5, true)]       // two corners at one position
        [InlineData(0.22, 25, true)]
        [InlineData(0.22, 71.9, true)]
        [InlineData(0.22, 71.9, false)]
        [InlineData(0.22, 330, true)]     // the second repair needs the conflict search
        [InlineData(0.22, 10, true)]      // these need the cure for what is left (seconds: only where nothing else helps)
        [InlineData(0.22, 250, true)]
        [InlineData(0.22, 250, false)]
        [InlineData(0.25, 160, true)]
        [InlineData(0.25, 160, false)]
        public void TurnedOperands_GiveACleanSumToo(double tool, double degrees, bool strict)
        {
            ExactMeshMinkowskiSum asGiven = Sum(tool, 0, true), turned = Sum(tool, degrees, strict);
            AssertClean(asGiven);
            AssertClean(turned);
            if (tool == 0.22 && degrees == 250 && !strict)
                Assert.InRange(turned.MaxRoundingDrift, 1e-6, 1e-3);        // (the drift of the cure counts: the repairs alone move 1e-8)
            Assert.Equal(1, turned.RoundedVolume / asGiven.RoundedVolume, 4);
            Assert.False(turned.Counts.ContainsKey("single_patch_retry"));
            Assert.Equal(tool == 0.25 || degrees == 10 || degrees == 250, turned.Counts.ContainsKey("leftover_cure"));
        }

        // the two repairs share one bound, and the drift reported is that of both
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheSecondRepair_StaysWithinWhatTheFirstLeftOfTheBound(bool strict)
        {
            ExactMeshMinkowskiSum op = Sum(0.22, 10, strict);
            op.RoundingMaxDisplacement = 2e-5;
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.RoundingClean);
            MeshRoundingRepair first = op.RepairsForTests[0], second = op.RepairsForTests[1];
            Assert.True(first.MaxDrift > 0 && second.MaxDrift > 0, first.MaxDrift + " " + second.MaxDrift);
            Assert.Equal(2e-5 * (1 - first.MaxDrift / first.MaxLength), second.MaxDisplacement, 15);
            Assert.Equal(first.MaxDrift + second.MaxDrift, op.MaxRoundingDrift);
            Assert.InRange(op.MaxRoundingDrift, 0, first.MaxLength * (1 + 1e-9));
            foreach (MeshRoundingRepair r in op.RepairsForTests)
                Assert.Equal(strict ? 0 : 256, r.UlpFactor);
        }

        // the union of some pieces was not clean, and the sum was refused, although the union with the rest cures it
        [Theory]
        [InlineData(0.22, 355)]
        [InlineData(0.25, 90)]
        [InlineData(0.25, 250)]
        public void StrictRounding_JudgesTheSum_NotTheStepsBeforeIt(double tool, double degrees)
        {
            foreach (bool strict in new[] { false, true }) {
                ExactMeshMinkowskiSum op = Sum(tool, degrees, strict);
                op.UnionMode = ExactMeshMinkowskiSum.UnionModes.HierarchicalTree;
                AssertClean(op);
            }
        }

        // a step before the last can lose a part: the end looks clean then
        [Fact]
        public void APartLostOnTheWay_IsNotClean()
        {
            ExactMeshMinkowskiSum op = Sum(0.22, 0, true);
            op.LostInTreeForTests = true;
            op.JoinConvexPatches = false;       // (no second try)
            Assert.False(op.Compute());
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, op.Status);
            op.StrictRounding = false;
            Assert.True(op.Compute());
            Assert.False(op.RoundingClean);
            op.JoinConvexPatches = true;
            AssertClean(op);
            Assert.Equal(1, op.Counts["single_patch_retry"]);
        }

        // a hollow that is a hair larger than the tool leaves a tiny hollow in the sum. Where the last union loses it, the mesh looks clean, but the sum lacks a part
        [Theory]
        [InlineData(false, ExactMeshMinkowskiSum.UnionModes.SingleArrangement)]
        [InlineData(true, ExactMeshMinkowskiSum.UnionModes.SingleArrangement)]
        [InlineData(false, ExactMeshMinkowskiSum.UnionModes.HierarchicalTree)]      // (lost in a union on the way)
        [InlineData(true, ExactMeshMinkowskiSum.UnionModes.HierarchicalTree)]
        public void ALostPart_IsNotClean(bool strict, ExactMeshMinkowskiSum.UnionModes mode)
        {
            DMesh3 solid = Octahedron(4), hollow = Tetrahedron(-0.5 * (1 + 1e-5));      // (mirrored, so it faces inward already)
            MeshEditor.Append(solid, hollow);
            var op = new ExactMeshMinkowskiSum(solid, Tetrahedron(0.5)) { StrictRounding = strict, UnionMode = mode };
            Assert.Equal(!strict, op.Compute());
            Assert.False(op.RoundingClean);
            if (strict)
                Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.RoundingNotClean, op.Status);
        }

        [Fact]
        public void WithoutSafeRounding_NothingIsRepaired()
        {
            ExactMeshMinkowskiSum op = Sum(0.22, 71.9, false);
            op.SafeRounding = false;
            Assert.True(op.Compute());
            Assert.False(op.RoundingClean);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(op.Result, true));
            Assert.Equal(0, op.MaxRoundingDrift);
        }

        [Fact]
        public void EveryFrame_IsClean_AndScalesByPowersOfTwoGiveTheSameBits()
        {
            foreach (double degrees in new[] { 71.9, 10.0 }) {
                ExactMeshMinkowskiSum plain = Sum(0.22, degrees, true);
                AssertClean(plain);
                Assert.Equal(1, plain.Counts[degrees == 10.0 ? "leftover_cure" : "contacts_separated"]);
                foreach (Similarity s in Similarity.All()) {
                    ExactMeshMinkowskiSum op = Sum(0.22, degrees, true, s);
                    AssertClean(op);
                    Assert.Equal(1, op.RoundedVolume / (plain.RoundedVolume * Math.Pow(s.Scale, 3)), 4);
                    if (s.IsExact) {
                        DMesh3 scaled = new DMesh3(plain.Result);
                        MeshTransforms.Scale(scaled, s.Scale);
                        Assert.Equal("", Invariance.Difference(scaled, op.Result));
                    }
                }
            }
        }

        [Fact]
        public void TheSameTwice_AndInSerial()
        {
            ExactMeshMinkowskiSum op = Sum(0.22, 71.9, false);
            AssertClean(op);
            DMesh3 first = op.Result;
            AssertClean(op);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            bool before = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                AssertClean(op);
            } finally {
                gParallel.SerialOnThisThread = before;
            }
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }
    }
}
