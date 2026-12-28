// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3982: a part of an input that is inside out is not in the partition, and the status is Success. ExactMeshPartition.InsideOutVolumes names the input and says how
    /// much is missing.
    /// </summary>
    public class ExactMeshPartitionInsideOutTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1, bool turned = false)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
            if (turned) m.ReverseOrientation();
            return m;
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }

        static ExactMeshPartition Run(PartitionMaterialRule rule, params DMesh3[] inputs)
        {
            var p = new ExactMeshPartition(inputs) { Rule = rule };
            if (rule == PartitionMaterialRule.Custom) p.MaterialOf = w => w.Any(x => x > 0) ? 1 : 0;
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            return p;
        }

        static void AssertVolumes(ExactMeshPartition p, params (int Input, double Volume)[] expected)
        {
            Assert.Equal(expected.Select(e => e.Input), p.InsideOutVolumes.Keys.OrderBy(i => i));
            foreach (var (input, volume) in expected) {
                MaterialVolumeInterval v = p.InsideOutVolumes[input];
                Assert.True(v.Lo <= volume && volume <= v.Hi && v.Hi - v.Lo <= 1e-12 * volume, $"input {input}: {v.Lo} to {v.Hi}, not {volume}");
            }
        }

        public static IEnumerable<object[]> Rules() =>
            new[] { PartitionMaterialRule.ExactOccupancyMask, PartitionMaterialRule.LowestIndexWins, PartitionMaterialRule.HighestIndexWins, PartitionMaterialRule.Custom }.Select(r => new object[] { r });

        [Theory]
        [MemberData(nameof(Rules))]
        public void APartThatIsInsideOut_IsNamedWithItsVolume(PartitionMaterialRule rule)
        {
            DMesh3 one = Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3, turned: true)), two = Box(1, 1, 1, 3, 3, 3);
            ExactMeshPartition p = Run(rule, one, two);
            AssertVolumes(p, (0, 3));
            // it is not in the result
            Assert.All(p.Complex.VertexIndices(), v => Assert.True(p.Complex.GetVertex(v).x <= 3));
            AssertVolumes(Run(rule, two, one), (1, 3));
            AssertVolumes(Run(rule, Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3)), two));
        }

        [Theory]
        [MemberData(nameof(Rules))]
        public void OnlyWhatNoWallOfTheInputTurnsBack_Counts(PartitionMaterialRule rule)
        {
            DMesh3 other = Box(-3, -3, -3, -1, -1, -1);
            // a hollow is no fault; where it sticks out of its solid it is one
            AssertVolumes(Run(rule, Join(Box(0, 0, 0, 4, 4, 4), Box(1, 1, 1, 2, 2, 2, turned: true)), other));
            AssertVolumes(Run(rule, Join(Box(0, 0, 0, 4, 4, 4), Box(3, 1, 1, 6, 2, 2, turned: true)), other), (0, 2));
            // two of them that overlap: the volume of both together
            AssertVolumes(Run(rule, other, Join(Box(0, 0, 0, 2, 2, 2, turned: true), Box(1, 1, 1, 3, 3, 3, turned: true), Box(7, 7, 7, 8, 8, 8))), (1, 15));
            // each input by itself: another solid at the same place turns nothing back
            AssertVolumes(Run(rule, Box(0, 0, 0, 2, 2, 2, turned: true), Box(0, 0, 0, 2, 2, 2), Box(1, 0, 0, 2, 1, 1, turned: true)), (0, 8), (2, 1));
            // here the walls are those of the first solid, with the region behind them
            AssertVolumes(Run(rule, Box(0, 0, 0, 2, 2, 2), Box(0, 0, 0, 2, 2, 2, turned: true)), (1, 8));
            // in one input the two cancel out: nothing is left to name
            AssertVolumes(Run(rule, Join(Box(0, 0, 0, 2, 2, 2), Box(0, 0, 0, 2, 2, 2, turned: true)), other));
        }

        [Fact]
        public void WithoutAnythingElse_TheVolumeIsStillThere()
        {
            // (the result is empty)
            var p = new ExactMeshPartition(new[] { Box(0, 0, 0, 2, 2, 2, turned: true) });
            Assert.True(p.Compute());
            Assert.Empty(p.MaterialIds);
            AssertVolumes(p, (0, 8));
        }

        [Fact]
        public void ARepairBefore_TurnsThePart()
        {
            // (what the guide says)
            var repair = new gs.MeshRobustRepair(Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3, turned: true)));
            Assert.True(repair.Apply());
            ExactMeshPartition p = Run(PartitionMaterialRule.LowestIndexWins, repair.Mesh, Box(1, 1, 1, 3, 3, 3));
            Assert.Empty(p.InsideOutVolumes);
            Assert.Equal(11, p.ExactMaterialVolumes[1].Mid, 9);
        }

        [Fact]
        public void WithByNesting_ATurnedPartIsTurned_AndNotNamed()
        {
            var p = new ExactMeshPartition(new[] { Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3, turned: true)) }) { Orientation = ExactMeshBoolean.OrientationModes.ByNesting };
            Assert.True(p.Compute(), p.Error);
            Assert.Empty(p.InsideOutVolumes);
            Assert.Equal(11, p.ExactMaterialVolumes.Values.Sum(v => (v.Lo + v.Hi) / 2), 12);
        }

        [Fact]
        public void EveryCompute_StartsAnew()
        {
            DMesh3 one = Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3, turned: true));
            var p = new ExactMeshPartition(new[] { one, Box(1, 1, 1, 3, 3, 3) });
            Assert.True(p.Compute());
            MaterialVolumeInterval first = p.InsideOutVolumes[0];
            Dictionary<int, MaterialVolumeInterval> kept = p.InsideOutVolumes;
            Assert.True(p.Compute());
            Assert.Equal((first.Lo, first.Hi), (p.InsideOutVolumes[0].Lo, p.InsideOutVolumes[0].Hi));
            var both = new DMesh3(one);
            one.Copy(Box(0, 0, 0, 2, 2, 2));
            Assert.True(p.Compute());
            Assert.Empty(p.InsideOutVolumes);
            // (what the caller kept stays as it was)
            Assert.Equal(first.Lo, Assert.Single(kept).Value.Lo);
            one.Copy(both);
            Assert.True(p.Compute());
            one.RemoveTriangle(one.TriangleCount - 1);
            Assert.False(p.Compute());
            Assert.Empty(p.InsideOutVolumes);
        }

        [Fact]
        public void ARefusedResult_NamesNothing()
        {
            // two turned boxes with faces in one plane up to the last digit (ExactMeshPartitionFlatLayerTests): not clean without the last steps
            DMesh3[] boxes = ExactMeshPartitionFlatLayerTests.Boxes(new[] { -3, 3, -3, 2, -4, -3, -5, 0, 3, 1, -1, -3, -2, 3, 1, 2 });
            boxes[0] = Join(boxes[0], Box(20, 0, 0, 21, 1, 3, turned: true));
            var p = new ExactMeshPartition(boxes) { StrictRounding = true, EnableCoupledEscalation = false, AbsorbThinCells = false };
            Assert.False(p.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, p.Status);
            Assert.Empty(p.InsideOutVolumes);
            p.StrictRounding = false;
            Assert.True(p.Compute());
            AssertVolumes(p, (0, 3));
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void TheSameInEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3[] At(Similarity s)
            {
                DMesh3[] inputs = { Join(Box(0, 0, 0, 2, 2, 2), Box(5, 0, 0, 6, 1, 3, turned: true)), Join(Box(1, 1, 1, 3, 3, 3), Box(2, 1.5, 1.5, 4, 2, 2, turned: true)) };
                if (s != null)
                    foreach (DMesh3 m in inputs) foreach (int v in m.VertexIndices()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                return inputs;
            }
            ExactMeshPartition p = Run(PartitionMaterialRule.LowestIndexWins, At(sim)), plain = Run(PartitionMaterialRule.LowestIndexWins, At(null));
            AssertVolumes(plain, (0, 3), (1, 0.25));
            Assert.Equal(new[] { 0, 1 }, p.InsideOutVolumes.Keys.OrderBy(i => i));
            double cube = sim.Scale * sim.Scale * sim.Scale;
            foreach (int i in new[] { 0, 1 }) {
                MaterialVolumeInterval v = p.InsideOutVolumes[i], w = plain.InsideOutVolumes[i];
                if (sim.IsExact) Assert.Equal((w.Lo * cube, w.Hi * cube), (v.Lo, v.Hi));
                else Assert.Equal(1, v.Lo / (w.Lo * cube), 6);
            }
        }
    }
}
