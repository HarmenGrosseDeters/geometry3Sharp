// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #4397: a slit thinner than the last digit that the rounding closes, so that a material touches itself along a side where the exact one does not. No vertex shows
    /// it. The result was called clean; the last step now takes the two walls apart, and if it cannot, the result stays as it was.
    /// </summary>
    public class ExactMeshPartitionSideContactTests
    {
        // boxes as in ExactMeshPartitionFlatLayerTests: the rotation, then min and max of each
        static readonly int[] ThreeBoxes = { 0, -2, -2, -2, -3, 3, 0, 5, 5, 4, 1, 3, -4, 5, 4, 2, -3, -2, -3, 2, 3, 4 };
        static readonly int[] FourBoxes = { 2, 2, 3, 0, -1, 2, -1, 0, 3, 2, 2, 2, 0, 5, 4, 3, -4, 2, 3, 5, 4, 4, 0, 1, -3, 4, 4, 2 };
        static readonly int[] TwoBoxes = { -4, -1, -2, 3, -3, -4, 3, 3, 5, 5, -3, -3, 0, 4, 0, 3 };
        // the steps that draw places together leave a contact there, and all steps together do not end clean
        static readonly int[] Left = { 2, 1, -1, 2, -2, -2, 0, -1, 6, 7, 3, 5, -5, 7, 6, 0, -2, -3, 0, 3, 7, 5, -3, 4, -6, -1, 5, -1, 1, 4, -1, 6, 7, 5 };

        // the parts in an odd number of the boxes
        static int Odd(int[] number) => number.Count(n => n > 0) % 2;

        static ExactMeshPartition Compute(DMesh3[] inputs, bool without = false, bool mayBeMarked = false)
        {
            var p = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.Custom, MaterialOf = Odd, TrackFaceProvenance = true, WithoutTinySpotsForTest = without
            };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean || mayBeMarked);
            return p;
        }

        // the length of the sides that a material has more than twice, and the exact one does not
        static double Made(ExactMeshPartition p, DMesh3[] inputs, double scale = 1)
        {
            var exact = new ExactMeshPartition(inputs) { Rule = p.Rule, MaterialOf = p.MaterialOf, SafeRounding = false, AbsorbThinCells = false };
            Assert.True(exact.Compute(), exact.Error);
            Dictionary<int, HashSet<(Vector3d, Vector3d)>> there = ExactMeshPartitionFlatLayerTests.Contacts(exact);
            double length = 0;
            foreach (var of in ExactMeshPartitionFlatLayerTests.Contacts(p))
                foreach (var (a, b) in of.Value)
                    if (!there.TryGetValue(of.Key, out var sides) || !sides.Any(s => Math.Min(s.Item1.Distance(a) + s.Item2.Distance(b), s.Item1.Distance(b) + s.Item2.Distance(a)) < 1e-3 * scale))
                        length += a.Distance(b);
            return length / scale;
        }

        static void AssertRight(ExactMeshPartition p)
        {
            double size = p.Complex.CachedBounds.DiagonalLength;
            Assert.Equal(p.ExactMaterialVolumes.Keys.OrderBy(m => m), p.MaterialIds.OrderBy(m => m));
            foreach (int m in p.MaterialIds) {
                DMesh3 mesh = p.ExtractMaterial(m);
                Assert.True(mesh.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: false));
                Vector2d volumeArea = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);
                double exact = 0.5 * (p.ExactMaterialVolumes[m].Lo + p.ExactMaterialVolumes[m].Hi);
                Assert.True(Math.Abs(volumeArea.x - exact) <= 1e-5 * size * volumeArea.y, $"material {m}: {volumeArea.x}, not {exact}");
            }
        }

        [Theory]
        [InlineData(3)]
        [InlineData(4)]
        public void AContactInACleanRounding_IsTakenApart(int boxes)
        {
            DMesh3[] inputs = ExactMeshPartitionFlatLayerTests.Boxes(boxes == 3 ? ThreeBoxes : FourBoxes);
            ExactMeshPartition before = Compute(inputs, without: true), p = Compute(inputs);
            // the rounding alone is clean, but for this contact
            Assert.True(Made(before, inputs) > 0.1);
            Assert.False(p.PhaseMilliseconds.ContainsKey("coupled_escalation"));
            Assert.True(p.Counts["partition_spot_steps"] > 0);
            Assert.Equal(0, Made(p, inputs));
            AssertRight(p);
            // a second Compute
            ExactMeshPartition twice = Compute(inputs);
            Assert.True(twice.Compute() && twice.RoundingClean);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(p, twice, "twice");
        }

        // two boxes with faces in one plane: their parts meet along a line there, and no step within the bound parts them
        [Fact]
        public void AContactThatNoStepTakesApart_LeavesTheResult()
        {
            DMesh3[] inputs = ExactMeshPartitionFlatLayerTests.Boxes(TwoBoxes);
            ExactMeshPartition before = Compute(inputs, without: true), p = Compute(inputs);
            Assert.True(p.PhaseMilliseconds.ContainsKey("tiny_spots"));
            Assert.True(Made(p, inputs) > 1);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(before, p, "two boxes");
            Assert.Equal(before.ResultProvenance, p.ResultProvenance);
            AssertRight(p);
        }

        // two materials that touch each other along a side are no contact of a material with itself: nothing is tried
        [Fact]
        public void AContactOfTwoMaterials_IsLeft()
        {
            var p = new ExactMeshPartition(ExactMeshPartitionFlatLayerTests.Boxes(TwoBoxes)) {
                Rule = PartitionMaterialRule.Custom, MaterialOf = n => n[0] > 0 ? (n[1] > 0 ? 0 : 1) : (n[1] > 0 ? 2 : 0)
            };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            Assert.False(p.PhaseMilliseconds.ContainsKey("tiny_spots"));
        }

        [Fact]
        public void AContactThatTheFirstStepsLeave_DoesNotMarkTheResult()
        {
            DMesh3[] inputs = ExactMeshPartitionFlatLayerTests.Boxes(Left);
            ExactMeshPartition Run(bool withoutMore)
            {
                var q = new ExactMeshPartition(inputs) {
                    Rule = PartitionMaterialRule.ExactOccupancyMask, TrackFaceProvenance = true, WithoutMoreStepsForTest = withoutMore
                };
                Assert.True(q.Compute(), q.Error);
                Assert.True(q.RoundingClean);
                return q;
            }
            ExactMeshPartition first = Run(true), p = Run(false);
            Assert.True(Made(p, inputs) > 0);
            AssertRight(p);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(first, p, "the first steps");
            Assert.Equal(first.ResultProvenance, p.ResultProvenance);
            foreach (string count in new[] { "partition_spot_steps", "partition_filled_pieces", "partition_touching_cavities" })
                Assert.Equal(first.Counts[count], p.Counts[count]);
        }

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void InEveryFrame(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            foreach (int[] scene in new[] { ThreeBoxes, FourBoxes, TwoBoxes }) {
                DMesh3[] inputs = ExactMeshPartitionFlatLayerTests.Boxes(scene, sim);
                // (with other rounded corners it is a new scene, which can be marked; but the step for the contact never marks one)
                ExactMeshPartition p = Compute(inputs, mayBeMarked: !sim.IsExact);
                if (p.RoundingClean) AssertRight(p);
                else Assert.False(Compute(inputs, without: true, mayBeMarked: true).RoundingClean);
                if (sim.IsExact)
                    ExactMeshPartitionCavityGateTests.AssertBitIdentical(Compute(ExactMeshPartitionFlatLayerTests.Boxes(scene)), p, frame, sim.Scale);
            }
        }

        // the absorption of a touching hollow elsewhere is given up: the clean result from before it gets the last step as well
        [Fact]
        public void AfterAnAbsorptionThatIsGivenUp()
        {
            DMesh3[] hollow = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382), inputs = hollow.Concat(ExactMeshPartitionFlatLayerTests.Boxes(FourBoxes)).ToArray();
            int Rule(int[] number)
            {
                for (int i = hollow.Length - 1; i >= 0; --i) if (number[i] > 0) return i + 1;
                return Odd(number.Skip(hollow.Length).ToArray()) * (hollow.Length + 1);
            }
            ExactMeshPartition Run(bool absorb)
            {
                var p = new ExactMeshPartition(inputs) {
                    Rule = PartitionMaterialRule.Custom, MaterialOf = Rule, AbsorbThinCells = absorb, ForceNotCleanAfterTouchingAbsorptionForTest = true
                };
                Assert.True(p.Compute(), p.Error);
                Assert.True(p.RoundingClean);
                Assert.Empty(p.AbsorbedCells);
                Assert.True(p.Counts["partition_spot_steps"] > 0);
                Assert.Equal(0, Made(p, inputs));
                return p;
            }
            ExactMeshPartition given = Run(true);
            Assert.Equal(1, given.Counts["partition_touching_absorption_fallbacks"]);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(Run(false), given, "without absorption");
        }
    }
}
