// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2203: a cavity of a material that the exact partition nests correctly, but that ExtractMaterial cannot give as a clean
    /// mesh: it touches its encloser (a shared vertex, split by the extraction), or it is thinner than the ulp of its
    /// coordinates, so NotCleanReason's floating-point nesting test calls it inside out. The partition used to return it with
    /// RoundingClean == true. Now such a cavity is treated as an inverted shell: thin-cell absorption fills it, or the result
    /// is not RoundingClean (RoundingNotClean under StrictRounding).
    /// The scenes are the "grazing tet" scenes of the #2204 nightly (MetamorphicNewOpsTests.MakePartitionScene, kind 2): a
    /// tet a few ulps high on the plane between two stacked boxes, rotated and moved to UTM coordinates, so the rounding of
    /// the input puts the tet inside the lower box. Seed 1001886: all four tet vertices strictly inside (an enclosed void
    /// about 0.02 ulp thick); seed 1001382: the apex exactly on the box's top face (a void that touches it).
    /// </summary>
    public class ExactMeshPartitionCavityGateTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = 2 }.Generate().MakeDMesh();
        }

        // the scene generator of the #2204 nightly, kind 2 ("grazing tet"), for a seed with seed % 8 >= 4 (rotated) and seed % 3 == 0 (UTM)
        internal static DMesh3[] GrazingTetScene(int seed)
        {
            var rng = new Random(seed * 4813 + 29);
            Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() + 0.2).Normalized;
            Quaterniond q = Quaterniond.AxisAngleD(axis, 10.0 + 70.0 * rng.NextDouble());
            Vector3d shift = new Vector3d(632117.25, 5712043.5, 113.75);
            double height = (4 + rng.Next(40)) * Math.Pow(2, -51);      // k ulps of 2.0
            var bot = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1));
            var top = Box(new Vector3d(0, 0, 1), new Vector3d(2, 2, 2));
            var tet = new DMesh3();
            int a = tet.AppendVertex(new Vector3d(0.2, 0.2, 1.0)), b = tet.AppendVertex(new Vector3d(1.8, 0.2, 1.0)), c = tet.AppendVertex(new Vector3d(1.0, 1.8, 1.0));
            int d = tet.AppendVertex(new Vector3d(0.5, 0.5, 1.0 + height));
            tet.AppendTriangle(a, c, b); tet.AppendTriangle(a, b, d); tet.AppendTriangle(b, c, d); tet.AppendTriangle(c, a, d);
            var inputs = new[] { bot, tet, top };
            foreach (var m in inputs) {
                MeshTransforms.Rotate(m, Vector3d.Zero, q);
                MeshTransforms.Translate(m, shift);
            }
            return inputs;
        }

        static ExactMeshPartition Run(DMesh3[] inputs, bool absorb, bool strict, bool singleShard = false)
        {
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, SafeRounding = true, AbsorbThinCells = absorb, StrictRounding = strict,
                ArrangementSingleShard = singleShard
            };
            p.Compute();
            return p;
        }

        static void AssertEveryMaterialClean(ExactMeshPartition p, string label)
        {
            Assert.True(p.MaterialIds.Length > 0, label);
            foreach (int m in p.MaterialIds) {
                DMesh3 mat = p.ExtractMaterial(m);
                Assert.True(mat.IsClosed(), $"{label}: material {m} not closed");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true));
                foreach (int v in mat.VertexIndices())
                    Assert.True(mat.GetVertex(v).IsFinite, $"{label}: material {m} has a non-finite vertex");
            }
        }

        static void AssertBitIdentical(ExactMeshPartition a, ExactMeshPartition b, string label, double scaleAtoB = 1.0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.RoundingClean, b.RoundingClean);
            Assert.Equal(a.MaterialIds, b.MaterialIds);
            Assert.Equal(a.AbsorbedCells.Count, b.AbsorbedCells.Count);
            Assert.Equal(a.Complex == null, b.Complex == null);
            if (a.Complex == null)
                return;
            Assert.Equal(a.Complex.VertexCount, b.Complex.VertexCount);
            Assert.Equal(a.Complex.TriangleCount, b.Complex.TriangleCount);
            for (int v = 0; v < a.Complex.MaxVertexID; ++v) {
                if (!a.Complex.IsVertex(v)) continue;
                Assert.True(b.Complex.IsVertex(v), $"{label}: vertex {v} missing");
                Vector3d pa = a.Complex.GetVertex(v), pb = b.Complex.GetVertex(v) * (1.0 / scaleAtoB);
                Assert.True(pa.x.Equals(pb.x) && pa.y.Equals(pb.y) && pa.z.Equals(pb.z), $"{label}: vertex {v} {pa} vs {pb}");
            }
            for (int t = 0; t < a.Complex.MaxTriangleID; ++t) {
                if (!a.Complex.IsTriangle(t)) continue;
                Assert.True(b.Complex.IsTriangle(t), $"{label}: triangle {t} missing");
                Assert.Equal(a.Complex.GetTriangle(t), b.Complex.GetTriangle(t));
                Assert.Equal(a.InterfaceMaterials[t], b.InterfaceMaterials[t]);
            }
        }

        [Theory]
        [InlineData(1001886)]       // enclosed void, 0.02 ulp thick: "inside-out components" before
        [InlineData(1001382)]       // void touching the box's top face at the tet's apex: "self-intersections" before
        public void GrazingTet_WithoutAbsorption_IsNotRoundingClean(int seed)
        {
            DMesh3[] inputs = GrazingTetScene(seed);

            ExactMeshPartition strict = Run(inputs, absorb: false, strict: true);
            Assert.Equal(PartitionStatus.RoundingNotClean, strict.Status);
            Assert.Contains("cavities that touch their material or that its clean check cannot nest", strict.Error);

            // without StrictRounding the result is returned, but not called clean, and its material 1 is the one the clean check rejects
            ExactMeshPartition lenient = Run(inputs, absorb: false, strict: false);
            Assert.Equal(PartitionStatus.Success, lenient.Status);
            Assert.False(lenient.RoundingClean);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(lenient.ExtractMaterial(1), checkSelfIntersections: true));
        }

        [Theory]
        [InlineData(1001886)]
        [InlineData(1001382)]
        public void GrazingTet_WithAbsorption_FillsTheVoid_AndEveryMaterialIsClean(int seed)
        {
            DMesh3[] inputs = GrazingTetScene(seed);
            ExactMeshPartition p = Run(inputs, absorb: true, strict: true);
            Assert.Equal(PartitionStatus.Success, p.Status);
            Assert.True(p.RoundingClean);
            Assert.Single(p.AbsorbedCells);
            // the tet's cell went to the box around it: material 2 is gone, and the exact volumes say so
            Assert.Equal(new[] { 1, 3 }, p.MaterialIds);
            Assert.False(p.ExactMaterialVolumes.ContainsKey(2));
            // material 1 now holds the void: its exact volume is the box's without the void plus the tet's, within the intervals
            ExactMeshPartition before = Run(inputs, absorb: false, strict: false);
            MaterialVolumeInterval box = before.ExactMaterialVolumes[1], tetVol = before.ExactMaterialVolumes[2], after = p.ExactMaterialVolumes[1];
            Assert.True(tetVol.Lo > 0);
            Assert.True(after.Lo <= box.Hi + tetVol.Hi && box.Lo + tetVol.Lo <= after.Hi,
                $"{after.Lo:R} .. {after.Hi:R} vs {box.Lo + tetVol.Lo:R} .. {box.Hi + tetVol.Hi:R}");
            Assert.True(after.Lo > box.Hi, "the absorbed cell's volume is added");
            AssertEveryMaterialClean(p, $"seed {seed}");
        }

        [Fact]
        public void GrazingTet_AsAVoid_IsAbsorbedIntoTheBox()
        {
            // the same scene with the tet as void (Custom rule): the sub-ulp cavity of material 1 is empty, and absorption fills
            // it with material 1 (the void's cell is a candidate too)
            DMesh3[] inputs = GrazingTetScene(1001886);
            Func<int[], int> rule = w => w[1] > 0 ? 0 : w[2] > 0 ? 3 : w[0] > 0 ? 1 : 0;
            foreach (bool absorb in new[] { false, true }) {
                var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                    Rule = PartitionMaterialRule.Custom, MaterialOf = rule, SafeRounding = true, AbsorbThinCells = absorb, StrictRounding = true
                };
                p.Compute();
                if (!absorb) {
                    Assert.Equal(PartitionStatus.RoundingNotClean, p.Status);
                    continue;
                }
                Assert.Equal(PartitionStatus.Success, p.Status);
                Assert.True(p.RoundingClean);
                Assert.Single(p.AbsorbedCells);
                Assert.Equal(new[] { 1, 3 }, p.MaterialIds);
                Assert.Single(MeshConnectedComponents.Separate(p.ExtractMaterial(1)));
                AssertEveryMaterialClean(p, "void tet");
            }
        }

        [Fact]
        public void ThickCavity_IsNotTouched()
        {
            // a box with a box-shaped hole well inside it, and the hole's filler: a cavity the clean check nests, so no absorption,
            // RoundingClean, and the outer material keeps its cavity
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var inner = Box(new Vector3d(1, 1, 1), new Vector3d(2, 3, 2.5));
            ExactMeshPartition p = Run(new[] { outer, inner }, absorb: true, strict: true);
            Assert.Equal(PartitionStatus.Success, p.Status);
            Assert.True(p.RoundingClean);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(new[] { 1, 2 }, p.MaterialIds);
            Assert.Equal(2, MeshConnectedComponents.Separate(p.ExtractMaterial(1)).Count());
            AssertEveryMaterialClean(p, "thick cavity");
        }

        [Fact]
        public void TouchingCavity_OfThickness_IsNotRoundingCleanWithoutAbsorption()
        {
            // a void that touches its box at one vertex without being thin: the extraction splits that vertex, so the gate
            // refuses it; the cell is far thicker than 4 ulps, so absorption leaves it, and the result stays not clean
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var tet = new DMesh3();
            int a = tet.AppendVertex(new Vector3d(1, 1, 1)), b = tet.AppendVertex(new Vector3d(3, 1, 1)), c = tet.AppendVertex(new Vector3d(2, 3, 1));
            int d = tet.AppendVertex(new Vector3d(2, 2, 4));     // the apex on the box's top face
            tet.AppendTriangle(a, c, b); tet.AppendTriangle(a, b, d); tet.AppendTriangle(b, c, d); tet.AppendTriangle(c, a, d);
            ExactMeshPartition p = Run(new[] { outer, tet }, absorb: true, strict: true);
            Assert.Equal(PartitionStatus.RoundingNotClean, p.Status);
            Assert.Contains("cavities that touch their material", p.Error);
            // the touching stays whatever the rounding does: the coupled escalation, which cannot help, does not start
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
            Assert.False(p.PhaseMilliseconds.ContainsKey("coupled_escalation"));
            Assert.False(p.Counts.ContainsKey("partition_coupled_escalations"));
        }

        [Fact]
        public void CavityInAShellThatTouchesItselfAlongAnEdge_IsRefusedNotCalledClean()
        {
            // material 1: boxes A and B that touch along an edge (x = 2, y = 2), joined by a slab C on top, so one shell whose own
            // surface meets itself at that edge (a pinch inside one shell, #2205), with a thick cavity in A filled by material 2.
            // The cavity cannot be judged on a 2-manifold copy of that shell, so it is refused rather than called clean (a
            // splitting of the edge as in ExtractMaterial is a follow-up under #2205)
            var a = Box(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2));
            var b = Box(new Vector3d(2, 2, 0), new Vector3d(4, 4, 2));
            var c = Box(new Vector3d(0, 0, 2), new Vector3d(4, 4, 3));
            var d = Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5));
            var p = new ExactMeshPartition(new[] { a, b, c, d }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[3] > 0 ? 2 : (w[0] > 0 || w[1] > 0 || w[2] > 0) ? 1 : 0,
                SafeRounding = true, AbsorbThinCells = true, StrictRounding = false
            };
            Assert.True(p.Compute(), p.Error);
            Assert.False(p.RoundingClean);
            // (the reason is the extraction: material 1 is not clean by NotCleanReason, the contact along the edge)
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(1), checkSelfIntersections: true));
        }

        [Fact]
        public void TouchingIsland_InACavity_IsLeftToThePinchDecision()
        {
            // material 1: a box with an empty box-shaped cavity (void) and, inside it, a tet island of material 1 whose apex
            // touches the cavity's top wall. The island is a positive nested shell, a pinch contact of #2205 (whose decision is
            // the owner's), not a cavity: the gate leaves it, and the result stays RoundingClean. (With the cavity filled by a
            // material, the island would be a touching cavity of that material, which the gate refuses: see
            // TouchingCavity_OfThickness_IsNotRoundingCleanWithoutAbsorption.)
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(6, 6, 6));
            var middle = Box(new Vector3d(1, 1, 1), new Vector3d(5, 5, 5));
            var tet = new DMesh3();
            int a = tet.AppendVertex(new Vector3d(2, 2, 2)), b = tet.AppendVertex(new Vector3d(4, 2, 2)), c = tet.AppendVertex(new Vector3d(3, 4, 2));
            int d = tet.AppendVertex(new Vector3d(3, 3, 5));     // the apex on the cavity's top wall
            tet.AppendTriangle(a, c, b); tet.AppendTriangle(a, b, d); tet.AppendTriangle(b, c, d); tet.AppendTriangle(c, a, d);
            var p = new ExactMeshPartition(new[] { outer, middle, tet }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[2] > 0 ? 1 : w[1] > 0 ? 0 : w[0] > 0 ? 1 : 0,
                SafeRounding = true, AbsorbThinCells = true, StrictRounding = true
            };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(3, MeshConnectedComponents.Separate(p.ExtractMaterial(1)).Count());
        }

        [Theory]
        [MemberData(nameof(Similarities))]
        public void GrazingTet_UnderSimilarities_IsCleanOrRefused(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (int seed in new[] { 1001886, 1001382 }) {
                DMesh3[] inputs = GrazingTetScene(seed).Select(m => Invariance.Transformed(m, s)).ToArray();
                ExactMeshPartition p = Run(inputs, absorb: true, strict: true);
                // the frames that keep the rounded input (identity, 2^k) give the absorbed result; the others round the input
                // anew, so any outcome but a silent defect is allowed
                bool keepsTheInput = s == Similarity.Identity || s == Similarity.Pow2Small || s == Similarity.Pow2Large;
                if (!keepsTheInput && p.Status == PartitionStatus.RoundingNotClean) {
                    Assert.False(string.IsNullOrEmpty(p.Error));
                    continue;
                }
                if (keepsTheInput)
                    Assert.Single(p.AbsorbedCells);
                Assert.Equal(PartitionStatus.Success, p.Status);
                Assert.True(p.RoundingClean);
                AssertEveryMaterialClean(p, $"seed {seed}, {name}");
            }
        }

        public static System.Collections.Generic.IEnumerable<object[]> Similarities() => Similarity.Names();

        [Fact]
        public void GrazingTet_PowerOfTwoScales_AreBitIdentical()
        {
            foreach (int seed in new[] { 1001886, 1001382 }) {
                DMesh3[] inputs = GrazingTetScene(seed);
                foreach (bool absorb in new[] { false, true }) {
                    ExactMeshPartition reference = Run(inputs, absorb, strict: false);
                    foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                        ExactMeshPartition scaled = Run(inputs.Select(m => Invariance.Transformed(m, s)).ToArray(), absorb, strict: false);
                        AssertBitIdentical(reference, scaled, $"seed {seed}, absorb {absorb}, {s.Name}", s.Scale);
                    }
                }
            }
        }

        [Fact]
        public void GrazingTet_SerialEqualsParallel_RepeatedRuns_AndReuse()
        {
            DMesh3[] inputs = GrazingTetScene(1001886);
            ExactMeshPartition parallel = Run(inputs, absorb: true, strict: true);
            ExactMeshPartition serial = Run(inputs, absorb: true, strict: true, singleShard: true);
            AssertBitIdentical(parallel, serial, "serial vs parallel");
            AssertBitIdentical(parallel, Run(inputs, absorb: true, strict: true), "repeated run");

            // one instance computed twice, with a refusal in between
            var reused = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, SafeRounding = true, AbsorbThinCells = true, StrictRounding = true
            };
            Assert.True(reused.Compute(), reused.Error);
            AssertBitIdentical(parallel, reused, "reuse run 1");
            reused.AbsorbThinCells = false;
            Assert.False(reused.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, reused.Status);
            reused.AbsorbThinCells = true;
            Assert.True(reused.Compute(), reused.Error);
            AssertBitIdentical(parallel, reused, "reuse run 2");
        }
    }
}
