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
    /// mesh.
    /// - Thinner than the ulp of its coordinates, so NotCleanReason's floating-point nesting test calls it inside out: the partition
    ///   used to return it with RoundingClean == true. Now it is treated as an inverted shell: thin-cell absorption fills it, or the
    ///   result is not RoundingClean (RoundingNotClean under StrictRounding).
    /// - Touching its encloser at a vertex (split by the extraction into a contact): valid exact output, like a pinch (#2205, the
    ///   owner's decision on exact contacts). With AbsorbThinCells a thin one is absorbed; otherwise RoundingClean is unchanged.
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

        // seed 1001886: the enclosed void, 0.02 ulp thick ("inside-out components" in the extraction)
        [Fact]
        public void GrazingTet_SubUlpVoid_WithoutAbsorption_IsNotRoundingClean()
        {
            int seed = 1001886;
            DMesh3[] inputs = GrazingTetScene(seed);

            ExactMeshPartition strict = Run(inputs, absorb: false, strict: true);
            Assert.Equal(PartitionStatus.RoundingNotClean, strict.Status);
            Assert.Contains("cavities that its clean check cannot nest", strict.Error);

            // without StrictRounding the result is returned, but not called clean, and its material 1 is the one the clean check rejects
            ExactMeshPartition lenient = Run(inputs, absorb: false, strict: false);
            Assert.Equal(PartitionStatus.Success, lenient.Status);
            Assert.False(lenient.RoundingClean);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(lenient.ExtractMaterial(1), checkSelfIntersections: true));
        }

        // seed 1001382: the void touches the box's top face at the tet's apex ("self-intersections" in the extraction): valid exact output
        // without absorption (#2205), RoundingClean as on master, under StrictRounding too; with absorption it is filled (below)
        [Fact]
        public void GrazingTet_TouchingVoid_WithoutAbsorption_IsValidOutput()
        {
            ExactMeshPartition p = Run(GrazingTetScene(1001382), absorb: false, strict: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(1), checkSelfIntersections: true));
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

        // a positively oriented tet (the order of the last two vertices is swapped if needed)
        static DMesh3 Tet(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            if ((b - a).Cross(c - a).Dot(d - a) < 0) { Vector3d t = c; c = d; d = t; }
            var tet = new DMesh3();
            int ia = tet.AppendVertex(a), ib = tet.AppendVertex(b), ic = tet.AppendVertex(c), id = tet.AppendVertex(d);
            tet.AppendTriangle(ia, ic, ib); tet.AppendTriangle(ia, ib, id); tet.AppendTriangle(ib, ic, id); tet.AppendTriangle(ic, ia, id);
            return tet;
        }

        // a thick tet inside a box that touches the box's top face at its apex (vertex) or along an edge: valid exact output (#2205, the
        // owner's decision on exact contacts), so RoundingClean as on master, under StrictRounding too; the cell is far thicker than 4 ulps,
        // so absorption leaves it. The vertex contact is counted as a touching cavity; the edge contact is joined to the box's shell by the
        // radial pairing and is not a separate cavity at all. Both extract with a contact that NotCleanReason reports.
        [Theory]
        [InlineData(false, true)]
        [InlineData(false, false)]
        [InlineData(true, true)]
        [InlineData(true, false)]
        public void TouchingCavity_OfThickness_IsValidOutput(bool alongAnEdge, bool absorb)
        {
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            DMesh3 tet = alongAnEdge
                ? Tet(new Vector3d(1, 1, 1), new Vector3d(3, 2, 1), new Vector3d(1.5, 3, 4), new Vector3d(2.5, 3, 4))
                : Tet(new Vector3d(1, 1, 1), new Vector3d(3, 1, 1), new Vector3d(2, 3, 1), new Vector3d(2, 2, 4));
            ExactMeshPartition p = Run(new[] { outer, tet }, absorb: absorb, strict: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(new[] { 1, 2 }, p.MaterialIds);
            if (alongAnEdge)
                Assert.False(p.Counts.ContainsKey("partition_touching_cavities"));
            else
                Assert.Equal(1, p.Counts["partition_touching_cavities"]);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(2), checkSelfIntersections: true));
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(p.ExtractMaterial(1), checkSelfIntersections: true));
        }

        // one material with a touching cavity (a thick tet whose apex is on the top face) and an ordinary thick cavity (a box well inside):
        // both valid, RoundingClean; the touching cavity must not make the nesting check of the other one fire (that check nests it)
        [Fact]
        public void TouchingCavity_NextToAThickCavity_BothStay()
        {
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(6, 6, 6));
            DMesh3 tet = Tet(new Vector3d(1, 1, 3), new Vector3d(3, 1, 3), new Vector3d(2, 3, 3), new Vector3d(2, 2, 6));
            var cube = Box(new Vector3d(4, 4, 1), new Vector3d(5, 5, 2));
            ExactMeshPartition p = Run(new[] { outer, tet, cube }, absorb: true, strict: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(new[] { 1, 2, 3 }, p.MaterialIds);
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
        }

        // a scene with both: the sub-ulp void of seed 1001886 (the gate's floating-point nesting check) and a thick tet whose apex is a bottom
        // corner of the lower box (a touching cavity, valid). The void must be found although a touching cavity is in the same material.
        // an island of material 1 inside a touching cavity (a tet of material 2 whose apex is on the top face), and an ordinary thick
        // cavity of material 3 elsewhere: the nesting check runs for the thick cavity on all shells of material 1. Were the touching
        // cavity's shell left out, the island would sit in the outer shell alone, look inside out, and the thick cavity would be refused.
        [Fact]
        public void IslandInATouchingCavity_NextToAThickCavity_IsValid()
        {
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(6, 6, 6));
            DMesh3 tet = Tet(new Vector3d(1, 1, 1), new Vector3d(5, 1, 1), new Vector3d(3, 5, 1), new Vector3d(3, 3, 6));
            var island = Box(new Vector3d(2.7, 2.2, 1.5), new Vector3d(3.3, 2.8, 2.1));
            var cube = Box(new Vector3d(4.5, 4.5, 0.2), new Vector3d(5.5, 5.5, 0.8));
            var p = new ExactMeshPartition(new[] { outer, tet, island, cube }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[2] > 0 ? 1 : w[1] > 0 ? 2 : w[3] > 0 ? 3 : w[0] > 0 ? 1 : 0,
                SafeRounding = true, AbsorbThinCells = true, StrictRounding = true
            };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(new[] { 1, 2, 3 }, p.MaterialIds);
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
        }

        // a flat island of material 1, 2 ulps thick (exact input coordinates, so the rounding does not touch it), inside a thick touching
        // cavity of material 2: valid exact output. The absorption of the touching cavity takes its candidates from the materials inside the
        // cavity (2), not from the cavity's own material (1), so the island stays; with 1 as a candidate it would be absorbed as a thin cell
        [Fact]
        public void ThinIslandOfTheOwnMaterial_InATouchingCavity_IsNotAbsorbed()
        {
            var outer = Box(new Vector3d(0, 0, 0), new Vector3d(6, 6, 6));
            DMesh3 tet = Tet(new Vector3d(1, 1, 1), new Vector3d(5, 1, 1), new Vector3d(3, 5, 1), new Vector3d(3, 3, 6));
            double z = 2.0, h = 2 * Math.Pow(2, -52) * 2.0;     // 2 ulps of 2.0
            DMesh3 flat = Tet(new Vector3d(2.5, 2.0, z), new Vector3d(3.5, 2.0, z), new Vector3d(3.0, 3.0, z), new Vector3d(3.0, 2.4, z + h));
            var p = new ExactMeshPartition(new[] { outer, tet, flat }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[2] > 0 ? 1 : w[1] > 0 ? 2 : w[0] > 0 ? 1 : 0,
                SafeRounding = true, AbsorbThinCells = true, StrictRounding = false
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(3, MeshConnectedComponents.Separate(p.ExtractMaterial(1)).Count());
        }

        // the fallback of decision (b): if the rounding pass after the absorption of a touching cavity is not clean (forced by a test hook),
        // the clean result from before the absorption is returned: the result without absorption, bit for bit
        [Fact]
        public void TouchingCavityAbsorption_WhoseNextPassIsNotClean_FallsBackToTheCleanResult()
        {
            DMesh3[] inputs = GrazingTetScene(1001382);
            ExactMeshPartition without = Run(inputs, absorb: false, strict: true);
            Assert.True(without.RoundingClean);
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.HighestIndexWins, SafeRounding = true, AbsorbThinCells = true, StrictRounding = true,
                ForceNotCleanAfterTouchingAbsorptionForTest = true
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(1, p.Counts["partition_touching_absorption_fallbacks"]);
            AssertBitIdentical(without, p, "fallback");
            Assert.Empty(p.AbsorbedCells);
            Assert.Equal(without.ExactMaterialVolumes.Keys.OrderBy(k => k), p.ExactMaterialVolumes.Keys.OrderBy(k => k));
            foreach (var kv in without.ExactMaterialVolumes) {
                Assert.Equal(kv.Value.Lo, p.ExactMaterialVolumes[kv.Key].Lo);
                Assert.Equal(kv.Value.Hi, p.ExactMaterialVolumes[kv.Key].Hi);
            }
            Assert.Equal(without.UnroundedPieceBackMat, p.UnroundedPieceBackMat);
            Assert.Equal(without.UnroundedPieceFrontMat, p.UnroundedPieceFrontMat);
            // without the hook the same scene absorbs the void (GrazingTet_WithAbsorption_FillsTheVoid_AndEveryMaterialIsClean)
        }

        // GrazingTetScene(seed) plus one more input, given in the scene's frame before its rotation and shift and moved with the same
        // transform (a point of the lower box, eg its corner (0, 0, 0), goes to the same bits as that box's vertex there)
        static DMesh3[] GrazingTetScenePlus(int seed, DMesh3 extra)
        {
            DMesh3[] grazing = GrazingTetScene(seed);
            var rng = new Random(seed * 4813 + 29);
            Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() + 0.2).Normalized;
            Quaterniond q = Quaterniond.AxisAngleD(axis, 10.0 + 70.0 * rng.NextDouble());
            MeshTransforms.Rotate(extra, Vector3d.Zero, q);
            MeshTransforms.Translate(extra, new Vector3d(632117.25, 5712043.5, 113.75));
            return new[] { grazing[0], grazing[1], grazing[2], extra };
        }

        // a scene with both: the sub-ulp void of seed 1001886 (the gate's floating-point nesting check) and a thick tet whose apex is the
        // bottom corner (0, 0, 0) of the lower box (a touching cavity, valid). The void must be found although a touching cavity is in the
        // same material.
        static DMesh3[] MixedScene()
        {
            Vector3d corner = Vector3d.Zero, g = new Vector3d(1, 1, 0.5);
            Vector3d[] near = { new Vector3d(2, 0, 0), new Vector3d(0, 2, 0), new Vector3d(0, 0, 1) };
            var pts = new Vector3d[3];
            for (int i = 0; i < 3; ++i)
                pts[i] = corner + 0.25 * (near[i] - corner) + 0.25 * (g - corner);
            return GrazingTetScenePlus(1001886, Tet(corner, pts[0], pts[1], pts[2]));
        }

        // the other way round: the touching sub-ulp void of seed 1001382 and an ordinary thick cavity (a small box) in the same lower box.
        // The nesting check runs (a non-touching cavity is there) and does not fire: it nests the touching void too. Without absorption the
        // result is valid (RoundingClean), with absorption the void is filled
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TouchingSubUlpVoid_NextToAThickCavity_TheThickCavityIsNotFlagged(bool absorb)
        {
            DMesh3[] inputs = GrazingTetScenePlus(1001382, Box(new Vector3d(0.3, 1.3, 0.2), new Vector3d(0.7, 1.7, 0.6)));
            ExactMeshPartition p = Run(inputs, absorb: absorb, strict: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Equal(absorb ? 1 : 0, p.AbsorbedCells.Count);
            Assert.Contains(4, p.MaterialIds);
        }

        [Fact]
        public void MixedScene_SubUlpVoidAndTouchingCavity_TheVoidIsAbsorbed_TheTouchingCavityStays()
        {
            DMesh3[] inputs = MixedScene();
            // the corner is shared bit for bit (the tet's first vertex)
            Vector3d apex = inputs[3].GetVertex(0);
            Assert.Contains(inputs[0].VertexIndices(), v => inputs[0].GetVertex(v) == apex);
            ExactMeshPartition p = Run(inputs, absorb: true, strict: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Single(p.AbsorbedCells);
            Assert.Equal(new[] { 1, 3, 4 }, p.MaterialIds);
            Assert.Equal(1, p.Counts["partition_touching_cavities"]);
        }

        [Fact]
        public void MixedScene_WithoutAbsorption_IsRefused_AndTheEscalationRuns()
        {
            ExactMeshPartition p = Run(MixedScene(), absorb: false, strict: true);
            Assert.Equal(PartitionStatus.RoundingNotClean, p.Status);
            Assert.Contains("cavities that its clean check cannot nest", p.Error);
            Assert.True(p.PhaseMilliseconds.ContainsKey("coupled_escalation"), "the escalation runs for the sub-ulp void");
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
            // material, the island would be a touching cavity of that material, valid as well: see TouchingCavity_OfThickness_IsValidOutput.)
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
            Assert.False(p.Counts.ContainsKey("partition_touching_cavities"), "an island is no cavity");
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
