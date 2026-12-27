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
    /// #2205: a pinch of a material (two of its cells, or one cell with itself, meeting at a vertex or an edge) is split by
    /// ExtractMaterial into a contact, which MeshRobustRepair.NotCleanReason reports as "self-intersections".
    /// - A pinch that the exact partition has is valid output (the owner's decision on #2205).
    /// - A pinch that the rounding or its repair made is a defect, like the voids of #2203: thin-cell absorption or the coupled
    ///   escalation removes it, or the result is not RoundingClean (RoundingNotClean under StrictRounding).
    /// The repro is the "sandwich" scene of the #2204 nightly (MetamorphicNewOpsTests.MakePartitionScene, kind 1) for seed 1030401:
    /// a box rotated 67 degrees between two slabs, the top one an ulp-scale gap above and tilted by 2e-12 rad, rotated and at UTM
    /// coordinates. Before #2205 it was a clean Success whose material 3 had a sliver (volume about 9e-19) touching its slab at
    /// two positions.
    /// </summary>
    public class ExactMeshPartitionRoundingPinchTests
    {
        static Quaterniond PortableRotation(Vector3d axis, double degrees)
        {
            double half = 0.5 * degrees * Math.PI / 180.0, sn = PortableMath.Sin(half);
            return new Quaterniond(axis.x * sn, axis.y * sn, axis.z * sn, PortableMath.Cos(half));
        }

        static DMesh3 RotatedBox(Vector3d center, Vector3d halfExtents, Quaterniond rot)
        {
            var m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, halfExtents), EdgeVertices = 2 }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, rot);
            MeshTransforms.Translate(m, center);
            return m;
        }

        // the scene generator of the #2204 nightly, kind 1 ("sandwich"), for a seed with seed % 3 == 0 (UTM); its gap is k ulps of 3.0, times 1e3 at UTM
        internal static DMesh3[] SandwichScene(int seed)
        {
            var rng = new Random(seed * 4813 + 29);
            Vector3d axis = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() + 0.2).Normalized;
            Quaterniond q = PortableRotation(axis, 10.0 + 70.0 * rng.NextDouble());
            Vector3d shift = new Vector3d(632117.25, 5712043.5, 113.75);
            Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
            Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized;
            double gap = (2 + rng.Next(20)) * Math.Pow(2, -51) * 1.0e3;
            var bot = RotatedBox(shift - nTop, new Vector3d(3, 3, 1), q);
            var top = RotatedBox(shift + nTop * (1.0 + gap), new Vector3d(3, 3, 1), PortableRotation(u, 2e-12) * q);
            var mid = RotatedBox(shift, new Vector3d(0.6, 0.6, 0.6), PortableRotation(new Vector3d(0.41, 0.82, -0.39).Normalized, 67.0));
            return new[] { mid, bot, top };
        }

        const int Repro = 1030401;

        internal static ExactMeshPartition Run(DMesh3[] inputs, bool absorb, bool strict, bool escalate, bool singleShard = false)
        {
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.LowestIndexWins, SafeRounding = true, AbsorbThinCells = absorb, StrictRounding = strict,
                EnableCoupledEscalation = escalate, ArrangementSingleShard = singleShard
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
                Assert.True(MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true) == "",
                    $"{label}: material {m}: {MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true)}");
            }
        }

        // the repro as the nightly runs it (StrictRounding and the coupled escalation, no absorption): a clean Success, and now every
        // material is clean (before: material 3 "self-intersections", a sliver touching its slab at two positions)
        [Fact]
        public void Sandwich_RoundingCreatedPinch_IsNotReturnedAsClean()
        {
            ExactMeshPartition p = Run(SandwichScene(Repro), absorb: false, strict: true, escalate: true);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            AssertEveryMaterialClean(p, "sandwich");
        }

        // without the escalation and without absorption the pinch stays: not RoundingClean, counted; under StrictRounding refused, naming it
        [Fact]
        public void Sandwich_WithoutEscalation_ThePinchIsNotClean_OrRefused()
        {
            ExactMeshPartition p = Run(SandwichScene(Repro), absorb: false, strict: false, escalate: false);
            Assert.Equal(PartitionStatus.Success, p.Status);
            Assert.False(p.RoundingClean);
            Assert.True(p.Counts.TryGetValue("partition_rounding_pinches", out long pinches) && pinches > 0, "no rounding pinch counted");
            Assert.False(p.Counts.ContainsKey("partition_inverted_shells"), "the pinches are counted on their own, not as inverted shells");

            ExactMeshPartition strict = Run(SandwichScene(Repro), absorb: false, strict: true, escalate: false);
            Assert.Equal(PartitionStatus.RoundingNotClean, strict.Status);
            Assert.Contains("pinches that the rounding made (#2205)", strict.Error);
            Assert.Contains($"refused: {pinches} inverted", strict.Error);
            Assert.Null(strict.Complex);
        }

        // the identity and 2^k frames keep the rounded input, so the escalation's clean result; every other frame rounds the input anew:
        // a clean Success with clean materials, or an honest refusal, never a clean result with a pinch the rounding made
        [Theory]
        [MemberData(nameof(Similarities))]
        public void Sandwich_UnderSimilarities_IsCleanOrRefused(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3[] inputs = SandwichScene(Repro).Select(m => Invariance.Transformed(m, s)).ToArray();
            ExactMeshPartition p = Run(inputs, absorb: false, strict: true, escalate: true);
            bool keepsTheInput = s == Similarity.Identity || s == Similarity.Pow2Small || s == Similarity.Pow2Large;
            if (!keepsTheInput && p.Status == PartitionStatus.RoundingNotClean) {
                Assert.False(string.IsNullOrEmpty(p.Error));
                return;
            }
            Assert.True(p.Status == PartitionStatus.Success, $"{name}: {p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            AssertEveryMaterialClean(p, name);
        }

        public static IEnumerable<object[]> Similarities() => Similarity.Names();

        [Fact]
        public void Sandwich_PowerOfTwoScales_AreBitIdentical()
        {
            DMesh3[] inputs = SandwichScene(Repro);
            foreach (bool escalate in new[] { false, true }) {
                ExactMeshPartition reference = Run(inputs, absorb: false, strict: false, escalate: escalate);
                foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                    ExactMeshPartition scaled = Run(inputs.Select(m => Invariance.Transformed(m, s)).ToArray(), absorb: false, strict: false, escalate: escalate);
                    ExactMeshPartitionCavityGateTests.AssertBitIdentical(reference, scaled, $"escalate {escalate}, {s.Name}", s.Scale);
                }
            }
        }

        [Fact]
        public void Sandwich_SerialEqualsParallel_RepeatedRuns_AndReuse()
        {
            DMesh3[] inputs = SandwichScene(Repro);
            ExactMeshPartition parallel = Run(inputs, absorb: false, strict: true, escalate: true);
            ExactMeshPartition serial = Run(inputs, absorb: false, strict: true, escalate: true, singleShard: true);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(parallel, serial, "serial vs parallel");
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(parallel, Run(inputs, absorb: false, strict: true, escalate: true), "repeated run");

            // one instance computed twice, with a refusal for the pinch in between
            var reused = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.LowestIndexWins, SafeRounding = true, AbsorbThinCells = false, StrictRounding = true, EnableCoupledEscalation = true
            };
            Assert.True(reused.Compute(), reused.Error);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(parallel, reused, "reuse run 1");
            reused.EnableCoupledEscalation = false;
            Assert.False(reused.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, reused.Status);
            reused.EnableCoupledEscalation = true;
            Assert.True(reused.Compute(), reused.Error);
            ExactMeshPartitionCavityGateTests.AssertBitIdentical(parallel, reused, "reuse run 2");
        }

        // ---- thin-cell absorption removes a pinch that the rounding made

        // the contact assembly "plate on plate, overhang, perturbed base" (ContactAssemblyFixtures), rotated (PortableMath, the same bits on every
        // platform) and at UTM coordinates, as in PartitionCoupledEscalationBenchmark; ExactOccupancyMask
        internal static DMesh3[] OverhangScene()
        {
            ContactAssembly asm = ContactAssemblyFixtures.All().First(a => a.Name == "plate-on-plate-overhang/perturbed-base");
            Quaterniond q = PortableRotation(new Vector3d(0.31, -0.74, 0.59).Normalized, 33.7);
            var shift = new Vector3d(5712043.5, 5712043.5, 412.25);
            return asm.Parts.Select(part => {
                var m = new DMesh3(part.Mesh);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, q * m.GetVertex(v) + shift);
                return m;
            }).ToArray();
        }

        static ExactMeshPartition RunOverhang(bool absorb, bool escalate)
        {
            var p = new ExactMeshPartition(OverhangScene()) {
                Rule = PartitionMaterialRule.ExactOccupancyMask, SafeRounding = true, StrictRounding = true, AbsorbThinCells = absorb, EnableCoupledEscalation = escalate
            };
            p.Compute();
            return p;
        }

        // before #2205 a clean Success with one absorbed cell, whose material touched itself where the rounding made it ("self-intersections" in
        // two clean components); now the pinch's thin cell is absorbed too, and every material is clean
        [Fact]
        public void Overhang_RoundingCreatedPinch_IsAbsorbed()
        {
            ExactMeshPartition p = RunOverhang(absorb: true, escalate: false);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Equal(2, p.AbsorbedCells.Count);
            AssertEveryMaterialClean(p, "overhang");
        }

        // ---- the fuzz scenes of PartitionCoupledEscalationBenchmark (family "ulp": BooleanFuzzCases, no trigonometry, the same bits everywhere)

        static bool IsValidClosedInput(DMesh3 m)
        {
            if (m == null || m.TriangleCount < 4 || !m.IsClosed()) return false;
            foreach (int v in m.VertexIndices())
                if (!m.GetVertex(v).IsFinite) return false;
            return MeshRobustRepair.NotCleanReason(m, checkSelfIntersections: false) == "";
        }

        // three inputs from two fuzz cases of the family, with the rule the benchmark gives the scene (by its index among the valid seeds from 5000)
        internal static DMesh3[] UlpScene(int seed, out PartitionMaterialRule rule)
        {
            int added = 0;
            for (int s = 5000; ; ++s) {
                FuzzCase fc1 = BooleanFuzzCases.Make("ulp", s), fc2 = BooleanFuzzCases.Make("ulp", s + 1000);
                var inputs = new[] { new DMesh3(fc1.A), new DMesh3(fc1.B), new DMesh3(fc2.B) };
                if (!inputs.All(IsValidClosedInput)) continue;
                if (s == seed) {
                    rule = added % 3 == 0 ? PartitionMaterialRule.ExactOccupancyMask : added % 3 == 1 ? PartitionMaterialRule.LowestIndexWins : PartitionMaterialRule.HighestIndexWins;
                    return inputs;
                }
                added++;
            }
        }

        static ExactMeshPartition RunUlp(int seed, bool absorb, bool escalate, PartitionMaterialRule? ruleOverride = null, bool lastStep = true)
        {
            DMesh3[] inputs = UlpScene(seed, out PartitionMaterialRule rule);
            rule = ruleOverride ?? rule;
            var p = new ExactMeshPartition(inputs) {
                Rule = rule, SafeRounding = true, StrictRounding = true, AbsorbThinCells = absorb, EnableCoupledEscalation = escalate, WithoutTinySpotsForTest = !lastStep
            };
            p.Compute();
            return p;
        }

        // (the tests of a failed escalation leave out the last step, which makes these scenes clean: ExactMeshPartitionFlatLayerTests)
        // seed 5004: the coupled escalation's result had a pinch that its rounding made (before #2205 a clean Success, "self-intersections" in two
        // clean components); its certification now finds it, and the scene is refused
        [Fact]
        public void Ulp5004_PinchMadeByTheEscalation_IsRefused()
        {
            ExactMeshPartition p = RunUlp(5004, absorb: true, escalate: true, lastStep: false);
            Assert.Equal(PartitionStatus.RoundingNotClean, p.Status);
            Assert.Contains("pinches that the rounding made (#2205)", p.Error);
            // the failed escalation leaves the baseline's refusal as it was, its defect counts included
            ExactMeshPartition baseline = RunUlp(5004, absorb: true, escalate: false);
            Assert.Equal(PartitionStatus.RoundingNotClean, baseline.Status);
            Assert.Equal(baseline.Error, p.Error);
            Assert.Equal(baseline.Counts.TryGetValue("partition_rounding_pinches", out long b) ? b : 0, p.Counts.TryGetValue("partition_rounding_pinches", out long e) ? e : 0);
        }

        // a failed escalation leaves the baseline's refusal as it was, its defect counts included (scenes the escalation does not make clean)
        // (seed 5019 under ExactOccupancyMask: the escalation's certification finds another number of defects than the baseline, so a
        // refusal that kept the escalation's counts would say so)
        [Theory]
        [InlineData(5000, false, PartitionMaterialRule.ExactOccupancyMask)]
        [InlineData(5019, false, PartitionMaterialRule.ExactOccupancyMask)]
        [InlineData(5019, true, PartitionMaterialRule.ExactOccupancyMask)]
        public void FailedEscalation_KeepsTheBaselineRefusal(int seed, bool absorb, PartitionMaterialRule rule)
        {
            ExactMeshPartition esc = RunUlp(seed, absorb, escalate: true, rule, lastStep: false);
            ExactMeshPartition baseline = RunUlp(seed, absorb, escalate: false, rule);
            Assert.Equal(PartitionStatus.RoundingNotClean, esc.Status);
            Assert.Equal(baseline.Status, esc.Status);
            Assert.Equal(baseline.Error, esc.Error);
            Assert.Equal(baseline.Counts.TryGetValue("partition_rounding_pinches", out long b) ? b : 0, esc.Counts.TryGetValue("partition_rounding_pinches", out long e) ? e : 0);
        }

        // seeds 5012 (without the escalation) and 5000 (with it): before #2205 clean with a pinch the rounding made, in three clean components;
        // now the thin cell at the pinch is absorbed and every material is clean
        [Theory]
        [InlineData(5012, false)]
        [InlineData(5000, true)]
        public void Ulp_RoundingCreatedPinch_IsAbsorbed(int seed, bool escalate)
        {
            ExactMeshPartition p = RunUlp(seed, absorb: true, escalate: escalate);
            Assert.True(p.Status == PartitionStatus.Success, $"{p.Status} {p.Error}");
            Assert.True(p.RoundingClean);
            Assert.Single(p.AbsorbedCells);
            AssertEveryMaterialClean(p, $"ulp {seed}");
        }

        // the pinch count is written only where pinches the rounding made remain: not on a result that is not clean for another reason (the
        // #2203 sub-ulp void of the grazing tet, without absorption)
        [Fact]
        public void NotCleanWithoutPinches_HasNoPinchCount()
        {
            ExactMeshPartition p = ExactMeshPartitionCavityGateTests.Run(ExactMeshPartitionCavityGateTests.GrazingTetScene(1001886), absorb: false, strict: false);
            Assert.Equal(PartitionStatus.Success, p.Status);
            Assert.False(p.RoundingClean);
            Assert.False(p.Counts.ContainsKey("partition_rounding_pinches"));
        }

        // ---- exact pinches are valid output

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = 2 }.Generate().MakeDMesh();
        }

        // two unit boxes of one material (a custom rule: every covered cell is material 1) that share an edge, or only a corner
        static DMesh3[] ExactPinchScene(bool alongAnEdge)
        {
            var a = Box(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var b = alongAnEdge ? Box(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1)) : Box(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            return new[] { a, b };
        }

        static ExactMeshPartition RunOneMaterial(DMesh3[] inputs, bool strict)
        {
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToArray()) {
                Rule = PartitionMaterialRule.Custom, MaterialOf = w => w.Any(x => x != 0) ? 1 : 0,
                SafeRounding = true, StrictRounding = strict, AbsorbThinCells = true, EnableCoupledEscalation = true
            };
            p.Compute();
            return p;
        }

        // the exact pinch is kept in every frame: a clean Success whose material is "self-intersections" only at the contact (each of its two
        // components is clean), no rounding pinch counted; the 2^k frames are bit-identical
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ExactPinch_OfOneMaterial_IsValidOutput_InEveryFrame(bool alongAnEdge)
        {
            DMesh3[] inputs = ExactPinchScene(alongAnEdge);
            ExactMeshPartition reference = RunOneMaterial(inputs, strict: true);
            foreach (Similarity s in Similarity.All()) {
                ExactMeshPartition p = s == Similarity.Identity ? reference : RunOneMaterial(inputs.Select(m => Invariance.Transformed(m, s)).ToArray(), strict: true);
                string label = $"{(alongAnEdge ? "edge" : "vertex")}, {s.Name}";
                Assert.True(p.Status == PartitionStatus.Success, $"{label}: {p.Status} {p.Error}");
                Assert.True(p.RoundingClean, label);
                Assert.False(p.Counts.ContainsKey("partition_rounding_pinches"), label);
                Assert.Equal(new[] { 1 }, p.MaterialIds);
                DMesh3 mat = p.ExtractMaterial(1);
                Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true));
                DMesh3[] comps = MeshConnectedComponents.Separate(mat);
                Assert.Equal(2, comps.Length);
                foreach (DMesh3 c in comps)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(c, checkSelfIntersections: true));
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    ExactMeshPartitionCavityGateTests.AssertBitIdentical(reference, p, label, s.Scale);
            }
        }
    }
}
