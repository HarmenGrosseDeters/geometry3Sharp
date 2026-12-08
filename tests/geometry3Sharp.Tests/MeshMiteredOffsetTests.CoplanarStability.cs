using System;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for #2345 (MeshMiteredOffset coplanar cleanup stability: targeted lock-and-retry on
    /// localized candidate self-intersections instead of binary all-or-nothing rollback).
    /// </summary>
    public class MeshMiteredOffsetTests_CoplanarStability
    {
        static readonly FieldInfo RetryCountField =
            typeof(MeshMiteredOffset).GetField("SimplifySelfIntersectionRetries", BindingFlags.Instance | BindingFlags.NonPublic);

        // Read via FieldInfo so this file compiles cleanly against base master in new_tests_on_base.py
        // (returning 0 when the field does not exist on base, and the exact field value on head).
        static int RetryCount(MeshMiteredOffset op) => RetryCountField != null ? (int)RetryCountField.GetValue(op) : 0;

        static readonly Lazy<DMesh3> Sphere3_16Input = new Lazy<DMesh3>(() => {
            var chain = PipelineChain.Parse("sphere 3 16 | Remesh 997324");
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            foreach (var st in chain.Steps) {
                PipelineStep impl = PipelineFuzzer.AllSteps.First(s => s.Name == st.Name);
                FuzzStepResult r = impl.Run(new DMesh3(m), new Random(st.Seed));
                Assert.NotNull(r.Mesh);
                m = r.Mesh;
            }
            return m;
        });

        static (double d, double ml) Sphere3_16Params(DMesh3 m)
        {
            var rng = new Random(664940);
            _ = rng.Next(2); // Outward
            double frac = 0.01 + 0.05 * rng.NextDouble();
            double ml = 2.0 + 3.0 * rng.NextDouble();
            return (m.CachedBounds.MaxDim * frac, ml);
        }

        static DMesh3 ShiftByUlps(DMesh3 src, int ulps)
        {
            var copy = new DMesh3(src);
            if (ulps == 0)
                return copy;
            double delta = ulps * copy.CachedBounds.MaxDim * 1.1102230246251565e-16;
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(p.x + delta, p.y - delta, p.z + 2.0 * delta));
            }
            return copy;
        }

        static void AssertCleanClosedSolid(DMesh3 res, string label)
        {
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, $"{label}: empty result");
            Assert.True(res.IsClosed(), $"{label}: result not closed");
            Assert.True(Invariance.AllFinite(res), $"{label}: non-finite coordinates");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
            double vol = MeshMeasurements.VolumeArea(res, res.TriangleIndices(), res.GetVertex).x;
            Assert.True(vol > 0.0, $"{label}: expected positive volume, got {vol}");
        }

        [Fact]
        public void Cyl16Outward_TargetedLockAndRetry_SimplifiesCleanlyInsteadOfReverting()
        {
            // Fast (< 0.5 s) PortableMath procedural reproducer from Cancel2Chain's cyl16_out_ml15: fails on master
            // where pass 0 hits a localized self-intersection and rolls back all-or-nothing (1122 triangles,
            // SimplifyReverted == true). With targeted lock-and-retry, 1 retry locks only the offending 1-ring
            // and removes > 400 vertices cleanly (134 triangles, 8.4x reduction).
            DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            AssertCleanClosedSolid(op.Result, "cyl16_out_ml15");
            Assert.False(op.SimplifyReverted, "cyl16_out_ml15 should recover via targeted lock-and-retry");
            Assert.True(RetryCount(op) >= 1,
                $"expected targeted lock-and-retry to fire, got {RetryCount(op)}");
            Assert.True(op.SimplifyVerticesRemoved > 400,
                $"expected > 400 redundant vertices removed, got {op.SimplifyVerticesRemoved}");
            Assert.True(op.Result.TriangleCount <= 250,
                $"expected simplified cylinder <= 250 tris, got {op.Result.TriangleCount}");

            // With SafeRounding = false, the self-intersection retry loop must not run.
            var opNoSafe = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SafeRounding = false,
                SimplifyFlatRegions = true
            };
            Assert.True(opNoSafe.Compute() && opNoSafe.Status == MeshMiteredOffset.OffsetStatus.Success, opNoSafe.Error);
            Assert.Equal(0, RetryCount(opNoSafe));
        }

        [Fact]
        public void Cyl16Outward_SubUlpShifts_StaySimplifiedWithoutRollback()
        {
            DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            foreach (int ulp in new[] { 0, 1, -1 }) {
                var op = new MeshMiteredOffset {
                    Mesh = ShiftByUlps(cyl, ulp),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.08,
                    MiterLimit = 1.5,
                    SafeRounding = true,
                    SimplifyFlatRegions = true
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                    $"ulp={ulp}: {op.Status} {op.Error}");
                AssertCleanClosedSolid(op.Result, $"cyl16 ulp={ulp}");
                Assert.False(op.SimplifyReverted, $"ulp={ulp}: unexpected full rollback");
                Assert.True(op.SimplifyVerticesRemoved > 350,
                    $"ulp={ulp}: expected > 350 vertices removed, got {op.SimplifyVerticesRemoved}");
                Assert.True(op.Result.TriangleCount <= 350,
                    $"ulp={ulp}: expected <= 350 tris, got {op.Result.TriangleCount}");
            }
        }

        [Fact]
        public void TargetedLockAndRetry_SimilarityAll_CleanAndPow2BitIdentical()
        {
            DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            const double baseD = 0.08;
            const double ml = 1.5;

            var refOp = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = baseD,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(refOp.Compute() && refOp.Status == MeshMiteredOffset.OffsetStatus.Success, refOp.Error);
            AssertCleanClosedSolid(refOp.Result, "ref");
            double refVol = MeshMeasurements.VolumeArea(refOp.Result, refOp.Result.TriangleIndices(), refOp.Result.GetVertex).x;

            foreach (Similarity frame in Similarity.All()) {
                DMesh3 transformed = Invariance.Transformed(cyl, frame);
                var op = new MeshMiteredOffset {
                    Mesh = transformed,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = baseD * frame.Scale,
                    MiterLimit = ml,
                    SafeRounding = true,
                    SimplifyFlatRegions = true
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                    $"{frame.Name}: {op.Status} {op.Error}");
                AssertCleanClosedSolid(op.Result, frame.Name);
                Assert.False(op.SimplifyReverted, $"{frame.Name}: unexpected full rollback");
                Assert.True(op.Result.TriangleCount <= 450,
                    $"{frame.Name}: expected <= 450 tris (vs 1122 unsimplified), got {op.Result.TriangleCount}");

                DMesh3 mappedBack = Invariance.MappedBack(op.Result, frame);
                if (frame.IsExact) {
                    Assert.Equal("", Invariance.Difference(refOp.Result, mappedBack));
                } else {
                    double vol = MeshMeasurements.VolumeArea(mappedBack, mappedBack.TriangleIndices(), mappedBack.GetVertex).x;
                    Assert.True(Math.Abs(vol - refVol) <= 1e-4 * refVol,
                        $"{frame.Name}: volume {vol:R} vs ref {refVol:R}");
                }
            }
        }

        [Fact]
        public void TargetedLockAndRetry_DeterminismSerialEqualityReuseAndBudget()
        {
            DMesh3 cyl = QuadBooleanScenarioShapes.Cylinder(Vector3d.Zero, new Vector3d(0, 0, 1.0), 0.4, 16, 2);
            DMesh3 box = QuadBooleanScenarioShapes.Box(Vector3d.Zero, Vector3d.One, 2);

            // Parallel reference
            var opPar = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5
            };
            Assert.True(opPar.Compute() && opPar.Status == MeshMiteredOffset.OffsetStatus.Success, opPar.Error);
            AssertCleanClosedSolid(opPar.Result, "parallel");
            Assert.True(RetryCount(opPar) >= 1);

            // Serial must match parallel bit-for-bit
            gParallel.SerialOnThisThread = true;
            var opSer = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5
            };
            try {
                Assert.True(opSer.Compute() && opSer.Status == MeshMiteredOffset.OffsetStatus.Success, opSer.Error);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            Assert.Equal("", Invariance.Difference(opPar.Result, opSer.Result));
            Assert.Equal(RetryCount(opPar), RetryCount(opSer));

            // Reuse same instance across cyl -> box (retries reset to 0) -> cyl (bit-identical)
            var reusable = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5
            };
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            Assert.Equal("", Invariance.Difference(opPar.Result, reusable.Result));

            reusable.Mesh = new DMesh3(box);
            reusable.Distance = 0.1;
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            AssertCleanClosedSolid(reusable.Result, "reused box");
            Assert.Equal(0, RetryCount(reusable));
            Assert.False(reusable.SimplifyReverted);

            reusable.Mesh = new DMesh3(cyl);
            reusable.Distance = 0.08;
            Assert.True(reusable.Compute() && reusable.Status == MeshMiteredOffset.OffsetStatus.Success, reusable.Error);
            Assert.Equal("", Invariance.Difference(opPar.Result, reusable.Result));

            // Budget exhaustion during attempt 0: stops safely with work <= budget.
            var tinyBudget = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SimplifyWorkBudget = 16
            };
            Assert.True(tinyBudget.Compute() && tinyBudget.Status == MeshMiteredOffset.OffsetStatus.Success, tinyBudget.Error);
            AssertCleanClosedSolid(tinyBudget.Result, "tiny budget");
            Assert.True(tinyBudget.SimplifyWorkCount <= 16);
            Assert.Equal(0, RetryCount(tinyBudget));

            // Mid-retry budget exhaustion: capture attempt-0 work via SimplifyResultHook (which bypasses retry),
            // then run with budgets (a) exact attempt-0 work (must not launch retry or increment retries), and
            // (b) attempt-0 work + 16 (enters retry 1, runs out of budget mid-retry, and cleanly sets SimplifyReverted).
            var attempt0Probe = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SimplifyResultHook = c => c
            };
            Assert.True(attempt0Probe.Compute() && attempt0Probe.Status == MeshMiteredOffset.OffsetStatus.Success, attempt0Probe.Error);
            long attempt0Work = attempt0Probe.SimplifyWorkCount;
            Assert.True(attempt0Work > 0 && attempt0Work < opPar.SimplifyWorkCount,
                $"expected 0 < attempt0Work ({attempt0Work}) < fullWork ({opPar.SimplifyWorkCount})");

            // (a) Budget equals attempt-0 work: must break before scanning SelfIntersectionPairs or incrementing retries.
            var exactAttempt0Budget = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SimplifyWorkBudget = attempt0Work
            };
            Assert.True(exactAttempt0Budget.Compute() && exactAttempt0Budget.Status == MeshMiteredOffset.OffsetStatus.Success, exactAttempt0Budget.Error);
            AssertCleanClosedSolid(exactAttempt0Budget.Result, "exact attempt0 budget");
            Assert.True(exactAttempt0Budget.SimplifyWorkCount <= attempt0Work);
            Assert.Equal(0, RetryCount(exactAttempt0Budget));
            Assert.True(exactAttempt0Budget.SimplifyReverted);
            Assert.Equal(0, exactAttempt0Budget.SimplifyVerticesRemoved);

            // (b) Budget allows retry 1 to start (remBudget = 16) but exhausts inside retry 1's patch build:
            // kills remBudget = budget, totalWork = workCount, and missing SimplifyReverted rollback on retry abort.
            long midRetryCap = attempt0Work + 16;
            var midRetryBudget = new MeshMiteredOffset {
                Mesh = new DMesh3(cyl),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = 0.08,
                MiterLimit = 1.5,
                SimplifyWorkBudget = midRetryCap
            };
            Assert.True(midRetryBudget.Compute() && midRetryBudget.Status == MeshMiteredOffset.OffsetStatus.Success, midRetryBudget.Error);
            AssertCleanClosedSolid(midRetryBudget.Result, "mid-retry budget");
            Assert.True(midRetryBudget.SimplifyWorkCount <= midRetryCap,
                $"work {midRetryBudget.SimplifyWorkCount} exceeded budget {midRetryCap}");
            Assert.Equal(1, RetryCount(midRetryBudget));
            Assert.True(midRetryBudget.SimplifyReverted, "retry aborting out of budget must mark SimplifyReverted");
            Assert.Equal(0, midRetryBudget.SimplifyVerticesRemoved);
        }

        // Tagged Slow because Remesh 997324 + 19k-triangle MiteredOffset runs ~5-7 s per case on 2-core CI runners.
        [Theory, Trait("Category", "Slow")]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(-1)]
        public void Sphere3_16_SubUlpShifts_SimplifyCleanlyWithoutAllOrNothingRollback(int ulpShift)
        {
            // Issue #2345 reported probe: sphere 3 16 | Remesh 997324 | MiteredOffset 664940 produces 4-8 localized
            // candidate self-intersections out of ~4060 simplified triangles and rolled back all-or-nothing to
            // ~19100 triangles (4.7x swing across +-1 ULP shifts). With bounded targeted lock-and-retry, only the
            // offending 1-ring neighborhoods stay locked and the simplified mesh stays clean at ~4060-4200 triangles.
            // (Retry count is not pinned here because ScenarioInputs.BumpySphere uses system libm trig, which can
            // differ by 1 ULP on Windows CRT; retry count is pinned on PortableMath cyl16_out_ml15 above.)
            DMesh3 input = ShiftByUlps(Sphere3_16Input.Value, ulpShift);
            var (d, ml) = Sphere3_16Params(input);
            var op = new MeshMiteredOffset {
                Mesh = input,
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = ml,
                SafeRounding = true,
                SimplifyFlatRegions = true
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success,
                $"ulp={ulpShift}: {op.Status} {op.Error}");
            AssertCleanClosedSolid(op.Result, $"sphere3_16 ulp={ulpShift}");
            Assert.False(op.SimplifyReverted, $"ulp={ulpShift}: unexpected full rollback");
            Assert.True(op.SimplifyVerticesRemoved > 5000,
                $"ulp={ulpShift}: expected > 5000 redundant vertices removed, got {op.SimplifyVerticesRemoved}");
            Assert.InRange(op.Result.TriangleCount, 3500, 5500);
        }
    }
}
