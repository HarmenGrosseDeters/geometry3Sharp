// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API regression, timeout-class, invariance (Similarity.All + 2^k bit-identity),
    /// determinism (serial == parallel + repeated runs), reuse, and safety-guard tests for
    /// <see cref="MeshMiteredOffset"/> certified octree Inward empty proof and buried prism/wedge
    /// drop with disjoint 3D cuboid fillers (#2363). Uses public APIs only so
    /// tools/new_tests_on_base.py can compile and run this file directly against origin/master
    /// and observe the three timeout-class piece-budget tests fail on master.
    /// </summary>
    public class MeshMiteredOffsetTests_OctreeCertifiedDrop
    {
        static DMesh3 MakeThinTorus(int majorSegs, int minorSegs, double majorR = 1.0, double minorR = 0.08)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < majorSegs; ++i) {
                double u = 2.0 * Math.PI * i / majorSegs;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < minorSegs; ++j) {
                    double v = 2.0 * Math.PI * j / minorSegs;
                    double r = majorR + minorR * Math.Cos(v);
                    mesh.AppendVertex(new Vector3d(r * cu, r * su, minorR * Math.Sin(v)));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = i * minorSegs + j;
                    int b = i1 * minorSegs + j;
                    int c = i1 * minorSegs + j1;
                    int d = i * minorSegs + j1;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            }
            return mesh;
        }

        static DMesh3 MakeBlockWithThinKnob(int edgeVertices, double knobRadius = 0.06)
        {
            DMesh3 block = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 1);
            DMesh3 neck = QuadBooleanScenarioShapes.Box(new Vector3d(-0.03, -0.03, 0.45), new Vector3d(0.03, 0.03, 0.75), 1);
            DMesh3 knob = new Sphere3Generator_NormalizedCube {
                Radius = knobRadius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            MeshTransforms.Translate(knob, new Vector3d(0.0, 0.0, 0.78));
            var u1 = new ExactMeshBoolean(block, neck, ExactMeshBoolean.Operations.Union);
            Assert.True(u1.Compute() && u1.Status == ExactMeshBoolean.BooleanStatus.Success, u1.Error);
            var u2 = new ExactMeshBoolean(u1.Result, knob, ExactMeshBoolean.Operations.Union);
            Assert.True(u2.Compute() && u2.Status == ExactMeshBoolean.BooleanStatus.Success, u2.Error);
            return u2.Result;
        }

        static DMesh3 MakeBlockWithSmallSphericalCavity(int edgeVertices, double cavityRadius = 0.06)
        {
            DMesh3 outer = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5), 1);
            DMesh3 cav = new Sphere3Generator_NormalizedCube {
                Radius = cavityRadius,
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            cav.ReverseOrientation();
            MeshEditor.Append(outer, cav);
            return outer;
        }

        static void AssertCleanSolid(DMesh3 res, string label)
        {
            Assert.NotNull(res);
            Assert.True(res.TriangleCount > 0, $"{label}: empty result");
            Assert.True(res.IsClosed(), $"{label}: not closed");
            Assert.True(res.CheckValidity(false, FailMode.ReturnOnly), $"{label}: invalid topology");
            Assert.True(Invariance.AllFinite(res), $"{label}: non-finite vertices");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(res, checkSelfIntersections: true));
        }

        // Timeout Class 1: fully-consumed non-convex Inward solid (ConvexInset does not apply).
        // On origin/master, all 768 inward prisms + wedges mutually intersect across the tube core and
        // exceed MaxPieces = 10_000 (BudgetExceeded). With OctreeCertifiedDrop, ProvedInwardEmpty proves
        // Empty directly without entering the arrangement.
        [Fact]
        public void TimeoutClass1_InwardFullyConsumedNonConvexTorus_ProvedEmptyWithinPieceBudget()
        {
            DMesh3 torus = MakeThinTorus(majorSegs: 24, minorSegs: 16, majorR: 1.0, minorR: 0.08);
            var op = new MeshMiteredOffset {
                Mesh = torus,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0,
                MaxPieces = 10000
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, op.Status);
            Assert.True(op.Result == null || op.Result.TriangleCount == 0);
        }

        // Timeout Class 2: partially-collapsed non-convex Inward solid (thick block survives while a finely
        // tessellated thin knob attached via a square neck collapses completely). On origin/master, the knob's
        // inward prisms/wedges/corners explode to >4M pieces past MaxPieces = 20_000; certified drop + cuboid
        // fillers collapse the buried knob down to ~6k pieces in < 1 s.
        [Fact]
        public void TimeoutClass2_InwardPartiallyCollapsedBlockWithThinKnob_SucceedsWithinPieceBudget()
        {
            DMesh3 input = MakeBlockWithThinKnob(edgeVertices: 4, knobRadius: 0.06);
            const double d = 0.12;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = d,
                MiterLimit = 4.0,
                MaxPieces = 20000
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanSolid(op.Result, "Class2 BlockWithThinKnob Inward");
            var oracle = MiteredOffsetOracle.CheckSampledContainment(input, op.Result, MeshMiteredOffset.OffsetModes.Inward, d, 4.0);
            Assert.True(oracle.Passed, oracle.FailureSummary);
        }

        // Timeout Class 3: Outward offset closing a finely tessellated small interior spherical cavity.
        // On origin/master, all cavity prisms/wedges/corners shoot inward across the cavity center and blow
        // past MaxPieces = 15_000; certified drop + cuboid fillers collapse the buried cavity to ~700 pieces.
        [Fact]
        public void TimeoutClass3_OutwardClosedUpSmallInteriorCavity_SucceedsWithinPieceBudget()
        {
            DMesh3 input = MakeBlockWithSmallSphericalCavity(edgeVertices: 4, cavityRadius: 0.06);
            const double d = 0.12;
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(input),
                Mode = MeshMiteredOffset.OffsetModes.Outward,
                Distance = d,
                MiterLimit = 4.0,
                MaxPieces = 15000
            };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
            AssertCleanSolid(op.Result, "Class3 SmallCavity Outward");
            var oracle = MiteredOffsetOracle.CheckSampledContainment(input, op.Result, MeshMiteredOffset.OffsetModes.Outward, d, 4.0);
            Assert.True(oracle.Passed, oracle.FailureSummary);
        }

        [Fact]
        public void InwardEmpty_Torus_SimilarityAll()
        {
            DMesh3 torus = MakeThinTorus(majorSegs: 16, minorSegs: 10, majorR: 1.0, minorR: 0.08);
            foreach (Similarity s in Similarity.All()) {
                var opEmpty = new MeshMiteredOffset {
                    Mesh = Invariance.Transformed(torus, s),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = s.ApplyLength(0.12),
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(opEmpty.Compute(), $"{s.Name} torus: {opEmpty.Error}");
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, opEmpty.Status);
            }
        }

        [Fact]
        public void InwardBuriedDrop_BlockWithThinKnob_ExactFramesBitIdentical()
        {
            DMesh3 knob = MakeBlockWithThinKnob(edgeVertices: 2, knobRadius: 0.06);
            DMesh3 refMesh = null;

            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                DMesh3 tMesh = Invariance.Transformed(knob, s);
                double d = s.ApplyLength(0.12);
                var op = new MeshMiteredOffset {
                    Mesh = tMesh,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{s.Name} knob: {op.Error}");
                AssertCleanSolid(op.Result, $"{s.Name} knob");
                DMesh3 mappedBack = Invariance.MappedBack(op.Result, s);
                if (s == Similarity.Identity)
                    refMesh = mappedBack;
                else
                    Assert.Equal("", Invariance.Difference(refMesh, mappedBack));
            }
        }

        [Fact]
        public void InwardBuriedDrop_BlockWithThinKnob_NonExactSimilarityFramesMatchVolume()
        {
            DMesh3 knob = MakeBlockWithThinKnob(edgeVertices: 2, knobRadius: 0.06);
            var opRef = new MeshMiteredOffset {
                Mesh = new DMesh3(knob),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0,
                MaxPieces = 50000
            };
            Assert.True(opRef.Compute() && opRef.Status == MeshMiteredOffset.OffsetStatus.Success, opRef.Error);
            double refVol = Invariance.Volume(opRef.Result);

            foreach (Similarity s in Similarity.All()) {
                if (s.IsExact) continue;
                DMesh3 tMesh = Invariance.Transformed(knob, s);
                double d = s.ApplyLength(0.12);
                var op = new MeshMiteredOffset {
                    Mesh = tMesh,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, $"{s.Name} knob: {op.Error}");
                AssertCleanSolid(op.Result, $"{s.Name} knob");
                DMesh3 mappedBack = Invariance.MappedBack(op.Result, s);
                double relVol = Math.Abs(Invariance.Volume(mappedBack) - refVol) / Math.Max(1e-12, refVol);
                Assert.True(relVol < 1e-4, $"{s.Name} knob volume drift {relVol}");
            }
        }

        [Fact]
        public void OutwardBuriedDrop_SmallCavity_SimilarityAllAndPow2BitIdentical()
        {
            DMesh3 cavity = MakeBlockWithSmallSphericalCavity(edgeVertices: 3, cavityRadius: 0.06);
            DMesh3 refMesh = null;
            double refVol = 0.0;

            foreach (Similarity s in Similarity.All()) {
                DMesh3 tCav = Invariance.Transformed(cavity, s);
                double dCav = s.ApplyLength(0.12);
                var opCav = new MeshMiteredOffset {
                    Mesh = tCav,
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = dCav,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(opCav.Compute() && opCav.Status == MeshMiteredOffset.OffsetStatus.Success, $"{s.Name} cavity: {opCav.Error}");
                AssertCleanSolid(opCav.Result, $"{s.Name} cavity");
                DMesh3 cavBack = Invariance.MappedBack(opCav.Result, s);
                if (s == Similarity.Identity) {
                    refMesh = cavBack;
                    refVol = Invariance.Volume(refMesh);
                } else if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(refMesh, cavBack));
                } else {
                    double relVol = Math.Abs(Invariance.Volume(cavBack) - refVol) / Math.Max(1e-12, refVol);
                    Assert.True(relVol < 1e-4, $"{s.Name} cavity volume drift {relVol}");
                }
            }
        }

        [Fact]
        public void OctreeCertifiedDrop_SerialEqualsParallelRepeatedAndReuseSafe()
        {
            DMesh3 torus = MakeThinTorus(majorSegs: 16, minorSegs: 10, majorR: 1.0, minorR: 0.08);
            DMesh3 stem = MakeBlockWithThinKnob(edgeVertices: 3, knobRadius: 0.06);
            DMesh3 cavity = MakeBlockWithSmallSphericalCavity(edgeVertices: 3, cavityRadius: 0.06);

            // Parallel run 1
            var op = new MeshMiteredOffset {
                Mesh = new DMesh3(stem),
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.12,
                MiterLimit = 4.0,
                MaxPieces = 50000
            };
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            DMesh3 parStem1 = new DMesh3(op.Result);

            // Reuse same instance on Inward Empty
            op.Mesh = new DMesh3(torus);
            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            op.Distance = 0.12;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Empty, op.Error);

            // Reuse same instance on Outward Cavity
            op.Mesh = new DMesh3(cavity);
            op.Mode = MeshMiteredOffset.OffsetModes.Outward;
            op.Distance = 0.12;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            DMesh3 parCav1 = new DMesh3(op.Result);

            // Reuse same instance back on stem (repeated run)
            op.Mesh = new DMesh3(stem);
            op.Mode = MeshMiteredOffset.OffsetModes.Inward;
            op.Distance = 0.12;
            Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Error);
            Assert.Equal("", Invariance.Difference(parStem1, op.Result));

            // Serial == parallel
            gParallel.SerialOnThisThread = true;
            try {
                var opSerStem = new MeshMiteredOffset {
                    Mesh = new DMesh3(stem),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.12,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(opSerStem.Compute() && opSerStem.Status == MeshMiteredOffset.OffsetStatus.Success, opSerStem.Error);
                Assert.Equal("", Invariance.Difference(parStem1, opSerStem.Result));

                var opSerCav = new MeshMiteredOffset {
                    Mesh = new DMesh3(cavity),
                    Mode = MeshMiteredOffset.OffsetModes.Outward,
                    Distance = 0.12,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(opSerCav.Compute() && opSerCav.Status == MeshMiteredOffset.OffsetStatus.Success, opSerCav.Error);
                Assert.Equal("", Invariance.Difference(parCav1, opSerCav.Result));

                var opSerEmpty = new MeshMiteredOffset {
                    Mesh = new DMesh3(torus),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.12,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.True(opSerEmpty.Compute() && opSerEmpty.Status == MeshMiteredOffset.OffsetStatus.Empty, opSerEmpty.Error);
            } finally {
                gParallel.SerialOnThisThread = false;
            }
        }

        [Fact]
        public void InwardDeepOffset_InsideOutThinSolid_StillRefusesInsideOut()
        {
            // 1. Positive-total-signed-volume composite mesh (passes signed-volume pre-check!): a valid thin torus
            //    plus a smaller disjoint inverted thin torus. Both minorR = 0.04 (probed by ExactWindingCache)
            //    and ultra-thin minorR = 0.01 (covered entirely by CoveredEmit so ProvedInwardEmpty reaches the
            //    ExactMeshBoolean workInsideOut pre-check) MUST still refuse with InsideOut.
            foreach (double invR in new[] { 0.04, 0.01 }) {
                DMesh3 composite = MakeThinTorus(majorSegs: 10, minorSegs: 8, majorR: 1.0, minorR: 0.05);
                DMesh3 invSmall = MakeThinTorus(majorSegs: 8, minorSegs: 6, majorR: 0.5, minorR: invR);
                invSmall.ReverseOrientation();
                MeshEditor.Append(composite, invSmall);
                Assert.True(Invariance.Volume(composite) > 0.0, "composite signed volume must be > 0");
                var op = new MeshMiteredOffset {
                    Mesh = composite,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.15,
                    MiterLimit = 4.0,
                    MaxPieces = 50000
                };
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.InsideOut, op.Status);
            }
        }

        [Fact]
        public void InwardDeepOffset_SelfOverlappingThinShells_StillResolvesAndMatchesContract()
        {
            // Case A: thick overlap slab (0.10 > leaf size, caught by ExactWindingCache wn == 2)
            // Case B: ultra-thin overlap slab (0.005 < depth-7 leaf size, so ProvedInwardEmpty reaches the
            //         ExactMeshBoolean workOutside01 pre-check and resolves self-overlap before returning Empty!).
            var cases = new (double zMid0, double zMid1, double d, double expectedDepth)[] {
                (0.20, 0.10, 0.12, 0.06),
                (0.24, 0.235, 0.14, 0.02),
            };
            foreach (var (zA1, zB0, d, expectedDepth) in cases) {
                DMesh3 a = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, 0.0), new Vector3d(0.5, 0.5, zA1), 1);
                DMesh3 b = QuadBooleanScenarioShapes.Box(new Vector3d(-0.5, -0.5, zB0), new Vector3d(0.5, 0.5, 0.30), 1);
                MeshEditor.Append(a, b);
                var op = new MeshMiteredOffset {
                    Mesh = a,
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = d,
                    MiterLimit = 4.0
                };
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
                AssertCleanSolid(op.Result, $"self-overlapping thin shells ({zA1},{zB0})");
                AxisAlignedBox3d rb = op.Result.CachedBounds;
                Assert.True(Math.Abs(rb.Depth - expectedDepth) < 1e-4, $"expected surviving z-depth ~{expectedDepth}, got {rb.Depth}");
            }
        }

        [Fact]
        public void OctreeCertifiedDrop_CancellationDuringOctreeAndEmptyProof_CancelsCleanlyAndReuses()
        {
            DMesh3 torus = MakeThinTorus(majorSegs: 16, minorSegs: 10, majorR: 1.0, minorR: 0.08);
            DMesh3 cavity = MakeBlockWithSmallSphericalCavity(edgeVertices: 3, cavityRadius: 0.06);

            using (var cts = new System.Threading.CancellationTokenSource()) {
                cts.Cancel();
                var op = new MeshMiteredOffset {
                    Mesh = new DMesh3(torus),
                    Mode = MeshMiteredOffset.OffsetModes.Inward,
                    Distance = 0.12,
                    MiterLimit = 4.0,
                    MaxPieces = 50000,
                    Cancellation = cts.Token
                };
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);

                // Reuse the exact same instance without cancellation: must prove Empty cleanly.
                op.Cancellation = System.Threading.CancellationToken.None;
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Empty, op.Status);

                // Cancel on Outward cavity, then reuse cleanly.
                op.Mesh = new DMesh3(cavity);
                op.Mode = MeshMiteredOffset.OffsetModes.Outward;
                op.Distance = 0.12;
                op.Cancellation = cts.Token;
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Cancelled, op.Status);

                op.Cancellation = System.Threading.CancellationToken.None;
                Assert.True(op.Compute(), op.Error);
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, op.Status);
                AssertCleanSolid(op.Result, "post-cancel reused cavity");
            }
        }
    }
}
