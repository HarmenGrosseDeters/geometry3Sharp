// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The two Inward timeout classes of the certified octree drop (#2363), public API only so that
    /// tools/new_tests_on_base.py compiles this file against the base library and sees both fail there
    /// (piece budget exceeded). Everything that needs the Outward opt-in or internals is in the other octree test files.
    /// </summary>
    public class MeshMiteredOffsetTests_OctreeCertifiedDropTimeoutClasses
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
    }
}
