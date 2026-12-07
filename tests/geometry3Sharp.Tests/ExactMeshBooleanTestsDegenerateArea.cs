// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The internal degenerate area of SafeRounding (ExactMeshBoolean.RoundingDegenerateArea, #2145): MeshMiteredOffset lowers
    /// it for small offsets, whose arrangement keeps pieces of about d^2 / 2 that the default 1e-12 of the squared diagonal
    /// calls degenerate. A unit box with a box of edge t at its corner shows that the knob reaches the rounding repair.
    /// </summary>
    public class ExactMeshBooleanTestsDegenerateArea
    {
        static DMesh3 Box(Vector3d min, double size)
        {
            Vector3d h = new Vector3d(size / 2, size / 2, size / 2);
            var g = new TrivialBox3Generator { Box = new Box3d(min + h, h), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static ExactMeshBoolean UnionWithCornerBox(double t, double degenerateArea, Similarity s)
        {
            DMesh3 a = Invariance.Transformed(Box(Vector3d.Zero, 1), s);
            DMesh3 b = Invariance.Transformed(Box(new Vector3d(1 - t / 2, 1 - t / 2, 1 - t / 2), t), s);
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true, StrictRounding = true, RoundingDegenerateArea = degenerateArea
            };
            Assert.True(op.Compute(), op.Error);
            return op;
        }

        static double MaxX(DMesh3 m) => m.Vertices().Max(v => v.x);

        [Fact]
        public void Default_ContractsTheTinyCornerBox_LoweredDegenerateArea_KeepsIt()
        {
            const double t = 1e-7;      // faces of area 1e-14, below 1e-12 of the squared diagonal (3): degenerate by default
            ExactMeshBoolean byDefault = UnionWithCornerBox(t, 1e-12, Similarity.Identity);
            Assert.Equal(1e-12, new ExactMeshBoolean(new DMesh3(), new DMesh3(), ExactMeshBoolean.Operations.Union).RoundingDegenerateArea);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(byDefault.Result, checkSelfIntersections: true));
            Assert.Equal(14, byDefault.Result.TriangleCount);   // the corner box's faces were contracted as degenerate

            // below the corner box's faces (t^2 / 2 relative to diagonal^2 = 3: about 1.7e-15): the repair keeps it, and the
            // library's definition still calls it degenerate (the caller's final check decides)
            ExactMeshBoolean lowered = UnionWithCornerBox(t, 1e-4 * t * t, Similarity.Identity);
            Assert.Equal(1 + t / 2, MaxX(lowered.Result));
            Assert.Equal(36, lowered.Result.TriangleCount);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(lowered.Result, checkSelfIntersections: true));
        }

        [Fact]
        public void LoweredDegenerateArea_IsInvariantUnderPowerOfTwoScales()
        {
            const double t = 1e-7;
            DMesh3 reference = UnionWithCornerBox(t, 1e-4 * t * t, Similarity.Identity).Result;
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large }) {
                DMesh3 back = Invariance.MappedBack(UnionWithCornerBox(t, 1e-4 * t * t, s).Result, s);
                Assert.Equal("", Invariance.Difference(reference, back));
            }
        }
    }
}
