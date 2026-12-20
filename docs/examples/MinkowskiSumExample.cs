// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Numerics;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact 3D Minkowski sum (<see cref="ExactMeshMinkowskiSum"/>):
    /// (a) Path 1 (<see cref="ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex"/>): unit cube ⊕ unit cube
    /// with exact pre-rounding rational volume <c>8/1</c>, and
    /// (b) Path 2b (<see cref="ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep"/>): non-convex L-shape ⊕ cube
    /// with exact pre-rounding rational volume <c>325/64</c>.
    /// </summary>
    public static class MinkowskiSumExample
    {
        /// <summary>Summary returned by <see cref="Run()"/>.</summary>
        public sealed class Result
        {
            public ExactMeshMinkowskiSum.MinkowskiStatus ConvexStatus;
            public ExactMeshMinkowskiSum.ExecutionPaths ConvexPath;
            public BigInteger ConvexExactVolumeNum;
            public BigInteger ConvexExactVolumeDen;
            public DMesh3 ConvexMesh;

            public ExactMeshMinkowskiSum.MinkowskiStatus PatchSweepStatus;
            public ExactMeshMinkowskiSum.ExecutionPaths PatchSweepPath;
            public BigInteger PatchSweepExactVolumeNum;
            public BigInteger PatchSweepExactVolumeDen;
            public DMesh3 PatchSweepMesh;
        }

        /// <summary>Run both exact execution paths on procedural cube and L-shape operands.</summary>
        public static Result Run()
        {
            DMesh3 unitCube = MakeBox(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5));
            var opConvex = new ExactMeshMinkowskiSum(unitCube, unitCube);
            opConvex.Compute();

            DMesh3 lshape = MakeLShape();
            DMesh3 tool = MakeBox(new Vector3d(0, 0, 0), new Vector3d(0.25, 0.25, 0.25));
            var opPatch = new ExactMeshMinkowskiSum(lshape, tool) {
                UnionMode = ExactMeshMinkowskiSum.UnionModes.SingleArrangement
            };
            opPatch.Compute();

            return new Result {
                ConvexStatus = opConvex.Status,
                ConvexPath = opConvex.ExecutionPath,
                ConvexExactVolumeNum = opConvex.ExactVolumeNumerator,
                ConvexExactVolumeDen = opConvex.ExactVolumeDenominator,
                ConvexMesh = opConvex.Result,

                PatchSweepStatus = opPatch.Status,
                PatchSweepPath = opPatch.ExecutionPath,
                PatchSweepExactVolumeNum = opPatch.ExactVolumeNumerator,
                PatchSweepExactVolumeDen = opPatch.ExactVolumeDenominator,
                PatchSweepMesh = opPatch.Result
            };
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d extents = 0.5 * (max - min);
            return new GridBox3Generator {
                Box = new Box3d(center, extents),
                EdgeVertices = 1
            }.Generate().MakeDMesh();
        }

        static DMesh3 MakeLShape()
        {
            DMesh3 a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 1, 1));
            DMesh3 b = MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            op.Compute();
            return op.Result;
        }
    }
}
