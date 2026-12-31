using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// A cancel first seen during or after the post-processing makes Solidify.Compute() false with no result (the Boolean got it in #1818),
    /// also a CancelF that is true only once (the post-processing consumes it), and it is not reported as an empty result.
    /// </summary>
    public class MeshWindingNumberSolidifyCancelTests
    {
        // extent 1.5: inside [1, 2), so that Compute() runs on the mesh as it is and PhaseMilliseconds of the instance fills while it runs
        static DMesh3 Slab(double thickness)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.75, 0.75, thickness / 2), new Vector3d(0.75, 0.75, thickness / 2)) };
            g.Generate();
            return g.MakeDMesh();
        }

        static MeshWindingNumberSolidify Op(double thickness) =>
            new MeshWindingNumberSolidify(Slab(thickness)) { GridResolution = 24, CleanupResult = true, ReduceTolerance = 0.1 };

        [Theory]
        [InlineData("cleanup", false)]
        [InlineData("reduce", false)]
        [InlineData("cleanup", true)]
        [InlineData("reduce", true)]
        public void CancelFirstSeenInPostProcessing_IsFalse_WithoutResult(string phase, bool oneShot)
        {
            var op = Op(0.5);
            bool fired = false;
            op.CancelF = () => {
                if (!op.PhaseMilliseconds.ContainsKey(phase)) return false;
                if (oneShot && fired) return false;
                fired = true;
                return true;
            };
            Assert.False(op.Compute());
            Assert.True(fired);
            Assert.Null(op.Result);
            Assert.Equal("cancelled", op.ResultReason);
        }

        // a thin foil gives an empty contour: a cancel seen in the post-processing is a cancel, not "result empty"
        [Fact]
        public void CancelOnAThinFoil_IsNotReportedAsAnEmptyResult()
        {
            var op = Op(0.005);
            bool fired = false;
            op.CancelF = () => {
                if (fired || !op.PhaseMilliseconds.ContainsKey("cleanup")) return false;
                fired = true;
                return true;
            };
            Assert.False(op.Compute());
            Assert.True(fired);
            Assert.Null(op.Result);
            Assert.NotEqual(MeshWindingNumberSolidify.EmptyResult, op.ResultReason);
        }

        [Fact]
        public void NoCancel_IsASolid_AndTheInstanceIsReusableAfterACancel_AndNullCancelFIsNotCancelled()
        {
            var op = Op(0.5);
            Assert.True(op.Compute());
            Assert.True(op.Result.TriangleCount > 0 && Invariance.AllFinite(op.Result));
            Assert.Equal("", MeshRobustRepair.NotCleanReasons(op.Result));
            DMesh3 first = op.Result;

            bool cancel = true;
            op.CancelF = () => cancel;
            Assert.False(op.Compute());
            Assert.Null(op.Result);
            cancel = false;
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));

            op.CancelF = null;
            Assert.True(op.Compute());
            Assert.Equal("", Invariance.Difference(first, op.Result));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void CancelInsideDualContouringGenerateUniform_ReturnsFalseWithoutResult(bool oneShot)
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.6 };
            var dc = new DualContouring {
                Implicit = sphere,
                IsoValue = 0,
                InsideIsLess = true,
                Bounds = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1)),
                CellSize = 0.08,
                Simplify = false,
                ParallelCompute = true
            };
            dc.FindCrossings();
            int baselinePolls = 0;
            dc.CancelF = () => { System.Threading.Interlocked.Increment(ref baselinePolls); return false; };
            dc.Generate();
            Assert.NotNull(dc.Mesh);
            Assert.True(baselinePolls > 20, "expected many polls inside generate_uniform, got " + baselinePolls);

            int target = Math.Max(2, baselinePolls / 2);
            int polls = 0;
            int fired = 0;
            dc.FindCrossings();
            dc.CancelF = () => {
                int p = System.Threading.Interlocked.Increment(ref polls);
                if (p < target) return false;
                if (oneShot && System.Threading.Interlocked.Exchange(ref fired, 1) != 0) return false;
                System.Threading.Interlocked.Exchange(ref fired, 1);
                return true;
            };
            dc.Generate();
            Assert.Equal(1, fired);
            Assert.Null(dc.Mesh);
            Assert.False(dc.SelfIntersectionFree);

            var opBase = new MeshWindingNumberSolidify(Slab(0.5)) { GridResolution = 24, CleanupResult = true, ReduceTolerance = 0.1 };
            int opBasePolls = 0;
            opBase.CancelF = () => {
                if (!opBase.PhaseMilliseconds.ContainsKey("contour"))
                    System.Threading.Interlocked.Increment(ref opBasePolls);
                return false;
            };
            Assert.True(opBase.Compute());
            Assert.True(opBasePolls > 20, "expected many polls inside DualContouring via Solidify, got " + opBasePolls);

            var op = new MeshWindingNumberSolidify(Slab(0.5)) { GridResolution = 24, CleanupResult = true, ReduceTolerance = 0.1 };
            int opPolls = 0;
            int opTarget = Math.Max(2, opBasePolls / 2);
            int opFired = 0;
            op.CancelF = () => {
                if (op.PhaseMilliseconds.ContainsKey("contour")) return false;
                if (System.Threading.Interlocked.Increment(ref opPolls) < opTarget) return false;
                if (oneShot && System.Threading.Interlocked.Exchange(ref opFired, 1) != 0) return false;
                System.Threading.Interlocked.Exchange(ref opFired, 1);
                return true;
            };
            Assert.False(op.Compute());
            Assert.Equal(1, opFired);
            Assert.Null(op.Result);
            Assert.Equal("cancelled", op.ResultReason);
            Assert.False(op.PhaseMilliseconds.ContainsKey("cleanup"));
        }
    }
}
