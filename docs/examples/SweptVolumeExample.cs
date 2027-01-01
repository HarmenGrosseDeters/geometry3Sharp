using System.Collections.Generic;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Exact translational swept volume of a closed tool mesh along a piecewise-linear path (<c>M ⊕ polyline</c>):
    /// (a) a self-overlapping CNC-style slot pass evaluated via the exact positive 2-cycle and SafeRounding, and
    /// (b) direct unrounded subtraction from a workpiece via <see cref="ExactMeshSweptVolume.ToExactMesh"/> so the
    /// sweep and cut share one final rounding.
    /// </summary>
    public static class SweptVolumeExample
    {
        /// <summary> Output returned by <see cref="Run"/>. </summary>
        public sealed class Output
        {
            /// <summary> Status of the standalone swept-volume evaluation. </summary>
            public SweepStatus SweepStatus;
            /// <summary> Clean swept-volume mesh (null on failure). </summary>
            public DMesh3 Swept;
            /// <summary> Opposite-oriented triangle pairs cancelled before the exact arrangement. </summary>
            public int CancelledPairs;
            /// <summary> Status of building the unrounded world-space 2-cycle. </summary>
            public SweepStatus CycleStatus;
            /// <summary> Workpiece minus the swept volume, rounded once at the end. </summary>
            public DMesh3 CutWorkpiece;
            /// <summary> Error description from the direct subtraction boolean, or null on success. </summary>
            public string CutError;
        }

        /// <summary>
        /// Sweeps a unit box tool along a self-overlapping L-and-return path, then subtracts the unrounded sweep 2-cycle
        /// from a larger stock block in a single exact boolean.
        /// </summary>
        public static Output Run()
        {
            var tool = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 1
            }.Generate().MakeDMesh();

            // Self-overlapping path: forward in X, step in Y, return past start in X, step back to leave a notch.
            var path = new List<Vector3d>() {
                Vector3d.Zero,
                new Vector3d(3.0, 0.0, 0.0),
                new Vector3d(3.0, 0.5, 0.0),
                new Vector3d(0.0, 0.5, 0.0),
                new Vector3d(0.0, 2.0, 0.0),
            };

            var sweep = new ExactMeshSweptVolume(tool, path);
            bool ok = sweep.Compute();

            // Direct unrounded subtraction: build the closed world-space 2-cycle and subtract in one arrangement.
            var stock = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(2.0, 1.5, 0.5), new Vector3d(3.0, 2.5, 1.0)),
                EdgeVertices = 1
            }.Generate().MakeDMesh();

            ExactMesh exactSweep = sweep.ToExactMesh(out SweepStatus cycleStatus, out string cycleError);
            DMesh3 cut = null;
            string cutError = cycleError;
            if (exactSweep != null) {
                ExactMeshBoolean cutOp = ExactMesh.FromDMesh(stock).Difference(exactSweep).ToBoolean();
                if (cutOp.Compute()) {
                    cut = cutOp.Result;
                    cutError = null;
                } else {
                    cutError = cutOp.Error;
                }
            }

            return new Output() {
                SweepStatus = sweep.Status,
                Swept = ok ? sweep.Result : null,
                CancelledPairs = sweep.CancelledTrianglePairs,
                CycleStatus = cycleStatus,
                CutWorkpiece = cut,
                CutError = cutError,
            };
        }

        /// <summary>
        /// A tool that turns (experimental): a unit box beside the z axis makes a full turn. Two poses fix the short way, so a full turn needs at least three
        /// steps below 180 degrees. The result covers the ring and is larger by at most MaxExcess.
        /// </summary>
        public static ExactMeshSweptVolume RunFullTurn()
        {
            var tool = new GridBox3Generator() {
                Box = new Box3d(new Vector3d(1.5, 0.0, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                EdgeVertices = 1
            }.Generate().MakeDMesh();

            var poses = new List<Frame3d>();
            for (int i = 0; i <= 3; ++i)
                poses.Add(new Frame3d(Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 120.0 * i)));

            var sweep = new ExactMeshSweptVolume(tool, poses) { Tolerance = 0.02 };
            sweep.Compute();
            return sweep;
        }
    }
}
