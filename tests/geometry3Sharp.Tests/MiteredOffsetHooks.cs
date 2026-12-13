using System;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> Public access to the internal diagnostic hooks of <see cref="MeshMiteredOffset"/> for tools that reference the test project (benchmarks/MeshMiteredOffsetThingi). </summary>
    public static class MiteredOffsetHooks
    {
        /// <summary> sets <c>VerifyHook</c>: called with the boolean's result, the input and the distance (work frame) just before the result distances are verified </summary>
        public static void SetVerifyHook(MeshMiteredOffset op, Action<DMesh3, DMesh3, double> hook) { op.VerifyHook = hook; }
        /// <summary> (diagnostics) called with the boolean after its Compute and the primitive kinds of its two operands (see MeshMiteredOffset.OffsetPrimitiveKind) </summary>
        public static void SetProvenanceHook(MeshMiteredOffset op, Action<ExactMeshBoolean, byte[], byte[]> hook) { op.ArrangementProvenanceHook = snap => hook(snap.Boolean, snap.Mesh0Kinds, snap.Mesh1Kinds); }
    }
}
