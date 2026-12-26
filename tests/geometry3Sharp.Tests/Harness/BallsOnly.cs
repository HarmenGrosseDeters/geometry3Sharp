using System;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary> While it is not disposed, the check of MeshOffset for missing surface asks for the ball around a patch only, on this thread: for tests of what happens at its work limit (#3894) </summary>
    sealed class BallsOnly : IDisposable
    {
        readonly bool before = MeshOffset.BallsOnlyForTests;
        public BallsOnly() { MeshOffset.BallsOnlyForTests = true; }
        public void Dispose() { MeshOffset.BallsOnlyForTests = before; }
    }
}
