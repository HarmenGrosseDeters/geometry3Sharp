using System;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The band certificate of MeshOffset without the bound of a piece as a whole (#3894), on this thread until disposed: for tests of what happens with
    /// triangles that are NOT certified though they are right (more splitting, finer cells, repair of a part), which that bound leaves few of.
    /// </summary>
    public sealed class CentreBoundsOnly : IDisposable
    {
        public CentreBoundsOnly() { MeshOffset.CentreBoundsOnlyForTests = true; }
        public void Dispose() { MeshOffset.CentreBoundsOnlyForTests = false; }
    }
}
