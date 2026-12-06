using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2212: the internal overload of DPolyMesh.TriangulateFace that takes the edges to avoid (own file: it does not exist on the
    /// old library, and the other tests of the issue do compile there, so that new-tests-on-base can run them)
    /// </summary>
    public class DPolyMeshAvoidEdgesTests
    {
        [Fact]
        public void TriangulateFace_EveryEarBlocked_CutsTheFirstEarAsBefore()
        {
            // a dart (a quad with a reflex corner 3): its only diagonal is 1-3, so every ear cuts it, and corner 1 is not an ear (it
            // contains vertex 3). With 1-3 avoided there is no free ear: the first ear (corner 2, the triangle 1,2,3) is cut as ever,
            // never corner 1 (the triangle 0,1,2 that contains vertex 3)
            var m = new DPolyMesh();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 2, 0), new Vector3d(2, 0, 0), new Vector3d(1, 0.5, 0) }) m.AppendVertex(p);
            m.AppendFace(new[] { 0, 1, 2, 3 });
            var plain = new List<Index3i>(); m.TriangulateFace(0, plain);
            var blocked = new List<Index3i>(); m.TriangulateFace(0, blocked, new HashSet<long> { DPolyMesh.EdgeKey(1, 3) });
            Assert.Equal(plain.Select(t => (t.a, t.b, t.c)).ToArray(), blocked.Select(t => (t.a, t.b, t.c)).ToArray());
            Assert.DoesNotContain(blocked, t => t.a == 0 && t.b == 1 && t.c == 2);
            Assert.Contains(blocked, t => t.a == 1 && t.b == 2 && t.c == 3);
        }
    }
}
