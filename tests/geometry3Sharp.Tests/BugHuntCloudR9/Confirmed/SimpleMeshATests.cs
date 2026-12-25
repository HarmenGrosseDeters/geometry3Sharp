using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Confirmed.SimpleMeshA
{
    [Trait("BugHunt", "Confirmed")]
    public class SimpleMeshATests
    {
        // a unit square in the XY plane, no triangles yet
        static SimpleMesh Square()
        {
            var m = new SimpleMesh();
            m.AppendVertex(0, 0, 0);
            m.AppendVertex(1, 0, 0);
            m.AppendVertex(1, 1, 0);
            m.AppendVertex(0, 1, 0);
            return m;
        }

        [Fact]
        public void IsVertex_IsTriangle_InvalidID_IsFalse()
        {
            SimpleMesh m = Square();
            m.AppendTriangle(0, 1, 2);
            // DMesh3 answers false for the same ids
            Assert.False(m.IsVertex(DMesh3.InvalidID), "IsVertex(-1)");
            Assert.False(m.IsTriangle(DMesh3.InvalidID), "IsTriangle(-1)");
        }

        [Fact]
        public void Initialize_ChangesTimestamp()
        {
            SimpleMesh m = Square();
            int before = m.Timestamp;
            m.Initialize(new VectorArray3d(new double[] { 5, 0, 0, 6, 0, 0, 5, 1, 0 }), new VectorArray3i(new int[] { 0, 1, 2 }));
            Assert.Equal(3, m.VertexCount);         // the mesh is another one
            bool arrays = m.Timestamp != before;

            before = m.Timestamp;
            m.Initialize(true, true, true, true);
            Assert.Equal(0, m.VertexCount);
            bool flags = m.Timestamp != before;
            Assert.True(arrays && flags, "timestamp changed: Initialize(arrays) " + arrays + ", Initialize(flags) " + flags);
        }
    }
}
