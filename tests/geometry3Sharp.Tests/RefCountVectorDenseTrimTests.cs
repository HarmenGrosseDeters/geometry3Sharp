using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class RefCountVectorDenseTrimTests
    {
        [Fact]
        public void IsDense_AfterAllocateAtReusesLastFreeSlot_ReturnsTrue()
        {
            var v = new RefCountVector();
            int a = v.allocate();
            int b = v.allocate();
            Assert.Equal(0, a);
            Assert.Equal(1, b);

            v.decrement(0);
            Assert.False(v.is_dense);

            Assert.True(v.allocate_at(0));
            Assert.Equal(2, v.count);
            Assert.Equal(2, v.max_index);
            Assert.True(v.isValid(0));
            Assert.True(v.isValid(1));
            Assert.True(v.is_dense);
        }

        [Fact]
        public void DMesh3_IsCompact_AfterInsertVertexReusesLastHole_ReturnsTrue()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            Assert.Equal(0, v0);
            Assert.Equal(1, v1);
            Assert.Equal(2, v2);
            Assert.True(mesh.IsCompactV);
            Assert.True(mesh.IsCompact);

            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(v1, false, true));
            Assert.False(mesh.IsCompactV);
            Assert.False(mesh.IsCompact);

            NewVertexInfo info = new NewVertexInfo(new Vector3d(1, 0, 0));
            Assert.Equal(MeshResult.Ok, mesh.InsertVertex(v1, ref info, bUnsafe: false));
            Assert.Equal(3, mesh.VertexCount);
            Assert.Equal(3, mesh.MaxVertexID);
            Assert.True(mesh.IsCompactV);
            Assert.True(mesh.IsCompact);
        }

        [Fact]
        public void Trim_OnSparseVector_PreservesValidCountIsDenseAndFreeList()
        {
            // Prompt contract case: allocate 10, decrement(2), trim(6)
            var v = new RefCountVector();
            for (int i = 0; i < 10; ++i)
                Assert.Equal(i, v.allocate());
            v.decrement(2);

            v.trim(6);

            Assert.Equal(6, v.max_index);
            Assert.Equal(5, v.count);
            Assert.False(v.is_dense);
            Assert.False(v.isValid(2));
            Assert.Equal(2, v.allocate());
            Assert.Equal(6, v.count);
            Assert.True(v.is_dense);

            // Also check when a hole existed only beyond the trimmed range -> dense after trim
            var v2 = new RefCountVector();
            for (int i = 0; i < 6; ++i)
                v2.allocate();
            v2.decrement(4);
            v2.trim(4);
            Assert.Equal(4, v2.max_index);
            Assert.Equal(4, v2.count);
            Assert.True(v2.is_dense);
            Assert.Equal(4, v2.allocate());

            // Multi-block sparse trim covering both SIMD vector lanes and scalar tail
            var v3 = new RefCountVector();
            for (int i = 0; i < 3000; ++i)
                v3.allocate();
            v3.decrement(17);
            v3.decrement(2047);
            v3.decrement(2499);
            v3.decrement(2800);
            v3.trim(2500);
            Assert.Equal(2500, v3.max_index);
            Assert.Equal(2497, v3.count);
            Assert.False(v3.is_dense);
            Assert.Equal(2499, v3.allocate());
            Assert.Equal(2047, v3.allocate());
            Assert.Equal(17, v3.allocate());
            Assert.True(v3.is_dense);
        }
    }
}
