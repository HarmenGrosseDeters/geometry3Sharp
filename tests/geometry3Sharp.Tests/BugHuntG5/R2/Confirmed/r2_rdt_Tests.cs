using g3;
using gs;
using Xunit;

namespace g3.Tests.BugHuntG5.R2
{
    public class R2_RemoveDuplicateTriangles_Tests
    {
        private static int AppendTri(DMesh3 mesh, Vector3d a, Vector3d b, Vector3d c)
        {
            int va = mesh.AppendVertex(a);
            int vb = mesh.AppendVertex(b);
            int vc = mesh.AppendVertex(c);
            return mesh.AppendTriangle(va, vb, vc);
        }

        [Fact]
        public void Apply_ZeroVertexTolerance_RemovesExactDuplicates()
        {
            DMesh3 singleCellMesh = new DMesh3();
            int t0 = AppendTri(singleCellMesh, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            int t1 = AppendTri(singleCellMesh, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));

            RemoveDuplicateTriangles opSingle = new RemoveDuplicateTriangles(singleCellMesh);
            opSingle.VertexTolerance = 0.0;
            Assert.True(opSingle.Apply());
            Assert.Equal(0.0, opSingle.EffectiveVertexTolerance);
            Assert.Equal(1, opSingle.Removed);
            Assert.Equal(1, singleCellMesh.TriangleCount);
            Assert.Equal(3, singleCellMesh.VertexCount);
            Assert.True(singleCellMesh.IsTriangle(t0));
            Assert.False(singleCellMesh.IsTriangle(t1));

            DMesh3 multiCellMesh = new DMesh3();
            int m0 = AppendTri(multiCellMesh, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            int m1 = AppendTri(multiCellMesh, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            int m2 = AppendTri(multiCellMesh, new Vector3d(5, 0, 0), new Vector3d(6, 0, 0), new Vector3d(5, 1, 0));

            RemoveDuplicateTriangles opMulti = new RemoveDuplicateTriangles(multiCellMesh);
            opMulti.VertexTolerance = 0.0;
            Assert.True(opMulti.Apply());
            Assert.Equal(0.0, opMulti.EffectiveVertexTolerance);
            Assert.Equal(1, opMulti.Removed);
            Assert.Equal(2, multiCellMesh.TriangleCount);
            Assert.Equal(6, multiCellMesh.VertexCount);
            Assert.True(multiCellMesh.IsTriangle(m0));
            Assert.False(multiCellMesh.IsTriangle(m1));
            Assert.True(multiCellMesh.IsTriangle(m2));
        }

        [Fact]
        public void Apply_NegativeVertexTolerance_IsConsistentAcrossCellsAndScale()
        {
            DMesh3 mesh = new DMesh3();
            AppendTri(mesh, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            AppendTri(mesh, new Vector3d(64, 0, 0), new Vector3d(65, 0, 0), new Vector3d(64, 1, 0));

            int pairA1 = AppendTri(mesh, new Vector3d(10.50, 5, 0), new Vector3d(11.50, 5, 0), new Vector3d(10.50, 6, 0));
            int pairA2 = AppendTri(mesh, new Vector3d(10.52, 5, 0), new Vector3d(11.52, 5, 0), new Vector3d(10.52, 6, 0));

            int pairB1 = AppendTri(mesh, new Vector3d(10.99, 10, 0), new Vector3d(11.99, 10, 0), new Vector3d(10.99, 11, 0));
            int pairB2 = AppendTri(mesh, new Vector3d(11.01, 10, 0), new Vector3d(12.01, 10, 0), new Vector3d(11.01, 11, 0));

            RemoveDuplicateTriangles op = new RemoveDuplicateTriangles(mesh);
            op.VertexTolerance = -0.05;
            Assert.True(op.Apply());
            Assert.True(mesh.IsTriangle(pairA1));
            Assert.True(mesh.IsTriangle(pairB1));
            Assert.Equal(mesh.IsTriangle(pairA2), mesh.IsTriangle(pairB2));

            DMesh3 pairAlone = new DMesh3();
            AppendTri(pairAlone, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            AppendTri(pairAlone, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            RemoveDuplicateTriangles opAlone = new RemoveDuplicateTriangles(pairAlone);
            opAlone.VertexTolerance = -0.05;
            Assert.True(opAlone.Apply());

            DMesh3 pairWithDistant = new DMesh3();
            AppendTri(pairWithDistant, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            AppendTri(pairWithDistant, new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0));
            AppendTri(pairWithDistant, new Vector3d(10, 0, 0), new Vector3d(11, 0, 0), new Vector3d(10, 1, 0));
            RemoveDuplicateTriangles opWithDistant = new RemoveDuplicateTriangles(pairWithDistant);
            opWithDistant.VertexTolerance = -0.05;
            Assert.True(opWithDistant.Apply());

            Assert.Equal(opAlone.Removed, opWithDistant.Removed);
        }
    }
}
