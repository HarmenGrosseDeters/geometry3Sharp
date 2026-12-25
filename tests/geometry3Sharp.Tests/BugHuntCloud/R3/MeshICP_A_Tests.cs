using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshICP_A_Tests
    {
        static void AddPlate(DMesh3 mesh, double size, double z)
        {
            int a = mesh.AppendVertex(new Vector3d(0, 0, z));
            int b = mesh.AppendVertex(new Vector3d(size, 0, z));
            int c = mesh.AppendVertex(new Vector3d(size, size, z));
            int d = mesh.AppendVertex(new Vector3d(0, size, z));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(a, c, d);
        }

        static DMesh3 Points(double size, double z)
        {
            var mesh = new DMesh3();
            mesh.AppendVertex(new Vector3d(0.25 * size, 0.25 * size, z));
            mesh.AppendVertex(new Vector3d(0.75 * size, 0.25 * size, z));
            mesh.AppendVertex(new Vector3d(0.75 * size, 0.75 * size, z));
            mesh.AppendVertex(new Vector3d(0.25 * size, 0.75 * size, z));
            return mesh;
        }

        [Fact]
        public void Error_IsTheMeanDistanceOfTheReturnedAlignment()
        {
            var target = new DMesh3();
            AddPlate(target, 1024, 0);
            DMesh3 source = Points(1024, 0.0078125 * 0.75);
            var icp = new MeshICP(source, new DMeshAABBTree3(target, true));
            icp.Solve();
            Assert.True(icp.Converged);

            var aligned = new DMesh3(source);
            icp.UpdateVertices(aligned);
            double sum = 0;
            foreach (int vid in aligned.VertexIndices())
                sum += System.Math.Abs(aligned.GetVertex(vid).z);
            double mean = sum / aligned.VertexCount;
            Assert.True(mean < 1e-12, "aligned points are off the plate by " + mean);
            Assert.True(System.Math.Abs(icp.Error - mean) < 1e-9, "Error " + icp.Error + ", mean distance " + mean);
        }

        [Fact]
        public void Solve_WithoutUpdate_DoesNotStartFromThePreviousSolution()
        {
            var target = new DMesh3();
            AddPlate(target, 1, 0);
            AddPlate(target, 1, -0.5);
            var tree = new DMeshAABBTree3(target, true);
            DMesh3 source = Points(1, 0.375);
            var icp = new MeshICP(source, tree);
            icp.Solve();
            icp.UpdateVertices(source);
            foreach (int vid in source.VertexIndices())
                Assert.True(System.Math.Abs(source.GetVertex(vid).z) < 1e-12);

            icp.Solve(false);
            Assert.True(icp.Translation.Length < 1e-12, "the source lies on the target, translation " + icp.Translation);
        }
    }
}
