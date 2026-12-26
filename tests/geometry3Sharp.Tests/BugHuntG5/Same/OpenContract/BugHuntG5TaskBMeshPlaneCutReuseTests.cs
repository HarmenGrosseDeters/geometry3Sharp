using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG5.Same.OpenContract
{
    public class BugHuntG5TaskBMeshPlaneCutReuseTests
    {
        static DMesh3 MakeBox(double minX, double minY, double minZ, double maxX, double maxY, double maxZ)
        {
            var m = new DMesh3(MeshComponents.None);
            int v0 = m.AppendVertex(new Vector3d(minX, minY, minZ));
            int v1 = m.AppendVertex(new Vector3d(maxX, minY, minZ));
            int v2 = m.AppendVertex(new Vector3d(maxX, maxY, minZ));
            int v3 = m.AppendVertex(new Vector3d(minX, maxY, minZ));
            int v4 = m.AppendVertex(new Vector3d(minX, minY, maxZ));
            int v5 = m.AppendVertex(new Vector3d(maxX, minY, maxZ));
            int v6 = m.AppendVertex(new Vector3d(maxX, maxY, maxZ));
            int v7 = m.AppendVertex(new Vector3d(minX, maxY, maxZ));
            m.AppendTriangle(v0, v2, v1); m.AppendTriangle(v0, v3, v2);
            m.AppendTriangle(v4, v5, v6); m.AppendTriangle(v4, v6, v7);
            m.AppendTriangle(v0, v1, v5); m.AppendTriangle(v0, v5, v4);
            m.AppendTriangle(v2, v3, v7); m.AppendTriangle(v2, v7, v6);
            m.AppendTriangle(v1, v2, v6); m.AppendTriangle(v1, v6, v5);
            m.AppendTriangle(v3, v0, v4); m.AppendTriangle(v3, v4, v7);
            return m;
        }

        [Fact]
        public void MeshPlaneCut_ReuseInstance_CutResetsStaleCapNotCleanAndLoopFillTriangles()
        {
            DMesh3 nested = MakeBox(-4, -4, -4, 4, 4, 4);
            new MeshEditor(nested).AppendMesh(MakeBox(-1.5, -1.5, -1.5, 1.5, 1.5, 1.5));

            var cut = new MeshPlaneCut(nested, Vector3d.Zero, Vector3d.AxisZ);
            Assert.True(cut.Cut());
            Assert.False(cut.FillHoles());
            Assert.True(cut.CapNotClean);
            Assert.NotNull(cut.LoopFillTriangles);

            DMesh3 cleanBox = MakeBox(0, 0, 0, 4, 4, 4);
            cut.Mesh = cleanBox;
            cut.PlaneOrigin = new Vector3d(2, 2, 2);
            cut.PlaneNormal = Vector3d.AxisZ;
            Assert.True(cut.Cut());

            Assert.False(cut.CapNotClean);
            Assert.Null(cut.LoopFillTriangles);
        }
    }
}
