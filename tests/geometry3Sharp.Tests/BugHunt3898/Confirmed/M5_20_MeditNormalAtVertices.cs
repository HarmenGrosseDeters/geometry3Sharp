using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_20_MeditNormalAtVertices
    {
        // The Medit format lists NormalAtVertices (pairs vertex, normal) as the companion of Normals, and Quadrilaterals
        // beside Triangles. Mmg writes Normals and NormalAtVertices into every mesh with normals. TetMeshReader skips Normals
        // and Tangents, so a file with both sections is a valid tet mesh.
        [Fact]
        public void NormalsWithNormalAtVertices_FileIsRead()
        {
            string text = "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n" +
                "Normals\n1\n0 0 -1\nNormalAtVertices\n1\n2 1\nTetrahedra\n1\n1 2 3 4 9\nEnd\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 9 }, r.TetRefs);
        }
    }
}
