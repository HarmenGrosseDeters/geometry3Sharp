using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_21_MeditFreeFormatCount
    {
        // Medit ASCII files are free format: a keyword and its count are separated by white space, a space or a line end,
        // and # starts a comment that runs to the end of the line. The reader takes "Dimension 3" in both forms.
        [Theory]
        [InlineData("Vertices 4\n")]
        [InlineData("Vertices\n4 # number of vertices\n")]
        public void CountInFreeFormat_FileIsRead(string vertices)
        {
            string text = "MeshVersionFormatted 2\nDimension 3\n" + vertices + "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n" +
                "Tetrahedra\n1\n1 2 3 4 9\nEnd\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Equal(new[] { 9 }, r.TetRefs);
        }
    }
}
