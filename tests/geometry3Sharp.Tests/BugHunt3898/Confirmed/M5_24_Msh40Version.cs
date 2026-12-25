using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_24_Msh40Version
    {
        // TetMeshReadStatus.UnsupportedFormat: "Binary variant, unsupported version, ..."; the reader is documented for 2.2
        // and 4.1. This is a valid MSH 4.0 file (its $Nodes header has two numbers), so the version is what is unsupported.
        [Theory]
        [InlineData("4.0 0 8")]
        [InlineData("4 0 8")]
        public void Msh40File_ReportsUnsupportedVersion(string version)
        {
            string text = "$MeshFormat\n" + version + "\n$EndMeshFormat\n$Nodes\n1 1\n1 3 0 1\n1 0 0 0\n$EndNodes\n$Elements\n0 0\n$EndElements\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Msh41);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, r.Status);
        }
    }
}
