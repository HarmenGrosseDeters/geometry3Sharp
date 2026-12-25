using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M5_23_MshLongComment
    {
        // Read(path): "auto-detects Gmsh 2.2 vs 4.1 for .msh". The Gmsh format allows a $Comments section anywhere,
        // also ahead of $MeshFormat, of any length.
        [Fact]
        public void LongCommentBeforeMeshFormat_VersionIsDetected()
        {
            string text = "$Comments\n";
            for (int i = 0; i < 70; ++i) text += "line " + i + "\n";
            text += "$EndComments\n$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n4\n1 0 0 0\n2 1 0 0\n3 0 1 0\n4 0 0 1\n$EndNodes\n" +
                "$Elements\n1\n1 4 2 3 3 1 2 3 4\n$EndElements\n";
            string path = Path.Combine(Path.GetTempPath(), "M5_23_" + System.Guid.NewGuid().ToString("N") + ".msh");
            try {
                File.WriteAllText(path, text);
                TetMeshReadResult r = TetMeshReader.Read(path);
                Assert.True(r.Ok, r.Status + ": " + r.Message);
                Assert.Equal(new[] { 3 }, r.TetRefs);
            } finally {
                File.Delete(path);
            }
        }
    }
}
