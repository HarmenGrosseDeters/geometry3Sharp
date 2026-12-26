using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class OBJReaderGroupNameTests
    {
        [Fact]
        public void Read_GroupNames_NormalizeWhitespaceAndHandleLeadingG()
        {
            string[] groupLines = {
                "g part 1",
                "g part 1 ",
                "g part 1\t",
                "g part  1",
                "g g 1",
                "g  g 1",
                "g part 1 # note",
                "g",
                "g default"
            };

            StringBuilder sb = new StringBuilder();
            for (int i = 0; i < groupLines.Length; ++i) {
                int x = i * 2;
                sb.AppendLine($"v {x} 0 0");
                sb.AppendLine($"v {x + 1} 0 0");
                sb.AppendLine($"v {x} 1 0");
            }
            for (int i = 0; i < groupLines.Length; ++i) {
                int b = i * 3 + 1;
                sb.AppendLine(groupLines[i]);
                sb.AppendLine($"f {b} {b + 1} {b + 2}");
            }

            DMesh3Builder builder = new DMesh3Builder();
            OBJReader reader = new OBJReader();
            IOReadResult res = reader.Read(new StringReader(sb.ToString()), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            DMesh3 mesh = Assert.Single(builder.Meshes);
            Assert.Equal(9, mesh.TriangleCount);

            int gPart1 = mesh.GetTriangleGroup(0);
            Assert.Equal(gPart1, mesh.GetTriangleGroup(1));
            Assert.Equal(gPart1, mesh.GetTriangleGroup(2));
            Assert.Equal(gPart1, mesh.GetTriangleGroup(3));

            int gLeadingG = mesh.GetTriangleGroup(4);
            Assert.Equal(gLeadingG, mesh.GetTriangleGroup(5));
            Assert.NotEqual(gPart1, gLeadingG);

            // Comment behind group name stays part of the name
            Assert.NotEqual(gPart1, mesh.GetTriangleGroup(6));

            // Bare "g" and "g default" share the default group
            Assert.Equal(mesh.GetTriangleGroup(7), mesh.GetTriangleGroup(8));
        }
    }
}
