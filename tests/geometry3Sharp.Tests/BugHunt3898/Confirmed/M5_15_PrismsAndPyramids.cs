using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_15_PrismsAndPyramids
    {
        // TetMeshReadStatus.UnsupportedFormat: "unsupported dataset/element layout" (hexahedra are answered like that).
        // The solid is a prism (volume 1/2) with a tetrahedron (volume 1/6) on top; a tet mesh of 1/6 with the status Ok
        // has lost three quarters of the volume without a word.
        [Theory]
        [InlineData(TetMeshWriter.Format.Msh22)]
        [InlineData(TetMeshWriter.Format.Msh41)]
        [InlineData(TetMeshWriter.Format.Vtk)]
        public void PrismBesideTet_IsNotDroppedAsOk(TetMeshWriter.Format format)
        {
            string[] p = { "0 0 0", "1 0 0", "0 1 0", "0 0 1", "1 0 1", "0 1 1", "0 0 2" };
            string xyz = string.Join("\n", p) + "\n", text;
            if (format == TetMeshWriter.Format.Msh22) {
                text = "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n7\n";
                for (int i = 0; i < 7; ++i) text += (i + 1) + " " + p[i] + "\n";
                text += "$EndNodes\n$Elements\n2\n1 6 2 1 1 1 2 3 4 5 6\n2 4 2 1 1 4 5 6 7\n$EndElements\n";
            } else if (format == TetMeshWriter.Format.Msh41)
                text = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 7 1 7\n3 1 0 7\n1\n2\n3\n4\n5\n6\n7\n" + xyz +
                    "$EndNodes\n$Elements\n2 2 1 2\n3 1 6 1\n1 1 2 3 4 5 6\n3 1 4 1\n2 4 5 6 7\n$EndElements\n";
            else
                text = "# vtk DataFile Version 3.0\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 7 double\n" + xyz +
                    "CELLS 2 12\n6 0 1 2 3 4 5\n4 3 4 5 6\nCELL_TYPES 2\n13\n10\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), format);
            Assert.True(r.Status == TetMeshReadStatus.UnsupportedFormat, "status " + r.Status + ", message '" + r.Message + "'");
        }

        // A pyramid (volume 1/3, VTK cell type 14, 5 nodes) with a tetrahedron on one side.
        [Fact]
        public void PyramidBesideTet_IsNotDroppedAsOk()
        {
            string text = "# vtk DataFile Version 3.0\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 6 double\n" +
                "0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n0 -1 0\nCELLS 2 11\n5 0 1 2 3 4\n4 0 5 1 4\nCELL_TYPES 2\n14\n10\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Vtk);
            Assert.True(r.Status == TetMeshReadStatus.UnsupportedFormat, "status " + r.Status + ", message '" + r.Message + "'");
        }
    }
}
