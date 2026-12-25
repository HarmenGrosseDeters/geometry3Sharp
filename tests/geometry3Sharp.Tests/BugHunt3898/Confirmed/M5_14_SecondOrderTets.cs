using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_14_SecondOrderTets
    {
        // TetMeshReadStatus.UnsupportedFormat: "unsupported dataset/element layout" (hexahedra are answered like that).
        // The file holds one 10-node tetrahedron (Gmsh element type 11, VTK_QUADRATIC_TETRA = 24) and nothing else:
        // Ok with an empty tet list would say that the file has no volume elements.
        [Theory]
        [InlineData(TetMeshWriter.Format.Msh22)]
        [InlineData(TetMeshWriter.Format.Msh41)]
        [InlineData(TetMeshWriter.Format.Vtk)]
        public void TenNodeTet_IsNotDroppedAsOk(TetMeshWriter.Format format)
        {
            string[] p = { "0 0 0", "2 0 0", "0 2 0", "0 0 2", "1 0 0", "1 1 0", "0 1 0", "0 0 1", "0 1 1", "1 0 1" };
            string xyz = string.Join("\n", p) + "\n", text;
            if (format == TetMeshWriter.Format.Msh22) {
                text = "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n10\n";
                for (int i = 0; i < 10; ++i) text += (i + 1) + " " + p[i] + "\n";
                text += "$EndNodes\n$Elements\n1\n1 11 2 1 1 1 2 3 4 5 6 7 8 9 10\n$EndElements\n";
            } else if (format == TetMeshWriter.Format.Msh41)
                text = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 10 1 10\n3 1 0 10\n1\n2\n3\n4\n5\n6\n7\n8\n9\n10\n" + xyz +
                    "$EndNodes\n$Elements\n1 1 1 1\n3 1 11 1\n1 1 2 3 4 5 6 7 8 9 10\n$EndElements\n";
            else
                text = "# vtk DataFile Version 3.0\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 10 double\n" + xyz +
                    "CELLS 1 11\n10 0 1 2 3 4 5 6 7 9 8\nCELL_TYPES 1\n24\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), format);
            Assert.True(r.Status == TetMeshReadStatus.UnsupportedFormat || (r.Ok && r.Mesh.Tets.Count == 1),
                "status " + r.Status + " with " + (r.Mesh == null ? -1 : r.Mesh.Tets.Count) + " tets, message '" + r.Message + "'");
        }
    }
}
