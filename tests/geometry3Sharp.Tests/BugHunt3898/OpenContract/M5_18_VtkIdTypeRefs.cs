using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    // Open contract (#3898): the documentation does not settle this case; the expected value is a proposal.
    public class M5_18_VtkIdTypeRefs
    {
        // TetMeshReader reads the cell refs named "ref" (class comment, which names no restriction on the data type).
        // vtkIdType is the type name VTK writes into legacy files for its integer id arrays.
        [Fact]
        public void RefsOfTypeVtkIdType_AreRead()
        {
            string text = "# vtk DataFile Version 4.2\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n" +
                "CELLS 2 9\n4 0 1 2 3\n3 0 2 1\nCELL_TYPES 2\n10\n5\n" +
                "CELL_DATA 2\nSCALARS ref vtkIdType 1\nLOOKUP_TABLE default\n11 7\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }
    }
}
