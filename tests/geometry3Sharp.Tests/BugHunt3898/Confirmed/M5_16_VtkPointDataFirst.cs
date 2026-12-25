using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_16_VtkPointDataFirst
    {
        // TetMeshReader reads the cell refs named "ref" (class comment). The VTK legacy format puts no order on the two
        // attribute sections ("begin with the keywords POINT_DATA or CELL_DATA"); meshio writes POINT_DATA first.
        [Fact]
        public void CellDataAfterPointData_RefsAreRead()
        {
            string text = "# vtk DataFile Version 4.2\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n" +
                "CELLS 2 9\n4 0 1 2 3\n3 0 2 1\nCELL_TYPES 2\n10\n5\n" +
                "POINT_DATA 4\nSCALARS temperature double 1\nLOOKUP_TABLE default\n1 2 3 4\n" +
                "CELL_DATA 2\nSCALARS ref int 1\nLOOKUP_TABLE default\n11 7\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }
    }
}
