using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_17_VtkRefsAfterOtherAttribute
    {
        // TetMeshReader reads the cell refs named "ref" (class comment). The VTK legacy format allows several attributes in
        // CELL_DATA, among them COLOR_SCALARS name nValues, LOOKUP_TABLE name size (RGBA rows) and
        // TEXTURE_COORDINATES name dim type; the refs after them are still the refs of the cells.
        [Theory]
        [InlineData("COLOR_SCALARS paint 3\n1 0 0\n0 1 0\n")]
        [InlineData("LOOKUP_TABLE paint 2\n1 0 0 1\n0 1 0 1\n")]
        [InlineData("TEXTURE_COORDINATES tc 2 float\n0 0\n1 1\n")]
        [InlineData("SCALARS q double 1\nLOOKUP_TABLE default\n1 2\nMETADATA\nINFORMATION 0\n\n")]
        public void OtherAttributeBeforeRefs_RefsAreRead(string attribute)
        {
            string text = "# vtk DataFile Version 4.2\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n" +
                "CELLS 2 9\n4 0 1 2 3\n3 0 2 1\nCELL_TYPES 2\n10\n5\n" +
                "CELL_DATA 2\n" + attribute + "SCALARS ref int 1\nLOOKUP_TABLE default\n11 7\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }
    }
}
