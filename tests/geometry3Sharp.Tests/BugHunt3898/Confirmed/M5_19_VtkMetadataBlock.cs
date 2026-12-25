using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_19_VtkMetadataBlock
    {
        // VTK's own writer puts a METADATA block (INFORMATION n, ended by a blank line) after an array that carries
        // information keys; it is part of the legacy format since VTK 4 and holds no mesh data, so a reader skips it.
        [Fact]
        public void MetadataAfterFieldArray_FileIsRead()
        {
            string text = "# vtk DataFile Version 4.2\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n" +
                "CELLS 2 9\n4 0 1 2 3\n3 0 2 1\nCELL_TYPES 2\n10\n5\n" +
                "CELL_DATA 2\nFIELD FieldData 2\nquality 1 2 double\n0.5 0.6\nMETADATA\nINFORMATION 0\n\nref 1 2 int\n11 7\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 11 }, r.TetRefs);
        }
    }
}
