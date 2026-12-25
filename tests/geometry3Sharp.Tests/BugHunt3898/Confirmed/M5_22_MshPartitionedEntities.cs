using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M5_22_MshPartitionedEntities
    {
        // Gmsh reference manual, MSH 4.1: a partitioned mesh has $PartitionedEntities, whose lines give tag, parent, partitions,
        // box and physical tags of the entities that the element blocks name. TetRefs is the "reference/region tag (0 when
        // unmarked)": here the volume carries the physical tag 5 and is not unmarked.
        [Fact]
        public void PartitionedMesh_KeepsThePhysicalTag()
        {
            string text = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n" +
                "$Entities\n0 0 0 1\n1 0 0 0 1 1 1 1 5 0\n$EndEntities\n" +
                "$PartitionedEntities\n1\n0\n0 0 0 1\n2 3 1 1 1 0 0 0 1 1 1 1 5 0\n$EndPartitionedEntities\n" +
                "$Nodes\n1 4 1 4\n3 2 0 4\n1\n2\n3\n4\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n$EndNodes\n" +
                "$Elements\n1 1 1 1\n3 2 4 1\n1 1 2 3 4\n$EndElements\n";
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Msh41);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(new[] { 5 }, r.TetRefs);
        }
    }
}
