using System.Collections.Generic;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.MeshIOB
{
    [Trait("BugHunt", "OpenContract")]
    public class MeshIOBTests
    {
        // one triangle in group 7, written with the given options by the given writer
        static string WriteObj(OBJWriter writer, WriteOptions options)
        {
            var mesh = new DMesh3(false, false, false, true);
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int b = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int c = mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(a, b, c, 7);
            var sw = new StringWriter();
            sw.NewLine = "\n";
            IOWriteResult r = writer.Write(sw, new List<WriteMesh> { new WriteMesh(mesh) }, options);
            Assert.Equal(IOCode.Ok, r.code);
            return sw.ToString();
        }

        static WriteOptions Groups()
        {
            WriteOptions o = WriteOptions.Defaults;
            o.bWriteGroups = true;
            return o;
        }

        // PolyMeshIO: a v line that does not parse is "skipped, as in OBJReader". OBJReader refuses such a file, because a skipped
        // line shifts the index of every later vertex. Here the read is Ok and the face has other corners than the file says.
        [Fact]
        public void PolyReadObj_UnreadableVertexLine_DoesNotMoveTheFacesToOtherVertices()
        {
            // vertex 2 has two coordinates; the face uses vertices 1, 3, 4
            string obj = "v 0 0 0\nv 1 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 3 4\n";
            DPolyMesh m;
            IOReadResult r = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out m);
            if (r.code != IOCode.Ok)
                return;         // refused, as OBJReader does
            Assert.Equal(1, m.FaceCount);
            Assert.Equal(new Vector3d(0, 0, 0), m.GetVertex(m.GetFaceVertex(0, 0)));
            Assert.Equal(new Vector3d(1, 0, 0), m.GetVertex(m.GetFaceVertex(0, 1)));
            Assert.Equal(new Vector3d(1, 1, 0), m.GetVertex(m.GetFaceVertex(0, 2)));
        }
    }
}
