using System.Globalization;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class MeshIOUtilConfirmedTests
    {
        static DPolyMesh MakeSingleTriangle(int group)
        {
            DPolyMesh m = new DPolyMesh();
            m.AppendVertex(0, 0, 0);
            m.AppendVertex(1, 0, 0);
            m.AppendVertex(0, 1, 0);
            m.AppendTriangle(0, 1, 2, group);
            return m;
        }

        // io/MeshIOUtil.cs: PolyMeshIO.WriteOBJ initializes sentinel `int group = int.MinValue`,
        // silently omitting "g mmGroup-2147483648" when the first writable face has group int.MinValue.
        [Fact]
        public void S06_PolyMeshIO_WriteOBJ_FirstFaceGroupIntMinValue_RoundTrips()
        {
            DPolyMesh mesh = new DPolyMesh();
            mesh.AppendVertex(0, 0, 0);
            mesh.AppendVertex(1, 0, 0);
            mesh.AppendVertex(0, 1, 0);
            mesh.AppendVertex(1, 1, 0);
            mesh.AppendTriangle(0, 1, 2, int.MinValue);
            mesh.AppendTriangle(1, 3, 2, 5);

            StringWriter sw = new StringWriter(CultureInfo.InvariantCulture);
            IOWriteResult wr = PolyMeshIO.WriteOBJ(sw, mesh);
            Assert.Equal(IOCode.Ok, wr.code);

            DPolyMesh read;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(sw.ToString()), ReadOptions.Defaults, out read);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(read);
            Assert.Equal(2, read.FaceCount);
            Assert.Equal(int.MinValue, read.GetFaceGroup(0));
            Assert.Equal(5, read.GetFaceGroup(1));
        }

        // io/MeshIOUtil.cs + io/PLYReader.cs: PolyMeshIO.WritePLY writes int.MinValue as property int face_group,
        // but PolyMeshIO.ReadPLY (via PLYReader's Math.Abs(scalar) <= int.MaxValue check) silently turns it into 0.
        [Fact]
        public void S07_PolyMeshIO_PLY_FaceGroupIntMinValue_RoundTripsAsciiAndBinary()
        {
            DPolyMesh mesh = MakeSingleTriangle(int.MinValue);

            // ASCII PLY round-trip
            StringWriter sw = new StringWriter(CultureInfo.InvariantCulture);
            Assert.Equal(IOCode.Ok, PolyMeshIO.WritePLY(sw, mesh, true).code);
            byte[] asciiBytes = Encoding.ASCII.GetBytes(sw.ToString());
            DPolyMesh readAscii;
            using (BinaryReader br = new BinaryReader(new MemoryStream(asciiBytes))) {
                IOReadResult rr = PolyMeshIO.ReadPLY(br, ReadOptions.Defaults, out readAscii);
                Assert.Equal(IOCode.Ok, rr.code);
            }
            Assert.NotNull(readAscii);
            Assert.Equal(1, readAscii.FaceCount);
            Assert.Equal(int.MinValue, readAscii.GetFaceGroup(0));

            // Binary PLY round-trip
            MemoryStream ms = new MemoryStream();
            using (BinaryWriter bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                Assert.Equal(IOCode.Ok, PolyMeshIO.WritePLY(bw, mesh, true).code);
            }
            ms.Position = 0;
            DPolyMesh readBin;
            using (BinaryReader br = new BinaryReader(ms)) {
                IOReadResult rr = PolyMeshIO.ReadPLY(br, ReadOptions.Defaults, out readBin);
                Assert.Equal(IOCode.Ok, rr.code);
            }
            Assert.NotNull(readBin);
            Assert.Equal(1, readBin.FaceCount);
            Assert.Equal(int.MinValue, readBin.GetFaceGroup(0));
        }

        // io/MeshIOUtil.cs: PolyMeshIO.ReadOBJ captures `key = tokens[0]` before calling WholeOBJLine,
        // so `v\` followed by coordinates joins into `v 1 0 0` but leaves `key == "v\\"`, silently dropping the vertex.
        [Fact]
        public void S08_PolyMeshIO_ReadOBJ_BackslashContinuationImmediatelyAfterV_ParsesVertex()
        {
            string obj =
                "v 0 0 0\n" +
                "v\\\n" +
                "1 0 0\n" +
                "v 0 1 0\n" +
                "v 1 1 0\n" +
                "f 1 2 3\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(4, mesh.VertexCount);
            Assert.Equal(new Vector3d(1, 0, 0), mesh.GetVertex(1));
            Assert.Equal(1, mesh.FaceCount);
            Assert.Equal(new int[] { 0, 1, 2 }, mesh.GetFace(0));
        }

        // io/MeshIOUtil.cs: PolyMeshIO.ReadOBJ only calls WholeOBJLine when `key[0] == 'v' || key == "f"`,
        // so `f\` followed by face indices has `key == "f\\"` and silently drops the face.
        [Fact]
        public void S09_PolyMeshIO_ReadOBJ_BackslashContinuationImmediatelyAfterF_ParsesFace()
        {
            string obj =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "v 1 1 0\n" +
                "f 1 2 3\n" +
                "f\\\n" +
                "2 3 4\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(2, mesh.FaceCount);
            Assert.Equal(new int[] { 1, 2, 3 }, mesh.GetFace(1));
        }

        // io/MeshIOUtil.cs: PolyMeshIO.ReadOBJ does not strip `#` comments from `g` lines,
        // causing `g mmGroup5 # top face` to get group 1 and `g partA # first` to split from `g partA`.
        [Fact]
        public void S10_PolyMeshIO_ReadOBJ_GroupLineWithInlineComment_StripsComment()
        {
            string obj =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "g mmGroup5 # top face\n" +
                "f 1 2 3\n" +
                "g partA # first\n" +
                "f 1 2 3\n" +
                "g partA\n" +
                "f 1 2 3\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(3, mesh.FaceCount);
            Assert.Equal(5, mesh.GetFaceGroup(0));
            Assert.Equal(mesh.GetFaceGroup(1), mesh.GetFaceGroup(2));
        }

        // io/MeshIOUtil.cs: PolyMeshIO.ReadOBJ extracts multi-token group names with `line.IndexOf(tokens[1])` from index 0,
        // matching the leading `g` keyword instead of `tokens[1]` when the group name starts with token `g`.
        [Fact]
        public void S11_PolyMeshIO_ReadOBJ_GroupNameStartingWithTokenG_IgnoresKeywordSpacing()
        {
            string obj =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "g g 1\n" +
                "f 1 2 3\n" +
                "g  g 1\n" +
                "f 1 2 3\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(2, mesh.FaceCount);
            Assert.Equal(mesh.GetFaceGroup(0), mesh.GetFaceGroup(1));
        }

        // io/MeshIOUtil.cs: PolyMeshIO.ReadOBJ trims trailing whitespace for single-word group names
        // but not for multi-word group names, splitting `g part 1` and `g part 1   ` into different groups.
        [Fact]
        public void S12_PolyMeshIO_ReadOBJ_MultiWordGroupWithTrailingSpaces_MatchesSameGroup()
        {
            string obj =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "g part 1\n" +
                "f 1 2 3\n" +
                "g part 1   \n" +
                "f 1 2 3\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(2, mesh.FaceCount);
            Assert.Equal(mesh.GetFaceGroup(0), mesh.GetFaceGroup(1));
        }
    }
}
