using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshIOUtilTextFilesTests
    {
        private static DPolyMesh MakeSingleTrianglePolyMesh(int group)
        {
            DPolyMesh m = new DPolyMesh();
            m.AppendVertex(0, 0, 0);
            m.AppendVertex(1, 0, 0);
            m.AppendVertex(0, 1, 0);
            m.AppendTriangle(0, 1, 2, group);
            return m;
        }

        private static DMesh3 MakeUnitTriangleDMesh()
        {
            DMesh3 m = new DMesh3(false, false, false, false);
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2);
            return m;
        }

        [Fact]
        public void CheckFinite_RejectsNonFiniteSeparateUVLayer_WhenWriterWritesIt()
        {
            DMesh3 mesh = MakeUnitTriangleDMesh();

            DenseUVMesh uvs = new DenseUVMesh();
            uvs.AppendUV(new Vector2f(float.NaN, 0f));
            uvs.AppendUV(new Vector2f(1f, 0f));
            uvs.AppendUV(new Vector2f(0f, 1f));
            uvs.TriangleUVs.Add(new Index3i(0, 1, 2));

            WriteMesh wm = new WriteMesh(mesh) { UVs = uvs };

            IOWriteResult err;
            bool finite = MeshIOUtil.CheckFinite(
                new List<WriteMesh> { wm },
                WriteOptions.Defaults,
                trianglesOnly: false,
                attributes: true,
                asFloat: false,
                error: out err);

            Assert.False(finite);
            Assert.Equal(IOCode.WriterError, err.code);

            // OBJWriter refuses and writes nothing
            StringWriter objSw = new StringWriter(CultureInfo.InvariantCulture);
            IOWriteResult objRes = new OBJWriter().Write(objSw, new List<WriteMesh> { wm }, WriteOptions.Defaults);
            Assert.Equal(IOCode.WriterError, objRes.code);
            Assert.Equal(string.Empty, objSw.ToString());

            // StandardMeshWriter refuses .obj before creating a file, while .ply ignores WriteMesh.UVs and succeeds
            string dir = Path.Combine(Path.GetTempPath(), "g3_pkg2_uv_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                string objPath = Path.Combine(dir, "bad.obj");
                IOWriteResult stdObj = new StandardMeshWriter().Write(objPath, new List<WriteMesh> { wm }, WriteOptions.Defaults);
                Assert.Equal(IOCode.WriterError, stdObj.code);
                Assert.False(File.Exists(objPath));

                string plyPath = Path.Combine(dir, "ok.ply");
                IOWriteResult stdPly = new StandardMeshWriter().Write(plyPath, new List<WriteMesh> { wm }, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, stdPly.code);
                Assert.True(File.Exists(plyPath));
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void PolyMeshIO_WriteOBJ_FirstFaceGroupIntMinValue_RoundTrips()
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

        [Fact]
        public void PolyMeshIO_PLY_FaceGroupIntMinValue_RoundTripsAsciiAndBinary()
        {
            DPolyMesh mesh = MakeSingleTrianglePolyMesh(int.MinValue);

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

        [Fact]
        public void PolyMeshIO_ReadOBJ_BackslashContinuationImmediatelyAfterV_ParsesVertex()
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

        [Fact]
        public void PolyMeshIO_ReadOBJ_BackslashContinuationImmediatelyAfterF_ParsesFace()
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

        [Fact]
        public void PolyMeshIO_ReadOBJ_GroupNameStartingWithTokenG_IgnoresKeywordSpacing()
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

        [Fact]
        public void PolyMeshIO_ReadOBJ_MultiWordGroupWhitespace_NormalizesToSingleSpace()
        {
            string obj =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "g part 1\n" +
                "f 1 2 3\n" +
                "g part 1   \n" +
                "f 1 2 3\n" +
                "g part 1\t\n" +
                "f 1 2 3\n" +
                "g part  1\n" +
                "f 1 2 3\n" +
                "g part 1 # note\n" +
                "f 1 2 3\n";

            DPolyMesh mesh;
            IOReadResult rr = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out mesh);
            Assert.Equal(IOCode.Ok, rr.code);
            Assert.NotNull(mesh);
            Assert.Equal(5, mesh.FaceCount);
            int g0 = mesh.GetFaceGroup(0);
            Assert.Equal(g0, mesh.GetFaceGroup(1));
            Assert.Equal(g0, mesh.GetFaceGroup(2));
            Assert.Equal(g0, mesh.GetFaceGroup(3));
            // A comment behind a group name stays part of the name
            Assert.NotEqual(g0, mesh.GetFaceGroup(4));
        }

        [Fact]
        public void NegativeRealPrecisionDigits_AsciiStlAndOffRefuseWithWriterErrorAndWriteNothing()
        {
            DMesh3 mesh = MakeUnitTriangleDMesh();
            List<WriteMesh> meshes = new List<WriteMesh> { new WriteMesh(mesh) };

            foreach (int badDigits in new[] { -1, -5, int.MinValue }) {
                WriteOptions opts = WriteOptions.Defaults;
                opts.RealPrecisionDigits = badDigits;

                StringWriter stlSw = new StringWriter(CultureInfo.InvariantCulture);
                IOWriteResult stlRes = new STLWriter().Write(stlSw, meshes, opts);
                Assert.Equal(IOCode.WriterError, stlRes.code);
                Assert.Equal(string.Empty, stlSw.ToString());

                StringWriter offSw = new StringWriter(CultureInfo.InvariantCulture);
                IOWriteResult offRes = new OFFWriter().Write(offSw, meshes, opts);
                Assert.Equal(IOCode.WriterError, offRes.code);
                Assert.Equal(string.Empty, offSw.ToString());
            }

            // StandardMeshWriter refuses ascii .stl and .off before creating any file,
            // while formats that ignore RealPrecisionDigits (or stay readable) still succeed.
            string dir = Path.Combine(Path.GetTempPath(), "g3_pkg2_prec_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                WriteOptions negAscii = WriteOptions.Defaults;
                negAscii.RealPrecisionDigits = -1;

                string stlPath = Path.Combine(dir, "bad.stl");
                Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteMesh(stlPath, mesh, negAscii).code);
                Assert.False(File.Exists(stlPath));

                string offPath = Path.Combine(dir, "bad.off");
                Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteMesh(offPath, mesh, negAscii).code);
                Assert.False(File.Exists(offPath));

                // Binary STL, OBJ, and PLY ignore or stay readable with RealPrecisionDigits = -1
                WriteOptions negBin = WriteOptions.Defaults;
                negBin.bWriteBinary = true;
                negBin.RealPrecisionDigits = -1;
                string binStlPath = Path.Combine(dir, "ok_bin.stl");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(binStlPath, mesh, negBin).code);
                Assert.True(File.Exists(binStlPath));

                string objPath = Path.Combine(dir, "ok.obj");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(objPath, mesh, negAscii).code);
                Assert.True(File.Exists(objPath));

                string plyPath = Path.Combine(dir, "ok.ply");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteMesh(plyPath, mesh, negAscii).code);
                Assert.True(File.Exists(plyPath));
            } finally {
                Directory.Delete(dir, true);
            }
        }
    }
}
