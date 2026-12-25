using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class MeshIOUtilOpenContractTests
    {
        // io/MeshIOUtil.cs: FormatCoordinate(1.5, -1) delegates to FormatFixed -> (1.5).ToString("F-1", Inv),
        // which .NET parses as a custom numeric format string and silently returns literal "F-1".
        [Fact]
        public void S03_FormatCoordinate_NegativeDigits_DoesNotProduceNonNumericFormatLiteral()
        {
            string formatted = null;
            bool threw = false;
            try {
                formatted = MeshIOUtil.FormatCoordinate(1.5, -1);
            } catch (ArgumentException) {
                threw = true;
            } catch (FormatException) {
                threw = true;
            }

            if (!threw) {
                double parsed;
                bool ok = MeshIOUtil.TryParseDouble(formatted, out parsed);
                Assert.True(ok && !double.IsNaN(parsed) && !double.IsInfinity(parsed),
                    "FormatCoordinate(1.5, -1) silently returned non-numeric text: " + formatted);
            }
        }

        // io/MeshIOUtil.cs: CheckFinite(..., attributes: true, ...) ignores WriteMesh.UVs (DenseUVMesh),
        // letting non-finite OBJ UV layers pass through OBJWriter / StandardMeshWriter with IOCode.Ok.
        [Fact]
        public void S04_CheckFinite_RejectsNonFiniteSeparateUVLayer()
        {
            DMesh3 mesh = new DMesh3(false, false, false, false);
            mesh.AppendVertex(new Vector3d(0, 0, 0));
            mesh.AppendVertex(new Vector3d(1, 0, 0));
            mesh.AppendVertex(new Vector3d(0, 1, 0));
            mesh.AppendTriangle(0, 1, 2);

            DenseUVMesh uvs = new DenseUVMesh();
            uvs.AppendUV(new Vector2f(float.NaN, 0f));
            uvs.AppendUV(new Vector2f(1f, 0f));
            uvs.AppendUV(new Vector2f(0f, 1f));
            uvs.TriangleUVs.Add(new Index3i(0, 1, 2));

            WriteMesh wm = new WriteMesh(mesh);
            wm.UVs = uvs;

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
        }

        // io/MeshIOUtil.cs: PolyMeshIO.WritePLY with doublePrecision: false casts finite double 1e100 to
        // float.PositiveInfinity, writes "Infinity", and returns IOCode.Ok, producing a PLY that ReadPLY rejects.
        [Fact]
        public void S13_PolyMeshIO_WritePLY_FloatOverflowFromFiniteDouble_DoesNotSilentlyProduceUnreadableFile()
        {
            DPolyMesh mesh = new DPolyMesh();
            mesh.AppendVertex(1e100, 0, 0);
            mesh.AppendVertex(0, 1, 0);
            mesh.AppendVertex(0, 0, 1);
            mesh.AppendTriangle(0, 1, 2);

            StringWriter sw = new StringWriter(CultureInfo.InvariantCulture);
            IOWriteResult wr = PolyMeshIO.WritePLY(sw, mesh, doublePrecision: false);
            if (wr.code == IOCode.Ok) {
                byte[] bytes = Encoding.ASCII.GetBytes(sw.ToString());
                DPolyMesh read;
                using (BinaryReader br = new BinaryReader(new MemoryStream(bytes))) {
                    IOReadResult rr = PolyMeshIO.ReadPLY(br, ReadOptions.Defaults, out read);
                    Assert.Equal(IOCode.Ok, rr.code);
                }
            }
        }
    }
}
