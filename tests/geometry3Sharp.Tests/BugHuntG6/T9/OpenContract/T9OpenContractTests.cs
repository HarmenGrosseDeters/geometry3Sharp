using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T9.OpenContract
{
    /// <summary>
    /// Open-contract behaviors surfaced by Wave T9 and audited by independent doubters.
    /// Kept separate from Confirmed/ because each involves an unspecified format extension,
    /// a documented scope boundary, or an already-emitted warning.
    /// </summary>
    [Trait("Category", "BugHuntG6_T9_OpenContract")]
    public class T9OpenContractTests
    {
        // OC01 (io/OBJReader.cs:305,343,459): Non-standard OBJ vertex colors extension (v x y z r g b):
        // when some vertices specify RGB and another omits RGB, OBJReader returns IOCode.Ok with 0 warnings
        // and HasPerVertexColors==true while silently dropping all vertex colors (mesh.HasVertexColors==false).
        [Fact]
        public void OC01_OBJReader_MixedVertexColors_DroppedSilentlyWhileHasPerVertexColorsTrue()
        {
            string obj = "v 0 0 0 1 0 0\nv 1 0 0 0 1 0\nv 0 1 0\nf 1 2 3\n";
            var warnings = new List<string>();
            var reader = new OBJReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new StringReader(obj), ReadOptions.Defaults, builder);

            Assert.Equal(IOCode.Ok, res.code);
            Assert.True(builder.Meshes[0].HasVertexColors || warnings.Count > 0,
                $"All vertex colors dropped silently: HasVertexColors={builder.Meshes[0].HasVertexColors}, HasPerVertexColors={reader.HasPerVertexColors}, warnings={warnings.Count}.");
        }

        // OC02 (io/ThreeMFReader.cs:374-375): Production Extension secondary .model part declares unit="meter"
        // under a millimeter root model. ThreeMFReader discards the secondary unit with 0 warnings (matching
        // lib3mf and go3mf because the Production Extension v1.2 spec is silent on per-part unit conversion).
        [Fact]
        public void OC02_ThreeMFReader_SecondaryPartDifferentUnit_NoWarningOrConversion()
        {
            string secModel =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model unit=\"meter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                "<resources><object id=\"10\" name=\"MeterPart\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>" +
                "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources><build/></model>";
            string rootModel =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" " +
                "xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\">" +
                "<resources><object id=\"2\" name=\"Assembly\" type=\"model\"><components>" +
                "<component p:path=\"/3D/Objects/part1.model\" objectid=\"10\"/>" +
                "</components></object></resources><build><item objectid=\"2\"/></build></model>";
            string rels =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>";

            byte[] zipBytes;
            using (var ms = new MemoryStream()) {
                using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                    void Add(string p, string c) { using (var w = new StreamWriter(zip.CreateEntry(p).Open(), new UTF8Encoding(false))) w.Write(c); }
                    Add("_rels/.rels", rels); Add("3D/3dmodel.model", rootModel); Add("3D/Objects/part1.model", secModel);
                }
                zipBytes = ms.ToArray();
            }

            var warnings = new List<string>();
            var reader = new ThreeMFReader { ConvertToMillimeters = true };
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new MemoryStream(zipBytes), ReadOptions.Defaults, builder);

            Assert.Equal(IOCode.Ok, res.code);
            double maxX = builder.Meshes[0].GetBounds().Max.x;
            Assert.True(Math.Abs(maxX - 1000.0) < 1e-3 || warnings.Count > 0,
                $"Secondary part unit='meter' ignored without warning: maxX={maxX}, warnings={warnings.Count}.");
        }

        // OC03 (io/GLTFReader.cs:311-313): parse_glb clamps header.length to data.Length and ignores 1-7 leftover
        // chunk-header bytes. When all referenced buffers are already complete (e.g. data: URI), a truncated GLB
        // returns IOCode.Ok with 0 warnings (ordinary truncated BIN-chunk GLBs already fail with FileParsingError).
        [Fact]
        public void OC03_GLTFReader_TruncatedGLB_DeclaredLengthExceedsFile()
        {
            byte[] triBytes = new byte[36];
            Buffer.BlockCopy(BitConverter.GetBytes(1.0f), 0, triBytes, 12, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(1.0f), 0, triBytes, 28, 4);
            string json =
                "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],\"nodes\":[{\"mesh\":0}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]," +
                $"\"buffers\":[{{\"uri\":\"data:application/octet-stream;base64,{Convert.ToBase64String(triBytes)}\",\"byteLength\":36}}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[1,1,0]}]}";
            byte[] jb = Encoding.UTF8.GetBytes(json);
            int jPad = (4 - (jb.Length % 4)) % 4;
            int jLen = jb.Length + jPad;

            byte[] glb;
            using (var ms = new MemoryStream()) {
                ms.Write(Encoding.ASCII.GetBytes("glTF"), 0, 4);
                ms.Write(BitConverter.GetBytes((uint)2), 0, 4);
                ms.Write(BitConverter.GetBytes((uint)(12 + 8 + jLen + 64)), 0, 4);
                ms.Write(BitConverter.GetBytes((uint)jLen), 0, 4);
                ms.Write(BitConverter.GetBytes((uint)0x4E4F534Au), 0, 4);
                ms.Write(jb, 0, jb.Length);
                for (int p = 0; p < jPad; ++p) ms.WriteByte(0x20);
                ms.Write(new byte[] { 0x10, 0x00, 0x00, 0x00 }, 0, 4);
                glb = ms.ToArray();
            }

            var warnings = new List<string>();
            var reader = new GLTFReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new MemoryStream(glb), ReadOptions.Defaults, builder);

            Assert.True(res.code != IOCode.Ok || warnings.Count > 0,
                $"Truncated GLB (header declared +64B, 4 leftover bytes) returned IOCode.Ok with 0 warnings.");
        }

        // OC04 (io/OBJReader.cs:479-486): OBJReader warns on 1D 'vt u' (so NOT silent; ReaderDamagedFileTests pins Ok),
        // but skips appending to vUVs, shifting every subsequent valid 2D vt index in the file by -1.
        [Fact]
        public void OC04_OBJReader_1DTextureCoord_WarnsButShiftsAllSubsequentUVIndices()
        {
            string obj = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.5\nvt 0.1 0.2\nvt 0.3 0.4\nvt 0.5 0.6\nf 1/2 2/3 3/4\n";
            var warnings = new List<string>();
            var reader = new OBJReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new StringReader(obj), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Assert.NotEmpty(warnings); // explicitly acknowledges OBJReader DOES warn on vt 0.5
            DMesh3 m = builder.Meshes[0];
            Assert.True((m.GetVertexUV(0) - new Vector2f(0.1f, 0.2f)).Length < 1e-4f,
                $"Even after warning, valid vt index 2 shifted from (0.1,0.2) to {m.GetVertexUV(0)}.");
        }

        // OC05 (io/PLYReader.cs:17,389-396): PLYReader explicitly documents scaling uchar/ushort colors to [0,1];
        // int/uint/short/char color channels pass through unnormalized without a warning.
        [Fact]
        public void OC05_PLYReader_IntColorProperty_PassedUnnormalizedWithoutWarning()
        {
            string ply =
                "ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\n" +
                "property int red\nproperty int green\nproperty int blue\n" +
                "element face 1\nproperty list uchar int vertex_indices\nend_header\n" +
                "0 0 0 128 64 255\n1 0 0 255 0 0\n0 1 0 0 255 0\n3 0 1 2\n";
            var warnings = new List<string>();
            var reader = new PLYReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new BinaryReader(new MemoryStream(Encoding.ASCII.GetBytes(ply))), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, res.code);
            Vector3f c0 = builder.Meshes[0].GetVertexColor(0);
            Assert.True((c0.x <= 1f && c0.y <= 1f && c0.z <= 1f) || warnings.Count > 0,
                $"PLY int color returned unnormalized {c0} with 0 warnings.");
        }
    }
}
