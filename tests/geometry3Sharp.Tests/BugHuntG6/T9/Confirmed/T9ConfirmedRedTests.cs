using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG6.T9.Confirmed
{
    /// <summary>
    /// Doubter-confirmed RED tests for Wave T9 (file I/O: OBJ, PLY, STL, OFF, 3MF, glTF),
    /// ordered by how easily ordinary everyday input hits each root cause.
    /// Every test fails RED on origin/master and demonstrates data silently lost or corrupted
    /// with IOCode.Ok and 0 warnings.
    /// </summary>
    [Trait("Category", "BugHuntG6_T9_Confirmed")]
    public class T9ConfirmedRedTests
    {
        sealed class CustomGenericMaterial : GenericMaterial
        {
            public override Vector3f DiffuseColor { get; set; }
            public override float Alpha { get; set; }
        }

        // C01 (io/GLTFReader.cs:692-704): normal_matrix divides all 3 rows uniformly by lmax and compares
        // |det| > MathUtil.ZeroTolerance (1e-8). Valid non-singular anisotropic scales (such as [100, 0.01, 0.01]
        // or mirrored [-1000, 1, 0.001] where |det| = 1) fall below 1e-8 after uniform scaling and silently fall back
        // to Matrix3d.Identity with IOCode.Ok and 0 warnings. On mirrored transforms, triangle winding is flipped
        // while normals remain unflipped (pointing 180 degrees inward).
        [Fact]
        public void C01_GLTFReader_AnisotropicScale_SilentlyFallsBackToIdentityNormalMatrix()
        {
            byte[] bin;
            using (var ms = new MemoryStream()) {
                void W3(float x, float y, float z) {
                    ms.Write(BitConverter.GetBytes(x), 0, 4);
                    ms.Write(BitConverter.GetBytes(y), 0, 4);
                    ms.Write(BitConverter.GetBytes(z), 0, 4);
                }
                // Triangle in YZ plane: (0,0,0), (0,1,0), (0,0,1), geometric & stored normal (+1, 0, 0)
                W3(0, 0, 0); W3(0, 1, 0); W3(0, 0, 1);
                W3(1, 0, 0); W3(1, 0, 0); W3(1, 0, 0);
                bin = ms.ToArray();
            }
            string b64 = Convert.ToBase64String(bin);
            string gltf =
                "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}]," +
                "\"nodes\":[{\"mesh\":0,\"scale\":[-1000,1,0.001]}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},\"mode\":4}]}]," +
                $"\"buffers\":[{{\"uri\":\"data:application/octet-stream;base64,{b64}\",\"byteLength\":72}}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36},{\"buffer\":0,\"byteOffset\":36,\"byteLength\":36}]," +
                "\"accessors\":[" +
                "{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\",\"min\":[0,0,0],\"max\":[0,1,1]}," +
                "{\"bufferView\":1,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]}";

            var warnings = new List<string>();
            var reader = new GLTFReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(gltf)), ReadOptions.Defaults, builder);

            Assert.Equal(IOCode.Ok, res.code);
            Assert.Empty(warnings);
            DMesh3 mesh = builder.Meshes[0];
            Vector3d faceN = mesh.GetTriNormal(0);
            Vector3f vN = mesh.GetVertexNormal(0);
            Assert.True(faceN.x < -0.99, $"Expected flipped geometric normal (-1,0,0), got {faceN}");
            Assert.True(vN.x < -0.99f,
                $"GLTFReader silently returned untransformed normal {vN} opposite to flipped geometric normal {faceN} for scale [-1000,1,0.001] (warnings={warnings.Count}).");
        }

        // C02 (io/STLReader.cs:405-406): STLReader with WantPerTriAttribs=true attaches raw pre-weld
        // solid.TriAttribs to Metadata["tri_attrib"] even when triangles are dropped during mesh building
        // (e.g. a duplicate triangle silently discarded by DMesh3Builder with 0 warnings) or reordered,
        // silently misaligning every subsequent triangle's attribute byte count and values.
        [Fact]
        public void C02_STLReader_WantPerTriAttribs_SilentlyMisalignedOnDuplicateTriangle()
        {
            byte[] stl;
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms)) {
                void WriteTri(float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz, ushort attr) {
                    bw.Write(0f); bw.Write(0f); bw.Write(1f);
                    bw.Write(ax); bw.Write(ay); bw.Write(az);
                    bw.Write(bx); bw.Write(by); bw.Write(bz);
                    bw.Write(cx); bw.Write(cy); bw.Write(cz);
                    bw.Write(attr);
                }
                bw.Write(new byte[80]);
                bw.Write((uint)3);
                // Tri 0: valid triangle A, attrib = 111
                WriteTri(0, 0, 0, 1, 0, 0, 0, 1, 0, 111);
                // Tri 1: exact duplicate of A, attrib = 222 (silently discarded by DMesh3Builder with 0 warnings!)
                WriteTri(0, 0, 0, 1, 0, 0, 0, 1, 0, 222);
                // Tri 2: distinct valid triangle B, attrib = 333 -> becomes mesh triangle 1, gets shifted attrib 222!
                WriteTri(1, 0, 0, 2, 0, 0, 1, 1, 0, 333);
                bw.Flush();
                stl = ms.ToArray();
            }

            var warnings = new List<string>();
            var reader = new STLReader { WantPerTriAttribs = true };
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            var res = reader.Read(new BinaryReader(new MemoryStream(stl)), ReadOptions.Defaults, builder);

            Assert.Equal(IOCode.Ok, res.code);
            Assert.Empty(warnings);
            DMesh3 mesh = builder.Meshes[0];
            Assert.Equal(2, mesh.TriangleCount);
            var attribs = (DVector<short>)builder.Metadata[0][STLReader.PerTriAttribMetadataName];
            Assert.True(attribs.Length == mesh.TriangleCount && attribs[0] == 111 && attribs[1] == 333,
                $"tri_attrib silently misaligned with 0 warnings: mesh.TriangleCount={mesh.TriangleCount}, attribs.Length={attribs.Length}, attribs=[{string.Join(",", attribs)}] (expected [111,333]).");
        }

        // C03 (io/GLTFWriter.cs:159-162): checks n.Length > 0 then calls n.Normalize(), which defaults to
        // epsilon = MathUtil.Epsilonf (~1.192e-7f) and zeroes finite non-zero normals in (0, 1.192e-7f],
        // silently emitting glTF-2.0-invalid (0,0,0) NORMALs with IOWriteResult.Ok and 0 warnings.
        [Fact]
        public void C03_GLTFWriter_SmallNonZeroNormal_SilentlyWrittenAsZeroVector()
        {
            var m = new DMesh3(true, false, false, false);
            var n = new Vector3f(0f, 0f, 5e-8f); // strictly non-zero normal along +Z
            m.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), n));
            m.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), n));
            m.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), n));
            m.AppendTriangle(0, 1, 2);

            var wopt = WriteOptions.Defaults;
            wopt.bPerVertexNormals = true;
            var ms = new MemoryStream();
            var wr = new GLTFWriter().WriteGLB(ms, new List<WriteMesh> { new WriteMesh(m) }, wopt);
            Assert.Equal(IOCode.Ok, wr.code);

            var parsed = T9IndependentParsers.ParseGLTF(ms.ToArray());
            Assert.True(parsed.Ok);
            Vector3f writtenN = parsed.Meshes[0].Triangles[0].Na;
            Assert.True(Math.Abs(writtenN.Length - 1.0f) < 1e-3f && writtenN.z > 0.99f,
                $"GLTFWriter silently wrote zero/non-unit normal {writtenN} for non-zero input normal (0,0,5e-8).");
        }

        // C04 (io/OBJWriter.cs:395-398): WriteMesh.Materials accepts List<GenericMaterial>. For any non-OBJMaterial
        // GenericMaterial subclass, write_materials records names[gmat]=name before skipping the entry, so OBJWriter
        // emits 'mtllib' and dangling 'usemtl Steel' in the .obj while leaving the .mtl empty with IOWriteResult.Ok.
        [Fact]
        public void C04_OBJWriter_NonOBJGenericMaterial_SilentlyEmitsOrphanUsemtlWithoutNewmtl()
        {
            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_t9_c04_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tmpDir);
            try {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, 0));
                m.AppendVertex(new Vector3d(1, 0, 0));
                m.AppendVertex(new Vector3d(0, 1, 0));
                m.AppendTriangle(0, 1, 2);

                var tmap = new IndexMap(false, 1);
                tmap[0] = 0;
                var wm = new WriteMesh(m) {
                    Materials = new List<GenericMaterial> {
                        new CustomGenericMaterial { name = "Steel", id = 0, DiffuseColor = new Vector3f(0.6f, 0.6f, 0.7f), Alpha = 1.0f }
                    },
                    TriToMaterialMap = tmap
                };

                string mtlPath = Path.Combine(tmpDir, "out.mtl");
                var wopt = WriteOptions.Defaults;
                wopt.bWriteMaterials = true;
                wopt.MaterialFilePath = mtlPath;

                var sw = new StringWriter(CultureInfo.InvariantCulture);
                var wr = new OBJWriter().Write(sw, new List<WriteMesh> { wm }, wopt);
                Assert.Equal(IOCode.Ok, wr.code);

                string objTxt = sw.ToString();
                string mtlTxt = File.ReadAllText(mtlPath);
                Assert.True(!objTxt.Contains("usemtl Steel") || mtlTxt.Contains("newmtl Steel"),
                    $"OBJ wrote dangling 'usemtl Steel' while .mtl omitted 'newmtl Steel' (mtl length={mtlTxt.Length}).");
            } finally {
                Directory.Delete(tmpDir, true);
            }
        }
    }
}
