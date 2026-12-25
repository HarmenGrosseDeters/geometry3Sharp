using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.MeshIOA
{
    [Trait("BugHunt", "OpenContract")]
    public class MeshIOATests
    {
        const string TwoTriangles = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 5\nv 1 0 5\nv 0 1 5\n";
        static readonly Vector3f Red = new Vector3f(1, 0, 0), Blue = new Vector3f(0, 0, 1);

        static DMesh3 TriangleAt(double z, bool groups = false, int group = 0)
        {
            var m = new DMesh3(false, false, false, groups);
            int a = m.AppendVertex(new Vector3d(0, 0, z));
            int b = m.AppendVertex(new Vector3d(1, 0, z));
            int c = m.AppendVertex(new Vector3d(0, 1, z));
            m.AppendTriangle(a, b, c, groups ? group : -1);
            return m;
        }

        static void InTempDir(Action<string> body)
        {
            string dir = Path.Combine(Path.GetTempPath(), "g3_meshioa_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                body(dir);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        static DMesh3Builder ReadWithMaterials(string path)
        {
            var builder = new DMesh3Builder();
            ReadOptions options = ReadOptions.Defaults;
            options.ReadMaterials = true;
            Assert.Equal(IOCode.Ok, StandardMeshReader.ReadFile(path, options, builder).code);
            return builder;
        }

        // the material of the triangle in the plane z, null if it has none
        static OBJMaterial MaterialAt(DMesh3Builder builder, double z)
        {
            for (int mi = 0; mi < builder.Meshes.Count; ++mi) {
                DMesh3 m = builder.Meshes[mi];
                foreach (int tid in m.TriangleIndices()) {
                    if (m.GetVertex(m.GetTriangle(tid).a).z == z) {
                        int id = builder.MaterialAssignment[mi];
                        return id < 0 ? null : builder.Materials[id] as OBJMaterial;
                    }
                }
            }
            throw new Exception("no triangle at z = " + z.ToString(CultureInfo.InvariantCulture));
        }

        static string[] Lines(string text)
        {
            return text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
        }

        // the name of the last "keyword name" line before the face in the plane z ("" if none, or for a bare keyword)
        static string ActiveAt(string obj, string keyword, double z)
        {
            var vz = new List<double>();
            string active = "";
            foreach (string line in Lines(obj)) {
                string[] t = line.Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
                if (t[0] == "v")
                    vz.Add(double.Parse(t[3], CultureInfo.InvariantCulture));
                else if (t[0] == keyword)
                    active = line.Substring(keyword.Length).Trim();
                else if (t[0] == "f" && vz[int.Parse(t[1].Split('/')[0], CultureInfo.InvariantCulture) - 1] == z)
                    return active;
            }
            throw new Exception("no face at z = " + z.ToString(CultureInfo.InvariantCulture));
        }

        static string WriteOBJ(OBJWriter writer, List<WriteMesh> meshes, WriteOptions options)
        {
            var sw = new StringWriter(CultureInfo.InvariantCulture);
            Assert.Equal(IOCode.Ok, writer.Write(sw, meshes, options).code);
            return sw.ToString();
        }

        static WriteMesh WithMaterial(DMesh3 mesh, OBJMaterial material)
        {
            var wm = new WriteMesh(mesh);
            wm.Materials = new List<GenericMaterial> { material };
            wm.TriToMaterialMap = new ConstantIndexMap(0);
            return wm;
        }

        // The writer writes the whole name, the reader keeps the first word: both materials become "wood".
        [Fact]
        public void WriteAndReadMaterials_NamesWithASpace_StayTwoMaterials()
        {
            InTempDir(dir => {
                var mesh = TriangleAt(0);
                int a = mesh.AppendVertex(new Vector3d(0, 0, 5));
                int b = mesh.AppendVertex(new Vector3d(1, 0, 5));
                int c = mesh.AppendVertex(new Vector3d(0, 1, 5));
                int t5 = mesh.AppendTriangle(a, b, c);
                var map = new IndexMap(false, mesh.MaxTriangleID);
                map[0] = 0;
                map[t5] = 1;
                var wm = new WriteMesh(mesh);
                wm.Materials = new List<GenericMaterial> {
                    new OBJMaterial() { name = "wood red", Kd = Red }, new OBJMaterial() { name = "wood blue", Kd = Blue } };
                wm.TriToMaterialMap = map;
                WriteOptions options = WriteOptions.Defaults;
                options.bWriteMaterials = true;
                options.MaterialFilePath = Path.Combine(dir, "m.mtl");
                string path = Path.Combine(dir, "m.obj");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(path, new List<WriteMesh> { wm }, options).code);

                DMesh3Builder builder = ReadWithMaterials(path);
                OBJMaterial m0 = MaterialAt(builder, 0), m5 = MaterialAt(builder, 5);
                Assert.NotNull(m0);
                Assert.NotNull(m5);
                Assert.Equal(Blue, m5.Kd);
                Assert.Equal(Red, m0.Kd);
            });
        }

        // Two different materials with one name (eg two files that both have a "Material"): the file cannot tell them apart.
        [Fact]
        public void WriteMaterials_TwoDifferentMaterialsWithOneName_StayApart()
        {
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteMaterials = true;
            options.MaterialFilePath = "m.mtl";
            var writer = new OBJWriter();
            writer.OpenStreamF = p => new MemoryStream();
            string obj = WriteOBJ(writer, new List<WriteMesh> {
                WithMaterial(TriangleAt(0), new OBJMaterial() { name = "Material", Kd = Red }),
                WithMaterial(TriangleAt(5), new OBJMaterial() { name = "Material", Kd = Blue }) }, options);
            Assert.NotEqual(ActiveAt(obj, "usemtl", 0), ActiveAt(obj, "usemtl", 5));
        }

        // The guide says UVs have 10 decimals; those of WriteMesh.UVs are written with 8: 1.2345e-6 becomes 1.23e-6.
        [Fact]
        public void WriteSeparateUVs_HaveTenDecimals()
        {
            const float u = 0.0000012345f;
            var uvs = new DenseUVMesh();
            uvs.AppendUV(new Vector2f(u, 0.25f));
            uvs.AppendUV(new Vector2f(0.5f, 0.25f));
            uvs.AppendUV(new Vector2f(0.5f, 0.75f));
            uvs.TriangleUVs.Add(new Index3i(0, 1, 2));
            var wm = new WriteMesh(TriangleAt(0));
            wm.UVs = uvs;
            string obj = WriteOBJ(new OBJWriter(), new List<WriteMesh> { wm }, WriteOptions.Defaults);

            double written = double.NaN;
            foreach (string line in Lines(obj)) {
                if (line.StartsWith("vt ", StringComparison.Ordinal)) {
                    written = double.Parse(line.Split(' ')[1], CultureInfo.InvariantCulture);
                    break;
                }
            }
            Assert.InRange(written, (double)u - 5.1e-11, (double)u + 5.1e-11);     // half a unit of the 10th decimal
        }
    }
}
