using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Verifies that OBJWriter emits usemtl lines when both bWriteGroups and bWriteMaterials are enabled,
    /// while leaving non-material grouped output and flat output unchanged.
    /// </summary>
    public class OBJWriterGroupMaterialTests
    {
        static WriteMesh MakeGroupedMultiMaterialMesh(out IndexMap triToMat, out OBJMaterial red, out OBJMaterial blue)
        {
            var mesh = new DMesh3(false, false, false, true);
            int v0 = mesh.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = mesh.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = mesh.AppendVertex(new Vector3d(1, 1, 0));
            int v3 = mesh.AppendVertex(new Vector3d(0, 1, 0));
            int v4 = mesh.AppendVertex(new Vector3d(2, 0, 0));
            int v5 = mesh.AppendVertex(new Vector3d(2, 1, 0));

            int t0 = mesh.AppendTriangle(v0, v1, v2, 10);
            int t1 = mesh.AppendTriangle(v0, v2, v3, 10);
            int t2 = mesh.AppendTriangle(v1, v4, v5, 20);
            int t3 = mesh.AppendTriangle(v1, v5, v2, 20);

            red = new OBJMaterial { name = "red", Kd = new Vector3f(1, 0, 0) };
            blue = new OBJMaterial { name = "blue", Kd = new Vector3f(0, 0, 1) };

            var wm = new WriteMesh(mesh);
            wm.Materials = new List<GenericMaterial> { red, blue };
            triToMat = new IndexMap(false, mesh.MaxTriangleID);
            triToMat[t0] = 0; // group 10, red
            triToMat[t1] = 1; // group 10, blue (switch inside group)
            triToMat[t2] = 1; // group 20, blue (re-declared at start of group 20)
            triToMat[t3] = 0; // group 20, red
            wm.TriToMaterialMap = triToMat;
            return wm;
        }

        static string WriteObj(WriteMesh wm, WriteOptions options, out string mtlText)
        {
            string capturedMtl = "";
            var writer = new OBJWriter();
            writer.OpenStreamF = _ => new MemoryStream();
            var ms = new MemoryStream();
            writer.OpenStreamF = _ => ms;
            writer.CloseStreamF = stream => {
                capturedMtl = Encoding.UTF8.GetString(ms.ToArray());
                stream.Dispose();
            };

            var sb = new StringBuilder();
            using (var sw = new StringWriter(sb)) {
                IOWriteResult res = writer.Write(sw, new List<WriteMesh> { wm }, options);
                Assert.Equal(IOCode.Ok, res.code);
            }
            mtlText = capturedMtl;
            return sb.ToString();
        }

        [Fact]
        public void WriteGroupsAndMaterials_EmitsUseMtlPerGroupAndSwitchesInsideGroup()
        {
            WriteMesh wm = MakeGroupedMultiMaterialMesh(out _, out _, out _);
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteGroups = true;
            options.bWriteMaterials = true;
            options.MaterialFilePath = "parts.mtl";

            string obj = WriteObj(wm, options, out string mtl);
            string[] lines = obj.Split(new[] { "\r\n", "\n" }, StringSplitOptions.RemoveEmptyEntries);

            Assert.Contains("mtllib parts.mtl", lines);
            Assert.Contains("newmtl red", mtl);
            Assert.Contains("newmtl blue", mtl);

            // Expected order: g mmGroup10 -> usemtl red -> f -> usemtl blue -> f -> g mmGroup20 -> usemtl blue -> f -> usemtl red -> f
            var directives = lines.Where(l => l.StartsWith("g ") || l.StartsWith("usemtl ") || l.StartsWith("f ")).ToArray();
            Assert.Equal(new[] {
                "g mmGroup10",
                "usemtl red",
                directives[2],
                "usemtl blue",
                directives[4],
                "g mmGroup20",
                "usemtl blue",
                directives[7],
                "usemtl red",
                directives[9],
            }, directives);
            Assert.StartsWith("f ", directives[2]);
            Assert.StartsWith("f ", directives[4]);
            Assert.StartsWith("f ", directives[7]);
            Assert.StartsWith("f ", directives[9]);
        }

        [Fact]
        public void WriteGroupsAndMaterials_RoundTripsThroughOBJReader()
        {
            WriteMesh wm = MakeGroupedMultiMaterialMesh(out _, out _, out _);
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string objPath = Path.Combine(dir, "grouped.obj");
                string mtlPath = Path.Combine(dir, "grouped.mtl");
                WriteOptions writeOptions = WriteOptions.Defaults;
                writeOptions.bWriteGroups = true;
                writeOptions.bWriteMaterials = true;
                writeOptions.MaterialFilePath = mtlPath;

                IOWriteResult wr = StandardMeshWriter.WriteFile(objPath, new List<WriteMesh> { wm }, writeOptions);
                Assert.Equal(IOCode.Ok, wr.code);
                Assert.True(File.Exists(mtlPath));

                var builder = new DMesh3Builder();
                var reader = new OBJReader();
                reader.MTLFileSearchPaths.Add(dir);
                ReadOptions readOptions = ReadOptions.Defaults;
                readOptions.ReadMaterials = true;
                using (var sr = new StreamReader(objPath)) {
                    IOReadResult rr = reader.Read(sr, readOptions, builder);
                    Assert.Equal(IOCode.Ok, rr.code);
                }

                // DMesh3Builder creates one mesh per material when ReadMaterials is enabled.
                Assert.Equal(2, builder.Meshes.Count);
                Assert.Equal(2, builder.Materials.Count);
                Assert.Equal(4, builder.Meshes.Sum(m => m.TriangleCount));

                var assigned = new HashSet<(int group, string mat)>();
                for (int mi = 0; mi < builder.Meshes.Count; ++mi) {
                    DMesh3 readMesh = builder.Meshes[mi];
                    Assert.True(readMesh.HasTriangleGroups);
                    int matIdx = builder.MaterialAssignment[mi];
                    Assert.InRange(matIdx, 0, builder.Materials.Count - 1);
                    string matName = builder.Materials[matIdx].name;
                    foreach (int ti in readMesh.TriangleIndices())
                        assigned.Add((readMesh.GetTriangleGroup(ti), matName));
                }
                Assert.Equal(4, assigned.Count);
                Assert.Contains((0, "red"), assigned);
                Assert.Contains((0, "blue"), assigned);
                Assert.Contains((1, "red"), assigned);
                Assert.Contains((1, "blue"), assigned);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void WriteGroupsAndMaterials_SkipsNegativeOrOutOfRangeMaterialIds()
        {
            WriteMesh wm = MakeGroupedMultiMaterialMesh(out IndexMap triToMat, out _, out _);
            triToMat[0] = -1;
            triToMat[1] = 99;

            WriteOptions options = WriteOptions.Defaults;
            options.bWriteGroups = true;
            options.bWriteMaterials = true;
            options.MaterialFilePath = "parts.mtl";

            string obj = WriteObj(wm, options, out _);
            string[] lines = obj.Split(new[] { "\r\n", "\n" }, StringSplitOptions.RemoveEmptyEntries);
            var directives = lines.Where(l => l.StartsWith("g ") || l.StartsWith("usemtl ") || l.StartsWith("f ")).ToArray();

            Assert.Equal("g mmGroup10", directives[0]);
            Assert.StartsWith("f ", directives[1]);
            Assert.StartsWith("f ", directives[2]);
            Assert.Equal("g mmGroup20", directives[3]);
            Assert.Equal("usemtl blue", directives[4]);
        }

        [Fact]
        public void WriteGroupsWithoutMaterials_EmitsNoUseMtl()
        {
            WriteMesh wm = MakeGroupedMultiMaterialMesh(out _, out _, out _);
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteGroups = true;
            options.bWriteMaterials = false;

            string obj = WriteObj(wm, options, out string mtl);
            Assert.Equal("", mtl);
            Assert.DoesNotContain("mtllib", obj);
            Assert.DoesNotContain("usemtl", obj);
            Assert.Contains("g mmGroup10", obj);
            Assert.Contains("g mmGroup20", obj);
        }

        [Fact]
        public void WriteGroupsAndMaterials_ResetsActiveMaterialPerGroup()
        {
            WriteMesh wm = MakeGroupedMultiMaterialMesh(out IndexMap triToMat, out _, out _);
            // Both groups start with material 0 ("red"); each group must emit its own "usemtl red".
            triToMat[0] = 0;
            triToMat[1] = 0;
            triToMat[2] = 0;
            triToMat[3] = 0;

            WriteOptions options = WriteOptions.Defaults;
            options.bWriteGroups = true;
            options.bWriteMaterials = true;
            options.MaterialFilePath = "parts.mtl";

            string obj = WriteObj(wm, options, out _);
            int useMtlCount = obj.Split(new[] { "\r\n", "\n" }, StringSplitOptions.RemoveEmptyEntries)
                .Count(l => l == "usemtl red");
            Assert.Equal(2, useMtlCount);
        }
    }
}
