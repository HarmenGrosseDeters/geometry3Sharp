using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Every triangle of an OBJ file keeps its own group and material (#3930, wave R9): several meshes in one file, triangles
    /// without a group or material, names used twice, names with blanks, a writer used twice.
    /// </summary>
    public class OBJMaterialsAndGroupsTests
    {
        const string TwoTriangles = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 5\nv 1 0 5\nv 0 1 5\n";
        static readonly Vector3f Red = new Vector3f(1, 0, 0), Green = new Vector3f(0, 1, 0), Blue = new Vector3f(0, 0, 1);
        static readonly Vector3f Grey = new Vector3f(0.8f, 0.8f, 0.8f);

        // ---- helpers

        // one triangle per entry of z, in the plane z
        static DMesh3 Triangles(int[] groups, params double[] z)
        {
            var m = new DMesh3(false, false, false, groups != null);
            for (int k = 0; k < z.Length; ++k) {
                int a = m.AppendVertex(new Vector3d(0, 0, z[k]));
                int b = m.AppendVertex(new Vector3d(1, 0, z[k]));
                int c = m.AppendVertex(new Vector3d(0, 1, z[k]));
                m.AppendTriangle(a, b, c, groups != null ? groups[k] : -1);
            }
            return m;
        }

        static OBJMaterial Material(string name, Vector3f kd) { return new OBJMaterial() { name = name, Kd = kd }; }

        static WriteMesh With(DMesh3 mesh, int[] map, params GenericMaterial[] materials)
        {
            return new WriteMesh(mesh) { Materials = materials.ToList(), TriToMaterialMap = new IndexMap(map, map.Length) };
        }

        static string WriteObj(OBJWriter writer, WriteOptions options, out string mtl, params WriteMesh[] meshes)
        {
            var file = new MemoryStream();
            writer.OpenStreamF = p => file;
            writer.CloseStreamF = s => { };
            var sw = new StringWriter(CultureInfo.InvariantCulture);
            IOWriteResult r = writer.Write(sw, meshes.ToList(), options);
            Assert.Equal(IOCode.Ok, r.code);
            mtl = Encoding.UTF8.GetString(file.ToArray());
            return sw.ToString();
        }

        static WriteOptions Options(bool groups, bool materials)
        {
            WriteOptions options = WriteOptions.Defaults;
            options.bWriteGroups = groups;
            options.bWriteMaterials = materials;
            options.MaterialFilePath = "m.mtl";
            return options;
        }

        sealed class ReadBack
        {
            public DMesh3Builder Builder = new DMesh3Builder();
            public List<string> Warnings = new List<string>();
            // the mesh and triangle in the plane z
            public (int mesh, int tid) At(double z)
            {
                for (int mi = 0; mi < Builder.Meshes.Count; ++mi)
                    foreach (int tid in Builder.Meshes[mi].TriangleIndices())
                        if (Builder.Meshes[mi].GetVertex(Builder.Meshes[mi].GetTriangle(tid).a).z == z)
                            return (mi, tid);
                throw new Exception("no triangle at z = " + z.ToString(CultureInfo.InvariantCulture));
            }
            public OBJMaterial MaterialAt(double z)
            {
                int id = Builder.MaterialAssignment[At(z).mesh];
                return id < 0 ? null : (OBJMaterial)Builder.Materials[id];
            }
            public int GroupAt(double z) { (int m, int t) = At(z); return Builder.Meshes[m].GetTriangleGroup(t); }
        }

        // files: name, content, name, content ... in the directory of the OBJ file
        static ReadBack Read(string obj, params string[] files)
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                for (int k = 0; k < files.Length; k += 2)
                    File.WriteAllText(Path.Combine(dir, files[k]), files[k + 1]);
                var back = new ReadBack();
                var reader = new OBJReader();
                reader.MTLFileSearchPaths.Add(dir);
                reader.warningEvent += (s, o) => back.Warnings.Add(s);
                ReadOptions options = ReadOptions.Defaults;
                options.ReadMaterials = true;
                Assert.Equal(IOCode.Ok, reader.Read(new StringReader(obj), options, back.Builder).code);
                return back;
            } finally {
                Directory.Delete(dir, true);
            }
        }

        static string[] Lines(string text) { return text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries); }

        // the g, usemtl and f lines, faces as "f"
        static string Order(string obj)
        {
            return string.Join("|", Lines(obj).Where(l => l[0] == 'g' || l[0] == 'f' || l.StartsWith("usemtl")).Select(l => l[0] == 'f' ? "f" : l));
        }


        // ---- reading

        [Fact]
        public void Read_MaterialDefinedInTwoFiles_NextMaterialKeepsItsTriangles()
        {
            ReadBack r = Read("mtllib a.mtl\nmtllib b.mtl\n" + TwoTriangles + "usemtl red\nf 1 2 3\nusemtl blue\nf 4 5 6\n",
                "a.mtl", "newmtl red\nKd 1 0 0\n", "b.mtl", "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
            Assert.Equal(2, r.Builder.Meshes.Count);
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Equal(Blue, r.MaterialAt(5).Kd);
        }

        [Fact]
        public void Read_MaterialDefinedAgainBetweenItsFaces_IsOneMeshWithTheLastDefinition()
        {
            // (the last definition for all faces of the name, as before; it was two meshes)
            ReadBack r = Read("mtllib a.mtl\n" + TwoTriangles + "usemtl red\nf 1 2 3\nmtllib b.mtl\nusemtl red\nf 4 5 6\n",
                "a.mtl", "newmtl red\nKd 1 0 0\n", "b.mtl", "newmtl red\nKd 0 1 0\n");
            Assert.Single(r.Builder.Meshes);
            Assert.Equal(2, r.Builder.Meshes[0].TriangleCount);
            Assert.Equal(Green, r.MaterialAt(0).Kd);
        }

        [Theory]
        [InlineData("wood red", "wood blue", "wood red", "wood blue")]
        [InlineData("wood  red", "wood blue ", "wood red\t", "wood  blue")]            // blanks between and behind the words
        [InlineData("Wood Red", "wood blue", "wood red", "WOOD BLUE")]                  // another case
        [InlineData("Material #1", "Material #2", "Material #1", "Material #2")]
        [InlineData("Material #1", "Material #2", "MATERIAL #1", "MATERIAL #2")]
        [InlineData("wood_red # first", "wood_blue", "wood_red", "wood_blue # second")] // a comment behind the name
        public void Read_MaterialNamesOfSeveralWords_StayApart(string def1, string def2, string use1, string use2)
        {
            ReadBack r = Read("mtllib a.mtl\n" + TwoTriangles + "usemtl " + use1 + "\nf 1 2 3\nusemtl " + use2 + "\nf 4 5 6\n",
                "a.mtl", "newmtl " + def1 + "\nKd 1 0 0\nnewmtl " + def2 + "\nKd 0 0 1\n");
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Equal(Blue, r.MaterialAt(5).Kd);
        }

        [Fact]
        public void Read_UnknownMaterial_HasNoMaterialAndAWarning()
        {
            ReadBack r = Read("mtllib a.mtl\n" + TwoTriangles + "usemtl wood red\nf 1 2 3\nusemtl wood green\nf 4 5 6\n",
                "a.mtl", "newmtl wood red\nKd 1 0 0\n");
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Null(r.MaterialAt(5));
            Assert.Contains(r.Warnings, w => w.Contains("unknown material wood green"));
        }

        [Fact]
        public void Read_FacesWithoutMaterial_DoNotGetTheOnlyMaterialOfTheFile()
        {
            // before the first usemtl line, also with the default group and without other attributes
            ReadBack r = Read("mtllib a.mtl\n" + TwoTriangles + "f 1 2 3\nusemtl red\nf 4 5 6\n", "a.mtl", "newmtl red\nKd 1 0 0\n");
            Assert.Null(r.MaterialAt(0));
            Assert.Equal(Red, r.MaterialAt(5).Kd);
            // all faces with it: one mesh with all vertices of the file, as before
            r = Read("mtllib a.mtl\nv 9 9 9\n" + TwoTriangles + "usemtl red\nf 2 3 4\nf 5 6 7\n", "a.mtl", "newmtl red\nKd 1 0 0\n");
            Assert.Equal(7, Assert.Single(r.Builder.Meshes).VertexCount);
        }

        [Fact]
        public void Read_FileNamesWithABlank_NeverContainTheKeyword()
        {
            foreach (string name in new[] { "map 1.png", "a b.png", "wood 1.png", "map_Kd 1.png", "K.png", "d 1.png" }) {
                ReadBack r = Read("mtllib lib 1.mtl\n" + TwoTriangles + "usemtl red\nf 1 2 3\nf 4 5 6\n",
                    "lib 1.mtl", "newmtl red\nKd 1 0 0\n  map_Kd " + name + "\nbump " + name + " \n");
                Assert.Equal(name, r.MaterialAt(0).map_Kd);
                Assert.Equal(name, r.MaterialAt(0).bump);
            }
        }

        [Fact]
        public void Read_SeveralMaterialFilesInOneLine_TheFirstThatDefinesTheNameCounts()
        {
            ReadBack r = Read("mtllib a.mtl b.mtl missing.mtl\n" + TwoTriangles + "usemtl red\nf 1 2 3\nusemtl blue\nf 4 5 6\n",
                "a.mtl", "newmtl red\nKd 1 0 0\n", "b.mtl", "newmtl red\nKd 0 1 0\nnewmtl blue\nKd 0 0 1\n");
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Equal(Blue, r.MaterialAt(5).Kd);
            Assert.Contains(r.Warnings, w => w.Contains("material file missing.mtl could not be found"));
        }

        [Fact]
        public void PolyMeshIO_ReadOBJ_VertexLineThatDoesNotParse_IsAnErrorNotOtherFaces()
        {
            foreach (string bad in new[] { "v 1 0", "v 1 x 0", "v", "v 1,5 0 0" }) {
                string obj = "v 0 0 0\n" + bad + "\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3\n";
                IOReadResult r = PolyMeshIO.ReadOBJ(new StringReader(obj), ReadOptions.Defaults, out DPolyMesh m);
                Assert.Equal(IOCode.FileParsingError, r.code);
                Assert.Contains("line 2", r.message);
                Assert.Null(m);
                // the triangle reader says the same
                Assert.Equal(IOCode.FileParsingError, new OBJReader().Read(new StringReader(obj), ReadOptions.Defaults, new DMesh3Builder()).code);
            }
        }


        // ---- writing

        [Fact]
        public void Write_MeshWithoutGroups_AfterOneWithGroups_IsNotInItsGroup()
        {
            DMesh3 with = Triangles(new[] { 7 }, 0), without = Triangles(null, 5);
            string obj = WriteObj(new OBJWriter(), Options(true, false), out _, new WriteMesh(with), new WriteMesh(without), new WriteMesh(Triangles(null, 6)));
            Assert.Equal("g mmGroup7|f|g default|f|f", Order(obj));
            ReadBack r = Read(obj);
            Assert.NotEqual(r.GroupAt(0), r.GroupAt(5));
            Assert.Equal(r.GroupAt(5), r.GroupAt(6));
            // the other order needs no line, and a mesh without triangles gets none
            Assert.Equal("f|g mmGroup7|f", Order(WriteObj(new OBJWriter(), Options(true, false), out _,
                new WriteMesh(without), new WriteMesh(with), new WriteMesh(new DMesh3()))));
            // without bWriteGroups no g line at all
            Assert.Equal("f|f", Order(WriteObj(new OBJWriter(), Options(false, false), out _, new WriteMesh(with), new WriteMesh(without))));
        }

        [Fact]
        public void Write_TriangleWithoutMaterial_AfterOneWithAMaterial_IsGrey()
        {
            // in the next mesh, and in the same mesh (map -1, or an index that is not in the list)
            WriteMesh a = With(Triangles(null, 0, 1, 2, 3), new[] { 0, -1, 0, 9 }, Material("red", Red));
            string obj = WriteObj(new OBJWriter(), Options(false, true), out string mtl, a, new WriteMesh(Triangles(null, 5)));
            Assert.Equal("usemtl red|f|usemtl default|f|usemtl red|f|usemtl default|f|f", Order(obj));
            ReadBack r = Read(obj, "m.mtl", mtl);
            foreach (double z in new double[] { 0, 2 })
                Assert.Equal(Red, r.MaterialAt(z).Kd);
            foreach (double z in new double[] { 1, 3, 5 })
                Assert.Equal(Grey, r.MaterialAt(z).Kd);
            Assert.DoesNotContain(r.Warnings, w => w.Contains("material"));
        }

        [Fact]
        public void Write_FilesThatWereRight_AreUnchanged()
        {
            // no material before the triangles without one: no line, no added material
            string obj = WriteObj(new OBJWriter(), Options(false, true), out string mtl, new WriteMesh(Triangles(null, 0)),
                With(Triangles(null, 5), new[] { 0 }, Material("red", Red)));
            Assert.Equal("f|usemtl red|f", Order(obj));
            Assert.Equal(new[] { "newmtl red", "Kd 1 0 0" }, Lines(mtl));
            // no materials written at all
            obj = WriteObj(new OBJWriter(), Options(false, false), out mtl, With(Triangles(null, 5), new[] { 0 }, Material("red", Red)), new WriteMesh(Triangles(null, 0)));
            Assert.Equal("f|f", Order(obj));
            Assert.Equal("", mtl);
        }

        [Fact]
        public void Write_DefaultMaterial_DoesNotTakeTheNameOfAnother()
        {
            string obj = WriteObj(new OBJWriter(), Options(false, true), out string mtl,
                With(Triangles(null, 0, 1), new[] { 0, 1 }, Material("default", Red), Material("default_2", Blue)), new WriteMesh(Triangles(null, 5)));
            ReadBack r = Read(obj, "m.mtl", mtl);
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Equal(Blue, r.MaterialAt(1).Kd);
            Assert.Equal(Grey, r.MaterialAt(5).Kd);
        }

        [Fact]
        public void Write_TwoMaterialsWithOneName_StayApart()
        {
            // (two loaded files that both call their material "Material")
            string obj = WriteObj(new OBJWriter(), Options(false, true), out string mtl,
                With(Triangles(null, 0), new[] { 0 }, Material("Material", Red)), With(Triangles(null, 5), new[] { 0 }, Material("Material", Blue)),
                With(Triangles(null, 6), new[] { 0 }, Material("Material", Red)), With(Triangles(null, 7), new[] { 0 }, Material("Material_2", Green)));
            Assert.Equal(new[] { "newmtl Material", "newmtl Material_3", "newmtl Material_2" }, Lines(mtl).Where(l => l.StartsWith("newmtl")));
            ReadBack r = Read(obj, "m.mtl", mtl);
            Assert.Equal(Red, r.MaterialAt(0).Kd);
            Assert.Equal(Blue, r.MaterialAt(5).Kd);
            Assert.Equal(Red, r.MaterialAt(6).Kd);
            Assert.Equal(Green, r.MaterialAt(7).Kd);
            Assert.Equal(r.At(0).mesh, r.At(6).mesh);       // the same definition twice is one material
        }

        [Fact]
        public void Write_Twice_KeepsNothingOfTheFirstOptions()
        {
            WriteMesh mesh = new WriteMesh(Triangles(new[] { 7 }, 0));
            var writer = new OBJWriter();
            WriteOptions first = Options(true, false), named = Options(true, false);
            first.groupNamePrefix = "part";
            named.GroupNameF = g => "named" + g;
            Assert.Equal("g part7|f", Order(WriteObj(writer, first, out _, mesh)));
            Assert.Equal("g mmGroup7|f", Order(WriteObj(writer, Options(true, false), out _, mesh)));
            Assert.Equal("g named7|f", Order(WriteObj(writer, named, out _, mesh)));
            Assert.Equal("g part7|f", Order(WriteObj(writer, first, out _, mesh)));
            // the fields of the writer still hold for every call
            writer.GroupNamePrefix = "own";
            Assert.Equal("g own7|f", Order(WriteObj(writer, Options(true, false), out _, mesh)));
            writer.GroupNameF = g => "field" + g;
            Assert.Equal("g field7|f", Order(WriteObj(writer, Options(true, false), out _, mesh)));
            Assert.Equal("g named7|f", Order(WriteObj(writer, named, out _, mesh)));
            Assert.Equal("g field7|f", Order(WriteObj(writer, Options(true, false), out _, mesh)));
        }

        [Fact]
        public void Write_AMaterialFileThatCannotBeOpened_IsReported_AndTheMeshIsWritten()
        {
            var meshes = new List<WriteMesh> { With(Triangles(null, 0), new[] { 0 }, Material("red", Red)) };
            var writer = new OBJWriter() { OpenStreamF = p => null };
            var sw = new StringWriter(CultureInfo.InvariantCulture);
            IOWriteResult r = writer.Write(sw, meshes, Options(false, true));
            Assert.Equal(IOCode.FileAccessError, r.code);
            Assert.Contains("m.mtl", r.message);
            Assert.Equal(WriteObj(new OBJWriter(), Options(false, false), out _, meshes.ToArray()), sw.ToString());
            Assert.DoesNotContain("mtl", sw.ToString());

            // the same through StandardMeshWriter
            var file = new MemoryStream();
            var standard = new StandardMeshWriter() { OpenStreamF = p => p == "m.mtl" ? null : file, CloseStreamF = s => { } };
            r = standard.Write("m.obj", meshes, Options(false, true));
            Assert.Equal(IOCode.FileAccessError, r.code);
            Assert.Equal(sw.ToString(), Encoding.UTF8.GetString(file.ToArray()));

            // without materials to write the file is not needed, and the next call is Ok again
            Assert.Equal(IOCode.Ok, standard.Write("m.obj", meshes, Options(false, false)).code);
            Assert.Contains("usemtl red", WriteObj(writer, Options(false, true), out _, meshes.ToArray()));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Write_SeparateUVs_OfAMeshWithDeletedTriangles(bool groups)
        {
            DMesh3 mesh = Triangles(new[] { 1, 1, 1 }, 0, 5, 6);
            mesh.RemoveTriangle(0, false);
            var byId = new DenseUVMesh();
            for (int k = 0; k < 6; ++k)
                byId.AppendUV(new Vector2f(k, 0.5f));
            byId.TriangleUVs.Add(new Index3i(0, 0, 0));      // (the triangle that is gone)
            byId.TriangleUVs.Add(new Index3i(0, 1, 2));
            byId.TriangleUVs.Add(new Index3i(3, 4, 5));
            var byOrder = new DenseUVMesh() { UVs = byId.UVs };
            byOrder.TriangleUVs.Add(new Index3i(0, 1, 2));
            byOrder.TriangleUVs.Add(new Index3i(3, 4, 5));
            foreach (DenseUVMesh uvs in new[] { byId, byOrder }) {
                string obj = WriteObj(new OBJWriter(), Options(groups, false), out _, new WriteMesh(mesh) { UVs = uvs });
                Assert.Equal(new[] { "1,2,3", "4,5,6" }, Lines(obj).Where(l => l[0] == 'f').Select(l =>
                    string.Join(",", l.Split(' ').Skip(1).Select(c => c.Split('/')[1]))));
            }
        }

        [Fact]
        public void Write_SeparateUVs_WithAnotherNumberOfTriangles_IsAnError()
        {
            DMesh3 mesh = Triangles(null, 0, 5, 6);
            mesh.RemoveTriangle(0, false);
            var uvs = new DenseUVMesh();
            uvs.AppendUV(Vector2f.Zero);
            uvs.TriangleUVs.Add(Index3i.Zero);
            var sw = new StringWriter();
            IOWriteResult r = new OBJWriter().Write(sw, new List<WriteMesh> { new WriteMesh(mesh) { UVs = uvs } }, WriteOptions.Defaults);
            Assert.Equal(IOCode.WriterError, r.code);
            Assert.Contains("1 triangles, its mesh has 2", r.message);
            Assert.Equal("", sw.ToString());        // nothing half written
        }

        // Random files of up to four meshes, with and without groups and materials, with few names so that they collide: every
        // triangle must come back with its own colour and with the group it had.
        [Fact]
        public void WriteAndRead_RandomGroupsAndMaterials_EveryTriangleKeepsItsOwn()
        {
            var rnd = new Random(3930);
            string[] names = { "red", "Material", "Material_2", "default", "wood a", "wood b" };
            var colors = new[] { Red, Green, Blue };
            int mixed = 0;
            for (int run = 0; run < 400; ++run) {
                var meshes = new List<WriteMesh>();
                var color = new Dictionary<double, Vector3f?>();
                var group = new Dictionary<double, int>();       // -1: none
                double z = 0;
                for (int k = rnd.Next(1, 5); k > 0; --k) {
                    int n = rnd.Next(0, 5);
                    double[] zs = Enumerable.Range(0, n).Select(_ => z++).ToArray();
                    int[] groups = rnd.Next(2) == 0 ? null : zs.Select(_ => rnd.Next(3)).ToArray();
                    WriteMesh wm = new WriteMesh(Triangles(groups, zs));
                    if (rnd.Next(3) > 0) {
                        GenericMaterial[] mats = Enumerable.Range(0, rnd.Next(1, 4)).Select(_ => (GenericMaterial)Material(names[rnd.Next(names.Length)], colors[rnd.Next(3)])).ToArray();
                        wm = With((DMesh3)wm.Mesh, zs.Select(_ => rnd.Next(-1, mats.Length)).ToArray(), mats);
                    }
                    for (int i = 0; i < n; ++i) {
                        int mi = wm.Materials == null ? -1 : wm.TriToMaterialMap[i];
                        color[zs[i]] = mi < 0 ? (Vector3f?)null : ((OBJMaterial)wm.Materials[mi]).Kd;
                        group[zs[i]] = groups == null ? -1 : groups[i];
                    }
                    meshes.Add(wm);
                }
                if (z == 0)
                    continue;
                string obj = WriteObj(new OBJWriter(), Options(true, true), out string mtl, meshes.ToArray());
                ReadBack r = Read(obj, "m.mtl", mtl);
                Assert.Equal((int)z, r.Builder.Meshes.Sum(m => m.TriangleCount));
                foreach (double t in color.Keys) {
                    OBJMaterial m = r.MaterialAt(t);
                    if (color[t].HasValue)
                        Assert.Equal(color[t].Value, m.Kd);
                    else
                        Assert.True(m == null || m.Kd == Grey, "run " + run + ": a triangle without a material got " + (m == null ? "" : m.name));
                }
                if (Lines(obj).Any(l => l.StartsWith("g "))) {
                    foreach (double t in group.Keys)
                        foreach (double u in group.Keys.Where(u => group[t] >= 0))     // (faces without one: before the first g line, and in "default")
                            Assert.Equal(group[t] == group[u], r.GroupAt(t) == r.GroupAt(u));
                }
                if (color.Values.Any(c => c.HasValue) && color.Values.Any(c => c.HasValue == false) && group.Values.Distinct().Count() > 1)
                    mixed++;
            }
            Assert.InRange(mixed, 100, 400);     // the runs do mix triangles with and without
        }
    }
}
