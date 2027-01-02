using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Xml;
using g3;
using Xunit;
using static geometry3Sharp.Tests.MeshFormatTestUtil;

namespace geometry3Sharp.Tests
{
    public class ThreeMFFormatTests
    {
        const string Rels =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
            "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
            "<Relationship Target=\"/3D/model.model\" Id=\"r0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>" +
            "</Relationships>";

        // unit tetrahedron with corner at origin, as 3MF mesh element
        const string TetMesh =
            "<mesh><vertices>" +
            "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/>" +
            "</vertices><triangles>" +
            "<triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/>" +
            "</triangles></mesh>";

        static byte[] MakePackage(string modelXml, string rels = Rels, string modelPath = "3D/model.model")
        {
            MemoryStream ms = new MemoryStream();
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                if (rels != null)
                    write_entry(zip, "_rels/.rels", rels);
                write_entry(zip, modelPath, modelXml);
            }
            return ms.ToArray();
        }

        static void write_entry(ZipArchive zip, string name, string text)
        {
            using (Stream s = zip.CreateEntry(name).Open()) {
                byte[] b = Encoding.UTF8.GetBytes(text);
                s.Write(b, 0, b.Length);
            }
        }

        static string Model(string resources, string build, string unit = null)
        {
            return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"" + (unit != null ? " unit=\"" + unit + "\"" : "") + ">" +
                "<resources>" + resources + "</resources><build>" + build + "</build></model>";
        }

        static List<DMesh3> Read(byte[] package, out IOReadResult result)
        {
            DMesh3Builder builder = new DMesh3Builder();
            result = StandardMeshReader.ReadFile(new MemoryStream(package), "3mf", ReadOptions.Defaults, builder);
            return builder.Meshes;
        }


        [Fact]
        public void RoundTrip_IsExact()
        {
            DMesh3 mesh = AttributeSphere(new Vector3d(1.0 / 3.0, 100.5, -7e-9));
            DMesh3 read = WriteRead(mesh, "3mf", WriteOptions.Defaults);
            AssertSameTopology(mesh, read);
            Assert.Equal(0.0, MaxPositionError(mesh, read));
            Assert.True(read.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Write_MultipleMeshes_SeparateOrCombined()
        {
            DMesh3 a = AttributeSphere(Vector3d.Zero), b = AttributeSphere(new Vector3d(5, 0, 0));
            List<WriteMesh> meshes = new List<WriteMesh>() { new WriteMesh(a, "first"), new WriteMesh(b, "second & <more>") };
            string dir = TempDir();
            try {
                string path = Path.Combine(dir, "two.3mf");
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(path, meshes, WriteOptions.Defaults).code);
                DMesh3Builder builder = new DMesh3Builder();
                Assert.Equal(IOCode.Ok, StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder).code);
                Assert.Equal(2, builder.Meshes.Count);
                Assert.Equal(0.0, MaxPositionError(b, builder.Meshes[1]));
                Assert.Equal("first", builder.Metadata[0]["name"]);
                Assert.Equal("second & <more>", builder.Metadata[1]["name"]);

                WriteOptions combine = WriteOptions.Defaults;
                combine.bCombineMeshes = true;
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(path, meshes, combine).code);
                IOReadResult r;
                List<DMesh3> combined = ReadAll(path, out r);
                Assert.Single(combined);
                Assert.Equal(a.TriangleCount + b.TriangleCount, combined[0].TriangleCount);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void Write_PackageStructure()
        {
            DMesh3 mesh = AttributeSphere(Vector3d.Zero);
            MemoryStream ms = new MemoryStream();
            Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh>() { new WriteMesh(mesh) }, WriteOptions.Defaults).code);
            ms.Position = 0;
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Read)) {
                Assert.NotNull(zip.GetEntry("[Content_Types].xml"));
                Assert.NotNull(zip.GetEntry("_rels/.rels"));
                ZipArchiveEntry model = zip.GetEntry("3D/3dmodel.model");
                Assert.NotNull(model);
                XmlDocument doc = new XmlDocument();
                using (Stream s = model.Open())
                    doc.Load(s);
                Assert.Equal(ThreeMFReader.CoreNamespace, doc.DocumentElement.NamespaceURI);
                Assert.Equal("millimeter", doc.DocumentElement.GetAttribute("unit"));
                Assert.Equal(mesh.TriangleCount, doc.GetElementsByTagName("triangle", ThreeMFReader.CoreNamespace).Count);
            }
        }

        // 3MF core 3.3: a transform of negative determinant must not change the sign of the volume, so the reader turns the triangles.
        // item and component transforms combine: two mirrors are no mirror. The scales of 2^-400 and 2^400 (the determinant under- and overflows)
        // give the same triangles
        [Theory]
        [InlineData(-1, 1, 1, 1, 1.0)]
        [InlineData(1, 1, -1, 1, 1.0)]
        [InlineData(1, -1, 1, 1, 1.0)]
        [InlineData(-1, 1, 1, -1, 1.0)]
        [InlineData(1, 1, 1, -1, 1.0)]
        [InlineData(-1, -1, 1, 1, 1.0)]
        [InlineData(-1, -1, -1, 1, 1.0)]
        [InlineData(-1, 1, 1, 1, 3.8725919148493183e-121)]
        [InlineData(-1, 1, 1, 1, 2.5822498780869086e+120)]
        public void Read_MirroringTransform_KeepsVolumeSign(int sx, int sy, int sz, int itemSx, double scale)
        {
            Func<double, double, double, string> diag = (x, y, z) => string.Format(System.Globalization.CultureInfo.InvariantCulture,
                "{0:R} 0 0 0 {1:R} 0 0 0 {2:R} 0 0 0", x, y, z);
            string model = Model(
                "<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\"><components><component objectid=\"1\" transform=\"" + diag(sx * scale, sy * scale, sz * scale) + "\"/></components></object>",
                "<item objectid=\"2\" transform=\"" + diag(itemSx, 1, 1) + "\"/>");
            IOReadResult r;
            DMesh3 m = Assert.Single(Read(MakePackage(model), out r));
            Assert.True(r.code == IOCode.Ok, r.message);
            Assert.True(m.IsClosed());
            Assert.Equal(4, m.TriangleCount);

            // every face points away from the fourth corner of the tetrahedron, that is: outward
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                int other = m.VertexIndices().Single(v => v != t.a && v != t.b && v != t.c);
                Vector3d a = m.GetVertex(t.a) / scale, b = m.GetVertex(t.b) / scale, c = m.GetVertex(t.c) / scale, d = m.GetVertex(other) / scale;
                Assert.True((b - a).Cross(c - a).Dot(d - a) < 0);
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // a mirror written as an axis swap (x and y exchanged), then every similarity as the item transform: outward, at the mapped positions
        [Theory]
        [MemberData(nameof(Frames))]
        public void Read_MirroredComponent_UnderSimilarities(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            Vector3d x = s.ApplyDirection(Vector3d.AxisX) * s.Scale, y = s.ApplyDirection(Vector3d.AxisY) * s.Scale, z = s.ApplyDirection(Vector3d.AxisZ) * s.Scale;
            Vector3d o = s.Apply(Vector3d.Zero);
            string item = string.Join(" ", new[] { x, y, z, o }.SelectMany(v => new[] { v.x, v.y, v.z })
                .Select(v => v.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));
            string model = Model(
                "<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\"><components><component objectid=\"1\" transform=\"0 1 0 1 0 0 0 0 1 0 0 0\"/></components></object>",
                "<item objectid=\"2\" transform=\"" + item + "\"/>");
            IOReadResult r;
            DMesh3 m = Assert.Single(Read(MakePackage(model), out r));
            Assert.True(r.code == IOCode.Ok, r.message);
            // vertex 1 is (1,0,0): swapped to (0,1,0), then mapped
            Assert.True(m.GetVertex(1).Distance(s.Apply(Vector3d.AxisY)) <= s.Resolution(1), m.GetVertex(1).ToString());
            AssertOutwardTetrahedron(m);
        }

        // rows of very different size: the products of the small ones would underflow if all rows were divided by the same factor
        [Theory]
        [InlineData("-1 0 0 0 1e-170 0 0 0 1e-170 0 0 0", "1", "1e170", "1e170")]
        [InlineData("1e200 0 0 0 1 0 0 0 -1 0 0 0", "1e-200", "1", "1")]
        public void Read_AnisotropicMirror_KeepsVolumeSign(string transform, string ex, string ey, string ez)
        {
            string mesh = TetMesh.Replace("x=\"1\"", "x=\"" + ex + "\"").Replace("y=\"1\"", "y=\"" + ey + "\"").Replace("z=\"1\"", "z=\"" + ez + "\"");
            string model = Model("<object id=\"1\" type=\"model\">" + mesh + "</object>", "<item objectid=\"1\" transform=\"" + transform + "\"/>");
            IOReadResult r;
            DMesh3 m = Assert.Single(Read(MakePackage(model), out r));
            Assert.True(r.code == IOCode.Ok, r.message);
            AssertOutwardTetrahedron(m);
        }

        // every face points away from the fourth corner
        static void AssertOutwardTetrahedron(DMesh3 m)
        {
            Assert.True(m.IsClosed());
            Assert.Equal(4, m.TriangleCount);
            Vector3d center = Vector3d.Zero;
            foreach (int v in m.VertexIndices())
                center += m.GetVertex(v) / 4;
            double size = m.GetBounds().MaxDim;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = (m.GetVertex(t.a) - center) / size, b = (m.GetVertex(t.b) - center) / size, c = (m.GetVertex(t.c) - center) / size;
                Assert.True(a.Dot(b.Cross(c)) > 0);
            }
        }

        [Fact]
        public void Read_ItemTransform_And_Units()
        {
            // item transform: rotate 90 degrees about z, then translate (10,0,0); unit is centimeter
            string model = Model(
                "<object id=\"1\" type=\"model\">" + TetMesh + "</object>",
                "<item objectid=\"1\" transform=\"0 1 0 -1 0 0 0 0 1 10 0 0\"/>", "centimeter");
            IOReadResult r;
            List<DMesh3> meshes = Read(MakePackage(model), out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            DMesh3 m = Assert.Single(meshes);
            // (1,0,0) -> row vector * M = (0,1,0) + (10,0,0), in cm -> mm
            Assert.True(m.GetVertex(1).Distance(new Vector3d(100, 10, 0)) < 1e-12, m.GetVertex(1).ToString());
            Assert.True(m.GetVertex(2).Distance(new Vector3d(90, 0, 0)) < 1e-12, m.GetVertex(2).ToString());
            Assert.Equal(1000.0 / 6.0, Volume(m), 9);

            ThreeMFReader reader = new ThreeMFReader() { ConvertToMillimeters = false };
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            Assert.Equal("centimeter", reader.FileUnit);
            Assert.True(builder.Meshes[0].GetVertex(1).Distance(new Vector3d(10, 1, 0)) < 1e-12);
        }

        [Fact]
        public void Read_Components_NestedTransforms()
        {
            // object 2 = two translated instances of object 1; object 3 = object 2 scaled by 2
            string model = Model(
                "<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\"><components>" +
                "<component objectid=\"1\"/>" +
                "<component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 5 0 0\"/>" +
                "</components></object>" +
                "<object id=\"3\" type=\"model\"><components>" +
                "<component objectid=\"2\" transform=\"2 0 0 0 2 0 0 0 2 0 0 0\"/>" +
                "</components></object>",
                "<item objectid=\"3\"/><item objectid=\"1\"/>");
            IOReadResult r;
            List<DMesh3> meshes = Read(MakePackage(model), out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            Assert.Equal(2, meshes.Count);
            DMesh3 m = meshes[0];
            Assert.Equal(8, m.VertexCount);
            Assert.Equal(8, m.TriangleCount);
            // second instance: (1,0,0) -> (6,0,0) -> scaled (12,0,0)
            Assert.True(m.GetVertex(5).Distance(new Vector3d(12, 0, 0)) < 1e-12, m.GetVertex(5).ToString());
            Assert.Equal(2 * 8.0 / 6.0, Volume(m), 9);
            Assert.Equal(4, meshes[1].TriangleCount);
        }

        [Fact]
        public void Read_WithoutRelationships_UsesDefaultModelPath()
        {
            string model = Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>", "<item objectid=\"1\"/>");
            IOReadResult r;
            List<DMesh3> meshes = Read(MakePackage(model, null, "3D/3dmodel.model"), out r);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(4, meshes[0].TriangleCount);
        }

        [Fact]
        public void Read_SkipsInvalidTriangles()
        {
            string mesh = TetMesh.Replace("<triangle v1=\"1\" v2=\"2\" v3=\"3\"/>",
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/><triangle v1=\"1\" v2=\"1\" v3=\"3\"/><triangle v1=\"1\" v2=\"2\" v3=\"99\"/>");
            string model = Model("<object id=\"1\" type=\"model\">" + mesh + "</object>", "<item objectid=\"1\"/>");
            ThreeMFReader reader = new ThreeMFReader();
            List<string> warnings = new List<string>();
            reader.warningEvent += (msg, data) => warnings.Add(msg);
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            Assert.Equal(4, builder.Meshes[0].TriangleCount);
            Assert.Contains(warnings, w => w.Contains("skipped 2"));
        }

        [Fact]
        public void Read_CyclicComponents_ReturnsError()
        {
            string model = Model(
                "<object id=\"1\" type=\"model\"><components><component objectid=\"2\"/></components></object>" +
                "<object id=\"2\" type=\"model\"><components><component objectid=\"1\"/></components></object>",
                "<item objectid=\"1\"/>");
            IOReadResult r;
            Read(MakePackage(model), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        // object 1..depth each reference the next object twice, object depth+1 is the tetrahedron: 2^depth instances
        static string DoublingComponents(int depth)
        {
            StringBuilder res = new StringBuilder();
            for (int i = 1; i <= depth; ++i)
                res.Append("<object id=\"" + i + "\" type=\"model\"><components><component objectid=\"" + (i + 1) +
                    "\"/><component objectid=\"" + (i + 1) + "\" transform=\"1 0 0 0 1 0 0 0 1 2 0 0\"/></components></object>");
            res.Append("<object id=\"" + (depth + 1) + "\" type=\"model\">" + TetMesh + "</object>");
            return Model(res.ToString(), "<item objectid=\"1\"/>");
        }

        [Fact]
        public void Read_ExponentialComponents_ReturnError()
        {
            // < 2 KB of XML that describes 2^40 tetrahedra: stopped by MaxElements instead of running out of time or memory
            // (a lower limit than the default keeps the test fast)
            byte[] package = MakePackage(DoublingComponents(40));
            Assert.True(package.Length < 2000);
            Assert.True(new ThreeMFReader().MaxElements < (1L << 40));
            IOReadResult r = default(IOReadResult);
            ThreeMFReader reader = new ThreeMFReader() { MaxElements = 1000000 };
            Assert.True(Timed.Finishes(() => { r = reader.Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder()); }, TimeSpan.FromSeconds(60)), "reading did not finish");
            Assert.Equal(IOCode.FileParsingError, r.code);
            Assert.Contains("MaxElements", r.message);
        }

        [Fact]
        public void Read_SharedComponents_BelowLimit_AreExpanded()
        {
            // shared components are valid 3MF: 2^4 instances of the tetrahedron
            IOReadResult r;
            List<DMesh3> meshes = Read(MakePackage(DoublingComponents(4)), out r);
            Assert.True(r.code == IOCode.Ok, r.message);
            DMesh3 m = Assert.Single(meshes);
            Assert.Equal(16 * 4, m.VertexCount);
            Assert.Equal(16 * 4, m.TriangleCount);
        }

        [Fact]
        public void Read_MaxElements_LimitsVerticesInTheModelPart()
        {
            // the limit also counts the vertices and triangles while the XML is parsed (zip bombs that expand to gigabytes of XML)
            StringBuilder mesh = new StringBuilder("<mesh><vertices>");
            for (int i = 0; i < 3000; ++i)
                mesh.Append("<vertex x=\"0\" y=\"0\" z=\"0\"/>");
            mesh.Append("</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh>");
            // object 2 is not used by a build item, so only the count during parsing can catch it
            byte[] package = MakePackage(Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\">" + mesh + "</object>", "<item objectid=\"1\"/>"));

            ThreeMFReader reader = new ThreeMFReader() { MaxElements = 2000 };
            IOReadResult r = reader.Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r.code);
            Assert.Contains("MaxElements", r.message);

            reader = new ThreeMFReader();
            DMesh3Builder builder = new DMesh3Builder();
            r = reader.Read(new MemoryStream(package), ReadOptions.Defaults, builder);
            Assert.True(r.code == IOCode.Ok, r.message);
            Assert.Equal(4, builder.Meshes[0].VertexCount);
        }

        [Fact]
        public void Read_MaxElements_FileAndResultAreCountedSeparately()
        {
            // one tetrahedron: 8 elements parsed, 1 + 8 appended; each count must fit MaxElements on its own
            byte[] package = MakePackage(Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>", "<item objectid=\"1\"/>"));
            IOReadResult r = new ThreeMFReader() { MaxElements = 9 }.Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder());
            Assert.True(r.code == IOCode.Ok, r.message);
            r = new ThreeMFReader() { MaxElements = 8 }.Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_RelationshipsWithDtd_ReturnsError()
        {
            // OPC parts must not contain DTDs (and entity expansion in them could be an XML bomb)
            string rels = "<?xml version=\"1.0\"?><!DOCTYPE r [<!ENTITY t \"/3D/model.model\">]>" +
                "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                "<Relationship Target=\"&t;\" Id=\"r0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>";
            IOReadResult r;
            Read(MakePackage(Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>", "<item objectid=\"1\"/>"), rels), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_MissingObject_ReturnsError()
        {
            string model = Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>", "<item objectid=\"7\"/>");
            IOReadResult r;
            Read(MakePackage(model), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_NotAZip_ReturnsError()
        {
            IOReadResult r;
            Read(Encoding.ASCII.GetBytes("solid nope\nendsolid\n"), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Read_MalformedXml_ReturnsError()
        {
            IOReadResult r;
            Read(MakePackage("<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>"), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
            Read(MakePackage(Model("<object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"a\" y=\"0\" z=\"0\"/></vertices></mesh></object>", "")), out r);
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        // ---------------------------------------------------------------- byte-reproducible packages (owner 2026-11-22)

        static byte[] WritePackage(DMesh3 mesh, bool combine = false)
        {
            var ms = new MemoryStream();
            WriteOptions options = WriteOptions.Defaults;
            options.bCombineMeshes = combine;
            IOWriteResult r = new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(mesh, "part"), new WriteMesh(mesh, "copy") }, options);
            Assert.Equal(IOCode.Ok, r.code);
            return ms.ToArray();
        }

        /// <summary> the (time, date) fields of every local file header (PK 03 04: offsets 10, 12) and central directory entry (PK 01 02: offsets 12, 14) </summary>
        static List<(ushort time, ushort date)> ZipTimeStamps(byte[] zip)
        {
            var stamps = new List<(ushort, ushort)>();
            // the central directory lists every entry; its offset and size are in the end record (PK 05 06), the last 22 bytes without a comment
            int end = zip.Length - 22;
            Assert.True(zip[end] == 0x50 && zip[end + 1] == 0x4B && zip[end + 2] == 5 && zip[end + 3] == 6, "no end of central directory record");
            int count = BitConverter.ToUInt16(zip, end + 10), pos = BitConverter.ToInt32(zip, end + 16);
            for (int i = 0; i < count; ++i) {
                Assert.True(zip[pos] == 0x50 && zip[pos + 1] == 0x4B && zip[pos + 2] == 1 && zip[pos + 3] == 2, "no central directory entry");
                stamps.Add((BitConverter.ToUInt16(zip, pos + 12), BitConverter.ToUInt16(zip, pos + 14)));
                int local = BitConverter.ToInt32(zip, pos + 42);
                Assert.True(zip[local] == 0x50 && zip[local + 1] == 0x4B && zip[local + 2] == 3 && zip[local + 3] == 4, "no local file header");
                stamps.Add((BitConverter.ToUInt16(zip, local + 10), BitConverter.ToUInt16(zip, local + 12)));
                pos += 46 + BitConverter.ToUInt16(zip, pos + 28) + BitConverter.ToUInt16(zip, pos + 30) + BitConverter.ToUInt16(zip, pos + 32);
            }
            return stamps;
        }

        /// <summary>
        /// Every zip entry of a written package carries 1980-01-01 00:00:00 (DOS date 0x0021, time 0), not the time of the write: the
        /// time stamp fields are read from the raw headers, so the test does not depend on the clock, and through ZipArchive.
        /// </summary>
        // Guide claim: file-formats#precision
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Write_EveryZipEntry_HasTheFixedTime(bool combine)
        {
            byte[] package = WritePackage(AttributeSphere(new Vector3d(1, 2, 3)), combine);
            List<(ushort time, ushort date)> stamps = ZipTimeStamps(package);
            Assert.Equal(6, stamps.Count);      // [Content_Types].xml, _rels/.rels, 3D/3dmodel.model: a central and a local header each
            foreach (var (time, date) in stamps) {
                Assert.Equal(0, time);
                Assert.Equal(0x0021, date);     // ((1980 - 1980) << 9) | (1 << 5) | 1
            }
            using (var zip = new ZipArchive(new MemoryStream(package), ZipArchiveMode.Read)) {
                Assert.Equal(3, zip.Entries.Count);
                foreach (ZipArchiveEntry e in zip.Entries)
                    Assert.Equal(new DateTime(1980, 1, 1, 0, 0, 0), e.LastWriteTime.DateTime);
            }
        }

        /// <summary>
        /// Two writes of the same meshes give the same bytes, the package still reads back as the same mesh bit for bit, and the read
        /// meshes write the same package again, for every member of Similarity.All(). (Two writes within one 2 s tick of the zip
        /// time stamp were the same bytes before the fixed time too: Write_EveryZipEntry_HasTheFixedTime is the test of the change.)
        /// </summary>
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Write_Twice_SameBytes_AndTheSameMeshBack(string similarity)
        {
            DMesh3 mesh = Invariance.Transformed(AttributeSphere(Vector3d.Zero), Similarity.ByName(similarity));
            byte[] first = WritePackage(mesh), second = WritePackage(mesh);
            Assert.True(first.SequenceEqual(second), "two writes of one mesh differ");
            IOReadResult r;
            List<DMesh3> back = Read(first, out r);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(2, back.Count);
            foreach (DMesh3 b in back) {
                AssertSameTopology(mesh, b);
                Assert.Equal(0, MaxPositionError(mesh, b));
                Assert.True(b.IsClosed());
            }
            // a second generation: the read meshes write the same package again
            var again = new MemoryStream();
            Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(again, new List<WriteMesh> { new WriteMesh(back[0], "part"), new WriteMesh(back[1], "copy") }, WriteOptions.Defaults).code);
            Assert.True(first.SequenceEqual(again.ToArray()), "the package of the read meshes differs from the first");
        }

        [Fact]
        public void Read_ComponentInAnotherPart_TakesTheObjectOfThatPart()
        {
            // production extension: object 1 exists in both parts, the path says which one is meant
            string other = Model("<object id=\"1\" type=\"model\">" + TetMesh.Replace("x=\"1\"", "x=\"5\"") + "</object>", "");
            string root = Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\"><components xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\">" +
                "<component objectid=\"1\" p:path=\"/3D/other.model\"/></components></object>", "<item objectid=\"2\"/>");
            MemoryStream ms = new MemoryStream();
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                write_entry(zip, "_rels/.rels", Rels);
                write_entry(zip, "3D/model.model", root);
                write_entry(zip, "3D/other.model", other);
            }
            List<DMesh3> meshes = Read(ms.ToArray(), out IOReadResult result);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(5.0, Assert.Single(meshes).GetBounds().Max.x);
        }

        [Fact]
        public void Read_StartPartMissing_IsAnErrorNamingThePart()
        {
            byte[] package = MakePackage(Model("", ""), Rels, "3D/elsewhere.model");
            List<DMesh3> meshes = Read(package, out IOReadResult result);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("3D/model.model", result.message);
            Assert.Empty(meshes);
        }

        // ---- checksums (ZipArchive compares none, so a changed byte used to be read as if it were the file) ----

        // two tetrahedra: the parts are the relationships, the model and a second model part
        static byte[] ThreePartPackage(CompressionLevel level, string comment = "")
        {
            string other = Model("<object id=\"1\" type=\"model\">" + TetMesh.Replace("x=\"1\"", "x=\"5\"") + "</object>", "");
            string root = Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>" +
                "<object id=\"2\" type=\"model\"><components xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\">" +
                "<component objectid=\"1\" p:path=\"/3D/other.model\"/></components></object>",
                "<item objectid=\"2\"/><item objectid=\"1\"/>");
            MemoryStream ms = new MemoryStream();
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                foreach (string[] part in new[] { new[] { "_rels/.rels", Rels }, new[] { "3D/model.model", root }, new[] { "3D/other.model", other } })
                    using (Stream s = zip.CreateEntry(part[0], level).Open()) {
                        byte[] b = Encoding.UTF8.GetBytes(part[1]);
                        s.Write(b, 0, b.Length);
                    }
            }
            byte[] package = ms.ToArray();
            if (comment == "")
                return package;
            byte[] text = Encoding.ASCII.GetBytes(comment);
            package[package.Length - 2] = (byte)text.Length;
            package[package.Length - 1] = (byte)(text.Length >> 8);
            return package.Concat(text).ToArray();
        }

        static List<string> Warnings(byte[] package)
        {
            List<string> warnings = new List<string>();
            ThreeMFReader reader = new ThreeMFReader();
            reader.warningEvent += (text, _) => warnings.Add(text);
            reader.Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder());
            return warnings;
        }

        static uint Get32(byte[] b, int i) => BitConverter.ToUInt32(b, i);

        // the places of the records of the zip list of entries
        static List<int> DirectoryRecords(byte[] package)
        {
            List<int> records = new List<int>();
            for (int i = 0; i + 46 <= package.Length; ++i)
                if (Get32(package, i) == 0x02014b50) records.Add(i);
            return records;
        }

        static string UnpackedData(byte[] package)
        {
            StringBuilder text = new StringBuilder();
            using (ZipArchive zip = new ZipArchive(new MemoryStream(package), ZipArchiveMode.Read))
                foreach (ZipArchiveEntry entry in zip.Entries)
                    using (Stream s = entry.Open()) {
                        MemoryStream data = new MemoryStream();
                        s.CopyTo(data);
                        text.Append(Convert.ToBase64String(data.ToArray())).Append('|');
                    }
            return text.ToString();
        }

        static string Shape(List<DMesh3> meshes) =>
            string.Join("|", meshes.Select(m => string.Join(" ", m.Vertices()) + ";" + string.Join(" ", m.Triangles())));

        // every byte of the data of every part, one bit changed: an error, or (a bit that deflate ignores) the same data and meshes
        [Theory]
        [InlineData(CompressionLevel.NoCompression)]
        [InlineData(CompressionLevel.Optimal)]
        public void Read_ChangedByteOfThePartData_IsAnError(CompressionLevel level)
        {
            byte[] package = ThreePartPackage(level);
            string expected = Shape(Read(package, out IOReadResult ok));
            Assert.Equal(IOCode.Ok, ok.code);
            Assert.Empty(Warnings(package));
            int errors = 0, same = 0;
            List<int> records = DirectoryRecords(package);
            Assert.Equal(3, records.Count);
            foreach (int record in records) {
                int local = (int)Get32(package, record + 42), size = (int)Get32(package, record + 20);
                int data = local + 30 + BitConverter.ToUInt16(package, local + 26) + BitConverter.ToUInt16(package, local + 28);
                for (int i = 0; i < size; ++i) {
                    byte[] damaged = (byte[])package.Clone();
                    damaged[data + i] ^= (byte)(1 << (i % 8));
                    List<DMesh3> meshes = Read(damaged, out IOReadResult result);
                    if (result.code == IOCode.Ok) {
                        Assert.Equal(expected, Shape(meshes));
                        Assert.True(UnpackedData(package) == UnpackedData(damaged), $"changed data of byte {i} read without an error");
                        ++same;
                    } else {
                        Assert.Equal(IOCode.FileParsingError, result.code);
                        ++errors;
                    }
                }
            }
            Assert.True(same <= 12, $"{same} changed bytes unpack to the same data, {errors} are errors");
            Assert.True(errors > 500);
        }

        // the checksum in the list of entries changed: the data is another than the one written, whichever part it is
        [Theory]
        [InlineData(0, "_rels/.rels")]
        [InlineData(1, "3D/model.model")]
        [InlineData(2, "3D/other.model")]
        public void Read_WrongChecksum_IsAnErrorNamingThePart(int part, string name)
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            package[DirectoryRecords(package)[part] + 16 + part] ^= 1;
            Read(package, out IOReadResult result);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains(name + " is damaged", result.message);
        }

        // packed data that cannot be unpacked: the error names the part too (the runtime's own message does not)
        [Theory]
        [InlineData(0, "_rels/.rels")]
        [InlineData(1, "3D/model.model")]
        [InlineData(2, "3D/other.model")]
        public void Read_BrokenPackedData_IsAnErrorNamingThePart(int part, string name)
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            int local = BitConverter.ToInt32(package, DirectoryRecords(package)[part] + 42);
            int data = local + 30 + BitConverter.ToUInt16(package, local + 26) + BitConverter.ToUInt16(package, local + 28);
            package[data] = 0x07;       // a deflate block of the reserved type
            Read(package, out IOReadResult result);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains(name + " is damaged", result.message);
        }

        // a stream that cannot seek (a download, eg): the same meshes and the same errors
        sealed class ForwardStream : MemoryStream
        {
            public ForwardStream(byte[] data) : base(data, false) { }
            public override bool CanSeek => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override long Seek(long offset, SeekOrigin loc) => throw new NotSupportedException();
        }

        [Fact]
        public void Read_StreamWithoutSeek_IsCheckedToo()
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            string expected = Shape(Read(package, out IOReadResult _));
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new ThreeMFReader().Read(new ForwardStream(package), ReadOptions.Defaults, builder).code);
            Assert.Equal(expected, Shape(builder.Meshes));

            package[DirectoryRecords(package)[1] + 16] ^= 1;
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new ForwardStream(package), ReadOptions.Defaults, new DMesh3Builder()).code);
        }

        // a comment behind the zip list (the longest one the format allows too): the checksums are still found
        [Theory]
        [InlineData(1)]
        [InlineData(65535)]
        public void Read_PackageWithAComment_IsChecked(int length)
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal, new string('c', length));
            List<DMesh3> meshes = Read(package, out IOReadResult result);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Equal(2, meshes.Count);
            package[DirectoryRecords(package)[1] + 16] ^= 1;
            Read(package, out result);
            Assert.Equal(IOCode.FileParsingError, result.code);
        }

        // zip64: the place of the list stands in a record of its own (packages above 4 GB, and some writers always).
        // The end record asks for it with all bits set in any of its values; what else it says does not count then.
        static byte[] Zip64Package(ushort disk, ushort count, uint start, int comment, out List<int> records)
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            records = DirectoryRecords(package);
            int end = package.Length - 22;
            Assert.Equal(0x06054b50u, Get32(package, end));
            MemoryStream ms = new MemoryStream();
            BinaryWriter w = new BinaryWriter(ms);
            w.Write(package, 0, end);
            w.Write(0x06064b50u); w.Write(44L); w.Write((ushort)45); w.Write((ushort)45); w.Write(0u); w.Write(0u);
            w.Write(3L); w.Write(3L); w.Write((long)(end - records[0])); w.Write((long)records[0]);
            w.Write(0x07064b50u); w.Write(0u); w.Write((long)end); w.Write(1u);
            w.Write(0x06054b50u); w.Write(disk); w.Write(disk); w.Write(count); w.Write(count);
            w.Write(0xffffffffu); w.Write(start); w.Write((ushort)comment); w.Write(new byte[comment]);
            w.Flush();
            return ms.ToArray();
        }

        [Theory]
        [InlineData(0, 0xffff, 0xffffffff, 0)]
        [InlineData(0, 3, 0xffffffff, 65535)]
        [InlineData(0, 0xffff, 0, 0)]
        [InlineData(0xffff, 3, 0, 0)]
        public void Read_Zip64Package_IsChecked(int disk, int count, uint start, int comment)
        {
            byte[] zip64 = Zip64Package((ushort)disk, (ushort)count, start, comment, out List<int> records);
            Assert.Equal(2, Read(zip64, out IOReadResult result).Count);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Empty(Warnings(zip64));
            zip64[records[1] + 16] ^= 1;
            Read(zip64, out result);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("3D/model.model is damaged", result.message);
        }

        // a zip file stored inside the package has a list and an end record of its own: the last ones count
        [Fact]
        public void Read_PackageHoldingAnotherZip_IsChecked()
        {
            MemoryStream ms = new MemoryStream();
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                using (Stream s = zip.CreateEntry("Metadata/inner.zip", CompressionLevel.NoCompression).Open()) {
                    byte[] inner = ThreePartPackage(CompressionLevel.Optimal);
                    s.Write(inner, 0, inner.Length);
                }
                write_entry(zip, "_rels/.rels", Rels);
                write_entry(zip, "3D/model.model", Model("<object id=\"1\" type=\"model\">" + TetMesh + "</object>", "<item objectid=\"1\"/>"));
            }
            byte[] package = ms.ToArray();
            Assert.Single(Read(package, out IOReadResult result));
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Empty(Warnings(package));
            package[DirectoryRecords(package).Last() + 16] ^= 1;
            Read(package, out result);
            Assert.Equal(IOCode.FileParsingError, result.code);
        }

        // a stream may return fewer bytes than asked for (a network or packed stream)
        sealed class ShortReadStream : MemoryStream
        {
            public ShortReadStream(byte[] data) : base(data, false) { }
            public override int Read(byte[] buffer, int offset, int count) => base.Read(buffer, offset, Math.Min(count, 7));
#if NETCOREAPP
            public override int Read(Span<byte> buffer) => base.Read(buffer.Slice(0, Math.Min(buffer.Length, 7)));
#endif
        }

        [Fact]
        public void Read_StreamWithShortReads_IsChecked()
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            List<string> warnings = new List<string>();
            ThreeMFReader reader = new ThreeMFReader();
            reader.warningEvent += (text, _) => warnings.Add(text);
            Assert.Equal(IOCode.Ok, reader.Read(new ShortReadStream(package), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Empty(warnings);
            package[DirectoryRecords(package)[1] + 16] ^= 1;
            Assert.Equal(IOCode.FileParsingError, reader.Read(new ShortReadStream(package), ReadOptions.Defaults, new DMesh3Builder()).code);
        }

        // extra fields and comments of the entries (many writers store file times or rights there) lie between the checksums
        [Fact]
        public void Read_EntriesWithExtraFieldsAndComments_AreChecked()
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            List<int> records = DirectoryRecords(package);
            int end = package.Length - 22;
            List<byte> longer = package.Take(records[0]).ToList();
            for (int k = 0; k < 3; ++k) {
                byte[] record = package.Skip(records[k]).Take((k < 2 ? records[k + 1] : end) - records[k]).ToArray();
                record[30] = (byte)(8 + k);     // extra field: id 0x5455, its length, data
                record[32] = (byte)(3 * k + 1); // comment
                longer.AddRange(record);
                longer.AddRange(new byte[] { 0x55, 0x54, (byte)(4 + k), 0 });
                longer.AddRange(new byte[4 + k]);
                longer.AddRange(Enumerable.Repeat((byte)'c', 3 * k + 1));
            }
            int size = longer.Count - records[0];
            longer.AddRange(package.Skip(end));
            byte[] changed = longer.ToArray();
            BitConverter.GetBytes(size).CopyTo(changed, changed.Length - 22 + 12);

            Assert.Equal(2, Read(changed, out IOReadResult result).Count);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Empty(Warnings(changed));
            changed[DirectoryRecords(changed)[2] + 16] ^= 1;
            Read(changed, out result);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("3D/other.model is damaged", result.message);
        }

        // a list that is not where it should be: said so, nothing compared, no exception
        [Fact]
        public void Checksums_ListNotFound_AreNotKnown()
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            byte[] outside = (byte[])package.Clone(), elsewhere = (byte[])package.Clone();
            BitConverter.GetBytes(package.Length).CopyTo(outside, package.Length - 22 + 16);
            BitConverter.GetBytes(5).CopyTo(elsewhere, package.Length - 22 + 16);
            using (ZipArchive zip = new ZipArchive(new MemoryStream(package), ZipArchiveMode.Read)) {
                foreach (byte[] data in new[] { new byte[0], new byte[21], new byte[100], outside, elsewhere }) {
                    MemoryStream stream = new MemoryStream(data);
                    stream.Position = data.Length / 2;
                    ZipChecksums checksums = new ZipChecksums(stream, zip);
                    Assert.False(checksums.Known);
                    Assert.Equal(data.Length / 2, stream.Position);
                    using (Stream s = checksums.Open(zip.Entries[1]))
                        Assert.Contains("<model", new StreamReader(s).ReadToEnd());
                }
            }
        }

        // the CRC-32 itself: the check value of the standard, and the same sum in pieces of any length
        [Fact]
        public void Checksum_KnownValue_AndInPieces()
        {
            byte[] digits = Encoding.ASCII.GetBytes("123456789");
            Assert.Equal(0xCBF43926u, ZipChecksums.Update(0, digits, 0, 9));
            Assert.Equal(0u, ZipChecksums.Update(0, digits, 0, 0));
            byte[] data = new byte[1000];
            new Random(5).NextBytes(data);
            uint all = ZipChecksums.Update(0, data, 0, data.Length);
            for (int step = 1; step < 40; ++step) {
                uint crc = 0;
                for (int i = 0; i < data.Length; i += step)
                    crc = ZipChecksums.Update(crc, data, i, Math.Min(step, data.Length - i));
                Assert.Equal(all, crc);
            }
        }

        // the position of the caller's stream does not matter, as before
        [Fact]
        public void Read_StreamNotAtItsStart_ReadsThePackage()
        {
            byte[] package = ThreePartPackage(CompressionLevel.Optimal);
            MemoryStream ms = new MemoryStream(package) { Position = 7 };
            DMesh3Builder builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new ThreeMFReader().Read(ms, ReadOptions.Defaults, builder).code);
            Assert.Equal(2, builder.Meshes.Count);
            Assert.True(ms.CanRead);
        }

        [Fact]
        public void StandardMeshReader_ThreeMFTriangleSets_WarnsWithoutCreatingGroups()
        {
            DMesh3 box = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            box.EnableTriangleGroups();
            int idx = 0;
            foreach (int tid in box.TriangleIndices())
                box.SetTriangleGroup(tid, idx++ < 6 ? 1 : 2);

            byte[] groupedPkg;
            using (var ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(
                    ms,
                    new List<WriteMesh> { new WriteMesh(box, "cube") },
                    null,
                    WriteOptions.Defaults,
                    new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true });
                Assert.Equal(IOCode.Ok, wr.code);
                groupedPkg = ms.ToArray();
            }

            var warnings = new List<string>();
            List<DMesh3> meshes = StandardMeshReader.ReadMeshes(new MemoryStream(groupedPkg), "3mf", (msg, _) => warnings.Add(msg));
            DMesh3 loaded = Assert.Single(meshes);
            Assert.Equal(12, loaded.TriangleCount);
            Assert.True(loaded.IsClosed());
            Assert.False(loaded.HasTriangleGroups);
            Assert.Contains(warnings, w => w.IndexOf("triangle sets", StringComparison.OrdinalIgnoreCase) >= 0);

            // Overlapping triangle sets also warn and are not turned into triangle groups:
            string overlapModel =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"" +
                " xmlns:t=\"http://schemas.microsoft.com/3dmanufacturing/trianglesets/2021/07\">" +
                "<resources><object id=\"1\" type=\"model\">" +
                TetMesh.Replace("</mesh>",
                    "<t:trianglesets>" +
                    "<t:triangleset name=\"a\" identifier=\"a\"><t:ref index=\"0\"/><t:ref index=\"1\"/></t:triangleset>" +
                    "<t:triangleset name=\"b\" identifier=\"b\"><t:ref index=\"1\"/><t:ref index=\"2\"/></t:triangleset>" +
                    "</t:trianglesets></mesh>") +
                "</object></resources><build><item objectid=\"1\"/></build></model>";
            byte[] overlapPkg = MakePackage(overlapModel);
            var overlapWarnings = new List<string>();
            List<DMesh3> overlapMeshes = StandardMeshReader.ReadMeshes(new MemoryStream(overlapPkg), "3mf", (msg, _) => overlapWarnings.Add(msg));
            DMesh3 overlapLoaded = Assert.Single(overlapMeshes);
            Assert.Equal(4, overlapLoaded.TriangleCount);
            Assert.True(overlapLoaded.IsClosed());
            Assert.False(overlapLoaded.HasTriangleGroups);
            Assert.Contains(overlapWarnings, w => w.IndexOf("triangle sets", StringComparison.OrdinalIgnoreCase) >= 0);

            // Plain 3MF without triangle sets emits no triangle-sets warning:
            byte[] plainPkg;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "plain") }, null, WriteOptions.Defaults).code);
                plainPkg = ms.ToArray();
            }
            var plainWarnings = new List<string>();
            List<DMesh3> plainMeshes = StandardMeshReader.ReadMeshes(new MemoryStream(plainPkg), "3mf", (msg, _) => plainWarnings.Add(msg));
            Assert.Equal(12, Assert.Single(plainMeshes).TriangleCount);
            Assert.DoesNotContain(plainWarnings, w => w.IndexOf("triangle sets", StringComparison.OrdinalIgnoreCase) >= 0);
        }
    }
}
