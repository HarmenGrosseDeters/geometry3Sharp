using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Threading;
using System.Xml;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class ThreeMFExtensionsTests
    {
        const string RelsXml =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
            "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
            "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>" +
            "</Relationships>";

        const string TetVertices =
            "<vertices>" +
            "<vertex x=\"0\" y=\"0\" z=\"0\"/>" +
            "<vertex x=\"1\" y=\"0\" z=\"0\"/>" +
            "<vertex x=\"0\" y=\"1\" z=\"0\"/>" +
            "<vertex x=\"0\" y=\"0\" z=\"1\"/>" +
            "</vertices>";

        const string TetTriangles =
            "<triangles>" +
            "<triangle v1=\"0\" v2=\"2\" v3=\"1\"/>" +
            "<triangle v1=\"0\" v2=\"1\" v3=\"3\"/>" +
            "<triangle v1=\"0\" v2=\"3\" v3=\"2\"/>" +
            "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/>" +
            "</triangles>";

        static byte[] MakePackage(string modelXml, params KeyValuePair<string, string>[] extraParts)
        {
            MemoryStream ms = new MemoryStream();
            using (ZipArchive zip = new ZipArchive(ms, ZipArchiveMode.Create, true)) {
                WriteEntry(zip, "_rels/.rels", RelsXml);
                WriteEntry(zip, "3D/3dmodel.model", modelXml);
                foreach (KeyValuePair<string, string> part in extraParts)
                    WriteEntry(zip, part.Key, part.Value);
            }
            return ms.ToArray();
        }

        static void WriteEntry(ZipArchive zip, string name, string text)
        {
            ZipArchiveEntry e = zip.CreateEntry(name, CompressionLevel.Optimal);
            e.LastWriteTime = new DateTimeOffset(1980, 1, 1, 0, 0, 0, TimeSpan.Zero);
            using (Stream s = e.Open()) {
                byte[] b = new UTF8Encoding(false).GetBytes(text);
                s.Write(b, 0, b.Length);
            }
        }

        static string ModelXml(string resources, string build, string extraModelAttrs = "")
        {
            return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model xmlns=\"" + ThreeMFExtensions.CoreNamespace + "\" " +
                "xmlns:m=\"" + ThreeMFExtensions.MaterialNamespace + "\" " +
                "xmlns:t=\"" + ThreeMFExtensions.TriangleSetsNamespace + "\" " +
                "xmlns:b=\"" + ThreeMFExtensions.BeamLatticeNamespace + "\" " +
                "unit=\"millimeter\" " + extraModelAttrs + ">" +
                "<resources>" + resources + "</resources><build>" + build + "</build></model>";
        }

        static DMesh3 MakeTet()
        {
            DMesh3 m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            m.AppendVertex(new Vector3d(1, 0, 0));
            m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(0, 2, 1);
            m.AppendTriangle(0, 1, 3);
            m.AppendTriangle(0, 3, 2);
            m.AppendTriangle(1, 2, 3);
            return m;
        }

        static DMesh3 MakeGroupedBox()
        {
            DMesh3 box = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 2, 3))
            }.Generate().MakeDMesh();
            box.EnableTriangleGroups();
            int i = 0;
            foreach (int tid in box.TriangleIndices()) {
                if (i < 5)
                    box.SetTriangleGroup(tid, 10);
                else if (i == 5 || i == 7 || i == 9)
                    box.SetTriangleGroup(tid, 20);
                else
                    box.SetTriangleGroup(tid, 30);
                i++;
            }
            return box;
        }

        static double SignedVolume(DMesh3 m)
        {
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
        }

        static void AssertAllFinite(DMesh3 m)
        {
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z),
                    "Non-finite vertex " + vid + ": " + p);
            }
        }

        static string ReadModelXml(byte[] package)
        {
            using (ZipArchive zip = new ZipArchive(new MemoryStream(package), ZipArchiveMode.Read)) {
                ZipArchiveEntry e = zip.GetEntry("3D/3dmodel.model");
                Assert.NotNull(e);
                using (StreamReader sr = new StreamReader(e.Open(), Encoding.UTF8))
                    return sr.ReadToEnd();
            }
        }

        [Fact]
        public void BaseMaterials_And_ColorGroup_RoundTrip_AndVertexColorTransfer()
        {
            DMesh3 tet = MakeTet();
            var baseMats = ThreeMFPropertyGroup.CreateBaseMaterials(1, new[] {
                new ThreeMFBaseMaterial("PLA Red", new Colorb(255, 0, 0, 255)),
                new ThreeMFBaseMaterial("PETG Translucent", new Colorb(0, 128, 255, 128))
            });
            var colorGroup = ThreeMFPropertyGroup.CreateColorGroup(2, new[] {
                new Colorb(16, 32, 48, 255),
                new Colorb(200, 100, 50, 192),
                new Colorb(10, 240, 120, 255)
            });

            var ext = new ThreeMFWriteExtensions();
            ext.PropertyGroups[1] = baseMats;
            ext.PropertyGroups[2] = colorGroup;
            ext.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                new ThreeMFMeshWriteExtensions {
                    ObjectPropertyGroupId = 1,
                    ObjectPropertyIndex = 0,
                    TriangleProperties = new[] {
                        ThreeMFTriangleProperty.None,                    // inherits object pid=1, pindex=0
                        new ThreeMFTriangleProperty(1, 1),               // uniform override in basematerials
                        new ThreeMFTriangleProperty(2, 0, 1, 2),         // per-corner colors in colorgroup
                        new ThreeMFTriangleProperty(2, 2, 0, 1)          // per-corner colors in colorgroup
                    }
                }
            };

            byte[] bytes;
            using (MemoryStream ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet, "colored_tet") }, null, WriteOptions.Defaults, ext);
                Assert.Equal(IOCode.Ok, wr.code);
                bytes = ms.ToArray();
            }

            string writtenXml = ReadModelXml(bytes);
            XmlDocument writtenDoc = new XmlDocument();
            writtenDoc.LoadXml(writtenXml);
            var seenIds = new HashSet<string>();
            foreach (XmlNode resNode in writtenDoc.DocumentElement.GetElementsByTagName("resources")[0].ChildNodes) {
                if (resNode is XmlElement re && re.HasAttribute("id"))
                    Assert.True(seenIds.Add(re.GetAttribute("id")), "Duplicate resource id emitted: " + re.GetAttribute("id"));
            }

            // Default read: vertex colors are NOT enabled unless opted in, while Extensions holds exact metadata.
            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var warnings = new List<string>();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            using (MemoryStream ms = new MemoryStream(bytes)) {
                IOReadResult rr = reader.Read(ms, ReadOptions.Defaults, builder);
                Assert.Equal(IOCode.Ok, rr.code);
            }
            Assert.Empty(warnings);
            DMesh3 mDefault = Assert.Single(builder.Meshes);
            Assert.False(mDefault.HasVertexColors);
            Assert.Equal(2, reader.Extensions.PropertyGroups.Count);
            Assert.Equal("PETG Translucent", reader.Extensions.PropertyGroups[1].BaseMaterials[1].Name);
            Assert.Equal(new Colorb(0, 128, 255, 128), reader.Extensions.PropertyGroups[1].BaseMaterials[1].DisplayColor);

            ThreeMFMeshExtensions mext = Assert.Single(reader.Extensions.Meshes);
            Assert.Equal(1, mext.ObjectPropertyGroupId);
            Assert.Equal(0, mext.ObjectPropertyIndex);
            Assert.Equal(4, mext.TriangleProperties.Count);

            Colorb c1, c2, c3;
            Assert.True(mext.TryGetTriangleCornerColors(0, reader.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(255, 0, 0, 255), c1);
            Assert.Equal(c1, c2);
            Assert.Equal(c1, c3);

            Assert.True(mext.TryGetTriangleCornerColors(1, reader.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(0, 128, 255, 128), c1);

            Assert.True(mext.TryGetTriangleCornerColors(2, reader.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(16, 32, 48, 255), c1);
            Assert.Equal(new Colorb(200, 100, 50, 192), c2);
            Assert.Equal(new Colorb(10, 240, 120, 255), c3);

            // Opt-in vertex color transfer.
            var colorReader = new ThreeMFReader { ConvertToMillimeters = false, TransferColorsToVertices = true };
            var colorBuilder = new DMesh3Builder();
            using (MemoryStream ms = new MemoryStream(bytes)) {
                Assert.Equal(IOCode.Ok, colorReader.Read(ms, ReadOptions.Defaults, colorBuilder).code);
            }
            DMesh3 mCol = Assert.Single(colorBuilder.Meshes);
            Assert.True(mCol.HasVertexColors);
            // Vertex 0 touches tri 0 (255,0,0), tri 1 (0,128,255), tri 2 (16,32,48) -> avg (271/3, 160/3, 303/3) / 255
            Vector3f v0c = mCol.GetVertexColor(0);
            Assert.True(Math.Abs(v0c.x - 271.0f / (3.0f * 255.0f)) <= 1e-5f);
            Assert.True(Math.Abs(v0c.y - 160.0f / (3.0f * 255.0f)) <= 1e-5f);
            Assert.True(Math.Abs(v0c.z - 303.0f / (3.0f * 255.0f)) <= 1e-5f);
        }

        [Fact]
        public void MirroredTransform_SwapsCornerProperties_ToMatchTurnedTriangle()
        {
            string model = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"#ff0000\"/><m:color color=\"#00ff00\"/><m:color color=\"#0000ff\"/></m:colorgroup>" +
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\" pid=\"1\" p1=\"0\" p2=\"1\" p3=\"2\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\"/>" +
                "<triangle v1=\"0\" v2=\"3\" v3=\"2\"/>" +
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/>" +
                "</triangles></mesh></object>",
                "<item objectid=\"1\" transform=\"-1 0 0 0 1 0 0 0 1 0 0 0\"/>");

            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);

            ThreeMFMeshExtensions mext = Assert.Single(reader.Extensions.Meshes);
            Colorb c1, c2, c3;
            Assert.True(mext.TryGetTriangleCornerColors(0, reader.Extensions, out c1, out c2, out c3));
            // Mirroring swaps v2 <-> v3, so corner colors must be (p1=red, p3=blue, p2=green).
            Assert.Equal(new Colorb(255, 0, 0, 255), c1);
            Assert.Equal(new Colorb(0, 0, 255, 255), c2);
            Assert.Equal(new Colorb(0, 255, 0, 255), c3);
            Assert.False(mext.TryGetTriangleCornerColors(1, reader.Extensions, out _, out _, out _));
        }

        [Fact]
        public void TriangleSets_MultiGroupDMesh3_RoundTrip_UsesRefRangeAndRef()
        {
            DMesh3 box = MakeGroupedBox();
            var ext = new ThreeMFWriteExtensions {
                WriteTriangleSetsFromGroups = true,
                TriangleSetNameFunc = gid => "Extruder_" + gid,
                TriangleSetIdentifierFunc = gid => "ext_" + gid
            };

            byte[] bytes;
            using (MemoryStream ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "multi_mat_box") }, null, WriteOptions.Defaults, ext);
                Assert.Equal(IOCode.Ok, wr.code);
                bytes = ms.ToArray();
            }

            string xml = ReadModelXml(bytes);
            Assert.DoesNotContain("refrange", xml);
            Assert.Contains("ref index=", xml);

            var reader = new ThreeMFReader { ConvertToMillimeters = false, ApplyTriangleSetsToGroups = true };
            var warnings = new List<string>();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(bytes), ReadOptions.Defaults, builder).code);
            Assert.Empty(warnings);

            DMesh3 back = Assert.Single(builder.Meshes);
            Assert.True(back.HasTriangleGroups);
            Assert.Equal(box.TriangleCount, back.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(back, checkSelfIntersections: true));

            ThreeMFMeshExtensions mext = Assert.Single(reader.Extensions.Meshes);
            Assert.Equal(3, mext.TriangleSets.Count);
            Assert.Equal("Extruder_10", mext.TriangleSets[0].Name);
            Assert.Equal("ext_10", mext.TriangleSets[0].Identifier);
            Assert.Equal(5, mext.TriangleSets[0].TriangleIndices.Count);
            Assert.Equal("Extruder_20", mext.TriangleSets[1].Name);
            Assert.Equal(3, mext.TriangleSets[1].TriangleIndices.Count);
            Assert.Equal("Extruder_30", mext.TriangleSets[2].Name);
            Assert.Equal(4, mext.TriangleSets[2].TriangleIndices.Count);

            foreach (ThreeMFTriangleSet ts in mext.TriangleSets) {
                foreach (int tid in ts.TriangleIndices)
                    Assert.Equal(ts.GroupId, back.GetTriangleGroup(tid));
            }

            // Opt-in compact range encoding emits t:refrange and round-trips identically.
            ext.WriteTriangleSetRanges = true;
            byte[] rangeBytes;
            using (MemoryStream ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "multi_mat_box") }, null, WriteOptions.Defaults, ext);
                Assert.Equal(IOCode.Ok, wr.code);
                rangeBytes = ms.ToArray();
            }

            string rangeXml = ReadModelXml(rangeBytes);
            Assert.Contains("refrange", rangeXml);
            Assert.Contains("ref index=", rangeXml);

            var rangeReader = new ThreeMFReader { ConvertToMillimeters = false, ApplyTriangleSetsToGroups = true };
            var rangeWarnings = new List<string>();
            rangeReader.warningEvent += (m, _) => rangeWarnings.Add(m);
            var rangeBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rangeReader.Read(new MemoryStream(rangeBytes), ReadOptions.Defaults, rangeBuilder).code);
            Assert.Empty(rangeWarnings);
            DMesh3 rangeBack = Assert.Single(rangeBuilder.Meshes);
            Assert.Equal(box.TriangleCount, rangeBack.TriangleCount);
            Assert.Equal(3, rangeReader.Extensions.Meshes[0].TriangleSets.Count);
            for (int i = 0; i < 3; ++i)
                Assert.Equal(mext.TriangleSets[i].TriangleIndices, rangeReader.Extensions.Meshes[0].TriangleSets[i].TriangleIndices);
        }

        [Fact]
        public void BeamLattice_RoundTrip_AndUnitScaling_AndOptionalTessellation()
        {
            BeamLattice3 lattice = new BeamLattice3 {
                MinLength = 0.01,
                DefaultRadius = 0.5,
                DefaultCapMode = BeamLatticeCapMode.Sphere
            };
            lattice.Nodes.AddRange(new[] {
                new Vector3d(0, 0, 0),
                new Vector3d(4, 0, 0),
                new Vector3d(0, 3, 0)
            });
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.5, 0.25, BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Butt));
            lattice.Beams.Add(new BeamLatticeBeam(0, 2, 0.3, 0.3, null, null));

            byte[] bytes;
            using (MemoryStream ms = new MemoryStream()) {
                var writer = new ThreeMFWriter { Unit = "centimeter" };
                IOWriteResult wr = writer.WriteBeamLattice(ms, lattice, WriteOptions.Defaults, "strut_frame");
                Assert.Equal(IOCode.Ok, wr.code);
                bytes = ms.ToArray();
            }

            // Read without scaling and without tessellation (warns that beams are not in the mesh).
            var rawReader = new ThreeMFReader { ConvertToMillimeters = false };
            var warnings = new List<string>();
            rawReader.warningEvent += (m, _) => warnings.Add(m);
            var rawBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rawReader.Read(new MemoryStream(bytes), ReadOptions.Defaults, rawBuilder).code);
            string beamWarn = Assert.Single(warnings);
            Assert.Contains("beam lattice", beamWarn);
            Assert.Contains("not in the mesh", beamWarn);
            Assert.Single(rawReader.Extensions.BeamLattices);
            BeamLattice3 readRaw = rawReader.Extensions.BeamLattices[0];
            Assert.Equal("", readRaw.Validate());
            Assert.Equal(0.01, readRaw.MinLength);
            Assert.Equal(0.5, readRaw.DefaultRadius);
            Assert.Equal(BeamLatticeCapMode.Sphere, readRaw.DefaultCapMode);
            Assert.Equal(3, readRaw.Nodes.Count);
            Assert.Equal(2, readRaw.Beams.Count);
            Assert.Equal(lattice.Beams[0], readRaw.Beams[0]);
            Assert.Equal(lattice.Beams[1], readRaw.Beams[1]);

            // Read scaled to mm with opt-in tessellation (no missing-beams warning).
            var tessReader = new ThreeMFReader { ConvertToMillimeters = true, TessellateBeamLattices = true, BeamLatticeRadialSegments = 10 };
            var tessWarnings = new List<string>();
            tessReader.warningEvent += (m, _) => tessWarnings.Add(m);
            var tessBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, tessReader.Read(new MemoryStream(bytes), ReadOptions.Defaults, tessBuilder).code);
            Assert.Empty(tessWarnings);
            BeamLattice3 readMm = Assert.Single(tessReader.Extensions.BeamLattices);
            Assert.Equal(40.0, readMm.Nodes[1].x, 12);
            Assert.Equal(5.0, readMm.Beams[0].R1, 12);
            Assert.Equal(0.1, readMm.MinLength, 12);
            DMesh3 tessMesh = Assert.Single(tessBuilder.Meshes);
            Assert.True(tessMesh.IsClosed());
            Assert.True(SignedVolume(tessMesh) > 0.0);
            AssertAllFinite(tessMesh);
        }

        [Theory]
        [InlineData(BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere, 0.5, 0.5)]
        [InlineData(BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere, 0.6, 0.25)]
        [InlineData(BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere, 0.9, 0.2)]
        [InlineData(BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere, 3.0, 0.2)] // enclosing sphere
        [InlineData(BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Hemisphere, 0.4, 0.4)]
        [InlineData(BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Hemisphere, 0.6, 0.2)]
        [InlineData(BeamLatticeCapMode.Butt, BeamLatticeCapMode.Butt, 0.5, 0.5)]
        [InlineData(BeamLatticeCapMode.Butt, BeamLatticeCapMode.Butt, 0.7, 0.3)]
        [InlineData(BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Butt, 0.5, 0.3)]
        [InlineData(BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Butt, 0.3, 0.6)]
        public void BeamLattice_SingleBeam_ToDMesh3_IsCleanWatertightAndOutward(
            BeamLatticeCapMode cap1, BeamLatticeCapMode cap2, double r1, double r2)
        {
            var lattice = new BeamLattice3();
            lattice.Nodes.Add(new Vector3d(0, 0, 0));
            lattice.Nodes.Add(new Vector3d(1.5, 2.0, 0.5));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, r1, r2, cap1, cap2));
            Assert.Equal("", lattice.Validate());

            DMesh3 mesh = lattice.ToDMesh3(radialSegments: 12);
            AssertAllFinite(mesh);
            Assert.True(mesh.IsClosed());
            Assert.True(SignedVolume(mesh) > 0.0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
        }

        [Fact]
        public void BeamLattice_RadialSegmentsClamping_AndMinLengthSkip()
        {
            var lattice = new BeamLattice3 { MinLength = 1.0 };
            lattice.Nodes.Add(new Vector3d(0, 0, 0));
            lattice.Nodes.Add(new Vector3d(0, 0, 0.5)); // shorter than MinLength -> skipped
            lattice.Nodes.Add(new Vector3d(0, 0, 4.0)); // length 4.0 -> kept
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.2, 0.2, BeamLatticeCapMode.Butt, BeamLatticeCapMode.Butt));
            lattice.Beams.Add(new BeamLatticeBeam(0, 2, 0.5, 0.5, BeamLatticeCapMode.Butt, BeamLatticeCapMode.Butt));

            // Clamped below MinRadialSegments (3): triangular prism with 2 centers + 2*3 ring verts = 8 verts, 12 tris.
            DMesh3 low = lattice.ToDMesh3(radialSegments: 1);
            Assert.Equal(8, low.VertexCount);
            Assert.Equal(12, low.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(low, checkSelfIntersections: true));

            // Clamped above MaxRadialSegments (128): 2 centers + 2*128 = 258 verts, 4*128 = 512 tris.
            DMesh3 high = lattice.ToDMesh3(radialSegments: 999);
            Assert.Equal(258, high.VertexCount);
            Assert.Equal(512, high.TriangleCount);
            Assert.True(high.IsClosed());
            AssertAllFinite(high);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BeamLattice_ToDMesh3_SimilarityInvariance(string simName)
        {
            Similarity s = Similarity.ByName(simName);
            var baseLat = new BeamLattice3 { DefaultCapMode = BeamLatticeCapMode.Sphere };
            baseLat.Nodes.Add(new Vector3d(0, 0, 0));
            baseLat.Nodes.Add(new Vector3d(3, 1, 2));
            baseLat.Beams.Add(new BeamLatticeBeam(0, 1, 0.4, 0.2, BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere));

            var txLat = new BeamLattice3 { DefaultCapMode = BeamLatticeCapMode.Sphere };
            txLat.Nodes.Add(s.Apply(baseLat.Nodes[0]));
            txLat.Nodes.Add(s.Apply(baseLat.Nodes[1]));
            txLat.Beams.Add(new BeamLatticeBeam(0, 1, s.ApplyLength(0.4), s.ApplyLength(0.2), BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere));

            DMesh3 baseMesh = baseLat.ToDMesh3(12);
            DMesh3 txMesh = txLat.ToDMesh3(12);
            AssertAllFinite(txMesh);
            Assert.True(txMesh.IsClosed());
            Assert.Equal(baseMesh.VertexCount, txMesh.VertexCount);
            Assert.Equal(baseMesh.TriangleCount, txMesh.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(txMesh, checkSelfIntersections: true));

            double baseVol = SignedVolume(baseMesh);
            double txVol = SignedVolume(txMesh);
            double expectedVol = baseVol * s.Scale * s.Scale * s.Scale;
            if (s.IsExact) {
                Assert.True(Math.Abs(txVol - expectedVol) <= 1e-12 * expectedVol,
                    "Exact-scale volume mismatch for " + simName + ": " + txVol + " vs " + expectedVol);
                foreach (int vid in baseMesh.VertexIndices()) {
                    Vector3d b = baseMesh.GetVertex(vid);
                    Vector3d t = txMesh.GetVertex(vid);
                    Assert.Equal(b.x * s.Scale, t.x);
                    Assert.Equal(b.y * s.Scale, t.y);
                    Assert.Equal(b.z * s.Scale, t.z);
                }
            } else {
                Assert.True(Math.Abs(txVol - expectedVol) <= 1e-4 * expectedVol,
                    "Volume mismatch for " + simName + ": " + txVol + " vs " + expectedVol);
            }
        }

        [Fact]
        public void BeamLattice_ToDMesh3_CancellationMidRun_AndDeterminism()
        {
            var lattice = new BeamLattice3();
            lattice.Nodes.Add(new Vector3d(0, 0, 0));
            lattice.Nodes.Add(new Vector3d(2, 0, 0));
            lattice.Nodes.Add(new Vector3d(4, 0, 0));
            lattice.Nodes.Add(new Vector3d(6, 0, 0));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.2, 0.2));
            lattice.Beams.Add(new BeamLatticeBeam(1, 2, 0.2, 0.2));
            lattice.Beams.Add(new BeamLatticeBeam(2, 3, 0.2, 0.2));

            int calls = 0;
            // Cancels after the first beam has already started (kills mutants that drop the in-loop check).
            ProgressCancel cancelMid = new ProgressCancel(() => ++calls >= 3);
            Assert.Throws<OperationCanceledException>(() => lattice.ToDMesh3(12, cancelMid));

            // Subsequent uncancelled call on the same instance succeeds and is bit-for-bit deterministic.
            DMesh3 m1 = lattice.ToDMesh3(12);
            DMesh3 m2 = lattice.ToDMesh3(12);
            Assert.Equal(m1.VertexCount, m2.VertexCount);
            Assert.Equal(m1.TriangleCount, m2.TriangleCount);
            foreach (int vid in m1.VertexIndices()) {
                Vector3d a = m1.GetVertex(vid);
                Vector3d b = m2.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
            }
        }

        [Fact]
        public void WriteExtensions_IsByteReproducible_AndPreserves1980ZipTimestamps()
        {
            DMesh3 box = MakeGroupedBox();
            var lattice = new BeamLattice3 { DefaultRadius = 0.25, DefaultCapMode = BeamLatticeCapMode.Hemisphere };
            lattice.Nodes.Add(new Vector3d(10, 0, 0));
            lattice.Nodes.Add(new Vector3d(12, 0, 0));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.25, 0.25));

            var ext = new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true };
            ext.PropertyGroups[5] = ThreeMFPropertyGroup.CreateBaseMaterials(5, new[] { new ThreeMFBaseMaterial("Steel", new Colorb(120, 120, 130, 255)) });
            ext.PropertyGroups[2] = ThreeMFPropertyGroup.CreateColorGroup(2, new[] { new Colorb(255, 128, 0, 200) });
            ext.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                new ThreeMFMeshWriteExtensions { ObjectPropertyGroupId = 5, ObjectPropertyIndex = 0 },
                new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
            };

            var meshes = new List<WriteMesh> { new WriteMesh(box, "housing"), new WriteMesh(null, "pin") };
            byte[] run1, run2;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                run1 = ms.ToArray();
            }
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                run2 = ms.ToArray();
            }
            Assert.Equal(run1, run2);

            using (ZipArchive zip = new ZipArchive(new MemoryStream(run1), ZipArchiveMode.Read)) {
                foreach (ZipArchiveEntry entry in zip.Entries)
                    Assert.Equal(new DateTime(1980, 1, 1, 0, 0, 0), entry.LastWriteTime.DateTime);
            }
        }

        [Fact]
        public void DefaultWriter_WithoutExtensions_IsByteIdenticalAndOmitsExtensionNamespaces()
        {
            DMesh3 tet = MakeTet();
            var meshes = new List<WriteMesh> { new WriteMesh(tet, "plain") };
            byte[] baseline, emptyExt;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, WriteOptions.Defaults).code);
                baseline = ms.ToArray();
            }
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, new ThreeMFWriteExtensions()).code);
                emptyExt = ms.ToArray();
            }
            Assert.Equal(baseline, emptyExt);
            string xml = ReadModelXml(baseline);
            Assert.DoesNotContain("xmlns:m=", xml);
            Assert.DoesNotContain("xmlns:t=", xml);
            Assert.DoesNotContain("xmlns:b=", xml);
            Assert.DoesNotContain("requiredextensions", xml);
        }

        [Theory]
        [InlineData("#F00")]
        [InlineData("#12345")]
        [InlineData("#1234567")]
        [InlineData("#GGGGGG")]
        [InlineData("FF0000")]
        [InlineData("#123456789")]
        [InlineData("")]
        [InlineData("#FF0000 ")]
        public void Reader_InvalidHexColors_WarnAndDropColor_KeepMesh(string badColor)
        {
            string modelBase = ModelXml(
                "<basematerials id=\"1\"><base name=\"bad\" displaycolor=\"" + badColor + "\"/></basematerials>" +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            var w1 = new List<string>();
            var rdr1 = new ThreeMFReader();
            rdr1.warningEvent += (m, _) => w1.Add(m);
            var b1 = new DMesh3Builder();
            IOReadResult r1 = rdr1.Read(new MemoryStream(MakePackage(modelBase)), ReadOptions.Defaults, b1);
            Assert.Equal(IOCode.Ok, r1.code);
            Assert.Equal(4, Assert.Single(b1.Meshes).TriangleCount);
            Assert.NotEmpty(w1);
            Assert.Empty(rdr1.Extensions.PropertyGroups);

            string modelCol = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"" + badColor + "\"/></m:colorgroup>" +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            var w2 = new List<string>();
            var rdr2 = new ThreeMFReader();
            rdr2.warningEvent += (m, _) => w2.Add(m);
            var b2 = new DMesh3Builder();
            IOReadResult r2 = rdr2.Read(new MemoryStream(MakePackage(modelCol)), ReadOptions.Defaults, b2);
            Assert.Equal(IOCode.Ok, r2.code);
            Assert.Equal(4, Assert.Single(b2.Meshes).TriangleCount);
            Assert.NotEmpty(w2);
            Assert.Empty(rdr2.Extensions.PropertyGroups);
        }

        [Theory]
        // Out-of-range / invalid pid/pindex/p1/p2/p3 and duplicate resource ids
        [InlineData("<object id=\"1\" type=\"model\" pid=\"999\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>", 4)]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\" pindex=\"1\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>", 4)]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\" p1=\"0\" p2=\"5\"/></triangles></mesh></object>", "<item objectid=\"2\"/>", 1)]
        [InlineData("<object id=\"1\" type=\"model\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\" p2=\"0\"/></triangles></mesh></object>", "<item objectid=\"1\"/>", 1)]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><m:colorgroup id=\"1\"><m:color color=\"#00FF00\"/></m:colorgroup>", "", 0)]
        // Out-of-range beam indices and invalid radii/caps
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"9\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"1\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"-1\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"NaN\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"Infinity\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"1\" r2=\"0\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\" cap=\"cone\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\" minlength=\"-0.1\"><b:beams/></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>", 0)]
        // Huge refrange, reversed range, and out-of-range ref
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"bomb\" identifier=\"b\"><t:refrange startindex=\"0\" endindex=\"1000000000\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"rev\" identifier=\"r\"><t:refrange startindex=\"3\" endindex=\"1\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"oob\" identifier=\"o\"><t:ref index=\"4\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>", 4)]
        public void Reader_MalformedExtraData_WarnsAndReturnsOk_KeepingMesh(string resources, string build, int expectedTris)
        {
            byte[] package = MakePackage(ModelXml(resources, build));
            var warnings = new List<string>();
            var reader = new ThreeMFReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            IOReadResult r = reader.Read(new MemoryStream(package), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.NotEmpty(warnings);
            if (build.Length > 0)
                Assert.Equal(expectedTris, Assert.Single(builder.Meshes).TriangleCount);
            else
                Assert.Empty(builder.Meshes);
        }

        [Fact]
        public void Reader_EnforcesMaxBeams_MaxVertices_MaxTriangles_MaxDecompressedBytes_MaxEntries_AndCancel()
        {
            string beamModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\"/><b:beam v1=\"1\" v2=\"2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] beamPkg = MakePackage(beamModel);

            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxBeams = 2 }.Read(new MemoryStream(beamPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overBeams = new ThreeMFReader { MaxBeams = 1 }.Read(new MemoryStream(beamPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overBeams.code);
            Assert.Contains("MaxBeams", overBeams.message);

            string tetModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] tetPkg = MakePackage(tetModel);

            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxVertices = 4 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overVerts = new ThreeMFReader { MaxVertices = 3 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overVerts.code);
            Assert.Contains("MaxVertices", overVerts.message);

            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxTriangles = 4 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overTris = new ThreeMFReader { MaxTriangles = 3 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overTris.code);
            Assert.Contains("MaxTriangles", overTris.message);

            long exactBytes = Encoding.UTF8.GetByteCount(RelsXml) + Encoding.UTF8.GetByteCount(tetModel);
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxDecompressedBytes = exactBytes }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overBytes = new ThreeMFReader { MaxDecompressedBytes = exactBytes - 1 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overBytes.code);
            Assert.Contains("MaxDecompressedBytes", overBytes.message);

            // MakePackage writes 2 entries (_rels/.rels and 3D/3dmodel.model).
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxEntries = 2 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overEntries = new ThreeMFReader { MaxEntries = 1 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overEntries.code);
            Assert.Contains("MaxEntries", overEntries.message);

            // Pre-cancelled token returns GenericReaderError cleanly without leaking exceptions.
            using (var ctsPre = new CancellationTokenSource()) {
                ctsPre.Cancel();
                var rPre = new ThreeMFReader { Cancel = ctsPre.Token };
                IOReadResult cancelPre = rPre.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.GenericReaderError, cancelPre.code);
                Assert.Contains("cancelled", cancelPre.message);
                Assert.Empty(rPre.Extensions.Meshes);
            }

            // Mid-read cancellation during non-seekable stream copy returns GenericReaderError cleanly.
            using (var ctsMid = new CancellationTokenSource()) {
                var rMid = new ThreeMFReader { Cancel = ctsMid.Token };
                using (var cancelStream = new CancelAfterReadsStream(tetPkg, 1, ctsMid)) {
                    IOReadResult cancelMid = rMid.Read(cancelStream, ReadOptions.Defaults, new DMesh3Builder());
                    Assert.Equal(IOCode.GenericReaderError, cancelMid.code);
                    Assert.Contains("cancelled", cancelMid.message);
                    Assert.Empty(rMid.Extensions.Meshes);
                }
            }
        }

        sealed class CancelAfterReadsStream : Stream
        {
            readonly byte[] data;
            readonly int cancelAfterReads;
            readonly CancellationTokenSource cts;
            int pos;
            int reads;

            public CancelAfterReadsStream(byte[] data, int cancelAfterReads, CancellationTokenSource cts)
            {
                this.data = data;
                this.cancelAfterReads = cancelAfterReads;
                this.cts = cts;
            }

            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (pos >= data.Length)
                    return 0;
                int chunk = Math.Min(Math.Min(count, 16), data.Length - pos);
                Buffer.BlockCopy(data, pos, buffer, offset, chunk);
                pos += chunk;
                if (++reads >= cancelAfterReads)
                    cts.Cancel();
                return chunk;
            }
        }

        [Fact]
        public void Reader_SkipsUnknownNamespaces_AndUnsupportedTextureGroups_AndResetsOnReuse()
        {
            string model = ModelXml(
                "<m:texture2dgroup id=\"7\" texid=\"3\"/>" +
                "<x:vendor xmlns:x=\"urn:example:vendor\"><x:note text=\"ok\"/></x:vendor>" +
                "<object id=\"1\" type=\"model\" pid=\"7\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles +
                "<x:extra xmlns:x=\"urn:example:extra\"/></mesh></object>",
                "<item objectid=\"1\"/>");
            var reader = new ThreeMFReader();
            var warnings = new List<string>();
            reader.warningEvent += (w, _) => warnings.Add(w);
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            Assert.Single(builder.Meshes);
            Assert.Contains(warnings, w => w.IndexOf("unsupported property group id 7", StringComparison.OrdinalIgnoreCase) >= 0);

            // Reuse on truncated XML must clear prior Extensions.
            byte[] truncated = MakePackage("<model xmlns=\"" + ThreeMFExtensions.CoreNamespace + "\"><resources>");
            IOReadResult bad = reader.Read(new MemoryStream(truncated), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, bad.code);
            Assert.Empty(reader.Extensions.Meshes);
            Assert.Empty(reader.Extensions.PropertyGroups);
            Assert.Empty(reader.Extensions.BeamLattices);
        }

        [Fact]
        public void Reader_SecondaryModelPart_RemapsCollidingPropertyGroupIds()
        {
            string other = ModelXml(
                "<basematerials id=\"1\"><base name=\"Green\" displaycolor=\"#00FF00\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "");
            string root = ModelXml(
                "<basematerials id=\"1\"><base name=\"Red\" displaycolor=\"#FF0000\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"1\"/><item xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\" p:path=\"/3D/other.model\" objectid=\"1\"/>");
            byte[] pkg = MakePackage(root, new KeyValuePair<string, string>("3D/other.model", other));

            var reader = new ThreeMFReader();
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, builder).code);
            Assert.Equal(2, reader.Extensions.PropertyGroups.Count);
            Assert.Equal(2, reader.Extensions.Meshes.Count);

            Colorb c1, c2, c3;
            Assert.True(reader.Extensions.Meshes[0].TryGetTriangleCornerColors(0, reader.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(255, 0, 0, 255), c1);
            Assert.True(reader.Extensions.Meshes[1].TryGetTriangleCornerColors(0, reader.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(0, 255, 0, 255), c1);
        }

        [Fact]
        public void Writer_ValidationErrors_ReturnWriterErrorAndWriteZeroBytes()
        {
            DMesh3 tet = MakeTet();
            var meshes = new List<WriteMesh> { new WriteMesh(tet, "tet") };

            // 1. Dangling ObjectPropertyGroupId
            using (MemoryStream ms = new MemoryStream()) {
                var ext = new ThreeMFWriteExtensions {
                    MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                        new ThreeMFMeshWriteExtensions { ObjectPropertyGroupId = 42 }
                    }
                };
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                Assert.Equal(0, ms.Length);
            }

            // 2. Wrong TriangleProperties count
            using (MemoryStream ms = new MemoryStream()) {
                var ext = new ThreeMFWriteExtensions();
                ext.PropertyGroups[1] = ThreeMFPropertyGroup.CreateColorGroup(1, new[] { new Colorb(255, 0, 0, 255) });
                ext.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions { TriangleProperties = new[] { new ThreeMFTriangleProperty(1, 0) } }
                };
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                Assert.Equal(0, ms.Length);
            }

            // 3. Invalid BeamLattice (negative radius)
            using (MemoryStream ms = new MemoryStream()) {
                var badLat = new BeamLattice3();
                badLat.Nodes.Add(Vector3d.Zero);
                badLat.Nodes.Add(Vector3d.AxisX);
                badLat.Beams.Add(new BeamLatticeBeam(0, 1, -0.5, 0.5));
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().WriteBeamLattice(ms, badLat, WriteOptions.Defaults).code);
                Assert.Equal(0, ms.Length);
            }

            // 4. Out-of-range explicit TriangleSet index
            using (MemoryStream ms = new MemoryStream()) {
                var ext = new ThreeMFWriteExtensions {
                    MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                        new ThreeMFMeshWriteExtensions {
                            TriangleSets = new[] { new ThreeMFTriangleSet("bad", "b", new[] { 0, 4 }) }
                        }
                    }
                };
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, meshes, null, WriteOptions.Defaults, ext).code);
                Assert.Equal(0, ms.Length);
            }

            // 5. bCombineMeshes = true with multiple meshes and per-mesh extensions
            using (MemoryStream ms = new MemoryStream()) {
                WriteOptions comb = WriteOptions.Defaults;
                comb.bCombineMeshes = true;
                var ext = new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true };
                var twoBoxes = new List<WriteMesh> { new WriteMesh(MakeGroupedBox(), "a"), new WriteMesh(MakeGroupedBox(), "b") };
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, twoBoxes, null, comb, ext).code);
                Assert.Equal(0, ms.Length);
            }
        }

        [Fact]
        public void ExtensionPackage_SeededFuzz_NeverThrows()
        {
            DMesh3 box = MakeGroupedBox();
            var lattice = new BeamLattice3 { DefaultRadius = 0.25 };
            lattice.Nodes.Add(Vector3d.Zero);
            lattice.Nodes.Add(new Vector3d(1, 0, 0));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.25, 0.15, BeamLatticeCapMode.Hemisphere, BeamLatticeCapMode.Butt));
            var ext = new ThreeMFWriteExtensions { WriteTriangleSetsFromGroups = true };
            ext.PropertyGroups[1] = ThreeMFPropertyGroup.CreateBaseMaterials(1, new[] { new ThreeMFBaseMaterial("A", new Colorb(255, 0, 0, 255)) });
            ext.PropertyGroups[2] = ThreeMFPropertyGroup.CreateColorGroup(2, new[] { new Colorb(0, 255, 0, 128) });
            ext.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                new ThreeMFMeshWriteExtensions { ObjectPropertyGroupId = 1, ObjectPropertyIndex = 0 },
                new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
            };

            byte[] seedBytes;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "b"), new WriteMesh(null, "l") }, null, WriteOptions.Defaults, ext).code);
                seedBytes = ms.ToArray();
            }

            Random rng = new Random(4217);
            for (int i = 0; i < 60; ++i) {
                byte[] mutated = (byte[])seedBytes.Clone();
                int kind = rng.Next(3);
                if (kind == 0) {
                    int flips = 1 + rng.Next(6);
                    for (int k = 0; k < flips; ++k)
                        mutated[rng.Next(mutated.Length)] = (byte)rng.Next(256);
                } else if (kind == 1) {
                    int cut = rng.Next(mutated.Length);
                    mutated = mutated.Take(cut).ToArray();
                } else {
                    int pos = rng.Next(mutated.Length);
                    mutated[pos] ^= 0xFF;
                }

                var reader = new ThreeMFReader { MaxElements = 50000, MaxBeams = 1000, MaxDecompressedBytes = 1024 * 1024 };
                var builder = new DMesh3Builder();
                IOReadResult rr = reader.Read(new MemoryStream(mutated), ReadOptions.Defaults, builder);
                Assert.True(rr.code == IOCode.Ok || rr.code == IOCode.FileParsingError);
            }
        }

        [Fact]
        public void Defaults_ArePinned()
        {
            var r = new ThreeMFReader();
            Assert.Equal(50000000L, r.MaxElements);
            Assert.Equal(0L, r.MaxVertices);
            Assert.Equal(0L, r.MaxTriangles);
            Assert.Equal(0L, r.MaxBeams);
            Assert.Equal(0L, r.MaxDecompressedBytes);
            Assert.Equal(0, r.MaxEntries);
            Assert.Equal(CancellationToken.None, r.Cancel);
            Assert.False(r.ApplyTriangleSetsToGroups);
            Assert.False(r.TransferColorsToVertices);
            Assert.False(r.TessellateBeamLattices);
            Assert.Equal(3, BeamLattice3.MinRadialSegments);
            Assert.Equal(128, BeamLattice3.MaxRadialSegments);
            Assert.Equal(50000000L, BeamLattice3.MaxTessellatedTriangles);
            Assert.False(new ThreeMFWriteExtensions().WriteTriangleSetRanges);
        }

        [Fact]
        public void Reader_TessellateBeamLattices_EnforcesBudgetBeforeAllocating_B1()
        {
            string model = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.25\"><b:beams><b:beam v1=\"0\" v2=\"1\"/><b:beam v1=\"1\" v2=\"2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] pkg = MakePackage(model);

            // With radialSegments=128, each beam emits >16,000 tris; cap at 500 must fail before allocating large buffers.
            var reader = new ThreeMFReader {
                TessellateBeamLattices = true,
                BeamLatticeRadialSegments = 128,
                MaxTriangles = 500
            };
            IOReadResult rr = reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, rr.code);
            Assert.Contains("MaxTriangles", rr.message);

            // Also verify MaxVertices headroom check stops tessellation cleanly.
            var vertLimited = new ThreeMFReader {
                TessellateBeamLattices = true,
                BeamLatticeRadialSegments = 128,
                MaxVertices = 500
            };
            IOReadResult rv = vertLimited.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, rv.code);
            Assert.Contains("MaxVertices", rv.message);
        }

        [Fact]
        public void Reader_OverlappingRefRange_CoalescesAndChargesDagExpansion_B2_B3()
        {
            // B2: overlapping + adjacent ranges coalesce; duplicated component still charges expanded refs against MaxElements.
            string modelOverlap = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets>" +
                "<t:triangleset name=\"s1\" identifier=\"s1\"><t:refrange startindex=\"0\" endindex=\"2\"/><t:refrange startindex=\"1\" endindex=\"3\"/></t:triangleset>" +
                "</t:trianglesets></mesh></object>" +
                "<object id=\"2\" type=\"model\"><components><component objectid=\"1\"/><component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 2 0 0\"/></components></object>",
                "<item objectid=\"2\"/>");
            byte[] pkgOverlap = MakePackage(modelOverlap);

            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkgOverlap), ReadOptions.Defaults, builder).code);
            Assert.Equal(2, reader.Extensions.Meshes[0].TriangleSets.Count);
            Assert.Equal(4, reader.Extensions.Meshes[0].TriangleSets[0].TriangleIndices.Count);
            Assert.Equal(4, reader.Extensions.Meshes[0].TriangleSets[1].TriangleIndices.Count);

            // Tight MaxElements: after coalescing [0,2]+[1,3] -> [0,3], cost is 1 + 2*(1+4+4+1+4) = 29 (unmerged would be 33).
            var okWarnings29 = new List<string>();
            var r29 = new ThreeMFReader { MaxElements = 29 };
            r29.warningEvent += (m, _) => okWarnings29.Add(m);
            var b29 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, r29.Read(new MemoryStream(pkgOverlap), ReadOptions.Defaults, b29).code);
            Assert.Equal(8, Assert.Single(b29.Meshes).TriangleCount);
            Assert.Equal(2, r29.Extensions.Meshes[0].TriangleSets.Count);
            Assert.Empty(okWarnings29);

            // At 28, second instance's triangle sets exceed MaxElements: sets are dropped with a warning while geometry is kept.
            var dropWarnings28 = new List<string>();
            var r28 = new ThreeMFReader { MaxElements = 28 };
            r28.warningEvent += (m, _) => dropWarnings28.Add(m);
            var b28 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, r28.Read(new MemoryStream(pkgOverlap), ReadOptions.Defaults, b28).code);
            Assert.Equal(8, Assert.Single(b28.Meshes).TriangleCount);
            Assert.Single(r28.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(dropWarnings28, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));

            // B3: empty <t:triangleset/> elements are charged against MaxElements (kept at 19, dropped with warning at 18).
            StringBuilder sets = new StringBuilder("<t:trianglesets>");
            for (int i = 0; i < 10; ++i)
                sets.Append("<t:triangleset name=\"e" + i + "\" identifier=\"e" + i + "\"/>");
            sets.Append("</t:trianglesets>");
            string emptySetModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + sets.ToString() + "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] emptySetPkg = MakePackage(emptySetModel);

            // 8 (verts+tris) + 10 (empty sets) = 18 parsed; 1 + 4 + 4 + 10 = 19 appended.
            var w19 = new List<string>();
            var r19 = new ThreeMFReader { MaxElements = 19 };
            r19.warningEvent += (m, _) => w19.Add(m);
            var b19 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, r19.Read(new MemoryStream(emptySetPkg), ReadOptions.Defaults, b19).code);
            Assert.Equal(4, Assert.Single(b19.Meshes).TriangleCount);
            Assert.Equal(10, r19.Extensions.Meshes[0].TriangleSets.Count);
            Assert.Empty(w19);

            var w18 = new List<string>();
            var r18 = new ThreeMFReader { MaxElements = 18 };
            r18.warningEvent += (m, _) => w18.Add(m);
            var b18 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, r18.Read(new MemoryStream(emptySetPkg), ReadOptions.Defaults, b18).code);
            Assert.Equal(4, Assert.Single(b18.Meshes).TriangleCount);
            Assert.Empty(r18.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(w18, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));
        }

        [Fact]
        public void Reader_BeamLatticeTransforms_SingularShearExtremeAndReflection_B4()
        {
            string BeamModel(string transform) => ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.5\" r2=\"0.5\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"" + transform + "\"/>");

            // Singular projection and rank-2: when TessellateBeamLattices is false, warn and skip beams without refusing the file;
            // when TessellateBeamLattices is true, fail cleanly.
            var singWarnings = new List<string>();
            var singReader = new ThreeMFReader();
            singReader.warningEvent += (w, _) => singWarnings.Add(w);
            Assert.Equal(IOCode.Ok, singReader.Read(new MemoryStream(MakePackage(BeamModel("1 0 0 0 1 0 0 0 0 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Empty(singReader.Extensions.BeamLattices);
            Assert.Contains(singWarnings, w => w.Contains("skipping beam lattice"));

            var rank2Warnings = new List<string>();
            var rank2Reader = new ThreeMFReader();
            rank2Reader.warningEvent += (w, _) => rank2Warnings.Add(w);
            Assert.Equal(IOCode.Ok, rank2Reader.Read(new MemoryStream(MakePackage(BeamModel("1 2 3 4 5 6 7 8 9 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Empty(rank2Reader.Extensions.BeamLattices);
            Assert.Contains(rank2Warnings, w => w.Contains("skipping beam lattice"));

            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { TessellateBeamLattices = true }.Read(new MemoryStream(MakePackage(BeamModel("1 0 0 0 1 0 0 0 0 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { TessellateBeamLattices = true }.Read(new MemoryStream(MakePackage(BeamModel("1 2 3 4 5 6 7 8 9 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);

            // Reflection keeps exact radius without shear/non-uniform warning (only the missing-beams notice when not tessellated).
            var reflWarnings = new List<string>();
            var reflReader = new ThreeMFReader { ConvertToMillimeters = false };
            reflReader.warningEvent += (w, _) => reflWarnings.Add(w);
            Assert.Equal(IOCode.Ok, reflReader.Read(new MemoryStream(MakePackage(BeamModel("-1 0 0 0 1 0 0 0 1 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(0.5, reflReader.Extensions.BeamLattices[0].Beams[0].R1);
            Assert.Contains("not in the mesh", Assert.Single(reflWarnings));

            // Equal-row-length shear (Row0=(1,0,0), Row1=(0.6,0.8,0), Row2=(0,0,1), det=0.8) warns and scales by cbrt(0.8).
            var shearWarnings = new List<string>();
            var shearReader = new ThreeMFReader { ConvertToMillimeters = false };
            shearReader.warningEvent += (w, _) => shearWarnings.Add(w);
            Assert.Equal(IOCode.Ok, shearReader.Read(new MemoryStream(MakePackage(BeamModel("1 0 0 0.6 0.8 0 0 0 1 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Contains(shearWarnings, w => w.IndexOf("shear", StringComparison.OrdinalIgnoreCase) >= 0);
            Assert.True(Math.Abs(shearReader.Extensions.BeamLattices[0].Beams[0].R1 - 0.5 * Math.Pow(0.8, 1.0 / 3.0)) < 1e-12);

            // Extreme anisotropic scale (1e-200, 1e+200, 1.0): finite det^(1/3) == 1.0, radius preserved!
            var extWarnings = new List<string>();
            var extReader = new ThreeMFReader { ConvertToMillimeters = false };
            extReader.warningEvent += (w, _) => extWarnings.Add(w);
            string extModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/></vertices>" +
                "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.5\" r2=\"0.5\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"1e-200 0 0 0 1e200 0 0 0 1 0 0 0\"/>");
            Assert.Equal(IOCode.Ok, extReader.Read(new MemoryStream(MakePackage(extModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Contains(extWarnings, w => w.IndexOf("non-uniform", StringComparison.OrdinalIgnoreCase) >= 0);
            Assert.True(Math.Abs(extReader.Extensions.BeamLattices[0].Beams[0].R1 - 0.5) < 1e-12);
        }

        [Fact]
        public void Reader_CombinedMeshAndTessellatedBeamLattice_AlignsPropertiesAndGroups_B5()
        {
            string model = ModelXml(
                "<basematerials id=\"1\"><base name=\"Mat\" displaycolor=\"#FF0000\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets><t:triangleset name=\"g\" identifier=\"g\"><t:ref index=\"0\"/><t:ref index=\"1\"/></t:triangleset></t:trianglesets>" +
                "<b:beamlattice radius=\"0.2\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            var reader = new ThreeMFReader { ConvertToMillimeters = false, ApplyTriangleSetsToGroups = true, TessellateBeamLattices = true, BeamLatticeRadialSegments = 8 };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);

            DMesh3 m = Assert.Single(builder.Meshes);
            ThreeMFMeshExtensions mext = Assert.Single(reader.Extensions.Meshes);
            Assert.Equal(m.TriangleCount, mext.TriangleProperties.Count);
            Assert.Equal(m.TriangleCount, mext.TriangleColors.Count);
            Assert.True(mext.TriangleProperties[0].HasProperty);
            Assert.False(mext.TriangleProperties[mext.TriangleProperties.Count - 1].HasProperty);
            Assert.True(m.HasTriangleGroups);
        }

        [Theory]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:trianglesets/></t:triangleset></t:trianglesets></mesh></object>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:triangleset name=\"b\" identifier=\"b\"/></t:triangleset></t:trianglesets></mesh></object>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beamlattice radius=\"1\"/></b:beams></b:beamlattice></mesh></object>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams/></b:beamlattice><b:beamlattice radius=\"1\"><b:beams/></b:beamlattice></mesh></object>", 0)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beams/></b:beams></b:beamlattice></mesh></object>", 0)]
        [InlineData("<basematerials id=\"5\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><m:texture2dgroup id=\"5\" texid=\"1\"/><object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:refrange startindex=\"0\" endindex=\"2147483647\"/></t:triangleset></t:trianglesets></mesh></object>", 4)]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:refrange startindex=\"-1\" endindex=\"1\"/></t:triangleset></t:trianglesets></mesh></object>", 4)]
        public void Reader_NestedExtensions_DuplicateResourceIds_AndExtremeRefRange_WarnAndReturnOk(string resources, int expectedTris)
        {
            byte[] pkg = MakePackage(ModelXml(resources, "<item objectid=\"1\"/>"));
            var warnings = new List<string>();
            var reader = new ThreeMFReader();
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            IOReadResult r = reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(expectedTris, Assert.Single(builder.Meshes).TriangleCount);
            Assert.NotEmpty(warnings);
        }

        [Fact]
        public void Reader_FailedSecondBuildItem_LeavesExtensionsEmpty_B7()
        {
            string model = ModelXml(
                "<basematerials id=\"1\"><base name=\"Red\" displaycolor=\"#FF0000\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles +
                "<b:beamlattice radius=\"0.2\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>",
                "<item objectid=\"1\"/><item objectid=\"999\"/>");
            var reader = new ThreeMFReader();
            IOReadResult r = reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r.code);
            Assert.Empty(reader.Extensions.Meshes);
            Assert.Empty(reader.Extensions.PropertyGroups);
            Assert.Empty(reader.Extensions.BeamLattices);
        }

        [Fact]
        public void Reader_CumulativeMaxDecompressedBytes_AcrossParts_AndReuseAToPlainB()
        {
            string other = ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "");
            string root = ModelXml(
                "<basematerials id=\"1\"><base name=\"Red\" displaycolor=\"#aabbccdd\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>" +
                "<object id=\"2\" type=\"model\"><components><component xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\" p:path=\"/3D/other.model\" objectid=\"1\"/></components></object>",
                "<item objectid=\"2\"/>");
            byte[] pkg = MakePackage(root, new KeyValuePair<string, string>("3D/other.model", other));

            long totalXml = Encoding.UTF8.GetByteCount(RelsXml) + Encoding.UTF8.GetByteCount(root) + Encoding.UTF8.GetByteCount(other);
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxDecompressedBytes = totalXml }.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult over = new ThreeMFReader { MaxDecompressedBytes = totalXml - 1 }.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, over.code);
            Assert.Contains("MaxDecompressedBytes", over.message);

            // Reuse A (extensions) -> B (plain): B succeeds with empty PropertyGroups and no stale data.
            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Single(reader.Extensions.PropertyGroups);
            Assert.Equal(new Colorb(0xAA, 0xBB, 0xCC, 0xDD), reader.Extensions.PropertyGroups[1].BaseMaterials[0].DisplayColor);

            string plainModel = ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>");
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(plainModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Empty(reader.Extensions.PropertyGroups);
            Assert.Empty(reader.Extensions.BeamLattices);
            Assert.Single(reader.Extensions.Meshes);
            Assert.Empty(reader.Extensions.Meshes[0].TriangleProperties);
        }

        [Fact]
        public void TryParseColor_And_MirroredVertexColors_And_BeamAttrWarnings_And_OverlapWarnings()
        {
            Colorb parsed;
            Assert.True(ThreeMFExtensions.TryParseColor("#aabbccdd", out parsed));
            Assert.Equal(new Colorb(0xAA, 0xBB, 0xCC, 0xDD), parsed);
            Assert.False(ThreeMFExtensions.TryParseColor(" #FF0000", out _));
            Assert.False(ThreeMFExtensions.TryParseColor("#\uFF10\uFF10\uFF10\uFF10\uFF10\uFF10", out _));

            // TransferColorsToVertices on a mirrored transform stays aligned with raw vertex indices.
            string mirrorModel = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"#FF0000\"/><m:color color=\"#00FF00\"/><m:color color=\"#0000FF\"/></m:colorgroup>" +
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" pid=\"1\" p1=\"0\" p2=\"1\" p3=\"2\"/></triangles></mesh></object>",
                "<item objectid=\"1\" transform=\"-1 0 0 0 1 0 0 0 1 0 0 0\"/>");
            var mr = new ThreeMFReader { ConvertToMillimeters = false, TransferColorsToVertices = true };
            var mb = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, mr.Read(new MemoryStream(MakePackage(mirrorModel)), ReadOptions.Defaults, mb).code);
            Assert.True(mb.Meshes[0].HasVertexColors);
            // Vertex 2 (p2=green) and vertex 1 (p3=blue) keep their own vertex colors.
            Assert.True(mb.Meshes[0].GetVertexColor(2).y > 0.99f);
            Assert.True(mb.Meshes[0].GetVertexColor(1).z > 0.99f);

            // representationmesh/clippingmesh attributes and overlapping triangle sets emit warnings.
            string warnModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets>" +
                "<t:triangleset name=\"a\" identifier=\"a\"><t:ref index=\"0\"/></t:triangleset>" +
                "<t:triangleset name=\"b\" identifier=\"b\"><t:ref index=\"0\"/></t:triangleset>" +
                "</t:trianglesets>" +
                "<b:beamlattice radius=\"0.2\" representationmesh=\"99\" clippingmesh=\"88\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            var warnings = new List<string>();
            var wr = new ThreeMFReader { ApplyTriangleSetsToGroups = true };
            wr.warningEvent += (w, _) => warnings.Add(w);
            Assert.Equal(IOCode.Ok, wr.Read(new MemoryStream(MakePackage(warnModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Contains(warnings, w => w.IndexOf("representationmesh", StringComparison.OrdinalIgnoreCase) >= 0);
            Assert.Contains(warnings, w => w.IndexOf("clippingmesh", StringComparison.OrdinalIgnoreCase) >= 0);
            Assert.Contains(warnings, w => w.IndexOf("overlapping triangle sets", StringComparison.OrdinalIgnoreCase) >= 0);

            // ApplyTriangleSetsToGroups = false leaves HasTriangleGroups == false and GroupId == 0.
            var noGrpReader = new ThreeMFReader { ApplyTriangleSetsToGroups = false };
            var noGrpBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, noGrpReader.Read(new MemoryStream(MakePackage(warnModel)), ReadOptions.Defaults, noGrpBuilder).code);
            Assert.False(noGrpBuilder.Meshes[0].HasTriangleGroups);
            Assert.Equal(0, noGrpReader.Extensions.Meshes[0].TriangleSets[0].GroupId);
        }

        [Fact]
        public void BeamLattice_ExtremeScales_Utm_MaxSegments_AndMixedExponentUnderflow()
        {
            double[] scales = { Math.Pow(2.0, -540), Math.Pow(2.0, 540) };
            foreach (double sc in scales) {
                var lat = new BeamLattice3();
                lat.Nodes.Add(Vector3d.Zero);
                lat.Nodes.Add(new Vector3d(sc, 0, 0));
                lat.Beams.Add(new BeamLatticeBeam(0, 1, sc * 0.25, sc * 0.125, BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere));
                DMesh3 m = lat.ToDMesh3(8);
                AssertAllFinite(m);
                Assert.True(m.IsClosed());
            }

            // Endpoints near +/-1e308 with Butt caps stay finite because p2 rings are anchored at p2.
            var huge = new BeamLattice3();
            huge.Nodes.Add(new Vector3d(-1e308, 0, 0));
            huge.Nodes.Add(new Vector3d(1e308, 0, 0));
            huge.Beams.Add(new BeamLatticeBeam(0, 1, 1e306, 1e306, BeamLatticeCapMode.Butt, BeamLatticeCapMode.Butt));
            DMesh3 hugeMesh = huge.ToDMesh3(6);
            AssertAllFinite(hugeMesh);
            Assert.True(hugeMesh.IsClosed());

            // UTM 1e8 and radialSegments=128 keep positive signed volume.
            var utm = new BeamLattice3();
            utm.Nodes.Add(new Vector3d(1e8, 1e8, 0));
            utm.Nodes.Add(new Vector3d(1e8 + 2.0, 1e8, 0));
            utm.Beams.Add(new BeamLatticeBeam(0, 1, 0.5, 0.5, BeamLatticeCapMode.Sphere, BeamLatticeCapMode.Sphere));
            DMesh3 utmMesh = utm.ToDMesh3(128);
            AssertAllFinite(utmMesh);
            Assert.True(utmMesh.IsClosed());
            Assert.True(SignedVolume(utmMesh) > 0.0);

            // Mixed extreme exponent ratio (r / L < 2^-1074) throws cleanly instead of collapsing to zero-area caps.
            var underflow = new BeamLattice3();
            underflow.Nodes.Add(Vector3d.Zero);
            underflow.Nodes.Add(new Vector3d(1e200, 0, 0));
            underflow.Beams.Add(new BeamLatticeBeam(0, 1, 1e-200, 1e-200));
            Assert.Throws<InvalidOperationException>(() => underflow.ToDMesh3(8));
        }

        [Fact]
        public void Writer_And_TryGetTriangleCornerColors_RejectInvalidKindAndNegativeIndices_NB9()
        {
            DMesh3 tet = MakeTet();
            var badKind = new ThreeMFPropertyGroup(1, (ThreeMFPropertyGroupKind)99);
            badKind.Colors.Add(new Colorb(255, 0, 0, 255));
            var extKind = new ThreeMFWriteExtensions();
            extKind.PropertyGroups[1] = badKind;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet, "t") }, null, WriteOptions.Defaults, extKind).code);
                Assert.Equal(0, ms.Length);
            }

            var extNeg = new ThreeMFWriteExtensions();
            extNeg.PropertyGroups[1] = ThreeMFPropertyGroup.CreateColorGroup(1, new[] { new Colorb(255, 0, 0, 255) });
            extNeg.MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                new ThreeMFMeshWriteExtensions {
                    TriangleProperties = new[] {
                        new ThreeMFTriangleProperty(1, 0, -2, 0),
                        ThreeMFTriangleProperty.None,
                        ThreeMFTriangleProperty.None,
                        ThreeMFTriangleProperty.None
                    }
                }
            };
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet, "t") }, null, WriteOptions.Defaults, extNeg).code);
                Assert.Equal(0, ms.Length);
            }

            var data = new ThreeMFExtensionData();
            data.PropertyGroups[1] = extNeg.PropertyGroups[1];
            var me = new ThreeMFMeshExtensions();
            me.TriangleProperties.Add(new ThreeMFTriangleProperty(1, 0, -2, 0));
            Assert.False(me.TryGetTriangleCornerColors(0, data, out _, out _, out _));
        }

        [Fact]
        public void Reader_FaultyExtraData_DedicatedCases_WarnDropOnlyDamagedItemAndKeepMesh()
        {
            var cases = new[] {
                // 1. <base> without displaycolor
                ModelXml("<basematerials id=\"1\"><base name=\"missing\"/></basematerials><object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 2. <base> with invalid displaycolor (#F00)
                ModelXml("<basematerials id=\"1\"><base name=\"short\" displaycolor=\"#F00\"/></basematerials><object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 3. <m:color> without color attribute
                ModelXml("<m:colorgroup id=\"1\"><m:color/></m:colorgroup><object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 4. <m:color> with invalid hex color
                ModelXml("<m:colorgroup id=\"1\"><m:color color=\"#12ZZ56\"/></m:colorgroup><object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 5. pindex without pid on <object>
                ModelXml("<object id=\"1\" type=\"model\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>"),
                // 6. unknown pid on <object>
                ModelXml("<object id=\"1\" type=\"model\" pid=\"77\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>"),
                // 7. pindex out of range on <object>
                ModelXml("<basematerials id=\"1\"><base name=\"r\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\" pindex=\"3\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 8. negative / unparseable pindex on <object>
                ModelXml("<basematerials id=\"1\"><base name=\"r\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\" pindex=\"-1\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 9. <triangle> p1 without pid
                ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" p1=\"0\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles></mesh></object>", "<item objectid=\"1\"/>"),
                // 10. <triangle> pid without p1
                ModelXml("<basematerials id=\"1\"><base name=\"r\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" pid=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles></mesh></object>", "<item objectid=\"2\"/>"),
                // 11. <triangle> p2/p3 without p1
                ModelXml("<basematerials id=\"1\"><base name=\"r\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" p3=\"0\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles></mesh></object>", "<item objectid=\"2\"/>"),
                // 12. <triangle> unknown pid
                ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" pid=\"404\" p1=\"0\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles></mesh></object>", "<item objectid=\"1\"/>"),
                // 13. <triangle> p1/p2/p3 out of range / unparseable
                ModelXml("<basematerials id=\"1\"><base name=\"r\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\" p1=\"abc\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles></mesh></object>", "<item objectid=\"2\"/>"),
                // 14. duplicate resource id (basematerials + basematerials)
                ModelXml("<basematerials id=\"1\"><base name=\"first\" displaycolor=\"#FF0000\"/></basematerials><basematerials id=\"1\"><base name=\"second\" displaycolor=\"#00FF00\"/></basematerials><object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"),
                // 15. <t:triangleset> naming missing triangle index
                ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"s\" identifier=\"s\"><t:ref index=\"0\"/><t:ref index=\"9\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>"),
                // 16. <t:triangleset> with <t:refrange> endindex past end
                ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"s\" identifier=\"s\"><t:refrange startindex=\"0\" endindex=\"1\"/><t:refrange startindex=\"2\" endindex=\"7\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>"),
                // 17. missing/invalid <basematerials id> and <m:colorgroup id>
                ModelXml("<basematerials><base name=\"noid\" displaycolor=\"#FF0000\"/></basematerials><m:colorgroup id=\"bad\"><m:color color=\"#00FF00\"/></m:colorgroup><object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>"),
                // 18. invalid <t:ref> / <t:refrange> attrs and invalid <b:beamlattice> metadata on valid mesh
                ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"s\" identifier=\"s\"><t:ref index=\"bad\"/><t:refrange startindex=\"x\" endindex=\"2\"/></t:triangleset></t:trianglesets><b:beamlattice radius=\"bad\"><b:beams/></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")
            };

            for (int i = 0; i < cases.Length; ++i) {
                var warnings = new List<string>();
                var reader = new ThreeMFReader();
                reader.warningEvent += (m, _) => warnings.Add(m);
                var builder = new DMesh3Builder();
                IOReadResult rr = reader.Read(new MemoryStream(MakePackage(cases[i])), ReadOptions.Defaults, builder);
                Assert.True(rr.code == IOCode.Ok, "Case " + (i + 1) + " failed: " + rr.message);
                Assert.True(builder.Meshes.Count == 1 && builder.Meshes[0].TriangleCount == 4, "Case " + (i + 1) + " lost triangles");
                Assert.True(warnings.Count >= 1, "Case " + (i + 1) + " produced no warning");
            }

            // Verify partial drop keeps valid sibling entries in their logical slots without shifting indices.
            string partialModel = ModelXml(
                "<basematerials id=\"1\">" +
                "<base name=\"Red\" displaycolor=\"#FF0000\"/>" +
                "<base name=\"Bad\" displaycolor=\"#F00\"/>" +
                "<base name=\"Blue\" displaycolor=\"#0000FF\"/>" +
                "</basematerials>" +
                "<basematerials id=\"1\"><base name=\"Dup\" displaycolor=\"#00FF00\"/></basematerials>" +
                "<object id=\"2\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\" p1=\"0\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\" p1=\"1\"/>" +
                "<triangle v1=\"0\" v2=\"3\" v3=\"2\" p1=\"2\"/>" +
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\" p1=\"99\"/>" +
                "</triangles>" +
                "<t:trianglesets><t:triangleset name=\"keep\" identifier=\"k\"><t:ref index=\"0\"/><t:ref index=\"9\"/></t:triangleset></t:trianglesets>" +
                "</mesh></object>",
                "<item objectid=\"2\"/>");
            var pw = new List<string>();
            var pr = new ThreeMFReader();
            pr.warningEvent += (m, _) => pw.Add(m);
            var pb = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, pr.Read(new MemoryStream(MakePackage(partialModel)), ReadOptions.Defaults, pb).code);
            Assert.Equal(4, Assert.Single(pb.Meshes).TriangleCount);
            Assert.Equal(2, pr.Extensions.PropertyGroups[1].BaseMaterials.Count);
            Assert.Equal("Red", pr.Extensions.PropertyGroups[1].BaseMaterials[0].Name);
            Assert.Equal("Blue", pr.Extensions.PropertyGroups[1].BaseMaterials[1].Name);
            Colorb c1, c2, c3;
            Assert.True(pr.Extensions.Meshes[0].TryGetTriangleCornerColors(0, pr.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(255, 0, 0, 255), c1);
            Assert.False(pr.Extensions.Meshes[0].TryGetTriangleCornerColors(1, pr.Extensions, out _, out _, out _));
            Assert.True(pr.Extensions.Meshes[0].TryGetTriangleCornerColors(2, pr.Extensions, out c1, out c2, out c3));
            Assert.Equal(new Colorb(0, 0, 255, 255), c1);
            Assert.False(pr.Extensions.Meshes[0].TryGetTriangleCornerColors(3, pr.Extensions, out _, out _, out _));
            Assert.Single(pr.Extensions.Meshes[0].TriangleSets);
            Assert.Equal(new[] { 0 }, pr.Extensions.Meshes[0].TriangleSets[0].TriangleIndices);
            Assert.NotEmpty(pw);
        }

        [Fact]
        public void Reader_DefaultOptions_MatchPlainMesh_WithMaterialsColorsAndTriangleSets()
        {
            string plainModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"1\"/>");
            string extModel = ModelXml(
                "<basematerials id=\"1\"><base name=\"PLA\" displaycolor=\"#FF0000\"/></basematerials>" +
                "<m:colorgroup id=\"2\"><m:color color=\"#00FF00\"/></m:colorgroup>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\" pid=\"2\" p1=\"0\"/>" +
                "<triangle v1=\"0\" v2=\"3\" v3=\"2\"/>" +
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/>" +
                "</triangles>" +
                "<t:trianglesets><t:triangleset name=\"top\" identifier=\"top\"><t:refrange startindex=\"0\" endindex=\"1\"/></t:triangleset></t:trianglesets>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");

            var bPlain = new DMesh3Builder();
            var bDefault = new DMesh3Builder();
            var rDefault = new ThreeMFReader();
            Assert.Equal(IOCode.Ok, new ThreeMFReader().Read(new MemoryStream(MakePackage(plainModel)), ReadOptions.Defaults, bPlain).code);
            Assert.Equal(IOCode.Ok, rDefault.Read(new MemoryStream(MakePackage(extModel)), ReadOptions.Defaults, bDefault).code);

            DMesh3 plain = Assert.Single(bPlain.Meshes);
            DMesh3 ext = Assert.Single(bDefault.Meshes);
            Assert.False(ext.HasTriangleGroups);
            Assert.False(ext.HasVertexColors);
            Assert.Equal(plain.VertexCount, ext.VertexCount);
            Assert.Equal(plain.TriangleCount, ext.TriangleCount);
            foreach (int vid in plain.VertexIndices())
                Assert.Equal(plain.GetVertex(vid), ext.GetVertex(vid));
            foreach (int tid in plain.TriangleIndices())
                Assert.Equal(plain.GetTriangle(tid), ext.GetTriangle(tid));
            Assert.Equal(2, rDefault.Extensions.PropertyGroups.Count);
            Assert.Single(rDefault.Extensions.Meshes[0].TriangleSets);
            Assert.Equal(0, rDefault.Extensions.Meshes[0].TriangleSets[0].GroupId);

            // Opt-in applies triangle sets as 1-based face groups.
            var bOpt = new DMesh3Builder();
            var rOpt = new ThreeMFReader { ApplyTriangleSetsToGroups = true };
            Assert.Equal(IOCode.Ok, rOpt.Read(new MemoryStream(MakePackage(extModel)), ReadOptions.Defaults, bOpt).code);
            DMesh3 grouped = Assert.Single(bOpt.Meshes);
            Assert.True(grouped.HasTriangleGroups);
            Assert.Equal(1, grouped.GetTriangleGroup(0));
            Assert.Equal(1, grouped.GetTriangleGroup(1));
            Assert.Equal(0, grouped.GetTriangleGroup(2));
        }

        [Fact]
        public void Reader_DamagedGeometry_StillReturnsFileParsingError()
        {
            string badCoord = ModelXml("<object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"notnum\" y=\"0\" z=\"0\"/></vertices>" + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>");
            string badTri = ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"abc\" v3=\"1\"/></triangles></mesh></object>", "<item objectid=\"1\"/>");
            string badXml = "<model xmlns=\"" + ThreeMFExtensions.CoreNamespace + "\"><resources><unclosed></model>";
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(MakePackage(badCoord)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(MakePackage(badTri)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(MakePackage(badXml)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(new byte[] { 1, 2, 3, 4 }), ReadOptions.Defaults, new DMesh3Builder()).code);
        }

        [Fact]
        public void Writer_BeamLattice_DefaultMinLength_WritesStrictlyPositiveMinLength()
        {
            // Default MinLength == 0 on a normal beam writes 0.0001.
            var normal = new BeamLattice3 { DefaultRadius = 0.5 };
            normal.Nodes.Add(Vector3d.Zero);
            normal.Nodes.Add(new Vector3d(5.0, 0.0, 0.0));
            normal.Beams.Add(new BeamLatticeBeam(0, 1, 0.5, 0.5));
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().WriteBeamLattice(ms, normal, WriteOptions.Defaults).code);
                string xml = ReadModelXml(ms.ToArray());
                Assert.Contains("minlength=\"0.0001\"", xml);
            }

            // Tiny beam (length 1e-6) sets minlength to 0.5 * shortestBeam = 5e-7 (<= 0.0001).
            var tiny = new BeamLattice3 { DefaultRadius = 1e-7 };
            tiny.Nodes.Add(Vector3d.Zero);
            tiny.Nodes.Add(new Vector3d(1e-6, 0.0, 0.0));
            tiny.Beams.Add(new BeamLatticeBeam(0, 1, 1e-7, 1e-7));
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().WriteBeamLattice(ms, tiny, WriteOptions.Defaults).code);
                string xml = ReadModelXml(ms.ToArray());
                XmlDocument doc = new XmlDocument();
                doc.LoadXml(xml);
                XmlNamespaceManager nsm = new XmlNamespaceManager(doc.NameTable);
                nsm.AddNamespace("b", ThreeMFExtensions.BeamLatticeNamespace);
                XmlElement bl = (XmlElement)doc.SelectSingleNode("//b:beamlattice", nsm);
                Assert.NotNull(bl);
                double written = MeshIOUtil.ParseDouble(bl.GetAttribute("minlength"));
                Assert.True(written > 0.0 && written <= 5e-7 + 1e-18);
            }

            // Explicit positive MinLength is preserved verbatim.
            var explicitMin = new BeamLattice3 { MinLength = 0.025, DefaultRadius = 0.5 };
            explicitMin.Nodes.Add(Vector3d.Zero);
            explicitMin.Nodes.Add(new Vector3d(5.0, 0.0, 0.0));
            explicitMin.Beams.Add(new BeamLatticeBeam(0, 1, 0.5, 0.5));
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().WriteBeamLattice(ms, explicitMin, WriteOptions.Defaults).code);
                Assert.Contains("minlength=\"0.025\"", ReadModelXml(ms.ToArray()));
            }
        }

        static double ReadWrittenMinLength(BeamLattice3 lattice)
        {
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().WriteBeamLattice(ms, lattice, WriteOptions.Defaults).code);
                XmlDocument doc = new XmlDocument();
                doc.LoadXml(ReadModelXml(ms.ToArray()));
                XmlNamespaceManager nsm = new XmlNamespaceManager(doc.NameTable);
                nsm.AddNamespace("b", ThreeMFExtensions.BeamLatticeNamespace);
                XmlElement bl = (XmlElement)doc.SelectSingleNode("//b:beamlattice", nsm);
                Assert.NotNull(bl);
                return MeshIOUtil.ParseDouble(bl.GetAttribute("minlength"));
            }
        }

        [Fact]
        public void Writer_BeamLattice_SubNanometerAndExtremeScaleMinLength_B3()
        {
            // Shorter than 1e-9: must stay strictly positive and strictly below shortest beam (no 1e-9 clamp).
            var subNm = new BeamLattice3 { DefaultRadius = 1e-13 };
            subNm.Nodes.Add(Vector3d.Zero);
            subNm.Nodes.Add(new Vector3d(1e-12, 0.0, 0.0));
            subNm.Beams.Add(new BeamLatticeBeam(0, 1, 1e-13, 1e-13));
            double subNmMin = ReadWrittenMinLength(subNm);
            Assert.True(MathUtil.IsFinite(subNmMin) && subNmMin > 0.0 && subNmMin < 1e-12,
                "Expected 0 < minlength < 1e-12, got " + subNmMin);

            // Extreme small beam (1e-200) must not underflow to 0.
            var tiny = new BeamLattice3 { DefaultRadius = 1e-201 };
            tiny.Nodes.Add(Vector3d.Zero);
            tiny.Nodes.Add(new Vector3d(1e-200, 0.0, 0.0));
            tiny.Beams.Add(new BeamLatticeBeam(0, 1, 1e-201, 1e-201));
            double tinyMin = ReadWrittenMinLength(tiny);
            Assert.True(MathUtil.IsFinite(tinyMin) && tinyMin > 0.0 && tinyMin < 1e-200,
                "Expected 0 < minlength < 1e-200, got " + tinyMin);

            // Extreme large beam (-1e308 to +1e308) overflows naive p2 - p1; scale-safe helper yields 0.0001.
            var huge = new BeamLattice3 { DefaultRadius = 1e306 };
            huge.Nodes.Add(new Vector3d(-1e308, 0.0, 0.0));
            huge.Nodes.Add(new Vector3d(1e308, 0.0, 0.0));
            huge.Beams.Add(new BeamLatticeBeam(0, 1, 1e306, 1e306));
            Assert.Equal(0.0001, ReadWrittenMinLength(huge));

            // Mixed 1e-200 and 1e200 beams select the shortest beam cleanly.
            var mixed = new BeamLattice3 { DefaultRadius = 1e-201 };
            mixed.Nodes.Add(Vector3d.Zero);
            mixed.Nodes.Add(new Vector3d(1e-200, 0.0, 0.0));
            mixed.Nodes.Add(new Vector3d(1e200, 0.0, 0.0));
            mixed.Beams.Add(new BeamLatticeBeam(0, 1, 1e-201, 1e-201));
            mixed.Beams.Add(new BeamLatticeBeam(0, 2, 1e199, 1e199));
            double mixedMin = ReadWrittenMinLength(mixed);
            Assert.True(MathUtil.IsFinite(mixedMin) && mixedMin > 0.0 && mixedMin < 1e-200,
                "Expected 0 < minlength < 1e-200, got " + mixedMin);
        }

        [Fact]
        public void Writer_TriangleSets_DefaultDeduplicatesAndSortsRefs_B2()
        {
            DMesh3 tet = MakeTet();
            var ext = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions {
                        TriangleSets = new[] {
                            new ThreeMFTriangleSet("setA", "a", new[] { 3, 1, 2, 1, 0, 3 })
                        }
                    }
                }
            };

            byte[] bytes;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet, "t") }, null, WriteOptions.Defaults, ext).code);
                bytes = ms.ToArray();
            }
            string xml = ReadModelXml(bytes);
            Assert.DoesNotContain("refrange", xml);
            XmlDocument doc = new XmlDocument();
            doc.LoadXml(xml);
            XmlNamespaceManager nsm = new XmlNamespaceManager(doc.NameTable);
            nsm.AddNamespace("t", ThreeMFExtensions.TriangleSetsNamespace);
            XmlNodeList refs = doc.SelectNodes("//t:triangleset/t:ref", nsm);
            Assert.Equal(4, refs.Count);
            for (int i = 0; i < 4; ++i)
                Assert.Equal(i.ToString(), refs[i].Attributes["index"].Value);

            ext.WriteTriangleSetRanges = true;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet, "t") }, null, WriteOptions.Defaults, ext).code);
                string rangeXml = ReadModelXml(ms.ToArray());
                Assert.Contains("refrange startindex=\"0\" endindex=\"3\"", rangeXml);
            }
        }

        [Fact]
        public void Reader_BeamLatticeWithTriangles_SingularNonFiniteAndRadiusOverflow_WarnAndKeepTriangles_B1()
        {
            // 1. Valid triangles + beam lattice under singular transform -> Ok with warning, triangles kept.
            string singularModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 0 0 0 0\"/>");
            var wSing = new List<string>();
            var rSing = new ThreeMFReader { ConvertToMillimeters = false };
            rSing.warningEvent += (m, _) => wSing.Add(m);
            var bSing = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rSing.Read(new MemoryStream(MakePackage(singularModel)), ReadOptions.Defaults, bSing).code);
            Assert.Equal(4, Assert.Single(bSing.Meshes).TriangleCount);
            Assert.Empty(rSing.Extensions.BeamLattices);
            Assert.NotEmpty(wSing);

            // 2. Non-finite transform.R with AllowNonFiniteCoordinates: triangles kept with warning; standalone beam-only fails cleanly.
            var allowNonFinite = new ReadOptions { AllowNonFiniteCoordinates = true };
            string nonFiniteWithTris = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 NaN 0 0 0\"/>");
            var wNf = new List<string>();
            var rNf = new ThreeMFReader { ConvertToMillimeters = false };
            rNf.warningEvent += (m, _) => wNf.Add(m);
            var bNf = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rNf.Read(new MemoryStream(MakePackage(nonFiniteWithTris)), allowNonFinite, bNf).code);
            Assert.Equal(4, Assert.Single(bNf.Meshes).TriangleCount);
            Assert.Empty(rNf.Extensions.BeamLattices);
            Assert.Contains(wNf, w => w.IndexOf("non-finite", StringComparison.OrdinalIgnoreCase) >= 0);

            string nonFiniteBeamOnly = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 NaN 0 0 0\"/>");
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { ConvertToMillimeters = false }.Read(new MemoryStream(MakePackage(nonFiniteBeamOnly)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true }.Read(new MemoryStream(MakePackage(nonFiniteBeamOnly)), allowNonFinite, new DMesh3Builder()).code);
            var wNfBeam = new List<string>();
            var rNfBeam = new ThreeMFReader { ConvertToMillimeters = false };
            rNfBeam.warningEvent += (m, _) => wNfBeam.Add(m);
            Assert.Equal(IOCode.Ok, rNfBeam.Read(new MemoryStream(MakePackage(nonFiniteBeamOnly)), allowNonFinite, new DMesh3Builder()).code);
            Assert.Empty(rNfBeam.Extensions.BeamLattices);
            Assert.Contains(wNfBeam, w => w.IndexOf("non-finite", StringComparison.OrdinalIgnoreCase) >= 0);

            // 3. Radius overflow drops only the offending beam, preserving triangles and valid sibling beam.
            string overflowModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1e-307\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1e-307\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1e-307\"/></vertices>" +
                TetTriangles +
                "<b:beamlattice radius=\"1e-307\"><b:beams>" +
                "<b:beam v1=\"0\" v2=\"1\" r1=\"100\" r2=\"100\"/>" +
                "<b:beam v1=\"0\" v2=\"2\" r1=\"1e-307\" r2=\"1e-307\"/>" +
                "</b:beams></b:beamlattice></mesh></object>",
                "<item objectid=\"1\" transform=\"1e307 0 0 0 1e307 0 0 0 1e307 0 0 0\"/>");
            var wOvf = new List<string>();
            var rOvf = new ThreeMFReader { ConvertToMillimeters = false };
            rOvf.warningEvent += (m, _) => wOvf.Add(m);
            var bOvf = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rOvf.Read(new MemoryStream(MakePackage(overflowModel)), ReadOptions.Defaults, bOvf).code);
            Assert.Equal(4, Assert.Single(bOvf.Meshes).TriangleCount);
            Assert.Single(Assert.Single(rOvf.Extensions.BeamLattices).Beams);
            Assert.NotEmpty(wOvf);

            // 4. Radius underflow drops only the offending beam, preserving triangles and valid sibling beam.
            string underflowModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1e307\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1e307\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1e307\"/></vertices>" +
                TetTriangles +
                "<b:beamlattice radius=\"1e307\"><b:beams>" +
                "<b:beam v1=\"0\" v2=\"1\" r1=\"1e-20\" r2=\"1e-20\"/>" +
                "<b:beam v1=\"0\" v2=\"2\" r1=\"1e307\" r2=\"1e307\"/>" +
                "</b:beams></b:beamlattice></mesh></object>",
                "<item objectid=\"1\" transform=\"1e-307 0 0 0 1e-307 0 0 0 1e-307 0 0 0\"/>");
            var wUnf = new List<string>();
            var rUnf = new ThreeMFReader { ConvertToMillimeters = false };
            rUnf.warningEvent += (m, _) => wUnf.Add(m);
            var bUnf = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rUnf.Read(new MemoryStream(MakePackage(underflowModel)), ReadOptions.Defaults, bUnf).code);
            Assert.Equal(4, Assert.Single(bUnf.Meshes).TriangleCount);
            Assert.Single(Assert.Single(rUnf.Extensions.BeamLattices).Beams);
            Assert.NotEmpty(wUnf);

            // 5. TryToDMesh3 non-budget InvalidOperationException (r / L underflow) warns and preserves triangles.
            string tessThrowModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1e200\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/></vertices>" +
                TetTriangles +
                "<b:beamlattice radius=\"1e-200\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"1e-200\" r2=\"1e-200\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            var wTess = new List<string>();
            var rTess = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true };
            rTess.warningEvent += (m, _) => wTess.Add(m);
            var bTess = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rTess.Read(new MemoryStream(MakePackage(tessThrowModel)), ReadOptions.Defaults, bTess).code);
            Assert.Equal(4, Assert.Single(bTess.Meshes).TriangleCount);
            Assert.Contains(wTess, w => w.IndexOf("tessellation", StringComparison.OrdinalIgnoreCase) >= 0);

            // 6. ReadOptions.RejectsPosition still returns FileParsingError for overflowing beam node even when triangles are finite.
            string posOverflowModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/><vertex x=\"1e307\" y=\"0\" z=\"0\"/></vertices>" +
                TetTriangles +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"4\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"100 0 0 0 100 0 0 0 100 0 0 0\"/>");
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { ConvertToMillimeters = false }.Read(new MemoryStream(MakePackage(posOverflowModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
        }

        [Fact]
        public void Reader_TessellateBeamLattices_ConfiguredLimitMessages_N3()
        {
            string model = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<b:beamlattice radius=\"0.25\"><b:beams><b:beam v1=\"0\" v2=\"1\"/><b:beam v1=\"1\" v2=\"2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] pkg = MakePackage(model);

            IOReadResult rt = new ThreeMFReader { TessellateBeamLattices = true, BeamLatticeRadialSegments = 128, MaxTriangles = 500 }
                .Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, rt.code);
            Assert.Contains("MaxTriangles", rt.message);
            Assert.Contains("500", rt.message);

            IOReadResult rv = new ThreeMFReader { TessellateBeamLattices = true, BeamLatticeRadialSegments = 128, MaxVertices = 500 }
                .Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, rv.code);
            Assert.Contains("MaxVertices", rv.message);
            Assert.Contains("500", rv.message);

            IOReadResult re = new ThreeMFReader { TessellateBeamLattices = true, BeamLatticeRadialSegments = 128, MaxElements = 500 }
                .Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, re.code);
            Assert.Contains("MaxElements", re.message);
            Assert.Contains("500", re.message);
        }

        [Fact]
        public void Reader_StandaloneAllDroppedBeamLattice_KeepsRawVertices_N4()
        {
            string model = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.25\"><b:beams><b:beam v1=\"0\" v2=\"99\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            var warnings = new List<string>();
            var reader = new ThreeMFReader { TessellateBeamLattices = true };
            reader.warningEvent += (m, _) => warnings.Add(m);
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            DMesh3 m = Assert.Single(builder.Meshes);
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(0, m.TriangleCount);
            Assert.NotEmpty(warnings);
        }

        [Fact]
        public void Writer_RejectsNullBaseMaterial_AndEmptyTriangleSetsOverridesGroups_N7()
        {
            DMesh3 box = MakeGroupedBox();
            var badGrp = new ThreeMFPropertyGroup(1, ThreeMFPropertyGroupKind.BaseMaterials);
            badGrp.BaseMaterials.Add(new ThreeMFBaseMaterial("ok", new Colorb(255, 0, 0, 255)));
            badGrp.BaseMaterials.Add(null);
            var badExt = new ThreeMFWriteExtensions();
            badExt.PropertyGroups[1] = badGrp;
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.WriterError, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "b") }, null, WriteOptions.Defaults, badExt).code);
                Assert.Equal(0, ms.Length);
            }

            // Explicit non-null empty TriangleSets suppresses WriteTriangleSetsFromGroups and xmlns:t.
            var emptyOverride = new ThreeMFWriteExtensions {
                WriteTriangleSetsFromGroups = true,
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions { TriangleSets = Array.Empty<ThreeMFTriangleSet>() }
                }
            };
            using (MemoryStream ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "b") }, null, WriteOptions.Defaults, emptyOverride).code);
                string xml = ReadModelXml(ms.ToArray());
                Assert.DoesNotContain("trianglesets", xml);
                Assert.DoesNotContain("xmlns:t=", xml);
            }
        }

        [Fact]
        public void Reader_NegativeLimits_MeanUnlimited_N8a()
        {
            string model = ModelXml(
                "<basematerials id=\"1\"><base name=\"PLA\" displaycolor=\"#FF0000\"/></basematerials>" +
                "<m:colorgroup id=\"2\"><m:color color=\"#00FF00\"/></m:colorgroup>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets><t:triangleset name=\"s\" identifier=\"s\"><t:ref index=\"0\"/></t:triangleset></t:trianglesets>" +
                "<b:beamlattice radius=\"0.2\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            var reader = new ThreeMFReader {
                MaxVertices = -1,
                MaxTriangles = -1,
                MaxBeams = -1,
                MaxDecompressedBytes = -1,
                MaxEntries = -1
            };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            Assert.Equal(4, Assert.Single(builder.Meshes).TriangleCount);
        }

        sealed class CancelAfterBuilder : IMeshBuilder
        {
            readonly DMesh3Builder inner = new DMesh3Builder();
            readonly CancellationTokenSource cts;
            readonly int cancelAtVertex;
            readonly int cancelAtTriangle;
            int verts;
            int tris;

            public CancelAfterBuilder(CancellationTokenSource cts, int cancelAtVertex, int cancelAtTriangle)
            {
                this.cts = cts;
                this.cancelAtVertex = cancelAtVertex;
                this.cancelAtTriangle = cancelAtTriangle;
            }

            public int AppendNewMesh(bool n, bool c, bool u, bool g) => inner.AppendNewMesh(n, c, u, g);
            public int AppendNewMesh(DMesh3 existingMesh) => inner.AppendNewMesh(existingMesh);
            public void SetActiveMesh(int id) => inner.SetActiveMesh(id);
            public int AppendVertex(double x, double y, double z)
            {
                if (cancelAtVertex > 0 && ++verts == cancelAtVertex)
                    cts.Cancel();
                return inner.AppendVertex(x, y, z);
            }
            public int AppendVertex(NewVertexInfo info)
            {
                if (cancelAtVertex > 0 && ++verts == cancelAtVertex)
                    cts.Cancel();
                return inner.AppendVertex(info);
            }
            public int AppendTriangle(int i, int j, int k)
            {
                if (cancelAtTriangle > 0 && ++tris == cancelAtTriangle)
                    cts.Cancel();
                return inner.AppendTriangle(i, j, k);
            }
            public int AppendTriangle(int i, int j, int k, int g)
            {
                if (cancelAtTriangle > 0 && ++tris == cancelAtTriangle)
                    cts.Cancel();
                return inner.AppendTriangle(i, j, k, g);
            }
            public int BuildMaterial(GenericMaterial m) => inner.BuildMaterial(m);
            public void AssignMaterial(int materialID, int meshID) => inner.AssignMaterial(materialID, meshID);
            public bool SupportsMetaData => inner.SupportsMetaData;
            public void AppendMetaData(string identifier, object data) => inner.AppendMetaData(identifier, data);
        }

        [Fact]
        public void Reader_MidPhaseCancellation_XmlAppendAndTessellation_N8b()
        {
            // 1. Mid-XML-parse cancellation triggered from warningEvent on a seekable stream.
            var bases = new StringBuilder("<basematerials id=\"1\">");
            for (int i = 0; i < 20; ++i)
                bases.Append("<base name=\"bad" + i + "\"/>");
            bases.Append("</basematerials>");
            byte[] xmlPkg = MakePackage(ModelXml(bases + "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"));
            using (var cts = new CancellationTokenSource()) {
                var reader = new ThreeMFReader { Cancel = cts.Token };
                reader.warningEvent += (m, _) => cts.Cancel();
                IOReadResult r = reader.Read(new MemoryStream(xmlPkg), ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.GenericReaderError, r.code);
                Assert.Contains("cancelled", r.message);
                Assert.Empty(reader.Extensions.PropertyGroups);
                Assert.Empty(reader.Extensions.Meshes);
            }

            // 2. Mid-append_object cancellation (>4096 vertices).
            var manyVerts = new StringBuilder("<vertices>");
            for (int i = 0; i < 4200; ++i)
                manyVerts.Append("<vertex x=\"" + i + "\" y=\"0\" z=\"0\"/>");
            manyVerts.Append("</vertices>");
            byte[] vertsPkg = MakePackage(ModelXml("<object id=\"1\" type=\"model\"><mesh>" + manyVerts + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>"));
            using (var cts = new CancellationTokenSource()) {
                var reader = new ThreeMFReader { Cancel = cts.Token };
                var builder = new CancelAfterBuilder(cts, cancelAtVertex: 1, cancelAtTriangle: 0);
                IOReadResult r = reader.Read(new MemoryStream(vertsPkg), ReadOptions.Defaults, builder);
                Assert.Equal(IOCode.GenericReaderError, r.code);
                Assert.Contains("cancelled", r.message);
                Assert.Empty(reader.Extensions.Meshes);
            }

            // 3. Mid-append_object triangle-set range cancellation (>4096 overlapped indices).
            var manyTris = new StringBuilder("<triangles>");
            for (int i = 0; i < 4200; ++i)
                manyTris.Append("<triangle v1=\"0\" v2=\"1\" v3=\"2\"/>");
            manyTris.Append("</triangles>");
            byte[] rangePkg = MakePackage(ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + manyTris +
                "<t:trianglesets>" +
                "<t:triangleset name=\"a\" identifier=\"a\"><t:refrange startindex=\"0\" endindex=\"4199\"/></t:triangleset>" +
                "<t:triangleset name=\"b\" identifier=\"b\"><t:refrange startindex=\"0\" endindex=\"4199\"/></t:triangleset>" +
                "</t:trianglesets></mesh></object>",
                "<item objectid=\"1\"/>"));
            using (var cts = new CancellationTokenSource()) {
                var reader = new ThreeMFReader { Cancel = cts.Token, ApplyTriangleSetsToGroups = true };
                reader.warningEvent += (m, _) => {
                    if (m.IndexOf("overlapping", StringComparison.OrdinalIgnoreCase) >= 0)
                        cts.Cancel();
                };
                IOReadResult r = reader.Read(new MemoryStream(rangePkg), ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.GenericReaderError, r.code);
                Assert.Contains("cancelled", r.message);
                Assert.Empty(reader.Extensions.Meshes);
            }

            // 4. Mid-TessellateBeamLattices cancellation (cancel on triangle index 1 so execution enters TryToDMesh3).
            byte[] beamPkg = MakePackage(ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<b:beamlattice radius=\"0.25\"><b:beams><b:beam v1=\"0\" v2=\"1\"/><b:beam v1=\"1\" v2=\"2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>"));
            using (var cts = new CancellationTokenSource()) {
                var reader = new ThreeMFReader { Cancel = cts.Token, TessellateBeamLattices = true };
                var builder = new CancelAfterBuilder(cts, cancelAtVertex: 0, cancelAtTriangle: 2);
                IOReadResult r = reader.Read(new MemoryStream(beamPkg), ReadOptions.Defaults, builder);
                Assert.Equal(IOCode.GenericReaderError, r.code);
                Assert.Contains("cancelled", r.message);
                Assert.Empty(reader.Extensions.Meshes);
                Assert.Empty(reader.Extensions.BeamLattices);
            }
        }

        [Fact]
        public void Reader_WarningSuppression_PartAndExpansion_N8d()
        {
            // Part-level suppression: 30 invalid <base> entries -> 25 detailed + 1 summary ("5 additional extension warnings (suppressed)").
            var bases = new StringBuilder("<basematerials id=\"1\">");
            for (int i = 0; i < 30; ++i)
                bases.Append("<base name=\"bad" + i + "\" displaycolor=\"#F00\"/>");
            bases.Append("</basematerials>");
            byte[] partPkg = MakePackage(ModelXml(bases + "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>"));
            var partWarnings = new List<string>();
            var partReader = new ThreeMFReader();
            partReader.warningEvent += (m, _) => partWarnings.Add(m);
            Assert.Equal(IOCode.Ok, partReader.Read(new MemoryStream(partPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(26, partWarnings.Count);
            Assert.Contains("5 additional extension warnings (suppressed)", partWarnings[25]);

            // Expansion-level suppression: 28 sheared beam-lattice instances (tessellated so no missing-beams notices) -> 25 detailed + 1 summary ("3 additional warnings (suppressed)").
            var items = new StringBuilder();
            for (int i = 0; i < 28; ++i)
                items.Append("<item objectid=\"1\" transform=\"1 0 0 0.6 0.8 0 0 0 1 " + i + " 0 0\"/>");
            byte[] expPkg = MakePackage(ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                items.ToString()));
            var expWarnings = new List<string>();
            var expReader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true, BeamLatticeRadialSegments = 4 };
            expReader.warningEvent += (m, _) => expWarnings.Add(m);
            Assert.Equal(IOCode.Ok, expReader.Read(new MemoryStream(expPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(26, expWarnings.Count);
            Assert.Contains("3 additional warnings (suppressed)", expWarnings[25]);
        }

        [Fact]
        public void Reader_DuplicateColorGroup_InvalidP2P3_AndEmptyVsAllInvalidTriangleSets_N8e()
        {
            // 1. Duplicate m:colorgroup + m:colorgroup keeps first entry.
            string dupColor = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"#FF0000\"/></m:colorgroup>" +
                "<m:colorgroup id=\"1\"><m:color color=\"#00FF00\"/></m:colorgroup>" +
                "<object id=\"2\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            var wDup = new List<string>();
            var rDup = new ThreeMFReader();
            rDup.warningEvent += (m, _) => wDup.Add(m);
            var bDup = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rDup.Read(new MemoryStream(MakePackage(dupColor)), ReadOptions.Defaults, bDup).code);
            Assert.Equal(4, Assert.Single(bDup.Meshes).TriangleCount);
            Assert.Equal(new Colorb(255, 0, 0, 255), rDup.Extensions.PropertyGroups[1].Colors[0]);
            Assert.NotEmpty(wDup);

            // 2. Valid p1 with invalid p2 (out of range) or invalid p3 (unparseable) drops only that triangle's property.
            string badP2P3 = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"#FF0000\"/></m:colorgroup>" +
                "<object id=\"2\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\" p1=\"0\" p2=\"99\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\" p1=\"0\" p3=\"abc\"/>" +
                "<triangle v1=\"0\" v2=\"3\" v3=\"2\"/>" +
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\" p1=\"0\"/>" +
                "</triangles></mesh></object>",
                "<item objectid=\"2\"/>");
            var wP = new List<string>();
            var rP = new ThreeMFReader();
            rP.warningEvent += (m, _) => wP.Add(m);
            var bP = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rP.Read(new MemoryStream(MakePackage(badP2P3)), ReadOptions.Defaults, bP).code);
            Assert.Equal(4, Assert.Single(bP.Meshes).TriangleCount);
            Assert.False(rP.Extensions.Meshes[0].TryGetTriangleCornerColors(0, rP.Extensions, out _, out _, out _));
            Assert.False(rP.Extensions.Meshes[0].TryGetTriangleCornerColors(1, rP.Extensions, out _, out _, out _));
            Assert.True(rP.Extensions.Meshes[0].TryGetTriangleCornerColors(2, rP.Extensions, out _, out _, out _));
            Assert.True(rP.Extensions.Meshes[0].TryGetTriangleCornerColors(3, rP.Extensions, out _, out _, out _));
            Assert.True(wP.Count >= 2);

            // 3. Genuinely empty <t:triangleset> is kept; all-invalid <t:triangleset> is dropped.
            string setsModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets>" +
                "<t:triangleset name=\"empty\" identifier=\"empty\"/>" +
                "<t:triangleset name=\"bad\" identifier=\"bad\"><t:ref index=\"99\"/></t:triangleset>" +
                "</t:trianglesets></mesh></object>",
                "<item objectid=\"1\"/>");
            var wSets = new List<string>();
            var rSets = new ThreeMFReader();
            rSets.warningEvent += (m, _) => wSets.Add(m);
            var bSets = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rSets.Read(new MemoryStream(MakePackage(setsModel)), ReadOptions.Defaults, bSets).code);
            Assert.Equal(4, Assert.Single(bSets.Meshes).TriangleCount);
            ThreeMFTriangleSet kept = Assert.Single(rSets.Extensions.Meshes[0].TriangleSets);
            Assert.Equal("empty", kept.Name);
            Assert.Empty(kept.TriangleIndices);
            Assert.NotEmpty(wSets);
        }

        [Fact]
        public void Reader_FlattenedBeamOnlyAlongsideSolid_AndUncappedLostGeometryWarnings()
        {
            // 1. Good solid + flattened (singular) beam-only object: read with default options keeps the solid with warnings;
            // only TessellateBeamLattices=true refuses the singular beam-only item.
            string solidAndFlatBeams = ModelXml(
                "<object id=\"1\" name=\"solid\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>" +
                "<object id=\"2\" name=\"flatbeams\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/><item objectid=\"2\" transform=\"1 0 0 0 1 0 0 0 0 0 0 0\"/>");
            byte[] flatPkg = MakePackage(solidAndFlatBeams);

            var flatWarnings = new List<string>();
            var flatReader = new ThreeMFReader { ConvertToMillimeters = false };
            flatReader.warningEvent += (m, _) => flatWarnings.Add(m);
            var flatBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, flatReader.Read(new MemoryStream(flatPkg), ReadOptions.Defaults, flatBuilder).code);
            Assert.Equal(2, flatBuilder.Meshes.Count);
            Assert.Equal(4, flatBuilder.Meshes[0].TriangleCount);
            Assert.Equal(0, flatBuilder.Meshes[1].TriangleCount);
            Assert.Empty(flatReader.Extensions.BeamLattices);
            Assert.Contains(flatWarnings, w => w.Contains("beam lattice") && w.Contains("not in the mesh"));
            Assert.Contains(flatWarnings, w => w.Contains("skipping beam lattice"));

            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { TessellateBeamLattices = true }.Read(new MemoryStream(flatPkg), ReadOptions.Defaults, new DMesh3Builder()).code);

            // 2. Duplicate object id warning is never hidden behind 30 bad-colour warnings.
            var badColors = new StringBuilder("<basematerials id=\"1\">");
            for (int i = 0; i < 30; ++i)
                badColors.Append("<base name=\"bad" + i + "\" displaycolor=\"#F00\"/>");
            badColors.Append("</basematerials>");
            string dupObjModel = ModelXml(
                badColors +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>" +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            var dupWarnings = new List<string>();
            var dupReader = new ThreeMFReader();
            dupReader.warningEvent += (m, _) => dupWarnings.Add(m);
            Assert.Equal(IOCode.Ok, dupReader.Read(new MemoryStream(MakePackage(dupObjModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Contains(dupWarnings, w => w.Contains("5 additional extension warnings (suppressed)"));
            Assert.Contains(dupWarnings, w => w.Contains("object id 2 is used twice"));

            // 3. "has no triangles" and "skipped N invalid 3MF triangles" are never hidden behind 28 expansion shear warnings.
            var expItems = new StringBuilder();
            for (int i = 0; i < 28; ++i)
                expItems.Append("<item objectid=\"1\" transform=\"1 0 0 0.6 0.8 0 0 0 1 " + i + " 0 0\"/>");
            expItems.Append("<item objectid=\"2\"/><item objectid=\"3\"/>");
            string uncappedExpModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"0.5\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice></mesh></object>" +
                "<object id=\"2\" name=\"emptyObj\" type=\"model\"><mesh><vertices/><triangles/></mesh></object>" +
                "<object id=\"3\" name=\"badTriObj\" type=\"model\"><mesh>" + TetVertices +
                "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"0\" v3=\"1\"/></triangles></mesh></object>",
                expItems.ToString());
            var uncappedWarnings = new List<string>();
            var uncappedReader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true, BeamLatticeRadialSegments = 4 };
            uncappedReader.warningEvent += (m, _) => uncappedWarnings.Add(m);
            Assert.Equal(IOCode.Ok, uncappedReader.Read(new MemoryStream(MakePackage(uncappedExpModel)), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Contains(uncappedWarnings, w => w.Contains("3 additional warnings (suppressed)"));
            Assert.Contains(uncappedWarnings, w => w.Contains("emptyObj") && w.Contains("has no triangles"));
            Assert.Contains(uncappedWarnings, w => w.Contains("skipped 1 invalid 3MF triangles"));
        }

        [Fact]
        public void Reader_TriangleSetsExceedingMaxElements_DropsSetsWithWarningAndKeepsMesh()
        {
            string MakeFanMeshXml(int triCount, int setCount)
            {
                var sb = new StringBuilder("<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/>");
                for (int i = 0; i <= triCount; ++i) {
                    double a = (2.0 * Math.PI * i) / (triCount + 1);
                    sb.Append("<vertex x=\"" + Math.Cos(a).ToString("R", System.Globalization.CultureInfo.InvariantCulture)
                        + "\" y=\"" + Math.Sin(a).ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "\" z=\"0\"/>");
                }
                sb.Append("</vertices><triangles>");
                for (int i = 1; i <= triCount; ++i)
                    sb.Append("<triangle v1=\"0\" v2=\"" + i + "\" v3=\"" + (i + 1) + "\"/>");
                sb.Append("</triangles><t:trianglesets>");
                for (int s = 0; s < setCount; ++s)
                    sb.Append("<t:triangleset name=\"s" + s + "\" identifier=\"s" + s + "\"><t:refrange startindex=\"0\" endindex=\"" + (triCount - 1) + "\"/></t:triangleset>");
                sb.Append("</t:trianglesets>");
                return sb.ToString();
            }

            // 1. Validate-phase overflow: 200 triangles * 30 full-coverage sets = 6,000 refs > MaxElements(5,000),
            // mimicking 100,000 triangles * 501 sets > 50M. Must keep the full 200-triangle mesh and drop sets with a warning.
            byte[] valPkg = MakePackage(ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + MakeFanMeshXml(200, 30) + "</mesh></object>",
                "<item objectid=\"1\"/>"));
            var valWarnings = new List<string>();
            var valReader = new ThreeMFReader { MaxElements = 5000, ApplyTriangleSetsToGroups = true };
            valReader.warningEvent += (m, _) => valWarnings.Add(m);
            var valBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, valReader.Read(new MemoryStream(valPkg), ReadOptions.Defaults, valBuilder).code);
            Assert.Equal(200, Assert.Single(valBuilder.Meshes).TriangleCount);
            Assert.Empty(valReader.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(valWarnings, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));

            // 2. Expand-phase overflow: 100 triangles * 45 sets = 4,500 validated span <= MaxElements(4,600),
            // but baseCost (203) + setElemCost (4,545) = 4,748 > 4,600. Drops sets with warning and keeps all 100 triangles.
            byte[] expPkg = MakePackage(ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + MakeFanMeshXml(100, 45) + "</mesh></object>",
                "<item objectid=\"1\"/>"));
            var expWarnings = new List<string>();
            var expReader = new ThreeMFReader { MaxElements = 4600, ApplyTriangleSetsToGroups = true };
            expReader.warningEvent += (m, _) => expWarnings.Add(m);
            var expBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, expReader.Read(new MemoryStream(expPkg), ReadOptions.Defaults, expBuilder).code);
            Assert.Equal(100, Assert.Single(expBuilder.Meshes).TriangleCount);
            Assert.Empty(expReader.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(expWarnings, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));

            // 3. Parse-phase overflow: 45 <t:ref/> tags > MaxElements(40), behind 30 bad colors -> warning still visible and 4 triangles kept.
            var badColors = new StringBuilder("<basematerials id=\"1\">");
            for (int i = 0; i < 30; ++i)
                badColors.Append("<base name=\"bad" + i + "\" displaycolor=\"#F00\"/>");
            badColors.Append("</basematerials>");
            var refs = new StringBuilder("<t:trianglesets><t:triangleset name=\"many\" identifier=\"many\">");
            for (int i = 0; i < 45; ++i)
                refs.Append("<t:ref index=\"0\"/>");
            refs.Append("</t:triangleset></t:trianglesets>");
            byte[] parsePkg = MakePackage(ModelXml(
                badColors + "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + refs + "</mesh></object>",
                "<item objectid=\"2\"/>"));
            var parseWarnings = new List<string>();
            var parseReader = new ThreeMFReader { MaxElements = 40 };
            parseReader.warningEvent += (m, _) => parseWarnings.Add(m);
            var parseBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, parseReader.Read(new MemoryStream(parsePkg), ReadOptions.Defaults, parseBuilder).code);
            Assert.Equal(4, Assert.Single(parseBuilder.Meshes).TriangleCount);
            Assert.Empty(parseReader.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(parseWarnings, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));
        }

        [Fact]
        public void Writer_DuplicateTriangleSetIdentifiers_DeduplicatedAcrossRoundTrip()
        {
            // Two components referencing the same object produce two sets with the same identifier on one combined mesh.
            string model = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles +
                "<t:trianglesets><t:triangleset name=\"top\" identifier=\"top\"><t:ref index=\"0\"/><t:ref index=\"1\"/></t:triangleset></t:trianglesets>" +
                "</mesh></object>" +
                "<object id=\"2\" type=\"model\"><components><component objectid=\"1\"/><component objectid=\"1\" transform=\"1 0 0 0 1 0 0 0 1 3 0 0\"/></components></object>",
                "<item objectid=\"2\"/>");
            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(MakePackage(model)), ReadOptions.Defaults, builder).code);
            DMesh3 combined = Assert.Single(builder.Meshes);
            Assert.Equal(2, reader.Extensions.Meshes[0].TriangleSets.Count);
            Assert.Equal("top", reader.Extensions.Meshes[0].TriangleSets[0].Identifier);
            Assert.Equal("top", reader.Extensions.Meshes[0].TriangleSets[1].Identifier);

            // Re-writing must deduplicate identifiers so every <t:triangleset identifier="..."> in the mesh is unique.
            var writeExt = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions {
                        TriangleSets = new List<ThreeMFTriangleSet>(reader.Extensions.Meshes[0].TriangleSets)
                    }
                }
            };
            byte[] written;
            using (var ms = new MemoryStream()) {
                var writer = new ThreeMFWriter();
                Assert.Equal(IOCode.Ok, writer.Write(ms, new List<WriteMesh> { new WriteMesh(combined) }, null, WriteOptions.Defaults, writeExt).code);
                written = ms.ToArray();
            }

            var backReader = new ThreeMFReader { ConvertToMillimeters = false };
            var backBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, backReader.Read(new MemoryStream(written), ReadOptions.Defaults, backBuilder).code);
            Assert.Equal(2, backReader.Extensions.Meshes[0].TriangleSets.Count);
            Assert.Equal("top", backReader.Extensions.Meshes[0].TriangleSets[0].Identifier);
            Assert.Equal("top_2", backReader.Extensions.Meshes[0].TriangleSets[1].Identifier);

            // Also verify collision with an existing suffixed identifier ("s", "s", "s_2").
            DMesh3 tet = MakeTet();
            var dupExt = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions {
                        TriangleSets = new List<ThreeMFTriangleSet> {
                            new ThreeMFTriangleSet("a", "s", new[] { 0 }),
                            new ThreeMFTriangleSet("b", "s", new[] { 1 }),
                            new ThreeMFTriangleSet("c", "s_2", new[] { 2 })
                        }
                    }
                }
            };
            byte[] written3;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet) }, null, WriteOptions.Defaults, dupExt).code);
                written3 = ms.ToArray();
            }
            var backReader3 = new ThreeMFReader { ConvertToMillimeters = false };
            Assert.Equal(IOCode.Ok, backReader3.Read(new MemoryStream(written3), ReadOptions.Defaults, new DMesh3Builder()).code);
            string[] ids = backReader3.Extensions.Meshes[0].TriangleSets.Select(s => s.Identifier).ToArray();
            Assert.Equal(3, ids.Distinct().Count());
            Assert.Equal(new[] { "s", "s_2", "s_2_2" }, ids);
        }

        [Fact]
        public void Writer_CombinedMeshAndBeamLattice_UsesDistinctBeamVertexOffset()
        {
            // Kills hand mutant: beamVertexOffset = 0 in ThreeMFWriter (would attach beams to the triangle mesh's vertices).
            DMesh3 tet = MakeTet();
            var lattice = new BeamLattice3 { MinLength = 0.01, DefaultRadius = 0.25 };
            lattice.Nodes.Add(new Vector3d(10, 20, 30));
            lattice.Nodes.Add(new Vector3d(14, 20, 30));
            lattice.Beams.Add(new BeamLatticeBeam(0, 1, 0.25, 0.35));

            var writeExt = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
                }
            };
            byte[] bytes;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(tet) }, null, WriteOptions.Defaults, writeExt).code);
                bytes = ms.ToArray();
            }

            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(bytes), ReadOptions.Defaults, builder).code);
            Assert.Equal(4, Assert.Single(builder.Meshes).TriangleCount);

            BeamLattice3 readLat = Assert.Single(reader.Extensions.BeamLattices);
            BeamLatticeBeam beam = Assert.Single(readLat.Beams);
            Vector3d p1 = readLat.Nodes[beam.V1];
            Vector3d p2 = readLat.Nodes[beam.V2];
            Assert.Equal(10.0, p1.x, 12);
            Assert.Equal(20.0, p1.y, 12);
            Assert.Equal(30.0, p1.z, 12);
            Assert.Equal(14.0, p2.x, 12);
            Assert.Equal(20.0, p2.y, 12);
            Assert.Equal(30.0, p2.z, 12);
        }

        [Fact]
        public void Reader_TriangleSetReferencingSkippedInvalidTriangle_OmitsNegativeIndex()
        {
            // Kills hand mutant: omitting `emittedTid >= 0` in ThreeMFReader (would insert -1 into TriangleSet.TriangleIndices).
            string model = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\"/>" +
                "<triangle v1=\"0\" v2=\"0\" v3=\"1\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\"/>" +
                "</triangles>" +
                "<t:trianglesets><t:triangleset name=\"all\" identifier=\"all\"><t:refrange startindex=\"0\" endindex=\"2\"/></t:triangleset></t:trianglesets>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] pkg = MakePackage(model);

            foreach (bool applyGroups in new[] { false, true }) {
                var warnings = new List<string>();
                var reader = new ThreeMFReader { ConvertToMillimeters = false, ApplyTriangleSetsToGroups = applyGroups };
                reader.warningEvent += (m, _) => warnings.Add(m);
                var builder = new DMesh3Builder();
                Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, builder).code);
                DMesh3 mesh = Assert.Single(builder.Meshes);
                Assert.Equal(2, mesh.TriangleCount);
                Assert.Contains(warnings, w => w.Contains("skipped 1 invalid 3MF triangles"));

                ThreeMFTriangleSet set = Assert.Single(reader.Extensions.Meshes[0].TriangleSets);
                Assert.Equal(new[] { 0, 1 }, set.TriangleIndices);
                Assert.All(set.TriangleIndices, tid => Assert.True(tid >= 0 && mesh.IsTriangle(tid)));
            }
        }

        static DMesh3 MakeUnitBox(double size)
        {
            return new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(size * 0.5, size * 0.5, size * 0.5), new Vector3d(size * 0.5, size * 0.5, size * 0.5)),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
        }

        [Fact]
        public void Reader_UntessellatedBeamLattice_DoesNotLeakNodesIntoMeshOrAlphaWrap()
        {
            DMesh3 enclosure = MakeUnitBox(2.0);
            var lattice = new BeamLattice3(
                new[] { new Vector3d(6, 0, 0), new Vector3d(10, 0, 0) },
                new[] { new BeamLatticeBeam(0, 1, 0.15, 0.15) });

            var writeMeshes = new List<WriteMesh> {
                new WriteMesh(enclosure, "enclosure"),
                new WriteMesh(null, "strut")
            };
            var ext = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    null,
                    new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
                }
            };

            byte[] pkg;
            using (var ms = new MemoryStream()) {
                IOWriteResult wr = new ThreeMFWriter().Write(ms, writeMeshes, null, WriteOptions.Defaults, ext);
                Assert.Equal(IOCode.Ok, wr.code);
                pkg = ms.ToArray();
            }

            DMesh3 merged = StandardMeshReader.ReadMergedMesh(new MemoryStream(pkg), "3mf");
            Assert.NotNull(merged);
            Assert.Equal(8, merged.VertexCount);
            Assert.Equal(12, merged.TriangleCount);
            Assert.True(merged.IsClosed());
            Assert.True(merged.CachedBounds.Max.x <= 2.0 + 1e-9,
                $"Expected merged Max.x <= 2.0, got {merged.CachedBounds.Max.x}");

            var wrap = new MeshAlphaWrap(merged) { Alpha = 0.2, Offset = 0.02 };
            Assert.True(wrap.Compute());
            Assert.True(wrap.Result.CachedBounds.Max.x <= 2.2,
                $"Expected wrap Max.x <= 2.2 around enclosure only, got {wrap.Result.CachedBounds.Max.x}");

            // Direct ThreeMFReader keeps the lattice nodes in Extensions without adding them to the mesh:
            var reader = new ThreeMFReader { ConvertToMillimeters = false };
            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, builder).code);
            Assert.Equal(2, builder.Meshes.Count);
            Assert.Equal(8, builder.Meshes[0].VertexCount);
            Assert.Equal(0, builder.Meshes[1].VertexCount);
            Assert.Equal(0, builder.Meshes[1].TriangleCount);
            BeamLattice3 readLat = Assert.Single(reader.Extensions.BeamLattices);
            Assert.Single(readLat.Beams);
            Assert.Equal(new Vector3d(6, 0, 0), readLat.Nodes[readLat.Beams[0].V1]);
            Assert.Equal(new Vector3d(10, 0, 0), readLat.Nodes[readLat.Beams[0].V2]);
        }

        [Fact]
        public void Reader_HybridMeshAndBeamLattice_UntessellatedExcludesBeamNodes_TessellatedProducesClosedBeams()
        {
            DMesh3 box = MakeUnitBox(2.0);
            var lattice = new BeamLattice3(
                new[] { new Vector3d(6, 0, 0), new Vector3d(10, 0, 0) },
                new[] { new BeamLatticeBeam(0, 1, 0.2, 0.2) });

            var ext = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
                }
            };
            byte[] pkg;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(box, "hybrid") }, null, WriteOptions.Defaults, ext).code);
                pkg = ms.ToArray();
            }

            // 1. Default (TessellateBeamLattices = false): beam-only nodes stay only in Extensions.
            var untessReader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = false };
            var untessBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, untessReader.Read(new MemoryStream(pkg), ReadOptions.Defaults, untessBuilder).code);
            DMesh3 untessMesh = Assert.Single(untessBuilder.Meshes);
            Assert.Equal(8, untessMesh.VertexCount);
            Assert.Equal(12, untessMesh.TriangleCount);
            Assert.True(untessMesh.IsClosed());
            Assert.True(untessMesh.CachedBounds.Max.x <= 2.0 + 1e-9);
            Assert.All(untessMesh.VertexIndices(), v => Assert.True(untessMesh.GetVtxEdgeCount(v) > 0));
            BeamLattice3 readLat = Assert.Single(untessReader.Extensions.BeamLattices);
            Assert.Equal(2, readLat.Nodes.Count);
            Assert.Single(readLat.Beams);
            Assert.Equal(new Vector3d(6, 0, 0), readLat.Nodes[readLat.Beams[0].V1]);
            Assert.Equal(new Vector3d(10, 0, 0), readLat.Nodes[readLat.Beams[0].V2]);

            // 2. TessellateBeamLattices = true: box + closed tessellated beam triangles, no isolated raw nodes.
            var tessReader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true, BeamLatticeRadialSegments = 8 };
            var tessBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, tessReader.Read(new MemoryStream(pkg), ReadOptions.Defaults, tessBuilder).code);
            DMesh3 tessMesh = Assert.Single(tessBuilder.Meshes);
            Assert.True(tessMesh.TriangleCount > 12);
            Assert.True(tessMesh.IsClosed());
            Assert.True(tessMesh.CachedBounds.Max.x >= 10.0);
            Assert.All(tessMesh.VertexIndices(), v => {
                Assert.True(tessMesh.GetVertex(v).IsFinite);
                Assert.True(tessMesh.GetVtxEdgeCount(v) > 0);
            });
            double vol = MeshMeasurements.VolumeArea(tessMesh, tessMesh.TriangleIndices(), tessMesh.GetVertex).x;
            Assert.True(vol > 8.0, $"Expected hybrid cube+beam volume > 8.0, got {vol}");
            Assert.Single(tessReader.Extensions.BeamLattices);
        }

        [Fact]
        public void Reader_StandaloneBeamLattice_TessellatedProducesClosedMeshAndSupportsReuse()
        {
            var lattice = new BeamLattice3(
                new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(4, 4, 0) },
                new[] {
                    new BeamLatticeBeam(0, 1, 0.25, 0.25),
                    new BeamLatticeBeam(1, 2, 0.25, 0.25)
                });
            var ext = new ThreeMFWriteExtensions {
                MeshExtensions = new List<ThreeMFMeshWriteExtensions> {
                    new ThreeMFMeshWriteExtensions { BeamLattice = lattice }
                }
            };
            byte[] pkg;
            using (var ms = new MemoryStream()) {
                Assert.Equal(IOCode.Ok, new ThreeMFWriter().Write(ms, new List<WriteMesh> { new WriteMesh(null, "lattice") }, null, WriteOptions.Defaults, ext).code);
                pkg = ms.ToArray();
            }

            var reader = new ThreeMFReader { ConvertToMillimeters = false, BeamLatticeRadialSegments = 8 };

            // First read: TessellateBeamLattices = false -> 0 vertices in mesh, lattice in Extensions.
            reader.TessellateBeamLattices = false;
            var b0 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, b0).code);
            Assert.Equal(0, Assert.Single(b0.Meshes).VertexCount);
            Assert.Equal(0, b0.Meshes[0].TriangleCount);
            Assert.Equal(2, Assert.Single(reader.Extensions.BeamLattices).Beams.Count);

            // Second read on same reader: TessellateBeamLattices = true -> closed, finite, positive-volume triangles.
            reader.TessellateBeamLattices = true;
            var b1 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, b1).code);
            DMesh3 tess = Assert.Single(b1.Meshes);
            Assert.True(tess.TriangleCount > 0);
            Assert.True(tess.IsClosed());
            Assert.All(tess.VertexIndices(), v => {
                Assert.True(tess.GetVertex(v).IsFinite);
                Assert.True(tess.GetVtxEdgeCount(v) > 0);
            });
            double vol = MeshMeasurements.VolumeArea(tess, tess.TriangleIndices(), tess.GetVertex).x;
            Assert.True(vol > 0.5, $"Expected positive volume for tessellated 2-beam lattice, got {vol}");
            Assert.Equal(2, Assert.Single(reader.Extensions.BeamLattices).Beams.Count);

            // Third read on same reader: TessellateBeamLattices = false again -> clean reset, 0 vertices.
            reader.TessellateBeamLattices = false;
            var b2 = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, b2).code);
            Assert.Equal(0, Assert.Single(b2.Meshes).VertexCount);
            Assert.Equal(0, b2.Meshes[0].TriangleCount);
        }

        [Fact]
        public void Reader_HybridMeshWithDegenerateTriangleOnBeamNodes_ExcludesBeamNodesFromMesh()
        {
            string xml = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" +
                "<vertices>" +
                "<vertex x=\"0\" y=\"0\" z=\"0\"/>" +
                "<vertex x=\"1\" y=\"0\" z=\"0\"/>" +
                "<vertex x=\"0\" y=\"1\" z=\"0\"/>" +
                "<vertex x=\"0\" y=\"0\" z=\"1\"/>" +
                "<vertex x=\"6\" y=\"0\" z=\"0\"/>" +
                "<vertex x=\"10\" y=\"0\" z=\"0\"/>" +
                "</vertices>" +
                "<triangles>" +
                "<triangle v1=\"0\" v2=\"2\" v3=\"1\"/>" +
                "<triangle v1=\"0\" v2=\"1\" v3=\"3\"/>" +
                "<triangle v1=\"0\" v2=\"3\" v3=\"2\"/>" +
                "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/>" +
                "<triangle v1=\"4\" v2=\"4\" v3=\"5\"/>" +
                "</triangles>" +
                "<b:beamlattice radius=\"0.2\"><b:beams><b:beam v1=\"4\" v2=\"5\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] pkg = MakePackage(xml);

            var reader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = false };
            var builder = new DMesh3Builder();
            IOReadResult r = reader.Read(new MemoryStream(pkg), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, r.code);

            DMesh3 m = Assert.Single(builder.Meshes);
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(4, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.True(m.CachedBounds.Max.x <= 1.0 + 1e-9,
                $"Beam nodes 4 and 5 must not enter the mesh; got Max.x = {m.CachedBounds.Max.x}");

            BeamLattice3 lat = Assert.Single(reader.Extensions.BeamLattices);
            Assert.Equal(2, lat.Nodes.Count);
            Assert.Single(lat.Beams);
            Assert.Equal(new Vector3d(6, 0, 0), lat.Nodes[lat.Beams[0].V1]);
            Assert.Equal(new Vector3d(10, 0, 0), lat.Nodes[lat.Beams[0].V2]);
        }
    }
}
