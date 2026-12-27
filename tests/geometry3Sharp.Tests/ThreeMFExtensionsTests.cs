using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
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
            Assert.Contains("refrange", xml);
            Assert.Contains("ref index=", xml);

            var reader = new ThreeMFReader { ConvertToMillimeters = false };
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

            // Read without scaling and without tessellation.
            var rawReader = new ThreeMFReader { ConvertToMillimeters = false };
            var warnings = new List<string>();
            rawReader.warningEvent += (m, _) => warnings.Add(m);
            var rawBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, rawReader.Read(new MemoryStream(bytes), ReadOptions.Defaults, rawBuilder).code);
            Assert.Empty(warnings);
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

            // Read scaled to mm with opt-in tessellation.
            var tessReader = new ThreeMFReader { ConvertToMillimeters = true, TessellateBeamLattices = true, BeamLatticeRadialSegments = 10 };
            var tessBuilder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, tessReader.Read(new MemoryStream(bytes), ReadOptions.Defaults, tessBuilder).code);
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
        [InlineData("#12345")]
        [InlineData("#1234567")]
        [InlineData("#GGGGGG")]
        [InlineData("FF0000")]
        [InlineData("#123456789")]
        [InlineData("")]
        [InlineData("#FF0000 ")]
        public void Reader_RejectsInvalidHexColors(string badColor)
        {
            string modelBase = ModelXml(
                "<basematerials id=\"1\"><base name=\"bad\" displaycolor=\"" + badColor + "\"/></basematerials>" +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            IOReadResult r1 = new ThreeMFReader().Read(new MemoryStream(MakePackage(modelBase)), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r1.code);

            string modelCol = ModelXml(
                "<m:colorgroup id=\"1\"><m:color color=\"" + badColor + "\"/></m:colorgroup>" +
                "<object id=\"2\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>",
                "<item objectid=\"2\"/>");
            IOReadResult r2 = new ThreeMFReader().Read(new MemoryStream(MakePackage(modelCol)), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r2.code);
        }

        [Theory]
        // Out-of-range pid/pindex/p1/p2
        [InlineData("<object id=\"1\" type=\"model\" pid=\"999\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\" pindex=\"1\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"2\"/>")]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><object id=\"2\" type=\"model\" pid=\"1\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\" p1=\"0\" p2=\"5\"/></triangles></mesh></object>", "<item objectid=\"2\"/>")]
        [InlineData("<object id=\"1\" type=\"model\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\" p2=\"0\"/></triangles></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<basematerials id=\"1\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><m:colorgroup id=\"1\"><m:color color=\"#00FF00\"/></m:colorgroup>", "")]
        // Out-of-range beam indices and invalid radii/caps
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"9\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"1\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"-1\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"NaN\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"Infinity\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"1\" r2=\"0\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\" cap=\"cone\"><b:beams><b:beam v1=\"0\" v2=\"1\"/></b:beams></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\" minlength=\"-0.1\"><b:beams/></b:beamlattice></mesh></object>", "<item objectid=\"1\"/>")]
        // Refrange zip-bomb, reversed range, and out-of-range ref
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"bomb\" identifier=\"b\"><t:refrange startindex=\"0\" endindex=\"1000000000\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"rev\" identifier=\"r\"><t:refrange startindex=\"3\" endindex=\"1\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"oob\" identifier=\"o\"><t:ref index=\"4\"/></t:triangleset></t:trianglesets></mesh></object>", "<item objectid=\"1\"/>")]
        public void Reader_RejectsMalformedExtensionsAndZipBombs(string resources, string build)
        {
            byte[] package = MakePackage(ModelXml(resources, build));
            IOReadResult r = new ThreeMFReader().Read(new MemoryStream(package), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r.code);
        }

        [Fact]
        public void Reader_EnforcesMaxBeams_MaxVertices_MaxTriangles_MaxXmlBytes_Boundaries()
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
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { MaxVertices = 3 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);

            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxTriangles = 4 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { MaxTriangles = 3 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);

            long exactXmlBytes = Encoding.UTF8.GetByteCount(RelsXml) + Encoding.UTF8.GetByteCount(tetModel);
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxXmlBytes = exactXmlBytes }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult overXml = new ThreeMFReader { MaxXmlBytes = exactXmlBytes - 1 }.Read(new MemoryStream(tetPkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, overXml.code);
            Assert.Contains("MaxXmlBytes", overXml.message);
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

                var reader = new ThreeMFReader { MaxElements = 50000, MaxBeams = 1000, MaxXmlBytes = 1024 * 1024 };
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
            Assert.Equal(50000000L, r.MaxVertices);
            Assert.Equal(50000000L, r.MaxTriangles);
            Assert.Equal(1000000L, r.MaxBeams);
            Assert.Equal(256L * 1024L * 1024L, r.MaxXmlBytes);
            Assert.Equal(3, BeamLattice3.MinRadialSegments);
            Assert.Equal(128, BeamLattice3.MaxRadialSegments);
            Assert.Equal(50000000L, BeamLattice3.MaxTessellatedTriangles);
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
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxElements = 29 }.Read(new MemoryStream(pkgOverlap), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { MaxElements = 28 }.Read(new MemoryStream(pkgOverlap), ReadOptions.Defaults, new DMesh3Builder()).code);

            // B3: empty <t:triangleset/> elements are charged against MaxElements.
            StringBuilder sets = new StringBuilder("<t:trianglesets>");
            for (int i = 0; i < 10; ++i)
                sets.Append("<t:triangleset name=\"e" + i + "\" identifier=\"e" + i + "\"/>");
            sets.Append("</t:trianglesets>");
            string emptySetModel = ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + sets.ToString() + "</mesh></object>",
                "<item objectid=\"1\"/>");
            byte[] emptySetPkg = MakePackage(emptySetModel);

            // 8 (verts+tris) + 10 (empty sets) = 18 parsed; 1 + 4 + 4 + 10 = 19 appended.
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxElements = 19 }.Read(new MemoryStream(emptySetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader { MaxElements = 18 }.Read(new MemoryStream(emptySetPkg), ReadOptions.Defaults, new DMesh3Builder()).code);
        }

        [Fact]
        public void Reader_BeamLatticeTransforms_SingularShearExtremeAndReflection_B4()
        {
            string BeamModel(string transform) => ModelXml(
                "<object id=\"1\" type=\"model\"><mesh>" + TetVertices +
                "<b:beamlattice radius=\"1\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.5\" r2=\"0.5\"/></b:beams></b:beamlattice>" +
                "</mesh></object>",
                "<item objectid=\"1\" transform=\"" + transform + "\"/>");

            // Singular projection and rank-2 must fail cleanly.
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(MakePackage(BeamModel("1 0 0 0 1 0 0 0 0 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(IOCode.FileParsingError, new ThreeMFReader().Read(new MemoryStream(MakePackage(BeamModel("1 2 3 4 5 6 7 8 9 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);

            // Reflection keeps exact radius without warning.
            var reflWarnings = new List<string>();
            var reflReader = new ThreeMFReader { ConvertToMillimeters = false };
            reflReader.warningEvent += (w, _) => reflWarnings.Add(w);
            Assert.Equal(IOCode.Ok, reflReader.Read(new MemoryStream(MakePackage(BeamModel("-1 0 0 0 1 0 0 0 1 0 0 0"))), ReadOptions.Defaults, new DMesh3Builder()).code);
            Assert.Equal(0.5, reflReader.Extensions.BeamLattices[0].Beams[0].R1);
            Assert.Empty(reflWarnings);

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
            var reader = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true, BeamLatticeRadialSegments = 8 };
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
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:trianglesets/></t:triangleset></t:trianglesets></mesh></object>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:triangleset name=\"b\" identifier=\"b\"/></t:triangleset></t:trianglesets></mesh></object>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beamlattice radius=\"1\"/></b:beams></b:beamlattice></mesh></object>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams/></b:beamlattice><b:beamlattice radius=\"1\"><b:beams/></b:beamlattice></mesh></object>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + "<b:beamlattice radius=\"1\"><b:beams><b:beams/></b:beams></b:beamlattice></mesh></object>")]
        [InlineData("<basematerials id=\"5\"><base name=\"a\" displaycolor=\"#FF0000\"/></basematerials><m:texture2dgroup id=\"5\" texid=\"1\"/>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:refrange startindex=\"0\" endindex=\"2147483647\"/></t:triangleset></t:trianglesets></mesh></object>")]
        [InlineData("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "<t:trianglesets><t:triangleset name=\"a\" identifier=\"a\"><t:refrange startindex=\"-1\" endindex=\"1\"/></t:triangleset></t:trianglesets></mesh></object>")]
        public void Reader_RejectsNestedExtensions_DuplicateResourceIds_AndExtremeRefRange_B6_NB7(string resources)
        {
            byte[] pkg = MakePackage(ModelXml(resources, "<item objectid=\"1\"/>"));
            IOReadResult r = new ThreeMFReader().Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, r.code);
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
        public void Reader_CumulativeMaxXmlBytes_AcrossParts_AndReuseAToPlainB()
        {
            string other = ModelXml("<object id=\"1\" type=\"model\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>", "");
            string root = ModelXml(
                "<basematerials id=\"1\"><base name=\"Red\" displaycolor=\"#aabbccdd\"/></basematerials>" +
                "<object id=\"1\" type=\"model\" pid=\"1\" pindex=\"0\"><mesh>" + TetVertices + TetTriangles + "</mesh></object>" +
                "<object id=\"2\" type=\"model\"><components><component xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\" p:path=\"/3D/other.model\" objectid=\"1\"/></components></object>",
                "<item objectid=\"2\"/>");
            byte[] pkg = MakePackage(root, new KeyValuePair<string, string>("3D/other.model", other));

            long totalXml = Encoding.UTF8.GetByteCount(RelsXml) + Encoding.UTF8.GetByteCount(root) + Encoding.UTF8.GetByteCount(other);
            Assert.Equal(IOCode.Ok, new ThreeMFReader { MaxXmlBytes = totalXml }.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder()).code);
            IOReadResult over = new ThreeMFReader { MaxXmlBytes = totalXml - 1 }.Read(new MemoryStream(pkg), ReadOptions.Defaults, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, over.code);
            Assert.Contains("MaxXmlBytes", over.message);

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
    }
}
