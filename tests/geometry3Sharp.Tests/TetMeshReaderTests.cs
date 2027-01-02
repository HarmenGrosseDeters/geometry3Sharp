using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TetMeshReaderTests
    {
        public static TetMesh3 MakeSampleTetMesh(out TetMeshMarkers markers)
        {
            // Two positively oriented tetrahedra sharing face (1, 2, 3) plus outward boundary triangles.
            var mesh = new TetMesh3();
            mesh.Vertices.AddRange(new[] {
                new Vector3d(0.0, 0.0, 0.0),
                new Vector3d(1.0, 0.0, 0.0),
                new Vector3d(0.0, 1.0, 0.0),
                new Vector3d(0.0, 0.0, 1.0),
                new Vector3d(1.25, 1.25, 1.25),
            });
            mesh.Tets.Add(new Index4i(0, 1, 2, 3));
            mesh.Tets.Add(new Index4i(1, 3, 2, 4));
            mesh.BoundaryTriangles.AddRange(new[] {
                new Index3i(0, 2, 1),
                new Index3i(0, 1, 3),
                new Index3i(0, 3, 2),
                new Index3i(1, 2, 4),
                new Index3i(1, 4, 3),
                new Index3i(2, 3, 4),
            });

            markers = new TetMeshMarkers {
                TetRegion = new[] { 0, 1 },
                BoundaryMarker = new[] { 0, 0, 2, -1, 2, 3 }, // includes unmarked (-1 -> ref 0)
                NearestInputTriangle = new int[6],
                BoundaryDistance = new double[6],
                RegionCount = 2
            };
            return mesh;
        }

        [Theory]
        [InlineData(TetMeshWriter.Format.Medit)]
        [InlineData(TetMeshWriter.Format.Msh22)]
        [InlineData(TetMeshWriter.Format.Msh41)]
        [InlineData(TetMeshWriter.Format.Vtk)]
        public void RoundTrip_WithAndWithoutMarkers_PreservesGeometryAndRefs(TetMeshWriter.Format format)
        {
            TetMesh3 src = MakeSampleTetMesh(out TetMeshMarkers markers);

            foreach (bool withMarkers in new[] { true, false }) {
                var sw = new StringWriter();
                TetMeshWriter.Write(sw, src, withMarkers ? markers : null, format);
                string text = sw.ToString();

                TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), format);
                Assert.True(r.Ok, format + ": " + r.Status + " - " + r.Message);
                Assert.Equal(format, r.Format);
                Assert.Equal(src.Vertices.Count, r.Mesh.Vertices.Count);
                Assert.Equal(src.Tets.Count, r.Mesh.Tets.Count);
                Assert.Equal(src.BoundaryTriangles.Count, r.Mesh.BoundaryTriangles.Count);

                for (int i = 0; i < src.Vertices.Count; ++i) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(src.Vertices[i].x), BitConverter.DoubleToInt64Bits(r.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(src.Vertices[i].y), BitConverter.DoubleToInt64Bits(r.Mesh.Vertices[i].y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(src.Vertices[i].z), BitConverter.DoubleToInt64Bits(r.Mesh.Vertices[i].z));
                }

                // Compare tets and refs as sets (Gmsh 4.1 groups elements by entity block).
                var expectedTets = new Dictionary<Index4i, int>();
                for (int i = 0; i < src.Tets.Count; ++i)
                    expectedTets[src.Tets[i]] = withMarkers ? TetMeshWriter.Ref(markers.TetRegion[i]) : 0;
                Assert.Equal(expectedTets.Count, r.Mesh.Tets.Count);
                for (int i = 0; i < r.Mesh.Tets.Count; ++i) {
                    Assert.True(expectedTets.TryGetValue(r.Mesh.Tets[i], out int expRef));
                    Assert.Equal(expRef, r.TetRefs[i]);
                }

                var expectedTris = new Dictionary<Index3i, int>();
                for (int i = 0; i < src.BoundaryTriangles.Count; ++i)
                    expectedTris[src.BoundaryTriangles[i]] = withMarkers ? TetMeshWriter.Ref(markers.BoundaryMarker[i]) : 0;
                Assert.Equal(expectedTris.Count, r.Mesh.BoundaryTriangles.Count);
                for (int i = 0; i < r.Mesh.BoundaryTriangles.Count; ++i) {
                    Assert.True(expectedTris.TryGetValue(r.Mesh.BoundaryTriangles[i], out int expRef));
                    Assert.Equal(expRef, r.BoundaryRefs[i]);
                }
            }
        }

        [Fact]
        public void ReadFile_AutoDetectsMsh22AndMsh41AndExtensions()
        {
            TetMesh3 src = MakeSampleTetMesh(out TetMeshMarkers markers);
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string meshPath = Path.Combine(dir, "a.mesh");
                string msh22Path = Path.Combine(dir, "a22.msh");
                string msh41Path = Path.Combine(dir, "a41.msh");
                string vtkPath = Path.Combine(dir, "a.vtk");

                TetMeshWriter.Write(meshPath, src, markers, TetMeshWriter.Format.Medit);
                TetMeshWriter.Write(msh22Path, src, markers, TetMeshWriter.Format.Msh22);
                TetMeshWriter.Write(msh41Path, src, markers, TetMeshWriter.Format.Msh41);
                TetMeshWriter.Write(vtkPath, src, markers, TetMeshWriter.Format.Vtk);

                Assert.Equal(TetMeshWriter.Format.Medit, TetMeshReader.Read(meshPath).Format);
                Assert.Equal(TetMeshWriter.Format.Msh22, TetMeshReader.Read(msh22Path).Format);
                Assert.Equal(TetMeshWriter.Format.Msh41, TetMeshReader.Read(msh41Path).Format);
                Assert.Equal(TetMeshWriter.Format.Vtk, TetMeshReader.Read(vtkPath).Format);

                Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(Path.Combine(dir, "bad.obj")).Status);
                Assert.Equal(TetMeshReadStatus.IoError, TetMeshReader.Read(Path.Combine(dir, "missing.mesh")).Status);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void Msh22_SupportsNonContiguousNodeTagsAndIgnoresOtherElements()
        {
            string msh = string.Join("\n", new[] {
                "$MeshFormat", "2.2 0 8", "$EndMeshFormat",
                "$Nodes", "4",
                "10 0 0 0", "25 1 0 0", "99 0 1 0", "105 0 0 1",
                "$EndNodes",
                "$Elements", "3",
                "1 1 2 7 7 10 25",          // line element (ignored)
                "2 4 2 3 3 10 25 99 105",   // tet with physical tag 3
                "3 2 2 5 5 10 99 25",       // triangle with physical tag 5
                "$EndElements"
            });

            TetMeshReadResult r = TetMeshReader.Read(new StringReader(msh), TetMeshWriter.Format.Msh22);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Single(r.Mesh.Tets);
            Assert.Equal(new Index4i(0, 1, 2, 3), r.Mesh.Tets[0]);
            Assert.Equal(3, r.TetRefs[0]);
            Assert.Single(r.Mesh.BoundaryTriangles);
            Assert.Equal(5, r.BoundaryRefs[0]);
        }

        [Fact]
        public void InvalidInputs_ReturnStructuredErrors()
        {
            Assert.Equal(TetMeshReadStatus.BadHeader, TetMeshReader.Read(new StringReader("garbage"), TetMeshWriter.Format.Medit).Status);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 2\nVertices\n0\nEnd\n"), TetMeshWriter.Format.Medit).Status);
            Assert.Equal(TetMeshReadStatus.Truncated, TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 3\nVertices\n2\n0 0 0 0\n"), TetMeshWriter.Format.Medit).Status);
            Assert.Equal(TetMeshReadStatus.BadValue, TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 3\nVertices\n1\nNaN 0 0 0\nEnd\n"), TetMeshWriter.Format.Medit).Status);
            Assert.Equal(TetMeshReadStatus.TooLarge, TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 3\nVertices\n100\nEnd\n"), TetMeshWriter.Format.Medit, new TetMeshReadOptions { MaxVertices = 10 }).Status);
            Assert.Equal(TetMeshReadStatus.InvalidTopology, TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 3\nVertices\n4\n0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\nTetrahedra\n1\n1 1 3 4 0\nEnd\n"), TetMeshWriter.Format.Medit).Status);

            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(new StringReader("$MeshFormat\n2.2 1 8\n$EndMeshFormat\n"), TetMeshWriter.Format.Msh22).Status);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(new StringReader("$MeshFormat\n4.1 1 8\n$EndMeshFormat\n"), TetMeshWriter.Format.Msh41).Status);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(new StringReader("# vtk DataFile Version 3.0\nt\nBINARY\nDATASET UNSTRUCTURED_GRID\n"), TetMeshWriter.Format.Vtk).Status);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, TetMeshReader.Read(new StringReader("# vtk DataFile Version 3.0\nt\nASCII\nDATASET POLYDATA\n"), TetMeshWriter.Format.Vtk).Status);
        }

        [Fact]
        public void CultureIndependence_UsesInvariantDecimalParsing()
        {
            TetMesh3 src = MakeSampleTetMesh(out TetMeshMarkers markers);
            var sw = new StringWriter();
            TetMeshWriter.Write(sw, src, markers, TetMeshWriter.Format.Medit);
            string text = sw.ToString();

            CultureInfo prev = CultureInfo.CurrentCulture;
            try {
                CultureInfo.CurrentCulture = new CultureInfo("de-DE");
                TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), TetMeshWriter.Format.Medit);
                Assert.True(r.Ok, r.Message);
                Assert.Equal(1.25, r.Mesh.Vertices[4].x);
            } finally {
                CultureInfo.CurrentCulture = prev;
            }
        }

        public static string MakeMeshioStyleVtk42()
        {
            return string.Join("\n", new[] {
                "# vtk DataFile Version 4.2",
                "written by meshio v5.3.5",
                "ASCII",
                "DATASET UNSTRUCTURED_GRID",
                "POINTS 5 double",
                "0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0 1.25 1.25 1.25",
                "CELLS 3 14",
                "4", "0", "1", "2", "3",
                "4", "1", "3", "2", "4",
                "3", "0", "2", "1",
                "CELL_TYPES 3",
                "10 10 5",
                "CELL_DATA 3",
                "FIELD FieldData 2",
                "weights 1 3 double",
                "0.5 1.5 2.5",
                "ref 1 3 int",
                "11 22 7",
                ""
            });
        }

        public static string MakeVtk51OffsetsConnectivity()
        {
            return string.Join("\n", new[] {
                "# vtk DataFile Version 5.1",
                "written by meshio v5.3.5",
                "ASCII",
                "DATASET UNSTRUCTURED_GRID",
                "POINTS 5 double",
                "0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0 0.0 0.0 0.0 1.0 1.25 1.25 1.25",
                "CELLS 4 11",
                "OFFSETS vtktypeint64",
                "0", "4", "8", "11",
                "CONNECTIVITY vtktypeint64",
                "0", "1", "2", "3",
                "1", "3", "2", "4",
                "0", "2", "1",
                "CELL_TYPES 3",
                "10", "10", "5",
                "CELL_DATA 3",
                "FIELD FieldData 1",
                "gmsh:physical 1 3 vtktypeint32",
                "11 22 7",
                ""
            });
        }

        [Fact]
        public void Vtk_MeshioSingleLinePoints_ExceedingMaxLineLength_AndFieldRefs()
        {
            // Build a single POINTS line well over the default MaxLineLength (4096 chars).
            const int nPts = 260;
            var ptsSb = new StringBuilder();
            for (int i = 0; i < nPts; ++i) {
                if (i > 0) ptsSb.Append(' ');
                ptsSb.Append((i * 0.1234567890123456).ToString("G17", CultureInfo.InvariantCulture));
                ptsSb.Append(' ');
                ptsSb.Append((i % 7).ToString(CultureInfo.InvariantCulture));
                ptsSb.Append(' ');
                ptsSb.Append((i % 11).ToString(CultureInfo.InvariantCulture));
            }
            Assert.True(ptsSb.Length > 4096);

            string vtk = string.Join("\n", new[] {
                "# vtk DataFile Version 4.2",
                "single-line points test",
                "ASCII",
                "DATASET UNSTRUCTURED_GRID",
                "POINTS " + nPts + " double",
                ptsSb.ToString(),
                "CELLS 2 9",
                "4", "0", "1", "2", "3",
                "3", "0", "2", "1",
                "CELL_TYPES 2",
                "10 5",
                "CELL_DATA 2",
                "FIELD FieldData 2",
                "unused_scalar 1 2 float",
                "1.0 2.0",
                "ref 1 2 int",
                "11 7",
                ""
            });

            TetMeshReadResult r = TetMeshReader.Read(new StringReader(vtk), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(nPts, r.Mesh.Vertices.Count);
            Assert.Single(r.Mesh.Tets);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Single(r.Mesh.BoundaryTriangles);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }

        [Fact]
        public void Vtk_ParaViewWrappedPoints_UnevenTail_AndGmshCellEntityIds()
        {
            string vtk = string.Join("\n", new[] {
                "# vtk DataFile Version 2.0",
                "two_boxes, Created by Gmsh 5.0.0",
                "ASCII",
                "DATASET UNSTRUCTURED_GRID",
                "POINTS 4 double",
                "0 0 0 1 0 0 0 1 0",
                "0.0 0.0 1.0e+00",
                "CELLS 2 9",
                "4 0 1 2 3 3 0 2 1",
                "CELL_TYPES 2",
                "10 5",
                "CELL_DATA 2",
                "SCALARS CellEntityIds int 1",
                "LOOKUP_TABLE default",
                "11 7",
                ""
            });

            TetMeshReadResult r = TetMeshReader.Read(new StringReader(vtk), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Equal(1.0, r.Mesh.Vertices[3].z);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }

        [Fact]
        public void Vtk_Version51_OffsetsAndConnectivity_PreservesRefs()
        {
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(MakeVtk51OffsetsConnectivity()), TetMeshWriter.Format.Vtk);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(5, r.Mesh.Vertices.Count);
            Assert.Equal(2, r.Mesh.Tets.Count);
            Assert.Equal(new Index4i(0, 1, 2, 3), r.Mesh.Tets[0]);
            Assert.Equal(new Index4i(1, 3, 2, 4), r.Mesh.Tets[1]);
            Assert.Equal(new[] { 11, 22 }, r.TetRefs);
            Assert.Single(r.Mesh.BoundaryTriangles);
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }

        [Fact]
        public void Vtk_Malformed51AndCellData_ReturnStructuredErrors()
        {
            // Non-monotonic offsets
            string nonMono = MakeVtk51OffsetsConnectivity().Replace("0\n4\n8\n11", "0\n5\n4\n11");
            Assert.Equal(TetMeshReadStatus.BadValue, TetMeshReader.Read(new StringReader(nonMono), TetMeshWriter.Format.Vtk).Status);

            // Offsets do not span CONNECTIVITY
            string badSpan = MakeVtk51OffsetsConnectivity().Replace("0\n4\n8\n11", "0\n4\n8\n10");
            Assert.Equal(TetMeshReadStatus.BadValue, TetMeshReader.Read(new StringReader(badSpan), TetMeshWriter.Format.Vtk).Status);

            // Huge connectivity header rejected before allocation
            string hugeConn = MakeVtk51OffsetsConnectivity().Replace("CELLS 4 11", "CELLS 4 99999999");
            Assert.Equal(TetMeshReadStatus.TooLarge, TetMeshReader.Read(new StringReader(hugeConn), TetMeshWriter.Format.Vtk, new TetMeshReadOptions { MaxTets = 10, MaxBoundaryTriangles = 10 }).Status);

            // Huge legacy cell vertex count rejected cleanly
            string hugeCell = MakeMeshioStyleVtk42().Replace("CELLS 3 14\n4", "CELLS 3 14\n9999999");
            Assert.Equal(TetMeshReadStatus.BadValue, TetMeshReader.Read(new StringReader(hugeCell), TetMeshWriter.Format.Vtk).Status);

            // Truncated FIELD array
            string truncField = MakeMeshioStyleVtk42().Replace("11 22 7", "11 22");
            Assert.Equal(TetMeshReadStatus.Truncated, TetMeshReader.Read(new StringReader(truncField), TetMeshWriter.Format.Vtk).Status);
        }

        [Fact]
        public void Msh41_PhysicalNames_BoundingEntities_AndUnmarkedSaveAll()
        {
            string msh = string.Join("\n", new[] {
                "$MeshFormat", "4.1 0 8", "$EndMeshFormat",
                "$PhysicalNames", "2", "2 7 \"patch_a\"", "3 11 \"vol_a\"", "$EndPhysicalNames",
                "$Entities",
                "0 0 2 1",
                "1 -1e-07 -1e-07 -1e-07 1.0000001 1.0000001 1e-07 1 7 0",
                "2 -1e-07 -1e-07 -1e-07 1.0000001 1.0000001 1.0000001 0 0",
                "1 -1e-07 -1e-07 -1e-07 1.0000001 1.0000001 1.0000001 1 11 2 1 2",
                "$EndEntities",
                "$Nodes",
                "1 4 1 4",
                "3 1 0 4",
                "1", "2", "3", "4",
                "0 0 0", "1 0 0", "0 1 0", "0 0 1",
                "$EndNodes",
                "$Elements",
                "3 3 1 3",
                "2 1 2 1",
                "1 1 3 2",
                "2 2 2 1",
                "2 1 2 4",
                "3 1 4 1",
                "3 1 2 3 4",
                "$EndElements",
                ""
            });

            TetMeshReadResult r = TetMeshReader.Read(new StringReader(msh), TetMeshWriter.Format.Msh41);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Single(r.Mesh.Tets);
            Assert.Equal(new[] { 11 }, r.TetRefs);
            Assert.Equal(2, r.Mesh.BoundaryTriangles.Count);
            Assert.Equal(new[] { 7, 0 }, r.BoundaryRefs);
        }

        [Fact]
        public void Medit_LeadingWhitespaceAndOptionalSections_ParsedCleanly()
        {
            string medit = string.Join("\n", new[] {
                " MeshVersionFormatted 2",
                " Dimension",
                " 3",
                " Vertices",
                " 4",
                "  0  0  0  1",
                "  1  0  0  2",
                "  0  1  0  3",
                "  0  0  1  4",
                " Corners",
                " 1",
                " 1",
                " Edges",
                " 1",
                " 1 2 1",
                " Ridges",
                " 1",
                " 1",
                " Triangles",
                " 1",
                " 1 3 2 5",
                " Tetrahedra",
                " 1",
                " 1 2 3 4 9",
                " End",
                ""
            });

            TetMeshReadResult r = TetMeshReader.Read(new StringReader(medit), TetMeshWriter.Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Equal(new[] { 9 }, r.TetRefs);
            Assert.Equal(new[] { 5 }, r.BoundaryRefs);
        }

        [Theory]
        [InlineData(TetMeshWriter.Format.Medit, 0)]
        [InlineData(TetMeshWriter.Format.Msh22, 5)]
        [InlineData(TetMeshWriter.Format.Msh22, 12)]
        [InlineData(TetMeshWriter.Format.Msh22, 17)]
        [InlineData(TetMeshWriter.Format.Msh41, 5)]
        [InlineData(TetMeshWriter.Format.Msh41, 12)]
        [InlineData(TetMeshWriter.Format.Msh41, 17)]
        [InlineData(TetMeshWriter.Format.Vtk, 11)]
        [InlineData(TetMeshWriter.Format.Vtk, 12)]
        [InlineData(TetMeshWriter.Format.Vtk, 25)]
        [InlineData(TetMeshWriter.Format.Vtk, 29)]
        public void Hexahedra_ReturnUnsupportedFormat(TetMeshWriter.Format format, int elementType)
        {
            const string hexVerts8 = "0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n1 0 1\n1 1 1\n0 1 1\n";
            string text;
            switch (format) {
                case TetMeshWriter.Format.Medit:
                    text = "MeshVersionFormatted 2\nDimension 3\nVertices\n8\n" +
                        "0 0 0 0\n1 0 0 0\n1 1 0 0\n0 1 0 0\n0 0 1 0\n1 0 1 0\n1 1 1 0\n0 1 1 0\n" +
                        "Hexahedra\n1\n1 2 3 4 5 6 7 8 1\nEnd\n";
                    break;
                case TetMeshWriter.Format.Msh22:
                    text = "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n8\n" +
                        "1 0 0 0\n2 1 0 0\n3 1 1 0\n4 0 1 0\n5 0 0 1\n6 1 0 1\n7 1 1 1\n8 0 1 1\n" +
                        "$EndNodes\n$Elements\n1\n1 " + elementType + " 2 1 1 1 2 3 4 5 6 7 8\n$EndElements\n";
                    break;
                case TetMeshWriter.Format.Msh41:
                    text = "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 8 1 8\n3 1 0 8\n" +
                        "1\n2\n3\n4\n5\n6\n7\n8\n" + hexVerts8 +
                        "$EndNodes\n$Elements\n1 1 1 1\n3 1 " + elementType + " 1\n1 1 2 3 4 5 6 7 8\n$EndElements\n";
                    break;
                default:
                    text = "# vtk DataFile Version 4.2\nhex\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS 8 double\n" +
                        hexVerts8 + "CELLS 1 9\n8 0 1 2 3 4 5 6 7\nCELL_TYPES 1\n" + elementType + "\n";
                    break;
            }
            TetMeshReadResult r = TetMeshReader.Read(new StringReader(text), format);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, r.Status);
            Assert.Null(r.Mesh);
        }

        [Fact]
        public void RepeatedSections_CountedCumulativelyAcrossMeditAndGmsh()
        {
            // 1. Medit: repeated Tetrahedra, Triangles, and skipped Corners sections.
            string meditRepTets =
                "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n" +
                "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n" +
                "Tetrahedra\n2\n1 2 3 4 11\n1 2 3 4 12\n" +
                "Tetrahedra\n2\n1 2 3 4 13\n1 2 3 4 14\n" +
                "End\n";
            TetMeshReadResult mTetOver = TetMeshReader.Read(new StringReader(meditRepTets), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxTets = 3 });
            Assert.Equal(TetMeshReadStatus.TooLarge, mTetOver.Status);
            Assert.Null(mTetOver.Mesh);
            TetMeshReadResult mTetOk = TetMeshReader.Read(new StringReader(meditRepTets), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxTets = 4 });
            Assert.True(mTetOk.Ok, mTetOk.Message);
            Assert.Equal(4, mTetOk.Mesh.Tets.Count);
            Assert.Equal(new[] { 11, 12, 13, 14 }, mTetOk.TetRefs);

            string meditRepTris =
                "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n" +
                "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n" +
                "Triangles\n2\n1 2 3 5\n1 3 4 6\n" +
                "Triangles\n2\n2 3 4 7\n1 2 4 8\n" +
                "End\n";
            TetMeshReadResult mTriOver = TetMeshReader.Read(new StringReader(meditRepTris), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxBoundaryTriangles = 3 });
            Assert.Equal(TetMeshReadStatus.TooLarge, mTriOver.Status);
            Assert.Null(mTriOver.Mesh);
            TetMeshReadResult mTriOk = TetMeshReader.Read(new StringReader(meditRepTris), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxBoundaryTriangles = 4 });
            Assert.True(mTriOk.Ok, mTriOk.Message);
            Assert.Equal(4, mTriOk.Mesh.BoundaryTriangles.Count);
            Assert.Equal(new[] { 5, 6, 7, 8 }, mTriOk.BoundaryRefs);

            string meditRepSkipped =
                "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n" +
                "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n" +
                "Corners\n3\n1 2 3\n" +
                "Corners\n3\n1 2 3\n" +
                "End\n";
            TetMeshReadResult mSkipOver = TetMeshReader.Read(new StringReader(meditRepSkipped), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxVertices = 4, MaxTets = 4 });
            Assert.Equal(TetMeshReadStatus.TooLarge, mSkipOver.Status);
            TetMeshReadResult mSkipOk = TetMeshReader.Read(new StringReader(meditRepSkipped), TetMeshWriter.Format.Medit,
                new TetMeshReadOptions { MaxVertices = 6, MaxTets = 4 });
            Assert.True(mSkipOk.Ok, mSkipOk.Message);
            Assert.Equal(4, mSkipOk.Mesh.Vertices.Count);

            // 2. Gmsh 2.2: repeated $Nodes and repeated $Elements (tets and ignored point elements).
            string msh22RepNodes =
                "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n" +
                "$Nodes\n2\n1 0 0 0\n2 1 0 0\n$EndNodes\n" +
                "$Nodes\n2\n3 0 1 0\n4 0 0 1\n$EndNodes\n" +
                "$Elements\n1\n1 4 2 7 1 1 2 3 4\n$EndElements\n";
            TetMeshReadResult g22NodeOver = TetMeshReader.Read(new StringReader(msh22RepNodes), TetMeshWriter.Format.Msh22,
                new TetMeshReadOptions { MaxVertices = 3 });
            Assert.Equal(TetMeshReadStatus.TooLarge, g22NodeOver.Status);
            Assert.Null(g22NodeOver.Mesh);
            TetMeshReadResult g22NodeOk = TetMeshReader.Read(new StringReader(msh22RepNodes), TetMeshWriter.Format.Msh22,
                new TetMeshReadOptions { MaxVertices = 4 });
            Assert.True(g22NodeOk.Ok, g22NodeOk.Message);
            Assert.Equal(4, g22NodeOk.Mesh.Vertices.Count);
            Assert.Single(g22NodeOk.Mesh.Tets);
            Assert.Equal(new[] { 7 }, g22NodeOk.TetRefs);

            string msh22RepElems =
                "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n" +
                "$Nodes\n4\n1 0 0 0\n2 1 0 0\n3 0 1 0\n4 0 0 1\n$EndNodes\n" +
                "$Elements\n2\n1 4 2 10 1 1 2 3 4\n2 15 0 1\n$EndElements\n" +
                "$Elements\n2\n3 4 2 20 1 1 2 3 4\n4 15 0 2\n$EndElements\n";
            TetMeshReadResult g22ElemOver = TetMeshReader.Read(new StringReader(msh22RepElems), TetMeshWriter.Format.Msh22,
                new TetMeshReadOptions { MaxTets = 2, MaxBoundaryTriangles = 1 }); // maxElems = 3 < 4
            Assert.Equal(TetMeshReadStatus.TooLarge, g22ElemOver.Status);
            Assert.Null(g22ElemOver.Mesh);
            TetMeshReadResult g22ElemOk = TetMeshReader.Read(new StringReader(msh22RepElems), TetMeshWriter.Format.Msh22,
                new TetMeshReadOptions { MaxTets = 2, MaxBoundaryTriangles = 2 }); // maxElems = 4
            Assert.True(g22ElemOk.Ok, g22ElemOk.Message);
            Assert.Equal(2, g22ElemOk.Mesh.Tets.Count);
            Assert.Equal(new[] { 10, 20 }, g22ElemOk.TetRefs);

            // 3. Gmsh 4.1 and 4.2: repeated $Nodes and repeated $Elements (tets and ignored point elements).
            foreach (string ver in new[] { "4.1", "4.2" }) {
                string msh4RepNodes =
                    "$MeshFormat\n" + ver + " 0 8\n$EndMeshFormat\n" +
                    "$Nodes\n1 2 1 2\n3 1 0 2\n1\n2\n0 0 0\n1 0 0\n$EndNodes\n" +
                    "$Nodes\n1 2 3 4\n3 1 0 2\n3\n4\n0 1 0\n0 0 1\n$EndNodes\n" +
                    "$Elements\n1 1 1 1\n3 1 4 1\n1 1 2 3 4\n$EndElements\n";
                TetMeshReadResult g4NodeOver = TetMeshReader.Read(new StringReader(msh4RepNodes), TetMeshWriter.Format.Msh41,
                    new TetMeshReadOptions { MaxVertices = 3 });
                Assert.Equal(TetMeshReadStatus.TooLarge, g4NodeOver.Status);
                Assert.Null(g4NodeOver.Mesh);
                TetMeshReadResult g4NodeOk = TetMeshReader.Read(new StringReader(msh4RepNodes), TetMeshWriter.Format.Msh41,
                    new TetMeshReadOptions { MaxVertices = 4 });
                Assert.True(g4NodeOk.Ok, g4NodeOk.Message);
                Assert.Equal(4, g4NodeOk.Mesh.Vertices.Count);
                Assert.Single(g4NodeOk.Mesh.Tets);

                string msh4RepElems =
                    "$MeshFormat\n" + ver + " 0 8\n$EndMeshFormat\n" +
                    "$Nodes\n1 4 1 4\n3 1 0 4\n1\n2\n3\n4\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n$EndNodes\n" +
                    "$Elements\n2 2 1 2\n3 1 4 1\n1 1 2 3 4\n0 1 15 1\n2 1\n$EndElements\n" +
                    "$Elements\n2 2 3 4\n3 1 4 1\n3 1 2 3 4\n0 2 15 1\n4 2\n$EndElements\n";
                TetMeshReadResult g4ElemOver = TetMeshReader.Read(new StringReader(msh4RepElems), TetMeshWriter.Format.Msh41,
                    new TetMeshReadOptions { MaxTets = 2, MaxBoundaryTriangles = 1 }); // maxElems = 3 < 4
                Assert.Equal(TetMeshReadStatus.TooLarge, g4ElemOver.Status);
                Assert.Null(g4ElemOver.Mesh);
                TetMeshReadResult g4ElemOk = TetMeshReader.Read(new StringReader(msh4RepElems), TetMeshWriter.Format.Msh41,
                    new TetMeshReadOptions { MaxTets = 2, MaxBoundaryTriangles = 2 }); // maxElems = 4
                Assert.True(g4ElemOk.Ok, g4ElemOk.Message);
                Assert.Equal(2, g4ElemOk.Mesh.Tets.Count);
            }
        }

        [Fact]
        public void Medit_SkippedSections_ThreeRepeatedSectionsSumCumulatively()
        {
            const string header =
                "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n" +
                "0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\n";
            const string edges2 = "Edges\n2\n1 2 0\n2 3 0\n";
            var opts = new TetMeshReadOptions { MaxVertices = 4, MaxTets = 3 };

            string twoSections = header + edges2 + edges2 + "End\n";
            TetMeshReadResult ok = TetMeshReader.Read(new StringReader(twoSections), TetMeshWriter.Format.Medit, opts);
            Assert.Equal(TetMeshReadStatus.Ok, ok.Status);
            Assert.NotNull(ok.Mesh);
            Assert.Equal(4, ok.Mesh.Vertices.Count);

            string threeSections = header + edges2 + edges2 + edges2 + "End\n";
            TetMeshReadResult tooLarge = TetMeshReader.Read(new StringReader(threeSections), TetMeshWriter.Format.Medit, opts);
            Assert.Equal(TetMeshReadStatus.TooLarge, tooLarge.Status);
            Assert.Null(tooLarge.Mesh);
        }
    }
}
