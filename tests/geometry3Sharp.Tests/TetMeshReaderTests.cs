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
    }
}
