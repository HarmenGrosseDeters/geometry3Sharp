using System;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;
using Format = gs.TetMeshWriter.Format;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// TetMeshReader says Ok only if it read every surface and volume element and the region tags of the file (#3898): anything else that it
    /// does not understand is an error, never a mesh with a part missing.
    /// </summary>
    public class TetMeshReaderLossTests
    {
        static TetMeshReadResult Read(string text, Format format)
        {
            return TetMeshReader.Read(new StringReader(text), format);
        }

        // A file with a tetrahedron on the nodes 1 to 4 and one more element of the given type on the first nodes.
        static string FileWith(Format format, int type, int nodes)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            int nv = Math.Max(nodes, 4);
            string[] p = Enumerable.Range(0, nv).Select(i => i < 4 ? (i == 1 ? 1 : 0) + " " + (i == 2 ? 1 : 0) + " " + (i == 3 ? 1 : 0)
                : string.Format(inv, "{0} {1} 2", i, i * i)).ToArray();
            string xyz = string.Join("\n", p) + "\n";
            string ids1 = string.Join(" ", Enumerable.Range(1, nodes)), ids0 = string.Join(" ", Enumerable.Range(0, nodes));
            string tags = string.Join("\n", Enumerable.Range(1, nv)) + "\n";
            switch (format) {
                case Format.Msh22:
                    return "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n" + nv + "\n" + string.Concat(p.Select((s, i) => (i + 1) + " " + s + "\n")) +
                        "$EndNodes\n$Elements\n2\n1 4 2 1 1 1 2 3 4\n2 " + type + " 2 1 1 " + ids1 + "\n$EndElements\n";
                case Format.Msh41:
                    return "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 " + nv + " 1 " + nv + "\n3 1 0 " + nv + "\n" + tags + xyz +
                        "$EndNodes\n$Elements\n2 2 1 2\n3 1 4 1\n1 1 2 3 4\n3 1 " + type + " 1\n2 " + ids1 + "\n$EndElements\n";
                default:
                    return "# vtk DataFile Version 3.0\nt\nASCII\nDATASET UNSTRUCTURED_GRID\nPOINTS " + nv + " double\n" + xyz +
                        "CELLS 2 " + (nodes + 6) + "\n4 0 1 2 3\n" + nodes + " " + ids0 + "\nCELL_TYPES 2\n10\n" + type + "\n";
            }
        }

        [Theory]
        // quadrilateral, prism, pyramid, 6-node triangle, 10-node tetrahedron, 15-node prism, 20-node tetrahedron, a type that does not exist
        [InlineData(Format.Msh22, 3, 4)] [InlineData(Format.Msh22, 6, 6)] [InlineData(Format.Msh22, 7, 5)] [InlineData(Format.Msh22, 9, 6)]
        [InlineData(Format.Msh22, 11, 10)] [InlineData(Format.Msh22, 18, 15)] [InlineData(Format.Msh22, 29, 20)] [InlineData(Format.Msh22, 999, 4)]
        [InlineData(Format.Msh41, 3, 4)] [InlineData(Format.Msh41, 6, 6)] [InlineData(Format.Msh41, 7, 5)] [InlineData(Format.Msh41, 9, 6)]
        [InlineData(Format.Msh41, 11, 10)] [InlineData(Format.Msh41, 18, 15)] [InlineData(Format.Msh41, 29, 20)] [InlineData(Format.Msh41, 999, 4)]
        // triangle strip, polygon, pixel, quad, wedge, pyramid, quadratic triangle, quadratic tetrahedron, polyhedron, Lagrange tetrahedron
        [InlineData(Format.Vtk, 6, 4)] [InlineData(Format.Vtk, 7, 5)] [InlineData(Format.Vtk, 8, 4)] [InlineData(Format.Vtk, 9, 4)]
        [InlineData(Format.Vtk, 13, 6)] [InlineData(Format.Vtk, 14, 5)] [InlineData(Format.Vtk, 22, 6)] [InlineData(Format.Vtk, 24, 10)]
        [InlineData(Format.Vtk, 42, 8)] [InlineData(Format.Vtk, 71, 10)]
        public void OtherSurfaceOrVolumeElement_IsRefused(Format format, int type, int nodes)
        {
            TetMeshReadResult r = Read(FileWith(format, type, nodes), format);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, r.Status);
            Assert.Null(r.Mesh);
            Assert.Contains(type.ToString(System.Globalization.CultureInfo.InvariantCulture), r.Message);
        }

        [Theory]
        [InlineData(Format.Msh22, 15, 1)] [InlineData(Format.Msh22, 1, 2)] [InlineData(Format.Msh22, 8, 3)] [InlineData(Format.Msh22, 26, 4)]
        [InlineData(Format.Msh22, 27, 5)] [InlineData(Format.Msh22, 28, 6)] [InlineData(Format.Msh22, 62, 7)] [InlineData(Format.Msh22, 63, 8)]
        [InlineData(Format.Msh22, 64, 9)] [InlineData(Format.Msh22, 65, 10)] [InlineData(Format.Msh22, 66, 11)]
        [InlineData(Format.Msh41, 15, 1)] [InlineData(Format.Msh41, 1, 2)] [InlineData(Format.Msh41, 8, 3)]
        [InlineData(Format.Vtk, 0, 0)] [InlineData(Format.Vtk, 75, 4)] [InlineData(Format.Vtk, 1, 1)] [InlineData(Format.Vtk, 2, 3)] [InlineData(Format.Vtk, 3, 2)] [InlineData(Format.Vtk, 4, 3)]
        [InlineData(Format.Vtk, 21, 3)] [InlineData(Format.Vtk, 35, 4)] [InlineData(Format.Vtk, 68, 4)]
        public void PointsAndLines_AreLeftOut(Format format, int type, int nodes)
        {
            TetMeshReadResult r = Read(FileWith(format, type, nodes), format);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { new Index4i(0, 1, 2, 3) }, r.Mesh.Tets.ToArray());
            Assert.Empty(r.Mesh.BoundaryTriangles);
        }

        // ------------------------------------------------------------------ Medit

        const string MeditTet = "MeshVersionFormatted 2\nDimension 3\nVertices\n4\n0 0 0 0\n1 0 0 0\n0 1 0 0\n0 0 1 0\nTetrahedra\n1\n1 2 3 4 9\n";

        [Theory]
        [InlineData("Quadrilaterals", "1 2 3 4 0")]
        [InlineData("Prisms", "1 2 3 4 5 6 0")]
        [InlineData("Pyramids", "1 2 3 4 5 0")]
        [InlineData("Hexahedra", "1 2 3 4 5 6 7 8 0")]
        [InlineData("Hexaedra", "1 2 3 4 5 6 7 8 0")]
        [InlineData("QuadrilateralsQ2", "1 2 3 4 5 6 7 8 9 0")]
        [InlineData("TetrahedraP2", "1 2 3 4 5 6 7 8 9 10 0")]
        [InlineData("TetrahedraP3", "1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 0")]
        [InlineData("TrianglesP2", "1 2 3 4 5 6 0")]
        public void Medit_OtherElements_AreRefused_UnlessThereAreNone(string keyword, string element)
        {
            TetMeshReadResult r = Read(MeditTet + keyword + "\n1\n" + element + "\nEnd\n", Format.Medit);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, r.Status);
            Assert.Contains(keyword, r.Message);
            r = Read(MeditTet + keyword + "\n0\nEnd\n", Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 9 }, r.TetRefs);
        }

        [Theory]
        [InlineData("Normals\n1\n0 0 -1\nNormalAtVertices\n1\n2 1\n")]
        [InlineData("Tangents\n1\n0 0 -1\nTangentAtVertices\n1\n2 1\nTangentAtEdges\n1\n1 1 1\n")]
        [InlineData("NormalAtTriangleVertices\n1\n1 1 1\nNormalAtQuadrilateralVertices\n0\n")]
        [InlineData("Edges\n1\n1 2 0\nEdgesP2\n1\n1 2 3 0\nCorners\n0\nRidges 1\n1\nRequiredEdges\n1\n1\n")]
        // several entries on a line, or one entry on two lines
        [InlineData("Corners\n4\n1 2 3 4\n")]
        [InlineData("RequiredVertices\n4\n1 2\n3 4\nEdges\n2\n1 2 0 2 3 0\n")]
        [InlineData("Normals\n1\n0 0\n-1\nTangents\n1\nnan 0 0\n")]
        [InlineData("RequiredVertices\n1\n1\nRequiredTetrahedra\n1\n1\nRequiredTriangles\n1\n1\nRequiredQuadrilaterals\n0\n")]
        public void Medit_SectionsWithoutElements_AreSkipped(string sections)
        {
            TetMeshReadResult r = Read(MeditTet.Replace("Tetrahedra", sections + "Tetrahedra") + "End\n", Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { new Index4i(0, 1, 2, 3) }, r.Mesh.Tets.ToArray());
            Assert.Equal(new[] { 9 }, r.TetRefs);
        }

        [Theory]
        [InlineData("Corners\n3\n1 2\n")]
        [InlineData("RequiredTriangles\n2\n1\n")]
        [InlineData("Edges\n2\n1 2 0\n")]
        [InlineData("NormalAtVertices\n2\n1 1\n2\n")]
        [InlineData("Normals\n2\n0 0 1\n0 0\n")]
        [InlineData("EdgesP2\n2\n1 2 3 0\n")]
        [InlineData("EdgesP3\n1\n1 2 3\n")]
        public void Medit_SkippedSectionShorterThanItsCount_IsTruncated(string section)
        {
            Assert.Equal(TetMeshReadStatus.Truncated, Read(MeditTet.Replace("Tetrahedra", section + "Tetrahedra") + "End\n", Format.Medit).Status);
            Assert.Equal(TetMeshReadStatus.Truncated, Read(MeditTet + section, Format.Medit).Status);
        }

        // Medit separates by blanks as well as by line ends, but the reader takes a keyword at the start of a line only: it must not pass one over.
        [Theory]
        [InlineData("Corners\n1\n1 Tetrahedra\n1\n1 2 3 4 9\n")]
        [InlineData("Corners\n8\n1 Tetrahedra\n1\n1 2 3 4 9\n")]
        [InlineData("Corners\n1\n1\n1 2 3 4 9\n")]
        [InlineData("Corners\n1\n1 2\n")]
        [InlineData("NormalAtVertices\n1\n1 1 1\n")]
        [InlineData("Normals\n1\n0 0 1 1\n")]
        [InlineData("Edges\n1\n1 2 0 1\n")]
        [InlineData("EdgesP2\n1\n1 2 3 0 1\n")]
        [InlineData("EdgesP3\n0\n1\n")]
        public void Medit_SkippedSectionWithMoreThanItsCount_IsAnError(string section)
        {
            Assert.Equal(TetMeshReadStatus.BadValue, Read(MeditTet + section + "End\n", Format.Medit).Status);
        }

        // The reader takes one entry per line: a second one on the same line must not vanish.
        [Theory]
        [InlineData("0 0 0 0\n1 0 0 0\n", "0 0 0 0 1 0 0 0\n")]
        [InlineData("0 0 0 0\n", "0 0 0 0 1\n")]
        [InlineData("1\n1 2 3 4 9\n", "1\n1 2 3 4 9 1 2 3 4 9\n")]
        [InlineData("1\n1 2 3 4 9\n", "1\n1 2 3 4 9\nTriangles\n1\n1 3 2 5 1 2 4 5\n")]
        public void Medit_SecondEntryOnALine_IsAnError(string from, string to)
        {
            Assert.Equal(TetMeshReadStatus.BadValue, Read(MeditTet.Replace(from, to) + "End\n", Format.Medit).Status);
        }

        // Medit report (Frey, INRIA RT-0253) 7.2.1: blanks, line ends and tabs separate the items, a comment runs from # to the end of the line.
        [Theory]
        [InlineData("Vertices 4\n")]
        [InlineData("Vertices\t4 # corners\n")]
        [InlineData("Vertices # corners\n4\n")]
        [InlineData("Vertices\n4 # number of vertices\n")]
        [InlineData("Vertices\n4#vertices\n# x y z ref\n")]
        public void Medit_CountOnTheKeywordLine_AndComments(string vertices)
        {
            string text = MeditTet.Replace("Vertices\n4\n", vertices).Replace("0 1 0 0\n", "0 1 0 0 # third\n").Replace("Tetrahedra\n1\n", "Tetrahedra 1\n") + "End\n";
            TetMeshReadResult r = Read(text, Format.Medit);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(4, r.Mesh.Vertices.Count);
            Assert.Equal(new Vector3d(0, 1, 0), r.Mesh.Vertices[2]);
            Assert.Equal(new[] { 9 }, r.TetRefs);
        }

        [Theory]
        [InlineData("Vertices 4 0\n", TetMeshReadStatus.BadValue)]
        [InlineData("Vertices x\n", TetMeshReadStatus.BadValue)]
        [InlineData("Vertices -1\n", TetMeshReadStatus.BadValue)]
        [InlineData("Vertices 2000000000\n", TetMeshReadStatus.TooLarge)]
        public void Medit_BadCountOnTheKeywordLine_IsAnError(string vertices, TetMeshReadStatus status)
        {
            Assert.Equal(status, Read(MeditTet.Replace("Vertices\n4\n", vertices) + "End\n", Format.Medit).Status);
        }

        // ------------------------------------------------------------------ Gmsh

        // Two volumes of one mesh in 3 partitions. The element blocks name the entities 11 to 13 of $PartitionedEntities, not 1 and 2.
        public static string MakePartitionedMsh41()
        {
            return "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n" +
                "$Entities\n1 0 1 2\n1 0 0 0 0\n1 0 0 0 1 1 0 1 7 0\n1 0 0 0 1 1 1 1 5 1 1\n2 0 0 0 1 1 1 1 6 0\n$EndEntities\n" +
                "$PartitionedEntities\n3\n1\n21 2\n1 0 1 3\n" +
                "31 0 1 2 1 2 0 0 0 0\n" +                       // a point: position instead of a box
                "11 2 1 1 1 0 0 0 1 1 0 2 8 9 0\n" +             // a surface with two physical tags of its own
                "11 3 1 1 1 0 0 0 1 1 1 1 5 1 11\n" +
                "12 3 2 2 2 3 0 0 0 1 1 1 1 6 2 11 -11\n" +      // in two partitions
                "13 3 2 1 3 0 0 0 1 1 1 0 0\n" +                 // no physical tag of its own: that of volume 2
                "$EndPartitionedEntities\n" +
                "$Nodes\n1 6 1 6\n3 11 0 6\n1\n2\n3\n4\n5\n6\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n1 1 1\n2 2 2\n$EndNodes\n" +
                "$Elements\n4 4 1 4\n2 11 2 1\n1 1 3 2\n3 11 4 1\n2 1 2 3 4\n3 12 4 1\n3 2 3 4 5\n3 13 4 1\n4 3 4 5 6\n$EndElements\n";
        }

        [Fact]
        public void Msh41_PartitionedMesh_KeepsThePhysicalTags()
        {
            TetMeshReadResult r = Read(MakePartitionedMsh41(), Format.Msh41);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 5, 6, 6 }, r.TetRefs);
            Assert.Equal(new[] { 8 }, r.BoundaryRefs);
            Assert.Equal(3, r.Mesh.Tets.Count);
        }

        // The parts have numbers of their own, which can be those of other volumes: part 1 is of volume 2 here, and part 2 of volume 1.
        // The surface between two parts has a volume as its parent, whose physical tag is not a tag of the surface.
        [Fact]
        public void Msh41_PartsWithTheNumbersOfOtherVolumes_TakeTheTagOfTheirOwnParent()
        {
            string text = MakePartitionedMsh41();
            int a = text.IndexOf("$PartitionedEntities", StringComparison.Ordinal), b = text.IndexOf("$Nodes", StringComparison.Ordinal);
            const string box = " 0 0 0 1 1 1 0 0\n";
            text = text.Substring(0, a) + "$PartitionedEntities\n2\n0\n0 0 1 3\n1 3 1 2 1 2" + box + "1 3 2 1 1" + box + "2 3 1 1 2" + box + "3 3 1 1 2" + box +
                "$EndPartitionedEntities\n" + text.Substring(b).Replace("\n2 11 2 1\n", "\n2 1 2 1\n").Replace("\n3 11 4 1\n", "\n3 1 4 1\n")
                .Replace("\n3 12 4 1\n", "\n3 2 4 1\n").Replace("\n3 13 4 1\n", "\n3 3 4 1\n");
            TetMeshReadResult r = Read(text, Format.Msh41);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 6, 5, 5 }, r.TetRefs);
            Assert.Equal(new[] { 0 }, r.BoundaryRefs);
            r = Read(text.Replace("1 3 1 2 1 2" + box, "1 2 1 2 1 2" + box), Format.Msh41); // now a part of surface 1
            Assert.Equal(new[] { 7 }, r.BoundaryRefs);
        }

        // The elements take their tags from the entities, so these must be known by then.
        [Fact]
        public void Msh41_EntitiesTwiceOrTooLate_AreAnError()
        {
            string text = MakePartitionedMsh41();
            int e = text.IndexOf("$Entities", StringComparison.Ordinal), p = text.IndexOf("$PartitionedEntities", StringComparison.Ordinal), n = text.IndexOf("$Nodes", StringComparison.Ordinal);
            string head = text.Substring(0, e), entities = text.Substring(e, p - e), parts = text.Substring(p, n - p), rest = text.Substring(n);
            foreach (string wrong in new[] { parts + entities + rest, parts + rest + entities, entities + rest + parts, rest + entities, entities + entities + rest, entities + parts + parts + rest })
                Assert.Equal(TetMeshReadStatus.BadHeader, Read(head + wrong, Format.Msh41).Status);
            Assert.True(Read(head + rest, Format.Msh41).Ok); // without entities there are no tags to lose
        }

        [Theory]
        [InlineData("$Nodes\n1 4 1 4\n", "$Nodes\n1 5 1 5\n")]
        [InlineData("$Elements\n2 2 1 2\n", "$Elements\n2 3 1 3\n")]
        [InlineData("$Elements\n2 2 1 2\n", "$Elements\n2 1 1 1\n")]
        public void Msh41_TotalsThatDoNotMatchTheBlocks_AreAnError(string from, string to)
        {
            string text = FileWith(Format.Msh41, 1, 2);
            Assert.True(Read(text, Format.Msh41).Ok);
            Assert.Contains(from, text);
            Assert.Equal(TetMeshReadStatus.BadHeader, Read(text.Replace(from, to), Format.Msh41).Status);
        }

        [Fact]
        public void Msh41_BlocksOfOtherElements_MayBeEmpty_AndTheDimensionMustFit()
        {
            string text = FileWith(Format.Msh41, 1, 2);
            Assert.True(Read(text.Replace("$Elements\n2 2 1 2\n", "$Elements\n3 2 1 2\n3 1 5 0\n"), Format.Msh41).Ok);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, Read(text.Replace("\n3 1 4 1\n", "\n2 1 4 1\n"), Format.Msh41).Status);
        }

        // Gmsh writes 2.2 elements once for every physical group of their entity.
        [Fact]
        public void Msh22_ElementInSeveralGroups_IsReadOnce_WithTheFirstTag()
        {
            const string one = "$Elements\n2\n1 4 2 1 1 1 2 3 4\n2 2 2 1 1 1 2 3\n";
            Assert.Contains(one, FileWith(Format.Msh22, 2, 3));
            string text = FileWith(Format.Msh22, 2, 3).Replace(one, "$Elements\n7\n1 4 2 5 1 1 2 3 4\n2 4 2 6 1 1 2 3 4\n3 4 2 7 1 1 2 3 4\n" +
                "4 2 2 8 1 1 2 3\n5 2 2 9 1 1 2 3\n6 2 2 10 2 1 2 3\n7 2 2 9 2 1 2 4\n");
            TetMeshReadResult r = Read(text, Format.Msh22);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Equal(new[] { 5 }, r.TetRefs);
            Assert.Equal(new[] { 8, 10, 9 }, r.BoundaryRefs); // another entity or another node is another element
            // the same group twice is not what Gmsh writes for groups: both stay
            r = Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 8 1 1 2 3\n"), Format.Msh22);
            Assert.Equal(new[] { 8, 8, 10, 9 }, r.BoundaryRefs);
            // without tags the fourth number is a node
            r = Read(FileWith(Format.Msh22, 2, 3).Replace(one, "$Elements\n3\n1 4 0 1 2 3 4\n2 2 0 1 2 3\n3 2 0 4 2 3\n"), Format.Msh22);
            Assert.Equal(new[] { new Index3i(0, 1, 2), new Index3i(3, 1, 2) }, r.Mesh.BoundaryTriangles.ToArray());
            // one tag alone does not say that the elements belong to one entity, and a longer line is not a copy
            r = Read(FileWith(Format.Msh22, 2, 3).Replace(one, "$Elements\n3\n1 4 1 5 1 2 3 4\n2 2 1 8 1 2 3\n3 2 1 9 1 2 3\n"), Format.Msh22);
            Assert.Equal(new[] { 8, 9 }, r.BoundaryRefs);
            r = Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 9 1 1 2 3 4\n"), Format.Msh22);
            Assert.Equal(new[] { 8, 9, 10, 9 }, r.BoundaryRefs);
            Assert.Equal(TetMeshReadStatus.BadValue, Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 9 1 1 2\n"), Format.Msh22).Status);
            // the node 2 is not the type 2, and another type on the same nodes is another element
            r = Read(text.Replace("4 2 2 8 1 1 2 3\n5 2 2 9 1 1 2 3\n", "4 2 2 8 1 2 3 4\n5 2 2 -9 1 1 3 4\n"), Format.Msh22);
            Assert.Equal(new[] { 8, -9, 10, 9 }, r.BoundaryRefs);
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, Read(text.Replace("2 4 2 6 1", "2 3 2 6 1"), Format.Msh22).Status);
            // for a negative group the nodes come in another order; a tag that is no number is an error in a copy too
            r = Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 -9 1 3 2 1\n"), Format.Msh22);
            Assert.Equal(new[] { 8, 10, 9 }, r.BoundaryRefs);
            Assert.Equal(new Index3i(0, 1, 2), r.Mesh.BoundaryTriangles[0]);
            r = Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 9 1 3 2 1\n"), Format.Msh22); // both positive: the other side of a surface
            Assert.Equal(new[] { 8, 9, 10, 9 }, r.BoundaryRefs);
            // a node twice is an error, not a copy
            Assert.Equal(TetMeshReadStatus.InvalidTopology, Read(text.Replace("5 2 2 9 1 1 2 3\n", "5 2 2 -9 1 1 1 2\n"), Format.Msh22).Status);
            Assert.Equal(TetMeshReadStatus.InvalidTopology, Read(text.Replace("2 4 2 6 1 1 2 3 4\n", "2 4 2 -6 1 1 1 2 3\n"), Format.Msh22).Status);
            Assert.Equal(TetMeshReadStatus.BadValue, Read(text.Replace("5 2 2 9 1", "5 2 2 x 1"), Format.Msh22).Status);
        }

        [Theory]
        [InlineData("3\n1\n21 2\n1 0 1 3\n", "3\n1\n1 0 1 3\n")]                 // the ghost entity is missing
        [InlineData("1 0 1 3\n31", "1 0 -1 3\n31")]
        [InlineData("11 3 1 1 1 0", "11 3 1 5 1 0")]                             // more partitions than numbers on the line
        [InlineData("0 0 0 1 1 1 1 5 1 11\n", "0 0 0 1 1 1 1 x 1 11\n")]
        [InlineData("1 6 2 11 -11\n", "1 6 3 11 -11\n")]                         // the bounding entities do not match their count
        [InlineData("$EndPartitionedEntities", "$EndEntities")]
        public void Msh41_BrokenPartitionedEntities_AreAnError(string from, string to)
        {
            string text = MakePartitionedMsh41().Replace(from, to);
            Assert.NotEqual(MakePartitionedMsh41(), text);
            TetMeshReadResult r = Read(text, Format.Msh41);
            Assert.False(r.Ok);
            Assert.NotEqual("", r.Message);
        }

        [Fact]
        public void Msh41_HugePartitionedEntityCount_IsTooLarge()
        {
            string text = MakePartitionedMsh41().Replace("1 0 1 3\n31", "1 0 2000000000 3\n31");
            Assert.Equal(TetMeshReadStatus.TooLarge, Read(text, Format.Msh41).Status);
            text = MakePartitionedMsh41().Replace("3\n1\n21 2\n", "3\n2000000000\n21 2\n");
            Assert.Equal(TetMeshReadStatus.TooLarge, Read(text, Format.Msh41).Status);
        }

        [Theory]
        [InlineData("4 0 8")]
        [InlineData("4.0 0 8")]
        [InlineData("4.3 0 8")]
        [InlineData("5.0 0 8")]
        public void Msh_OtherVersions_AreUnsupported(string version)
        {
            string text = "$MeshFormat\n" + version + "\n$EndMeshFormat\n$Nodes\n1 1\n1 3 0 1\n1 0 0 0\n$EndNodes\n$Elements\n0 0\n$EndElements\n";
            Assert.Equal(TetMeshReadStatus.UnsupportedFormat, Read(text, Format.Msh41).Status);
        }

        // Gmsh 5 writes 4.2 unless told otherwise. Its revision adds sections, which are skipped like any other.
        [Fact]
        public void Msh42_IsReadLike41()
        {
            string text = FileWith(Format.Msh41, 1, 2).Replace("4.1 0 8", "4.2 0 8").Replace("$Nodes\n", "$SomeNewSection\n1 2 3\n$EndSomeNewSection\n$Nodes\n");
            TetMeshReadResult r = Read(text, Format.Msh41);
            Assert.True(r.Ok, r.Status + ": " + r.Message);
            Assert.Single(r.Mesh.Tets);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(500)]
        public void Msh_CommentsOfAnyLengthAheadOfTheHeader_VersionIsDetected(int lines)
        {
            string comments = "$Comments\n" + string.Concat(Enumerable.Range(0, lines).Select(i => "line " + i + "\n")) + "$EndComments\n";
            foreach (Format format in new[] { Format.Msh22, Format.Msh41 }) {
                string path = Path.Combine(Path.GetTempPath(), "tetreader_" + Guid.NewGuid().ToString("N") + ".msh");
                try {
                    File.WriteAllText(path, comments + FileWith(format, 1, 2));
                    TetMeshReadResult r = TetMeshReader.Read(path);
                    Assert.True(r.Ok, r.Status + ": " + r.Message);
                    Assert.Equal(format, r.Format);
                    Assert.Single(r.Mesh.Tets);
                } finally {
                    File.Delete(path);
                }
            }
        }

        // ------------------------------------------------------------------ VTK

        const string VtkHead = "# vtk DataFile Version 4.2\nt\nASCII\nDATASET UNSTRUCTURED_GRID\n";
        const string VtkPoints = "POINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n";
        const string VtkCells = "CELLS 2 9\n4 0 1 2 3\n3 0 2 1\nCELL_TYPES 2\n10\n5\n";
        const string VtkRefs = "SCALARS ref int 1\nLOOKUP_TABLE default\n11 7\n";

        static void HasRefs(string text)
        {
            foreach (string t in new[] { text, text.Replace("\n", "\r\n") }) {
                TetMeshReadResult r = Read(t, Format.Vtk);
                Assert.True(r.Ok, r.Status + ": " + r.Message);
                Assert.Equal(new[] { new Index4i(0, 1, 2, 3) }, r.Mesh.Tets.ToArray());
                Assert.Equal(new[] { 11 }, r.TetRefs);
                Assert.Equal(new[] { 7 }, r.BoundaryRefs);
            }
        }

        // The format puts no order on the two attribute sections; meshio writes POINT_DATA first.
        [Fact]
        public void Vtk_PointDataAheadOfCellData_RefsAreRead()
        {
            const string pointData = "POINT_DATA 4\nSCALARS temperature double 1\nLOOKUP_TABLE default\n1 2 3 4\nFIELD FieldData 1\nref 1 4 int\n1 2 3 4\n";
            HasRefs(VtkHead + VtkPoints + VtkCells + pointData + "CELL_DATA 2\n" + VtkRefs);
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\n" + VtkRefs + pointData);
            // refs of the points are not refs of the cells, also with as many points as cells
            string cells = VtkCells.Replace("CELLS 2 9\n", "CELLS 4 13\n1 0\n1 1\n").Replace("CELL_TYPES 2\n", "CELL_TYPES 4\n1\n1\n");
            foreach (string text in new[] { VtkCells + pointData, cells + "POINT_DATA 4\nSCALARS ref int 1\nLOOKUP_TABLE default\n1 2 3 4\n",
                cells + "POINT_DATA 4\nFIELD f 1\nref 1 4 int\n1 2 3 4\n" }) {
                TetMeshReadResult r = Read(VtkHead + VtkPoints + text, Format.Vtk);
                Assert.True(r.Ok, r.Message);
                Assert.Equal(new[] { 0 }, r.TetRefs);
            }
        }

        [Theory]
        [InlineData("POINT_DATA 3\nSCALARS t double 1\nLOOKUP_TABLE default\n1 2 3\n", TetMeshReadStatus.BadHeader)]
        [InlineData("POINT_DATA 4\nSURPRISE\n", TetMeshReadStatus.BadHeader)]
        [InlineData("POINT_DATA 4\nVECTORS v double\n1 2 3 4 5 6\nCELL_DATA 2\n" + VtkRefs, TetMeshReadStatus.BadValue)] // values missing
        [InlineData("CELL_DATA 2\nFIELD f 1\nq 5 2 double\n1 2\n" + VtkRefs, TetMeshReadStatus.BadValue)]
        [InlineData("CELL_DATA 2\nCOLOR_SCALARS c 3\n1 0 0\n" + VtkRefs, TetMeshReadStatus.BadValue)]
        [InlineData("POINT_DATA 4\nSCALARS t double 1\nLOOKUP_TABLE default\n1 2 3", TetMeshReadStatus.Truncated)]
        [InlineData("CELL_DATA 3\n", TetMeshReadStatus.BadHeader)]
        [InlineData(VtkPoints, TetMeshReadStatus.BadHeader)]
        [InlineData("CELLS 1 5\n4 0 1 2 3\n", TetMeshReadStatus.BadHeader)]
        [InlineData("CELL_TYPES 2\n10\n5\n", TetMeshReadStatus.BadHeader)]
        [InlineData("METADATA\nCOMPONENT_NAMES\nx", TetMeshReadStatus.BadHeader)]
        public void Vtk_BrokenOrRepeatedSection_IsAnError(string section, TetMeshReadStatus status)
        {
            Assert.Equal(status, Read(VtkHead + VtkPoints + VtkCells + section, Format.Vtk).Status);
            foreach (string size in new[] { "CELLS 2 8", "CELLS 2 10" })
                Assert.False(Read(VtkHead + VtkPoints + VtkCells.Replace("CELLS 2 9", size), Format.Vtk).Ok);
        }

        // An empty line ends METADATA; without it the sections behind it would be taken for a part of it.
        [Fact]
        public void Vtk_MetadataWithoutItsEmptyLine_IsAnError()
        {
            const string metadata = "METADATA\nINFORMATION 0\n";
            string text = VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nSCALARS q int 1\nLOOKUP_TABLE default\n1 2\n" + metadata;
            foreach (string next in new[] { "", "FIELD f 0\n", "VECTORS v int\n1 2 3 4 5 6\n", "GLOBAL_IDS g int\n1 2\n", "EDGE_FLAGS e int\n1 2\n" }) {
                Assert.Equal(TetMeshReadStatus.BadHeader, Read(text + next + VtkRefs, Format.Vtk).Status);
                HasRefs(text + " \t\n" + next + VtkRefs); // blanks count as empty
            }
            Assert.Equal(TetMeshReadStatus.BadHeader, Read(text + "FIELD f 1\nref 1 2 int\n11 7\n", Format.Vtk).Status);
            Assert.Equal(TetMeshReadStatus.BadHeader, Read(VtkHead + VtkPoints + metadata + VtkCells, Format.Vtk).Status);
        }

        [Fact]
        public void Vtk_FirstRefsWithOneValuePerCell_AreRead()
        {
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nSCALARS ref int 2\nLOOKUP_TABLE default\n1 2 3 4\n" +
                "FIELD f 3\nref 2 2 int\n1 2 3 4\nref 1 3 int\n1 2 3\nref 1 2 int\n11 7\n" +
                "SCALARS ref int 1\nLOOKUP_TABLE default\n1 2\nFIELD g 1\nref 1 2 int\n3 4\n");
        }

        [Theory]
        [InlineData("COLOR_SCALARS paint 3\n1 0 0\n0 1 0\n")]
        [InlineData("LOOKUP_TABLE paint 3\n1 0 0 1\n0 1 0 1\n0 1 1 1\n")]
        [InlineData("TEXTURE_COORDINATES tc 2 float\n0 0\n1 1\n")]
        [InlineData("VECTORS v float\n0 0 1\n1 1 1\nNORMALS n float\n0 0 1\n1 0 0\n")]
        [InlineData("TENSORS t float\n1 2 3 4 5 6 7 8 9\n1 2 3 4 5 6 7 8 9\nTENSORS6 t6 float\n1 2 3 4 5 6\n1 2 3 4 5 6\n")]
        [InlineData("FIELD f 1\nname 1 2 utf8_string\na\n\n")]
        [InlineData("PEDIGREE_IDS p string\n\ntwo%20words\n")]
        [InlineData("FIELD f 2\nany 1 2 variant\n6 1\n13 s%20t\nany2 2 1 variant\n11 2.5\n0 \n")]
        [InlineData("SCALARS q double 2\nLOOKUP_TABLE default\n1 2 3 4\nMETADATA\nCOMPONENT_NAMES\n\nSCALARS\nINFORMATION 0\n\n")]
        [InlineData("VECTORS v double\n1 2 3 4 5 6\nMETADATA\nCOMPONENT_NAMES\n\n\n\n\n")]
        [InlineData("FIELD f 1\npair 2 2 double\n1 2 3 4\nMETADATA\nCOMPONENT_NAMES\n\nCELL_DATA\n\n")]
        [InlineData("SCALARS q double 5\nLOOKUP_TABLE default\nnan -nan(ind) +1 .5 -inf\nInfinity 1.#INF NaN -1e-3 INF\n")]
        [InlineData("EDGE_FLAGS e char\n1 0\n")]
        [InlineData("GLOBAL_IDS g vtkIdType\n0 1\nPEDIGREE_IDS p vtkIdType\n0 1\n")]
        [InlineData("SCALARS q double 1\nLOOKUP_TABLE default\n1 2\nMETADATA\nINFORMATION 0\n\n")]
        [InlineData("SCALARS q double 1\nLOOKUP_TABLE default\n1 2\nMETADATA\nCOMPONENT_NAMES\nSCALARS\nINFORMATION 1\nNAME L2_NORM_RANGE LOCATION vtkDataArray\nDATA 2 1 2\n\n")]
        [InlineData("FIELD f 3\nquality 1 2 double\n0.5 0.6\nMETADATA\nINFORMATION 0\n\nNULL_ARRAY\nname 1 2 string\n\nsecond%20cell\n")]
        [InlineData("SCALARS q double 1\nLOOKUP_TABLE default\n1 2\nMETADATA\n\n")]
        [InlineData("CELL_DATA 2\n")]
        public void Vtk_OtherCellAttributesAheadOfTheRefs_RefsAreRead(string attribute)
        {
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\n" + attribute + VtkRefs);
        }

        [Theory]
        [InlineData("vtkIdType")]
        [InlineData("vtktypeint64")]
        [InlineData("long")]
        [InlineData("signed_char")]
        public void Vtk_RefsOfAnyIntegerType_AreRead(string type)
        {
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\n" + VtkRefs.Replace(" int ", " " + type + " "));
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nFIELD FieldData 2\nquality 1 2 double\n0.5 0.6\nMETADATA\nINFORMATION 0\n\nref 1 2 " + type + "\n11 7\n");
        }

        [Theory]
        [InlineData("CellEntityIds")]
        [InlineData("gmsh:physical")]
        [InlineData("medit:ref")] // meshio
        public void Vtk_RefsOfOtherPrograms_AreRead(string name)
        {
            HasRefs(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nFIELD FieldData 1\n" + name + " 1 2 int\n11 7\n");
        }

        // VTK's writer puts the time as a FIELD in front of the points, and METADATA behind them.
        [Fact]
        public void Vtk_FieldAndMetadataOfTheMesh_AreSkipped()
        {
            HasRefs(VtkHead + "FIELD FieldData 2\nTIME 1 1 double\n0.5\ntitle 1 1 string\nPOINTS\n" + VtkPoints + "METADATA\nINFORMATION 0\n\n" + VtkCells +
                "CELL_DATA 2\n" + VtkRefs);
            HasRefs(VtkHead + VtkPoints + "METADATA\nCOMPONENT_NAMES\n\n\n\nINFORMATION 0\n\n" + VtkCells + "CELL_DATA 2\n" + VtkRefs);
            HasRefs(VtkHead + "FIELD f 1\nref 1 2 int\n1 2\n" + VtkPoints + VtkCells + "CELL_DATA 2\n" + VtkRefs);
            HasRefs(VtkHead + "FIELD f 1\nmatrix 5 1 double\n1 2 3 4 5\nMETADATA\nCOMPONENT_NAMES\na\nb\n\n\ne\nINFORMATION 0\n\n" + VtkPoints +
                "METADATA\nCOMPONENT_NAMES\nx\n\nz\n\n" + VtkCells + "CELL_DATA 2\n" + VtkRefs);
            // a string longer than any token may be
            HasRefs(VtkHead + VtkPoints + VtkCells + "POINT_DATA 4\nFIELD f 1\nname 1 4 string\n" + new string('x', 100000) + "\n\n\nPOINTS\nCELL_DATA 2\n" + VtkRefs);
        }

        [Theory]
        [InlineData("SURPRISE a int\n1 2\n")]
        [InlineData("COLOR_SCALARS paint x\n1 0 0\n0 1 0\n")]
        [InlineData("COLOR_SCALARS paint -3\n1 0 0\n0 1 0\n")]
        [InlineData("SCALARS q double 1\nLOOKUP_TABLE default\n1 2 3\n")]        // one value too many
        public void Vtk_CellDataThatIsNotUnderstood_IsAnError(string attribute)
        {
            TetMeshReadResult r = Read(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\n" + attribute + VtkRefs, Format.Vtk);
            Assert.Equal(TetMeshReadStatus.BadHeader, r.Status);
            r = Read(VtkHead + VtkPoints + "1 2 3\n" + VtkCells, Format.Vtk);
            Assert.Equal(TetMeshReadStatus.BadHeader, r.Status);
            r = Read(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nTEXTURE_COORDINATES tc 2 float\n0 0\n1", Format.Vtk);
            Assert.Equal(TetMeshReadStatus.Truncated, r.Status);
            r = Read(VtkHead + VtkPoints + VtkCells + "CELL_DATA 2\nFIELD f 1\nname 1 2 string\nfirst", Format.Vtk);
            Assert.Equal(TetMeshReadStatus.Truncated, r.Status);
        }

        /// <summary>A VTK file with every kind of section that the reader skips, for the fuzz test.</summary>
        public static string MakeVtkWithAllSections()
        {
            return VtkHead + "FIELD FieldData 1\nTIME 1 1 double\n0.5\n" + VtkPoints + "METADATA\nINFORMATION 0\n\n" + VtkCells +
                "POINT_DATA 4\nSCALARS temperature double 1\nLOOKUP_TABLE default\n1 2 3 4\n" +
                "CELL_DATA 2\nCOLOR_SCALARS paint 3\n1 0 0\n0 1 0\nLOOKUP_TABLE paint 2\n1 0 0 1\n0 1 0 1\nTEXTURE_COORDINATES tc 2 float\n0 0\n1 1\n" +
                "GLOBAL_IDS g vtkIdType\n0 1\nFIELD f 3\nquality 1 2 double\n0.5 0.6\nMETADATA\nINFORMATION 0\n\nNULL_ARRAY\nname 1 2 string\n\nb\n" + VtkRefs;
        }

        [Fact]
        public void Vtk_AllSectionsInOneFile_RefsAreRead()
        {
            HasRefs(MakeVtkWithAllSections());
        }
    }
}
