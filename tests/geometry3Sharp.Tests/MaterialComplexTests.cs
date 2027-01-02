using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Several materials with shared walls as one mesh (<see cref="MaterialComplex"/>), and its PLY file (#3982). </summary>
    public class MaterialComplexTests
    {
        // two tetrahedra of the materials 1 and 2 on both sides of a common wall
        internal static MaterialComplex TwoTetrahedra()
        {
            var mesh = new NTMesh3(false, false, true);
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1), new Vector3d(0, 0, -0.1) }) mesh.AppendVertex(p);
            var pairs = new List<Index2i>();
            void Add(int a, int b, int c, int back, int front, int group) { mesh.AppendTriangle(a, b, c, group); pairs.Add(new Index2i(back, front)); }
            Add(0, 1, 3, 2, 0, 1); Add(1, 2, 3, 2, 0, 1); Add(2, 0, 3, 2, 0, 1);      // 2 lies above
            Add(1, 0, 4, 1, 0, 0); Add(2, 1, 4, 1, 0, 0); Add(0, 2, 4, 1, 0, 0);      // 1 below
            Add(0, 2, 1, 2, 1, 40);
            return new MaterialComplex(mesh, pairs.ToArray());
        }

        // three boxes that overlap, one of them turned, far from the origin
        static ExactMeshPartition Partition()
        {
            DMesh3 Box(double x, double y, double z, double size)
            {
                DMesh3 m = CurvedSolids.Box(Vector3d.Zero, new Vector3d(size, size, size));
                MeshTransforms.Translate(m, new Vector3d(x, y, z));
                return m;
            }
            DMesh3 a = Box(0, 0, 0, 2), b = Box(0.7, 0.4, 0.3, 2), c = Box(-0.5, 0.6, 0.1, 1.5);
            MeshTransforms.Rotate(b, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 20));
            foreach (DMesh3 m in new[] { a, b, c }) MeshTransforms.Translate(m, new Vector3d(632117.25, 5712043.5, 113.75));
            var p = new ExactMeshPartition(a, b, c) { Rule = PartitionMaterialRule.ExactOccupancyMask };
            Assert.True(p.Compute(), p.Error);
            Assert.True(p.RoundingClean);
            return p;
        }

        internal static byte[] Written(MaterialComplex complex, bool binary)
        {
            var ms = new MemoryStream();
            if (binary) {
                var w = new BinaryWriter(ms);
                Assert.Equal(IOCode.Ok, MaterialComplexIO.WritePLY(w, complex).code);
                w.Flush();
            } else {
                var w = new StreamWriter(ms, new UTF8Encoding(false));
                Assert.Equal(IOCode.Ok, MaterialComplexIO.WritePLY(w, complex).code);
                w.Flush();
            }
            return ms.ToArray();
        }

        static IOReadResult Read(byte[] file, out MaterialComplex complex)
        {
            return MaterialComplexIO.ReadPLY(new BinaryReader(new MemoryStream(file)), ReadOptions.Defaults, out complex);
        }

        static MaterialComplex ReadBack(byte[] file)
        {
            IOReadResult result = Read(file, out MaterialComplex complex);
            Assert.True(result.code == IOCode.Ok, result.message);
            return complex;
        }

        static long[] Bits(NTMesh3 m) => m.Vertices().SelectMany(v => new[] { v.x, v.y, v.z }).Select(BitConverter.DoubleToInt64Bits).ToArray();
        static long[] Bits(DMesh3 m) => m.Vertices().SelectMany(v => new[] { v.x, v.y, v.z }).Select(BitConverter.DoubleToInt64Bits).ToArray();

        static void AssertSame(MaterialComplex expected, MaterialComplex actual)
        {
            Assert.Equal(Bits(expected.Mesh), Bits(actual.Mesh));
            Assert.Equal(expected.Mesh.Triangles(), actual.Mesh.Triangles());
            Assert.Equal(expected.Mesh.TriangleIndices().Select(t => expected.Materials[t]), actual.Mesh.TriangleIndices().Select(t => actual.Materials[t]));
            Assert.Equal(expected.Mesh.TriangleIndices().Select(expected.Mesh.GetTriangleGroup), actual.Mesh.TriangleIndices().Select(actual.Mesh.GetTriangleGroup));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void APartition_IsTheSameAfterWritingAndReading(bool binary)
        {
            ExactMeshPartition p = Partition();
            var complex = new MaterialComplex(p.Complex, p.InterfaceMaterials);
            MaterialComplex read = ReadBack(Written(complex, binary));
            AssertSame(complex, read);
            Assert.True(p.MaterialIds.Count() >= 6);
            Assert.Equal(p.MaterialIds, read.MaterialIds());
            Assert.Equal(p.Interfaces(), read.Interfaces());
            Assert.Equal(0, p.ExtractMaterial(0).TriangleCount);
            foreach (int m in p.MaterialIds) {
                DMesh3 expected = p.ExtractMaterial(m), actual = read.ExtractMaterial(m);
                Assert.True(actual.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(actual, checkSelfIntersections: true));
                Assert.Equal(Bits(expected), Bits(actual));
                Assert.Equal(expected.Triangles(), actual.Triangles());
                Assert.Equal(p.NeighborsOf(m), read.NeighborsOf(m));
                foreach (int other in p.NeighborsOf(m).Append(0))
                    Assert.Equal(p.ExtractInterface(m, other).Triangles(), read.ExtractInterface(m, other).Triangles());
            }
        }

        [Fact]
        public void TheText_IsThatOfTheDocumentation()
        {
            string expected = "ply\nformat ascii 1.0\ncomment written by geometry3Sharp\n"
                + "comment walls between materials: the normal of a face points from material_back to material_front, 0 is the outside\n"
                + "element vertex 5\nproperty double x\nproperty double y\nproperty double z\n"
                + "element face 7\nproperty list uchar int vertex_indices\nproperty int material_back\nproperty int material_front\nproperty int face_group\nend_header\n"
                + "0 0 0\n1 0 0\n0 1 0\n0 0 1\n0 0 -0.1\n"
                + "3 0 1 3 2 0 1\n3 1 2 3 2 0 1\n3 2 0 3 2 0 1\n3 1 0 4 1 0 0\n3 2 1 4 1 0 0\n3 0 2 4 1 0 0\n3 0 2 1 2 1 40\n";
            Assert.Equal(expected, Encoding.ASCII.GetString(Written(TwoTetrahedra(), false)));
        }

        [Fact]
        public void TheMaterials_HaveTheSharedWallOnce()
        {
            MaterialComplex c = TwoTetrahedra();
            Assert.Equal(new[] { 1, 2 }, c.MaterialIds());
            foreach (int m in new[] { 1, 2 }) {
                DMesh3 one = c.ExtractMaterial(m);
                Assert.True(one.IsClosed());
                Assert.Equal(m == 2 ? 1.0 / 6 : 0.1 / 6, MeshMeasurements.VolumeArea(one, one.TriangleIndices(), one.GetVertex).x, 12);
                Assert.Equal(new[] { 3 - m }, c.NeighborsOf(m));
            }
            Assert.Equal(new[] { (1, 0, 3), (2, 0, 3), (2, 1, 1) }, c.Interfaces().Select(w => (w.Material, w.Other, w.TriangleCount)));
            Assert.Equal(1, c.ExtractInterface(1, 2).TriangleCount);
            Assert.Equal(0, c.ExtractMaterial(0).TriangleCount);
            Assert.Equal(0, c.ExtractMaterial(7).TriangleCount);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void HardNumbersAndUnusedIds_AreKeptOrClosedUp(bool binary)
        {
            var mesh = new NTMesh3(false, false, false);
            double[] hard = { -0.0, double.Epsilon, double.MaxValue, -double.MaxValue, 0.1, 1.0 / 3, 5712043.000000001, 1e-300, 4503599627370497.5 };
            for (int i = 0; i < hard.Length; ++i) mesh.AppendVertex(new Vector3d(hard[i], hard[(i + 1) % hard.Length], i));
            var pairs = new List<Index2i>();
            for (int i = 0; i + 2 < hard.Length; ++i) { mesh.AppendTriangle(i, i + 1, i + 2); pairs.Add(new Index2i(int.MaxValue - (i + 6) % 7, i)); }
            mesh.RemoveTriangle(0, true);      // (takes corner 0 with it)
            mesh.RemoveTriangle(3, true);
            Assert.Throws<ArgumentException>(() => new MaterialComplex(mesh, pairs.Take(6).ToArray()));      // (5 triangles, the last ID is 6)
            var complex = new MaterialComplex(mesh, pairs.ToArray());
            Assert.Equal(new[] { 6, 5, 4, 2, 1 }, complex.Interfaces().Select(w => w.Other));
            Assert.Equal(0, complex.ExtractMaterial(pairs[3].a).TriangleCount);
            Assert.Equal(1, complex.ExtractMaterial(pairs[4].a).TriangleCount);
            Assert.Equal(0, complex.ExtractInterface(pairs[3].a, 3).TriangleCount);
            Assert.Equal(1, complex.ExtractInterface(pairs[4].a, 4).TriangleCount);
            MaterialComplex read = ReadBack(Written(complex, binary));
            Assert.Equal(Bits(mesh), Bits(read.Mesh));
            Assert.Equal(mesh.TriangleIndices().Select(t => pairs[t]), read.Materials);
            Assert.Equal(mesh.Triangles().Select(t => new Index3i(t.a - 1, t.b - 1, t.c - 1)), read.Mesh.Triangles());
            // (without groups in the file: the number of the pair in sorted order; the largest material was written first)
            Assert.Equal(int.MaxValue, read.Materials[0].a);
            Assert.Equal(new[] { 4, 3, 2, 1, 0 }, read.Mesh.TriangleIndices().Select(read.Mesh.GetTriangleGroup));
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AnEmptyPartition_GivesAnEmptyComplex(bool binary)
        {
            var p = new ExactMeshPartition(new[] { new DMesh3() });
            Assert.True(p.Compute());
            MaterialComplex read = ReadBack(Written(new MaterialComplex(p.Complex, p.InterfaceMaterials), binary));
            Assert.Equal(0, read.Mesh.TriangleCount);
            Assert.Empty(read.MaterialIds());
            Assert.Empty(read.Interfaces());
        }

        static byte[] Ply(string faceProperties, params string[] faces)
        {
            return Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nelement face " + faces.Length + "\n"
                + faceProperties + "end_header\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n" + string.Join("\n", faces) + "\n");
        }
        const string Corners = "property list uchar int vertex_indices\n", Materials = "property int material_back\nproperty int material_front\n";

        [Fact]
        public void AFileOfAnotherProgram_IsRead()
        {
            // other number types, another order, more properties, and a face whose larger material is in front
            MaterialComplex c = ReadBack(Ply("property uchar red\nproperty float material_front\n" + Corners + "property uchar material_back\n", "255 3 3 0 1 2 7", "255 0.0 3 0 1 3 7"));
            Assert.Equal(new[] { new Index3i(0, 1, 2), new Index3i(0, 1, 3) }, c.Mesh.Triangles());
            Assert.Equal(new[] { new Index2i(7, 3), new Index2i(7, 0) }, c.Materials);
            Assert.Equal(new[] { 1, 0 }, c.Mesh.TriangleIndices().Select(c.Mesh.GetTriangleGroup));
            Assert.Equal(new[] { 3, 7 }, c.MaterialIds());      // (3 is in front of all its walls)
            c = ReadBack(Ply(Corners + Materials, "3 0 1 2 3 7"));
            Assert.Equal(new Index3i(0, 2, 1), c.Mesh.GetTriangle(0));
            Assert.Equal(new Index2i(7, 3), c.Materials[0]);
        }

        [Theory]
        [InlineData("3 0 1 2 2 2", "material 2 on both sides")]
        [InlineData("3 0 1 2 2 -1", "2 and -1")]
        [InlineData("3 0 1 2 1.5 0", "1.5 and 0")]
        [InlineData("3 0 1 2 4294967296 0", "4294967296 and 0")]
        [InlineData("3 0 1 1 2 0", "uses a corner twice")]
        [InlineData("3 0 1 0 2 0", "uses a corner twice")]
        [InlineData("3 1 1 0 2 0", "uses a corner twice")]
        [InlineData("4 0 1 2 3 2 0", "has 4 corners")]
        [InlineData("3 0 1 4 2 0", "uses vertex 4")]
        public void AFaceThatIsNoWall_IsRefusedByNumber(string face, string message)
        {
            IOReadResult result = Read(Ply(Corners + Materials, "3 0 1 2 2 0", face), out MaterialComplex complex);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("PLY face 1 ", result.message);
            Assert.Contains(message, result.message);
            Assert.Null(complex);
        }

        [Fact]
        public void ACornerWithMoreTrianglesThanTheMeshCanHold_IsRefused()
        {
            var text = new StringBuilder("ply\nformat ascii 1.0\nelement vertex 40001\nproperty float x\nproperty float y\nproperty float z\nelement face 40000\n" + Corners + Materials + "end_header\n");
            for (int i = 0; i <= 40000; ++i) text.Append(i).Append(" 0 0\n");
            for (int i = 0; i < 40000; ++i) text.Append("3 40000 ").Append(i).Append(' ').Append((i + 1) % 40000).Append(" 1 0\n");
            IOReadResult result = Read(Encoding.ASCII.GetBytes(text.ToString()), out MaterialComplex complex);
            Assert.Equal(IOCode.FileParsingError, result.code);
            Assert.Contains("too many triangles at one corner", result.message);
            Assert.Null(complex);
        }

        [Fact]
        public void AFileWithoutMaterials_IsRefused()
        {
            Assert.Equal(IOCode.FormatNotSupportedError, Read(Ply(Corners, "3 0 1 2"), out MaterialComplex complex).code);
            Assert.Null(complex);
            Assert.Contains("no property material_front", Read(Ply(Corners + "property int material_back\n", "3 0 1 2 1"), out _).message);
            Assert.Contains("no property material_back", Read(Ply(Corners + "property list uchar int material_back\nproperty int material_front\n", "3 0 1 2 1 5 0"), out _).message);
            Assert.Equal(IOCode.FormatNotSupportedError, Read(Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nelement face 0\n" + Corners + "end_header\n0 0 0\n"), out _).code);
            Assert.Equal(IOCode.GarbageDataError, Read(Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n"), out _).code);
            Assert.Equal(IOCode.FileParsingError, Read(Encoding.ASCII.GetBytes("solid x\n"), out _).code);
        }

        [Fact]
        public void TwoFaceElements_AreReadAsOne()
        {
            string Element(int count, string properties) => "element face " + count + "\n" + Corners + properties;
            byte[] File(string elements, string faces) => Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\n"
                + elements + "end_header\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n" + faces);
            const string Group = "property int face_group\n";
            MaterialComplex c = ReadBack(File(Element(1, Materials) + Element(2, Materials), "3 0 1 2 2 0\n3 0 1 3 1 0\n3 1 2 3 3 1\n"));
            Assert.Equal(new[] { new Index2i(2, 0), new Index2i(1, 0), new Index2i(3, 1) }, c.Materials);
            Assert.Equal(1, ReadBack(File(Element(1, Materials) + Element(0, Materials), "3 0 1 2 2 0\n")).Mesh.TriangleCount);
            Assert.Equal(1, ReadBack(File(Element(0, Materials) + Element(1, Materials), "3 0 1 2 2 0\n")).Mesh.TriangleCount);
            // an empty one need not have the properties
            foreach (string elements in new[] { Element(0, "") + Element(1, Materials + Group), Element(1, Materials + Group) + Element(0, "") })
                Assert.Equal(9, ReadBack(File(elements, "3 0 1 2 2 0 9\n")).Mesh.GetTriangleGroup(0));
            Assert.Equal(IOCode.FormatNotSupportedError, Read(File(Element(0, Materials) + Element(1, ""), "3 0 1 2\n"), out _).code);
            // groups count only where all faces have one
            c = ReadBack(File(Element(1, Materials + Group) + Element(1, Materials), "3 0 1 2 2 0 9\n3 0 1 3 1 0\n"));
            Assert.Equal(new[] { 1, 0 }, c.Mesh.TriangleIndices().Select(c.Mesh.GetTriangleGroup));
            c = ReadBack(File(Element(1, Materials + Group) + Element(1, Materials + Group), "3 0 1 2 2 0 9\n3 0 1 3 1 0 8\n"));
            Assert.Equal(new[] { 9, 8 }, c.Mesh.TriangleIndices().Select(c.Mesh.GetTriangleGroup));
            Assert.Equal(IOCode.FormatNotSupportedError, Read(File(Element(1, Materials) + Element(1, ""), "3 0 1 2 2 0\n3 0 1 3\n"), out _).code);
            Assert.Equal(IOCode.FormatNotSupportedError, Read(File(Element(1, "") + Element(1, Materials), "3 0 1 2\n3 0 1 3 1 0\n"), out _).code);
        }

        [Fact]
        public void AFaceGroupThatIsNoNumber_DoesNotDropTheOthers()
        {
            MaterialComplex c = ReadBack(Ply(Corners + Materials + "property float face_group\n", "3 0 1 2 2 0 nan", "3 0 1 3 1 0 7"));
            Assert.Equal(new[] { 0, 7 }, c.Mesh.TriangleIndices().Select(c.Mesh.GetTriangleGroup));
            Assert.Contains("PLY face 0 has the materials NaN and 0", Read(Ply(Corners + Materials.Replace("int", "float"), "3 0 1 2 nan 0"), out _).message);
        }

        [Fact]
        public void OptionsAndWarnings_AreUsed()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                byte[] file = Encoding.ASCII.GetBytes(Encoding.ASCII.GetString(Ply(Corners + Materials, "3 0 1 2 2 0")).Replace("1 0 0\n", "nan 0 0\n") + "5 6 7\n");
                string path = Path.Combine(dir, "walls.ply");
                File.WriteAllBytes(path, file);
                var warnings = new List<string>();
                ReadOptions allow = new ReadOptions() { AllowNonFiniteCoordinates = true };
                Assert.Equal(IOCode.FileParsingError, Read(file, out _).code);
                Assert.Equal(IOCode.FileParsingError, MaterialComplexIO.ReadFile(path, ReadOptions.Defaults, out _).code);
                Assert.Equal(IOCode.Ok, MaterialComplexIO.ReadPLY(new BinaryReader(new MemoryStream(file)), allow, out MaterialComplex c, (text, o) => warnings.Add(text)).code);
                Assert.True(double.IsNaN(c.Mesh.GetVertex(1).x));
                Assert.Contains("after the declared elements", Assert.Single(warnings));
                Assert.Equal(IOCode.Ok, MaterialComplexIO.ReadFile(path, allow, out c, (text, o) => warnings.Add(text)).code);
                Assert.Equal(2, warnings.Count);
                Assert.Equal(IOCode.Ok, MaterialComplexIO.WriteFile(path, TwoTetrahedra()).code);
                Assert.Equal(Written(TwoTetrahedra(), true), File.ReadAllBytes(path));      // (binary unless asked for text)
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void AMeshOfTheFile_IsReadByThePlainReaderToo()
        {
            var plain = new PLYReader();
            var builder = new DPolyMeshBuilder();
            Assert.Equal(IOCode.Ok, plain.Read(new BinaryReader(new MemoryStream(Written(TwoTetrahedra(), true))), ReadOptions.Defaults, builder).code);
            Assert.Equal(7, builder.Mesh.FaceCount);
            Assert.Equal(new[] { 1, 1, 1, 0, 0, 0, 40 }, builder.Mesh.FaceGroups);
            Assert.Null(plain.FaceValues);
        }

        [Fact]
        public void Files_AreWrittenAndRead_AndErrorsReturned()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string path = Path.Combine(dir, "walls.ply");
                foreach (bool binary in new[] { true, false }) {
                    Assert.Equal(IOCode.Ok, MaterialComplexIO.WriteFile(path, TwoTetrahedra(), binary).code);
                    Assert.Equal(Written(TwoTetrahedra(), binary), File.ReadAllBytes(path));
                    Assert.Equal(IOCode.Ok, MaterialComplexIO.ReadFile(path, ReadOptions.Defaults, out MaterialComplex read).code);
                    AssertSame(TwoTetrahedra(), read);
                }
                // a coordinate that is not finite: the file stays as it was
                byte[] before = File.ReadAllBytes(path);
                MaterialComplex broken = TwoTetrahedra();
                broken.Mesh.SetVertex(2, new Vector3d(0, double.NaN, 0));
                Assert.Equal(IOCode.WriterError, MaterialComplexIO.WriteFile(path, broken).code);
                Assert.Equal(before, File.ReadAllBytes(path));
                Assert.Equal(IOCode.WriterError, MaterialComplexIO.WritePLY(new StringWriter(), broken).code);
                Assert.Equal(IOCode.WriterError, MaterialComplexIO.WritePLY(new BinaryWriter(new MemoryStream()), broken).code);

                Assert.Equal(IOCode.FileAccessError, MaterialComplexIO.WriteFile(Path.Combine(dir, "none", "walls.ply"), TwoTetrahedra()).code);
                Assert.Equal(IOCode.FileAccessError, MaterialComplexIO.ReadFile(Path.Combine(dir, "none.ply"), ReadOptions.Defaults, out _).code);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void WallsWithGapsAndExtraTriangles_GiveValidMeshes()
        {
            // a file can hold anything: walls that do not close, lie on each other or meet in any number at an edge
            for (int seed = 0; seed < 500; ++seed) {
                var r = new Random(seed);
                var mesh = new NTMesh3(false, false, true);
                int corners = r.Next(3, 9), count = r.Next(1, 30);
                for (int i = 0; i < corners; ++i)
                    mesh.AppendVertex(new Vector3d(r.Next(3), r.Next(3), seed % 3 == 0 ? 0 : r.Next(3)));
                var pairs = new List<Index2i>();
                for (int i = 0; i < count; ++i) {
                    int a = r.Next(corners), b = r.Next(corners), c = r.Next(corners), front = r.Next(3);
                    if (a == b || b == c || c == a) continue;
                    mesh.AppendTriangle(a, b, c, 0);
                    pairs.Add(new Index2i(front + 1 + r.Next(2), front));
                }
                MaterialComplex read = ReadBack(Written(new MaterialComplex(mesh, pairs.ToArray()), true));
                foreach (int id in read.MaterialIds()) {
                    DMesh3 one = read.ExtractMaterial(id);
                    Assert.True(one.CheckValidity(true, FailMode.ReturnOnly), "seed " + seed);
                    Assert.True(one.TriangleCount >= pairs.Count(x => x.a == id || x.b == id), "seed " + seed);
                    foreach (int other in read.NeighborsOf(id).Append(0))
                        Assert.True(read.ExtractInterface(id, other).CheckValidity(true, FailMode.ReturnOnly), "seed " + seed);
                }
            }
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AFullDisk_IsAStatus(bool binary)
        {
            const string full = "/dev/full";       // (a device of Linux on which every write fails)
            if (!File.Exists(full)) return;
            Assert.Equal(IOCode.WriterError, MaterialComplexIO.WriteFile(full, TwoTetrahedra(), binary).code);
        }

        [Fact]
        public void AFileThatCannotBeRead_IsAStatus()
        {
            const string unreadable = "/proc/self/mem";       // (Linux: opens, but reading at its start is an I/O error)
            if (!File.Exists(unreadable)) return;
            Assert.Equal(IOCode.FileAccessError, MaterialComplexIO.ReadFile(unreadable, ReadOptions.Defaults, out MaterialComplex complex).code);
            Assert.Null(complex);
        }

        [Fact]
        public void APairThatIsNone_IsRefusedByTheConstructor()
        {
            MaterialComplex c = TwoTetrahedra();
            Assert.Throws<ArgumentNullException>(() => new MaterialComplex(null, c.Materials));
            Assert.Throws<ArgumentNullException>(() => new MaterialComplex(c.Mesh, null));
            Assert.Throws<ArgumentException>(() => new MaterialComplex(c.Mesh, c.Materials.Take(6).ToArray()));
            foreach (Index2i bad in new[] { new Index2i(1, 1), new Index2i(1, 2), new Index2i(1, -1), new Index2i(0, 0) }) {
                Index2i[] pairs = (Index2i[])c.Materials.Clone();
                pairs[6] = bad;
                Assert.Contains("triangle 6", Assert.Throws<ArgumentException>(() => new MaterialComplex(c.Mesh, pairs)).Message);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MaterialComplexIO_ReadFileAndReadPLY_HonourLimitsAndCancel(bool binary)
        {
            MaterialComplex src = TwoTetrahedra(); // 5 vertices, 7 triangles
            string dir = Path.Combine(Path.GetTempPath(), "g3_matcomplex_limits_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                string path = Path.Combine(dir, binary ? "two_tets_bin.ply" : "two_tets_ascii.ply");
                Assert.Equal(IOCode.Ok, MaterialComplexIO.WriteFile(path, src, binary).code);
                long fileLen = new FileInfo(path).Length;

                // 1. ReadFile enforces MaxFileBytes, MaxVertices, MaxTriangles, MaxElements, and Cancel.
                var limBytes = new MeshReadLimits { MaxFileBytes = 32 };
                IOReadResult rb = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limBytes }, out MaterialComplex cb);
                Assert.Equal(IOCode.FileParsingError, rb.code);
                Assert.True(limBytes.LimitExceeded);
                Assert.Contains("MaxFileBytes", rb.message);
                Assert.Null(cb);

                var limV = new MeshReadLimits { MaxVertices = src.Mesh.VertexCount - 1 };
                IOReadResult rv = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limV }, out MaterialComplex cv);
                Assert.Equal(IOCode.FileParsingError, rv.code);
                Assert.True(limV.LimitExceeded);
                Assert.Null(cv);

                var limT = new MeshReadLimits { MaxTriangles = src.Mesh.TriangleCount - 1 };
                IOReadResult rt = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limT }, out MaterialComplex ct);
                Assert.Equal(IOCode.FileParsingError, rt.code);
                Assert.True(limT.LimitExceeded);
                Assert.Null(ct);

                var limE = new MeshReadLimits { MaxElements = src.Mesh.VertexCount + src.Mesh.TriangleCount - 1 };
                IOReadResult re = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limE }, out MaterialComplex ce);
                Assert.Equal(IOCode.FileParsingError, re.code);
                Assert.True(limE.LimitExceeded);
                Assert.Null(ce);

                using (var cts = new System.Threading.CancellationTokenSource()) {
                    cts.Cancel();
                    var limC = new MeshReadLimits { Cancel = cts.Token };
                    IOReadResult rc = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limC }, out MaterialComplex cc);
                    Assert.Equal(IOCode.GenericReaderError, rc.code);
                    Assert.True(limC.Cancelled);
                    Assert.Null(cc);
                }

                // Exact-boundary limits read cleanly.
                var limOk = new MeshReadLimits {
                    MaxFileBytes = fileLen,
                    MaxVertices = src.Mesh.VertexCount,
                    MaxTriangles = src.Mesh.TriangleCount,
                    MaxElements = src.Mesh.VertexCount + src.Mesh.TriangleCount
                };
                IOReadResult rok = MaterialComplexIO.ReadFile(path, new ReadOptions { Limits = limOk }, out MaterialComplex cok);
                Assert.Equal(IOCode.Ok, rok.code);
                Assert.False(limOk.LimitExceeded);
                Assert.False(limOk.Cancelled);
                Assert.NotNull(cok);
                Assert.Equal(src.Mesh.VertexCount, cok.Mesh.VertexCount);
                Assert.Equal(src.Mesh.TriangleCount, cok.Mesh.TriangleCount);

                // 2. ReadPLY stream enforces vertex/triangle limits and pre-cancellation.
                byte[] raw = File.ReadAllBytes(path);
                var limStreamV = new MeshReadLimits { MaxVertices = 3 };
                using (var ms = new MemoryStream(raw, false))
                using (var br = new BinaryReader(ms)) {
                    IOReadResult rsv = MaterialComplexIO.ReadPLY(br, new ReadOptions { Limits = limStreamV }, out MaterialComplex csv);
                    Assert.Equal(IOCode.FileParsingError, rsv.code);
                    Assert.True(limStreamV.LimitExceeded);
                    Assert.Null(csv);
                }
                using (var cts = new System.Threading.CancellationTokenSource())
                using (var ms = new MemoryStream(raw, false))
                using (var br = new BinaryReader(ms)) {
                    cts.Cancel();
                    var limStreamC = new MeshReadLimits { Cancel = cts.Token };
                    IOReadResult rsc = MaterialComplexIO.ReadPLY(br, new ReadOptions { Limits = limStreamC }, out MaterialComplex csc);
                    Assert.Equal(IOCode.GenericReaderError, rsc.code);
                    Assert.True(limStreamC.Cancelled);
                    Assert.Null(csc);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }
    }
}
