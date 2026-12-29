using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a file that begins further on in a stream is read from there, not from the start of the stream </summary>
    public class ReaderStreamPositionTests
    {
        static byte[] Bytes(string ext, bool binary, DMesh3 mesh)
        {
            string path = Path.Combine(Path.GetTempPath(), Path.GetRandomFileName() + "." + ext);
            try {
                var options = WriteOptions.Defaults;
                options.bWriteBinary = binary;
                Assert.Equal(IOCode.Ok, StandardMeshWriter.WriteFile(path, new List<WriteMesh> { new WriteMesh(mesh) }, options).code);
                return File.ReadAllBytes(path);
            } finally {
                File.Delete(path);
            }
        }

        [Theory]
        [InlineData("stl", true)]
        [InlineData("stl", false)]
        [InlineData("3mf", true)]
        public void SecondFileInAStream_IsRead(string ext, bool binary)
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            var ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 };
            ball.Generate();
            byte[] first = Bytes(ext, binary, box.MakeDMesh()), second = Bytes(ext, binary, ball.MakeDMesh());
            using var stream = new MemoryStream();
            stream.Write(first, 0, first.Length);
            stream.Write(second, 0, second.Length);
            stream.Position = first.Length;

            var builder = new DMesh3Builder();
            IOReadResult result = StandardMeshReader.ReadFile(stream, ext, ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.Equal(ball.MakeDMesh().TriangleCount, builder.Meshes.Sum(m => m.TriangleCount));
        }

        // a caller that read part of the file and did not go back gets the whole mesh or an error, never a part of it with Ok
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void StreamLeftInsideTheFile_GivesAllOrAnError(bool binary)
        {
            var sphere = new Sphere3Generator_NormalizedCube { EdgeVertices = 4 };
            sphere.Generate();
            DMesh3 mesh = sphere.MakeDMesh();
            byte[] file = Bytes("stl", binary, mesh);
            int errors = 0;
            for (int position = 1; position < file.Length; ++position) {
                using var stream = new MemoryStream(file);
                stream.Position = position;
                var builder = new DMesh3Builder();

                IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

                if (result.code == IOCode.Ok)
                    Assert.True(builder.Meshes.Sum(m => m.TriangleCount) == mesh.TriangleCount, "position " + position);
                else
                    errors++;
            }
            Assert.True(binary ? errors == file.Length - 1 : errors > file.Length / 2);
        }

        // two text files in one stream: the second is read from its start
        [Fact]
        public void TextStlBehindAnother_IsRead()
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] file = Bytes("stl", false, box.MakeDMesh());
            using var stream = new MemoryStream();
            stream.Write(file, 0, file.Length);
            stream.Write(file, 0, file.Length);
            stream.Position = file.Length;
            var builder = new DMesh3Builder();

            IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.Equal(12, builder.Meshes.Sum(m => m.TriangleCount));
        }

        [Fact]
        public void BinaryStlBehindATextOne_IsRead()
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] first = Bytes("stl", false, box.MakeDMesh()), second = Bytes("stl", true, box.MakeDMesh());
            using var stream = new MemoryStream();
            stream.Write(first, 0, first.Length);
            stream.Write(second, 0, second.Length);
            stream.Position = first.Length;
            var builder = new DMesh3Builder();

            IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.Equal(12, builder.Meshes.Sum(m => m.TriangleCount));
        }

        [Fact]
        public void TextStlDirectlyBehindABinaryOne_IsRead()
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] first = Bytes("stl", true, box.MakeDMesh()), second = Bytes("stl", false, box.MakeDMesh());
            using var stream = new MemoryStream();
            stream.Write(first, 0, first.Length);
            stream.Write(second, 0, second.Length);
            stream.Position = first.Length;
            var builder = new DMesh3Builder();

            IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.Equal(12, builder.Meshes.Sum(m => m.TriangleCount));
        }

        // (bytes behind the last triangle of the first file are ignored when it is read; from inside it the read fails all the same)
        [Fact]
        public void StreamLeftInsideABinaryFileWithBytesBehindIt_IsAnError()
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] file = Bytes("stl", true, box.MakeDMesh());
            var longer = new byte[file.Length + 100];
            file.CopyTo(longer, 0);
            for (int position = 1; position < file.Length; ++position) {
                using var stream = new MemoryStream(longer);
                stream.Position = position;
                var builder = new DMesh3Builder();

                IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

                Assert.True(result.code != IOCode.Ok, "position " + position);
            }
        }

        // a stream written and not rewound
        [Theory]
        [InlineData("stl", true)]
        [InlineData("stl", false)]
        [InlineData("3mf", true)]
        public void StreamAtItsEnd_IsReadAsAWhole(string ext, bool binary)
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] file = Bytes(ext, binary, box.MakeDMesh());
            using var stream = new MemoryStream();
            stream.Write(file, 0, file.Length);

            var builder = new DMesh3Builder();
            IOReadResult result = StandardMeshReader.ReadFile(stream, ext, ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.Equal(12, builder.Meshes.Sum(m => m.TriangleCount));
        }

        // a binary STL whose first 500 bytes read like text is told by its length, counted from its own start. A count whose four
        // bytes hold no two zeros in a row and no control character needs more than half a million triangles
        [Fact]
        public void BinaryStlWithASolidHeader_BehindAnotherFile()
        {
            var box = new TrivialBox3Generator();
            box.Generate();
            byte[] first = Bytes("stl", true, box.MakeDMesh());
            const int triangles = 0x00090009;
            byte[] second = new byte[84 + 50 * triangles];
            for (int i = 0; i < second.Length; ++i)
                second[i] = (byte)' ';
            System.Text.Encoding.ASCII.GetBytes("solid made by hand").CopyTo(second, 0);
            second[80] = 9; second[81] = 0; second[82] = 9; second[83] = 0;
            var random = new System.Random(1);
            for (int t = 0; t < triangles; ++t) {
                for (int f = 0; f < 9; ++f) {      // (floats between 2 and 4 made of printable bytes)
                    int at = 84 + 50 * t + 12 + 4 * f;
                    second[at] = (byte)random.Next(33, 127);
                    second[at + 1] = (byte)random.Next(33, 127);
                    second[at + 2] = (byte)random.Next(33, 127);
                    second[at + 3] = (byte)'@';
                }
            }
            using var stream = new MemoryStream();
            stream.Write(first, 0, first.Length);
            stream.Write(second, 0, second.Length);
            stream.Position = first.Length;

            var builder = new DMesh3Builder();
            IOReadResult result = StandardMeshReader.ReadFile(stream, "stl", ReadOptions.Defaults, builder);

            Assert.True(result.code == IOCode.Ok, result.message);
            Assert.True(builder.Meshes.Sum(m => m.TriangleCount) > triangles / 2);
        }

        [Fact]
        public void IsBinaryStream_LeavesThePosition()
        {
            using var stream = new MemoryStream(new byte[] { 0, 0, 0, (byte)'a', (byte)'b' });
            stream.Position = 3;
            Assert.False(Util.IsBinaryStream(stream));
            Assert.Equal(3, stream.Position);
        }
    }
}
