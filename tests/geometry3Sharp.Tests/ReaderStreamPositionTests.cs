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
