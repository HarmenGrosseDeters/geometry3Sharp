using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class StreamingIOHygieneTests
    {
        static DMesh3 MakeTetrahedron()
        {
            DMesh3 m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 0, 1));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v0, v1, v3);
            m.AppendTriangle(v1, v2, v3);
            m.AppendTriangle(v2, v0, v3);
            return m;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator() {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min))
            }.Generate().MakeDMesh();
        }

        static byte[] WriteToBytes(DMesh3 mesh, string ext, bool binary)
        {
            WriteOptions opts = WriteOptions.Defaults;
            opts.bWriteBinary = binary;
            using (var ms = new MemoryStream()) {
                IOWriteResult res = StreamingMeshIO.WriteMeshToStream(ms, ext, mesh, opts);
                Assert.True(res.code == IOCode.Ok, ext + ": " + res.message);
                return ms.ToArray();
            }
        }

        static void AssertMeshCleanAndFinite(DMesh3 mesh, int expectedVertices, int expectedTriangles, string context)
        {
            Assert.NotNull(mesh);
            Assert.Equal(expectedVertices, mesh.VertexCount);
            Assert.Equal(expectedTriangles, mesh.TriangleCount);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d v = mesh.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z), context + ": non-finite vertex");
            }
            Assert.True(mesh.IsClosed(), context + ": expected closed");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, true));
        }

        static byte[] MakeMultiMesh3mfBytes(DMesh3 a, DMesh3 b)
        {
            using (var ms = new MemoryStream()) {
                var writer = new ThreeMFWriter();
                IOWriteResult w = writer.Write(ms, new List<WriteMesh> {
                    new WriteMesh(a, "part_a"),
                    new WriteMesh(b, "part_b")
                }, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, w.code);
                return ms.ToArray();
            }
        }

        sealed class SpyStream : Stream
        {
            readonly Stream _inner;
            readonly bool _allowSeek;
            public int CloseCalls { get; private set; }
            public int DisposeCalls { get; private set; }

            public SpyStream(Stream inner, bool allowSeek = true)
            {
                _inner = inner;
                _allowSeek = allowSeek;
            }

            public override bool CanRead => _inner.CanRead;
            public override bool CanSeek => _allowSeek && _inner.CanSeek;
            public override bool CanWrite => _inner.CanWrite;
            public override long Length => CanSeek ? _inner.Length : throw new NotSupportedException();
            public override long Position
            {
                get => CanSeek ? _inner.Position : throw new NotSupportedException();
                set {
                    if (!CanSeek)
                        throw new NotSupportedException();
                    _inner.Position = value;
                }
            }

            public override void Flush() => _inner.Flush();
            public override int Read(byte[] buffer, int offset, int count) => _inner.Read(buffer, offset, count);
            public override long Seek(long offset, SeekOrigin origin) => CanSeek ? _inner.Seek(offset, origin) : throw new NotSupportedException();
            public override void SetLength(long value) => _inner.SetLength(value);
            public override void Write(byte[] buffer, int offset, int count) => _inner.Write(buffer, offset, count);

            public override void Close()
            {
                CloseCalls++;
            }

            protected override void Dispose(bool disposing)
            {
                DisposeCalls++;
            }
        }

        sealed class CancellingStream : Stream
        {
            readonly Stream _inner;
            readonly CancellationTokenSource _cts;
            readonly long _cancelAfterBytes;
            long _transferred;

            public CancellingStream(Stream inner, CancellationTokenSource cts, long cancelAfterBytes)
            {
                _inner = inner;
                _cts = cts;
                _cancelAfterBytes = cancelAfterBytes;
            }

            public override bool CanRead => _inner.CanRead;
            public override bool CanSeek => _inner.CanSeek;
            public override bool CanWrite => _inner.CanWrite;
            public override long Length => _inner.Length;
            public override long Position { get => _inner.Position; set => _inner.Position = value; }
            public override void Flush() => _inner.Flush();
            public override long Seek(long offset, SeekOrigin origin) => _inner.Seek(offset, origin);
            public override void SetLength(long value) => _inner.SetLength(value);

            public override int Read(byte[] buffer, int offset, int count)
            {
                int chunk = Math.Min(count, 16);
                int n = _inner.Read(buffer, offset, chunk);
                _transferred += n;
                if (_transferred >= _cancelAfterBytes)
                    _cts.Cancel();
                return n;
            }

            public override void Write(byte[] buffer, int offset, int count)
            {
                int chunk = Math.Min(count, 16);
                _inner.Write(buffer, offset, chunk);
                _transferred += chunk;
                if (_transferred >= _cancelAfterBytes)
                    _cts.Cancel();
                if (count > chunk) {
                    _inner.Write(buffer, offset + chunk, count - chunk);
                    _transferred += (count - chunk);
                }
            }
        }

        sealed class NonReadableStream : MemoryStream
        {
            public override bool CanRead => false;
        }

        sealed class NonWritableStream : MemoryStream
        {
            public override bool CanWrite => false;
        }

        public static IEnumerable<object[]> FormatCases()
        {
            yield return new object[] { ".obj", false };
            yield return new object[] { ".stl", false };
            yield return new object[] { ".stl", true };
            yield return new object[] { ".off", false };
            yield return new object[] { ".ply", false };
            yield return new object[] { ".ply", true };
            yield return new object[] { ".g3mesh", true };
            yield return new object[] { ".3mf", false };
            yield return new object[] { ".glb", true };
            yield return new object[] { ".gltf", false };
        }

        [Fact]
        public void DefaultOptions_PinExpectedCaps()
        {
            var opts = new StreamingIOOptions();
            Assert.Equal(256L * 1024 * 1024, opts.MaxFileBytes);
            Assert.Equal(50_000_000, opts.MaxVertices);
            Assert.Equal(100_000_000, opts.MaxTriangles);
            Assert.Equal(1000, StreamingMeshIO.MaxWarnings);
            Assert.Equal(CancellationToken.None, opts.Cancel);
            Assert.NotNull(opts.ReadOptions);
            Assert.Equal(15, opts.WriteOptions.RealPrecisionDigits);
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void LeaveOpen_WriteAndRead_NeverClosesOrDisposesCallerStream(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            WriteOptions writeOpts = WriteOptions.Defaults;
            writeOpts.bWriteBinary = binary;

            using (var backing = new MemoryStream()) {
                var spy = new SpyStream(backing, allowSeek: true);
                IOWriteResult w = StreamingMeshIO.WriteMeshToStream(spy, ext, tet, writeOpts);
                Assert.True(w.code == IOCode.Ok, ext + ": " + w.message);
                Assert.True(spy.CanWrite && spy.CanRead && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);

                backing.Position = 0;
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(spy, ext);
                Assert.True(diag.Ok, ext + ": " + diag.Error);
                Assert.Equal(IOCode.Ok, diag.Result.code);
                Assert.True(spy.CanRead && spy.CanWrite && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);
                Assert.Equal(backing.Length, diag.BytesRead);
                Assert.Single(diag.Meshes);
                AssertMeshCleanAndFinite(diag.Meshes[0], 4, 4, ext);

                // Also verify ReadMergedMeshWithDiagnostics without leading dot
                backing.Position = 0;
                MeshReadDiagnostics merged = StreamingMeshIO.ReadMergedMeshWithDiagnostics(spy, ext.Substring(1));
                Assert.True(merged.Ok, ext + " merged: " + merged.Error);
                Assert.True(spy.CanRead && spy.CanWrite && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);
                Assert.Single(merged.Meshes);
                AssertMeshCleanAndFinite(merged.Meshes[0], 4, 4, ext + " merged");
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void NonSeekableStream_ReadsAllFormatsCleanlyAndLeavesOpen(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] bytes = WriteToBytes(tet, ext, binary);

            using (var backing = new MemoryStream(bytes)) {
                var nonSeekable = new SpyStream(backing, allowSeek: false);
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(nonSeekable, ext);
                Assert.True(diag.Ok, ext + " non-seekable: " + diag.Error);
                Assert.Equal(bytes.Length, diag.BytesRead);
                Assert.Equal(0, nonSeekable.CloseCalls);
                Assert.Equal(0, nonSeekable.DisposeCalls);
                Assert.True(nonSeekable.CanRead);
                Assert.Single(diag.Meshes);
                AssertMeshCleanAndFinite(diag.Meshes[0], 4, 4, ext + " non-seekable");
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void MaxFileBytes_ExactBoundary_SucceedsAtCapAndFailsAtCapPlusOne(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] bytes = WriteToBytes(tet, ext, binary);

            // 1. Seekable stream at-cap and cap+1 (MaxFileBytes = bytes.Length - 1)
            using (var msAt = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(msAt, ext, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length
                });
                Assert.True(ok.Ok, ext + " at-cap seekable: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Equal(bytes.Length, ok.BytesRead);
                Assert.Single(ok.Meshes);
                AssertMeshCleanAndFinite(ok.Meshes[0], 4, 4, ext + " at-cap seekable");
            }

            using (var msOver = new MemoryStream(bytes)) {
                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(msOver, ext, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length - 1
                });
                Assert.False(over.Ok);
                Assert.True(over.LimitExceeded, ext + " seekable cap+1 should set LimitExceeded");
                Assert.False(over.Cancelled);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Empty(over.Meshes);
                Assert.False(string.IsNullOrEmpty(over.Error));
            }

            // 2. Non-seekable stream at-cap and cap+1
            using (var msNonSeekOk = new MemoryStream(bytes)) {
                var nonSeekOk = new SpyStream(msNonSeekOk, allowSeek: false);
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(nonSeekOk, ext, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length
                });
                Assert.True(ok.Ok, ext + " at-cap non-seekable: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Equal(bytes.Length, ok.BytesRead);
                Assert.Single(ok.Meshes);
            }

            using (var msNonSeekOver = new MemoryStream(bytes)) {
                var nonSeekOver = new SpyStream(msNonSeekOver, allowSeek: false);
                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(nonSeekOver, ext, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length - 1
                });
                Assert.False(over.Ok);
                Assert.True(over.LimitExceeded, ext + " non-seekable cap+1 should set LimitExceeded");
                Assert.False(over.Cancelled);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Empty(over.Meshes);
            }

            // 3. File path upfront FileInfo check at-cap and cap+1
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string path = Path.Combine(dir, "tet" + ext);
                File.WriteAllBytes(path, bytes);

                MeshReadDiagnostics pathOk = StreamingMeshIO.ReadMeshesWithDiagnostics(path, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length
                });
                Assert.True(pathOk.Ok, ext + " at-cap path: " + pathOk.Error);
                Assert.False(pathOk.LimitExceeded);
                Assert.Equal(bytes.Length, pathOk.BytesRead);

                MeshReadDiagnostics pathOver = StreamingMeshIO.ReadMeshesWithDiagnostics(path, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length - 1
                });
                Assert.False(pathOver.Ok);
                Assert.True(pathOver.LimitExceeded);
                Assert.False(pathOver.Cancelled);
                Assert.Equal(IOCode.FileParsingError, pathOver.Result.code);
                Assert.Empty(pathOver.Meshes);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void MaxVerticesAndMaxTriangles_ExactBoundary_AcrossAllFormats(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] bytes = WriteToBytes(tet, ext, binary);

            // At vertex cap (4) and triangle cap (4) -> succeeds
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ext, new StreamingIOOptions {
                    MaxVertices = 4,
                    MaxTriangles = 4
                });
                Assert.True(ok.Ok, ext + " at vertex/tri cap: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Single(ok.Meshes);
                AssertMeshCleanAndFinite(ok.Meshes[0], 4, 4, ext + " at-cap");
            }

            // One over vertex cap (MaxVertices = 3) -> LimitExceeded
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overV = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ext, new StreamingIOOptions {
                    MaxVertices = 3,
                    MaxTriangles = 100
                });
                Assert.False(overV.Ok);
                Assert.True(overV.LimitExceeded, ext + " MaxVertices=3 should trigger LimitExceeded");
                Assert.False(overV.Cancelled);
                Assert.Equal(IOCode.FileParsingError, overV.Result.code);
                Assert.Empty(overV.Meshes);
            }

            // One over triangle cap (MaxTriangles = 3) -> LimitExceeded
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overT = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ext, new StreamingIOOptions {
                    MaxVertices = 100,
                    MaxTriangles = 3
                });
                Assert.False(overT.Ok);
                Assert.True(overT.LimitExceeded, ext + " MaxTriangles=3 should trigger LimitExceeded");
                Assert.False(overT.Cancelled);
                Assert.Equal(IOCode.FileParsingError, overT.Result.code);
                Assert.Empty(overT.Meshes);
            }
        }

        [Fact]
        public void MultiMesh_3MF_CumulativeCapsAndMerge()
        {
            DMesh3 a = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 b = MakeBox(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1));
            byte[] bytes = MakeMultiMesh3mfBytes(a, b);

            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 24
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(2, ok.Meshes.Count);
                AssertMeshCleanAndFinite(ok.Meshes[0], 8, 12, "3mf part 0");
                AssertMeshCleanAndFinite(ok.Meshes[1], 8, 12, "3mf part 1");
            }

            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics merged = StreamingMeshIO.ReadMergedMeshWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 24
                });
                Assert.True(merged.Ok, merged.Error);
                Assert.Single(merged.Meshes);
                AssertMeshCleanAndFinite(merged.Meshes[0], 16, 24, "3mf merged");
            }

            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overV = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 15,
                    MaxTriangles = 24
                });
                Assert.True(overV.LimitExceeded);
                Assert.Empty(overV.Meshes);
            }

            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overT = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 23
                });
                Assert.True(overT.LimitExceeded);
                Assert.Empty(overT.Meshes);
            }
        }

        [Fact]
        public void GltfWithExternalBuffer_PathReadEnforcesCombinedByteBudget()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                // Minimal glTF 2.0 referencing an external buffer.bin (48 bytes positions + 12 bytes indices = 60 bytes)
                byte[] bin = new byte[48 + 12];
                float[] pos = { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 };
                Buffer.BlockCopy(pos, 0, bin, 0, 48);
                ushort[] idx = { 0, 2, 1, 0, 1, 3 };
                Buffer.BlockCopy(idx, 0, bin, 48, 12);
                File.WriteAllBytes(Path.Combine(dir, "buf.bin"), bin);

                string gltf = @"{
  ""asset"": { ""version"": ""2.0"" },
  ""buffers"": [{ ""uri"": ""buf.bin"", ""byteLength"": 60 }],
  ""bufferViews"": [
    { ""buffer"": 0, ""byteOffset"": 0, ""byteLength"": 48 },
    { ""buffer"": 0, ""byteOffset"": 48, ""byteLength"": 12 }
  ],
  ""accessors"": [
    { ""bufferView"": 0, ""componentType"": 5126, ""count"": 4, ""type"": ""VEC3"" },
    { ""bufferView"": 1, ""componentType"": 5123, ""count"": 6, ""type"": ""SCALAR"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 }, ""indices"": 1 }] }]
}";
                string gltfPath = Path.Combine(dir, "model.gltf");
                File.WriteAllText(gltfPath, gltf, new UTF8Encoding(false));
                long totalBytes = new FileInfo(gltfPath).Length + bin.Length;

                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(gltfPath, new StreamingIOOptions {
                    MaxFileBytes = totalBytes
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(totalBytes, ok.BytesRead);
                Assert.Single(ok.Meshes);

                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(gltfPath, new StreamingIOOptions {
                    MaxFileBytes = totalBytes - 1
                });
                Assert.False(over.Ok);
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Empty(over.Meshes);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void Cancellation_PreCancelledAndMidStream_SetsCancelledAndReturnsNoMeshes()
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] objBytes = WriteToBytes(tet, ".obj", false);

            // 1. Pre-cancelled token on stream read, merged read, path read, and write
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();

                using (var ms = new MemoryStream(objBytes)) {
                    MeshReadDiagnostics r1 = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { Cancel = cts.Token });
                    Assert.False(r1.Ok);
                    Assert.True(r1.Cancelled);
                    Assert.False(r1.LimitExceeded);
                    Assert.Equal(IOCode.GenericReaderError, r1.Result.code);
                    Assert.Empty(r1.Meshes);

                    ms.Position = 0;
                    MeshReadDiagnostics r2 = StreamingMeshIO.ReadMergedMeshWithDiagnostics(ms, ".obj", new StreamingIOOptions { Cancel = cts.Token });
                    Assert.False(r2.Ok);
                    Assert.True(r2.Cancelled);
                    Assert.Empty(r2.Meshes);
                }

                using (var outMs = new MemoryStream()) {
                    IOWriteResult w = StreamingMeshIO.WriteMeshToStream(outMs, ".obj", tet, WriteOptions.Defaults, cts.Token);
                    Assert.Equal(IOCode.WriterError, w.code);
                    Assert.True(outMs.CanWrite);
                }

                string dir = MeshFormatTestUtil.TempDir();
                try {
                    string path = Path.Combine(dir, "tet.obj");
                    File.WriteAllBytes(path, objBytes);
                    MeshReadDiagnostics rPath = StreamingMeshIO.ReadMeshesWithDiagnostics(path, new StreamingIOOptions { Cancel = cts.Token });
                    Assert.False(rPath.Ok);
                    Assert.True(rPath.Cancelled);
                    Assert.Empty(rPath.Meshes);
                } finally {
                    Directory.Delete(dir, true);
                }
            }

            // 2. Mid-stream cancellation on read across multiple formats
            foreach (var pair in new[] { (".obj", false), (".stl", true), (".ply", true), (".g3mesh", true), (".3mf", false), (".glb", true) }) {
                byte[] bytes = WriteToBytes(tet, pair.Item1, pair.Item2);
                using (var cts = new CancellationTokenSource())
                using (var backing = new MemoryStream(bytes))
                using (var cancelling = new CancellingStream(backing, cts, 24)) {
                    MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(cancelling, pair.Item1, new StreamingIOOptions {
                        Cancel = cts.Token
                    });
                    Assert.False(diag.Ok);
                    Assert.True(diag.Cancelled, pair.Item1 + " mid-stream cancel");
                    Assert.False(diag.LimitExceeded);
                    Assert.Empty(diag.Meshes);
                    Assert.True(backing.CanRead);
                }
            }

            // 3. Mid-stream cancellation on write
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            using (var cts = new CancellationTokenSource())
            using (var backing = new MemoryStream())
            using (var cancelling = new CancellingStream(backing, cts, 32)) {
                IOWriteResult w = StreamingMeshIO.WriteMeshToStream(cancelling, ".obj", sphere, WriteOptions.Defaults, cts.Token);
                Assert.Equal(IOCode.WriterError, w.code);
                Assert.True(backing.CanWrite);
            }
        }

        [Fact]
        public void Warnings_CapturedStructuredAndCappedAtMaxWarnings()
        {
            // Recoverable OBJ warnings
            string objWithWarnings =
                "v 0 0 0\n" +
                "v 1 0 0\n" +
                "v 0 1 0\n" +
                "v 0 0 1 0.5 0.5 0.5\n" +
                "surf 0 1 2\n" +
                "F 1 2 3\n" +
                "f 1 2 3\n" +
                "f 1 3 4\n";
            using (var ms = new MemoryStream(Encoding.ASCII.GetBytes(objWithWarnings))) {
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj");
                Assert.True(diag.Ok, diag.Error);
                Assert.Single(diag.Meshes);
                Assert.True(diag.Warnings.Count >= 3, "expected OBJ warnings for surf, F, and partial colors");
                Assert.Contains(diag.Warnings, w => w.Contains("free-form"));
                Assert.Contains(diag.Warnings, w => w.Contains("upper-case"));
                Assert.Contains(diag.Warnings, w => w.Contains("colors are dropped"));
            }

            // Warning cap at StreamingMeshIO.MaxWarnings (1000) using repeated duplicate object IDs in 3MF XML
            var sb = new StringBuilder();
            sb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
            sb.Append("<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
            sb.Append("  <resources>\n");
            for (int i = 0; i < 1250; ++i) {
                sb.Append("    <object id=\"1\" type=\"model\"><mesh><vertices>" +
                    "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
                    "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>\n");
            }
            sb.Append("  </resources>\n");
            sb.Append("  <build><item objectid=\"1\"/></build>\n");
            sb.Append("</model>\n");

            byte[] zipBytes;
            using (var zipMs = new MemoryStream()) {
                using (var zip = new ZipArchive(zipMs, ZipArchiveMode.Create, leaveOpen: true)) {
                    ZipArchiveEntry rels = zip.CreateEntry("_rels/.rels");
                    using (var s = rels.Open()) {
                        byte[] relBytes = Encoding.UTF8.GetBytes(
                            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" +
                            "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n" +
                            "  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n" +
                            "</Relationships>\n");
                        s.Write(relBytes, 0, relBytes.Length);
                    }
                    ZipArchiveEntry model = zip.CreateEntry("3D/3dmodel.model");
                    using (var s = model.Open()) {
                        byte[] xmlBytes = Encoding.UTF8.GetBytes(sb.ToString());
                        s.Write(xmlBytes, 0, xmlBytes.Length);
                    }
                }
                zipBytes = zipMs.ToArray();
            }

            using (var ms = new MemoryStream(zipBytes)) {
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf");
                Assert.True(diag.Ok, diag.Error);
                Assert.Equal(StreamingMeshIO.MaxWarnings, diag.Warnings.Count);
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void TruncatedAndCorruptedStreams_NeverThrowUnhandledExceptions(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] valid = WriteToBytes(tet, ext, binary);
            var rng = new Random(20261227);

            int[] cutLengths = { 0, 1, 4, valid.Length / 4, valid.Length / 2, Math.Max(0, valid.Length - 1) };
            foreach (int cut in cutLengths) {
                byte[] truncated = new byte[Math.Min(cut, valid.Length)];
                Buffer.BlockCopy(valid, 0, truncated, 0, truncated.Length);
                AssertFuzzCaseSafe(truncated, ext);
            }

            for (int c = 0; c < 15; ++c) {
                byte[] mutated = (byte[])valid.Clone();
                int flips = 1 + rng.Next(4);
                for (int f = 0; f < flips && mutated.Length > 0; ++f) {
                    int idx = rng.Next(mutated.Length);
                    mutated[idx] ^= (byte)(1 + rng.Next(255));
                }
                if (c % 3 == 0 && mutated.Length > 8) {
                    int newLen = rng.Next(1, mutated.Length);
                    Array.Resize(ref mutated, newLen);
                }
                AssertFuzzCaseSafe(mutated, ext);
            }
        }

        static void AssertFuzzCaseSafe(byte[] payload, string ext)
        {
            using (var ms = new MemoryStream(payload)) {
                var spy = new SpyStream(ms, allowSeek: true);
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(spy, ext);
                Assert.NotNull(diag);
                Assert.NotNull(diag.Meshes);
                Assert.NotNull(diag.Warnings);
                Assert.NotNull(diag.Error);
                Assert.True(spy.CanRead);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);
                if (diag.Ok) {
                    foreach (DMesh3 m in diag.Meshes) {
                        AssertStructuralValidity(m);
                        foreach (int vid in m.VertexIndices()) {
                            Vector3d v = m.GetVertex(vid);
                            Assert.True(MathUtil.IsFinite(v.x) && MathUtil.IsFinite(v.y) && MathUtil.IsFinite(v.z));
                        }
                    }
                } else {
                    Assert.Empty(diag.Meshes);
                    Assert.False(string.IsNullOrEmpty(diag.Error));
                }
            }
        }

        static void AssertStructuralValidity(DMesh3 mesh)
        {
            int nv = mesh.MaxVertexID;
            Assert.Equal(3 * nv, mesh.VerticesBuffer.size);
            if (mesh.HasVertexNormals) Assert.Equal(3 * nv, mesh.NormalsBuffer.size);
            if (mesh.HasVertexColors) Assert.Equal(3 * nv, mesh.ColorsBuffer.size);
            if (mesh.HasVertexUVs) Assert.Equal(2 * nv, mesh.UVBuffer.size);
            if (mesh.HasTriangleGroups) Assert.Equal(mesh.MaxTriangleID, mesh.GroupsBuffer.size);
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                Assert.True(mesh.IsVertex(tv.a) && mesh.IsVertex(tv.b) && mesh.IsVertex(tv.c));
                Assert.True(tv.a != tv.b && tv.b != tv.c && tv.a != tv.c);
                Index3i te = mesh.GetTriEdges(t);
                for (int j = 0; j < 3; ++j) {
                    Assert.True(mesh.IsEdge(te[j]));
                    Index2i ev = mesh.GetEdgeV(te[j]), et = mesh.GetEdgeT(te[j]);
                    Assert.True(IndexUtil.same_pair_unordered(tv[j], tv[(j + 1) % 3], ev.a, ev.b));
                    Assert.True(et.a == t || et.b == t);
                }
            }
            foreach (int e in mesh.EdgeIndices()) {
                Index2i et = mesh.GetEdgeT(e);
                Assert.True(mesh.IsTriangle(et.a) && (et.b == DMesh3.InvalidID || mesh.IsTriangle(et.b)));
            }
        }

        [Fact]
        public void Determinism_RepeatedReadsAndWritesProduceIdenticalResults()
        {
            DMesh3 a = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 b = MakeBox(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1));
            byte[] threeMf = MakeMultiMesh3mfBytes(a, b);

            MeshReadDiagnostics d1, d2;
            using (var s1 = new MemoryStream(threeMf))
                d1 = StreamingMeshIO.ReadMergedMeshWithDiagnostics(s1, ".3mf");
            using (var s2 = new MemoryStream(threeMf))
                d2 = StreamingMeshIO.ReadMergedMeshWithDiagnostics(s2, ".3mf");

            Assert.True(d1.Ok && d2.Ok);
            Assert.Equal(d1.BytesRead, d2.BytesRead);
            Assert.Equal(d1.Warnings, d2.Warnings);
            Assert.Single(d1.Meshes);
            Assert.Single(d2.Meshes);
            Assert.Equal(d1.Meshes[0].VertexCount, d2.Meshes[0].VertexCount);
            Assert.Equal(d1.Meshes[0].TriangleCount, d2.Meshes[0].TriangleCount);
            foreach (int vid in d1.Meshes[0].VertexIndices())
                Assert.Equal(d1.Meshes[0].GetVertex(vid), d2.Meshes[0].GetVertex(vid));
            foreach (int tid in d1.Meshes[0].TriangleIndices())
                Assert.Equal(d1.Meshes[0].GetTriangle(tid), d2.Meshes[0].GetTriangle(tid));

            byte[] w1 = WriteToBytes(d1.Meshes[0], ".g3mesh", true);
            byte[] w2 = WriteToBytes(d2.Meshes[0], ".g3mesh", true);
            Assert.Equal(w1, w2);
        }

        [Fact]
        public void Validation_NullInvalidOptionsAndErrorPaths()
        {
            DMesh3 tet = MakeTetrahedron();
            using (var ms = new MemoryStream()) {
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics((string)null!));
                Assert.Throws<ArgumentException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics("   "));
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics((Stream)null!, ".obj"));
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics(ms, null!));
                Assert.Throws<ArgumentException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics(ms, "  "));

                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.ReadMergedMeshWithDiagnostics((string)null!));
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.ReadMergedMeshWithDiagnostics((Stream)null!, ".obj"));

                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.WriteMeshToStream(null!, ".obj", tet));
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.WriteMeshToStream(ms, null!, tet));
                Assert.Throws<ArgumentException>(() => StreamingMeshIO.WriteMeshToStream(ms, "", tet));
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.WriteMeshToStream(ms, ".obj", null!));

                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxFileBytes = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxVertices = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxTriangles = -1 }));

                // Unknown format
                MeshReadDiagnostics unknown = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".unknown_fmt");
                Assert.False(unknown.Ok);
                Assert.Equal(IOCode.UnknownFormatError, unknown.Result.code);
                Assert.Empty(unknown.Meshes);

                IOWriteResult unknownWrite = StreamingMeshIO.WriteMeshToStream(ms, ".unknown_fmt", tet);
                Assert.Equal(IOCode.UnknownFormatError, unknownWrite.code);
            }

            // Unreadable / unwritable streams
            using (var unreadable = new NonReadableStream()) {
                MeshReadDiagnostics r = StreamingMeshIO.ReadMeshesWithDiagnostics(unreadable, ".obj");
                Assert.False(r.Ok);
                Assert.Equal(IOCode.FileAccessError, r.Result.code);
            }
            using (var unwritable = new NonWritableStream()) {
                IOWriteResult w = StreamingMeshIO.WriteMeshToStream(unwritable, ".obj", tet);
                Assert.Equal(IOCode.WriterError, w.code);
            }

            // Missing file & no-extension path
            MeshReadDiagnostics noExt = StreamingMeshIO.ReadMeshesWithDiagnostics("mesh_without_ext");
            Assert.False(noExt.Ok);
            Assert.Equal(IOCode.InvalidFilenameError, noExt.Result.code);

            MeshReadDiagnostics missing = StreamingMeshIO.ReadMeshesWithDiagnostics(
                Path.Combine(Path.GetTempPath(), "missing_" + Guid.NewGuid().ToString("N") + ".obj"));
            Assert.False(missing.Ok);
            Assert.Equal(IOCode.FileAccessError, missing.Result.code);
        }
    }
}
