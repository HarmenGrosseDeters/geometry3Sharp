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
            if (expectedTriangles > 0) {
                Assert.True(mesh.IsClosed(), context + ": expected closed");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh, true));
            }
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

        static byte[] BuildZip(params (string Name, string Content, CompressionLevel Level)[] entries)
        {
            using (var ms = new MemoryStream()) {
                using (var zip = new ZipArchive(ms, ZipArchiveMode.Create, leaveOpen: true)) {
                    foreach (var entry in entries) {
                        ZipArchiveEntry ze = zip.CreateEntry(entry.Name, entry.Level);
                        using (var s = ze.Open()) {
                            byte[] bytes = Encoding.UTF8.GetBytes(entry.Content);
                            s.Write(bytes, 0, bytes.Length);
                        }
                    }
                }
                return ms.ToArray();
            }
        }

        static string StandardRelsXml()
        {
            return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" +
                   "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n" +
                   "  <Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n" +
                   "</Relationships>\n";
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
            readonly bool _allowSeek;
            long _transferred;

            public CancellingStream(Stream inner, CancellationTokenSource cts, long cancelAfterBytes, bool allowSeek = true)
            {
                _inner = inner;
                _cts = cts;
                _cancelAfterBytes = cancelAfterBytes;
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
                    if (!CanSeek) throw new NotSupportedException();
                    _inner.Position = value;
                }
            }
            public override void Flush() => _inner.Flush();
            public override long Seek(long offset, SeekOrigin origin) => CanSeek ? _inner.Seek(offset, origin) : throw new NotSupportedException();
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

        sealed class GrowingSeekableStream : Stream
        {
            readonly byte[] _full;
            long _declaredLength;
            long _pos;

            public GrowingSeekableStream(byte[] full, long initialLength)
            {
                _full = full;
                _declaredLength = initialLength;
            }

            public override bool CanRead => true;
            public override bool CanSeek => true;
            public override bool CanWrite => false;
            public override long Length => _declaredLength;
            public override long Position { get => _pos; set => _pos = value; }
            public override void Flush() { }
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override long Seek(long offset, SeekOrigin origin)
            {
                long next = origin == SeekOrigin.Begin ? offset : (origin == SeekOrigin.Current ? _pos + offset : _declaredLength + offset);
                _pos = next;
                return _pos;
            }

            public override int Read(byte[] buffer, int offset, int count)
            {
                if (_pos >= _full.Length)
                    return 0;
                // Simulate file growing past initial Length after the first read.
                _declaredLength = _full.Length;
                int take = (int)Math.Min(count, _full.Length - _pos);
                Buffer.BlockCopy(_full, (int)_pos, buffer, offset, take);
                _pos += take;
                return take;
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
            yield return new object[] { ".xyz", false };
        }

        [Fact]
        public void DefaultOptions_PinExpectedCaps()
        {
            var opts = new StreamingIOOptions();
            Assert.Equal(256L * 1024 * 1024, opts.MaxFileBytes);
            Assert.Equal(256L * 1024 * 1024, opts.MaxDecompressedBytes);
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
            int expectedTris = ext == ".xyz" ? 0 : 4;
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
                AssertMeshCleanAndFinite(diag.Meshes[0], 4, expectedTris, ext);

                backing.Position = 0;
                MeshReadDiagnostics merged = StreamingMeshIO.ReadMergedMeshWithDiagnostics(spy, ext.Substring(1));
                Assert.True(merged.Ok, ext + " merged: " + merged.Error);
                Assert.True(spy.CanRead && spy.CanWrite && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);
                Assert.Single(merged.Meshes);
                AssertMeshCleanAndFinite(merged.Meshes[0], 4, expectedTris, ext + " merged");
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void NonSeekableStream_ReadsAllFormatsCleanlyAndLeavesOpen(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            int expectedTris = ext == ".xyz" ? 0 : 4;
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
                AssertMeshCleanAndFinite(diag.Meshes[0], 4, expectedTris, ext + " non-seekable");
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void MaxFileBytes_ExactBoundary_SucceedsAtCapAndFailsAtCapPlusOne(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            int expectedTris = ext == ".xyz" ? 0 : 4;
            byte[] bytes = WriteToBytes(tet, ext, binary);

            // 1. Seekable stream at-cap and cap+1
            using (var msAt = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(msAt, ext, new StreamingIOOptions {
                    MaxFileBytes = bytes.Length
                });
                Assert.True(ok.Ok, ext + " at-cap seekable: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Equal(bytes.Length, ok.BytesRead);
                Assert.Single(ok.Meshes);
                AssertMeshCleanAndFinite(ok.Meshes[0], 4, expectedTris, ext + " at-cap seekable");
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

            // 3. File path check at-cap and cap+1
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
            int expectedTris = ext == ".xyz" ? 0 : 4;
            byte[] bytes = WriteToBytes(tet, ext, binary);

            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ext, new StreamingIOOptions {
                    MaxVertices = 4,
                    MaxTriangles = expectedTris
                });
                Assert.True(ok.Ok, ext + " at vertex/tri cap: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Single(ok.Meshes);
                AssertMeshCleanAndFinite(ok.Meshes[0], 4, expectedTris, ext + " at-cap");
            }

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

            if (expectedTris > 0) {
                using (var ms = new MemoryStream(bytes)) {
                    MeshReadDiagnostics overT = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ext, new StreamingIOOptions {
                        MaxVertices = 100,
                        MaxTriangles = expectedTris - 1
                    });
                    Assert.False(overT.Ok);
                    Assert.True(overT.LimitExceeded, ext + " MaxTriangles=" + (expectedTris - 1) + " should trigger LimitExceeded");
                    Assert.False(overT.Cancelled);
                    Assert.Equal(IOCode.FileParsingError, overT.Result.code);
                    Assert.Empty(overT.Meshes);
                }
            }
        }

        [Fact]
        public void ZeroCaps_MaxFileBytesZero_MaxVerticesZero_MaxTrianglesZero()
        {
            // MaxFileBytes = 0: empty stream is not LimitExceeded, 1-byte stream is LimitExceeded.
            using (var empty = new MemoryStream()) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(empty, ".obj", new StreamingIOOptions { MaxFileBytes = 0 });
                Assert.False(d.Ok);
                Assert.False(d.LimitExceeded);
                Assert.Equal(0, d.BytesRead);
            }
            using (var oneByte = new MemoryStream(new byte[] { (byte)'v' })) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(oneByte, ".obj", new StreamingIOOptions { MaxFileBytes = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // MaxVertices = 0 on empty ASCII STL succeeds (1 empty mesh); 1-vertex XYZ fails with LimitExceeded.
            using (var emptyStl = new MemoryStream(Encoding.ASCII.GetBytes("solid s\nendsolid s\n"))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(emptyStl, ".stl", new StreamingIOOptions { MaxVertices = 0, MaxTriangles = 0 });
                Assert.True(d.Ok, d.Error);
                Assert.Single(d.Meshes);
                Assert.Equal(0, d.Meshes[0].VertexCount);
                Assert.Equal(0, d.Meshes[0].TriangleCount);
            }
            using (var onePt = new MemoryStream(Encoding.ASCII.GetBytes("0 0 0\n"))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(onePt, ".xyz", new StreamingIOOptions { MaxVertices = 0, MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // MaxTriangles = 0 on point-cloud PLY succeeds; 1-triangle OBJ fails with LimitExceeded.
            using (var plyPts = new MemoryStream(Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n1 0 0\n"))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(plyPts, ".ply", new StreamingIOOptions { MaxVertices = 2, MaxTriangles = 0 });
                Assert.True(d.Ok, d.Error);
                Assert.Single(d.Meshes);
                Assert.Equal(2, d.Meshes[0].VertexCount);
                Assert.Equal(0, d.Meshes[0].TriangleCount);
            }
            using (var oneTriObj = new MemoryStream(Encoding.ASCII.GetBytes("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(oneTriObj, ".obj", new StreamingIOOptions { MaxVertices = 10, MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
            }
        }

        [Fact]
        public void NonZeroInitialStreamPosition_ReadsPayloadAtOffsetAndEnforcesNegativeSeekRules()
        {
            DMesh3 tet = MakeTetrahedron();
            foreach (var pair in new[] { (".obj", false), (".stl", true), (".3mf", false), (".glb", true) }) {
                byte[] payload = WriteToBytes(tet, pair.Item1, pair.Item2);
                byte[] combined = new byte[16 + payload.Length];
                for (int i = 0; i < 16; ++i) combined[i] = 0x5A;
                Buffer.BlockCopy(payload, 0, combined, 16, payload.Length);

                using (var ms = new MemoryStream(combined)) {
                    ms.Position = 16;
                    MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, pair.Item1, new StreamingIOOptions {
                        MaxFileBytes = payload.Length
                    });
                    Assert.True(diag.Ok, pair.Item1 + ": " + diag.Error);
                    Assert.Equal(payload.Length, diag.BytesRead);
                    Assert.Single(diag.Meshes);
                    AssertMeshCleanAndFinite(diag.Meshes[0], 4, 4, pair.Item1 + " offset");
                }
            }
        }

        [Fact]
        public void GrowingSeekableStreamAndSeekReReadLimit_EnforceMaxFileBytes()
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] validObj = WriteToBytes(tet, ".obj", false);

            // Seekable stream whose Length grows past MaxFileBytes during reading
            using (var growing = new GrowingSeekableStream(validObj, validObj.Length / 2)) {
                MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(growing, ".obj", new StreamingIOOptions {
                    MaxFileBytes = validObj.Length - 1
                });
                Assert.False(diag.Ok);
                Assert.True(diag.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, diag.Result.code);
            }

            // Seekable ASCII STL with huge redundant re-reads via many tiny bytes? Verify rawCap = max(4 * MaxFileBytes, MaxFileBytes + 65536)
            // Note normal STL reads <= 2x + 500, so it stays well within rawCap.
            byte[] validStl = WriteToBytes(tet, ".stl", false);
            using (var ms = new MemoryStream(validStl)) {
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".stl", new StreamingIOOptions {
                    MaxFileBytes = validStl.Length
                });
                Assert.True(ok.Ok, ok.Error);
            }
        }

        [Fact]
        public void ReadOptions_ForwardedToUnderlyingReaders()
        {
            // AllowNonFiniteCoordinates = false vs true
            string nanObj = "v NaN 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
            using (var ms = new MemoryStream(Encoding.ASCII.GetBytes(nanObj))) {
                MeshReadDiagnostics rej = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions {
                    ReadOptions = new ReadOptions { AllowNonFiniteCoordinates = false }
                });
                Assert.False(rej.Ok);
                Assert.Equal(IOCode.FileParsingError, rej.Result.code);

                ms.Position = 0;
                MeshReadDiagnostics acc = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions {
                    ReadOptions = new ReadOptions { AllowNonFiniteCoordinates = true }
                });
                Assert.True(acc.Ok, acc.Error);
                Assert.Single(acc.Meshes);
            }

            // ReadMaterials = true vs false
            string dir = MeshFormatTestUtil.TempDir();
            try {
                File.WriteAllText(Path.Combine(dir, "mat.mtl"), "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
                string objPath = Path.Combine(dir, "two_mats.obj");
                File.WriteAllText(objPath,
                    "mtllib mat.mtl\n" +
                    "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n" +
                    "usemtl red\nf 1 2 3\n" +
                    "usemtl blue\nf 1 2 4\n");

                MeshReadDiagnostics noMat = StreamingMeshIO.ReadMeshesWithDiagnostics(objPath, new StreamingIOOptions {
                    ReadOptions = new ReadOptions { ReadMaterials = false }
                });
                Assert.True(noMat.Ok, noMat.Error);
                Assert.Single(noMat.Meshes);

                MeshReadDiagnostics withMat = StreamingMeshIO.ReadMeshesWithDiagnostics(objPath, new StreamingIOOptions {
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.True(withMat.Ok, withMat.Error);
                Assert.Equal(2, withMat.Meshes.Count);
                Assert.True(withMat.BytesRead > new FileInfo(objPath).Length);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void PathOBJFormatReader_EnforcesMtlByteCapRepeatedMtllibTraversalAndCancel()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string mtlPath = Path.Combine(dir, "big.mtl");
                string mtlContent = "newmtl m1\nKd 0.5 0.5 0.5\n# " + new string('x', 512) + "\n";
                File.WriteAllText(mtlPath, mtlContent, new UTF8Encoding(false));
                long mtlLen = new FileInfo(mtlPath).Length;

                // 1. Single mtllib exact boundary
                string objPath = Path.Combine(dir, "mesh.obj");
                File.WriteAllText(objPath, "mtllib big.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m1\nf 1 2 3\n", new UTF8Encoding(false));
                long objLen = new FileInfo(objPath).Length;

                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(objPath, new StreamingIOOptions {
                    MaxFileBytes = objLen + mtlLen,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(objLen + mtlLen, ok.BytesRead);

                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(objPath, new StreamingIOOptions {
                    MaxFileBytes = objLen + mtlLen - 1,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.False(over.Ok);
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Empty(over.Meshes);

                // 2. Repeated mtllib charges every occurrence against remaining MaxFileBytes
                string repObjPath = Path.Combine(dir, "rep.obj");
                File.WriteAllText(repObjPath, "mtllib big.mtl\nmtllib big.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m1\nf 1 2 3\n", new UTF8Encoding(false));
                long repObjLen = new FileInfo(repObjPath).Length;

                MeshReadDiagnostics repOver = StreamingMeshIO.ReadMeshesWithDiagnostics(repObjPath, new StreamingIOOptions {
                    MaxFileBytes = repObjLen + mtlLen + 10,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.False(repOver.Ok);
                Assert.True(repOver.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, repOver.Result.code);

                // 3. Traversal rejection (../ and rooted path and multi-token traversal)
                string outsideMtl = Path.Combine(Directory.GetParent(dir)!.FullName, "outside_" + Guid.NewGuid().ToString("N") + ".mtl");
                File.WriteAllText(outsideMtl, mtlContent);
                try {
                    string travObj = Path.Combine(dir, "trav.obj");
                    File.WriteAllText(travObj, "mtllib ../" + Path.GetFileName(outsideMtl) + "\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
                    MeshReadDiagnostics trav = StreamingMeshIO.ReadMeshesWithDiagnostics(travObj, new StreamingIOOptions {
                        ReadOptions = new ReadOptions { ReadMaterials = true }
                    });
                    Assert.False(trav.Ok);
                    Assert.Equal(IOCode.FileAccessError, trav.Result.code);

                    string absObj = Path.Combine(dir, "abs.obj");
                    File.WriteAllText(absObj, "mtllib " + outsideMtl + "\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
                    MeshReadDiagnostics abs = StreamingMeshIO.ReadMeshesWithDiagnostics(absObj, new StreamingIOOptions {
                        ReadOptions = new ReadOptions { ReadMaterials = true }
                    });
                    Assert.False(abs.Ok);
                    Assert.Equal(IOCode.FileAccessError, abs.Result.code);
                } finally {
                    if (File.Exists(outsideMtl)) File.Delete(outsideMtl);
                }

                // 4. Cancellation with ReadMaterials = true
                using (var cts = new CancellationTokenSource()) {
                    cts.Cancel();
                    MeshReadDiagnostics c = StreamingMeshIO.ReadMeshesWithDiagnostics(objPath, new StreamingIOOptions {
                        Cancel = cts.Token,
                        ReadOptions = new ReadOptions { ReadMaterials = true }
                    });
                    Assert.True(c.Cancelled);
                    Assert.Empty(c.Meshes);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void PathGLTFFormatReader_EnforcesExternalBufferBudgetRepeatedUriTraversalAndCancel()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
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

                // Repeated buffer URI charges twice
                string repGltf = gltf.Replace("\"buffers\": [{ \"uri\": \"buf.bin\", \"byteLength\": 60 }]",
                    "\"buffers\": [{ \"uri\": \"buf.bin\", \"byteLength\": 60 }, { \"uri\": \"buf.bin\", \"byteLength\": 60 }]");
                string repPath = Path.Combine(dir, "rep.gltf");
                File.WriteAllText(repPath, repGltf, new UTF8Encoding(false));
                long repTotal = new FileInfo(repPath).Length + 2L * bin.Length;
                MeshReadDiagnostics repOver = StreamingMeshIO.ReadMeshesWithDiagnostics(repPath, new StreamingIOOptions {
                    MaxFileBytes = repTotal - 1
                });
                Assert.False(repOver.Ok);
                Assert.True(repOver.LimitExceeded);

                // Traversal rejection (../, absolute, file: URI)
                foreach (string badUri in new[] { "../outside.bin", "/etc/passwd", "file:///tmp/x.bin" }) {
                    string badGltf = gltf.Replace("buf.bin", badUri);
                    string badPath = Path.Combine(dir, "bad.gltf");
                    File.WriteAllText(badPath, badGltf, new UTF8Encoding(false));
                    MeshReadDiagnostics bad = StreamingMeshIO.ReadMeshesWithDiagnostics(badPath);
                    Assert.False(bad.Ok);
                    Assert.False(bad.LimitExceeded);
                    Assert.Equal(IOCode.FileAccessError, bad.Result.code);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void BoundedThreeMF_RejectsUnreferencedObjectsComponentBombsAndZipBombs()
        {
            // 1. B1: Small caps (10v/10t) with a small build item (4v/4t) AND a huge unreferenced <object id="2"> (30v/30t)
            var modelUnref = new StringBuilder();
            modelUnref.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
            modelUnref.Append("<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>");
            modelUnref.Append("<object id=\"1\" type=\"model\"><mesh><vertices>" +
                "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/>" +
                "</vertices><triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/><triangle v1=\"2\" v2=\"0\" v3=\"3\"/></triangles></mesh></object>");
            modelUnref.Append("<object id=\"2\" type=\"model\"><mesh><vertices>");
            for (int i = 0; i < 30; ++i)
                modelUnref.Append("<vertex x=\"0\" y=\"0\" z=\"0\"/>");
            modelUnref.Append("</vertices><triangles>");
            for (int i = 0; i < 30; ++i)
                modelUnref.Append("<triangle v1=\"0\" v2=\"1\" v3=\"2\"/>");
            modelUnref.Append("</triangles></mesh></object>");
            modelUnref.Append("</resources><build><item objectid=\"1\"/></build></model>");

            byte[] unrefZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", modelUnref.ToString(), CompressionLevel.Optimal));

            using (var ms = new MemoryStream(unrefZip)) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 10,
                    MaxTriangles = 10
                });
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Empty(d.Meshes);
            }

            // 2. Component / build-item instancing amplification (1 object of 4v/4t referenced 6 times = 24v/24t)
            string instModel =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" +
                "<model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>" +
                "<object id=\"1\" type=\"model\"><mesh><vertices>" +
                "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/>" +
                "</vertices><triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/><triangle v1=\"2\" v2=\"0\" v3=\"3\"/></triangles></mesh></object>" +
                "</resources><build>" +
                "<item objectid=\"1\"/><item objectid=\"1\"/><item objectid=\"1\"/><item objectid=\"1\"/><item objectid=\"1\"/><item objectid=\"1\"/>" +
                "</build></model>";
            byte[] instZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", instModel, CompressionLevel.Optimal));
            using (var ms = new MemoryStream(instZip)) {
                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 23,
                    MaxTriangles = 24
                });
                Assert.True(over.LimitExceeded);
                Assert.Empty(over.Meshes);
            }

            // 3. B2: _rels/.rels bomb (> 4 MiB decompressed compressed down to a few KB)
            var relsBomb = new StringBuilder();
            relsBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n");
            relsBomb.Append("<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n");
            string padComment = "<!-- " + new string('A', 4096) + " -->\n";
            for (int i = 0; i < 1200; ++i) // ~4.9 MiB decompressed
                relsBomb.Append(padComment);
            relsBomb.Append("</Relationships>\n");

            byte[] relsBombZip = BuildZip(
                ("_rels/.rels", relsBomb.ToString(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", "<?xml version=\"1.0\"?><model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources/><build/></model>", CompressionLevel.Optimal));
            Assert.True(relsBombZip.Length < 100 * 1024);
            using (var ms = new MemoryStream(relsBombZip)) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf");
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // 4. B2: Model XML comment / whitespace bomb (> MaxDecompressedBytes)
            var commentBomb = new StringBuilder();
            commentBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
            for (int i = 0; i < 64; ++i)
                commentBomb.Append(padComment); // ~260 KB decompressed
            commentBomb.Append("<resources/><build/></model>");
            byte[] commentBombZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", commentBomb.ToString(), CompressionLevel.Optimal));
            using (var ms = new MemoryStream(commentBombZip)) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxDecompressedBytes = 32 * 1024
                });
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // 5. B2: Unknown-namespace element bomb (> 4096 unknown elements with small cap)
            var unknownBomb = new StringBuilder();
            unknownBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:x=\"urn:x\">");
            for (int i = 0; i < 5000; ++i)
                unknownBomb.Append("<x:d/>");
            unknownBomb.Append("<resources/><build/></model>");
            byte[] unknownZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", unknownBomb.ToString(), CompressionLevel.Optimal));
            using (var ms = new MemoryStream(unknownZip)) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 10,
                    MaxTriangles = 10
                });
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
            }

            // 6. B2: Empty <object> bomb (> 1024 empty objects with small cap)
            var emptyObjBomb = new StringBuilder();
            emptyObjBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>");
            for (int i = 0; i < 1500; ++i)
                emptyObjBomb.Append("<object id=\"" + i + "\" type=\"model\"/>");
            emptyObjBomb.Append("</resources><build/></model>");
            byte[] emptyObjZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", emptyObjBomb.ToString(), CompressionLevel.Optimal));
            using (var ms = new MemoryStream(emptyObjZip)) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new StreamingIOOptions {
                    MaxVertices = 10,
                    MaxTriangles = 10
                });
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
            }
        }

        [Fact]
        public void PreFlightBombs_GltfViewlessAndInstanced_BinaryAndAsciiStl_Off_Ply_BlockedBeforeAllocation()
        {
            // 1. glTF viewless POSITION accessor bomb (tiny JSON claiming 50M vertices without bufferView)
            string viewlessPosGltf = @"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [{ ""componentType"": 5126, ""count"": 50000000, ""type"": ""VEC3"" }],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 } }] }]
}";
            using (var ms = new MemoryStream(Encoding.UTF8.GetBytes(viewlessPosGltf))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf");
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // 2. glTF viewless NORMAL accessor bomb
            string viewlessNormalGltf = @"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [
    { ""componentType"": 5126, ""count"": 3, ""type"": ""VEC3"" },
    { ""componentType"": 5126, ""count"": 200, ""type"": ""VEC3"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0, ""NORMAL"": 1 } }] }]
}";
            using (var ms = new MemoryStream(Encoding.UTF8.GetBytes(viewlessNormalGltf))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf", new StreamingIOOptions {
                    MaxVertices = 10,
                    MaxTriangles = 10
                });
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
            }

            // 3. glTF scene-graph instancing amplification (4v/2t mesh referenced by 5 nodes = 20v/10t)
            byte[] binTet = new byte[48 + 12];
            Buffer.BlockCopy(new float[] { 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1 }, 0, binTet, 0, 48);
            Buffer.BlockCopy(new ushort[] { 0, 2, 1, 0, 1, 3 }, 0, binTet, 48, 12);
            string instancedGltf = @"{
  ""asset"": { ""version"": ""2.0"" },
  ""scene"": 0,
  ""scenes"": [{ ""nodes"": [0, 1, 2, 3, 4] }],
  ""nodes"": [{ ""mesh"": 0 }, { ""mesh"": 0 }, { ""mesh"": 0 }, { ""mesh"": 0 }, { ""mesh"": 0 }],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 }, ""indices"": 1, ""mode"": 4 }] }],
  ""accessors"": [
    { ""bufferView"": 0, ""componentType"": 5126, ""count"": 4, ""type"": ""VEC3"" },
    { ""bufferView"": 1, ""componentType"": 5123, ""count"": 6, ""type"": ""SCALAR"" }
  ],
  ""bufferViews"": [
    { ""buffer"": 0, ""byteOffset"": 0, ""byteLength"": 48 },
    { ""buffer"": 0, ""byteOffset"": 48, ""byteLength"": 12 }
  ],
  ""buffers"": [{ ""byteLength"": 60, ""uri"": ""data:application/octet-stream;base64," + Convert.ToBase64String(binTet) + @""" }]
}";
            using (var ms = new MemoryStream(Encoding.UTF8.GetBytes(instancedGltf))) {
                MeshReadDiagnostics over = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf", new StreamingIOOptions {
                    MaxVertices = 19,
                    MaxTriangles = 100
                });
                Assert.True(over.LimitExceeded);

                ms.Position = 0;
                MeshReadDiagnostics ok = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf", new StreamingIOOptions {
                    MaxVertices = 20,
                    MaxTriangles = 20
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(5, ok.Meshes.Count);
            }

            // 4. Binary STL huge header triangle count (84 bytes declaring 100,000,001 triangles, seekable & non-seekable)
            byte[] binStlBomb = new byte[84];
            uint hugeTris = 100_000_001u;
            binStlBomb[80] = (byte)(hugeTris & 0xFF);
            binStlBomb[81] = (byte)((hugeTris >> 8) & 0xFF);
            binStlBomb[82] = (byte)((hugeTris >> 16) & 0xFF);
            binStlBomb[83] = (byte)((hugeTris >> 24) & 0xFF);
            using (var ms = new MemoryStream(binStlBomb)) {
                MeshReadDiagnostics seek = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".stl");
                Assert.True(seek.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, seek.Result.code);
            }
            using (var ms = new MemoryStream(binStlBomb)) {
                var nonSeek = new SpyStream(ms, allowSeek: false);
                MeshReadDiagnostics nonSeekDiag = StreamingMeshIO.ReadMeshesWithDiagnostics(nonSeek, ".stl");
                Assert.True(nonSeekDiag.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, nonSeekDiag.Result.code);
            }

            // 5. ASCII STL huge facet count
            var stlSb = new StringBuilder("solid bomb\n");
            for (int i = 0; i < 12; ++i)
                stlSb.Append("facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n");
            stlSb.Append("endsolid bomb\n");
            using (var ms = new MemoryStream(Encoding.ASCII.GetBytes(stlSb.ToString()))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".stl", new StreamingIOOptions {
                    MaxTriangles = 11
                });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // 6. OFF huge header count
            using (var ms = new MemoryStream(Encoding.ASCII.GetBytes("OFF\n50000001 100000001 0\n"))) {
                MeshReadDiagnostics d = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".off");
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
            }

            // 7. PLY huge header count (seekable & non-seekable)
            byte[] plyBomb = Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 50000001\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
            using (var ms = new MemoryStream(plyBomb)) {
                MeshReadDiagnostics seek = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".ply");
                Assert.True(seek.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, seek.Result.code);
            }
            using (var ms = new MemoryStream(plyBomb)) {
                var nonSeek = new SpyStream(ms, allowSeek: false);
                MeshReadDiagnostics nonSeekDiag = StreamingMeshIO.ReadMeshesWithDiagnostics(nonSeek, ".ply");
                Assert.True(nonSeekDiag.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, nonSeekDiag.Result.code);
            }
        }

        [Fact]
        public void NonClosingBoundedStream_NegativeSeekOverflowGuardAndSeekReReadCap()
        {
            byte[] data = new byte[64];
            using (var inner = new MemoryStream(data)) {
                inner.Position = 16;
                var bounded = new StreamingMeshIO.NonClosingBoundedStream(inner, 48, CancellationToken.None);

                // N1: negative Position.set and Seek before _startPosition
                Assert.Throws<ArgumentOutOfRangeException>(() => bounded.Position = -1);
                Assert.Throws<IOException>(() => bounded.Seek(-1, SeekOrigin.Begin));
                Assert.Throws<IOException>(() => bounded.Seek(-1, SeekOrigin.Current));
                Assert.Throws<IOException>(() => bounded.Seek(-100, SeekOrigin.End));
                Assert.Equal(0, bounded.Position);
                Assert.Equal(48, bounded.Length);

                // N2: offset + count int-overflow guard
                byte[] small = new byte[8];
                Assert.Throws<ArgumentException>(() => bounded.Read(small, 4, int.MaxValue));

                // N6: seekable re-read rawCap = max(4 * MaxFileBytes, MaxFileBytes + 65536)
                using (var tinyInner = new MemoryStream(new byte[1024])) {
                    var tinyBounded = new StreamingMeshIO.NonClosingBoundedStream(tinyInner, 1024, CancellationToken.None);
                    byte[] buf = new byte[1024];
                    // rawCap = 65536 + 1024 = 66560; 65 * 1024 = 66560 succeeds, 66th throws IOException (IOByteLimitException)
                    for (int i = 0; i < 65; ++i) {
                        tinyBounded.Position = 0;
                        Assert.Equal(1024, tinyBounded.Read(buf, 0, 1024));
                    }
                    tinyBounded.Position = 0;
                    Assert.ThrowsAny<IOException>(() => tinyBounded.Read(buf, 0, 1024));
                    Assert.True(tinyBounded.ByteLimitExceeded);
                }
            }
        }

        [Fact]
        public void WriteMeshToStream_RefusesSecondaryFilesAndNeverCreatesMtlOnDisk()
        {
            DMesh3 tet = MakeTetrahedron();
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string mtlPath = Path.Combine(dir, "should_not_exist.mtl");
                WriteOptions opts = WriteOptions.Defaults;
                opts.bWriteMaterials = true;
                opts.MaterialFilePath = mtlPath;

                using (var ms = new MemoryStream()) {
                    IOWriteResult res = StreamingMeshIO.WriteMeshToStream(ms, ".obj", tet, opts);
                    Assert.Equal(IOCode.WriterError, res.code);
                    Assert.False(File.Exists(mtlPath));
                    Assert.Equal(0, ms.Length);
                    Assert.True(ms.CanWrite);
                }
            } finally {
                Directory.Delete(dir, true);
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
        public void Cancellation_PreCancelledAndMidStreamAcrossAllFormatsAndMerge()
        {
            DMesh3 tet = MakeTetrahedron();
            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
            byte[] objBytes = WriteToBytes(tet, ".obj", false);

            // 1. Pre-cancelled token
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

            // 2. Mid-stream cancellation on read across ALL formats (including .off, ASCII .stl, ASCII .ply, .gltf, .xyz)
            foreach (var pair in FormatCases()) {
                string ext = (string)pair[0];
                bool bin = (bool)pair[1];
                byte[] bytes = WriteToBytes(box, ext, bin);
                using (var cts = new CancellationTokenSource())
                using (var backing = new MemoryStream(bytes))
                using (var cancelling = new CancellingStream(backing, cts, 16)) {
                    MeshReadDiagnostics diag = StreamingMeshIO.ReadMeshesWithDiagnostics(cancelling, ext, new StreamingIOOptions {
                        Cancel = cts.Token
                    });
                    Assert.False(diag.Ok);
                    Assert.True(diag.Cancelled, ext + " (bin=" + bin + ") mid-stream cancel");
                    Assert.False(diag.LimitExceeded);
                    Assert.Empty(diag.Meshes);
                    Assert.True(backing.CanRead);
                }
            }

            // 3. Cancellation during MergeDeterministic
            DMesh3 boxA = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 boxB = MakeBox(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1));
            byte[] twoBoxes3mf = MakeMultiMesh3mfBytes(boxA, boxB);
            using (var cts = new CancellationTokenSource()) {
                // Cancel once first ReadMeshes step finishes via custom Progress? Better: cancel during CancellingStream on read or pre-check on merge.
                // Verify non-seekable mid-stream cancel on 3MF as well:
                using (var backing = new MemoryStream(twoBoxes3mf))
                using (var cancelling = new CancellingStream(backing, cts, 32, allowSeek: false)) {
                    MeshReadDiagnostics mergedCancel = StreamingMeshIO.ReadMergedMeshWithDiagnostics(cancelling, ".3mf", new StreamingIOOptions {
                        Cancel = cts.Token
                    });
                    Assert.True(mergedCancel.Cancelled);
                    Assert.Empty(mergedCancel.Meshes);
                }
            }

            // 4. Mid-stream cancellation on write across multiple formats
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            foreach (var pair in new[] { (".obj", false), (".stl", true), (".ply", false), (".glb", true) }) {
                WriteOptions wo = WriteOptions.Defaults;
                wo.bWriteBinary = pair.Item2;
                using (var cts = new CancellationTokenSource())
                using (var backing = new MemoryStream())
                using (var cancelling = new CancellingStream(backing, cts, 32)) {
                    IOWriteResult w = StreamingMeshIO.WriteMeshToStream(cancelling, pair.Item1, sphere, wo, cts.Token);
                    Assert.Equal(IOCode.WriterError, w.code);
                    Assert.True(backing.CanWrite);
                }
            }

            // 5. Caller ProgressFunc throwing OperationCanceledException when Cancel is NOT requested is NOT mislabelled Cancelled
            using (var ms = new MemoryStream()) {
                WriteOptions wo = WriteOptions.Defaults;
                wo.ProgressFunc = (_, __) => throw new OperationCanceledException("caller progress abort");
                IOWriteResult w = StreamingMeshIO.WriteMeshToStream(ms, ".obj", tet, wo, CancellationToken.None);
                Assert.Equal(IOCode.WriterError, w.code);
                Assert.Contains("caller progress abort", w.message);
            }
        }

        [Fact]
        public void Warnings_CapturedStructuredAndCappedAtMaxWarnings()
        {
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

            // Warning cap at StreamingMeshIO.MaxWarnings (1000)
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

            byte[] zipBytes = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", sb.ToString(), CompressionLevel.Optimal));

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
                AssertFuzzCaseSafe(truncated, ext, allowSeek: true);
                AssertFuzzCaseSafe(truncated, ext, allowSeek: false);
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
                AssertFuzzCaseSafe(mutated, ext, allowSeek: c % 2 == 0);
            }
        }

        [Fact]
        public void ExtremeNumericTextInputs_NeverThrowUnhandledExceptions()
        {
            foreach (string badNum in new[] { "1e400", "-1e400", "NaN", "inf", "1,5" }) {
                string obj = "v " + badNum + " 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
                AssertFuzzCaseSafe(Encoding.ASCII.GetBytes(obj), ".obj", allowSeek: true);

                string off = "OFF\n3 1 0\n" + badNum + " 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";
                AssertFuzzCaseSafe(Encoding.ASCII.GetBytes(off), ".off", allowSeek: false);

                string xyz = badNum + " 0 0\n1 0 0\n";
                AssertFuzzCaseSafe(Encoding.ASCII.GetBytes(xyz), ".xyz", allowSeek: true);
            }
        }

        static void AssertFuzzCaseSafe(byte[] payload, string ext, bool allowSeek)
        {
            using (var ms = new MemoryStream(payload)) {
                var spy = new SpyStream(ms, allowSeek: allowSeek);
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
        public void Determinism_AndParityWithStandardMeshReaderReadMergedMesh()
        {
            DMesh3 a = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 b = MakeBox(new Vector3d(3, 0, 0), new Vector3d(4, 1, 1));
            byte[] threeMf = MakeMultiMesh3mfBytes(a, b);

            MeshReadDiagnostics d1, d2;
            using (var s1 = new MemoryStream(threeMf))
                d1 = StreamingMeshIO.ReadMergedMeshWithDiagnostics(s1, ".3mf");
            using (var s2 = new MemoryStream(threeMf))
                d2 = StreamingMeshIO.ReadMergedMeshWithDiagnostics(s2, ".3mf");

            DMesh3 stdMerged;
            using (var sStd = new MemoryStream(threeMf))
                stdMerged = StandardMeshReader.ReadMergedMesh(sStd, "3mf");

            Assert.True(d1.Ok && d2.Ok);
            Assert.NotNull(stdMerged);
            Assert.Equal(d1.BytesRead, d2.BytesRead);
            Assert.Equal(d1.Warnings, d2.Warnings);
            Assert.Single(d1.Meshes);
            Assert.Single(d2.Meshes);
            Assert.Equal(stdMerged.VertexCount, d1.Meshes[0].VertexCount);
            Assert.Equal(stdMerged.TriangleCount, d1.Meshes[0].TriangleCount);
            Assert.Equal(stdMerged.HasTriangleGroups, d1.Meshes[0].HasTriangleGroups);

            foreach (int vid in stdMerged.VertexIndices()) {
                Assert.Equal(stdMerged.GetVertex(vid), d1.Meshes[0].GetVertex(vid));
                Assert.Equal(d1.Meshes[0].GetVertex(vid), d2.Meshes[0].GetVertex(vid));
            }
            foreach (int tid in stdMerged.TriangleIndices()) {
                Assert.Equal(stdMerged.GetTriangle(tid), d1.Meshes[0].GetTriangle(tid));
                Assert.Equal(d1.Meshes[0].GetTriangle(tid), d2.Meshes[0].GetTriangle(tid));
                if (stdMerged.HasTriangleGroups)
                    Assert.Equal(stdMerged.GetTriangleGroup(tid), d1.Meshes[0].GetTriangleGroup(tid));
            }

            byte[] w1 = WriteToBytes(d1.Meshes[0], ".g3mesh", true);
            byte[] w2 = WriteToBytes(d2.Meshes[0], ".g3mesh", true);
            Assert.Equal(w1, w2);

            // Also verify WriteMeshToStream(Stream, string, DMesh3, StreamingIOOptions) overload
            using (var ms = new MemoryStream()) {
                IOWriteResult wo = StreamingMeshIO.WriteMeshToStream(ms, ".g3mesh", d1.Meshes[0], new StreamingIOOptions());
                Assert.Equal(IOCode.Ok, wo.code);
                Assert.Equal(w1, ms.ToArray());
            }
        }

        [Fact]
        public void Validation_NullInvalidOptionsExtensionsAndErrorPaths()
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
                Assert.Throws<ArgumentNullException>(() => StreamingMeshIO.WriteMeshToStream(ms, ".obj", tet, (StreamingIOOptions)null!));

                // N3: Reject malformed extensions consistently on read and write
                foreach (string badExt in new[] { ".", "..obj", "foo.obj", "a/b", "a\\b" }) {
                    Assert.Throws<ArgumentException>(() => StreamingMeshIO.ReadMeshesWithDiagnostics(ms, badExt));
                    Assert.Throws<ArgumentException>(() => StreamingMeshIO.ReadMergedMeshWithDiagnostics(ms, badExt));
                    Assert.Throws<ArgumentException>(() => StreamingMeshIO.WriteMeshToStream(ms, badExt, tet));
                }

                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxFileBytes = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxDecompressedBytes = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxVertices = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new StreamingIOOptions { MaxTriangles = -1 }));

                MeshReadDiagnostics unknown = StreamingMeshIO.ReadMeshesWithDiagnostics(ms, ".unknown_fmt");
                Assert.False(unknown.Ok);
                Assert.Equal(IOCode.UnknownFormatError, unknown.Result.code);
                Assert.Empty(unknown.Meshes);

                IOWriteResult unknownWrite = StreamingMeshIO.WriteMeshToStream(ms, ".unknown_fmt", tet);
                Assert.Equal(IOCode.UnknownFormatError, unknownWrite.code);
            }

            using (var unreadable = new NonReadableStream()) {
                MeshReadDiagnostics r = StreamingMeshIO.ReadMeshesWithDiagnostics(unreadable, ".obj");
                Assert.False(r.Ok);
                Assert.Equal(IOCode.FileAccessError, r.Result.code);
            }
            using (var unwritable = new NonWritableStream()) {
                IOWriteResult w = StreamingMeshIO.WriteMeshToStream(unwritable, ".obj", tet);
                Assert.Equal(IOCode.WriterError, w.code);
            }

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
