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
    public class BoundedMeshIOTests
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
                IOWriteResult res = BoundedMeshIO.WriteMeshToStream(ms, ext, mesh, opts);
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

        static void AssertMeshesBitIdentical(DMesh3 expected, DMesh3 actual, string context)
        {
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            Assert.Equal(expected.TriangleCount, actual.TriangleCount);
            Assert.Equal(expected.HasVertexNormals, actual.HasVertexNormals);
            Assert.Equal(expected.HasVertexColors, actual.HasVertexColors);
            Assert.Equal(expected.HasVertexUVs, actual.HasVertexUVs);
            Assert.Equal(expected.HasTriangleGroups, actual.HasTriangleGroups);

            foreach (int vid in expected.VertexIndices()) {
                Assert.True(actual.IsVertex(vid), context + ": missing vertex " + vid);
                Assert.Equal(expected.GetVertex(vid), actual.GetVertex(vid));
                if (expected.HasVertexNormals) Assert.Equal(expected.GetVertexNormal(vid), actual.GetVertexNormal(vid));
                if (expected.HasVertexColors) Assert.Equal(expected.GetVertexColor(vid), actual.GetVertexColor(vid));
                if (expected.HasVertexUVs) Assert.Equal(expected.GetVertexUV(vid), actual.GetVertexUV(vid));
            }
            foreach (int tid in expected.TriangleIndices()) {
                Assert.True(actual.IsTriangle(tid), context + ": missing triangle " + tid);
                Assert.Equal(expected.GetTriangle(tid), actual.GetTriangle(tid));
                if (expected.HasTriangleGroups) Assert.Equal(expected.GetTriangleGroup(tid), actual.GetTriangleGroup(tid));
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

        static IOReadResult ReadDirect(byte[] bytes, string ext, MeshReadLimits limits, out DMesh3Builder builder, bool allowSeek = true, ReadOptions baseOpts = null)
        {
            builder = new DMesh3Builder();
            var opts = new ReadOptions {
                ReadMaterials = baseOpts != null && baseOpts.ReadMaterials,
                CustomFlags = baseOpts != null ? baseOpts.CustomFlags : new CommandArgumentSet(),
                AllowNonFiniteCoordinates = baseOpts != null && baseOpts.AllowNonFiniteCoordinates,
                Limits = limits
            };
            using (var backing = new MemoryStream(bytes)) {
                Stream s = allowSeek ? (Stream)backing : new SpyStream(backing, allowSeek: false);
                return StandardMeshReader.ReadFile(s, ext.TrimStart('.'), opts, builder);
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
            var opts = new BoundedIOOptions();
            Assert.Equal(256L * 1024 * 1024, opts.MaxFileBytes);
            Assert.Equal(256L * 1024 * 1024, opts.MaxDecompressedBytes);
            Assert.Equal(10_000, opts.MaxEntries);
            Assert.Equal(50_000_000L, opts.MaxVertices);
            Assert.Equal(100_000_000L, opts.MaxTriangles);
            Assert.Equal(1000, BoundedMeshIO.MaxWarnings);
            Assert.Equal(CancellationToken.None, opts.Cancel);
            Assert.NotNull(opts.ReadOptions);
            Assert.Null(opts.ReadOptions.Limits);
            Assert.Equal(15, opts.WriteOptions.RealPrecisionDigits);

            var limits = new MeshReadLimits();
            Assert.Equal(0, limits.MaxFileBytes);
            Assert.Equal(0, limits.MaxDecompressedBytes);
            Assert.Equal(0, limits.MaxEntries);
            Assert.Equal(0, limits.MaxVertices);
            Assert.Equal(0, limits.MaxTriangles);
            Assert.Equal(0, limits.MaxElements);
            Assert.Equal(CancellationToken.None, limits.Cancel);
            Assert.Equal(0, limits.BytesRead);
            Assert.False(limits.LimitExceeded);
            Assert.False(limits.Cancelled);
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void DefaultReadOptions_NullLimitsMatchesUnlimitedLimits(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] bytes = WriteToBytes(tet, ext, binary);

            var bNull = new DMesh3Builder();
            IOReadResult rNull;
            using (var ms = new MemoryStream(bytes))
                rNull = StandardMeshReader.ReadFile(ms, ext.TrimStart('.'), ReadOptions.Defaults, bNull);

            var unlimited = new MeshReadLimits();
            IOReadResult rLim = ReadDirect(bytes, ext, unlimited, out DMesh3Builder bLim);

            Assert.Equal(IOCode.Ok, rNull.code);
            Assert.Equal(IOCode.Ok, rLim.code);
            Assert.False(unlimited.LimitExceeded);
            Assert.False(unlimited.Cancelled);
            Assert.Equal(bytes.Length, unlimited.BytesRead);
            Assert.Equal(bNull.Meshes.Count, bLim.Meshes.Count);
            AssertMeshesBitIdentical(bNull.Meshes[0], bLim.Meshes[0], ext + " null vs unlimited limits");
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
                IOWriteResult w = BoundedMeshIO.WriteMeshToStream(spy, ext, tet, writeOpts);
                Assert.True(w.code == IOCode.Ok, ext + ": " + w.message);
                Assert.True(spy.CanWrite && spy.CanRead && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);

                backing.Position = 0;
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(spy, ext);
                Assert.True(diag.Ok, ext + ": " + diag.Error);
                Assert.Equal(IOCode.Ok, diag.Result.code);
                Assert.True(spy.CanRead && spy.CanWrite && spy.CanSeek);
                Assert.Equal(0, spy.CloseCalls);
                Assert.Equal(0, spy.DisposeCalls);
                Assert.Equal(backing.Length, diag.BytesRead);
                Assert.Single(diag.Meshes);
                AssertMeshCleanAndFinite(diag.Meshes[0], 4, expectedTris, ext);

                backing.Position = 0;
                MeshReadDiagnostics merged = BoundedMeshIO.ReadMergedMeshWithDiagnostics(spy, ext.Substring(1));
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
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(nonSeekable, ext);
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
        public void MaxFileBytes_ExactBoundary_DirectAndWrapper(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            int expectedTris = ext == ".xyz" ? 0 : 4;
            byte[] bytes = WriteToBytes(tet, ext, binary);

            // Direct via StandardMeshReader + ReadOptions.Limits
            var limOk = new MeshReadLimits { MaxFileBytes = bytes.Length };
            IOReadResult directOk = ReadDirect(bytes, ext, limOk, out DMesh3Builder bOk);
            Assert.True(directOk.code == IOCode.Ok, ext + " direct at-cap: " + directOk.message);
            Assert.False(limOk.LimitExceeded);
            Assert.Equal(bytes.Length, limOk.BytesRead);
            AssertMeshCleanAndFinite(bOk.Meshes[0], 4, expectedTris, ext + " direct at-cap");

            var limOver = new MeshReadLimits { MaxFileBytes = bytes.Length - 1 };
            IOReadResult directOver = ReadDirect(bytes, ext, limOver, out _);
            Assert.Equal(IOCode.FileParsingError, directOver.code);
            Assert.True(limOver.LimitExceeded);
            Assert.Contains("MaxFileBytes", directOver.message);

            // Wrapper via BoundedMeshIO (seekable, non-seekable, path)
            using (var msAt = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(msAt, ext, new BoundedIOOptions { MaxFileBytes = bytes.Length });
                Assert.True(ok.Ok, ext + " at-cap seekable: " + ok.Error);
                Assert.False(ok.LimitExceeded);
                Assert.Equal(bytes.Length, ok.BytesRead);
            }
            using (var msOver = new MemoryStream(bytes)) {
                MeshReadDiagnostics over = BoundedMeshIO.ReadMeshesWithDiagnostics(msOver, ext, new BoundedIOOptions { MaxFileBytes = bytes.Length - 1 });
                Assert.False(over.Ok);
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Contains("MaxFileBytes", over.Error);
                Assert.Empty(over.Meshes);
            }
            using (var msNonSeekOver = new MemoryStream(bytes)) {
                var nonSeekOver = new SpyStream(msNonSeekOver, allowSeek: false);
                MeshReadDiagnostics over = BoundedMeshIO.ReadMeshesWithDiagnostics(nonSeekOver, ext, new BoundedIOOptions { MaxFileBytes = bytes.Length - 1 });
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Contains("MaxFileBytes", over.Error);
            }

            string dir = MeshFormatTestUtil.TempDir();
            try {
                string path = Path.Combine(dir, "tet" + ext);
                File.WriteAllBytes(path, bytes);
                MeshReadDiagnostics pathOk = BoundedMeshIO.ReadMeshesWithDiagnostics(path, new BoundedIOOptions { MaxFileBytes = bytes.Length });
                Assert.True(pathOk.Ok, ext + " at-cap path: " + pathOk.Error);
                Assert.Equal(bytes.Length, pathOk.BytesRead);

                MeshReadDiagnostics pathOver = BoundedMeshIO.ReadMeshesWithDiagnostics(path, new BoundedIOOptions { MaxFileBytes = bytes.Length - 1 });
                Assert.True(pathOver.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, pathOver.Result.code);
                Assert.Contains("MaxFileBytes", pathOver.Error);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Theory]
        [MemberData(nameof(FormatCases))]
        public void MaxVerticesMaxTrianglesMaxElements_ExactBoundary_DirectAndWrapper(string ext, bool binary)
        {
            DMesh3 tet = MakeTetrahedron();
            int expectedTris = ext == ".xyz" ? 0 : 4;
            byte[] bytes = WriteToBytes(tet, ext, binary);

            // 1. Direct reader exact boundary (cap passes, cap - 1 fails naming limit)
            var okLim = new MeshReadLimits { MaxVertices = 4, MaxTriangles = expectedTris };
            IOReadResult rOk = ReadDirect(bytes, ext, okLim, out DMesh3Builder bOk);
            Assert.True(rOk.code == IOCode.Ok, ext + " direct at V/T cap: " + rOk.message);
            Assert.False(okLim.LimitExceeded);
            Assert.Single(bOk.Meshes);
            AssertMeshCleanAndFinite(bOk.Meshes[0], 4, expectedTris, ext + " direct at-cap");

            var overVLim = new MeshReadLimits { MaxVertices = 3, MaxTriangles = 100 };
            IOReadResult rOverV = ReadDirect(bytes, ext, overVLim, out _);
            Assert.Equal(IOCode.FileParsingError, rOverV.code);
            Assert.True(overVLim.LimitExceeded, ext + " direct MaxVertices=3");
            Assert.Contains("MaxVertices", rOverV.message);

            if (expectedTris > 0) {
                var overTLim = new MeshReadLimits { MaxVertices = 100, MaxTriangles = expectedTris - 1 };
                IOReadResult rOverT = ReadDirect(bytes, ext, overTLim, out _);
                Assert.Equal(IOCode.FileParsingError, rOverT.code);
                Assert.True(overTLim.LimitExceeded, ext + " direct MaxTriangles=" + (expectedTris - 1));
                Assert.Contains("MaxTriangles", rOverT.message);
            }

            // MaxElements exact boundary (3MF counts 1 object instance + 4v + 4t = 9; others count 4 + expectedTris)
            long elemCap = ext == ".3mf" ? 9 : (4 + expectedTris);
            var elemOk = new MeshReadLimits { MaxElements = elemCap };
            Assert.True(ReadDirect(bytes, ext, elemOk, out _).code == IOCode.Ok, ext + " MaxElements=" + elemCap);

            var elemOver = new MeshReadLimits { MaxElements = elemCap - 1 };
            IOReadResult rElemOver = ReadDirect(bytes, ext, elemOver, out _);
            Assert.Equal(IOCode.FileParsingError, rElemOver.code);
            Assert.True(elemOver.LimitExceeded, ext + " direct MaxElements=" + (elemCap - 1));
            Assert.Contains("MaxElements", rElemOver.message);

            // 2. Wrapper exact boundary
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ext, new BoundedIOOptions {
                    MaxVertices = 4,
                    MaxTriangles = expectedTris
                });
                Assert.True(ok.Ok, ext + " wrapper at-cap: " + ok.Error);
                Assert.Single(ok.Meshes);
                AssertMeshCleanAndFinite(ok.Meshes[0], 4, expectedTris, ext + " wrapper at-cap");
            }
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overV = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ext, new BoundedIOOptions {
                    MaxVertices = 3,
                    MaxTriangles = 100
                });
                Assert.True(overV.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, overV.Result.code);
                Assert.Contains("MaxVertices", overV.Error);
                Assert.Empty(overV.Meshes);
            }
            if (expectedTris > 0) {
                using (var ms = new MemoryStream(bytes)) {
                    MeshReadDiagnostics overT = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ext, new BoundedIOOptions {
                        MaxVertices = 100,
                        MaxTriangles = expectedTris - 1
                    });
                    Assert.True(overT.LimitExceeded);
                    Assert.Equal(IOCode.FileParsingError, overT.Result.code);
                    Assert.Contains("MaxTriangles", overT.Error);
                    Assert.Empty(overT.Meshes);
                }
            }
        }

        [Fact]
        public void ZeroCaps_MaxFileBytesZero_MaxVerticesZero_MaxTrianglesZero()
        {
            using (var empty = new MemoryStream()) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(empty, ".obj", new BoundedIOOptions { MaxFileBytes = 0 });
                Assert.False(d.Ok);
                Assert.False(d.LimitExceeded);
                Assert.Equal(0, d.BytesRead);
            }
            using (var oneByte = new MemoryStream(new byte[] { (byte)'v' })) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(oneByte, ".obj", new BoundedIOOptions { MaxFileBytes = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxFileBytes", d.Error);
            }

            using (var emptyStl = new MemoryStream(Encoding.ASCII.GetBytes("solid s\nendsolid s\n"))) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(emptyStl, ".stl", new BoundedIOOptions { MaxVertices = 0, MaxTriangles = 0 });
                Assert.True(d.Ok, d.Error);
                Assert.Single(d.Meshes);
                Assert.Equal(0, d.Meshes[0].VertexCount);
            }
            using (var onePt = new MemoryStream(Encoding.ASCII.GetBytes("0 0 0\n"))) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(onePt, ".xyz", new BoundedIOOptions { MaxVertices = 0, MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxVertices", d.Error);
            }

            using (var plyPts = new MemoryStream(Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex 2\nproperty float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n1 0 0\n"))) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(plyPts, ".ply", new BoundedIOOptions { MaxVertices = 2, MaxTriangles = 0 });
                Assert.True(d.Ok, d.Error);
                Assert.Equal(2, d.Meshes[0].VertexCount);
                Assert.Equal(0, d.Meshes[0].TriangleCount);
            }
            using (var oneTriObj = new MemoryStream(Encoding.ASCII.GetBytes("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"))) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(oneTriObj, ".obj", new BoundedIOOptions { MaxVertices = 10, MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxTriangles", d.Error);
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
                    MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, pair.Item1, new BoundedIOOptions {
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
            using (var growing = new GrowingSeekableStream(validObj, validObj.Length / 2)) {
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(growing, ".obj", new BoundedIOOptions {
                    MaxFileBytes = validObj.Length - 1
                });
                Assert.True(diag.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, diag.Result.code);
                Assert.Contains("MaxFileBytes", diag.Error);
            }

            byte[] validStl = WriteToBytes(tet, ".stl", false);
            using (var ms = new MemoryStream(validStl)) {
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".stl", new BoundedIOOptions {
                    MaxFileBytes = validStl.Length
                });
                Assert.True(ok.Ok, ok.Error);
            }
        }

        [Fact]
        public void ReadOptions_ForwardedToUnderlyingReaders()
        {
            string nanObj = "v NaN 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
            using (var ms = new MemoryStream(Encoding.ASCII.GetBytes(nanObj))) {
                MeshReadDiagnostics rej = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions {
                    ReadOptions = new ReadOptions { AllowNonFiniteCoordinates = false }
                });
                Assert.False(rej.Ok);
                Assert.Equal(IOCode.FileParsingError, rej.Result.code);

                ms.Position = 0;
                MeshReadDiagnostics acc = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions {
                    ReadOptions = new ReadOptions { AllowNonFiniteCoordinates = true }
                });
                Assert.True(acc.Ok, acc.Error);
                Assert.Single(acc.Meshes);
            }

            string dir = MeshFormatTestUtil.TempDir();
            try {
                File.WriteAllText(Path.Combine(dir, "mat.mtl"), "newmtl red\nKd 1 0 0\nnewmtl blue\nKd 0 0 1\n");
                string objPath = Path.Combine(dir, "two_mats.obj");
                File.WriteAllText(objPath,
                    "mtllib mat.mtl\n" +
                    "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n" +
                    "usemtl red\nf 1 2 3\n" +
                    "usemtl blue\nf 1 2 4\n");

                MeshReadDiagnostics noMat = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    ReadOptions = new ReadOptions { ReadMaterials = false }
                });
                Assert.True(noMat.Ok, noMat.Error);
                Assert.Single(noMat.Meshes);

                MeshReadDiagnostics withMat = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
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
        public void OBJReader_EnforcesMtlByteCapRepeatedMtllibTraversalAndCancel()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string mtlPath = Path.Combine(dir, "big.mtl");
                string mtlContent = "newmtl m1\nKd 0.5 0.5 0.5\n# " + new string('x', 512) + "\n";
                File.WriteAllText(mtlPath, mtlContent, new UTF8Encoding(false));
                long mtlLen = new FileInfo(mtlPath).Length;

                string objPath = Path.Combine(dir, "mesh.obj");
                File.WriteAllText(objPath, "mtllib big.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m1\nf 1 2 3\n", new UTF8Encoding(false));
                long objLen = new FileInfo(objPath).Length;

                // Direct StandardMeshReader exact boundary
                var directLimOk = new MeshReadLimits { MaxFileBytes = objLen + mtlLen };
                IOReadResult dOk = StandardMeshReader.ReadFile(objPath, new ReadOptions { ReadMaterials = true, Limits = directLimOk }, new DMesh3Builder());
                Assert.True(dOk.code == IOCode.Ok, dOk.message);
                Assert.Equal(objLen + mtlLen, directLimOk.BytesRead);

                var directLimOver = new MeshReadLimits { MaxFileBytes = objLen + mtlLen - 1 };
                IOReadResult dOver = StandardMeshReader.ReadFile(objPath, new ReadOptions { ReadMaterials = true, Limits = directLimOver }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, dOver.code);
                Assert.True(directLimOver.LimitExceeded);
                Assert.Contains("MaxFileBytes", dOver.message);

                // Wrapper exact boundary
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    MaxFileBytes = objLen + mtlLen,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(objLen + mtlLen, ok.BytesRead);

                MeshReadDiagnostics over = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    MaxFileBytes = objLen + mtlLen - 1,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Contains("MaxFileBytes", over.Error);
                Assert.Empty(over.Meshes);

                // Repeated mtllib charges every occurrence against remaining MaxFileBytes
                string repObjPath = Path.Combine(dir, "rep.obj");
                File.WriteAllText(repObjPath, "mtllib big.mtl\nmtllib big.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m1\nf 1 2 3\n", new UTF8Encoding(false));
                long repObjLen = new FileInfo(repObjPath).Length;

                MeshReadDiagnostics repOver = BoundedMeshIO.ReadMeshesWithDiagnostics(repObjPath, new BoundedIOOptions {
                    MaxFileBytes = repObjLen + mtlLen + 10,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                });
                Assert.True(repOver.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, repOver.Result.code);
                Assert.Contains("MaxFileBytes", repOver.Error);

                // Outside-folder mtllib (../, absolute, multi-token) warns and keeps mesh under limits (matching unlimited master), never opening the outside file
                string outsideMtl = Path.Combine(Directory.GetParent(dir)!.FullName, "outside_" + Guid.NewGuid().ToString("N") + ".mtl");
                File.WriteAllText(outsideMtl, "newmtl outside_secret\nKd 1 0 0\n" + mtlContent);
                try {
                    string travObj = Path.Combine(dir, "trav.obj");
                    File.WriteAllText(travObj, "mtllib ../" + Path.GetFileName(outsideMtl) + "\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl outside_secret\nf 1 2 3\n");
                    MeshReadDiagnostics trav = BoundedMeshIO.ReadMeshesWithDiagnostics(travObj, new BoundedIOOptions {
                        ReadOptions = new ReadOptions { ReadMaterials = true }
                    });
                    Assert.True(trav.Ok, trav.Error);
                    Assert.Equal(IOCode.Ok, trav.Result.code);
                    Assert.Single(trav.Meshes);
                    Assert.Equal(1, trav.Meshes[0].TriangleCount);
                    Assert.Contains(trav.Warnings, w => w.Contains("only files inside the directory of the OBJ file are read"));
                    Assert.Equal(new FileInfo(travObj).Length, trav.BytesRead);

                    string absObj = Path.Combine(dir, "abs.obj");
                    File.WriteAllText(absObj, "mtllib " + outsideMtl + "\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
                    MeshReadDiagnostics abs = BoundedMeshIO.ReadMeshesWithDiagnostics(absObj, new BoundedIOOptions {
                        ReadOptions = new ReadOptions { ReadMaterials = true }
                    });
                    Assert.True(abs.Ok, abs.Error);
                    Assert.Equal(IOCode.Ok, abs.Result.code);
                    Assert.Single(abs.Meshes);
                    Assert.Contains(abs.Warnings, w => w.Contains("only files inside the directory of the OBJ file are read"));
                    Assert.Equal(new FileInfo(absObj).Length, abs.BytesRead);

                    // Multi-token mtllib with an outside path + a valid local file: warns on outside path, still loads big.mtl, returns Ok.
                    string multiObj = Path.Combine(dir, "multi.obj");
                    File.WriteAllText(multiObj, "mtllib ../" + Path.GetFileName(outsideMtl) + " big.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl m1\nf 1 2 3\n");
                    var multiWarnings = new List<string>();
                    var multiBuilder = new DMesh3Builder();
                    var multiSmr = new StandardMeshReader { MeshBuilder = multiBuilder };
                    multiSmr.warningEvent += (m, _) => multiWarnings.Add(m);
                    var multiLim = new MeshReadLimits { MaxVertices = 1_000_000 };
                    IOReadResult multiDirect = multiSmr.Read(multiObj, new ReadOptions {
                        ReadMaterials = true,
                        Limits = multiLim
                    });
                    Assert.Equal(IOCode.Ok, multiDirect.code);
                    Assert.False(multiLim.LimitExceeded);
                    Assert.Single(multiBuilder.Meshes);
                    Assert.Single(multiBuilder.Materials);
                    Assert.Contains(multiWarnings, w => w.Contains("only files inside the directory of the OBJ file are read"));
                } finally {
                    if (File.Exists(outsideMtl)) File.Delete(outsideMtl);
                }

                // Cancellation with ReadMaterials = true
                using (var cts = new CancellationTokenSource()) {
                    cts.Cancel();
                    MeshReadDiagnostics c = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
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
        public void GLTFReader_EnforcesExternalBufferBudgetRepeatedUriTraversalAndCancel()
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

                // Direct StandardMeshReader exact boundary
                var limOk = new MeshReadLimits { MaxFileBytes = totalBytes };
                IOReadResult dOk = StandardMeshReader.ReadFile(gltfPath, new ReadOptions { Limits = limOk }, new DMesh3Builder());
                Assert.True(dOk.code == IOCode.Ok, dOk.message);
                Assert.Equal(totalBytes, limOk.BytesRead);

                var limOver = new MeshReadLimits { MaxFileBytes = totalBytes - 1 };
                IOReadResult dOver = StandardMeshReader.ReadFile(gltfPath, new ReadOptions { Limits = limOver }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, dOver.code);
                Assert.True(limOver.LimitExceeded);
                Assert.Contains("MaxFileBytes", dOver.message);

                // Wrapper exact boundary
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(gltfPath, new BoundedIOOptions { MaxFileBytes = totalBytes });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(totalBytes, ok.BytesRead);

                MeshReadDiagnostics over = BoundedMeshIO.ReadMeshesWithDiagnostics(gltfPath, new BoundedIOOptions { MaxFileBytes = totalBytes - 1 });
                Assert.True(over.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, over.Result.code);
                Assert.Contains("MaxFileBytes", over.Error);
                Assert.Empty(over.Meshes);

                // Repeated buffer URI charges twice
                string repGltf = gltf.Replace("\"buffers\": [{ \"uri\": \"buf.bin\", \"byteLength\": 60 }]",
                    "\"buffers\": [{ \"uri\": \"buf.bin\", \"byteLength\": 60 }, { \"uri\": \"buf.bin\", \"byteLength\": 60 }]");
                string repPath = Path.Combine(dir, "rep.gltf");
                File.WriteAllText(repPath, repGltf, new UTF8Encoding(false));
                long repTotal = new FileInfo(repPath).Length + 2L * bin.Length;
                MeshReadDiagnostics repOver = BoundedMeshIO.ReadMeshesWithDiagnostics(repPath, new BoundedIOOptions { MaxFileBytes = repTotal - 1 });
                Assert.True(repOver.LimitExceeded);
                Assert.Contains("MaxFileBytes", repOver.Error);

                // Traversal rejection (../, absolute, file: URI)
                foreach (string badUri in new[] { "../outside.bin", "/etc/passwd", "file:///tmp/x.bin" }) {
                    string badGltf = gltf.Replace("buf.bin", badUri);
                    string badPath = Path.Combine(dir, "bad.gltf");
                    File.WriteAllText(badPath, badGltf, new UTF8Encoding(false));
                    MeshReadDiagnostics bad = BoundedMeshIO.ReadMeshesWithDiagnostics(badPath);
                    Assert.False(bad.Ok);
                    Assert.False(bad.LimitExceeded);
                    Assert.Equal(IOCode.FileAccessError, bad.Result.code);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void ThreeMFReader_UnifiedFields_BridgeWithReadOptionsLimits()
        {
            DMesh3 a = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 b = MakeBox(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1));
            byte[] zipBytes = MakeMultiMesh3mfBytes(a, b);
            int entryCount;
            using (var ms = new MemoryStream(zipBytes))
            using (var zip = new ZipArchive(ms, ZipArchiveMode.Read))
                entryCount = zip.Entries.Count;

            // 1. Direct ThreeMFReader fields alone (Limits == null)
            using (var ms = new MemoryStream(zipBytes)) {
                var r = new ThreeMFReader { MaxVertices = 15 };
                IOReadResult res = r.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.Contains("MaxVertices", res.message);
            }
            using (var ms = new MemoryStream(zipBytes)) {
                var r = new ThreeMFReader { MaxTriangles = 23 };
                IOReadResult res = r.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.Contains("MaxTriangles", res.message);
            }
            using (var ms = new MemoryStream(zipBytes)) {
                var r = new ThreeMFReader { MaxEntries = entryCount };
                Assert.Equal(IOCode.Ok, r.Read(ms, ReadOptions.Defaults, new DMesh3Builder()).code);
                ms.Position = 0;
                r.MaxEntries = entryCount - 1;
                IOReadResult res = r.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.Contains("MaxEntries", res.message);
            }
            using (var ms = new MemoryStream(zipBytes)) {
                var r = new ThreeMFReader { MaxDecompressedBytes = 64 };
                IOReadResult res = r.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.Contains("MaxDecompressedBytes", res.message);
            }
            using (var cts = new CancellationTokenSource())
            using (var ms = new MemoryStream(zipBytes)) {
                cts.Cancel();
                var r = new ThreeMFReader { Cancel = cts.Token };
                IOReadResult res = r.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.NotEqual(IOCode.Ok, res.code);
                Assert.Contains("cancelled", res.message, StringComparison.OrdinalIgnoreCase);
            }

            // 2. Stricter positive cap wins when both ThreeMFReader field and ReadOptions.Limits are set
            using (var ms = new MemoryStream(zipBytes)) {
                var lim = new MeshReadLimits { MaxVertices = 100 };
                var r = new ThreeMFReader { MaxVertices = 10 };
                IOReadResult res = r.Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("10", res.message);
                Assert.Contains("MaxVertices", res.message);
            }
            using (var ms = new MemoryStream(zipBytes)) {
                var lim = new MeshReadLimits { MaxVertices = 10 };
                var r = new ThreeMFReader { MaxVertices = 100 };
                IOReadResult res = r.Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("10", res.message);
                Assert.Contains("MaxVertices", res.message);
            }
            using (var cts = new CancellationTokenSource())
            using (var ms = new MemoryStream(zipBytes)) {
                cts.Cancel();
                var lim = new MeshReadLimits();
                var r = new ThreeMFReader { Cancel = cts.Token };
                IOReadResult res = r.Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.NotEqual(IOCode.Ok, res.code);
                Assert.True(lim.Cancelled);
            }

            // 3. MaxEntries exact boundary through BoundedMeshIO
            using (var ms = new MemoryStream(zipBytes)) {
                Assert.True(BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxEntries = entryCount }).Ok);
                ms.Position = 0;
                MeshReadDiagnostics over = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxEntries = entryCount - 1 });
                Assert.True(over.LimitExceeded);
                Assert.Contains("MaxEntries", over.Error);
            }
        }

        [Fact]
        public void ThreeMFReader_RejectsUnreferencedObjectsComponentBombsAndZipBombs_DirectAndWrapper()
        {
            // 1. Huge unreferenced <object id="2"> (30v/30t)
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

            var unrefLim = new MeshReadLimits { MaxVertices = 10, MaxTriangles = 10 };
            IOReadResult unrefDirect = ReadDirect(unrefZip, ".3mf", unrefLim, out _);
            Assert.Equal(IOCode.FileParsingError, unrefDirect.code);
            Assert.True(unrefLim.LimitExceeded);
            Assert.Contains("MaxVertices", unrefDirect.message);

            using (var ms = new MemoryStream(unrefZip)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxVertices = 10, MaxTriangles = 10 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxVertices", d.Error);
                Assert.Empty(d.Meshes);
            }

            // 2. Component / build-item instancing amplification (4v/4t x 6 = 24v/24t)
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
            var instLim = new MeshReadLimits { MaxVertices = 23, MaxTriangles = 24 };
            IOReadResult instRes = ReadDirect(instZip, ".3mf", instLim, out _);
            Assert.Equal(IOCode.FileParsingError, instRes.code);
            Assert.True(instLim.LimitExceeded);
            Assert.Contains("MaxVertices", instRes.message);

            // 3. _rels/.rels bomb (> 4 MiB decompressed)
            var relsBomb = new StringBuilder();
            relsBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">\n");
            relsBomb.Append("<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>\n");
            string padComment = "<!-- " + new string('A', 4096) + " -->\n";
            for (int i = 0; i < 1200; ++i)
                relsBomb.Append(padComment);
            relsBomb.Append("</Relationships>\n");
            byte[] relsBombZip = BuildZip(
                ("_rels/.rels", relsBomb.ToString(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", "<?xml version=\"1.0\"?><model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources/><build/></model>", CompressionLevel.Optimal));
            Assert.True(relsBombZip.Length < 100 * 1024);

            var relsLim = new MeshReadLimits { MaxDecompressedBytes = 256L * 1024 * 1024 };
            IOReadResult relsRes = ReadDirect(relsBombZip, ".3mf", relsLim, out _);
            Assert.Equal(IOCode.FileParsingError, relsRes.code);
            Assert.True(relsLim.LimitExceeded);
            Assert.Contains("MaxDecompressedBytes", relsRes.message);

            // 4. Model XML comment / whitespace bomb (> MaxDecompressedBytes)
            var commentBomb = new StringBuilder();
            commentBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
            for (int i = 0; i < 64; ++i)
                commentBomb.Append(padComment);
            commentBomb.Append("<resources/><build/></model>");
            byte[] commentBombZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", commentBomb.ToString(), CompressionLevel.Optimal));
            var commentLim = new MeshReadLimits { MaxDecompressedBytes = 32 * 1024 };
            IOReadResult commentRes = ReadDirect(commentBombZip, ".3mf", commentLim, out _);
            Assert.Equal(IOCode.FileParsingError, commentRes.code);
            Assert.True(commentLim.LimitExceeded);
            Assert.Contains("MaxDecompressedBytes", commentRes.message);

            // 5. Unknown-namespace element bomb (> 4096 unknown elements with small cap)
            var unknownBomb = new StringBuilder();
            unknownBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:x=\"urn:x\">");
            for (int i = 0; i < 5000; ++i)
                unknownBomb.Append("<x:d/>");
            unknownBomb.Append("<resources/><build/></model>");
            byte[] unknownZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", unknownBomb.ToString(), CompressionLevel.Optimal));
            var unkLim = new MeshReadLimits { MaxVertices = 10, MaxTriangles = 10 };
            IOReadResult unkRes = ReadDirect(unknownZip, ".3mf", unkLim, out _);
            Assert.Equal(IOCode.FileParsingError, unkRes.code);
            Assert.True(unkLim.LimitExceeded);

            // 6. Empty <object> bomb (> 1024 empty objects with small cap)
            var emptyObjBomb = new StringBuilder();
            emptyObjBomb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources>");
            for (int i = 0; i < 1500; ++i)
                emptyObjBomb.Append("<object id=\"" + i + "\" type=\"model\"/>");
            emptyObjBomb.Append("</resources><build/></model>");
            byte[] emptyObjZip = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Optimal),
                ("3D/3dmodel.model", emptyObjBomb.ToString(), CompressionLevel.Optimal));
            var empLim = new MeshReadLimits { MaxVertices = 10, MaxTriangles = 10 };
            IOReadResult empRes = ReadDirect(emptyObjZip, ".3mf", empLim, out _);
            Assert.Equal(IOCode.FileParsingError, empRes.code);
            Assert.True(empLim.LimitExceeded);
        }

        [Fact]
        public void PreFlightBombs_GltfViewlessAndInstanced_BinaryAndAsciiStl_Off_Ply_DirectAndWrapper()
        {
            // 1. glTF viewless POSITION accessor bomb
            string viewlessPosGltf = @"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [{ ""componentType"": 5126, ""count"": 50000000, ""type"": ""VEC3"" }],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 } }] }]
}";
            byte[] viewlessPosBytes = Encoding.UTF8.GetBytes(viewlessPosGltf);
            var vpLim = new MeshReadLimits { MaxVertices = 50_000_000 };
            IOReadResult vpRes = ReadDirect(viewlessPosBytes, ".gltf", vpLim, out _);
            Assert.Equal(IOCode.FileParsingError, vpRes.code);
            Assert.True(vpLim.LimitExceeded);
            Assert.Contains("MaxValuesWithoutView", vpRes.message);

            using (var ms = new MemoryStream(viewlessPosBytes)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf");
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxValuesWithoutView", d.Error);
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
            var vnLim = new MeshReadLimits { MaxVertices = 10, MaxTriangles = 10 };
            IOReadResult vnRes = ReadDirect(Encoding.UTF8.GetBytes(viewlessNormalGltf), ".gltf", vnLim, out _);
            Assert.Equal(IOCode.FileParsingError, vnRes.code);
            Assert.True(vnLim.LimitExceeded);
            Assert.Contains("MaxVertices", vnRes.message);

            // 3. glTF scene-graph instancing amplification (4v/2t x 5 = 20v/10t)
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
            byte[] instGltfBytes = Encoding.UTF8.GetBytes(instancedGltf);
            var giLim = new MeshReadLimits { MaxVertices = 19, MaxTriangles = 100 };
            IOReadResult giOver = ReadDirect(instGltfBytes, ".gltf", giLim, out _);
            Assert.Equal(IOCode.FileParsingError, giOver.code);
            Assert.True(giLim.LimitExceeded);
            Assert.Contains("MaxVertices", giOver.message);

            var giOkLim = new MeshReadLimits { MaxVertices = 20, MaxTriangles = 20 };
            Assert.Equal(IOCode.Ok, ReadDirect(instGltfBytes, ".gltf", giOkLim, out DMesh3Builder giBuilder).code);
            Assert.Equal(5, giBuilder.Meshes.Count);

            // 4. Binary STL huge header triangle count (including uint32 >= 2^31)
            foreach (uint hugeTris in new uint[] { 100_000_001u, 0x8000_0000u }) {
                byte[] binStlBomb = new byte[84];
                binStlBomb[80] = (byte)(hugeTris & 0xFF);
                binStlBomb[81] = (byte)((hugeTris >> 8) & 0xFF);
                binStlBomb[82] = (byte)((hugeTris >> 16) & 0xFF);
                binStlBomb[83] = (byte)((hugeTris >> 24) & 0xFF);

                var sLim = new MeshReadLimits { MaxTriangles = 100_000_000L };
                IOReadResult sRes = ReadDirect(binStlBomb, ".stl", sLim, out _, allowSeek: true);
                Assert.Equal(IOCode.FileParsingError, sRes.code);
                Assert.True(sLim.LimitExceeded);
                Assert.Contains("MaxTriangles", sRes.message);

                var nsLim = new MeshReadLimits { MaxTriangles = 100_000_000L };
                IOReadResult nsRes = ReadDirect(binStlBomb, ".stl", nsLim, out _, allowSeek: false);
                Assert.Equal(IOCode.FileParsingError, nsRes.code);
                Assert.True(nsLim.LimitExceeded);
                Assert.Contains("MaxTriangles", nsRes.message);
            }

            // 5. ASCII STL huge facet count
            var stlSb = new StringBuilder("solid bomb\n");
            for (int i = 0; i < 12; ++i)
                stlSb.Append("facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n");
            stlSb.Append("endsolid bomb\n");
            var aStlLim = new MeshReadLimits { MaxTriangles = 11 };
            IOReadResult aStlRes = ReadDirect(Encoding.ASCII.GetBytes(stlSb.ToString()), ".stl", aStlLim, out _);
            Assert.Equal(IOCode.FileParsingError, aStlRes.code);
            Assert.True(aStlLim.LimitExceeded);
            Assert.Contains("MaxTriangles", aStlRes.message);

            // 6. OFF huge header count and quad triangulation cap
            byte[] offBomb = Encoding.ASCII.GetBytes("OFF\n50000001 100000001 0\n");
            var offLim = new MeshReadLimits { MaxVertices = 50_000_000L };
            IOReadResult offRes = ReadDirect(offBomb, ".off", offLim, out _);
            Assert.Equal(IOCode.FileParsingError, offRes.code);
            Assert.True(offLim.LimitExceeded);
            Assert.Contains("MaxVertices", offRes.message);

            byte[] offQuad = Encoding.ASCII.GetBytes("OFF\n4 1 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3\n");
            var offQuadLim = new MeshReadLimits { MaxTriangles = 1 };
            IOReadResult offQuadRes = ReadDirect(offQuad, ".off", offQuadLim, out _);
            Assert.Equal(IOCode.FileParsingError, offQuadRes.code);
            Assert.True(offQuadLim.LimitExceeded);
            Assert.Contains("MaxTriangles", offQuadRes.message);

            // 7. PLY huge header count (seekable, non-seekable, > int.MaxValue)
            foreach (string countStr in new[] { "50000001", "5000000000" }) {
                byte[] plyBomb = Encoding.ASCII.GetBytes("ply\nformat ascii 1.0\nelement vertex " + countStr + "\nproperty float x\nproperty float y\nproperty float z\nend_header\n");
                var pLim = new MeshReadLimits { MaxVertices = 50_000_000L };
                IOReadResult pRes = ReadDirect(plyBomb, ".ply", pLim, out _, allowSeek: true);
                Assert.Equal(IOCode.FileParsingError, pRes.code);
                Assert.True(pLim.LimitExceeded);
                Assert.Contains("MaxVertices", pRes.message);

                var pNsLim = new MeshReadLimits { MaxVertices = 50_000_000L };
                IOReadResult pNsRes = ReadDirect(plyBomb, ".ply", pNsLim, out _, allowSeek: false);
                Assert.Equal(IOCode.FileParsingError, pNsRes.code);
                Assert.True(pNsLim.LimitExceeded);
                Assert.Contains("MaxVertices", pNsRes.message);
            }
        }

        [Fact]
        public void NonClosingBoundedStream_NegativeSeekOverflowGuardAndSeekReReadCap()
        {
            byte[] data = new byte[64];
            using (var inner = new MemoryStream(data)) {
                inner.Position = 16;
                var bounded = new BoundedMeshIO.NonClosingBoundedStream(inner, 48, CancellationToken.None);

                Assert.Throws<ArgumentOutOfRangeException>(() => bounded.Position = -1);
                Assert.Throws<IOException>(() => bounded.Seek(-1, SeekOrigin.Begin));
                Assert.Throws<IOException>(() => bounded.Seek(-1, SeekOrigin.Current));
                Assert.Throws<IOException>(() => bounded.Seek(-100, SeekOrigin.End));
                Assert.Equal(0, bounded.Position);
                Assert.Equal(48, bounded.Length);

                byte[] small = new byte[8];
                Assert.Throws<ArgumentException>(() => bounded.Read(small, 4, int.MaxValue));

                using (var tinyInner = new MemoryStream(new byte[1024])) {
                    var tinyBounded = new BoundedMeshIO.NonClosingBoundedStream(tinyInner, 1024, CancellationToken.None);
                    byte[] buf = new byte[1024];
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
                    IOWriteResult res = BoundedMeshIO.WriteMeshToStream(ms, ".obj", tet, opts);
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
                MeshReadDiagnostics ok = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 24
                });
                Assert.True(ok.Ok, ok.Error);
                Assert.Equal(2, ok.Meshes.Count);
                AssertMeshCleanAndFinite(ok.Meshes[0], 8, 12, "3mf part 0");
                AssertMeshCleanAndFinite(ok.Meshes[1], 8, 12, "3mf part 1");
            }
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics merged = BoundedMeshIO.ReadMergedMeshWithDiagnostics(ms, ".3mf", new BoundedIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 24
                });
                Assert.True(merged.Ok, merged.Error);
                Assert.Single(merged.Meshes);
                AssertMeshCleanAndFinite(merged.Meshes[0], 16, 24, "3mf merged");
            }
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overV = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions {
                    MaxVertices = 15,
                    MaxTriangles = 24
                });
                Assert.True(overV.LimitExceeded);
                Assert.Contains("MaxVertices", overV.Error);
                Assert.Empty(overV.Meshes);
            }
            using (var ms = new MemoryStream(bytes)) {
                MeshReadDiagnostics overT = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions {
                    MaxVertices = 16,
                    MaxTriangles = 23
                });
                Assert.True(overT.LimitExceeded);
                Assert.Contains("MaxTriangles", overT.Error);
                Assert.Empty(overT.Meshes);
            }
        }

        [Fact]
        public void Cancellation_PreCancelledAndMidStreamAcrossAllFormatsAndMerge()
        {
            DMesh3 tet = MakeTetrahedron();
            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One);
            byte[] objBytes = WriteToBytes(tet, ".obj", false);

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();

                // Direct pre-cancelled
                var directLim = new MeshReadLimits { Cancel = cts.Token };
                IOReadResult dRes = ReadDirect(objBytes, ".obj", directLim, out _);
                Assert.NotEqual(IOCode.Ok, dRes.code);
                Assert.True(directLim.Cancelled);

                using (var ms = new MemoryStream(objBytes)) {
                    MeshReadDiagnostics r1 = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { Cancel = cts.Token });
                    Assert.True(r1.Cancelled);
                    Assert.False(r1.LimitExceeded);
                    Assert.Equal(IOCode.GenericReaderError, r1.Result.code);
                    Assert.Empty(r1.Meshes);

                    ms.Position = 0;
                    MeshReadDiagnostics r2 = BoundedMeshIO.ReadMergedMeshWithDiagnostics(ms, ".obj", new BoundedIOOptions { Cancel = cts.Token });
                    Assert.True(r2.Cancelled);
                    Assert.Empty(r2.Meshes);
                }

                using (var outMs = new MemoryStream()) {
                    IOWriteResult w = BoundedMeshIO.WriteMeshToStream(outMs, ".obj", tet, WriteOptions.Defaults, cts.Token);
                    Assert.Equal(IOCode.WriterError, w.code);
                    Assert.True(outMs.CanWrite);
                }

                string dir = MeshFormatTestUtil.TempDir();
                try {
                    string path = Path.Combine(dir, "tet.obj");
                    File.WriteAllBytes(path, objBytes);
                    MeshReadDiagnostics rPath = BoundedMeshIO.ReadMeshesWithDiagnostics(path, new BoundedIOOptions { Cancel = cts.Token });
                    Assert.True(rPath.Cancelled);
                    Assert.Empty(rPath.Meshes);
                } finally {
                    Directory.Delete(dir, true);
                }
            }

            foreach (var pair in FormatCases()) {
                string ext = (string)pair[0];
                bool bin = (bool)pair[1];
                byte[] bytes = WriteToBytes(box, ext, bin);
                using (var cts = new CancellationTokenSource())
                using (var backing = new MemoryStream(bytes))
                using (var cancelling = new CancellingStream(backing, cts, 16)) {
                    MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(cancelling, ext, new BoundedIOOptions {
                        Cancel = cts.Token
                    });
                    Assert.True(diag.Cancelled, ext + " (bin=" + bin + ") mid-stream cancel");
                    Assert.False(diag.LimitExceeded);
                    Assert.Empty(diag.Meshes);
                    Assert.True(backing.CanRead);
                }
            }

            DMesh3 boxA = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 boxB = MakeBox(new Vector3d(4, 0, 0), new Vector3d(5, 1, 1));
            byte[] twoBoxes3mf = MakeMultiMesh3mfBytes(boxA, boxB);
            using (var cts = new CancellationTokenSource())
            using (var backing = new MemoryStream(twoBoxes3mf))
            using (var cancelling = new CancellingStream(backing, cts, 32, allowSeek: false)) {
                MeshReadDiagnostics mergedCancel = BoundedMeshIO.ReadMergedMeshWithDiagnostics(cancelling, ".3mf", new BoundedIOOptions {
                    Cancel = cts.Token
                });
                Assert.True(mergedCancel.Cancelled);
                Assert.Empty(mergedCancel.Meshes);
            }

            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            foreach (var pair in new[] { (".obj", false), (".stl", true), (".ply", false), (".glb", true) }) {
                WriteOptions wo = WriteOptions.Defaults;
                wo.bWriteBinary = pair.Item2;
                using (var cts = new CancellationTokenSource())
                using (var backing = new MemoryStream())
                using (var cancelling = new CancellingStream(backing, cts, 32)) {
                    IOWriteResult w = BoundedMeshIO.WriteMeshToStream(cancelling, pair.Item1, sphere, wo, cts.Token);
                    Assert.Equal(IOCode.WriterError, w.code);
                    Assert.True(backing.CanWrite);
                }
            }

            using (var ms = new MemoryStream()) {
                WriteOptions wo = WriteOptions.Defaults;
                wo.ProgressFunc = (_, __) => throw new OperationCanceledException("caller progress abort");
                IOWriteResult w = BoundedMeshIO.WriteMeshToStream(ms, ".obj", tet, wo, CancellationToken.None);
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
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj");
                Assert.True(diag.Ok, diag.Error);
                Assert.Single(diag.Meshes);
                Assert.True(diag.Warnings.Count >= 3);
                Assert.Contains(diag.Warnings, w => w.Contains("free-form"));
                Assert.Contains(diag.Warnings, w => w.Contains("upper-case"));
                Assert.Contains(diag.Warnings, w => w.Contains("colors are dropped"));
            }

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
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf");
                Assert.True(diag.Ok, diag.Error);
                Assert.Equal(BoundedMeshIO.MaxWarnings, diag.Warnings.Count);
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
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(spy, ext);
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
                d1 = BoundedMeshIO.ReadMergedMeshWithDiagnostics(s1, ".3mf");
            using (var s2 = new MemoryStream(threeMf))
                d2 = BoundedMeshIO.ReadMergedMeshWithDiagnostics(s2, ".3mf");

            DMesh3 stdMerged;
            using (var sStd = new MemoryStream(threeMf))
                stdMerged = StandardMeshReader.ReadMergedMesh(sStd, "3mf");

            Assert.True(d1.Ok && d2.Ok);
            Assert.NotNull(stdMerged);
            Assert.Equal(d1.BytesRead, d2.BytesRead);
            Assert.Equal(d1.Warnings, d2.Warnings);
            Assert.Single(d1.Meshes);
            Assert.Single(d2.Meshes);
            AssertMeshesBitIdentical(stdMerged, d1.Meshes[0], "3mf merged vs StandardMeshReader");
            AssertMeshesBitIdentical(d1.Meshes[0], d2.Meshes[0], "3mf merged run1 vs run2");

            byte[] w1 = WriteToBytes(d1.Meshes[0], ".g3mesh", true);
            byte[] w2 = WriteToBytes(d2.Meshes[0], ".g3mesh", true);
            Assert.Equal(w1, w2);

            using (var ms = new MemoryStream()) {
                IOWriteResult wo = BoundedMeshIO.WriteMeshToStream(ms, ".g3mesh", d1.Meshes[0], new BoundedIOOptions());
                Assert.Equal(IOCode.Ok, wo.code);
                Assert.Equal(w1, ms.ToArray());
            }
        }

        [Fact]
        public void Validation_NullInvalidOptionsExtensionsAndErrorPaths()
        {
            DMesh3 tet = MakeTetrahedron();
            using (var ms = new MemoryStream()) {
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics((string)null!));
                Assert.Throws<ArgumentException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics("   "));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics((Stream)null!, ".obj"));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics(ms, null!));
                Assert.Throws<ArgumentException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics(ms, "  "));

                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.ReadMergedMeshWithDiagnostics((string)null!));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.ReadMergedMeshWithDiagnostics((Stream)null!, ".obj"));

                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.WriteMeshToStream(null!, ".obj", tet));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.WriteMeshToStream(ms, null!, tet));
                Assert.Throws<ArgumentException>(() => BoundedMeshIO.WriteMeshToStream(ms, "", tet));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.WriteMeshToStream(ms, ".obj", null!));
                Assert.Throws<ArgumentNullException>(() => BoundedMeshIO.WriteMeshToStream(ms, ".obj", tet, (BoundedIOOptions)null!));

                foreach (string badExt in new[] { ".", "..obj", "foo.obj", "a/b", "a\\b" }) {
                    Assert.Throws<ArgumentException>(() => BoundedMeshIO.ReadMeshesWithDiagnostics(ms, badExt));
                    Assert.Throws<ArgumentException>(() => BoundedMeshIO.ReadMergedMeshWithDiagnostics(ms, badExt));
                    Assert.Throws<ArgumentException>(() => BoundedMeshIO.WriteMeshToStream(ms, badExt, tet));
                }

                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxFileBytes = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxDecompressedBytes = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxEntries = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxVertices = -1 }));
                Assert.Throws<ArgumentOutOfRangeException>(() =>
                    BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxTriangles = -1 }));

                MeshReadDiagnostics unknown = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".unknown_fmt");
                Assert.Equal(IOCode.UnknownFormatError, unknown.Result.code);
                Assert.Empty(unknown.Meshes);

                IOWriteResult unknownWrite = BoundedMeshIO.WriteMeshToStream(ms, ".unknown_fmt", tet);
                Assert.Equal(IOCode.UnknownFormatError, unknownWrite.code);
            }

            using (var unreadable = new NonReadableStream()) {
                MeshReadDiagnostics r = BoundedMeshIO.ReadMeshesWithDiagnostics(unreadable, ".obj");
                Assert.Equal(IOCode.FileAccessError, r.Result.code);
            }
            using (var unwritable = new NonWritableStream()) {
                IOWriteResult w = BoundedMeshIO.WriteMeshToStream(unwritable, ".obj", tet);
                Assert.Equal(IOCode.WriterError, w.code);
            }

            MeshReadDiagnostics noExt = BoundedMeshIO.ReadMeshesWithDiagnostics("mesh_without_ext");
            Assert.Equal(IOCode.InvalidFilenameError, noExt.Result.code);

            MeshReadDiagnostics missing = BoundedMeshIO.ReadMeshesWithDiagnostics(
                Path.Combine(Path.GetTempPath(), "missing_" + Guid.NewGuid().ToString("N") + ".obj"));
            Assert.Equal(IOCode.FileAccessError, missing.Result.code);
        }

        [Fact]
        public void PLYReader_FaceBeforeVertex_MaxElements_AndSingleHugePolygon_PreFill()
        {
            // B1a: element face precedes element vertex; quad (2 tris) + 4 verts = 6 elements.
            // Header declares 4 verts + 1 face = 5 <= MaxElements(5), so face loop must catch 4 + 2 = 6 > 5.
            string quadFaceFirst =
                "ply\n" +
                "format ascii 1.0\n" +
                "element face 1\n" +
                "property list uchar int vertex_indices\n" +
                "element vertex 4\n" +
                "property float x\n" +
                "property float y\n" +
                "property float z\n" +
                "end_header\n" +
                "4 0 1 2 3\n" +
                "0 0 0\n1 0 0\n1 1 0\n0 1 0\n";
            byte[] qfBytes = Encoding.ASCII.GetBytes(quadFaceFirst);
            var lim5 = new MeshReadLimits { MaxElements = 5 };
            IOReadResult r5 = ReadDirect(qfBytes, ".ply", lim5, out _);
            Assert.Equal(IOCode.FileParsingError, r5.code);
            Assert.True(lim5.LimitExceeded);
            Assert.Contains("MaxElements", r5.message);

            var lim6 = new MeshReadLimits { MaxElements = 6 };
            IOReadResult r6 = ReadDirect(qfBytes, ".ply", lim6, out DMesh3Builder b6);
            Assert.Equal(IOCode.Ok, r6.code);
            Assert.False(lim6.LimitExceeded);
            Assert.Equal(4, b6.Meshes[0].VertexCount);
            Assert.Equal(2, b6.Meshes[0].TriangleCount);

            // B1b: binary PLY claiming a single 100-vertex polygon with NO payload bytes left.
            // Must reject on MaxTriangles BEFORE attempting to read/fill the 100 indices.
            byte[] header = Encoding.ASCII.GetBytes(
                "ply\n" +
                "format binary_little_endian 1.0\n" +
                "element vertex 4\n" +
                "property float x\n" +
                "property float y\n" +
                "property float z\n" +
                "element face 1\n" +
                "property list int int vertex_indices\n" +
                "end_header\n");
            using (var ms = new MemoryStream()) {
                ms.Write(header, 0, header.Length);
                using (var bw = new BinaryWriter(ms, Encoding.ASCII, leaveOpen: true)) {
                    for (int v = 0; v < 4; ++v) {
                        bw.Write((float)v);
                        bw.Write(0f);
                        bw.Write(0f);
                    }
                    bw.Write(100); // claims 100-vertex polygon (98 triangles), zero index bytes follow
                }
                byte[] hugePolyBytes = ms.ToArray();
                var polyLim = new MeshReadLimits { MaxTriangles = 10 };
                IOReadResult rp = ReadDirect(hugePolyBytes, ".ply", polyLim, out _);
                Assert.Equal(IOCode.FileParsingError, rp.code);
                Assert.True(polyLim.LimitExceeded);
                Assert.Contains("MaxTriangles", rp.message);
            }
        }

        [Fact]
        public void BoundedMeshIO_ZeroCaps_RejectNonEmptyDirectly()
        {
            // B2: MaxEntries = 0 rejects 1-entry 3MF directly
            byte[] oneEntryZip = BuildZip(("3D/3dmodel.model",
                "<?xml version=\"1.0\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\"><resources/><build/></model>",
                CompressionLevel.Fastest));
            using (var ms = new MemoryStream(oneEntryZip)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxEntries = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxEntries", d.Error);
                Assert.Contains("(0)", d.Error);
            }

            // B2: MaxDecompressedBytes = 0 rejects 1-byte entry directly
            using (var ms = new MemoryStream(oneEntryZip)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxDecompressedBytes = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxDecompressedBytes", d.Error);
                Assert.Contains("(0", d.Error);
            }

            // B2: MaxVertices = 0 rejects 1-vertex OBJ and 1-vertex unreferenced 3MF object directly
            byte[] oneVertObj = Encoding.ASCII.GetBytes("v 0 0 0\n");
            using (var ms = new MemoryStream(oneVertObj)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", new BoundedIOOptions { MaxVertices = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxVertices", d.Error);
                Assert.Contains("(0)", d.Error);
            }

            byte[] unrefOneVert3mf = BuildZip(
                ("_rels/.rels", StandardRelsXml(), CompressionLevel.Fastest),
                ("3D/3dmodel.model",
                    "<?xml version=\"1.0\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                    "<resources><object id=\"1\" type=\"model\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/></vertices><triangles/></mesh></object></resources><build/></model>",
                    CompressionLevel.Fastest));
            using (var ms = new MemoryStream(unrefOneVert3mf)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf", new BoundedIOOptions { MaxVertices = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxVertices", d.Error);
                Assert.Contains("(0)", d.Error);
            }

            // B2: MaxTriangles = 0 rejects 1 degenerate triangle in glTF and STL directly
            byte[] degenGltf = Encoding.UTF8.GetBytes(
                "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"uri\":\"data:application/octet-stream;base64," + Convert.ToBase64String(new byte[36]) + "\",\"byteLength\":36}]," +
                "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}]," +
                "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]," +
                "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]}");
            using (var ms = new MemoryStream(degenGltf)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".gltf", new BoundedIOOptions { MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxTriangles", d.Error);
                Assert.Contains("(0)", d.Error);
            }

            byte[] degenAsciiStl = Encoding.ASCII.GetBytes(
                "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 0 0 0\nvertex 0 0 0\nendloop\nendfacet\nendsolid s\n");
            using (var ms = new MemoryStream(degenAsciiStl)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".stl", new BoundedIOOptions { MaxTriangles = 0 });
                Assert.True(d.LimitExceeded);
                Assert.Contains("MaxTriangles", d.Error);
                Assert.Contains("(0)", d.Error);
            }

            // B2: MaxFileBytes = 0 rejects 1-byte path read via single FileStream open; 0-byte file does not trigger MaxFileBytes.
            // Also verify ReadPreOpened still resolves relative .mtl for path reads.
            string dir = Path.Combine(Path.GetTempPath(), "g3_b2_" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try {
                string oneByteObj = Path.Combine(dir, "one.obj");
                File.WriteAllBytes(oneByteObj, new byte[] { (byte)'v' });
                MeshReadDiagnostics dOne = BoundedMeshIO.ReadMeshesWithDiagnostics(oneByteObj, new BoundedIOOptions { MaxFileBytes = 0 });
                Assert.True(dOne.LimitExceeded);
                Assert.Contains("MaxFileBytes", dOne.Error);
                Assert.Contains("0 bytes", dOne.Error);

                string zeroByteObj = Path.Combine(dir, "zero.obj");
                File.WriteAllBytes(zeroByteObj, Array.Empty<byte>());
                MeshReadDiagnostics dZero = BoundedMeshIO.ReadMeshesWithDiagnostics(zeroByteObj, new BoundedIOOptions { MaxFileBytes = 0 });
                Assert.False(dZero.LimitExceeded);

                string mtlPath = Path.Combine(dir, "mat.mtl");
                File.WriteAllText(mtlPath, "newmtl m1\nKd 1 0 0\n");
                string objWithMtl = Path.Combine(dir, "with_mtl.obj");
                File.WriteAllText(objWithMtl, "mtllib mat.mtl\nusemtl m1\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
                var optsMtl = new BoundedIOOptions {
                    MaxFileBytes = 1024,
                    ReadOptions = new ReadOptions { ReadMaterials = true }
                };
                MeshReadDiagnostics dMtl = BoundedMeshIO.ReadMeshesWithDiagnostics(objWithMtl, optsMtl);
                Assert.True(dMtl.Ok, dMtl.Error);
                Assert.True(dMtl.BytesRead > new FileInfo(objWithMtl).Length);
            } finally {
                Directory.Delete(dir, recursive: true);
            }
        }

        [Fact]
        public void ThreeMFReader_B3_And_N7_EdgeCases()
        {
            byte[] tet3mf = WriteToBytes(MakeTetrahedron(), ".3mf", true);

            // B3a: MaxElements = 0 on ThreeMFReader must NOT be widened to 100 by ReadOptions.Limits.MaxElements
            using (var ms = new MemoryStream(tet3mf)) {
                var r = new ThreeMFReader { MaxElements = 0 };
                var lim = new MeshReadLimits { MaxElements = 100 };
                IOReadResult res = r.Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("MaxElements", res.message);
            }

            // B3b: Direct ThreeMFReader.Read enforces limits.MaxFileBytes on seekable AND non-seekable streams
            using (var ms = new MemoryStream(tet3mf)) {
                var lim = new MeshReadLimits { MaxFileBytes = tet3mf.Length - 1 };
                IOReadResult res = new ThreeMFReader().Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("MaxFileBytes", res.message);
            }
            using (var backing = new MemoryStream(tet3mf))
            using (var ns = new SpyStream(backing, allowSeek: false)) {
                var lim = new MeshReadLimits { MaxFileBytes = tet3mf.Length - 1 };
                IOReadResult res = new ThreeMFReader().Read(ns, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("MaxFileBytes", res.message);
            }

            // B3c: 150 empty <item> refs and 150 empty <component> refs capped by MaxElements = 50 during XML parsing
            var itemsSb = new StringBuilder();
            var compsSb = new StringBuilder();
            for (int i = 0; i < 150; ++i) {
                itemsSb.Append("<item objectid=\"1\"/>");
                compsSb.Append("<component objectid=\"1\"/>");
            }
            string modelItems =
                "<?xml version=\"1.0\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                "<resources><object id=\"1\" type=\"model\"><mesh><vertices/><triangles/></mesh></object></resources>" +
                "<build>" + itemsSb + "</build></model>";
            byte[] itemsZip = BuildZip(("_rels/.rels", StandardRelsXml(), CompressionLevel.Fastest), ("3D/3dmodel.model", modelItems, CompressionLevel.Fastest));
            using (var ms = new MemoryStream(itemsZip)) {
                var lim = new MeshReadLimits { MaxElements = 50 };
                IOReadResult res = new ThreeMFReader().Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("MaxElements", res.message);
            }

            string modelComps =
                "<?xml version=\"1.0\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                "<resources><object id=\"1\" type=\"model\"><components>" + compsSb + "</components></object></resources><build/></model>";
            byte[] compsZip = BuildZip(("_rels/.rels", StandardRelsXml(), CompressionLevel.Fastest), ("3D/3dmodel.model", modelComps, CompressionLevel.Fastest));
            using (var ms = new MemoryStream(compsZip)) {
                var lim = new MeshReadLimits { MaxElements = 50 };
                IOReadResult res = new ThreeMFReader().Read(ms, new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(lim.LimitExceeded);
                Assert.Contains("MaxElements", res.message);
            }

            // N7: Exact cap vs cap-1 for ThreeMFReader.MaxDecompressedBytes
            string relsXml = StandardRelsXml();
            string simpleModel =
                "<?xml version=\"1.0\"?><model unit=\"millimeter\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">" +
                "<resources><object id=\"1\" type=\"model\"><mesh><vertices>" +
                "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>" +
                "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object></resources>" +
                "<build><item objectid=\"1\"/></build></model>";
            long exactDecomp = Encoding.UTF8.GetByteCount(relsXml) + Encoding.UTF8.GetByteCount(simpleModel);
            byte[] exactZip = BuildZip(("_rels/.rels", relsXml, CompressionLevel.Optimal), ("3D/3dmodel.model", simpleModel, CompressionLevel.Optimal));
            using (var ms = new MemoryStream(exactZip)) {
                IOReadResult okRes = new ThreeMFReader { MaxDecompressedBytes = exactDecomp }.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.Ok, okRes.code);
            }
            using (var ms = new MemoryStream(exactZip)) {
                IOReadResult failRes = new ThreeMFReader { MaxDecompressedBytes = exactDecomp - 1 }.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, failRes.code);
                Assert.Contains("MaxDecompressedBytes", failRes.message);
            }

            // N7: 4 MiB *.rels cap stays OFF when MaxDecompressedBytes == 0, and fires when MaxDecompressedBytes > 0
            string bigRels =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!--" + new string('a', 4 * 1024 * 1024 + 1024) + "-->\n" +
                "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>" +
                "</Relationships>";
            byte[] bigRelsZip = BuildZip(("_rels/.rels", bigRels, CompressionLevel.Fastest), ("3D/3dmodel.model", simpleModel, CompressionLevel.Fastest));
            using (var ms = new MemoryStream(bigRelsZip)) {
                IOReadResult offRes = new ThreeMFReader { MaxDecompressedBytes = 0 }.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.Ok, offRes.code);
            }
            using (var ms = new MemoryStream(bigRelsZip)) {
                IOReadResult onRes = new ThreeMFReader { MaxDecompressedBytes = 10L * 1024 * 1024 }.Read(ms, ReadOptions.Defaults, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, onRes.code);
                Assert.Contains("MaxDecompressedBytes", onRes.message);
            }
        }

        [Fact]
        public void BinaryG3Reader_B4_EnforcesCapsBeforeAllocAndSupportsCancellation()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 8 }.Generate().MakeDMesh();
            byte[] g3Bytes = WriteToBytes(sphere, ".g3mesh", true);

            var vLim = new MeshReadLimits { MaxFileBytes = 10_000_000, MaxVertices = 10 };
            IOReadResult vr = ReadDirect(g3Bytes, ".g3mesh", vLim, out _);
            Assert.Equal(IOCode.FileParsingError, vr.code);
            Assert.True(vLim.LimitExceeded);
            Assert.Contains("MaxVertices", vr.message);

            var tLim = new MeshReadLimits { MaxFileBytes = 10_000_000, MaxTriangles = 10 };
            IOReadResult tr = ReadDirect(g3Bytes, ".g3mesh", tLim, out _);
            Assert.Equal(IOCode.FileParsingError, tr.code);
            Assert.True(tLim.LimitExceeded);
            Assert.Contains("MaxTriangles", tr.message);

            var eLim = new MeshReadLimits { MaxFileBytes = 10_000_000, MaxElements = 20 };
            IOReadResult er = ReadDirect(g3Bytes, ".g3mesh", eLim, out _);
            Assert.Equal(IOCode.FileParsingError, er.code);
            Assert.True(eLim.LimitExceeded);
            Assert.Contains("MaxElements", er.message);

            // Truncated non-seekable g3mesh declaring 100 vertices (300 doubles) must fail on MaxVertices, NOT EOF
            byte[] fakeG3;
            using (var ms = new MemoryStream()) {
                using (var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true)) {
                    bw.Write(1); // nMeshes
                    bw.Write(gSerialization.DMesh3Version);
                    bw.Write(0); // MeshComponents
                    bw.Write(300); // 100 vertices * 3 doubles, no vertex payload follows
                }
                fakeG3 = ms.ToArray();
            }
            var preAllocLim = new MeshReadLimits { MaxFileBytes = 10_000_000, MaxVertices = 10 };
            IOReadResult preRes = ReadDirect(fakeG3, ".g3mesh", preAllocLim, out _, allowSeek: false);
            Assert.Equal(IOCode.FileParsingError, preRes.code);
            Assert.True(preAllocLim.LimitExceeded);
            Assert.Contains("MaxVertices", preRes.message);

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var cLim = new MeshReadLimits { Cancel = cts.Token };
                IOReadResult cr = ReadDirect(g3Bytes, ".g3mesh", cLim, out _);
                Assert.True(cLim.Cancelled);
                Assert.NotEqual(IOCode.Ok, cr.code);
            }
        }

        [Fact]
        public void MeshReadLimits_Reuse_And_SeekableStlFormatReaderMaxFileBytes_N1()
        {
            DMesh3 tet = MakeTetrahedron();
            byte[] obj = WriteToBytes(tet, ".obj", false);
            byte[] stl = WriteToBytes(tet, ".stl", true);
            byte[] off = WriteToBytes(tet, ".off", false);
            byte[] ply = WriteToBytes(tet, ".ply", false);
            byte[] xyz = WriteToBytes(tet, ".xyz", false);
            byte[] tmf = WriteToBytes(tet, ".3mf", true);
            byte[] glb = WriteToBytes(tet, ".glb", true);
            byte[] g3 = WriteToBytes(tet, ".g3mesh", true);

            var lim = new MeshReadLimits { MaxVertices = 1 };
            // First read fails and sets LimitExceeded = true
            using (var ms = new MemoryStream(obj)) {
                var rFail = new OBJReader().Read(new StreamReader(ms), new ReadOptions { Limits = lim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, rFail.code);
                Assert.True(lim.LimitExceeded);
            }

            // Reusing the same instance directly on every reader must reset stale state
            lim.MaxVertices = 1000;
            lim.MaxTriangles = 1000;
            lim.MaxFileBytes = 100000;
            Assert.Equal(IOCode.Ok, new OBJReader().Read(new StreamReader(new MemoryStream(obj)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new STLReader().Read(new BinaryReader(new MemoryStream(stl)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new OFFReader().Read(new StreamReader(new MemoryStream(off)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new PLYReader().Read(new BinaryReader(new MemoryStream(ply)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new XYZReader().Read(new StreamReader(new MemoryStream(xyz)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new ThreeMFReader().Read(new MemoryStream(tmf), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new GLTFReader().Read(new MemoryStream(glb), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);
            Assert.Equal(IOCode.Ok, new BinaryG3Reader().Read(new BinaryReader(new MemoryStream(g3)), new ReadOptions { Limits = lim }, new DMesh3Builder()).code);
            Assert.False(lim.LimitExceeded);

            // Direct STLFormatReader.ReadFile enforces MaxFileBytes on seekable stream
            using (var ms = new MemoryStream(stl)) {
                var stlLim = new MeshReadLimits { MaxFileBytes = stl.Length - 1 };
                IOReadResult res = new STLFormatReader().ReadFile(ms, new DMesh3Builder(), new ReadOptions { Limits = stlLim }, null);
                Assert.Equal(IOCode.FileParsingError, res.code);
                Assert.True(stlLim.LimitExceeded);
                Assert.Contains("MaxFileBytes", res.message);
            }
        }

        [Fact]
        public void OBJ_STL_GLTF_OFF_N2_N4_N7_EdgeCases()
        {
            // N2: OBJ vn/vt caps
            var vnSb = new StringBuilder();
            var vtSb = new StringBuilder();
            for (int i = 0; i < 10; ++i) {
                vnSb.Append("vn 0 0 1\n");
                vtSb.Append("vt 0 0\n");
            }
            var vnLim = new MeshReadLimits { MaxVertices = 5 };
            IOReadResult vnRes = ReadDirect(Encoding.ASCII.GetBytes(vnSb.ToString()), ".obj", vnLim, out _);
            Assert.Equal(IOCode.FileParsingError, vnRes.code);
            Assert.Contains("MaxVertices", vnRes.message);

            var vtLim = new MeshReadLimits { MaxVertices = 5 };
            IOReadResult vtRes = ReadDirect(Encoding.ASCII.GetBytes(vtSb.ToString()), ".obj", vtLim, out _);
            Assert.Equal(IOCode.FileParsingError, vtRes.code);
            Assert.Contains("MaxVertices", vtRes.message);

            // N2: STL empty solid cap
            var solidSb = new StringBuilder();
            for (int i = 0; i < 1200; ++i)
                solidSb.Append("solid s").Append(i).Append("\nendsolid\n");
            var solidLim = new MeshReadLimits { MaxTriangles = 10 };
            IOReadResult solidRes = ReadDirect(Encoding.ASCII.GetBytes(solidSb.ToString()), ".stl", solidLim, out _);
            Assert.Equal(IOCode.FileParsingError, solidRes.code);
            Assert.True(solidLim.LimitExceeded);

            // N7: glTF viewless POSITION count == MaxVertices + 1 hits MaxVertices (NOT MaxValuesWithoutView)
            byte[] viewless11 = Encoding.UTF8.GetBytes(@"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [{ ""componentType"": 5126, ""count"": 11, ""type"": ""VEC3"" }],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 } }] }]
}");
            var v10 = new MeshReadLimits { MaxVertices = 10 };
            IOReadResult v10Res = ReadDirect(viewless11, ".gltf", v10, out _);
            Assert.Equal(IOCode.FileParsingError, v10Res.code);
            Assert.Contains("MaxVertices", v10Res.message);
            Assert.DoesNotContain("MaxValuesWithoutView", v10Res.message);

            // N7: glTF viewless indices count == 33 (11 tris) hits MaxTriangles (NOT MaxValuesWithoutView)
            byte[] viewlessIdx = Encoding.UTF8.GetBytes(@"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [
    { ""componentType"": 5126, ""count"": 3, ""type"": ""VEC3"" },
    { ""componentType"": 5125, ""count"": 33, ""type"": ""SCALAR"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 }, ""indices"": 1 }] }]
}");
            var t10 = new MeshReadLimits { MaxVertices = 20, MaxTriangles = 10 };
            IOReadResult t10Res = ReadDirect(viewlessIdx, ".gltf", t10, out _);
            Assert.Equal(IOCode.FileParsingError, t10Res.code);
            Assert.Contains("MaxTriangles", t10Res.message);
            Assert.DoesNotContain("MaxValuesWithoutView", t10Res.message);

            // N2: glTF viewless JOINTS_0, WEIGHTS_0, inverseBindMatrices, and mismatched non-viewless NORMAL
            foreach (string attr in new[] { "JOINTS_0", "WEIGHTS_0" }) {
                byte[] jwBytes = Encoding.UTF8.GetBytes(@"{
  ""asset"": { ""version"": ""2.0"" },
  ""accessors"": [
    { ""componentType"": 5126, ""count"": 3, ""type"": ""VEC3"" },
    { ""componentType"": 5126, ""count"": 25, ""type"": ""VEC4"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0, """ + attr + @""": 1 } }] }]
}");
                var jwLim = new MeshReadLimits { MaxVertices = 10 };
                IOReadResult jwRes = ReadDirect(jwBytes, ".gltf", jwLim, out _);
                Assert.Equal(IOCode.FileParsingError, jwRes.code);
                Assert.Contains("MaxVertices", jwRes.message);
            }

            byte[] ibmBytes = Encoding.UTF8.GetBytes(@"{
  ""asset"": { ""version"": ""2.0"" },
  ""buffers"": [{ ""uri"": ""data:application/octet-stream;base64," + Convert.ToBase64String(new byte[36]) + @""", ""byteLength"": 36 }],
  ""bufferViews"": [{ ""buffer"": 0, ""byteOffset"": 0, ""byteLength"": 36 }],
  ""accessors"": [
    { ""bufferView"": 0, ""componentType"": 5126, ""count"": 3, ""type"": ""VEC3"" },
    { ""componentType"": 5126, ""count"": 25, ""type"": ""MAT4"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0 } }] }],
  ""nodes"": [{ ""mesh"": 0, ""skin"": 0 }],
  ""skins"": [{ ""joints"": [0], ""inverseBindMatrices"": 1 }]
}");
            var ibmLim = new MeshReadLimits { MaxVertices = 10 };
            IOReadResult ibmRes = ReadDirect(ibmBytes, ".gltf", ibmLim, out _);
            Assert.Equal(IOCode.FileParsingError, ibmRes.code);
            Assert.Contains("MaxVertices", ibmRes.message);

            byte[] mismatchNorm = Encoding.UTF8.GetBytes(@"{
  ""asset"": { ""version"": ""2.0"" },
  ""buffers"": [{ ""uri"": ""data:application/octet-stream;base64," + Convert.ToBase64String(new byte[1200]) + @""", ""byteLength"": 1200 }],
  ""bufferViews"": [{ ""buffer"": 0, ""byteOffset"": 0, ""byteLength"": 1200 }],
  ""accessors"": [
    { ""bufferView"": 0, ""componentType"": 5126, ""count"": 3, ""type"": ""VEC3"" },
    { ""bufferView"": 0, ""componentType"": 5126, ""count"": 100, ""type"": ""VEC3"" }
  ],
  ""meshes"": [{ ""primitives"": [{ ""attributes"": { ""POSITION"": 0, ""NORMAL"": 1 } }] }]
}");
            var mmLim = new MeshReadLimits { MaxVertices = 10 };
            IOReadResult mmRes = ReadDirect(mismatchNorm, ".gltf", mmLim, out _);
            Assert.Equal(IOCode.FileParsingError, mmRes.code);
            Assert.Contains("MaxVertices", mmRes.message);

            // N4: OFF count > Int32.MaxValue with unlimited MaxVertices returns FileParsingError (no OverflowException)
            byte[] hugeOff = Encoding.ASCII.GetBytes("OFF\n3000000000 0 0\n");
            var offLim = new MeshReadLimits { MaxVertices = 0 };
            IOReadResult offRes = new OFFReader().Read(new StreamReader(new MemoryStream(hugeOff)), new ReadOptions { Limits = offLim }, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, offRes.code);
        }

        [Fact]
        public void NonClosingBoundedStream_SeekOverflow_And_4xReReadCap_And_CallbackCancel_And_PercentTraversal()
        {
            // N5: Seek and Position overflow checks
            using (var ms = new MemoryStream(new byte[64])) {
                ms.Position = 5;
                var bounded = new BoundedMeshIO.NonClosingBoundedStream(ms, 64, CancellationToken.None);
                bounded.Position = 10;
                var exCur = Assert.Throws<IOException>(() => bounded.Seek(long.MaxValue, SeekOrigin.Current));
                Assert.Contains("Int64.MaxValue", exCur.Message);
                var exEnd = Assert.Throws<IOException>(() => bounded.Seek(long.MaxValue, SeekOrigin.End));
                Assert.Contains("Int64.MaxValue", exEnd.Message);
                var exBeg = Assert.Throws<IOException>(() => bounded.Seek(long.MaxValue, SeekOrigin.Begin));
                Assert.Contains("Int64.MaxValue", exBeg.Message);
                var exPos = Assert.Throws<IOException>(() => bounded.Position = long.MaxValue);
                Assert.Contains("Int64.MaxValue", exPos.Message);
                var exNeg = Assert.Throws<IOException>(() => bounded.Seek(long.MinValue, SeekOrigin.Current));
                Assert.Contains("before the beginning", exNeg.Message);
            }

            // N7: 4 * MaxFileBytes branch (MaxFileBytes = 32768 => rawCap = 131072 > 32768 + 65536 = 98304)
            byte[] buf32k = new byte[32768];
            using (var ms = new MemoryStream(buf32k)) {
                var bounded = new BoundedMeshIO.NonClosingBoundedStream(ms, 32768, CancellationToken.None);
                byte[] tmp = new byte[32768];
                for (int i = 0; i < 4; ++i) {
                    bounded.Position = 0;
                    Assert.Equal(32768, bounded.Read(tmp, 0, tmp.Length));
                }
                bounded.Position = 0;
                var exCap = Assert.Throws<BoundedMeshIO.IOByteLimitException>(() => bounded.Read(tmp, 0, 1));
                Assert.Contains("MaxFileBytes", exCap.Message);
            }

            // N7: Post-read cancellation triggered via IMeshBuilder and warningEvent callbacks
            byte[] objBytes = WriteToBytes(MakeTetrahedron(), ".obj", false);
            using (var cts = new CancellationTokenSource()) {
                var lim = new MeshReadLimits { Cancel = cts.Token };
                var smr = new StandardMeshReader { MeshBuilder = new CancellingMeshBuilder(cts) };
                IOReadResult res = smr.Read(new MemoryStream(objBytes), "obj", new ReadOptions { Limits = lim });
                Assert.True(lim.Cancelled);
                Assert.NotEqual(IOCode.Ok, res.code);
            }
            byte[] badAttrObj = Encoding.ASCII.GetBytes("v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//99 2//99 3//99\n");
            using (var cts = new CancellationTokenSource()) {
                var lim = new MeshReadLimits { Cancel = cts.Token };
                var smr = new StandardMeshReader { MeshBuilder = new DMesh3Builder() };
                smr.warningEvent += (msg, _) => cts.Cancel();
                IOReadResult res = smr.Read(new MemoryStream(badAttrObj), "obj", new ReadOptions { Limits = lim });
                Assert.True(lim.Cancelled);
                Assert.NotEqual(IOCode.Ok, res.code);
            }

            // N7: Percent-encoded %2e%2e%2f traversal rejected by GLTFFormatReader and BoundedMeshIO
            string parent = Path.Combine(Path.GetTempPath(), "g3_pct_" + Guid.NewGuid().ToString("N"));
            string sub = Path.Combine(parent, "sub");
            Directory.CreateDirectory(sub);
            try {
                File.WriteAllBytes(Path.Combine(parent, "secret.bin"), new byte[36]);
                string gltfPath = Path.Combine(sub, "evil.gltf");
                File.WriteAllText(gltfPath,
                    "{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"uri\":\"%2e%2e%2fsecret.bin\",\"byteLength\":36}]," +
                    "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":36}]," +
                    "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]," +
                    "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]}");
                var smr = new StandardMeshReader { MeshBuilder = new DMesh3Builder() };
                IOReadResult sr = smr.Read(gltfPath, ReadOptions.Defaults);
                Assert.Equal(IOCode.FileAccessError, sr.code);
                MeshReadDiagnostics bd = BoundedMeshIO.ReadMeshesWithDiagnostics(gltfPath);
                Assert.Equal(IOCode.FileAccessError, bd.Result.code);
            } finally {
                Directory.Delete(parent, recursive: true);
            }
        }

        [Fact]
        public void OBJReader_DirectReadOptionsLimits_EnforcesNgonTrianglesMaterialSplitVerticesAndMtlBytes()
        {
            // (a) Kills mutant: polygon counts as 1 triangle instead of (corners - 2) in OBJReader.ParseInput.
            const int corners = 200;
            const int expectedTris = corners - 2;
            var polySb = new StringBuilder();
            for (int i = 0; i < corners; ++i) {
                double a = (2.0 * Math.PI * i) / corners;
                polySb.AppendFormat(System.Globalization.CultureInfo.InvariantCulture, "v {0:R} {1:R} 0\n", Math.Cos(a), Math.Sin(a));
            }
            polySb.Append('f');
            for (int i = 1; i <= corners; ++i)
                polySb.Append(' ').Append(i);
            polySb.Append('\n');
            byte[] polyBytes = Encoding.ASCII.GetBytes(polySb.ToString());

            // Direct StandardMeshReader + ReadOptions.Limits
            var ngonOkLim = new MeshReadLimits { MaxTriangles = expectedTris };
            var ngonOkBuilder = new DMesh3Builder();
            IOReadResult ngonOk = new StandardMeshReader { MeshBuilder = ngonOkBuilder }
                .Read(new MemoryStream(polyBytes, false), "obj", new ReadOptions { Limits = ngonOkLim });
            Assert.Equal(IOCode.Ok, ngonOk.code);
            Assert.False(ngonOkLim.LimitExceeded);
            Assert.Equal(expectedTris, Assert.Single(ngonOkBuilder.Meshes).TriangleCount);

            var ngonOverLim = new MeshReadLimits { MaxTriangles = 100 };
            var ngonOverBuilder = new DMesh3Builder();
            IOReadResult ngonOver = new StandardMeshReader { MeshBuilder = ngonOverBuilder }
                .Read(new MemoryStream(polyBytes, false), "obj", new ReadOptions { Limits = ngonOverLim });
            Assert.Equal(IOCode.FileParsingError, ngonOver.code);
            Assert.True(ngonOverLim.LimitExceeded);
            Assert.Contains("MaxTriangles", ngonOver.message);
            Assert.Empty(ngonOverBuilder.Meshes);

            // Direct OBJReader.Read
            var directNgonLim = new MeshReadLimits { MaxTriangles = expectedTris - 1 };
            var directNgonBuilder = new DMesh3Builder();
            using (var sr = new StringReader(polySb.ToString())) {
                IOReadResult r = new OBJReader().Read(sr, new ReadOptions { Limits = directNgonLim }, directNgonBuilder);
                Assert.Equal(IOCode.FileParsingError, r.code);
                Assert.True(directNgonLim.LimitExceeded);
                Assert.Contains("MaxTriangles", r.message);
            }

            // (b) Kills mutant: vertices duplicated across material splits in BuildMeshes_ByMaterial not counted toward MaxVertices.
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string mtl1Path = Path.Combine(dir, "m1.mtl");
                string mtl2Path = Path.Combine(dir, "m2.mtl");
                File.WriteAllText(mtl1Path, "newmtl matA\nKd 1 0 0\n# " + new string('a', 300) + "\n", new UTF8Encoding(false));
                File.WriteAllText(mtl2Path, "newmtl matB\nKd 0 0 1\n# " + new string('b', 300) + "\n", new UTF8Encoding(false));
                long mtl1Len = new FileInfo(mtl1Path).Length;
                long mtl2Len = new FileInfo(mtl2Path).Length;

                // Only 3 positions in file, but two faces under two materials emit 3 + 3 = 6 vertices across 2 meshes.
                string splitObjText =
                    "mtllib m1.mtl m2.mtl\n" +
                    "v 0 0 0\nv 1 0 0\nv 0 1 0\n" +
                    "usemtl matA\nf 1 2 3\n" +
                    "usemtl matB\nf 1 3 2\n";
                string splitObjPath = Path.Combine(dir, "split.obj");
                File.WriteAllText(splitObjPath, splitObjText, new UTF8Encoding(false));
                long splitObjLen = new FileInfo(splitObjPath).Length;

                var splitOkLim = new MeshReadLimits { MaxVertices = 6 };
                var splitOkBuilder = new DMesh3Builder();
                IOReadResult splitOk = StandardMeshReader.ReadFile(splitObjPath, new ReadOptions { ReadMaterials = true, Limits = splitOkLim }, splitOkBuilder);
                Assert.Equal(IOCode.Ok, splitOk.code);
                Assert.False(splitOkLim.LimitExceeded);
                Assert.Equal(2, splitOkBuilder.Meshes.Count);
                Assert.Equal(6, splitOkBuilder.Meshes[0].VertexCount + splitOkBuilder.Meshes[1].VertexCount);

                var splitOverLim = new MeshReadLimits { MaxVertices = 5 };
                var splitOverBuilder = new DMesh3Builder();
                IOReadResult splitOver = StandardMeshReader.ReadFile(splitObjPath, new ReadOptions { ReadMaterials = true, Limits = splitOverLim }, splitOverBuilder);
                Assert.Equal(IOCode.FileParsingError, splitOver.code);
                Assert.True(splitOverLim.LimitExceeded);
                Assert.Contains("MaxVertices", splitOver.message);

                // Direct OBJReader.Read with ReadOptions.Limits
                var directSplitLim = new MeshReadLimits { MaxVertices = 5 };
                var objReaderSplit = new OBJReader();
                objReaderSplit.MTLFileSearchPaths.Add(dir);
                using (var sr = new StringReader(splitObjText)) {
                    IOReadResult r = objReaderSplit.Read(sr, new ReadOptions { ReadMaterials = true, Limits = directSplitLim }, new DMesh3Builder());
                    Assert.Equal(IOCode.FileParsingError, r.code);
                    Assert.True(directSplitLim.LimitExceeded);
                    Assert.Contains("MaxVertices", r.message);
                }

                // (c) Kills mutant: bytes of .mtl files not counted toward MaxFileBytes (both multi-file StandardMeshReader and direct OBJReader).
                long exactMultiBytes = splitObjLen + mtl1Len + mtl2Len;
                var multiBytesOkLim = new MeshReadLimits { MaxFileBytes = exactMultiBytes };
                IOReadResult multiBytesOk = StandardMeshReader.ReadFile(splitObjPath, new ReadOptions { ReadMaterials = true, Limits = multiBytesOkLim }, new DMesh3Builder());
                Assert.Equal(IOCode.Ok, multiBytesOk.code);
                Assert.False(multiBytesOkLim.LimitExceeded);
                Assert.Equal(exactMultiBytes, multiBytesOkLim.BytesRead);

                var multiBytesOverLim = new MeshReadLimits { MaxFileBytes = exactMultiBytes - 1 };
                IOReadResult multiBytesOver = StandardMeshReader.ReadFile(splitObjPath, new ReadOptions { ReadMaterials = true, Limits = multiBytesOverLim }, new DMesh3Builder());
                Assert.Equal(IOCode.FileParsingError, multiBytesOver.code);
                Assert.True(multiBytesOverLim.LimitExceeded);
                Assert.Contains("MaxFileBytes", multiBytesOver.message);

                // Direct OBJReader.Read(TextReader, ...) also charges .mtl file bytes against MaxFileBytes.
                var directMtlOkLim = new MeshReadLimits { MaxFileBytes = mtl1Len + mtl2Len };
                var objReaderMtlOk = new OBJReader();
                objReaderMtlOk.MTLFileSearchPaths.Add(dir);
                using (var sr = new StringReader(splitObjText)) {
                    IOReadResult r = objReaderMtlOk.Read(sr, new ReadOptions { ReadMaterials = true, Limits = directMtlOkLim }, new DMesh3Builder());
                    Assert.Equal(IOCode.Ok, r.code);
                    Assert.Equal(mtl1Len + mtl2Len, directMtlOkLim.BytesRead);
                }

                var directMtlOverLim = new MeshReadLimits { MaxFileBytes = mtl1Len + mtl2Len - 1 };
                var objReaderMtlOver = new OBJReader();
                objReaderMtlOver.MTLFileSearchPaths.Add(dir);
                using (var sr = new StringReader(splitObjText)) {
                    IOReadResult r = objReaderMtlOver.Read(sr, new ReadOptions { ReadMaterials = true, Limits = directMtlOverLim }, new DMesh3Builder());
                    Assert.Equal(IOCode.FileParsingError, r.code);
                    Assert.True(directMtlOverLim.LimitExceeded);
                    Assert.Contains("MaxFileBytes", r.message);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void ThreeMFReader_MergedExtensionsAndReadOptionsLimits_WorkTogether()
        {
            const string relsXml =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">" +
                "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>" +
                "</Relationships>";
            string modelXml =
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>" +
                "<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" " +
                "xmlns:t=\"http://schemas.microsoft.com/3dmanufacturing/trianglesets/2021/07\" " +
                "xmlns:b=\"http://schemas.microsoft.com/3dmanufacturing/beamlattice/2017/02\" unit=\"millimeter\">" +
                "<resources><object id=\"1\" type=\"model\"><mesh>" +
                "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/></vertices>" +
                "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/><triangle v1=\"0\" v2=\"3\" v3=\"2\"/><triangle v1=\"1\" v2=\"2\" v3=\"3\"/></triangles>" +
                "<t:trianglesets>" +
                "<t:triangleset name=\"s1\" identifier=\"s1\"><t:refrange startindex=\"0\" endindex=\"3\"/></t:triangleset>" +
                "<t:triangleset name=\"s2\" identifier=\"s2\"><t:refrange startindex=\"0\" endindex=\"3\"/></t:triangleset>" +
                "<t:triangleset name=\"s3\" identifier=\"s3\"><t:refrange startindex=\"0\" endindex=\"3\"/></t:triangleset>" +
                "</t:trianglesets>" +
                "<b:beamlattice radius=\"0.2\"><b:beams><b:beam v1=\"0\" v2=\"1\" r1=\"0.2\" r2=\"0.2\"/></b:beams></b:beamlattice>" +
                "</mesh></object></resources><build><item objectid=\"1\"/></build></model>";
            byte[] pkg = BuildZip(
                ("_rels/.rels", relsXml, CompressionLevel.Optimal),
                ("3D/3dmodel.model", modelXml, CompressionLevel.Optimal));

            // 1. Triangle sets exceed ReadOptions.Limits.MaxElements (15): sets dropped with uncapped warning, mesh kept, LimitExceeded stays false.
            var limSets = new MeshReadLimits { MaxElements = 15 };
            var warnings = new List<string>();
            var rSets = new ThreeMFReader { ConvertToMillimeters = false };
            rSets.warningEvent += (m, _) => warnings.Add(m);
            var bSets = new DMesh3Builder();
            IOReadResult resSets = rSets.Read(new MemoryStream(pkg, false), new ReadOptions { Limits = limSets }, bSets);
            Assert.Equal(IOCode.Ok, resSets.code);
            Assert.False(limSets.LimitExceeded);
            Assert.Equal(4, Assert.Single(bSets.Meshes).TriangleCount);
            Assert.Empty(rSets.Extensions.Meshes[0].TriangleSets);
            Assert.Contains(warnings, w => w.Contains("MaxElements") && w.Contains("dropping triangle sets"));
            Assert.Contains(warnings, w => w.Contains("beam lattice") && w.Contains("not in the mesh"));

            // 2. Tessellated beam lattice respects ReadOptions.Limits.MaxTriangles and sets LimitExceeded = true.
            var limTess = new MeshReadLimits { MaxTriangles = 10 };
            var rTess = new ThreeMFReader { ConvertToMillimeters = false, TessellateBeamLattices = true, BeamLatticeRadialSegments = 8 };
            IOReadResult resTess = rTess.Read(new MemoryStream(pkg, false), new ReadOptions { Limits = limTess }, new DMesh3Builder());
            Assert.Equal(IOCode.FileParsingError, resTess.code);
            Assert.True(limTess.LimitExceeded);
            Assert.Contains("MaxTriangles", resTess.message);

            // 3. BoundedMeshIO reads 3MF with extensions cleanly and surfaces the missing-beams warning.
            using (var ms = new MemoryStream(pkg, false)) {
                MeshReadDiagnostics diag = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".3mf");
                Assert.True(diag.Ok, diag.Error);
                Assert.Equal(4, Assert.Single(diag.Meshes).TriangleCount);
                Assert.Contains(diag.Warnings, w => w.Contains("beam lattice") && w.Contains("not in the mesh"));
            }

            // 4. Pre-cancelled ReadOptions.Limits.Cancel clears Extensions and marks Cancelled.
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var limCancel = new MeshReadLimits { Cancel = cts.Token };
                IOReadResult resCancel = rSets.Read(new MemoryStream(pkg, false), new ReadOptions { Limits = limCancel }, new DMesh3Builder());
                Assert.Equal(IOCode.GenericReaderError, resCancel.code);
                Assert.True(limCancel.Cancelled);
                Assert.Empty(rSets.Extensions.Meshes);
            }
        }

        [Fact]
        public void BoundedMeshIO_StricterReadOptionsLimitsAndCancel_EnforcedEverywhere()
        {
            DMesh3 box = MakeBox(Vector3d.Zero, Vector3d.One); // 8 vertices, 12 triangles
            byte[] objBytes;
            using (var outMs = new MemoryStream()) {
                IOWriteResult wr = BoundedMeshIO.WriteMeshToStream(outMs, ".obj", box, WriteOptions.Defaults);
                Assert.Equal(IOCode.Ok, wr.code);
                objBytes = outMs.ToArray();
            }
            Assert.True(objBytes.Length > 100);

            // 1. Stricter ReadOptions.Limits.MaxFileBytes wins on seekable stream, non-seekable stream, and path read.
            var stricterFileOpts = new BoundedIOOptions {
                MaxFileBytes = 1024 * 1024,
                ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxFileBytes = 32 } }
            };
            using (var ms = new MemoryStream(objBytes, false)) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ms, ".obj", stricterFileOpts);
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxFileBytes", d.Error);
                Assert.Empty(d.Meshes);
            }
            using (var ns = new UnseekableTestStream(new MemoryStream(objBytes, false))) {
                MeshReadDiagnostics d = BoundedMeshIO.ReadMeshesWithDiagnostics(ns, ".obj", stricterFileOpts);
                Assert.False(d.Ok);
                Assert.True(d.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, d.Result.code);
                Assert.Contains("MaxFileBytes", d.Error);
                Assert.Empty(d.Meshes);
            }
            string dir = MeshFormatTestUtil.TempDir();
            try {
                string objPath = Path.Combine(dir, "box.obj");
                File.WriteAllBytes(objPath, objBytes);
                MeshReadDiagnostics pathDiag = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, stricterFileOpts);
                Assert.False(pathDiag.Ok);
                Assert.True(pathDiag.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, pathDiag.Result.code);
                Assert.Contains("MaxFileBytes", pathDiag.Error);
                Assert.Empty(pathDiag.Meshes);

                // 2. Stricter ReadOptions.Limits.MaxVertices and MaxTriangles enforced in builder.
                var stricterVerts = new BoundedIOOptions {
                    MaxVertices = 1000, MaxTriangles = 1000,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxVertices = 4 } }
                };
                MeshReadDiagnostics dv = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, stricterVerts);
                Assert.False(dv.Ok);
                Assert.True(dv.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, dv.Result.code);
                Assert.Contains("MaxVertices", dv.Error);

                var stricterTris = new BoundedIOOptions {
                    MaxVertices = 1000, MaxTriangles = 1000,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxTriangles = 4 } }
                };
                MeshReadDiagnostics dt = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, stricterTris);
                Assert.False(dt.Ok);
                Assert.True(dt.LimitExceeded);
                Assert.Equal(IOCode.FileParsingError, dt.Result.code);
                Assert.Contains("MaxTriangles", dt.Error);

                // 3. Stricter BoundedIOOptions still wins over looser ReadOptions.Limits.
                var stricterOuter = new BoundedIOOptions {
                    MaxVertices = 4, MaxTriangles = 1000,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxVertices = 1000, MaxTriangles = 1000 } }
                };
                MeshReadDiagnostics dov = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, stricterOuter);
                Assert.False(dov.Ok);
                Assert.True(dov.LimitExceeded);
                Assert.Contains("MaxVertices", dov.Error);

                // 4. Zero keeps its present meaning: 0 on BoundedIOOptions = strict zero; 0 on ReadOptions.Limits = unlimited.
                MeshReadDiagnostics zeroOuterFile = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    MaxFileBytes = 0,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxFileBytes = 1024 * 1024 } }
                });
                Assert.False(zeroOuterFile.Ok);
                Assert.True(zeroOuterFile.LimitExceeded);

                MeshReadDiagnostics zeroOuterTris = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    MaxTriangles = 0,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxTriangles = 1000 } }
                });
                Assert.False(zeroOuterTris.Ok);
                Assert.True(zeroOuterTris.LimitExceeded);

                MeshReadDiagnostics zeroInnerUnlimited = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, new BoundedIOOptions {
                    MaxFileBytes = 1024 * 1024, MaxVertices = 100, MaxTriangles = 100,
                    ReadOptions = new ReadOptions { Limits = new MeshReadLimits { MaxFileBytes = 0, MaxVertices = 0, MaxTriangles = 0 } }
                });
                Assert.True(zeroInnerUnlimited.Ok, zeroInnerUnlimited.Error);
                Assert.Equal(8, Assert.Single(zeroInnerUnlimited.Meshes).VertexCount);
                Assert.Equal(12, zeroInnerUnlimited.Meshes[0].TriangleCount);

                // 5. ReadOptions.Limits.Cancel cancels both ReadMeshesWithDiagnostics and ReadMergedMeshWithDiagnostics.
                using (var cts = new CancellationTokenSource()) {
                    cts.Cancel();
                    var cancelOpts = new BoundedIOOptions {
                        ReadOptions = new ReadOptions { Limits = new MeshReadLimits { Cancel = cts.Token } }
                    };
                    MeshReadDiagnostics dc = BoundedMeshIO.ReadMeshesWithDiagnostics(objPath, cancelOpts);
                    Assert.False(dc.Ok);
                    Assert.True(dc.Cancelled);
                    Assert.Equal(IOCode.GenericReaderError, dc.Result.code);

                    MeshReadDiagnostics dcm = BoundedMeshIO.ReadMergedMeshWithDiagnostics(objPath, cancelOpts);
                    Assert.False(dcm.Ok);
                    Assert.True(dcm.Cancelled);
                    Assert.Equal(IOCode.GenericReaderError, dcm.Result.code);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        sealed class UnseekableTestStream : Stream
        {
            readonly Stream inner;
            public UnseekableTestStream(Stream inner) { this.inner = inner; }
            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() => inner.Flush();
            public override int Read(byte[] buffer, int offset, int count) => inner.Read(buffer, offset, count);
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            protected override void Dispose(bool disposing) { if (disposing) inner.Dispose(); base.Dispose(disposing); }
        }

        sealed class CancellingMeshBuilder : DMesh3Builder, IMeshBuilder
        {
            readonly CancellationTokenSource _cts;
            public CancellingMeshBuilder(CancellationTokenSource cts) { _cts = cts; }
            int IMeshBuilder.AppendVertex(double x, double y, double z)
            {
                _cts.Cancel();
                return base.AppendVertex(x, y, z);
            }
            int IMeshBuilder.AppendVertex(NewVertexInfo info)
            {
                _cts.Cancel();
                return base.AppendVertex(info);
            }
        }
    }
}
