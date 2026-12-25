using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class LasReaderTests
    {
        internal struct TestPoint
        {
            public int RawX, RawY, RawZ;
            public ushort Intensity;
            public byte ReturnNumber;
            public byte NumberOfReturns;
            public byte Classification;
            public LasClassificationFlags Flags;
            public LasColor16 Rgb;
        }

        internal struct TestVlr
        {
            public string UserId;
            public ushort RecordId;
            public byte[] Payload;
        }

        internal class TestLasSpec
        {
            public byte VersionMajor = 1;
            public byte VersionMinor = 4;
            public byte PointFormat = 6;
            public ushort? HeaderSizeOverride;
            public uint? OffsetToPointDataOverride;
            public ushort ExtraBytesPerPoint = 0;
            public ushort? PointRecordLengthOverride;
            public uint? LegacyPointCountOverride;
            public ulong? ExtendedPointCountOverride;
            public int PaddingAfterVlrs = 0;
            public Vector3d Scale = new Vector3d(0.001, 0.001, 0.001);
            public Vector3d Offset = new Vector3d(350000.0, 5600000.0, 100.0);
            public AxisAlignedBox3d? HeaderBoundsOverride;
            public List<TestVlr> Vlrs = new List<TestVlr>();
            public List<TestVlr> Evlrs = new List<TestVlr>();
            public ulong? StartOfWaveformDataOverride;
            public ulong? StartOfFirstEvlrOverride;
            public uint? NumEvlrsOverride;
            public byte[] TrailingBytes = null;
            public List<TestPoint> Points = new List<TestPoint>();
        }

        static readonly int[] MinLengths = { 20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67 };

        internal static byte[] BuildLas(TestLasSpec spec)
        {
            int stdHeaderSize = spec.VersionMinor <= 2 ? 227 : (spec.VersionMinor == 3 ? 235 : (spec.VersionMinor == 4 ? 375 : 393));
            ushort headerSize = spec.HeaderSizeOverride ?? (ushort)stdHeaderSize;
            int rawFmt = spec.PointFormat & 0x7F;
            int minLen = rawFmt <= 10 ? MinLengths[rawFmt] : 20;
            ushort recordLen = spec.PointRecordLengthOverride ?? (ushort)(minLen + spec.ExtraBytesPerPoint);

            int vlrsBytes = 0;
            foreach (var v in spec.Vlrs)
                vlrsBytes += 54 + (v.Payload != null ? v.Payload.Length : 0);

            uint offsetToPointData = spec.OffsetToPointDataOverride ?? (uint)(headerSize + vlrsBytes + spec.PaddingAfterVlrs);

            ulong actualCount = (ulong)spec.Points.Count;
            uint legacyCount;
            if (spec.LegacyPointCountOverride.HasValue)
                legacyCount = spec.LegacyPointCountOverride.Value;
            else if (spec.VersionMinor < 4)
                legacyCount = (uint)actualCount;
            else
                legacyCount = rawFmt < 6 ? (uint)actualCount : 0u;

            ulong extendedCount = spec.ExtendedPointCountOverride ?? actualCount;

            AxisAlignedBox3d hdrBounds;
            if (spec.HeaderBoundsOverride.HasValue) {
                hdrBounds = spec.HeaderBoundsOverride.Value;
            } else if (spec.Points.Count == 0) {
                hdrBounds = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.Zero);
            } else {
                double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
                double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
                double minZ = double.PositiveInfinity, maxZ = double.NegativeInfinity;
                foreach (var p in spec.Points) {
                    double x = p.RawX * spec.Scale.x + spec.Offset.x;
                    double y = p.RawY * spec.Scale.y + spec.Offset.y;
                    double z = p.RawZ * spec.Scale.z + spec.Offset.z;
                    if (x < minX) minX = x;
                    if (x > maxX) maxX = x;
                    if (y < minY) minY = y;
                    if (y > maxY) maxY = y;
                    if (z < minZ) minZ = z;
                    if (z > maxZ) maxZ = z;
                }
                hdrBounds = new AxisAlignedBox3d(new Vector3d(minX, minY, minZ), new Vector3d(maxX, maxY, maxZ));
            }

            ulong pointDataEnd = (ulong)offsetToPointData + actualCount * recordLen;
            ulong evlrStart = spec.StartOfFirstEvlrOverride ?? (spec.Evlrs.Count > 0 ? pointDataEnd : 0UL);
            uint numEvlrs = spec.NumEvlrsOverride ?? (uint)spec.Evlrs.Count;

            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms, Encoding.ASCII, true)) {
                int writeHeaderLen = Math.Max(stdHeaderSize, (int)headerSize);
                byte[] hdr = new byte[writeHeaderLen];
                hdr[0] = (byte)'L'; hdr[1] = (byte)'A'; hdr[2] = (byte)'S'; hdr[3] = (byte)'F';
                hdr[24] = spec.VersionMajor;
                hdr[25] = spec.VersionMinor;
                WriteUInt16LE(hdr, 94, headerSize);
                WriteUInt32LE(hdr, 96, offsetToPointData);
                WriteUInt32LE(hdr, 100, (uint)spec.Vlrs.Count);
                hdr[104] = spec.PointFormat;
                WriteUInt16LE(hdr, 105, recordLen);
                WriteUInt32LE(hdr, 107, legacyCount);
                WriteDoubleLE(hdr, 131, spec.Scale.x);
                WriteDoubleLE(hdr, 139, spec.Scale.y);
                WriteDoubleLE(hdr, 147, spec.Scale.z);
                WriteDoubleLE(hdr, 155, spec.Offset.x);
                WriteDoubleLE(hdr, 163, spec.Offset.y);
                WriteDoubleLE(hdr, 171, spec.Offset.z);
                // ASPRS order: MaxX, MinX, MaxY, MinY, MaxZ, MinZ
                WriteDoubleLE(hdr, 179, hdrBounds.Max.x);
                WriteDoubleLE(hdr, 187, hdrBounds.Min.x);
                WriteDoubleLE(hdr, 195, hdrBounds.Max.y);
                WriteDoubleLE(hdr, 203, hdrBounds.Min.y);
                WriteDoubleLE(hdr, 211, hdrBounds.Max.z);
                WriteDoubleLE(hdr, 219, hdrBounds.Min.z);
                if (spec.VersionMinor >= 3 && writeHeaderLen >= 235 && spec.StartOfWaveformDataOverride.HasValue) {
                    WriteUInt64LE(hdr, 227, spec.StartOfWaveformDataOverride.Value);
                }
                if (spec.VersionMinor >= 4 && writeHeaderLen >= 375) {
                    WriteUInt64LE(hdr, 235, evlrStart);
                    WriteUInt32LE(hdr, 243, numEvlrs);
                    WriteUInt64LE(hdr, 247, extendedCount);
                }
                bw.Write(hdr, 0, hdr.Length);

                foreach (var v in spec.Vlrs) {
                    byte[] vh = new byte[54];
                    WriteFixedAscii(vh, 2, 16, v.UserId ?? "");
                    WriteUInt16LE(vh, 18, v.RecordId);
                    int plen = v.Payload != null ? v.Payload.Length : 0;
                    WriteUInt16LE(vh, 20, (ushort)plen);
                    bw.Write(vh);
                    if (plen > 0)
                        bw.Write(v.Payload);
                }

                if (spec.PaddingAfterVlrs > 0) {
                    byte[] pad = new byte[spec.PaddingAfterVlrs];
                    for (int i = 0; i < pad.Length; ++i)
                        pad[i] = (byte)(i == 0 ? 0xDD : (i == 1 ? 0xCC : 0x55));
                    bw.Write(pad);
                }

                bool isExtended = rawFmt >= 6;
                int rgbOff = rawFmt == 2 ? 20 : ((rawFmt == 3 || rawFmt == 5) ? 28 : ((rawFmt == 7 || rawFmt == 8 || rawFmt == 10) ? 30 : -1));
                byte[] rec = new byte[recordLen];
                foreach (var p in spec.Points) {
                    Array.Clear(rec, 0, rec.Length);
                    WriteInt32LE(rec, 0, p.RawX);
                    WriteInt32LE(rec, 4, p.RawY);
                    WriteInt32LE(rec, 8, p.RawZ);
                    WriteUInt16LE(rec, 12, p.Intensity);
                    if (!isExtended) {
                        rec[14] = (byte)((p.ReturnNumber & 0x07) | ((p.NumberOfReturns & 0x07) << 3));
                        int fl = (int)(p.Flags & (LasClassificationFlags.Synthetic | LasClassificationFlags.KeyPoint | LasClassificationFlags.Withheld));
                        rec[15] = (byte)((p.Classification & 0x1F) | (fl << 5));
                    } else {
                        rec[14] = (byte)((p.ReturnNumber & 0x0F) | ((p.NumberOfReturns & 0x0F) << 4));
                        rec[15] = (byte)((int)p.Flags & 0x0F);
                        rec[16] = p.Classification;
                    }
                    if (rgbOff >= 0 && rgbOff + 6 <= recordLen) {
                        WriteUInt16LE(rec, rgbOff, p.Rgb.R);
                        WriteUInt16LE(rec, rgbOff + 2, p.Rgb.G);
                        WriteUInt16LE(rec, rgbOff + 4, p.Rgb.B);
                    }
                    // Fill any extra bytes with non-zero sentinel so skipping is exercised.
                    for (int k = minLen; k < recordLen; ++k)
                        rec[k] = (byte)(0xA0 + (k & 0x0F));
                    bw.Write(rec);
                }

                foreach (var e in spec.Evlrs) {
                    byte[] eh = new byte[60];
                    WriteFixedAscii(eh, 2, 16, e.UserId ?? "");
                    WriteUInt16LE(eh, 18, e.RecordId);
                    ulong plen = e.Payload != null ? (ulong)e.Payload.Length : 0UL;
                    WriteUInt64LE(eh, 20, plen);
                    bw.Write(eh);
                    if (plen > 0)
                        bw.Write(e.Payload);
                }

                if (spec.TrailingBytes != null && spec.TrailingBytes.Length > 0)
                    bw.Write(spec.TrailingBytes);

                bw.Flush();
                return ms.ToArray();
            }
        }

        internal static byte[] BuildSampleLasForFuzz(byte versionMinor, byte pointFormat)
        {
            var spec = new TestLasSpec {
                VersionMinor = versionMinor,
                PointFormat = pointFormat,
                ExtraBytesPerPoint = (ushort)(pointFormat == 6 ? 4 : 0),
                PaddingAfterVlrs = versionMinor == 0 ? 2 : 0,
                Points = MakeSamplePoints(pointFormat >= 6, 12)
            };
            spec.Vlrs.Add(new TestVlr {
                UserId = "LASF_Projection",
                RecordId = 2112,
                Payload = Encoding.UTF8.GetBytes("PROJCS[\"UTM32N\"]\0")
            });
            if (versionMinor >= 4) {
                spec.Evlrs.Add(new TestVlr {
                    UserId = "TEST_USER",
                    RecordId = 42,
                    Payload = new byte[] { 1, 2, 3, 4, 5, 6, 7, 8 }
                });
            }
            return BuildLas(spec);
        }

        static List<TestPoint> MakeSamplePoints(bool extended, int count)
        {
            var list = new List<TestPoint>(count);
            for (int i = 0; i < count; ++i) {
                byte cls = extended ? (byte)((i * 37) % 256) : (byte)(i % 32);
                byte ret = extended ? (byte)((i % 15) + 1) : (byte)((i % 5) + 1);
                byte nret = extended ? (byte)Math.Min(15, ret + (i % 4)) : (byte)Math.Min(7, ret + (i % 3));
                var flags = LasClassificationFlags.None;
                if ((i & 1) != 0) flags |= LasClassificationFlags.Synthetic;
                if ((i & 2) != 0) flags |= LasClassificationFlags.KeyPoint;
                if ((i & 4) != 0) flags |= LasClassificationFlags.Withheld;
                if (extended && (i & 8) != 0) flags |= LasClassificationFlags.Overlap;
                list.Add(new TestPoint {
                    RawX = -50000 + i * 12345,
                    RawY = 10000 - i * 6789,
                    RawZ = -1000 + i * 4321,
                    Intensity = (ushort)((i * 5113) & 0xFFFF),
                    ReturnNumber = ret,
                    NumberOfReturns = nret,
                    Classification = cls,
                    Flags = flags,
                    Rgb = new LasColor16((ushort)(i * 4097), (ushort)(65535 - i * 1023), (ushort)(1000 + i * 2047))
                });
            }
            return list;
        }

        static void WriteUInt16LE(byte[] b, int o, ushort v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); }
        static void WriteInt32LE(byte[] b, int o, int v) { WriteUInt32LE(b, o, (uint)v); }
        static void WriteUInt32LE(byte[] b, int o, uint v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); b[o + 2] = (byte)(v >> 16); b[o + 3] = (byte)(v >> 24); }
        static void WriteUInt64LE(byte[] b, int o, ulong v) { WriteUInt32LE(b, o, (uint)v); WriteUInt32LE(b, o + 4, (uint)(v >> 32)); }
        static void WriteDoubleLE(byte[] b, int o, double v) { WriteUInt64LE(b, o, (ulong)BitConverter.DoubleToInt64Bits(v)); }

        static void WriteFixedAscii(byte[] b, int o, int maxLen, string s)
        {
            byte[] bytes = Encoding.ASCII.GetBytes(s);
            int n = Math.Min(maxLen, bytes.Length);
            Buffer.BlockCopy(bytes, 0, b, o, n);
        }

        /// <summary>Non-seekable stream that yields small arbitrary chunks per Read call.</summary>
        internal sealed class ChunkedNonSeekableStream : Stream
        {
            readonly byte[] data;
            readonly int maxChunk;
            int pos;

            public ChunkedNonSeekableStream(byte[] data, int maxChunk = 13)
            {
                this.data = data;
                this.maxChunk = Math.Max(1, maxChunk);
            }

            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();

            public override int Read(byte[] buffer, int offset, int count)
            {
                int avail = data.Length - pos;
                if (avail <= 0) return 0;
                int n = Math.Min(Math.Min(count, maxChunk), avail);
                Buffer.BlockCopy(data, pos, buffer, offset, n);
                pos += n;
                return n;
            }
        }

        sealed class UnreadableStream : Stream
        {
            public override bool CanRead => false;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => 0;
            public override long Position { get => 0; set { } }
            public override void Flush() { }
            public override int Read(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
        }

        [Theory]
        [InlineData(0, 0)]
        [InlineData(0, 1)]
        [InlineData(1, 0)]
        [InlineData(1, 1)]
        [InlineData(2, 0)]
        [InlineData(2, 1)]
        [InlineData(2, 2)]
        [InlineData(2, 3)]
        [InlineData(3, 0)]
        [InlineData(3, 1)]
        [InlineData(3, 2)]
        [InlineData(3, 3)]
        [InlineData(3, 4)]
        [InlineData(3, 5)]
        [InlineData(4, 0)]
        [InlineData(4, 1)]
        [InlineData(4, 2)]
        [InlineData(4, 3)]
        [InlineData(4, 4)]
        [InlineData(4, 5)]
        [InlineData(4, 6)]
        [InlineData(4, 7)]
        [InlineData(4, 8)]
        [InlineData(4, 9)]
        [InlineData(4, 10)]
        [InlineData(5, 6)]
        [InlineData(5, 7)]
        [InlineData(5, 8)]
        [InlineData(5, 9)]
        [InlineData(5, 10)]
        public void AllVersionsAndFormats_ExactRoundTrip(byte minor, byte format)
        {
            bool extended = format >= 6;
            bool expectRgb = format == 2 || format == 3 || format == 5 || format == 7 || format == 8 || format == 10;
            var pts = MakeSamplePoints(extended, 16);
            string wkt = "PROJCS[\"ETRS89 / UTM zone 32N\",GEOGCS[\"ETRS89\"]]";

            var spec = new TestLasSpec {
                VersionMinor = minor,
                PointFormat = format,
                ExtraBytesPerPoint = (ushort)(format % 3 == 0 ? 6 : 0),
                PaddingAfterVlrs = minor == 0 ? 2 : 7,
                Scale = new Vector3d(1.0 / 1024.0, 1.0 / 512.0, 1.0 / 2048.0),
                Offset = new Vector3d(350000.5, 5600000.25, 123.125),
                Points = pts,
                TrailingBytes = new byte[] { 0xDE, 0xAD, 0xBE, 0xEF }
            };
            spec.Vlrs.Add(new TestVlr { UserId = "OTHER_TOOL", RecordId = 1, Payload = new byte[] { 9, 8, 7 } });
            spec.Vlrs.Add(new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = Encoding.UTF8.GetBytes(wkt + "\0\0") });

            byte[] data = BuildLas(spec);

            // Check seekable byte[] and chunked non-seekable stream produce identical results.
            foreach (bool seekable in new[] { true, false }) {
                LasReadResult r = seekable
                    ? LasReader.Read(data)
                    : LasReader.Read(new ChunkedNonSeekableStream(data, 17));

                Assert.True(r.Ok, $"LAS 1.{minor} fmt {format} (seekable={seekable}) failed: {r.Status} {r.Message}");
                Assert.Equal(LasStatus.Ok, r.Status);
                Assert.NotNull(r.Cloud);

                LasPointCloud c = r.Cloud;
                Assert.Equal(1, c.VersionMajor);
                Assert.Equal(minor, c.VersionMinor);
                Assert.Equal(new Version(1, minor), c.Version);
                Assert.Equal(format, c.PointFormat);
                Assert.Equal((ushort)(MinLengths[format] + spec.ExtraBytesPerPoint), c.PointRecordLength);
                Assert.Equal((ulong)pts.Count, c.TotalPointCount);
                Assert.Equal(pts.Count, c.Count);
                Assert.Equal(spec.Scale, c.Scale);
                Assert.Equal(spec.Offset, c.Offset);
                Assert.Equal(wkt, c.CrsWkt);
                Assert.Equal(expectRgb, c.HasRgb);

                for (int i = 0; i < pts.Count; ++i) {
                    var p = pts[i];
                    Assert.Equal(p.RawX * spec.Scale.x + spec.Offset.x, c.Points[i].x);
                    Assert.Equal(p.RawY * spec.Scale.y + spec.Offset.y, c.Points[i].y);
                    Assert.Equal(p.RawZ * spec.Scale.z + spec.Offset.z, c.Points[i].z);
                    Assert.Equal(p.Intensity, c.Intensity[i]);
                    Assert.Equal(p.ReturnNumber, c.ReturnNumber[i]);
                    Assert.Equal(p.NumberOfReturns, c.NumberOfReturns[i]);
                    Assert.Equal(p.Classification, c.Classification[i]);
                    LasClassificationFlags expectedFlags = extended
                        ? p.Flags
                        : (p.Flags & ~LasClassificationFlags.Overlap);
                    Assert.Equal(expectedFlags, c.ClassificationFlags[i]);
                    Assert.Equal((expectedFlags & LasClassificationFlags.Withheld) != 0, c.IsWithheld(i));
                    Assert.Equal((expectedFlags & LasClassificationFlags.Synthetic) != 0, c.IsSynthetic(i));
                    Assert.Equal((expectedFlags & LasClassificationFlags.KeyPoint) != 0, c.IsKeyPoint(i));
                    Assert.Equal((expectedFlags & LasClassificationFlags.Overlap) != 0, c.IsOverlap(i));
                    if (expectRgb)
                        Assert.Equal(p.Rgb, c.Rgb[i]);
                }
                if (!expectRgb)
                    Assert.Null(c.Rgb);

                Assert.Equal(c.Points.Min(v => v.x), c.Bounds.Min.x);
                Assert.Equal(c.Points.Max(v => v.x), c.Bounds.Max.x);
                Assert.Equal(c.Points.Min(v => v.y), c.Bounds.Min.y);
                Assert.Equal(c.Points.Max(v => v.y), c.Bounds.Max.y);
                Assert.Equal(c.Points.Min(v => v.z), c.Bounds.Min.z);
                Assert.Equal(c.Points.Max(v => v.z), c.Bounds.Max.z);
                Assert.Equal(c.Bounds.Min, c.HeaderBounds.Min);
                Assert.Equal(c.Bounds.Max, c.HeaderBounds.Max);
            }
        }

        [Fact]
        public void EvlrWktCrs_OverridesSupersededVlr_SeekableAndNonSeekable()
        {
            string evlrWkt = "COMPD_CS[\"ETRS89 + DHHN2016\"]";
            var spec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 5)
            };
            // Superseded VLR (LASF_Spec / Record ID 7) must be ignored.
            spec.Vlrs.Add(new TestVlr {
                UserId = "LASF_Spec",
                RecordId = 7,
                Payload = Encoding.UTF8.GetBytes("OLD_SUPERSEDED_WKT\0")
            });
            spec.Evlrs.Add(new TestVlr {
                UserId = "OTHER_EVLR",
                RecordId = 99,
                Payload = new byte[25]
            });
            spec.Evlrs.Add(new TestVlr {
                UserId = "LASF_Projection",
                RecordId = 2112,
                Payload = Encoding.UTF8.GetBytes(evlrWkt + "\0")
            });

            byte[] data = BuildLas(spec);
            LasReadResult rSeek = LasReader.Read(data);
            LasReadResult rStream = LasReader.Read(new ChunkedNonSeekableStream(data, 19));

            Assert.True(rSeek.Ok, rSeek.Message);
            Assert.True(rStream.Ok, rStream.Message);
            Assert.Equal(evlrWkt, rSeek.Cloud.CrsWkt);
            Assert.Equal(evlrWkt, rStream.Cloud.CrsWkt);
        }

        [Fact]
        public void ZeroPoints_ReturnsOkWithEmptyCloud()
        {
            var spec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 7,
                Points = new List<TestPoint>()
            };
            byte[] data = BuildLas(spec);
            LasReadResult r = LasReader.Read(data);
            Assert.True(r.Ok, r.Message);
            Assert.Equal(0, r.Cloud.Count);
            Assert.Equal(0UL, r.Cloud.TotalPointCount);
            Assert.True(r.Cloud.HasRgb);
            Assert.Empty(r.Cloud.Rgb);
            Assert.Equal(AxisAlignedBox3d.Empty, r.Cloud.Bounds);
            Assert.Null(r.Cloud.CrsWkt);
        }

        [Fact]
        public void ClassFiltering_KeepsOnlyRequestedClasses_LegacyAndExtended()
        {
            foreach (byte fmt in new byte[] { 2, 7 }) {
                bool ext = fmt >= 6;
                var pts = new List<TestPoint> {
                    new TestPoint { RawX = 1, RawY = 2, RawZ = 3, Classification = 1, ReturnNumber = 1, NumberOfReturns = 1, Rgb = new LasColor16(1, 2, 3) },
                    new TestPoint { RawX = 10, RawY = 20, RawZ = 30, Classification = 2, ReturnNumber = 1, NumberOfReturns = 2, Flags = LasClassificationFlags.KeyPoint, Rgb = new LasColor16(10, 20, 30) },
                    new TestPoint { RawX = 100, RawY = 200, RawZ = 300, Classification = 6, ReturnNumber = 2, NumberOfReturns = 2, Flags = LasClassificationFlags.Withheld, Rgb = new LasColor16(100, 200, 300) },
                    new TestPoint { RawX = 1000, RawY = 2000, RawZ = 3000, Classification = (byte)(ext ? 200 : 2), ReturnNumber = 1, NumberOfReturns = 1, Rgb = new LasColor16(400, 500, 600) }
                };
                var spec = new TestLasSpec { VersionMinor = 4, PointFormat = fmt, Points = pts };
                byte[] data = BuildLas(spec);

                byte[] filter = ext ? new byte[] { 2, 200 } : new byte[] { 2 };
                var opts = new LasReadOptions { Classes = filter };
                LasReadResult rSeek = LasReader.Read(data, opts);
                LasReadResult rStream = LasReader.Read(new ChunkedNonSeekableStream(data, 11), opts);

                foreach (var r in new[] { rSeek, rStream }) {
                    Assert.True(r.Ok, r.Message);
                    Assert.Equal(4UL, r.Cloud.TotalPointCount);
                    Assert.Equal(2, r.Cloud.Count);
                    Assert.Equal(2, r.Cloud.Classification[0]);
                    Assert.Equal(ext ? (byte)200 : (byte)2, r.Cloud.Classification[1]);
                    Assert.True(r.Cloud.IsKeyPoint(0));
                    Assert.Equal(new LasColor16(10, 20, 30), r.Cloud.Rgb[0]);
                    Assert.Equal(new LasColor16(400, 500, 600), r.Cloud.Rgb[1]);
                    // Filtered Bounds must tightly cover kept points (raw 10..1000) while HeaderBounds retains full file range (raw 1..1000).
                    Assert.Equal(10 * spec.Scale.x + spec.Offset.x, r.Cloud.Bounds.Min.x);
                    Assert.Equal(1000 * spec.Scale.x + spec.Offset.x, r.Cloud.Bounds.Max.x);
                    Assert.Equal(1 * spec.Scale.x + spec.Offset.x, r.Cloud.HeaderBounds.Min.x);
                    Assert.Equal(1000 * spec.Scale.x + spec.Offset.x, r.Cloud.HeaderBounds.Max.x);
                }

                // Empty class set returns Ok with 0 points.
                LasReadResult rEmpty = LasReader.Read(data, new LasReadOptions { Classes = Array.Empty<byte>() });
                Assert.True(rEmpty.Ok, rEmpty.Message);
                Assert.Equal(0, rEmpty.Cloud.Count);
                Assert.Equal(4UL, rEmpty.Cloud.TotalPointCount);
                Assert.Equal(AxisAlignedBox3d.Empty, rEmpty.Cloud.Bounds);
            }
        }

        [Fact]
        public void Status_IoError_Cases()
        {
            LasReadResult rNull = LasReader.ReadFile(null);
            Assert.Equal(LasStatus.IoError, rNull.Status);
            Assert.Null(rNull.Cloud);

            LasReadResult rMissing = LasReader.ReadFile(Path.Combine(Path.GetTempPath(), "nonexistent_" + Guid.NewGuid().ToString("N") + ".las"));
            Assert.Equal(LasStatus.IoError, rMissing.Status);
            Assert.Null(rMissing.Cloud);

            LasReadResult rUnreadable = LasReader.Read(new UnreadableStream());
            Assert.Equal(LasStatus.IoError, rUnreadable.Status);
            Assert.Null(rUnreadable.Cloud);

            Assert.Throws<ArgumentNullException>(() => LasReader.Read((byte[])null));
            Assert.Throws<ArgumentNullException>(() => LasReader.Read((Stream)null));
        }

        [Fact]
        public void Status_NotLas_Cases()
        {
            foreach (byte[] bad in new[] {
                Array.Empty<byte>(),
                Encoding.ASCII.GetBytes("NO"),
                Encoding.ASCII.GetBytes("LASX"),
                new byte[400]
            }) {
                LasReadResult r = LasReader.Read(bad);
                Assert.Equal(LasStatus.NotLas, r.Status);
                Assert.Null(r.Cloud);
                Assert.False(string.IsNullOrEmpty(r.Message));
            }
        }

        [Theory]
        [InlineData(0, 0)]
        [InlineData(1, 6)]
        [InlineData(2, 0)]
        [InlineData(9, 4)]
        public void Status_UnsupportedVersion(byte major, byte minor)
        {
            byte[] data = BuildLas(new TestLasSpec { VersionMajor = major, VersionMinor = minor, PointFormat = 6, HeaderSizeOverride = 393 });
            LasReadResult r = LasReader.Read(data);
            Assert.Equal(LasStatus.UnsupportedVersion, r.Status);
            Assert.Null(r.Cloud);
        }

        [Theory]
        [InlineData(0, 2)]
        [InlineData(0, 5)]
        [InlineData(1, 2)]
        [InlineData(1, 3)]
        [InlineData(2, 4)]
        [InlineData(2, 5)]
        [InlineData(2, 6)]
        [InlineData(3, 6)]
        [InlineData(3, 10)]
        [InlineData(4, 11)]
        [InlineData(4, 127)]
        [InlineData(5, 0)]
        [InlineData(5, 3)]
        [InlineData(5, 5)]
        public void Status_UnsupportedPointFormat(byte minor, byte format)
        {
            byte[] data = BuildLas(new TestLasSpec {
                VersionMinor = minor,
                PointFormat = format,
                PointRecordLengthOverride = 67
            });
            LasReadResult r = LasReader.Read(data);
            Assert.Equal(LasStatus.UnsupportedPointFormat, r.Status);
            Assert.Null(r.Cloud);
        }

        [Fact]
        public void Status_Compressed_HighBitAndLaszipVlrAndEvlr()
        {
            // 1. High bit set in point format byte (LASzip convention).
            foreach (byte fmt in new byte[] { 0, 3, 6, 7, 10 }) {
                byte[] lazBit = BuildLas(new TestLasSpec {
                    VersionMinor = 4,
                    PointFormat = (byte)(fmt | 0x80),
                    Points = MakeSamplePoints(fmt >= 6, 3)
                });
                LasReadResult r = LasReader.Read(lazBit);
                Assert.Equal(LasStatus.Compressed, r.Status);
                Assert.Null(r.Cloud);
            }

            // 2. Uncompressed format byte, but "laszip encoded" VLR (Record ID 22204).
            var specVlr = new TestLasSpec { VersionMinor = 4, PointFormat = 6, Points = MakeSamplePoints(true, 2) };
            specVlr.Vlrs.Add(new TestVlr { UserId = "laszip encoded", RecordId = 22204, Payload = new byte[34] });
            LasReadResult rVlr = LasReader.Read(BuildLas(specVlr));
            Assert.Equal(LasStatus.Compressed, rVlr.Status);
            Assert.Null(rVlr.Cloud);

            // 3. Uncompressed format byte, but "laszip encoded" EVLR (Record ID 22204).
            var specEvlr = new TestLasSpec { VersionMinor = 4, PointFormat = 6, Points = MakeSamplePoints(true, 2) };
            specEvlr.Evlrs.Add(new TestVlr { UserId = "laszip encoded", RecordId = 22204, Payload = new byte[34] });
            LasReadResult rEvlr = LasReader.Read(BuildLas(specEvlr));
            Assert.Equal(LasStatus.Compressed, rEvlr.Status);
            Assert.Null(rEvlr.Cloud);
        }

        [Fact]
        public void Status_BadHeader_AllValidationRules()
        {
            // Header size smaller than version minimum
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { VersionMinor = 2, PointFormat = 0, HeaderSizeOverride = 226, OffsetToPointDataOverride = 227 })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { VersionMinor = 3, PointFormat = 0, HeaderSizeOverride = 234, OffsetToPointDataOverride = 235 })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { VersionMinor = 4, PointFormat = 6, HeaderSizeOverride = 374, OffsetToPointDataOverride = 375 })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { VersionMinor = 5, PointFormat = 6, HeaderSizeOverride = 392, OffsetToPointDataOverride = 393 })).Status);

            // Offset to point data < header size
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { VersionMinor = 4, PointFormat = 6, OffsetToPointDataOverride = 300 })).Status);

            // Point record length smaller than format minimum
            for (byte fmt = 0; fmt <= 10; ++fmt) {
                byte[] badLen = BuildLas(new TestLasSpec {
                    VersionMinor = 4,
                    PointFormat = fmt,
                    PointRecordLengthOverride = (ushort)(MinLengths[fmt] - 1)
                });
                Assert.Equal(LasStatus.BadHeader, LasReader.Read(badLen).Status);
            }

            // Zero or non-finite scale, non-finite offset, non-finite header bounds
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Scale = new Vector3d(0, 0.01, 0.01) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Scale = new Vector3d(0.01, 0, 0.01) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Scale = new Vector3d(0.01, 0.01, 0) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Scale = new Vector3d(double.NaN, 0.01, 0.01) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Scale = new Vector3d(0.01, double.PositiveInfinity, 0.01) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Offset = new Vector3d(double.NaN, 0, 0) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { Offset = new Vector3d(0, 0, double.NegativeInfinity) })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec { HeaderBoundsOverride = new AxisAlignedBox3d(new Vector3d(double.NaN, 0, 0), Vector3d.Zero) })).Status);

            // Contradicting non-zero legacy and 64-bit point counts in LAS 1.4
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 0,
                Points = MakeSamplePoints(false, 4),
                LegacyPointCountOverride = 3,
                ExtendedPointCountOverride = 4
            })).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 0,
                Points = MakeSamplePoints(false, 4),
                LegacyPointCountOverride = 4,
                ExtendedPointCountOverride = 0
            })).Status);

            // VLR header or payload extending past OffsetToPointData
            var badVlrSpec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                OffsetToPointDataOverride = 375 + 20, // too short for 54-byte VLR header
                Vlrs = new List<TestVlr> { new TestVlr { UserId = "TEST", RecordId = 1, Payload = new byte[4] } }
            };
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(badVlrSpec)).Status);

            var badVlrPayloadSpec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                OffsetToPointDataOverride = 375 + 54 + 2, // payload is 10 bytes
                Vlrs = new List<TestVlr> { new TestVlr { UserId = "TEST", RecordId = 1, Payload = new byte[10] } }
            };
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(badVlrPayloadSpec)).Status);

            // Scaled coordinate overflow to Infinity
            var overflowSpec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Scale = new Vector3d(1e305, 0.01, 0.01),
                Offset = Vector3d.Zero,
                HeaderBoundsOverride = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.Zero),
                Points = new List<TestPoint> { new TestPoint { RawX = 1_000_000, RawY = 0, RawZ = 0 } }
            };
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(BuildLas(overflowSpec)).Status);
        }

        [Fact]
        public void Status_Truncated_AtEveryHeaderAndRecordBoundary()
        {
            // Check 1.2 (227), 1.3 (235), 1.4 (375), 1.5 (393) plus VLR, padding, and point boundaries.
            var configs = new[] {
                (minor: (byte)2, fmt: (byte)0, cuts: new[] { 1, 2, 3, 4, 24, 25, 94, 96, 100, 104, 107, 131, 179, 226 }),
                (minor: (byte)3, fmt: (byte)1, cuts: new[] { 227, 234 }),
                (minor: (byte)4, fmt: (byte)6, cuts: new[] { 227, 235, 243, 247, 374 }),
                (minor: (byte)5, fmt: (byte)7, cuts: new[] { 375, 392 })
            };

            foreach (var cfg in configs) {
                var spec = new TestLasSpec {
                    VersionMinor = cfg.minor,
                    PointFormat = cfg.fmt,
                    PaddingAfterVlrs = 5,
                    Points = MakeSamplePoints(cfg.fmt >= 6, 3),
                    Vlrs = new List<TestVlr> {
                        new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = Encoding.UTF8.GetBytes("LOCAL_CS[\"X\"]\0") }
                    }
                };
                byte[] full = BuildLas(spec);
                Assert.True(LasReader.Read(full).Ok);

                int hdrSize = cfg.minor <= 2 ? 227 : (cfg.minor == 3 ? 235 : (cfg.minor == 4 ? 375 : 393));
                int vlrEnd = hdrSize + 54 + spec.Vlrs[0].Payload.Length;
                int pointOffset = vlrEnd + spec.PaddingAfterVlrs;
                int recLen = MinLengths[cfg.fmt];

                var allCuts = new List<int>(cfg.cuts) {
                    hdrSize + 10,           // inside VLR header
                    hdrSize + 54 + 3,       // inside VLR payload
                    pointOffset - 1,        // inside padding before points
                    pointOffset,            // zero point bytes when 3 expected
                    pointOffset + recLen - 1, // inside point 0
                    pointOffset + 3 * recLen - 1 // 1 byte short of last point
                };

                foreach (int cut in allCuts.Distinct()) {
                    byte[] truncated = new byte[cut];
                    Buffer.BlockCopy(full, 0, truncated, 0, cut);

                    LasReadResult rSeek = LasReader.Read(truncated);
                    LasReadResult rStream = LasReader.Read(new ChunkedNonSeekableStream(truncated, 7));

                    Assert.Equal(LasStatus.Truncated, rSeek.Status);
                    Assert.Null(rSeek.Cloud);
                    Assert.Equal(LasStatus.Truncated, rStream.Status);
                    Assert.Null(rStream.Cloud);
                }
            }
        }

        [Fact]
        public void Status_TooLarge_AndHugeHeaderCountDoesNotAllocate()
        {
            // 1. Valid 20-point file read with MaxPoints = 10 -> TooLarge
            byte[] valid20 = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 20)
            });
            var opts10 = new LasReadOptions { MaxPoints = 10 };
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(valid20, opts10).Status);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(new ChunkedNonSeekableStream(valid20, 23), opts10).Status);

            // 2. Filtered points exceeding MaxPoints
            var filterOpts = new LasReadOptions { MaxPoints = 1, Classes = new byte[] { 0, 37, 74 } };
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(valid20, filterOpts).Status);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(new ChunkedNonSeekableStream(valid20, 23), filterOpts).Status);

            // 3. Header claiming 5 billion points on a 375-byte file must NOT allocate point arrays.
            byte[] hugeClaim = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                ExtendedPointCountOverride = 5_000_000_000UL
            });
#if NETCOREAPP
            long before = GC.GetAllocatedBytesForCurrentThread();
#endif
            LasReadResult rHugeSeek = LasReader.Read(hugeClaim);
            LasReadResult rHugeStream = LasReader.Read(new ChunkedNonSeekableStream(hugeClaim, 31));
            LasReadResult rHugeFilteredSeek = LasReader.Read(hugeClaim, new LasReadOptions { Classes = new byte[] { 2 } });
            LasReadResult rHugeFilteredStream = LasReader.Read(new ChunkedNonSeekableStream(hugeClaim, 31), new LasReadOptions { Classes = new byte[] { 2 } });
#if NETCOREAPP
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.True(allocated < 2L * 1024 * 1024, $"huge-count header allocated {allocated} bytes");
#endif
            Assert.Equal(LasStatus.TooLarge, rHugeSeek.Status);
            Assert.Equal(LasStatus.TooLarge, rHugeStream.Status);
            Assert.Equal(LasStatus.Truncated, rHugeFilteredSeek.Status);
            Assert.Equal(LasStatus.Truncated, rHugeFilteredStream.Status);

            // 4. Non-seekable stream claiming 40M points (below default MaxPoints) on a 400-byte stream must stay small and return Truncated.
            byte[] mediumFake = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                ExtendedPointCountOverride = 40_000_000UL
            });
#if NETCOREAPP
            long beforeMed = GC.GetAllocatedBytesForCurrentThread();
#endif
            LasReadResult rMedStream = LasReader.Read(new ChunkedNonSeekableStream(mediumFake, 64));
#if NETCOREAPP
            long allocMed = GC.GetAllocatedBytesForCurrentThread() - beforeMed;
            Assert.True(allocMed < 2L * 1024 * 1024, $"non-seekable truncated header allocated {allocMed} bytes");
#endif
            Assert.Equal(LasStatus.Truncated, rMedStream.Status);
        }

        [Fact]
        public void NonZeroStreamPosition_And_ReadFile_DeterminismAndReuse()
        {
            var spec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 8,
                Points = MakeSamplePoints(true, 100)
            };
            spec.Vlrs.Add(new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = Encoding.UTF8.GetBytes("PROJCS[\"TEST\"]\0") });
            byte[] data = BuildLas(spec);

            // Embedded at offset 128 in a seekable stream.
            byte[] prefixed = new byte[128 + data.Length];
            Buffer.BlockCopy(data, 0, prefixed, 128, data.Length);
            LasReadResult rOffset;
            using (var ms = new MemoryStream(prefixed, writable: false)) {
                ms.Position = 128;
                rOffset = LasReader.Read(ms);
            }
            Assert.True(rOffset.Ok, rOffset.Message);

            // Write to temporary file, read twice with reused options, compare bit-for-bit.
            string path = Path.Combine(Path.GetTempPath(), "g3_las_test_" + Guid.NewGuid().ToString("N") + ".las");
            try {
                File.WriteAllBytes(path, data);
                var opts = new LasReadOptions { MaxPoints = 1000 };
                LasReadResult r1 = LasReader.ReadFile(path, opts);
                LasReadResult r2 = LasReader.ReadFile(path, opts);
                Assert.True(r1.Ok, r1.Message);
                Assert.True(r2.Ok, r2.Message);
                Assert.Equal(1000, opts.MaxPoints);
                Assert.Null(opts.Classes);

                Assert.Equal(r1.Cloud.Count, rOffset.Cloud.Count);
                Assert.Equal(r1.Cloud.CrsWkt, rOffset.Cloud.CrsWkt);
                for (int i = 0; i < r1.Cloud.Count; ++i) {
                    Assert.Equal(r1.Cloud.Points[i], r2.Cloud.Points[i]);
                    Assert.Equal(r1.Cloud.Points[i], rOffset.Cloud.Points[i]);
                    Assert.Equal(r1.Cloud.Classification[i], r2.Cloud.Classification[i]);
                    Assert.Equal(r1.Cloud.Intensity[i], r2.Cloud.Intensity[i]);
                    Assert.Equal(r1.Cloud.ReturnNumber[i], r2.Cloud.ReturnNumber[i]);
                    Assert.Equal(r1.Cloud.NumberOfReturns[i], r2.Cloud.NumberOfReturns[i]);
                    Assert.Equal(r1.Cloud.ClassificationFlags[i], r2.Cloud.ClassificationFlags[i]);
                    Assert.Equal(r1.Cloud.Rgb[i], r2.Cloud.Rgb[i]);
                }
            } finally {
                if (File.Exists(path))
                    File.Delete(path);
            }
        }

        [Fact]
        public void MultiChunkStreaming_And_PointStoreGrowth_SeekableAndNonSeekable()
        {
            // 10,000 format-7 records = 360,000 bytes > 256 KiB chunk buffer and > 4096 initial non-seekable PointStore cap.
            const int n = 10_000;
            var pts = new List<TestPoint>(n);
            int expectedClass2 = 0;
            for (int i = 0; i < n; ++i) {
                byte cls = (byte)(i % 5 == 0 ? 2 : 6);
                if (cls == 2) ++expectedClass2;
                pts.Add(new TestPoint {
                    RawX = -5000 + i,
                    RawY = 10000 - i * 2,
                    RawZ = i * 3,
                    Intensity = (ushort)(i & 0xFFFF),
                    ReturnNumber = (byte)((i % 15) + 1),
                    NumberOfReturns = 15,
                    Classification = cls,
                    Flags = (i & 1) != 0 ? LasClassificationFlags.Overlap : LasClassificationFlags.Synthetic,
                    Rgb = new LasColor16((ushort)i, (ushort)(65535 - i), (ushort)(i * 3))
                });
            }

            var spec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 7,
                Scale = new Vector3d(0.01, 0.01, 0.01),
                Offset = new Vector3d(500000.0, 4500000.0, 50.0),
                Points = pts
            };
            byte[] data = BuildLas(spec);

            LasReadResult rSeek = LasReader.Read(data);
            LasReadResult rNonSeek = LasReader.Read(new ChunkedNonSeekableStream(data, 4099));
            Assert.True(rSeek.Ok, rSeek.Message);
            Assert.True(rNonSeek.Ok, rNonSeek.Message);
            Assert.Equal(n, rSeek.Cloud.Count);
            Assert.Equal(n, rNonSeek.Cloud.Count);
            for (int i = 0; i < n; i += 137) {
                Assert.Equal(rSeek.Cloud.Points[i], rNonSeek.Cloud.Points[i]);
                Assert.Equal(pts[i].Rgb, rNonSeek.Cloud.Rgb[i]);
                Assert.Equal(pts[i].Classification, rNonSeek.Cloud.Classification[i]);
            }
            Assert.Equal(pts[n - 1].Rgb, rNonSeek.Cloud.Rgb[n - 1]);

            // Filtered multi-chunk read (triggers PointStore growth above 4096 when 5,000 points kept; here 2,000 + 8,000 test both).
            var filterOpts = new LasReadOptions { Classes = new byte[] { 6 } };
            LasReadResult rFiltSeek = LasReader.Read(data, filterOpts);
            LasReadResult rFiltNonSeek = LasReader.Read(new ChunkedNonSeekableStream(data, 4099), filterOpts);
            Assert.True(rFiltSeek.Ok, rFiltSeek.Message);
            Assert.True(rFiltNonSeek.Ok, rFiltNonSeek.Message);
            Assert.Equal(n - expectedClass2, rFiltSeek.Cloud.Count);
            Assert.Equal(rFiltSeek.Cloud.Count, rFiltNonSeek.Cloud.Count);
            Assert.Equal(rFiltSeek.Cloud.Points[rFiltSeek.Cloud.Count - 1], rFiltNonSeek.Cloud.Points[rFiltNonSeek.Cloud.Count - 1]);
        }

        [Fact]
        public void MaxPoints_DefaultExactBoundariesAndHardCap()
        {
            Assert.Equal(50_000_000L, new LasReadOptions().MaxPoints);

            byte[] data10 = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 10)
            });

            // Exact boundary: count == MaxPoints -> Ok; count == MaxPoints + 1 -> TooLarge.
            Assert.True(LasReader.Read(data10, new LasReadOptions { MaxPoints = 10 }).Ok);
            Assert.True(LasReader.Read(new ChunkedNonSeekableStream(data10, 19), new LasReadOptions { MaxPoints = 10 }).Ok);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(data10, new LasReadOptions { MaxPoints = 9 }).Status);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(new ChunkedNonSeekableStream(data10, 19), new LasReadOptions { MaxPoints = 9 }).Status);

            // Filtered exact boundary: 3 classes present (0, 37, 74 -> 3 points).
            var cls3 = new byte[] { 0, 37, 74 };
            Assert.True(LasReader.Read(data10, new LasReadOptions { MaxPoints = 3, Classes = cls3 }).Ok);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(data10, new LasReadOptions { MaxPoints = 2, Classes = cls3 }).Status);

            // MaxPoints = 0 and negative: 0-point file is Ok, non-empty file is TooLarge.
            byte[] data0 = BuildLas(new TestLasSpec { VersionMinor = 4, PointFormat = 6, Points = new List<TestPoint>() });
            Assert.True(LasReader.Read(data0, new LasReadOptions { MaxPoints = 0 }).Ok);
            Assert.True(LasReader.Read(data0, new LasReadOptions { MaxPoints = -5 }).Ok);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(data10, new LasReadOptions { MaxPoints = 0 }).Status);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(data10, new LasReadOptions { MaxPoints = -1 }).Status);

            // Hard internal cap (80,000,000) enforced even when caller passes long.MaxValue.
            byte[] claim80MPlus1 = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                ExtendedPointCountOverride = 80_000_001UL
            });
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(claim80MPlus1, new LasReadOptions { MaxPoints = long.MaxValue }).Status);
        }

        [Fact]
        public void Evlr_BadOffset_Truncated_AndOversizedWkt_FailCleanly()
        {
            // 1. Overlapping EVLR offset (startOfFirstEvlr < pointDataEnd) -> BadHeader
            byte[] overlapEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 4),
                StartOfFirstEvlrOverride = 100UL,
                NumEvlrsOverride = 1u
            });
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(overlapEvlr).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(new ChunkedNonSeekableStream(overlapEvlr, 17)).Status);

            // 2. Missing EVLR offset (startOfFirstEvlr == 0 with numEvlrs > 0) -> BadHeader
            byte[] zeroOffsetEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 2),
                StartOfFirstEvlrOverride = 0UL,
                NumEvlrsOverride = 1u
            });
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(zeroOffsetEvlr).Status);

            // 3. Truncated inside WKT CRS EVLR payload -> Truncated (not silent Ok with null CRS!)
            var evlrSpec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 2),
                Evlrs = new List<TestVlr> {
                    new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = Encoding.UTF8.GetBytes("PROJCS[\"TRUNC_TEST\"]\0") }
                }
            };
            byte[] fullEvlr = BuildLas(evlrSpec);
            byte[] cutEvlr = new byte[fullEvlr.Length - 5];
            Buffer.BlockCopy(fullEvlr, 0, cutEvlr, 0, cutEvlr.Length);
            Assert.Equal(LasStatus.Truncated, LasReader.Read(cutEvlr).Status);
            Assert.Equal(LasStatus.Truncated, LasReader.Read(new ChunkedNonSeekableStream(cutEvlr, 13)).Status);

            // 4. Tiny file claiming 1 MiB WKT EVLR payload -> Truncated with tiny allocation (both seekable and non-seekable)
            byte[] fake1MiBEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = new List<TestPoint>(),
                StartOfFirstEvlrOverride = 375UL,
                NumEvlrsOverride = 1u,
                TrailingBytes = BuildEvlrHeaderOnly("LASF_Projection", 2112, 1024UL * 1024UL)
            });
#if NETCOREAPP
            long before1M = GC.GetAllocatedBytesForCurrentThread();
#endif
            LasReadResult rFakeSeek = LasReader.Read(fake1MiBEvlr);
            LasReadResult rFakeStream = LasReader.Read(new ChunkedNonSeekableStream(fake1MiBEvlr, 32));
#if NETCOREAPP
            long alloc1M = GC.GetAllocatedBytesForCurrentThread() - before1M;
            Assert.True(alloc1M < 256L * 1024L, $"tiny truncated EVLR allocated {alloc1M} bytes");
#endif
            Assert.Equal(LasStatus.Truncated, rFakeSeek.Status);
            Assert.Equal(LasStatus.Truncated, rFakeStream.Status);

            // 5. Oversized WKT EVLR (> 1 MiB) -> TooLarge (not silent Ok dropping CRS)
            byte[] hugeWktEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = new List<TestPoint>(),
                StartOfFirstEvlrOverride = 375UL,
                NumEvlrsOverride = 1u,
                TrailingBytes = BuildEvlrHeaderOnly("LASF_Projection", 2112, 2UL * 1024UL * 1024UL)
            });
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(hugeWktEvlr).Status);
            Assert.Equal(LasStatus.TooLarge, LasReader.Read(new ChunkedNonSeekableStream(hugeWktEvlr, 32)).Status);
        }

        static byte[] BuildEvlrHeaderOnly(string userId, ushort recordId, ulong payloadLen)
        {
            byte[] eh = new byte[60];
            WriteFixedAscii(eh, 2, 16, userId);
            WriteUInt16LE(eh, 18, recordId);
            WriteUInt64LE(eh, 20, payloadLen);
            return eh;
        }

        [Fact]
        public void HeaderBounds_InvertedSentinelPreserved_And_ExtendedPublicHeader()
        {
            // Inverted empty-file sentinel bounds (+1e38 min, -1e38 max) must be preserved verbatim, not swapped.
            var sentinel = new AxisAlignedBox3d(1e38, 1e38, 1e38, -1e38, -1e38, -1e38);
            byte[] sentinelData = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                HeaderBoundsOverride = sentinel,
                Points = new List<TestPoint>()
            });
            LasReadResult rSent = LasReader.Read(sentinelData);
            Assert.True(rSent.Ok, rSent.Message);
            Assert.Equal(1e38, rSent.Cloud.HeaderBounds.Min.x);
            Assert.Equal(-1e38, rSent.Cloud.HeaderBounds.Max.x);
            Assert.Equal(AxisAlignedBox3d.Empty, rSent.Cloud.Bounds);

            // Extended public header (HeaderSize > expectedHeaderSize) reads Ok and rejects truncation inside extension.
            byte[] extHdr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                HeaderSizeOverride = 391, // 16 extra bytes beyond 375
                Points = MakeSamplePoints(true, 3)
            });
            Assert.True(LasReader.Read(extHdr).Ok);
            Assert.True(LasReader.Read(new ChunkedNonSeekableStream(extHdr, 19)).Ok);
            byte[] truncExt = new byte[380];
            Buffer.BlockCopy(extHdr, 0, truncExt, 0, truncExt.Length);
            Assert.Equal(LasStatus.Truncated, LasReader.Read(truncExt).Status);
            Assert.Equal(LasStatus.Truncated, LasReader.Read(new ChunkedNonSeekableStream(truncExt, 19)).Status);
        }

        [Fact]
        public void ExtremeRawInt32_NegativeOverflow_SubnormalScale_AndEmptyWktVlr()
        {
            // Extreme int32 raw coordinates (sign bit 31) and subnormal scale.
            var extremeSpec = new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Scale = new Vector3d(1e-310, 0.25, 0.5),
                Offset = new Vector3d(10.0, 20.0, 30.0),
                Points = new List<TestPoint> {
                    new TestPoint { RawX = int.MinValue, RawY = int.MinValue, RawZ = int.MaxValue },
                    new TestPoint { RawX = int.MaxValue, RawY = int.MaxValue, RawZ = int.MinValue }
                },
                Vlrs = new List<TestVlr> {
                    new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = Encoding.UTF8.GetBytes("PROJCS[\"KEEP_ME\"]\0") },
                    new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = new byte[] { 0, 0 } } // empty WKT must not clobber earlier WKT
                }
            };
            LasReadResult rExt = LasReader.Read(BuildLas(extremeSpec));
            Assert.True(rExt.Ok, rExt.Message);
            Assert.Equal(int.MinValue * 1e-310 + 10.0, rExt.Cloud.Points[0].x);
            Assert.Equal(int.MinValue * 0.25 + 20.0, rExt.Cloud.Points[0].y);
            Assert.Equal(int.MaxValue * 0.5 + 30.0, rExt.Cloud.Points[0].z);
            Assert.Equal("PROJCS[\"KEEP_ME\"]", rExt.Cloud.CrsWkt);

            // Negative overflow to -Infinity -> BadHeader.
            byte[] negOverflow = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Scale = new Vector3d(1e305, 1.0, 1.0),
                Offset = Vector3d.Zero,
                HeaderBoundsOverride = new AxisAlignedBox3d(0, 0, 0, 0, 0, 0),
                Points = new List<TestPoint> { new TestPoint { RawX = -1_000_000, RawY = 0, RawZ = 0 } }
            });
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(negOverflow).Status);
        }

        [Fact]
        public void LasColor16_ValueSemantics()
        {
            var a = new LasColor16(100, 200, 300);
            var b = new LasColor16(100, 200, 300);
            var c = new LasColor16(100, 200, 301);
            Assert.True(a == b);
            Assert.False(a != b);
            Assert.True(a != c);
            Assert.True(a.Equals((object)b));
            Assert.False(a.Equals((object)c));
            Assert.False(a.Equals("not a color"));
            Assert.Equal(a.GetHashCode(), b.GetHashCode());
            Assert.Equal("(100, 200, 300)", a.ToString());
        }

        [Fact]
        public void DefaultLasReadResult_IsNotOk()
        {
            LasReadResult d = default(LasReadResult);
            Assert.False(d.Ok);
            Assert.Null(d.Cloud);
            Assert.Equal(0L, d.UnexplainedBytes);
        }

        [Fact]
        public void CorruptGZipStream_ReturnsIoError_WithoutThrowing()
        {
            // Completely corrupt gzip header bytes throw InvalidDataException inside GZipStream.Read.
            byte[] badGzip = new byte[] { 0x1F, 0x8B, 0x08, 0xFF, 0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01, 0x02, 0x03 };
            using (var ms = new MemoryStream(badGzip, writable: false))
            using (var gz = new GZipStream(ms, CompressionMode.Decompress)) {
                LasReadResult r = LasReader.Read(gz);
                Assert.False(r.Ok);
                Assert.Equal(LasStatus.IoError, r.Status);
                Assert.Null(r.Cloud);
                Assert.False(string.IsNullOrEmpty(r.Message));
            }

            // Valid LAS compressed to gzip, then corrupted in its compressed payload / CRC trailer.
            byte[] validLas = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 100)
            });
            byte[] compressed;
            using (var outMs = new MemoryStream()) {
                using (var gzOut = new GZipStream(outMs, CompressionMode.Compress, leaveOpen: true))
                    gzOut.Write(validLas, 0, validLas.Length);
                compressed = outMs.ToArray();
            }
            // Flip bits near the middle of the deflate payload to trigger InvalidDataException mid-stream.
            compressed[compressed.Length / 2] ^= 0xFF;
            compressed[compressed.Length / 2 + 1] ^= 0x55;
            using (var inMs = new MemoryStream(compressed, writable: false))
            using (var gzIn = new GZipStream(inMs, CompressionMode.Decompress)) {
                LasReadResult r = LasReader.Read(gzIn);
                Assert.False(r.Ok);
                Assert.Null(r.Cloud);
                Assert.True(r.Status == LasStatus.IoError || r.Status == LasStatus.Truncated || r.Status == LasStatus.BadHeader,
                    "Unexpected status on corrupt gzip stream: " + r.Status);
            }
        }

        [Fact]
        public void UnexplainedBytes_DeclaredCountZero_FailsWithBadHeader()
        {
            // Review table row 1: 1,000 point records written, then header point count set to 0
            // (LAS 1.2 format 1, LAS 1.4 format 6 without EVLR, and LAS 1.4 format 6 with EVLR).
            var cases = new[] {
                (minor: (byte)2, fmt: (byte)1, recLen: 28, withEvlr: false),
                (minor: (byte)4, fmt: (byte)6, recLen: 30, withEvlr: false),
                (minor: (byte)4, fmt: (byte)6, recLen: 30, withEvlr: true)
            };

            foreach (var cfg in cases) {
                var spec = new TestLasSpec {
                    VersionMinor = cfg.minor,
                    PointFormat = cfg.fmt,
                    Points = MakeSamplePoints(cfg.fmt >= 6, 1000)
                };
                if (cfg.withEvlr) {
                    spec.Evlrs.Add(new TestVlr {
                        UserId = "LASF_Projection",
                        RecordId = 2112,
                        Payload = Encoding.UTF8.GetBytes("PROJCS[\"TEST\"]\0")
                    });
                }
                byte[] data = BuildLas(spec);
                // Overwrite header declared point count to 0 (legacy offset 107; LAS 1.4 extended offset 247).
                WriteUInt32LE(data, 107, 0u);
                if (cfg.minor >= 4)
                    WriteUInt64LE(data, 247, 0UL);

                long expectedTotal = 1000L * cfg.recLen;
                LasReadResult rSeek = LasReader.Read(data);
                LasReadResult rStream = LasReader.Read(new ChunkedNonSeekableStream(data, 127));

                Assert.False(rSeek.Ok);
                Assert.Equal(LasStatus.BadHeader, rSeek.Status);
                Assert.Null(rSeek.Cloud);
                Assert.Equal(expectedTotal, rSeek.UnexplainedBytes);
                Assert.Contains(expectedTotal.ToString(), rSeek.Message);

                Assert.False(rStream.Ok);
                Assert.Equal(LasStatus.BadHeader, rStream.Status);
                Assert.Null(rStream.Cloud);
                if (cfg.withEvlr)
                    Assert.Equal(expectedTotal, rStream.UnexplainedBytes);
                else
                    Assert.True(rStream.UnexplainedBytes >= cfg.recLen, $"expected >= {cfg.recLen}, got {rStream.UnexplainedBytes}");
                Assert.False(string.IsNullOrEmpty(rStream.Message));
            }
        }

        [Fact]
        public void UnexplainedBytes_LowCountAndWrongRecordLength_ReportedOnOk()
        {
            // Review table row 2: 1,000 records written, declared count lowered to 500 (LAS 1.2 fmt 1 and LAS 1.4 fmt 6, with & without EVLR).
            var lowCountCases = new[] {
                (minor: (byte)2, fmt: (byte)1, recLen: 28, withEvlr: false),
                (minor: (byte)4, fmt: (byte)6, recLen: 30, withEvlr: false),
                (minor: (byte)4, fmt: (byte)6, recLen: 30, withEvlr: true)
            };

            foreach (var cfg in lowCountCases) {
                var spec = new TestLasSpec {
                    VersionMinor = cfg.minor,
                    PointFormat = cfg.fmt,
                    Points = MakeSamplePoints(cfg.fmt >= 6, 1000)
                };
                if (cfg.withEvlr) {
                    spec.Evlrs.Add(new TestVlr {
                        UserId = "LASF_Projection",
                        RecordId = 2112,
                        Payload = Encoding.UTF8.GetBytes("PROJCS[\"TEST\"]\0")
                    });
                }
                byte[] data = BuildLas(spec);
                if (cfg.minor < 4) {
                    WriteUInt32LE(data, 107, 500u);
                } else {
                    WriteUInt32LE(data, 107, 0u);
                    WriteUInt64LE(data, 247, 500UL);
                }

                long expectedLeft = 500L * cfg.recLen;
                LasReadResult rSeek = LasReader.Read(data);
                LasReadResult rStream = LasReader.Read(new ChunkedNonSeekableStream(data, 131));

                Assert.True(rSeek.Ok, rSeek.Message);
                Assert.Equal(LasStatus.Ok, rSeek.Status);
                Assert.Equal(500, rSeek.Cloud.Count);
                Assert.Equal(expectedLeft, rSeek.UnexplainedBytes);
                Assert.Contains(expectedLeft.ToString(), rSeek.Message);

                Assert.True(rStream.Ok, rStream.Message);
                Assert.Equal(LasStatus.Ok, rStream.Status);
                Assert.Equal(500, rStream.Cloud.Count);
                if (cfg.withEvlr)
                    Assert.Equal(expectedLeft, rStream.UnexplainedBytes);
                else
                    Assert.True(rStream.UnexplainedBytes >= cfg.recLen);
                Assert.False(string.IsNullOrEmpty(rStream.Message));
            }

            // Review table row 3: 1,000 format-1 records (28 bytes each = 28,000 bytes),
            // header point format byte changed to 0 and record length changed to 20 -> 8,000 bytes left over.
            byte[] wrongStride = BuildLas(new TestLasSpec {
                VersionMinor = 2,
                PointFormat = 1,
                Points = MakeSamplePoints(false, 1000)
            });
            wrongStride[104] = 0; // format byte 0
            WriteUInt16LE(wrongStride, 105, 20); // record length 20 instead of 28

            LasReadResult rStrideSeek = LasReader.Read(wrongStride);
            LasReadResult rStrideStream = LasReader.Read(new ChunkedNonSeekableStream(wrongStride, 97));

            Assert.True(rStrideSeek.Ok, rStrideSeek.Message);
            Assert.Equal(1000, rStrideSeek.Cloud.Count);
            Assert.Equal(8000L, rStrideSeek.UnexplainedBytes);
            Assert.Contains("8000", rStrideSeek.Message);

            Assert.True(rStrideStream.Ok, rStrideStream.Message);
            Assert.Equal(1000, rStrideStream.Cloud.Count);
            Assert.Equal(20L, rStrideStream.UnexplainedBytes);
            Assert.False(string.IsNullOrEmpty(rStrideStream.Message));
        }

        [Fact]
        public void UnexplainedBytes_SubRecordPaddingAndWaveformAndEvlr_HandledCorrectly()
        {
            // 1. Sub-record trailing bytes (recordLen - 1 = 29 bytes for fmt 6) stay silent (UnexplainedBytes == 0, Message == "").
            foreach (int ptCount in new[] { 0, 5 }) {
                byte[] padded = BuildLas(new TestLasSpec {
                    VersionMinor = 4,
                    PointFormat = 6,
                    Points = MakeSamplePoints(true, ptCount),
                    TrailingBytes = new byte[29]
                });
                foreach (var r in new[] { LasReader.Read(padded), LasReader.Read(new ChunkedNonSeekableStream(padded, 17)) }) {
                    Assert.True(r.Ok, r.Message);
                    Assert.Equal(0L, r.UnexplainedBytes);
                    Assert.Equal("", r.Message);
                }
            }

            // 2. LAS 1.3 format 4 with internal waveform packet data starting right at pointDataEnd -> 0 unexplained bytes.
            const int nPts = 50;
            ulong wfOffset13 = 235UL + (ulong)nPts * 57UL;
            byte[] validWf13 = BuildLas(new TestLasSpec {
                VersionMinor = 3,
                PointFormat = 4,
                Points = MakeSamplePoints(false, nPts),
                StartOfWaveformDataOverride = wfOffset13,
                TrailingBytes = new byte[2000]
            });
            foreach (var r in new[] { LasReader.Read(validWf13), LasReader.Read(new ChunkedNonSeekableStream(validWf13, 41)) }) {
                Assert.True(r.Ok, r.Message);
                Assert.Equal(0L, r.UnexplainedBytes);
                Assert.Equal("", r.Message);
            }

            // Lower declared count in LAS 1.3 waveform file from 50 to 20 -> 30 * 57 = 1,710 unexplained bytes before waveform!
            byte[] lowWf13 = (byte[])validWf13.Clone();
            WriteUInt32LE(lowWf13, 107, 20u);
            LasReadResult rLowWfSeek = LasReader.Read(lowWf13);
            LasReadResult rLowWfStream = LasReader.Read(new ChunkedNonSeekableStream(lowWf13, 41));
            Assert.True(rLowWfSeek.Ok);
            Assert.Equal(30L * 57L, rLowWfSeek.UnexplainedBytes);
            Assert.False(string.IsNullOrEmpty(rLowWfSeek.Message));
            Assert.True(rLowWfStream.Ok);
            Assert.Equal(57L, rLowWfStream.UnexplainedBytes);
            Assert.False(string.IsNullOrEmpty(rLowWfStream.Message));

            // Set declared count to 0 in LAS 1.3 waveform file -> BadHeader!
            byte[] zeroWf13 = (byte[])validWf13.Clone();
            WriteUInt32LE(zeroWf13, 107, 0u);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(zeroWf13).Status);
            Assert.Equal(LasStatus.BadHeader, LasReader.Read(new ChunkedNonSeekableStream(zeroWf13, 41)).Status);

            // 3. LAS 1.4 format 9 with EVLR followed by waveform data at evlrEnd -> 0 unexplained bytes.
            byte[] wktPayload = Encoding.UTF8.GetBytes("PROJCS[\"WF\"]\0");
            ulong evlrStart = 375UL + (ulong)nPts * 59UL;
            ulong evlrEnd = evlrStart + 60UL + (ulong)wktPayload.Length;
            byte[] validWfAfterEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 9,
                Points = MakeSamplePoints(true, nPts),
                Evlrs = new List<TestVlr> {
                    new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = wktPayload }
                },
                StartOfWaveformDataOverride = evlrEnd,
                TrailingBytes = new byte[1500]
            });
            foreach (var r in new[] { LasReader.Read(validWfAfterEvlr), LasReader.Read(new ChunkedNonSeekableStream(validWfAfterEvlr, 53)) }) {
                Assert.True(r.Ok, r.Message);
                Assert.Equal(0L, r.UnexplainedBytes);
                Assert.Equal("", r.Message);
            }

            // 4. LAS 1.4 with EVLR and unexplained trailing bytes after the EVLR -> detected on both seekable & non-seekable.
            byte[] trailingAfterEvlr = BuildLas(new TestLasSpec {
                VersionMinor = 4,
                PointFormat = 6,
                Points = MakeSamplePoints(true, 10),
                Evlrs = new List<TestVlr> {
                    new TestVlr { UserId = "LASF_Projection", RecordId = 2112, Payload = wktPayload }
                },
                TrailingBytes = new byte[90] // 3 records after EVLR
            });
            LasReadResult rAfterSeek = LasReader.Read(trailingAfterEvlr);
            LasReadResult rAfterStream = LasReader.Read(new ChunkedNonSeekableStream(trailingAfterEvlr, 29));
            Assert.True(rAfterSeek.Ok);
            Assert.Equal(90L, rAfterSeek.UnexplainedBytes);
            Assert.False(string.IsNullOrEmpty(rAfterSeek.Message));
            Assert.True(rAfterStream.Ok);
            Assert.Equal(30L, rAfterStream.UnexplainedBytes);
            Assert.False(string.IsNullOrEmpty(rAfterStream.Message));
        }
    }
}
