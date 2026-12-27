using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class LasWriterAndLazHookTests
    {
        static readonly int[] MinRecordLengths = { 20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67 };

        static LasPointCloud MakeCloud(byte format, int count, bool includeWkt = true, Vector3d? origin = null)
        {
            bool extended = format >= 6;
            bool hasGps = format == 1 || format == 3 || extended;
            bool hasRgb = format == 2 || format == 3 || format == 7 || format == 8;
            bool hasNir = format == 8;

            Vector3d orig = origin ?? new Vector3d(350000.0, 5600000.0, 120.0);
            var pts = new Vector3d[count];
            var cls = new byte[count];
            var intensity = new ushort[count];
            var ret = new byte[count];
            var nret = new byte[count];
            var flags = new LasClassificationFlags[count];
            var gps = hasGps ? new double[count] : null;
            var rgb = hasRgb ? new LasColor16[count] : null;
            var nir = hasNir ? new ushort[count] : null;

            for (int i = 0; i < count; ++i) {
                // Dyadic fractions guarantee exact binary64 representation across all runtimes.
                pts[i] = new Vector3d(
                    orig.x + (i - count / 2) * 1.25 + (i % 3) * 0.125,
                    orig.y + (i * 2.5) - 0.5,
                    orig.z + (i % 7) * 0.0625);
                cls[i] = extended ? (byte)((i * 19) % 256) : (byte)((i * 7) % 32);
                intensity[i] = (ushort)((i * 4099) % 65536);
                byte maxRet = extended ? (byte)15 : (byte)7;
                byte nr = (byte)(1 + (i % maxRet));
                byte rn = (byte)(1 + (i % nr));
                ret[i] = rn;
                nret[i] = nr;

                LasClassificationFlags f = LasClassificationFlags.None;
                if ((i & 1) != 0) f |= LasClassificationFlags.Synthetic;
                if ((i & 2) != 0) f |= LasClassificationFlags.KeyPoint;
                if ((i & 4) != 0) f |= LasClassificationFlags.Withheld;
                if (extended && (i & 8) != 0) f |= LasClassificationFlags.Overlap;
                flags[i] = f;

                if (gps != null)
                    gps[i] = 100000.0 + i * 0.125 + (i % 5) * 0.03125;
                if (rgb != null)
                    rgb[i] = new LasColor16((ushort)(i * 1021), (ushort)(65535 - i * 977), (ushort)(i * 2039));
                if (nir != null)
                    nir[i] = (ushort)((i * 8191) % 65536);
            }

            string wkt = includeWkt ? "COMPD_CS[\"ETRS89 / UTM zone 32N + DHHN2016\"]" : null;
            return new LasPointCloud(pts, cls, intensity, ret, nret, flags, rgb, gps, nir, wkt);
        }

        [Theory]
        [InlineData(2, 0)]
        [InlineData(2, 1)]
        [InlineData(2, 2)]
        [InlineData(2, 3)]
        [InlineData(4, 0)]
        [InlineData(4, 1)]
        [InlineData(4, 2)]
        [InlineData(4, 3)]
        [InlineData(4, 6)]
        [InlineData(4, 7)]
        [InlineData(4, 8)]
        public void RoundTrip_AllVersionsAndFormats_PreservesAllFieldsAndHeader(byte minor, byte format)
        {
            bool extended = format >= 6;
            bool hasGps = format == 1 || format == 3 || extended;
            bool hasRgb = format == 2 || format == 3 || format == 7 || format == 8;
            bool hasNir = format == 8;

            LasPointCloud src = MakeCloud(format, 24, includeWkt: true);
            var opts = new LasWriteOptions {
                VersionMajor = 1,
                VersionMinor = minor,
                PointDataRecordFormat = format,
                ScaleFactor = new Vector3d(1.0 / 16.0, 1.0 / 16.0, 1.0 / 16.0),
                Offset = new Vector3d(350000.0, 5600000.0, 120.0),
                SystemIdentifier = "UNIT_TEST_SYS",
                GeneratingSoftware = "UNIT_TEST_GEN",
                CreationDayOfYear = 42,
                CreationYear = 2026
            };

            byte[] bytes;
            LasWriteResult wr;
            using (var ms = new MemoryStream()) {
                wr = LasWriter.Write(ms, src, opts);
                Assert.True(ms.CanWrite);
                bytes = ms.ToArray();
            }

            Assert.True(wr.Ok, wr.Error);
            Assert.Equal(LasWriteStatus.Success, wr.Status);
            Assert.Equal(src.Count, wr.PointsWritten);
            Assert.Equal(bytes.Length, wr.BytesWritten);
            Assert.Equal(opts.ScaleFactor.Value, wr.AppliedScale);
            Assert.Equal(opts.Offset.Value, wr.AppliedOffset);
            Assert.Equal("", wr.Error);

            // Inspect raw ASPRS header fields directly.
            Assert.Equal((byte)'L', bytes[0]);
            Assert.Equal((byte)'A', bytes[1]);
            Assert.Equal((byte)'S', bytes[2]);
            Assert.Equal((byte)'F', bytes[3]);
            Assert.Equal(1, bytes[24]);
            Assert.Equal(minor, bytes[25]);
            Assert.Equal((ushort)42, ReadUInt16LE(bytes, 90));
            Assert.Equal((ushort)2026, ReadUInt16LE(bytes, 92));
            Assert.Equal((ushort)(minor == 2 ? 227 : 375), ReadUInt16LE(bytes, 94));
            Assert.Equal(format, bytes[104]);
            Assert.Equal((ushort)MinRecordLengths[format], ReadUInt16LE(bytes, 105));

            ushort globalEnc = ReadUInt16LE(bytes, 6);
            if (minor == 4)
                Assert.Equal(1 << 4, globalEnc & (1 << 4));
            else
                Assert.Equal(0, globalEnc & (1 << 4));

            uint legacyCount = ReadUInt32LE(bytes, 107);
            if (minor == 2 || !extended)
                Assert.Equal((uint)src.Count, legacyCount);
            else
                Assert.Equal(0u, legacyCount);

            if (minor == 4) {
                Assert.Equal((ulong)src.Count, ReadUInt64LE(bytes, 247));
                Assert.Equal(1u, ReadUInt32LE(bytes, 243));
                Assert.Equal(0u, ReadUInt32LE(bytes, 100));
            } else {
                Assert.Equal(1u, ReadUInt32LE(bytes, 100));
            }

            // Round-trip via LasReader (both seekable and non-seekable).
            foreach (bool seekable in new[] { true, false }) {
                LasReadResult rr = seekable
                    ? LasReader.Read(bytes)
                    : LasReader.Read(new LasReaderTests.ChunkedNonSeekableStream(bytes, 29));
                Assert.True(rr.Ok, $"seekable={seekable}: {rr.Status} {rr.Message}");
                Assert.Equal(0L, rr.UnexplainedBytes);
                LasPointCloud dst = rr.Cloud;
                Assert.Equal(src.Count, dst.Count);
                Assert.Equal(minor, dst.VersionMinor);
                Assert.Equal(format, dst.PointFormat);
                Assert.Equal(src.CrsWkt, dst.CrsWkt);
                Assert.Equal(hasGps, dst.HasGpsTime);
                Assert.Equal(hasRgb, dst.HasRgb);
                Assert.Equal(hasNir, dst.HasNir);
                Assert.Equal(dst.Bounds.Min, dst.HeaderBounds.Min);
                Assert.Equal(dst.Bounds.Max, dst.HeaderBounds.Max);

                for (int i = 0; i < src.Count; ++i) {
                    Assert.Equal(src.Points[i].x, dst.Points[i].x);
                    Assert.Equal(src.Points[i].y, dst.Points[i].y);
                    Assert.Equal(src.Points[i].z, dst.Points[i].z);
                    Assert.Equal(src.Intensity[i], dst.Intensity[i]);
                    Assert.Equal(src.Classification[i], dst.Classification[i]);
                    Assert.Equal(src.ReturnNumber[i], dst.ReturnNumber[i]);
                    Assert.Equal(src.NumberOfReturns[i], dst.NumberOfReturns[i]);
                    Assert.Equal(src.ClassificationFlags[i], dst.ClassificationFlags[i]);
                    if (hasGps)
                        Assert.Equal(BitConverter.DoubleToInt64Bits(src.GpsTime[i]), BitConverter.DoubleToInt64Bits(dst.GpsTime[i]));
                    if (hasRgb)
                        Assert.Equal(src.Rgb[i], dst.Rgb[i]);
                    if (hasNir)
                        Assert.Equal(src.Nir[i], dst.Nir[i]);
                }
            }
        }

        [Fact]
        public void RoundTrip_EmptyCloud_AllFormats_WritesZeroBounds()
        {
            var empty = new LasPointCloud(Array.Empty<Vector3d>());
            foreach (var pair in new[] { new[] { (byte)2, (byte)0 }, new[] { (byte)2, (byte)3 }, new[] { (byte)4, (byte)6 }, new[] { (byte)4, (byte)8 } }) {
                var opts = new LasWriteOptions { VersionMinor = pair[0], PointDataRecordFormat = pair[1] };
                using (var ms = new MemoryStream()) {
                    LasWriteResult wr = LasWriter.Write(ms, empty, opts);
                    Assert.True(wr.Ok, wr.Error);
                    Assert.Equal(0L, wr.PointsWritten);
                    byte[] bytes = ms.ToArray();
                    Assert.Equal(pair[0] == 2 ? 227 : 375, bytes.Length);
                    Assert.Equal(bytes.Length, wr.BytesWritten);

                    LasReadResult rr = LasReader.Read(bytes);
                    Assert.True(rr.Ok, rr.Message);
                    Assert.Equal(0, rr.Cloud.Count);
                    Assert.Equal(Vector3d.Zero, rr.Cloud.HeaderBounds.Min);
                    Assert.Equal(Vector3d.Zero, rr.Cloud.HeaderBounds.Max);
                    Assert.Equal(AxisAlignedBox3d.Empty, rr.Cloud.Bounds);
                }
            }
        }

        [Fact]
        public void RoundTrip_Utm1e8Coordinates_AutoScalePreservesSubMillimetrePrecision()
        {
            var origin = new Vector3d(100_000_000.1234, 200_000_000.5678, 300_000.9012);
            LasPointCloud src = MakeCloud(6, 32, includeWkt: true, origin: origin);
            byte[] bytes;
            LasWriteResult wr;
            using (var ms = new MemoryStream()) {
                wr = LasWriter.Write(ms, src, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 6 });
                bytes = ms.ToArray();
            }

            Assert.True(wr.Ok, wr.Error);
            Assert.True(wr.AppliedScale.x > 0 && wr.AppliedScale.x <= 0.001);
            Assert.True(wr.AppliedScale.y > 0 && wr.AppliedScale.y <= 0.001);
            Assert.True(wr.AppliedScale.z > 0 && wr.AppliedScale.z <= 0.001);

            LasReadResult rr = LasReader.Read(bytes);
            Assert.True(rr.Ok, rr.Message);
            for (int i = 0; i < src.Count; ++i) {
                Assert.True(Math.Abs(rr.Cloud.Points[i].x - src.Points[i].x) < 1e-3);
                Assert.True(Math.Abs(rr.Cloud.Points[i].y - src.Points[i].y) < 1e-3);
                Assert.True(Math.Abs(rr.Cloud.Points[i].z - src.Points[i].z) < 1e-3);
            }

            // Also verify raw int32 values stay strictly inside [int.MinValue + 1, int.MaxValue - 1].
            int dataOffset = (int)ReadUInt32LE(bytes, 96);
            int recLen = ReadUInt16LE(bytes, 105);
            for (int i = 0; i < src.Count; ++i) {
                int o = dataOffset + i * recLen;
                Assert.InRange(ReadInt32LE(bytes, o), int.MinValue + 1, int.MaxValue - 1);
                Assert.InRange(ReadInt32LE(bytes, o + 4), int.MinValue + 1, int.MaxValue - 1);
                Assert.InRange(ReadInt32LE(bytes, o + 8), int.MinValue + 1, int.MaxValue - 1);
            }
        }

        [Fact]
        public void RoundTrip_HugeSpan1e8_AutoScaleAvoidsInt32Overflow()
        {
            var src = new LasPointCloud(new[] {
                new Vector3d(0.0, -50_000_000.0, -1e7),
                new Vector3d(100_000_000.0, 50_000_000.0, 1e7),
                new Vector3d(42_500_000.0, 12_345_678.5, 0.0)
            });

            byte[] bytes;
            LasWriteResult wr;
            using (var ms = new MemoryStream()) {
                wr = LasWriter.Write(ms, src);
                bytes = ms.ToArray();
            }

            Assert.True(wr.Ok, wr.Error);
            LasReadResult rr = LasReader.Read(bytes);
            Assert.True(rr.Ok, rr.Message);
            for (int i = 0; i < src.Count; ++i) {
                Assert.True(Math.Abs(rr.Cloud.Points[i].x - src.Points[i].x) <= wr.AppliedScale.x * 0.500001);
                Assert.True(Math.Abs(rr.Cloud.Points[i].y - src.Points[i].y) <= wr.AppliedScale.y * 0.500001);
                Assert.True(Math.Abs(rr.Cloud.Points[i].z - src.Points[i].z) <= wr.AppliedScale.z * 0.500001);
            }
        }

        [Fact]
        public void Write_DeterministicByteForByte_ReuseOptions_AndLeavesStreamOpen()
        {
            LasPointCloud cloudA = MakeCloud(7, 15, includeWkt: true);
            LasPointCloud cloudB = MakeCloud(7, 9, includeWkt: false, origin: new Vector3d(-50.0, 20.0, 5.0));
            var sharedOpts = new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 7 };

            byte[] a1 = WriteToBytes(cloudA, sharedOpts, out bool open1);
            byte[] b1 = WriteToBytes(cloudB, sharedOpts, out bool open2);
            byte[] a2 = WriteToBytes(cloudA, sharedOpts, out bool open3);
            byte[] aFresh = WriteToBytes(cloudA, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 7 }, out _);

            Assert.True(open1 && open2 && open3);
            Assert.Equal(a1, a2);
            Assert.Equal(a1, aFresh);
            Assert.NotEqual(a1, b1);

            // File overload matches stream overload byte-for-byte.
            string tmp = Path.Combine(Path.GetTempPath(), "g3_laswriter_" + Guid.NewGuid().ToString("N") + ".las");
            try {
                LasWriteResult fwr = LasWriter.Write(tmp, cloudA, sharedOpts);
                Assert.True(fwr.Ok, fwr.Error);
                byte[] fileBytes = File.ReadAllBytes(tmp);
                Assert.Equal(a1, fileBytes);
                Assert.Equal(fileBytes.Length, fwr.BytesWritten);
            } finally {
                if (File.Exists(tmp))
                    File.Delete(tmp);
            }

            // Writing into a stream at a non-zero offset appends cleanly and reports delta bytes written.
            using (var ms = new MemoryStream()) {
                ms.Write(new byte[] { 1, 2, 3, 4, 5 }, 0, 5);
                LasWriteResult wr = LasWriter.Write(ms, cloudA, sharedOpts);
                Assert.True(wr.Ok, wr.Error);
                Assert.Equal(a1.Length, wr.BytesWritten);
                Assert.Equal(5 + a1.Length, ms.Length);
                byte[] all = ms.ToArray();
                byte[] tail = new byte[a1.Length];
                Buffer.BlockCopy(all, 5, tail, 0, a1.Length);
                Assert.Equal(a1, tail);
            }
        }

        [Fact]
        public void Write_SimilarityAll_PowerOfTwoBitIdentical()
        {
            var basePts = new[] {
                new Vector3d(-4.25, -2.5, 0.125),
                new Vector3d(1.5, 3.75, 2.0),
                new Vector3d(6.0, -1.125, 4.5),
                new Vector3d(-0.75, 5.25, -1.75)
            };

            byte[] identityBytes = null;
            int[] identityRaw = null;
            double maxSize = 10.0;

            foreach (Similarity sim in Similarity.All()) {
                var pts = new Vector3d[basePts.Length];
                for (int i = 0; i < basePts.Length; ++i)
                    pts[i] = sim.Apply(basePts[i]);

                var cloud = new LasPointCloud(pts);
                byte[] bytes = WriteToBytes(cloud, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 6 }, out _);
                LasReadResult rr = LasReader.Read(bytes);
                Assert.True(rr.Ok, sim.Name + ": " + rr.Message);

                double tol = sim.Resolution(maxSize) * 4.0 + Math.Sqrt(3.0) * (wrMaxScale(bytes) / sim.Scale) * 0.500001;
                for (int i = 0; i < basePts.Length; ++i) {
                    Vector3d back = sim.Inverse(rr.Cloud.Points[i]);
                    Assert.True(back.Distance(basePts[i]) <= tol, $"{sim.Name} pt {i}: err={back.Distance(basePts[i])}, tol={tol}");
                }

                int[] raw = ExtractRawCoords(bytes);
                if (sim == Similarity.Identity) {
                    identityBytes = bytes;
                    identityRaw = raw;
                } else if (sim.IsExact) {
                    Assert.Equal(identityRaw, raw);
                    LasReadResult idRead = LasReader.Read(identityBytes);
                    for (int i = 0; i < basePts.Length; ++i) {
                        Vector3d back = sim.Inverse(rr.Cloud.Points[i]);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(idRead.Cloud.Points[i].x), BitConverter.DoubleToInt64Bits(back.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(idRead.Cloud.Points[i].y), BitConverter.DoubleToInt64Bits(back.y));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(idRead.Cloud.Points[i].z), BitConverter.DoubleToInt64Bits(back.z));
                    }
                }
            }
        }

        [Fact]
        public void Write_ValidationErrors_AndExactInt32Boundaries()
        {
            var valid = MakeCloud(6, 4);

            // Null/invalid target inputs.
            Assert.Equal(LasWriteStatus.InvalidInput, LasWriter.Write((Stream)null, valid).Status);
            Assert.Equal(LasWriteStatus.InvalidInput, LasWriter.Write("", valid).Status);
            Assert.Equal(LasWriteStatus.InvalidInput, LasWriter.Write(new MemoryStream(), null).Status);
            Assert.Equal(LasWriteStatus.IOError, LasWriter.Write(new MemoryStream(new byte[16], writable: false), valid).Status);

            // Unsupported versions and format combos (0 bytes emitted).
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMajor = 2, VersionMinor = 4 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 1, PointDataRecordFormat = 0 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 3, PointDataRecordFormat = 0 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 5, PointDataRecordFormat = 6 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 6 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 7 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 8 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 4 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 9 }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 134 }, LasWriteStatus.InvalidInput);

            // Non-finite coordinates and GPS times.
            var nanCloud = new LasPointCloud(new[] { new Vector3d(double.NaN, 0, 0) });
            var infCloud = new LasPointCloud(new[] { new Vector3d(0, double.PositiveInfinity, 0) });
            AssertFailNoBytes(nanCloud, new LasWriteOptions { RejectNonFinite = true }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(infCloud, new LasWriteOptions { RejectNonFinite = true }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(nanCloud, new LasWriteOptions { RejectNonFinite = false }, LasWriteStatus.CoordinateRangeOverflow);
            var badGps = new LasPointCloud(new[] { new Vector3d(0, 0, 0) }, gpsTime: new[] { double.NegativeInfinity });
            AssertFailNoBytes(badGps, new LasWriteOptions { PointDataRecordFormat = 6, RejectNonFinite = true }, LasWriteStatus.InvalidInput);

            // Invalid explicit scale / offset.
            AssertFailNoBytes(valid, new LasWriteOptions { ScaleFactor = new Vector3d(0, 1, 1) }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { ScaleFactor = new Vector3d(1, -0.01, 1) }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { ScaleFactor = new Vector3d(double.NaN, 1, 1) }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { ScaleFactor = new Vector3d(double.PositiveInfinity, 1, 1) }, LasWriteStatus.InvalidInput);
            AssertFailNoBytes(valid, new LasWriteOptions { Offset = new Vector3d(0, double.NaN, 0) }, LasWriteStatus.InvalidInput);

            // Exact int32 quantization boundary: int.MaxValue - 1 (2147483647) succeeds, int.MaxValue + 1 (2147483648) fails!
            var atCap = new LasPointCloud(new[] { new Vector3d(2147483647.0, 0, 0) });
            using (var ms = new MemoryStream()) {
                LasWriteResult ok = LasWriter.Write(ms, atCap, new LasWriteOptions { ScaleFactor = Vector3d.One, Offset = Vector3d.Zero });
                Assert.True(ok.Ok, ok.Error);
            }
            var pastCap = new LasPointCloud(new[] { new Vector3d(2147483648.0, 0, 0) });
            AssertFailNoBytes(pastCap, new LasWriteOptions { ScaleFactor = Vector3d.One, Offset = Vector3d.Zero }, LasWriteStatus.CoordinateRangeOverflow);
            var negPastCap = new LasPointCloud(new[] { new Vector3d(-2147483648.0, 0, 0) });
            AssertFailNoBytes(negPastCap, new LasWriteOptions { ScaleFactor = Vector3d.One, Offset = Vector3d.Zero }, LasWriteStatus.CoordinateRangeOverflow);

            // Legacy attribute limits (format 0-3).
            var cls32 = new LasPointCloud(new[] { Vector3d.Zero }, classification: new byte[] { 32 });
            AssertFailNoBytes(cls32, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 0 }, LasWriteStatus.InvalidInput);
            var ret8 = new LasPointCloud(new[] { Vector3d.Zero }, returnNumber: new byte[] { 8 }, numberOfReturns: new byte[] { 8 });
            AssertFailNoBytes(ret8, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 3 }, LasWriteStatus.InvalidInput);
            var overlap = new LasPointCloud(new[] { Vector3d.Zero }, classificationFlags: new[] { LasClassificationFlags.Overlap });
            AssertFailNoBytes(overlap, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 2 }, LasWriteStatus.InvalidInput);
            var ret16 = new LasPointCloud(new[] { Vector3d.Zero }, returnNumber: new byte[] { 16 }, numberOfReturns: new byte[] { 16 });
            AssertFailNoBytes(ret16, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 6 }, LasWriteStatus.InvalidInput);

            // WKT constraints: embedded NUL rejected; > 65535 bytes rejected on LAS 1.2 VLR but allowed on LAS 1.4 EVLR.
            AssertFailNoBytes(valid, new LasWriteOptions { WktCoordinateSystem = "A\0B" }, LasWriteStatus.InvalidInput);
            string longWkt = new string('X', 70000);
            AssertFailNoBytes(valid, new LasWriteOptions { VersionMinor = 2, PointDataRecordFormat = 0, WktCoordinateSystem = longWkt }, LasWriteStatus.InvalidInput);
            using (var ms = new MemoryStream()) {
                LasWriteResult ok14 = LasWriter.Write(ms, valid, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 6, WktCoordinateSystem = longWkt });
                Assert.True(ok14.Ok, ok14.Error);
                LasReadResult rr = LasReader.Read(ms.ToArray());
                Assert.True(rr.Ok, rr.Message);
                Assert.Equal(longWkt, rr.Cloud.CrsWkt);
            }

            // Stream throwing IOException maps to IOError.
            var throwing = new ThrowingWriteStream();
            Assert.Equal(LasWriteStatus.IOError, LasWriter.Write(throwing, valid).Status);
        }

        [Fact]
        public void Write_Cancellation_PreAndMidLoop()
        {
            var small = MakeCloud(6, 10);
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                AssertFailNoBytes(small, new LasWriteOptions { Cancel = cts.Token }, LasWriteStatus.Cancelled);
            }

            // 5,000 points * 30 bytes = 150 KB (> 64 KB chunk buffer) so cancelling on first chunk Write cancels mid-loop.
            LasPointCloud large = MakeCloud(6, 5000);
            using (var cts = new CancellationTokenSource())
            using (var stream = new CancelAfterFirstWriteStream(cts)) {
                LasWriteResult wr = LasWriter.Write(stream, large, new LasWriteOptions { Cancel = cts.Token });
                Assert.Equal(LasWriteStatus.Cancelled, wr.Status);
                Assert.Equal(0L, wr.PointsWritten);
                Assert.True(wr.BytesWritten > 0L);
                Assert.True(stream.CanWrite);
            }
        }

        [Fact]
        public void Write_NullOptionalArrays_WktPrecedence_AndReturnHistograms()
        {
            var pts = new[] {
                new Vector3d(1, 2, 3),
                new Vector3d(4, 5, 6),
                new Vector3d(7, 8, 9)
            };
            var minimal = new LasPointCloud(pts, crsWkt: "PROJCS[\"FROM_CLOUD\"]");
            using (var ms = new MemoryStream()) {
                LasWriteResult wr = LasWriter.Write(ms, minimal, new LasWriteOptions {
                    VersionMinor = 4,
                    PointDataRecordFormat = 8,
                    SystemIdentifier = new string('S', 40),
                    GeneratingSoftware = null
                });
                Assert.True(wr.Ok, wr.Error);
                byte[] bytes = ms.ToArray();
                // SystemIdentifier truncated to 32 bytes; GeneratingSoftware null -> all zero bytes.
                for (int i = 0; i < 32; ++i)
                    Assert.Equal((byte)'S', bytes[26 + i]);
                for (int i = 0; i < 32; ++i)
                    Assert.Equal(0, bytes[58 + i]);

                LasReadResult rr = LasReader.Read(bytes);
                Assert.True(rr.Ok, rr.Message);
                Assert.Equal("PROJCS[\"FROM_CLOUD\"]", rr.Cloud.CrsWkt);
                Assert.Equal(new byte[] { 1, 1, 1 }, rr.Cloud.ReturnNumber);
                Assert.Equal(new byte[] { 1, 1, 1 }, rr.Cloud.NumberOfReturns);
                Assert.Equal(new double[] { 0, 0, 0 }, rr.Cloud.GpsTime);
                Assert.Equal(new ushort[] { 0, 0, 0 }, rr.Cloud.Nir);
            }

            // Explicit empty WktCoordinateSystem suppresses cloud.CrsWkt; non-empty overrides it.
            byte[] suppressed = WriteToBytes(minimal, new LasWriteOptions { WktCoordinateSystem = "" }, out _);
            Assert.Null(LasReader.Read(suppressed).Cloud.CrsWkt);
            Assert.Equal(0, ReadUInt16LE(suppressed, 6) & (1 << 4));
            byte[] overridden = WriteToBytes(minimal, new LasWriteOptions { WktCoordinateSystem = "PROJCS[\"OVERRIDE\"]" }, out _);
            Assert.Equal("PROJCS[\"OVERRIDE\"]", LasReader.Read(overridden).Cloud.CrsWkt);

            // Return-number histogram verification (legacy 1..5 on fmt 0-3, extended 1..15 on LAS 1.4).
            var histCloud = new LasPointCloud(
                new[] { Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ },
                returnNumber: new byte[] { 1, 2, 5, 1 },
                numberOfReturns: new byte[] { 5, 5, 5, 1 });
            byte[] fmt3Bytes = WriteToBytes(histCloud, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 3 }, out _);
            Assert.Equal(2u, ReadUInt32LE(fmt3Bytes, 111 + 0 * 4));
            Assert.Equal(1u, ReadUInt32LE(fmt3Bytes, 111 + 1 * 4));
            Assert.Equal(1u, ReadUInt32LE(fmt3Bytes, 111 + 4 * 4));
            Assert.Equal(2UL, ReadUInt64LE(fmt3Bytes, 255 + 0 * 8));
            Assert.Equal(1UL, ReadUInt64LE(fmt3Bytes, 255 + 1 * 8));
            Assert.Equal(1UL, ReadUInt64LE(fmt3Bytes, 255 + 4 * 8));

            byte[] fmt6Bytes = WriteToBytes(histCloud, new LasWriteOptions { VersionMinor = 4, PointDataRecordFormat = 6 }, out _);
            for (int r = 0; r < 5; ++r)
                Assert.Equal(0u, ReadUInt32LE(fmt6Bytes, 111 + r * 4));
            Assert.Equal(2UL, ReadUInt64LE(fmt6Bytes, 255 + 0 * 8));
            Assert.Equal(1UL, ReadUInt64LE(fmt6Bytes, 255 + 1 * 8));
            Assert.Equal(1UL, ReadUInt64LE(fmt6Bytes, 255 + 4 * 8));
        }

        [Fact]
        public void LazHook_NullReturnsCompressed_AndDelegatesAllTriggers()
        {
            byte[] highBitLaz = LasReaderTests.BuildLas(new LasReaderTests.TestLasSpec {
                VersionMinor = 4,
                PointFormat = 0x86,
                Points = MakeLazTestPoints(2)
            });

            var vlrSpec = new LasReaderTests.TestLasSpec { VersionMinor = 4, PointFormat = 6, Points = MakeLazTestPoints(2) };
            vlrSpec.Vlrs.Add(new LasReaderTests.TestVlr { UserId = "laszip encoded", RecordId = 22204, Payload = new byte[34] });
            byte[] vlrLaz = LasReaderTests.BuildLas(vlrSpec);

            var evlrSpec = new LasReaderTests.TestLasSpec { VersionMinor = 4, PointFormat = 6, Points = MakeLazTestPoints(2) };
            evlrSpec.Evlrs.Add(new LasReaderTests.TestVlr { UserId = "laszip encoded", RecordId = 22204, Payload = new byte[34] });
            byte[] evlrLaz = LasReaderTests.BuildLas(evlrSpec);

            LasPointCloud sentinel = MakeCloud(6, 2);

            foreach (byte[] laz in new[] { highBitLaz, vlrLaz, evlrLaz }) {
                // Default null LazDecompressor keeps exact LasStatus.Compressed behavior.
                LasReadResult rNull = LasReader.Read(laz);
                Assert.Equal(LasStatus.Compressed, rNull.Status);
                Assert.Null(rNull.Cloud);

                // Seekable stream starting at a non-zero offset rewinds to initialPos, leaves stream open, forwards options.
                byte[] prefixed = new byte[13 + laz.Length];
                Buffer.BlockCopy(laz, 0, prefixed, 13, laz.Length);
                using (var cts = new CancellationTokenSource())
                using (var ms = new MemoryStream(prefixed, writable: false)) {
                    ms.Position = 13;
                    var hook = new RecordingLazDecompressor(_ => LasReadResult.Success(sentinel, "decompressed"));
                    var opts = new LasReadOptions { MaxPoints = 12345, Cancel = cts.Token, LazDecompressor = hook };

                    LasReadResult rHook = LasReader.Read(ms, opts);
                    Assert.True(rHook.Ok, rHook.Message);
                    Assert.Same(sentinel, rHook.Cloud);
                    Assert.Equal(1, hook.Calls);
                    Assert.Equal(13L, hook.ObservedPosition);
                    Assert.Equal(12345L, hook.ObservedOptions.MaxPoints);
                    Assert.Equal(cts.Token, hook.ObservedOptions.Cancel);
                    Assert.True(ms.CanRead);
                }

                // Non-seekable LAZ stream fails cleanly with Compressed (cannot rewind without buffering).
                var nsHook = new RecordingLazDecompressor(_ => LasReadResult.Success(sentinel));
                LasReadResult rNs = LasReader.Read(new LasReaderTests.ChunkedNonSeekableStream(laz, 19), new LasReadOptions { LazDecompressor = nsHook });
                Assert.Equal(LasStatus.Compressed, rNs.Status);
                Assert.Equal(0, nsHook.Calls);
            }

            // Misbehaving hook returning Ok with null Cloud -> normalized to IoError failure.
            var nullCloudHook = new RecordingLazDecompressor(_ => new LasReadResult { Status = LasStatus.Ok, Cloud = null, Message = null });
            LasReadResult rBadOk = LasReader.Read(highBitLaz, new LasReadOptions { LazDecompressor = nullCloudHook });
            Assert.False(rBadOk.Ok);
            Assert.Equal(LasStatus.IoError, rBadOk.Status);
            Assert.NotNull(rBadOk.Message);

            // Misbehaving hook returning failure with non-null Cloud and null Message -> Cloud cleared, Message non-null.
            var dirtyFailHook = new RecordingLazDecompressor(_ => new LasReadResult { Status = LasStatus.Truncated, Cloud = sentinel, Message = null });
            LasReadResult rDirty = LasReader.Read(highBitLaz, new LasReadOptions { LazDecompressor = dirtyFailHook });
            Assert.False(rDirty.Ok);
            Assert.Equal(LasStatus.Truncated, rDirty.Status);
            Assert.Null(rDirty.Cloud);
            Assert.Equal("", rDirty.Message);
        }

        sealed class RecordingLazDecompressor : ILazDecompressor
        {
            readonly Func<Stream, LasReadResult> handler;
            public int Calls;
            public long ObservedPosition;
            public LasReadOptions ObservedOptions;

            public RecordingLazDecompressor(Func<Stream, LasReadResult> handler)
            {
                this.handler = handler;
            }

            public LasReadResult Decompress(Stream lazStream, LasReadOptions options)
            {
                Calls++;
                ObservedPosition = lazStream.Position;
                ObservedOptions = options;
                return handler(lazStream);
            }
        }

        sealed class ThrowingWriteStream : Stream
        {
            public override bool CanRead => false;
            public override bool CanSeek => false;
            public override bool CanWrite => true;
            public override long Length => 0;
            public override long Position { get => 0; set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override int Read(byte[] buffer, int offset, int count) => throw new NotSupportedException();
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new IOException("disk full");
        }

        sealed class CancelAfterFirstWriteStream : MemoryStream
        {
            readonly CancellationTokenSource cts;
            int writes;

            public CancelAfterFirstWriteStream(CancellationTokenSource cts)
            {
                this.cts = cts;
            }

            public override void Write(byte[] buffer, int offset, int count)
            {
                base.Write(buffer, offset, count);
                if (++writes == 2)
                    cts.Cancel();
            }
        }

        static byte[] WriteToBytes(LasPointCloud cloud, LasWriteOptions opts, out bool stayedOpen)
        {
            using (var ms = new MemoryStream()) {
                LasWriteResult wr = LasWriter.Write(ms, cloud, opts);
                stayedOpen = ms.CanWrite;
                Assert.True(wr.Ok, wr.Error);
                return ms.ToArray();
            }
        }

        static void AssertFailNoBytes(LasPointCloud cloud, LasWriteOptions opts, LasWriteStatus expected)
        {
            using (var ms = new MemoryStream()) {
                LasWriteResult wr = LasWriter.Write(ms, cloud, opts);
                Assert.False(wr.Ok);
                Assert.Equal(expected, wr.Status);
                Assert.Equal(0L, wr.PointsWritten);
                Assert.Equal(0L, wr.BytesWritten);
                Assert.Equal(0L, ms.Length);
                Assert.False(string.IsNullOrEmpty(wr.Error));
            }
        }

        static int[] ExtractRawCoords(byte[] bytes)
        {
            int offset = (int)ReadUInt32LE(bytes, 96);
            int recLen = ReadUInt16LE(bytes, 105);
            int count = (int)ReadUInt64LE(bytes, 247);
            var raw = new int[count * 3];
            for (int i = 0; i < count; ++i) {
                int o = offset + i * recLen;
                raw[i * 3] = ReadInt32LE(bytes, o);
                raw[i * 3 + 1] = ReadInt32LE(bytes, o + 4);
                raw[i * 3 + 2] = ReadInt32LE(bytes, o + 8);
            }
            return raw;
        }

        static double wrMaxScale(byte[] bytes)
        {
            double sx = ReadDoubleLE(bytes, 131);
            double sy = ReadDoubleLE(bytes, 139);
            double sz = ReadDoubleLE(bytes, 147);
            return Math.Max(sx, Math.Max(sy, sz));
        }

        static List<LasReaderTests.TestPoint> MakeLazTestPoints(int count)
        {
            var list = new List<LasReaderTests.TestPoint>(count);
            for (int i = 0; i < count; ++i) {
                list.Add(new LasReaderTests.TestPoint {
                    RawX = i * 100,
                    RawY = i * 200,
                    RawZ = i * 50,
                    Intensity = (ushort)(500 + i),
                    ReturnNumber = 1,
                    NumberOfReturns = 1,
                    Classification = 2
                });
            }
            return list;
        }

        static ushort ReadUInt16LE(byte[] b, int o) => (ushort)(b[o] | (b[o + 1] << 8));
        static int ReadInt32LE(byte[] b, int o) => b[o] | (b[o + 1] << 8) | (b[o + 2] << 16) | (b[o + 3] << 24);
        static uint ReadUInt32LE(byte[] b, int o) => unchecked((uint)ReadInt32LE(b, o));
        static ulong ReadUInt64LE(byte[] b, int o) => ((ulong)ReadUInt32LE(b, o + 4) << 32) | ReadUInt32LE(b, o);
        static double ReadDoubleLE(byte[] b, int o) => BitConverter.Int64BitsToDouble(unchecked((long)ReadUInt64LE(b, o)));
    }
}
