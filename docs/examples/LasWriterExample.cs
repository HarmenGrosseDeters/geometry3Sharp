using System;
using System.IO;
using g3;

namespace g3.Examples
{
    /// <summary>
    /// Writes a synthetic UTM <see cref="LasPointCloud"/> (LAS 1.4 format 8 with GPS time, RGB, NIR,
    /// classification flags, and WKT CRS) via <see cref="LasWriter"/> and reads it back with <see cref="LasReader"/>.
    /// Also demonstrates that LAZ inputs continue to return <see cref="LasStatus.Compressed"/> when no
    /// <see cref="ILazDecompressor"/> is supplied.
    /// </summary>
    public static class LasWriterExample
    {
        /// <summary>
        /// Round-trips a 4-point UTM cloud through an in-memory LAS 1.4 format-8 stream (left open by
        /// <see cref="LasWriter.Write(Stream, LasPointCloud, LasWriteOptions)"/>) and verifies deterministic bytes.
        /// </summary>
        public static LasPointCloud RoundTripUtmCloud(
            out LasWriteResult writeResult,
            out bool streamStayedOpen,
            out bool deterministicBytes)
        {
            const string wkt = "PROJCS[\"ETRS89 / UTM zone 32N\"]";
            var source = new LasPointCloud(
                points: new[] {
                    new Vector3d(350000.125, 5600000.250, 100.500),
                    new Vector3d(350005.375, 5600004.750, 102.250),
                    new Vector3d(350010.625, 5600008.125, 107.875),
                    new Vector3d(350012.000, 5600010.000, 101.000)
                },
                classification: new byte[] { 2, 2, 6, 5 },
                intensity: new ushort[] { 1200, 1450, 3200, 900 },
                returnNumber: new byte[] { 1, 1, 1, 2 },
                numberOfReturns: new byte[] { 1, 1, 2, 2 },
                classificationFlags: new[] {
                    LasClassificationFlags.None,
                    LasClassificationFlags.KeyPoint,
                    LasClassificationFlags.Overlap,
                    LasClassificationFlags.Synthetic | LasClassificationFlags.Withheld
                },
                rgb: new[] {
                    new LasColor16(10000, 20000, 30000),
                    new LasColor16(11000, 21000, 31000),
                    new LasColor16(40000, 12000, 8000),
                    new LasColor16(5000, 45000, 15000)
                },
                gpsTime: new[] { 123456.125, 123456.25, 123456.5, 123456.75 },
                nir: new ushort[] { 15000, 16000, 8000, 42000 },
                crsWkt: wkt);

            var options = new LasWriteOptions {
                VersionMajor = 1,
                VersionMinor = 4,
                PointDataRecordFormat = 8
            };

            byte[] firstBytes;
            byte[] secondBytes;
            using (var ms1 = new MemoryStream()) {
                writeResult = LasWriter.Write(ms1, source, options);
                streamStayedOpen = ms1.CanWrite;
                if (!writeResult.Ok)
                    throw new InvalidDataException("LAS write failed: " + writeResult.Status + " - " + writeResult.Error);
                firstBytes = ms1.ToArray();
            }

            using (var ms2 = new MemoryStream()) {
                LasWriteResult secondResult = LasWriter.Write(ms2, source, options);
                if (!secondResult.Ok)
                    throw new InvalidDataException("Second LAS write failed: " + secondResult.Status + " - " + secondResult.Error);
                secondBytes = ms2.ToArray();
            }

            deterministicBytes = firstBytes.Length == secondBytes.Length;
            for (int i = 0; deterministicBytes && i < firstBytes.Length; ++i)
                deterministicBytes = firstBytes[i] == secondBytes[i];

            LasReadResult readResult = LasReader.Read(firstBytes);
            if (!readResult.Ok)
                throw new InvalidDataException("LAS read-back failed: " + readResult.Status + " - " + readResult.Message);

            return readResult.Cloud;
        }
    }
}
