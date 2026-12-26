using System;
using System.IO;
using System.Text;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Reads an uncompressed LAS 1.4 point cloud with <see cref="LasReader"/>, filters pre-classified
    /// ground points, and runs <see cref="ClothSimulationFilter"/> on the full cloud.
    /// </summary>
    public static class LasReaderExample
    {
        /// <summary>
        /// Reads a synthetic LAS 1.4 (format 6) scan of a flat ground patch with a raised roof block,
        /// extracts the ground class (ASPRS class 2) via <see cref="LasReadOptions.Classes"/>, and
        /// classifies the full point cloud with <see cref="ClothSimulationFilter"/>.
        /// </summary>
        public static ClothSimulationFilter ReadAndFilterGround(
            out LasPointCloud fullCloud,
            out LasPointCloud groundOnlyCloud)
        {
            byte[] lasBytes = BuildSyntheticScan();

            LasReadResult fullResult = LasReader.Read(lasBytes, new LasReadOptions { MaxPoints = 1_000_000 });
            if (!fullResult.Ok)
                throw new InvalidDataException("LAS read failed: " + fullResult.Status + " - " + fullResult.Message);
            fullCloud = fullResult.Cloud;

            // Optional class filter: load only ASPRS class 2 (Ground).
            LasReadResult groundResult = LasReader.Read(lasBytes, new LasReadOptions {
                MaxPoints = 1_000_000,
                Classes = new byte[] { 2 }
            });
            if (!groundResult.Ok)
                throw new InvalidDataException("Filtered LAS read failed: " + groundResult.Status + " - " + groundResult.Message);
            groundOnlyCloud = groundResult.Cloud;

            // Feed the full double-precision point array directly into ClothSimulationFilter.
            var csf = new ClothSimulationFilter(fullCloud.Points) {
                ClothResolution = 1.0,
                ClassThreshold = 0.5
            };
            csf.Compute();
            return csf;
        }

        // Minimal in-memory LAS 1.4 format-6 buffer (121 ground points at z = 100 m + 9 roof points at z = 105 m).
        static byte[] BuildSyntheticScan()
        {
            const int headerSize = 375;
            const int recordLength = 30;
            const double scale = 0.001;
            const double offsetX = 350000.0, offsetY = 5600000.0, offsetZ = 100.0;
            byte[] wkt = Encoding.UTF8.GetBytes("PROJCS[\"ETRS89 / UTM zone 32N\"]\0");
            int offsetToPoints = headerSize + 54 + wkt.Length;
            int totalPoints = 11 * 11 + 3 * 3;

            byte[] buf = new byte[offsetToPoints + totalPoints * recordLength];
            buf[0] = (byte)'L'; buf[1] = (byte)'A'; buf[2] = (byte)'S'; buf[3] = (byte)'F';
            buf[24] = 1; buf[25] = 4; // LAS 1.4
            WriteUInt16(buf, 94, headerSize);
            WriteUInt32(buf, 96, (uint)offsetToPoints);
            WriteUInt32(buf, 100, 1); // 1 VLR (WKT CRS)
            buf[104] = 6; // Point Data Record Format 6
            WriteUInt16(buf, 105, recordLength);
            WriteDouble(buf, 131, scale); WriteDouble(buf, 139, scale); WriteDouble(buf, 147, scale);
            WriteDouble(buf, 155, offsetX); WriteDouble(buf, 163, offsetY); WriteDouble(buf, 171, offsetZ);
            WriteDouble(buf, 179, offsetX + 10.0); WriteDouble(buf, 187, offsetX);
            WriteDouble(buf, 195, offsetY + 10.0); WriteDouble(buf, 203, offsetY);
            WriteDouble(buf, 211, offsetZ + 5.0); WriteDouble(buf, 219, offsetZ);
            WriteUInt64(buf, 247, (ulong)totalPoints);

            // OGC WKT CRS VLR (User ID = "LASF_Projection", Record ID = 2112).
            byte[] uid = Encoding.ASCII.GetBytes("LASF_Projection");
            Buffer.BlockCopy(uid, 0, buf, headerSize + 2, uid.Length);
            WriteUInt16(buf, headerSize + 18, 2112);
            WriteUInt16(buf, headerSize + 20, (ushort)wkt.Length);
            Buffer.BlockCopy(wkt, 0, buf, headerSize + 54, wkt.Length);

            int pos = offsetToPoints;
            for (int j = 0; j <= 10; ++j)
                for (int i = 0; i <= 10; ++i)
                    pos = WritePoint6(buf, pos, i * 1000, j * 1000, 0, 2); // class 2 = Ground
            for (int j = 4; j <= 6; ++j)
                for (int i = 4; i <= 6; ++i)
                    pos = WritePoint6(buf, pos, i * 1000, j * 1000, 5000, 6); // class 6 = Building

            return buf;
        }

        static int WritePoint6(byte[] b, int o, int x, int y, int z, byte cls)
        {
            WriteInt32(b, o, x);
            WriteInt32(b, o + 4, y);
            WriteInt32(b, o + 8, z);
            WriteUInt16(b, o + 12, 1000);
            b[o + 14] = 0x11; // return 1 of 1
            b[o + 16] = cls;
            return o + 30;
        }

        static void WriteUInt16(byte[] b, int o, ushort v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); }
        static void WriteInt32(byte[] b, int o, int v) { WriteUInt32(b, o, (uint)v); }
        static void WriteUInt32(byte[] b, int o, uint v) { b[o] = (byte)v; b[o + 1] = (byte)(v >> 8); b[o + 2] = (byte)(v >> 16); b[o + 3] = (byte)(v >> 24); }
        static void WriteUInt64(byte[] b, int o, ulong v) { WriteUInt32(b, o, (uint)v); WriteUInt32(b, o + 4, (uint)(v >> 32)); }
        static void WriteDouble(byte[] b, int o, double v) { WriteUInt64(b, o, (ulong)BitConverter.DoubleToInt64Bits(v)); }
    }
}
