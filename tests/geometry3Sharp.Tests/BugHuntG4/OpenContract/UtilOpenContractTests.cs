using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class UtilOpenContractTests
    {
        private static DMesh3 MakeUnitTriangle()
        {
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1.0, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1.0, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            return mesh;
        }

        private static string UniqueTempPath(string extension)
        {
            return Path.Combine(Path.GetTempPath(), "g3_bughunt_util_" + Guid.NewGuid().ToString("N") + extension);
        }

        private static void SafeDelete(string path)
        {
            try {
                if (File.Exists(path))
                    File.Delete(path);
            } catch {
                // best-effort cleanup
            }
        }

        [Fact]
        public void S01_IsBitSet_Byte_OutOfRangePositionWrapsMod32()
        {
            // A byte has only 8 bits (positions 0..7); positions 8..31 return false,
            // yet 32 and -32 wrap modulo 32 via C# (1 << pos) and silently return true.
            Assert.False(Util.IsBitSet((byte)1, 32));
            Assert.False(Util.IsBitSet((byte)1, -32));
            Assert.False(Util.IsBitSet((byte)2, -31));
        }

        [Fact]
        public void S02_IsBitSet_Int_OutOfRangePositionWrapsMod32()
        {
            // A 32-bit int only has bits 0..31; out-of-range positions wrap modulo 32
            // and silently report nonexistent bits as set.
            Assert.False(Util.IsBitSet(1, 32));
            Assert.False(Util.IsBitSet(1, -32));
            Assert.False(Util.IsBitSet(int.MinValue, -1));
        }

        [Fact]
        public void S07_IsBinaryStream_ClobbersNonZeroStreamPosition()
        {
            // Stream starts positioned at offset 2 (past a 2-byte binary prefix);
            // IsBinaryStream inspects starting at offset 2 ("hi!") and returns false,
            // but unconditionally seeks to 0 instead of restoring Position == 2.
            byte[] data = new byte[] { 0x01, 0x02, (byte)'h', (byte)'i', (byte)'!' };
            using (MemoryStream ms = new MemoryStream(data)) {
                ms.Position = 2;
                bool isBinary = Util.IsBinaryStream(ms);
                Assert.False(isBinary);
                Assert.Equal(2L, ms.Position);
            }
        }

        [Fact]
        public void S09_MakeFloatFormatString_NegativePrecisionSilentlyProducesBrokenFormat()
        {
            // Negative precision neither throws nor produces a valid numeric format string:
            // "{0:F-1}" is interpreted by string.Format as a custom literal format, turning 1.5 into "F-1".
            string fmt = Util.MakeFloatFormatString(0, -1);
            string formatted = string.Format(CultureInfo.InvariantCulture, fmt, 1.5);
            double parsed;
            bool ok = double.TryParse(formatted, NumberStyles.Float, CultureInfo.InvariantCulture, out parsed);
            Assert.True(ok && Math.Abs(parsed - 1.5) < 1e-6,
                "Negative precision produced silently broken format '" + fmt + "' that formatted 1.5 as '" + formatted + "'.");
        }

        [Fact]
        public void S10_ToSecMilli_IsCultureDependentUnderGermanLocale()
        {
            CultureInfo prev = Thread.CurrentThread.CurrentCulture;
            try {
                Thread.CurrentThread.CurrentCulture = CultureInfo.GetCultureInfo("de-DE");
                string formatted = Util.ToSecMilli(TimeSpan.FromMilliseconds(1250));
                Assert.Equal("1.25000", formatted);
                Assert.Equal(1.25, Util.ParseDouble(formatted, -1.0), 6);
            } finally {
                Thread.CurrentThread.CurrentCulture = prev;
            }
        }

        [Fact]
        public void S15_WriteDebugMesh_UnsupportedExtension_SilentlySwallowsError()
        {
            DMesh3 mesh = MakeUnitTriangle();
            string badPath = UniqueTempPath(".unsupported_debug_ext");
            try {
                Assert.ThrowsAny<Exception>(() => Util.WriteDebugMesh(mesh, badPath));
            } finally {
                SafeDelete(badPath);
            }
        }

        [Fact]
        public void S16_WriteDebugMeshAndMarkers_UnsupportedExtension_SilentlySwallowsError()
        {
            DMesh3 mesh = MakeUnitTriangle();
            List<Vector3d> markers = new List<Vector3d>() { new Vector3d(0.5, 0.5, 0.0) };
            string badPath = UniqueTempPath(".unsupported_debug_ext");
            try {
                Assert.ThrowsAny<Exception>(() => Util.WriteDebugMeshAndMarkers(mesh, markers, badPath));
            } finally {
                SafeDelete(badPath);
            }
        }
    }
}
