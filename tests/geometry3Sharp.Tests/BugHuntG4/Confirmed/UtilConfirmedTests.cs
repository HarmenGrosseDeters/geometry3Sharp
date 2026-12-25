using System;
using System.Collections.Generic;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class UtilConfirmedTests
    {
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
        public void S03_IsTextString_AcceptsAsciiDelControlCharacter()
        {
            // Printable ASCII ends at 126 ('~'); 0x7F (127, DEL) is an ASCII control character.
            byte[] withDel = new byte[] { (byte)'A', 0x7F, (byte)'B' };
            Assert.False(Util.IsTextString(withDel));
        }

        [Fact]
        public void S04_IsASCIIControlChar_MissesEscThroughUsAndDel()
        {
            // ASCII control characters 27..31 (ESC, FS, GS, RS, US) and 127 (DEL) are non-whitespace controls.
            int[] missingControls = new int[] { 27, 28, 29, 30, 31, 127 };
            for (int i = 0; i < missingControls.Length; ++i) {
                int ch = missingControls[i];
                Assert.True(char.IsControl((char)ch));
                Assert.True(Util.IsASCIIControlChar(ch), "Expected ASCII control char " + ch + " to return true.");
            }
        }

        [Fact]
        public void S06_IsBinaryStream_MissesAsciiControlBytes27To31And127()
        {
            // core/Util.cs doc says IsBinaryFile/IsBinaryStream checks whether the stream contains
            // bytes corresponding to ASCII control characters.
            byte[] controlBytes = new byte[] { 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x7F };
            using (MemoryStream ms = new MemoryStream(controlBytes)) {
                Assert.True(Util.IsBinaryStream(ms));
            }
        }

        [Fact]
        public void S11_AppendArrays_SingleReferenceTypeArray_ThrowsNullReferenceException()
        {
            // Because AppendArrays<T> takes params object[] instead of params T[][],
            // passing a single reference-type array binds directly to args via array covariance
            // and crashes with NullReferenceException.
            string[] input = new string[] { "alpha", "beta" };
            string[] result = Util.AppendArrays<string>(input);
            Assert.Equal(input, result);
        }

        [Fact]
        public void S12_AppendArrays_SingleNestedObjectArray_SilentlyFlattens()
        {
            // Calling AppendArrays<object>(single) should preserve single's 1 element (inner),
            // matching AppendArrays<object>(single, new object[0]), instead of silently flattening it.
            object[] inner = new object[] { 1, 2 };
            object[] single = new object[] { inner };

            object[] withEmpty = Util.AppendArrays<object>(single, new object[0]);
            object expectedOnly = Assert.Single(withEmpty);
            Assert.Same(inner, expectedOnly);

            object[] actual = Util.AppendArrays<object>(single);
            object actualOnly = Assert.Single(actual);
            Assert.Same(inner, actualOnly);
        }

        [Fact]
        public void S13_WriteDebugMeshAndMarkers_EmptyMeshWithMarkers_SilentlyWritesNoFile()
        {
            // For an empty mesh, BoundsUtil.Bounds(mesh) is Empty (+MaxValue..-MaxValue),
            // Diagonal.Length is +Infinity, marker box corners become NaN, StandardMeshWriter refuses,
            // and WriteDebugMeshAndMarkers discards the error and creates no file.
            DMesh3 emptyMesh = new DMesh3();
            List<Vector3d> markers = new List<Vector3d>() { new Vector3d(1.0, 2.0, 3.0) };
            string path = UniqueTempPath(".obj");
            try {
                Util.WriteDebugMeshAndMarkers(emptyMesh, markers, path);
                Assert.True(File.Exists(path), "Expected WriteDebugMeshAndMarkers to write a file for empty mesh + markers.");
                DMesh3 loaded = StandardMeshReader.ReadMesh(path);
                Assert.NotNull(loaded);
                Assert.Equal(12, loaded.TriangleCount);
            } finally {
                SafeDelete(path);
            }
        }

        [Fact]
        public void S14_WriteDebugMeshAndMarkers_LargeFiniteMesh_OverflowsDiagonalAndWritesNoFile()
        {
            // A valid finite triangle mesh with 1e200 coordinates overflows Diagonal.Length to +Infinity,
            // turning marker boxes into NaN and causing WriteDebugMeshAndMarkers to silently write no file.
            DMesh3 mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(0.0, 0.0, 0.0));
            int v1 = mesh.AppendVertex(new Vector3d(1e200, 0.0, 0.0));
            int v2 = mesh.AppendVertex(new Vector3d(0.0, 1e200, 0.0));
            mesh.AppendTriangle(v0, v1, v2);
            List<Vector3d> markers = new List<Vector3d>() { new Vector3d(0.0, 0.0, 0.0) };

            string path = UniqueTempPath(".obj");
            try {
                Util.WriteDebugMeshAndMarkers(mesh, markers, path);
                Assert.True(File.Exists(path), "Expected WriteDebugMeshAndMarkers to write a file for valid finite large-coordinate mesh.");
            } finally {
                SafeDelete(path);
            }
        }
    }
}
