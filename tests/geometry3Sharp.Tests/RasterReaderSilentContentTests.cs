using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    // height grid files that read Ok with a grid that is empty, or not the whole content of the file, say so in Message
    public class RasterReaderSilentContentTests
    {
        const string NoHeight = "no node has a height";

        [Fact]
        public void AllNoData_IsSaidByEveryReader()
        {
            var xyz = HeightGridReader.ReadXyz(new StringReader("0 0 -9999\n1 0 -9999\n0 1 -9999\n1 1 -9999\n"),
                new HeightGridReadOptions { NoDataValue = -9999 });
            var esri = HeightGridReader.ReadEsriAscii(new StringReader("ncols 2\nnrows 2\nxllcorner 0\nyllcorner 0\ncellsize 1\nnodata_value -1\n-1 -1 -1 -1\n"));
            var strips = GeoTiffReader.Read(Tiff(new float[] { -1, -1, -1, -1 }, noData: "-1"));
            var tiles = GeoTiffReader.Read(Written(new double[] { double.NaN, double.NaN, double.NaN, double.NaN }, true));
            foreach (var r in new[] { xyz, esri, strips, tiles }) {
                Assert.Equal(HeightGridStatus.Ok, r.Status);
                Assert.Contains(NoHeight, r.Message);
                Assert.NotNull(r.Grid);
            }
        }

        [Fact]
        public void OneHeight_HasNoNote()
        {
            var esri = HeightGridReader.ReadEsriAscii(new StringReader("ncols 2\nnrows 2\nxllcorner 0\nyllcorner 0\ncellsize 1\nnodata_value -1\n-1 -1 -1 5\n"));
            var strips = GeoTiffReader.Read(Tiff(new float[] { -1, -1, -1, 5 }, noData: "-1"));
            var tiles = GeoTiffReader.Read(Written(new double[] { 5, double.NaN, double.NaN, double.NaN }, true));
            foreach (var r in new[] { esri, strips, tiles })
                Assert.Equal("", r.Message);
        }

        [Theory]
        [InlineData("scale")]
        [InlineData("offset")]
        public void GeoTiff_UnappliedScaleOrOffset_IsSaid(string role)
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 },
                metadata: "<GDALMetadata><Item name=\"X\" sample=\"0\" role=\"" + role + "\">0.01</Item></GDALMetadata>"));
            Assert.True(r.Ok, r.Message);
            Assert.Contains("scale / offset", r.Message);
            Assert.Equal(3.0, r.Grid[0, 0]);        // the stored values, as before
        }

        [Theory]
        [InlineData("1", "0", false)]
        [InlineData(" 1.0 ", "-0", false)]
        [InlineData("1", "5", true)]
        [InlineData("2", "0", true)]
        [InlineData("x", "0", true)]
        public void GeoTiff_NeutralScaleAndOffset_HaveNoNote(string scale, string offset, bool note)
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 }, metadata: "<GDALMetadata><Item name=\"SCALE\" sample=\"0\" role=\"scale\">" + scale
                + "</Item><Item name=\"OFFSET\" sample=\"0\" role=\"offset\">" + offset + "</Item></GDALMetadata>"));
            Assert.True(r.Ok, r.Message);
            Assert.Equal(note, r.Message.Contains("scale / offset"));
        }

        // the deprecated SubfileType (255): 2 is an overview, unless NewSubfileType says otherwise
        [Theory]
        [InlineData(2, -1, 0)]
        [InlineData(1, -1, 1)]
        [InlineData(2, 0, 1)]
        public void GeoTiff_OldSubfileType_Overview(int oldType, int newType, int pages)
        {
            var second = new List<int[]> { new[] { 255, 3, 1, oldType } };
            if (newType >= 0) second.Insert(0, new[] { 254, 4, 1, newType });
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 }, furtherEntries: second));
            Assert.True(r.Ok, r.Message);
            Assert.Equal(pages == 0 ? "" : "the file holds 1 further image(s), only the first is read", r.Message);
        }

        [Fact]
        public void GeoTiff_OtherMetadata_HasNoNote()
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 },
                metadata: "<GDALMetadata><Item name=\"STATISTICS_MINIMUM\" sample=\"0\">1</Item></GDALMetadata>"));
            Assert.Equal("", r.Message);
        }

        [Theory]
        [InlineData(new int[] { -1 }, 1)]        // a second page without NewSubfileType
        [InlineData(new int[] { 0, 2 }, 2)]      // two more pages of full resolution
        [InlineData(new int[] { 1 }, 0)]         // an overview
        [InlineData(new int[] { 4 }, 0)]         // a mask
        [InlineData(new int[] { 1, 0 }, 1)]
        public void GeoTiff_FurtherPages_AreSaid(int[] subfileTypes, int pages)
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 }, furtherImages: subfileTypes));
            Assert.True(r.Ok, r.Message);
            Assert.Equal(pages == 0 ? "" : "the file holds " + pages + " further image(s), only the first is read", r.Message);
        }

        [Fact]
        public void GeoTiff_LoopingOrCutImageChain_StillReads()
        {
            byte[] file = Tiff(new float[] { 1, 2, 3, 4 }, furtherImages: new[] { 0 });
            int first = BitConverter.ToInt32(file, 4);
            int link = first + 2 + 12 * BitConverter.ToUInt16(file, first);
            int second = BitConverter.ToInt32(file, link);
            var loop = (byte[])file.Clone();
            BitConverter.GetBytes(first).CopyTo(loop, loop.Length - 4);      // the second image points back at the first
            var outside = (byte[])file.Clone();
            BitConverter.GetBytes(file.Length + 100).CopyTo(outside, link);
            Assert.True(second > first);
            Assert.Contains("1 further", GeoTiffReader.Read(loop).Message);
            Assert.Equal("", GeoTiffReader.Read(outside).Message);
        }

        // a damaged metadata entry does not turn a readable file into a failure
        [Theory]
        [InlineData(0, 100, 8)]            // unknown type
        [InlineData(2, 0, 8)]              // no count
        [InlineData(2, 100, 0)]            // offset inside the header
        [InlineData(2, 100000, 8)]         // payload past the end
        public void GeoTiff_DamagedMetadataEntry_StillReads(int type, int count, int offset)
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 }, extra: new[] { 42112, type, count, offset }));
            Assert.True(r.Ok, r.Message);
            Assert.Equal("", r.Message);
        }

        [Fact]
        public void GeoTiff_EveryCutOfAMultiPageFile_DoesNotThrow()
        {
            byte[] file = Tiff(new float[] { 1, 2, 3, 4 }, furtherImages: new[] { 0, 0 });
            for (int n = 0; n <= file.Length; ++n) {
                var cut = new byte[n];
                Array.Copy(file, cut, n);
                var r = GeoTiffReader.Read(cut);
                if (r.Ok)
                    Assert.Equal(3.0, r.Grid[0, 0]);
            }
        }

        [Fact]
        public void GeoTiff_VeryManyPages_AreCountedUpToACap()
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { 1, 2, 3, 4 }, furtherImages: new int[1500]));
            Assert.Equal("the file holds 1023 or more further image(s), only the first is read", r.Message);
        }

        [Fact]
        public void GeoTiff_BothNotes_AreJoined()
        {
            var r = GeoTiffReader.Read(Tiff(new float[] { -1, -1, -1, -1 }, noData: "-1", furtherImages: new[] { 0 }));
            Assert.Equal("the file holds 1 further image(s), only the first is read; no node has a height: all 4 values are no data", r.Message);
        }

        // a file cut off at any length is refused, or reads as the whole grid
        [Theory]
        [InlineData(false, GeoTiffCompression.None)]
        [InlineData(true, GeoTiffCompression.None)]
        [InlineData(false, GeoTiffCompression.Deflate)]
        [InlineData(true, GeoTiffCompression.Deflate)]
        public void GeoTiff_EveryCut_IsRefusedOrWhole(bool tiled, GeoTiffCompression compression)
        {
            var z = new double[20 * 18];
            for (int k = 0; k < z.Length; ++k) z[k] = 0.5 * k;
            var grid = new HeightGrid(z, 20, 18, 0, 0, 1);
            var o = new GeoTiffWriteOptions { Tiled = tiled, TileSize = 16, RowsPerStrip = 5, Compression = compression };
            Assert.True(GeoTiffWriter.ToBytes(grid, o, out byte[] file).Ok);
            for (int n = 0; n < file.Length; ++n) {
                var cut = new byte[n];
                Array.Copy(file, cut, n);
                var r = GeoTiffReader.Read(cut);
                if (r.Ok)
                    Assert.Equal(z, r.Grid.Z);
            }
        }

        static byte[] Written(double[] z, bool tiled)
        {
            Assert.True(GeoTiffWriter.ToBytes(new HeightGrid(z, 2, 2, 0, 0, 1), new GeoTiffWriteOptions { Tiled = tiled, TileSize = 16 }, out byte[] bytes).Ok);
            return bytes;
        }

        // 2 x 2 float32, one strip, little endian; values north row first
        static byte[] Tiff(float[] values, string noData = null, string metadata = null, int[] furtherImages = null, int[] extra = null, List<int[]> furtherEntries = null)
        {
            var file = new List<byte> { (byte)'I', (byte)'I', 42, 0, 0, 0, 0, 0 };
            int Append(byte[] data)
            {
                int at = file.Count;
                file.AddRange(data);
                if (file.Count % 2 != 0) file.Add(0);
                return at;
            }
            byte[] Doubles(params double[] v)
            {
                var b = new byte[8 * v.Length];
                Buffer.BlockCopy(v, 0, b, 0, b.Length);
                return b;
            }
            var raster = new byte[4 * values.Length];
            Buffer.BlockCopy(values, 0, raster, 0, raster.Length);
            int strip = Append(raster);
            var tags = new List<int[]> {       // tag, type, count, value or offset
                new[] { 256, 3, 1, 2 }, new[] { 257, 3, 1, 2 }, new[] { 258, 3, 1, 32 }, new[] { 273, 4, 1, strip },
                new[] { 279, 4, 1, raster.Length }, new[] { 339, 3, 1, 3 },
                new[] { 33550, 12, 3, Append(Doubles(1, 1, 0)) }, new[] { 33922, 12, 6, Append(Doubles(0, 0, 0, 0, 2, 0)) },
            };
            void Text(int tag, string text)
            {
                if (text == null) return;
                byte[] b = Encoding.ASCII.GetBytes(text + "\0");
                int value = 0;
                if (b.Length <= 4)
                    for (int i = 0; i < b.Length; ++i) value |= b[i] << (8 * i);
                else
                    value = Append(b);
                tags.Add(new[] { tag, 2, b.Length, value });
            }
            Text(42112, metadata);
            Text(42113, noData);
            if (extra != null) tags.Add(extra);
            int link = 4;
            void Ifd(List<int[]> entries)
            {
                int at = file.Count;
                for (int i = 0; i < 4; ++i) file[link + i] = (byte)(at >> (8 * i));
                file.AddRange(BitConverter.GetBytes((ushort)entries.Count));
                foreach (var e in entries) {
                    file.AddRange(BitConverter.GetBytes((ushort)e[0]));
                    file.AddRange(BitConverter.GetBytes((ushort)e[1]));
                    file.AddRange(BitConverter.GetBytes(e[2]));
                    file.AddRange(BitConverter.GetBytes(e[3]));
                }
                link = file.Count;
                file.AddRange(new byte[4]);
            }
            Ifd(tags);
            foreach (int type in furtherImages ?? new int[0])
                Ifd(type < 0 ? new List<int[]> { new[] { 256, 3, 1, 2 } } : new List<int[]> { new[] { 254, 4, 1, type } });
            if (furtherEntries != null) Ifd(furtherEntries);
            return file.ToArray();
        }
    }
}
