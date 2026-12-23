using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Xunit;
using g3;

namespace geometry3Sharp.Tests
{
    // #3429: ascii STL and OFF wrote 15 fixed decimals, which cut digits off small coordinates and collapsed triangles
    public class AsciiWriterRoundTripTests
    {
        // two triangles with a sliver at height 1e-16 and coordinates of different sizes
        static DMesh3 Mesh(double scale, double shift)
        {
            var m = new DMesh3();
            Vector3d V(double x, double y, double z) => new Vector3d(x * scale + shift, y * scale + shift, z * scale + shift);
            int a = m.AppendVertex(V(0, 0, 1e-16)), b = m.AppendVertex(V(10, 0, 0)), c = m.AppendVertex(V(0, 0, 0)),
                d = m.AppendVertex(V(1.0 / 3, -2.0 / 7, Math.PI));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, d, b);
            return m;
        }

        static string Write(IMeshWriter writer, DMesh3 m, int digits)
        {
            var o = WriteOptions.Defaults;
            o.RealPrecisionDigits = digits;
            var sw = new StringWriter(CultureInfo.InvariantCulture);
            Assert.Equal(IOCode.Ok, writer.Write(sw, new List<WriteMesh> { new WriteMesh(m) }, o).code);
            return sw.ToString();
        }

        static IEnumerable<string> Corners(DMesh3 m) => m.TriangleIndices().SelectMany(t => {
            Index3i tri = m.GetTriangle(t);
            return new[] { tri.a, tri.b, tri.c };
        }).Select(v => {
            Vector3d p = m.GetVertex(v);
            return BitConverter.DoubleToInt64Bits(p.x) + " " + BitConverter.DoubleToInt64Bits(p.y) + " " + BitConverter.DoubleToInt64Bits(p.z);
        });

        public static IEnumerable<object[]> Cases()
        {
            foreach (bool off in new[] { false, true })
                foreach (double scale in new[] { 1.0, 1e-6, 1e-12, 1e-30, 1e25, Math.Pow(2, -40), Math.Pow(2, 40) })
                    yield return new object[] { off, scale, 0.0 };
            yield return new object[] { false, 1.0, 5e6 };
            yield return new object[] { true, 1.0, 5e6 };
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void DefaultDigits_ReadBackBitForBit(bool off, double scale, double shift)
        {
            DMesh3 m = Mesh(scale, shift);
            foreach (int digits in new[] { 15, 17 }) {
                string text = Write(off ? (IMeshWriter)new OFFWriter() : new STLWriter(), m, digits);
                var builder = new DMesh3Builder();
                if (off) {
                    Assert.Equal(IOCode.Ok, new OFFReader().Read(new StringReader(text), ReadOptions.Defaults, builder).code);
                } else {
                    // read the vertex lines themselves: the reader welds vertices
                    var p = text.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("vertex "))
                        .Select(l => l.Split(' ').Skip(1).Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray()).ToArray();
                    builder.AppendNewMesh(false, false, false, false);
                    for (int i = 0; i < p.Length; ++i) builder.AppendVertex(p[i][0], p[i][1], p[i][2]);
                    for (int i = 0; i + 2 < p.Length; i += 3) builder.AppendTriangle(i, i + 1, i + 2);
                }
                // at the shift two corners of the sliver are one point: compare what the input holds
                if (shift == 0)
                    Assert.Equal(Corners(m), Corners(builder.Meshes[0]));
                else
                    Assert.Equal(Corners(m).Distinct().OrderBy(s => s), Corners(builder.Meshes[0]).Distinct().OrderBy(s => s));
            }
        }

        [Fact]
        public void FewerDigits_KeepTheFixedDecimals()
        {
            var m = Mesh(1, 0);
            Assert.Contains("0.333333 -0.285714 3.141593", Write(new STLWriter(), m, 6));
            Assert.Contains("0.333333 -0.285714 3.141593", Write(new OFFWriter(), m, 6));
            Assert.Contains("0.33333333333333 ", Write(new OFFWriter(), m, 14));
        }
    }
}
