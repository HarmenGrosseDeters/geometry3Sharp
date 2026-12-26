using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using geometry3Sharp.Tests;
using Xunit;

namespace g3.Tests
{
    /// <summary>
    /// The OBJ, OFF and PLY readers report faces with more than three corners that are not flat: the shape of the mesh then
    /// depends on how they are split.
    /// </summary>
    public class NotFlatFaceWarningTests
    {
        // a unit square with its third corner lifted by h: each corner lies h/4 off the mean plane (for small h)
        static Vector3d[] Quad(double h) => new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, h), new Vector3d(0, 1, 0) };

        static string Text(string format, IReadOnlyList<Vector3d[]> faces)
        {
            var v = faces.SelectMany(f => f).Select(p => string.Format(CultureInfo.InvariantCulture, "{0:R} {1:R} {2:R}", p.x, p.y, p.z)).ToList();
            var f = new List<string>();
            int first = 0;
            foreach (Vector3d[] face in faces) {
                string corners = string.Join(" ", Enumerable.Range(first + (format == "obj" ? 1 : 0), face.Length));
                f.Add(format == "obj" ? "f " + corners : face.Length + " " + corners);
                first += face.Length;
            }
            if (format == "obj")
                return string.Join("\n", v.Select(x => "v " + x).Concat(f)) + "\n";
            string head = format == "off"
                ? "OFF\n" + v.Count + " " + f.Count + " 0\n"
                : "ply\nformat ascii 1.0\nelement vertex " + v.Count + "\nproperty double x\nproperty double y\nproperty double z\nelement face " + f.Count
                    + "\nproperty list uchar int vertex_indices\nend_header\n";
            return head + string.Join("\n", v.Concat(f)) + "\n";
        }

        static (List<string> warnings, DMesh3 mesh) Read(string format, string text, StandardMeshReader reader = null)
        {
            var builder = new DMesh3Builder();
            reader ??= new StandardMeshReader();
            reader.MeshBuilder = builder;
            var warnings = new List<string>();
            void Collect(string message, object extra) => warnings.Add(message);
            reader.warningEvent += Collect;
            IOReadResult result = reader.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)), format, ReadOptions.Defaults);
            reader.warningEvent -= Collect;
            Assert.Equal(IOCode.Ok, result.code);
            return (warnings.Where(w => w.Contains("not flat")).ToList(), builder.Meshes.Single());
        }

        [Theory]
        [InlineData("obj")]
        [InlineData("off")]
        [InlineData("ply")]
        public void NotFlatFaces_OneWarningWithCountAndLargestDistance_SameTriangles(string format)
        {
            var (warnings, mesh) = Read(format, Text(format, new[] { Quad(0.4), Quad(0), Quad(0.2) }));

            string warning = Assert.Single(warnings);
            Assert.Contains("2 faces", warning);
            // the distance of the worst face, the first one
            double expected = PolygonTriangles.OffPlane(Quad(0.4));
            Assert.InRange(expected, 0.09, 0.11);
            Assert.Contains(expected.ToString("G3", CultureInfo.InvariantCulture), warning);
            // the fan from the first corner, as before
            Assert.Equal(6, mesh.TriangleCount);
            Assert.Equal(new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) }, new[] { mesh.GetTriangle(0), mesh.GetTriangle(1) });
        }

        [Theory]
        [InlineData("obj")]
        [InlineData("off")]
        [InlineData("ply")]
        public void FlatFaces_AndBendsWithinRounding_NoWarning(string format)
        {
            var (warnings, _) = Read(format, Text(format, new[] { Quad(0), Quad(1e-6), new[] { Quad(0)[0], Quad(0)[1], new Vector3d(0, 0, 1) } }));
            Assert.Empty(warnings);
        }

        [Theory]
        [InlineData("obj")]
        [InlineData("off")]
        [InlineData("ply")]
        public void ReusedReader_CountsEachReadOnItsOwn(string format)
        {
            var reader = new StandardMeshReader();
            string text = Text(format, new[] { Quad(0.4) });
            string first = Assert.Single(Read(format, text, reader).warnings);
            Assert.Equal(first, Assert.Single(Read(format, text, reader).warnings));
            Assert.Empty(Read(format, Text(format, new[] { Quad(0) }), reader).warnings);
        }

        [Fact]
        public void OffPlane_ThresholdIsOneHundredthOfTheWidth()
        {
            // radius and width of the square sqrt(2)/2 = 0.707, the corners h/4 off the mean plane: the limit is h = 0.0283
            Assert.Equal(0, PolygonTriangles.OffPlane(Quad(0.027)));
            Assert.True(PolygonTriangles.OffPlane(Quad(0.030)) > 0);
        }

        [Fact]
        public void OffPlane_LongTwistedFace_JudgedByItsWidth()
        {
            // 100 by 1, one corner lifted by half the width: small against the length, large against the width
            var face = new[] { new Vector3d(0, 0, 0), new Vector3d(100, 0, 0), new Vector3d(100, 1, 0.5), new Vector3d(0, 1, 0) };
            Assert.InRange(PolygonTriangles.OffPlane(face), 0.1, 0.15);
        }

        [Fact]
        public void OffPlane_ThinFaceWithRoundingSizedBend_Zero()
        {
            // 100 by 1e-3, lifted by 1e-3: bent against its width, but 5e-6 of its radius, as rounded coordinates are
            var face = new[] { new Vector3d(0, 0, 0), new Vector3d(100, 0, 0), new Vector3d(100, 1e-3, 1e-3), new Vector3d(0, 1e-3, 0) };
            Assert.Equal(0, PolygonTriangles.OffPlane(face));
        }

        [Fact]
        public void OffPlane_NoPlane_Zero()
        {
            // collinear corners, one point four times, a bowtie without area, a triangle
            Assert.Equal(0, PolygonTriangles.OffPlane(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(3, 0, 0) }));
            Assert.Equal(0, PolygonTriangles.OffPlane(new[] { Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero }));
            Assert.Equal(0, PolygonTriangles.OffPlane(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0) }));
            Assert.Equal(0, PolygonTriangles.OffPlane(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 5) }));
        }

        [Fact]
        public void OffPlane_NeedleWhoseAreasCancel_IsNotMeasuredAgainstItsLength()
        {
            // corners within 2e-7 of the x axis; the areas seen along y and z cancel, so the area vector points along the
            // needle, and the "plane" across it would report its length
            const double e = 1e-7;
            var needle = new[] { new Vector3d(0, 0, 0), new Vector3d(3, e, 2 * e), new Vector3d(1, -e, e), new Vector3d(4, 2 * e, -e), new Vector3d(2, 0.5 * e, 0.5 * e) };
            Assert.Equal(0, PolygonTriangles.OffPlane(needle));
        }

        [Fact]
        public void OffPlane_FollowsEveryFrame()
        {
            double reference = PolygonTriangles.OffPlane(Quad(0.4));
            foreach (Similarity s in Similarity.All()) {
                double distance = PolygonTriangles.OffPlane(Quad(0.4).Select(s.Apply).ToArray());
                if (s.IsExact)
                    Assert.Equal(s.ApplyLength(reference), distance);
                else
                    Assert.Equal(reference, distance / s.Scale, 8 * s.Resolution(2));
            }
        }
    }
}
