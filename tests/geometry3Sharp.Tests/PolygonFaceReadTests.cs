using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3722: OBJ, PLY and OFF faces with an inward corner were split as a fan from their first corner, which leaves the face:
    /// overlapping triangles, status Ok.
    /// </summary>
    public class PolygonFaceReadTests
    {
        // an L-shaped prism of height 1; surface 22, volume 5
        static readonly Vector3d[] Outline = {
            new Vector3d(0, 0, 0), new Vector3d(3, 0, 0), new Vector3d(3, 1, 0), new Vector3d(1, 1, 0), new Vector3d(1, 3, 0), new Vector3d(0, 3, 0) };

        static List<Vector3d> Vertices() => Outline.Concat(Outline.Select(p => p + Vector3d.AxisZ)).ToList();

        // bottom and top as hexagons that start at the outline corner 'start', and six quads
        static List<int[]> Faces(int start)
        {
            int[] ring = Enumerable.Range(0, 6).Select(k => (k + start) % 6).ToArray();
            var faces = new List<int[]> { Enumerable.Reverse(ring).ToArray(), ring.Select(k => k + 6).ToArray() };
            for (int k = 0; k < 6; ++k)
                faces.Add(new[] { k, (k + 1) % 6, (k + 1) % 6 + 6, k + 6 });
            return faces;
        }

        static string Text(string format, List<Vector3d> v, List<int[]> faces, bool facesUseUVs = false)
        {
            var sb = new StringBuilder();
            Func<Vector3d, string> xyz = p => MeshIOUtil.FormatDouble(p.x) + " " + MeshIOUtil.FormatDouble(p.y) + " " + MeshIOUtil.FormatDouble(p.z);
            if (format == "off") {
                sb.Append("OFF\n").Append(v.Count).Append(' ').Append(faces.Count).Append(" 0\n");
                foreach (var p in v) sb.Append(xyz(p)).Append('\n');
                foreach (var f in faces) sb.Append(f.Length).Append(' ').Append(string.Join(" ", f)).Append('\n');
            } else if (format == "ply") {
                sb.Append("ply\nformat ascii 1.0\nelement vertex ").Append(v.Count).Append("\nproperty double x\nproperty double y\nproperty double z\n")
                  .Append("element face ").Append(faces.Count).Append("\nproperty list int int vertex_indices\nend_header\n");
                foreach (var p in v) sb.Append(xyz(p)).Append('\n');
                foreach (var f in faces) sb.Append(f.Length).Append(' ').Append(string.Join(" ", f)).Append('\n');
            } else {
                foreach (var p in v) sb.Append("v ").Append(xyz(p)).Append('\n');
                if (facesUseUVs)        // a UV per vertex, listed backwards: corner index and UV index differ
                    for (int i = v.Count - 1; i >= 0; --i)
                        sb.Append("vt ").Append(i).Append(" 0\n");
                foreach (var f in faces)
                    sb.Append("f ").Append(string.Join(" ", f.Select(i => facesUseUVs ? (i + 1) + "/" + (v.Count - i) : (i + 1).ToString()))).Append('\n');
            }
            return sb.ToString();
        }

        static DMesh3 Read(string format, string text, List<string> warnings = null)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader() { MeshBuilder = builder };
            if (warnings != null)
                reader.warningEvent += (s, o) => warnings.Add(s);
            IOReadResult r = reader.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)), format, ReadOptions.Defaults);
            Assert.Equal(IOCode.Ok, r.code);
            return Assert.Single(builder.Meshes);
        }

        static double Surface(DMesh3 m) => m.TriangleIndices().Sum(t => m.GetTriArea(t));

        public static IEnumerable<object[]> FormatsAndStarts() =>
            from f in new[] { "obj", "ply", "off" } from s in Enumerable.Range(0, 6) select new object[] { f, s };

        [Theory]
        [MemberData(nameof(FormatsAndStarts))]
        public void LPrism_IsClosedAndDoesNotOverlap(string format, int start)
        {
            var warnings = new List<string>();
            DMesh3 m = Read(format, Text(format, Vertices(), Faces(start)), warnings);
            Assert.Empty(warnings);
            Assert.Equal(20, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(22, Surface(m), 9);
            Assert.Equal(5, Math.Abs(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x), 9);
        }

        // the faces of the issue's prism with vertex and UV indices that differ: every corner keeps its own UV
        [Fact]
        public void LPrism_ObjWithUVs_KeepsTheUVOfEveryCorner()
        {
            DMesh3 m = Read("obj", Text("obj", Vertices(), Faces(2), true));
            Assert.Equal(22, Surface(m), 9);
            List<Vector3d> v = Vertices();
            foreach (int vid in m.VertexIndices())
                Assert.Equal(m.GetVertex(vid), v[(int)m.GetVertexUV(vid).x]);
        }

        // convex faces, also with collinear corners, keep the triangles of the fan from their first corner
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void ConvexFaces_KeepTheFan(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            var square = new List<Vector3d> {
                new Vector3d(0, 0, 0), new Vector3d(0.3, 0, 0), new Vector3d(0.7, 0, 0), new Vector3d(1, 0, 0),
                new Vector3d(1, 1, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0.3, 0) };
            int n = square.Count;
            for (int start = 0; start < n; ++start) {
                int[] face = Enumerable.Range(0, n).Select(k => (k + start) % n).ToArray();
                DMesh3 m = Read("off", Text("off", square.Select(sim.Apply).ToList(), new List<int[]> { face }));
                var fan = Enumerable.Range(1, n - 2).Select(k => new Index3i(face[0], face[k], face[k + 1])).ToList();
                Assert.Equal(fan, m.Triangles().ToList());
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void InwardCorner_Invariance(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            List<Vector3d> v = Vertices().Select(sim.Apply).ToList();
            DMesh3 m = Read("off", Text("off", v, Faces(2)));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            double s2 = sim.ApplyLength(1) * sim.ApplyLength(1);
            Assert.InRange(Surface(m) / s2, 22 - 1e-4, 22 + 1e-4);
            if (sim.IsExact)
                Assert.Equal(Read("off", Text("off", Vertices(), Faces(2))).Triangles().ToList(), m.Triangles().ToList());
        }

        // a bow tie has no triangulation without overlap: the fan stays, with a warning
        [Theory]
        [InlineData("obj")]
        [InlineData("ply")]
        [InlineData("off")]
        public void SelfIntersectingFace_KeepsTheFanAndWarns(string format)
        {
            var v = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(0, 1, 0), new Vector3d(3, 2, 0) };
            var warnings = new List<string>();
            DMesh3 m = Read(format, Text(format, v, new List<int[]> { new[] { 0, 1, 2, 3 } }), warnings);
            Assert.Equal(new[] { new Index3i(0, 1, 2), new Index3i(0, 2, 3) }, m.Triangles().ToArray());
            Assert.Contains(warnings, w => w.Contains("overlap"));
        }

        // a gear with n teeth in the plane z = 0, four corners a tooth
        static List<Vector3d> Gear(int teeth)
        {
            var g = new List<Vector3d>();
            for (int k = 0; k < 4 * teeth; ++k) {
                double a = 2 * Math.PI * k / (4 * teeth), r = k % 4 < 2 ? 10 : 8;
                g.Add(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0));
            }
            return g;
        }

        static double AreaOf(List<Vector3d> outline)
        {
            Vector3d sum = Vector3d.Zero;
            for (int k = 0; k < outline.Count; ++k)
                sum += outline[k].Cross(outline[(k + 1) % outline.Count]);
            return 0.5 * sum.Length;
        }

        // a prism of height 1 over an outline: vertices, and faces whose bottom and top start at 'start'
        static void Prism(List<Vector3d> outline, int start, out List<Vector3d> v, out List<int[]> faces)
        {
            int n = outline.Count;
            v = outline.Concat(outline.Select(p => p + Vector3d.AxisZ)).ToList();
            int[] ring = Enumerable.Range(0, n).Select(k => (k + start) % n).ToArray();
            faces = new List<int[]> { Enumerable.Reverse(ring).ToArray(), ring.Select(k => k + n).ToArray() };
            for (int k = 0; k < n; ++k)
                faces.Add(new[] { k, (k + 1) % n, (k + 1) % n + n, k + n });
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // more corners than the ear clipping takes (256): the readers kept the fan, which covers 3.8 times the area of this gear
        [Theory]
        [InlineData("obj", 0)]
        [InlineData("ply", 1)]
        [InlineData("off", 3)]
        public void GearPrism_LargeFaces_IsClosedAndDoesNotOverlap(string format, int start)
        {
            List<Vector3d> gear = Gear(75);
            Prism(gear, start, out List<Vector3d> v, out List<int[]> faces);
            var warnings = new List<string>();
            string text = Text(format, v, faces, format == "obj");
            DMesh3 m = Read(format, text, warnings);
            Assert.Empty(warnings);
            Assert.Equal(2 * 298 + 2 * 300, m.TriangleCount);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(AreaOf(gear), Volume(m), 9);
            if (format == "obj")
                foreach (int vid in m.VertexIndices())
                    Assert.Equal(m.GetVertex(vid), v[(int)m.GetVertexUV(vid).x]);
            Assert.True(m.IsSameMesh(Read(format, text), true));
        }

        // a face with a hole, written as one outline that runs to the hole and back along the same edge
        [Theory]
        [InlineData("obj", 0)]
        [InlineData("ply", 5)]
        [InlineData("off", 306)]
        public void PlateWithAHole_BridgedOutline_IsClosed(string format, int start)
        {
            const int h = 300;
            var v = new List<Vector3d>();
            for (int z = 0; z < 2; ++z) {
                foreach (var c in new[] { (-4, -4), (4, -4), (4, 4), (-4, 4) }) v.Add(new Vector3d(c.Item1, c.Item2, z));
                for (int k = 0; k < h; ++k) v.Add(new Vector3d(2 * Math.Cos(2 * Math.PI * k / h), 2 * Math.Sin(2 * Math.PI * k / h), z));
            }
            // corner 1 to the start of the hole, around it clockwise, back to corner 1
            var top = new List<int> { 0, 1, 4 };
            for (int k = h - 1; k >= 0; --k) top.Add(4 + k);
            top.AddRange(new[] { 1, 2, 3 });
            Assert.Equal(4 + h + 2, top.Count);
            top = Enumerable.Range(0, top.Count).Select(k => top[(k + start) % top.Count]).ToList();
            var faces = new List<int[]> { top.Select(i => i + 4 + h).ToArray(), Enumerable.Reverse(top).ToArray() };
            for (int k = 0; k < 4; ++k) faces.Add(new[] { k, (k + 1) % 4, (k + 1) % 4 + 4 + h, k + 4 + h });
            for (int k = 0; k < h; ++k) faces.Add(new[] { 4 + (k + 1) % h, 4 + k, 8 + h + k, 8 + h + (k + 1) % h });

            var warnings = new List<string>();
            DMesh3 m = Read(format, Text(format, v, faces), warnings);
            Assert.Empty(warnings);
            Assert.True(m.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(64 - 0.5 * h * 4 * Math.Sin(2 * Math.PI / h), Volume(m), 9);
        }

        // the corners of an outline that runs along an edge twice, with corners of their own at both ends of it: each triangle takes
        // the corner on its side, so the triangles have the n outline edges as their only boundary
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void LargeFace_Invariance(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            CheckLargeFace(sim, 0);
            CheckLargeFace(sim, 305);       // (the last corner is at the position of the first)
        }

        static void CheckLargeFace(Similarity sim, int start)
        {
            var outline = new List<Vector3d> { new Vector3d(-14, -14, 0), new Vector3d(14, -14, 0) };
            List<Vector3d> gear = Gear(75);
            outline.Add(gear[0]);
            outline.AddRange(Enumerable.Reverse(gear));
            outline.AddRange(new[] { new Vector3d(14, -14, 0), new Vector3d(14, 14, 0), new Vector3d(14, 14, 0), new Vector3d(-14, 14, 0) });   // (one corner twice)
            int n = outline.Count;
            outline = Enumerable.Range(0, n).Select(k => outline[(k + start) % n]).ToList();
            if (start > 0)
                Assert.Equal(outline[0], outline[n - 1]);
            var polygon = new DPolyMesh();
            foreach (Vector3d p in outline) polygon.AppendVertex(sim.Apply(p));
            polygon.AppendFace(Enumerable.Range(0, n).ToArray());
            var triangles = new List<Index3i>();
            Assert.Equal(n - 2, polygon.TriangulateFace(0, triangles));

            var m = new DMesh3();
            foreach (Vector3d p in outline) m.AppendVertex(p);
            double area = 0;
            foreach (Index3i t in triangles) {
                Assert.True(m.AppendTriangle(t) >= 0);
                double z = (outline[t.b] - outline[t.a]).Cross(outline[t.c] - outline[t.a]).z;
                Assert.True(z >= 0, $"{t} faces against the outline");
                area += 0.5 * z;
            }
            Assert.Equal(28 * 28 - AreaOf(gear), area, 9);
            Assert.Equal(n, m.BoundaryEdgeIndices().Count());
            for (int k = 0; k < n; ++k)
                Assert.True(m.IsBoundaryEdge(m.FindEdge(k, (k + 1) % n)), $"outline edge {k}");

            if (sim.IsExact) {
                var plain = new DPolyMesh();
                foreach (Vector3d p in outline) plain.AppendVertex(p);
                plain.AppendFace(Enumerable.Range(0, n).ToArray());
                var expected = new List<Index3i>();
                plain.TriangulateFace(0, expected);
                Assert.Equal(expected, triangles);
            }
        }

        // far from the origin: corners 1e-6 apart are different points for a part of size 20 (the tolerance of the triangulation
        // follows the largest coordinate it is given, and would merge them at 5e6)
        [Fact]
        public void LargeFace_FarFromTheOrigin_KeepsCloseCorners()
        {
            List<Vector3d> outline = Gear(75);
            outline.Insert(1, outline[0] + new Vector3d(0, 1e-6, 0));
            var polygon = new DPolyMesh();
            foreach (Vector3d p in outline) polygon.AppendVertex(p + new Vector3d(5e6, 4e6, 0));
            polygon.AppendFace(Enumerable.Range(0, 301).ToArray());
            var triangles = new List<Index3i>();
            Assert.Equal(299, polygon.TriangulateFace(0, triangles));
            Assert.Equal(AreaOf(outline), triangles.Sum(t => 0.5 * (outline[t.b] - outline[t.a]).Cross(outline[t.c] - outline[t.a]).Length), 6);
        }

        // a corner twice, the second time a rounding step beside, above or below the first (the end of an arc, computed twice)
        [Theory]
        [InlineData(1e-15, 0)]
        [InlineData(1e-12, 0)]
        [InlineData(0, 1e-15)]
        [InlineData(0, -1e-10)]
        public void LargeFace_NearlyEqualCorners_DoNotOverlap(double beside, double above)
        {
            foreach (int at in new[] { 0, 7, 299 }) {
                List<Vector3d> outline = Gear(75);
                outline.Insert(at + 1, outline[at] + new Vector3d(beside, 0, above));
                var warnings = new List<string>();
                DMesh3 m = Read("off", Text("off", outline, new List<int[]> { Enumerable.Range(0, 301).ToArray() }), warnings);
                Assert.Empty(warnings);
                Assert.Equal(299, m.TriangleCount);
                Assert.Equal(301, m.BoundaryEdgeIndices().Count());
                Assert.Equal(AreaOf(outline), Surface(m), 6);
            }
        }

        // the same at map coordinates, where one rounding step is 1e-10 to 1e-9
        [Theory]
        [InlineData(1, 0)]
        [InlineData(-1, 0)]
        [InlineData(0, 1)]
        [InlineData(1, -1)]
        public void LargeFace_CornersARoundingStepApart_FarFromTheOrigin_DoNotOverlap(int stepX, int stepY)
        {
            List<Vector3d> gear = Gear(75).Select(p => p + new Vector3d(632000, 5712000, 100)).ToList();
            for (int at = 0; at < 300; ++at) {
                var outline = new List<Vector3d>(gear);
                outline.Insert(at + 1, gear[at] + new Vector3d(stepX * Math.Pow(2, -33), stepY * Math.Pow(2, -30), 0));
                Assert.NotEqual(outline[at], outline[at + 1]);
                Assert.NotNull(PolygonTriangles.Ears(outline, out bool overlaps));
                Assert.False(overlaps, $"corner {at}");
            }
        }

        // too large for the triangulation in the plane (1e70): the fan, no exception
        [Fact]
        public void LargeFace_HugeCoordinates_KeepsTheFan()
        {
            var polygon = new DPolyMesh();
            foreach (Vector3d p in Gear(75)) polygon.AppendVertex(1e71 * p);
            polygon.AppendFace(Enumerable.Range(0, 300).ToArray());
            var triangles = new List<Index3i>();
            Assert.Equal(298, polygon.TriangulateFace(0, triangles));
            Assert.Equal(Enumerable.Range(1, 298).Select(k => new Index3i(0, k, k + 1)), triangles);
        }

        // an outline with n^2 / 8 crossings: the fan and a warning, without looking at all of them
        [Fact]
        public void LargeSelfIntersectingFace_KeepsTheFanAndWarns()
        {
            const int n = 4000;
            var v = new List<Vector3d>();
            for (int k = 0; k < n; ++k)
                v.Add(k < n / 2 ? new Vector3d(k, k % 2 == 0 ? 0 : 5000, 0) : new Vector3d(k % 2 == 0 ? 0 : 5000, k, 0));
            var warnings = new List<string>();
            DMesh3 m = Read("off", Text("off", v, new List<int[]> { Enumerable.Range(0, n).ToArray() }), warnings);
            Assert.Contains("overlap", Assert.Single(warnings));
            Assert.Equal(n - 2, m.TriangleCount);
            foreach (int t in m.TriangleIndices())
                Assert.Equal(new Index3i(0, t + 1, t + 2), m.GetTriangle(t));
        }

        // a convex face above 256 corners keeps the fan
        [Fact]
        public void LargeConvexFace_KeepsTheFan()
        {
            var polygon = new DPolyMesh();
            for (int k = 0; k < 300; ++k) polygon.AppendVertex(Math.Cos(2 * Math.PI * k / 300), Math.Sin(2 * Math.PI * k / 300), 0);
            polygon.AppendFace(Enumerable.Range(0, 300).ToArray());
            var triangles = new List<Index3i>();
            polygon.TriangulateFace(0, triangles);
            Assert.Equal(Enumerable.Range(1, 298).Select(k => new Index3i(0, k, k + 1)), triangles);
        }
    }
}
