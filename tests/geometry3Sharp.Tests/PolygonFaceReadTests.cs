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
                  .Append("element face ").Append(faces.Count).Append("\nproperty list uchar int vertex_indices\nend_header\n");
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
    }
}
