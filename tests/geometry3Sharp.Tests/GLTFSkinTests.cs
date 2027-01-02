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
    /// #3723: a skinned glTF mesh was read at the place and size of its node. Its joints place it: each vertex is the weighted
    /// sum of joint transform times inverse bind matrix times the stored vertex.
    /// </summary>
    public class GLTFSkinTests
    {
        // a tetrahedron, outward
        static readonly Vector3d[] Points = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) };
        static readonly int[] Indices = { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 };

        // inverse bind matrix of joint 1: a shift by (0, 0, -2); joint 0 has the identity
        static Vector3d Bind1(Vector3d p) => p + new Vector3d(0, 0, -2);

        class Doc
        {
            readonly MemoryStream bin = new MemoryStream();
            readonly List<string> views = new List<string>(), accessors = new List<string>();

            public int Add(byte[] data, int componentType, int count, string type, bool normalized = false)
            {
                while (bin.Length % 4 != 0) bin.WriteByte(0);
                views.Add("{\"buffer\":0,\"byteOffset\":" + bin.Length + ",\"byteLength\":" + data.Length + "}");
                bin.Write(data, 0, data.Length);
                accessors.Add("{\"bufferView\":" + (views.Count - 1) + ",\"componentType\":" + componentType + ",\"count\":" + count
                    + ",\"type\":\"" + type + "\"" + (normalized ? ",\"normalized\":true" : "") + "}");
                return accessors.Count - 1;
            }

            public int Floats(string type, int count, params double[] values) =>
                Add(values.SelectMany(v => BitConverter.GetBytes((float)v)).ToArray(), 5126, count, type);

            public string Json(string nodes, string meshes, string skins) =>
                "{\"asset\":{\"version\":\"2.0\"},\"scenes\":[{\"nodes\":[0,1]}],\"nodes\":" + nodes + ",\"meshes\":" + meshes
                + ",\"skins\":" + skins + ",\"accessors\":[" + string.Join(",", accessors) + "],\"bufferViews\":[" + string.Join(",", views)
                + "],\"buffers\":[{\"byteLength\":" + bin.Length + ",\"uri\":\"data:application/octet-stream;base64," + Convert.ToBase64String(bin.ToArray()) + "\"}]}";
        }

        static string Num(double v) => v.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

        // node 0: the mesh, moved by (100, 0, 0), which must not count. Node 1: a root with the given matrix, whose children
        // are the joints 2 (given) and 3 (a child of 2). weights: of joint 0 and joint 1, the same for every vertex
        static string Skinned(Similarity root, string joint0, string joint1, double w0, double w1,
            bool byteWeights = false, bool omitJoints = false)
        {
            var doc = new Doc();
            int pos = doc.Floats("VEC3", 4, Points.SelectMany(p => new[] { p.x, p.y, p.z }).ToArray());
            var outward = Points.Select(p => (p - new Vector3d(0.25, 0.25, 0.25)).Normalized).ToArray();
            int normal = doc.Floats("VEC3", 4, outward.SelectMany(p => new[] { p.x, p.y, p.z }).ToArray());
            int index = doc.Add(Indices.SelectMany(i => BitConverter.GetBytes((ushort)i)).ToArray(), 5123, Indices.Length, "SCALAR");
            int joints = doc.Add(Enumerable.Range(0, 4).SelectMany(_ => new byte[] { 0, 1, 0, 0 }).ToArray(), 5121, 4, "VEC4");
            int weights = byteWeights
                ? doc.Add(Enumerable.Range(0, 4).SelectMany(_ => new byte[] { (byte)(255 * w0), (byte)(255 * w1), 0, 0 }).ToArray(), 5121, 4, "VEC4", true)
                : doc.Floats("VEC4", 4, Enumerable.Range(0, 4).SelectMany(_ => new[] { w0, w1, 0, 0 }).ToArray());
            var bind = new List<double> { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
            bind.AddRange(new double[] { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, -2, 1 });
            int inverse = doc.Floats("MAT4", 2, bind.ToArray());

            Matrix3d l = root.Rotation * new Matrix3d(root.Scale, root.Scale, root.Scale);
            Vector3d t = root.Translation;
            var m = new[] { l.Row0.x, l.Row1.x, l.Row2.x, 0, l.Row0.y, l.Row1.y, l.Row2.y, 0, l.Row0.z, l.Row1.z, l.Row2.z, 0, t.x, t.y, t.z, 1 };
            string nodes = "[{\"mesh\":0,\"skin\":0,\"translation\":[100,0,0]},{\"matrix\":[" + string.Join(",", m.Select(Num))
                + "],\"children\":[2]},{" + joint0 + (joint0 == "" ? "" : ",") + "\"children\":[3]},{" + joint1 + "}]";
            string attributes = "\"POSITION\":" + pos + ",\"NORMAL\":" + normal
                + (omitJoints ? "" : ",\"JOINTS_0\":" + joints + ",\"WEIGHTS_0\":" + weights);
            return doc.Json(nodes, "[{\"primitives\":[{\"attributes\":{" + attributes + "},\"indices\":" + index + "}]}]",
                "[{\"joints\":[2,3],\"inverseBindMatrices\":" + inverse + "}]");
        }

        static DMesh3 Read(string json, List<string> warnings, bool applyNodeTransforms = true)
        {
            var reader = new GLTFReader() { ApplyNodeTransforms = applyNodeTransforms };
            reader.warningEvent += (s, o) => warnings.Add(s);
            var builder = new DMesh3Builder();
            IOReadResult r = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, r.code);
            return Assert.Single(builder.Meshes);
        }

        const string Joint0 = "\"translation\":[0,5,0]";                 // p -> p + (0,5,0)
        const string Joint1 = "\"scale\":[0.5,0.5,0.5]";                 // child of joint 0: p -> (p + (0,0,-2))/2 + (0,5,0)

        static Vector3d Expected(Vector3d p, double w0, double w1) =>
            (w0 * (p + new Vector3d(0, 5, 0)) + w1 * (0.5 * Bind1(p) + new Vector3d(0, 5, 0))) / (w0 + w1);

        static void AssertPlaced(DMesh3 m, Func<Vector3d, Vector3d> expected, double tolerance)
        {
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(4, m.TriangleCount);
            for (int i = 0; i < 4; ++i)
                Assert.True(m.GetVertex(i).Distance(expected(Points[i])) <= tolerance, $"vertex {i}: {m.GetVertex(i)} is not {expected(Points[i])}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            double volume = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.True(volume > 0, "turned inside out: " + volume);
            Vector3d centre = m.Vertices().Aggregate(Vector3d.Zero, (a, b) => a + b) / 4;
            for (int i = 0; i < 4; ++i)
                Assert.True(((Vector3d)m.GetVertexNormal(i)).Dot(m.GetVertex(i) - centre) > 0);
        }

        [Theory]
        [InlineData(1, 0, false)]
        [InlineData(0, 1, false)]
        [InlineData(0.25, 0.75, false)]
        [InlineData(0.5, 1.5, false)]       // shares of the sum
        [InlineData(0.2, 0.8, true)]        // normalized bytes 51 and 204
        public void SkinnedMesh_IsPlacedByItsJoints(double w0, double w1, bool byteWeights)
        {
            var warnings = new List<string>();
            DMesh3 m = Read(Skinned(Similarity.Identity, Joint0, Joint1, w0, w1, byteWeights), warnings);
            Assert.Empty(warnings);
            AssertPlaced(m, p => Expected(p, w0, w1), 1e-6);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SkinnedMesh_Invariance(string name)
        {
            Similarity sim = Similarity.All().First(s => s.Name == name);
            DMesh3 m = Read(Skinned(sim, Joint0, Joint1, 0.25, 0.75), new List<string>());
            AssertPlaced(m, p => sim.Apply(Expected(p, 0.25, 0.75)), 1e-6 * sim.ApplyLength(1) + 1e-8);
        }

        [Fact]
        public void MirroringJoint_KeepsTheMeshOutward()
        {
            var warnings = new List<string>();
            DMesh3 m = Read(Skinned(Similarity.Identity, "\"scale\":[-1,1,1]", "", 1, 0), warnings);
            Assert.Empty(warnings);
            AssertPlaced(m, p => new Vector3d(-p.x, p.y, p.z), 1e-6);
        }

        [Fact]
        public void WithoutNodeTransforms_TheStoredPositionsAreRead()
        {
            var warnings = new List<string>();
            DMesh3 m = Read(Skinned(Similarity.Identity, Joint0, Joint1, 0.25, 0.75), warnings, false);
            Assert.Empty(warnings);
            AssertPlaced(m, p => p, 1e-6);
        }

        // a skin number that no list holds, out of the int range or not a number: the file is read, with a warning
        [Theory]
        [InlineData("1e30")]
        [InlineData("-1")]
        [InlineData("\"x\"")]
        public void BadSkinNumber_IsNoError(string skin)
        {
            string json = Skinned(Similarity.Identity, Joint0, Joint1, 1, 0).Replace("\"skin\":0", "\"skin\":" + skin);
            var warnings = new List<string>();
            DMesh3 m = Read(json, warnings);
            Assert.Contains("skin", Assert.Single(warnings));
            AssertPlaced(m, p => p + new Vector3d(100, 0, 0), 1e-6);
        }

        // a skin that cannot be applied: read as before (at its node), with a warning
        [Theory]
        [InlineData(1, 0, true)]        // no joints attribute
        [InlineData(0, 0, false)]       // no weight
        public void SkinThatCannotBeApplied_ReadsAtTheNodeAndWarns(double w0, double w1, bool omitJoints)
        {
            var warnings = new List<string>();
            DMesh3 m = Read(Skinned(Similarity.Identity, Joint0, Joint1, w0, w1, omitJoints: omitJoints), warnings);
            Assert.Contains("skin", Assert.Single(warnings));
            AssertPlaced(m, p => p + new Vector3d(100, 0, 0), 1e-6);
        }

        [Fact]
        public void SkinnedQuad_TwoPrimitivesSharingAccessors_KeepsFourVertices()
        {
            Vector3d[] quad = {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0)
            };
            var doc = new Doc();
            int pos = doc.Floats("VEC3", 4, quad.SelectMany(p => new[] { p.x, p.y, p.z }).ToArray());
            int normal = doc.Floats("VEC3", 4, Enumerable.Range(0, 4).SelectMany(_ => new[] { 0.0, 0.0, 1.0 }).ToArray());
            int idx0 = doc.Add(new ushort[] { 0, 1, 2 }.SelectMany(BitConverter.GetBytes).ToArray(), 5123, 3, "SCALAR");
            int idx1 = doc.Add(new ushort[] { 0, 2, 3 }.SelectMany(BitConverter.GetBytes).ToArray(), 5123, 3, "SCALAR");
            int joints = doc.Add(Enumerable.Range(0, 4).SelectMany(_ => new byte[] { 0, 0, 0, 0 }).ToArray(), 5121, 4, "VEC4");
            int weights = doc.Floats("VEC4", 4, Enumerable.Range(0, 4).SelectMany(_ => new[] { 1.0, 0.0, 0.0, 0.0 }).ToArray());
            int inverse = doc.Floats("MAT4", 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);

            string nodes = "[{\"mesh\":0,\"skin\":0,\"translation\":[100,0,0]},{\"children\":[2]},{" + Joint0 + "}]";
            string attrs = $"\"POSITION\":{pos},\"NORMAL\":{normal},\"JOINTS_0\":{joints},\"WEIGHTS_0\":{weights}";
            string meshes = "[{\"primitives\":[" +
                $"{{\"attributes\":{{{attrs}}},\"indices\":{idx0}}}," +
                $"{{\"attributes\":{{{attrs}}},\"indices\":{idx1}}}" +
                "]}]";
            string json = doc.Json(nodes, meshes, "[{\"joints\":[2],\"inverseBindMatrices\":" + inverse + "}]");

            var warnings = new List<string>();
            DMesh3 m = Read(json, warnings);
            Assert.Empty(warnings);
            Assert.Equal(4, m.VertexCount);
            Assert.Equal(2, m.TriangleCount);
            Assert.Equal(4, m.EdgeIndices().Count(eid => m.IsBoundaryEdge(eid)));
            Assert.Equal(0, m.GetTriangleGroup(0));
            Assert.Equal(1, m.GetTriangleGroup(1));
            for (int i = 0; i < 4; ++i)
                Assert.True(m.GetVertex(i).Distance(quad[i] + new Vector3d(0, 5, 0)) <= 1e-6);
        }
    }
}
