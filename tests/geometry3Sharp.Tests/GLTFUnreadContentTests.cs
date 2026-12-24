using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3723: a glTF skin, morph weights, GPU instancing and meshes of another scene were left out without a warning.
    /// </summary>
    public class GLTFUnreadContentTests
    {
        // one triangle (accessor 0) in mesh 0; the rest of the document is given by the case
        static List<string> Read(string nodes, string scenes = "[{\"nodes\":[0]}]", string mesh = "", string primitive = "",
            bool applyNodeTransforms = true, int expectedTriangles = 1)
        {
            var bytes = new byte[36];
            float[] p = { 0, 0, 0, 1, 0, 0, 0, 1, 0 };
            Buffer.BlockCopy(p, 0, bytes, 0, 36);
            string json = "{\"asset\":{\"version\":\"2.0\"},\"scene\":0,\"scenes\":" + scenes + ",\"nodes\":" + nodes
                + ",\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0}" + primitive + "}]" + mesh + "},"
                + "{\"primitives\":[{\"attributes\":{\"POSITION\":0}}]}]"
                + ",\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":3,\"type\":\"VEC3\"}]"
                + ",\"bufferViews\":[{\"buffer\":0,\"byteLength\":36}]"
                + ",\"buffers\":[{\"byteLength\":36,\"uri\":\"data:application/octet-stream;base64," + Convert.ToBase64String(bytes) + "\"}]}";
            var warnings = new List<string>();
            var reader = new GLTFReader() { ApplyNodeTransforms = applyNodeTransforms };
            reader.warningEvent += (s, o) => warnings.Add(s);
            var builder = new DMesh3Builder();
            IOReadResult r = reader.Read(new MemoryStream(Encoding.UTF8.GetBytes(json)), ReadOptions.Defaults, builder);
            Assert.Equal(IOCode.Ok, r.code);
            Assert.Equal(expectedTriangles, builder.Meshes.Sum(m => m.TriangleCount));
            return warnings;
        }

        const string Targets = ",\"targets\":[{\"POSITION\":0}]";

        [Fact]
        public void PlainMesh_NoWarning()
        {
            Assert.Empty(Read("[{\"mesh\":0}]"));
            // weights without targets, targets with weight 0, and a node that replaces the mesh's weights by 0
            Assert.Empty(Read("[{\"mesh\":0,\"weights\":[1]}]"));
            Assert.Empty(Read("[{\"mesh\":0}]", mesh: ",\"weights\":[0]", primitive: Targets));
            Assert.Empty(Read("[{\"mesh\":0,\"weights\":[0]}]", mesh: ",\"weights\":[1]", primitive: Targets));
            // another scene that shows the same mesh
            Assert.Empty(Read("[{\"mesh\":0},{\"mesh\":0}]", "[{\"nodes\":[0]},{\"nodes\":[1]}]"));
        }

        [Fact]
        public void Skin_Warns_UnlessStoredPositionsAreAskedFor()
        {
            Assert.Contains("skin", Assert.Single(Read("[{\"mesh\":0,\"skin\":0}]")));
            Assert.Empty(Read("[{\"mesh\":0,\"skin\":0}]", applyNodeTransforms: false));
        }

        [Theory]
        [InlineData("[{\"mesh\":0}]", ",\"weights\":[0.5]")]
        [InlineData("[{\"mesh\":0,\"weights\":[0.5]}]", ",\"weights\":[0]")]
        public void MorphWeight_Warns(string nodes, string mesh)
        {
            Assert.Contains("morph", Assert.Single(Read(nodes, mesh: mesh, primitive: Targets)));
        }

        [Fact]
        public void GpuInstancing_Warns()
        {
            var warnings = Read("[{\"mesh\":0,\"extensions\":{\"EXT_mesh_gpu_instancing\":{\"attributes\":{\"TRANSLATION\":0}}}}]");
            Assert.Contains("EXT_mesh_gpu_instancing", Assert.Single(warnings));
        }

        [Fact]
        public void MeshOfAnotherSceneOnly_Warns()
        {
            var warnings = Read("[{\"mesh\":0},{\"mesh\":1}]", "[{\"nodes\":[0]},{\"nodes\":[1]}]");
            Assert.Contains("not in the default scene", Assert.Single(warnings));
        }

        // a node that no scene shows was never read: a bad mesh number there must not refuse the file
        [Fact]
        public void BadMeshNumberOfANodeThatIsNotShown_IsNoError()
        {
            Assert.Empty(Read("[{\"mesh\":0},{\"mesh\":1e30}]"));
        }
    }
}
