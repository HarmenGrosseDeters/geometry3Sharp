using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1868: SimpleQuadMesh.WriteOBJ wrote no vt lines. It turned the per-vertex UVs off whenever the mesh had its UV buffer, which
    /// is where a SimpleQuadMesh keeps its per-vertex UVs, so a mesh with UVs lost them on every write. This file uses only members
    /// that exist before the fix, so that new-tests-on-base runs it against the library without the fix.
    /// </summary>
    public class SimpleQuadMeshObjUVTests
    {
        // UVs that the 10 fixed decimals of WriteOBJ keep exactly for a float: |u| >= 0.1 (10 or more significant digits, a float
        // needs 9) or a value with at most 10 decimals (0, 2^-10 = 0.0009765625, -0.25)
        static Vector2f UV(int i)
        {
            if (i == 1) return new Vector2f(0f, 0.0009765625f);
            if (i == 2) return new Vector2f(-0.25f, 1f);
            float f = 0.1f + 0.37f * i;
            return new Vector2f(f, 12345.678f - 1000f * f);
        }

        static SimpleQuadMesh Quads(bool normals)
        {
            var q = new SimpleQuadMesh();
            q.Initialize(normals, false, true);
            const int n = 13;
            for (int i = 0; i < n; ++i) {
                var info = new NewVertexInfo(new Vector3d(632117.25 + i, 5712043.5 - 0.5 * i * i, 113.75 + 0.25 * i));
                info.bHaveUV = true;
                info.uv = UV(i);
                if (normals) {
                    info.bHaveN = true;
                    info.n = new Vector3f(0, 0, 1);
                }
                q.AppendVertex(info);
            }
            for (int k = 1; k + 2 < n; k += 2)
                q.AppendQuad(0, k, k + 1, k + 2);
            return q;
        }

        static string Write(SimpleQuadMesh q, bool normals, bool uvs)
        {
            string path = Path.Combine(Path.GetTempPath(), "g3_1868_" + Guid.NewGuid().ToString("N") + ".obj");
            try {
                var o = WriteOptions.Defaults;
                o.bPerVertexColors = false;
                o.bPerVertexNormals = normals;
                o.bPerVertexUVs = uvs;
                Assert.Equal(IOCode.Ok, SimpleQuadMesh.WriteOBJ(q, path, o).code);
                return File.ReadAllText(path);
            } finally {
                try { File.Delete(path); } catch (IOException) { }
            }
        }

        static string[] Lines(string text, string prefix) =>
            text.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries).Where(l => l.StartsWith(prefix)).ToArray();

        // write with UVs (f v/vt, and f v/vt/vn with normals), read back with OBJReader: every vertex has its UV, bit for bit
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Obj_PerVertexUVs_ReadBackBitForBit(bool normals)
        {
            SimpleQuadMesh q = Quads(normals);
            string text = Write(q, normals, true);
            Assert.Equal(q.VertexCount, Lines(text, "vt ").Length);
            string[] f = Lines(text, "f ");
            Assert.Equal(q.QuadCount, f.Length);
            foreach (string face in f)
                foreach (string corner in face.Split(' ').Skip(1)) {
                    string[] idx = corner.Split('/');
                    Assert.Equal(normals ? 3 : 2, idx.Length);
                    Assert.Equal(idx[0], idx[1]);           // one vt per vertex, in vertex order
                    if (normals) Assert.Equal(idx[0], idx[2]);
                }

            var builder = new DMesh3Builder();
            Assert.Equal(IOCode.Ok, new OBJReader().Read(new StringReader(text), ReadOptions.Defaults, builder).code);
            DMesh3 m = builder.Meshes[0];
            Assert.True(m.HasVertexUVs);
            Assert.Equal(q.VertexCount, m.VertexCount);
            Assert.Equal(2 * q.QuadCount, m.TriangleCount);
            var byPosition = new Dictionary<Vector3d, Vector2f>();
            for (int i = 0; i < q.VertexCount; ++i)
                byPosition.Add(q.GetVertex(i), UV(i));
            foreach (int vid in m.VertexIndices()) {
                Vector2f expected = byPosition[m.GetVertex(vid)], back = m.GetVertexUV(vid);
                for (int j = 0; j < 2; ++j)
                    Assert.True(BitConverter.ToInt32(BitConverter.GetBytes(expected[j]), 0) == BitConverter.ToInt32(BitConverter.GetBytes(back[j]), 0),
                        $"vertex {vid}: {expected[j]:R} -> {back[j]:R}");
            }
        }

        // bPerVertexUVs off, or a mesh without UVs: no vt lines and the plain face forms, as before
        [Fact]
        public void Obj_WithoutUVs_WritesNoVt()
        {
            SimpleQuadMesh q = Quads(true);
            string text = Write(q, true, false);
            Assert.Empty(Lines(text, "vt "));
            Assert.All(Lines(text, "f "), l => Assert.Matches(@"^f (\d+//\d+ ?){4}$", l));

            var plain = new SimpleQuadMesh();
            plain.Initialize(false, false, false);
            for (int i = 0; i < 4; ++i) plain.AppendVertex(new NewVertexInfo(new Vector3d(i & 1, i >> 1, 0)));
            plain.AppendQuad(0, 1, 3, 2);
            string p = Write(plain, false, true);
            Assert.Empty(Lines(p, "vt "));
            Assert.Equal(new[] { "f 1 2 4 3" }, Lines(p, "f "));
        }
    }
}
