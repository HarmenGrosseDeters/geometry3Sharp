using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshEditorCombineTests
    {
        static DMesh3 Box(double x) {
            var gen = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), 0.5 * Vector3d.One), NoSharedVertices = false };
            return gen.Generate().MakeDMesh();
        }

        static DMesh3[] Parts(Similarity sim) {
            var parts = new[] { Box(0), Box(0.25), Box(3) };
            parts[1].EnableTriangleGroups(7);      // the part's own groups are replaced
            foreach (DMesh3 p in parts)
                foreach (int vid in p.VertexIndices())
                    p.SetVertex(vid, sim.Apply(p.GetVertex(vid)));
            return parts;
        }

        [Fact]
        public void Combine_GivesEachPartItsOwnGroup() {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3[] parts = Parts(sim);
                DMesh3 m = MeshEditor.Combine(parts);

                Assert.True(m.HasTriangleGroups, sim.Name);
                var expected = new List<int>();
                for (int i = 0; i < parts.Length; ++i)
                    expected.AddRange(Enumerable.Repeat(i, parts[i].TriangleCount));
                Assert.Equal(expected, m.TriangleIndices().Select(t => m.GetTriangleGroup(t)).ToList());
                Assert.Equal(parts.Length, m.MaxGroupID);

                // geometry: the parts' vertices and triangles, unchanged and in order
                Assert.Equal(parts.SelectMany(p => p.VertexIndices().Select(v => p.GetVertex(v))).ToList(),
                    m.VertexIndices().Select(v => m.GetVertex(v)).ToList());
                var tris = new List<Index3i>();
                int offset = 0;
                foreach (DMesh3 p in parts) {
                    tris.AddRange(p.TriangleIndices().Select(t => p.GetTriangle(t))
                        .Select(t => new Index3i(t.a + offset, t.b + offset, t.c + offset)));
                    offset += p.MaxVertexID;
                }
                Assert.Equal(tris, m.TriangleIndices().Select(t => m.GetTriangle(t)).ToList());
            }
        }
    }
}
