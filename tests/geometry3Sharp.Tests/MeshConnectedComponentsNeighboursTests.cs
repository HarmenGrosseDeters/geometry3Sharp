using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #2429: FindConnectedT looks all neighbours up at once; the components, their order and the order in them are those of the search that asks the mesh for each triangle </summary>
    public class MeshConnectedComponentsNeighboursTests
    {
        // several balls, triangles removed at random (gaps in the ids, open edges, single triangles), some added again in the gaps
        static DMesh3 Damaged(int seed)
        {
            var r = new Random(seed);
            var m = new DMesh3(false, false, false, false);
            for (int k = 0; k < 4; ++k) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 3 + r.Next(5) }.Generate().MakeDMesh();
                MeshTransforms.Translate(ball, new Vector3d(3 * k, 0, 0));
                MeshEditor.Append(m, ball);
            }
            var gone = new List<Index3i>();
            foreach (int t in m.TriangleIndices().ToArray())
                if (r.NextDouble() < 0.15 * (seed % 4)) {
                    gone.Add(m.GetTriangle(t));
                    m.RemoveTriangle(t, false, false);
                }
            foreach (Index3i t in gone.Where(t => r.Next(3) == 0))
                m.AppendTriangle(t);
            return m;
        }

        // the search as it was
        static List<int[]> Expected(DMesh3 m, Func<int, bool> filter, IEnumerable<int> set, Func<int, bool> seedFilter)
        {
            var open = new HashSet<int>((set ?? m.TriangleIndices()).Where(t => m.IsTriangle(t) && (filter == null || filter(t))));
            var result = new List<int[]>();
            foreach (int s in set ?? Enumerable.Range(0, m.MaxTriangleID)) {
                if (open.Contains(s) == false || (seedFilter != null && seedFilter(s) == false))
                    continue;
                var stack = new Stack<int>(new[] { s });
                open.Remove(s);
                var found = new List<int>();
                while (stack.Count > 0) {
                    int t = stack.Pop();
                    found.Add(t);
                    Index3i n = m.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j)
                        if (open.Remove(n[j]))
                            stack.Push(n[j]);
                }
                result.Add(found.ToArray());
            }
            return result;
        }

        [Fact]
        public void SameComponentsInTheSameOrder()
        {
            for (int seed = 0; seed < 40; ++seed) {
                DMesh3 m = Damaged(seed), given = new DMesh3(m, false, true);
                int[] set = m.TriangleIndices().Where(t => t % 7 != seed % 7).Reverse().ToArray();
                if (seed % 2 == 0)      // (a small part of the mesh, with ids given twice: looked up one by one)
                    set = set.Take(set.Length / 20).Concat(set.Take(5)).ToArray();
                Func<int, bool> filter = t => t % 5 != 0, seedFilter = t => t % 3 == 0;
                foreach (int which in Enumerable.Range(0, 8)) {
                    var c = new MeshConnectedComponents(m);
                    if ((which & 1) != 0) c.FilterF = filter;
                    if ((which & 2) != 0) c.FilterSet = set;
                    if ((which & 4) != 0) c.SeedFilterF = seedFilter;
                    for (int run = 0; run < 2; ++run) {
                        c.FindConnectedT();
                        Assert.Equal(Expected(m, c.FilterF, c.FilterSet, c.SeedFilterF), c.Components.Select(x => x.Indices));
                    }
                }
                Assert.True(m.IsSameMesh(given, true, Epsilon: 0));
            }
        }

        // the neighbours of the whole mesh are not read for a few triangles, or for the component of one triangle
        [Theory]
        [InlineData(false, false, true)]
        [InlineData(true, false, false)]
        [InlineData(false, true, false)]
        public void SmallPartsAreLookedUpOneByOne(bool smallSet, bool seeds, bool readAll)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 100 }.Generate().MakeDMesh();
            long allocated = 0;
            for (int run = 0; run < 2; ++run) {
                var c = new MeshConnectedComponents(m);
                if (smallSet) c.FilterSet = new[] { 1, 2, 3 };
                if (seeds) c.SeedFilterF = t => t < 0;
                long before = GC.GetAllocatedBytesForCurrentThread();
                c.FindConnectedT();
                allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            }
            Assert.Equal(readAll, allocated > 12L * m.MaxTriangleID);
        }

        [Fact]
        public void EmptyMesh()
        {
            var c = new MeshConnectedComponents(new DMesh3());
            c.FindConnectedT();
            Assert.Empty(c.Components);
        }
    }
}
