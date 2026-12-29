using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> The marching cubes tables that MarchingCubes and MarchingCubesPro share, checked against the corners of the cell </summary>
    public class MarchingCubesTablesTests
    {
        [Fact]
        public void EveryCase_CrossesExactlyTheEdgesWithEndsOnBothSides()
        {
            Assert.Equal(256, MarchingCubes.edgeTable.Length);
            Assert.Equal(256, MarchingCubes.triTable.GetLength(0));
            for (int c = 0; c < 256; ++c) {
                int crossed = 0;
                for (int e = 0; e < 12; ++e) {
                    bool ina = (c & (1 << MarchingCubes.edge_indices[e, 0])) != 0, inb = (c & (1 << MarchingCubes.edge_indices[e, 1])) != 0;
                    if (ina != inb)
                        crossed |= 1 << e;
                }
                Assert.Equal(crossed, MarchingCubes.edgeTable[c]);

                int used = 0, n = 0;
                for (; MarchingCubes.triTable[c, n] != -1; ++n)
                    used |= 1 << MarchingCubes.triTable[c, n];
                Assert.Equal(0, n % 3);
                Assert.Equal(crossed, used);
            }
        }

        // in the triangles of a case every directed edge is used once, and one inside the cell has its opposite: the boundary of the
        // patch runs through every crossing once
        [Fact]
        public void EveryCase_IsAnOrientedPatchWithOneBoundaryPerCrossing()
        {
            for (int c = 0; c < 256; ++c) {
                var directed = new HashSet<Index2i>();
                for (int i = 0; MarchingCubes.triTable[c, i] != -1; i += 3) {
                    for (int j = 0; j < 3; ++j)
                        Assert.True(directed.Add(new Index2i(MarchingCubes.triTable[c, i + j], MarchingCubes.triTable[c, i + (j + 1) % 3])), "case " + c);
                }
                int[] leaving = new int[12], arriving = new int[12];
                foreach (Index2i e in directed) {
                    if (directed.Contains(new Index2i(e.b, e.a)))
                        continue;
                    leaving[e.a]++;
                    arriving[e.b]++;
                }
                for (int e = 0; e < 12; ++e) {
                    int expected = (MarchingCubes.edgeTable[c] >> e) & 1;
                    Assert.Equal(expected, leaving[e]);
                    Assert.Equal(expected, arriving[e]);
                }
            }
        }
    }
}
