using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // ChooseReadingFirst (#3693): the reading of a file with triangles stored twice, or with three or more triangles at an edge, that gets the solidify is chosen before it runs
    public class MeshRobustRepairChooseReadingTests
    {
        static DMesh3 Box(Vector3d center, double half, int n)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        // a box with a hollow box in it, loose triangles, each stored twice with probability twice and missing with probability missing
        static DMesh3 HollowBox(int seed, double inner, int outerCells, int innerCells, double twice, double missing = 0)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            foreach (DMesh3 b in new[] { Box(Vector3d.Zero, 1, outerCells), Box(Vector3d.Zero, inner, innerCells) }) {
                if (m.TriangleCount > 0) b.ReverseOrientation();
                foreach (int t in b.TriangleIndices()) {
                    if (rnd.NextDouble() < missing) continue;
                    for (int q = rnd.NextDouble() < twice ? 2 : 1; q > 0; --q)
                        m.AppendTriangle(m.AppendVertex(b.GetTriVertex(t, 0)), m.AppendVertex(b.GetTriVertex(t, 1)), m.AppendVertex(b.GetTriVertex(t, 2)));
                }
            }
            return m;
        }
        static MeshRobustRepair Repair(DMesh3 input, bool choose = true)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { ChooseReadingFirst = choose, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            return r;
        }
        static string Bits(DMesh3 m)
        {
            return string.Join(";", m.VertexIndices().Select(v => m.GetVertex(v)).Select(p => BitConverter.DoubleToInt64Bits(p.x) + " " + BitConverter.DoubleToInt64Bits(p.y) + " " + BitConverter.DoubleToInt64Bits(p.z)))
                + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t)));
        }
        static bool RanGrid(MeshRobustRepair r) { return r.PhaseMilliseconds.Keys.Any(k => k == "solidify" || k == "full_solidify"); }

        // the second reading is exact: no solidify at all (the box of #3693, whose wrap took most of a minute and was thrown away)
        [Fact]
        public void ExactSecondReading_NeedsNoGrid()
        {
            DMesh3 m = HollowBox(3, 0.6, 5, 4, 0.97);
            MeshRobustRepair off = Repair(m, false), on = Repair(m);
            Assert.True(RanGrid(off));
            Assert.False(RanGrid(on));
            Assert.True(on.UsedFullReading && on.GridSavedByReading);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            Assert.Equal(8 * (1 - 0.216), Invariance.Volume(on.Mesh), 6);
            Assert.False(on.CancelF());
        }
    }
}
