using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshAutoRepair with nothing set says whether its result crosses itself (#3423) </summary>
    public class MeshAutoRepairDefaultsTests
    {
        static DMesh3 Box(Vector3d center)
        {
            DMesh3 m = new GridBox3Generator { Box = new Box3d(center, Vector3d.One), EdgeVertices = 4 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(new DMesh3(m, true), false, MeshComponents.None);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SaysWhetherTheResultCrossesItself(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (bool crossing in new[] { false, true }) {
                DMesh3 m = Box(Vector3d.Zero);
                if (crossing)
                    MeshEditor.Append(m, Box(new Vector3d(1.1, 0.9, 0.7)));
                m.RemoveTriangle(3);
                var repair = new MeshAutoRepair(Invariance.Transformed(m, s));
                Assert.True(repair.Apply());
                Assert.Equal(crossing, repair.ResultSelfIntersects);
            }
        }
    }
}
