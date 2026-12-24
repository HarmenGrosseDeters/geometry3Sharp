using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class RemoveSmallComponentsTests
    {
        static DMesh3 Box(double x, double half, bool insideOut) {
            var gen = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), half * Vector3d.One), NoSharedVertices = false };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (insideOut)
                m.ReverseOrientation();
            return m;
        }

        static DMesh3 Scene(Similarity sim, params DMesh3[] parts) {
            DMesh3 m = MeshEditor.Combine(parts);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, sim.Apply(m.GetVertex(vid)));
            return m;
        }

        static int[] Groups(DMesh3 m) => m.TriangleIndices().Select(t => m.GetTriangleGroup(t)).Distinct().OrderBy(g => g).ToArray();

        // a shell with a large hollow (group 1), a small hollow (group 2), a small solid (group 3)
        [Fact]
        public void LargeHollow_IsKept_SmallPartsOfEitherOrientationAreRemoved() {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Scene(sim, Box(0, 2, false), Box(0, 1, true), Box(1.5, 0.05, true), Box(5, 0.05, false));
                double s = sim.Scale;
                int removed = MeshEditor.RemoveSmallComponents(m, 0.1 * s * s * s, 0);
                Assert.True(removed == 2, sim.Name + ": removed " + removed);
                Assert.Equal(new[] { 0, 1 }, Groups(m));
                Assert.True(m.IsClosed());
            }
        }

        [Fact]
        public void VolumeThresholdZero_RemovesNothing() {
            DMesh3 m = Scene(Similarity.Identity, Box(0, 2, false), Box(0, 1, true));
            Assert.Equal(0, MeshEditor.RemoveSmallComponents(m, 0, 0));
            Assert.Equal(24, m.TriangleCount);
        }
    }
}
