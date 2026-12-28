using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4050: long thin triangles in all directions have boxes that cover most of each other; the search for crossing triangles gives
    // each of them several boxes and finds the same pairs
    public class SplitBoxPairsTests : IDisposable
    {
        public void Dispose()
        {
            SplitBoxPairs.DisableOnThisThread = false;
            gParallel.SerialOnThisThread = false;
        }

        // triangles of length 2 and height 0.002 in random directions; some cross
        static DMesh3 Needles(int count, int seed)
        {
            var m = new DMesh3();
            var random = new Random(seed);
            Func<Vector3d> next = () => new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            for (int i = 0; i < count; ++i) {
                Vector3d d = next().Normalized, o = next();
                Vector3d w = d.Cross(next()).Normalized * 0.002;
                m.AppendTriangle(m.AppendVertex(o - d), m.AppendVertex(o + d), m.AppendVertex(o + w));
            }
            return m;
        }

        static (List<Index2i> split, List<Index2i> whole) Both(DMesh3 m)
        {
            long before = SplitBoxPairs.Activations;
            List<Index2i> split = MeshRepairMetrics.SelfIntersectionPairs(m);
            Assert.True(SplitBoxPairs.Activations > before, "the slabs were not used");
            SplitBoxPairs.DisableOnThisThread = true;
            List<Index2i> whole = MeshRepairMetrics.SelfIntersectionPairs(m);
            SplitBoxPairs.DisableOnThisThread = false;
            return (split, whole);
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void ThePairs_AreThoseOfTheWholeBoxes(string frame)
        {
            DMesh3 m = Invariance.Transformed(Needles(2500, 3), Similarity.ByName(frame));
            (List<Index2i> split, List<Index2i> whole) = Both(m);
            Assert.True(whole.Count > 20, $"{whole.Count} pairs");
            Assert.Equal(whole, split);
            Assert.Equal(whole.Count, MeshRepairMetrics.SelfIntersections(m));
            Assert.InRange(MeshRepairMetrics.SelfIntersectionsAtMost(m, 7), 8, whole.Count);
            gParallel.SerialOnThisThread = true;
            Assert.Equal(split, MeshRepairMetrics.SelfIntersectionPairs(m));
        }

        // two needles that meet only near a far end of both, among needles that meet nothing: only the outermost slabs hold the crossing
        [Theory]
        [InlineData(1.0)]
        [InlineData(-1.0)]
        public void ACrossingAtTheEnds_IsFound(double side)
        {
            DMesh3 m = Needles(2500, 4);
            var far = new Vector3d(10, 10, 10);
            Vector3d meet = far + side * new Vector3d(0.999, 0.999, 0.999);
            var a = new Vector3d(1, 1, 1); var b = new Vector3d(-1, 1, 1);
            Vector3d sa = side * a, sb = side * new Vector3d(1, -1, 1);
            int first = m.AppendTriangle(m.AppendVertex(far - side * a), m.AppendVertex(meet + 0.001 * sa), m.AppendVertex(far + new Vector3d(0.002, -0.002, 0)));
            int second = m.AppendTriangle(m.AppendVertex(meet - 2 * sb), m.AppendVertex(meet + 0.001 * sb), m.AppendVertex(meet - 2 * sb + new Vector3d(0, 0.002, 0.004)));
            (List<Index2i> split, List<Index2i> whole) = Both(m);
            Assert.Contains(new Index2i(first, second), whole);
            Assert.Equal(whole, split);
        }

        [Fact]
        public void ShortTriangles_KeepTheWholeBoxes()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 40, Radius = 1, NoSharedVertices = false }.Generate().MakeDMesh();
            long before = SplitBoxPairs.Activations;
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.Equal(before, SplitBoxPairs.Activations);
        }
    }
}
