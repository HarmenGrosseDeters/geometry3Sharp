using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> #4400: the points in the parts of an input are judged by the fast winding number, and by the exact one where the error of that could decide: the same answer as the exact one alone, which took 70 s for 1,000 boxes </summary>
    public class MeshRobustRepairPartSamplesSolidTests
    {
        static DMesh3 Boxes(int count, Random rnd)
        {
            var m = new DMesh3();
            DMesh3 box = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.6, 0.4)), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
            for (int i = 0; i < count; ++i)
                foreach (int t in box.TriangleIndices()) {
                    var id = new int[3];
                    for (int j = 0; j < 3; ++j)
                        id[j] = m.AppendVertex(4.0 * new Vector3d(i % 10, i / 10 % 10, i / 100) + box.GetTriVertex(t, j) + 1e-5 * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1));
                    m.AppendTriangle(id[0], id[1], id[2]);
                }
            return m;
        }

        // a ball without the triangles above a height
        static DMesh3 Bowl(double top)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh();
            MeshEditor.RemoveTriangles(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > top).ToList());
            return m;
        }

        [Theory]
        [InlineData(0.0)]
        [InlineData(0.3)]
        [InlineData(0.8)]
        [InlineData(2.0)]
        public void TheAnswerIsThatOfTheExactNumber(double top)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Bowl(top), s);
                var tree = new DMeshAABBTree3(m, true);
                SolidBooleanPipeline.ResultCheck.WindingNumber winding = MeshRobustRepairPartSamples.winding_of(new DMeshAABBTree3(m, true));
                var rnd = new Random(1);
                int near = 0, differ = 0;
                for (int i = 0; i < 1000; ++i) {
                    // (half of the points where the surface ends: there the number passes 1/2)
                    Vector3d p = i % 2 == 0 ? new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5) * 2.4
                        : new Vector3d(1.6 * rnd.NextDouble() - 0.8, 1.6 * rnd.NextDouble() - 0.8, Math.Min(top, 1) + 0.02 * (rnd.NextDouble() - 0.5));
                    p = s.Apply(p);
                    double exact = Math.Abs(tree.WindingNumber(p)), fast = Math.Abs(tree.FastWindingNumber(p));
                    Assert.Equal(exact > 0.5, MeshRobustRepairPartSamples.is_solid(winding, p));
                    Assert.InRange(fast - exact, -0.2, 0.2);
                    if (Math.Abs(exact - 0.5) < 0.05) near++;
                    if (exact > 0.5 != fast > 0.5) differ++;
                }
                // (the open half ball has points that the fast number alone would judge the other way)
                Assert.True(top != 0 || (near > 50 && differ > 0), s.Name + " " + near + " " + differ);
            }
        }

        // the errors of the fast number add up where copies of a body lie on each other: with a fixed distance from 1/2 instead of the bound, the answer was wrong there
        [Theory]
        [InlineData(5)]
        [InlineData(40)]
        [InlineData(60)]
        public void ManyCopies_OnEachOther(int copies)
        {
            DMesh3 open = Bowl(0.3), m = new DMesh3();
            for (int i = 0; i < copies; ++i)
                MeshEditor.Append(m, open);
            var tree = new DMeshAABBTree3(m, true);
            SolidBooleanPipeline.ResultCheck.WindingNumber winding = MeshRobustRepairPartSamples.winding_of(new DMeshAABBTree3(m, true));
            var rnd = new Random(1);
            double off = 0;
            for (int i = 0; i < 3000; ++i) {
                // (above the opening, where the numbers of the copies add up to about 1/2)
                Vector3d p = new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 0.3 + 6 * rnd.NextDouble());
                double exact = Math.Abs(tree.WindingNumber(p));
                off = Math.Max(off, Math.Abs(exact - Math.Abs(tree.FastWindingNumber(p))));
                Assert.Equal(exact > 0.5, MeshRobustRepairPartSamples.is_solid(winding, p));
            }
            Assert.True(copies < 40 || off > 0.4, off.ToString());
        }

        [Fact]
        public void ManySmallParts_HaveTheirPoints()
        {
            DMesh3 m = Boxes(300, new Random(1));
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(m);
            Assert.Equal(300, samples.Count.Count(n => n > 0));
            Assert.True(samples.Count.Sum() > 100 * 300);
            Assert.Equal(samples.Count, samples.Kept(m));
            // (without the last box)
            int[] kept = samples.Kept(Boxes(299, new Random(1)));
            Assert.Equal(samples.Count.Take(299), kept.Take(299));
            Assert.Equal(0, kept[299]);
        }
    }
}
