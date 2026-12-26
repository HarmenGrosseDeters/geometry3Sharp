using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshPostRepairCleanup, a needle whose collapse is refused because it would change the volume: the triangle beside it keeps its own turn (#3930, finding F01).
    /// It was marked as refused too, so a triangle without area beside a needle stayed although a flip removes it without changing the shape.
    /// </summary>
    public class MeshPostRepairCleanupRefusedNeighbourTests
    {
        const double H = 1.0 / 8192;

        // a unit cube whose top carries a small slanted patch: three points in a row (a, b, c), the triangle a b c between them has no area,
        // the two triangles on the other side of ab and bc are needles whose collapse changes the volume by more than the limit
        static DMesh3 CubeWithFlatTriangleBetweenNeedles(bool flatFirst)
        {
            var m = new DMesh3();
            var v = new int[8];
            for (int z = 0; z < 2; ++z) {
                v[4 * z] = m.AppendVertex(new Vector3d(0, 0, z));
                v[4 * z + 1] = m.AppendVertex(new Vector3d(1, 0, z));
                v[4 * z + 2] = m.AppendVertex(new Vector3d(1, 1, z));
                v[4 * z + 3] = m.AppendVertex(new Vector3d(0, 1, z));
            }
            int a = m.AppendVertex(new Vector3d(0.5, 0.5, 1 + H)), b = m.AppendVertex(new Vector3d(0.5 + H, 0.5, 1));
            int c = m.AppendVertex(new Vector3d(0.5 + 2 * H, 0.5, 1 - H)), d = m.AppendVertex(new Vector3d(0.5 + H, 0.5 + 2 * H, 1));
            if (flatFirst)
                m.AppendTriangle(a, b, c);
            m.AppendTriangle(v[0], v[2], v[1]); m.AppendTriangle(v[0], v[3], v[2]);
            for (int i = 0; i < 4; ++i) {
                int j = (i + 1) % 4;
                m.AppendTriangle(v[i], v[j], v[j + 4]); m.AppendTriangle(v[i], v[j + 4], v[i + 4]);
            }
            m.AppendTriangle(v[4], b, a);
            m.AppendTriangle(v[4], v[5], b);
            m.AppendTriangle(v[5], c, b);
            m.AppendTriangle(v[5], v[6], c);
            m.AppendTriangle(v[6], d, c);
            m.AppendTriangle(v[6], v[7], d);
            m.AppendTriangle(v[7], a, d);
            m.AppendTriangle(v[7], v[4], a);
            m.AppendTriangle(a, c, d);
            if (!flatFirst)
                m.AppendTriangle(a, b, c);
            return m;
        }

        static int WithoutArea(DMesh3 m, double scale) => m.TriangleIndices().Count(t => m.GetTriArea(t) < 1e-12 * scale * scale);

        public static TheoryData<string, bool> Cases()
        {
            var data = new TheoryData<string, bool>();
            foreach (Similarity s in Similarity.All())
                if (s != Similarity.RotatedUtmMillimetre) {     // (the patch is smaller than the rounding there)
                    data.Add(s.Name, false);
                    data.Add(s.Name, true);
                }
            return data;
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void FlatTriangleBesideARefusedNeedle_IsFlippedAway(string similarity, bool flatFirst)
        {
            Similarity s = Similarity.ByName(similarity);
            DMesh3 m = Invariance.Transformed(CubeWithFlatTriangleBetweenNeedles(flatFirst), s);
            double before = Invariance.Volume(m);
            int triangles = m.TriangleCount;
            Assert.Equal(1, WithoutArea(m, s.Scale));

            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();

            Assert.Equal(0, WithoutArea(m, s.Scale));
            Assert.Equal(1, cleanup.FixedDegenerate);
            Assert.Equal(2, cleanup.RefusedVolumeCollapses);        // the two needles, each once
            Assert.Equal(triangles, m.TriangleCount);
            Assert.True(Math.Abs(Invariance.Volume(m) - before) < 1e-6 * Math.Abs(before));
            ResultChecks.AssertClean(m);
            if (s.IsExact) {                                        // bit for bit the unscaled result
                DMesh3 plain = CubeWithFlatTriangleBetweenNeedles(flatFirst);
                new MeshPostRepairCleanup(plain).Apply();
                Assert.True(Invariance.MappedBack(m, s).IsSameMesh(plain, true));
            }
        }

        [Fact]
        public void SecondRun_ChangesNothing()
        {
            DMesh3 m = CubeWithFlatTriangleBetweenNeedles(false);
            new MeshPostRepairCleanup(m).Apply();
            var first = new DMesh3(m);
            var again = new MeshPostRepairCleanup(m);
            again.Apply();
            Assert.Equal(0, again.FixedDegenerate);
            Assert.True(m.IsSameMesh(first, true));
        }

        // both triangles at the refused edge are needles: both stay, also the one with another short edge that could be collapsed
        [Theory]
        [InlineData(0.41, 0.00012, 0.0001, 2.28, 0.00014)]
        [InlineData(-0.3, 0.00012, 0.00015, 1.18, 0.00026)]
        [InlineData(0.59, 0.00014, 0.00009, 2.05, 0.00015)]
        public void NeedleBesideARefusedNeedle_StaysToo(double xy, double height, double distance, double angle, double distance2)
        {
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            var m = new DMesh3(box, true);
            var tip = new Vector3d(xy, xy, 1 + height);
            PokeTop(m, tip);
            PokeTop(m, new Vector3d(tip.x + distance * Math.Cos(angle), tip.y + distance * Math.Sin(angle), 1));
            PokeTop(m, tip + distance2 * new Vector3d(Math.Cos(angle + 0.4), Math.Sin(angle + 0.4), 0));
            Assert.Equal(18, m.TriangleCount);
            ResultChecks.AssertClean(m);

            var cleanup = new MeshPostRepairCleanup(m);
            cleanup.Apply();
            Assert.Equal(2, cleanup.RefusedVolumeCollapses);
            Assert.Equal(16, m.TriangleCount);
            ResultChecks.AssertClean(m);
        }

        // splits the nearest triangle of the top of the box into three at p
        static void PokeTop(DMesh3 m, Vector3d p)
        {
            int nearest = m.TriangleIndices().Where(t => m.GetTriNormal(t).z > 0.9).OrderBy(t => {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                return new DistPoint3Triangle3(p, new Triangle3d(a, b, c)).GetSquared();
            }).First();
            Assert.Equal(MeshResult.Ok, m.PokeTriangle(nearest, out DMesh3.PokeTriangleInfo poke));
            m.SetVertex(poke.new_vid, p);
        }
    }
}
