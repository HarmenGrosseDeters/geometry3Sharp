using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// SolveGlobalOrientation asks the triangles of a component in rounds and stops as soon as the ones left cannot change the answer. The decision has to be that of asking all of them
    /// (FullSumsForTests), for every component, and the mesh the same bit for bit
    /// </summary>
    public class MeshRepairOrientationRoundsTests
    {
        static (double In, double Out) FullSums(double[] areas, sbyte[] answers)
        {
            double a = 0, b = 0;
            for (int i = 0; i < areas.Length; ++i) {
                if (answers[i] < 0) a += areas[i];
                else if (answers[i] > 0) b += areas[i];
            }
            return (a, b);
        }

        // areas and answers whose two sums are clearly different, nearly the same, the same, or decided by one small triangle
        static void Component(Random rnd, int kind, out double[] areas, out sbyte[] answers)
        {
            int n = 1 + rnd.Next(400);
            areas = new double[n];
            answers = new sbyte[n];
            double front = rnd.NextDouble(), none = rnd.Next(3) == 0 ? 0 : 0.5 * rnd.NextDouble();
            for (int i = 0; i < n; ++i) {
                areas[i] = kind % 3 == 0 ? 0.1 : kind % 3 == 1 ? rnd.NextDouble() : Math.Pow(2, 40 * rnd.NextDouble() - 20);
                if (rnd.Next(20) == 0) areas[i] = 0;
                answers[i] = areas[i] == 0 || rnd.NextDouble() < none ? (sbyte)0 : rnd.NextDouble() < front ? (sbyte)1 : (sbyte)-1;
            }
            if (kind < 3)
                return;
            // pairs of the same area with opposite answers, and then one more triangle: of any size, a rounding of the sum, or none
            for (int i = 0; i + 1 < n; i += 2) {
                areas[i + 1] = areas[i];
                answers[i] = areas[i] == 0 ? (sbyte)0 : rnd.Next(2) == 0 ? (sbyte)1 : (sbyte)-1;
                answers[i + 1] = (sbyte)-answers[i];
            }
            if (n % 2 == 1) {
                double sum = areas.Sum() + 1e-300;
                areas[n - 1] = kind < 6 ? 0 : kind < 9 ? 1e-16 * sum * rnd.NextDouble() : 1e-6 * sum * rnd.NextDouble();
                answers[n - 1] = areas[n - 1] == 0 ? (sbyte)0 : rnd.Next(2) == 0 ? (sbyte)1 : (sbyte)-1;
            }
            // (the pairs apart from each other)
            for (int i = n - 1; i > 0; --i) {
                int j = rnd.Next(i + 1);
                (areas[i], areas[j]) = (areas[j], areas[i]);
                (answers[i], answers[j]) = (answers[j], answers[i]);
            }
        }

        [Fact]
        public void TheRounds_DecideAsAllTriangles()
        {
            var rnd = new Random(1);
            int early = 0, whole = 0, reversed = 0, equal = 0;
            for (int k = 0; k < 40000; ++k) {
                Component(rnd, k % 12, out double[] areas, out sbyte[] answers);
                var full = FullSums(areas, answers);
                bool certain = new MeshRepairOrientation(new DMesh3()).SumsInRoundsForTests(areas, answers, out double a, out double b);
                if (certain) {
                    early++;
                    Assert.True((a > b) == (full.In > full.Out), "case " + k + ": " + a + " " + b + ", all " + full);
                    Assert.True(a != b);
                } else
                    whole++;
                reversed += full.In > full.Out ? 1 : 0;
                equal += full.In == full.Out ? 1 : 0;
            }
            Assert.True(early > 5000 && whole > 5000 && reversed > 5000 && equal > 1000, early + " " + whole + " " + reversed + " " + equal);
        }

        /// <summary> the lead has to be more than what is left by a margin far above the rounding of the sums </summary>
        [Fact]
        public void ALeadAtRoundingLevel_IsNotCertain()
        {
            Assert.False(MeshRepairOrientation.is_certain(1, 0, 1));
            Assert.False(MeshRepairOrientation.is_certain(1 + 1e-7, 0.25, 0.75));
            Assert.False(MeshRepairOrientation.is_certain(1, 0.5, 0.6));
            Assert.False(MeshRepairOrientation.is_certain(0, 0, 0));
            Assert.True(MeshRepairOrientation.is_certain(1 + 1e-5, 0.25, 0.75));
            // numbers without all their digits, and sums that overflow, are never decided early
            foreach (double size in new[] { 5e-324, 1e-310, 1e303 }) {
                double[] areas = Enumerable.Repeat(size, 100).ToArray();
                Assert.False(new MeshRepairOrientation(new DMesh3()).SumsInRoundsForTests(areas, Enumerable.Repeat((sbyte)1, 100).ToArray(), out _, out _));
            }
        }

        static string Triangles(DMesh3 m) => string.Join(" ", m.TriangleIndices().Select(t => t + ":" + m.GetTriangle(t)));

        static MeshRepairOrientation Oriented(DMesh3 input, bool full, out string triangles, int minTriangles = 1)
        {
            var m = new DMesh3(input);
            var o = new MeshRepairOrientation(m) { FullSumsForTests = full, MinTrianglesOfRounds = minTriangles };
            o.OrientComponents();
            o.SolveGlobalOrientation();
            triangles = Triangles(m);
            return o;
        }

        static DMesh3 Ball(Vector3d center, double radius, int n, bool inward)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            if ((Invariance.Volume(m) < 0) != inward) m.ReverseOrientation();
            return m;
        }

        // balls that hide each other, inside out or not, one closed part that crosses itself, and open pieces of both directions
        static DMesh3 Scene(int seed)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            for (int k = 0; k < 1 + seed % 4; ++k)
                MeshEditor.Append(m, Ball(new Vector3d(1.5 * rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()), 0.4 + rnd.NextDouble(), 4 + rnd.Next(6), rnd.Next(2) == 0));
            foreach (int v in m.VertexIndices())
                if (rnd.Next(6) == 0)
                    m.SetVertex(v, m.GetVertex(v) * (0.2 - 1.2 * rnd.Next(2)));
            foreach (int t in m.TriangleIndices().ToArray())
                if (rnd.Next(5) == 0)
                    m.RemoveTriangle(t);
            return m;
        }

        [Fact]
        public void Scenes_AreOrientedAsByAllTriangles_InEveryFrame()
        {
            int fewer = 0, turned = 0;
            for (int seed = 0; seed < 60; ++seed)
                foreach (Similarity sim in seed < 6 ? Similarity.All() : new[] { Similarity.ByName(Similarity.All().First().Name) }) {
                    DMesh3 m = Invariance.Transformed(Scene(seed), sim);
                    MeshRepairOrientation all = Oriented(m, true, out string expected), rounds = Oriented(m, false, out string found);
                    Assert.True(expected == found, "seed " + seed + " " + sim.Name);
                    fewer += rounds.RaysAskedFor < all.RaysAskedFor ? 1 : 0;
                    turned += expected != Triangles(m) ? 1 : 0;
                }
            Assert.True(fewer > 40 && turned > 10, fewer + " " + turned);
        }

        /// <summary> a few large triangles with most of the area decide alone, wherever they stand in the list </summary>
        [Fact]
        public void TheLargeTriangles_AreAskedFirst()
        {
            double[] areas = Enumerable.Range(0, 10000).Select(i => i % 100 == 57 ? 1000.0 : 1.0).ToArray();
            var o = new MeshRepairOrientation(new DMesh3());
            Assert.True(o.SumsInRoundsForTests(areas, Enumerable.Repeat((sbyte)1, areas.Length).ToArray(), out _, out double front));
            Assert.InRange(o.RaysAskedFor, 50, 100);
            Assert.Equal(1000.0 * o.RaysAskedFor, front);
        }

        [Fact]
        public void ALargeBall_AsksLittleMoreThanHalf_RepeatedAndSerialRunsToo()
        {
            foreach (bool inward in new[] { false, true }) {
                DMesh3 m = Ball(Vector3d.Zero, 1, 40, inward);
                Oriented(m, true, out string expected);
                Assert.Equal(inward, expected != Triangles(m));
                MeshRepairOrientation o = Oriented(m, false, out string first, 4096);
                Assert.Equal(expected, first);
                Assert.InRange(o.RaysAskedFor, m.TriangleCount / 4, 0.6 * m.TriangleCount);
                try {
                    gParallel.SerialOnThisThread = true;
                    foreach (int order in new[] { 0, -1, 12345 }) {
                        gParallel.SerialOrderOnThisThread = order;
                        Assert.Equal(o.RaysAskedFor, Oriented(m, false, out string again, 4096).RaysAskedFor);
                        Assert.Equal(expected, again);
                    }
                } finally {
                    gParallel.SerialOrderOnThisThread = 0;
                    gParallel.SerialOnThisThread = false;
                }
                // one instance used again
                var once = new DMesh3(m);
                var twice = new MeshRepairOrientation(once);
                twice.OrientComponents();
                twice.SolveGlobalOrientation();
                string solved = Triangles(once);
                var next = new MeshRepairOrientation(once);
                next.OrientComponents();
                next.SolveGlobalOrientation();
                next.SolveGlobalOrientation();
                Assert.Equal((expected, solved), (solved, Triangles(once)));
            }
        }

        /// <summary> the tree leaves such triangles out </summary>
        [Theory]
        [InlineData(double.NaN, 1)]
        [InlineData(double.PositiveInfinity, 1)]
        [InlineData(double.NaN, 2)]
        public void ACornerThatIsNotFinite_IsPassedOver(double bad, int parts)
        {
            DMesh3 m = Ball(Vector3d.Zero, 1, 12, true);
            if (parts == 2) MeshEditor.Append(m, Ball(new Vector3d(5, 0, 0), 1, 12, true));
            m.SetVertex(7, new Vector3d(bad, 0, 0));
            Oriented(m, true, out string expected);
            Oriented(m, false, out string found);
            Assert.Equal(expected, found);
            Assert.NotEqual(Triangles(m), found);
        }

        [Fact]
        public void AFilterOfTheGivenTree_IsNotUsed()
        {
            DMesh3 m = Ball(Vector3d.Zero, 1, 12, true);
            new MeshRepairOrientation(m).OrientComponents();
            var tree = new DMeshAABBTree3(m, true) { TriangleFilterF = t => false };
            var o = new MeshRepairOrientation(m, tree) { SplitLongTriangles = false };
            o.OrientComponents();
            o.SolveGlobalOrientation();
            Assert.True(Invariance.Volume(m) > 3);
        }

        /// <summary> no triangle gives evidence, so no ray is shot and a tree that the mesh has left behind does not matter </summary>
        [Fact]
        public void AnOldTree_IsNotAskedWithoutEvidence()
        {
            DMesh3 m = Ball(Vector3d.Zero, 1, 12, true);
            var tree = new DMeshAABBTree3(m, true);
            foreach (int vid in m.VertexIndices().ToArray())
                m.SetVertex(vid, new Vector3d(m.GetVertex(vid).x, 0, 0));
            string before = Triangles(m);
            var o = new MeshRepairOrientation(m, tree) { SplitLongTriangles = false, MinTrianglesOfRounds = 1 };
            o.OrientComponents();
            o.SolveGlobalOrientation();
            Assert.Equal(before, Triangles(m));
        }
    }
}
