using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3789: all six hole fillers reported success with triangles below the degenerate area of NotCleanReason on a narrow slit, though
    // the other diagonal of the slit gives a clean fill
    public class HoleFillDegenerateSlitTests
    {
        public static IEnumerable<object[]> Fillers()
        {
            foreach (string f in new[] { "minimal", "liepa", "smoothed", "smoothed_rf", "biharmonic", "auto" })
                yield return new object[] { f };
        }

        // a box of side 150 whose top face has a slit of four vertices: the diagonal h0-h2 (1e-5 long) gives a triangle of area
        // 1e-8, below the limit 6.75e-8, the diagonal h1-h3 two of area 2.55e-7. width: distance of h0 and h2 (the limit follows
        // the axis-aligned bounds, so it is up to 3 times larger in a rotated frame: still between the two)
        static DMesh3 BoxWithSlit(double width = 1e-5, double x = 50)
        {
            const double S = 150;
            var m = new DMesh3(false);
            foreach (var p in new[] {
                new Vector3d(0, 0, 0), new Vector3d(S, 0, 0), new Vector3d(S, S, 0), new Vector3d(0, S, 0),
                new Vector3d(0, 0, S), new Vector3d(S, 0, S), new Vector3d(S, S, S), new Vector3d(0, S, S),
                new Vector3d(x, 50, S), new Vector3d(x + width / 2, 49.998, S), new Vector3d(x + width, 50, S), new Vector3d(x + width / 2, 50.1, S) })
                m.AppendVertex(p);
            int h0 = 8, h1 = 9, h2 = 10, h3 = 11;
            foreach (var t in new[] {
                new Index3i(0, 2, 1), new Index3i(0, 3, 2), new Index3i(0, 1, 5), new Index3i(0, 5, 4), new Index3i(1, 2, 6), new Index3i(1, 6, 5),
                new Index3i(2, 3, 7), new Index3i(2, 7, 6), new Index3i(3, 0, 4), new Index3i(3, 4, 7),
                new Index3i(4, h1, h0), new Index3i(4, h0, h3), new Index3i(4, h3, 7), new Index3i(4, 5, h1),
                new Index3i(5, h2, h1), new Index3i(5, 6, h2), new Index3i(6, h3, h2), new Index3i(6, 7, h3) })
                Assert.True(m.AppendTriangle(t) >= 0);
            return m;
        }

        static double MeanEdge(DMesh3 m, EdgeLoop l) =>
            Enumerable.Range(0, l.VertexCount).Average(i => m.GetVertex(l.Vertices[i]).Distance(m.GetVertex(l.Vertices[(i + 1) % l.VertexCount])));

        static bool Fill(string filler, DMesh3 m) => Fill(filler, m, Assert.Single(new MeshBoundaryLoops(m).Loops));

        static bool Fill(string filler, DMesh3 m, EdgeLoop l)
        {
            switch (filler) {
                case "minimal": return new MinimalHoleFill(m, l).Apply();
                case "liepa": return new LiepaHoleFill(m, l).Apply();
                case "smoothed": return new SmoothedHoleFill(m, l) { TargetEdgeLength = MeanEdge(m, l) }.Apply();
                case "smoothed_rf": return new SmoothedHoleFill(m, l) { TargetEdgeLength = MeanEdge(m, l), ConstrainToHoleInterior = true, RefineAndFair = true }.Apply();
                case "biharmonic": return new BiharmonicHoleFill(m, l).Apply();
                default: return new AutoHoleFill(m, l) { TargetEdgeLength = MeanEdge(m, l) }.Apply();
            }
        }

        [Theory]
        [MemberData(nameof(Fillers))]
        public void SlitIsFilledCleanly(string filler)
        {
            DMesh3 m = BoxWithSlit();
            Assert.True(Fill(filler, m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Theory]
        [MemberData(nameof(Fillers))]
        public void SlitWithoutACleanTriangulationIsRefused(string filler)
        {
            // every triangle of the four vertices has an area below the limit
            DMesh3 m = BoxWithSlit(4e-9);
            Assert.False(Fill(filler, m));
            Assert.Equal(18, m.TriangleCount);
            Assert.Equal(12, m.VertexCount);
        }

        // a mesh that has a triangle below the limit already (a tiny part beside the box) is filled as before: the refusal would
        // leave the hole open and the mesh no cleaner
        [Theory]
        [InlineData("minimal", 4e-9)] [InlineData("liepa", 4e-9)] [InlineData("biharmonic", 4e-9)] [InlineData("auto", 4e-9)]
        [InlineData("minimal", 1e-5)] [InlineData("liepa", 1e-5)] [InlineData("biharmonic", 1e-5)] [InlineData("auto", 1e-5)]
        [InlineData("smoothed", 1e-5)] [InlineData("smoothed_rf", 1e-5)]     // (narrower, their remeshing of the surroundings takes minutes)
        public void MeshWithSuchATriangleAlready_IsFilledAsBefore(string filler, double width)
        {
            DMesh3 m = BoxWithSlit(width);
            int a = m.AppendVertex(new Vector3d(200, 0, 0)), b = m.AppendVertex(new Vector3d(200.0001, 0, 0)), c = m.AppendVertex(new Vector3d(200, 0.0001, 0));
            m.AppendTriangle(a, b, c);
            EdgeLoop slit = new MeshBoundaryLoops(m).Loops.Single(l => l.VertexCount == 4);
            Assert.True(Fill(filler, m, slit));
            Assert.All(slit.Vertices, v => Assert.False(m.VtxEdgesItr(v).Any(e => m.IsBoundaryEdge(e))));
            // the short diagonal as before: its triangle is below the limit
            var box = MeshRepairMetrics.TriangleBounds(m);
            Assert.Contains(m.TriangleIndices(), t => t > 14 && m.GetTriArea(t) < 1e-12 * box.DiagonalLength * box.DiagonalLength);
        }

        public static IEnumerable<object[]> FillersAndFrames() =>
            from f in Fillers() from s in Similarity.Names() select new[] { f[0], s[0] };

        [Theory]
        [MemberData(nameof(FillersAndFrames))]
        public void Invariance_SlitIsFilledCleanlyInEveryFrame(string filler, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m0 = BoxWithSlit(), m = Invariance.Transformed(m0, s);
            Assert.True(Fill(filler, m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            if (s.IsExact) {
                Assert.True(Fill(filler, m0));
                Assert.Equal(m0.TriangleIndices().Select(t => m0.GetTriangle(t)), m.TriangleIndices().Select(t => m.GetTriangle(t)));
                foreach (int v in m0.VertexIndices())
                    Assert.Equal(s.Apply(m0.GetVertex(v)), m.GetVertex(v));
            }
        }

        // beyond extents of 2^100 the degenerate area is computed on scaled differences
        [Theory]
        [InlineData("minimal", -200)] [InlineData("minimal", 200)] [InlineData("liepa", -200)] [InlineData("liepa", 200)]
        public void SlitIsFilledCleanlyAtExtremeScales(string filler, int exponent)
        {
            double scale = System.Math.Pow(2, exponent);
            var s = new Similarity("2^" + exponent, scale, Matrix3d.Identity, Vector3d.Zero);
            DMesh3 m0 = BoxWithSlit(), m = Invariance.Transformed(m0, s);
            Assert.True(Fill(filler, m0));
            Assert.True(Fill(filler, m));
            Assert.Equal(m0.TriangleIndices().Select(t => m0.GetTriangle(t)), m.TriangleIndices().Select(t => m.GetTriangle(t)));
        }
    }
}
