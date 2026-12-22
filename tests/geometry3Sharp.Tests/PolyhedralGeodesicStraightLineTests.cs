using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a reported distance is never below the straight line to its source (#3320: below the edge length next to the source) </summary>
    public class PolyhedralGeodesicStraightLineTests
    {
        static (DMesh3 mesh, int src) FuzzerMesh()
        {
            var chain = PipelineChain.Parse("sphere 9 28 | NearDegenerateSolidBoolean 552208 | NearDegenerateSolidBoolean 797149 | NearDegenerateExactBoolean 60207 | Geodesic 805178");
            DMesh3 m = PipelineFuzzer.BuildInput(chain);
            foreach (PipelineStepSpec spec in chain.Steps.Take(chain.Steps.Count - 1)) m = PipelineFuzzer.FindStep(spec.Name).Run(new DMesh3(m), new Random(spec.Seed)).Mesh;
            int[] ids = m.VertexIndices().ToArray();
            return (m, ids[new Random(chain.Steps[chain.Steps.Count - 1].Seed).Next(ids.Length)]);
        }

        [Fact]
        public void TinySliverMesh_NoDistanceBelowTheStraightLine()
        {
            var (m, src) = FuzzerMesh();
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            foreach (int v in m.VertexIndices()) Assert.True(double.IsNaN(g.Distance[v]) || g.Distance[v] >= (m.GetVertex(v) - m.GetVertex(src)).Length - 1e-12 * m.CachedBounds.MaxDim, $"vertex {v}: {g.Distance[v]:R}");
            double[] first = (double[])g.Distance.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            Assert.Equal(first, g.Distance);
        }

        // the mesh moved so that the source is at the origin, and a second source on an edge at vertex 11 between the window's value and the
        // straight line to the first source: the floor is the line to the nearest source, not to the one the value came from
        [Theory]
        [InlineData(21)]
        [InlineData(33)]
        [InlineData(14)]
        public void TwoSources_TheFloorIsTheNearestSourcesLine(int other)
        {
            var (m, src) = FuzzerMesh();
            Vector3d o = m.GetVertex(src);
            foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) - o);
            double len = (m.GetVertex(other) - m.GetVertex(11)).Length;
            Assert.True(len > 1.4693222e-10);
            int e = m.FindEdge(11, other);
            Assert.Equal(MeshResult.Ok, m.SplitEdge(e, out DMesh3.EdgeSplitInfo info));
            Vector3d p11 = m.GetVertex(11);
            m.SetVertex(info.vNew, p11 + (1.4693222e-10 / len) * (m.GetVertex(other) - p11));
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src, info.vNew }));
            Assert.True(g.Distance[11] <= (m.GetVertex(info.vNew) - p11).Length * (1 + 1e-9), $"{g.Distance[11]:R}");
        }

        // the straight line to vertex 11 is beyond MaxDistance while the window's value is not: no distance
        [Fact]
        public void LineBeyondMaxDistance_NoDistance()
        {
            var (m, src) = FuzzerMesh();
            double line = (m.GetVertex(11) - m.GetVertex(src)).Length;
            var g = new PolyhedralGeodesicDistance(m) { MaxDistance = line * (1 - 5e-7) };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            Assert.True(double.IsNaN(g.Distance[11]), $"{g.Distance[11]:R}");
            Assert.Equal(-1, g.NearestSource[11]);
        }

        [Fact]
        public void WindowLimit_KeptValuesAreNotBelowTheLine()
        {
            var (m, src) = FuzzerMesh();
            int kept11 = 0;
            for (long budget = 1; budget < 380; ++budget) {
                var g = new PolyhedralGeodesicDistance(m) { MaxWindows = budget };
                if (g.Compute(new[] { src }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                if (!double.IsNaN(g.Distance[11])) ++kept11;
                foreach (int v in m.VertexIndices()) Assert.True(double.IsNaN(g.Distance[v]) || g.Distance[v] >= (m.GetVertex(v) - m.GetVertex(src)).Length - 1e-12 * m.CachedBounds.MaxDim, $"budget {budget}, vertex {v}: {g.Distance[v]:R}");
            }
            Assert.True(kept11 > 0, "vertex 11 is never kept: the test does not reach the floor at WindowLimit");
        }

        // a face point next to vertex 11 is answered like the vertex
        [Fact]
        public void FacePoint_IsNotBelowTheLine()
        {
            var (m, src) = FuzzerMesh();
            var g = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            int t = m.VtxTrianglesItr(11).First();
            Index3i tri = m.GetTriangle(t);
            var bary = new Vector3d(tri.a == 11 ? 1 - 2e-12 : 1e-12, tri.b == 11 ? 1 - 2e-12 : 1e-12, tri.c == 11 ? 1 - 2e-12 : 1e-12);
            PolyhedralGeodesicPath p = g.TracePath(t, bary);
            Vector3d q = bary.x * m.GetVertex(tri.a) + bary.y * m.GetVertex(tri.b) + bary.z * m.GetVertex(tri.c);
            Assert.True(p.Distance >= (q - m.GetVertex(src)).Length - 1e-12 * m.CachedBounds.MaxDim, $"{p.Distance:R}");
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void StraightLineFloor_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            var (m, src) = FuzzerMesh();
            DMesh3 mb = Invariance.Transformed(m, s);
            var a = new PolyhedralGeodesicDistance(m);
            var b = new PolyhedralGeodesicDistance(mb);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { src }));
            PolyhedralGeodesicStatus st = b.Compute(new[] { src });
            // (a translation far out rounds vertices together: the other frames only keep the floor where they answer)
            if (st == PolyhedralGeodesicStatus.Ok)
                foreach (int v in mb.VertexIndices()) Assert.True(double.IsNaN(b.Distance[v]) || b.Distance[v] >= (mb.GetVertex(v) - mb.GetVertex(src)).Length - 1e-12 * mb.CachedBounds.MaxDim);
            if (s.IsExact) foreach (int v in m.VertexIndices()) Assert.Equal(a.Distance[v] * s.Scale, b.Distance[v]);
        }
    }
}
