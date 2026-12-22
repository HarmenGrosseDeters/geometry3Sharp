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

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void StraightLineFloor_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            if (!s.IsExact) return;
            var (m, src) = FuzzerMesh();
            var a = new PolyhedralGeodesicDistance(m);
            var b = new PolyhedralGeodesicDistance(Invariance.Transformed(m, s));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, a.Compute(new[] { src }));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, b.Compute(new[] { src }));
            foreach (int v in m.VertexIndices()) Assert.Equal(a.Distance[v] * s.Scale, b.Distance[v]);
        }
    }
}
