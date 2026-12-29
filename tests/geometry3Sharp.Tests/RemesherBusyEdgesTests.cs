using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.SkipIdleEdges: the sweeps visit only the edges they can change, with the result of visiting all </summary>
    public class RemesherBusyEdgesTests
    {
        static DMesh3 Bumpy(int seed, bool open)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = 14, Radius = 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            m = new DMesh3(m, true);
            var r = new Random(seed);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, m.GetVertex(v) * (1 + 0.05 * r.NextDouble()) + 0.02 * new Vector3d(r.NextDouble(), r.NextDouble(), r.NextDouble()));
            if (open)
                foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > 0.75).ToArray())
                    m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        // (the sets of rules a caller can choose, each with the tests an edge goes through first)
        static readonly Dictionary<string, Action<Remesher, DMesh3>> Settings = new Dictionary<string, Action<Remesher, DMesh3>> {
            ["defaults"] = (r, m) => { },
            ["no quality limit"] = (r, m) => { r.MinTriangleQuality = 0; r.PreventNormalFlips = false; r.KeepNarrowGaps = false; },
            ["features and projection"] = (r, m) => { r.SetProjectionTarget(MeshProjectionTarget.Auto(m)); MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 20); },
            ["guarded"] = (r, m) => { r.PreventSelfIntersections = true; },
            ["band"] = (r, m) => { r.MaxDeviation = 0.02; },
            ["edge length field"] = (r, m) => { r.TargetEdgeLengthF = p => 0.08 + 0.05 * Math.Abs(p.x); },
            ["no flips"] = (r, m) => { r.EnableFlips = false; },
            ["no collapses"] = (r, m) => { r.EnableCollapses = false; },
            ["no splits"] = (r, m) => { r.EnableSplits = false; },
            ["one core"] = (r, m) => { r.EnableParallelSmooth = false; r.EnableParallelProjection = false; },
            ["one sweep"] = (r, m) => { r.SeparateSweeps = false; },
        };
        public static IEnumerable<object[]> Names() { return Settings.Keys.Select(k => new object[] { k }); }

        [Theory]
        [MemberData(nameof(Names))]
        public void SameResultAsVisitingAll(string settings)
        {
            for (int k = 0; k < 6; ++k) {
                DMesh3 input = Bumpy(k, k % 2 == 1);
                double edge = new[] { 0.06, 0.12, 0.3 }[k % 3];
                var meshes = new DMesh3[2];
                var remeshers = new Remesher[2];
                for (int i = 0; i < 2; ++i) {
                    meshes[i] = new DMesh3(input);
                    remeshers[i] = new Remesher(meshes[i]) { SkipIdleEdges = i == 0 };
                    remeshers[i].SetTargetEdgeLength(edge);
                    Settings[settings](remeshers[i], new DMesh3(input));
                }
                for (int pass = 0; pass < 5; ++pass) {
                    foreach (Remesher r in remeshers)
                        r.BasicRemeshPass();
                    Assert.Equal("", Invariance.Difference(meshes[1], meshes[0]));
                    Assert.Equal(remeshers[1].ModifiedEdgesLastPass, remeshers[0].ModifiedEdgesLastPass);
                    Assert.Equal(remeshers[1].SelfIntersectionsRejected, remeshers[0].SelfIntersectionsRejected);
                    Assert.Equal(remeshers[1].DeviationRejected, remeshers[0].DeviationRejected);
                }
            }
        }

        [Fact]
        public void SameRegionAsVisitingAll()
        {
            for (int k = 0; k < 6; ++k) {
                var meshes = new DMesh3[2];
                int visited = 0;
                for (int i = 0; i < 2; ++i) {
                    DMesh3 m = meshes[i] = Bumpy(k, k % 2 == 1);
                    var r = new RegionRemesher(m, m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 0).ToArray()) { SeparateSweeps = true, SkipIdleEdges = i == 0 };
                    r.SetTargetEdgeLength(new[] { 0.06, 0.12, 0.3 }[k % 3]);
                    for (int pass = 0; pass < 5; ++pass)
                        r.BasicRemeshPass();
                    Assert.True(i == 0 || r.EdgesVisitedLastPass > visited);
                    visited = r.EdgesVisitedLastPass;
                    r.BackPropropagate();
                }
                Assert.Equal("", Invariance.Difference(meshes[1], meshes[0]));
            }
        }

        // an icosahedron with a point on the middle of an edge, in one of the triangles there: that triangle has no area. The flip that removes it leaves the
        // numbers of edges at the vertices as far from 6 as they were, so the degenerate triangle is the only reason to look at the edge
        [Fact]
        public void ADegenerateTriangleIsFlippedAway()
        {
            const double g = 1.618033988749895;
            var input = new DMesh3();
            foreach (int s in new[] { 1, -1 }) foreach (int q in new[] { 1, -1 }) {
                input.AppendVertex(new Vector3d(0, s, q * g)); input.AppendVertex(new Vector3d(s, q * g, 0)); input.AppendVertex(new Vector3d(q * g, 0, s));
            }
            bool near(int x, int y) => Math.Abs(input.GetVertex(x).Distance(input.GetVertex(y)) - 2) < 1e-9;
            for (int x = 0; x < 12; ++x) for (int y = x + 1; y < 12; ++y) for (int z = y + 1; z < 12; ++z)
                if (near(x, y) && near(y, z) && near(x, z)) {
                    Vector3d p = input.GetVertex(x), n = (input.GetVertex(y) - p).Cross(input.GetVertex(z) - p);
                    if (n.Dot(p) > 0) input.AppendTriangle(x, y, z); else input.AppendTriangle(x, z, y);
                }
            Assert.True(input.TriangleCount == 20 && input.IsClosed());
            Assert.Equal(MeshResult.Ok, input.PokeTriangle(0, new Vector3d(0.5, 0.5, 0), out DMesh3.PokeTriangleInfo _));

            var meshes = new DMesh3[2];
            for (int i = 0; i < 2; ++i) {
                meshes[i] = new DMesh3(input);
                var r = new Remesher(meshes[i]) { SkipIdleEdges = i == 0, MinTriangleQuality = 0, EnableCollapses = false, EnableSplits = false, EnableSmoothing = false, PreventNormalFlips = false, KeepNarrowGaps = false };
                r.SetTargetEdgeLength(2);
                r.BasicRemeshPass();
                Assert.True(meshes[i].TriangleIndices().Min(t => meshes[i].GetTriArea(t)) > 0.1);
            }
            Assert.Equal("", Invariance.Difference(meshes[1], meshes[0]));
        }

        // three sweeps over all edges visit each three times; near the end few edges are left to do
        [Fact]
        public void FewEdgesAreVisited()
        {
            DMesh3 m = Bumpy(1, false);
            var r = new Remesher(m);
            r.SetTargetEdgeLength(0.1);
            for (int pass = 0; pass < 8; ++pass)
                r.BasicRemeshPass();
            Assert.True(r.EdgesVisitedLastPass > 0 && r.EdgesVisitedLastPass < 0.6 * m.EdgeCount, $"{r.EdgesVisitedLastPass} visits for {m.EdgeCount} edges");
        }

        sealed class Counting : Remesher
        {
            public Counting(DMesh3 m) : base(m) { }
            public int Asked;
            protected override ProcessResult ProcessEdge(int edgeID) { ++Asked; return base.ProcessEdge(edgeID); }
        }

        // an override of ProcessEdge may do something at any edge
        [Fact]
        public void ASubclassSeesEveryEdge()
        {
            DMesh3 m = Bumpy(1, false);
            var r = new Counting(m);
            r.SetTargetEdgeLength(m.EdgeIndices().Average(e => { Index2i ev = m.GetEdgeV(e); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }));
            r.BasicRemeshPass();
            Assert.True(r.Asked > 2.5 * m.EdgeCount, $"{r.Asked} of {m.EdgeCount}");
        }
    }
}
