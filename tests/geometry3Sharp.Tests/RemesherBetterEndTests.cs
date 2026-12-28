using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The ordinary collapse of the Remesher (KeepNarrowGaps, the default): either end of a short edge may go (#2229), and neither a collapse nor a flip folds a
    /// triangle over its neighbours.
    /// </summary>
    public class RemesherBetterEndTests
    {
        // a sphere whose surface leans over at some places, up to small overhanging folds (push 2), without crossings
        static DMesh3 Leaning(int edgeVertices, int seed, int places, double size, double push)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { EdgeVertices = edgeVertices, Radius = 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            m = new DMesh3(m, true);
            var r = new Random(seed);
            var centers = new List<Vector3d>();
            for (int i = 0; i < places; ++i)
                centers.Add(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized);
            foreach (int v in m.VertexIndices().ToArray()) {
                Vector3d p = m.GetVertex(v);
                foreach (Vector3d q in centers) {
                    double d = p.Distance(q) / size;
                    if (d >= 1)
                        continue;
                    Vector3d side = q.Cross(Math.Abs(q.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY).Normalized;
                    double w = push * size * (1 - d * d) * (1 - d * d);
                    m.SetVertex(v, p * (1 + w) + side * (1.6 * w));
                }
            }
            return m;
        }

        static double Length(DMesh3 m, int eid) { Index2i ev = m.GetEdgeV(eid); return m.GetVertex(ev.a).Distance(m.GetVertex(ev.b)); }

        static DMesh3 Remeshed(DMesh3 input, double edge)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m);
            r.SetTargetEdgeLength(edge);
            for (int k = 0; k < 4; ++k)
                r.BasicRemeshPass();
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            return m;
        }

        // with one fixed end to stay, 6 % of the edges stay too short (measured), and with the better one 2 %
        [Fact]
        public void ShortEdgesGo()
        {
            DMesh3 input = Leaning(48, 0, 0, 1, 0);
            double edge = 3 * input.EdgeIndices().Average(e => Length(input, e));
            DMesh3 m = Remeshed(input, edge);
            double shortShare = m.EdgeIndices().Count(e => Length(m, e) < 0.6 * edge) / (double)m.EdgeCount;
            Assert.True(shortShare < 0.035, $"{shortShare:P1} short edges");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // without the check of the neighbours, 4 pairs of triangles cross here
        [Fact]
        public void SmallFoldsDoNotCross()
        {
            DMesh3 input = Leaning(48, 1, 40, 0.09, 2);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(input));
            DMesh3 m = Remeshed(input, 3 * input.EdgeIndices().Average(e => Length(input, e)));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // Where the input crosses itself, a collapse may remove the crossing: 79 pairs are left of 342. When the check refused every triangle that crosses, 162 were
        [Fact]
        public void CrossingsOfTheInputCanGo()
        {
            int before = 0, after = 0;
            foreach (double push in new[] { 2.6, 3.2, 4 }) {
                DMesh3 input = Leaning(48, 1, 40, 0.14, push);
                before += MeshRepairMetrics.SelfIntersections(input);
                after += MeshRepairMetrics.SelfIntersections(Remeshed(input, 4 * input.EdgeIndices().Average(e => Length(input, e))));
            }
            Assert.True(before > 300 && after < 110, $"{before} pairs before, {after} after");
        }

        static bool Has(Index3i t, int v) => t.a == v || t.b == v || t.c == v;
        static int Shared(Index3i a, Index3i b) => (Has(b, a.a) ? 1 : 0) + (Has(b, a.b) ? 1 : 0) + (Has(b, a.c) ? 1 : 0);

        // the check says what the operation does: crossings of a new triangle with one that has a single corner in common, found with the exact test of the whole mesh
        [Theory]
        [InlineData(1)]
        [InlineData(1024)]
        public void TheCheckAgreesWithTheResult(double scale)
        {
            int refused = 0, refusedFlips = 0, done = 0;
            for (int seed = 0; seed < 3; ++seed) {
                DMesh3 m = Leaning(9, seed, 8, 0.4, 1.4);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) * scale);
                var r = new Remesher(new DMesh3(m));
                foreach (int eid in m.EdgeIndices()) {
                    Index2i ev = m.GetEdgeV(eid), et = m.GetEdgeT(eid), ov = m.GetEdgeOpposingV(eid);
                    bool nearFold = m.VtxVerticesItr(ev.a).Append(ev.a).Any(r.folds_back);
                    if (nearFold == false && eid % 9 != seed)
                        continue;
                    foreach (bool flip in new[] { false, true }) {
                        var c = new DMesh3(m);
                        Vector3d p = m.GetVertex(ev.b);
                        // (away from folds the check does not look: there the limits on the turn of a triangle, which come before it, are enough)
                        bool looks = flip ? r.folds_back(ev.a) || r.folds_back(ev.b) || r.folds_back(ov.a) || r.folds_back(ov.b) : m.VtxVerticesItr(ev.a).Any(r.folds_back);
                        if (looks == false && (flip ? r.flip_turns_triangle(ev.a, ev.b, ov.a, ov.b) : r.collapse_turns_triangle(ev.a, ev.b, ref p)))
                            continue;
                        bool folds = flip ? r.flip_folds_over_neighbours(ev.a, ev.b, ov.a, ov.b, et.a, et.b) : r.collapse_folds_over_neighbours(ev.a, ev.b, ref p);
                        if ((flip ? c.FlipEdge(eid, out _) : c.CollapseEdge(ev.b, ev.a, out _)) != MeshResult.Ok)
                            continue;
                        var changed = new HashSet<int>(c.TriangleIndices().Where(t => c.GetTriangle(t) != m.GetTriangle(t) || t == et.a || t == et.b));
                        bool crosses = MeshRepairMetrics.SelfIntersectionPairs(c).Any(x =>
                            (changed.Contains(x.a) || changed.Contains(x.b)) && Shared(c.GetTriangle(x.a), c.GetTriangle(x.b)) == 1);
                        Assert.True(folds == crosses, $"seed {seed} edge {eid} flip {flip}: {folds}, but {crosses}");
                        done++;
                        if (folds && flip) refusedFlips++; else if (folds) refused++;
                    }
                }
            }
            Assert.True(refused > 5 && refusedFlips > 5 && done > 500, $"{refused} collapses and {refusedFlips} flips of {done}");
        }
    }
}
