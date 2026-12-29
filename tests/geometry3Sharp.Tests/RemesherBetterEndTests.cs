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

        static DMesh3 Box() => new GridBox3Generator { Box = Box3d.UnitZeroCentered, EdgeVertices = 12, NoSharedVertices = false }.Generate().MakeDMesh();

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

        // a plate thinner than the asked edges: the short edges of the rim went one by one onto each other, and with them the corners (4 to 13 % of the area)
        [Theory]
        [InlineData(0.6, 2.5)]
        [InlineData(0.6, 3.5)]
        [InlineData(1, 3.5)]
        [InlineData(1, 5)]
        [InlineData(1.4, 5)]
        public void AThinPlateKeepsItsCorners(double height, double edge)
        {
            DMesh3 input = Plate(height), m = Remeshed(input, edge);
            Assert.InRange(Invariance.Area(m) / Invariance.Area(input), 1 - 1e-9, 1 + 1e-9);
            foreach (double x in new[] { 0.0, 12 }) foreach (double y in new[] { 0.0, 12 }) foreach (double z in new[] { 0, height })
                Assert.Contains(new Vector3d(x, y, z), m.Vertices());
            Assert.True(m.TriangleCount < 0.6 * input.TriangleCount, $"{m.TriangleCount} of {input.TriangleCount} triangles");
        }

        // 12 x 12 x height, in cells of 1 x 1 x height
        static DMesh3 Plate(double height)
        {
            const int n = 12;
            var m = new DMesh3();
            for (int z = 0; z < 2; ++z) for (int i = 0; i <= n; ++i) for (int j = 0; j <= n; ++j)
                m.AppendVertex(new Vector3d(i, j, z * height));
            int at(int i, int j, int z) => (z * (n + 1) + i) * (n + 1) + j;
            void quad(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i) {
                for (int j = 0; j < n; ++j) {
                    quad(at(i, j, 1), at(i + 1, j, 1), at(i + 1, j + 1, 1), at(i, j + 1, 1));
                    quad(at(i, j, 0), at(i, j + 1, 0), at(i + 1, j + 1, 0), at(i + 1, j, 0));
                }
                quad(at(i, 0, 0), at(i + 1, 0, 0), at(i + 1, 0, 1), at(i, 0, 1));
                quad(at(i + 1, n, 0), at(i, n, 0), at(i, n, 1), at(i + 1, n, 1));
                quad(at(0, i + 1, 0), at(0, i, 0), at(0, i, 1), at(0, i + 1, 1));
                quad(at(n, i, 0), at(n, i + 1, 0), at(n, i + 1, 1), at(n, i, 1));
            }
            Assert.True(m.IsClosed() && m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            return m;
        }

        // a corner stays before a point of an edge, and that before a point of a face: else the box loses 2 % of its volume at its edges
        [Fact]
        public void ABoxKeepsItsEdges()
        {
            DMesh3 input = Box(), m = Remeshed(input, 3 * 2.0 / 11);
            double volume = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.InRange(volume / MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).x, 0.999, 1.001);
        }

        public static IEnumerable<object[]> Frames => Similarity.Names();

        // on a regular mesh both ends of an edge are often equally good: the last digits, which are others at another size, must not choose. (Turned or moved far away, the other
        // rules of the Remesher meet such ties too: there the result is only much the same)
        [Theory]
        [MemberData(nameof(Frames))]
        public void EqualEndsAreChosenAlikeInEveryFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            foreach (DMesh3 input in new[] { Box(), Leaning(24, 0, 0, 1, 0) }) {
                double edge = 2.05 * input.EdgeIndices().Average(e => Length(input, e));
                DMesh3 plain = Remeshed(input, edge), moved = Remeshed(Invariance.Transformed(input, s), edge * s.Scale);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Assert.Equal("", Invariance.Difference(plain, Invariance.MappedBack(moved, s)));
                else if (s == Similarity.Millimetre || s == Similarity.Kilometre)
                    Assert.Equal(plain.TriangleIndices().Select(t => plain.GetTriangle(t)), moved.TriangleIndices().Select(t => moved.GetTriangle(t)));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(moved, true));
                Assert.InRange(moved.TriangleCount / (double)plain.TriangleCount, 0.94, 1.06);
                Assert.InRange(Invariance.Volume(moved) / (Invariance.Volume(plain) * s.Scale * s.Scale * s.Scale), 0.995, 1.005);
            }
        }

        // without the check of the neighbours 4 to 13 pairs of triangles cross here; in the last three also if only the collapses, or only the flips, are not checked
        [Theory]
        [InlineData(1, 0.09, 2, 3)]
        [InlineData(6, 0.14, 2, 2)]
        [InlineData(6, 0.14, 2, 3)]
        [InlineData(2, 0.14, 2.6, 3)]
        public void SmallFoldsDoNotCross(int seed, double size, double push, double coarser)
        {
            DMesh3 input = Leaning(48, seed, 40, size, push);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(input));
            DMesh3 m = Remeshed(input, coarser * input.EdgeIndices().Average(e => Length(input, e)));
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

        // the check answers most pairs from signs before it asks the exact test: each of these answers must be right, also for corners on a line or in a plane of the other triangle
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void TheQuickAnswersAreThoseOfTheExactTest(bool onAGrid)
        {
            var random = new Random(7);
            var r = new Remesher(new DMesh3());
            double next() => onAGrid ? random.Next(-3, 4) : 2 * random.NextDouble() - 1;
            int crossing = 0, tested = 0;
            for (int k = 0; k < 40000; ++k) {
                Vector3d s = new Vector3d(next(), next(), next());
                Triangle3d a = new Triangle3d(s, new Vector3d(next(), next(), next()), new Vector3d(next(), next(), next()));
                Triangle3d b = new Triangle3d(s, new Vector3d(next(), next(), next()), new Vector3d(next(), next(), next()));
                if (ExactTriangleIntersection.IsDegenerate(ref a) || ExactTriangleIntersection.IsDegenerate(ref b))
                    continue;
                bool exact = Remesher.pair_intersects(new Index3i(0, 1, 2), ref a, new Index3i(0, 3, 4), ref b);
                Assert.True(exact == r.corners_cross(ref a, ref b), $"{a.V0} {a.V1} {a.V2} and {b.V1} {b.V2}: {exact}");
                tested++;
                if (exact) crossing++;
            }
            Assert.True(tested > 30000 && crossing > 1000, $"{crossing} of {tested}");
        }

        // two triangles that the collapse moves can cross each other, and nothing else: here the mesh is only the triangles around the vertex that goes
        [Fact]
        public void MovedTrianglesAreTestedAgainstEachOther()
        {
            var random = new Random(3);
            int refused = 0, done = 0;
            for (int k = 0; k < 6000; ++k) {
                const int n = 7;
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, 0, 0.3 * random.NextDouble()));
                for (int i = 0; i < n; ++i) {
                    double phi = 2 * Math.PI * (i + 1.6 * random.NextDouble()) / n, size = 0.3 + random.NextDouble();
                    m.AppendVertex(new Vector3d(size * PortableMath.Cos(phi), size * PortableMath.Sin(phi), 1.4 * random.NextDouble()));
                }
                for (int i = 0; i < n; ++i)
                    m.AppendTriangle(0, 1 + i, 1 + (i + 1) % n);
                var r = new Remesher(m);
                if (MeshRepairMetrics.HasSelfIntersections(m) || m.VtxVerticesItr(0).Any(r.folds_back) == false)
                    continue;
                Vector3d p = m.GetVertex(1);
                bool folds = r.collapse_folds_over_neighbours(0, 1, ref p);
                var c = new DMesh3(m);
                if (c.CollapseEdge(1, 0, out _) != MeshResult.Ok)
                    continue;
                bool crosses = MeshRepairMetrics.SelfIntersectionPairs(c).Any(x => Shared(c.GetTriangle(x.a), c.GetTriangle(x.b)) == 1);
                Assert.True(folds == crosses, $"{k}: {folds}, but {crosses}");
                done++;
                if (folds) refused++;
            }
            Assert.True(refused > 20 && done > 200, $"{refused} of {done}");
        }

        // where the surface folds back is remembered for one pass over the edges only: smoothing moves the vertices after it
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void RemesherProLooksForFoldsAgainInEachPass(bool fastSplit)
        {
            DMesh3 m = Box();
            int v = m.VertexIndices().First(x => m.VtxTrianglesItr(x).All(t => m.GetTriNormal(t).Dot(m.GetTriNormal(m.VtxTrianglesItr(x).First())) > 0.999999));
            var r = new RemesherPro(m) { KeepNarrowGaps = true, EnableCollapses = false, EnableFlips = false, EnableSplits = fastSplit, EnableSmoothing = false };
            r.SetTargetEdgeLength(100);
            r.forget_folds_back();
            Vector3d p = m.GetVertex(v), beside = m.VtxVerticesItr(v).Select(m.GetVertex).First();
            Assert.False(r.folds_back(v));
            m.SetVertex(v, p + 1.6 * (beside - p));
            Assert.False(r.folds_back(v));      // (remembered)
            if (fastSplit) r.FastSplitIteration(); else r.RemeshIteration();
            Assert.True(r.folds_back(v));
        }
    }
}
