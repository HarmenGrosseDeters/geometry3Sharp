using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class DGraph3UtilAndMeshTopologyTests
    {
        static DGraph3 BuildLoopAndJunctionLoopGraph(Similarity s = null)
        {
            Vector3d P(double x, double y, double z) => (s == null) ? new Vector3d(x, y, z) : s.Apply(new Vector3d(x, y, z));
            var g = new DGraph3();

            // Component 1: pure continuous 4-cycle (all degree-2 vertices)
            int a0 = g.AppendVertex(P(0, 0, 0));
            int a1 = g.AppendVertex(P(1, 0, 0));
            int a2 = g.AppendVertex(P(1, 1, 0));
            int a3 = g.AppendVertex(P(0, 1, 0));
            g.AppendEdge(a0, a1);
            g.AppendEdge(a1, a2);
            g.AppendEdge(a2, a3);
            g.AppendEdge(a3, a0);

            // Component 2: junction vertex j with a 4-cycle petal plus an outgoing spur
            int j = g.AppendVertex(P(3, 0, 0));
            int b1 = g.AppendVertex(P(4, 0, 0));
            int b2 = g.AppendVertex(P(4, 1, 0));
            int b3 = g.AppendVertex(P(3, 1, 0));
            int spur = g.AppendVertex(P(2, -1, 0));
            g.AppendEdge(j, b1);
            g.AppendEdge(b1, b2);
            g.AppendEdge(b2, b3);
            g.AppendEdge(b3, j);
            g.AppendEdge(j, spur);

            return g;
        }

        static void AssertLoopEdgesAlignWithLoopVertices(DGraph3 graph, DGraph3Util.Curves curves)
        {
            Assert.Equal(curves.Loops.Count, curves.LoopEdges.Count);
            for (int li = 0; li < curves.Loops.Count; ++li) {
                DCurve3 loop = curves.Loops[li];
                List<int> edges = curves.LoopEdges[li];
                Assert.True(loop.Closed);
                Assert.Equal(loop.VertexCount, edges.Count);
                for (int i = 0; i < edges.Count; ++i) {
                    Index2i ev = graph.GetEdgeV(edges[i]);
                    Vector3d ea = graph.GetVertex(ev.a);
                    Vector3d eb = graph.GetVertex(ev.b);
                    Vector3d p0 = loop[i];
                    Vector3d p1 = loop[(i + 1) % loop.VertexCount];
                    bool matches = (ea == p0 && eb == p1) || (ea == p1 && eb == p0);
                    Assert.True(matches,
                        $"Loop {li} edge {i} ({edges[i]}) endpoints ({ea}, {eb}) do not match vertices ({p0}, {p1})");
                }
            }
        }

        [Fact]
        public void DGraph3Util_ExtractCurves_ReversedLoopsKeepLoopEdgesAligned()
        {
            DGraph3 graph = BuildLoopAndJunctionLoopGraph();

            DGraph3Util.Curves forward = DGraph3Util.ExtractCurves(graph, true, _ => false);
            Assert.Equal(2, forward.Loops.Count);
            Assert.Single(forward.Paths);
            AssertLoopEdgesAlignWithLoopVertices(graph, forward);

            DGraph3Util.Curves reversed = DGraph3Util.ExtractCurves(graph, true, _ => true);
            Assert.Equal(2, reversed.Loops.Count);
            Assert.Single(reversed.Paths);
            AssertLoopEdgesAlignWithLoopVertices(graph, reversed);
        }

        [Fact]
        public void DGraph3Util_WalkToNextNonRegularVtx_TerminatesOnClosedRegularRing()
        {
            var g = new DGraph3();
            int v0 = g.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = g.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = g.AppendVertex(new Vector3d(1, 1, 0));
            int e0 = g.AppendEdge(v0, v1);
            g.AppendEdge(v1, v2);
            g.AppendEdge(v2, v0);

            List<int> walk = DGraph3Util.WalkToNextNonRegularVtx(g, v0, e0);
            Assert.Equal(new[] { v0, v1, v2, v0 }, walk);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void DGraph3Util_ExtractCurves_AllSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DGraph3 orig = BuildLoopAndJunctionLoopGraph();
            DGraph3Util.Curves refCurves = DGraph3Util.ExtractCurves(orig, true, _ => true);

            DGraph3 transformed = BuildLoopAndJunctionLoopGraph(s);
            DGraph3Util.Curves gotCurves = DGraph3Util.ExtractCurves(transformed, true, _ => true);

            Assert.Equal(refCurves.Loops.Count, gotCurves.Loops.Count);
            Assert.Equal(refCurves.Paths.Count, gotCurves.Paths.Count);
            AssertLoopEdgesAlignWithLoopVertices(transformed, gotCurves);

            for (int li = 0; li < refCurves.Loops.Count; ++li) {
                Assert.Equal(refCurves.LoopEdges[li], gotCurves.LoopEdges[li]);
                for (int i = 0; i < refCurves.Loops[li].VertexCount; ++i) {
                    Vector3d expected = s.Apply(refCurves.Loops[li][i]);
                    Vector3d actual = gotCurves.Loops[li][i];
                    if (s.IsExact)
                        Assert.Equal(expected, actual);
                    else
                        Assert.True(s.Inverse(actual).Distance(refCurves.Loops[li][i]) <= Math.Max(1e-12, 16 * s.Resolution(5.0)));
                }
            }
        }

        static DMesh3 SubdividedBox(double scale = 1.0)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, new Vector3d(scale, scale, scale)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            return m;
        }

        [Theory]
        [InlineData(1e-300)]
        [InlineData(1e-160)]
        [InlineData(1e-20)]
        [InlineData(1e20)]
        [InlineData(1e160)]
        [InlineData(1e300)]
        public void MeshTopology_ExtremeScales_FindExactBoxCreasesOnly(double scale)
        {
            DMesh3 unit = SubdividedBox(1.0);
            var refTopo = new MeshTopology(unit) { CreaseAngle = 30 };
            refTopo.Compute();
            Assert.Equal(36, refTopo.CreaseEdges.Count); // 12 box edges * 3 segments each
            Assert.Empty(refTopo.BoundaryEdges);
            Assert.Equal(8, refTopo.JunctionVertices.Count);

            DMesh3 scaled = SubdividedBox(scale);
            var topo = new MeshTopology(scaled) { CreaseAngle = 30 };
            topo.Compute();
            Assert.Equal(refTopo.CreaseEdges.OrderBy(e => e).ToArray(), topo.CreaseEdges.OrderBy(e => e).ToArray());
            Assert.Equal(refTopo.JunctionVertices.OrderBy(v => v).ToArray(), topo.JunctionVertices.OrderBy(v => v).ToArray());
            Assert.Equal(refTopo.Spans.Length, topo.Spans.Length);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void MeshTopology_AllSimilarities_PreserveExactCreaseEdges(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 unit = SubdividedBox(1.0);
            var refTopo = new MeshTopology(unit) { CreaseAngle = 30 };
            refTopo.Compute();

            DMesh3 transformed = Invariance.Transformed(unit, s);
            var topo = new MeshTopology(transformed) { CreaseAngle = 30 };
            topo.Compute();

            Assert.Equal(refTopo.CreaseEdges.OrderBy(e => e).ToArray(), topo.CreaseEdges.OrderBy(e => e).ToArray());
            Assert.Equal(refTopo.JunctionVertices.OrderBy(v => v).ToArray(), topo.JunctionVertices.OrderBy(v => v).ToArray());
            Assert.Equal(refTopo.Spans.Length, topo.Spans.Length);
        }

        [Fact]
        public void MeshTopology_NeedleCyclicPermutationsAndMixedExponent_DetectCreasesConsistently()
        {
            // B2 counterexample: right-angle needle (A,B,C) joined at 90 deg to a second triangle along A-B.
            // All three cyclic permutations of (A,B,C) must yield the exact same normal and detect crease edge A-B.
            Vector3d A = new Vector3d(0, 0, 0);
            Vector3d B = new Vector3d(1, 0, 0);
            Vector3d C = new Vector3d(0, 1e-13, 0);
            Vector3d D = new Vector3d(0, 0, 1);

            (int i0, int i1, int i2)[] perms = { (0, 1, 2), (1, 2, 0), (2, 0, 1) };
            foreach (var p in perms) {
                var m = new DMesh3();
                int[] v = { m.AppendVertex(A), m.AppendVertex(B), m.AppendVertex(C), m.AppendVertex(D) };
                m.AppendTriangle(v[p.i0], v[p.i1], v[p.i2]);
                m.AppendTriangle(v[1], v[0], v[3]); // 90 deg across edge (0,1)
                var topo = new MeshTopology(m) { CreaseAngle = 30 };
                topo.Compute();
                int shared = m.FindEdge(v[0], v[1]);
                Assert.Contains(shared, topo.CreaseEdges);
            }

            // B1 mixed-exponent counterexample: shared x=1e151 with tiny z=1e-170 vs 90 deg neighbor.
            var mix = new DMesh3();
            int m0 = mix.AppendVertex(new Vector3d(1e151, 0, 0));
            int m1 = mix.AppendVertex(new Vector3d(1e151, 1e100, 0));
            int m2 = mix.AppendVertex(new Vector3d(1e151, 0, 1e-170));
            int m3 = mix.AppendVertex(new Vector3d(1e151 + 1e100, 0, 0));
            mix.AppendTriangle(m0, m1, m2);
            mix.AppendTriangle(m1, m0, m3);
            var mixTopo = new MeshTopology(mix) { CreaseAngle = 30 };
            mixTopo.Compute();
            Assert.Contains(mix.FindEdge(m0, m1), mixTopo.CreaseEdges);
        }

        [Fact]
        public void MeshTopology_ReuseUpdatesAndNonFiniteTrianglesSkipWithoutFabricatingCreases()
        {
            // Reuse after modifying vertices to create a 90-degree crease along the middle of a 2x2 grid.
            DMesh3 bent = new GriddedRectGenerator() { Width = 2, Height = 2, EdgeVertices = 3 }.Generate().MakeDMesh();
            var reuseTopo = new MeshTopology(bent) { CreaseAngle = 30 };
            reuseTopo.Compute();
            Assert.Empty(reuseTopo.CreaseEdges);
            Assert.Equal(8, reuseTopo.BoundaryEdges.Count);
            Assert.Single(reuseTopo.Loops);

            foreach (int vid in bent.VertexIndices()) {
                Vector3d p = bent.GetVertex(vid);
                if (p.x > 0.5)
                    bent.SetVertex(vid, new Vector3d(0, p.x, p.z));
            }
            reuseTopo.Compute();
            Assert.Equal(2, reuseTopo.CreaseEdges.Count);
            int[] originalCreases = reuseTopo.CreaseEdges.OrderBy(e => e).ToArray();

            // Inject NaN into a corner vertex away from the far crease edge: edges incident to a NaN triangle
            // must NOT be fabricated as creases, while the unaffected crease edge remains detected.
            int nanCorner = bent.VertexIndices().First(v => bent.GetVertex(v).x < -0.5 && bent.GetVertex(v).z < -0.5);
            HashSet<int> nanTris = new HashSet<int>(bent.VtxTrianglesItr(nanCorner));
            bent.SetVertex(nanCorner, new Vector3d(double.NaN, 0, 0));
            reuseTopo.Compute();

            foreach (int eid in reuseTopo.CreaseEdges) {
                Index2i et = bent.GetEdgeT(eid);
                Assert.False(nanTris.Contains(et.a) || nanTris.Contains(et.b),
                    $"Edge {eid} adjacent to a non-finite triangle must not be classified as a crease");
            }
            // At least one crease edge not touching the NaN triangles must still be found.
            Assert.Contains(originalCreases, eid => reuseTopo.CreaseEdges.Contains(eid));
        }

        [Fact]
        public void MeshTopology_RotatedExactPrism_MatchesUpstreamCreaseEdgesExactly()
        {
            // Build an exact-coordinate capped octagonal prism (Pythagorean ring, zero Sin/Cos) and rotate by
            // exact rational unit quaternion (2,2,3,8)/9 (4+4+9+64 = 81 = 9^2) so vertex bits are identical on
            // Windows and Linux. Every edge dot is >= 5e-18 (> 1e14 ULPs) from cos(90 deg), while skipping
            // GetTriNormal for the scaled path flips crease decisions (kills T1).
            double[,] ring = {
                { 1.0, 0.0 }, { 0.6, 0.8 }, { 0.0, 1.0 }, { -0.6, 0.8 },
                { -1.0, 0.0 }, { -0.6, -0.8 }, { 0.0, -1.0 }, { 0.6, -0.8 }
            };
            var prism = new DMesh3();
            int botCenter = prism.AppendVertex(new Vector3d(0, 0, 0));
            int topCenter = prism.AppendVertex(new Vector3d(0, 2, 0));
            int[] bot = new int[8], top = new int[8];
            for (int i = 0; i < 8; ++i) {
                bot[i] = prism.AppendVertex(new Vector3d(ring[i, 0], 0.0, ring[i, 1]));
                top[i] = prism.AppendVertex(new Vector3d(ring[i, 0], 2.0, ring[i, 1]));
            }
            for (int i = 0; i < 8; ++i) {
                int j = (i + 1) % 8;
                prism.AppendTriangle(botCenter, bot[i], bot[j]);
                prism.AppendTriangle(topCenter, top[j], top[i]);
                prism.AppendTriangle(bot[j], bot[i], top[i]);
                prism.AppendTriangle(bot[j], top[i], top[j]);
            }

            Quaterniond rot = new Quaterniond(2.0 / 9.0, 2.0 / 9.0, 3.0 / 9.0, 8.0 / 9.0);
            MeshTransforms.Rotate(prism, Vector3d.Zero, rot);

            // Compute exact upstream crease edges (GetTriNormal + Math.Cos(90 deg)) and verify exact match.
            double dotTol = Math.Cos(90.0 * MathUtil.Deg2Rad);
            int[] upstreamExpected = prism.EdgeIndices().Where(eid => {
                Index2i et = prism.GetEdgeT(eid);
                return et.b != DMesh3.InvalidID
                    && prism.GetTriNormal(et.a).Dot(prism.GetTriNormal(et.b)) < dotTol;
            }).OrderBy(e => e).ToArray();

            var topo = new MeshTopology(prism) { CreaseAngle = 90 };
            topo.Compute();
            Assert.NotEmpty(upstreamExpected);
            Assert.Equal(upstreamExpected, topo.CreaseEdges.OrderBy(e => e).ToArray());
        }

        [Theory]
        [InlineData(1, 1.0)]
        [InlineData(4, 1.0)]
        [InlineData(4, 1e-4)]
        [InlineData(1, 3.054936363499605e-151)] // 2^-500: bypasses safe-scale gate, exercises scaled cross <= Epsilon
        public void MeshTopology_CollinearObliqueTriangle_AllThreeEdgesAreCreases(int k, double scale)
        {
            // Collinear triangle (o, o+d, o+0.37*d) with oblique d glued to three folded neighbors:
            // GetTriNormal returns Zero, so all 3 shared edges have dot = 0 < cos(89 deg) and must be creases.
            // k=4 at unit/1e-4 scale has scaled |ua x ub| = 2.78e-16 > Epsilon (kills removing safe-scale gate F1a);
            // k=1 at 2^-500 has scaled |ua x ub| = 1.67e-16 <= Epsilon (kills removing cross.Length <= Epsilon F1b).
            Vector3d d0 = new Vector3d(0.71 + 0.01 * k, 0.53 + 0.017 * k, 0.47 + 0.023 * k);
            Vector3d o = new Vector3d(0.13 * k, -0.27 * k + 0.1, 0.41 * k - 0.3) * scale;
            Vector3d d = d0 * scale;
            Vector3d u = d0.Normalized;
            Vector3d p1Unit = u.Cross(Vector3d.AxisX).Normalized;
            Vector3d p1 = p1Unit * scale;
            Vector3d p2 = u.Cross(p1Unit).Normalized * scale;

            // Test both + and - fold hemispheres so any fabricated unit normal has dot > cos(89 deg) with a neighbor.
            foreach (double sign in new[] { 1.0, -1.0 }) {
                var mesh = new DMesh3();
                int v0 = mesh.AppendVertex(o);
                int v1 = mesh.AppendVertex(o + d);
                int v2 = mesh.AppendVertex(o + 0.37 * d);
                int a = mesh.AppendVertex(o + 0.5 * d + sign * p1);
                int b = mesh.AppendVertex(o + 0.7 * d + sign * p2);
                int c = mesh.AppendVertex(o + 0.2 * d - sign * p1);

                int tCol = mesh.AppendTriangle(v0, v1, v2);
                mesh.AppendTriangle(v1, v0, a);
                mesh.AppendTriangle(v2, v1, b);
                mesh.AppendTriangle(v0, v2, c);

                Index3i colEdges = mesh.GetTriEdges(tCol);
                int[] expected = new[] { colEdges.a, colEdges.b, colEdges.c }.OrderBy(e => e).ToArray();

                var topo = new MeshTopology(mesh) { CreaseAngle = 89 };
                topo.Compute();
                Assert.Equal(expected, topo.CreaseEdges.OrderBy(e => e).ToArray());
            }
        }
    }
}
