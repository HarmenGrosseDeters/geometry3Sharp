using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for <see cref="ConstrainedDelaunayMesh2.Builder"/> <c>Cross</c> hints and canonical interior-edge splitting (#2220, Option B):
    /// locating each crossing once from <c>h / 3</c> and canonicalizing shared interior edges to <c>min(e, H[e])</c> makes <c>Cross</c>
    /// independent of <c>hint</c> and <c>walkState</c> while reducing <c>WalkSteps</c> by >90% on crossing-heavy inputs.
    /// </summary>
    public class ConstrainedDelaunayMesh2CrossHintsTests
    {
        static ConstrainedMesh2Input MakeCrossings(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int i = 0; i < n / 2; ++i) {
                input.Points.Add(new Vector2d(Next(), Next()));
                input.Points.Add(new Vector2d(Next(), Next()));
                input.Segments.Add(new Mesh2Segment(2 * i, 2 * i + 1, (i % 7) + 1));
            }
            return input;
        }

        /// <summary>
        /// Synthetic mesh where crossings land strictly on shared interior Delaunay edges (exact Orient2d == 0)
        /// so SplitEdge is guaranteed to be exercised on interior shared edges regardless of scale.
        /// </summary>
        static ConstrainedMesh2Input MakeExactSharedEdgeCrossings()
        {
            var input = new ConstrainedMesh2Input();
            // Grid of 4x4 vertices + several diagonal segments that cross exactly at midpoints of interior grid edges.
            for (int y = 0; y <= 4; ++y)
                for (int x = 0; x <= 4; ++x)
                    input.Points.Add(new Vector2d(x * 2.0, y * 2.0));
            int Id(int x, int y) => y * 5 + x;
            // Crossing pairs whose exact intersection falls on existing interior edges (e.g. (3, 4), (4, 3), (4, 4), (5, 4)).
            input.Segments.Add(new Mesh2Segment(Id(0, 0), Id(4, 4), 1));
            input.Segments.Add(new Mesh2Segment(Id(0, 4), Id(4, 0), 2));
            input.Segments.Add(new Mesh2Segment(Id(1, 0), Id(3, 4), 3, true));
            input.Segments.Add(new Mesh2Segment(Id(0, 1), Id(4, 3), 4));
            input.Segments.Add(new Mesh2Segment(Id(0, 3), Id(4, 1), 5));
            input.Segments.Add(new Mesh2Segment(Id(3, 0), Id(1, 4), 6));
            return input;
        }

        static void AssertValidMesh(ConstrainedMesh2 mesh)
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0);
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                Assert.False(double.IsNaN(mesh.Vertices[i].x) || double.IsInfinity(mesh.Vertices[i].x));
                Assert.False(double.IsNaN(mesh.Vertices[i].y) || double.IsInfinity(mesh.Vertices[i].y));
            }
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                var tri = mesh.Triangles[t];
                Assert.True(tri.a >= 0 && tri.a < mesh.Vertices.Count);
                Assert.True(tri.b >= 0 && tri.b < mesh.Vertices.Count);
                Assert.True(tri.c >= 0 && tri.c < mesh.Vertices.Count);
                Assert.True(ExactPredicates.Orient2d(mesh.Vertices[tri.a], mesh.Vertices[tri.b], mesh.Vertices[tri.c]) > 0);
                var nb = mesh.Neighbours[t];
                int[] nbs = { nb.a, nb.b, nb.c };
                for (int e = 0; e < 3; ++e) {
                    int o = nbs[e];
                    if (o < 0) continue;
                    Assert.True(o < mesh.TriangleCount);
                    var onb = mesh.Neighbours[o];
                    Assert.True(onb.a == t || onb.b == t || onb.c == t);
                }
            }
        }

        [Fact]
        public void Cross_WalkStateSeedInvariance_MatchesBitForBitAcrossSeeds()
        {
            uint[] seeds = { 2463534242u, 1u, 2u, 3u, 17u, 0x12345678u, 0xDEADBEEFu, 0x7FFFFFFFu };
            var cases = new[] {
                ("exact-shared-edge", MakeExactSharedEdgeCrossings()),
                ("crossings-120", MakeCrossings(120)),
                ("crossings600lock", FilterCases.Crossings(600, true)),
            };
            foreach (var (name, input) in cases) {
                ulong? expected = null;
                foreach (uint seed in seeds) {
                    var b = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                        WalkStateSeedForTests = seed
                    };
                    var r = b.Run();
                    Assert.Equal(Triangulation2Status.Success, r.Status);
                    AssertValidMesh(r.Mesh);
                    ulong h = MemoryCompactionHash.Of(r);
                    if (expected == null) expected = h;
                    else Assert.True(expected.Value == h, $"{name}: walkState seed {seed} changed output hash (expected {expected.Value:X16}, got {h:X16})");
                }
                // Unhinted walk (startHint = -1 -> kernel hint) must also match bit-for-bit across seeds.
                var bUnhinted = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                    DisableCrossHintForTests = true,
                    WalkStateSeedForTests = 0xCAFEBABEu
                };
                var rUnhinted = bUnhinted.Run();
                Assert.Equal(Triangulation2Status.Success, rUnhinted.Status);
                Assert.Equal(expected.Value, MemoryCompactionHash.Of(rUnhinted));
            }
        }

        [Fact]
        public void Cross_HintReducesWalkSteps_WithBitIdenticalOutput()
        {
            var input = MakeCrossings(300);

            var bHinted = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
            var rHinted = bHinted.Run();
            Assert.Equal(Triangulation2Status.Success, rHinted.Status);
            AssertValidMesh(rHinted.Mesh);

            var bUnhinted = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                DisableCrossHintForTests = true
            };
            var rUnhinted = bUnhinted.Run();
            Assert.Equal(Triangulation2Status.Success, rUnhinted.Status);

            Assert.Equal(MemoryCompactionHash.Of(rUnhinted), MemoryCompactionHash.Of(rHinted));
            // Hinting from h / 3 eliminates >80% of walk steps on random crossings (typically ~90%).
            Assert.True(bHinted.k.WalkSteps * 4 < bUnhinted.k.WalkSteps,
                $"Expected >=4x WalkSteps reduction, got hinted={bHinted.k.WalkSteps}, unhinted={bUnhinted.k.WalkSteps}");
        }

        [Fact]
        public void Cross_ExactVertexHit_NearVertexHit_AndZeroTolerance_HandledCleanly()
        {
            // 1) Three segments intersecting at the exact same double point (2, 2): second crossing hits exact >= 0.
            var triple = new ConstrainedMesh2Input();
            triple.Points.Add(new Vector2d(0, 0));
            triple.Points.Add(new Vector2d(4, 4));
            triple.Points.Add(new Vector2d(0, 4));
            triple.Points.Add(new Vector2d(4, 0));
            triple.Points.Add(new Vector2d(2, 0));
            triple.Points.Add(new Vector2d(2, 4));
            triple.Segments.Add(new Mesh2Segment(0, 1, 1));
            triple.Segments.Add(new Mesh2Segment(2, 3, 2));
            triple.Segments.Add(new Mesh2Segment(4, 5, 3));
            var bTriple = new ConstrainedDelaunayMesh2.Builder(triple, true, CancellationToken.None);
            var rTriple = bTriple.Run();
            Assert.Equal(Triangulation2Status.Success, rTriple.Status);
            AssertValidMesh(rTriple.Mesh);
            // Only one crossing vertex (2, 2) should be created, not duplicates.
            Assert.Equal(7, rTriple.Mesh.Vertices.Count);

            // 2) Crossing within automatic tolerance (2^-40 * 4 ~ 3.6e-12) of an existing vertex: hits NearVertexInTriangle.
            var near = new ConstrainedMesh2Input();
            near.Points.Add(new Vector2d(0, 0));
            near.Points.Add(new Vector2d(4, 4));
            near.Points.Add(new Vector2d(0, 4));
            near.Points.Add(new Vector2d(4, 0));
            near.Points.Add(new Vector2d(2.0 + 1e-13, 2.0)); // within tolerance of crossing (2, 2)
            near.Segments.Add(new Mesh2Segment(0, 1, 1));
            near.Segments.Add(new Mesh2Segment(2, 3, 2));
            var bNear = new ConstrainedDelaunayMesh2.Builder(near, true, CancellationToken.None);
            var rNear = bNear.Run();
            Assert.Equal(Triangulation2Status.Success, rNear.Status);
            AssertValidMesh(rNear.Mesh);
            // Existing near vertex was reused (no extra vertex created).
            Assert.Equal(5, rNear.Mesh.Vertices.Count);

            // 3) Crossing whose rounded intersection lands bit-for-bit on an existing vertex (1, 1/3) not exactly collinear with
            //    (0,0)-(3,1) (3 * (1.0/3.0) = 1 - 2^-54): a detached PreloadedSources entry far from (1, 1/3) makes
            //    NearVertexInTriangle reject vertex 4, so Cross must rely on the exact >= 0 short-circuit to reuse vertex 4.
            var exactHit = new ConstrainedMesh2Input();
            exactHit.Points.Add(new Vector2d(0.0, 0.0));        // 0
            exactHit.Points.Add(new Vector2d(3.0, 1.0));        // 1
            exactHit.Points.Add(new Vector2d(1.0, 0.0));        // 2
            exactHit.Points.Add(new Vector2d(1.0, 1.0));        // 3
            exactHit.Points.Add(new Vector2d(1.0, 1.0 / 3.0));  // 4: exact rounded crossing, strictly below (0,0)-(3,1)
            exactHit.Segments.Add(new Mesh2Segment(2, 3, 1));
            exactHit.Segments.Add(new Mesh2Segment(0, 1, 2));
            var snapB = new ConstrainedDelaunayMesh2.Builder(exactHit, true, CancellationToken.None) {
                PreloadedSources = new[] {
                    new ConstrainedDelaunayMesh2.Source { AX = 10.0, AY = 10.0, BX = 11.0, BY = 10.0, VA = -1, VB = -1, Ring = -1, Marker = 2, Input = 1 }
                },
                SegmentSourceIds = new List<int[]> { null, new[] { 0 } }
            };
            var rSnap = snapB.Run();
            Assert.Equal(Triangulation2Status.Success, rSnap.Status);
            AssertValidMesh(rSnap.Mesh);
            Assert.Equal(5, rSnap.Mesh.Vertices.Count);
        }

        [Fact]
        public void LocatePointFrom_InvalidOrGhostHint_FallsBackCleanly()
        {
            var input = MakeCrossings(40);
            var b = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
            var r = b.Run();
            Assert.Equal(Triangulation2Status.Success, r.Status);
            var k = b.k;

            int ghostSlot = -1;
            for (int t = 0; t < k.TriangleSlots; ++t) {
                if (k.IsGhost(t)) { ghostSlot = t; break; }
            }
            Assert.True(ghostSlot >= 0, "expected a ghost triangle slot");

            double qx = k.X[1], qy = k.Y[1];
            int tRef = k.LocatePoint(qx, qy, out int vRef);
            Assert.Equal(1, vRef);

            foreach (int badHint in new[] { -1, k.TriangleSlots, k.V.Length, ghostSlot }) {
                int t = k.LocatePointFrom(qx, qy, badHint, out int v);
                Assert.Equal(vRef, v);
                Assert.False(k.IsGhost(t));
                Assert.True(tRef >= 0);
            }

            // LocatePointFromCanonical on an interior shared edge returns min(e, H[e]) independent of which side is hinted.
            int interiorEdge = -1;
            for (int t = 0; t < k.TriangleSlots && interiorEdge < 0; ++t) {
                if (k.IsGhost(t)) continue;
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    int twin = k.H[e];
                    if (k.IsGhost(twin / 3)) continue;
                    int a = k.V[e], c = k.V[j == 2 ? 3 * t : e + 1];
                    double mx = 0.5 * (k.X[a] + k.X[c]), my = 0.5 * (k.Y[a] + k.Y[c]);
                    if (ExactPredicates.Orient2d(new Vector2d(k.X[a], k.Y[a]), new Vector2d(k.X[c], k.Y[c]), new Vector2d(mx, my)) == 0) {
                        interiorEdge = e;
                        int expectedEdge = Math.Min(e, twin);
                        int tFromE = k.LocatePointFromCanonical(mx, my, e / 3, out int ve, out int onE);
                        int tFromTwin = k.LocatePointFromCanonical(mx, my, twin / 3, out int vt, out int onTwin);
                        Assert.Equal(-1, ve);
                        Assert.Equal(-1, vt);
                        Assert.Equal(expectedEdge, onE);
                        Assert.Equal(expectedEdge, onTwin);
                        Assert.Equal(expectedEdge / 3, tFromE);
                        Assert.Equal(expectedEdge / 3, tFromTwin);
                        break;
                    }
                }
            }
            Assert.True(interiorEdge >= 0, "expected an interior edge with exact midpoint");
        }

        [Fact]
        public void Cross_ReuseAndDeterminism_BitIdenticalAcrossRuns()
        {
            var inputs = new[] { MakeCrossings(120), FilterCases.Crossings(600, true) };
            foreach (var input in inputs) {
                var fresh = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
                var rFresh = fresh.Run();
                Assert.Equal(Triangulation2Status.Success, rFresh.Status);
                AssertValidMesh(rFresh.Mesh);
                ulong expected = MemoryCompactionHash.Of(rFresh);
                long expectedWalk = fresh.k.WalkSteps;

                var reused = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
                var r1 = reused.Run();
                long w1 = reused.k.WalkSteps;
                var r2 = reused.Run();
                long w2 = reused.k.WalkSteps;

                Assert.Equal(expected, MemoryCompactionHash.Of(r1));
                Assert.Equal(expected, MemoryCompactionHash.Of(r2));
                Assert.Equal(expectedWalk, w1);
                Assert.Equal(expectedWalk, w2);
            }
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void Cross_SimilarityInvariance_All2D(string simName)
        {
            var sim = Similarity.ByName(simName);
            // Scale to [0, 100] so even scale 1e-3 + utm (tol ~ 5e-6) stays well below crossing separations.
            var raw = MakeCrossings(40);
            var baseInput = new ConstrainedMesh2Input();
            for (int i = 0; i < raw.Points.Count; ++i)
                baseInput.Points.Add(new Vector2d(raw.Points[i].x * 100.0, raw.Points[i].y * 100.0));
            foreach (var seg in raw.Segments)
                baseInput.Segments.Add(seg);

            var rBase = new ConstrainedDelaunayMesh2().Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, rBase.Status);

            var transformed = new ConstrainedMesh2Input();
            for (int i = 0; i < baseInput.Points.Count; ++i) {
                var p = sim.Apply(new Vector3d(baseInput.Points[i].x, baseInput.Points[i].y, 0));
                transformed.Points.Add(new Vector2d(p.x, p.y));
            }
            foreach (var seg in baseInput.Segments)
                transformed.Segments.Add(new Mesh2Segment(seg.A, seg.B, seg.Marker, seg.Locked));

            var bSim = new ConstrainedDelaunayMesh2.Builder(transformed, true, CancellationToken.None);
            var rSim = bSim.Run();
            Assert.Equal(Triangulation2Status.Success, rSim.Status);
            AssertValidMesh(rSim.Mesh);

            // Hinted and unhinted must also agree bit-for-bit under every similarity.
            var bSimUnhinted = new ConstrainedDelaunayMesh2.Builder(transformed, true, CancellationToken.None) {
                DisableCrossHintForTests = true
            };
            var rSimUnhinted = bSimUnhinted.Run();
            Assert.Equal(MemoryCompactionHash.Of(rSimUnhinted), MemoryCompactionHash.Of(rSim));

            Assert.Equal(rBase.Mesh.Vertices.Count, rSim.Mesh.Vertices.Count);
            Assert.Equal(rBase.Mesh.TriangleCount, rSim.Mesh.TriangleCount);
            Assert.Equal(rBase.Mesh.Subsegments.Count, rSim.Mesh.Subsegments.Count);
            var baseMarkers = rBase.Mesh.Subsegments.Select(s => s.Marker).OrderBy(x => x).ToArray();
            var simMarkers = rSim.Mesh.Subsegments.Select(s => s.Marker).OrderBy(x => x).ToArray();
            Assert.Equal(baseMarkers, simMarkers);

            if (sim.IsExact) {
                for (int i = 0; i < rBase.Mesh.Vertices.Count; ++i) {
                    var expected = sim.Apply(new Vector3d(rBase.Mesh.Vertices[i].x, rBase.Mesh.Vertices[i].y, 0));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(rSim.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(rSim.Mesh.Vertices[i].y));
                }
                for (int t = 0; t < rBase.Mesh.TriangleCount; ++t) {
                    Assert.Equal(rBase.Mesh.Triangles[t], rSim.Mesh.Triangles[t]);
                    Assert.Equal(rBase.Mesh.Neighbours[t], rSim.Mesh.Neighbours[t]);
                }
                for (int s = 0; s < rBase.Mesh.Subsegments.Count; ++s) {
                    var a = rBase.Mesh.Subsegments[s];
                    var c = rSim.Mesh.Subsegments[s];
                    Assert.Equal(a.A, c.A);
                    Assert.Equal(a.B, c.B);
                    Assert.Equal(a.Marker, c.Marker);
                    Assert.Equal(a.Locked, c.Locked);
                    Assert.Equal(a.Markers, c.Markers);
                }
            }
        }
    }
}
