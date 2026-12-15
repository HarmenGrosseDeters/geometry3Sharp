using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Verification, canonical-diagonal, crossing-vertex, constraint-preservation, invariance, and determinism
    /// tests for constraint-aware cocircular tie canonicalization (#2557).
    /// </summary>
    public class ConstrainedDelaunayMesh2CanonicalTiesTests
    {
        static ConstrainedMesh2Input MakeGridInRing(int side)
        {
            var input = new ConstrainedMesh2Input();
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    input.Points.Add(new Vector2d(i, j));
            int r0 = input.Points.Count;
            input.Points.Add(new Vector2d(-1, -1));
            input.Points.Add(new Vector2d(side, -1));
            input.Points.Add(new Vector2d(side, side));
            input.Points.Add(new Vector2d(-1, side));
            input.Rings.Add(new Mesh2Ring(new[] { r0, r0 + 1, r0 + 2, r0 + 3 }, false, 1));
            return input;
        }

        static ConstrainedMesh2Input MakeGridWithCrossings(int side)
        {
            var input = new ConstrainedMesh2Input();
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    input.Points.Add(new Vector2d(i, j));
            int step = Math.Max(4, side / 8);
            for (int y = step / 2; y < side - 1; y += step) {
                int p0 = input.Points.Count;
                input.Points.Add(new Vector2d(0.25, y + 0.5));
                input.Points.Add(new Vector2d(side - 1.25, y + 0.5));
                input.Segments.Add(new Mesh2Segment(p0, p0 + 1, 1));
            }
            for (int x = step / 2; x < side - 1; x += step) {
                int p0 = input.Points.Count;
                input.Points.Add(new Vector2d(x + 0.5, 0.25));
                input.Points.Add(new Vector2d(x + 0.5, side - 1.25));
                input.Segments.Add(new Mesh2Segment(p0, p0 + 1, 2));
            }
            return input;
        }

        static ConstrainedMesh2Input MakeTerrainDec1(int side)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)(side * side);
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i)
                    input.Points.Add(new Vector2d(300000.0 + i * 2.0 + (Next() - 0.5) * 0.4, 5600000.0 + j * 2.0 + (Next() - 0.5) * 0.4));
            for (int row = 16; row < side - 16; row += 16)
                for (int i = 8; i + 8 < side - 8; i += 8)
                    input.Segments.Add(new Mesh2Segment(row * side + i, row * side + i + 8, 1));
            for (int col = 16; col < side - 16; col += 16)
                for (int j = 8; j + 8 < side - 8; j += 8)
                    input.Segments.Add(new Mesh2Segment(j * side + col, (j + 8) * side + col + 2, 2));
            return input;
        }

        static string PtKey(Vector2d p)
        {
            long bx = BitConverter.DoubleToInt64Bits(p.x == 0 ? 0.0 : p.x);
            long by = BitConverter.DoubleToInt64Bits(p.y == 0 ? 0.0 : p.y);
            return bx + "," + by;
        }

        static string UndirEdgeKey(Vector2d a, Vector2d b)
        {
            string ka = PtKey(a), kb = PtKey(b);
            return string.CompareOrdinal(ka, kb) <= 0 ? ka + "|" + kb : kb + "|" + ka;
        }

        static HashSet<string> CanonicalTriangleSet(ConstrainedMesh2 m)
        {
            var set = new HashSet<string>(m.Triangles.Count);
            for (int t = 0; t < m.Triangles.Count; ++t) {
                var tri = m.Triangles[t];
                string a = PtKey(m.Vertices[tri.a]), b = PtKey(m.Vertices[tri.b]), c = PtKey(m.Vertices[tri.c]);
                string key = string.CompareOrdinal(b, a) < 0 && string.CompareOrdinal(b, c) < 0
                    ? b + "|" + c + "|" + a
                    : string.CompareOrdinal(c, a) < 0 && string.CompareOrdinal(c, b) < 0
                        ? c + "|" + a + "|" + b
                        : a + "|" + b + "|" + c;
                Assert.True(set.Add(key), "duplicate canonical triangle in mesh");
            }
            return set;
        }

        static void AssertValidCdt(ConstrainedMesh2 m)
        {
            int nT = m.Triangles.Count;
            Assert.Equal(nT, m.Neighbours.Count);
            Assert.Equal(nT, m.TriangleLabels.Count);

            var constrained = new HashSet<string>();
            var meshEdges = new HashSet<long>();
            foreach (var s in m.Subsegments) {
                Assert.InRange(s.A, 0, m.Vertices.Count - 1);
                Assert.InRange(s.B, 0, m.Vertices.Count - 1);
                Assert.NotEqual(s.A, s.B);
                constrained.Add(UndirEdgeKey(m.Vertices[s.A], m.Vertices[s.B]));
            }

            for (int t = 0; t < nT; ++t) {
                var tri = m.Triangles[t];
                var nb = m.Neighbours[t];
                Assert.True(ExactPredicates.Orient2d(m.Vertices[tri.a], m.Vertices[tri.b], m.Vertices[tri.c]) > 0, $"Triangle {t} not CCW");
                int[] vs = { tri.a, tri.b, tri.c };
                int[] nbs = { nb.a, nb.b, nb.c };
                for (int e = 0; e < 3; ++e) {
                    int u = vs[e], v = vs[(e + 1) % 3], w = vs[(e + 2) % 3];
                    meshEdges.Add(((long)Math.Min(u, v) << 32) | (uint)Math.Max(u, v));
                    int nt = nbs[(e + 2) % 3];
                    if (nt < 0) continue;
                    Assert.InRange(nt, 0, nT - 1);
                    var nTri = m.Triangles[nt];
                    int[] nVs = { nTri.a, nTri.b, nTri.c };
                    int match = -1;
                    for (int ne = 0; ne < 3; ++ne) if (nVs[ne] == v && nVs[(ne + 1) % 3] == u) { match = ne; break; }
                    Assert.True(match >= 0, $"Missing twin between {t} and {nt}");
                    int opp = nVs[(match + 2) % 3];
                    if (nt > t && !constrained.Contains(UndirEdgeKey(m.Vertices[u], m.Vertices[v]))) {
                        Assert.True(ExactPredicates.InCircle(m.Vertices[u], m.Vertices[v], m.Vertices[w], m.Vertices[opp]) <= 0,
                            $"Unconstrained edge ({u},{v}) fails InCircle against {opp}");
                    }
                }
            }

            foreach (var s in m.Subsegments)
                Assert.Contains(((long)Math.Min(s.A, s.B) << 32) | (uint)Math.Max(s.A, s.B), meshEdges);
        }

        static DelaunayKernel2 BuildKernelForPoints(Vector2d[] pts, int smallTieCap)
        {
            int n = pts.Length;
            int[] order = DelaunayKernel2.InsertionOrder(pts);
            var x = new double[n];
            var y = new double[n];
            for (int r = 0; r < n; ++r) { x[r] = pts[order[r]].x; y[r] = pts[order[r]].y; }
            var k = new DelaunayKernel2(x, y, order) { SmallTieCap = smallTieCap };
            Assert.True(k.Build(default));
            k.BeginConstraints();
            return k;
        }

        static int FindEdgeVertexSafe(DelaunayKernel2 k, Vector2d pa, Vector2d pb, out int va, out int vb)
        {
            va = -1; vb = -1;
            for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                int u = k.V[e];
                int w = k.V[e % 3 == 2 ? e - 2 : e + 1];
                if (u == k.Infinite || w == k.Infinite) continue;
                if (k.Point(u) == pa && k.Point(w) == pb) { va = u; vb = w; return e; }
            }
            return -1;
        }

        static void AssertAllLeavingValid(DelaunayKernel2 k)
        {
            var realSeen = new bool[k.VertexCount];
            for (int t = 0; t < k.TriangleSlots; ++t) {
                if (k.IsGhost(t)) continue;
                for (int c = 0; c < 3; ++c) {
                    int v = k.V[3 * t + c];
                    if (v != k.Infinite) realSeen[v] = true;
                }
            }
            for (int u = 0; u < k.VertexCount; ++u) {
                if (!realSeen[u]) continue;
                int le = k.LeavingEdge(u);
                Assert.True(le >= 0 && le < 3 * k.TriangleSlots, $"leaving[{u}] out of range: {le}");
                Assert.Equal(u, k.V[le]);
                int starCount = 0;
                foreach (int e in k.Star(u)) {
                    Assert.Equal(u, k.V[e]);
                    if (++starCount > 1000) Assert.Fail($"Star cycle broken at vertex {u}");
                }
                Assert.True(starCount >= 2, $"Star too small at vertex {u}");
            }
        }

        [Theory]
        [InlineData("grid_in_ring")]
        [InlineData("grid_crossings")]
        [InlineData("terrain_dec1")]
        public void Serial_Equals_OptionC_OnCocircularInputs_Above16384(string kind)
        {
            ConstrainedMesh2Input input = kind switch {
                "grid_in_ring" => MakeGridInRing(130),     // 16,904 pts
                "grid_crossings" => MakeGridWithCrossings(130), // 16,900+ pts + crossings
                "terrain_dec1" => MakeTerrainDec1(130),    // 16,900 pts, OutputDecimalPlaces = 1
                _ => throw new ArgumentException(kind)
            };
            int? decPlaces = kind == "terrain_dec1" ? 1 : (int?)null;

            ConstrainedTriangulation2Result Run(bool dc, int threads) => new ConstrainedDelaunayMesh2 {
                DivideAndConquer = dc,
                MaxThreads = threads,
                OutputDecimalPlaces = decPlaces
            }.Compute(input);

            var ser = Run(false, 1);
            Assert.False(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);

            var dc1 = Run(true, 1);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);

            var dc4 = Run(true, 4);
            Assert.True(ConstrainedDelaunayMesh2.LastComputeUsedDivideAndConquerOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerSeamFallbackCountOnThisThread);
            Assert.Equal(0, ConstrainedDelaunayMesh2.LastDivideAndConquerDegenerateFallbackCountOnThisThread);

            Assert.Equal(Triangulation2Status.Success, ser.Status);
            Assert.Equal(Triangulation2Status.Success, dc4.Status);
            Assert.Equal(MemoryCompactionHash.Of(dc1), MemoryCompactionHash.Of(dc4));
            AssertValidCdt(ser.Mesh);
            AssertValidCdt(dc4.Mesh);

            Assert.Equal(ser.Mesh.Vertices.Count, dc4.Mesh.Vertices.Count);
            Assert.Equal(ser.Mesh.Triangles.Count, dc4.Mesh.Triangles.Count);
            Assert.Equal(ser.Mesh.Subsegments.Count, dc4.Mesh.Subsegments.Count);

            var setSer = CanonicalTriangleSet(ser.Mesh);
            var setDc = CanonicalTriangleSet(dc4.Mesh);
            Assert.Equal(setSer.Count, setDc.Count);
            Assert.True(setSer.SetEquals(setDc), $"{kind}: canonical triangle set differs between Serial and Option C");
        }

        [Fact]
        public void ConstrainedDiagonal_IsNotFlipped_AndOuterConstraintsAndLeavingPreserved()
        {
            // Regular 8-gon on radius 25: constrain diagonal (-25, 0) <-> (25, 0) and outer ring.
            // Lower half and upper half become separate unconstrained cocircular fans while constrained edges keep Seg >= 0.
            var pts = new[] {
                new Vector2d(25, 0), new Vector2d(15, 20), new Vector2d(0, 25), new Vector2d(-25, 0),
                new Vector2d(-15, -20), new Vector2d(0, -25), new Vector2d(15, -20), new Vector2d(-15, 20)
            };
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(pts);
            var ring = new[] { 0, 1, 2, 7, 3, 4, 5, 6 };
            input.Rings.Add(new Mesh2Ring(ring, false, 7));
            input.Segments.Add(new Mesh2Segment(0, 3, 19));

            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            AssertValidCdt(res.Mesh);
            Assert.Equal(9, res.Mesh.Subsegments.Count);
            Assert.Contains(res.Mesh.Subsegments, s => ((s.A == 0 && s.B == 3) || (s.A == 3 && s.B == 0)) && s.Marker == 19);
            Assert.Equal(8, res.Mesh.Subsegments.Count(s => s.Marker == 7));
            Assert.True(res.Mesh.TryLocate(new Vector2d(0, 5), out int locTri));
            Assert.InRange(locTri, 0, res.Mesh.TriangleCount - 1);

            // Refine post-CDT output through QualityMesh2 (exercises Star/LeavingEdge downstream).
            var refined = new QualityMesh2 { MinAngle = 20 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, refined.Status);
            AssertValidCdt(refined.Mesh);

            // Direct kernel check: constrain an existing internal diagonal of a cocircular 8-gon, verify Seg[], leaving[], Star(), and lex-min fan.
            var octPts = new[] {
                new Vector2d(25, 0), new Vector2d(15, 20), new Vector2d(0, 25), new Vector2d(-15, 20),
                new Vector2d(-25, 0), new Vector2d(-15, -20), new Vector2d(0, -25), new Vector2d(15, -20)
            };
            var k = BuildKernelForPoints(octPts, DelaunayKernel2.DefaultSmallTieCap);
            // Pick any existing unconstrained interior edge of the oct-gon (not on the convex hull) and constrain it.
            int eChord = -1, chordU = -1, chordV = -1;
            for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                int f = k.H[e];
                if (f < e || k.IsGhost(e / 3) || k.IsGhost(f / 3)) continue;
                eChord = e; chordU = k.V[e]; chordV = k.V[e % 3 == 2 ? e - 2 : e + 1];
                break;
            }
            Assert.True(eChord >= 0);
            int segChord = k.NewConstraint(19);
            k.SetConstraint(eChord, segChord);
            // Constrain every hull-adjacent edge to verify boundary Join preserves Seg[o1], firstOutside, and o2.
            int hullSegCount = 0;
            for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                if (k.IsGhost(e / 3) || !k.IsGhost(k.H[e] / 3) || k.Seg[e] >= 0) continue;
                k.SetConstraint(e, k.NewConstraint(5));
                ++hullSegCount;
            }
            Assert.Equal(8, hullSegCount);

            Assert.Empty(k.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(k.LastConstrainedTieEdgeCount > 0);
            AssertAllLeavingValid(k);
            // Verify chord and all 8 outer hull edges retained their exact constraint status.
            int afterChord = FindEdgeVertexSafe(k, k.Point(chordU), k.Point(chordV), out _, out _);
            Assert.True(afterChord >= 0 && k.Seg[afterChord] == segChord, "constrained chord lost its constraint or was flipped");
            int afterHullSegs = 0;
            for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                if (!k.IsGhost(e / 3) && k.IsGhost(k.H[e] / 3) && k.Seg[e] >= 0) ++afterHullSegs;
            }
            Assert.Equal(8, afterHullSegs);
        }

        [Fact]
        public void CrossingVertex_InCocircularCell_PicksLexMinCoordinate_AndGrowsStartAt()
        {
            // Grid with many segment crossings exceeding initial N + 1.
            var input = MakeGridWithCrossings(20);
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            AssertValidCdt(res.Mesh);
            Assert.True(res.Mesh.Vertices.Count > input.Points.Count, "expected crossing vertices beyond N");

            // Five cocircular points on (x - 5)^2 + (y - 5)^2 = 25: {(0, 5), (2, 1), (8, 1), (10, 5), (8, 9)}.
            // Vertex (0, 5) is created as a segment crossing (highest vertex id >= N + 1, beyond initial startAt = N + 1)
            // yet is lexicographically smallest in (x, y), so the pentagon must fan from (0, 5).
            var crossInput = new ConstrainedMesh2Input();
            // Add an extra dummy crossing pair first so crossing vertex (0, 5) has id >= N + 1 (strictly >= startAt.Length = N + 1)!
            crossInput.Points.Add(new Vector2d(30, 0));  // 0
            crossInput.Points.Add(new Vector2d(32, 2));  // 1
            crossInput.Points.Add(new Vector2d(30, 2));  // 2
            crossInput.Points.Add(new Vector2d(32, 0));  // 3
            crossInput.Segments.Add(new Mesh2Segment(0, 1, 10));
            crossInput.Segments.Add(new Mesh2Segment(2, 3, 10));

            crossInput.Points.Add(new Vector2d(2, 1));   // 4 (on circle r=5, center (5,5))
            crossInput.Points.Add(new Vector2d(8, 1));   // 5 (on circle)
            crossInput.Points.Add(new Vector2d(10, 5));  // 6 (on circle)
            crossInput.Points.Add(new Vector2d(8, 9));   // 7 (on circle)
            crossInput.Points.Add(new Vector2d(-1, 7));  // 8 -> (-1, 7)-(3, -1) passes through (0, 5) and (2, 1)
            crossInput.Points.Add(new Vector2d(3, -1));  // 9
            crossInput.Points.Add(new Vector2d(-2, 4));  // 10 -> (-2, 4)-(10, 10) passes through (0, 5) and (8, 9)
            crossInput.Points.Add(new Vector2d(10, 10)); // 11
            crossInput.Segments.Add(new Mesh2Segment(8, 9, 1));
            crossInput.Segments.Add(new Mesh2Segment(10, 11, 2));

            var crossRes = new ConstrainedDelaunayMesh2().Compute(crossInput);
            Assert.Equal(Triangulation2Status.Success, crossRes.Status);
            AssertValidCdt(crossRes.Mesh);

            // In pentagon {(0,5), (2,1), (8,1), (10,5), (8,9)}, the unique lex-min fan from (0,5) must contain diagonals
            // (0,5)-(8,1) and (0,5)-(10,5), and must NOT contain non-lex diagonal (2,1)-(8,9) or (2,1)-(10,5).
            var tris = CanonicalTriangleSet(crossRes.Mesh);
            Assert.Contains(UndirEdgeKey(new Vector2d(0, 5), new Vector2d(8, 1)), EdgesOf(crossRes.Mesh));
            Assert.Contains(UndirEdgeKey(new Vector2d(0, 5), new Vector2d(10, 5)), EdgesOf(crossRes.Mesh));
            Assert.DoesNotContain(UndirEdgeKey(new Vector2d(2, 1), new Vector2d(8, 9)), EdgesOf(crossRes.Mesh));
            Assert.DoesNotContain(UndirEdgeKey(new Vector2d(2, 1), new Vector2d(10, 5)), EdgesOf(crossRes.Mesh));
            Assert.NotEmpty(tris);
        }

        static HashSet<string> EdgesOf(ConstrainedMesh2 m)
        {
            var edges = new HashSet<string>();
            for (int t = 0; t < m.Triangles.Count; ++t) {
                var tri = m.Triangles[t];
                edges.Add(UndirEdgeKey(m.Vertices[tri.a], m.Vertices[tri.b]));
                edges.Add(UndirEdgeKey(m.Vertices[tri.b], m.Vertices[tri.c]));
                edges.Add(UndirEdgeKey(m.Vertices[tri.c], m.Vertices[tri.a]));
            }
            return edges;
        }

        [Fact]
        public void SmallTiePath_MatchesDensePathSlotForSlot_AndGrowsTempOnLargeCircle()
        {
            var pts = new List<Vector2d>();
            ulong s = 0x2545F4914F6CDD1DUL;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int i = 0; i < 300; ++i)
                pts.Add(new Vector2d(10.0 + 80.0 * Next(), 10.0 + 80.0 * Next()));

            // Exact >128-point integer circle (R = 5525 has >128 exact integer points) to force EnsureTemp growth.
            const long R = 5525;
            long R2 = R * R;
            for (long a = 0; a <= R; ++a) {
                long rem = R2 - a * a;
                long b = (long)Math.Round(Math.Sqrt(rem));
                if (b * b == rem) {
                    pts.Add(new Vector2d(-50000.0 + a, 50000.0 + b));
                    if (a != 0) pts.Add(new Vector2d(-50000.0 - a, 50000.0 + b));
                    if (b != 0) pts.Add(new Vector2d(-50000.0 + a, 50000.0 - b));
                    if (a != 0 && b != 0) pts.Add(new Vector2d(-50000.0 - a, 50000.0 - b));
                }
            }
            var arr = pts.ToArray();

            void AddOuterSquareAndVerify(DelaunayKernel2 k)
            {
                // Constrain one hull-adjacent edge to ensure Seg[] survives small & dense paths identically.
                int e0 = FindEdgeVertexSafe(k, new Vector2d(-50000.0 + R, 50000.0), new Vector2d(-50000.0 + R - 1, 50000.0), out _, out _);
                if (e0 >= 0) k.SetConstraint(e0, k.NewConstraint(1));
            }

            var smallK = BuildKernelForPoints(arr, DelaunayKernel2.DefaultSmallTieCap);
            AddOuterSquareAndVerify(smallK);
            Assert.Empty(smallK.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(smallK.LastConstrainedCanonicalizeUsedSmallTiePath);
            Assert.True(smallK.LastConstrainedTieEdgeCount > 128);
            AssertAllLeavingValid(smallK);

            var denseK = BuildKernelForPoints(arr, smallTieCap: 0);
            AddOuterSquareAndVerify(denseK);
            Assert.Empty(denseK.VerifyAndCanonicalizeConstrainedTies());
            Assert.False(denseK.LastConstrainedCanonicalizeUsedSmallTiePath);
            Assert.Equal(smallK.LastConstrainedTieEdgeCount, denseK.LastConstrainedTieEdgeCount);
            AssertAllLeavingValid(denseK);

            var maxCapK = BuildKernelForPoints(arr, smallTieCap: int.MaxValue);
            AddOuterSquareAndVerify(maxCapK);
            Assert.Empty(maxCapK.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(maxCapK.LastConstrainedCanonicalizeUsedSmallTiePath);
            Assert.Equal(smallK.LastConstrainedTieEdgeCount, maxCapK.LastConstrainedTieEdgeCount);

            Assert.Equal(denseK.TriangleSlots, smallK.TriangleSlots);
            int slots3 = 3 * denseK.TriangleSlots;
            for (int i = 0; i < slots3; ++i) {
                Assert.Equal(denseK.V[i], smallK.V[i]);
                Assert.Equal(denseK.H[i], smallK.H[i]);
                Assert.Equal(denseK.Seg[i], smallK.Seg[i]);
                Assert.Equal(denseK.V[i], maxCapK.V[i]);
                Assert.Equal(denseK.H[i], maxCapK.H[i]);
                Assert.Equal(denseK.Seg[i], maxCapK.Seg[i]);
            }
            for (int u = 0; u < denseK.VertexCount; ++u)
                Assert.Equal(denseK.LeavingEdge(u), smallK.LeavingEdge(u));

            // Exact DefaultSmallTieCap (4096 vs 4097) switch boundary check: 65x65 grid = 4096 unit squares; +2 vertices = 4097.
            var pts4096 = new Vector2d[65 * 65];
            for (int j = 0, p = 0; j < 65; ++j)
                for (int i = 0; i < 65; ++i)
                    pts4096[p++] = new Vector2d(i, j);
            var k4096 = BuildKernelForPoints(pts4096, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Empty(k4096.VerifyAndCanonicalizeConstrainedTies());
            Assert.Equal(DelaunayKernel2.DefaultSmallTieCap, k4096.LastConstrainedTieEdgeCount);
            Assert.True(k4096.LastConstrainedCanonicalizeUsedSmallTiePath);

            var pts4097 = new Vector2d[pts4096.Length + 2];
            Array.Copy(pts4096, pts4097, pts4096.Length);
            pts4097[pts4096.Length] = new Vector2d(65, 0);
            pts4097[pts4096.Length + 1] = new Vector2d(65, 1);
            var k4097Default = BuildKernelForPoints(pts4097, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Empty(k4097Default.VerifyAndCanonicalizeConstrainedTies());
            Assert.Equal(DelaunayKernel2.DefaultSmallTieCap + 1, k4097Default.LastConstrainedTieEdgeCount);
            Assert.False(k4097Default.LastConstrainedCanonicalizeUsedSmallTiePath);

            var k4097SmallForced = BuildKernelForPoints(pts4097, smallTieCap: DelaunayKernel2.DefaultSmallTieCap + 2);
            Assert.Empty(k4097SmallForced.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(k4097SmallForced.LastConstrainedCanonicalizeUsedSmallTiePath);
            Assert.Equal(k4097Default.TriangleSlots, k4097SmallForced.TriangleSlots);
            for (int i = 0; i < 3 * k4097Default.TriangleSlots; ++i) {
                Assert.Equal(k4097Default.V[i], k4097SmallForced.V[i]);
                Assert.Equal(k4097Default.H[i], k4097SmallForced.H[i]);
                Assert.Equal(k4097Default.Seg[i], k4097SmallForced.Seg[i]);
            }
        }

        [Fact]
        public void RestoreDelaunay_ThenCanonicalize_ResolvesTiesCreatedByFlips()
        {
            // Square (0,0)-(10,0)-(10,10)-(0,10) (circumcircle center (5,5), r = sqrt(50) ~ 7.07) plus an exterior point (5,-5)
            // at distance 10 > 7.07 so the square remains an exact cocircular quad.
            var pts = new[] { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 10), new Vector2d(0, 10), new Vector2d(5, -5) };
            var k = BuildKernelForPoints(pts, DelaunayKernel2.DefaultSmallTieCap);

            // Flip the square's diagonal to non-lex (10,0)-(0,10) so edge (0,0)-(10,0) separates (0,0)-(10,0)-(0,10) and (10,0)-(0,0)-(5,-5).
            int eLex = FindEdgeVertexSafe(k, new Vector2d(0, 0), new Vector2d(10, 10), out _, out _);
            if (eLex >= 0) k.Flip(eLex, out _, out _);
            Assert.True(FindEdgeVertexSafe(k, new Vector2d(10, 0), new Vector2d(0, 10), out _, out _) >= 0);

            // Flip (0,0)-(10,0) into the non-Delaunay edge (5,-5)-(0,10).
            int eBot = FindEdgeVertexSafe(k, new Vector2d(0, 0), new Vector2d(10, 0), out _, out _);
            Assert.True(eBot >= 0);
            k.Flip(eBot, out _, out _);

            // Step 1: VerifyAndCanonicalizeConstrainedTies detects bad.Count > 0 (must not flip ties prematurely).
            var bad = k.VerifyAndCanonicalizeConstrainedTies();
            Assert.NotEmpty(bad);

            // Step 2: RestoreDelaunay fixes the invalid edge, leaving non-lex diagonal (10,0)-(0,10) as an exact tie.
            k.RestoreDelaunay(bad);
            Assert.True(FindEdgeVertexSafe(k, new Vector2d(10, 0), new Vector2d(0, 10), out _, out _) >= 0);

            // Step 3: Second VerifyAndCanonicalizeConstrainedTies pass canonicalizes the tie to lex-min diagonal (0,0)-(10,10).
            var stillBad = k.VerifyAndCanonicalizeConstrainedTies();
            Assert.Empty(stillBad);
            Assert.True(FindEdgeVertexSafe(k, new Vector2d(0, 0), new Vector2d(10, 10), out _, out _) >= 0, "second canonicalize pass did not flip to lex-min diagonal");
            Assert.True(FindEdgeVertexSafe(k, new Vector2d(10, 0), new Vector2d(0, 10), out _, out _) < 0);
            AssertAllLeavingValid(k);

            // Also verify result.Count == 0 short-circuits tie-component union-find allocation once a non-Delaunay edge is seen.
            var gridPtsList = new List<Vector2d> {
                new Vector2d(-100, -100), new Vector2d(200, -100), new Vector2d(210, 150), new Vector2d(-100, 150)
            };
            for (int j = 0; j < 32; ++j)
                for (int i = 0; i < 32; ++i)
                    gridPtsList.Add(new Vector2d(i, j));
            var gridPts = gridPtsList.ToArray();
            var probeK = BuildKernelForPoints(gridPts, smallTieCap: 0);
            int flipEdge = -1, tiesBefore = 0;
            for (int e = 0; e < 3 * probeK.TriangleSlots; ++e) {
                int f = probeK.H[e];
                int t = e / 3, t2 = f / 3;
                if (f < e || probeK.Seg[e] >= 0 || probeK.IsGhost(t) || probeK.IsGhost(t2)) continue;
                int a0 = probeK.V[e], b0 = probeK.V[e % 3 == 2 ? e - 2 : e + 1];
                int c0 = probeK.V[3 * t + (e % 3 + 2) % 3];
                int d0 = probeK.V[3 * t2 + (f % 3 + 2) % 3];
                int s = ExactPredicates.InCircle(probeK.Point(a0), probeK.Point(b0), probeK.Point(c0), probeK.Point(d0));
                if (s == 0) {
                    ++tiesBefore;
                } else if (ExactPredicates.Orient2d(probeK.Point(c0), probeK.Point(d0), probeK.Point(b0)) > 0
                        && ExactPredicates.Orient2d(probeK.Point(c0), probeK.Point(d0), probeK.Point(a0)) < 0) {
                    flipEdge = e;
                    break;
                }
            }
            Assert.True(flipEdge >= 0);

            // Verify result.Count == 0 at line 948 suppresses canonicalization when non-Delaunay edges exist AFTER a tie is seen:
            int lastConvexFlip = -1;
            bool sawTie = false;
            for (int e = 0; e < 3 * probeK.TriangleSlots; ++e) {
                int f = probeK.H[e];
                int t = e / 3, t2 = f / 3;
                if (f < e || probeK.Seg[e] >= 0 || probeK.IsGhost(t) || probeK.IsGhost(t2)) continue;
                int a0 = probeK.V[e], b0 = probeK.V[e % 3 == 2 ? e - 2 : e + 1];
                int c0 = probeK.V[3 * t + (e % 3 + 2) % 3];
                int d0 = probeK.V[3 * t2 + (f % 3 + 2) % 3];
                int s = ExactPredicates.InCircle(probeK.Point(a0), probeK.Point(b0), probeK.Point(c0), probeK.Point(d0));
                if (s == 0) {
                    sawTie = true;
                } else if (sawTie && ExactPredicates.Orient2d(probeK.Point(c0), probeK.Point(d0), probeK.Point(b0)) > 0
                        && ExactPredicates.Orient2d(probeK.Point(c0), probeK.Point(d0), probeK.Point(a0)) < 0) {
                    lastConvexFlip = e;
                }
            }
            Assert.True(lastConvexFlip >= 0);
            var kGuard = BuildKernelForPoints(gridPts, smallTieCap: 4096);
            kGuard.Flip(lastConvexFlip, out _, out _);
            Assert.NotEmpty(kGuard.VerifyAndCanonicalizeConstrainedTies());
            Assert.Equal(0, kGuard.LastConstrainedTieEdgeCount);

            // Also verify result.Count == 0 short-circuits tie-component union-find allocation once a non-Delaunay edge is seen.
            int cap = tiesBefore + 2;
            var kWarm = BuildKernelForPoints(gridPts, smallTieCap: cap);
            kWarm.Flip(flipEdge, out _, out _);
            Assert.NotEmpty(kWarm.VerifyAndCanonicalizeConstrainedTies());

            var kNoAlloc = BuildKernelForPoints(gridPts, smallTieCap: cap);
            kNoAlloc.Flip(flipEdge, out _, out _);
            long b0Alloc = GC.GetAllocatedBytesForCurrentThread();
            var detected = kNoAlloc.VerifyAndCanonicalizeConstrainedTies();
            long allocBytes = GC.GetAllocatedBytesForCurrentThread() - b0Alloc;
            Assert.NotEmpty(detected);
            // Skipping parent[slots] allocation (~8 KB on slots > 2000) keeps allocation well below one slots-sized array.
            Assert.True(allocBytes < 4 * probeK.TriangleSlots,
                $"expected result.Count == 0 guard to avoid allocating parent[{probeK.TriangleSlots}], allocated {allocBytes} bytes");
        }

        [Fact]
        public void BuilderCrossingRestore_CanonicalizesCocircularTies()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0, 0));
            input.Points.Add(new Vector2d(24, 0));
            input.Points.Add(new Vector2d(24, 10));
            input.Points.Add(new Vector2d(0, 10));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 1));
            // f-1/c crossing segments inside [0,10]x[0,10] + a cocircular integer subgrid in [12,20]x[2,8]
            int sStart = input.Points.Count;
            input.Points.Add(new Vector2d(5, 0));
            input.Points.Add(new Vector2d(1, 10));
            input.Points.Add(new Vector2d(7, 7));
            input.Points.Add(new Vector2d(0, 7));
            input.Points.Add(new Vector2d(3, 3));
            input.Points.Add(new Vector2d(8, 8));
            input.Segments.Add(new Mesh2Segment(sStart, sStart + 1, 2));
            input.Segments.Add(new Mesh2Segment(sStart + 2, sStart + 3, 2));
            input.Segments.Add(new Mesh2Segment(sStart + 4, sStart + 5, 2));

            for (int j = 2; j <= 8; ++j)
                for (int i = 12; i <= 20; ++i)
                    input.Points.Add(new Vector2d(i, j));

            var res = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            AssertValidCdt(res.Mesh);

            var edgeSet = new HashSet<string>();
            for (int t = 0; t < res.Mesh.Triangles.Count; ++t) {
                var tri = res.Mesh.Triangles[t];
                edgeSet.Add(UndirEdgeKey(res.Mesh.Vertices[tri.a], res.Mesh.Vertices[tri.b]));
                edgeSet.Add(UndirEdgeKey(res.Mesh.Vertices[tri.b], res.Mesh.Vertices[tri.c]));
                edgeSet.Add(UndirEdgeKey(res.Mesh.Vertices[tri.c], res.Mesh.Vertices[tri.a]));
            }
            for (int j = 2; j < 8; ++j)
                for (int i = 12; i < 20; ++i)
                    Assert.Contains(UndirEdgeKey(new Vector2d(i, j), new Vector2d(i + 1, j + 1)), edgeSet);

            // Also exercise Builder.Run()'s post-RestoreDelaunay canonicalization pass directly via SkipEarcutRestoreForTests:
            // a segment crossing >64 edges across a 70x8 grid triggers RecoverEdgeCavity, whose earcut leaves non-Delaunay
            // edges at Builder.Run():625 when earcut restore is skipped, forcing RestoreDelaunay(bad) + second canonicalize pass.
            var earInput = new ConstrainedMesh2Input();
            for (int j = 0; j <= 8; ++j)
                for (int i = 0; i <= 70; ++i)
                    earInput.Points.Add(new Vector2d(i, j));
            earInput.Rings.Add(new Mesh2Ring(new[] { 0, 70, 9 * 71 - 1, 8 * 71 }, false, 1));
            int pA = earInput.Points.Count;
            earInput.Points.Add(new Vector2d(0.2, 0.3));
            earInput.Points.Add(new Vector2d(69.8, 7.7));
            earInput.Segments.Add(new Mesh2Segment(pA, pA + 1, 2));

            ConstrainedTriangulation2Result earRes;
            DelaunayKernel2.SkipEarcutRestoreForTests = true;
            try {
                earRes = new ConstrainedDelaunayMesh2().Compute(earInput);
            } finally {
                DelaunayKernel2.SkipEarcutRestoreForTests = false;
            }
            Assert.Equal(Triangulation2Status.Success, earRes.Status);
            AssertValidCdt(earRes.Mesh);
            var normalRes = new ConstrainedDelaunayMesh2().Compute(earInput);
            Assert.True(CanonicalTriangleSet(normalRes.Mesh).SetEquals(CanonicalTriangleSet(earRes.Mesh)),
                "post-RestoreDelaunay canonicalization pass did not produce canonical triangles");
        }

        [Fact]
        public void InputPermutation_Reuse_AndConcurrency_AreInvariantAndDeterministic()
        {
            var baseInput = MakeGridWithCrossings(24);
            var mesher = new ConstrainedDelaunayMesh2();
            var baseline = mesher.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, baseline.Status);
            AssertValidCdt(baseline.Mesh);
            var expectedSet = CanonicalTriangleSet(baseline.Mesh);

            // Input permutation invariance: shuffle point indices and remap segments.
            int n = baseInput.Points.Count;
            var perm = Enumerable.Range(0, n).ToArray();
            var rng = new Random(2557);
            for (int i = n - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (perm[i], perm[j]) = (perm[j], perm[i]);
            }
            var inv = new int[n];
            for (int i = 0; i < n; ++i) inv[perm[i]] = i;

            var permutedInput = new ConstrainedMesh2Input();
            for (int i = 0; i < n; ++i) permutedInput.Points.Add(baseInput.Points[perm[i]]);
            foreach (var seg in baseInput.Segments)
                permutedInput.Segments.Add(new Mesh2Segment(inv[seg.A], inv[seg.B], seg.Marker, seg.Locked));

            // Reuse same ConstrainedDelaunayMesh2 instance across inputs, then return to baseInput.
            var permRes = mesher.Compute(permutedInput);
            Assert.Equal(Triangulation2Status.Success, permRes.Status);
            AssertValidCdt(permRes.Mesh);
            Assert.True(expectedSet.SetEquals(CanonicalTriangleSet(permRes.Mesh)), "input permutation changed canonical triangles");

            var reusedBase = mesher.Compute(baseInput);
            Assert.Equal(MemoryCompactionHash.Of(baseline), MemoryCompactionHash.Of(reusedBase));

            // Concurrent runs are bit-identical.
            // (blocking on the tasks, not `async Task`: the continuation of an async test queues behind the synchronous tests on xunit's synchronization context, 26 s beside the quad tests for 0.5 s of work, #2752)
            var dcInput = MakeGridInRing(130);
            ulong expectedDcHash = MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2().Compute(dcInput));
            var hashes = Task.WhenAll(Enumerable.Range(0, 4).Select(_ => Task.Run(() =>
                MemoryCompactionHash.Of(new ConstrainedDelaunayMesh2 { MaxThreads = 2 }.Compute(dcInput))))).GetAwaiter().GetResult();
            foreach (var h in hashes) Assert.Equal(expectedDcHash, h);
        }

        [Fact]
        public void SimilarityAll2D_PreservesCanonicalTieGeometry_AndPowerOfTwoIsBitIdentical()
        {
            var baseIn = new ConstrainedMesh2Input();
            for (int j = 0; j <= 8; ++j)
                for (int i = 0; i <= 8; ++i)
                    baseIn.Points.Add(new Vector2d(i * 4.0, j * 4.0));
            // Add segments forming crossings + constrained outer ring + hole + region inside a cocircular grid.
            baseIn.Rings.Add(new Mesh2Ring(new[] { 0, 8, 80, 72 }, false, 1));
            baseIn.Segments.Add(new Mesh2Segment(2, 78, 2));
            baseIn.Segments.Add(new Mesh2Segment(18, 62, 3));
            baseIn.HoleSeeds.Add(new Vector2d(26.0, 26.0));
            baseIn.Regions.Add(Mesh2Region.BySeed(new Vector2d(6.0, 6.0), 5));

            static double MeshAreaByLabel(ConstrainedMesh2 mesh, int? label)
            {
                double a2 = 0;
                for (int t = 0; t < mesh.Triangles.Count; ++t) {
                    if (label.HasValue && mesh.TriangleLabels[t] != label.Value) continue;
                    var tri = mesh.Triangles[t];
                    var a = mesh.Vertices[tri.a]; var b = mesh.Vertices[tri.b]; var c = mesh.Vertices[tri.c];
                    a2 += (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                }
                return 0.5 * a2;
            }

            foreach (bool useDc in new[] { false, true }) {
                var baseRes = new ConstrainedDelaunayMesh2 { DivideAndConquer = useDc, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(baseIn);
                Assert.Equal(Triangulation2Status.Success, baseRes.Status);
                AssertValidCdt(baseRes.Mesh);
                double baseTotalArea = MeshAreaByLabel(baseRes.Mesh, null);
                double baseRegArea = MeshAreaByLabel(baseRes.Mesh, 5);
                Assert.True(baseTotalArea > 0 && baseRegArea > 0);

                foreach (var sim in Similarity.All2D()) {
                    var tx = new ConstrainedMesh2Input();
                    foreach (var p in baseIn.Points) tx.Points.Add(sim.Apply2d(p));
                    foreach (var r in baseIn.Rings) tx.Rings.Add(r);
                    foreach (var s in baseIn.Segments) tx.Segments.Add(new Mesh2Segment(s.A, s.B, s.Marker, s.Locked));
                    foreach (var h in baseIn.HoleSeeds) tx.HoleSeeds.Add(sim.Apply2d(h));
                    foreach (var g in baseIn.Regions) tx.Regions.Add(Mesh2Region.BySeed(sim.Apply2d(g.Seed), g.Label));

                    var r1 = new ConstrainedDelaunayMesh2 { DivideAndConquer = useDc, ParallelMinPoints = 4, MaxThreads = 1 }.Compute(tx);
                    var r4 = new ConstrainedDelaunayMesh2 { DivideAndConquer = useDc, ParallelMinPoints = 4, MaxThreads = 4 }.Compute(tx);
                    Assert.Equal(Triangulation2Status.Success, r4.Status);
                    Assert.Equal(MemoryCompactionHash.Of(r1), MemoryCompactionHash.Of(r4));
                    AssertValidCdt(r4.Mesh);

                    double s2 = sim.Scale * sim.Scale;
                    Assert.True(Math.Abs(MeshAreaByLabel(r4.Mesh, null) - baseTotalArea * s2) <= 1e-6 * baseTotalArea * s2, $"{sim.Name} total area");
                    Assert.True(Math.Abs(MeshAreaByLabel(r4.Mesh, 5) - baseRegArea * s2) <= 1e-6 * baseRegArea * s2, $"{sim.Name} region area");

                    if (sim.IsExact) {
                        Assert.Equal(baseRes.Mesh.Vertices.Count, r4.Mesh.Vertices.Count);
                        Assert.Equal(baseRes.Mesh.Triangles, r4.Mesh.Triangles);
                        Assert.Equal(baseRes.Mesh.TriangleLabels, r4.Mesh.TriangleLabels);
                        Assert.Equal(baseRes.Mesh.InputToVertex, r4.Mesh.InputToVertex);
                        for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                            var exp = sim.Apply2d(baseRes.Mesh.Vertices[i]);
                            Assert.Equal(BitConverter.DoubleToInt64Bits(exp.x), BitConverter.DoubleToInt64Bits(r4.Mesh.Vertices[i].x));
                            Assert.Equal(BitConverter.DoubleToInt64Bits(exp.y), BitConverter.DoubleToInt64Bits(r4.Mesh.Vertices[i].y));
                        }
                        Assert.Equal(baseRes.Mesh.Subsegments.Count, r4.Mesh.Subsegments.Count);
                        for (int i = 0; i < baseRes.Mesh.Subsegments.Count; ++i) {
                            Assert.Equal(baseRes.Mesh.Subsegments[i].A, r4.Mesh.Subsegments[i].A);
                            Assert.Equal(baseRes.Mesh.Subsegments[i].B, r4.Mesh.Subsegments[i].B);
                            Assert.Equal(baseRes.Mesh.Subsegments[i].Marker, r4.Mesh.Subsegments[i].Marker);
                            Assert.Equal(baseRes.Mesh.Subsegments[i].Locked, r4.Mesh.Subsegments[i].Locked);
                        }
                    }
                }
            }
        }

        [Fact]
        public void SmallTiePath_CleansMarks_IsIdempotent_AndHandlesStampWraparound()
        {
            // 5x5 grid (16 tie edges, 32 grid triangles) plus jittered exterior points (non-tie triangles whose
            // Build() marks stay in mark[] unless Array.Clear runs on stamp wraparound).
            var ptsList = new List<Vector2d>();
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i)
                    ptsList.Add(new Vector2d(i, j));
            for (int i = 0; i < 12; ++i)
                ptsList.Add(new Vector2d(-2.3 - i * 0.71, 0.13 * i * i - 1.5));
            var arr = ptsList.ToArray();

            static void AssertKernelsSlotIdentical(DelaunayKernel2 expected, DelaunayKernel2 actual)
            {
                Assert.Equal(expected.TriangleSlots, actual.TriangleSlots);
                int n3 = 3 * expected.TriangleSlots;
                for (int i = 0; i < n3; ++i) {
                    Assert.Equal(expected.V[i], actual.V[i]);
                    Assert.Equal(expected.H[i], actual.H[i]);
                    Assert.Equal(expected.Seg[i], actual.Seg[i]);
                }
            }

            var baseline = BuildKernelForPoints(arr, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Empty(baseline.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(baseline.LastConstrainedCanonicalizeUsedSmallTiePath);
            int baseTies = baseline.LastConstrainedTieEdgeCount;
            Assert.Equal(16, baseTies);
            Assert.False(baseline.HasMarkAboveStampForTests(), "VerifyAndCanonicalizeConstrainedTies left negative or out-of-range marks");

            // Repeat call on the same kernel must stay idempotent and leave mark[] clean.
            var kRepeat = BuildKernelForPoints(arr, DelaunayKernel2.DefaultSmallTieCap);
            Assert.Empty(kRepeat.VerifyAndCanonicalizeConstrainedTies());
            Assert.Empty(kRepeat.VerifyAndCanonicalizeConstrainedTies());
            Assert.True(kRepeat.LastConstrainedCanonicalizeUsedSmallTiePath);
            Assert.Equal(baseTies, kRepeat.LastConstrainedTieEdgeCount);
            Assert.False(kRepeat.HasMarkAboveStampForTests(), "second VerifyAndCanonicalizeConstrainedTies left stray marks");
            AssertKernelsSlotIdentical(baseline, kRepeat);

            // Force stamp wraparound right at CanonicalizeSmallTiesConstrained entry (int.MaxValue - 1 and int.MaxValue).
            foreach (int canonStamp in new[] { int.MaxValue - 1, int.MaxValue }) {
                var kWrap = BuildKernelForPoints(arr, DelaunayKernel2.DefaultSmallTieCap);
                kWrap.StampForTests = canonStamp;
                Assert.Empty(kWrap.VerifyAndCanonicalizeConstrainedTies());
                Assert.True(kWrap.LastConstrainedCanonicalizeUsedSmallTiePath);
                Assert.Equal(baseTies, kWrap.LastConstrainedTieEdgeCount);
                Assert.Equal(1, kWrap.StampForTests);
                Assert.False(kWrap.HasMarkAboveStampForTests(),
                    $"CanonicalizeSmallTiesConstrained left stray or negative marks on stamp wraparound (canonStamp={canonStamp})");
                AssertKernelsSlotIdentical(baseline, kWrap);
            }
        }
    }
}
