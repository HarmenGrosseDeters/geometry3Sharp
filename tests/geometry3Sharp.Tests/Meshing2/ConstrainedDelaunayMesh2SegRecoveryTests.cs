using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the M2 segment-recovery and walk hot-path optimizations (#2220 Lever M2):
    /// <see cref="DelaunayKernel2"/> (<c>Flip</c>, <c>FindEdge</c>, <c>RecoverEdgeSloan</c> k==1 fast path and flat ring buffer,
    /// <c>RestoreDelaunayPending</c> flat stack and inline ghost check) and <see cref="ConstrainedDelaunayMesh2.Builder"/>
    /// (<c>InsertPiece</c> spoke-cached star walk, hoisted piece tolerance, and exact power-of-two <c>Scaled</c>).
    /// </summary>
    public class ConstrainedDelaunayMesh2SegRecoveryTests
    {
        static void AssertValidConstrainedMesh(ConstrainedMesh2 m)
        {
            Assert.NotNull(m);
            Assert.True(m.Triangles.Count > 0);
            for (int i = 0; i < m.Vertices.Count; ++i) {
                var p = m.Vertices[i];
                Assert.True(!double.IsNaN(p.x) && !double.IsInfinity(p.x) && !double.IsNaN(p.y) && !double.IsInfinity(p.y));
            }
            for (int t = 0; t < m.Triangles.Count; ++t) {
                var tri = m.Triangles[t];
                Assert.True(ExactPredicates.Orient2d(m.Vertices[tri.a], m.Vertices[tri.b], m.Vertices[tri.c]) > 0,
                    $"Triangle {t} is not positively oriented");
                var nb = m.Neighbours[t];
                int[] ns = { nb.a, nb.b, nb.c };
                for (int j = 0; j < 3; ++j) {
                    int nt = ns[j];
                    if (nt < 0) continue;
                    Assert.InRange(nt, 0, m.Triangles.Count - 1);
                    var nnb = m.Neighbours[nt];
                    Assert.True(nnb.a == t || nnb.b == t || nnb.c == t, $"Neighbour link {t} -> {nt} is not symmetric");
                }
            }
        }

        [Fact]
        public void ScaleWithFactor_BitIdenticalToExactScaleB_AcrossShiftsAndEdgeValues()
        {
            int[] shifts = { -2000, -1074, -1024, -1023, -1022, -1021, -512, -53, -1, 0, 1, 53, 512, 1022, 1023, 1024, 2000 };
            double[] values = {
                0.0, -0.0,
                double.Epsilon, -double.Epsilon,
                1e-315, -1e-315,
                BitConverter.Int64BitsToDouble(1L << 52),        // smallest positive normal 2^-1022
                -BitConverter.Int64BitsToDouble(1L << 52),
                BitConverter.Int64BitsToDouble((1L << 52) - 1),  // largest subnormal
                1.0, -1.0, 1.5, -1.5, Math.PI, -Math.PI,
                1e-100, -1e-100, 1e100, -1e100,
                double.MaxValue, double.MinValue,
                double.PositiveInfinity, double.NegativeInfinity,
                double.NaN
            };

            foreach (int sh in shifts) {
                double factor = ConstrainedDelaunayMesh2.Builder.ScaleFactorForShift(sh);
                if (sh >= -1022 && sh <= 1023) Assert.True(factor > 0 && !double.IsInfinity(factor));
                else Assert.Equal(0.0, factor);

                foreach (double d in values) {
                    double expected = ExactPoint3.ScaleB(d, sh);
                    double actual = ConstrainedDelaunayMesh2.Builder.ScaleWithFactor(d, sh, factor);
                    if (double.IsNaN(expected)) {
                        Assert.True(double.IsNaN(actual));
                    } else {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expected), BitConverter.DoubleToInt64Bits(actual));
                    }
                }
            }
        }

        [Fact]
        public void RecoverEdgeSloan_SingleEdgeFastPath_NormalAndReversed_ProducesValidLeavingAndDelaunay()
        {
            // Convex quad: recover single crossed edge (k == 1) in both orientations (c==u,d==w and c==w,d==u).
            for (int dir = 0; dir < 2; ++dir) {
                var pts = new[] {
                    new Vector2d(0, 0),
                    new Vector2d(2, 0.01),
                    new Vector2d(2, 2),
                    new Vector2d(0, 1.99)
                };
                var order = DelaunayKernel2.InsertionOrder(pts);
                var perm = new Vector2d[pts.Length];
                var rank = new int[pts.Length];
                for (int r = 0; r < pts.Length; ++r) { perm[r] = pts[order[r]]; rank[order[r]] = r; }
                var k = new DelaunayKernel2(perm, order);
                Assert.True(k.Build(default));
                k.BeginConstraints();

                int v0 = rank[0], v1 = rank[1], v2 = rank[2], v3 = rank[3];
                int u, w, crossedHe;
                int diag02 = k.FindEdge(v0, v2);
                if (diag02 >= 0) {
                    u = dir == 0 ? v1 : v3;
                    w = dir == 0 ? v3 : v1;
                    // Pass the same half-edge for both directions so dir==0 exercises (c==u, d==w) and dir==1 exercises (c==w, d==u).
                    crossedHe = diag02;
                } else {
                    int diag13 = k.FindEdge(v1, v3);
                    Assert.True(diag13 >= 0);
                    u = dir == 0 ? v0 : v2;
                    w = dir == 0 ? v2 : v0;
                    crossedHe = diag13;
                }

                int cVertex = k.V[crossedHe % 3 == 0 ? crossedHe + 2 : crossedHe - 1];
                int expectedCLeaving = 3 * (k.H[crossedHe] / 3) + 2;
                int he = k.RecoverEdge(u, w, new List<int> { crossedHe });
                Assert.True(he >= 0);
                Assert.Equal(u, k.V[he]);
                Assert.Equal(w, k.V[he % 3 == 2 ? he - 2 : he + 1]);
                Assert.Equal(he, k.FindEdge(u, w));
                // Verify Flip preserved the exact final leaving[] writes of Touch(t); Touch(t2):
                // Touch(t2) overwrites leaving[c] to 3*t2 + 2 (not 3*t).
                Assert.Equal(expectedCLeaving, k.LeavingEdge(cVertex));
                foreach (int v in new[] { v0, v1, v2, v3 }) {
                    int le = k.LeavingEdge(v);
                    Assert.True(le >= 0 && k.V[le] == v, $"Invalid leaving edge for vertex {v}");
                }
            }
        }

        [Fact]
        public void RecoverEdgeSloan_ExactInitial64Capacity_WrapsRingBufferCleanly()
        {
            // Narrow corridor with 65 alternating top/bottom vertices (x = 1..65, y = +/-0.5) plus endpoints at (0,0) and (66,0).
            // Every consecutive zigzag edge is strictly Delaunay, so u->w crosses exactly k == 64 == sloanHeBuf.Length edges,
            // forcing qTail = k & mask == 0 on initial load and immediate ring wraparound when flipped diagonals re-cross u->w.
            var pts = new Vector2d[67];
            pts[0] = new Vector2d(0.0, 0.0);
            for (int i = 1; i <= 65; ++i)
                pts[i] = new Vector2d(i, (i & 1) == 1 ? 0.5 : -0.5);
            // Reflex kink at i=1,3 makes the initial quad (1, 2, u, 3) non-convex so edge 1-2 must re-enqueue into qHe[qTail],
            // testing qTail = k & mask == 0 wraparound when k == 64 == sloanHeBuf.Length.
            pts[1] = new Vector2d(1.0, 0.05);
            pts[3] = new Vector2d(3.0, 0.8);
            pts[66] = new Vector2d(66.0, 0.0);

            var order = DelaunayKernel2.InsertionOrder(pts);
            var perm = new Vector2d[pts.Length];
            var rank = new int[pts.Length];
            for (int r = 0; r < pts.Length; ++r) { perm[r] = pts[order[r]]; rank[order[r]] = r; }
            var k = new DelaunayKernel2(perm, order);
            Assert.True(k.Build(default));
            k.BeginConstraints();

            int u = rank[0], w = rank[66];
            int h = -1;
            foreach (int e in k.Star(u)) {
                if (k.IsGhost(e / 3)) continue;
                int e1 = e % 3 == 2 ? e - 2 : e + 1;
                int e2 = e % 3 == 0 ? e + 2 : e - 1;
                if (k.OrientV(u, w, k.V[e1]) < 0 && k.OrientV(u, w, k.V[e2]) > 0) { h = e1; break; }
            }
            Assert.True(h >= 0);
            var crossed = new List<int>();
            while (true) {
                crossed.Add(h);
                int g = k.H[h];
                int g1 = g % 3 == 2 ? g - 2 : g + 1;
                int g2 = g % 3 == 0 ? g + 2 : g - 1;
                int v = k.V[g2];
                if (v == w) break;
                int ov = k.OrientV(u, w, v);
                Assert.NotEqual(0, ov);
                h = ov > 0 ? g1 : g2;
            }
            Assert.Equal(64, crossed.Count);

            int edge = k.RecoverEdge(u, w, crossed);
            Assert.True(edge >= 0);
            Assert.Equal(u, k.V[edge]);
            Assert.Equal(w, k.V[edge % 3 == 2 ? edge - 2 : edge + 1]);
            k.SetConstraint(edge, k.NewConstraint(0));
            Assert.Empty(k.NonDelaunayEdges());
        }

        [Fact]
        public void RecoverEdgeSloan_ExceedsInitial64RingAndRestoreCapacity_MatchesEarcut()
        {
            // Deep comb/bundle forcing k > 64 (triggers EnsureSloanCapacity resize + ring wraparound + GrowRestore > 64).
            var input = ConstrainedDelaunayMesh2BundleTests.DeepReflexCavityWithHangingSpurs(140);
            ConstrainedTriangulation2Result sloan, earcut;
            DelaunayKernel2.CavityEarcutThresholdForTests = 512;
            try { sloan = new ConstrainedDelaunayMesh2().Compute(input); }
            finally { DelaunayKernel2.CavityEarcutThresholdForTests = 0; }

            DelaunayKernel2.CavityEarcutThresholdForTests = -1;
            try { earcut = new ConstrainedDelaunayMesh2().Compute(input); }
            finally { DelaunayKernel2.CavityEarcutThresholdForTests = 0; }

            Assert.Equal(Triangulation2Status.Success, sloan.Status);
            Assert.Equal(Triangulation2Status.Success, earcut.Status);
            AssertValidConstrainedMesh(sloan.Mesh);
            Assert.Equal(earcut.Mesh.Vertices.Count, sloan.Mesh.Vertices.Count);
            Assert.Equal(earcut.Mesh.Triangles.Count, sloan.Mesh.Triangles.Count);
            Assert.Equal(earcut.Mesh.Subsegments.Count, sloan.Mesh.Subsegments.Count);
        }

        static ConstrainedMesh2Input BuildMixedHullCrossingAndToleranceCase()
        {
            var input = new ConstrainedMesh2Input();
            int AddPt(Vector2d p) { int id = input.Points.Count; input.Points.Add(p); return id; }

            // Outer convex ring (hull vertices whose stars interleave ghost & real triangles)
            int nRing = 16;
            int[] ring = new int[nRing];
            for (int i = 0; i < nRing; ++i) {
                double a = 2.0 * Math.PI * i / nRing;
                ring[i] = AddPt(new Vector2d(10.0 * Math.Cos(a), 10.0 * Math.Sin(a)));
            }
            input.Rings.Add(new Mesh2Ring(ring, hole: false, marker: 1));

            // Interior points + collinear + near-tolerance points
            var rng = new Random(222004);
            var interior = new List<int>();
            for (int i = 0; i < 80; ++i) {
                double x = (rng.NextDouble() - 0.5) * 14.0;
                double y = (rng.NextDouble() - 0.5) * 14.0;
                if (x * x + y * y < 81.0)
                    interior.Add(AddPt(new Vector2d(x, y)));
            }
            AddPt(new Vector2d(0.0, 0.0));
            AddPt(new Vector2d(1e-13, 3.0));
            AddPt(new Vector2d(-1e-13, -3.0));

            // Hull-to-hull crossing chords and long multi-edge diagonals
            input.Segments.Add(new Mesh2Segment(ring[0], ring[8], 2));
            input.Segments.Add(new Mesh2Segment(ring[2], ring[10], 3));
            input.Segments.Add(new Mesh2Segment(ring[4], ring[12], 4));
            input.Segments.Add(new Mesh2Segment(ring[1], ring[11], 5));
            input.Segments.Add(new Mesh2Segment(ring[5], ring[14], 6));
            for (int i = 0; i + 7 < interior.Count; i += 7)
                input.Segments.Add(new Mesh2Segment(interior[i], interior[i + 5], 7));
            return input;
        }

        [Fact]
        public void InsertPiece_SpokeCacheAcrossGhosts_Crossings_AndToleranceSplits_ValidAndDeterministic()
        {
            var input = BuildMixedHullCrossingAndToleranceCase();
            var mesher = new ConstrainedDelaunayMesh2 { ResolveCrossings = true };
            var r1 = mesher.Compute(input);
            var r2 = mesher.Compute(input);

            Assert.Equal(Triangulation2Status.Success, r1.Status);
            AssertValidConstrainedMesh(r1.Mesh);
            Assert.True(r1.Mesh.Subsegments.Count >= 22);
            // The two near-tolerance vertices (1e-13, 3) and (-1e-13, -3) lie within AutoTolerance of vertical chord
            // ring[4]=(0,10) -> ring[12]=(0,-10) and must be captured onto a subsegment by WithinPieceTolerance.
            // Platform-independent structure pins (the 16-gon ring uses Math.Cos/Sin so raw crossing coords vary by a few ULPs across libm/OS):
            // 99 input points (16 ring + 80 interior + origin + 2 near-tolerance points), V = 154, T = 2*V - 2 - 16 = 290, S = 147.
            Assert.Equal(99, input.Points.Count);
            Assert.Equal(154, r1.Mesh.Vertices.Count);
            Assert.Equal(290, r1.Mesh.Triangles.Count);
            Assert.Equal(147, r1.Mesh.Subsegments.Count);
            Assert.Equal(input.Points.Count, r1.Mesh.InputToVertex.Count);
            for (int i = 0; i < input.Points.Count; ++i)
                Assert.Equal(i, r1.Mesh.InputToVertex[i]);

            int originV = r1.Mesh.InputToVertex[input.Points.Count - 3];
            int nearV1 = r1.Mesh.InputToVertex[input.Points.Count - 2];
            int nearV2 = r1.Mesh.InputToVertex[input.Points.Count - 1];
            var byMarker = new int[8];
            var originMarkers = new HashSet<int>();
            bool found1 = false, found2 = false;
            foreach (var s in r1.Mesh.Subsegments) {
                Assert.InRange(s.Marker, 1, 7);
                byMarker[s.Marker]++;
                if (s.A == originV || s.B == originV) originMarkers.Add(s.Marker);
                if (s.A == nearV1 || s.B == nearV1) { found1 = true; Assert.Equal(4, s.Marker); }
                if (s.A == nearV2 || s.B == nearV2) { found2 = true; Assert.Equal(4, s.Marker); }
            }
            Assert.True(found1 && found2, "Near-tolerance vertices must split the vertical chord");
            Assert.Equal(new[] { 0, 16, 11, 11, 11, 6, 9, 83 }, byMarker);
            Assert.True(originMarkers.SetEquals(new[] { 2, 3, 4 }), "Origin vertex must lie on crossing chords 2, 3, and 4");

            Assert.Equal(MemoryCompactionHash.Of(r1), MemoryCompactionHash.Of(r2));
        }

        [Fact]
        public void SegRecovery_SimilarityInvariance_AndReuseAcrossExtremeScales()
        {
            var baseInput = BuildMixedHullCrossingAndToleranceCase();
            var baseRes = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, baseRes.Status);
            AssertValidConstrainedMesh(baseRes.Mesh);

            double MeshArea(ConstrainedMesh2 m)
            {
                double sum = 0;
                foreach (var t in m.Triangles) {
                    var a = m.Vertices[t.a]; var b = m.Vertices[t.b]; var c = m.Vertices[t.c];
                    sum += 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                }
                return sum;
            }
            double RingArea(IReadOnlyList<Vector2d> pts, int count)
            {
                // Shift by pts[0] so large translations (e.g. UTM +1e6) do not lose precision in shoelace area.
                double x0 = pts[0].x, y0 = pts[0].y, sum = 0;
                for (int i = 1; i + 1 < count; ++i) {
                    sum += 0.5 * ((pts[i].x - x0) * (pts[i + 1].y - y0) - (pts[i].y - y0) * (pts[i + 1].x - x0));
                }
                return Math.Abs(sum);
            }

            foreach (var sim in Similarity.All2D()) {
                var tx = new ConstrainedMesh2Input();
                for (int i = 0; i < baseInput.Points.Count; ++i) {
                    var q = sim.Apply(new Vector3d(baseInput.Points[i].x, baseInput.Points[i].y, 0.0));
                    tx.Points.Add(new Vector2d(q.x, q.y));
                }
                foreach (var ring in baseInput.Rings)
                    tx.Rings.Add(ring);
                foreach (var seg in baseInput.Segments)
                    tx.Segments.Add(new Mesh2Segment(seg.A, seg.B, seg.Marker));

                var res = new ConstrainedDelaunayMesh2 { ResolveCrossings = true }.Compute(tx);
                Assert.Equal(Triangulation2Status.Success, res.Status);
                AssertValidConstrainedMesh(res.Mesh);
                double area = MeshArea(res.Mesh);
                double ringArea = RingArea(tx.Points, 16);
                Assert.InRange(area, ringArea * (1.0 - 1e-9), ringArea * (1.0 + 1e-9));
                if (sim.IsExact) {
                    Assert.Equal(baseRes.Mesh.Vertices.Count, res.Mesh.Vertices.Count);
                    Assert.Equal(baseRes.Mesh.Triangles.Count, res.Mesh.Triangles.Count);
                    Assert.Equal(baseRes.Mesh.Subsegments.Count, res.Mesh.Subsegments.Count);
                    Assert.Equal(baseRes.Mesh.InputToVertex, res.Mesh.InputToVertex);
                    Assert.Equal(baseRes.Mesh.Triangles, res.Mesh.Triangles);
                    for (int i = 0; i < baseRes.Mesh.Subsegments.Count; ++i) {
                        var bs = baseRes.Mesh.Subsegments[i];
                        var rs = res.Mesh.Subsegments[i];
                        Assert.Equal(bs.A, rs.A);
                        Assert.Equal(bs.B, rs.B);
                        Assert.Equal(bs.Marker, rs.Marker);
                    }
                    for (int i = 0; i < baseRes.Mesh.Vertices.Count; ++i) {
                        var expV = sim.Apply2d(baseRes.Mesh.Vertices[i]);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expV.x), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(expV.y), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[i].y));
                    }
                }
            }

            // Reuse A -> extreme tiny scale B (shift > 1023 fallback) -> large comb C -> A must match fresh A bit-for-bit.
            var reused = new ConstrainedDelaunayMesh2 { ResolveCrossings = true };
            var rA1 = reused.Compute(baseInput);

            foreach (double s in new[] { 1e-305, 1e-310 }) {
                var tiny = new ConstrainedMesh2Input();
                tiny.Points.Add(new Vector2d(0, 0));
                tiny.Points.Add(new Vector2d(10 * s, 0));
                tiny.Points.Add(new Vector2d(10 * s, 10 * s));
                tiny.Points.Add(new Vector2d(0, 10 * s));
                tiny.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
                tiny.Segments.Add(new Mesh2Segment(0, 2));
                tiny.Segments.Add(new Mesh2Segment(1, 3));
                var rTiny = reused.Compute(tiny);
                Assert.Equal(Triangulation2Status.Success, rTiny.Status);
                AssertValidConstrainedMesh(rTiny.Mesh);
            }

            var comb = ConstrainedDelaunayMesh2BundleTests.DeepReflexCavityWithHangingSpurs(90);
            var rComb = reused.Compute(comb);
            Assert.Equal(Triangulation2Status.Success, rComb.Status);
            AssertValidConstrainedMesh(rComb.Mesh);

            var rA2 = reused.Compute(baseInput);
            Assert.Equal(MemoryCompactionHash.Of(baseRes), MemoryCompactionHash.Of(rA1));
            Assert.Equal(MemoryCompactionHash.Of(baseRes), MemoryCompactionHash.Of(rA2));

            // Reuse QualityMesh2 (exercises Flip/FindEdge/RestoreDelaunayPending through refinement too).
            var qm = new QualityMesh2 { MinAngle = 25, ResolveCrossings = true };
            var qFresh = new QualityMesh2 { MinAngle = 25, ResolveCrossings = true }.Compute(baseInput);
            var q1 = qm.Compute(baseInput);
            _ = qm.Compute(comb);
            var q2 = qm.Compute(baseInput);
            Assert.Equal(Triangulation2Status.Success, qFresh.Status);
            AssertValidConstrainedMesh(qFresh.Mesh);
            Assert.Equal(MemoryCompactionHash.Of(qFresh), MemoryCompactionHash.Of(q1));
            Assert.Equal(MemoryCompactionHash.Of(qFresh), MemoryCompactionHash.Of(q2));
        }
    }
}
