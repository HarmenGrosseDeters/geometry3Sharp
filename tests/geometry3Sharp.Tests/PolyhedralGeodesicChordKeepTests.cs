using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The chord rule of GEODESICS_PROOFS.md A.11 (#2208): at WindowLimit a reached vertex whose value is at most cEps above the straight distance
    /// to the nearest source is kept, also where the keep test fails (thin strips, where the windows' xi grows to the strip's length).
    /// Only the public API here, so the tests also run against the base library (where the strips keep almost nothing).
    /// </summary>
    public class PolyhedralGeodesicChordKeepTests
    {
        // the strips of PolyhedralGeodesicSliverTests.ThinStrips_AreExactOrWindowLimit_NeverAWrongAnswer, height 2 h, bent to z = bend x^2
        internal static DMesh3 Strip(double h, int nx, int ny, bool alt, double bend = 0)
        {
            var m = new DMesh3();
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) { double x = -1 + 2.0 * i / (nx - 1); m.AppendVertex(new Vector3d(x, -h + 2 * h * j / (ny - 1), bend * x * x)); }
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                    if (!alt || ((i + j) & 1) == 0) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); } else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                }
            return m;
        }

        internal static IEnumerable<(double h, int nx, int ny, bool alt)> StripFamily()
        {
            foreach (double h in new[] { 1e-5, 1e-6, 1e-7, 1e-8, 1e-9 })
                foreach (int nx in new[] { 5, 7, 9 })
                    foreach (int ny in new[] { 3, 5, 9 })
                        foreach (bool alt in new[] { true, false }) yield return (h, nx, ny, alt);
        }

        // the exact geodesic distance on a bent strip: its cells are planar (z depends on x alone), so it unfolds onto a rectangle, where the
        // geodesic is straight; u is the arc length of the polyline of the columns
        internal static double Unfolded(DMesh3 m, int nx, int a, int b)
        {
            double U(int v) { int i = v % nx; double u = 0; for (int k = 0; k < i; ++k) { Vector3d p = m.GetVertex(k), q = m.GetVertex(k + 1); u += Math.Sqrt((q.x - p.x) * (q.x - p.x) + (q.z - p.z) * (q.z - p.z)); } return u; }
            double du = U(a) - U(b), dy = m.GetVertex(a).y - m.GetVertex(b).y;
            return Math.Sqrt(du * du + dy * dy);
        }

        // flat strips: every limited run keeps the vertices it reached, at the straight distance (the geodesic of a convex flat domain): at most
        // the rule's cEps (16 Eps times the extent 2) above it, and below it only within the value's xi (R; measured 1.1e-15). Measured 2243 kept
        // in the 54 limited runs of 180. The budget is 32 windows per vertex: with the default of 256 only 23 of these runs end in WindowLimit since #3492 (43 before)
        [Fact]
        public void ThinStrips_KeepTheReachedVertices_AtTheStraightDistance()
        {
            int limited = 0, kept = 0;
            foreach (var (h, nx, ny, alt) in StripFamily()) {
                DMesh3 m = Strip(h, nx, ny, alt);
                foreach (int src in new[] { 0, (ny / 2) * nx + nx / 2 }) {
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 32L * m.VertexCount };
                    if (g.Compute(new[] { src }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                    ++limited;
                    Assert.Equal(0.0, g.Distance[src]);
                    foreach (int v in m.VertexIndices()) {
                        if (double.IsNaN(g.Distance[v])) { Assert.Equal(-1, g.NearestSource[v]); continue; }
                        ++kept;
                        Assert.Equal(src, g.NearestSource[v]);
                        double over = g.Distance[v] - m.GetVertex(v).Distance(m.GetVertex(src));
                        Assert.True(over >= -1e-12 && over <= 4e-15, $"h={h} {nx}x{ny} alt={alt} src={src} vertex {v}: {over:G3} above the straight distance");
                    }
                }
            }
            Assert.True(limited >= 45, $"{limited} limited runs (measured 54 flat, 57 bent)");
            Assert.True(kept >= 1900, $"{kept} kept (measured 2243)");
        }

        // bent strips (z = 0.3 x^2): the geodesic is longer than the chord across a fold, so the rule keeps fewer, and each kept value lies
        // within its bounds around the exact (unfolded) distance: at most cEps above it, at most its xi below
        [Fact]
        public void BentStrips_KeptValuesAreWithinTheirBounds()
        {
            int limited = 0, kept = 0;
            foreach (var (h, nx, ny, alt) in StripFamily()) {
                DMesh3 m = Strip(h, nx, ny, alt, 0.3);
                foreach (int src in new[] { 0, (ny / 2) * nx + nx / 2 }) {
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 32L * m.VertexCount };
                    if (g.Compute(new[] { src }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                    ++limited;
                    foreach (int v in m.VertexIndices()) {
                        if (double.IsNaN(g.Distance[v])) continue;
                        ++kept;
                        double over = g.Distance[v] - Unfolded(m, nx, v, src);
                        Assert.True(over >= -1e-9 && over <= 1e-14, $"h={h} {nx}x{ny} alt={alt} src={src} vertex {v}: {over:G3} above the geodesic");
                    }
                }
            }
            Assert.True(limited >= 45, $"{limited} limited runs (measured 54 flat, 57 bent)");
            Assert.True(kept >= 1100, $"{kept} kept (measured 1346)");
        }

        // the slack is cEps, not more: a strip bent by a tiny 5e-8 x^2 (or 7e-8) ends in WindowLimit with the far column's values a few cEps above
        // the chord (the geodesic over the folds is longer than the chord by about that much), so they stay NaN; a slack of 2 cEps or 8 cEps would
        // keep them (exact review of #2265). Every kept value lies within its bounds around the exact geodesic of the unfolded strip
        [Theory]
        [InlineData(1e-7, 5e-8, 500, 20)]        // (the full runs take 679, 714 and 992 windows)
        [InlineData(1e-7, 7e-8, 500, 17)]
        [InlineData(1e-8, 7e-8, 700, 20)]
        public void SlightlyBentStrip_ValuesAFewCEpsAboveTheChord_AreNotKept(double h, double bend, long budget, int expectedKept)
        {
            DMesh3 m = Strip(h, 5, 5, true, bend);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = budget };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept;
                double over = g.Distance[v] - Unfolded(m, 5, v, 0);
                Assert.True(over >= -1e-9 && over <= 1e-14, $"vertex {v}: {over:G3} above the geodesic");
            }
            Assert.Equal(expectedKept, kept);
            if (bend == 5e-8 && h == 1e-7) foreach (int v in new[] { 4, 9, 14, 19, 24 }) Assert.True(double.IsNaN(g.Distance[v]), $"vertex {v} kept: {g.Distance[v]:R}");
        }

        // two sources: the stop comes after the first source's emission, which gave vertex v its straight distance 1 along an edge; the second
        // source, not yet emitted, lies 0.8 from v through the face pair a b. The rule takes the nearest source's chord, so v stays NaN (a rule
        // with the chord of v's own source would keep 1); the sources keep 0
        [Fact]
        public void TwoSources_AValueFromTheFartherSourceIsNotKept()
        {
            var m = new DMesh3();
            int s2 = m.AppendVertex(new Vector3d(-0.8, 0, 0)), a = m.AppendVertex(new Vector3d(-0.4, 0.3, 0)), b = m.AppendVertex(new Vector3d(-0.4, -0.3, 0));
            int v = m.AppendVertex(Vector3d.Zero), s1 = m.AppendVertex(new Vector3d(1, 0, 0));
            foreach (var t in new[] { new Index3i(s2, b, a), new Index3i(a, b, v), new Index3i(v, b, s1), new Index3i(v, s1, a) }) Assert.True(m.AppendTriangle(t) >= 0);
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { s1, s2 }));
            Assert.Equal(0.8, full.Distance[v], 12);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 1 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { s1, s2 }));
            Assert.True(double.IsNaN(g.Distance[v]), $"vertex v kept: {g.Distance[v]:R}");
            Assert.Equal(0.0, g.Distance[s1]);
        }
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // invariance: a scale by 2^k keeps the same vertices with the same bits, scaled (the rule works in unit scale, its bound rounded
        // outwards); every frame keeps values at the straight distance of its own mesh
        [Theory]
        [MemberData(nameof(Frames))]
        public void ChordRule_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Strip(1e-7, 9, 5, true), b = Invariance.Transformed(a, s);
            // (the budget of 64 per vertex, the former default, and no absorption (#3346): the case needs the run to end in WindowLimit, and the default is 256 since #2208's census)
            var ga = new PolyhedralGeodesicDistance(a) { SecondAttempt = false, AbsorbCopies = false, MaxWindows = 64L * a.VertexCount }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, ga.Compute(new[] { 0 }));
            var gb = new PolyhedralGeodesicDistance(b) { SecondAttempt = false, AbsorbCopies = false, MaxWindows = 64L * b.VertexCount };
            PolyhedralGeodesicStatus st = gb.Compute(new[] { 0 });
            // (scaled by 1e-3 and moved to UTM, the strip's height 2e-10 lies below the rounding unit 9e-10 of its coordinates: it collapses)
            if (s == Similarity.RotatedUtmMillimetre) { Assert.Equal(PolyhedralGeodesicStatus.DegenerateTriangles, st); return; }
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, st);
            int kept = 0;
            foreach (int v in b.VertexIndices()) {
                if (s.IsExact) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ga.Distance[v] * s.Scale), BitConverter.DoubleToInt64Bits(gb.Distance[v]));
                    Assert.Equal(ga.NearestSource[v], gb.NearestSource[v]);
                }
                if (double.IsNaN(gb.Distance[v])) continue;
                ++kept;
                double over = gb.Distance[v] - b.GetVertex(v).Distance(b.GetVertex(0));
                Assert.True(Math.Abs(over) <= 1e-12 * s.Scale, $"{name}: vertex {v} {over:G3} above the straight distance");
            }
            Assert.True(kept >= 20, $"{name}: {kept} kept (measured 30, rotated 40; 1 with the keep test alone)");
        }

        // reuse: a second Compute on one instance keeps the same vertices with the same bits, also after a run with another budget
        [Fact]
        public void ChordRule_Reuse_SameBits()
        {
            DMesh3 m = Strip(1e-7, 9, 5, false);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 400 };      // (the full run takes 635)
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 22 }));
            double[] d1 = (double[])g.Distance.Clone(); int[] s1 = (int[])g.NearestSource.Clone();
            Assert.Contains(d1, d => d > 0);
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 22 }));
            Assert.Equal(d1.Select(BitConverter.DoubleToInt64Bits), g.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.Equal(s1, g.NearestSource);
            g.MaxWindows = 50; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            g.MaxWindows = 400; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 22 }));
            Assert.Equal(d1.Select(BitConverter.DoubleToInt64Bits), g.Distance.Select(BitConverter.DoubleToInt64Bits)); Assert.Equal(s1, g.NearestSource);
        }
    }
}
