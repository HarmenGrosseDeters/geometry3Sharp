using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// PolyhedralGeodesicDistance at WindowLimit (#1966, GEODESICS_PROOFS.md A.11): the run keeps the distances that are final, NaN elsewhere.
    /// A kept value has the two-sided guarantee of an Ok run; on the tested families it is the complete run's value bit for bit.
    /// Only the public API here, except ChordRule = false in the minimal inputs of the keep test's terms, which the chord rule (#2208) would
    /// otherwise keep at their (right) straight distance.
    /// </summary>
    public class PolyhedralGeodesicWindowLimitTests
    {
        // an n x n grid on [0, 1]^2 with height z(x, y), the diagonals all one way
        internal static DMesh3 Grid(int n, Func<double, double, double> z)
        {
            var m = new DMesh3();
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) { double x = (double)i / (n - 1), y = (double)j / (n - 1); m.AppendVertex(new Vector3d(x, y, z(x, y))); }
            for (int j = 0; j < n - 1; ++j)
                for (int i = 0; i < n - 1; ++i) { int a = j * n + i, b = a + 1, c = a + n, d = c + 1; m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
            return m;
        }

        internal static DMesh3 Family(string name) => name switch {
            "plane" => Grid(41, (x, y) => 0),
            "saddle" => Grid(41, (x, y) => 0.3 * ((x - 0.5) * (x - 0.5) - (y - 0.5) * (y - 0.5))),
            "terrain" => Grid(41, (x, y) => 0.05 * Math.Sin(7 * x) * Math.Cos(5 * y)),
            _ => throw new ArgumentException(name)
        };
        internal const int Centre = 20 * 41 + 20;

        public static IEnumerable<object[]> Families() => new[] { "plane", "saddle", "terrain" }.Select(f => new object[] { f });

        // every kept value is the complete run's value with its source, bit for bit where the keep test keeps it; the chord rule (#2208) keeps
        // values at most cEps = 16 Eps (extent 1) above the straight distance, which the complete run can lower by a few ulps (measured up to
        // 2.8e-16 on the plane, 5.6e-17 on the saddle). Most of the vertices a budget reaches are kept (measured: 75 to 96 % of the reached
        // vertices by the keep test at 10 to 90 % of the complete run's windows, all of them on the plane with the chord rule)
        [Theory]
        [MemberData(nameof(Families))]
        public void WindowLimit_KeepsTheCompleteRunsValues(string family)
        {
            DMesh3 m = Family(family);
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            int previous = 0;
            for (int pct = 10; pct <= 90; pct += 10) {
                var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = full.Windows * pct / 100 };
                Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
                int kept = 0;
                foreach (int v in m.VertexIndices()) {
                    if (double.IsNaN(g.Distance[v])) { Assert.Equal(-1, g.NearestSource[v]); continue; }
                    ++kept;
                    Assert.InRange(g.Distance[v] - full.Distance[v], 0.0, 16 * 1.1102230246251565E-16);
                    Assert.Equal(full.NearestSource[v], g.NearestSource[v]);
                }
                // a larger budget keeps at least as much here, and even 10 % keeps the source's neighbourhood
                Assert.True(kept >= previous && kept >= m.VertexCount * pct / 100 * 3 / 4 - 40, $"{family} {pct} %: {kept} kept, {previous} before");
                previous = kept;
            }
            Assert.True(previous >= m.VertexCount * 8 / 10, $"{family}: {previous} kept at 90 %");
        }

        // two sources: each kept vertex has the complete run's value and the complete run's nearest source
        [Fact]
        public void WindowLimit_TwoSources_KeepsTheCompleteRunsValuesAndSources()
        {
            DMesh3 m = Family("terrain"); int[] src = { 5 * 41 + 5, 33 * 41 + 30 };
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(src));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = full.Windows / 2 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(src));
            int kept = 0, fromEach0 = 0, fromEach1 = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept; if (g.NearestSource[v] == src[0]) ++fromEach0; else ++fromEach1;
                Assert.Equal(full.Distance[v], g.Distance[v]);
                Assert.Equal(full.NearestSource[v], g.NearestSource[v]);
            }
            Assert.True(kept >= m.VertexCount / 3 && fromEach0 > 0 && fromEach1 > 0, $"{kept} kept ({fromEach0}, {fromEach1})");
        }

        // a finite MaxDistance: kept values lie within it and are the complete run's (with the same MaxDistance)
        [Fact]
        public void WindowLimit_WithMaxDistance_KeepsTheCompleteRunsValues()
        {
            DMesh3 m = Family("saddle");
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = 0.4 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = 0.4, MaxWindows = full.Windows / 2 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            int kept = 0;
            foreach (int v in m.VertexIndices())
                if (!double.IsNaN(g.Distance[v])) { ++kept; Assert.True(g.Distance[v] <= 0.4); Assert.Equal(full.Distance[v], g.Distance[v]); }
            Assert.True(kept >= 100, $"{kept} kept");
        }

        // the frames of the invariance harness: the same kept set and the same bits (scaled) under 2^k scales; in every frame each kept
        // value is that frame's complete run's value
        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void WindowLimit_IsInvariant(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Family("terrain"), b = Invariance.Transformed(a, s);
            var fullA = new PolyhedralGeodesicDistance(a) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, fullA.Compute(new[] { Centre }));
            var fullB = new PolyhedralGeodesicDistance(b) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, fullB.Compute(new[] { Centre }));
            long budget = fullA.Windows * 4 / 10;
            var ga = new PolyhedralGeodesicDistance(a) { SecondAttempt = false, MaxWindows = budget }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, ga.Compute(new[] { Centre }));
            var gb = new PolyhedralGeodesicDistance(b) { SecondAttempt = false, MaxWindows = budget }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, gb.Compute(new[] { Centre }));
            int kept = 0;
            foreach (int v in b.VertexIndices()) {
                if (double.IsNaN(gb.Distance[v])) continue;
                ++kept;
                Assert.Equal(fullB.Distance[v], gb.Distance[v]);
                if (s.IsExact) Assert.Equal(ga.Distance[v] * s.Scale, gb.Distance[v]);
            }
            if (s.IsExact) Assert.Equal(a.VertexIndices().Count(v => !double.IsNaN(ga.Distance[v])), kept);
            Assert.True(kept >= a.VertexCount / 4, $"{name}: {kept} kept");
        }

        // the default budget (#2208's census: 94 % of the real-data runs that ended in WindowLimit at the former 64 windows per vertex end Ok at 4x):
        // the saddle 101 x 101 needs more than 64 per vertex (GEODESICS_PROOFS.md A.7 note 6) and finishes at the default; a budget of 64 per vertex still ends in WindowLimit
        [Fact]
        public void DefaultBudget_Is256PerVertex_AndSolvesTheSaddleThatNeeds64Plus()
        {
            Assert.Equal(256, PolyhedralGeodesicDistance.DefaultWindowsPerVertex);
            DMesh3 m = Grid(101, (x, y) => 0.3 * (x * x - y * y));
            int src = m.VertexCount / 2;
            var old = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 64L * m.VertexCount };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, old.Compute(new[] { src }));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            Assert.True(g.Windows > 64L * m.VertexCount && g.Windows <= 256L * m.VertexCount, $"{g.Windows} windows");
            // reuse: the same instance again, same bits
            double[] first = (double[])g.Distance.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { src }));
            for (int v = 0; v < first.Length; ++v) Assert.Equal(BitConverter.DoubleToInt64Bits(first[v]), BitConverter.DoubleToInt64Bits(g.Distance[v]));
        }

        // reuse: a second Compute on one instance gives the same kept set and bits, also after an Ok run and back
        [Fact]
        public void WindowLimit_Reuse_SameBits()
        {
            DMesh3 m = Family("saddle");
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = full.Windows / 3 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            double[] d1 = (double[])g.Distance.Clone(); int[] s1 = (int[])g.NearestSource.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            Assert.Equal(d1, g.Distance); Assert.Equal(s1, g.NearestSource);
            g.MaxWindows = 0; Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { Centre }));
            g.MaxWindows = full.Windows / 3; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            Assert.Equal(d1, g.Distance); Assert.Equal(s1, g.NearestSource);
        }

        static DMesh3 Mesh(double[][] v, int[][] t)
        {
            var m = new DMesh3();
            foreach (var p in v) m.AppendVertex(new Vector3d(p[0], p[1], 0));
            foreach (var q in t) Assert.True(m.AppendTriangle(q[0], q[1], q[2]) >= 0);
            return m;
        }

        // minimal inputs of the Gemini cross-review of #2219, one per term of the keep test; each asserts what the term decides

        // the vertex's own xi: at the stop (3 windows) vertex 1 has dist 0.5 and K = 0.5 + 2.5e-13, within dist + xi + X; without xi it would be kept
        [Fact]
        public void TheVertexsXi_DecidesAVertexJustBelowK()
        {
            double h = 0.5000000000002474;
            DMesh3 m = Mesh(new[] { new[] { 0.0, 0 }, new[] { 0, 0.5 }, new[] { 0.2, 0.6 }, new[] { -0.2, 0.9 }, new[] { 0.0, 1 }, new[] { h, -0.1 }, new[] { h, 0.1 }, new[] { 1.0, 0 } },
                new[] { new[] { 0, 2, 1 }, new[] { 1, 2, 3 }, new[] { 2, 4, 3 }, new[] { 0, 6, 2 }, new[] { 0, 5, 6 }, new[] { 5, 7, 6 } });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 3, ChordRule = false };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            Assert.Equal(0.0, g.Distance[0]);
            Assert.True(double.IsNaN(g.Distance[1]), $"vertex 1 kept: {g.Distance[1]:R}");
        }

        // X takes the running maximum of the accepted xi: next to a boundary edge of 1e-6 (sources 0 and 3, stop at 4 windows) a vertex's xi
        // exceeds every window's, and vertex 7 lies within that X below K
        [Fact]
        public void TheAcceptedXi_DecidesAVertexJustBelowK()
        {
            DMesh3 m = Mesh(new[] { new[] { 0.0, 0 }, new[] { 0.1, -0.1 }, new[] { 0.2, -0.1 }, new[] { 0.1 + 1e-6, -0.1 - 1e-7 }, new[] { 0.5, 0.2 }, new[] { 0.5, -0.05 }, new[] { 1.0, 0 },
                new[] { -0.08955334711713808, 0 }, new[] { -0.5, -0.5 } },
                new[] { new[] { 0, 1, 2 }, new[] { 1, 3, 2 }, new[] { 0, 2, 5 }, new[] { 0, 5, 4 }, new[] { 5, 6, 4 }, new[] { 0, 4, 7 }, new[] { 0, 7, 8 } });
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { 0, 3 }));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 4, ChordRule = false };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0, 3 }));
            Assert.Equal(full.Distance[1], g.Distance[1]);
            Assert.True(double.IsNaN(g.Distance[7]), $"vertex 7 kept: {g.Distance[7]:R}");
        }

        // X takes the xi of a covering candidate SetDist rejected, too: on the mesh above without its fan, vertex 7 placed 1.0049872621e-6 from
        // source 0 lies, at the stop after 3 windows, within the rejected candidates' xi below K, beyond the accepted ones' and the windows'
        [Fact]
        public void ARejectedCandidatesXi_DecidesAVertexJustBelowK()
        {
            DMesh3 m = Mesh(new[] { new[] { 0.0, 0 }, new[] { 0.1, -0.1 }, new[] { 0.2, -0.1 }, new[] { 0.1 + 1e-6, -0.1 - 1e-7 }, new[] { 0.5, 0.2 }, new[] { 0.5, -0.05 }, new[] { 1.0, 0 },
                new[] { -1.0049872621133704E-06, 0 }, new[] { -0.5, -0.5 } },
                new[] { new[] { 0, 1, 2 }, new[] { 1, 3, 2 }, new[] { 0, 2, 5 }, new[] { 0, 5, 4 }, new[] { 5, 6, 4 }, new[] { 0, 4, 7 }, new[] { 0, 7, 8 } });
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 3, ChordRule = false };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0, 3 }));
            Assert.Equal(0.0, g.Distance[0]);
            Assert.True(double.IsNaN(g.Distance[7]), $"vertex 7 kept: {g.Distance[7]:R}");
        }

        // X takes the windows' xi: a triangle apart from the saddle grid (its own source, no windows: its far edge is a boundary) puts a vertex
        // 0.0901459951473858 from that source, which at the stop after 351 windows lies within the windows' xi below K but beyond every candidate's
        [Fact]
        public void TheWindowsXi_DecidesAVertexJustBelowK()
        {
            var m = new DMesh3(Family("saddle"));
            int s2 = m.AppendVertex(new Vector3d(0.3, 0.3, 0.01)), p = m.AppendVertex(new Vector3d(0.3 + 0.09014599514738583, 0.3, 0.01)), q = m.AppendVertex(new Vector3d(0.3, 0.95, 0.01));
            Assert.True(m.AppendTriangle(s2, p, q) >= 0);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 351, ChordRule = false };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre, s2 }));
            Assert.Equal(0.0, g.Distance[s2]);
            Assert.True(double.IsNaN(g.Distance[p]), $"vertex {p} kept: {g.Distance[p]:R}");
        }

        // MaxDistance: the vertex test trims the sources' windows so that every pending item lies beyond MaxDistance (K = 1.33 > 0.95), while
        // vertex 5 has reached 0.98; it stays NaN, as in the complete run
        [Fact]
        public void BeyondMaxDistance_NothingIsKept_EvenWhenKIsBeyondIt()
        {
            DMesh3 m = Mesh(new[] { new[] { 0.0, 0 }, new[] { 0, 0.94 }, new[] { 0, -0.94 }, new[] { 1.5, 0.94 }, new[] { 1.5, -0.94 }, new[] { -0.98, 0 }, new[] { 0.75, 2 }, new[] { 0.75, -2 } },
                new[] { new[] { 0, 3, 1 }, new[] { 1, 3, 6 }, new[] { 0, 1, 5 }, new[] { 0, 5, 2 }, new[] { 0, 2, 4 }, new[] { 2, 7, 4 } });
            int[] src = { 0, 1, 2 };
            var full = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = 0.95 }; Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(src));
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxDistance = 0.95, MaxWindows = 2 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(src));
            foreach (int v in m.VertexIndices()) {
                Assert.True(double.IsNaN(g.Distance[v]) || g.Distance[v] <= 0.95, $"vertex {v}: {g.Distance[v]:R}");
                if (!double.IsNaN(g.Distance[v])) Assert.Equal(full.Distance[v], g.Distance[v]);
            }
            Assert.Equal(new[] { 0.0, 0, 0 }, src.Select(s => g.Distance[s]));
        }

        // the thin strips (#2208): the keep test holds almost nowhere there (xi grows to the strip's length); the chord rule keeps the reached
        // vertices (PolyhedralGeodesicChordKeepTests), and what is kept is right
        [Fact]
        public void ThinStrips_KeptValuesAreTheStraightDistance()
        {
            int limited = 0;
            foreach (double h in new[] { 1e-6, 1e-7, 1e-8 })
                foreach (int ny in new[] { 5, 9 })
                    foreach (bool alt in new[] { true, false }) {
                        int nx = 9; var m = new DMesh3();
                        for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) m.AppendVertex(new Vector3d(-1 + 2.0 * i / (nx - 1), -h + 2 * h * j / (ny - 1), 0));
                        for (int j = 0; j < ny - 1; ++j)
                            for (int i = 0; i < nx - 1; ++i) {
                                int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                                if (!alt || ((i + j) & 1) == 0) { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); } else { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                            }
                        var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                        if (g.Compute(new[] { 0 }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                        ++limited;
                        foreach (int v in m.VertexIndices())
                            if (!double.IsNaN(g.Distance[v])) Assert.True(Math.Abs(g.Distance[v] - m.GetVertex(v).Distance(m.GetVertex(0))) <= 2e-12, $"h={h} {ny} {alt} vertex {v}");
                    }
            Assert.True(limited >= 1, "no strip ends with WindowLimit any more: update #2208 and the class remarks (limit 2)");
        }
    }
}
