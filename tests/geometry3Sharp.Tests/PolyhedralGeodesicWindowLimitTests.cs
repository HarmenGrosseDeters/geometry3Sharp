using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// PolyhedralGeodesicDistance at WindowLimit (#1966, GEODESICS.md A.11): the run keeps the distances that are final, NaN elsewhere.
    /// A kept value has the two-sided guarantee of an Ok run; on the tested families it is the complete run's value bit for bit.
    /// Only the public API here, so the tests also run against the base library (where WindowLimit gives NaN arrays and they fail).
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

        // every kept value is the complete run's value, bit for bit, with its source; most of the vertices a budget reaches are kept
        // (measured: 75 to 96 % of the reached vertices at 10 to 90 % of the complete run's windows)
        [Theory]
        [MemberData(nameof(Families))]
        public void WindowLimit_KeepsTheCompleteRunsValues(string family)
        {
            DMesh3 m = Family(family);
            var full = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            int previous = 0;
            for (int pct = 10; pct <= 90; pct += 10) {
                var g = new PolyhedralGeodesicDistance(m) { MaxWindows = full.Windows * pct / 100 };
                Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
                int kept = 0;
                foreach (int v in m.VertexIndices()) {
                    if (double.IsNaN(g.Distance[v])) { Assert.Equal(-1, g.NearestSource[v]); continue; }
                    ++kept;
                    Assert.Equal(full.Distance[v], g.Distance[v]);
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
            var full = new PolyhedralGeodesicDistance(m);
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(src));
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = full.Windows / 2 };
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
            var full = new PolyhedralGeodesicDistance(m) { MaxDistance = 0.4 };
            Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            var g = new PolyhedralGeodesicDistance(m) { MaxDistance = 0.4, MaxWindows = full.Windows / 2 };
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
            var fullA = new PolyhedralGeodesicDistance(a); Assert.Equal(PolyhedralGeodesicStatus.Ok, fullA.Compute(new[] { Centre }));
            var fullB = new PolyhedralGeodesicDistance(b); Assert.Equal(PolyhedralGeodesicStatus.Ok, fullB.Compute(new[] { Centre }));
            long budget = fullA.Windows * 4 / 10;
            var ga = new PolyhedralGeodesicDistance(a) { MaxWindows = budget }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, ga.Compute(new[] { Centre }));
            var gb = new PolyhedralGeodesicDistance(b) { MaxWindows = budget }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, gb.Compute(new[] { Centre }));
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

        // reuse: a second Compute on one instance gives the same kept set and bits, also after an Ok run and back
        [Fact]
        public void WindowLimit_Reuse_SameBits()
        {
            DMesh3 m = Family("saddle");
            var full = new PolyhedralGeodesicDistance(m); Assert.Equal(PolyhedralGeodesicStatus.Ok, full.Compute(new[] { Centre }));
            var g = new PolyhedralGeodesicDistance(m) { MaxWindows = full.Windows / 3 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            double[] d1 = (double[])g.Distance.Clone(); int[] s1 = (int[])g.NearestSource.Clone();
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            Assert.Equal(d1, g.Distance); Assert.Equal(s1, g.NearestSource);
            g.MaxWindows = 0; Assert.Equal(PolyhedralGeodesicStatus.Ok, g.Compute(new[] { Centre }));
            g.MaxWindows = full.Windows / 3; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { Centre }));
            Assert.Equal(d1, g.Distance); Assert.Equal(s1, g.NearestSource);
        }

        // the thin strips (#2208): WindowLimit keeps almost nothing there (xi grows to the strip's length), and what it keeps is right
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
                        var g = new PolyhedralGeodesicDistance(m);
                        if (g.Compute(new[] { 0 }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                        ++limited;
                        foreach (int v in m.VertexIndices())
                            if (!double.IsNaN(g.Distance[v])) Assert.True(Math.Abs(g.Distance[v] - m.GetVertex(v).Distance(m.GetVertex(0))) <= 2e-12, $"h={h} {ny} {alt} vertex {v}");
                    }
            Assert.True(limited >= 1, "no strip ends with WindowLimit any more: update #2208 and the class remarks (limit 2)");
        }
    }
}
