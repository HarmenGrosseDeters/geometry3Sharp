using System;
using System.Linq;
using g3;
using g3.CoreMathPort;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a run stopped at WindowLimit keeps no value that is off next to narrow triangles (#3336): the sheets are bent, so the
    /// straight line is shorter than the distance and its floor does not repair a too short value </summary>
    public class PolyhedralGeodesicStopBoundTests
    {
        // the grid xs x ys, bent along its columns (each column direction 0.4 rad on from the one before): isometric to the flat grid
        static DMesh3 Grid(double[] xs, double[] ys, bool bent, bool otherDiagonal = false)
        {
            var m = new DMesh3();
            foreach (double y in ys) {
                double px = 0, pz = 0, prev = xs[0];
                for (int k = 0; k < xs.Length; ++k) {
                    double th = bent ? 0.4 * k : 0;
                    px += (xs[k] - prev) * Math.Cos(th); pz += (xs[k] - prev) * Math.Sin(th); prev = xs[k];
                    m.AppendVertex(new Vector3d(px, y, pz));
                }
            }
            for (int j = 0; j < ys.Length - 1; ++j)
                for (int i = 0; i < xs.Length - 1; ++i) {
                    int a = j * xs.Length + i, b = a + 1, c = a + xs.Length, d = c + 1;
                    if (otherDiagonal) { m.AppendTriangle(a, b, c); m.AppendTriangle(b, d, c); }
                    else { m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c); }
                }
            return m;
        }

        static readonly double[] Xs = { 0, 0.607271012248132, 1.6192950680010463, 2.502703505476333, 2.502703509476333, 3.5061568648070525 };
        static readonly double[] Ys = { 0, 1.191620849674391, 2.219184928303205, 2.2191852283032047, 2.556081344886299, 3.718339807988812, 4.075037761041956, 4.075037861041956 };

        // (at 640 windows vertex 31 was kept as 2.5606 instead of 2.9207; since #3357 this run is Ok from about 300 on and no wrong value is left to
        // drop here: ValueWithAFalseBound_IsNotKept and KeptSet_... hold the rule)
        [Fact]
        public void BentSheet_EveryKeptValueIsRight()
        {
            DMesh3 m = Grid(Xs, Ys, true), flat = Grid(Xs, Ys, false);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 200 };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 47 }));
            int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept;
                double d = (flat.GetVertex(v) - flat.GetVertex(47)).Length;
                Assert.True(Math.Abs(g.Distance[v] - d) <= 1e-6, $"vertex {v}: {g.Distance[v]} instead of {d}");
            }
            Assert.True(kept >= 10, $"kept {kept}");
        }

        // vertex 23 was kept as 1.7672 (the straight line it was raised to) although the run reached it below that line by 0.22
        [Fact]
        public void ValueWithAFalseBound_IsNotKept()
        {
            DMesh3 m = Grid(new[] { 0, 2.0803911469785455E-10, 8.502855313785568E-08, 8.521392450126797E-08, 0.6228004972070035, 1.0946645295667339, 2.15093767617198 },
                new[] { 0, 1.5595032026212846E-10, 1.080151499488881, 1.7672476094691774, 2.450244658200604, 2.4502446583615924 }, true, true);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, UseReserve = false, MaxWindows = 10 * m.VertexCount };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            Assert.True(double.IsNaN(g.Distance[23]), $"{g.Distance[23]}");
        }

        // on a flat thin strip the straight-line values are right and stay (the chord rule of A.11)
        [Fact]
        public void ThinStrip_StraightValuesStay()
        {
            var xs = Enumerable.Range(0, 201).Select(i => i / 200.0).ToArray();
            DMesh3 m = Grid(xs, new[] { 0, 1e-8, 2e-8 }, false);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 4 * m.VertexCount };
            Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 0 }));
            int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept;
                Assert.True(Math.Abs(g.Distance[v] - (m.GetVertex(v) - m.GetVertex(0)).Length) <= 1e-9);
            }
            Assert.True(kept >= 40, $"kept {kept}");
        }

        // A value raised to the straight line to a source was kept whatever its bound. The four triangles lie in a plane, but the way goes around a corner: 0.511 was kept, it is 0.612 long (#3540). Now only a traced path (or a small bound) keeps it. Reduced from boxes with needle points, the second one with four sources
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void ValueOnTheStraightLine_IsKeptOnlyWithAProof(int which)
        {
            DMesh3 m = which == 0
                ? PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (-1.0, 0.5026162596332644, -0.04868954268939948), (-1, 2.8233115838070308E-14, -0.29998565985642667), (-1, 6.079196708661353E-09, -0.29998565681698774), (-1, 0.04519344570522615, -0.2773900171380586), (-1, 5.347448308803873E-07, -0.29998539249680584) },
                    new[] { (1, 2, 3), (2, 0, 4), (4, 1, 3), (3, 2, 4) })
                : PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0.0, -0.6, -0.3), (1, -0.6, 0), (1, 0, 0), (0.2463680428016312, -0.5999999999999999, -0.2260895871595106), (2.8153703484257277E-09, -0.6, -0.2999999991553889), (0.10958547605403864, -0.5999999999999999, -0.26712435718378835) },
                    new[] { (1, 5, 4), (3, 1, 4), (3, 4, 5), (5, 1, 0) });
            int[] sources = which == 0 ? new[] { 0 } : new[] { 1, 3, 4, 2 };
            var proven = new PolyhedralGeodesicDistance(m); Assert.Equal(PolyhedralGeodesicStatus.Ok, proven.Compute(sources)); Assert.True(proven.Proven);
            var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(sources)); int kept = 0;
            foreach (int v in m.VertexIndices()) {
                if (double.IsNaN(g.Distance[v])) continue;
                ++kept; Assert.True(Math.Abs(g.Distance[v] - proven.Distance[v]) <= 1.01e-4 * m.CachedBounds.MaxDim, $"vertex {v}: kept {g.Distance[v]}, the distance is {proven.Distance[v]}");
            }
            Assert.True(kept > sources.Length, $"kept {kept}");
        }

        // the bound for too short (xi) of the vertex itself decides at both places, with everything else fulfilled (found by the exact review of #3557):
        // a strip whose vertex 3 would pass the keep test without its xi, and a box with two needle points whose vertex 9 lies on the straight line with xi between 1e-4 and 1e-3 of the extent
        [Fact]
        public void ValueIsHeldBackByItsOwnXi_InTheKeepTestAndOnTheStraightLine()
        {
            DMesh3 strip = PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (4.433599189430858, 0, -0.19643436273118176), (4.433599189430858, 2.8370974884977904E-06, -0.1964345299222129), (4.798643084640552, 0, -0.20356386977347035), (4.798643084640552, 2.8370974884977904E-06, -0.20356404303263348), (5.9929609552250165, 0, -0.05847067237596925), (5.9929609552250165, 2.8370974884977904E-06, -0.05847072214206858), (6.229252278844116, 0, -0.011014441314648401), (6.229252278844116, 2.8370974884977904E-06, -0.011014450689361539), (6.229252279056095, 0, -0.01101444127139894), (6.229252279056095, 2.8370974884977904E-06, -0.011014450646112041), (6.562798932321949, 0, 0.05639006672289244), (6.562798932321949, 2.8370974884977904E-06, 0.05639011471812745) },
                new[] { (0, 2, 3), (0, 3, 1), (2, 4, 3), (4, 5, 3), (4, 6, 7), (4, 7, 5), (6, 8, 9), (6, 9, 7), (8, 10, 11), (8, 11, 9) });
            var g = new PolyhedralGeodesicDistance(strip) { SecondAttempt = false, RecordStopState = true, MaxWindows = 20 }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 10 }));
            Assert.True(PolyhedralGeodesicDistance.IsFinalAtStop(g.ReachedAtStop[3], 0, g.StopMaxXi, g.StopKey) && Math.Max(g.XiAtStop[3], g.CovAtStop[3]) <= 0.9e-4 * strip.CachedBounds.MaxDim, "strip: xi alone does not decide any more");
            Assert.True(double.IsNaN(g.Distance[3]));

            DMesh3 box = PolyhedralGeodesicStatedErrorTests.Mesh(new[] { (0.0, -0.6, -0.3), (-1, -0.6, -0.3), (-1, 0, -0.3), (-1, 0.6, -0.3), (0, 0.6, -0.3), (1, 0.6, -0.3), (1, 0, -0.3), (-1, -0.6, 0.3), (0, -0.6, 0.3), (1, -0.6, 0.3), (1, 0, 0.3), (1, 0.6, 0.3), (0, 0.6, 0.3), (-1, 0.6, 0.3), (-1, 0, 0.3), (-1, -0.6, 0), (1, -0.6, 0), (1, 0.6, 0), (0, 0, -0.3), (0, 0, 0.3), (-1, 0, 0), (1, 0, 0), (0, -0.6, 0), (-7.834503859157971E-13, -2.350351157747897E-13, 0.3), (-8.410065940796469E-13, -2.59513272560878E-13, 0.3) },
                new[] { (0, 1, 2), (0, 2, 18), (6, 18, 4), (6, 4, 5), (18, 2, 3), (18, 3, 4), (7, 8, 19), (7, 19, 23), (8, 9, 10), (8, 10, 19), (14, 19, 12), (14, 12, 13), (19, 10, 11), (19, 11, 12), (1, 15, 20), (1, 20, 2), (15, 7, 14), (15, 14, 20), (20, 14, 13), (9, 16, 21), (9, 21, 10), (16, 6, 21), (10, 21, 17), (10, 17, 11), (21, 6, 5), (21, 5, 17), (1, 0, 22), (0, 16, 22), (15, 8, 7), (22, 16, 9), (22, 9, 8), (19, 14, 23), (7, 23, 24), (23, 14, 24) });
            g = new PolyhedralGeodesicDistance(box) { SecondAttempt = false, AbsorbCopies = false, RecordStopState = true, MaxWindows = 93 }; Assert.Equal(PolyhedralGeodesicStatus.WindowLimit, g.Compute(new[] { 24 }));
            double part = g.XiAtStop[9] / box.CachedBounds.MaxDim;
            Assert.True(PolyhedralGeodesicDistance.IsChordFinal(g.ReachedAtStop[9], g.ChordAtStop[9], g.StopChordSlack) && part > 1.2e-4 && part < 0.9e-3, $"box: xi {part} of the extent");
            Assert.True(double.IsNaN(g.Distance[9]));
        }

        // the rule, value by value, on bent and flat sheets with random narrow columns and rows; each part of it decides some value
        [Fact]
        public void KeptSet_IsTheKeepTestWithinTheBoundOrOnTheLine()
        {
            int onLine = 0, tooShort = 0, above = 0, covAlone = 0, justWithin = 0, justBeyond = 0, underLine = 0, false1 = 0;
            for (int seed = 0; seed < 400; ++seed) {
                var r = new Random(seed);
                double[] Steps(int n) { var x = new double[n]; int gap = r.Next(1, n), gap2 = r.Next(1, n); double w = Math.Pow(10, -3 - 11 * r.NextDouble()); for (int i = 1; i < n; ++i) x[i] = x[i - 1] + (i == gap || i == gap2 ? w * (1 + 3 * r.NextDouble()) : 0.3 + r.NextDouble()); return x; }
                DMesh3 m = Grid(Steps(r.Next(4, 9)), Steps(r.Next(4, 9)), seed % 3 > 0);
                int src = r.Next(m.VertexCount);
                foreach (int per in new[] { 6, 16 }) {
                    // (values lowered by hand in half of the runs: since #3492 no run is left whose value lies below the straight line by more than the rounding)
                    void Lower(double[] dist) { var q = new Random(seed); for (int v = 0; seed % 2 == 0 && v < dist.Length; ++v) if (q.Next(3) == 0) dist[v] *= 1 - CoreMath.Exp(-28 + 24 * q.NextDouble()); }
                    var g = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = per * m.VertexCount, RecordStopState = true, BeforeStop = Lower };
                    if (g.Compute(new[] { src }) != PolyhedralGeodesicStatus.WindowLimit) continue;
                    double limit = 1e-4 * m.CachedBounds.MaxDim, slack = g.StopChordSlack;
                    foreach (int v in m.VertexIndices()) {
                        double d = g.ReachedAtStop[v], xi = g.XiAtStop[v], cov = g.CovAtStop[v], L = g.ChordAtStop[v];
                        if (double.IsNaN(d)) { Assert.True(double.IsNaN(g.Distance[v])); continue; }
                        bool final = PolyhedralGeodesicDistance.IsFinalAtStop(d, xi, g.StopMaxXi, g.StopKey), notAbove = PolyhedralGeodesicDistance.IsChordFinal(d, L, slack), notBelow = L - d <= 64 * slack;
                        bool within = Math.Max(xi, cov) <= limit;
                        bool falseBound = L - d > Math.Max(xi, cov) + 64 * slack;      // (below the line by more than the bound: the bound is false)
                        Assert.Equal((final || notAbove) && (within || (notAbove && notBelow && xi <= limit)) && !falseBound, !double.IsNaN(g.Distance[v]));
                        if (falseBound && within) ++false1;
                        if (falseBound || (!final && !notAbove)) continue;
                        if (within && (final || notAbove) && !falseBound && !notBelow) ++underLine;
                        if (within) { if (Math.Max(xi, cov) > 1e-2 * limit) ++justWithin; continue; }
                        if (notAbove && notBelow) { if (xi <= limit) ++onLine; continue; }
                        if (notAbove) ++tooShort; else ++above;
                        if (xi <= limit) ++covAlone;
                        if (Math.Max(xi, cov) < 1e2 * limit) ++justBeyond;
                    }
                    var plain = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = g.MaxWindows, BeforeStop = Lower };      // (without the recorded state the line is computed where it is asked for)
                    plain.Compute(new[] { src });
                    Assert.Equal(g.Distance, plain.Distance);
                }
            }
            Assert.True(onLine >= 50 && tooShort >= 5 && above >= 5 && covAlone >= 1 && justWithin >= 10 && justBeyond >= 5 && underLine >= 5 && false1 >= 5, $"false bound {false1}, on the line {onLine}, too short {tooShort}, above {above}, cov alone {covAlone}, just within {justWithin}, just beyond {justBeyond}, under the line within the bound {underLine}");
        }

        public static System.Collections.Generic.IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void BentSheet_IsInvariant_AndReuseGivesTheSameBits(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Grid(Xs, Ys, true);
            var a = new PolyhedralGeodesicDistance(m) { SecondAttempt = false, MaxWindows = 200 };
            a.Compute(new[] { 47 });
            double[] first = (double[])a.Distance.Clone();
            a.Compute(new[] { 47 });
            Assert.Equal(first, a.Distance);
            if (!s.IsExact) return;
            var b = new PolyhedralGeodesicDistance(Invariance.Transformed(m, s)) { SecondAttempt = false, MaxWindows = 200 };
            b.Compute(new[] { 47 });
            foreach (int v in m.VertexIndices()) Assert.Equal(first[v] * s.Scale, b.Distance[v]);
        }
    }
}
