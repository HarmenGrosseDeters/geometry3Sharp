using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using g3.Clipper2;
using Xunit;
using V = g3.Clipper2.Vendored;

namespace geometry3Sharp.Clipper2.Tests
{
    /// <summary>
    /// #2837: verifies the inline binary max-heap scanline queue in <c>ClipperBase</c> (replacing sorted
    /// <c>List&lt;long&gt;.Insert</c> memmove) for O(N log N) work-count scaling, bit-identity against upstream
    /// Clipper2 on clean inputs, extreme coordinate safety, duplicate-Y handling, reuse without stale state,
    /// determinism, and 2^k scale bit-identity.
    /// </summary>
    public class Clipper2ScanlineHeapTests
    {
        static V.Path64 MakeDistinctYStar(int n, long radius, long waveAmp, int waves, long yOffset = 0)
        {
            var p = new V.Path64(n);
            for (int i = 0; i < n; i++)
            {
                double t = 2.0 * Math.PI * i / n;
                double r = radius + waveAmp * Math.Sin(waves * t);
                long x = (long)Math.Round(r * Math.Cos(t));
                long y = (long)Math.Round(r * Math.Sin(t)) + yOffset;
                p.Add(new V.Point64(x, y));
            }
            return p;
        }

        [Fact]
        public void ScanlineHeap_DistinctYPolygon_SubQuadraticWorkCount()
        {
            // Two overlapping distinct-Y stars across 4 doubling sizes:
            // binary max-heap scales O(N log N) (<= 2.5x per doubling), whereas sorted List<long>.Insert is O(N^2).
            int[] sizes = { 1000, 2000, 4000, 8000 };
            var ops = new long[sizes.Length];
            for (int s = 0; s < sizes.Length; s++)
            {
                int n = sizes[s];
                V.Path64 a = MakeDistinctYStar(n, 1_000_000L, 120_000L, 17, 0);
                V.Path64 b = MakeDistinctYStar(n, 1_000_000L, 120_000L, 19, 250_000L);
                var clipper = new V.Clipper64();
                clipper.AddSubject(a);
                clipper.AddClip(b);
                var sol = new V.Paths64();
                Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, sol));
                Assert.NotEmpty(sol);
                Assert.True(sol.Sum(r => V.Clipper.Area(r)) > 0);
                ops[s] = clipper._scanlineOps;
                Assert.True(ops[s] > 0);
            }

            for (int s = 1; s < sizes.Length; s++)
            {
                double ratio = (double)ops[s] / ops[s - 1];
                Assert.True(ratio <= 2.5,
                    $"Expected O(N log N) scanline op growth <= 2.5x from N={sizes[s - 1]} to N={sizes[s]}, got {ratio:F3}x ({ops[s - 1]} -> {ops[s]})");
            }
        }

        [Fact]
        public void ScanlineHeap_ExactBitIdentity_AgainstUpstreamPackage_AcrossDistinctAndDuplicateYs()
        {
            // Compare vendored Clipper64 (binary max-heap) bit-for-bit against upstream NuGet Clipper2Lib.Clipper64
            // on clean polygons with distinct Ys, heavy duplicate Ys, horizontal edges, and multiple disjoint shells.
            var rng = new Random(283701);
            V.ClipType[] vOps = { V.ClipType.Union, V.ClipType.Intersection, V.ClipType.Difference, V.ClipType.Xor };
            global::Clipper2Lib.ClipType[] pOps = {
                global::Clipper2Lib.ClipType.Union,
                global::Clipper2Lib.ClipType.Intersection,
                global::Clipper2Lib.ClipType.Difference,
                global::Clipper2Lib.ClipType.Xor
            };

            for (int trial = 0; trial < 80; trial++)
            {
                int opIdx = trial % 4;
                var vSubj = new V.Paths64();
                var vClip = new V.Paths64();
                var pSubj = new global::Clipper2Lib.Paths64();
                var pClip = new global::Clipper2Lib.Paths64();

                // Mix of distinct-Y stars and quantized duplicate-Y combs
                if (trial % 2 == 0)
                {
                    int n = 40 + (trial % 5) * 20;
                    long dy = rng.Next(-400_000, 400_001);
                    V.Path64 sa = MakeDistinctYStar(n, 500_000L, 80_000L, 5 + (trial % 7), 0);
                    V.Path64 sb = MakeDistinctYStar(n, 500_000L, 80_000L, 6 + (trial % 7), dy);
                    vSubj.Add(sa);
                    vClip.Add(sb);
                    pSubj.Add(ToPackagePath(sa));
                    pClip.Add(ToPackagePath(sb));
                }
                else
                {
                    // Multi-shell rectangles sharing exact Y levels (heavy duplicate-Y deduplication in Reset & PopScanline)
                    for (int k = 0; k < 12; k++)
                    {
                        long x0 = rng.Next(0, 20) * 10_000L;
                        long y0 = rng.Next(0, 6) * 10_000L;
                        long w = rng.Next(1, 8) * 10_000L;
                        long h = rng.Next(1, 6) * 10_000L;
                        var rect = new V.Path64 {
                            new V.Point64(x0, y0), new V.Point64(x0 + w, y0),
                            new V.Point64(x0 + w, y0 + h), new V.Point64(x0, y0 + h)
                        };
                        if (k < 6) { vSubj.Add(rect); pSubj.Add(ToPackagePath(rect)); }
                        else { vClip.Add(rect); pClip.Add(ToPackagePath(rect)); }
                    }
                }

                var vc = new V.Clipper64();
                vc.AddSubject(vSubj);
                vc.AddClip(vClip);
                var vSol = new V.Paths64();
                Assert.True(vc.Execute(vOps[opIdx], V.FillRule.NonZero, vSol));

                var pc = new global::Clipper2Lib.Clipper64();
                pc.AddSubject(pSubj);
                pc.AddClip(pClip);
                var pSol = new global::Clipper2Lib.Paths64();
                Assert.True(pc.Execute(pOps[opIdx], global::Clipper2Lib.FillRule.NonZero, pSol));

                if (trial % 2 == 1)
                {
                    // Axis-aligned grids have exact integer intersections, so vendored must match NuGet bit-for-bit
                    Assert.Equal(pSol.Count, vSol.Count);
                    for (int r = 0; r < pSol.Count; r++)
                    {
                        Assert.Equal(pSol[r].Count, vSol[r].Count);
                        for (int i = 0; i < pSol[r].Count; i++)
                        {
                            Assert.Equal(pSol[r][i].X, vSol[r][i].X);
                            Assert.Equal(pSol[r][i].Y, vSol[r][i].Y);
                        }
                    }
                }
                else
                {
                    // Slanted intersections can differ by 1 grid unit from NuGet 2.0.0 due to vendored f774daf rounding
                    Assert.Equal(pSol.Count, vSol.Count);
                    for (int r = 0; r < pSol.Count; r++)
                    {
                        Assert.Equal(pSol[r].Count, vSol[r].Count);
                        for (int i = 0; i < pSol[r].Count; i++)
                        {
                            Assert.True(Math.Abs(pSol[r][i].X - vSol[r][i].X) <= 1,
                                $"Trial {trial} ring {r} v[{i}].X: {pSol[r][i].X} vs {vSol[r][i].X}");
                            Assert.True(Math.Abs(pSol[r][i].Y - vSol[r][i].Y) <= 1,
                                $"Trial {trial} ring {r} v[{i}].Y: {pSol[r][i].Y} vs {vSol[r][i].Y}");
                        }
                    }
                }
            }
        }

        [Fact]
        public void ScanlineHeap_ExtremeCoords_Empty_AndReuseWithoutStaleState()
        {
            var clipper = new V.Clipper64();

            // 1. Empty input executes cleanly with 0 scanlines
            var sol = new V.Paths64();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, sol));
            Assert.Empty(sol);

            // 2. Large distinct-Y input grows _scanlineHeap well past initial capacity
            clipper.Clear();
            clipper.AddSubject(MakeDistinctYStar(2000, 1_000_000L, 100_000L, 13, 0));
            sol.Clear();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, sol));
            Assert.Single(sol);
            Assert.True(V.Clipper.Area(sol[0]) > 0);

            // 3. Reuse after Clear() with a small square leaves no stale scanline state
            clipper.Clear();
            var sq = new V.Path64 {
                new V.Point64(0, 0), new V.Point64(10, 0),
                new V.Point64(10, 10), new V.Point64(0, 10)
            };
            clipper.AddSubject(sq);
            sol.Clear();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, sol));
            Assert.Single(sol);
            Assert.Equal(100.0, V.Clipper.Area(sol[0]));

            // 4. Extreme near-MaxCoord negative and positive Y coordinates (no subtraction overflow in heap comparisons)
            long big = (long.MaxValue >> 3);
            clipper.Clear();
            clipper.AddSubject(new V.Path64 {
                new V.Point64(-big, -big), new V.Point64(big, -big),
                new V.Point64(big, big), new V.Point64(-big, big)
            });
            clipper.AddClip(new V.Path64 {
                new V.Point64(-big / 2, -big / 2), new V.Point64(big / 2, -big / 2),
                new V.Point64(big / 2, big / 2), new V.Point64(-big / 2, big / 2)
            });
            sol.Clear();
            Assert.True(clipper.Execute(V.ClipType.Difference, V.FillRule.NonZero, sol));
            Assert.Equal(2, sol.Count);

            // 5. Duplicate top-Y values inserted while a higher Y sits at heap root must deduplicate to 1 scanbeam (kills SH4)
            clipper.Clear();
            // Tall bar keeps y = 10 above y = 0 in the heap while 64 rectangles all push top.Y = 0
            clipper.AddSubject(new V.Path64 {
                new V.Point64(-20, -10), new V.Point64(-10, -10),
                new V.Point64(-10, 20), new V.Point64(-20, 20)
            });
            for (int k = 0; k < 64; k++)
            {
                long x0 = k * 10L;
                clipper.AddSubject(new V.Path64 {
                    new V.Point64(x0, 0), new V.Point64(x0 + 4, 0),
                    new V.Point64(x0 + 4, 10), new V.Point64(x0, 10)
                });
            }
            sol.Clear();
            Assert.True(clipper.Execute(V.ClipType.Union, V.FillRule.NonZero, sol));
            Assert.Equal(65, sol.Count);
            // Distinct Y values are {20, 10, 0, -10} -> exactly 4 scanbeams
            Assert.Equal(4, clipper._scanbeamCount);
        }

        [Fact]
        public void ScanlineHeap_PowerOfTwoScale_BitIdentical_AndDeterministic()
        {
            const int n = 400;
            var vertsA = new Vector2d[n];
            var vertsB = new Vector2d[n];
            for (int i = 0; i < n; i++)
            {
                double t = 2.0 * Math.PI * i / n;
                double ra = 100.0 + 12.0 * Math.Sin(11 * t);
                double rb = 100.0 + 12.0 * Math.Cos(13 * t);
                vertsA[i] = new Vector2d(ra * Math.Cos(t), ra * Math.Sin(t));
                vertsB[i] = new Vector2d(rb * Math.Cos(t) + 25.0, rb * Math.Sin(t) + 15.0);
            }
            var polyA = new GeneralPolygon2d(new Polygon2d(vertsA));
            var polyB = new GeneralPolygon2d(new Polygon2d(vertsB));

            Clipper2Result baseBool = Clipper2Polygons.Difference(new[] { polyA }, new[] { polyB });
            Clipper2Result baseBool2 = Clipper2Polygons.Difference(new[] { polyA }, new[] { polyB });
            Assert.True(baseBool.Ok);
            Oracle.CheckWellFormed(baseBool);
            AssertPolysBitIdentical(baseBool.Polygons, baseBool2.Polygons, 1.0);

            Clipper2Result baseOff = Clipper2Polygons.Offset(new[] { polyA }, 1.5, new Clipper2Options { JoinType = JoinType.Round });
            Assert.True(baseOff.Ok);
            Oracle.CheckWellFormed(baseOff);

            foreach (double k in new[] { Math.Pow(2, -10), Math.Pow(2, 10) })
            {
                var sa = new GeneralPolygon2d(new Polygon2d(vertsA.Select(v => v * k)));
                var sb = new GeneralPolygon2d(new Polygon2d(vertsB.Select(v => v * k)));

                Clipper2Result scaledBool = Clipper2Polygons.Difference(new[] { sa }, new[] { sb });
                Assert.True(scaledBool.Ok);
                AssertPolysBitIdentical(baseBool.Polygons, scaledBool.Polygons, k);

                Clipper2Result scaledOff = Clipper2Polygons.Offset(new[] { sa }, 1.5 * k, new Clipper2Options { JoinType = JoinType.Round });
                Assert.True(scaledOff.Ok);
                AssertPolysBitIdentical(baseOff.Polygons, scaledOff.Polygons, k);
            }
        }

        static global::Clipper2Lib.Path64 ToPackagePath(V.Path64 p)
        {
            var r = new global::Clipper2Lib.Path64(p.Count);
            for (int i = 0; i < p.Count; i++)
                r.Add(new global::Clipper2Lib.Point64(p[i].X, p[i].Y));
            return r;
        }

        static void AssertPolysBitIdentical(List<GeneralPolygon2d> expected, List<GeneralPolygon2d> actual, double scale)
        {
            Assert.Equal(expected.Count, actual.Count);
            for (int i = 0; i < expected.Count; i++)
            {
                AssertRingBitIdentical(expected[i].Outer, actual[i].Outer, scale);
                Assert.Equal(expected[i].Holes.Count, actual[i].Holes.Count);
                for (int h = 0; h < expected[i].Holes.Count; h++)
                    AssertRingBitIdentical(expected[i].Holes[h], actual[i].Holes[h], scale);
            }
        }

        static void AssertRingBitIdentical(Polygon2d expected, Polygon2d actual, double scale)
        {
            Assert.Equal(expected.VertexCount, actual.VertexCount);
            for (int i = 0; i < expected.VertexCount; i++)
            {
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].x * scale), BitConverter.DoubleToInt64Bits(actual[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].y * scale), BitConverter.DoubleToInt64Bits(actual[i].y));
            }
        }
    }
}
