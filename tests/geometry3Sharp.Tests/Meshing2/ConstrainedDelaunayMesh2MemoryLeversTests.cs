using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the three bit-identical M2 memory levers in <see cref="ConstrainedDelaunayMesh2.Builder"/> (#2220):
    /// (1) 2-pass dense counting sort in <c>BuildGrid</c> (with fallback to <c>ka</c>/<c>va</c> on overshoot/sparse grids),
    /// (2) streaming initial constraint pieces in <c>InsertConstraints</c>, and
    /// (3) 24-byte <c>CompactSource</c> storage with sparse detached coordinates for <c>PreloadedSources</c>.
    /// </summary>
    public class ConstrainedDelaunayMesh2MemoryLeversTests
    {
        static ConstrainedMesh2Input MakeParcels(int side)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)(2 * side * side);
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            for (int j = 0; j <= side; ++j)
                for (int i = 0; i <= side; ++i)
                    input.Points.Add(new Vector2d(300000 + 20 * i, 5600000 + 20 * j));
            for (int j = 0; j < side; ++j)
                for (int i = 0; i < side; ++i) {
                    int a = j * (side + 1) + i;
                    input.Rings.Add(new Mesh2Ring(new[] { a, a + 1, a + side + 2, a + side + 1 }, false, j * side + i + 1));
                    input.Points.Add(new Vector2d(300000 + 20 * i + 20 * Next(), 5600000 + 20 * j + 20 * Next()));
                }
            return input;
        }

        static ConstrainedMesh2Input MakeCoastline(int n)
        {
            var input = new ConstrainedMesh2Input();
            ulong s = 0x9E3779B97F4A7C15UL ^ (ulong)n;
            double Next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (s >> 11) * (1.0 / (1UL << 53)); }
            var ring = new int[n];
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n, r = 10000 * (1 + 0.01 * (Next() - 0.5));
                input.Points.Add(new Vector2d(Math.Round(500000 + r * Math.Cos(a), 2), Math.Round(5700000 + r * Math.Sin(a), 2)));
                ring[i] = i;
            }
            input.Rings.Add(new Mesh2Ring(ring));
            return input;
        }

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
        public void BuildGrid_TwoPassDense_MatchesGeneralAndSparse_CellForCellAndOutput()
        {
            var cases = new[] {
                ("parcels-20", MakeParcels(20)),
                ("crossings-120", MakeCrossings(120)),
            };
            foreach (var (name, input) in cases) {
                var bTwoPass = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
                var rTwoPass = bTwoPass.Run();
                Assert.Equal(Triangulation2Status.Success, rTwoPass.Status);
                AssertValidMesh(rTwoPass.Mesh);
                Assert.Equal(1, bTwoPass.WorkGridBuilds);
                Assert.Equal(1, bTwoPass.WorkGridTwoPassDense);
                Assert.Equal(0, bTwoPass.WorkGridHashes);
                Assert.True(bTwoPass.GridIsDenseForTests, name + " should use dense grid");

                var bGeneral = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                    ForceGeneralGridBuild = true
                };
                var rGeneral = bGeneral.Run();
                Assert.Equal(Triangulation2Status.Success, rGeneral.Status);
                Assert.Equal(1, bGeneral.WorkGridBuilds);
                Assert.Equal(0, bGeneral.WorkGridTwoPassDense);
                Assert.Equal(0, bGeneral.WorkGridHashes);
                Assert.True(bGeneral.GridIsDenseForTests);

                // Cell bounds, CSR offsets [0..cells] and cellSources must match identically.
                Assert.Equal(bGeneral.GridBoundsForTests, bTwoPass.GridBoundsForTests);
                var bounds = bTwoPass.GridBoundsForTests;
                int cells = (int)((bounds.maxCx - bounds.minCx + 1) * bounds.ny);
                for (int c = 0; c <= cells; ++c)
                    Assert.Equal(bGeneral.GridCellStartForTests[c], bTwoPass.GridCellStartForTests[c]);
                Assert.Equal(bGeneral.GridCellSourcesForTests, bTwoPass.GridCellSourcesForTests);
                Assert.Equal(bGeneral.WorkCoverCandidates, bTwoPass.WorkCoverCandidates);

                var bSparse = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                    ForceSparseGrid = true
                };
                var rSparse = bSparse.Run();
                Assert.Equal(Triangulation2Status.Success, rSparse.Status);
                Assert.Equal(0, bSparse.WorkGridTwoPassDense);
                Assert.Equal(1, bSparse.WorkGridHashes);
                Assert.False(bSparse.GridIsDenseForTests);

                ulong hTwoPass = MemoryCompactionHash.Of(rTwoPass);
                Assert.Equal(MemoryCompactionHash.Of(rGeneral), hTwoPass);
                Assert.Equal(MemoryCompactionHash.Of(rSparse), hTwoPass);
            }
        }

#if NET8_0_OR_GREATER
        [Fact]
        public void BuildGrid_TwoPassDense_AllocatesStrictlyLessThanGeneralPath()
        {
            var input = MakeParcels(50);
            // Warm up both paths once so JIT allocations are excluded.
            _ = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None).Run();
            _ = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) { ForceGeneralGridBuild = true }.Run();

            long b0 = GC.GetAllocatedBytesForCurrentThread();
            var bTwoPass = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
            var rTwoPass = bTwoPass.Run();
            long allocTwoPass = GC.GetAllocatedBytesForCurrentThread() - b0;

            long b1 = GC.GetAllocatedBytesForCurrentThread();
            var bGeneral = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) { ForceGeneralGridBuild = true };
            var rGeneral = bGeneral.Run();
            long allocGeneral = GC.GetAllocatedBytesForCurrentThread() - b1;

            Assert.Equal(1, bTwoPass.WorkGridTwoPassDense);
            Assert.Equal(0, bGeneral.WorkGridTwoPassDense);
            Assert.Equal(MemoryCompactionHash.Of(rGeneral), MemoryCompactionHash.Of(rTwoPass));
            // Eliminates ka[] (long[2m+]), va[] (int[2m+]) and fill[] (~200+ KiB on 50x50 parcels).
            Assert.True(allocGeneral - allocTwoPass > 200_000,
                $"Expected >200 KB savings from 2-pass dense BuildGrid, got general={allocGeneral}, twoPass={allocTwoPass}, diff={allocGeneral - allocTwoPass}");
        }
#endif

        [Fact]
        public void BuildGrid_TraverseCount_DetectsOvershootAndOverflow()
        {
            // Box [0, 0] x [0, 1] has 2 cells; a segment going to (1.5, 0.5) overshoots maxCx = 0.
            var start = new int[4];
            int len = 0;
            Assert.False(ConstrainedDelaunayMesh2.Builder.TraverseCount(0.2, 0.2, 1.5, 0.5, 0, 0, 0, 1, 2, start, ref len));

            // Negative overshoot (cx < minCx).
            len = 0;
            Assert.False(ConstrainedDelaunayMesh2.Builder.TraverseCount(0.8, 0.5, -0.5, 0.5, 0, 1, 0, 1, 2, start, ref len));

            // Vertical overshoot (cy > maxCy and cy < minCy).
            len = 0;
            Assert.False(ConstrainedDelaunayMesh2.Builder.TraverseCount(0.5, 0.2, 0.5, 2.5, 0, 1, 0, 1, 2, start, ref len));
            len = 0;
            Assert.False(ConstrainedDelaunayMesh2.Builder.TraverseCount(0.5, 0.8, 0.5, -0.5, 0, 1, 0, 1, 2, start, ref len));

            // Length overflow guard (len == int.MaxValue).
            len = int.MaxValue;
            Assert.False(ConstrainedDelaunayMesh2.Builder.TraverseCount(0.2, 0.2, 0.8, 0.8, 0, 1, 0, 1, 2, start, ref len));

            // Real IEEE-754 Amanatides-Woo overshoot: repeated ty += tdy accumulates past 1.0 before reaching ey,
            // so tx (slightly > 1.0) fires first and steps cx to ex + 1, outside the endpoint cell box [0..0] x [0..ey].
            double nearOne = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(1.0) - 1);
            int ey = 49;
            var tallStart = new int[(ey + 1) + 2];
            int tallLen = 0;
            bool ok = ConstrainedDelaunayMesh2.Builder.TraverseCount(0.0, 0.0, nearOne, ey, 0, 0, 0, ey, ey + 1, tallStart, ref tallLen);
            Assert.False(ok);
        }

        [Fact]
        public void BuildGrid_SparseAndOvershootAndAllHull_FallBackCleanly()
        {
            // 1) ForceSparseGrid fallback: hash dictionary path matches 2-pass dense path bit-for-bit on wide-span input.
            var sparseInput = new ConstrainedMesh2Input();
            sparseInput.Points.Add(new Vector2d(0, 0));
            sparseInput.Points.Add(new Vector2d(1, 0));
            sparseInput.Points.Add(new Vector2d(1, 1));
            sparseInput.Points.Add(new Vector2d(0, 1));
            sparseInput.Points.Add(new Vector2d(1e12, 1e12));
            sparseInput.Points.Add(new Vector2d(1e12 + 1, 1e12));
            sparseInput.Points.Add(new Vector2d(1e12 + 1, 1e12 + 1));
            sparseInput.Points.Add(new Vector2d(1e12, 1e12 + 1));
            sparseInput.Segments.Add(new Mesh2Segment(0, 1, 1));
            sparseInput.Segments.Add(new Mesh2Segment(1, 2, 2));
            sparseInput.Segments.Add(new Mesh2Segment(4, 5, 3));
            sparseInput.Segments.Add(new Mesh2Segment(5, 6, 4));
            var bDense = new ConstrainedDelaunayMesh2.Builder(sparseInput, true, CancellationToken.None);
            var rDense = bDense.Run();
            Assert.Equal(Triangulation2Status.Success, rDense.Status);
            AssertValidMesh(rDense.Mesh);
            var bForcedSparse = new ConstrainedDelaunayMesh2.Builder(sparseInput, true, CancellationToken.None) { ForceSparseGrid = true };
            var rForcedSparse = bForcedSparse.Run();
            Assert.Equal(0, bForcedSparse.WorkGridTwoPassDense);
            Assert.Equal(1, bForcedSparse.WorkGridHashes);
            Assert.False(bForcedSparse.GridIsDenseForTests);
            Assert.Equal(MemoryCompactionHash.Of(rForcedSparse), MemoryCompactionHash.Of(rDense));

            // 2) End-to-end IEEE-754 Amanatides-Woo overshoot in BuildGrid:
            //    With m = 9*9 = 81 non-hull segments spanning [0, 9] x [0, 9], side = 9.0, so gridCellX = gridCellY = 1.0 (scaled).
            //    The segment (2^-20, 0) -> (0, 9) has cx = ex = 0, sx = -1, tx = 1.0 exactly, while summing tdy = 1.0 / 9.0 nine
            //    times gives ty = 1.0000000000000002 > 1.0 at cy = 8, so tx < ty fires and steps cx to -1 < epMinCx = 0.
            //    TraverseCount detects the overshoot and BuildGrid falls back cleanly to the general ka/va path.
            int sideOver = 9;
            int totalSegs = sideOver * sideOver; // 81 -> side = 9.0 exactly
            double axOver = 1.0 / (1 << 20);     // exact power of 2, well above 2^-40 * 9
            var overshootInput = new ConstrainedMesh2Input();
            overshootInput.Points.Add(new Vector2d(axOver, 0.0));          // 0
            overshootInput.Points.Add(new Vector2d(0.0, sideOver));        // 1
            overshootInput.Points.Add(new Vector2d(sideOver, 0.0));        // 2
            overshootInput.Points.Add(new Vector2d(sideOver, sideOver));   // 3
            overshootInput.Segments.Add(new Mesh2Segment(0, 1, 1));        // overshoots cx = -1 < epMinCx = 0!
            overshootInput.Segments.Add(new Mesh2Segment(0, 2, 2));
            overshootInput.Segments.Add(new Mesh2Segment(2, 3, 3));
            overshootInput.Segments.Add(new Mesh2Segment(3, 1, 4));
            int segsNeeded = totalSegs - 4;
            int basePt = overshootInput.Points.Count;
            for (int i = 0; i <= segsNeeded; ++i)
                overshootInput.Points.Add(new Vector2d(1.0 + (sideOver - 2.0) * i / segsNeeded, 1.0));
            for (int i = 0; i < segsNeeded; ++i)
                overshootInput.Segments.Add(new Mesh2Segment(basePt + i, basePt + i + 1, (i % 5) + 1));

            var bOver = new ConstrainedDelaunayMesh2.Builder(overshootInput, true, CancellationToken.None);
            var rOver = bOver.Run();
            var bOverGeneral = new ConstrainedDelaunayMesh2.Builder(overshootInput, true, CancellationToken.None) { ForceGeneralGridBuild = true };
            var rOverGeneral = bOverGeneral.Run();
            var bOverSparse = new ConstrainedDelaunayMesh2.Builder(overshootInput, true, CancellationToken.None) { ForceSparseGrid = true };
            var rOverSparse = bOverSparse.Run();
            Assert.Equal(Triangulation2Status.Success, rOver.Status);
            Assert.Equal(1, bOver.WorkGridBuilds);
            Assert.Equal(0, bOver.WorkGridTwoPassDense); // genuinely fell back on TraverseCount overshoot!
            Assert.True(bOver.GridIsDenseForTests);      // fallback ka/va still built dense grid via TryDenseGrid
            Assert.Equal(MemoryCompactionHash.Of(rOverGeneral), MemoryCompactionHash.Of(rOver));
            Assert.Equal(MemoryCompactionHash.Of(rOverSparse), MemoryCompactionHash.Of(rOver));

            // 3) All-hull sources: BuildGrid handles minX > maxX (no non-hull sources) cleanly.
            var hullOnlyInput = new ConstrainedMesh2Input();
            hullOnlyInput.Points.Add(new Vector2d(0, 0));
            hullOnlyInput.Points.Add(new Vector2d(1, 0));
            hullOnlyInput.Points.Add(new Vector2d(0, 1));
            hullOnlyInput.Segments.Add(new Mesh2Segment(0, 1, 0, true));
            hullOnlyInput.Segments.Add(new Mesh2Segment(1, 2, 0, true));
            hullOnlyInput.Segments.Add(new Mesh2Segment(2, 0, 0, true));
            var bHull = new ConstrainedDelaunayMesh2.Builder(hullOnlyInput, true, CancellationToken.None) {
                ExtraHullFrom = 0
            };
            var rHull = bHull.Run();
            Assert.Equal(Triangulation2Status.Success, rHull.Status);
            AssertValidMesh(rHull.Mesh);
            Assert.Equal(0, bHull.WorkGridTwoPassDense);

            // 4) Natural density-rejection sparse fallback (without ForceSparseGrid):
            //    Two tiny far-apart non-hull segments (indices 0, 1) plus 1,200 hull segments (ExtraHullFrom = 2) give m = 1,202,
            //    side ~ 34.67, cellsLong = 35 * 35 = 1,225 <= 4 * m + 1024, while denseLen = 2 so cellsLong > 4 * denseLen + 1024.
            //    Both the 2-pass dense check and TryDenseGrid reject the grid naturally and fall back to the sparse hash dictionary.
            var naturalSparse = new ConstrainedMesh2Input();
            naturalSparse.Points.Add(new Vector2d(0.0, 0.0));
            naturalSparse.Points.Add(new Vector2d(1e-3, 0.0));
            naturalSparse.Points.Add(new Vector2d(1000.0, 1000.0));
            naturalSparse.Points.Add(new Vector2d(1000.0 + 1e-3, 1000.0));
            naturalSparse.Segments.Add(new Mesh2Segment(0, 1, 1));
            naturalSparse.Segments.Add(new Mesh2Segment(2, 3, 2));
            int hullCount = 1200;
            int hullBase = naturalSparse.Points.Count;
            for (int i = 0; i <= hullCount; ++i)
                naturalSparse.Points.Add(new Vector2d(10.0 + 980.0 * i / hullCount, 500.0));
            for (int i = 0; i < hullCount; ++i)
                naturalSparse.Segments.Add(new Mesh2Segment(hullBase + i, hullBase + i + 1, 0, true));
            var bNatSparse = new ConstrainedDelaunayMesh2.Builder(naturalSparse, true, CancellationToken.None) {
                ExtraHullFrom = 2
            };
            var rNatSparse = bNatSparse.Run();
            Assert.Equal(Triangulation2Status.Success, rNatSparse.Status);
            AssertValidMesh(rNatSparse.Mesh);
            Assert.Equal(1, bNatSparse.WorkGridBuilds);
            Assert.Equal(0, bNatSparse.WorkGridTwoPassDense);
            Assert.Equal(1, bNatSparse.WorkGridHashes);
            Assert.False(bNatSparse.GridIsDenseForTests);
            var bNatForced = new ConstrainedDelaunayMesh2.Builder(naturalSparse, true, CancellationToken.None) {
                ExtraHullFrom = 2,
                ForceSparseGrid = true
            };
            var rNatForced = bNatForced.Run();
            Assert.Equal(MemoryCompactionHash.Of(rNatForced), MemoryCompactionHash.Of(rNatSparse));
        }

        [Fact]
        public void CompactSource_PreloadedAttachedAndDetached_PreservesBitExactCoordsAndReuse()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0.0, 0.0));   // 0
            input.Points.Add(new Vector2d(4.0, 0.0));   // 1
            input.Points.Add(new Vector2d(4.0, 4.0));   // 2
            input.Points.Add(new Vector2d(0.0, 4.0));   // 3
            input.Points.Add(new Vector2d(2.0, 0.0));   // 4 (midpoint of bottom edge)
            input.Points.Add(new Vector2d(2.0, 2.0));   // 5 (interior point)

            // Outer ring adds 4 attached sources (indices 0..3).
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 10));

            // PreloadedSources (indices 4..7):
            // 0 (id 4): attached exact coords matching points 0 -> 1
            // 1 (id 5): detached because VA = -1, VB = -1 (original segment covering bottom edge 0->4 with marker 77 + locked)
            // 2 (id 6): detached because AX is -0.0 (bit-different from +0.0 at point 0)
            // 3 (id 7): detached because BX differs by 1e-13 from point 1's X
            double negZero = BitConverter.Int64BitsToDouble(unchecked((long)0x8000000000000000UL));
            var preloaded = new[] {
                new ConstrainedDelaunayMesh2.Source { AX = 0.0, AY = 0.0, BX = 4.0, BY = 0.0, VA = 0, VB = 1, Marker = 20, Locked = false, Input = 0 },
                new ConstrainedDelaunayMesh2.Source { AX = -1.0, AY = 0.0, BX = 5.0, BY = 0.0, VA = -1, VB = -1, Marker = 77, Locked = true, Input = 1 },
                new ConstrainedDelaunayMesh2.Source { AX = negZero, AY = 0.0, BX = 4.0, BY = 4.0, VA = 0, VB = 2, Marker = 30, Locked = false, Input = 2 },
                new ConstrainedDelaunayMesh2.Source { AX = 0.0, AY = 0.0, BX = 4.0 + 1e-13, BY = 0.0, VA = 0, VB = 1, Marker = 40, Locked = false, Input = 3 },
            };

            // Segments:
            // seg 0: uses single preloaded source [0]
            // seg 1: uses multi preloaded sources [1, 3]
            // seg 2: uses single preloaded source [2] (the -0.0 detached source)
            // seg 3: regular segment (null SegmentSourceIds) -> attached source (id 8)
            input.Segments.Add(new Mesh2Segment(0, 4, 20));
            input.Segments.Add(new Mesh2Segment(4, 1, 40));
            input.Segments.Add(new Mesh2Segment(0, 5, 30));
            input.Segments.Add(new Mesh2Segment(5, 2, 50));

            var segSrcIds = new List<int[]> {
                new[] { 0 },
                new[] { 1, 3 },
                new[] { 2 },
                null
            };

            var b = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None) {
                PreloadedSources = preloaded,
                SegmentSourceIds = segSrcIds
            };
            var r1 = b.Run();
            Assert.Equal(Triangulation2Status.Success, r1.Status);
            AssertValidMesh(r1.Mesh);

            // 4 ring sources + 4 preloaded sources + 1 regular segment = 9 sources; exactly 3 detached.
            Assert.Equal(9, b.sources.Count);
            Assert.Equal(3, b.sources.DetachedCountForTests);

            // Bit-exact verification of -0.0 on detached source id 6 (preloaded index 2).
            var sNegZero = b.sources[6];
            Assert.Equal(BitConverter.DoubleToInt64Bits(negZero), BitConverter.DoubleToInt64Bits(sNegZero.AX));
            Assert.Equal(30, sNegZero.Marker);

            // Detached source id 5 (VA=-1, VB=-1, Locked=true, Marker=77) must round-trip in b.sources and cover subsegments.
            var sDetached = b.sources[5];
            Assert.Equal(-1.0, sDetached.AX);
            Assert.Equal(5.0, sDetached.BX);
            Assert.True(sDetached.Locked);
            Assert.Equal(77, sDetached.Marker);

            // IEnumerable<Source> enumeration covers all 9 sources identically to indexer.
            var enumerated = b.sources.ToList();
            Assert.Equal(b.sources.Count, enumerated.Count);
            for (int i = 0; i < enumerated.Count; ++i) {
                var byIdx = b.sources[i];
                Assert.Equal(BitConverter.DoubleToInt64Bits(byIdx.AX), BitConverter.DoubleToInt64Bits(enumerated[i].AX));
                Assert.Equal(BitConverter.DoubleToInt64Bits(byIdx.BX), BitConverter.DoubleToInt64Bits(enumerated[i].BX));
                Assert.Equal(byIdx.Marker, enumerated[i].Marker);
                Assert.Equal(byIdx.Locked, enumerated[i].Locked);
            }

            // SavedSources on output mesh must preserve the -0.0 bit pattern and detached endpoints.
            var saved = r1.Mesh.SavedSources;
            Assert.NotNull(saved);
            Assert.Contains(saved, s => s.Marker == 30 && BitConverter.DoubleToInt64Bits(s.AX) == BitConverter.DoubleToInt64Bits(negZero));
            Assert.Contains(saved, s => s.Marker == 77 && s.Locked && s.AX == -1.0 && s.BX == 5.0);

            // Multi-source SegmentSourceIds [1, 3] on segment (4, 1) must preserve both source inputs on the subsegment.
            int seg41Idx = -1;
            for (int i = 0; i < r1.Mesh.Subsegments.Count; ++i) {
                var ss = r1.Mesh.Subsegments[i];
                if ((ss.A == 4 && ss.B == 1) || (ss.A == 1 && ss.B == 4)) { seg41Idx = i; break; }
            }
            Assert.True(seg41Idx >= 0, "expected subsegment (4, 1)");
            var seg41Inputs = r1.Mesh.SubsegmentSources[seg41Idx];
            Assert.Contains(1, seg41Inputs);
            Assert.Contains(3, seg41Inputs);

            // NearOtherSource grid query agrees with linear scan around detached sources.
            var emptyOwn = default(DelaunayKernel2.ConstraintSourceSlice);
            Assert.Equal(b.NearOtherSourceLinear(2.0, 0.0, emptyOwn), b.NearOtherSource(2.0, 0.0, emptyOwn));
            Assert.Equal(b.NearOtherSourceLinear(1.0, 3.0, emptyOwn), b.NearOtherSource(1.0, 3.0, emptyOwn));

            // Reuse check 1: running the exact same Builder instance a second time must clear detached state and match bit-for-bit.
            ulong h1 = MemoryCompactionHash.Of(r1);
            var r2 = b.Run();
            Assert.Equal(Triangulation2Status.Success, r2.Status);
            Assert.Equal(9, b.sources.Count);
            Assert.Equal(3, b.sources.DetachedCountForTests);
            Assert.Equal(h1, MemoryCompactionHash.Of(r2));

            // Reuse check 2: clearing PreloadedSources on the same Builder must leave 0 detached sources (stale entries cleared).
            b.PreloadedSources = null;
            b.SegmentSourceIds = null;
            var r3 = b.Run();
            Assert.Equal(Triangulation2Status.Success, r3.Status);
            Assert.Equal(0, b.sources.DetachedCountForTests);

            // Infinite vertex guard: adding a Source whose VA or VB equals k.Infinite must store as detached without throwing
            // IndexOutOfRangeException (BeginConstraints sets VertexCount = N + 1 while X.Length == N, Infinite == N).
            int beforeCount = b.sources.Count;
            b.sources.Add(new ConstrainedDelaunayMesh2.Source {
                AX = 0.0, AY = 0.0, BX = 1.0, BY = 2.0, VA = b.k.Infinite, VB = 0, Ring = -1, Marker = 99, Input = -1
            });
            b.sources.Add(new ConstrainedDelaunayMesh2.Source {
                AX = 1.0, AY = 2.0, BX = 0.0, BY = 0.0, VA = 0, VB = b.k.Infinite, Ring = -1, Marker = 100, Input = -1
            });
            Assert.Equal(beforeCount + 2, b.sources.Count);
            Assert.Equal(2, b.sources.DetachedCountForTests);
            Assert.Equal(99, b.sources[beforeCount].Marker);
            Assert.Equal(1.0, b.sources[beforeCount].BX);
            Assert.Equal(100, b.sources[beforeCount + 1].Marker);
            Assert.Equal(2.0, b.sources[beforeCount + 1].AY);
        }

        [Fact]
        public void InsertConstraints_StreamingNodingCaps_StillTriggerNodingLimit()
        {
            var input = MakeCrossings(20);
            try {
                ConstrainedDelaunayMesh2.Builder.StallNodingModeForTests = 1;
                var r1 = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Failed, r1.Status);
                Assert.Equal(Triangulation2FailureKind.NodingLimit, r1.FailureKind);

                ConstrainedDelaunayMesh2.Builder.StallNodingModeForTests = 2;
                var r2 = new ConstrainedDelaunayMesh2().Compute(input);
                Assert.Equal(Triangulation2Status.Failed, r2.Status);
                Assert.Equal(Triangulation2FailureKind.NodingLimit, r2.FailureKind);
            } finally {
                ConstrainedDelaunayMesh2.Builder.StallNodingModeForTests = 0;
            }
        }

        [Fact]
        public void Builder_ReuseAndDeterminism_BitIdenticalAcrossRuns()
        {
            var inputs = new[] { MakeParcels(15), MakeCoastline(200), MakeCrossings(80) };
            foreach (var input in inputs) {
                var fresh = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
                var rFresh = fresh.Run();
                Assert.Equal(Triangulation2Status.Success, rFresh.Status);
                AssertValidMesh(rFresh.Mesh);
                ulong expected = MemoryCompactionHash.Of(rFresh);

                var reused = new ConstrainedDelaunayMesh2.Builder(input, true, CancellationToken.None);
                var r1 = reused.Run();
                long g1 = reused.WorkGridBuilds, d1 = reused.WorkGridTwoPassDense;
                var r2 = reused.Run();
                Assert.Equal(expected, MemoryCompactionHash.Of(r1));
                Assert.Equal(expected, MemoryCompactionHash.Of(r2));
                Assert.Equal(g1, reused.WorkGridBuilds);
                Assert.Equal(d1, reused.WorkGridTwoPassDense);
            }
        }

        public static IEnumerable<object[]> Similarities() => Similarity.All2D().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Similarities))]
        public void SimilarityInvariance_All2D_ProducesValidMatchingMeshes(string simName)
        {
            var sim = Similarity.ByName(simName);
            var baseParcels = MakeParcels(10);
            var rBase = new ConstrainedDelaunayMesh2().Compute(baseParcels);
            Assert.Equal(Triangulation2Status.Success, rBase.Status);

            var transformed = new ConstrainedMesh2Input();
            for (int i = 0; i < baseParcels.Points.Count; ++i) {
                var p = sim.Apply(new Vector3d(baseParcels.Points[i].x, baseParcels.Points[i].y, 0));
                transformed.Points.Add(new Vector2d(p.x, p.y));
            }
            foreach (var ring in baseParcels.Rings)
                transformed.Rings.Add(new Mesh2Ring(ring.Vertices, ring.Hole, ring.Marker, ring.Locked));

            var rSim = new ConstrainedDelaunayMesh2().Compute(transformed);
            Assert.Equal(Triangulation2Status.Success, rSim.Status);
            AssertValidMesh(rSim.Mesh);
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

        [Fact]
        public void CompactSource_QualityMesh2SmoothingNearInputVertices_KeepsAttachedEndpointsBitExact()
        {
            // Outer ring + interior crossing/non-crossing constraints + interior input vertices close to the boundary,
            // refined with MinAngle, MaxAngle relocation, ODT coarsening, and SmoothSteiner passes.
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0.0, 0.0));    // 0
            input.Points.Add(new Vector2d(4.0, 0.0));    // 1
            input.Points.Add(new Vector2d(4.0, 4.0));    // 2
            input.Points.Add(new Vector2d(0.0, 4.0));    // 3
            input.Points.Add(new Vector2d(0.5, 0.4));    // 4 (near corner)
            input.Points.Add(new Vector2d(3.5, 0.6));    // 5
            input.Points.Add(new Vector2d(2.0, 2.0));    // 6 (centre)
            input.Points.Add(new Vector2d(0.6, 3.4));    // 7
            input.Points.Add(new Vector2d(3.4, 3.5));    // 8
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 10));
            input.Segments.Add(new Mesh2Segment(4, 6, 20, locked: true));
            input.Segments.Add(new Mesh2Segment(6, 8, 30));
            input.Segments.Add(new Mesh2Segment(5, 7, 40));

            var q = new QualityMesh2 {
                MinAngle = 25,
                MaxAngle = 120,
                MaxArea = 0.15,
                CoarseningRounds = 2,
                SmoothingPasses = 4
            };
            var res = q.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            AssertValidMesh(res.Mesh);
            Assert.True(res.Mesh.Vertices.Count > input.Points.Count + 20,
                "expected Steiner vertices around input vertices so smoothing/relocation runs");

            // Every input vertex stays bit-identical to its input coordinate after all smoothing/relocation passes.
            for (int i = 0; i < input.Points.Count; ++i) {
                int v = res.Mesh.InputToVertex[i];
                Assert.True(v >= 0);
                Assert.Equal(BitConverter.DoubleToInt64Bits(input.Points[i].x), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[v].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(input.Points[i].y), BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[v].y));
            }

            // Every attached SavedSource endpoint matches the live output vertex bit-for-bit.
            var saved = res.Mesh.SavedSources;
            Assert.NotNull(saved);
            Assert.True(saved.Length > 0);
            foreach (var src in saved) {
                if (src.VA >= 0 && src.VA < res.Mesh.Vertices.Count) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[src.VA].x), BitConverter.DoubleToInt64Bits(src.AX));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[src.VA].y), BitConverter.DoubleToInt64Bits(src.AY));
                }
                if (src.VB >= 0 && src.VB < res.Mesh.Vertices.Count) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[src.VB].x), BitConverter.DoubleToInt64Bits(src.BX));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(res.Mesh.Vertices[src.VB].y), BitConverter.DoubleToInt64Bits(src.BY));
                }
            }
        }

        [Fact]
        public void MakeCrossings80_MatchesPinnedMasterHash()
        {
            // Pinned against origin/master 57bcd6b3 (401 triangles, 207 vertices).
            var res = new ConstrainedDelaunayMesh2().Compute(MakeCrossings(80));
            Assert.Equal(Triangulation2Status.Success, res.Status);
            AssertValidMesh(res.Mesh);
            Assert.Equal(401, res.Mesh.TriangleCount);
            Assert.Equal(207, res.Mesh.Vertices.Count);
            Assert.Equal(0x4F55B17BE79E4633UL, MemoryCompactionHash.Of(res));
        }

        [Fact]
        public void RefineAgain_PreloadedSourcesAndSegmentSourceIds_StreamingAndExactSimilarity()
        {
            var input = new ConstrainedMesh2Input();
            input.Points.Add(new Vector2d(0.0, 0.0));
            input.Points.Add(new Vector2d(8.0, 0.0));
            input.Points.Add(new Vector2d(8.0, 8.0));
            input.Points.Add(new Vector2d(0.0, 8.0));
            input.Points.Add(new Vector2d(1.0, 4.0));
            input.Points.Add(new Vector2d(7.0, 4.0));
            input.Points.Add(new Vector2d(4.0, 1.0));
            input.Points.Add(new Vector2d(4.0, 7.0));
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, false, 10));
            input.Segments.Add(new Mesh2Segment(4, 5, 20, locked: true));
            input.Segments.Add(new Mesh2Segment(6, 7, 30));

            var cdt = new ConstrainedDelaunayMesh2().Compute(input);
            Assert.Equal(Triangulation2Status.Success, cdt.Status);
            AssertValidMesh(cdt.Mesh);

            var areas = new double?[cdt.Mesh.TriangleCount];
            for (int t = 0; t < areas.Length; ++t) areas[t] = 0.5;

            // QualityMesh2.Refine(ConstrainedMesh2) exercises Builder with PreloadedSources + SegmentSourceIds.
            var q = new QualityMesh2 { MinAngle = 20 };
            var ref1 = q.Refine(cdt.Mesh, areas);
            var ref2 = q.Refine(cdt.Mesh, areas);
            Assert.Equal(Triangulation2Status.Success, ref1.Status);
            Assert.Equal(Triangulation2Status.Success, ref2.Status);
            AssertValidMesh(ref1.Mesh);
            Assert.True(ref1.Mesh.TriangleCount > cdt.Mesh.TriangleCount);
            Assert.Equal(MemoryCompactionHash.Of(ref1), MemoryCompactionHash.Of(ref2));
            Assert.Contains(ref1.Mesh.Subsegments, s => s.Marker == 20 && s.Locked);
            Assert.Contains(ref1.Mesh.Subsegments, s => s.Marker == 30);

            // Exact similarities (scale 2^k, exact 90-degree rotations, exact shifts) stay bit-identical through Refine.
            foreach (var sim in Similarity.All2D()) {
                if (!sim.IsExact) continue;
                var tInput = new ConstrainedMesh2Input();
                for (int i = 0; i < input.Points.Count; ++i) {
                    var p = sim.Apply(new Vector3d(input.Points[i].x, input.Points[i].y, 0));
                    tInput.Points.Add(new Vector2d(p.x, p.y));
                }
                foreach (var ring in input.Rings)
                    tInput.Rings.Add(new Mesh2Ring(ring.Vertices, ring.Hole, ring.Marker, ring.Locked));
                foreach (var seg in input.Segments)
                    tInput.Segments.Add(new Mesh2Segment(seg.A, seg.B, seg.Marker, seg.Locked));

                var tCdt = new ConstrainedDelaunayMesh2().Compute(tInput);
                Assert.Equal(Triangulation2Status.Success, tCdt.Status);
                Assert.Equal(cdt.Mesh.TriangleCount, tCdt.Mesh.TriangleCount);
                // Scale the area cap by the exact linear scale factor squared.
                double linearScale = (tInput.Points[1] - tInput.Points[0]).Length / (input.Points[1] - input.Points[0]).Length;
                var tAreas = new double?[tCdt.Mesh.TriangleCount];
                for (int t = 0; t < tAreas.Length; ++t) tAreas[t] = 0.5 * linearScale * linearScale;
                var tRef = new QualityMesh2 { MinAngle = 20 }.Refine(tCdt.Mesh, tAreas);
                Assert.Equal(Triangulation2Status.Success, tRef.Status);
                AssertValidMesh(tRef.Mesh);
                Assert.Equal(ref1.Mesh.Vertices.Count, tRef.Mesh.Vertices.Count);
                Assert.Equal(ref1.Mesh.TriangleCount, tRef.Mesh.TriangleCount);
                Assert.Equal(ref1.Mesh.Subsegments.Count, tRef.Mesh.Subsegments.Count);
                for (int i = 0; i < ref1.Mesh.Vertices.Count; ++i) {
                    var expected = sim.Apply(new Vector3d(ref1.Mesh.Vertices[i].x, ref1.Mesh.Vertices[i].y, 0));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.x), BitConverter.DoubleToInt64Bits(tRef.Mesh.Vertices[i].x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected.y), BitConverter.DoubleToInt64Bits(tRef.Mesh.Vertices[i].y));
                }
            }
        }
    }
}

