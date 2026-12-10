// Copyright (c) geometry3Sharp contributors. Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1.0.txt
using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The rounding threshold of MeshMiteredOffset's booleans at small distances (#2145), on its own. The behaviour is tested in
    /// MeshMiteredOffsetSmallDistanceTests, which compiles against the library before #2145.
    /// </summary>
    public class MeshMiteredOffsetSmallDistanceThresholdTests
    {
        // the threshold itself: the default 1e-12 from d = 1e-4 diag up (so those results are what they were), c (d/diag)^2 below, the default for a zero diagonal
        [Fact]
        public void RoundingDegenerateArea_IsTheDefaultAboveATenThousandthOfTheDiagonal()
        {
            double c = MeshMiteredOffset.SmallOffsetDegenerateAreaFactor;
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1.0, 10.0));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(0.1, 1.0));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1e-4, 1.0));
            Assert.Equal(c * 1e-5 * 1e-5, MeshMiteredOffset.rounding_degenerate_area(1e-5, 1.0));
            Assert.Equal(c * 1e-5 * 1e-5, MeshMiteredOffset.rounding_degenerate_area(1e-5 * 1024, 1024));
            Assert.Equal(1e-12, MeshMiteredOffset.rounding_degenerate_area(1e-6, 0.0));
        }

        static MeshMiteredOffset Run(DMesh3 m, double relative, long maxPieces = 0)
        {
            var op = new MeshMiteredOffset { Mesh = m, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = relative * m.CachedBounds.DiagonalLength, MaxPieces = maxPieces };
            op.Compute();
            return op;
        }

        static DMesh3 Box6()
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(3, 3, 3), new Vector3d(3, 3, 3)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // the fallback runs exactly when the default run is refused for degenerate triangles at d < 1e-4 diag, and then once:
        // - a box at 1e-6 (refused by the default run, RoundingNotClean): one fallback run, Success;
        // - a box at 1e-6 with MaxPieces = 1 (refused by the default run with BudgetExceeded, not RoundingNotClean): no fallback run;
        // - a box at 1e-5 and at 1e-3, and a box with a tiny box at 1e-5 (the default run succeeds): no fallback run;
        // - a star at 2e-4 (above the limit; its default run succeeds): no fallback run.
        // A refusal by both runs is Fallback_KeptTinyComponent_ReachesTheFinalCheck (the star at 1e-6 takes 3 s alone, up to 10 s in parallel runs).
        [Theory]
        [InlineData("box", 1e-6, 0L, 1, MeshMiteredOffset.OffsetStatus.Success)]
        [InlineData("box", 1e-6, 1L, 0, MeshMiteredOffset.OffsetStatus.BudgetExceeded)]
        [InlineData("box", 1e-5, 0L, 0, MeshMiteredOffset.OffsetStatus.Success)]
        [InlineData("box", 1e-3, 0L, 0, MeshMiteredOffset.OffsetStatus.Success)]
        [InlineData("boxtiny", 1e-5, 0L, 0, MeshMiteredOffset.OffsetStatus.Success)]
        [InlineData("star", 2e-4, 0L, 0, MeshMiteredOffset.OffsetStatus.Success)]
        public void Fallback_RunsOnlyOnARefusalBelowTheLimit_AndOnce(string shape, double relative, long maxPieces, int runs, MeshMiteredOffset.OffsetStatus status)
        {
            DMesh3 m = shape == "box" ? Box6() : shape == "boxtiny" ? MeshMiteredOffsetSmallDistanceTests.BoxWithTinyBox(3e-6) : Star();
            var op = Run(m, relative, maxPieces);
            Assert.Equal(runs, op.SmallOffsetFallbackRuns);
            Assert.True(op.Status == status, $"{op.Status} {op.Error}");
        }

        // reuse: the trigger of one Compute does not carry over to the next. A box at 1e-6 runs the fallback (Success); on the same instance with
        // MaxPieces = 1 the default run is refused with BudgetExceeded, and no fallback runs.
        [Fact]
        public void Fallback_Reuse_ABudgetRefusalAfterAFallbackRun_RunsNoFallback()
        {
            DMesh3 box = Box6();
            var op = new MeshMiteredOffset { Mesh = box, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 1e-6 * box.CachedBounds.DiagonalLength };
            Assert.True(op.Compute(), $"{op.Status} {op.Error}");
            Assert.Equal(1, op.SmallOffsetFallbackRuns);
            op.MaxPieces = 1;
            Assert.False(op.Compute());
            Assert.Equal(MeshMiteredOffset.OffsetStatus.BudgetExceeded, op.Status);
            Assert.Equal(0, op.SmallOffsetFallbackRuns);
            Assert.Null(op.Result);
        }

        // N3: on the fallback path the repair keeps a small closed component that the default repair would remove (its area is below
        // 1e4 * 1e-12 diag^2 but above 1e4 * c (d/diag)^2 diag^2); it then reaches the final check. A box with a tiny box (edge 3e-7 of the
        // diagonal) at d = 2e-7: the fallback runs and the final check refuses (degenerate triangles ~2.2e-13 * diag^2 < 1e-12 * diag^2),
        // with the cause; nothing is dropped silently. At 3e-5 / 1e-6 (C1 removes corner-slab slivers) and 1e-3 / 1e-6 the fallback succeeds.
        [Fact]
        public void Fallback_KeptTinyComponent_ReachesTheFinalCheck()
        {
            var refused = Run(MeshMiteredOffsetSmallDistanceTests.BoxWithTinyBox(3e-7), 2e-7);
            Assert.Equal(1, refused.SmallOffsetFallbackRuns);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, refused.Status);
            Assert.Contains("cleanliness verification: degenerate triangles", refused.Error);
            Assert.Contains("#2145", refused.Error);

            var cleanSmall = Run(MeshMiteredOffsetSmallDistanceTests.BoxWithTinyBox(3e-5), 1e-6);
            Assert.Equal(1, cleanSmall.SmallOffsetFallbackRuns);
            Assert.True(cleanSmall.Status == MeshMiteredOffset.OffsetStatus.Success, $"{cleanSmall.Status} {cleanSmall.Error}");
            Assert.True(cleanSmall.RoundingClean);
            Assert.Equal(2, MeshConnectedComponents.Separate(cleanSmall.Result).Count());
            Assert.Equal(24, cleanSmall.Result.TriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cleanSmall.Result, checkSelfIntersections: true));

            var kept = Run(MeshMiteredOffsetSmallDistanceTests.BoxWithTinyBox(1e-3), 1e-6);
            Assert.Equal(1, kept.SmallOffsetFallbackRuns);
            Assert.True(kept.Status == MeshMiteredOffset.OffsetStatus.Success, $"{kept.Status} {kept.Error}");
            Assert.True(kept.RoundingClean);
            Assert.Equal(2, MeshConnectedComponents.Separate(kept.Result).Count());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(kept.Result, checkSelfIntersections: true));
        }

        static DMesh3 Star()
        {
            var m = new DMesh3();
            int k = 5, n = 2 * k;
            var bot = new int[n];
            var top = new int[n];
            for (int i = 0; i < n; i++) {
                double a = Math.PI * i / k, r = (i % 2 == 0) ? 3 : 0.6;
                bot[i] = m.AppendVertex(new Vector3d(r * g3.CoreMathPort.CoreMath.Cos(a), r * g3.CoreMathPort.CoreMath.Sin(a), 0));
                top[i] = m.AppendVertex(new Vector3d(r * g3.CoreMathPort.CoreMath.Cos(a), r * g3.CoreMathPort.CoreMath.Sin(a), 6));
            }
            int cb = m.AppendVertex(new Vector3d(0, 0, 0)), ct = m.AppendVertex(new Vector3d(0, 0, 6));
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                m.AppendTriangle(cb, bot[j], bot[i]); m.AppendTriangle(ct, top[i], top[j]);
                m.AppendTriangle(bot[i], bot[j], top[j]); m.AppendTriangle(bot[i], top[j], top[i]);
            }
            return m;
        }
    }
}
