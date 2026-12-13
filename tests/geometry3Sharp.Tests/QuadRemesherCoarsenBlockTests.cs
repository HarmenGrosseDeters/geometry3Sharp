using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryCoarsenBlock and PositionField.CoarsenBlockNormalDot (#2535, track 5): the two sheets of a thin plate are not merged in the coarsening of the position field </summary>
    public class QuadRemesherCoarsenBlockTests
    {
        // a plate 100 x 100 x z, n x n quads per side, with a regular grid of square holes (a perforated plate: genus hs*hs-ish handles)
        static DMesh3 Perforated(double z, int n, int hs, int p)
        {
            bool[,] solid = new bool[n, n];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) { int a = i % p, b = j % p; bool hole = i >= p && j >= p && i < n - p && j < n - p && a < hs && b < hs; solid[i, j] = !hole; }
            double c = 100.0 / n; var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int G(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(c * i, c * j, z * k)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int cc, int d) { m.AppendTriangle(a, b, cc); m.AppendTriangle(a, cc, d); }
            bool S(int i, int j) => i >= 0 && j >= 0 && i < n && j < n && solid[i, j];
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) {
                if (!solid[i, j]) continue;
                Q(G(i, j, 0), G(i, j + 1, 0), G(i + 1, j + 1, 0), G(i + 1, j, 0)); Q(G(i, j, 1), G(i + 1, j, 1), G(i + 1, j + 1, 1), G(i, j + 1, 1));
                if (!S(i, j - 1)) Q(G(i, j, 0), G(i + 1, j, 0), G(i + 1, j, 1), G(i, j, 1));
                if (!S(i, j + 1)) Q(G(i, j + 1, 0), G(i, j + 1, 1), G(i + 1, j + 1, 1), G(i + 1, j + 1, 0));
                if (!S(i - 1, j)) Q(G(i, j, 0), G(i, j, 1), G(i, j + 1, 1), G(i, j + 1, 0));
                if (!S(i + 1, j)) Q(G(i + 1, j, 0), G(i + 1, j + 1, 0), G(i + 1, j + 1, 1), G(i + 1, j, 1));
            }
            return m;
        }

        static QuadRemesher Run(DMesh3 m, bool block)
        {
            var q = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = 0.04 * m.GetBounds().DiagonalLength, RetryFinerScales = true, RetryAdaptedEdge = true, RetryCoarsenBlock = block };
            q.Compute();
            return q;
        }

        [Fact]
        public void Options_AreOffByDefault()
        {
            var q = new QuadRemesher(Perforated(1, 8, 2, 4));
            Assert.False(q.RetryCoarsenBlock);
            Assert.True(q.CoarsenBlockDot < -1);
            Assert.True(new PositionField(Perforated(1, 8, 2, 4), null).CoarsenBlockNormalDot < -1);
        }

        // the canary with a known gain: a perforated plate 0.15 target edges thick is refused with every other tier and closes with the block (at least 3 of 4 thickness copies)
        [Fact, Trait("Category", "Slow")]   // (a few runs of a 6000-triangle plate; the gain is on the whole plate)
        public void PerforatedThinPlate_ClosesWithTheBlock()
        {
            double h0 = 0.04 * 141.42; int closedOff = 0, closedOn = 0;
            for (int k = 0; k < 4; ++k) {
                DMesh3 m = Perforated(0.15 * (1 + 0.004 * (k - 2)) * h0, 40, 4, 8);
                if (Run(m, false).Status == QuadRemeshStatus.Success) ++closedOff;
                QuadRemesher on = Run(m, true);
                if (on.Status == QuadRemeshStatus.Success) { ++closedOn; Assert.True(on.CoarsenBlockRun); QuadBooleanScenarioShapes.AssertClosed(on, -16, "perforated plate"); }
            }
            Assert.Equal(0, closedOff);
            Assert.True(closedOn >= 3, "closed " + closedOn + " of 4");
        }

        // a plate that the default closes is the same bit for bit with the option, and the tier did not run
        [Fact]
        public void ClosedByTheDefault_IsUnchanged()
        {
            DMesh3 m = Perforated(12, 24, 2, 8);
            var off = Run(m, false); var on = Run(m, true);
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.False(on.CoarsenBlockRun);
            Assert.True(on.RetryCoarsenBlock);
            Assert.True(on.CoarsenBlockDot < -1);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }
    }
}
