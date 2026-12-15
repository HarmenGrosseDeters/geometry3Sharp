using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryCreaseLines and PositionField.CreaseLinesOnly (#2535, probe): crease lattice lines without corner or junction pins </summary>
    public class QuadRemesherCreaseLinesTests
    {
        static DMesh3 Box(double s, int n)
        {
            var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int Get(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(s * i / n, s * j / n, s * k / n)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) { Q(Get(i, j, 0), Get(i, j + 1, 0), Get(i + 1, j + 1, 0), Get(i + 1, j, 0)); Q(Get(i, j, n), Get(i + 1, j, n), Get(i + 1, j + 1, n), Get(i, j + 1, n)); }
            for (int i = 0; i < n; ++i) for (int k = 0; k < n; ++k) { Q(Get(i, 0, k), Get(i + 1, 0, k), Get(i + 1, 0, k + 1), Get(i, 0, k + 1)); Q(Get(i, n, k), Get(i, n, k + 1), Get(i + 1, n, k + 1), Get(i + 1, n, k)); }
            for (int j = 0; j < n; ++j) for (int k = 0; k < n; ++k) { Q(Get(0, j, k), Get(0, j, k + 1), Get(0, j + 1, k + 1), Get(0, j + 1, k)); Q(Get(n, j, k), Get(n, j + 1, k), Get(n, j + 1, k + 1), Get(n, j, k + 1)); }
            return m;
        }

        [Fact]
        public void Options_AreOffByDefault()
        {
            var q = new QuadRemesher(Box(10, 4));
            Assert.False(q.RetryCreaseLines);
            Assert.False(q.CreaseLinesRun);
            Assert.False(new PositionField(Box(10, 4), null).CreaseLinesOnly);
        }

        // a run that the default closes is the same bit for bit with the ladder and the lines tier on
        [Fact]
        public void ClosedByTheDefault_IsUnchanged()
        {
            DMesh3 m = Box(100, 16);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var off = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
            var on = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryAlignCreases = true, RetryCreaseLines = true, FeaturePreservingRemeshedCopy = true };
            off.Compute(); on.Compute();
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.False(on.CreaseLinesRun);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // CreaseLinesOnly changes the constraints of the position field of a box (its corners and junctions are free instead of fixed lattice points) and still yields a field
        [Fact]
        public void CreaseLinesOnly_FreesCornersOfAPreservedCreaseField()
        {
            DMesh3 m = Box(100, 8);
            var cf = new CrossField(m) { AlignCreases = true, CreaseAngleDegrees = 45 };
            cf.Compute(); Assert.True(cf.Success);
            int Corners(bool linesOnly)
            {
                var pf = new PositionField(m, cf) { TargetEdgeLength = 20, PreserveCreases = true, CreaseAngleDegrees = 45, CreaseLinesOnly = linesOnly };
                Assert.Equal(PositionFieldStatus.Success, pf.Compute());
                int c = 0; foreach (byte k in pf.L0.Kind) if (k == 2) ++c;
                return c;
            }
            Assert.True(Corners(false) >= 8, "the eight box corners are fixed lattice points");
            Assert.True(Corners(true) < Corners(false));
        }
    }
}
