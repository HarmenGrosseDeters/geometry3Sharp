using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryRimCollapse (#2535, track 5): the opt-in last run on a copy without its thin rim strips </summary>
    public class QuadRemesherRimCollapseTests
    {
        // a box 100 x 100 x z, one row of triangles across the rim (a CAD-like strip), n x n quads per large face
        static DMesh3 Plate(double z, int n)
        {
            const double x = 100, y = 100;
            var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int Get(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(x * i / n, y * j / n, z * k)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < n; ++i) for (int j = 0; j < n; ++j) { Q(Get(i, j, 0), Get(i, j + 1, 0), Get(i + 1, j + 1, 0), Get(i + 1, j, 0)); Q(Get(i, j, 1), Get(i + 1, j, 1), Get(i + 1, j + 1, 1), Get(i, j + 1, 1)); }
            for (int i = 0; i < n; ++i) { Q(Get(i, 0, 0), Get(i + 1, 0, 0), Get(i + 1, 0, 1), Get(i, 0, 1)); Q(Get(i, n, 0), Get(i, n, 1), Get(i + 1, n, 1), Get(i + 1, n, 0)); }
            for (int j = 0; j < n; ++j) { Q(Get(0, j, 0), Get(0, j, 1), Get(0, j + 1, 1), Get(0, j + 1, 0)); Q(Get(n, j, 0), Get(n, j + 1, 0), Get(n, j + 1, 1), Get(n, j, 1)); }
            return m;
        }

        static QuadRemesher Run(DMesh3 m, double edge, bool rim)
        {
            var q = new QuadRemesher(m) { TargetEdgeLength = edge, RetryRimCollapse = rim };
            q.Compute();
            return q;
        }

        [Fact]
        public void TheOptionIsOffByDefault() => Assert.False(new QuadRemesher(Plate(1, 8)).RetryRimCollapse);

        // the canary: a plate 0.2 target edges thick is refused by the default run and closes with the rim collapse, within half its thickness of the input
        [Fact]
        public void ThinPlate_ClosesWithTheRimCollapse()
        {
            DMesh3 m = Plate(1.0, 20);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            Assert.Equal(QuadRemeshStatus.NoFaces, Run(new DMesh3(m), edge, false).Status);
            QuadRemesher on = Run(new DMesh3(m), edge, true);
            QuadRemesher.RimCollapsedCopy(m, 0.5 * edge, out int cc);
            Assert.True(on.RimCollapsedEdges > 0, "collapsed " + cc + " status " + on.Status + " " + on.Error);
            QuadBooleanScenarioShapes.AssertClosed(on, 2, "plate");
            Assert.True(on.RimDeviation <= 0.5 * 1.0 + 1e-9, "deviation " + on.RimDeviation);
        }

        // a plate two target edges thick has no strip to collapse: nothing is collapsed and the result is the default one bit for bit
        [Fact]
        public void ThickPlate_IsUnchanged()
        {
            DMesh3 m = Plate(12.0, 20);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, false), on = Run(new DMesh3(m), edge, true);
            Assert.Equal(0, on.RimCollapsedEdges);
            Assert.Equal(off.Status, on.Status);
            if (off.Result != null) Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // the collapse only touches short edges between two creases: a thick plate loses none
        [Fact]
        public void Collapse_OnlyShortCreaseEdges()
        {
            Assert.Equal(0, Count(Plate(12.0, 20), 5.0));
            Assert.Equal(0, Count(Plate(12.0, 40), 5.0));   // (short edges along the rim and in the faces: creases and flat faces are not strips)
            Assert.True(Count(Plate(1.0, 20), 5.0) > 0);
        }

        // the tier is the last one of the top level: a plate that the finer and adapted tiers close is the same bit for bit with the option, and the option stays set
        [Fact]
        public void ClosedByAnEarlierTier_IsUnchanged()
        {
            DMesh3 m = Plate(4.0, 20);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher off = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryFinerScales = true, RetryAdaptedEdge = true };
            QuadRemesher on = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryFinerScales = true, RetryAdaptedEdge = true, RetryRimCollapse = true };
            off.Compute(); on.Compute();
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(0, on.RimCollapsedEdges);
            Assert.True(on.RetryRimCollapse);
            if (off.Result != null) Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        static int Count(DMesh3 m, double w) { QuadRemesher.RimCollapsedCopy(m, w, out int c); return c; }
    }
}
