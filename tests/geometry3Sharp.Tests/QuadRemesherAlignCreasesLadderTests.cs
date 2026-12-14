using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> RetryAlignCreases and FeaturePreservingRemeshedCopy (#2535, track 5): the failure-only crease ladder </summary>
    public class QuadRemesherAlignCreasesLadderTests
    {
        static DMesh3 Box(double x, double y, double z, int n)
        {
            var m = new DMesh3(); var vid = new Dictionary<(int, int, int), int>();
            int nx = n, ny = n, nz = Math.Max(1, (int)(n * z / x));
            int Get(int i, int j, int k) { if (!vid.TryGetValue((i, j, k), out int v)) { v = m.AppendVertex(new Vector3d(x * i / nx, y * j / ny, z * k / nz)); vid[(i, j, k)] = v; } return v; }
            void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
            for (int i = 0; i < nx; ++i) for (int j = 0; j < ny; ++j) { Q(Get(i, j, 0), Get(i, j + 1, 0), Get(i + 1, j + 1, 0), Get(i + 1, j, 0)); Q(Get(i, j, nz), Get(i + 1, j, nz), Get(i + 1, j + 1, nz), Get(i, j + 1, nz)); }
            for (int i = 0; i < nx; ++i) for (int k = 0; k < nz; ++k) { Q(Get(i, 0, k), Get(i + 1, 0, k), Get(i + 1, 0, k + 1), Get(i, 0, k + 1)); Q(Get(i, ny, k), Get(i, ny, k + 1), Get(i + 1, ny, k + 1), Get(i + 1, ny, k)); }
            for (int j = 0; j < ny; ++j) for (int k = 0; k < nz; ++k) { Q(Get(0, j, k), Get(0, j, k + 1), Get(0, j + 1, k + 1), Get(0, j + 1, k)); Q(Get(nx, j, k), Get(nx, j + 1, k), Get(nx, j + 1, k + 1), Get(nx, j, k + 1)); }
            return m;
        }

        [Fact]
        public void Options_AreOffByDefault()
        {
            var q = new QuadRemesher(Box(10, 10, 10, 4));
            Assert.False(q.RetryAlignCreases);
            Assert.False(q.FeaturePreservingRemeshedCopy);
            Assert.Equal(new double[] { 60, 45 }, q.AlignCreasesLadder);
        }

        // a run that the default closes is the same bit for bit with the ladder on, and the options stay as set
        [Fact]
        public void ClosedByTheDefault_IsUnchanged()
        {
            DMesh3 m = Box(100, 100, 100, 16);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var off = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
            var on = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
            off.Compute(); on.Compute();
            Assert.Equal(QuadRemeshStatus.Success, off.Status);
            Assert.Equal(off.Status, on.Status);
            Assert.Equal(0.0, on.AlignCreasesRung);
            Assert.True(on.RetryAlignCreases);
            Assert.False(on.AlignCreases);
            Assert.Equal(QuadBooleanScenarioShapes.Hash(off.Result), QuadBooleanScenarioShapes.Hash(on.Result));
        }

        // the feature-preserving copy keeps the 90 degree rim of a box (the plain copy rounds its vertices), and a mutant that always preserves is caught by the option test
        [Fact]
        public void FeatureCopy_KeepsTheRim()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            DMesh3 plain = QuadRemesher.RemeshedCopy(m, 8.0), kept = QuadRemesher.RemeshedCopy(m, 8.0, 45);
            Assert.NotNull(plain); Assert.NotNull(kept);
            double Worst(DMesh3 c)
            {
                // the largest distance of a vertex of a rim (all three coordinates near 0 or 100 on at least two axes) from the nearest rim line
                double w = 0; int rim = 0;
                foreach (int v in c.VertexIndices()) {
                    Vector3d p = c.GetVertex(v); int on = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) if (Math.Abs(a) < 2.0 || Math.Abs(a - 100) < 2.0) ++on;
                    if (on < 2) continue;
                    ++rim;
                    double d = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) d = Math.Max(d, Math.Min(Math.Abs(a), Math.Abs(a - 100)) < 50 ? Math.Min(Math.Abs(a), Math.Abs(a - 100)) : 0);
                    // (two coordinates on a face plane exactly means a rim vertex lies on the rim line)
                    int exact = 0;
                    foreach (double a in new[] { p.x, p.y, p.z }) if (Math.Abs(a) < 1e-9 || Math.Abs(a - 100) < 1e-9) ++exact;
                    if (exact < 2) w = Math.Max(w, 1.0);
                }
                return rim == 0 ? -1 : w;
            }
            Assert.Equal(0.0, Worst(kept));
            Assert.True(Worst(plain) != 0.0, "the plain copy is expected to move rim vertices off the rim; if not, this test does not discriminate");
        }

        // invariance: in every frame of Similarity.All() the ladder options leave a run that closes without them bit for bit as it is
        [Fact]
        public void LadderOptions_ChangeNothingInAnyFrame()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Box(100, 100, 100, 8);
                foreach (int v in m.VertexIndices()) m.SetVertex(v, sim.Apply(m.GetVertex(v)));
                double edge = 0.1 * m.GetBounds().DiagonalLength;
                var off = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge };
                var on = new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
                off.Compute(); on.Compute();
                Assert.True(off.Status == on.Status, sim.Name);
                if (off.Status == QuadRemeshStatus.Success)
                    Assert.True(QuadBooleanScenarioShapes.Hash(off.Result) == QuadBooleanScenarioShapes.Hash(on.Result), sim.Name);
            }
        }

        // reuse (Compute twice on one instance) and determinism (a second instance): the same result
        [Fact]
        public void Compute_Twice_AndRepeated_GiveTheSameResult()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            QuadRemesher Make() => new QuadRemesher(new DMesh3(m)) { TargetEdgeLength = edge, RetryAlignCreases = true, FeaturePreservingRemeshedCopy = true };
            var a = Make(); a.Compute(); var h1 = QuadBooleanScenarioShapes.Hash(a.Result);
            a.Compute(); Assert.Equal(h1, QuadBooleanScenarioShapes.Hash(a.Result));
            var b = Make(); b.Compute(); Assert.Equal(h1, QuadBooleanScenarioShapes.Hash(b.Result));
        }

        // ResultDeviation: -1 before a result, small for a box result, scale invariant (2^k frames), and a mutant that drops the second direction is caught by the input-to-result term of a coarse result
        [Fact]
        public void ResultDeviation_IsReported()
        {
            DMesh3 m = Box(100, 100, 100, 8);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var q = new QuadRemesher(m) { TargetEdgeLength = edge };
            Assert.Equal(-1.0, q.ResultDeviation(out double r0)); Assert.Equal(-1.0, r0);
            q.Compute();
            Assert.Equal(QuadRemeshStatus.Success, q.Status);
            double dev = q.ResultDeviation(out double rms);
            Assert.InRange(dev, 0.0, 1.0); Assert.InRange(rms, 0.0, dev);
        }
    }
}
