using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;
using Edit = g3.MeshRoundingRepair.ScriptEdit;
using Kind = g3.MeshRoundingRepair.ScriptKind;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The measured drift of MeshRoundingRepair on long thin triangles (#2764, docs/internal/design/SAFE_ROUNDING_D1_DRIFT.md section 9). The flat top of a box is a fan of thin
    /// triangles about one corner; flips make it a fan about the next corner. The surface has not moved, but each triangle at the start lies over all of
    /// the thin ones now, with no corner near most of them: the measurement halved them down to the width of the bound and ran out of parts, so
    /// the repair kept the used-up bounds and refused. (Members of master only: it fails there.)
    /// </summary>
    public class MeshRoundingRepairMeasuredFanTests
    {
        // corners 0 (1, 0) and 1 (1, 1) of the top, then n + 1 points on its side x = 0
        static DMesh3 FanBox(int n)
        {
            var m = new DMesh3();
            int r = m.AppendVertex(new Vector3d(1, 0, 0.2)), q = m.AppendVertex(new Vector3d(1, 1, 0.2));
            int[] p = Enumerable.Range(0, n + 1).Select(i => m.AppendVertex(new Vector3d(0, (double)i / n, 0.2))).ToArray();
            int p0 = m.AppendVertex(Vector3d.Zero), p1 = m.AppendVertex(Vector3d.AxisY), r0 = m.AppendVertex(Vector3d.AxisX), q0 = m.AppendVertex(new Vector3d(1, 1, 0));
            for (int i = 0; i < n; ++i) {
                m.AppendTriangle(r, p[i + 1], p[i]);
                m.AppendTriangle(p0, p[i], p[i + 1]);
            }
            foreach (Index3i t in new[] {
                new Index3i(r, q, p[n]), new Index3i(p0, p[n], p1), new Index3i(p0, p1, q0), new Index3i(p0, q0, r0), new Index3i(p0, r0, r),
                new Index3i(p0, r, p[0]), new Index3i(r0, q0, q), new Index3i(r0, q, r), new Index3i(p1, p[n], q), new Index3i(p1, q, q0) })
                m.AppendTriangle(t);
            Assert.True(m.IsClosed());
            return m;
        }

        // every thin triangle flipped to the other corner, one point moved by half the bound along its edge, and the records around it measured
        static MeshRoundingRepair Measured(DMesh3 m, int n, double bound, double scale = 1)
        {
            var script = new List<Edit>();
            for (int i = n; i > 0; --i)
                script.Add(new Edit { Kind = Kind.Flip, A = 0, B = 2 + i });
            int k = 2 + n / 2;
            Vector3d along = m.GetVertex(k + 1) - m.GetVertex(k - 1);
            script.Add(new Edit { Kind = Kind.Move, A = k, P = m.GetVertex(k) + 0.5 * bound * scale * along / along.Length });
            script.Add(new Edit { Kind = Kind.Measure, A = k });
            var r = new MeshRoundingRepair(m) { MaxDisplacement = bound, SharedPositionsTouch = true, RemoveTinyComponents = false, Script = script };
            r.Apply();
            Assert.Equal(n + 1, r.ScriptAccepted.Take(n + 1).Count(ok => ok));
            return r;
        }

        [Theory]
        [InlineData(30, 1e-4, 0)]
        [InlineData(30, 1e-4, 50)]
        [InlineData(30, 1e-5, 50)]
        [InlineData(60, 1e-5, 0)]
        [InlineData(60, 1e-5, 50)]
        public void AFanFlippedToTheOtherCorner_IsMeasured(int n, double bound, double degrees)
        {
            DMesh3 m = FanBox(n);
            MeshTransforms.Rotate(m, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, degrees));
            MeshRoundingRepair r = Measured(m, n, bound);
            Assert.True(r.ScriptAccepted.Last());
            Assert.False(r.MeasuredDriftStopped);
        }

        // the work follows the number of overlaps, not the bound
        [Fact]
        public void TheParts_DoNotGrowWithASmallerBound()
        {
            long at4 = Measured(FanBox(30), 30, 1e-4).MeasuredDriftParts, at7 = Measured(FanBox(30), 30, 1e-7).MeasuredDriftParts;
            Assert.InRange(at4, 1, 6000);
            Assert.InRange(at7, 1, at4 + at4 / 4);
        }

        [Fact]
        public void AllFrames_SameRecords()
        {
            long parts = Measured(FanBox(30), 30, 1e-4).MeasuredDriftParts;
            foreach (int e in new[] { -20, 3, 30 }) {
                DMesh3 m = FanBox(30);
                double scale = Math.Pow(2, e);
                foreach (int v in m.VertexIndices().ToList())
                    m.SetVertex(v, scale * m.GetVertex(v));
                MeshRoundingRepair r = Measured(m, 30, 1e-4, scale);
                Assert.True(r.ScriptAccepted.Last());
                Assert.Equal(parts, r.MeasuredDriftParts);
            }
        }
    }
}
