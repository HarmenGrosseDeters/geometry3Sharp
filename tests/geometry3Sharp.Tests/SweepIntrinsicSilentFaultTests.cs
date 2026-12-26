using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Sweeps and intrinsic triangulations that answered with a wrong result (bug hunt wave T5-8, #3930).</summary>
    public class SweepIntrinsicSilentFaultTests
    {
        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh();
        }

        // a box wholly inside another, with a time limit of 0 (a check of the start position only)
        [Fact]
        public void SweepWithTimeLimitZeroFindsANestedSolid()
        {
            var inner = MakeBox(new Vector3d(1, 1, 1), new Vector3d(2, 2, 2));
            var outer = MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4));
            var sweep = new MeshSweepCollision(inner, Vector3d.Zero, outer) {
                SolidParts = true,
                ExactCertification = true
            };
            sweep.Options.TimeLimit = 0.0; // valid per CcdOptions.IsValid()
            var st = sweep.Compute();
            Assert.Equal(MeshSweepStatus.Collision, st);
            Assert.Equal(0.0, sweep.EarliestTimeOfImpact);
            Assert.NotEmpty(sweep.Contacts);
        }

        // a strip so sheared that it needs more flips than a limit linear in the triangle count allows
        [Fact]
        public void FlipToDelaunayFinishesAShearedStrip()
        {
            var strip = new DMesh3();
            int n = 2000;
            double S = 800.0;
            for (int i = 0; i <= n; ++i) strip.AppendVertex(new Vector3d(i, 0, 0));
            for (int i = 0; i <= n; ++i) strip.AppendVertex(new Vector3d(S + i, 0.1, 0));
            for (int i = 0; i < n; ++i) {
                int b0 = i, b1 = i + 1, t0 = (n + 1) + i, t1 = (n + 1) + i + 1;
                strip.AppendTriangle(b0, b1, t0);
                strip.AppendTriangle(b1, t1, t0);
            }
            var intr = new IntrinsicTriangulation(strip, 0.0);
            Assert.False(intr.HasLengthDisparity);
            int flips = intr.FlipToDelaunay();
            bool isDel = intr.IsDelaunay(1e-6);
            double minCotan = Enumerable.Range(0, intr.HalfedgeCount)
                .Where(h => intr.Twin(h) > h)
                .Min(h => intr.OppositeCotan(h) + intr.OppositeCotan(intr.Twin(h)));
            Assert.True(isDel, $"FlipToDelaunay returned silently after {flips} flips with IsDelaunay()=false (minCotanSum={minCotan:G6})!");
        }

        // with a tolerance below the rounding, the flips on points of one circle go round and round until the limit: that must not take F^2 flips
        [Fact]
        public void FlipToDelaunay_ToleranceZero_StopsAfterALinearNumberOfFlips()
        {
            const int K = 137, N = 40;
            var mesh = new DMesh3();
            for (int i = 0; i < K; ++i) mesh.AppendVertex(new Vector3d(Math.Cos(i * 2 * Math.PI / K), Math.Sin(i * 2 * Math.PI / K), 0));
            for (int i = 1; i < K - 1; ++i) mesh.AppendTriangle(0, i, i + 1);
            var ground = new List<int>();
            for (int i = 0; i <= N; ++i)
                for (int j = 0; j <= N; ++j) ground.Add(mesh.AppendVertex(new Vector3d(5 + i, j, 0)));
            for (int i = 0; i < N; ++i)
                for (int j = 0; j < N; ++j) {
                    int p = i * (N + 1) + j, q = p + N + 1;
                    mesh.AppendTriangle(ground[p], ground[q], ground[q + 1]);
                    mesh.AppendTriangle(ground[p], ground[q + 1], ground[p + 1]);
                }
            var intr = new IntrinsicTriangulation(mesh, 0.0);
            Assert.InRange(intr.FlipToDelaunay(0), 0, 300 * mesh.TriangleCount + 1000);
            Assert.True(intr.IsDelaunay(1e-10));
        }

        // edges of a prism after many flips cross the input more often than a plain walk allows
        [Fact]
        public void TraceEdgeReachesTheHeadOfALongEdge()
        {
            var cyl = new DMesh3();
            double r = 1.0, h = 1.0;
            for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; cyl.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0)); }
            for (int k = 0; k < 3; ++k) { double a = 2 * Math.PI * k / 3; cyl.AppendVertex(new Vector3d(r * Math.Cos(a), r * Math.Sin(a), h)); }
            for (int k = 0; k < 3; ++k) {
                int kn = (k + 1) % 3;
                cyl.AppendTriangle(k, kn, 3 + kn);
                cyl.AppendTriangle(k, 3 + kn, 3 + k);
            }
            var intr = new IntrinsicTriangulation(cyl, 0.0);
            int totalFlips = 0;
            var prevSet = new HashSet<int>();
            for (int step = 0; step < 35; ++step) {
                var toFlip = new List<int>();
                for (int hh = 0; hh < intr.HalfedgeCount; ++hh) {
                    int tw = intr.Twin(hh);
                    if (tw < hh) continue;
                    if (prevSet.Contains(hh)) continue;
                    if (step == 0 && intr.Length(hh) > 1.5) continue;
                    toFlip.Add(hh);
                }
                prevSet.Clear();
                foreach (int hh in toFlip)
                    if (intr.FlipEdge(hh)) { totalFlips++; prevSet.Add(Math.Min(hh, intr.Twin(hh))); }
            }
            Assert.True(intr.CheckConsistency(out string reason), $"Expected consistent intrinsic triangulation, got: {reason}");
            double maxEndErr = 0, maxLen = 0;
            int worstH = -1, worstPts = 0;
            for (int hh = 0; hh < intr.HalfedgeCount; ++hh) {
                if (intr.Twin(hh) < hh) continue;
                var path = intr.TraceEdge(hh);
                Vector3d expEnd = intr.VertexPosition(intr.Head(hh));
                double err = path[path.Count - 1].Distance(expEnd);
                if (intr.Length(hh) > maxLen) maxLen = intr.Length(hh);
                if (err > maxEndErr) { maxEndErr = err; worstH = hh; worstPts = path.Count; }
            }
            Assert.True(maxEndErr < 1e-4, $"TraceEdge silently returned a truncated path ending {maxEndErr:G8} away from Head(h) (pathPts={worstPts})!");
        }
    }
}
