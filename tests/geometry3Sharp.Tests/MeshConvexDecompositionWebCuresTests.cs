using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural regression, invariance, and determinism tests for #4710 convex decomposition cures:
    /// Cure 1 (scale-only frame fallback when centering breaks cleanliness or caller-frame checks fail)
    /// and Cure 2 (offset-bucketed concave-edge plane dedup bit-identical to linear scan).
    /// </summary>
    [Collection(WallClockCollection.Name)]   // (Cure1_PhaseMilliseconds_SumsBothRuns asserts on wall time)
    public class MeshConvexDecompositionWebCuresTests
    {
        sealed class StageRecorder : IProgress<OperationProgress>
        {
            public readonly List<string> Stages = new List<string>();
            readonly Action<OperationProgress> onReport;

            public StageRecorder(Action<OperationProgress> onReport = null)
            {
                this.onReport = onReport;
            }

            public void Report(OperationProgress value)
            {
                if (!string.IsNullOrEmpty(value.Stage))
                    Stages.Add(value.Stage);
                onReport?.Invoke(value);
            }
        }

        // =====================================================================
        // Procedural mesh builders (small, fast, deterministic)
        // =====================================================================

        /// <summary>
        /// Builds a clean closed non-convex L-shaped solid in x in [-0.2, 1.2], y in [0, 1], z in [0, 1]
        /// (center.x = 0.5 exact) whose triangles all have large area (>= 0.01) and zero self-intersections
        /// in caller coordinates, yet develops an unrepairable coplanar face overlap after centering:
        /// let u = 2^-54 (1 ULP in (-0.5, -0.25)). Two opposing large flat walls sit at x = 0.0 and x = 0.3*u
        /// over z in [0.15, 0.85], y in [0, 1] (strictly separated by 0.3*u > 0 in caller coordinates, connected
        /// via wide beveled walls so every triangle has large area). Subtracting center.x = 0.5 rounds BOTH
        /// x = 0.0 and x = 0.3*u to the exact same plane x' = -0.5, collapsing the gap into opposite-normal
        /// coplanar overlapping faces across the cut plane so the centered path fails with CutFailed;
        /// Cure 1 (center = 0, exact ScaleB) preserves the exact 0.3*u separation and succeeds cleanly.
        /// </summary>
        static DMesh3 MakeCenteringCollisionSolid()
        {
            double u = ExactPoint3.ScaleB(1.0, -54); // 1 ULP in (-0.5, -0.25)
            var poly = new Vector2d[] {
                new Vector2d(-0.2, 0.0),
                new Vector2d(1.2, 0.0),
                new Vector2d(1.2, 0.45),
                new Vector2d(0.45, 0.45),
                new Vector2d(0.45, 1.0),
                new Vector2d(0.05, 1.0),
                new Vector2d(0.3 * u, 0.85),  // inner wall top (x = 0.3*u)
                new Vector2d(0.3 * u, 0.15),  // inner wall bottom (x = 0.3*u)
                new Vector2d(-0.05, 0.10),    // bottom of clean gap
                new Vector2d(0.0, 0.15),      // outer wall bottom (x = 0.0, separated from 0.3*u)
                new Vector2d(0.0, 0.85),      // outer wall top (x = 0.0, separated from 0.3*u)
                new Vector2d(-0.2, 0.90),
            };
            return ExtrudeSimplePolygonXZ(poly, y0: 0.0, y1: 1.0);
        }

        static DMesh3 MakeSimpleLShape(double scale = 1.0)
        {
            return ExtrudeSimplePolygonXZ(new[] {
                new Vector2d(0, 0), new Vector2d(1.0 * scale, 0), new Vector2d(1.0 * scale, 0.3 * scale),
                new Vector2d(0.3 * scale, 0.3 * scale), new Vector2d(0.3 * scale, 1.0 * scale), new Vector2d(0, 1.0 * scale)
            }, y0: 0, y1: 0.4 * scale);
        }

        // Extrudes a simple CCW polygon in the (x, z) plane along y in [y0, y1] using ear-clipping caps.
        static DMesh3 ExtrudeSimplePolygonXZ(Vector2d[] poly, double y0, double y1)
        {
            int n = poly.Length;
            var m = DMesh3.WithoutNormals();
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y0, poly[i].y));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(poly[i].x, y1, poly[i].y));

            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, j);
                m.AppendTriangle(j, n + i, n + j);
            }

            var tris2d = EarClipCCW(poly);
            foreach (var t in tris2d) {
                m.AppendTriangle(t.a, t.b, t.c);
                m.AppendTriangle(n + t.a, n + t.c, n + t.b);
            }
            return m;
        }

        static List<Index3i> EarClipCCW(Vector2d[] poly)
        {
            var idx = new List<int>(poly.Length);
            for (int i = 0; i < poly.Length; ++i) idx.Add(i);
            var tris = new List<Index3i>(poly.Length - 2);
            int guard = 0;
            while (idx.Count > 3 && guard++ < poly.Length * poly.Length) {
                bool clipped = false;
                for (int k = 0; k < idx.Count; ++k) {
                    int ia = idx[(k + idx.Count - 1) % idx.Count];
                    int ib = idx[k];
                    int ic = idx[(k + 1) % idx.Count];
                    Vector2d a = poly[ia], b = poly[ib], c = poly[ic];
                    double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
                    if (area2 <= 0.0) continue;
                    bool hasInside = false;
                    for (int m = 0; m < idx.Count; ++m) {
                        int ip = idx[m];
                        if (ip == ia || ip == ib || ip == ic) continue;
                        if (PointInTri2d(poly[ip], a, b, c)) { hasInside = true; break; }
                    }
                    if (!hasInside) {
                        tris.Add(new Index3i(ia, ib, ic));
                        idx.RemoveAt(k);
                        clipped = true;
                        break;
                    }
                }
                if (!clipped) break;
            }
            if (idx.Count == 3)
                tris.Add(new Index3i(idx[0], idx[1], idx[2]));
            return tris;
        }

        static bool PointInTri2d(Vector2d p, Vector2d a, Vector2d b, Vector2d c)
        {
            double c1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
            double c2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
            double c3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
            return c1 >= 0.0 && c2 >= 0.0 && c3 >= 0.0;
        }

        static DMesh3 ScalePow2(DMesh3 src, int exp)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(
                    ExactPoint3.ScaleB(v.x, exp),
                    ExactPoint3.ScaleB(v.y, exp),
                    ExactPoint3.ScaleB(v.z, exp)));
            }
            return m;
        }

        static DMesh3 Translate(DMesh3 src, Vector3d offset)
        {
            var m = new DMesh3(src);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, m.GetVertex(vid) + offset);
            return m;
        }

        static void AssertBitIdenticalHulls(MeshConvexDecomposition a, MeshConvexDecomposition b, int scaleExpAtoB = 0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Hulls.Count, b.Hulls.Count);
            for (int hi = 0; hi < a.Hulls.Count; ++hi) {
                DMesh3 ha = a.Hulls[hi];
                DMesh3 hb = b.Hulls[hi];
                Assert.Equal(ha.VertexCount, hb.VertexCount);
                Assert.Equal(ha.TriangleCount, hb.TriangleCount);
                int[] va = ha.VertexIndices().ToArray();
                int[] vb = hb.VertexIndices().ToArray();
                for (int i = 0; i < va.Length; ++i) {
                    Vector3d pa = ha.GetVertex(va[i]);
                    Vector3d pb = hb.GetVertex(vb[i]);
                    if (scaleExpAtoB != 0) {
                        pa = new Vector3d(
                            ExactPoint3.ScaleB(pa.x, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.y, scaleExpAtoB),
                            ExactPoint3.ScaleB(pa.z, scaleExpAtoB));
                    }
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
                }
                int[] ta = ha.TriangleIndices().ToArray();
                int[] tb = hb.TriangleIndices().ToArray();
                for (int i = 0; i < ta.Length; ++i)
                    Assert.Equal(ha.GetTriangle(ta[i]), hb.GetTriangle(tb[i]));
            }
        }

        // =====================================================================
        // Cure 1: scale-only (center = 0) frame fallback
        // =====================================================================

        [Fact]
        public void Cure1_CleanInputSelfIntersectingAfterCentering_SucceedsAndMatchesPow2Scale()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));

            // Confirm the centered frame genuinely introduces self-intersections (precondition of Cure 1).
            AxisAlignedBox3d b = mesh.CachedBounds;
            var center = new Vector3d(
                ExactPoint3.ScaleB(b.Min.x, -1) + ExactPoint3.ScaleB(b.Max.x, -1),
                ExactPoint3.ScaleB(b.Min.y, -1) + ExactPoint3.ScaleB(b.Max.y, -1),
                ExactPoint3.ScaleB(b.Min.z, -1) + ExactPoint3.ScaleB(b.Max.z, -1));
            DMesh3 centered = Translate(mesh, -center);
            Assert.NotEqual(string.Empty, MeshRobustRepair.NotCleanReason(centered, checkSelfIntersections: true));

            var stages = new StageRecorder();
            var d0 = new MeshConvexDecomposition(mesh) { Progress = stages };
            Assert.True(d0.Compute(), d0.Status + ": " + d0.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d0.Status);
            Assert.True(d0.UsedUncenteredFrame, "Unclean centered mesh must run scale-only frame first");
            Assert.False(d0.UsedOverlapFallback);
            Assert.NotEmpty(stages.Stages);
            Assert.All(stages.Stages, s => Assert.Contains("_uncentered", s));
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d0, checkCertifiedConcavity: false);
            Assert.All(d0.Pieces, p => Assert.True(p.ConcavityCertified));
            Assert.True(d0.MaxConcavity <= d0.ConcavityThreshold * d0.ReferenceScale);

            // Same input scaled by 2^k must also succeed and produce exact 2^k-scaled bit-identical hulls.
            foreach (int exp in new[] { 5, -5 }) {
                DMesh3 scaled = ScalePow2(mesh, exp);
                Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(scaled, checkSelfIntersections: true));
                var ds = new MeshConvexDecomposition(scaled);
                Assert.True(ds.Compute(), $"exp={exp}: {ds.Status}: {ds.Error}");
                Assert.True(ds.UsedUncenteredFrame, $"exp={exp}: Cure 1 must trigger");
                AssertBitIdenticalHulls(d0, ds, scaleExpAtoB: exp);
            }

            // Reuse (test c): second Compute() on the same instance must reset uncenteredFrame,
            // take the scale-only frame again (UsedUncenteredFrame == true), and repeat bit-identically.
            var dAgain = new MeshConvexDecomposition(mesh);
            Assert.True(dAgain.Compute());
            Assert.True(dAgain.UsedUncenteredFrame);
            Assert.True(dAgain.Compute());
            Assert.True(dAgain.UsedUncenteredFrame, "uncenteredFrame must be reset so the second Compute() also takes the scale-only frame");
            AssertBitIdenticalHulls(d0, dAgain);
        }

        [Fact]
        public void Cure1_UtmCoordinates_StaysCenteredAndUnchanged()
        {
            DMesh3 local = MakeSimpleLShape(scale: 10.0);
            var utmOffset = new Vector3d(500000.0, 5600000.0, 100.0);
            DMesh3 utm = Translate(local, utmOffset);
            Assert.Equal(string.Empty, MeshRobustRepair.NotCleanReason(utm, checkSelfIntersections: true));

            var d = new MeshConvexDecomposition(utm);
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedUncenteredFrame, "UTM input is clean when centered and must stay on the centered path");
            Assert.False(d.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(utm, d, checkCertifiedConcavity: false);
            Assert.Equal(2, d.Hulls.Count);
        }

        // Test (a): on an unclean-centered mesh with MaxHulls = 1, the uncentered run runs first (BudgetExceeded),
        // then the centered fallback runs second (CutFailed); when both fail, the first result (BudgetExceeded) is kept
        // and UsedUncenteredFrame stays false.
        [Fact]
        public void Cure1_WhenBothRunsFail_ReturnsFirstResultAndLeavesUsedUncenteredFrameFalse()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            var stages = new StageRecorder();
            var d = new MeshConvexDecomposition(mesh) {
                MaxHulls = 1,
                Progress = stages
            };
            Assert.False(d.Compute());
            int uncIdx = stages.Stages.FindIndex(s => s.Contains("_uncentered"));
            int centIdx = stages.Stages.FindIndex(s => s == "split");
            Assert.True(uncIdx >= 0, "Expected uncentered run to execute first");
            Assert.True(centIdx > uncIdx, "Expected centered fallback run to execute after uncentered run failed");
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.False(d.UsedUncenteredFrame);
        }

        // Test (b): when centering stays clean but caller-frame verification fails (e.g. +center breaks
        // a part), Cure 1 must retry without centering and succeed with UsedUncenteredFrame == true.
        [Fact]
        public void Cure1_FailureInCallerFrame_RetriesUncenteredAndSucceeds()
        {
            DMesh3 lShape = MakeSimpleLShape(scale: 1.0);
            bool brokeFirst = false;
            var d = new MeshConvexDecomposition(lShape) {
                CallerPartTestHook = part => {
                    if (!brokeFirst) {
                        brokeFirst = true;
                        var broken = new DMesh3(part);
                        broken.RemoveTriangle(broken.TriangleIndices().First());
                        return broken;
                    }
                    return part;
                }
            };
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.True(d.UsedUncenteredFrame, "Caller-frame failure must trigger the uncentered retry");
            Assert.False(d.UsedOverlapFallback);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(lShape, d, checkCertifiedConcavity: false);
            Assert.Equal(2, d.Hulls.Count);
        }

        // Test (d1): cancelling in the first (uncentered) run of an unclean-centered mesh reports Cancelled
        // without starting the centered fallback, and the next Compute() on the same instance succeeds.
        [Fact]
        public void Cure1_CancelAtSplitUncentered_ReportsCancelledAndNextComputeSucceeds()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            using var cts = new CancellationTokenSource();
            var stages = new StageRecorder(p => {
                if (p.Stage == "split_uncentered")
                    cts.Cancel();
            });
            var d = new MeshConvexDecomposition(mesh) {
                Cancellation = cts.Token,
                Progress = stages
            };
            Assert.False(d.Compute());
            Assert.Contains("split_uncentered", stages.Stages);
            Assert.DoesNotContain("split", stages.Stages);
            Assert.Equal(ConvexDecompositionStatus.Cancelled, d.Status);
            Assert.False(d.UsedUncenteredFrame);

            // Next Compute() on the same instance without cancellation must succeed cleanly.
            d.Cancellation = CancellationToken.None;
            d.Progress = null;
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.True(d.UsedUncenteredFrame);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d, checkCertifiedConcavity: false);
        }

        // Test (d2): cancelling in the second (centered fallback) run after an uncentered-first failure reports
        // Cancelled (never restoring the first run's BudgetExceeded), and the next Compute() succeeds.
        [Fact]
        public void Cure1_CancelInCenteredFallbackRun_ReportsCancelledAndNextComputeSucceeds()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            using var cts = new CancellationTokenSource();
            var stages = new StageRecorder(p => {
                if (p.Stage == "split")
                    cts.Cancel();
            });
            var d = new MeshConvexDecomposition(mesh) {
                MaxHulls = 1,
                Cancellation = cts.Token,
                Progress = stages
            };
            Assert.False(d.Compute());
            Assert.Contains("split_uncentered", stages.Stages);
            Assert.Contains("split", stages.Stages);
            Assert.Equal(ConvexDecompositionStatus.Cancelled, d.Status);
            Assert.False(d.UsedUncenteredFrame);

            d.MaxHulls = 64;
            d.Cancellation = CancellationToken.None;
            d.Progress = null;
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.True(d.UsedUncenteredFrame);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(mesh, d, checkCertifiedConcavity: false);
        }

        // Test (d3): cancelling in the second (uncentered retry) run after a centered caller-frame failure reports
        // Cancelled (never restoring the first run's CutFailed), and the next Compute() succeeds.
        [Fact]
        public void Cure1_CancelInUncenteredFallbackAfterCallerFailure_ReportsCancelledAndNextComputeSucceeds()
        {
            DMesh3 lShape = MakeSimpleLShape(scale: 1.0);
            bool brokeFirst = false;
            using var cts = new CancellationTokenSource();
            var stages = new StageRecorder(p => {
                if (p.Stage == "split_uncentered")
                    cts.Cancel();
            });
            var d = new MeshConvexDecomposition(lShape) {
                Cancellation = cts.Token,
                Progress = stages,
                CallerPartTestHook = part => {
                    if (!brokeFirst) {
                        brokeFirst = true;
                        var broken = new DMesh3(part);
                        broken.RemoveTriangle(broken.TriangleIndices().First());
                        return broken;
                    }
                    return part;
                }
            };
            Assert.False(d.Compute());
            Assert.Contains("split", stages.Stages);
            Assert.Contains("split_uncentered", stages.Stages);
            Assert.Equal(ConvexDecompositionStatus.Cancelled, d.Status);
            Assert.False(d.UsedUncenteredFrame);

            d.Cancellation = CancellationToken.None;
            d.Progress = null;
            d.CallerPartTestHook = null;
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            Assert.Equal(ConvexDecompositionStatus.Success, d.Status);
            Assert.False(d.UsedUncenteredFrame);
            MeshConvexDecompositionOracleTests.AssertValidDecomposition(lShape, d, checkCertifiedConcavity: false);
        }

        // Test (e): a solid that fails while remaining clean when centred must NOT start a second run.
        [Fact]
        public void Cure1_FailingSolidCleanWhenCentered_DoesNotStartUncenteredRun()
        {
            DMesh3 lShape = MakeSimpleLShape(scale: 1.0);
            var stages = new StageRecorder();
            var d = new MeshConvexDecomposition(lShape) {
                MaxHulls = 1,
                ConcavityThreshold = 0.01,
                Progress = stages
            };
            Assert.False(d.Compute());
            Assert.Equal(ConvexDecompositionStatus.BudgetExceeded, d.Status);
            Assert.False(d.UsedUncenteredFrame);
            Assert.NotEmpty(stages.Stages);
            Assert.DoesNotContain(stages.Stages, s => s.Contains("_uncentered"));
        }

        // Test (f): PhaseMilliseconds after a second run must sum the times of both runs.
        [Fact]
        public void Cure1_PhaseMilliseconds_SumsBothRuns()
        {
            DMesh3 lShape = MakeSimpleLShape(scale: 1.0);
            var sw = Stopwatch.StartNew();
            long secondStartMs = -1;
            bool brokeFirst = false;

            var stages = new StageRecorder(p => {
                if (secondStartMs < 0 && p.Stage != null && p.Stage.EndsWith("_uncentered", StringComparison.Ordinal))
                    secondStartMs = sw.ElapsedMilliseconds;
            });

            var d = new MeshConvexDecomposition(lShape) {
                Progress = stages,
                CallerPartTestHook = part => {
                    if (!brokeFirst) {
                        brokeFirst = true;
                        // Ensure the first run's measured total exceeds any small timing jitter
                        // so dropping first.PhaseMilliseconds is caught deterministically.
                        Thread.Sleep(150);
                        var broken = new DMesh3(part);
                        broken.RemoveTriangle(broken.TriangleIndices().First());
                        return broken;
                    }
                    return part;
                }
            };

            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            long endMs = sw.ElapsedMilliseconds;
            Assert.True(d.UsedUncenteredFrame);
            Assert.True(secondStartMs >= 0, "Expected an _uncentered stage to be reported");

            long secondRunWallMs = endMs - secondStartMs;
            Assert.True(d.PhaseMilliseconds.TryGetValue("total", out long reportedTotalMs));
            Assert.True(
                reportedTotalMs > secondRunWallMs + 50,
                $"Expected summed total ({reportedTotalMs} ms) to include the first run (> second-run wall {secondRunWallMs} ms + 50 ms)");
        }

        // Test (f2): when an unclean-centered mesh runs uncentered first and falls back to centered,
        // PhaseMilliseconds must sum both runs (kills dropping either run's PhaseMilliseconds).
        [Fact]
        public void Cure1_PhaseMilliseconds_SumsBothRunsWhenUncenteredFirst()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            var sw = Stopwatch.StartNew();
            long secondStartMs = -1;
            bool sleptFirst = false;
            bool sleptSecond = false;

            var stages = new StageRecorder(p => {
                if (!sleptFirst && p.Stage == "split_uncentered") {
                    sleptFirst = true;
                    Thread.Sleep(150);
                }
                if (secondStartMs < 0 && p.Stage == "validate")
                    secondStartMs = sw.ElapsedMilliseconds;
                if (!sleptSecond && p.Stage == "split") {
                    sleptSecond = true;
                    Thread.Sleep(150);
                }
            });

            var d = new MeshConvexDecomposition(mesh) {
                MaxHulls = 1,
                Progress = stages
            };
            Assert.False(d.Compute());
            long endMs = sw.ElapsedMilliseconds;
            Assert.True(sleptFirst, "Expected uncentered first run to report split_uncentered");
            Assert.True(sleptSecond, "Expected centered fallback run to report split");
            Assert.True(secondStartMs >= 0, "Expected centered fallback run to start");

            long firstRunWallMs = secondStartMs;
            long secondRunWallMs = endMs - secondStartMs;
            long maxSingleRunMs = Math.Max(firstRunWallMs, secondRunWallMs);
            Assert.True(d.PhaseMilliseconds.TryGetValue("total", out long reportedTotalMs));
            Assert.True(
                reportedTotalMs > maxSingleRunMs + 50,
                $"Expected summed total ({reportedTotalMs} ms) to exceed either single run alone (first={firstRunWallMs} ms, second={secondRunWallMs} ms)");
        }

        // Test (f3): when a grouped-passenger run fails and falls back to the apart run,
        // PhaseMilliseconds must sum both runs.
        [Fact]
        public void ApartFallback_PhaseMilliseconds_SumsBothRuns()
        {
            DMesh3 host = MakeSimpleLShape(scale: 1.0);
            DMesh3 stud = ExtrudeSimplePolygonXZ(new[] {
                new Vector2d(0.62, 0.13), new Vector2d(0.66, 0.13),
                new Vector2d(0.66, 0.17), new Vector2d(0.62, 0.17)
            }, y0: 0.402, y1: 0.410);
            var mesh = new DMesh3(host);
            MeshEditor.Append(mesh, stud);

            var sw = Stopwatch.StartNew();
            long secondStartMs = -1;
            bool failedFirst = false;

            var stages = new StageRecorder(p => {
                if (secondStartMs < 0 && p.Stage != null && p.Stage.EndsWith("_apart", StringComparison.Ordinal))
                    secondStartMs = sw.ElapsedMilliseconds;
            });

            var d = new MeshConvexDecomposition(mesh) {
                Progress = stages,
                RankedPlanesTestHook = planes => {
                    if (!failedFirst) {
                        failedFirst = true;
                        Thread.Sleep(150);
                        return new List<MeshConvexDecomposition.CuttingPlane>();
                    }
                    return planes;
                }
            };
            Assert.True(d.Compute(), d.Status + ": " + d.Error);
            long endMs = sw.ElapsedMilliseconds;
            Assert.True(secondStartMs >= 0, "Expected an _apart stage to be reported");

            long secondRunWallMs = endMs - secondStartMs;
            Assert.True(d.PhaseMilliseconds.TryGetValue("total", out long reportedTotalMs));
            Assert.True(
                reportedTotalMs > secondRunWallMs + 50,
                $"Expected summed total ({reportedTotalMs} ms) to include the grouped first run (> second-run wall {secondRunWallMs} ms + 50 ms)");
        }

        [Fact]
        public void SecondFrameGroupsPassengersAgain()
        {
            DMesh3 mesh = MakeCenteringCollisionSolid();
            MeshEditor.Append(mesh, ExtrudeSimplePolygonXZ(new[] { new Vector2d(0.6, 0.5), new Vector2d(0.64, 0.5), new Vector2d(0.64, 0.54), new Vector2d(0.6, 0.54) }, y0: 0.5, y1: 0.54));
            var stages = new StageRecorder();
            var d = new MeshConvexDecomposition(mesh) { Progress = stages };
            d.RankedPlanesTestHook = planes => stages.Stages.Last().Contains("_uncentered") ? new List<MeshConvexDecomposition.CuttingPlane>() : planes;
            d.Compute();
            Assert.Contains("split_uncentered_apart", stages.Stages);
            Assert.Contains("split_apart", stages.Stages);   // the centred frame grouped the part again, failed, and ran apart
        }

        // =====================================================================
        // Cure 2: offset-bucketed plane dedup vs original linear scan
        // =====================================================================

        // Exact copy of the pre-Cure-2 linear-scan AddCandidate kept here as the bit-identical reference oracle.
        static void ReferenceAddCandidate(
            List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)> list,
            Vector3d n, double offset, double weight, double cosTol, double offsetTol, sbyte voidSide)
        {
            double ax = Math.Abs(n.x), ay = Math.Abs(n.y), az = Math.Abs(n.z);
            if ((ax >= ay && ax >= az && n.x < 0) ||
                (ay > ax && ay >= az && n.y < 0) ||
                (az > ax && az > ay && n.z < 0)) {
                n = -n;
                offset = -offset;
                voidSide = (sbyte)(-voidSide);
            }
            for (int i = 0; i < list.Count; ++i) {
                var item = list[i];
                double dot = item.Normal.Dot(n);
                if (dot >= cosTol && Math.Abs(item.Offset - offset) <= offsetTol) {
                    sbyte vs = item.VoidSide != 0 ? item.VoidSide : voidSide;
                    list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                    return;
                }
                if (dot <= -cosTol && Math.Abs(item.Offset + offset) <= offsetTol) {
                    sbyte vs = item.VoidSide != 0 ? item.VoidSide : (sbyte)(-voidSide);
                    list[i] = (item.Normal, item.Offset, item.Weight + weight, vs);
                    return;
                }
            }
            list.Add((n, offset, weight, voidSide));
        }

        [Fact]
        public void Cure2_ConcavePlaneTable_BitIdenticalToLinearScanNearBothTolerances()
        {
            const double cosTol = 0.9993908270190958; // cos(2 deg)
            const double twoDegRad = 2.0 * Math.PI / 180.0;
            const double offsetTol = 1e-3;

            var rng = new Random(47102027);
            var inputs = new List<(Vector3d N, double Offset, double Weight, sbyte VoidSide)>();

            // 1. Seed 40 base planes including near-zero offsets and sign-tie normals (x ≈ y, y ≈ z).
            var bases = new List<(Vector3d N, double Off)>();
            bases.Add((new Vector3d(1, 1, 0).Normalized, 0.0));
            bases.Add((new Vector3d(1, -1, 0).Normalized, -1e-30));
            bases.Add((new Vector3d(1, 1, 1).Normalized, offsetTol));
            bases.Add((new Vector3d(0, 1, -1).Normalized, -offsetTol));
            for (int b = 0; b < 36; ++b) {
                var v = new Vector3d(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1);
                if (v.LengthSquared < 1e-6) v = Vector3d.AxisX;
                v.Normalize();
                double off = (b < 10) ? (rng.NextDouble() * 4 - 2) * offsetTol : (rng.NextDouble() * 2 - 1) * 0.5;
                bases.Add((v, off));
            }

            // 2. Emit 1,500 planes clustered tightly around BOTH tolerances (cosTol and offsetTol),
            //    including exact-boundary, just-inside, just-outside, mirrored (-n, -off), and voidSide mixes.
            sbyte[] voidSides = { -1, 0, 1 };
            double[] angleFactors = { 0.0, 0.5, 0.999, 0.999999, 1.0, 1.000001, 1.001, 1.5 };
            double[] offsetFactors = { -1.001, -1.000001, -1.0, -0.999999, -0.5, 0.0, 0.5, 0.999999, 1.0, 1.000001, 1.001 };

            for (int k = 0; k < 1500; ++k) {
                var bp = bases[rng.Next(bases.Count)];
                Vector3d n = bp.N;
                Vector3d tmp = Math.Abs(n.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY;
                Vector3d u = n.Cross(tmp).Normalized;
                Vector3d v = n.Cross(u).Normalized;
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                Vector3d tang = Math.Cos(phi) * u + Math.Sin(phi) * v;
                double ang = twoDegRad * angleFactors[rng.Next(angleFactors.Length)];
                Vector3d pn = (Math.Cos(ang) * n + Math.Sin(ang) * tang).Normalized;
                double poff = bp.Off + offsetTol * offsetFactors[rng.Next(offsetFactors.Length)];

                if (rng.Next(2) == 0) {
                    pn = -pn;
                    poff = -poff;
                }
                double w = 0.01 + rng.NextDouble() * 2.0;
                sbyte vs = voidSides[rng.Next(voidSides.Length)];
                inputs.Add((pn, poff, w, vs));
            }

            // 3. Explicit IEEE-754 bucket-boundary & overflow edge cases.
            inputs.Add((new Vector3d(0.6, 0.8, 0.0), -1e-30, 1.0, 0));
            inputs.Add((new Vector3d(0.6, 0.8, 0.0), offsetTol, 2.0, 1));
            inputs.Add((new Vector3d(-0.6, -0.8, 0.0), -offsetTol, 3.0, -1));
            double s = Math.Sqrt(0.5);
            inputs.Add((new Vector3d(s, -s, 0.0), 0.123, 1.5, 1));
            inputs.Add((new Vector3d(s - 1e-4, -s - 1e-4, 0.0).Normalized, 0.123 + 0.5 * offsetTol, 2.5, 0));
            inputs.Add((new Vector3d(s - 1e-4, -s - 1e-4, 0.0).Normalized, -0.123 - 0.5 * offsetTol, 3.5, -1));
            inputs.Add((Vector3d.AxisZ, 1e10 * offsetTol, 1.0, 1));
            inputs.Add((Vector3d.AxisZ, 1e10 * offsetTol + 0.5 * offsetTol, 2.0, 0));
            inputs.Add((-Vector3d.AxisZ, -1e10 * offsetTol, 3.0, -1));

            var refList = new List<(Vector3d Normal, double Offset, double Weight, sbyte VoidSide)>();
            var table = new MeshConvexDecomposition.ConcavePlaneTable(cosTol, offsetTol);
            foreach (var p in inputs) {
                ReferenceAddCandidate(refList, p.N, p.Offset, p.Weight, cosTol, offsetTol, p.VoidSide);
                table.Add(p.N, p.Offset, p.Weight, p.VoidSide);
            }

            Assert.Equal(refList.Count, table.Entries.Count);
            for (int i = 0; i < refList.Count; ++i) {
                var r = refList[i];
                var a = table.Entries[i];
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.x), BitConverter.DoubleToInt64Bits(a.Normal.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.y), BitConverter.DoubleToInt64Bits(a.Normal.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Normal.z), BitConverter.DoubleToInt64Bits(a.Normal.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Offset), BitConverter.DoubleToInt64Bits(a.Offset));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r.Weight), BitConverter.DoubleToInt64Bits(a.Weight));
                Assert.Equal(r.VoidSide, a.VoidSide);
            }
        }

        // Test (g): offsets 0.9986e-3 and 1.9985e-3 at tolerance 1e-3 differ by 0.9999e-3 <= 1e-3 and must merge
        // (kills a bucket width narrower than offsetTol, e.g. 0.999 * offsetTol, which places them 2 buckets apart).
        [Fact]
        public void Cure2_ConcavePlaneTable_MergesOffsetsStraddlingNarrowBucketWidth()
        {
            const double cosTol = 0.9993908270190958;
            const double offsetTol = 1e-3;

            var table = new MeshConvexDecomposition.ConcavePlaneTable(cosTol, offsetTol);
            table.Add(Vector3d.AxisX, 0.9986e-3, 1.5, 1);
            table.Add(Vector3d.AxisX, 1.9985e-3, 2.5, 1);

            var entry = Assert.Single(table.Entries);
            Assert.Equal(4.0, entry.Weight);
        }
    }
}
