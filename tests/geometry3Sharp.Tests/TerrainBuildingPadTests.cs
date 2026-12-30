// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP008
using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainBuildingPadTests
    {
        static Polygon2d Rect(double x0, double y0, double x1, double y1)
        {
            return new Polygon2d(new[] {
                new Vector2d(x0, y0),
                new Vector2d(x1, y0),
                new Vector2d(x1, y1),
                new Vector2d(x0, y1)
            });
        }

        static double RelDiff(double a, double b)
        {
            double denom = Math.Max(1e-12, Math.Max(Math.Abs(a), Math.Abs(b)));
            return Math.Abs(a - b) / denom;
        }

        static void AssertMatchesVolumeDiff(HeightGrid before, TerrainBuildingPad pad, double relTol = 1e-12)
        {
            HeightGrid after = pad.BuildModifiedGrid(before);
            var vd = new TerrainVolumeDifference(before.BuildMesh(), after.BuildMesh());
            Assert.True(vd.Compute(), "TerrainVolumeDifference failed");
            Assert.True(RelDiff(pad.CutVolume, vd.CutVolume) < relTol,
                $"CutVolume mismatch: pad={pad.CutVolume:R}, vd={vd.CutVolume:R}, rel={RelDiff(pad.CutVolume, vd.CutVolume):E3}");
            Assert.True(RelDiff(pad.FillVolume, vd.FillVolume) < relTol,
                $"FillVolume mismatch: pad={pad.FillVolume:R}, vd={vd.FillVolume:R}, rel={RelDiff(pad.FillVolume, vd.FillVolume):E3}");
        }

        [Fact]
        public void FlatPlane_FixedElevation_MatchesAnalyticalFrustumAndVolumeDiff()
        {
            double L = 20.0, H = 4.0, s = 1.0;
            double exactFrustum = L * L * H + 2.0 * L * H * H / s + (Math.PI / 3.0) * H * H * H / (s * s);
            double coarseErr = 0.0;

            foreach (double dx in new[] { 2.0, 1.0, 0.5 }) {
                double extent = 44.0;
                int n = (int)Math.Round(extent / dx) + 1;
                var g = new HeightGrid(new double[n * n], n, n, 0, 0, dx);
                var pad = new TerrainBuildingPad {
                    Grid = g,
                    Polygon = Rect(12.0, 12.0, 32.0, 32.0),
                    CutSlope = SlopeSpec.Ratio(1.0 / s),
                    FillSlope = SlopeSpec.Ratio(1.0 / s),
                    FixedElevation = H
                };
                Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
                Assert.Equal(0.0, pad.CutVolume);
                Assert.Equal(pad.FillVolume, pad.DeficitVolume);
                Assert.Equal(0.0, pad.SurplusVolume);
                Assert.Equal(-pad.FillVolume, pad.EarthBalance);
                Assert.Equal(0, pad.BisectionIterations);

                double err = Math.Abs(pad.FillVolume - exactFrustum) / exactFrustum;
                if (dx == 2.0) {
                    coarseErr = err;
                    Assert.True(err < 1e-3, $"Expected < 0.1% frustum error at dx=2.0, got {err:P4}");
                } else {
                    Assert.True(err < coarseErr, $"Expected error at dx={dx} ({err:E3}) below coarse dx=2.0 ({coarseErr:E3})");
                    Assert.True(err < 1e-4, $"Expected < 0.01% frustum error at dx={dx}, got {err:P4}");
                }

                if (dx >= 1.0)
                    AssertMatchesVolumeDiff(g, pad, 1e-12);
            }
        }

        [Fact]
        public void TiltedPlane_SymmetricBalance_MatchesZeroAndVolumeDiff()
        {
            int n = 61;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    z[i + n * j] = 0.2 * (i - 30.0);
            var g = new HeightGrid(z, n, n, 0, 0, 1.0);
            var pad = new TerrainBuildingPad {
                Grid = g,
                Polygon = Rect(22, 22, 38, 38),
                CutSlope = SlopeSpec.Ratio(1.0),
                FillSlope = SlopeSpec.Ratio(1.0),
                SwellFactor = 1.0
            };

            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            Assert.True(Math.Abs(pad.PadElevation) < 1e-6, $"Expected ~0.0, got {pad.PadElevation}");
            Assert.True(pad.CutVolume > 100.0 && pad.FillVolume > 100.0);
            Assert.True(Math.Abs(pad.CutVolume - pad.FillVolume) / pad.FillVolume < 1e-6);
            AssertMatchesVolumeDiff(g, pad, 1e-12);

            HeightGrid after = pad.BuildModifiedGrid(g);
            int actualMinI = int.MaxValue, actualMinJ = int.MaxValue, actualMaxI = int.MinValue, actualMaxJ = int.MinValue;
            int actualCount = 0;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    if (after[i, j] != g[i, j]) {
                        actualCount++;
                        if (i < actualMinI) actualMinI = i;
                        if (i > actualMaxI) actualMaxI = i;
                        if (j < actualMinJ) actualMinJ = j;
                        if (j > actualMaxJ) actualMaxJ = j;
                    }
            Assert.Equal(actualCount, pad.ChangedNodeCount);
            Assert.Equal(actualMinI, pad.ChangedMinI);
            Assert.Equal(actualMinJ, pad.ChangedMinJ);
            Assert.Equal(actualMaxI, pad.ChangedMaxI);
            Assert.Equal(actualMaxJ, pad.ChangedMaxJ);
            Assert.Equal(new AxisAlignedBox2d(g.X(actualMinI), g.Y(actualMinJ), g.X(actualMaxI), g.Y(actualMaxJ)), pad.ChangedBounds);
        }

        [Fact]
        public void SwellFactor_UnequalSlopes_AndFixedSurplusDeficit()
        {
            int n = 65;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    z[i + n * j] = 0.15 * (i - 32.0) + 0.05 * (j - 32.0);
            var g = new HeightGrid(z, n, n, 0, 0, 1.0);
            Polygon2d poly = Rect(24, 24, 40, 40);

            var elevs = new List<double>();
            foreach (double swell in new[] { 0.85, 1.0, 1.25 }) {
                var pad = new TerrainBuildingPad {
                    Grid = g,
                    Polygon = poly,
                    CutSlope = SlopeSpec.Ratio(0.8),
                    FillSlope = SlopeSpec.Ratio(2.0),
                    SwellFactor = swell
                };
                Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
                Assert.True(pad.BisectionIterations > 0);
                Assert.True(Math.Abs(pad.CutVolume * swell - pad.FillVolume) / pad.FillVolume < 1e-5);
                AssertMatchesVolumeDiff(g, pad, 1e-12);
                elevs.Add(pad.PadElevation);
            }
            Assert.True(elevs[0] < elevs[1] && elevs[1] < elevs[2],
                $"Expected monotonic elevation with SwellFactor: {elevs[0]}, {elevs[1]}, {elevs[2]}");

            // Fixed elevation below equilibrium produces surplus; above produces deficit.
            var low = new TerrainBuildingPad {
                Grid = g, Polygon = poly, CutSlope = SlopeSpec.Ratio(0.8), FillSlope = SlopeSpec.Ratio(2.0),
                SwellFactor = 1.25, FixedElevation = elevs[2] - 1.5
            };
            Assert.True(low.Compute());
            Assert.True(low.SurplusVolume > 0.0 && low.DeficitVolume == 0.0 && low.EarthBalance > 0.0);
            AssertMatchesVolumeDiff(g, low, 1e-12);

            var high = new TerrainBuildingPad {
                Grid = g, Polygon = poly, CutSlope = SlopeSpec.Ratio(0.8), FillSlope = SlopeSpec.Ratio(2.0),
                SwellFactor = 1.25, FixedElevation = elevs[2] + 1.5
            };
            Assert.True(high.Compute());
            Assert.True(high.DeficitVolume > 0.0 && high.SurplusVolume == 0.0 && high.EarthBalance < 0.0);
            AssertMatchesVolumeDiff(g, high, 1e-12);
        }

        [Fact]
        public void MesaAndTrench_OutsidePadRangeBracket_Converges()
        {
            int n = 65;
            // Mesa: pad at z=10, surrounding terrain at z=0 -> balanced h* must lie strictly below 10.
            var zMesa = new double[n * n];
            for (int j = 28; j <= 36; ++j)
                for (int i = 28; i <= 36; ++i)
                    zMesa[i + n * j] = 10.0;
            var gMesa = new HeightGrid(zMesa, n, n, 0, 0, 1.0);
            var pMesa = new TerrainBuildingPad {
                Grid = gMesa, Polygon = Rect(28, 28, 36, 36),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(pMesa.Compute(), pMesa.Status + ": " + pMesa.Message);
            Assert.True(pMesa.PadElevation > 0.0 && pMesa.PadElevation < 10.0, $"Unexpected mesa h={pMesa.PadElevation}");
            Assert.True(Math.Abs(pMesa.EarthBalance) / pMesa.FillVolume < 1e-5);
            AssertMatchesVolumeDiff(gMesa, pMesa, 1e-12);

            // Trench: pad at z=-10, surrounding terrain at z=0 -> balanced h* must lie strictly above -10.
            var zTrench = new double[n * n];
            for (int j = 28; j <= 36; ++j)
                for (int i = 28; i <= 36; ++i)
                    zTrench[i + n * j] = -10.0;
            var gTrench = new HeightGrid(zTrench, n, n, 0, 0, 1.0);
            var pTrench = new TerrainBuildingPad {
                Grid = gTrench, Polygon = Rect(28, 28, 36, 36),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(pTrench.Compute(), pTrench.Status + ": " + pTrench.Message);
            Assert.True(pTrench.PadElevation < 0.0 && pTrench.PadElevation > -10.0, $"Unexpected trench h={pTrench.PadElevation}");
            Assert.True(Math.Abs(pTrench.EarthBalance) / pTrench.FillVolume < 1e-5);
            AssertMatchesVolumeDiff(gTrench, pTrench, 1e-12);
        }

        [Fact]
        public void NonConvexLShape_AndRidgeSeparatedValley_LeavesValleyUntouched()
        {
            // Non-convex L-shape on undulating terrain matches TerrainVolumeDifference.
            int n = 65;
            var z = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    z[i + n * j] = 2.0 * Math.Sin(i * 0.12) * Math.Cos(j * 0.11);
            var g = new HeightGrid(z, n, n, 0, 0, 1.0);
            var lPoly = new Polygon2d(new[] {
                new Vector2d(24, 24), new Vector2d(40, 24), new Vector2d(40, 31),
                new Vector2d(31, 31), new Vector2d(31, 40), new Vector2d(24, 40)
            });
            var padL = new TerrainBuildingPad {
                Grid = g, Polygon = lPoly, CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(padL.Compute(), padL.Status + ": " + padL.Message);
            AssertMatchesVolumeDiff(g, padL, 1e-12);

            // Ridge separating pad (z=0, h=5) from deep valley (z=-20) beyond ridge at i=30..31.
            var gRidge = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j) {
                gRidge[30, j] = 20.0;
                gRidge[31, j] = 20.0;
                for (int i = 32; i < n; ++i)
                    gRidge[i, j] = -20.0;
            }
            var padRidge = new TerrainBuildingPad {
                Grid = gRidge, Polygon = Rect(16, 28, 22, 36),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 5.0
            };
            Assert.True(padRidge.Compute(), padRidge.Status + ": " + padRidge.Message);
            HeightGrid afterRidge = padRidge.BuildModifiedGrid(gRidge);
            for (int j = 0; j < n; ++j)
                for (int i = 30; i < n; ++i)
                    Assert.Equal(gRidge[i, j], afterRidge[i, j]);
            Assert.True(padRidge.ChangedMaxI < 30);
            AssertMatchesVolumeDiff(gRidge, padRidge, 1e-12);
        }

        [Fact]
        public void FailureModes_NoSilentTruncation_AndExactBorderDaylight()
        {
            var g = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);

            // All 4 borders trigger SlopeRunsOffMap with no ChangedWindow returned.
            Polygon2d[] nearBorders = {
                Rect(2, 14, 8, 18),   // West
                Rect(24, 14, 30, 18), // East
                Rect(14, 2, 18, 8),   // South
                Rect(14, 24, 18, 30)  // North
            };
            foreach (Polygon2d poly in nearBorders) {
                var p = new TerrainBuildingPad {
                    Grid = g, Polygon = poly, CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 5.0
                };
                Assert.False(p.Compute());
                Assert.Equal(TerrainBuildingPadStatus.SlopeRunsOffMap, p.Status);
                Assert.Null(p.ChangedWindow);
                Assert.Equal(0, p.ChangedNodeCount);
                Assert.Equal(-1, p.ChangedMinI);
            }

            // Exact daylight at border succeeds; +0.1 m spills onto the border and fails.
            var exactOk = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(4, 14, 10, 18),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 4.0
            };
            Assert.True(exactOk.Compute(), exactOk.Status + ": " + exactOk.Message);
            exactOk.FixedElevation = 4.1;
            Assert.False(exactOk.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeRunsOffMap, exactOk.Status);

            // SlopeHitsNoData.
            var gNoData = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            gNoData[10, 16] = double.NaN;
            var pSlopeNd = new TerrainBuildingPad {
                Grid = gNoData, Polygon = Rect(12, 14, 18, 18),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 4.0
            };
            Assert.False(pSlopeNd.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeHitsNoData, pSlopeNd.Status);

            // PadHitsNoData.
            var pPadNd = new TerrainBuildingPad {
                Grid = gNoData, Polygon = Rect(8, 14, 14, 18),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 4.0
            };
            Assert.False(pPadNd.Compute());
            Assert.Equal(TerrainBuildingPadStatus.PadHitsNoData, pPadNd.Status);

            // PadOutOfBounds.
            var pOob = new TerrainBuildingPad { Grid = g, Polygon = Rect(-1, 10, 5, 15), FixedElevation = 1.0 };
            Assert.False(pOob.Compute());
            Assert.Equal(TerrainBuildingPadStatus.PadOutOfBounds, pOob.Status);

            // Invalid polygons: zero-node, duplicate consecutive, collinear zero-area, bowtie, 180-deg fold-back.
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10.2, 10.2), new Vector2d(10.8, 10.2), new Vector2d(10.5, 10.8) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(10, 10), new Vector2d(14, 10), new Vector2d(14, 14) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(12, 10), new Vector2d(14, 10) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(16, 16), new Vector2d(16, 10), new Vector2d(10, 16) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(14, 10), new Vector2d(12, 10), new Vector2d(14, 14), new Vector2d(10, 14) })));

            // Invalid settings and cancellation.
            Assert.False(new TerrainBuildingPad().Compute());
            Assert.False(new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 16, 16), SwellFactor = double.NaN }.Compute());
            Assert.False(new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 16, 16), SwellFactor = 0.0 }.Compute());
            Assert.False(new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 16, 16), ElevationTolerance = -1.0 }.Compute());
            Assert.False(new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 16, 16), FixedElevation = double.PositiveInfinity }.Compute());
            Assert.False(new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 16, 16), CutSlope = SlopeSpec.Ratio(0.0) }.Compute());

            // Pure-cut flat plane matches exact analytical frustum and TerrainVolumeDifference.
            var gCutFlat = new HeightGrid(new double[45 * 45], 45, 45, 0, 0, 1.0);
            var pCutFlat = new TerrainBuildingPad {
                Grid = gCutFlat, Polygon = Rect(12, 12, 32, 32),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = -4.0
            };
            Assert.True(pCutFlat.Compute());
            double exactFrustum = 20.0 * 20.0 * 4.0 + 2.0 * 20.0 * 16.0 + (Math.PI / 3.0) * 64.0;
            Assert.Equal(0.0, pCutFlat.FillVolume);
            Assert.Equal(pCutFlat.CutVolume, pCutFlat.SurplusVolume);
            Assert.True(Math.Abs(pCutFlat.CutVolume - exactFrustum) / exactFrustum < 1e-4);
            AssertMatchesVolumeDiff(gCutFlat, pCutFlat, 1e-12);

            // SlopeHitsNoData on cut slope, on modified pad node adjacent to NoData, and with +/-Infinity as NoData.
            var gCutNd = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            gCutNd[10, 16] = double.PositiveInfinity;
            var pCutNd = new TerrainBuildingPad {
                Grid = gCutNd, Polygon = Rect(12, 14, 18, 18),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = -4.0
            };
            Assert.False(pCutNd.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeHitsNoData, pCutNd.Status);

            var gPadAdjNd = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            gPadAdjNd[11, 16] = double.NegativeInfinity;
            var pPadAdjNd = new TerrainBuildingPad {
                Grid = gPadAdjNd, Polygon = Rect(12, 14, 18, 18),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.5
            };
            Assert.False(pPadAdjNd.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeHitsNoData, pPadAdjNd.Status);

            // Figure-8 (non-consecutive duplicate vertex) and T-junction polygon -> InvalidInput.
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] {
                    new Vector2d(10, 10), new Vector2d(14, 10), new Vector2d(12, 12),
                    new Vector2d(14, 14), new Vector2d(10, 14), new Vector2d(12, 12)
                })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] {
                    new Vector2d(10, 10), new Vector2d(18, 10), new Vector2d(18, 18),
                    new Vector2d(14, 18), new Vector2d(14, 10), new Vector2d(10, 18)
                })));

            // Extreme out-of-bounds polygon (+/-1e308) reports PadOutOfBounds rather than overflowing (F4).
            var pHugeOob = new TerrainBuildingPad {
                Grid = g, Polygon = new Polygon2d(new[] {
                    new Vector2d(-1e308, -1e308), new Vector2d(1e308, -1e308), new Vector2d(0, 1e308)
                }), FixedElevation = 1.0
            };
            Assert.False(pHugeOob.Compute());
            Assert.Equal(TerrainBuildingPadStatus.PadOutOfBounds, pHugeOob.Status);

            // CutVolume * SwellFactor overflow on FixedElevation path fails cleanly (F2).
            var gBigVol = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, 1e100);
            var pOverflow = new TerrainBuildingPad {
                Grid = gBigVol, Polygon = Rect(5e100, 5e100, 11e100, 11e100),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = -1e100, SwellFactor = 1e100
            };
            Assert.False(pOverflow.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Failed, pOverflow.Status);

            // Pre-start, mid-bisection, and mid-BFS cancellation + post-cancel reuse (F5).
            int polls = 0;
            var pCancel = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(10, 10, 20, 20), FixedElevation = 3.0,
                CancelF = () => Interlocked.Increment(ref polls) >= 1
            };
            Assert.False(pCancel.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Cancelled, pCancel.Status);

            var gSlope = new HeightGrid(new double[49 * 49], 49, 49, 0, 0, 1.0);
            for (int j = 0; j < 49; ++j)
                for (int i = 0; i < 49; ++i)
                    gSlope[i, j] = 0.2 * (i - 24.0) + 0.05 * (j - 24.0);
            int bisPolls = 0;
            var pBisCancel = new TerrainBuildingPad {
                Grid = gSlope, Polygon = Rect(18, 18, 30, 30),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5),
                CancelF = () => Interlocked.Increment(ref bisPolls) >= 5
            };
            Assert.False(pBisCancel.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Cancelled, pBisCancel.Status);
            pBisCancel.CancelF = null;
            Assert.True(pBisCancel.Compute());

            var gBfs = new HeightGrid(new double[129 * 129], 129, 129, 0, 0, 1.0);
            int bfsPolls = 0;
            var pBfsCancel = new TerrainBuildingPad {
                Grid = gBfs, Polygon = Rect(40, 40, 88, 88),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(3.0),
                FixedElevation = 10.0,
                CancelF = () => Interlocked.Increment(ref bfsPolls) >= 3
            };
            Assert.False(pBfsCancel.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Cancelled, pBfsCancel.Status);
            Assert.True(bfsPolls >= 3);
            pBfsCancel.CancelF = null;
            Assert.True(pBfsCancel.Compute());
        }

        static TerrainBuildingPadStatus RunStatus(HeightGrid g, Polygon2d poly)
        {
            var p = new TerrainBuildingPad { Grid = g, Polygon = poly, FixedElevation = 1.0 };
            p.Compute();
            return p.Status;
        }

        [Fact]
        public void ApplyTo_BuildModifiedGrid_NonMutation_AndNoOp()
        {
            var g = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);
            var zOrig = (double[])g.Z.Clone();

            var uncomputed = new TerrainBuildingPad();
            Assert.Throws<InvalidOperationException>(() => uncomputed.ApplyTo(g));
            Assert.Throws<InvalidOperationException>(() => uncomputed.BuildModifiedGrid(g));

            // No-op pad (already flat at z=0).
            var noop = new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 18, 18), FixedElevation = 0.0 };
            Assert.True(noop.Compute());
            Assert.Equal(0, noop.ChangedNodeCount);
            Assert.Null(noop.ChangedWindow);
            Assert.Equal(-1, noop.ChangedMinI);
            noop.ApplyTo(g);
            Assert.Equal(zOrig, g.Z);

            // Real modification never mutates source Grid.
            var pad = new TerrainBuildingPad { Grid = g, Polygon = Rect(12, 12, 18, 18), FixedElevation = 3.0 };
            Assert.True(pad.Compute());
            Assert.Equal(zOrig, g.Z);

            HeightGrid copy1 = pad.BuildModifiedGrid();
            HeightGrid copy2 = new HeightGrid((double[])g.Z.Clone(), g.NX, g.NY, g.X0, g.Y0, g.CellSize);
            pad.ApplyTo(copy2);
            Assert.Equal(copy1.Z, copy2.Z);
            Assert.Equal(zOrig, g.Z);

            Assert.Throws<ArgumentNullException>(() => pad.ApplyTo(null));
            Assert.Throws<ArgumentException>(() => pad.ApplyTo(new HeightGrid(new double[16], 4, 4, 0, 0, 1.0)));
            Assert.Throws<ArgumentException>(() => pad.ApplyTo(new HeightGrid(new double[33 * 33], 33, 33, 1.0, 0, 1.0)));
            Assert.Throws<ArgumentException>(() => pad.ApplyTo(new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 2.0)));

            // BuildModifiedGrid after Grid swap or null throws cleanly.
            pad.Grid = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 2.0);
            Assert.Throws<ArgumentException>(() => pad.BuildModifiedGrid());
            pad.Grid = null;
            Assert.Throws<ArgumentNullException>(() => pad.BuildModifiedGrid());
        }

        [Fact]
        public void ExtremeScales_SmallRelief_AndRotatedPolygon()
        {
            // Small relief (z in [0, 1e-12]) must still bisect instead of exiting at iter 0 (F1).
            int n = 49;
            double amp = 1e-12;
            var zTiny = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    zTiny[i + n * j] = amp * (0.18 * (i - 24.0) + 0.05 * (j - 24.0));
            var gTiny = new HeightGrid(zTiny, n, n, 0, 0, 1.0);
            var pTiny = new TerrainBuildingPad {
                Grid = gTiny, Polygon = Rect(18, 18, 30, 30),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5),
                ElevationTolerance = 1e-18
            };
            Assert.True(pTiny.Compute());
            Assert.True(pTiny.BisectionIterations > 0);
            Assert.True(Math.Abs(pTiny.EarthBalance) / pTiny.FillVolume < 1e-5);

            // Small cell (1e-13): boundaryTol must not swallow outside nodes (F1).
            double cTiny = 1e-13;
            var gCellTiny = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, cTiny);
            var pCellTiny = new TerrainBuildingPad {
                Grid = gCellTiny, Polygon = Rect(6 * cTiny, 6 * cTiny, 10 * cTiny, 10 * cTiny),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = 0.5 * cTiny
            };
            Assert.True(pCellTiny.Compute());
            Assert.Equal(25, pCellTiny.ChangedNodeCount); // exact 5x5 pad nodes, no outside nodes swallowed

            // Huge cell (1e155): scaled area and distance stay finite (F4).
            double cHuge = 1e155;
            var gCellHuge = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, cHuge);
            var pCellHuge = new TerrainBuildingPad {
                Grid = gCellHuge, Polygon = Rect(6 * cHuge, 6 * cHuge, 10 * cHuge, 10 * cHuge),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = 0.0
            };
            Assert.True(pCellHuge.Compute());

            // Rotated 30-degree rectangle matches TerrainVolumeDifference.
            double angle = Math.PI / 6.0;
            double ca = Math.Cos(angle), sa = Math.Sin(angle);
            var rotVerts = new Vector2d[4];
            Vector2d[] baseRect = { new Vector2d(-5, -4), new Vector2d(5, -4), new Vector2d(5, 4), new Vector2d(-5, 4) };
            for (int k = 0; k < 4; ++k)
                rotVerts[k] = new Vector2d(24.0 + ca * baseRect[k].x - sa * baseRect[k].y, 24.0 + sa * baseRect[k].x + ca * baseRect[k].y);
            var zRot = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    zRot[i + n * j] = 0.2 * (i - 24.0) + 0.1 * (j - 24.0);
            var gRot = new HeightGrid(zRot, n, n, 0, 0, 1.0);
            var pRot = new TerrainBuildingPad {
                Grid = gRot, Polygon = new Polygon2d(rotVerts),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
            };
            Assert.True(pRot.Compute());
            AssertMatchesVolumeDiff(gRot, pRot, 1e-12);
        }

        [Fact]
        public void Invariance_Utm_Pow2Scale_Winding_Reuse_AndDeterminism()
        {
            int n = 49;
            double xUtm = 565626.5, yUtm = 4909493.5;
            var zBase = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    zBase[i + n * j] = 0.18 * (i - 24.0) + 0.07 * (j - 24.0);

            var gLocal = new HeightGrid((double[])zBase.Clone(), n, n, 0, 0, 1.0);
            var gUtm = new HeightGrid((double[])zBase.Clone(), n, n, xUtm, yUtm, 1.0);
            var pLocal = new TerrainBuildingPad { Grid = gLocal, Polygon = Rect(18, 18, 30, 30), CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0) };
            var pUtm = new TerrainBuildingPad { Grid = gUtm, Polygon = Rect(xUtm + 18, yUtm + 18, xUtm + 30, yUtm + 30), CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0) };
            Assert.True(pLocal.Compute() && pUtm.Compute());
            Assert.True(Math.Abs(pLocal.PadElevation - pUtm.PadElevation) < 1e-6);
            Assert.True(RelDiff(pLocal.CutVolume, pUtm.CutVolume) < 1e-11);
            Assert.True(RelDiff(pLocal.FillVolume, pUtm.FillVolume) < 1e-11);

            // Power-of-two and metric similarity checks (Pow2Small, Pow2Large, Millimetre, Kilometre).
            foreach (double s in new[] { 1.0 / 1024.0, 1024.0, 1e-3, 1e3 }) {
                bool isPow2 = (s == 1.0 / 1024.0 || s == 1024.0);
                var zScaled = new double[n * n];
                for (int k = 0; k < zScaled.Length; ++k) zScaled[k] = zBase[k] * s;
                var gScaled = new HeightGrid(zScaled, n, n, 0, 0, s);
                var pScaled = new TerrainBuildingPad {
                    Grid = gScaled, Polygon = Rect(18 * s, 18 * s, 30 * s, 30 * s),
                    CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), ElevationTolerance = 1e-6 * s
                };
                Assert.True(pScaled.Compute(), $"scale={s}: {pScaled.Status} {pScaled.Message}");
                if (isPow2) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.PadElevation * s), BitConverter.DoubleToInt64Bits(pScaled.PadElevation));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.CutVolume * s * s * s), BitConverter.DoubleToInt64Bits(pScaled.CutVolume));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.FillVolume * s * s * s), BitConverter.DoubleToInt64Bits(pScaled.FillVolume));
                } else {
                    Assert.True(Math.Abs(pScaled.PadElevation - pLocal.PadElevation * s) < 1e-6 * s);
                    Assert.True(RelDiff(pScaled.CutVolume, pLocal.CutVolume * s * s * s) < 1e-11);
                    Assert.True(RelDiff(pScaled.FillVolume, pLocal.FillVolume * s * s * s) < 1e-11);
                }
            }

            // CW vs CCW polygon winding gives bit-identical result.
            Polygon2d cw = Rect(18, 18, 30, 30);
            cw.Reverse();
            var pCw = new TerrainBuildingPad { Grid = gLocal, Polygon = cw, CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0) };
            Assert.True(pCw.Compute());
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.PadElevation), BitConverter.DoubleToInt64Bits(pCw.PadElevation));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.CutVolume), BitConverter.DoubleToInt64Bits(pCw.CutVolume));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.FillVolume), BitConverter.DoubleToInt64Bits(pCw.FillVolume));

            // Reuse across success A -> success B -> failure -> success A.
            var reuse = new TerrainBuildingPad {
                Grid = gLocal, Polygon = Rect(18, 18, 30, 30),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(reuse.Compute());
            reuse.FixedElevation = 2.0;
            Assert.True(reuse.Compute());
            Assert.NotEqual(pLocal.PadElevation, reuse.PadElevation);
            reuse.FixedElevation = null;
            reuse.Polygon = Rect(-5, 0, 5, 5);
            Assert.False(reuse.Compute());
            Assert.Null(reuse.ChangedWindow);
            Assert.Throws<InvalidOperationException>(() => reuse.ApplyTo(gLocal));
            reuse.Polygon = Rect(18, 18, 30, 30);
            Assert.True(reuse.Compute());
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.PadElevation), BitConverter.DoubleToInt64Bits(reuse.PadElevation));

            // Determinism across parallel invocations (1, 2, 4 tasks).
            foreach (int threads in new[] { 1, 2, 4 }) {
                var results = new TerrainBuildingPad[threads];
                Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, idx => {
                    var pr = new TerrainBuildingPad {
                        Grid = gLocal, Polygon = Rect(18, 18, 30, 30),
                        CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
                    };
                    Assert.True(pr.Compute());
                    results[idx] = pr;
                });
                for (int idx = 0; idx < threads; ++idx) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.PadElevation), BitConverter.DoubleToInt64Bits(results[idx].PadElevation));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.CutVolume), BitConverter.DoubleToInt64Bits(results[idx].CutVolume));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.FillVolume), BitConverter.DoubleToInt64Bits(results[idx].FillVolume));
                    Assert.Equal(pLocal.ChangedWindow.Z, results[idx].ChangedWindow.Z);
                }
            }
        }
    }
}
#pragma warning restore G3EXP008
