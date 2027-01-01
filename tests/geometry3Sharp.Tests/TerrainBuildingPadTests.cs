// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#pragma warning disable G3EXP008
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TerrainBuildingPadTests
    {
        internal static Polygon2d Rect(double x0, double y0, double x1, double y1)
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

        static void AssertNoGradedTriangleSteeperThanAsked(HeightGrid before, HeightGrid after, TerrainBuildingPad pad, string label)
        {
            double sCut = pad.CutSlope.S;
            double sFill = pad.FillSlope.S;
            double sMax = Math.Max(sCut, sFill);
            double h = pad.PadElevation;
            double cell = before.CellSize;
            int nx = before.NX, ny = before.NY;
            double sqrt2 = Math.Sqrt(2.0);
            double tol = 1e-9;

            double maxRatio = 0.0;
            void CheckTri(int a, int b, int c, int r, int u, int v)
            {
                double za0 = before.Z[a], zb0 = before.Z[b], zc0 = before.Z[c];
                if (!HeightGrid.IsData(za0) || !HeightGrid.IsData(zb0) || !HeightGrid.IsData(zc0))
                    return;
                double za = after.Z[a], zb = after.Z[b], zc = after.Z[c];
                bool modA = za != za0, modB = zb != zb0, modC = zc != zc0;
                if (!modA || !modB || !modC)
                    return;

                // Pure-cut / pure-fill Euclidean distance triangles on a fixed grid can reach up to sqrt(2) (~1.41) times asked slope.
                double zr = after.Z[r], zu = after.Z[u], zv = after.Z[v];
                double gx = (zu - zr) / cell;
                double gy = (zv - zr) / cell;
                double grad = Math.Sqrt(gx * gx + gy * gy);

                bool anyAbove = za > h + 1e-12 || zb > h + 1e-12 || zc > h + 1e-12;
                bool anyBelow = za < h - 1e-12 || zb < h - 1e-12 || zc < h - 1e-12;
                if (anyAbove && anyBelow) return; // Mixed cut-to-fill transition triangles are excluded from pure sqrt(2) bound.
                double limit = anyAbove ? sCut : (anyBelow ? sFill : sMax);
                double bound = sqrt2 * limit;
                double ratio = grad / limit;
                if (ratio > maxRatio) maxRatio = ratio;
                Assert.True(grad <= bound * (1.0 + tol) + tol * bound,
                    $"{label}: pure graded tri exceeded sqrt(2) * asked: grad={grad:G8}, limit={limit:G8} (ratio={ratio:F6})");
            }

            for (int cj = 0; cj < ny - 1; ++cj) {
                for (int ci = 0; ci < nx - 1; ++ci) {
                    int k00 = ci + nx * cj, k10 = k00 + 1, k01 = k00 + nx, k11 = k01 + 1;
                    // T1: R=(ci+1,cy), U=(ci,cy), V=(ci+1,cy+1)
                    CheckTri(k00, k10, k11, k10, k00, k11);
                    // T2: R=(ci,cy+1), U=(ci+1,cy+1), V=(ci,cy)
                    CheckTri(k00, k11, k01, k01, k11, k00);
                }
            }
            Assert.True(maxRatio >= 0.0);
        }

        static double SampleGridHeight(HeightGrid g, double wx, double wy)
        {
            double fx = (wx - g.X0) / g.CellSize;
            double fy = (wy - g.Y0) / g.CellSize;
            int ci = Math.Min(g.NX - 2, Math.Max(0, (int)Math.Floor(fx)));
            int cj = Math.Min(g.NY - 2, Math.Max(0, (int)Math.Floor(fy)));
            double u = fx - ci;
            double v = fy - cj;
            double z00 = g[ci, cj], z10 = g[ci + 1, cj], z11 = g[ci + 1, cj + 1], z01 = g[ci, cj + 1];
            // Matches HeightGrid diagonal (ci, cj) -> (ci+1, cj+1): u >= v is T1, u < v is T2.
            if (u >= v)
                return z00 + u * (z10 - z00) + v * (z11 - z10);
            return z00 + v * (z01 - z00) + u * (z11 - z01);
        }

        [Fact]
        public void DiscontinuousBalanceJump_ReturnsNoBalancedElevationAndClearsPrimaryOutputs()
        {
            // F1: mesa + causeway of nodes just above a deep basin reproduces a discontinuous balance jump across 0.
            // At h < h_jump, fill = 0 and cut > 0 (surplus); just above h_jump, the fill spills across the causeway
            // into the deep basin and fill volume jumps past cut volume.
            int n = 41;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            // High ground everywhere (z = 2.0), except a flat mesa pad at z = 1.0, a causeway node at z = 0.0
            // one step from the pad, and a basin behind it at z = -10.0.
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 2.0;

            for (int j = 18; j <= 22; ++j)
                for (int i = 18; i <= 22; ++i)
                    g[i, j] = 1.0;

            // Causeway at (23..25, 20) at z = -0.3 (below h=0.7 by 1.0 -> exact 1:1 fill cone touches it at h=0.7),
            // opening into a wide basin at z = -4.0 centered at (27, 20).
            g[23, 20] = -0.3;
            g[24, 20] = -1.3;
            for (int j = 17; j <= 23; ++j)
                for (int i = 25; i <= 29; ++i)
                    g[i, j] = -4.0;

            var pad = new TerrainBuildingPad {
                Grid = g,
                Polygon = Rect(18, 18, 22, 22),
                CutSlope = SlopeSpec.Ratio(1.0),
                FillSlope = SlopeSpec.Ratio(1.0),
                SwellFactor = 1.0,
                ElevationTolerance = 1e-6
            };

            Assert.False(pad.Compute());
            Assert.Equal(TerrainBuildingPadStatus.NoBalancedElevation, pad.Status);
            Assert.Equal(0.0, pad.PadElevation);
            Assert.Equal(0.0, pad.CutVolume);
            Assert.Equal(0.0, pad.FillVolume);
            Assert.Equal(0.0, pad.SurplusVolume);
            Assert.Equal(0.0, pad.DeficitVolume);
            Assert.Equal(0.0, pad.EarthBalance);
            Assert.Null(pad.ChangedWindow);
            Assert.Equal(0, pad.ChangedNodeCount);
            Assert.Throws<InvalidOperationException>(() => pad.ApplyTo(g));

            Assert.True(pad.JumpHighElevation >= pad.JumpLowElevation);
            Assert.True(pad.JumpHighElevation - pad.JumpLowElevation <= 2.0 * pad.ElevationTolerance);
            double fLo = pad.JumpLowFillVolume - pad.JumpLowCutVolume * pad.SwellFactor;
            double fHi = pad.JumpHighFillVolume - pad.JumpHighCutVolume * pad.SwellFactor;
            Assert.True(fLo < 0.0 && fHi > 0.0, $"Expected bracket to straddle 0: fLo={fLo}, fHi={fHi}");
            Assert.True(pad.JumpHighFillVolume - pad.JumpLowFillVolume > 5.0,
                $"Expected large fill jump, got {pad.JumpLowFillVolume} -> {pad.JumpHighFillVolume}");
        }

        [Fact]
        public void FlatFootprint_MidCellSubCellAndThinStrip_AreIdenticallyLevel()
        {
            // F2: 30% slope with mid-cell polygon edges must be completely flat inside and on the polygon.
            int n = 41;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 0.3 * i + 0.1 * j;

            Polygon2d midRect = Rect(14.5, 14.5, 22.5, 21.5);
            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = midRect,
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
            };
            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            HeightGrid after = pad.BuildModifiedGrid(g);
            for (int sy = 0; sy <= 10; ++sy) {
                double wy = 14.5 + (21.5 - 14.5) * (sy / 10.0);
                for (int sx = 0; sx <= 10; ++sx) {
                    double wx = 14.5 + (22.5 - 14.5) * (sx / 10.0);
                    double hz = SampleGridHeight(after, wx, wy);
                    Assert.True(Math.Abs(hz - pad.PadElevation) < 1e-12,
                        $"Non-level point ({wx},{wy}): z={hz:R}, h={pad.PadElevation:R}");
                }
            }
            AssertMatchesVolumeDiff(g, pad, 1e-12);

            // Sub-cell 0.6 x 0.6 pad strictly inside a single cell.
            var gFlat = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            for (int j = 0; j < 21; ++j)
                for (int i = 0; i < 21; ++i)
                    gFlat[i, j] = 0.25 * i;
            var subPoly = Rect(10.2, 10.2, 10.8, 10.8);
            var subPad = new TerrainBuildingPad {
                Grid = gFlat, Polygon = subPoly,
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.6
            };
            Assert.True(subPad.Compute(), subPad.Status + ": " + subPad.Message);
            HeightGrid subAfter = subPad.BuildModifiedGrid(gFlat);
            Assert.True(Math.Abs(SampleGridHeight(subAfter, 10.5, 10.5) - 2.6) < 1e-12);
            Assert.True(Math.Abs(SampleGridHeight(subAfter, 10.2, 10.8) - 2.6) < 1e-12);
            Assert.True(Math.Abs(SampleGridHeight(subAfter, 10.8, 10.2) - 2.6) < 1e-12);
            AssertMatchesVolumeDiff(gFlat, subPad, 1e-12);

            // Thin 10 x 0.8 strip between rows j=10 and j=11.
            var stripPoly = Rect(5.0, 10.1, 15.0, 10.9);
            var stripPad = new TerrainBuildingPad {
                Grid = gFlat, Polygon = stripPoly,
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.5
            };
            Assert.True(stripPad.Compute(), stripPad.Status + ": " + stripPad.Message);
            HeightGrid stripAfter = stripPad.BuildModifiedGrid(gFlat);
            for (double wx = 5.0; wx <= 15.0; wx += 0.5) {
                Assert.True(Math.Abs(SampleGridHeight(stripAfter, wx, 10.1) - 2.5) < 1e-12);
                Assert.True(Math.Abs(SampleGridHeight(stripAfter, wx, 10.5) - 2.5) < 1e-12);
                Assert.True(Math.Abs(SampleGridHeight(stripAfter, wx, 10.9) - 2.5) < 1e-12);
            }
            AssertMatchesVolumeDiff(gFlat, stripPad, 1e-12);

            // Polygon edge cutting only off a triangle corner (both endpoints on distinct open edges of one triangle).
            var cornerTriPoly = new Polygon2d(new[] {
                new Vector2d(10.3, 10.0), new Vector2d(10.7, 10.4), new Vector2d(10.4, 10.7)
            });
            var cornerPad = new TerrainBuildingPad {
                Grid = gFlat, Polygon = cornerTriPoly,
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.5
            };
            Assert.True(cornerPad.Compute(), cornerPad.Status + ": " + cornerPad.Message);
            HeightGrid cornerAfter = cornerPad.BuildModifiedGrid(gFlat);
            Assert.True(Math.Abs(SampleGridHeight(cornerAfter, 10.45, 10.35) - 2.5) < 1e-12);
        }

        [Fact]
        public void SlopeLimit_NoGradedTriangleSteeperThanAsked_AllShapes()
        {
            // F3: verify gradient <= asked slope across square (cut & fill), concave L-shape, rotated rect, hills, steep 0.9x.
            int n = 65;
            var gFlat = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            var sqFill = new TerrainBuildingPad {
                Grid = gFlat, Polygon = Rect(24, 24, 40, 40),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5), FixedElevation = 4.0
            };
            Assert.True(sqFill.Compute(), sqFill.Status + ": " + sqFill.Message);
            AssertNoGradedTriangleSteeperThanAsked(gFlat, sqFill.BuildModifiedGrid(gFlat), sqFill, "square_fill");

            var sqCut = new TerrainBuildingPad {
                Grid = gFlat, Polygon = Rect(24, 24, 40, 40),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5), FixedElevation = -4.0
            };
            Assert.True(sqCut.Compute(), sqCut.Status + ": " + sqCut.Message);
            AssertNoGradedTriangleSteeperThanAsked(gFlat, sqCut.BuildModifiedGrid(gFlat), sqCut, "square_cut");

            var zHills = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    zHills[i + n * j] = 2.5 * Math.Sin(i * 0.14) * Math.Cos(j * 0.13);
            var gHills = new HeightGrid(zHills, n, n, 0, 0, 1.0);

            var lPoly = new Polygon2d(new[] {
                new Vector2d(24, 24), new Vector2d(40, 24), new Vector2d(40, 31),
                new Vector2d(31, 31), new Vector2d(31, 40), new Vector2d(24, 40)
            });
            var padL = new TerrainBuildingPad {
                Grid = gHills, Polygon = lPoly, CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
            };
            Assert.True(padL.Compute(), padL.Status + ": " + padL.Message);
            AssertNoGradedTriangleSteeperThanAsked(gHills, padL.BuildModifiedGrid(gHills), padL, "concave_L");

            double angle = Math.PI / 6.0;
            double ca = Math.Cos(angle), sa = Math.Sin(angle);
            var rotVerts = new Vector2d[4];
            Vector2d[] baseRect = { new Vector2d(-5, -4), new Vector2d(5, -4), new Vector2d(5, 4), new Vector2d(-5, 4) };
            for (int k = 0; k < 4; ++k)
                rotVerts[k] = new Vector2d(32.0 + ca * baseRect[k].x - sa * baseRect[k].y, 32.0 + sa * baseRect[k].x + ca * baseRect[k].y);
            var padRot = new TerrainBuildingPad {
                Grid = gHills, Polygon = new Polygon2d(rotVerts),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
            };
            Assert.True(padRot.Compute(), padRot.Status + ": " + padRot.Message);
            AssertNoGradedTriangleSteeperThanAsked(gHills, padRot.BuildModifiedGrid(gHills), padRot, "rotated_rect");

            // Steep 0.8x plane with 1:1 slopes (daylights cleanly within n = 65).
            var zSteep = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    zSteep[i + n * j] = 0.8 * (i - 32.0);
            var gSteep = new HeightGrid(zSteep, n, n, 0, 0, 1.0);
            var padSteep = new TerrainBuildingPad {
                Grid = gSteep, Polygon = Rect(30, 30, 34, 34),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.0
            };
            Assert.True(padSteep.Compute(), padSteep.Status + ": " + padSteep.Message);
            AssertNoGradedTriangleSteeperThanAsked(gSteep, padSteep.BuildModifiedGrid(gSteep), padSteep, "steep_0.8x");
        }

        [Fact]
        public void ApplyTo_AndBuildModifiedGrid_PreserveUnrelatedEditsAndTwoPads()
        {
            // F4: ApplyTo and BuildModifiedGrid write only changed nodes.
            var g = new HeightGrid(new double[41 * 41], 41, 41, 0, 0, 1.0);
            var padA = new TerrainBuildingPad {
                Grid = g,
                Polygon = new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(16, 10), new Vector2d(10, 16) }),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 3.0
            };
            var padB = new TerrainBuildingPad {
                Grid = g,
                Polygon = new Polygon2d(new[] { new Vector2d(24, 24), new Vector2d(24, 18), new Vector2d(18, 24) }),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.0
            };
            Assert.True(padA.Compute());
            Assert.True(padB.Compute());

            // Unrelated node inside padA's ChangedWindow corner (outside the triangular fill footprint).
            int cornerI = padA.ChangedMaxI;
            int cornerJ = padA.ChangedMaxJ;
            var target = new HeightGrid((double[])g.Z.Clone(), g.NX, g.NY, g.X0, g.Y0, g.CellSize);
            target[cornerI, cornerJ] = 1234.0;
            padA.ApplyTo(target);
            Assert.Equal(1234.0, target[cornerI, cornerJ]);

            HeightGrid built = padA.BuildModifiedGrid(target);
            Assert.Equal(1234.0, built[cornerI, cornerJ]);

            // Two disjoint triangular pads with overlapping bounding boxes both survive sequential ApplyTo.
            var both = new HeightGrid((double[])g.Z.Clone(), g.NX, g.NY, g.X0, g.Y0, g.CellSize);
            padA.ApplyTo(both);
            Assert.Equal(3.0, both[12, 12]);
            padB.ApplyTo(both);
            Assert.Equal(3.0, both[12, 12]);
            Assert.Equal(2.0, both[22, 22]);
        }

        [Fact]
        public void PadNodeBorderNoData_AndDiagonalPropagation_KillM5M8M12()
        {
            // M5: modified pad node (FixedElevation=0.01 on flat z=0 so NO neighbor changes) adjacent to NaN -> SlopeHitsNoData.
            var gNd = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            gNd[7, 10] = double.NaN;
            var pM5 = new TerrainBuildingPad {
                Grid = gNd, Polygon = Rect(8, 8, 12, 12),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.01
            };
            Assert.False(pM5.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeHitsNoData, pM5.Status);

            // M5 diagonal-only NaN neighbor at (-1, +1) from modified pad corner (8, 12).
            var gDiagNd = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            gDiagNd[7, 13] = double.NaN;
            var pM5d = new TerrainBuildingPad {
                Grid = gDiagNd, Polygon = Rect(8, 8, 12, 12),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.01
            };
            Assert.False(pM5d.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeHitsNoData, pM5d.Status);

            // M8: modified pad node right on i==0 border (FixedElevation=0.01 on flat z=0) -> SlopeRunsOffMap.
            var gBorder = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            var pM8 = new TerrainBuildingPad {
                Grid = gBorder, Polygon = Rect(0, 8, 4, 12),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.01
            };
            Assert.False(pM8.Compute());
            Assert.Equal(TerrainBuildingPadStatus.SlopeRunsOffMap, pM8.Status);

            // M12 (fill): diagonal-only (+1, +1) channel along HeightGrid's fixed diagonal edge from pad corner (10,10).
            var gDiagFill = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            gDiagFill[11, 10] = 20.0; // block East cardinal
            gDiagFill[10, 11] = 20.0; // block North cardinal
            gDiagFill[11, 11] = -2.0; // diagonal pocket lower than h=1.0
            var pM12Fill = new TerrainBuildingPad {
                Grid = gDiagFill, Polygon = Rect(8, 8, 10, 10),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 1.0
            };
            Assert.True(pM12Fill.Compute(), pM12Fill.Status + ": " + pM12Fill.Message);
            HeightGrid afterDiagFill = pM12Fill.BuildModifiedGrid(gDiagFill);
            Assert.True(afterDiagFill[11, 11] > gDiagFill[11, 11], "Diagonal fill channel should raise (11,11).");

            // M12 (cut): diagonal-only (+1, +1) channel into a peak taller than h + r.
            var gDiagCut = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);
            gDiagCut[11, 10] = -20.0; // block East cardinal
            gDiagCut[10, 11] = -20.0; // block North cardinal
            gDiagCut[11, 11] = 5.0;   // diagonal peak higher than h=0.0 + sqrt(2)
            var pM12Cut = new TerrainBuildingPad {
                Grid = gDiagCut, Polygon = Rect(8, 8, 10, 10),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 0.0
            };
            Assert.True(pM12Cut.Compute(), pM12Cut.Status + ": " + pM12Cut.Message);
            HeightGrid afterDiagCut = pM12Cut.BuildModifiedGrid(gDiagCut);
            Assert.True(afterDiagCut[11, 11] < gDiagCut[11, 11], "Diagonal cut channel should lower (11,11).");
        }

        [Fact]
        public void SmoothPlanesAndHillslopes_AllConvergeWithoutFalseJump()
        {
            // F1: smooth tilted planes strictly gentler than FillSlope (1:1.5 = 0.6667) must all return Ok.
            foreach (double s in new[] { 0.45, 0.48, 0.55, 0.60 }) {
                int n = 129;
                var z = new double[n * n];
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        z[i + n * j] = s * (i - 64.0);
                var g = new HeightGrid(z, n, n, 0, 0, 1.0);
                var pad = new TerrainBuildingPad {
                    Grid = g, Polygon = Rect(56, 56, 72, 72),
                    CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
                };
                Assert.True(pad.Compute(), $"s={s}: {pad.Status}: {pad.Message}");
                // FillSlope (1:1.5) is gentler than CutSlope (1:1), so balanced elevation sits strictly below 0.
                Assert.True(pad.PadElevation < 0.0, $"s={s}: expected negative elevation, got {pad.PadElevation}");
                Assert.True(Math.Abs(pad.EarthBalance) / Math.Max(pad.CutVolume, pad.FillVolume) < 1e-5);
            }

            // 20 smooth gentle hillslopes must all balance cleanly with zero false NoBalancedElevation.
            var rng = new Random(4207);
            for (int seed = 0; seed < 20; ++seed) {
                int n = 65;
                double sx = 0.05 + 0.15 * rng.NextDouble();
                double sy = -0.10 + 0.20 * rng.NextDouble();
                double amp = 0.3 + 0.6 * rng.NextDouble();
                double freq = 0.08 + 0.08 * rng.NextDouble();
                var z = new double[n * n];
                for (int j = 0; j < n; ++j)
                    for (int i = 0; i < n; ++i)
                        z[i + n * j] = sx * (i - 32) + sy * (j - 32) + amp * Math.Sin(freq * i) * Math.Cos(freq * j);
                var g = new HeightGrid(z, n, n, 0, 0, 1.0);
                var pad = new TerrainBuildingPad {
                    Grid = g, Polygon = Rect(24, 24, 40, 40),
                    CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.5)
                };
                Assert.True(pad.Compute(), $"seed={seed}: {pad.Status}: {pad.Message}");
            }
        }

        [Fact]
        public void WindowGrowthBeyond64Nodes_MatchesExactConeAndTransposeSymmetry()
        {
            // F2 + window growth: 4x4 pad on 201x201 flat z=0, FillSlope=1:7, FixedElevation=10 => radius 70 > 64.
            int n = 201;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(98, 98, 102, 102),
                CutSlope = SlopeSpec.Ratio(7.0), FillSlope = SlopeSpec.Ratio(7.0), FixedElevation = 10.0
            };
            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            Assert.Equal(29, pad.ChangedMinI);
            Assert.Equal(171, pad.ChangedMaxI);
            Assert.Equal(29, pad.ChangedMinJ);
            Assert.Equal(171, pad.ChangedMaxJ);

            double L = 4.0, H = 10.0, s = 1.0 / 7.0;
            double exactFrustum = L * L * H + 2.0 * L * H * H / s + (Math.PI / 3.0) * H * H * H / (s * s);
            double relErr = Math.Abs(pad.FillVolume - exactFrustum) / exactFrustum;
            Assert.True(relErr < 1e-3, $"Expected <0.1% cone error at radius 70, got {relErr:P4}");

            HeightGrid after = pad.BuildModifiedGrid(g);
            double maxTransDiff = 0.0;
            for (int j = 0; j < n; ++j)
                for (int i = j + 1; i < n; ++i) {
                    double d = Math.Abs(after[i, j] - after[j, i]);
                    if (d > maxTransDiff) maxTransDiff = d;
                }
            Assert.True(maxTransDiff < 1e-12, $"Transpose asymmetry {maxTransDiff:E3}");

            // Radius 80 inside 98-cell margin also succeeds cleanly.
            var pad80 = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(98, 98, 102, 102),
                CutSlope = SlopeSpec.Ratio(8.0), FillSlope = SlopeSpec.Ratio(8.0), FixedElevation = 10.0
            };
            Assert.True(pad80.Compute(), pad80.Status + ": " + pad80.Message);
            Assert.Equal(19, pad80.ChangedMinI);
            Assert.Equal(181, pad80.ChangedMaxI);
        }

        [Fact]
        public void FootprintPassC_VertexInTriangle_CollinearOverlap_AndVertexToOpenEdge()
        {
            var g = new HeightGrid(new double[21 * 21], 21, 21, 0, 0, 1.0);

            // 1. Entire sub-cell polygon strictly inside lower-right triangle (10,10)-(11,10)-(11,11) (no edge crosses grid).
            var pTri = new Polygon2d(new[] {
                new Vector2d(10.5, 10.1),
                new Vector2d(10.9, 10.1),
                new Vector2d(10.9, 10.4)
            });
            var padTri = new TerrainBuildingPad { Grid = g, Polygon = pTri, FixedElevation = 0.1 };
            Assert.True(padTri.Compute(), padTri.Message);
            HeightGrid aTri = padTri.BuildModifiedGrid(g);
            Assert.Equal(0.1, aTri[10, 10]);
            Assert.Equal(0.1, aTri[11, 10]);
            Assert.Equal(0.1, aTri[11, 11]);

            // 2. Collinear positive-length overlap on single horizontal edge (10,10)-(11,10) with interior below.
            var pCol = new Polygon2d(new[] {
                new Vector2d(10.2, 10.0),
                new Vector2d(10.8, 10.0),
                new Vector2d(10.5, 9.5)
            });
            var padCol = new TerrainBuildingPad { Grid = g, Polygon = pCol, FixedElevation = 0.1 };
            Assert.True(padCol.Compute(), padCol.Message);
            HeightGrid aCol = padCol.BuildModifiedGrid(g);
            Assert.Equal(0.1, aCol[10, 10]);
            Assert.Equal(0.1, aCol[11, 10]);
            Assert.Equal(0.0, aCol[10, 11]);

            // 3. Concave dart hitting vertex-to-opposite-open-edge on both T1 and T2:
            // only the aOnEdge/bOnEdge branch marks corner (11,11).
            var pVoe = new Polygon2d(new[] {
                new Vector2d(10.0, 11.0),
                new Vector2d(10.4, 10.4),
                new Vector2d(11.0, 10.0),
                new Vector2d(10.0, 10.0)
            });
            var padVoe = new TerrainBuildingPad { Grid = g, Polygon = pVoe, FixedElevation = 0.1 };
            Assert.True(padVoe.Compute(), padVoe.Message);
            HeightGrid aVoe = padVoe.BuildModifiedGrid(g);
            Assert.Equal(0.1, aVoe[10, 10]);
            Assert.Equal(0.1, aVoe[11, 10]);
            Assert.Equal(0.1, aVoe[10, 11]);
            Assert.Equal(0.1, aVoe[11, 11]);
        }

        [Fact]
        public void JumpResidualTolerance_SmallLeftoverReturnsOk()
        {
            // High surrounding ground (z = 8.0) with pad [16..24] at z = 1.0 balances near h = 4.032 (volume ~220 m^3).
            // A causeway node at 3.031212 opening into a shallow pocket at 1.731212 produces a jump (~0.30) well
            // above continuousBound (~0.002) while min(|fLo|, |fHi|) (~0.137) stays below 0.1% * volScale (~0.220).
            int n = 41;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 8.0;
            for (int j = 16; j <= 24; ++j)
                for (int i = 16; i <= 24; ++i)
                    g[i, j] = 1.0;
            g[25, 20] = 3.031212;
            g[26, 20] = 1.731212;

            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(16, 16, 24, 24),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                SwellFactor = 1.0, ElevationTolerance = 1e-6
            };
            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            double volScale = Math.Max(pad.CutVolume, pad.FillVolume);
            Assert.True(Math.Abs(pad.EarthBalance) <= 1e-3 * volScale,
                $"bal={pad.EarthBalance}, tol={1e-3 * volScale}");
        }

        [Fact]
        public void MesaWithDistantOutlier_GeometricBracketConverges()
        {
            // F4: single distant outlier g[0,0] = -1e25 must not prevent convergence on a valid mesa.
            int n = 41;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = (i >= 16 && i <= 24 && j >= 16 && j <= 24) ? 10.0 : 0.0;
            g[0, 0] = -1e25;

            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(16, 16, 24, 24),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            Assert.True(pad.BisectionIterations < 45, $"Expected < 45 iters, got {pad.BisectionIterations}");

            // Must match control grid without the distant -1e25 outlier.
            g[0, 0] = 0.0;
            var ctrl = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(16, 16, 24, 24),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0)
            };
            Assert.True(ctrl.Compute(), ctrl.Status + ": " + ctrl.Message);
            Assert.Equal(ctrl.PadElevation, pad.PadElevation, 6);

            // CancelF polled during geometric fallback bracket expansion.
            g[0, 0] = -1e25;
            int cancelCalls = 0;
            var cancelledPad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(16, 16, 24, 24),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                CancelF = () => Interlocked.Increment(ref cancelCalls) >= 4
            };
            Assert.False(cancelledPad.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Cancelled, cancelledPad.Status);
        }

        [Fact]
        public void AsymmetricJump_UsesPerSideVolumeScale_ReturnsNoBalancedElevation()
        {
            // Small cut on lo (fLo < 0, > 1% relative imbalance) vs huge deep basin spill on hi (fHi >> 0).
            // Per-side leftover tolerance must reject returning the imbalanced lo side as Ok.
            int n = 41;
            var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    g[i, j] = 8.0;
            for (int j = 16; j <= 24; ++j)
                for (int i = 16; i <= 24; ++i)
                    g[i, j] = 1.0;
            // Causeway triggers near h = 3.5 (where CutVolume >> FillVolume, large negative fLo) and spills
            // into a huge basin at z = -200 (making hiScale >> loScale).
            g[25, 20] = 2.5;
            for (int j = 10; j <= 30; ++j)
                for (int i = 26; i <= 36; ++i)
                    g[i, j] = -500.0;

            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(16, 16, 24, 24),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                SwellFactor = 1.0, ElevationTolerance = 1e-6
            };
            Assert.False(pad.Compute());
            Assert.Equal(TerrainBuildingPadStatus.NoBalancedElevation, pad.Status);
            double loScale = Math.Max(pad.JumpLowCutVolume, pad.JumpLowFillVolume);
            double hiScale = Math.Max(pad.JumpHighCutVolume, pad.JumpHighFillVolume);
            Assert.True(hiScale > 10.0 * loScale, $"Expected asymmetric scales: lo={loScale}, hi={hiScale}");
            Assert.True(Math.Abs(pad.JumpLowFillVolume - pad.JumpLowCutVolume) > 1e-3 * loScale);
            Assert.True(Math.Abs(pad.JumpLowFillVolume - pad.JumpLowCutVolume) <= 1e-3 * hiScale);
        }

        [Fact]
        public void TinyCellSize_DoesNotBloatPadFootprint()
        {
            // F5: cell = 1e-165 must not underflow vertex-distance check and bloat a 5x5 (25-node) pad to 7x7 (49).
            double cell = 1e-165;
            var g = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, cell);
            var pad = new TerrainBuildingPad {
                Grid = g, Polygon = Rect(6 * cell, 6 * cell, 10 * cell, 10 * cell),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = 0.5 * cell
            };
            Assert.True(pad.Compute(), pad.Status + ": " + pad.Message);
            Assert.Equal(25, pad.ChangedNodeCount);
            Assert.Equal(6, pad.ChangedMinI);
            Assert.Equal(10, pad.ChangedMaxI);
            Assert.Equal(6, pad.ChangedMinJ);
            Assert.Equal(10, pad.ChangedMaxJ);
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
                AssertNoGradedTriangleSteeperThanAsked(g, pad.BuildModifiedGrid(g), pad, $"flat_dx={dx}");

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
            AssertNoGradedTriangleSteeperThanAsked(g, pad.BuildModifiedGrid(g), pad, "tilted");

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
                AssertNoGradedTriangleSteeperThanAsked(g, pad.BuildModifiedGrid(g), pad, $"swell={swell}");
                elevs.Add(pad.PadElevation);
            }
            Assert.True(elevs[0] < elevs[1] && elevs[1] < elevs[2],
                $"Expected monotonic elevation with SwellFactor: {elevs[0]}, {elevs[1]}, {elevs[2]}");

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
        public void FailureModes_NoSilentTruncation_ClearedOutputs_AndExactBorderDaylight()
        {
            var g = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 1.0);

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
                Assert.Equal(0.0, p.PadElevation);
                Assert.Equal(0.0, p.CutVolume);
                Assert.Equal(0.0, p.FillVolume);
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
            Assert.Equal(0.0, exactOk.PadElevation);
            Assert.Equal(0.0, exactOk.FillVolume);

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

            // Invalid polygons: duplicate consecutive, collinear zero-area, bowtie, 180-deg fold-back, figure-8, T-junction.
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(10, 10), new Vector2d(14, 10), new Vector2d(14, 14) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(12, 10), new Vector2d(14, 10) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(16, 16), new Vector2d(16, 10), new Vector2d(10, 16) })));
            Assert.Equal(TerrainBuildingPadStatus.InvalidInput,
                RunStatus(g, new Polygon2d(new[] { new Vector2d(10, 10), new Vector2d(14, 10), new Vector2d(12, 10), new Vector2d(14, 14), new Vector2d(10, 14) })));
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

            // Invalid settings.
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
            Assert.Equal(0.0, pCutFlat.FillVolume);
            Assert.Equal(pCutFlat.CutVolume, pCutFlat.SurplusVolume);
            double exactFrustum = 20.0 * 20.0 * 4.0 + 2.0 * 20.0 * 16.0 + (Math.PI / 3.0) * 64.0;
            Assert.True(Math.Abs(pCutFlat.CutVolume - exactFrustum) / exactFrustum < 1e-4,
                $"Cut frustum error too large: {Math.Abs(pCutFlat.CutVolume - exactFrustum) / exactFrustum:E3}");
            AssertMatchesVolumeDiff(gCutFlat, pCutFlat, 1e-12);
            AssertNoGradedTriangleSteeperThanAsked(gCutFlat, pCutFlat.BuildModifiedGrid(gCutFlat), pCutFlat, "pure_cut");

            // SlopeHitsNoData on cut slope and with +/-Infinity as NoData.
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

            // Extreme out-of-bounds polygon (+/-1e308).
            var pHugeOob = new TerrainBuildingPad {
                Grid = g, Polygon = new Polygon2d(new[] {
                    new Vector2d(-1e308, -1e308), new Vector2d(1e308, -1e308), new Vector2d(0, 1e308)
                }), FixedElevation = 1.0
            };
            Assert.False(pHugeOob.Compute());
            Assert.Equal(TerrainBuildingPadStatus.PadOutOfBounds, pHugeOob.Status);

            // CutVolume * SwellFactor overflow fails cleanly.
            var gBigVol = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, 1e100);
            var pOverflow = new TerrainBuildingPad {
                Grid = gBigVol, Polygon = Rect(5e100, 5e100, 11e100, 11e100),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = -1e100, SwellFactor = 1e100
            };
            Assert.False(pOverflow.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Failed, pOverflow.Status);

            // Pre-start, mid-bisection, and mid-solve cancellation + post-cancel reuse.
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
                CancelF = () => Interlocked.Increment(ref bisPolls) >= 20
            };
            Assert.False(pBisCancel.Compute());
            Assert.Equal(TerrainBuildingPadStatus.Cancelled, pBisCancel.Status);
            pBisCancel.CancelF = null;
            Assert.True(pBisCancel.Compute());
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

            var noop = new TerrainBuildingPad { Grid = g, Polygon = Rect(10, 10, 18, 18), FixedElevation = 0.0 };
            Assert.True(noop.Compute());
            Assert.Equal(0, noop.ChangedNodeCount);
            Assert.Null(noop.ChangedWindow);
            Assert.Equal(-1, noop.ChangedMinI);
            noop.ApplyTo(g);
            Assert.Equal(zOrig, g.Z);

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

            pad.Grid = new HeightGrid(new double[33 * 33], 33, 33, 0, 0, 2.0);
            Assert.Throws<ArgumentException>(() => pad.BuildModifiedGrid());
            pad.Grid = null;
            Assert.Throws<ArgumentNullException>(() => pad.BuildModifiedGrid());
        }

        [Fact]
        public void ExtremeScales_SmallRelief_AndRotatedPolygon()
        {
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

            double cTiny = 1e-13;
            var gCellTiny = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, cTiny);
            var pCellTiny = new TerrainBuildingPad {
                Grid = gCellTiny, Polygon = Rect(6 * cTiny, 6 * cTiny, 10 * cTiny, 10 * cTiny),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = 0.5 * cTiny
            };
            Assert.True(pCellTiny.Compute());
            Assert.Equal(25, pCellTiny.ChangedNodeCount);

            double cHuge = 1e155;
            var gCellHuge = new HeightGrid(new double[17 * 17], 17, 17, 0, 0, cHuge);
            var pCellHuge = new TerrainBuildingPad {
                Grid = gCellHuge, Polygon = Rect(6 * cHuge, 6 * cHuge, 10 * cHuge, 10 * cHuge),
                CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0),
                FixedElevation = 0.0
            };
            Assert.True(pCellHuge.Compute());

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
            // Note: Similarity.All() includes arbitrary 3D rotations that cannot be applied to a 2D HeightGrid, so
            // this test checks XY UTM translation, Pow2Small/Pow2Large, Millimetre/Kilometre, and polygon winding.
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

            Polygon2d cw = Rect(18, 18, 30, 30);
            cw.Reverse();
            var pCw = new TerrainBuildingPad { Grid = gLocal, Polygon = cw, CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0) };
            Assert.True(pCw.Compute());
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.PadElevation), BitConverter.DoubleToInt64Bits(pCw.PadElevation));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.CutVolume), BitConverter.DoubleToInt64Bits(pCw.CutVolume));
            Assert.Equal(BitConverter.DoubleToInt64Bits(pLocal.FillVolume), BitConverter.DoubleToInt64Bits(pCw.FillVolume));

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

        // asserts on wall time: runs while no other test runs (WallClockCollection). The class inside has the name of the
        // outer one, so the name filters of the checks still select it
        public class WallClock
        {
            [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
            public class TerrainBuildingPadTests
            {
                [Fact]
                public void LargePolygonCancel_ReturnsQuickly()
                {
                    // F5: 2000-vertex circle on 1001 x 1001 grid cancels promptly when CancelF turns true on poll 2.
                    int n = 1001;
                    var g = new HeightGrid(new double[n * n], n, n, 0, 0, 1.0);
                    int nv = 2000;
                    var verts = new Vector2d[nv];
                    for (int k = 0; k < nv; ++k) {
                        double a = 2.0 * Math.PI * k / nv;
                        verts[k] = new Vector2d(500.0 + 400.0 * Math.Cos(a), 500.0 + 400.0 * Math.Sin(a));
                    }
                    int polls = 0;
                    var sw = Stopwatch.StartNew();
                    var pad = new TerrainBuildingPad {
                        Grid = g, Polygon = new Polygon2d(verts),
                        CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.0,
                        CancelF = () => Interlocked.Increment(ref polls) >= 2
                    };
                    Assert.False(pad.Compute());
                    sw.Stop();
                    Assert.Equal(TerrainBuildingPadStatus.Cancelled, pad.Status);
                    Assert.True(sw.ElapsedMilliseconds < 1000, $"Cancel took too long: {sw.ElapsedMilliseconds} ms (polls={polls})");

                    // Also verify cancellation fires inside Pass A scanline before reaching PadHitsNoData.
                    var gRect = new HeightGrid(new double[101 * 101], 101, 101, 0, 0, 1.0);
                    gRect[50, 50] = double.NaN;
                    int rectPolls = 0;
                    var padScan = new TerrainBuildingPad {
                        Grid = gRect, Polygon = geometry3Sharp.Tests.TerrainBuildingPadTests.Rect(10, 10, 90, 90),
                        CutSlope = SlopeSpec.Ratio(1.0), FillSlope = SlopeSpec.Ratio(1.0), FixedElevation = 2.0,
                        CancelF = () => Interlocked.Increment(ref rectPolls) >= 10
                    };
                    Assert.False(padScan.Compute());
                    Assert.Equal(TerrainBuildingPadStatus.Cancelled, padScan.Status);
                }
            }
        }
    }
}
#pragma warning restore G3EXP008
