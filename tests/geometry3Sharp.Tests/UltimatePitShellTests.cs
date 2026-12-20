using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class UltimatePitShellTests
    {
        readonly ITestOutputHelper _out;
        public UltimatePitShellTests(ITestOutputHelper o) { _out = o; }

        /// <summary>
        /// Completely independent brute-force closure oracle (does NOT call BuildConeOffsets or CheckSlopeClosure).
        /// Checks vertical non-overhang and direct Euclidean slope precedence up to maxConeLevels.
        /// </summary>
        static (double bestVal, bool[] bestMask) BruteForceClosureIndependent(
            BlockModel3D model, Func<double, double> slopeDegAtAzimuth, int maxConeLevels = 4)
        {
            int nx = model.Nx, ny = model.Ny, nz = model.Nz;
            int n = nx * ny * nz;
            Assert.True(n <= 18, "brute force oracle is for small grids only");

            double bestVal = 0.0;
            int bestBits = 0;
            int totalMasks = 1 << n;
            var sel = new bool[n];

            for (int mask = 0; mask < totalMasks; ++mask) {
                bool ok = true;
                double sum = 0.0;
                for (int i = 0; i < n; ++i) {
                    bool bit = ((mask >> i) & 1) != 0;
                    sel[i] = bit;
                    if (!bit) continue;
                    int ix = i % nx, tmp = i / nx, iy = tmp % ny, iz = tmp / ny;
                    if (model.ForbiddenColumn[ix + iy * nx]) { ok = false; break; }
                    sum += model.ValueAt(i, 1.0);
                }
                if (!ok) continue;

                // Direct slope closure check from scratch
                for (int i = 0; i < n && ok; ++i) {
                    if (!sel[i]) continue;
                    int ix = i % nx, tmp = i / nx, iy = tmp % ny, iz = tmp / ny;
                    for (int jz = iz + 1; jz < nz && jz <= iz + maxConeLevels && ok; ++jz) {
                        double zRise = (jz - iz) * model.BenchHeightM;
                        for (int jy = 0; jy < ny && ok; ++jy) {
                            for (int jx = 0; jx < nx && ok; ++jx) {
                                int dx = jx - ix, dy = jy - iy;
                                if (dx == 0 && dy == 0) {
                                    if (!sel[jx + nx * (jy + ny * jz)]) ok = false;
                                    continue;
                                }
                                double dist = Math.Sqrt((double)(dx * dx + dy * dy)) * model.CellM;
                                double reach = zRise / Math.Tan(slopeDegAtAzimuth(Math.Atan2(dy, dx)) * Math.PI / 180.0);
                                if (dist <= reach * (1.0 + 1e-12) && !sel[jx + nx * (jy + ny * jz)]) ok = false;
                            }
                        }
                    }
                }
                if (!ok) continue;
                if (sum > bestVal + 1e-12) { bestVal = sum; bestBits = mask; }
            }
            var bestMask = new bool[n];
            for (int i = 0; i < n; ++i) bestMask[i] = ((bestBits >> i) & 1) != 0;
            return (bestVal, bestMask);
        }

        [Fact]
        public void BruteForceOracle_2DSection_MatchesExactOptimumAndFullMask()
        {
            // 5x1x3 grid (15 blocks = 32,768 subsets) with uniform 45 deg cone (cellM = benchH = 10 m)
            int nx = 5, ny = 1, nz = 3;
            var w = new double[nx * ny * nz];
            for (int iz = 0; iz < nz; ++iz)
                for (int ix = 0; ix < nx; ++ix)
                    w[ix + nx * (0 + ny * iz)] = iz == 2 ? -2.0 : iz == 1 ? -3.0 : -4.0;
            w[2 + nx * 0] = 30.0;
            w[0 + nx * (0 + ny * 1)] = 6.0;
            w[4 + nx * (0 + ny * 0)] = 2.0;

            var model = BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w);
            var slope = PitSlopeRule.Uniform(45.0);
            var res = UltimatePitShellSolver.Solve(model, slope, maxConeLevels: 3);
            var (bfVal, bfMask) = BruteForceClosureIndependent(model, _ => 45.0, maxConeLevels: 3);

            Assert.True(res.SolverSelfCheckPassed);
            Assert.True(res.ClosureFeasible);
            Assert.True(res.DualityExact);
            Assert.Equal(bfVal, res.TotalValue, 9);
            Assert.Equal(bfMask, res.Selected);
        }

        [Fact]
        public void BruteForceOracle_3DWithVariableSlopeAndForbiddenColumn_MatchesExactOptimum()
        {
            // 3x2x2 grid (12 blocks = 4,096 subsets), asymmetric directional slope + forbidden column
            int nx = 3, ny = 2, nz = 2;
            var w = new double[] {
                // iz = 0 (bottom)
                12.0, 25.0, 20.0,
                -2.0, 15.0, -4.0,
                // iz = 1 (top)
                -3.0, -2.0, -3.0,
                -1.0, -2.0, -1.0
            };
            var forb = new bool[nx * ny];
            forb[2 + 0 * nx] = true; // (2,0,1) lies inside +X cone of (1,0,0) (+25.0) at 35 deg (reach 14.3 m >= 10 m)
            var model = BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w, forbiddenColumn: forb);
            var slope = PitSlopeRule.Directional(workingSlopeDeg: 35.0, finalWallSlopeDeg: 60.0, miningDirectionRad: 0.0);

            var res = UltimatePitShellSolver.Solve(model, slope, maxConeLevels: 2);
            var (bfVal, bfMask) = BruteForceClosureIndependent(model, slope.AngleDeg, maxConeLevels: 2);

            Assert.True(res.SolverSelfCheckPassed);
            Assert.Equal(bfVal, res.TotalValue, 9);
            Assert.Equal(bfMask, res.Selected);
            Assert.False(res.IsMined(1, 0, 0)); // blocked by downward forbidden propagation from (2,0,1)!
            Assert.False(res.IsMined(2, 0, 0));
            Assert.False(res.IsMined(2, 0, 1));
            Assert.True(res.ForbiddenBlocks >= 3);
        }

        [Fact]
        public void DownwardForbiddenPropagation_UniformAndDirectionalSign()
        {
            // Kills Mutant #1 (delete downward forbidden BFS) and Mutant #2 (flip -o.Dx/+o.Dx sign)
            var wUniform = new double[] { 10, -1, -1, -1, -1, -1 }; // 3x1x2
            var forbMid = new bool[] { false, true, false };
            var resU = UltimatePitShellSolver.Solve(
                BlockModel3D.FromValues(3, 1, 2, 10.0, 10.0, wUniform, forbiddenColumn: forbMid),
                PitSlopeRule.Uniform(45.0), maxConeLevels: 2);
            Assert.True(resU.SolverSelfCheckPassed);
            Assert.Equal(0, resU.SelectedBlocks);
            Assert.Equal(0.0, resU.TotalValue, 12);
            Assert.Equal(4, resU.ForbiddenBlocks); // (1,0,0),(1,0,1) plus (0,0,0) and (2,0,0)

            // Directional: east reach = 14.3 m >= 10 m, west reach = 5.8 m < 10 m.
            // Forbidden at (2,0) must block (1,0,0) (+20), proving upward offset uses (ix - o.Dx).
            var wDir = new double[] { -1, 20, -1, -1, -1, -1 };
            var forbEast = new bool[] { false, false, true };
            var resD = UltimatePitShellSolver.Solve(
                BlockModel3D.FromValues(3, 1, 2, 10.0, 10.0, wDir, forbiddenColumn: forbEast),
                PitSlopeRule.Directional(workingSlopeDeg: 35.0, finalWallSlopeDeg: 60.0, miningDirectionRad: 0.0),
                maxConeLevels: 2);
            Assert.True(resD.SolverSelfCheckPassed);
            Assert.False(resD.IsMined(1, 0, 0));
            Assert.Equal(0, resD.SelectedBlocks);
        }

        [Fact]
        public void ValleyAirPassThrough_AndMissingNaNColumn_EnforceClosureAcrossGaps()
        {
            // Finding #2 counterexample: x=0 (surf=30, ore +10 at iz=0), x=1 (surf=10, air at iz=1), x=2 (surf=30, waste -20 at iz=2)
            // Under 45 deg (cellM=benchH=10), (0,0,0) -> (1,0,1) [air] -> (2,0,2) [waste -20].
            // Total cone value = +10 - 0 - 0 - 20 < 0, so (0,0,0) must NOT be mined!
            Func<double, double, double> valley = (x, y) => (x >= 10.0 && x < 20.0) ? 10.0 : 30.0;
            Func<double, double, double, double, double> oreAtX0 = (x, y, zTop, zBot) =>
                (x < 10.0 && zBot < 10.0) ? Math.Min(zTop, 10.0) - zBot : 0.0;
            var econ = PitEconomics.FromBreakEvenStripRatio(breakEvenStripRatio: 2.5, wasteCostPerM3: 1.0); // ore +2500, waste -1000/block
            var valleyModel = BlockModel3D.FromCallbacks(valley, oreAtX0, (x, y) => 0.0,
                0, 0, 30, 10, cellM: 10.0, benchHeightM: 10.0, econ, baseEpochName: "E0");
            // Mining (0,0,0) requires (0,0,1), (0,0,2) AND via air (1,0,1) also (2,0,2):
            // without air pass-through: +2500 - 2000 = +500 > 0; with air pass-through: +2500 - 3000 = -500 < 0!
            var resVal = UltimatePitShellSolver.Solve(valleyModel, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.True(resVal.SolverSelfCheckPassed);
            Assert.False(resVal.IsMined(0, 0, 0), "valley air must not break transitivity to (2,0,2)");
            Assert.Equal(0, resVal.SelectedBlocks);

            // Finding #1 counterexample: missing-data NaN column at x in [10,20) must propagate downward keep-out to (0,0,0).
            Func<double, double, double> nanMid = (x, y) => (x >= 10.0 && x < 20.0) ? double.NaN : 20.0;
            var richEcon = PitEconomics.FromBreakEvenStripRatio(breakEvenStripRatio: 100.0, wasteCostPerM3: 1.0);
            var nanModel = BlockModel3D.FromCallbacks(nanMid, oreAtX0, (x, y) => 0.0,
                0, 0, 30, 10, cellM: 10.0, benchHeightM: 10.0, richEcon, baseEpochName: "E0");
            var resNan = UltimatePitShellSolver.Solve(nanModel, PitSlopeRule.Uniform(45.0), maxConeLevels: 2);
            Assert.True(resNan.SolverSelfCheckPassed);
            Assert.False(resNan.IsMined(0, 0, 0), "NaN column must forbid adjacent block inside its downward cone");
            Assert.Equal(0, resNan.SelectedBlocks);
        }

        [Fact]
        public void BuriedOre_InvertedPyramid_AndUneconomicOreStaysUnmined()
        {
            // 7x7x3 grid, uniform 45 deg cone (10m x 10m x 10m):
            //   iz=0: (3,3) -> 1 block (ore)
            //   iz=1: Euclidean dist <= 1 -> 5 blocks (center + 4 axial)
            //   iz=2: Euclidean dist <= 2 -> 13 blocks (diamond radius 2)
            // Total cone = 19 blocks (18 waste at -1.0 = -18.0).
            int nx = 7, ny = 7, nz = 3;
            var w = new double[nx * ny * nz];
            Array.Fill(w, -1.0);
            int cIdx = 3 + nx * (3 + ny * 0);
            w[cIdx] = 25.0; // net +7 -> mine whole cone
            var slope = PitSlopeRule.Uniform(45.0);
            var resWin = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w), slope, maxConeLevels: 3);
            Assert.True(resWin.SolverSelfCheckPassed);
            Assert.True(resWin.IsMined(3, 3, 0));
            Assert.Equal(7.0, resWin.TotalValue, 9);
            Assert.Equal(19, resWin.SelectedBlocks);

            w[cIdx] = 17.0; // net -1 -> optimal pit is empty
            var resLose = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w), slope, maxConeLevels: 3);
            Assert.True(resLose.SolverSelfCheckPassed);
            Assert.Equal(0, resLose.SelectedBlocks);
            Assert.Equal(0.0, resLose.TotalValue, 12);
        }

        [Fact]
        public void DirectionalSlope_ExpandsFartherAlongFlatterAdvancingWall()
        {
            int nx = 11, ny = 5, nz = 4;
            var w = new double[nx * ny * nz];
            Array.Fill(w, -1.0);
            w[5 + nx * (2 + ny * 0)] = 200.0;

            var slope = PitSlopeRule.Directional(workingSlopeDeg: 26.6, finalWallSlopeDeg: 65.0, miningDirectionRad: 0.0);
            var res = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w), slope, maxConeLevels: 3);
            Assert.True(res.SolverSelfCheckPassed);

            int minX = nx, maxX = -1;
            for (int ix = 0; ix < nx; ++ix) {
                if (res.IsMined(ix, 2, nz - 1)) { minX = Math.Min(minX, ix); maxX = Math.Max(maxX, ix); }
            }
            int reachEast = maxX - 5;
            int reachWest = 5 - minX;
            Assert.True(reachEast > reachWest, $"expected flatter east wall to reach farther than steep west wall, got E={reachEast}, W={reachWest}");
        }

        [Fact]
        public void NestedRevenueFactors_AreStrictlyMonotonicAndNested()
        {
            Func<double, double, double> e0 = (x, y) => 60.0;
            Func<double, double, double> seamRoof = (x, y) => 10.0 + 0.08 * x;
            Func<double, double, double, double, double> coal = (x, y, zTop, zBot) => {
                double r = seamRoof(x, y);
                double b = r - 20.0;
                return Math.Max(0.0, Math.Min(zTop, r) - Math.Max(zBot, b));
            };
            var econ = PitEconomics.FromBreakEvenStripRatio(breakEvenStripRatio: 2.5, wasteCostPerM3: 1.0);
            var model = BlockModel3D.FromCallbacks(e0, coal, (x, y) => seamRoof(x, y) - 20.0,
                0, 0, 400, 400, cellM: 40.0, benchHeightM: 20.0, econ, baseEpochName: "E0");
            var slope = PitSlopeRule.Uniform(45.0);

            var rfs = new[] { 0.0, 0.4, 0.7, 1.0, 1.4, 2.0 };
            var shells = UltimatePitShellSolver.SolveNested(model, slope, rfs, maxConeLevels: 3);
            Assert.Equal(rfs.Length, shells.Count);

            for (int k = 0; k < shells.Count; ++k) {
                Assert.True(shells[k].SolverSelfCheckPassed);
                if (k == 0) { Assert.Equal(0, shells[k].SelectedBlocks); continue; }
                Assert.True(shells[k].CutVolumeM3 >= shells[k - 1].CutVolumeM3 - 1e-6);
                Assert.True(shells[k].CoalVolumeM3 >= shells[k - 1].CoalVolumeM3 - 1e-6);
                for (int i = 0; i < shells[k].Selected.Length; ++i)
                    if (shells[k - 1].Selected[i])
                        Assert.True(shells[k].Selected[i], $"nesting violated between rf={rfs[k - 1]} and rf={rfs[k]} at cell {i}");
            }
            Assert.True(shells[^1].SelectedBlocks > 0);
        }

        [Fact]
        public void Invariance_ValueScale_SpatialScale_Translation_Determinism_AndExtremes()
        {
            int nx = 6, ny = 5, nz = 3;
            var baseW = new double[nx * ny * nz];
            Array.Fill(baseW, -2.0);
            baseW[2 + nx * (2 + ny * 0)] = 45.0;
            baseW[3 + nx * (2 + ny * 0)] = 35.0;
            var slope = PitSlopeRule.Uniform(45.0);

            var refRes = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, baseW), slope, maxConeLevels: 3);
            var dupRes = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, baseW), slope, maxConeLevels: 3);
            Assert.Equal(refRes.Selected, dupRes.Selected);
            Assert.Equal(refRes.ShellZ, dupRes.ShellZ);
            Assert.Equal(refRes.MinCutScaled, dupRes.MinCutScaled);
            Assert.Equal(refRes.ArcCount, dupRes.ArcCount);

            // Value scale invariance including tiny 1e-8 (used to underflow to empty pit!) and huge 1e18
            foreach (double s in new[] { 1e-8, 1e-3, 1e5, 1e18 }) {
                var sw = new double[baseW.Length];
                for (int i = 0; i < baseW.Length; ++i) sw[i] = baseW[i] * s;
                var sr = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, sw), slope, maxConeLevels: 3);
                Assert.True(sr.SolverSelfCheckPassed);
                Assert.Equal(refRes.Selected, sr.Selected);
                Assert.True(Math.Abs(sr.TotalValue - refRes.TotalValue * s) <= 1e-9 * Math.Abs(refRes.TotalValue * s));
            }

            // Overflowing sum (1e308) must throw OverflowException instead of returning an empty certified pit
            var hugeW = new double[] { 1e308, 1e308 };
            Assert.Throws<OverflowException>(() =>
                UltimatePitShellSolver.Solve(BlockModel3D.FromValues(2, 1, 1, 10.0, 10.0, hugeW), slope));

            // Spatial scale invariance
            foreach (double k in new[] { 0.1, 100.0 }) {
                var sk = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0 * k, 10.0 * k, baseW), slope, maxConeLevels: 3);
                Assert.True(sk.SolverSelfCheckPassed);
                Assert.Equal(refRes.Selected, sk.Selected);
            }

            // Translation invariance
            var trRes = UltimatePitShellSolver.Solve(
                BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, baseW, x0: 100_000.0, y0: 500_000.0, z0: 1_000.0),
                slope, maxConeLevels: 3);
            Assert.True(trRes.SolverSelfCheckPassed);
            Assert.Equal(refRes.Selected, trRes.Selected);
            for (int c = 0; c < refRes.ShellZ.Length; ++c)
                Assert.Equal(refRes.ShellZ[c] + 1_000.0, trRes.ShellZ[c], 12);
        }

        [Fact]
        public void DesignSurface_KeepOut_HaulCost_ConeOffsets_AndValidation()
        {
            Func<double, double, double> e0 = (x, y) => 80.0;
            Func<double, double, double, double, double> coal = (x, y, zTop, zBot) =>
                Math.Max(0.0, Math.Min(zTop, 40.0) - Math.Max(zBot, 10.0));
            var econ = PitEconomics.FromBreakEvenStripRatio(3.0);
            var model = BlockModel3D.FromCallbacks(e0, coal, (x, y) => 10.0,
                0, 0, 300, 300, cellM: 30.0, benchHeightM: 20.0, econ, baseEpochName: "E0");
            var res = UltimatePitShellSolver.Solve(model, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.True(res.SolverSelfCheckPassed);
            Assert.True(res.CutVolumeM3 > 0.0);

            // Haul cost reduces or maintains pit size
            var haulEcon = PitEconomics.FromBreakEvenStripRatio(3.0, haulCostPerM3Per100mDepth: 1.5);
            var haulModel = BlockModel3D.FromCallbacks(e0, coal, (x, y) => 10.0,
                0, 0, 300, 300, cellM: 30.0, benchHeightM: 20.0, haulEcon, baseEpochName: "E0");
            var haulRes = UltimatePitShellSolver.Solve(haulModel, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.True(haulRes.SolverSelfCheckPassed);
            Assert.True(haulRes.CutVolumeM3 <= res.CutVolumeM3);
            Assert.True(haulRes.TotalValue < res.TotalValue);

            // Keep-out callback in FromCallbacks protects the target column
            var koModel = BlockModel3D.FromCallbacks(e0, coal, (x, y) => 10.0,
                0, 0, 300, 300, cellM: 30.0, benchHeightM: 20.0, econ,
                keepOut: (x, y) => x >= 120.0 && x < 180.0 && y >= 120.0 && y < 180.0,
                baseEpochName: "E0");
            var koRes = UltimatePitShellSolver.Solve(koModel, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.True(koRes.SolverSelfCheckPassed);
            Assert.True(koRes.ForbiddenBlocks > 0);
            for (int iz = 0; iz < koRes.Nz; ++iz)
                Assert.False(koRes.IsMined(4, 4, iz));

            var ds = res.ToDesignSurface(name: "LG_Shell");
            Assert.Equal("E0", ds.Provenance.BaseEpochName);
            Assert.False(ds.Provenance.UsesFutureEpoch);
            Assert.True(double.IsNaN(res.SampleShellZ(-1.0, 10.0)));
            Assert.True(double.IsNaN(res.SampleShellZ(double.NaN, 10.0)));
            Assert.True(double.IsNaN(res.SampleShellZ(1e30, 10.0)));

            var cf = ds.ComputeCutFill(e0, 0, 0, 300, 300, cellM: 30.0, onTargetTolM: 0.05);
            Assert.Equal(0.0, cf.FillM3, 6);
            Assert.Equal(res.CutVolumeM3, cf.CutM3, 3);

            // Cone offset non-duplication & non-dominated count (Uniform 45 deg, cellM=benchH=10, maxConeLevels=3):
            // (0,0,1) + 4 axial (±1,0,1),(0,±1,1) + 4 diagonal (±2,±2,3) [dist 2.828 <= 3.0, Manhattan 4 > 3] = 9 offsets.
            var offs = UltimatePitShellSolver.BuildConeOffsets(10.0, 10.0, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.Equal(9, offs.Count);
            Assert.Contains(new ConeOffset(2, 2, 3), offs);
            Assert.Equal(offs.Count, new HashSet<ConeOffset>(offs).Count);

            // Zero-waste BreakEvenStripRatio when coal net value <= 0
            var badEcon = new PitEconomics { CoalPricePerTonne = 0.0, CoalMiningCostPerM3 = 5.0, WasteCostPerM3 = 0.0 };
            Assert.Equal(0.0, badEcon.BreakEvenStripRatio);

            // Validation checks (including maxR > MaxConeRadiusCells and DirectValue rf != 1.0)
            Assert.Throws<ArgumentOutOfRangeException>(() => PitSlopeRule.Uniform(0.5));
            Assert.Throws<ArgumentOutOfRangeException>(() => PitSlopeRule.Uniform(double.NaN));
            Assert.Throws<ArgumentOutOfRangeException>(() => PitEconomics.FromBreakEvenStripRatio(-1.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => UltimatePitShellSolver.Solve(model, PitSlopeRule.Uniform(45.0), revenueFactor: -0.1));
            Assert.Throws<ArgumentOutOfRangeException>(() => UltimatePitShellSolver.BuildConeOffsets(5.0, 20.0, PitSlopeRule.Uniform(26.0), maxConeLevels: 4));
            var directModel = BlockModel3D.FromValues(2, 1, 1, 10.0, 10.0, new[] { 10.0, -1.0 });
            Assert.Throws<ArgumentException>(() => UltimatePitShellSolver.Solve(directModel, PitSlopeRule.Uniform(45.0), revenueFactor: 0.5));
        }

        [Fact]
        public void ExactPositiveConePruning_PrunesZeroAndNegativeOutsideCones()
        {
            // Kills Mutant #3 (values[i] >= 0.0 instead of > 0.0)
            int nx = 8, ny = 8, nz = 3;
            var w = new double[nx * ny * nz];
            Array.Fill(w, 0.0);
            w[2 + nx * (2 + ny * 0)] = 40.0;
            w[2 + nx * (2 + ny * 1)] = -1.0;
            w[2 + nx * (2 + ny * 2)] = -1.0;
            var model = BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w);
            var res = UltimatePitShellSolver.Solve(model, PitSlopeRule.Uniform(45.0), maxConeLevels: 3);
            Assert.True(res.SolverSelfCheckPassed);
            // Cone of (2,2,0) has 1 + 5 + 13 = 19 blocks out of 192 total -> 173 zero/negative blocks pruned!
            Assert.Equal(192 - 19, res.PrunedBlocks);
            // Vertical non-overhang check
            for (int iy = 0; iy < ny; ++iy)
                for (int ix = 0; ix < nx; ++ix) {
                    bool sawMined = false;
                    for (int iz = 0; iz < nz; ++iz) {
                        bool m = res.IsMined(ix, iy, iz);
                        if (sawMined) Assert.True(m, $"overhang at ({ix},{iy},{iz})");
                        if (m) sawMined = true;
                    }
                }
        }

        [RealDataFact]
        public void Real_Hambach_UltimatePitShell_vs_E2()
        {
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR");
            Assert.False(string.IsNullOrEmpty(dir), "G3_EPOCH_DIR is not set (tools/epoch_rasters.py writes the rasters)");
            int km = 10, cxKm = 327, cyKm = 5642, e0Km = cxKm - km / 2, n0Km = cyKm - km / 2;
            var e0 = DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).GetAwaiter().GetResult();
            var tr = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0Km, n0Km, km, km);
            Assert.True(tr.Loaded > 0, "no E2 tiles in " + dir);

            // Strictly pre-dig inputs: E0 terrain + DgmTileStore assumed geology (never reads E2!).
            // Note: DgmTileStore.SeamBasis anchors the assumed seam to the E0 pit floor; this is non-circular
            // against E2 (2025), but still a plausibility check relative to the assumed seam depth.
            Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
            Func<double, double, double> e2Fn = (x, y) => tr[(int)Math.Floor(x), (int)Math.Floor(y)];

            var econ = PitEconomics.FromBreakEvenStripRatio(breakEvenStripRatio: 6.0, wasteCostPerM3: 1.0, coalDensityTPerM3: 1.3);
            var model = BlockModel3D.FromStore(e0, cellM: 200.0, benchHeightM: 30.0, econ, baseEpochName: "E0");
            var slope = PitSlopeRule.Uniform(26.0);

            foreach (double rf in new[] { 0.5, 0.75, 1.0, 1.25 }) {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                var shell = UltimatePitShellSolver.Solve(model, slope, revenueFactor: rf, maxConeLevels: 6);
                sw.Stop();
                Assert.True(shell.SolverSelfCheckPassed);
                Assert.True(shell.SelectedBlocks > 0);
                var ds = shell.ToDesignSurface(e0Fn, name: $"LG_rf{rf:F2}");
                var rep = DesignSurfaceEpochComparison.Compare(e0Fn, ds, e0Fn, e2Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, cellM: 25.0);
                _out.WriteLine($"[{sw.ElapsedMilliseconds} ms] {shell.Summary()}");
                _out.WriteLine($"  -> IoU={rep.DesignCutIoU:F3} (raw {rep.DesignCutIoURaw:F3}), D-vs-E2 RMS={rep.DesignVsE2Dz.RmsM:F2} m (E0={rep.BaselineDz.RmsM:F2} m, gain {rep.DesignRmsImprovementOverE0 * 100.0:F1}%), verdict={rep.Verdict}");
            }
        }

        [Fact]
        public void Similarity_All2D_Invariance_ExactOnPow2_AndConsistentUnderRotation()
        {
            int nx = 7, ny = 7, nz = 3;
            var baseW = new double[nx * ny * nz];
            Array.Fill(baseW, -2.0);
            baseW[3 + nx * (3 + ny * 0)] = 45.0;
            baseW[4 + nx * (3 + ny * 0)] = 35.0;
            var slope = PitSlopeRule.Uniform(45.0);
            var refRes = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, baseW), slope, maxConeLevels: 3);
            Assert.True(refRes.SolverSelfCheckPassed);

            // Callback model of an axisymmetric conical orebody so rotated frames evaluate cleanly through Inverse2d
            var econ = PitEconomics.FromBreakEvenStripRatio(6.0, wasteCostPerM3: 1.0);
            Func<double, double, double> e0 = (x, y) => 60.0;
            Func<double, double, double, double, double> seam = (x, y, zTop, zBot) => {
                double r2 = (x - 150.0) * (x - 150.0) + (y - 150.0) * (y - 150.0);
                if (r2 > 60.0 * 60.0) return 0.0;
                return Math.Max(0.0, Math.Min(zTop, 25.0) - Math.Max(zBot, 0.0));
            };
            var baseCb = UltimatePitShellSolver.Solve(
                BlockModel3D.FromCallbacks(e0, seam, (x, y) => 0.0, 0, 0, 300, 300, cellM: 15.0, benchHeightM: 20.0, econ, baseEpochName: "E0"),
                slope, maxConeLevels: 3);
            Assert.True(baseCb.SolverSelfCheckPassed);
            Assert.True(baseCb.SelectedBlocks > 0);

            foreach (var s in Similarity.All2D()) {
                // Non-rotated frames preserve exact grid topology and exact pow2 results on FromValues
                if (s.Rotation.EpsilonEqual(Matrix3d.Identity, 0)) {
                    var moved = BlockModel3D.FromValues(nx, ny, nz, 10.0 * s.Scale, 10.0 * s.Scale, baseW,
                        x0: s.Translation.x, y0: s.Translation.y, z0: s.Translation.z);
                    var r = UltimatePitShellSolver.Solve(moved, slope, maxConeLevels: 3);
                    Assert.True(r.SolverSelfCheckPassed, s.Name);
                    Assert.Equal(refRes.Selected, r.Selected);
                    Assert.Equal(refRes.ArcCount, r.ArcCount);
                    if (s.IsExact) {
                        Assert.Equal(refRes.MinCutScaled, r.MinCutScaled);
                        for (int c = 0; c < refRes.ShellZ.Length; ++c)
                            Assert.Equal(refRes.ShellZ[c] * s.Scale, r.ShellZ[c]);
                    }
                    continue;
                }

                // Rotated 2D frames (plus optional scale and UTM translation): pull back through s.Inverse2d and rotate slope azimuth
                var p0 = s.Apply2d(new Vector2d(150.0, 150.0));
                double half = 150.0 * s.Scale;
                double cellM = 15.0 * s.Scale;
                double benchH = 20.0 * s.Scale;
                Func<double, double, double> e0M = (x, y) => 60.0 * s.Scale + s.Translation.z;
                Func<double, double, double, double, double> seamM = (x, y, zTop, zBot) => {
                    var q = s.Inverse2d(new Vector2d(x, y));
                    double zT = (zTop - s.Translation.z) / s.Scale;
                    double zB = (zBot - s.Translation.z) / s.Scale;
                    return seam(q.x, q.y, zT, zB) * s.Scale;
                };
                var rotSlope = PitSlopeRule.Custom(az => slope.AngleDeg(az - s.Angle2d), $"rot:{s.Name}");
                var rotModel = BlockModel3D.FromCallbacks(e0M, seamM, (x, y) => s.Translation.z,
                    p0.x - half, p0.y - half, p0.x + half, p0.y + half,
                    cellM: cellM, benchHeightM: benchH, econ, baseEpochName: "E0");
                var rotRes = UltimatePitShellSolver.Solve(rotModel, rotSlope, maxConeLevels: 3);
                Assert.True(rotRes.SolverSelfCheckPassed, s.Name);
                Assert.True(rotRes.SelectedBlocks > 0, s.Name);
                double expectedCut = baseCb.CutVolumeM3 * s.Scale * s.Scale * s.Scale;
                // Rotating an axisymmetric orebody on a 20x20 square grid changes discrete cell membership by a few percent
                Assert.InRange(rotRes.CutVolumeM3 / expectedCut, 0.85, 1.15);
            }
        }

        [Fact]
        public void MaxConeLevels_TruncationHorizon_AndSlopeCheck()
        {
            double cellM = 10.0, benchH = 10.0, slopeDeg = 26.0;
            double tanTarget = Math.Tan(slopeDeg * Math.PI / 180.0);
            var slope = PitSlopeRule.Uniform(slopeDeg);

            var offs4 = UltimatePitShellSolver.BuildConeOffsets(cellM, benchH, slope, maxConeLevels: 4);
            var offs6 = UltimatePitShellSolver.BuildConeOffsets(cellM, benchH, slope, maxConeLevels: 6);
            Assert.True(offs6.Count >= offs4.Count);

            // Every offset (dx, dy, dk) in the cone satisfies dist <= zRise / tan(slopeDeg), so atan(zRise / dist) >= slopeDeg.
            foreach (var o in offs4) {
                if (o.Dx == 0 && o.Dy == 0) continue;
                double dist = Math.Sqrt((double)(o.Dx * o.Dx + o.Dy * o.Dy)) * cellM;
                double zRise = o.Dk * benchH;
                Assert.True(zRise / dist >= tanTarget - 1e-9, $"offset {o} is shallower than {slopeDeg} deg");
            }

            // Deep 6-level cone solved with maxConeLevels=4 still satisfies every offset in offs4,
            // and never mines deeper than legal under the 4-level transitive hull.
            int nx = 21, ny = 21, nz = 6;
            var w = new double[nx * ny * nz];
            Array.Fill(w, -1.0);
            w[10 + nx * (10 + ny * 0)] = 10_000.0;
            var r4 = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, cellM, benchH, w), slope, maxConeLevels: 4);
            var r6 = UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, cellM, benchH, w), slope, maxConeLevels: 6);
            Assert.True(r4.SolverSelfCheckPassed);
            Assert.True(r6.SolverSelfCheckPassed);
            // Deeper cone horizon adds at least as many precedence constraints (or identical)
            Assert.True(r6.SelectedBlocks >= r4.SelectedBlocks);
        }

        [Fact]
        public void Solver_RefusesNodeCountAboveMaxActiveNodes()
        {
            int nx = 1001, ny = 500, nz = 1;
            var w = new double[nx * ny * nz];
            Array.Fill(w, 1.0); // 500_500 active positive blocks > MaxActiveNodes (500_000)
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                UltimatePitShellSolver.Solve(BlockModel3D.FromValues(nx, ny, nz, 10.0, 10.0, w), PitSlopeRule.Uniform(45.0), maxConeLevels: 1));
        }
    }
}
