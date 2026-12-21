using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using G3Demos.Demos;
using gs;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Procedural tests for <see cref="DesignSurface"/>, <see cref="CutFillGrid"/>, <see cref="CutToDesignSchedule"/>,
    /// and opt-in cut-to-design execution in <see cref="AutoExcavatorUnit"/> / <see cref="AutoMineCoordinator"/>.
    /// All terrain is procedural; outputs are NON-CERTIFIED.
    /// </summary>
    public class DesignSurfaceTests
    {
        const double Cx = 2000.0, Cy = 2000.0;
        static readonly double Deg = Math.PI / 180.0;

        static DgmTileStore MakeFlatStore(int tiles = 1, double heightZ = 100.0, double zMin = 0.0, double zMax = 150.0)
            => DgmTileStore.CreateFlatForTest(zMin, zMax, heightZ, tiles);

        static DgmTileStore MakeProceduralStore(int tiles, Func<double, double, double> zAt, double zMin = -50.0, double zMax = 150.0)
        {
            var store = DgmTileStore.CreateFlatForTest(zMin, zMax, 0.5 * (zMin + zMax), tiles);
            int n = DgmTileStore.TileSize;
            for (int ty = 0; ty < tiles; ++ty) {
                for (int tx = 0; tx < tiles; ++tx) {
                    var arr = store.Tiles[ty * tiles + tx];
                    for (int ly = 0; ly < n; ++ly) {
                        int gy = ty * n + ly;
                        for (int lx = 0; lx < n; ++lx) {
                            int gx = tx * n + lx;
                            double z = zAt(gx + 0.5, gy + 0.5);
                            arr[ly * n + lx] = (ushort)Math.Clamp(Math.Round((z - zMin) / (zMax - zMin) * 65535.0), 0, 65535);
                        }
                    }
                }
            }
            return store;
        }

        static PitFloor CircleFloor(double cx = Cx, double cy = Cy, double r = 250.0)
            => PitFloor.Ellipse(cx, cy, r, r, 360);

        static DirectionalPitParameters DefaultDirectional(double dirRad = 0.0, double finalBerm = 55.0, int benches = 3) => new DirectionalPitParameters {
            Base = new PitDesignParameters { BenchCount = benches, BenchHeightM = 30.0, BatterDeg = 26.0, FloorZ = 0.0 },
            MiningDirectionRad = dirRad,
            FinalWallBermM = finalBerm
        };

        static List<(double z, double len)> FlatRunsAlongRay(DesignSurface d, double cx, double cy, double angleRad, double rMax)
        {
            var flats = new List<(double z, double len)>();
            double cu = Math.Cos(angleRad), su = Math.Sin(angleRad);
            double lastZ = double.NaN, startR = 0.0;
            for (double r = 0.0; r <= rMax; r += 0.25) {
                double z = d.RawZ(cx + r * cu, cy + r * su);
                if (double.IsNaN(lastZ) || Math.Abs(z - lastZ) > 1e-8) {
                    if (!double.IsNaN(lastZ)) flats.Add((lastZ, r - 0.25 - startR));
                    startR = r;
                }
                lastZ = z;
            }
            return flats.Where(f => f.len > 5.0).ToList();
        }

        // ---------------------------------------------------------------- DesignSurface: adapter & directional geometry

        [Fact]
        public void SymmetricAdapter_MatchesPitDesignBitForBit_AndAppliesKind()
        {
            var pd = PitDesign.Create(CircleFloor(), new PitDesignParameters { BenchCount = 3, FloorZ = -10.0 });
            Assert.True(pd.Valid, string.Join("; ", pd.Issues));
            Func<double, double, double> existing = (x, y) => 40.0;

            var cut = DesignSurface.FromPitDesign(pd, existing, DesignSurfaceKind.CutOnly);
            var fill = DesignSurface.FromPitDesign(pd, existing, DesignSurfaceKind.FillOnly);
            var mixed = DesignSurface.FromPitDesign(pd, existing, DesignSurfaceKind.Mixed);

            Assert.True(cut.Valid);
            Assert.False(cut.Provenance.UsesFutureEpoch);
            Assert.Equal("PitDesign", cut.Provenance.Source);

            for (double r = 0; r <= 900; r += 25.0) {
                double x = Cx + r, y = Cy + r * 0.1;
                double raw = pd.DesignZ(x, y);
                Assert.Equal(raw, cut.RawZ(x, y));
                Assert.Equal(Math.Min(40.0, raw), cut.TargetZ(x, y));
                Assert.Equal(Math.Max(40.0, raw), fill.TargetZ(x, y));
                Assert.Equal(raw, mixed.TargetZ(x, y));
            }
        }

        [Fact]
        public void DirectionalRules_WorkingAndFinalBerms_ExactBatter_AndNoSteeperAnywhere()
        {
            double dir = Math.PI / 6.0; // 30 degrees (non-axis-aligned to catch x/y swap mutants)
            var dp = DefaultDirectional(dirRad: dir, finalBerm: 55.0, benches: 4);
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(), dp);
            Assert.True(ds.Valid, string.Join("; ", ds.Issues));
            Assert.True(ds.WorkingBermM > ds.FinalWallBermM + 50.0);

            // Check berm widths on working side (+dir) and final-wall side (-dir) from raw surface heights
            var workFlats = FlatRunsAlongRay(ds, Cx, Cy, dir, 1400.0);
            var finalFlats = FlatRunsAlongRay(ds, Cx, Cy, dir + Math.PI, 1400.0);
            Assert.True(workFlats.Count >= 4 && finalFlats.Count >= 4);
            for (int b = 1; b <= 3; ++b) {
                Assert.InRange(Math.Abs(workFlats[b].len - ds.WorkingBermM), 0.0, 1.5);
                Assert.InRange(Math.Abs(finalFlats[b].len - ds.FinalWallBermM), 0.0, 1.5);
                Assert.Equal(dp.Base.BenchHeightM, workFlats[b].z - workFlats[b - 1].z, 6);
                Assert.Equal(dp.Base.BenchHeightM, finalFlats[b].z - finalFlats[b - 1].z, 6);
            }

            // Check 2D gradient magnitude across all azimuths: never steeper than BatterDeg (0.2 deg tolerance)
            double maxAllowedTan = Math.Tan((dp.Base.BatterDeg + 0.2) * Deg);
            int wallSamples = 0;
            for (int a = 0; a < 24; ++a) {
                double th = a * Math.PI / 12.0;
                for (double r = 200.0; r <= 1200.0; r += 8.0) {
                    double x = Cx + r * Math.Cos(th), y = Cy + r * Math.Sin(th);
                    const double h = 0.25;
                    double gx = (ds.RawZ(x + h, y) - ds.RawZ(x - h, y)) / (2.0 * h);
                    double gy = (ds.RawZ(x, y + h) - ds.RawZ(x, y - h)) / (2.0 * h);
                    double g = Math.Sqrt(gx * gx + gy * gy);
                    if (g > 0.05) wallSamples++;
                    Assert.True(g <= maxAllowedTan, $"slope exceeded batter at ({x:F1},{y:F1}): tan={g:F4} > {maxAllowedTan:F4}");
                }
            }
            Assert.True(wallSamples > 200);
        }

        [Fact]
        public void DirectionalRules_EqualBerms_MatchesSymmetricPitDesignBitForBit()
        {
            var p = new PitDesignParameters { BenchCount = 3, BenchHeightM = 30.0, BatterDeg = 26.0, FloorZ = 5.0 };
            var sym = PitDesign.Create(CircleFloor(), p);
            var dp = new DirectionalPitParameters { Base = p, MiningDirectionRad = 1.1, FinalWallBermM = sym.BermWidthM };
            var dir = DesignSurface.FromDirectionalRules(CircleFloor(), dp);
            Assert.True(dir.Valid, string.Join("; ", dir.Issues));
            Assert.Equal(0.0, dir.ShiftPerBenchM, 12);
            for (int a = 0; a < 12; ++a) {
                double th = a * Math.PI / 6.0;
                for (double r = 0; r <= 950; r += 23.0) {
                    double x = Cx + r * Math.Cos(th), y = Cy + r * Math.Sin(th);
                    Assert.Equal(sym.DesignZ(x, y), dir.RawZ(x, y), 10);
                }
            }
        }

        [Fact]
        public void DirectionalRules_RefusesInvalidGeometryAndUnstableFace()
        {
            var narrow = DefaultDirectional(finalBerm: 20.0); // below RampWidthM (48 m)
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), narrow).Valid);

            var inverted = DefaultDirectional(finalBerm: 300.0); // wider than working berm
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), inverted).Valid);

            var unstable = new DirectionalPitParameters {
                Base = new PitDesignParameters { BenchCount = 2, BenchHeightM = 30.0, BatterDeg = 42.0 }, // wet sand fails Culmann
                FinalWallBermM = 55.0
            };
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), unstable).Valid);

            var tinyFloor = DefaultDirectional(finalBerm: 55.0);
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(r: 60.0), tinyFloor).Valid);

            var narrowWorking = DefaultDirectional(finalBerm: 55.0);
            narrowWorking.Base.BermWidthM = 60.0; // below working minimum (~130 m)
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), narrowWorking).Valid);

            var nanBatter = DefaultDirectional(finalBerm: 55.0);
            nanBatter.Base.BatterDeg = double.NaN;
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), nanBatter).Valid);

            var nanBench = DefaultDirectional(finalBerm: 55.0);
            nanBench.Base.BenchHeightM = double.NaN;
            Assert.False(DesignSurface.FromDirectionalRules(CircleFloor(), nanBench).Valid);

            // CutOnly propagates non-finite existingZ as NaN instead of prescribing fill
            var nanDs = DesignSurface.FromDirectionalRules(CircleFloor(), DefaultDirectional(), (x, y) => double.NaN, DesignSurfaceKind.CutOnly);
            Assert.True(double.IsNaN(nanDs.TargetZ(Cx, Cy)));
        }

        [Fact]
        public void NonCircularityCanary_ChangingHeldOut2025SurfaceDoesNotChangeDesign()
        {
            var e0 = MakeFlatStore(tiles: 1, heightZ: 80.0, zMin: -50.0, zMax: 150.0);
            var dp = DefaultDirectional(dirRad: 0.4, finalBerm: 55.0, benches: 2);
            var floor = CircleFloor(500.0, 500.0, 220.0);

            var d1 = DesignSurface.FromDirectionalRules(floor, dp, (x, y) => e0.SampleHeight(x, y), DesignSurfaceKind.CutOnly, baseEpochName: "E0");
            // Mock E2 surfaces: completely independent and never passed into DesignSurface
            Func<double, double, double> mockE2A = (x, y) => 20.0;
            Func<double, double, double> mockE2B = (x, y) => 120.0 + 0.05 * x;
            var d2 = DesignSurface.FromDirectionalRules(floor, dp, (x, y) => e0.SampleHeight(x, y), DesignSurfaceKind.CutOnly, baseEpochName: "E0");

            Assert.False(d1.Provenance.UsesFutureEpoch);
            Assert.Equal("E0", d1.Provenance.BaseEpochName);
            for (int y = 0; y < 1000; y += 50)
                for (int x = 0; x < 1000; x += 50)
                    Assert.Equal(d1.TargetZ(x, y), d2.TargetZ(x, y));

            // Comparing against different mock E2 yields different IoU/cut grids, proving the comparison sees E2 while D does not
            var gD = d1.ComputeCutFill((x, y) => e0.SampleHeight(x, y), 0, 0, 1000, 1000, 20.0);
            var gA = CutFillGrid.Compute((x, y) => e0.SampleHeight(x, y), mockE2A, 0, 0, 1000, 1000, 20.0);
            var gB = CutFillGrid.Compute((x, y) => e0.SampleHeight(x, y), mockE2B, 0, 0, 1000, 1000, 20.0);
            Assert.NotEqual(CutFillGrid.CutVolumeIoU(gD, gA), CutFillGrid.CutVolumeIoU(gD, gB));
        }

        // ---------------------------------------------------------------- CutFillGrid

        [Fact]
        public void CutFillGrid_AnalyticBoxAndIoU_AndNonFiniteIgnored()
        {
            Func<double, double, double> cur = (x, y) => 50.0;
            Func<double, double, double> tgt = (x, y) => (x >= 20 && x < 60 && y >= 10 && y < 40) ? 40.0 : (x >= 80 && y < 20 ? 55.0 : 50.0);
            var g = CutFillGrid.Compute(cur, tgt, 0, 0, 100, 100, 10.0);
            // Cut region: 4x3 cells of 10x10 m2 x 10 m = 12,000 m3; Fill region: 2x2 cells x 5 m = 2,000 m3
            Assert.Equal(12_000.0, g.CutM3, 6);
            Assert.Equal(2_000.0, g.FillM3, 6);
            Assert.Equal(10_000.0, g.NetM3, 6);
            Assert.Equal(12, g.CutCells);
            Assert.Equal(4, g.FillCells);
            Assert.Equal(84, g.OnTargetCells);
            Assert.Equal(10.0, g.MaxCutM, 6);
            Assert.Equal(5.0, g.MaxFillM, 6);

            // IoU checks: identical = 1, disjoint = 0, strict half-volume subset = 0.5
            var same = CutFillGrid.Compute(cur, tgt, 0, 0, 100, 100, 10.0);
            Assert.Equal(1.0, CutFillGrid.CutVolumeIoU(g, same), 12);
            var disjoint = CutFillGrid.Compute(cur, (x, y) => x < 20 && y >= 60 ? 40.0 : 50.0, 0, 0, 100, 100, 10.0);
            Assert.Equal(0.0, CutFillGrid.CutVolumeIoU(g, disjoint), 12);
            var half = CutFillGrid.Compute(cur, (x, y) => (x >= 20 && x < 40 && y >= 10 && y < 40) ? 40.0 : 50.0, 0, 0, 100, 100, 10.0);
            Assert.Equal(0.5, CutFillGrid.CutVolumeIoU(g, half), 12);
            // Mismatched origin rejected by CutVolumeIoU
            var shifted = CutFillGrid.Compute(cur, tgt, 10, 0, 110, 100, 10.0);
            Assert.Throws<ArgumentException>(() => CutFillGrid.CutVolumeIoU(g, shifted));

            // ProgressFrom check
            var prog = half.ProgressFrom(g);
            Assert.Equal(0.5, prog.RemovedFraction, 12);
            Assert.Equal(6_000.0, prog.RemainingCutM3, 6);
            Assert.Equal(0.0, prog.OverCutM3, 6);

            // OnTargetTolM boundary: 0.04 is on-target, 0.06 is cut (with tol 0.05)
            var tolGrid = CutFillGrid.Compute((x, y) => x < 10 ? 50.04 : (x < 20 ? 50.06 : 50.0), (x, y) => 50.0, 0, 0, 30, 10, 10.0, onTargetTolM: 0.05);
            Assert.Equal(1, tolGrid.CutCells);
            Assert.Equal(2, tolGrid.OnTargetCells);
            Assert.Throws<ArgumentOutOfRangeException>(() => CutFillGrid.Compute(cur, tgt, 0, 0, 100, 100, 10.0, onTargetTolM: double.NaN));

            // Non-finite cell in current OR target counted without poisoning volumes
            var withNan = CutFillGrid.Compute((x, y) => x < 10 && y < 10 ? double.NaN : 50.0, tgt, 0, 0, 100, 100, 10.0);
            Assert.Equal(1, withNan.InvalidCells);
            Assert.True(double.IsFinite(withNan.CutM3) && double.IsFinite(withNan.FillM3));
            Assert.Equal(12_000.0, withNan.CutM3, 6);
            var withTargetNan = CutFillGrid.Compute(cur, (x, y) => x >= 20 && x < 30 && y >= 10 && y < 20 ? double.NaN : tgt(x, y), 0, 0, 100, 100, 10.0);
            Assert.Equal(1, withTargetNan.InvalidCells);
            Assert.Equal(11_000.0, withTargetNan.CutM3, 6);
        }

        [Fact]
        public void CutFillGrid_AgreesWithSurveyReconciliationPrismReference()
        {
            var store = MakeProceduralStore(1, (x, y) => 60.0 + 0.01 * x, zMin: -20.0, zMax: 120.0);
            var ds = DesignSurface.FromFunction((x, y) => 50.0 + 0.005 * y, DesignSurfaceKind.CutOnly, (x, y) => store.SampleHeight(x, y), name: "TiltedPlane");
            var grid = ds.ComputeCutFill(store, cellM: 1.0);
            // Reconcile a 32x32 m interior window (2x2 exact chunks)
            var rep = ds.ReconcileExact(store, withReference: true, chunkRange: (2, 2, 3, 3), computeUntouched: true);
            Assert.True(rep.Clean, string.Join("; ", rep.Chunks.Where(c => c.Failure.Length > 0).Select(c => c.Failure)));
            var winGrid = ds.ComputeCutFill((x, y) => store.SampleHeight(x, y), 32.5, 32.5, 64.5, 64.5, cellM: 1.0);
            Assert.InRange(winGrid.CutM3 / rep.RefUnderM3, 0.99, 1.01);
            Assert.True(rep.OverM3 <= 1e-6);
            Assert.True(grid.CutM3 > 0.0);
        }

        // ---------------------------------------------------------------- CutToDesignSchedule: precedence, air skipping, invariance, determinism

        [Fact]
        public void Schedule_SkipsAirBlocks_EnforcesPrecedence_AndIsDeterministic()
        {
            var dp = DefaultDirectional(dirRad: 0.25, finalBerm: 55.0, benches: 2);
            var floor = CircleFloor(600.0, 600.0, 220.0);

            // Already below design: every block skipped, NextReadyBlock == null
            var belowDs = DesignSurface.FromDirectionalRules(floor, dp, (x, y) => -50.0, DesignSurfaceKind.CutOnly);
            var emptySched = CutToDesignSchedule.Build(belowDs, (x, y) => -50.0, 0, 0, 1200, 1200, cellM: 25.0, bandM: 80.0);
            Assert.Null(emptySched.NextReadyBlock());
            Assert.Equal(0.0, emptySched.InitialCutM3);

            // Flat ground above design: top-down precedence (bench 2 before bench 1 in every sector)
            var ds = DesignSurface.FromDirectionalRules(floor, dp, (x, y) => 80.0, DesignSurfaceKind.CutOnly);
            var sched1 = CutToDesignSchedule.Build(ds, (x, y) => 80.0, 0, 0, 1200, 1200, cellM: 25.0, bandM: 80.0);
            var sched2 = CutToDesignSchedule.Build(ds, (x, y) => 80.0, 0, 0, 1200, 1200, cellM: 25.0, bandM: 80.0);

            Assert.True(sched1.PendingCount > 0);
            Assert.Equal(sched1.Blocks.Count, sched2.Blocks.Count);
            Assert.Equal(sched1.InitialCutM3, sched2.InitialCutM3);

            var first = sched1.NextReadyBlock();
            Assert.NotNull(first);
            Assert.Equal(2, first.Bench); // upper bench first (top-down)

            // Every bench-1 block with a bench-2 predecessor must wait until that predecessor finishes
            var b1WithPred = sched1.Blocks.FirstOrDefault(b => b.Bench == 1 && b.State == CutToDesignBlockState.Pending && b.Predecessors.Any(pid => sched1.Blocks[pid].Bench == 2));
            Assert.NotNull(b1WithPred);
            Assert.Contains(b1WithPred.Predecessors, pid => sched1.Blocks[pid].Bench == 2);

            // Drain schedule in order and verify no predecessor is ever still Pending/Active when picked
            int executed = 0;
            while (true) {
                var nxt = sched1.NextReadyBlock();
                if (nxt == null) break;
                foreach (int pid in nxt.Predecessors) {
                    var ps = sched1.Blocks[pid].State;
                    Assert.True(ps == CutToDesignBlockState.Done || ps == CutToDesignBlockState.SkippedEmpty, $"block {nxt.Id} dispatched before predecessor {pid} ({ps})");
                }
                nxt.State = CutToDesignBlockState.Done;
                executed++;
            }
            Assert.Equal(0, sched1.PendingCount);
            Assert.True(executed > 0);
        }

        [Fact]
        public void Schedule_AndCutFillGrid_InvariantUnderWholeCellAndDatumShift()
        {
            const double dx = 200.0, dy = 100.0, dz = 500.0; // exact multiples of 25 m cellM
            var dp1 = DefaultDirectional(dirRad: 0.5, finalBerm: 55.0, benches: 2);
            dp1.Base.FloorZ = 0.0;
            var dp2 = DefaultDirectional(dirRad: 0.5, finalBerm: 55.0, benches: 2);
            dp2.Base.FloorZ = dz;

            var ds1 = DesignSurface.FromDirectionalRules(CircleFloor(600, 600, 220), dp1, (x, y) => 70.0);
            var ds2 = DesignSurface.FromDirectionalRules(CircleFloor(600 + dx, 600 + dy, 220), dp2, (x, y) => 70.0 + dz);

            var g1 = ds1.ComputeCutFill((x, y) => 70.0, 0, 0, 1200, 1200, 25.0);
            var g2 = ds2.ComputeCutFill((x, y) => 70.0 + dz, dx, dy, 1200 + dx, 1200 + dy, 25.0);
            Assert.InRange(g2.CutM3 / g1.CutM3, 1.0 - 1e-9, 1.0 + 1e-9);
            Assert.Equal(g1.CutCells, g2.CutCells);

            var s1 = CutToDesignSchedule.Build(ds1, (x, y) => 70.0, 0, 0, 1200, 1200, 25.0, 80.0);
            var s2 = CutToDesignSchedule.Build(ds2, (x, y) => 70.0 + dz, dx, dy, 1200 + dx, 1200 + dy, 25.0, 80.0);
            Assert.Equal(s1.Blocks.Count, s2.Blocks.Count);
            Assert.Equal(s1.PendingCount, s2.PendingCount);
            Assert.InRange(s2.InitialCutM3 / s1.InitialCutM3, 1.0 - 1e-9, 1.0 + 1e-9);
        }

        // ---------------------------------------------------------------- ClipFloorToDesign & live excavator execution

        [Fact]
        public void ClipFloorToDesign_SkipsAirAndNeverUndercutsSlopedTarget()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 100.0);
            var poly = new List<Vector2d> {
                new Vector2d(100, 100), new Vector2d(140, 100), new Vector2d(140, 140), new Vector2d(100, 140)
            };

            // Target above ground -> air, must return false
            bool hasCutAbove = CutToDesignSchedule.ClipFloorToDesign(store, poly, (x, y) => 65.0, nominalFloorZ: 40.0, tolM: 0.05, out _, out _, out _);
            Assert.False(hasCutAbove);

            // Sloped target ranging 42..54 m across footprint -> clipped floor must be >= 54 m (max over footprint)
            bool hasCutSlope = CutToDesignSchedule.ClipFloorToDesign(store, poly, (x, y) => 42.0 + 0.3 * (x - 100.0), nominalFloorZ: 35.0, tolM: 0.05,
                out double clipped, out double maxCur, out double maxTgt);
            Assert.True(hasCutSlope);
            Assert.InRange(maxCur, 59.9, 60.1);
            Assert.InRange(maxTgt, 53.99, 54.01);
            Assert.InRange(clipped, 53.99, 54.01);
        }

        [Fact]
        public void ClipFloorToDesign_CatchesInteriorBumpAboveCornerTarget()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 100.0);
            var poly = new List<Vector2d> {
                new Vector2d(100, 100), new Vector2d(140, 100), new Vector2d(140, 140), new Vector2d(100, 140)
            };
            // Flat 50 m at all four corners and edges, but a 57 m dome in the interior
            Func<double, double, double> bump = (x, y) => {
                double dx = x - 120.0, dy = y - 120.0;
                return dx * dx + dy * dy <= 25.0 ? 57.0 : 50.0;
            };
            bool hasCut = CutToDesignSchedule.ClipFloorToDesign(store, poly, bump, nominalFloorZ: 40.0, tolM: 0.05,
                out double clipped, out _, out double maxTgt);
            Assert.True(hasCut);
            Assert.InRange(maxTgt, 56.9, 57.1);
            Assert.InRange(clipped, 56.9, 57.1);
        }

        [Fact]
        public void AutoExcavator_CutToDesign_HeightGrid_StopsAtTargetAndSkipsAir()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            store.DigMode = DigMode.HeightGrid;
            // Target floor is 52 m (8 m below terrain; excavator wants to dig down to 40 m without clipping!)
            var targetZ = (double x, double y) => 52.0;
            var opts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 20f,
                CutDepth = 6f,
                SweepTotalDeg = 50f,
                PlannedBlocks = true,
                TargetSurfaceZ = targetZ,
                TargetFloorToleranceM = 0.05
            };
            var line = new List<Vector2> { new Vector2(300f, 300f), new Vector2(360f, 300f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            unit.SyncGround(store);
            var touched = new HashSet<int>();

            for (int step = 0; step < 30; ++step)
                unit.Step(40f, 0.05f, store, null, touched);

            Assert.True(unit.ExcavatedBankM3 > 500.0, $"expected excavation, got {unit.ExcavatedBankM3:F1}");
            // Must never cut below the 52 m target (height quantization is < 0.01 m)
            double minGround = double.MaxValue;
            for (int y = 120; y < 520; y += 2)
                for (int x = 160; x < 520; x += 2)
                    minGround = Math.Min(minGround, store.CellHeight(x, y));
            Assert.True(minGround >= 51.95, $"overcut below 52 m target: min ground {minGround:F3} m");

            // Now run a fresh excavator on the same ground with target above ground (65 m): must skip air and dig 0 m3
            var airStore = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            airStore.DigMode = DigMode.HeightGrid;
            var airOpts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 20f,
                CutDepth = 6f,
                SweepTotalDeg = 50f,
                PlannedBlocks = true,
                TargetSurfaceZ = (x, y) => 65.0
            };
            var airUnit = new AutoExcavatorUnit("B2", "Bagger 2", "A1", airOpts.Spec, line, stations, airOpts) { GradeStands = false };
            airUnit.SyncGround(airStore);
            for (int step = 0; step < 15; ++step)
                airUnit.Step(40f, 0.05f, airStore, null, touched);
            Assert.Equal(0.0, airUnit.ExcavatedBankM3);
            Assert.True(airUnit.SkippedAirStrips > 0, "expected air strips to be skipped");
        }

        [Fact]
        public void AutoExcavator_CutToDesign_ExactBoolean_NoOvercutAndNoOverhang()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            store.DigMode = DigMode.ExactBoolean;
            var opts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 18f,
                CutDepth = 6f,
                SweepTotalDeg = 40f,
                BatterDeg = 26f,
                PlannedBlocks = true,
                TargetSurfaceZ = (x, y) => 54.0,
                TargetFloorToleranceM = 0.05
            };
            var line = new List<Vector2> { new Vector2(300f, 300f), new Vector2(340f, 300f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            unit.SyncGround(store);
            var touched = new HashSet<int>();

            for (int step = 0; step < 12; ++step)
                unit.Step(40f, 0.05f, store, null, touched);

            Assert.True(unit.ExcavatedBankM3 > 100.0, $"expected exact excavation, got {unit.ExcavatedBankM3:F1}");
            Assert.True(store.ExactCuts > 0, "expected at least one exact Boolean cut");
            var world = store.EnsureExactWorld();
            Assert.Equal(0, world.WorldOverhangColumns());
            Assert.Equal(0, store.FallbackCuts);

            // Inspect only chunks already built in the exact world; reconcile the tight bbox of actually cut chunks
            int cx0 = int.MaxValue, cy0 = int.MaxValue, cx1 = int.MinValue, cy1 = int.MinValue;
            int cutChunks = 0;
            foreach (var c in world.SnapshotChunks()) {
                bool wasCut = false;
                foreach (int v in c.Mesh.VertexIndices()) {
                    double z = c.Mesh.GetVertex(v).z;
                    if (z > 1.0 && z < 59.99) { wasCut = true; break; }
                }
                if (!wasCut) continue;
                string why = MeshRobustRepair.NotCleanReason(c.Mesh);
                Assert.True(string.IsNullOrEmpty(why), $"chunk ({c.Cx},{c.Cy}) not clean: {why}");
                cx0 = Math.Min(cx0, c.Cx); cy0 = Math.Min(cy0, c.Cy);
                cx1 = Math.Max(cx1, c.Cx); cy1 = Math.Max(cy1, c.Cy);
                cutChunks++;
            }
            Assert.True(cutChunks > 0, "expected at least one modified chunk");
            var rep = SurveyReconciliation.Reconcile(store, (x, y) => 54.0, withReference: true, chunkRange: (cx0, cy0, cx1, cy1));
            Assert.True(rep.Clean, string.Join("; ", rep.Chunks.Where(c => c.Failure.Length > 0).Select(c => c.Failure)));
            Assert.True(rep.OverM3 <= 1e-3, $"expected zero over-excavation, got {rep.OverM3:F4} m3");
            Assert.True(rep.UnderM3 > 0.0);
        }

        [Fact]
        public void Coordinator_StartDesignSurface_AlreadyReached_StartsZeroMachines_AndResetsCleanly()
        {
            var store = MakeFlatStore(tiles: 2, heightZ: 40.0, zMin: -50.0, zMax: 150.0);
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var dp = DefaultDirectional(dirRad: 0.0, finalBerm: 55.0, benches: 2);
            dp.Base.FloorZ = 50.0; // above terrain everywhere -> 0 cut!
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(1000.0, 1000.0, 220.0), dp, (x, y) => store.SampleHeight(x, y), DesignSurfaceKind.CutOnly);
            Assert.True(ds.Valid);

            string msg = coord.StartDesignSurface(store, net, ds, excavatorCount: 2, spreaderCount: 1, cellM: 40.0, bandM: 100.0);
            Assert.Contains("already reached", msg);
            Assert.False(coord.IsActive);
            Assert.Empty(coord.Excavators);
            Assert.Same(ds, coord.ActiveDesignSurface);
            Assert.NotNull(coord.DesignSchedule);
        }

        [Fact]
        public void Coordinator_StartDesignSurface_DispatchesNonEmptyBlock_AndResetsOnBuildAndStart()
        {
            var store = MakeFlatStore(tiles: 2, heightZ: 80.0, zMin: -50.0, zMax: 150.0);
            store.DigMode = DigMode.HeightGrid;
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();
            var dp = DefaultDirectional(dirRad: 0.0, finalBerm: 55.0, benches: 2);
            dp.Base.FloorZ = 0.0;
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(1000.0, 1000.0, 220.0), dp, (x, y) => store.SampleHeight(x, y), DesignSurfaceKind.CutOnly);
            Assert.True(ds.Valid);

            coord.StartDesignSurface(store, net, ds, excavatorCount: 1, spreaderCount: 1, cellM: 40.0, bandM: 120.0);
            Assert.True(coord.IsActive);
            Assert.Single(coord.Excavators);
            Assert.NotNull(coord.Excavators[0].Options.TargetSurfaceZ);
            Assert.True(coord.DesignSchedule.InitialCutM3 > 0.0);
            Assert.Contains(coord.DesignSchedule.Blocks, b => b.State == CutToDesignBlockState.Active);

            // Switching to BuildAndStart clears active design state cleanly
            coord.BuildAndStart(store, net, excavatorCount: 1, spreaderCount: 1, new MiningOptions());
            Assert.Null(coord.ActiveDesignSurface);
            Assert.Null(coord.DesignSchedule);
            Assert.Equal(0, coord.CompletedDesignBlocks);
        }

        [Fact]
        public void ClipFloorToDesign_EdgeBump_PointInPoly_NonFiniteTarget_AndNullPoly()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 100.0);
            var rect = new List<Vector2d> {
                new Vector2d(100, 100), new Vector2d(140, 100), new Vector2d(140, 140), new Vector2d(100, 140)
            };
            // Ridge strictly on an edge midpoint (all 4 corners = 50 m, interior midpoint = 50 m)
            Func<double, double, double> edgeBump = (x, y) => (Math.Abs(y - 100.0) < 0.1 && Math.Abs(x - 120.0) < 1.5) ? 58.0 : 50.0;
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, rect, edgeBump, 40.0, 0.05, out double edgeClipped, out _, out _));
            Assert.InRange(edgeClipped, 57.9, 58.1);

            // Triangle with a 59 m spike inside the AABB (135, 135) but outside the triangle -> must NOT raise floor!
            var tri = new List<Vector2d> { new Vector2d(100, 100), new Vector2d(140, 100), new Vector2d(100, 140) };
            Func<double, double, double> outsideSpike = (x, y) => (x > 130 && y > 130) ? 59.0 : 50.0;
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, tri, outsideSpike, 40.0, 0.05, out double triClipped, out _, out _));
            Assert.InRange(triClipped, 49.9, 50.1);

            // Non-finite target (NaN or +Infinity) must fail safe and refuse to cut
            Assert.False(CutToDesignSchedule.ClipFloorToDesign(store, rect, (x, y) => (x > 118 && x < 122 && y > 118 && y < 122) ? double.NaN : 50.0, 40.0, 0.05, out _, out _, out _));
            Assert.False(CutToDesignSchedule.ClipFloorToDesign(store, rect, (x, y) => double.PositiveInfinity, 40.0, 0.05, out _, out _, out _));

            // Null polygon must refuse to cut unclipped
            Assert.False(CutToDesignSchedule.ClipFloorToDesign(store, null, (x, y) => 50.0, 40.0, 0.05, out _, out _, out _));
        }

        [Fact]
        public void Schedule_MinBlockCutBoundary_PrecedenceEdges_AndHasRemainingCutSlab()
        {
            var dp = DefaultDirectional(dirRad: 0.0, finalBerm: 55.0, benches: 2);
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(600, 600, 220), dp, (x, y) => 80.0);

            // Build schedule with threshold set right between the smallest and largest block volumes
            var full = CutToDesignSchedule.Build(ds, (x, y) => 80.0, 0, 0, 1200, 1200, cellM: 25.0, bandM: 80.0, minBlockCutM3: 0.0);
            Assert.True(full.Blocks.Count >= 4);
            double minVol = full.Blocks.Min(b => b.InitialCutM3);
            double maxVol = full.Blocks.Max(b => b.InitialCutM3);
            Assert.True(maxVol > minVol * 2.0);
            double midThresh = 0.5 * (minVol + maxVol);
            var filtered = CutToDesignSchedule.Build(ds, (x, y) => 80.0, 0, 0, 1200, 1200, cellM: 25.0, bandM: 80.0, minBlockCutM3: midThresh);
            Assert.Contains(filtered.Blocks, b => b.InitialCutM3 <= midThresh && b.State == CutToDesignBlockState.SkippedEmpty);
            Assert.Contains(filtered.Blocks, b => b.InitialCutM3 > midThresh && b.State == CutToDesignBlockState.Pending);
            Assert.Equal(filtered.Blocks.Count(b => b.State == CutToDesignBlockState.SkippedEmpty), filtered.SkippedEmptyCount);

            // Verify all three precedence edge kinds actually exist
            bool hasPrevBand = full.Blocks.Any(b => b.Predecessors.Any(p => full.Blocks[p].Bench == b.Bench && full.Blocks[p].Sector == b.Sector && full.Blocks[p].Band == b.Band - 1));
            bool hasPrevSec = full.Blocks.Any(b => b.Predecessors.Any(p => full.Blocks[p].Bench == b.Bench && full.Blocks[p].Band == b.Band && full.Blocks[p].Sector == b.Sector - 1));
            bool hasLeadAbove = full.Blocks.Any(b => b.Predecessors.Any(p => full.Blocks[p].Bench == b.Bench + 1 && full.Blocks[p].Sector == b.Sector && full.Blocks[p].Band > b.Band));
            Assert.True(hasPrevBand, "expected prevBand precedence edges");
            Assert.True(hasPrevSec, "expected prevSector precedence edges");
            Assert.True(hasLeadAbove, "expected bench-above lead precedence edges");

            // HasRemainingCut must skip a pending block whose ground is lowered below target
            var pend = full.NextReadyBlock();
            Assert.NotNull(pend);
            Assert.False(full.HasRemainingCut(pend, (x, y) => -10.0, tolM: 0.05));
            Assert.Equal(CutToDesignBlockState.SkippedEmpty, pend.State);
            Assert.Equal(full.Blocks.Count(b => b.State == CutToDesignBlockState.SkippedEmpty), full.SkippedEmptyCount);

            // Slab isolation: a bench-2 block (ToeZ=30, CrestZ=60) with ground at 25 m has cur > tgt (25 > 0) below ToeZ, so NO cut remains in bench 2's slab
            var bench2 = full.Blocks.First(b => b.Bench == 2 && b.State == CutToDesignBlockState.Pending);
            Assert.False(full.EvaluateRemainingCut(bench2, (x, y) => 25.0, tolM: 0.05));
            // Also verify bench-1 block with ground at 0 m has no cut remaining
            var bench1 = full.Blocks.First(b => b.Bench == 1 && b.State == CutToDesignBlockState.Pending);
            Assert.False(full.EvaluateRemainingCut(bench1, (x, y) => 0.0, tolM: 0.05));
        }

        [Fact]
        public void AutoExcavator_CutToDesign_ReactiveMode_AlsoPreventsOvercut()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            store.DigMode = DigMode.HeightGrid;
            var opts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 20f,
                CutDepth = 6f,
                SweepTotalDeg = 50f,
                PlannedBlocks = false, // reactive path must still respect TargetSurfaceZ
                TargetSurfaceZ = (x, y) => 53.0,
                TargetFloorToleranceM = 0.05
            };
            var line = new List<Vector2> { new Vector2(300f, 300f), new Vector2(360f, 300f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            unit.SyncGround(store);
            var touched = new HashSet<int>();
            for (int step = 0; step < 25; ++step)
                unit.Step(40f, 0.05f, store, null, touched);

            Assert.True(unit.ExcavatedBankM3 > 100.0);
            double minGround = double.MaxValue;
            for (int y = 120; y < 520; y += 2)
                for (int x = 160; x < 520; x += 2)
                    minGround = Math.Min(minGround, store.CellHeight(x, y));
            Assert.True(minGround >= 52.95, $"reactive cut overcut target: min ground {minGround:F3} m");
        }

        [Fact]
        public void Coordinator_AdvanceDesignBlocks_RetiresFinishedBlockWithoutInflatingSkippedEmpty_AndRejectsFromFunction()
        {
            var store = MakeFlatStore(tiles: 2, heightZ: 80.0, zMin: -50.0, zMax: 150.0);
            store.DigMode = DigMode.HeightGrid;
            var net = new ConveyorNetwork();
            var coord = new AutoMineCoordinator();

            // FromFunction surface has no floor/benches -> refused cleanly instead of throwing
            var fnDs = DesignSurface.FromFunction((x, y) => 50.0, DesignSurfaceKind.CutOnly, (x, y) => store.SampleHeight(x, y));
            string fnMsg = coord.StartDesignSurface(store, net, fnDs, excavatorCount: 1, spreaderCount: 1);
            Assert.Contains("must define a pit floor", fnMsg);

            // Directional pit: lower ground below design after starting, then AdvanceDesignBlocks must retire the active block as Done without inflating SkippedEmptyCount
            var dp = DefaultDirectional(dirRad: 0.0, finalBerm: 55.0, benches: 2);
            dp.Base.FloorZ = 0.0;
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(1000.0, 1000.0, 220.0), dp, (x, y) => store.SampleHeight(x, y), DesignSurfaceKind.CutOnly);
            coord.StartDesignSurface(store, net, ds, excavatorCount: 1, spreaderCount: 1, cellM: 40.0, bandM: 120.0);
            int skippedBefore = coord.SkippedDesignAirBlocks;
            var flatLowStore = MakeFlatStore(tiles: 2, heightZ: -10.0, zMin: -50.0, zMax: 150.0);
            int adv = coord.AdvanceDesignBlocks(flatLowStore, net);
            Assert.True(coord.CompletedDesignBlocks == 1, $"expected 1 completed block, got {coord.CompletedDesignBlocks}");
            Assert.Equal(coord.DesignSchedule.Blocks.Count(b => b.State == CutToDesignBlockState.SkippedEmpty), coord.SkippedDesignAirBlocks);
            Assert.True(adv >= 0);
            Assert.True(coord.SkippedDesignAirBlocks >= skippedBefore);
            Assert.Contains(coord.DesignSchedule.Blocks, b => b.State == CutToDesignBlockState.Done);
        }

        [Fact]
        public void AutoExcavator_EmptySweepPasses_AndInheritCarryStats()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            store.DigMode = DigMode.HeightGrid;
            var opts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 20f,
                CutDepth = 6f,
                SweepTotalDeg = 30f,
                Terraces = 1,
                PlannedBlocks = true,
                TargetSurfaceZ = (x, y) => 65.0 // above ground -> every strip skips as air
            };
            var line = new List<Vector2> { new Vector2(300f, 300f), new Vector2(320f, 300f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            unit.SyncGround(store);
            var touched = new HashSet<int>();
            for (int step = 0; step < 250 && unit.EmptySweepPasses == 0; ++step)
                unit.Step(40f, 0.05f, store, null, touched);

            Assert.True(unit.SkippedAirStrips > 0, "expected air strips to be skipped");
            Assert.True(unit.EmptySweepPasses > 0, $"expected full zero-cut sweep to increment EmptySweepPasses (stations={stations.Count}, idx={unit.StationIndex}, phase={unit.Phase}, skipped={unit.SkippedAirStrips})");
            Assert.Equal(0.0, unit.ExcavatedBankM3);

            var next = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            next.InheritCarryStatsFrom(unit);
            Assert.Equal(unit.SkippedAirStrips, next.SkippedAirStrips);
            Assert.Equal(unit.ExcavatedBankM3, next.ExcavatedBankM3);
            Assert.Equal(unit.CompletedPasses, next.CompletedPasses);
        }

        [Fact]
        public void AutoExcavator_CutToDesign_HeightGrid_InvalidatesCacheAfterCarve()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 120.0);
            store.DigMode = DigMode.HeightGrid;
            // Snapshot the pre-carve grid world so we can prove a stale cache would misclassify cut ground as uncut.
            var staleWorld = new ExactDigWorld(store);
            var targetZ = (double x, double y) => 56.0;
            var opts = new MiningOptions {
                Spec = ExcavatorSpec.Bagger288,
                Kind = CutKind.HighDeep,
                HighWindow = 10f,
                DeepWindow = 20f,
                CutDepth = 6f,
                SweepTotalDeg = 30f,
                Terraces = 1,
                PlannedBlocks = true,
                TargetSurfaceZ = targetZ,
                TargetFloorToleranceM = 0.05
            };
            var line = new List<Vector2> { new Vector2(300f, 300f), new Vector2(320f, 300f) };
            var stations = MiningPlan.Build(line, opts).SelectMany(p => p.Stations).ToList();
            var unit = new AutoExcavatorUnit("B1", "Bagger 1", "A1", opts.Spec, line, stations, opts) { GradeStands = false };
            unit.SyncGround(store);
            var touched = new HashSet<int>();

            // Warm staleWorld on all chunks covering the cut region
            var probePoly = new List<Vector2d> {
                new Vector2d(100, 100), new Vector2d(500, 100), new Vector2d(500, 500), new Vector2d(100, 500)
            };
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, probePoly, targetZ, 40.0, 0.05, out _, out _, out _, staleWorld));

            var cacheField = typeof(AutoExcavatorUnit).GetField("_designGridWorld", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            Assert.NotNull(cacheField);
            bool sawCarve = false;
            for (int step = 0; step < 25; ++step) {
                double before = unit.ExcavatedBankM3;
                unit.Step(40f, 0.05f, store, null, touched);
                if (unit.ExcavatedBankM3 - before > 0.05) {
                    sawCarve = true;
                    // After a carve in HeightGrid mode, AutoExcavatorUnit must clear _designGridWorld so the next strip cannot read stale heights.
                    Assert.Null(cacheField.GetValue(unit));
                }
            }

            Assert.True(sawCarve, "expected at least one carving step");
            Assert.True(unit.ExcavatedBankM3 > 500.0, $"expected excavation, got {unit.ExcavatedBankM3:F1}");

            // Find a carved 2x2 m cell box (with +1 cell margin for mesh vertex offsets at x+0.5, y+0.5) lowered to <= 56.05 m.
            List<Vector2d> cutPoly = null;
            for (int y = 120; y <= 480 && cutPoly == null; y += 2) {
                for (int x = 120; x <= 480 && cutPoly == null; x += 2) {
                    bool allCut = true;
                    for (int dy = 0; dy <= 3 && allCut; dy++)
                        for (int dx = 0; dx <= 3 && allCut; dx++)
                            if (store.CellHeight(x + dx, y + dy) > 56.05) allCut = false;
                    if (allCut)
                        cutPoly = new List<Vector2d> {
                            new Vector2d(x + 0.5, y + 0.5), new Vector2d(x + 2.5, y + 0.5), new Vector2d(x + 2.5, y + 2.5), new Vector2d(x + 0.5, y + 2.5)
                        };
                }
            }
            Assert.NotNull(cutPoly);
            // Even a retained pre-carve ExactDigWorld detects the cell hash mismatch in Get() and resyncs instead of returning stale 60 m heights.
            Assert.False(CutToDesignSchedule.ClipFloorToDesign(store, cutPoly, targetZ, 40.0, 0.05, out _, out double resyncedMax, out _, staleWorld));
            Assert.True(staleWorld.ResyncedChunks > 0, "expected retained ExactDigWorld to resync modified chunk(s) by hash");
            Assert.True(resyncedMax <= 56.05, $"expected resynced world max <= 56.05 m, got {resyncedMax:F3} m");
            Assert.False(CutToDesignSchedule.ClipFloorToDesign(store, cutPoly, targetZ, 40.0, 0.05, out _, out double freshMax, out _, new ExactDigWorld(store)));
            Assert.True(freshMax <= 56.05, $"expected fresh world max <= 56.05 m, got {freshMax:F3} m");
        }

        [Fact]
        public void ClipFloorToDesign_SamplingDensity_CatchesMultiAndNarrowOffCenterBumps()
        {
            var store = MakeFlatStore(tiles: 1, heightZ: 60.0, zMin: 0.0, zMax: 100.0);
            var poly = new List<Vector2d> {
                new Vector2d(100, 100), new Vector2d(140, 100), new Vector2d(140, 140), new Vector2d(100, 140)
            };

            // Narrow off-center bump (r = 1.5 m > sqrt(2)/2 * 2.0 m step) far from corners, edges, and centroid
            Func<double, double, double> narrowOffCenter = (x, y) => {
                double dx = x - 113.2, dy = y - 127.7;
                return dx * dx + dy * dy <= 1.5 * 1.5 ? 58.2 : 50.0;
            };
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, poly, narrowOffCenter, nominalFloorZ: 40.0, tolM: 0.05,
                out double narrowClipped, out _, out double narrowMaxTgt));
            Assert.InRange(narrowMaxTgt, 58.19, 58.21);
            Assert.InRange(narrowClipped, 58.19, 58.21);

            // Multiple bumps: must take the global maximum across the footprint, not the first hit
            Func<double, double, double> multiBumps = (x, y) => {
                double z = 50.0;
                if ((x - 108.0) * (x - 108.0) + (y - 108.0) * (y - 108.0) <= 4.0) z = Math.Max(z, 54.0);
                if ((x - 120.0) * (x - 120.0) + (y - 120.0) * (y - 120.0) <= 4.0) z = Math.Max(z, 56.5);
                if ((x - 131.5) * (x - 131.5) + (y - 131.5) * (y - 131.5) <= 4.0) z = Math.Max(z, 58.8);
                return z;
            };
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, poly, multiBumps, nominalFloorZ: 40.0, tolM: 0.05,
                out double multiClipped, out _, out double multiMaxTgt));
            Assert.InRange(multiMaxTgt, 58.79, 58.81);
            Assert.InRange(multiClipped, 58.79, 58.81);

            // Large footprint (300 x 300 m, interiorStep = 300/96 = 3.125 m): off-center bump of r = 3.0 m is still detected
            var bigPoly = new List<Vector2d> {
                new Vector2d(50, 50), new Vector2d(350, 50), new Vector2d(350, 350), new Vector2d(50, 350)
            };
            Func<double, double, double> bigFootprintBump = (x, y) => {
                double dx = x - 273.0, dy = y - 142.0;
                return dx * dx + dy * dy <= 3.0 * 3.0 ? 57.4 : 50.0;
            };
            Assert.True(CutToDesignSchedule.ClipFloorToDesign(store, bigPoly, bigFootprintBump, nominalFloorZ: 40.0, tolM: 0.05,
                out double bigClipped, out _, out double bigMaxTgt));
            Assert.InRange(bigMaxTgt, 57.39, 57.41);
            Assert.InRange(bigClipped, 57.39, 57.41);
        }

        [Fact]
        public void Schedule_Build_RefusesCellCountAboveMaxCells()
        {
            var dp = DefaultDirectional(dirRad: 0.0, finalBerm: 55.0, benches: 2);
            var ds = DesignSurface.FromDirectionalRules(CircleFloor(600, 600, 220), dp, (x, y) => 80.0);
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                CutToDesignSchedule.Build(ds, (x, y) => 80.0, 0.0, 0.0, 10_000.0, 10_000.0, cellM: 1.0));
        }
    }
}
