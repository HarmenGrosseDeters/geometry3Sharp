using System;
using System.Collections.Generic;
using g3;
using LigniteDesktop;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MassHaulBalanceTests
    {
        /// <summary>
        /// Independent brute-force transportation oracle for small problems with unit-integer capacities:
        /// enumerates all feasible non-negative integer flow assignments matching every cut/fill balance.
        /// </summary>
        static double BruteForceMinCost(double[] cuts, double[] fills, double[,] cost)
        {
            int nc = cuts.Length, nf = fills.Length;
            int totalTarget = (int)Math.Min(Sum(cuts), Sum(fills));
            double best = double.PositiveInfinity;
            var remC = new int[nc];
            var remF = new int[nf];
            for (int i = 0; i < nc; ++i) remC[i] = (int)cuts[i];
            for (int j = 0; j < nf; ++j) remF[j] = (int)fills[j];

            void Dfs(int idx, int pushed, double accCost)
            {
                if (accCost >= best) return;
                if (pushed == totalTarget) { best = accCost; return; }
                if (idx == nc * nf) return;
                int i = idx / nf, j = idx % nf;
                int maxSend = Math.Min(Math.Min(remC[i], remF[j]), totalTarget - pushed);
                for (int f = maxSend; f >= 0; --f) {
                    remC[i] -= f; remF[j] -= f;
                    Dfs(idx + 1, pushed + f, accCost + f * cost[i, j]);
                    remC[i] += f; remF[j] += f;
                }
            }
            Dfs(0, 0, 0.0);
            return best;
        }

        static double Sum(double[] a) { double s = 0.0; foreach (double v in a) s += v; return s; }

        [Fact]
        public void MatchesBruteForceOracle_OnBalancedAndUnbalancedProblems()
        {
            // 3 cuts, 3 fills (small integer capacities so brute force enumerates the exact global optimum)
            var cases = new[] {
                (cuts: new[] { 3.0, 2.0, 2.0 }, fills: new[] { 2.0, 3.0, 2.0 }, bulk: 1.0), // balanced 7 == 7
                (cuts: new[] { 4.0, 3.0, 1.0 }, fills: new[] { 2.0, 2.0, 1.0 }, bulk: 1.0), // surplus cut (spoil = 3)
                (cuts: new[] { 2.0, 1.0, 1.0 }, fills: new[] { 3.0, 2.0, 2.0 }, bulk: 1.0), // deficit cut (borrow = 3)
            };
            double[,] cost = {
                { 1.0, 4.0, 9.0 },
                { 5.0, 2.0, 3.0 },
                { 8.0, 6.0, 1.5 }
            };

            foreach (var (cuts, fills, bulk) in cases) {
                var zones = new List<EarthworkZone>();
                for (int i = 0; i < cuts.Length; ++i)
                    zones.Add(new EarthworkZone { Name = $"C{i}", X = i, Y = 0, CutBankM3 = cuts[i], StationM = i * 100.0 });
                for (int j = 0; j < fills.Length; ++j)
                    zones.Add(new EarthworkZone { Name = $"F{j}", X = j, Y = 10, FillM3 = fills[j], StationM = (j + 3) * 100.0 });

                double expected = BruteForceMinCost(cuts, fills, cost);
                var res = MassHaulBalance.Solve(zones, bulk, (a, b) => cost[int.Parse(a.Name[1..]), int.Parse(b.Name[1..])]);

                Assert.Equal(expected, res.TotalHaulWork, 8);
                Assert.Equal(res.TotalEffectiveCutM3, res.AllocatedM3 + res.SpoilM3, 9);
                Assert.Equal(res.TotalFillM3, res.AllocatedM3 + res.BorrowM3, 9);
                Assert.True(res.AugmentationCount >= 1);
            }
        }

        [Fact]
        public void BrucknerCurve_BulkingFactor_Determinism_AndHardAugmentationCap()
        {
            var zones = new[] {
                new EarthworkZone { Name = "Z0", X = 0, Y = 0, CutBankM3 = 100, StationM = 0 },
                new EarthworkZone { Name = "Z1", X = 100, Y = 0, FillM3 = 120, StationM = 100 },
                new EarthworkZone { Name = "Z2", X = 200, Y = 0, CutBankM3 = 50, StationM = 200 },
                new EarthworkZone { Name = "Z3", X = 300, Y = 0, FillM3 = 60, StationM = 300 }
            };

            var r1 = MassHaulBalance.Solve(zones, bulkingFactor: 1.2); // effective cut = 120 + 60 = 180 == fill 180!
            var r2 = MassHaulBalance.Solve(zones, bulkingFactor: 1.2);
            Assert.Equal(r1.TotalHaulWork, r2.TotalHaulWork, 12);
            Assert.Equal(r1.Flows.Count, r2.Flows.Count);
            Assert.Equal(180.0, r1.AllocatedM3, 9);
            Assert.Equal(0.0, r1.SpoilM3, 9);
            Assert.Equal(0.0, r1.BorrowM3, 9);
            Assert.Equal(0.0, r1.BrucknerCurve[r1.BrucknerCurve.Count - 1].CumulativeM3, 9);
            Assert.NotEmpty(r1.BalanceStationsM);

            // Hard augmentation cap triggers loudly when problem requires >= 2 augmenting paths
            Assert.Throws<InvalidOperationException>(() =>
                MassHaulBalance.Solve(zones, bulkingFactor: 1.2, maxAugmentations: 1));
        }

        [Fact]
        public void FromCutFillGrid_SimilarityAll2D_AndGuards()
        {
            // Cut on west (x < 200), fill on east (x >= 200), equal area & depth -> exact balance
            Func<double, double, double> cur = (x, y) => x < 200 ? 60.0 : 40.0;
            Func<double, double, double> tgt = (x, y) => 50.0;
            var grid = CutFillGrid.Compute(cur, tgt, 0, 0, 400, 400, cellM: 50.0, onTargetTolM: 0.05);
            var res = MassHaulBalance.FromCutFillGrid(grid, groupCells: 4);
            Assert.Equal(grid.CutM3, res.TotalEffectiveCutM3, 6);
            Assert.Equal(grid.FillM3, res.TotalFillM3, 6);
            Assert.Equal(0.0, res.SpoilM3, 6);
            Assert.Equal(0.0, res.BorrowM3, 6);
            Assert.True(res.MeanHaulDistance > 0.0);

            // Similarity.All2D() invariance on scaled coordinates & volumes
            var baseZones = new[] {
                new EarthworkZone { Name = "C", X = 0, Y = 0, Z = 0, CutBankM3 = 1000, StationM = 0 },
                new EarthworkZone { Name = "F", X = 100, Y = 0, Z = 0, FillM3 = 1000, StationM = 100 }
            };
            var baseRes = MassHaulBalance.Solve(baseZones);
            foreach (var s in Similarity.All2D()) {
                var p0 = s.Apply(new Vector3d(0, 0, 0));
                var p1 = s.Apply(new Vector3d(100, 0, 0));
                double vScale = s.Scale * s.Scale * s.Scale;
                var scaled = new[] {
                    new EarthworkZone { Name = "C", X = p0.x, Y = p0.y, Z = p0.z, CutBankM3 = 1000 * vScale, StationM = 0 },
                    new EarthworkZone { Name = "F", X = p1.x, Y = p1.y, Z = p1.z, FillM3 = 1000 * vScale, StationM = 100 * s.Scale }
                };
                var sr = MassHaulBalance.Solve(scaled);
                double relTol = s.IsExact ? 1e-12 : Math.Max(1e-9, 10.0 * s.Resolution(100.0) / 100.0);
                Assert.InRange(sr.MeanHaulDistance / (baseRes.MeanHaulDistance * s.Scale), 1.0 - relTol, 1.0 + relTol);
            }

            // Validation guards
            Assert.Throws<ArgumentNullException>(() => MassHaulBalance.Solve(null));
            Assert.Throws<ArgumentOutOfRangeException>(() => MassHaulBalance.Solve(baseZones, bulkingFactor: 0.0));
            Assert.Throws<ArgumentOutOfRangeException>(() => MassHaulBalance.Solve(baseZones, maxAugmentations: 0));
            Assert.Throws<ArgumentException>(() => MassHaulBalance.Solve(new[] { new EarthworkZone { CutBankM3 = -1.0 } }));
            Assert.Throws<ArgumentException>(() => MassHaulBalance.Solve(baseZones, costFn: (a, b) => -1.0));
            Assert.Throws<OverflowException>(() => MassHaulBalance.Solve(new[] {
                new EarthworkZone { Name = "C1", CutBankM3 = 1e308 },
                new EarthworkZone { Name = "C2", CutBankM3 = 1e308 },
                new EarthworkZone { Name = "F", FillM3 = 1e308 }
            }));

            // Penalty cost for surplus spoil / borrow: dist=10 < 5+20 so all 40 m3 hauled, 60 m3 spoiled.
            // PureHaulWork = 400, MeanHaulDistance = 10.0 m (excludes spoil penalty!), TotalHaulWork = 700.
            var penZones = new[] {
                new EarthworkZone { Name = "C", X = 0, CutBankM3 = 100 },
                new EarthworkZone { Name = "F", X = 10, FillM3 = 40 }
            };
            var penRes = MassHaulBalance.Solve(penZones, spoilPenaltyCost: 5.0, borrowPenaltyCost: 20.0);
            Assert.Equal(40.0, penRes.AllocatedM3, 9);
            Assert.Equal(60.0, penRes.SpoilM3, 9);
            Assert.Equal(40.0 * 10.0, penRes.PureHaulWork, 9);
            Assert.Equal(60.0 * 5.0, penRes.SpoilCost, 9);
            Assert.Equal(0.0, penRes.BorrowCost, 9);
            Assert.Equal(40.0 * 10.0 + 60.0 * 5.0, penRes.TotalHaulWork, 9);
            Assert.Equal(10.0, penRes.MeanHaulDistance, 9);

            // Uneconomic haul bypassed automatically: dist=30 > 5+20 so 0 m3 hauled, 100 spoiled, 40 borrowed!
            var bypassZones = new[] {
                new EarthworkZone { Name = "C", X = 0, CutBankM3 = 100 },
                new EarthworkZone { Name = "F", X = 30, FillM3 = 40 }
            };
            var bypassRes = MassHaulBalance.Solve(bypassZones, spoilPenaltyCost: 5.0, borrowPenaltyCost: 20.0);
            Assert.Equal(0.0, bypassRes.AllocatedM3, 9);
            Assert.Equal(100.0, bypassRes.SpoilM3, 9);
            Assert.Equal(40.0, bypassRes.BorrowM3, 9);
            Assert.Equal(0.0, bypassRes.PureHaulWork, 9);
            Assert.Equal(0.0, bypassRes.MeanHaulDistance, 9);
            Assert.Equal(100.0 * 5.0 + 40.0 * 20.0, bypassRes.TotalHaulWork, 9);

            // Early return (no cut zones) still charges borrow penalty
            var onlyFill = MassHaulBalance.Solve(new[] { new EarthworkZone { Name = "F", FillM3 = 50 } }, borrowPenaltyCost: 12.0);
            Assert.Equal(600.0, onlyFill.BorrowCost, 9);
            Assert.Equal(600.0, onlyFill.TotalHaulWork, 9);
            Assert.Equal(0.0, onlyFill.MeanHaulDistance, 9);

            // GX F2 regression: unrelated 1e13 outlier cost must NOT corrupt local cost comparison (0.2 vs 9.1!)
            double[,] outlierCost = {
                { 9.0, 0.1, 1e13 },
                { 0.1, 0.1, 1e13 },
                { 1e13, 1e13, 1e13 }
            };
            var outlierZones = new[] {
                new EarthworkZone { Name = "C0", CutBankM3 = 1 },
                new EarthworkZone { Name = "C1", CutBankM3 = 1 },
                new EarthworkZone { Name = "C2", CutBankM3 = 1 },
                new EarthworkZone { Name = "F0", FillM3 = 1 },
                new EarthworkZone { Name = "F1", FillM3 = 1 },
                new EarthworkZone { Name = "F2", FillM3 = 1 }
            };
            var outRes = MassHaulBalance.Solve(outlierZones, costFn: (a, b) => outlierCost[int.Parse(a.Name[1..]), int.Parse(b.Name[1..])]);
            double localCost = 0.0;
            foreach (var fl in outRes.Flows) {
                if (fl.UnitCost < 1e6) localCost += fl.VolumeM3 * fl.UnitCost;
            }
            Assert.Equal(0.2, localCost, 6);

            // Scaled Euclidean distance avoids overflow at 1e200
            var hugeRes = MassHaulBalance.Solve(new[] {
                new EarthworkZone { Name = "C", X = 0, Y = 0, CutBankM3 = 1 },
                new EarthworkZone { Name = "F", X = 3e200, Y = 4e200, FillM3 = 1 }
            });
            Assert.InRange(hugeRes.MeanHaulDistance / 5e200, 1.0 - 1e-12, 1.0 + 1e-12);

            // Global relaxation cap triggers loudly and TotalRelaxations is reported deterministically
            Assert.True(outRes.TotalRelaxations > 0);
            Assert.Throws<InvalidOperationException>(() =>
                MassHaulBalance.Solve(outlierZones,
                    costFn: (a, b) => outlierCost[int.Parse(a.Name[1..]), int.Parse(b.Name[1..])],
                    maxTotalRelaxations: 1));

            // Mixed cut+fill macro-zone splits into separate volume-weighted centroids (no 0-cost hidden haul)
            var mixedGrid = CutFillGrid.Compute(
                (x, y) => x < 10.0 ? 2.0 : -2.0,
                (x, y) => 0.0,
                0.0, 0.0, 20.0, 10.0, cellM: 10.0, onTargetTolM: 0.01);
            var mixedRes = MassHaulBalance.FromCutFillGrid(mixedGrid, groupCells: 4);
            Assert.Equal(10.0, mixedRes.MeanHaulDistance, 6);
        }
    }
}
