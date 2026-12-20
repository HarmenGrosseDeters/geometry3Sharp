using System;
using System.Collections.Generic;
using System.Globalization;

namespace LigniteDesktop
{
    public sealed class EarthworkZone
    {
        public string Name { get; init; } = "";
        public double X { get; init; }
        public double Y { get; init; }
        public double Z { get; init; }
        /// <summary> Bank cut volume (m³ &gt;= 0). </summary>
        public double CutBankM3 { get; init; }
        /// <summary> Compacted fill volume required (m³ &gt;= 0). </summary>
        public double FillM3 { get; init; }
        /// <summary> Optional station coordinate along an alignment for Bruckner mass-haul curves. </summary>
        public double StationM { get; init; }
    }

    public readonly struct EarthworkFlow
    {
        public readonly int CutIndex;
        public readonly int FillIndex;
        /// <summary> Loose/compacted volume hauled from cut zone to fill zone (m³). </summary>
        public readonly double VolumeM3;
        /// <summary> Unit haul cost (default: Euclidean distance in metres). </summary>
        public readonly double UnitCost;
        public EarthworkFlow(int cutIndex, int fillIndex, double volumeM3, double unitCost)
        {
            CutIndex = cutIndex; FillIndex = fillIndex; VolumeM3 = volumeM3; UnitCost = unitCost;
        }
    }

    public sealed class BrucknerPoint
    {
        public int ZoneIndex { get; init; }
        public double StationM { get; init; }
        public double NetVolumeM3 { get; init; }
        public double CumulativeM3 { get; init; }
    }

    public sealed class MassHaulResult
    {
        public double BulkingFactor { get; init; }
        public double TotalEffectiveCutM3 { get; init; }
        public double TotalFillM3 { get; init; }
        public double AllocatedM3 { get; init; }
        /// <summary> Excess cut not placed in any fill zone (routed to spoil / waste dump). </summary>
        public double SpoilM3 { get; init; }
        /// <summary> Unmet fill demand not supplied by any cut zone (requires borrow pit). </summary>
        public double BorrowM3 { get; init; }
        public double TotalHaulWork { get; init; }
        public double MeanHaulDistance => AllocatedM3 > 0.0 ? TotalHaulWork / AllocatedM3 : 0.0;
        public int AugmentationCount { get; init; }
        public IReadOnlyList<EarthworkFlow> Flows { get; init; }
        public IReadOnlyList<BrucknerPoint> BrucknerCurve { get; init; }
        public IReadOnlyList<double> BalanceStationsM { get; init; }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "MassHaul: effCut={0:F0} m3, fill={1:F0} m3, alloc={2:F0} m3, spoil={3:F0} m3, borrow={4:F0} m3, work={5:F0}, meanDist={6:F1} m, augs={7}",
                TotalEffectiveCutM3, TotalFillM3, AllocatedM3, SpoilM3, BorrowM3, TotalHaulWork, MeanHaulDistance, AugmentationCount);
    }

    /// <summary>
    /// Mass haul / earthwork balance solver pairing cut zones with fill zones to minimize total haul work
    /// (volume × distance or custom cost matrix) via successive shortest augmenting paths with a hard augmentation cap.
    /// Also produces the 1D Bruckner cumulative mass-haul curve and balance stations.
    /// Implemented from textbook network-flow theory; zero external code.
    /// </summary>
    public static class MassHaulBalance
    {
        public const int DefaultMaxAugmentations = 50_000;
        public const int MaxZones = 500;
        const long CapacityScaleBudget = 1L << 42;

        /// <summary>
        /// Computes the minimum-cost cut-to-fill allocation across <paramref name="zones"/>.
        /// Throws <see cref="InvalidOperationException"/> loudly if <paramref name="maxAugmentations"/> is exceeded.
        /// </summary>
        public static MassHaulResult Solve(
            IReadOnlyList<EarthworkZone> zones,
            double bulkingFactor = 1.0,
            Func<EarthworkZone, EarthworkZone, double> costFn = null,
            int maxAugmentations = DefaultMaxAugmentations,
            double spoilPenaltyCost = 0.0,
            double borrowPenaltyCost = 0.0)
        {
            if (zones == null) throw new ArgumentNullException(nameof(zones));
            if (zones.Count > MaxZones)
                throw new ArgumentOutOfRangeException(nameof(zones), $"Zone count {zones.Count} exceeds MaxZones ({MaxZones}).");
            if (!double.IsFinite(bulkingFactor) || !(bulkingFactor > 0.0))
                throw new ArgumentOutOfRangeException(nameof(bulkingFactor));
            if (maxAugmentations < 1)
                throw new ArgumentOutOfRangeException(nameof(maxAugmentations));
            if (!double.IsFinite(spoilPenaltyCost) || spoilPenaltyCost < 0.0)
                throw new ArgumentOutOfRangeException(nameof(spoilPenaltyCost));
            if (!double.IsFinite(borrowPenaltyCost) || borrowPenaltyCost < 0.0)
                throw new ArgumentOutOfRangeException(nameof(borrowPenaltyCost));

            costFn ??= (a, b) => {
                double dx = a.X - b.X, dy = a.Y - b.Y, dz = a.Z - b.Z;
                return Math.Sqrt(dx * dx + dy * dy + dz * dz);
            };

            var cuts = new List<int>();
            var fills = new List<int>();
            double totCut = 0.0, totFill = 0.0;
            for (int i = 0; i < zones.Count; ++i) {
                var z = zones[i] ?? throw new ArgumentException($"Zone {i} is null.", nameof(zones));
                if (!double.IsFinite(z.X) || !double.IsFinite(z.Y) || !double.IsFinite(z.Z) ||
                    !double.IsFinite(z.CutBankM3) || z.CutBankM3 < 0.0 ||
                    !double.IsFinite(z.FillM3) || z.FillM3 < 0.0 ||
                    !double.IsFinite(z.StationM))
                    throw new ArgumentException($"Zone {i} ('{z.Name}') has invalid or negative values.", nameof(zones));
                double effCut = z.CutBankM3 * bulkingFactor;
                if (!double.IsFinite(effCut)) throw new OverflowException($"Effective cut overflow at zone {i}.");
                if (effCut > 0.0) { cuts.Add(i); totCut += effCut; }
                if (z.FillM3 > 0.0) { fills.Add(i); totFill += z.FillM3; }
            }
            if (!double.IsFinite(totCut) || !double.IsFinite(totFill))
                throw new OverflowException("Total cut or fill volume overflowed finite floating-point range.");

            // Build 1D Bruckner cumulative curve ordered deterministically by (StationM, originalIndex).
            var ordered = new List<int>(zones.Count);
            for (int i = 0; i < zones.Count; ++i) ordered.Add(i);
            ordered.Sort((a, b) => {
                int cmp = zones[a].StationM.CompareTo(zones[b].StationM);
                return cmp != 0 ? cmp : a.CompareTo(b);
            });
            var curve = new List<BrucknerPoint>(ordered.Count);
            var balanceStations = new List<double>();
            double cum = 0.0;
            for (int k = 0; k < ordered.Count; ++k) {
                int idx = ordered[k];
                double net = zones[idx].CutBankM3 * bulkingFactor - zones[idx].FillM3;
                double prev = cum;
                cum += net;
                curve.Add(new BrucknerPoint {
                    ZoneIndex = idx,
                    StationM = zones[idx].StationM,
                    NetVolumeM3 = net,
                    CumulativeM3 = cum
                });
                if (k > 0 && ((prev < 0.0 && cum >= 0.0) || (prev > 0.0 && cum <= 0.0))) {
                    double denom = Math.Abs(prev) + Math.Abs(cum);
                    double t = denom > 0.0 ? Math.Abs(prev) / denom : 0.0;
                    double s0 = zones[ordered[k - 1]].StationM, s1 = zones[idx].StationM;
                    balanceStations.Add(s0 + t * (s1 - s0));
                }
            }

            if (cuts.Count == 0 || fills.Count == 0) {
                return new MassHaulResult {
                    BulkingFactor = bulkingFactor,
                    TotalEffectiveCutM3 = totCut,
                    TotalFillM3 = totFill,
                    AllocatedM3 = 0.0,
                    SpoilM3 = totCut,
                    BorrowM3 = totFill,
                    TotalHaulWork = 0.0,
                    AugmentationCount = 0,
                    Flows = Array.Empty<EarthworkFlow>(),
                    BrucknerCurve = curve,
                    BalanceStationsM = balanceStations
                };
            }

            // Compute maximum possible flow target = min(totCut, totFill) using exact double-scaled capacities
            // to guarantee maximal cut-to-fill matching before counting spoil/borrow.
            double maxVol = Math.Max(totCut, totFill);
            double scale = CapacityScaleBudget / maxVol;
            if (!double.IsFinite(scale) || !(scale > 0.0))
                throw new OverflowException("Cannot scale earthwork volumes into integer flow capacities.");

            int nc = cuts.Count, nf = fills.Count;
            int src = nc + nf, snk = src + 1, nNodes = snk + 1;
            var flowNet = new MinCostFlow(nNodes);

            var cutCaps = new long[nc];
            var fillCaps = new long[nf];
            long sumCutCap = 0, sumFillCap = 0;
            for (int i = 0; i < nc; ++i) {
                long cap = (long)Math.Round(zones[cuts[i]].CutBankM3 * bulkingFactor * scale, MidpointRounding.AwayFromZero);
                if (cap < 0) throw new OverflowException("Negative scaled cut capacity.");
                cutCaps[i] = cap;
                sumCutCap += cap;
                if (cap > 0) flowNet.AddEdge(src, i, cap, 0.0);
            }
            for (int j = 0; j < nf; ++j) {
                long cap = (long)Math.Round(zones[fills[j]].FillM3 * scale, MidpointRounding.AwayFromZero);
                if (cap < 0) throw new OverflowException("Negative scaled fill capacity.");
                fillCaps[j] = cap;
                sumFillCap += cap;
                if (cap > 0) flowNet.AddEdge(nc + j, snk, cap, 0.0);
            }
            if (sumCutCap == 0 || sumFillCap == 0)
                throw new OverflowException("Non-zero earthwork volumes underflowed to zero after integer scaling.");

            var pairEdgeIdx = new int[nc, nf];
            var pairCost = new double[nc, nf];
            double maxCost = 0.0;
            for (int i = 0; i < nc; ++i) {
                for (int j = 0; j < nf; ++j) {
                    double c = costFn(zones[cuts[i]], zones[fills[j]]);
                    if (!double.IsFinite(c) || c < 0.0)
                        throw new ArgumentException($"Haul cost between '{zones[cuts[i]].Name}' and '{zones[fills[j]].Name}' must be finite and non-negative (got {c}).");
                    pairCost[i, j] = c;
                    if (c > maxCost) maxCost = c;
                    pairEdgeIdx[i, j] = flowNet.AddEdge(i, nc + j, Math.Min(cutCaps[i], fillCaps[j]), c);
                }
            }

            long targetFlow = Math.Min(sumCutCap, sumFillCap);
            double costTol = maxCost > 0.0 ? maxCost * 1e-12 : 0.0;
            var (pushed, augs) = flowNet.SolveMaxFlowMinCost(src, snk, targetFlow, maxAugmentations, costTol);
            if (pushed != targetFlow)
                throw new InvalidOperationException($"MassHaul flow incomplete: pushed {pushed} of {targetFlow}.");

            var flows = new List<EarthworkFlow>();
            double allocated = 0.0, totalWork = 0.0;
            for (int i = 0; i < nc; ++i) {
                for (int j = 0; j < nf; ++j) {
                    long fScaled = flowNet.GetEdgeFlow(pairEdgeIdx[i, j]);
                    if (fScaled <= 0) continue;
                    double vol = fScaled / scale;
                    double c = pairCost[i, j];
                    flows.Add(new EarthworkFlow(cuts[i], fills[j], vol, c));
                    allocated += vol;
                    totalWork += vol * c;
                }
            }

            // Reconcile tiny rounding residual (< 1 ulp * zones) with exact conservation against totCut / totFill.
            double spoil = Math.Max(0.0, totCut - allocated);
            double borrow = Math.Max(0.0, totFill - allocated);
            if (spoil > 0.0 && spoilPenaltyCost > 0.0) totalWork += spoil * spoilPenaltyCost;
            if (borrow > 0.0 && borrowPenaltyCost > 0.0) totalWork += borrow * borrowPenaltyCost;

            return new MassHaulResult {
                BulkingFactor = bulkingFactor,
                TotalEffectiveCutM3 = totCut,
                TotalFillM3 = totFill,
                AllocatedM3 = allocated,
                SpoilM3 = spoil,
                BorrowM3 = borrow,
                TotalHaulWork = totalWork,
                AugmentationCount = augs,
                Flows = flows,
                BrucknerCurve = curve,
                BalanceStationsM = balanceStations
            };
        }

        /// <summary> Aggregates a <see cref="CutFillGrid"/> into macro-zones of <paramref name="groupCells"/>×<paramref name="groupCells"/> cells and solves mass haul. </summary>
        public static MassHaulResult FromCutFillGrid(
            CutFillGrid grid,
            int groupCells = 4,
            double bulkingFactor = 1.0,
            Func<EarthworkZone, EarthworkZone, double> costFn = null,
            int maxAugmentations = DefaultMaxAugmentations)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            if (groupCells < 1) throw new ArgumentOutOfRangeException(nameof(groupCells));
            int expectedCells = checked(grid.Nx * grid.Ny);
            if (grid.DeltaZ == null || grid.DeltaZ.Length != expectedCells)
                throw new ArgumentException("CutFillGrid.DeltaZ length mismatch.", nameof(grid));

            double area = grid.CellM * grid.CellM;
            var zones = new List<EarthworkZone>();
            for (int gy = 0; gy < grid.Ny; gy += groupCells) {
                int yEnd = Math.Min(grid.Ny, gy + groupCells);
                for (int gx = 0; gx < grid.Nx; gx += groupCells) {
                    int xEnd = Math.Min(grid.Nx, gx + groupCells);
                    double cut = 0.0, fill = 0.0, sx = 0.0, sy = 0.0;
                    int n = 0;
                    for (int iy = gy; iy < yEnd; ++iy) {
                        double y = grid.Y0 + (iy + 0.5) * grid.CellM;
                        for (int ix = gx; ix < xEnd; ++ix) {
                            double dz = grid.DeltaZ[ix + iy * grid.Nx];
                            if (!double.IsFinite(dz)) continue;
                            double x = grid.X0 + (ix + 0.5) * grid.CellM;
                            if (dz > grid.OnTargetTolM) cut += dz * area;
                            else if (dz < -grid.OnTargetTolM) fill += (-dz) * area;
                            sx += x; sy += y; n++;
                        }
                    }
                    if (n == 0 || (cut == 0.0 && fill == 0.0)) continue;
                    double cx = sx / n, cy = sy / n;
                    zones.Add(new EarthworkZone {
                        Name = $"Z_{gx}_{gy}",
                        X = cx, Y = cy, Z = 0.0,
                        CutBankM3 = cut, FillM3 = fill,
                        StationM = cx
                    });
                }
            }
            return Solve(zones, bulkingFactor, costFn, maxAugmentations);
        }

        sealed class MinCostFlow
        {
            struct Edge { public int To, Rev; public long Cap, OrigCap; public double Cost; }
            readonly List<Edge>[] _g;

            public MinCostFlow(int n)
            {
                _g = new List<Edge>[n];
                for (int i = 0; i < n; ++i) _g[i] = new List<Edge>();
            }

            public int AddEdge(int u, int v, long cap, double cost)
            {
                int idx = _g[u].Count;
                _g[u].Add(new Edge { To = v, Rev = _g[v].Count, Cap = cap, OrigCap = cap, Cost = cost });
                _g[v].Add(new Edge { To = u, Rev = idx, Cap = 0, OrigCap = 0, Cost = -cost });
                return (u << 20) | idx;
            }

            public long GetEdgeFlow(int packed)
            {
                int u = packed >> 20, idx = packed & ((1 << 20) - 1);
                return _g[u][idx].OrigCap - _g[u][idx].Cap;
            }

            public (long flow, int augmentations) SolveMaxFlowMinCost(int s, int t, long targetFlow, int maxAugmentations, double costTol)
            {
                int n = _g.Length;
                var dist = new double[n];
                var prevV = new int[n];
                var prevE = new int[n];
                var inQ = new bool[n];
                long pushed = 0;
                int augs = 0;
                long perAugRelaxCap = Math.Max(64L, 4L * n * n);

                while (pushed < targetFlow) {
                    if (augs >= maxAugmentations)
                        throw new InvalidOperationException(
                            $"MassHaul min-cost flow exceeded hard augmentation cap ({maxAugmentations}) with {pushed}/{targetFlow} pushed.");

                    // SPFA with deterministic FIFO order (handles negative residual costs directly without precision drift).
                    Array.Fill(dist, double.PositiveInfinity);
                    Array.Fill(prevV, -1);
                    Array.Fill(inQ, false);
                    var q = new Queue<int>();
                    dist[s] = 0.0;
                    q.Enqueue(s);
                    inQ[s] = true;
                    long relaxCount = 0;
                    while (q.Count > 0) {
                        int u = q.Dequeue();
                        inQ[u] = false;
                        var adj = _g[u];
                        for (int i = 0; i < adj.Count; ++i) {
                            var e = adj[i];
                            if (e.Cap <= 0) continue;
                            double nd = dist[u] + e.Cost;
                            if (nd + costTol < dist[e.To]) {
                                dist[e.To] = nd;
                                prevV[e.To] = u;
                                prevE[e.To] = i;
                                if (!inQ[e.To]) { q.Enqueue(e.To); inQ[e.To] = true; }
                                if (++relaxCount > perAugRelaxCap)
                                    throw new InvalidOperationException("MassHaul SPFA relaxation limit exceeded (negative-cost drift or cycle).");
                            }
                        }
                    }
                    if (prevV[t] == -1) break;

                    long add = targetFlow - pushed;
                    for (int v = t; v != s; v = prevV[v])
                        add = Math.Min(add, _g[prevV[v]][prevE[v]].Cap);
                    for (int v = t; v != s; v = prevV[v]) {
                        int u = prevV[v], ei = prevE[v];
                        var e = _g[u][ei];
                        e.Cap -= add;
                        _g[u][ei] = e;
                        var re = _g[v][e.Rev];
                        re.Cap += add;
                        _g[v][e.Rev] = re;
                    }
                    pushed += add;
                    augs++;
                }
                return (pushed, augs);
            }
        }
    }
}
