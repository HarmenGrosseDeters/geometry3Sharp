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
        /// <summary> Pure haul work over hauled cut-to-fill flows only (excludes spoil/borrow penalties). </summary>
        public double PureHaulWork { get; init; }
        /// <summary> Penalty cost incurred by surplus spoil (<c>SpoilM3 * spoilPenaltyCost</c>). </summary>
        public double SpoilCost { get; init; }
        /// <summary> Penalty cost incurred by unmet fill (<c>BorrowM3 * borrowPenaltyCost</c>). </summary>
        public double BorrowCost { get; init; }
        /// <summary> Total objective cost (<c>PureHaulWork + SpoilCost + BorrowCost</c>). </summary>
        public double TotalHaulWork { get; init; }
        /// <summary> Volume-weighted mean haul cost per m³ of hauled material (excludes spoil/borrow penalties). </summary>
        public double MeanHaulDistance => AllocatedM3 > 0.0 ? PureHaulWork / AllocatedM3 : 0.0;
        public int AugmentationCount { get; init; }
        public long TotalRelaxations { get; init; }
        public IReadOnlyList<EarthworkFlow> Flows { get; init; }
        public IReadOnlyList<BrucknerPoint> BrucknerCurve { get; init; }
        public IReadOnlyList<double> BalanceStationsM { get; init; }

        public string Summary()
            => string.Format(CultureInfo.InvariantCulture,
                "MassHaul: effCut={0:F0} m3, fill={1:F0} m3, alloc={2:F0} m3, spoil={3:F0} m3, borrow={4:F0} m3, haul={5:F0}, total={6:F0}, meanDist={7:F1} m, augs={8}, relax={9}",
                TotalEffectiveCutM3, TotalFillM3, AllocatedM3, SpoilM3, BorrowM3, PureHaulWork, TotalHaulWork, MeanHaulDistance, AugmentationCount, TotalRelaxations);
    }

    /// <summary>
    /// Mass haul / earthwork balance solver pairing cut zones with fill zones to minimize total haul work
    /// (volume × distance or custom cost matrix) via successive shortest augmenting paths with hard augmentation
    /// and global relaxation caps. Also produces the 1D Bruckner cumulative mass-haul curve and balance stations.
    /// Implemented from textbook network-flow theory; zero external code.
    /// </summary>
    public static class MassHaulBalance
    {
        public const int DefaultMaxAugmentations = 50_000;
        public const long DefaultMaxTotalRelaxations = 50_000_000L;
        public const int MaxZones = 500;
        const long CapacityScaleBudget = 1L << 42;
        const double DoubleEps = 2.220446049250313e-16;

        /// <summary>
        /// Computes the minimum-cost cut-to-fill allocation across <paramref name="zones"/>.
        /// When both <paramref name="spoilPenaltyCost"/> and <paramref name="borrowPenaltyCost"/> are zero,
        /// enforces a maximal cut-to-fill matching (<c>min(totCut, totFill)</c>). When either penalty is positive,
        /// adds explicit spoil/borrow bypass edges so pairs with <c>cost &gt; spoilPenaltyCost + borrowPenaltyCost</c>
        /// are automatically routed to spoil/borrow instead of hauled uneconomically.
        /// Throws <see cref="InvalidOperationException"/> loudly if <paramref name="maxAugmentations"/> or
        /// <paramref name="maxTotalRelaxations"/> is exceeded.
        /// </summary>
        public static MassHaulResult Solve(
            IReadOnlyList<EarthworkZone> zones,
            double bulkingFactor = 1.0,
            Func<EarthworkZone, EarthworkZone, double> costFn = null,
            int maxAugmentations = DefaultMaxAugmentations,
            double spoilPenaltyCost = 0.0,
            double borrowPenaltyCost = 0.0,
            long maxTotalRelaxations = DefaultMaxTotalRelaxations)
        {
            if (zones == null) throw new ArgumentNullException(nameof(zones));
            if (zones.Count > MaxZones)
                throw new ArgumentOutOfRangeException(nameof(zones), $"Zone count {zones.Count} exceeds MaxZones ({MaxZones}).");
            if (!double.IsFinite(bulkingFactor) || !(bulkingFactor > 0.0))
                throw new ArgumentOutOfRangeException(nameof(bulkingFactor));
            if (maxAugmentations < 1)
                throw new ArgumentOutOfRangeException(nameof(maxAugmentations));
            if (maxTotalRelaxations < 1)
                throw new ArgumentOutOfRangeException(nameof(maxTotalRelaxations));
            if (!double.IsFinite(spoilPenaltyCost) || spoilPenaltyCost < 0.0)
                throw new ArgumentOutOfRangeException(nameof(spoilPenaltyCost));
            if (!double.IsFinite(borrowPenaltyCost) || borrowPenaltyCost < 0.0)
                throw new ArgumentOutOfRangeException(nameof(borrowPenaltyCost));

            costFn ??= ScaledEuclideanDistance;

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
                double sc = totCut * spoilPenaltyCost;
                double bc = totFill * borrowPenaltyCost;
                return new MassHaulResult {
                    BulkingFactor = bulkingFactor,
                    TotalEffectiveCutM3 = totCut,
                    TotalFillM3 = totFill,
                    AllocatedM3 = 0.0,
                    SpoilM3 = totCut,
                    BorrowM3 = totFill,
                    PureHaulWork = 0.0,
                    SpoilCost = sc,
                    BorrowCost = bc,
                    TotalHaulWork = sc + bc,
                    AugmentationCount = 0,
                    TotalRelaxations = 0,
                    Flows = Array.Empty<EarthworkFlow>(),
                    BrucknerCurve = curve,
                    BalanceStationsM = balanceStations
                };
            }

            double maxVol = Math.Max(totCut, totFill);
            double scale = CapacityScaleBudget / maxVol;
            if (!double.IsFinite(scale) || !(scale > 0.0))
                throw new OverflowException("Cannot scale earthwork volumes into integer flow capacities.");

            bool usePenaltyBypass = spoilPenaltyCost > 0.0 || borrowPenaltyCost > 0.0;
            int nc = cuts.Count, nf = fills.Count;
            int borrowNode = usePenaltyBypass ? nc + nf : -1;
            int spoilNode = usePenaltyBypass ? nc + nf + 1 : -1;
            int src = usePenaltyBypass ? nc + nf + 2 : nc + nf;
            int snk = src + 1;
            int nNodes = snk + 1;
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
            for (int i = 0; i < nc; ++i) {
                for (int j = 0; j < nf; ++j) {
                    double c = costFn(zones[cuts[i]], zones[fills[j]]);
                    if (!double.IsFinite(c) || c < 0.0)
                        throw new ArgumentException($"Haul cost between '{zones[cuts[i]].Name}' and '{zones[fills[j]].Name}' must be finite and non-negative (got {c}).");
                    pairCost[i, j] = c;
                    pairEdgeIdx[i, j] = flowNet.AddEdge(i, nc + j, Math.Min(cutCaps[i], fillCaps[j]), c);
                }
            }

            long targetFlow;
            if (usePenaltyBypass) {
                // Textbook balanced transportation formulation with spoil sink and borrow source:
                //   cut_i -> spoilNode (cost spoilPenaltyCost), borrowNode -> fill_j (cost borrowPenaltyCost),
                //   borrowNode -> spoilNode (cost 0, absorbs hauled volume H). Total pushed = sumCutCap + sumFillCap.
                flowNet.AddEdge(src, borrowNode, sumFillCap, 0.0);
                flowNet.AddEdge(spoilNode, snk, sumCutCap, 0.0);
                for (int i = 0; i < nc; ++i)
                    if (cutCaps[i] > 0) flowNet.AddEdge(i, spoilNode, cutCaps[i], spoilPenaltyCost);
                for (int j = 0; j < nf; ++j)
                    if (fillCaps[j] > 0) flowNet.AddEdge(borrowNode, nc + j, fillCaps[j], borrowPenaltyCost);
                flowNet.AddEdge(borrowNode, spoilNode, Math.Min(sumCutCap, sumFillCap), 0.0);
                targetFlow = sumCutCap + sumFillCap;
            } else {
                targetFlow = Math.Min(sumCutCap, sumFillCap);
            }

            var (pushed, augs, totalRelax) = flowNet.SolveMaxFlowMinCost(src, snk, targetFlow, maxAugmentations, maxTotalRelaxations);
            if (pushed != targetFlow)
                throw new InvalidOperationException($"MassHaul flow incomplete: pushed {pushed} of {targetFlow}.");

            var flows = new List<EarthworkFlow>();
            double allocated = 0.0, pureHaul = 0.0;
            for (int i = 0; i < nc; ++i) {
                for (int j = 0; j < nf; ++j) {
                    long fScaled = flowNet.GetEdgeFlow(pairEdgeIdx[i, j]);
                    if (fScaled <= 0) continue;
                    double vol = fScaled / scale;
                    double c = pairCost[i, j];
                    flows.Add(new EarthworkFlow(cuts[i], fills[j], vol, c));
                    allocated += vol;
                    pureHaul += vol * c;
                }
            }

            double spoil = Math.Max(0.0, totCut - allocated);
            double borrow = Math.Max(0.0, totFill - allocated);
            double spoilCost = spoil * spoilPenaltyCost;
            double borrowCost = borrow * borrowPenaltyCost;

            return new MassHaulResult {
                BulkingFactor = bulkingFactor,
                TotalEffectiveCutM3 = totCut,
                TotalFillM3 = totFill,
                AllocatedM3 = allocated,
                SpoilM3 = spoil,
                BorrowM3 = borrow,
                PureHaulWork = pureHaul,
                SpoilCost = spoilCost,
                BorrowCost = borrowCost,
                TotalHaulWork = pureHaul + spoilCost + borrowCost,
                AugmentationCount = augs,
                TotalRelaxations = totalRelax,
                Flows = flows,
                BrucknerCurve = curve,
                BalanceStationsM = balanceStations
            };
        }

        static double ScaledEuclideanDistance(EarthworkZone a, EarthworkZone b)
        {
            double ax = Math.Abs(a.X - b.X), ay = Math.Abs(a.Y - b.Y), az = Math.Abs(a.Z - b.Z);
            double m = Math.Max(ax, Math.Max(ay, az));
            if (m == 0.0) return 0.0;
            ax /= m; ay /= m; az /= m;
            return m * Math.Sqrt(ax * ax + ay * ay + az * az);
        }

        /// <summary>
        /// Aggregates a <see cref="CutFillGrid"/> into macro-zones of <paramref name="groupCells"/>×<paramref name="groupCells"/>
        /// cells with volume-weighted cut and fill centroids (splitting mixed macro-zones into separate cut and fill zones so
        /// intra-zone haul is never hidden at zero cost) and solves mass haul. Subject to <see cref="MaxZones"/>.
        /// </summary>
        public static MassHaulResult FromCutFillGrid(
            CutFillGrid grid,
            int groupCells = 4,
            double bulkingFactor = 1.0,
            Func<EarthworkZone, EarthworkZone, double> costFn = null,
            int maxAugmentations = DefaultMaxAugmentations,
            double spoilPenaltyCost = 0.0,
            double borrowPenaltyCost = 0.0)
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
                    double cut = 0.0, fill = 0.0, cutX = 0.0, cutY = 0.0, fillX = 0.0, fillY = 0.0;
                    for (int iy = gy; iy < yEnd; ++iy) {
                        double y = grid.Y0 + (iy + 0.5) * grid.CellM;
                        for (int ix = gx; ix < xEnd; ++ix) {
                            double dz = grid.DeltaZ[ix + iy * grid.Nx];
                            if (!double.IsFinite(dz)) continue;
                            double x = grid.X0 + (ix + 0.5) * grid.CellM;
                            if (dz > grid.OnTargetTolM) {
                                double v = dz * area;
                                cut += v; cutX += x * v; cutY += y * v;
                            } else if (dz < -grid.OnTargetTolM) {
                                double v = (-dz) * area;
                                fill += v; fillX += x * v; fillY += y * v;
                            }
                        }
                    }
                    if (cut > 0.0) {
                        double cx = cutX / cut, cy = cutY / cut;
                        zones.Add(new EarthworkZone {
                            Name = $"Z_{gx}_{gy}_C",
                            X = cx, Y = cy, Z = 0.0,
                            CutBankM3 = cut, FillM3 = 0.0,
                            StationM = cx
                        });
                    }
                    if (fill > 0.0) {
                        double fx = fillX / fill, fy = fillY / fill;
                        zones.Add(new EarthworkZone {
                            Name = $"Z_{gx}_{gy}_F",
                            X = fx, Y = fy, Z = 0.0,
                            CutBankM3 = 0.0, FillM3 = fill,
                            StationM = fx
                        });
                    }
                }
            }
            return Solve(zones, bulkingFactor, costFn, maxAugmentations, spoilPenaltyCost, borrowPenaltyCost);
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

            public (long flow, int augmentations, long totalRelaxations) SolveMaxFlowMinCost(
                int s, int t, long targetFlow, int maxAugmentations, long maxTotalRelaxations)
            {
                int n = _g.Length;
                var dist = new double[n];
                var pathScale = new double[n];
                var prevV = new int[n];
                var prevE = new int[n];
                var inQ = new bool[n];
                long pushed = 0;
                int augs = 0;
                long totalRelax = 0;
                long perAugRelaxCap = Math.Max(64L, 4L * n * n);

                while (pushed < targetFlow) {
                    if (augs >= maxAugmentations)
                        throw new InvalidOperationException(
                            $"MassHaul min-cost flow exceeded hard augmentation cap ({maxAugmentations}) with {pushed}/{targetFlow} pushed.");

                    // SPFA with deterministic FIFO order and path-local floating-point tolerance (immune to unrelated outlier costs).
                    Array.Fill(dist, double.PositiveInfinity);
                    Array.Fill(pathScale, 0.0);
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
                        double du = dist[u];
                        double su = pathScale[u];
                        var adj = _g[u];
                        for (int i = 0; i < adj.Count; ++i) {
                            var e = adj[i];
                            if (e.Cap <= 0) continue;
                            double nd = du + e.Cost;
                            double ns = Math.Max(su, Math.Abs(e.Cost));
                            double cur = dist[e.To];
                            double localScale = double.IsFinite(cur) ? Math.Max(ns, Math.Abs(cur)) : ns;
                            double localTol = 16.0 * DoubleEps * localScale;
                            if (nd + localTol < cur) {
                                dist[e.To] = nd;
                                pathScale[e.To] = ns;
                                prevV[e.To] = u;
                                prevE[e.To] = i;
                                if (!inQ[e.To]) { q.Enqueue(e.To); inQ[e.To] = true; }
                                relaxCount++;
                                totalRelax++;
                                if (relaxCount > perAugRelaxCap)
                                    throw new InvalidOperationException("MassHaul SPFA per-augmentation relaxation limit exceeded (negative-cost drift or cycle).");
                                if (totalRelax > maxTotalRelaxations)
                                    throw new InvalidOperationException($"MassHaul global relaxation limit ({maxTotalRelaxations}) exceeded with {pushed}/{targetFlow} pushed.");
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
                return (pushed, augs, totalRelax);
            }
        }
    }
}
