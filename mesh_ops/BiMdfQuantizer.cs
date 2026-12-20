// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;

namespace gs
{
    internal enum BiMdfStatus
    {
        NotComputed = 0,
        Success = 1,
        InvalidLayout = 2,
        Infeasible = 3
    }

    /// <summary>
    /// Clean-room T-mesh quantizer based on Heistermann, Warnett, and Bommes (2023),
    /// "Min-Deviation-Flow in Bi-directed Graphs for T-Mesh Quantization", ACM TOG 42(4), §3.6
    /// (doi:10.1145/3592437), implemented from the paper only (no GPL code read).
    ///
    /// Exactness:
    /// - Target ratios t_e = l_e / s are dimensionless (bit-identical across 2^k scales).
    /// - All flow capacities, node excesses, arc costs, and parity toggles are exact integers
    ///   (int/long, verified with BigInteger in ValidateQuantization).
    /// - Guarantees x_e &gt;= effective MinCount (&gt;= 2 for parallel arcs sharing endpoints,
    ///   &gt;= 3 for self-loops), even perimeter sum &gt;= 4 on every patch of every closed orientable component.
    ///
    /// Algorithm:
    /// 1. Compute effective lower bounds (preventing parallel-arc duplicate edges and degenerate self-loops).
    /// 2. Initialize x_e = clamp(round(t_e), minCount, maxCount).
    /// 3. Optional skew-symmetric doubled-network Bi-MDF relaxation on solvers/MinCostFlow.cs
    ///    when 4-sided patches carry opposite-side balance constraints (reusing the FreeFixedVariables pattern).
    /// 4. Exact dual T-join parity closure (deterministic Kruskal MST bottom-up toggle + shortest-path
    ///    T-join check with exact integer step costs) so every patch perimeter is even.
    /// 5. Perimeter floor &gt;= 4: increment the cheapest eligible arc by +2 (preserves parity everywhere).
    /// 6. Local exact deviation-improvement pass: shift pairs of arcs sharing two patches (or 2-step moves)
    ///    by (+1/-1 or -1/+1) and even -2 reductions when strictly lowering exact integer deviation cost.
    /// </summary>
    internal sealed class BiMdfQuantizer
    {
        /// <summary>Scale sliver patches' arc targets by their area (see step 1b); needs TMeshPatch.Area.</summary>
        public bool AreaAwareTargets = true;
        /// <summary>Lower bound of the per-patch sizing scale of step 1b.</summary>
        public double MinAreaScale = 0.4;
        /// <summary>Compactness (16 area / perimeter^2) below which a patch counts as a sliver in step 1b.</summary>
        public double SliverCompactness = 0.6;
        const double MaxTargetCount = 4.0e6; // x 1024 (CostScale) x 16e6 (max weight) stays far below long.MaxValue
        const int CostScale = 1024;      // exact fixed-point integer cost resolution per unit arc deviation
        const int RelaxHalfRange = 8;    // bounded step range per arc in doubled-network relaxation

        public BiMdfStatus Status = BiMdfStatus.NotComputed;
        public string Error;
        public int OddPatchesBeforeParity;
        public int OddPatchesAfterParity;
        public int BalancedQuadPatches;
        public int TotalQuadPatches;
        public int ParityFlips;
        public int ImprovementMoves;
        public BigInteger ExactDeviationCost;
        public double SolveSeconds;

        /// <summary>True to run the skew-symmetric doubled-network flow for 4-sided patches.</summary>
        public bool BalanceQuadPatches = true;
        /// <summary>Max exact local improvement iterations.</summary>
        public int MaxImprovementRounds = 4;

        /// <summary>
        /// Quantizes all arcs of <paramref name="layout"/> for target quad edge length <paramref name="targetEdgeLength"/>.
        /// </summary>
        public BiMdfStatus Solve(TMeshLayout layout, double targetEdgeLength)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Reset();

            if (layout == null) return Fail(BiMdfStatus.InvalidLayout, "null layout");
            if (!(targetEdgeLength > 0) || double.IsInfinity(targetEdgeLength))
                return Fail(BiMdfStatus.InvalidLayout, "TargetEdgeLength must be positive and finite");

            string topoErr = layout.ValidateTopology();
            if (topoErr != null) return Fail(BiMdfStatus.InvalidLayout, topoErr);

            int E = layout.Arcs.Count;
            int P = layout.Patches.Count;

            // 1. Effective lower bounds (exact protection against duplicate edges and short loops)
            var minC = ComputeEffectiveMinCounts(layout);
            var maxC = new int[E];
            var target = new double[E];
            var weightQ = new long[E];
            var x = new int[E];

            for (int e = 0; e < E; ++e) {
                var a = layout.Arcs[e];
                maxC[e] = a.MaxCount > 0 ? a.MaxCount : int.MaxValue / 4;
                if (minC[e] > maxC[e])
                    return Fail(BiMdfStatus.Infeasible, "arc " + e + " effective MinCount " + minC[e] + " exceeds MaxCount " + maxC[e]);
                double t = a.Length / targetEdgeLength;
                if (double.IsNaN(t) || double.IsInfinity(t) || t < 0) t = minC[e];
                // integer-safety bound: a target above this cannot be a usable quad count and would overflow the int/long cost arithmetic
                if (t > MaxTargetCount) return Fail(BiMdfStatus.Infeasible, "arc " + e + " wants " + t.ToString("G6", System.Globalization.CultureInfo.InvariantCulture) + " segments, above the integer-safe limit " + MaxTargetCount);
                target[e] = Math.Max(minC[e], t);
                double w = a.Weight > 0 && !double.IsInfinity(a.Weight) && !double.IsNaN(a.Weight) ? a.Weight : 1.0;
                if (w > 1.0e6) w = 1.0e6;
                weightQ[e] = Math.Max(1L, (long)Math.Round(w * 16.0));
                int rounded = (int)Math.Round(target[e], MidpointRounding.AwayFromZero);
                if (rounded < minC[e]) rounded = minC[e];
                if (rounded > maxC[e]) rounded = maxC[e];
                x[e] = rounded;
            }

            // Build exact patch-arc incidence (each half-arc contributes once; self-adjacent arc contributes twice)
            var arcP0 = new int[E];
            var arcP1 = new int[E];
            for (int e = 0; e < E; ++e) { arcP0[e] = -1; arcP1[e] = -1; }
            for (int pi = 0; pi < P; ++pi) {
                var has = layout.Patches[pi].HalfArcs;
                for (int i = 0; i < has.Count; ++i) {
                    int ha = has[i];
                    int e = ha >> 1;
                    if ((ha & 1) == 0) arcP0[e] = pi; else arcP1[e] = pi;
                }
            }

            // 1b. Patch sizing: a patch whose boundary is long for its area (a sliver between two nearly parallel traced
            //     paths) would be filled with about perimeter^2/16 quads, many times the area / edge^2 it needs. Its arc
            //     targets are scaled by sqrt(compactness / SliverCompactness) (never below MinAreaScale, never above 1), and an arc shared
            //     by two patches takes the geometric mean of their scales. Only patches with a known Area take part.
            if (AreaAwareTargets) {
                var scale = new double[P];
                for (int pi = 0; pi < P; ++pi) {
                    scale[pi] = 1.0;
                    double area = layout.Patches[pi].Area;
                    if (double.IsNaN(area) || double.IsInfinity(area) || !(area > 0)) continue;
                    double len = 0; var has = layout.Patches[pi].HalfArcs;
                    for (int i = 0; i < has.Count; ++i) len += layout.Arcs[has[i] >> 1].Length;
                    if (!(len > 0)) continue;
                    if (has.Count == 4) {
                        // four arcs: the grid the balanced pattern fills is sqrt(a c) x sqrt(b d) quads for opposite sides (a, c) and (b, d);
                        // a rectangle keeps scale 1, a wavy four-gon whose sides are long for its area is shrunk to its area
                        double a0 = layout.Arcs[has[0] >> 1].Length, a1 = layout.Arcs[has[1] >> 1].Length, a2 = layout.Arcs[has[2] >> 1].Length, a3 = layout.Arcs[has[3] >> 1].Length;
                        double est = Math.Sqrt(a0 * a2) * Math.Sqrt(a1 * a3);
                        if (est > 0) { double f4 = Math.Sqrt(area / est); scale[pi] = f4 >= 1.0 ? 1.0 : Math.Max(MinAreaScale, f4); }
                    } else if (has.Count >= 3) {
                        // compactness 16 area / perimeter^2 against the regular n-gon (4 / (n tan(pi / n)) of it); only slivers (below
                        // SliverCompactness of the regular value) are shrunk
                        double creg = 4.0 / (has.Count * Math.Tan(Math.PI / has.Count));
                        double c = 16.0 * area / (len * len) / creg;
                        scale[pi] = c >= SliverCompactness ? 1.0 : Math.Max(MinAreaScale, Math.Sqrt(c / SliverCompactness));
                    }
                }
                for (int e = 0; e < E; ++e) {
                    double g = 1.0;
                    int a0 = arcP0[e], a1 = arcP1[e];
                    if (a0 >= 0 && a1 >= 0) g = Math.Sqrt(scale[a0] * scale[a1]);
                    else if (a0 >= 0) g = scale[a0]; else if (a1 >= 0) g = scale[a1];
                    if (g >= 1.0) continue;
                    target[e] = Math.Max(minC[e], target[e] * g);
                    int r = (int)Math.Round(target[e], MidpointRounding.AwayFromZero);
                    if (r < minC[e]) r = minC[e];
                    if (r > maxC[e]) r = maxC[e];
                    x[e] = r;
                }
            }

            // 2. Optional Bi-MDF skew-symmetric doubled-network relaxation for 4-sided patches
            if (BalanceQuadPatches)
                RunQuadBalanceRelaxation(layout, x, minC, maxC, target, weightQ);

            // 3. Exact parity closure on the dual patch graph (guaranteed for closed orientable layouts)
            var perim = new BigInteger[P];
            RecomputePerimeters(layout, x, perim);
            OddPatchesBeforeParity = CountOdd(perim);
            if (OddPatchesBeforeParity > 0) {
                if (!FixParityByMstTJoin(layout, x, minC, maxC, target, weightQ, arcP0, arcP1, perim)) {
                    SolveSeconds = sw.Elapsed.TotalSeconds;
                    return Fail(BiMdfStatus.Infeasible, "could not resolve odd-perimeter patches");
                }
            }
            RecomputePerimeters(layout, x, perim);
            OddPatchesAfterParity = CountOdd(perim);
            if (OddPatchesAfterParity > 0) {
                SolveSeconds = sw.Elapsed.TotalSeconds;
                return Fail(BiMdfStatus.Infeasible, OddPatchesAfterParity + " odd-perimeter patches remain");
            }

            // 4. Enforce exact perimeter >= 4 on every patch (adding +2 preserves parity of both incident patches)
            EnforceMinPerimeter4(layout, x, minC, maxC, target, weightQ, arcP0, arcP1, perim);

            // 5. Local exact deviation improvement preserving all even-perimeter >= 4 invariants
            ImproveSolution(layout, x, minC, maxC, target, weightQ, arcP0, arcP1, perim);

            // Write exact integers back to layout
            for (int e = 0; e < E; ++e) layout.Arcs[e].QuantizedCount = x[e];

            // Count balanced 4-sided patches & compute exact BigInteger objective cost
            CountBalancedQuads(layout);
            ExactDeviationCost = ComputeExactCost(x, target, weightQ);

            string qErr = layout.ValidateQuantization();
            if (qErr != null) {
                SolveSeconds = sw.Elapsed.TotalSeconds;
                return Fail(BiMdfStatus.Infeasible, qErr);
            }

            SolveSeconds = sw.Elapsed.TotalSeconds;
            Status = BiMdfStatus.Success;
            return Status;
        }

        void Reset()
        {
            Status = BiMdfStatus.NotComputed;
            Error = null;
            OddPatchesBeforeParity = OddPatchesAfterParity = 0;
            BalancedQuadPatches = TotalQuadPatches = 0;
            ParityFlips = ImprovementMoves = 0;
            ExactDeviationCost = BigInteger.Zero;
            SolveSeconds = 0;
        }

        BiMdfStatus Fail(BiMdfStatus s, string msg)
        {
            Status = s;
            Error = msg;
            return s;
        }

        static int[] ComputeEffectiveMinCounts(TMeshLayout layout)
        {
            int E = layout.Arcs.Count;
            var minC = new int[E];
            for (int e = 0; e < E; ++e) {
                var a = layout.Arcs[e];
                minC[e] = Math.Max(1, a.MinCount);
                if (a.V0 == a.V1 && minC[e] < 3) minC[e] = 3;
            }
            // Group parallel arcs sharing unordered endpoints {V0, V1}; deterministic sorted order by arc id.
            var byPair = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            long nv = layout.Vertices.Count;
            for (int e = 0; e < E; ++e) {
                var a = layout.Arcs[e];
                if (a.V0 == a.V1) continue;
                int lo = Math.Min(a.V0, a.V1), hi = Math.Max(a.V0, a.V1);
                long key = lo * nv + hi;
                if (!byPair.TryGetValue(key, out var list)) { list = new List<int>(); byPair[key] = list; }
                list.Add(e);
            }
            foreach (var kv in byPair) {
                var list = kv.Value;
                if (list.Count <= 1) continue;
                // Keep at most the longest arc at minCount 1; require all others >= 2 so no two arcs collide on one edge.
                int best = list[0];
                for (int i = 1; i < list.Count; ++i) {
                    int e = list[i];
                    if (layout.Arcs[e].Length > layout.Arcs[best].Length) best = e;
                }
                for (int i = 0; i < list.Count; ++i) {
                    int e = list[i];
                    if (e != best && minC[e] < 2) minC[e] = 2;
                }
            }
            return minC;
        }

        /// <summary>
        /// Quantized integer step cost for changing x from v to v + delta (delta in {-1, +1}).
        /// Uses fixed-point integer arithmetic so all flow/T-join decisions are exact and deterministic.
        /// </summary>
        static long ExactStepCost(int v, int delta, double target, long weightQ)
        {
            long tQ = (long)Math.Round(target * CostScale, MidpointRounding.AwayFromZero);
            long vQ = (long)v * CostScale;
            long nQ = (long)(v + delta) * CostScale;
            long dOld = Math.Abs(vQ - tQ);
            long dNew = Math.Abs(nQ - tQ);
            // Bias slightly positive (+1) on exact ties toward keeping minimal refinement
            long marginal = (dNew - dOld) + (delta > 0 ? 1L : 0L);
            return marginal * weightQ;
        }

        /// <summary>
        /// Skew-symmetric doubled-network Bi-MDF flow (Bi-MDF §3.6, reusing solvers/MinCostFlow.cs
        /// and the QuadFlowRepair.FreeFixedVariables construction) to balance opposite sides of 4-sided patches.
        /// </summary>
        static void RunQuadBalanceRelaxation(TMeshLayout layout, int[] x, int[] minC, int[] maxC, double[] target, long[] weightQ)
        {
            int E = layout.Arcs.Count;
            // Collect opposite-side equality rows from patches flagged IsQuadConstrained with 4 logical sides:
            // Row 2*q: side0 - side2 = 0; Row 2*q+1: side1 - side3 = 0.
            var rowId0 = new int[E]; var rowSign0 = new int[E];
            var rowId1 = new int[E]; var rowSign1 = new int[E];
            for (int e = 0; e < E; ++e) { rowId0[e] = rowId1[e] = -1; }

            var rowRes = new List<int>();
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                var p = layout.Patches[pi];
                if (!p.IsQuadConstrained || p.LogicalSides.Count != 4) continue;
                int r0 = rowRes.Count; rowRes.Add(0);
                int r1 = rowRes.Count; rowRes.Add(0);
                for (int s = 0; s < 4; ++s) {
                    int row = (s & 1) == 0 ? r0 : r1;
                    int sg = s < 2 ? 1 : -1;
                    var side = p.LogicalSides[s];
                    for (int i = 0; i < side.Count; ++i) {
                        int ha = p.HalfArcs[side[i]];
                        int e = ha >> 1;
                        rowRes[row] += sg * x[e];
                        if ((ha & 1) == 0) { rowId0[e] = row; rowSign0[e] = sg; }
                        else { rowId1[e] = row; rowSign1[e] = sg; }
                    }
                }
            }
            int NN = rowRes.Count;
            if (NN == 0) return;

            bool anyNz = false;
            for (int i = 0; i < NN; ++i) if (rowRes[i] != 0) { anyNz = true; break; }
            if (!anyNz) return;

            // Skew-symmetric doubled network: node r (positive), node r + NN (mirror)
            var net = new MinCostFlow(2 * NN, E * 8);
            var excess = new int[2 * NN];
            for (int i = 0; i < NN; ++i) {
                excess[i] = rowRes[i];
                excess[i + NN] = -rowRes[i];
            }
            var first = new int[E * 4];
            var count = new int[E * 4];
            // Offset integer costs so every arc weight in MinCostFlow is >= 0 (required by SSP Dijkstra).
            // Maximum negative marginal per unit step is bounded by CostScale * weightQ[e].
            long maxBias = 0;
            for (int e = 0; e < E; ++e) maxBias = Math.Max(maxBias, (long)CostScale * weightQ[e]);

            for (int e = 0; e < E; ++e) {
                int ra = rowId0[e], sa = rowSign0[e];
                int rb = rowId1[e], sb = rowSign1[e];
                if (ra < 0 && rb < 0) continue;
                int capUp = Math.Min(RelaxHalfRange, maxC[e] - x[e]);
                int capDn = Math.Min(RelaxHalfRange, x[e] - minC[e]);
                int aGain = ra >= 0 ? (sa > 0 ? ra : ra + NN) : -1;
                int aLose = ra >= 0 ? (sa > 0 ? ra + NN : ra) : -1;
                int bGain = rb >= 0 ? (sb > 0 ? rb : rb + NN) : -1;
                int bLose = rb >= 0 ? (sb > 0 ? rb + NN : rb) : -1;

                // Connect arc between the two constraint rows (skip single-sided arcs in pure equality relaxation)
                if (ra < 0 || rb < 0 || ra == rb) continue;
                for (int copy = 0; copy < 2; ++copy) {
                    int tail = copy == 0 ? bLose : aLose;
                    int head = copy == 0 ? aGain : bGain;
                    int idx = e * 4 + copy * 2;
                    first[idx] = net.ArcCount * 2;
                    for (int st = 1; st <= capUp; ++st) {
                        int c = ClampCost(ExactStepCost(x[e] + st - 1, +1, target[e], weightQ[e]) + maxBias);
                        net.AddArc(tail, head, 1, c);
                        count[idx]++;
                    }
                    first[idx + 1] = net.ArcCount * 2;
                    for (int st = 1; st <= capDn; ++st) {
                        int c = ClampCost(ExactStepCost(x[e] - st + 1, -1, target[e], weightQ[e]) + maxBias);
                        net.AddArc(head, tail, 1, c);
                        count[idx + 1]++;
                    }
                }
            }

            net.Solve(excess, out _);

            // Round half-integral updates toward continuous target (exact same convention as QuadFlowRepair.RoundHalfStep)
            for (int e = 0; e < E; ++e) {
                int x2 = 0;
                for (int copy = 0; copy < 2; ++copy) {
                    for (int dir = 0; dir < 2; ++dir) {
                        int idx = e * 4 + copy * 2 + dir;
                        for (int i = 0; i < count[idx]; ++i)
                            x2 += dir == 0 ? net.ArcFlow(first[idx] + 2 * i) : -net.ArcFlow(first[idx] + 2 * i);
                    }
                }
                if (x2 == 0) continue;
                int nv = QuadFlowRepair.RoundHalfStep(x[e], x2, target[e]);
                if (nv < minC[e]) nv = minC[e];
                if (nv > maxC[e]) nv = maxC[e];
                x[e] = nv;
            }
        }

        static int ClampCost(long c)
        {
            if (c < 0) return 0;
            if (c > 1_000_000_000L) return 1_000_000_000;
            return (int)c;
        }

        static void RecomputePerimeters(TMeshLayout layout, int[] x, BigInteger[] perim)
        {
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                var has = layout.Patches[pi].HalfArcs;
                BigInteger s = BigInteger.Zero;
                for (int i = 0; i < has.Count; ++i) s += x[has[i] >> 1];
                perim[pi] = s;
            }
        }

        static int CountOdd(BigInteger[] perim)
        {
            int c = 0;
            for (int i = 0; i < perim.Length; ++i) if (!perim[i].IsEven) c++;
            return c;
        }

        /// <summary>
        /// Dual spanning-forest T-join parity fix (Bi-MDF §3.6):
        /// Every closed orientable component has an even number of odd-perimeter patches by the Handshaking Lemma.
        /// Build a minimum-weight spanning forest over the dual patch graph using exact integer flip costs
        /// (preferring cheapest valid ±1 step per arc), then toggle tree edges bottom-up to cancel all oddness.
        /// For open layouts, a virtual exterior node absorbs residual oddness on boundary arcs.
        /// </summary>
        bool FixParityByMstTJoin(
            TMeshLayout layout, int[] x, int[] minC, int[] maxC, double[] target, long[] weightQ,
            int[] arcP0, int[] arcP1, BigInteger[] perim)
        {
            int P = layout.Patches.Count;
            int E = layout.Arcs.Count;
            bool hasOpen = !layout.IsClosed;
            int N = hasOpen ? P + 1 : P;
            int extNode = P;

            var odd = new bool[N];
            int oddTotal = 0;
            for (int i = 0; i < P; ++i) { odd[i] = !perim[i].IsEven; if (odd[i]) oddTotal++; }
            if (hasOpen && (oddTotal & 1) == 1) odd[extNode] = true;

            // Compute best valid ±1 delta and exact integer cost per arc
            var bestDir = new int[E];
            var bestCost = new long[E];
            var edgeList = new List<(long Cost, int Arc, int U, int V)>(E);
            for (int e = 0; e < E; ++e) {
                int u = arcP0[e] >= 0 ? arcP0[e] : (hasOpen ? extNode : -1);
                int v = arcP1[e] >= 0 ? arcP1[e] : (hasOpen ? extNode : -1);
                if (u < 0 || v < 0 || u == v) continue;
                bool canUp = x[e] + 1 <= maxC[e];
                bool canDn = x[e] - 1 >= minC[e];
                if (!canUp && !canDn) continue;
                long cUp = canUp ? ExactStepCost(x[e], +1, target[e], weightQ[e]) : long.MaxValue;
                long cDn = canDn ? ExactStepCost(x[e], -1, target[e], weightQ[e]) : long.MaxValue;
                // Prefer non-negative cost or lower absolute penalty; strictly deterministic tie-break
                if (cDn < cUp) { bestDir[e] = -1; bestCost[e] = cDn; }
                else { bestDir[e] = +1; bestCost[e] = cUp; }
                edgeList.Add((bestCost[e], e, u, v));
            }

            // Deterministic Kruskal MST sorted by (Cost, Arc)
            edgeList.Sort((a, b) => a.Cost != b.Cost ? a.Cost.CompareTo(b.Cost) : a.Arc.CompareTo(b.Arc));
            var parent = new int[N];
            for (int i = 0; i < N; ++i) parent[i] = i;
            int Find(int a) { while (parent[a] != a) { parent[a] = parent[parent[a]]; a = parent[a]; } return a; }

            var adj = new List<(int To, int Arc)>[N];
            for (int i = 0; i < N; ++i) adj[i] = new List<(int, int)>();

            for (int i = 0; i < edgeList.Count; ++i) {
                var ed = edgeList[i];
                int ru = Find(ed.U), rv = Find(ed.V);
                if (ru == rv) continue;
                if (ru < rv) parent[rv] = ru; else parent[ru] = rv;
                adj[ed.U].Add((ed.V, ed.Arc));
                adj[ed.V].Add((ed.U, ed.Arc));
            }

            // Iterative BFS post-order per tree component (avoids recursion stack overflow on huge layouts)
            var visited = new bool[N];
            var order = new List<int>(N);
            var treeParent = new int[N];
            var treeArc = new int[N];
            for (int i = 0; i < N; ++i) { treeParent[i] = -1; treeArc[i] = -1; }

            for (int root = 0; root < N; ++root) {
                if (visited[root]) continue;
                order.Clear();
                visited[root] = true;
                order.Add(root);
                for (int head = 0; head < order.Count; ++head) {
                    int u = order[head];
                    for (int j = 0; j < adj[u].Count; ++j) {
                        int v = adj[u][j].To;
                        if (visited[v]) continue;
                        visited[v] = true;
                        treeParent[v] = u;
                        treeArc[v] = adj[u][j].Arc;
                        order.Add(v);
                    }
                }
                // Bottom-up parity push toward root
                for (int idx = order.Count - 1; idx >= 1; --idx) {
                    int u = order[idx];
                    if (!odd[u]) continue;
                    int p = treeParent[u];
                    int e = treeArc[u];
                    x[e] += bestDir[e];
                    odd[u] = false;
                    odd[p] = !odd[p];
                    ParityFlips++;
                }
                if (odd[root]) return false;
            }
            return true;
        }

        static void EnforceMinPerimeter4(
            TMeshLayout layout, int[] x, int[] minC, int[] maxC, double[] target, long[] weightQ,
            int[] arcP0, int[] arcP1, BigInteger[] perim)
        {
            int P = layout.Patches.Count;
            // Adding +2 to any arc preserves parity of both incident patches globally.
            bool changed = true;
            int guard = 0;
            while (changed && guard++ < P * 4 + 16) {
                changed = false;
                for (int pi = 0; pi < P; ++pi) {
                    if (perim[pi] >= 4) continue;
                    var has = layout.Patches[pi].HalfArcs;
                    int bestArc = -1;
                    long bestCost = long.MaxValue;
                    for (int i = 0; i < has.Count; ++i) {
                        int e = has[i] >> 1;
                        if (x[e] + 2 > maxC[e]) continue;
                        long c = ExactStepCost(x[e], +1, target[e], weightQ[e])
                               + ExactStepCost(x[e] + 1, +1, target[e], weightQ[e]);
                        if (c < bestCost || (c == bestCost && (bestArc < 0 || e < bestArc))) {
                            bestCost = c;
                            bestArc = e;
                        }
                    }
                    if (bestArc < 0) continue;
                    x[bestArc] += 2;
                    if (arcP0[bestArc] >= 0) perim[arcP0[bestArc]] += 2;
                    if (arcP1[bestArc] >= 0) perim[arcP1[bestArc]] += 2;
                    changed = true;
                }
            }
        }

        /// <summary>
        /// Exact local deviation reduction preserving even patch perimeters &gt;= 4:
        /// - Single-arc -2 reductions (preserves both patch parities)
        /// - Parallel-patch-pair (+1/-1 or -1/+1) moves between two arcs sharing the same two patches.
        /// </summary>
        void ImproveSolution(
            TMeshLayout layout, int[] x, int[] minC, int[] maxC, double[] target, long[] weightQ,
            int[] arcP0, int[] arcP1, BigInteger[] perim)
        {
            int E = layout.Arcs.Count;
            int P = layout.Patches.Count;
            var byPatchPair = new Dictionary<long, List<int>>(EdgeKeyComparer.Instance);
            for (int e = 0; e < E; ++e) {
                int p0 = arcP0[e], p1 = arcP1[e];
                if (p0 < 0 || p1 < 0) continue;
                int lo = Math.Min(p0, p1), hi = Math.Max(p0, p1);
                long key = (long)lo * P + hi;
                if (!byPatchPair.TryGetValue(key, out var list)) { list = new List<int>(); byPatchPair[key] = list; }
                list.Add(e);
            }

            for (int round = 0; round < MaxImprovementRounds; ++round) {
                bool improved = false;
                // 1. Single-arc -2 moves
                for (int e = 0; e < E; ++e) {
                    if (x[e] - 2 < minC[e]) continue;
                    int p0 = arcP0[e], p1 = arcP1[e];
                    if (p0 >= 0 && perim[p0] - (p0 == p1 ? 4 : 2) < 4) continue;
                    if (p1 >= 0 && p1 != p0 && perim[p1] - 2 < 4) continue;
                    long dc = ExactStepCost(x[e], -1, target[e], weightQ[e])
                            + ExactStepCost(x[e] - 1, -1, target[e], weightQ[e]);
                    if (dc < 0) {
                        x[e] -= 2;
                        if (p0 >= 0) perim[p0] -= 2;
                        if (p1 >= 0) perim[p1] -= 2;
                        ImprovementMoves++;
                        improved = true;
                    }
                }
                // 2. Same-patch-pair (±1, ∓1) swaps (deterministic order)
                foreach (var kv in byPatchPair) {
                    var list = kv.Value;
                    if (list.Count < 2) continue;
                    for (int i = 0; i < list.Count; ++i) {
                        for (int j = i + 1; j < list.Count; ++j) {
                            int e0 = list[i], e1 = list[j];
                            if (x[e0] + 1 <= maxC[e0] && x[e1] - 1 >= minC[e1]) {
                                long dc = ExactStepCost(x[e0], +1, target[e0], weightQ[e0])
                                        + ExactStepCost(x[e1], -1, target[e1], weightQ[e1]);
                                if (dc < 0) { x[e0]++; x[e1]--; ImprovementMoves++; improved = true; continue; }
                            }
                            if (x[e0] - 1 >= minC[e0] && x[e1] + 1 <= maxC[e1]) {
                                long dc = ExactStepCost(x[e0], -1, target[e0], weightQ[e0])
                                        + ExactStepCost(x[e1], +1, target[e1], weightQ[e1]);
                                if (dc < 0) { x[e0]--; x[e1]++; ImprovementMoves++; improved = true; }
                            }
                        }
                    }
                }
                if (!improved) break;
            }
        }

        void CountBalancedQuads(TMeshLayout layout)
        {
            TotalQuadPatches = 0;
            BalancedQuadPatches = 0;
            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                var p = layout.Patches[pi];
                if (!p.IsQuadConstrained || p.LogicalSides.Count != 4) continue;
                TotalQuadPatches++;
                var s = new int[4];
                for (int k = 0; k < 4; ++k) {
                    foreach (int idx in p.LogicalSides[k]) s[k] += layout.Arcs[p.HalfArcs[idx] >> 1].QuantizedCount;
                }
                if (s[0] == s[2] && s[1] == s[3]) BalancedQuadPatches++;
            }
        }

        static BigInteger ComputeExactCost(int[] x, double[] target, long[] weightQ)
        {
            BigInteger sum = BigInteger.Zero;
            for (int e = 0; e < x.Length; ++e) {
                long tQ = (long)Math.Round(target[e] * CostScale, MidpointRounding.AwayFromZero);
                long xQ = (long)x[e] * CostScale;
                sum += (BigInteger)Math.Abs(xQ - tQ) * weightQ[e];
            }
            return sum;
        }
    }
}
