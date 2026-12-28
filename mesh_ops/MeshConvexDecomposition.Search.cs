// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshConvexDecomposition
    {
        // Deterministic SplitMix64 PRNG (thread-local / per-search, zero shared state).
        struct DeterministicRng
        {
            ulong state;
            public DeterministicRng(ulong seed) { state = seed == 0 ? 0x9E3779B97F4A7C15UL : seed; }
            public ulong NextU64()
            {
                ulong z = (state += 0x9E3779B97F4A7C15UL);
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                return z ^ (z >> 31);
            }
            public int NextInt(int bound) => bound <= 1 ? 0 : (int)(NextU64() % (ulong)bound);
        }

        // Build deterministic candidate plane list for a piece along its frame axes (plus concave-edge planes in Auto mode).
        static List<CuttingPlane> BuildCandidatePlanes(
            DMesh3 pieceMesh,
            ProbePiece probe,
            Vector3d a0, Vector3d a1, Vector3d a2,
            int planesPerAxis,
            double refScale,
            bool includeConcaveEdges)
        {
            var planes = new List<CuttingPlane>(3 * planesPerAxis + 12);
            Vector3d[] axes = { a0, a1, a2 };
            int m = Math.Max(2, planesPerAxis);

            for (int ai = 0; ai < 3; ++ai) {
                Vector3d n = axes[ai];
                double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                for (int vi = 0; vi < probe.Vertices.Count; ++vi) {
                    double d = probe.Vertices[vi].Dot(n);
                    if (d < minP) minP = d;
                    if (d > maxP) maxP = d;
                }
                double span = maxP - minP;
                if (span <= 1e-12 * refScale)
                    continue;
                double step = span / (m + 1);
                for (int k = 1; k <= m; ++k) {
                    double off = minP + k * step;
                    planes.Add(new CuttingPlane(n, off, step, isConcaveEdge: false));
                }
            }

            if (includeConcaveEdges && pieceMesh != null) {
                var concave = ExtractConcaveEdgePlanes(pieceMesh, refScale, maxPlanes: 12);
                const double cos2Deg = 0.9993908270190958;
                double offTol = 1e-3 * refScale;
                for (int i = 0; i < concave.Count; ++i) {
                    CuttingPlane cp = concave[i];
                    // Ensure plane strictly separates probe vertices
                    double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                    for (int vi = 0; vi < probe.Vertices.Count; ++vi) {
                        double d = probe.Vertices[vi].Dot(cp.Normal);
                        if (d < minP) minP = d;
                        if (d > maxP) maxP = d;
                    }
                    double span = maxP - minP;
                    if (cp.Offset <= minP + 1e-6 * span || cp.Offset >= maxP - 1e-6 * span)
                        continue;

                    bool dup = false;
                    for (int j = 0; j < planes.Count; ++j) {
                        CuttingPlane ex = planes[j];
                        double dot = ex.Normal.Dot(cp.Normal);
                        if ((dot >= cos2Deg && Math.Abs(ex.Offset - cp.Offset) <= offTol) ||
                            (dot <= -cos2Deg && Math.Abs(ex.Offset + cp.Offset) <= offTol)) {
                            dup = true;
                            break;
                        }
                    }
                    if (!dup)
                        planes.Add(new CuttingPlane(cp.Normal, cp.Offset, Math.Max(0.02 * span, 1e-4 * refScale), isConcaveEdge: true, voidSide: cp.VoidSide));
                }
            }

            return planes;
        }

        // Weight of the total excess volume in the search score. The worst concavity alone stays flat over the few cuts the
        // search looks ahead (a ring keeps its hole's depth until it is cut several times); then rounding-size differences
        // decided, and the search peeled off thin wafers until a budget ran out. The total excess falls with every useful cut.
        // The worst concavity keeps a small weight: it is direction 1 only, which on a thin plate is half the thickness and so
        // rewards slicing the plate thinner. Weights from 0.15 to 0.4 give the same successes on the design sample (#3130).
        const double ExcessVolumeWeight = 2.0;
        const double ConcavityWeight = 0.2;

        // Hull diameter of the input in the working frame, the unit of the tie breakers. (ReferenceScale is in the caller's units.)
        double searchScale;

        // Tie breakers, fractions of searchScale. On a plate with a grid of holes no single cut lowers the total excess, since a hole
        // cut in half still leaves its full excess, so useful cuts tie with useless ones. The summed hull area grows by twice the
        // section of a cut: short cuts win over slicing the plate into layers. The balance (sum of squared volume shares) wins over
        // peeling off strips. Balances from 0.02 to 0.1 solve the whole design sample, smaller ones lose single inputs (#3130).
        const double CutAreaWeight = 0.01;
        const double BalanceWeight = 0.03;

        // The radius of the ball that has the volume by which the hulls exceed the pieces, weighted, plus the tie breakers.
        double CutTerm(IReadOnlyList<ProbePiece> pieces)
        {
            double sum = 0.0, area = 0.0, vol = 0.0, vol2 = 0.0;
            for (int i = 0; i < pieces.Count; ++i) {
                sum += pieces[i].ExcessVolume;
                area += pieces[i].HullArea;
                vol += pieces[i].Volume;
                vol2 += pieces[i].Volume * pieces[i].Volume;
            }
            return ExcessVolumeWeight * DeterministicCbrt(3.0 * sum / (4.0 * Math.PI)) + CutAreaWeight * area / searchScale
                + (vol > 0.0 ? BalanceWeight * searchScale * (vol2 / (vol * vol)) : 0.0);
        }

        sealed class MctsNode
        {
            public readonly MctsNode Parent;
            public readonly CuttingPlane PlaneFromParent;
            public readonly List<ProbePiece> Pieces;
            public readonly double[] Concavities;
            public readonly int WorstIdx;
            public readonly int Depth;
            public readonly List<CuttingPlane> UntriedPlanes;
            public readonly List<MctsNode> Children = new List<MctsNode>();
            public int Visits;
            public double BestScore = double.NegativeInfinity;
            public double SumScore;
            public bool HasCachedTerminalScore;
            public double CachedTerminalScore;
            public List<CuttingPlane> BestPlan;   // (children of the root) all cuts of the best state found below

            public MctsNode(
                MctsNode parent, CuttingPlane planeFromParent,
                List<ProbePiece> pieces, double[] concavities,
                int depth, List<CuttingPlane> untriedPlanes)
            {
                Parent = parent;
                PlaneFromParent = planeFromParent;
                Pieces = pieces;
                Concavities = concavities;
                Depth = depth;
                UntriedPlanes = untriedPlanes;

                int wi = 0;
                double wc = -1.0;
                for (int i = 0; i < concavities.Length; ++i) {
                    if (concavities[i] > wc) {
                        wc = concavities[i];
                        wi = i;
                    }
                }
                WorstIdx = wi;
            }
        }

        // Returns ranked candidate planes (best first) for Tier-2 committed cutting with fallback.
        List<CuttingPlane> SearchRankedPlanes(
            DMesh3 pieceMesh,
            ProbePiece probe,
            double probeConcavity,
            Vector3d a0, Vector3d a1, Vector3d a2,
            double tauWork,
            double refScale,
            int pieceDepth,
            out bool cancelled)
        {
            cancelled = false;
            bool includeConcave = PlaneSearchMode == ConvexPlaneSearchMode.Auto;
            var candidates = BuildCandidatePlanes(pieceMesh, probe, a0, a1, a2, CandidatePlanesPerAxis, refScale, includeConcave);
            if (candidates.Count == 0)
                return candidates;

            if (SearchStrategy == ConvexSearchStrategy.Greedy || MctsIterations <= 0 || MctsMaxDepth <= 1)
                return SearchGreedyRanked(probe, candidates, tauWork, out cancelled);

            return SearchMctsRanked(probe, probeConcavity, candidates, a0, a1, a2, tauWork, refScale, pieceDepth, out cancelled);
        }

        List<CuttingPlane> SearchGreedyRanked(
            ProbePiece probe, List<CuttingPlane> candidates, double tauWork, out bool cancelled)
        {
            cancelled = false;
            int n = candidates.Count;
            var scores = new double[n];
            var valid = new bool[n];
            int sampleN = Math.Min(SamplePointCount, 512);
            int cancelHit = 0;
            StageProgressReporter rep = activeProgress;
            string splitStage = rep != null ? ProgressStageName("split") : null;

            void EvalOne(int i)
            {
                if (Volatile.Read(ref cancelHit) != 0 || IsCancelled()) { Interlocked.Exchange(ref cancelHit, 1); return; }
                CuttingPlane cp = candidates[i];
                if (!SplitProbe(probe, cp.Normal, cp.Offset, out ProbePiece neg, out ProbePiece pos)) {
                    scores[i] = double.PositiveInfinity;
                    return;
                }
                double cNeg = ComputeProbeConcavity(neg, VolumeWeight, sampleN, computeHb: true).Concavity;
                double cPos = ComputeProbeConcavity(pos, VolumeWeight, sampleN, computeHb: true).Concavity;
                // Secondary balance term breaks exact ties deterministically (CoACD / V-HACD)
                double balance = Math.Abs(neg.Volume - pos.Volume) / Math.Max(1e-18, neg.Volume + pos.Volume);
                scores[i] = ConcavityWeight * Math.Max(cNeg, cPos) + CutTerm(new[] { neg, pos }) + 1e-4 * tauWork * balance;
                valid[i] = true;
                if (rep != null) {
                    rep.ReportIndeterminate(splitStage, Volatile.Read(ref splitProgressCount));
                    if (IsCancelled()) Interlocked.Exchange(ref cancelHit, 1);
                }
            }

            if (ShouldRunParallel(n))
                gParallel.ForEach(Interval1i.Range(n), EvalOne);
            else {
                for (int i = 0; i < n; ++i) {
                    EvalOne(i);
                    if (Volatile.Read(ref cancelHit) != 0) break;
                }
            }

            if (Volatile.Read(ref cancelHit) != 0 || IsCancelled()) {
                cancelled = true;
                return new List<CuttingPlane>();
            }

            var order = new List<int>(n);
            for (int i = 0; i < n; ++i)
                if (valid[i]) order.Add(i);
            order.Sort((i, j) => {
                int c = scores[i].CompareTo(scores[j]);
                return c != 0 ? c : i.CompareTo(j);
            });

            var ranked = new List<CuttingPlane>(order.Count);
            for (int k = 0; k < order.Count; ++k)
                ranked.Add(candidates[order[k]]);

            // Refine the top candidate within its local neighborhood.
            if (ranked.Count > 0 && RefinementIterations > 0) {
                CuttingPlane refined = RefinePlane(probe, ranked[0], tauWork, sampleN, out bool refCancel);
                if (refCancel) {
                    cancelled = true;
                    return new List<CuttingPlane>();
                }
                if (!refined.Equals(ranked[0]))
                    ranked.Insert(0, refined);
            }
            return ranked;
        }

        // CoACD Algorithm 2: MCTS with deterministic SplitMix64 expansion order, scale-invariant UCB,
        // and early-solve bonus. Root candidate screening runs in parallel into indexed arrays,
        // followed by deterministic sequential MCTS so MaxThreads == 1 and MaxThreads == 0 stay bit-identical.
        List<CuttingPlane> SearchMctsRanked(
            ProbePiece rootProbe,
            double rootConc,
            List<CuttingPlane> rootCandidates,
            Vector3d a0, Vector3d a1, Vector3d a2,
            double tauWork,
            double refScale,
            int pieceDepth,
            out bool cancelled)
        {
            cancelled = false;
            int nRoot = rootCandidates.Count;
            bool isLarge = rootProbe.Tris.Count > 1500;
            int rolloutSamples = Math.Min(SamplePointCount, isLarge ? 64 : 128);

            // Step 1: Screen all root candidates in parallel (deterministic indexed arrays).
            var rootValid = new bool[nRoot];
            var rootParts = new List<ProbePiece>[nRoot];
            var rootConcs = new double[nRoot][];
            var rootImmediate = new double[nRoot];
            int cancelHit = 0;
            StageProgressReporter rep = activeProgress;
            string splitStage = rep != null ? ProgressStageName("split") : null;

            void EvalRoot(int i)
            {
                if (Volatile.Read(ref cancelHit) != 0 || IsCancelled()) { Interlocked.Exchange(ref cancelHit, 1); return; }
                CuttingPlane cp = rootCandidates[i];
                if (!SplitProbeMulti(rootProbe, cp.Normal, cp.Offset, out List<ProbePiece> parts))
                    return;
                var cs = new double[parts.Count];
                double mx = 0.0;
                for (int pi = 0; pi < parts.Count; ++pi) {
                    double c = parts[pi].SearchConcavity(VolumeWeight, rolloutSamples);
                    cs[pi] = c;
                    if (c > mx) mx = c;
                }
                rootParts[i] = parts;
                rootConcs[i] = cs;
                rootImmediate[i] = ConcavityWeight * mx + CutTerm(parts);
                rootValid[i] = true;
                if (rep != null) {
                    rep.ReportIndeterminate(splitStage, Volatile.Read(ref splitProgressCount));
                    if (IsCancelled()) Interlocked.Exchange(ref cancelHit, 1);
                }
            }

            if (ShouldRunParallel(nRoot))
                gParallel.ForEach(Interval1i.Range(nRoot), EvalRoot);
            else {
                for (int i = 0; i < nRoot; ++i) {
                    EvalRoot(i);
                    if (Volatile.Read(ref cancelHit) != 0) break;
                }
            }

            if (Volatile.Read(ref cancelHit) != 0 || IsCancelled()) {
                cancelled = true;
                return new List<CuttingPlane>();
            }

            // Build deterministic root order keeping ALL concave-edge planes plus up to 6 (4 on large meshes) best planes per frame axis.
            var validIdx = new List<int>(nRoot);
            for (int i = 0; i < nRoot; ++i)
                if (rootValid[i]) validIdx.Add(i);
            if (validIdx.Count == 0)
                return new List<CuttingPlane>();

            validIdx.Sort((i, j) => {
                double si = rootImmediate[i] - (rootCandidates[i].IsConcaveEdge ? 0.05 * tauWork : 0.0);
                double sj = rootImmediate[j] - (rootCandidates[j].IsConcaveEdge ? 0.05 * tauWork : 0.0);
                int c = si.CompareTo(sj);
                return c != 0 ? c : i.CompareTo(j);
            });

            int maxKeepCap = isLarge ? 18 : 30;
            int perAxisCap = isLarge ? 4 : 6;
            int maxKeep = Math.Min(validIdx.Count, maxKeepCap);
            var selectedIdx = new List<int>(maxKeep);
            var picked = new HashSet<int>();
            // 0. A single cut that solves the piece. Up to 12 planes come from concave edges (step 1), so a large piece has 6 places left for the
            // three axes, and on a perforated disc the one cut that is enough got none. Tried is the best plane of each axis that looks solved.
            int tried = 0;
            for (int k = 0; k < validIdx.Count && tried != 7; ++k) {
                int idx = validIdx[k];
                int axis = 1 << ClosestAxisIndex(rootCandidates[idx].Normal, new[] { a0, a1, a2 });
                if ((tried & axis) != 0 || rootConcs[idx][FindWorst(rootConcs[idx])] > tauWork)
                    continue;
                tried |= axis;
                if (!FindUnsolved(rootParts[idx], (double[])rootConcs[idx].Clone(), tauWork, rolloutSamples) && picked.Add(idx))
                    selectedIdx.Add(idx);
            }
            // 1. Always keep every valid concave-edge plane.
            for (int k = 0; k < validIdx.Count && selectedIdx.Count < maxKeep; ++k) {
                int idx = validIdx[k];
                if (rootCandidates[idx].IsConcaveEdge && picked.Add(idx))
                    selectedIdx.Add(idx);
            }
            // 2. Keep best planes per frame axis so no axis is starved by 1-step greedy Rv.
            Vector3d[] frameAxes = { a0, a1, a2 };
            var axisCount = new int[3];
            for (int k = 0; k < validIdx.Count && selectedIdx.Count < maxKeep; ++k) {
                int idx = validIdx[k];
                if (picked.Contains(idx) || rootCandidates[idx].IsConcaveEdge) continue;
                int ai = ClosestAxisIndex(rootCandidates[idx].Normal, frameAxes);
                if (axisCount[ai] < perAxisCap && picked.Add(idx)) {
                    axisCount[ai]++;
                    selectedIdx.Add(idx);
                }
            }
            // 3. Fill any remaining slots in sorted order.
            for (int k = 0; k < validIdx.Count && selectedIdx.Count < maxKeep; ++k) {
                int idx = validIdx[k];
                if (picked.Add(idx))
                    selectedIdx.Add(idx);
            }

            selectedIdx.Sort((i, j) => {
                double si = rootImmediate[i] - (rootCandidates[i].IsConcaveEdge ? 0.05 * tauWork : 0.0);
                double sj = rootImmediate[j] - (rootCandidates[j].IsConcaveEdge ? 0.05 * tauWork : 0.0);
                int c = si.CompareTo(sj);
                return c != 0 ? c : i.CompareTo(j);
            });

            int keepRoot = selectedIdx.Count;
            var rootUntried = new List<CuttingPlane>(keepRoot);
            var rootCache = new Dictionary<CuttingPlane, int>(keepRoot);
            for (int k = 0; k < keepRoot; ++k) {
                int idx = selectedIdx[k];
                CuttingPlane cp = rootCandidates[idx];
                rootUntried.Add(cp);
                rootCache[cp] = idx;
            }

            // Reverse so popping from end picks best candidates first.
            rootUntried.Reverse();

            var root = new MctsNode(
                null, default(CuttingPlane),
                new List<ProbePiece> { rootProbe },
                new[] { rootConc },
                0,
                rootUntried);

            int maxDepth = Math.Max(1, MctsMaxDepth);

            // The root is known to be too concave. If its own samples miss that, those of its parts do as well, and every cut that
            // changes nothing would count as solved: ask for a clearly smaller measured value than the root's.
            const double ClearlySmaller = 0.95;
            double rootMeasured = ComputeProbeConcavity(rootProbe, VolumeWeight, Math.Max(rolloutSamples, SamplePointCount),
                computeHb: true, computeDir2: true, maxCutoff: tauWork / ClearlySmaller).Concavity;
            double solvedLimit = Math.Min(tauWork, ClearlySmaller * rootMeasured);
            int maxIters = Math.Max(keepRoot, MctsIterations);
            if (rootProbe.Tris.Count > 2000)
                maxIters = Math.Min(maxIters, Math.Max(keepRoot, 48));
            double ucbC = 0.2 * Math.Max(tauWork, 1e-6 * refScale);
            var rng = new DeterministicRng((ulong)(0x517cc1b727220a95UL ^ (uint)(pieceDepth * 7919 + nRoot)));
            bool depth1Solved = false;

            for (int iter = 0; iter < maxIters; ++iter) {
                if (IsCancelled()) {
                    cancelled = true;
                    return new List<CuttingPlane>();
                }
                if (depth1Solved && iter >= keepRoot)
                    break;

                // TreePolicy: descend via UCB until reaching a node with untried planes or maxDepth.
                MctsNode cur = root;
                while (cur.Depth < maxDepth && cur.Concavities[cur.WorstIdx] > tauWork) {
                    if (cur.UntriedPlanes.Count > 0) {
                        int pick;
                        CuttingPlane cp;
                        if (cur == root) {
                            pick = cur.UntriedPlanes.Count - 1;
                            cp = cur.UntriedPlanes[pick];
                            cur.UntriedPlanes.RemoveAt(pick);
                        } else {
                            pick = rng.NextInt(cur.UntriedPlanes.Count);
                            cp = cur.UntriedPlanes[pick];
                            cur.UntriedPlanes.RemoveAt(pick);
                        }

                        ProbePiece target = cur.Pieces[cur.WorstIdx];
                        List<ProbePiece> splitParts;
                        double[] splitConcs;
                        if (cur == root && rootCache.TryGetValue(cp, out int rIdx)) {
                            splitParts = rootParts[rIdx];
                            splitConcs = rootConcs[rIdx];
                        } else {
                            splitParts = target.SplitCached(cp);
                            if (splitParts == null)
                                continue;
                            splitConcs = new double[splitParts.Count];
                            for (int pi = 0; pi < splitParts.Count; ++pi)
                                splitConcs[pi] = splitParts[pi].SearchConcavity(VolumeWeight, rolloutSamples);
                        }

                        var childPieces = new List<ProbePiece>(cur.Pieces.Count - 1 + splitParts.Count);
                        var childConcs = new double[cur.Pieces.Count - 1 + splitParts.Count];
                        int dst = 0;
                        for (int i = 0; i < cur.Pieces.Count; ++i) {
                            if (i == cur.WorstIdx) continue;
                            childPieces.Add(cur.Pieces[i]);
                            childConcs[dst++] = cur.Concavities[i];
                        }
                        for (int pi = 0; pi < splitParts.Count; ++pi) {
                            childPieces.Add(splitParts[pi]);
                            childConcs[dst++] = splitConcs[pi];
                        }

                        if (childConcs[FindWorst(childConcs)] <= tauWork)
                            FindUnsolved(childPieces, childConcs, tauWork, rolloutSamples);

                        int newDepth = cur.Depth + 1;
                        var nextUntried = newDepth < maxDepth
                            ? BuildRolloutCandidates(childPieces[FindWorst(childConcs)], frameAxes, rootCandidates, refScale)
                            : new List<CuttingPlane>();
                        var child = new MctsNode(cur, cp, childPieces, childConcs, newDepth, nextUntried);
                        cur.Children.Add(child);
                        cur = child;
                        break;
                    }

                    if (cur.Children.Count == 0)
                        break;

                    // Select best child via UCB1 with max-value tracking (CoACD Algorithm 2).
                    double logN = g3.CoreMathPort.CoreMath.Log(Math.Max(1, cur.Visits));
                    MctsNode bestChild = cur.Children[0];
                    double bestUcb = double.NegativeInfinity;
                    for (int ci = 0; ci < cur.Children.Count; ++ci) {
                        MctsNode ch = cur.Children[ci];
                        double q = ch.BestScore;
                        double ucb = q + ucbC * Math.Sqrt(logN / Math.Max(1, ch.Visits));
                        if (ucb > bestUcb) {
                            bestUcb = ucb;
                            bestChild = ch;
                        }
                    }
                    cur = bestChild;
                }

                // DefaultPolicy: fast greedy look-ahead rollout to maxDepth using Dir1 + Rv.
                MctsNode rolledLeaf = cur;
                double score = RolloutScore(cur, maxDepth, frameAxes, rootCandidates, tauWork, solvedLimit, refScale, rolloutSamples, out List<CuttingPlane> plan);
                if (rolledLeaf.Depth == 1 && score > 0.0)
                    depth1Solved = true;

                // Backup (CoACD Algorithm 2: max value backup + visit count).
                while (cur != null) {
                    if (cur.Parent != null) {
                        plan.Add(cur.PlaneFromParent);
                        if (cur.Depth == 1 && score > cur.BestScore)
                            cur.BestPlan = plan;
                    }
                    cur.Visits++;
                    cur.SumScore += score;
                    if (score > cur.BestScore)
                        cur.BestScore = score;
                    cur = cur.Parent;
                }
            }

            // Rank root children by BestScore descending (tie-break by immediate concavity).
            root.Children.Sort((a, b) => {
                int c = b.BestScore.CompareTo(a.BestScore);
                if (c != 0) return c;
                double ma = a.Concavities[a.WorstIdx];
                double mb = b.Concavities[b.WorstIdx];
                c = ma.CompareTo(mb);
                if (c != 0) return c;
                return a.PlaneFromParent.Offset.CompareTo(b.PlaneFromParent.Offset);
            });

            var ranked = new List<CuttingPlane>(root.Children.Count + validIdx.Count);
            var added = new HashSet<CuttingPlane>();

            // The cuts of a solved plan come in no useful order. If the first one takes off a sliver, the same plan is found again after it,
            // and the search cuts slivers until MaxDepth. Then the cut of the plan that helps most on its own is made first. (Only then:
            // the later cuts of a plan are meant for one piece, and through the whole they can make more pieces.)
            if (root.Children.Count > 0 && root.Children[0].BestScore > 0.0 && root.Children[0].BestPlan.Count > 1
                && LargestShare(root.Children[0].Pieces) > 1.0 - MinSeparatedShare) {
                double best = double.PositiveInfinity;
                CuttingPlane bestPlane = root.Children[0].PlaneFromParent;
                foreach (CuttingPlane cp in root.Children[0].BestPlan) {
                    List<ProbePiece> parts = rootCache.TryGetValue(cp, out int ri) ? rootParts[ri] : rootProbe.SplitCached(cp);
                    if (parts == null)
                        continue;
                    double mx = 0.0;
                    for (int i = 0; i < parts.Count; ++i)
                        mx = Math.Max(mx, parts[i].SearchConcavity(VolumeWeight, rolloutSamples));
                    double immediate = ConcavityWeight * mx + CutTerm(parts);
                    if (immediate < best) {
                        best = immediate;
                        bestPlane = cp;
                    }
                }
                added.Add(bestPlane);
                ranked.Add(bestPlane);
            }
            for (int i = 0; i < root.Children.Count; ++i) {
                CuttingPlane cp = root.Children[i].PlaneFromParent;
                if (added.Add(cp))
                    ranked.Add(cp);
            }
            for (int i = 0; i < validIdx.Count; ++i) {
                CuttingPlane cp = rootCandidates[validIdx[i]];
                if (added.Add(cp))
                    ranked.Add(cp);
            }

            // Ternary plane refinement on the winning cut (skip exact concave-edge planes and early-solved MCTS winners).
            bool earlySolved = root.Children.Count > 0 && root.Children[0].BestScore > 0.0;
            if (ranked.Count > 0 && RefinementIterations > 0 && !ranked[0].IsConcaveEdge && !earlySolved) {
                int refSamples = Math.Min(SamplePointCount, 512);
                CuttingPlane refined = RefinePlane(rootProbe, ranked[0], tauWork, refSamples, out bool refCancel);
                if (refCancel) {
                    cancelled = true;
                    return new List<CuttingPlane>();
                }
                if (!refined.Equals(ranked[0]))
                    ranked.Insert(0, refined);
            }
            return ranked;
        }

        static int ClosestAxisIndex(Vector3d n, Vector3d[] axes)
        {
            double d0 = Math.Abs(n.Dot(axes[0]));
            double d1 = Math.Abs(n.Dot(axes[1]));
            double d2 = Math.Abs(n.Dot(axes[2]));
            return d0 >= d1 && d0 >= d2 ? 0 : (d1 >= d2 ? 1 : 2);
        }

        static List<CuttingPlane> BuildRolloutCandidates(
            ProbePiece target, Vector3d[] frameAxes, List<CuttingPlane> rootCandidates, double refScale)
        {
            var list = new List<CuttingPlane>(12);
            // Mid-planes plus quarter-planes along the 3 frame axes
            for (int ai = 0; ai < 3; ++ai) {
                Vector3d n = frameAxes[ai];
                double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                for (int vi = 0; vi < target.Vertices.Count; ++vi) {
                    double d = target.Vertices[vi].Dot(n);
                    if (d < minP) minP = d;
                    if (d > maxP) maxP = d;
                }
                double span = maxP - minP;
                if (span <= 1e-9 * refScale) continue;
                list.Add(new CuttingPlane(n, minP + 0.5 * span, 0.25 * span));
                list.Add(new CuttingPlane(n, minP + 0.25 * span, 0.25 * span));
                list.Add(new CuttingPlane(n, minP + 0.75 * span, 0.25 * span));
            }
            // Carry over concave-edge planes from root that still strictly split this piece
            for (int i = 0; i < rootCandidates.Count; ++i) {
                CuttingPlane cp = rootCandidates[i];
                if (!cp.IsConcaveEdge) continue;
                double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                for (int vi = 0; vi < target.Vertices.Count; ++vi) {
                    double d = target.Vertices[vi].Dot(cp.Normal);
                    if (d < minP) minP = d;
                    if (d > maxP) maxP = d;
                }
                double span = maxP - minP;
                if (cp.Offset > minP + 1e-5 * span && cp.Offset < maxP - 1e-5 * span)
                    list.Add(cp);
            }
            return list;
        }

        // The pieces look solved in direction 1: measures them in both directions until one is above the limit, and puts that value into
        // `concs`. First with the few samples of the rollouts, which reject most, then with all: the few miss the holes of a plate, and
        // then every cut that only makes it thinner counts as solved. Without this step the look-ahead at a tube with walls thinner than
        // the limit ended after one cut, and the search could not see that cutting along the tube helps.
        // False: every piece is within the limit, `concs` has the full values.
        bool FindUnsolved(List<ProbePiece> pieces, IList<double> concs, double tauWork, int sampleN)
        {
            for (int i = 0; i < pieces.Count; ++i) {
                double c = pieces[i].TwoSidedConcavity(VolumeWeight, sampleN);
                if (c > tauWork) {
                    concs[i] = c;
                    return true;
                }
            }
            int samples = Math.Max(sampleN, SamplePointCount);
            for (int i = 0; i < pieces.Count; ++i) {
                double c = pieces[i].ConfirmedConcavity(VolumeWeight, samples, tauWork);
                if (c > tauWork) {
                    concs[i] = c;
                    return true;
                }
            }
            for (int i = 0; i < pieces.Count; ++i)
                concs[i] = Math.Max(concs[i], Math.Max(pieces[i].TwoSidedConcavity(VolumeWeight, sampleN), pieces[i].ConfirmedConcavity(VolumeWeight, samples, tauWork)));
            return false;
        }

        double RolloutScore(
            MctsNode start, int maxDepth, Vector3d[] frameAxes, List<CuttingPlane> rootCandidates,
            double tauWork, double solvedLimit, double refScale, int sampleN, out List<CuttingPlane> plan)
        {
            plan = new List<CuttingPlane>();
            bool isTerminalStart = start.Depth >= maxDepth || start.Concavities[start.WorstIdx] <= tauWork;
            if (isTerminalStart && start.HasCachedTerminalScore)
                return start.CachedTerminalScore;

            var pieces = new List<ProbePiece>(start.Pieces);
            var concs = new List<double>(start.Concavities);
            int splitsUsed = start.Depth;

            while (splitsUsed < maxDepth) {
                int wi = FindWorst(concs);
                if (concs[wi] <= tauWork) {
                    if (!FindUnsolved(pieces, concs, tauWork, sampleN))
                        break;
                    wi = FindWorst(concs);
                }
                ProbePiece target = pieces[wi];
                var rollPlanes = new List<CuttingPlane>(4);
                for (int ai = 0; ai < 3; ++ai) {
                    Vector3d n = frameAxes[ai];
                    double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                    for (int vi = 0; vi < target.Vertices.Count; ++vi) {
                        double d = target.Vertices[vi].Dot(n);
                        if (d < minP) minP = d;
                        if (d > maxP) maxP = d;
                    }
                    double span = maxP - minP;
                    if (span <= 1e-9 * refScale) continue;
                    rollPlanes.Add(new CuttingPlane(n, minP + 0.5 * span, 0.25 * span));
                }
                // Include at most 1 top concave-edge plane in fast rollouts (4 planes max).
                for (int i = 0; i < rootCandidates.Count; ++i) {
                    CuttingPlane cp = rootCandidates[i];
                    if (!cp.IsConcaveEdge) continue;
                    double minP = double.PositiveInfinity, maxP = double.NegativeInfinity;
                    for (int vi = 0; vi < target.Vertices.Count; ++vi) {
                        double d = target.Vertices[vi].Dot(cp.Normal);
                        if (d < minP) minP = d;
                        if (d > maxP) maxP = d;
                    }
                    double span = maxP - minP;
                    if (cp.Offset > minP + 1e-5 * span && cp.Offset < maxP - 1e-5 * span) {
                        rollPlanes.Add(cp);
                        break;
                    }
                }

                double bestMax = double.PositiveInfinity;
                List<ProbePiece> bestParts = null;
                double[] bestConcs = null;
                CuttingPlane bestCut = default(CuttingPlane);
                for (int i = 0; i < rollPlanes.Count; ++i) {
                    CuttingPlane cp = rollPlanes[i];
                    List<ProbePiece> sp = target.SplitCached(cp);
                    if (sp == null)
                        continue;
                    var sc = new double[sp.Count];
                    double mx = 0.0;
                    bool pruned = false;
                    for (int pi = 0; pi < sp.Count; ++pi) {
                        double c = sp[pi].SearchConcavity(VolumeWeight, sampleN, bestMax / ConcavityWeight);
                        sc[pi] = c;
                        if (c > mx) mx = c;
                        if (ConcavityWeight * mx >= bestMax) {
                            pruned = true;
                            break;
                        }
                    }
                    if (!pruned)
                        mx = ConcavityWeight * mx + CutTerm(sp);
                    if (!pruned && mx < bestMax) {
                        bestMax = mx;
                        bestParts = sp;
                        bestConcs = sc;
                        bestCut = cp;
                    }
                }
                if (bestParts == null)
                    break;

                plan.Add(bestCut);
                pieces[wi] = bestParts[0];
                concs[wi] = bestConcs[0];
                for (int pi = 1; pi < bestParts.Count; ++pi) {
                    pieces.Add(bestParts[pi]);
                    concs.Add(bestConcs[pi]);
                }
                splitsUsed++;
            }

            double worst = concs[FindWorst(concs)];
            if (worst <= tauWork) {
                FindUnsolved(pieces, concs, tauWork, sampleN);
                worst = concs[FindWorst(concs)];
            }

            // Among solved states (positive score) fewer cuts come first, then fewer pieces, then the margin. The pieces that one cut makes on
            // one side (the tips of a row of bumps) often merge again, so they count less than a cut. With the margin first, cutting off a
            // sliver before the same useful cuts could win, again and again until MaxDepth.
            double unit = Math.Max(tauWork, 1e-6 * refScale);
            double result = worst <= solvedLimit
                ? unit * (maxDepth - splitsUsed + 1.0 / (1 + pieces.Count)) - 1e-9 * worst
                : -ConcavityWeight * worst - 0.01 * unit * splitsUsed - CutTerm(pieces);
            if (isTerminalStart) {
                start.CachedTerminalScore = result;
                start.HasCachedTerminalScore = true;
            }
            return result;
        }

        // Ternary search refinement around the winning plane offset within [d - step, d + step].
        CuttingPlane RefinePlane(ProbePiece probe, CuttingPlane seed, double tauWork, int sampleN, out bool cancelled)
        {
            cancelled = false;
            if (seed.StepSize <= 0.0 || seed.IsConcaveEdge)
                return seed;

            double lo = seed.Offset - seed.StepSize;
            double hi = seed.Offset + seed.StepSize;
            double bestOff = seed.Offset;
            double bestScore = EvalOffset(probe, seed.Normal, bestOff, tauWork, sampleN);

            for (int it = 0; it < RefinementIterations; ++it) {
                if (IsCancelled()) {
                    cancelled = true;
                    return seed;
                }
                double m1 = lo + (hi - lo) / 3.0;
                double m2 = hi - (hi - lo) / 3.0;
                double s1 = EvalOffset(probe, seed.Normal, m1, tauWork, sampleN);
                double s2 = EvalOffset(probe, seed.Normal, m2, tauWork, sampleN);
                if (s1 < bestScore) { bestScore = s1; bestOff = m1; }
                if (s2 < bestScore) { bestScore = s2; bestOff = m2; }
                if (s1 <= s2) hi = m2;
                else lo = m1;
            }
            return new CuttingPlane(seed.Normal, bestOff, seed.StepSize, seed.IsConcaveEdge);
        }

        double EvalOffset(ProbePiece probe, Vector3d normal, double offset, double tauWork, int sampleN)
        {
            if (!SplitProbe(probe, normal, offset, out ProbePiece neg, out ProbePiece pos))
                return double.PositiveInfinity;
            double cn = ComputeProbeConcavity(neg, VolumeWeight, sampleN, computeHb: true, computeDir2: false).Concavity;
            double cpv = ComputeProbeConcavity(pos, VolumeWeight, sampleN, computeHb: true, computeDir2: false).Concavity;
            double balance = Math.Abs(neg.Volume - pos.Volume) / Math.Max(1e-18, neg.Volume + pos.Volume);
            return ConcavityWeight * Math.Max(cn, cpv) + CutTerm(new[] { neg, pos }) + 1e-4 * tauWork * balance;
        }

        // The share of the volume that the largest piece has.
        static double LargestShare(List<ProbePiece> pieces)
        {
            double sum = 0.0, largest = 0.0;
            for (int i = 0; i < pieces.Count; ++i) {
                sum += pieces[i].Volume;
                largest = Math.Max(largest, pieces[i].Volume);
            }
            return sum > 0.0 ? largest / sum : 1.0;
        }

        static int FindWorst(IReadOnlyList<double> concs)
        {
            int wi = 0;
            double wc = -1.0;
            for (int i = 0; i < concs.Count; ++i) {
                if (concs[i] > wc) {
                    wc = concs[i];
                    wi = i;
                }
            }
            return wi;
        }
    }
}
