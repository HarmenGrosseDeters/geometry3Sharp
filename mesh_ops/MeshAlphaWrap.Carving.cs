// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        // ---- refinement and carving ----

        // (totals over all calls of refine_and_carve in one Compute(): the pinch refinement continues the refinement)
        long ticksIntersection, ticksTouch, ticksInsert, projectionFallbacks;
        long rule1, rule2, carved, rejected, rejected1, rejected2, popped;
        // successful insertions into this triangulation (the stars of the manifold step follow it)
        long insertions;
        int steiner;
        readonly List<int> removedCells = new List<int>(), addedCells = new List<int>();

        void reset_refinement_counts()
        {
            ticksIntersection = ticksTouch = ticksInsert = projectionFallbacks = 0;
            ticksCarve = ticksTrial = 0;
            split_phase(null);
            rule1 = rule2 = carved = rejected = rejected1 = rejected2 = popped = 0;
            insertions = 0;
            staleGates = requeuedGates = 0;
            steiner = 0;
        }

        // gates whose Phi(f) changed after they were queued (see refine_and_carve): dropped, queued again
        long staleGates, requeuedGates;

        // rounds: the main carving (most of the wrap's time); the carving after the pinch and quality points stays serial
        WrapStatus refine_and_carve(bool rounds = false)
        {
            long carveStart = Stopwatch.GetTimestamp();
            WrapStatus status = refine_and_carve_loop(rounds);
            ticksCarve += Stopwatch.GetTimestamp() - carveStart;
            return status;
        }

        WrapStatus refine_and_carve_loop(bool rounds)
        {
            WrapStatus status = rounds ? carve_rounds() : carve_serial();
            // (as before the rounds: a cancelled carving leaves the counts of the last completed one)
            if (status != WrapStatus.Cancelled)
                report_carve_counts();
            return status;
        }

        WrapStatus carve_serial()
        {
            WrapStatus status = WrapStatus.Success;
            while (gates.Count > 0) {
                if ((++popped & 1023) == 0 && cancelled())
                    return WrapStatus.Cancelled;
                gates.Pop(out double key, out int c, out int i, out int stampC);
                if (!dt.IsCell(c) || dt.CellStamp(c) != stampC || label[c] != Inside)
                    continue;
                int n = dt.Neighbour(c, i);
                if (label_of(n) != Outside)
                    continue;
                // (traversable: only such gates are queued. Phi(f) also depends on the outside cell's circumcenter, and that
                // cell can have been replaced since the push while c was not: compute it again; a gate that is no longer
                // traversable is dropped, one whose radius changed goes back into the queue under its new key)
                Vector3d from, to;
                if (TraverseByEmptyBall) {
                    double r = facet_empty_ball(c, i, out from, out to);
                    if (!(r > alpha_at(c, i))) { staleGates++; continue; }
                    if (r != key) { requeuedGates++; gates.Push(r, c, i, stampC); continue; }
                } else {
                    dual_edge(c, i, out from, out to);
                }

                Vector3d steinerPoint;
                bool insert = false;
                int which = 0;
                long t0 = Stopwatch.GetTimestamp();
                bool crossing = rule_intersection(from, to, out steinerPoint);
                long t1 = Stopwatch.GetTimestamp();
                ticksIntersection += t1 - t0;
                bool touching = !crossing && cell_touches_input(c);
                ticksTouch += Stopwatch.GetTimestamp() - t1;
                if (crossing) {
                    insert = true; which = 1;
                } else if (touching) {
                    insert = rule_projection(c, i, to, out steinerPoint);
                    which = 2;
                    if (!insert) {
                        rejected++; rejected2++;
                        continue;       // keep the cell: the facet stays on the result
                    }
                }
                if (insert) {
                    if (steiner >= MaxSteinerPoints) {
                        status = WrapStatus.PointLimitReached;
                        break;
                    }
                    // (rejected: too close to a vertex, or outside the box; see the result check)
                    if (!insert_steiner(steinerPoint, c, which)) {
                        rejected++;
                        if (which == 1) rejected1++; else rejected2++;
                        continue;       // keep the cell: the facet stays on the result
                    }
                    if (which == 1) rule1++; else rule2++;
                    continue;
                }
                if (narrow_passage(c, i, from, to, out steinerPoint)) {
                    if (steiner >= MaxSteinerPoints) { status = WrapStatus.PointLimitReached; break; }
                    if (!insert_steiner(steinerPoint, c, 3)) { rejected++; rejected2++; } else rule2++;
                    continue;
                }
                // carve
                labelsManifold = false;
                label[c] = Outside;
                carved++;
                changedSinceTrial?.Add(c);
                touched?.Add(c);
                for (int j = 0; j < 4; ++j) {
                    int m = dt.Neighbour(c, j);
                    if (m >= 0 && label[m] == Inside)
                        push_gate(m, dt.FacetTo(m, c));
                }
            }
            return status;
        }

        void report_carve_counts()
        {
            Counts["steiner_points"] = steiner;
            if (staleGates > 0) Counts["gates_stale"] = staleGates;
            if (requeuedGates > 0) Counts["gates_requeued"] = requeuedGates;
            Counts["steiner_intersection"] = rule1;
            Counts["steiner_projection"] = rule2;
            // rule 2 points projected from the clamped end of the dual edge (the cell's circumcenter gave no point strictly
            // inside its circumsphere): no separation bound for these
            Counts["projection_fallbacks"] = projectionFallbacks;
            // rejected: their cells stay inside with the gate facet on the result, which can then come closer to the
            // input than the offset (a rule 1 rejection; never crossing it, the outside cell was checked) or reach the
            // box (then caught by the result check)
            Counts["rejected_points"] = rejected;
            Counts["rejected_rule1"] = rejected1;
            Counts["rejected_rule2"] = rejected2;
            Counts["carved_cells"] = carved;
            Counts["gates_popped"] = popped;
            Counts["cells"] = dt.CellCount;
            PhaseMilliseconds["wrap.intersection"] = ticksIntersection * 1000 / Stopwatch.Frequency;
            PhaseMilliseconds["wrap.touch"] = ticksTouch * 1000 / Stopwatch.Frequency;
            PhaseMilliseconds["wrap.insert"] = ticksInsert * 1000 / Stopwatch.Frequency;
        }

        // ---- round-based carving (Alpha Wrap 3.0 lever (B), docs/design/ALPHA_WRAP_ROUNDS.md) ----
        //
        // A round: pop up to min(RoundWindow, queue / RoundQueueDivisor) gates in heap order; evaluate them in parallel
        // against the triangulation at the start of the round (read only: no cache, counter or triangulation field is
        // written); keep in heap order each gate whose read set misses the write sets of the gates kept before it (the
        // others go back into the queue); assign the vertex and cell ids of the kept insertions serially in heap order and
        // apply them in parallel (disjoint cells); compute the new gates in parallel from the state after the round and push
        // them serially in heap order. The kept gates of a round give the state that the serial loop gives when it pops them
        // one after the other (the note's lemma), so the wrap's guarantees hold; the schedule and every write depend on the
        // state only, so the result is the same for every MaxThreads.

        const int GateDrop = 0, GateRequeue = 1, GateRejected = 2, GateInsert = 3, GateCarve = 4;
        // rounds smaller than this run in a plain loop (a constant: the result does not depend on it)
        const int MinParallelRound = 16;

        /// <summary> one gate of a round: its evaluation (read only), then what the round did with it </summary>
        internal sealed class RoundGate
        {
            public double Key; public int C, I, Stamp, N;
            public int Kind, Which;
            public double NewKey;
            public Vector3d P;
            public uint Seed;
            public bool Fallback;
            public long TicksIntersection, TicksTouch, TicksEval;
            public readonly Delaunay3.InsertPlan Plan = new Delaunay3.InsertPlan();
            // uncached initial-vertex distances computed in a parallel phase, written back serially
            public readonly List<(int vertex, double distance)> Distances = new List<(int, double)>();
            // the new gates after the round
            public readonly List<(double key, int c, int i)> Pushes = new List<(double, int, int)>();
            public void Reset(double key, int c, int i, int stamp, int n)
            {
                Key = key; C = c; I = i; Stamp = stamp; N = n;
                Kind = GateDrop; Which = 0; NewKey = 0; P = Vector3d.Zero; Fallback = false;
                TicksIntersection = TicksTouch = TicksEval = 0;
                Distances.Clear(); Pushes.Clear();
            }
        }

        readonly List<RoundGate> roundPool = new List<RoundGate>();
        readonly List<RoundGate> roundGates = new List<RoundGate>(), roundKept = new List<RoundGate>(), roundDeferred = new List<RoundGate>();
        // per cell: written by a kept gate of this round (roundMarkBits), the outside cell of a kept carving (roundOutsideBits),
        // the inside cell of a gate of this round (roundInnerBits), cleared by dirty word list per round
        ulong[] roundMarkBits = new ulong[0], roundOutsideBits = new ulong[0], roundInnerBits = new ulong[0];
        readonly List<int> dirtyMarkWords = new List<int>(), dirtyOutsideWords = new List<int>(), dirtyInnerWords = new List<int>();
        bool inParallelRound;
        WorkerTeam team;
        Action<int> evaluateBody, applyBody, pushBody;
        double roundMinSeparation;

        static bool bit_is_set(ulong[] bits, int c) { return (bits[c >> 6] & (1UL << (c & 63))) != 0; }
        static void bit_set(ulong[] bits, List<int> dirty, int c)
        {
            int w = c >> 6;
            ulong prev = bits[w];
            ulong mask = 1UL << (c & 63);
            if ((prev & mask) == 0) {
                if (prev == 0) dirty.Add(w);
                bits[w] = prev | mask;
            }
        }
        static void clear_bits(ulong[] bits, List<int> dirty)
        {
            for (int i = 0; i < dirty.Count; ++i) bits[dirty[i]] = 0;
            dirty.Clear();
        }

        // body(k) for k in [0, count): on the team unless one thread or a small round (the result is the same)
        void round_for(int count, Action<int> body)
        {
            if (team == null || count < MinParallelRound) {
                for (int k = 0; k < count; ++k) body(k);
                return;
            }
            inParallelRound = true;
            try {
                team.For(count, body);
            } finally {
                inParallelRound = false;
            }
        }

        WrapStatus carve_rounds()
        {
            if (evaluateBody == null) {
                evaluateBody = k => {
                    RoundGate g = roundGates[k];
                    g.Seed = unchecked(2463534242u ^ (uint)(k + 1) * 2654435761u);
                    evaluate_gate(g, g.Seed);
                };
                applyBody = k => apply_gate(roundKept[k]);
                pushBody = k => compute_pushes(roundKept[k]);
            }
            var rst = carve_rounds_loop();
            if (Reach) { ReachText = null; reach_report(); }
            return rst;
        }

        WrapStatus carve_rounds_loop()
        {
            WrapStatus status = WrapStatus.Success;
            roundMinSeparation = 1e-9 * alpha;
            long rounds = 0, largeRounds = 0, kept = 0, deferred = 0, sharedOutside = 0, limitMidRound = 0;
            try {
            while (gates.Count > 0 && status == WrapStatus.Success) {
                if (cancelled())
                    return WrapStatus.Cancelled;
                int words = (dt.MaxCellID + 63) >> 6;
                if (roundMarkBits.Length < words) {
                    int len = Math.Max(words, 2 * roundMarkBits.Length);
                    Array.Resize(ref roundMarkBits, len);
                    Array.Resize(ref roundOutsideBits, len);
                    Array.Resize(ref roundInnerBits, len);
                }
                roundKept.Clear(); roundDeferred.Clear();
                // 1. pop (the stale test of the serial loop, against the state at the start of the round). A gate whose inside
                // cell already has a gate in this round is deferred unevaluated: after that gate the cell is carved or
                // replaced in almost every case, and the deferred gate is then dropped as stale when it is popped again
                roundGates.Clear();
                int window = Math.Max(1, Math.Min(RoundWindow, gates.Count / Math.Max(1, RoundQueueDivisor)));
                ulong[] innerBits = roundInnerBits;
                for (int k = 0; k < window && gates.Count > 0; ++k) {
                    gates.Pop(out double key, out int c, out int i, out int stampC);
                    ++popped;
                    if (!dt.IsCell(c) || dt.CellStamp(c) != stampC || label[c] != Inside)
                        continue;
                    int n = dt.Neighbour(c, i);
                    if (label_of(n) != Outside)
                        continue;
                    if (roundPool.Count <= roundGates.Count + roundDeferred.Count) roundPool.Add(new RoundGate());
                    RoundGate g = roundPool[roundGates.Count + roundDeferred.Count];
                    g.Reset(key, c, i, stampC, n);
                    if (bit_is_set(innerBits, c)) {
                        roundDeferred.Add(g);
                        continue;
                    }
                    bit_set(innerBits, dirtyInnerWords, c);
                    roundGates.Add(g);
                }
                if (dirtyInnerWords.Count > 0)
                    clear_bits(innerBits, dirtyInnerWords);
                if (roundGates.Count == 0) {
                    // (only stale gates and none deferred: the first gate of a cell is never deferred at the pop)
                    continue;
                }
                rounds++;
                if (roundGates.Count >= MinParallelRound) largeRounds++;
                // 2. evaluate (read only)
                long te = Stopwatch.GetTimestamp();
                round_for(roundGates.Count, evaluateBody);
                te = Stopwatch.GetTimestamp() - te;
                // 3. select in heap order
                int keptInsertions = 0;
                bool rejectedInRound = false;
                long cpuEval = 0, cpuIntersection = 0, cpuTouch = 0;
                ulong[] markBits = roundMarkBits;
                ulong[] outBits = roundOutsideBits;
                bool anyMarked = false;
                for (int k = 0; k < roundGates.Count; ++k) {
                    RoundGate g = roundGates[k];
                    cpuEval += g.TicksEval; cpuIntersection += g.TicksIntersection; cpuTouch += g.TicksTouch;
                    bool clash = anyMarked && (bit_is_set(markBits, g.C) || (g.N >= 0 && bit_is_set(markBits, g.N)));
                    if (!clash && anyMarked && g.Kind == GateInsert) {
                        List<int> reads = g.Plan.Reads;
                        for (int r = 0, rn = reads.Count; r < rn; ++r) {
                            int q = reads[r];
                            Debug.Assert(q >= 0);
                            if ((markBits[q >> 6] & (1UL << (q & 63))) != 0) { clash = true; break; }
                        }
                    }
                    if (clash) { roundDeferred.Add(g); continue; }
                    if (g.Distances.Count > 0) {
                        for (int di = 0; di < g.Distances.Count; ++di) {
                            var vd = g.Distances[di];
                            vertexDistance[vd.vertex] = vd.distance;
                        }
                        g.Distances.Clear();
                    }
                    if (g.Fallback) projectionFallbacks++;
                    if (g.Kind == GateDrop) { staleGates++; continue; }
                    if (g.Kind == GateRequeue) { requeuedGates++; roundKept.Add(g); continue; }
                    if (g.Kind == GateRejected) { rejected++; rejected2++; continue; }
                    if (g.Kind == GateInsert) {
                        // (as the serial loop: the limit is checked when the rule decides to insert, before the triangulation
                        // can reject the point; this gate is consumed, the ones after it were not popped there)
                        if (steiner + keptInsertions >= MaxSteinerPoints) {
                            status = WrapStatus.PointLimitReached;
                            if (rejectedInRound && roundKept.Count > 0) limitMidRound++;
                            for (int j = k + 1; j < roundGates.Count; ++j)
                                roundDeferred.Add(roundGates[j]);
                            break;
                        }
                        if ((RejectInsertF != null && RejectInsertF(g.Which)) || g.Plan.Result != Delaunay3.InsertResult.Inserted) {
                            rejectedInRound = true;
                            rejected++;
                            if (g.Which == 1) rejected1++; else rejected2++;
                            continue;
                        }
                        keptInsertions++;
                        bit_set(markBits, dirtyMarkWords, g.C);
                        if (g.N >= 0) bit_set(markBits, dirtyMarkWords, g.N);
                        List<int> reads = g.Plan.Reads;
                        for (int r = 0, rn = reads.Count; r < rn; ++r)
                            bit_set(markBits, dirtyMarkWords, reads[r]);
                        anyMarked = true;
                        roundKept.Add(g);
                        continue;
                    }
                    // carve: writes label[c] only (n is read: it can be the outside cell of other gates of the round)
                    bit_set(markBits, dirtyMarkWords, g.C);
                    anyMarked = true;
                    if (g.N >= 0) {
                        int nw = g.N >> 6;
                        ulong nprev = outBits[nw];
                        ulong nmask = 1UL << (g.N & 63);
                        if ((nprev & nmask) != 0) sharedOutside++;
                        else {
                            if (nprev == 0) dirtyOutsideWords.Add(nw);
                            outBits[nw] = nprev | nmask;
                        }
                    }
                    roundKept.Add(g);
                }
                if (dirtyMarkWords.Count > 0) clear_bits(markBits, dirtyMarkWords);
                if (dirtyOutsideWords.Count > 0) clear_bits(outBits, dirtyOutsideWords);
                // (the evaluation's wall time, split by its CPU time, so that the parts add up to the phase as in the serial loop)
                if (cpuEval > 0) {
                    ticksIntersection += MathUtil.ToLongSaturating((double)te * cpuIntersection / cpuEval);
                    ticksTouch += MathUtil.ToLongSaturating((double)te * cpuTouch / cpuEval);
                }
                // 4. assign ids (serial, heap order), apply (parallel, disjoint)
                long t2 = Stopwatch.GetTimestamp();
                bool anyWrite = false;
                if (ValidateRounds) {
                    anyWrite = replay_round();
                } else {
                    foreach (RoundGate g in roundKept)
                        anyWrite |= assign_gate(g);
                    if (anyWrite) {
                        ensure_labels();
                        round_for(roundKept.Count, applyBody);
                    }
                }
                if (anyWrite && (changedSinceTrial != null || touched != null)) {
                    foreach (RoundGate g in roundKept) {
                        if (g.Kind == GateInsert) {
                            changedSinceTrial?.AddRange(g.Plan.NewIds);
                            touched?.AddRange(g.Plan.NewIds);
                        } else if (g.Kind == GateCarve) {
                            changedSinceTrial?.Add(g.C);
                            touched?.Add(g.C);
                        }
                    }
                }
                ticksInsert += Stopwatch.GetTimestamp() - t2;
                // 5. the new gates (computed in parallel from the state after the round, pushed in heap order), then the deferred
                round_for(roundKept.Count, pushBody);
                foreach (RoundGate g in roundKept) {
                    if (g.Kind == GateRequeue) {
                        gates.Push(g.NewKey, g.C, g.I, g.Stamp);
                        continue;
                    }
                    foreach (var (r, c, i) in g.Pushes)
                        gates.Push(r, c, i, dt.CellStamp(c));
                }
                foreach (RoundGate g in roundDeferred)
                    gates.Push(g.Key, g.C, g.I, g.Stamp);
                kept += roundKept.Count;
                deferred += roundDeferred.Count;
            }
            } finally {
                clear_bits(roundMarkBits, dirtyMarkWords);
                clear_bits(roundOutsideBits, dirtyOutsideWords);
                clear_bits(roundInnerBits, dirtyInnerWords);
            }
            // (diagnostics: rounds, kept and deferred gates, kept carvings sharing their outside cell with an earlier one of
            // their round, point limits reached in the middle of a round after a rejected insertion of that round)
            add_count("rounds", rounds);
            // (rounds large enough for the parallel phases, whatever the thread count)
            add_count("round_parallel", largeRounds);
            add_count("round_kept", kept);
            add_count("round_deferred", deferred);
            if (sharedOutside > 0) add_count("round_shared_outside", sharedOutside);
            if (limitMidRound > 0) add_count("round_limit_mid_round", limitMidRound);
            return status;
        }

        // the serial part of a kept gate's commit (ids, counters); true if it writes
        bool assign_gate(RoundGate g)
        {
            if (g.Kind == GateInsert) {
                dt.AssignInsertIds(g.Plan);
                labelsManifold = false;
                steiner++;
                insertions++;
                vertexDistance.Add(offset);
                if (g.Which == 1) rule1++; else rule2++;
                return true;
            }
            if (g.Kind == GateCarve) {
                labelsManifold = false;
                carved++;
                return true;
            }
            return false;
        }

        /// <summary>
        /// (tests) checks the note's lemma in every round: the kept gates are committed one after the other, and before each,
        /// its evaluation is repeated against the state after the gates kept before it (its stale test, decision, key, point
        /// and plan must be those of the evaluation against the state at the start of the round). The result is the same as
        /// without the check (the ids are assigned in the same order). Counts round_checked, round_checked_shared_outside
        /// (carvings whose outside cell an earlier kept carving of the round had), round_check_mismatches.
        /// </summary>
        internal bool ValidateRounds = false;
        readonly RoundGate replayGate = new RoundGate();
        readonly HashSet<(int, int, int, int, int)> replayCells = new HashSet<(int, int, int, int, int)>();

        bool replay_round()
        {
            bool anyWrite = false;
            long checkedGates = 0, shared = 0, mismatches = 0;
            var outsideOfKept = new HashSet<int>();
            for (int j = 0; j < roundKept.Count; ++j) {
                RoundGate g = roundKept[j];
                if (j > 0) {
                    checkedGates++;
                    if (g.Kind == GateCarve && outsideOfKept.Contains(g.N)) shared++;
                    if (!replay_matches(g)) mismatches++;
                }
                if (g.Kind == GateCarve && g.N >= 0) outsideOfKept.Add(g.N);
                if (assign_gate(g)) {
                    anyWrite = true;
                    ensure_labels();
                    apply_gate(g);
                }
            }
            add_count("round_checked", checkedGates);
            add_count("round_checked_shared_outside", shared);
            add_count("round_check_mismatches", mismatches);
            return anyWrite;
        }

        // the gate evaluated again against the current state: the same as its evaluation at the start of the round?
        bool replay_matches(RoundGate g)
        {
            int c = g.C, i = g.I;
            if (!dt.IsCell(c) || dt.CellStamp(c) != g.Stamp || label[c] != Inside || dt.Neighbour(c, i) != g.N || label_of(g.N) != Outside)
                return false;
            RoundGate r = replayGate;
            r.Reset(g.Key, c, i, g.Stamp, g.N);
            evaluate(r, g.Seed);
            if (r.Kind != g.Kind || r.Which != g.Which || r.Fallback != g.Fallback)
                return false;
            if (g.Kind == GateRequeue && BitConverter.DoubleToInt64Bits(r.NewKey) != BitConverter.DoubleToInt64Bits(g.NewKey))
                return false;
            if (g.Kind != GateInsert)
                return true;
            if (r.P != g.P || r.Plan.Result != g.Plan.Result || r.Plan.Cells.Count != g.Plan.Cells.Count)
                return false;
            // (the cavity as a set of new cells: its order follows the walk, which may pass other cells now)
            replayCells.Clear();
            foreach (var x in g.Plan.Cells) replayCells.Add((x.A, x.B, x.C, x.Outer, x.OuterFacet));
            foreach (var x in r.Plan.Cells)
                if (!replayCells.Contains((x.A, x.B, x.C, x.Outer, x.OuterFacet))) return false;
            return true;
        }

        // the serial loop's evaluation of a gate, against the current state, writing nothing shared
        void evaluate_gate(RoundGate g, uint walkSeed)
        {
            long t = Stopwatch.GetTimestamp();
            evaluate(g, walkSeed);
            g.TicksEval = Stopwatch.GetTimestamp() - t;
        }

        void evaluate(RoundGate g, uint walkSeed)
        {
            int c = g.C, i = g.I;
            Vector3d from, to;
            if (TraverseByEmptyBall) {
                double r = facet_empty_ball(c, i, out from, out to);
                if (!(r > alpha_at(c, i))) { g.Kind = GateDrop; return; }
                if (r != g.Key) { g.Kind = GateRequeue; g.NewKey = r; return; }
            } else {
                dual_edge(c, i, out from, out to);
            }
            long t0 = Stopwatch.GetTimestamp();
            bool crossing = rule_intersection(from, to, out Vector3d p);
            long t1 = Stopwatch.GetTimestamp();
            g.TicksIntersection = t1 - t0;
            bool touching = !crossing && cell_touches_input(c, g);
            g.TicksTouch = Stopwatch.GetTimestamp() - t1;
            if (crossing) {
                g.Kind = GateInsert; g.Which = 1;
            } else if (touching) {
                g.Which = 2;
                if (!rule_projection(c, i, to, out p, g)) { g.Kind = GateRejected; return; }
                g.Kind = GateInsert;
            } else if (narrow_passage(c, i, from, to, out p)) {
                g.Kind = GateInsert; g.Which = 3;
            } else {
                g.Kind = GateCarve;
                return;
            }
            g.P = p;
            dt.PlanInsert(p, c, roundMinSeparation, g.Plan, walkSeed);
        }

        // the writes of a kept gate (disjoint from those of the other kept gates of its round)
        void apply_gate(RoundGate g)
        {
            if (g.Kind == GateInsert) {
                dt.ApplyInsert(g.Plan);
                foreach (int nc in g.Plan.NewIds) label[nc] = Inside;
            } else if (g.Kind == GateCarve) {
                if (EntryTrace != null) trace_entry(g);
                label[g.C] = Outside;
            }
        }

        // the gates the serial loop pushes after the gate, from the state after the round (read only)
        void compute_pushes(RoundGate g)
        {
            if (g.Kind == GateInsert) {
                foreach (int nc in g.Plan.NewIds)
                    for (int j = 0; j < 4; ++j)
                        if (label_of(dt.Neighbour(nc, j)) == Outside) add_push(g, nc, j);
            } else if (g.Kind == GateCarve) {
                for (int j = 0; j < 4; ++j) {
                    int m = dt.Neighbour(g.C, j);
                    if (m >= 0 && label[m] == Inside)
                        add_push(g, m, dt.FacetTo(m, g.C));
                }
            }
        }

        /// <summary> probe </summary>
        public static List<string> EntryTrace;
        // per carved cell: winding number of the input at the centroid, and the clearances (in alpha) of its entry edge
        readonly Dictionary<int, (int parent, double w, double d, double from, double min, double to, double phi)> entryRec = new Dictionary<int, (int, double, double, double, double, double, double)>();
        DMeshAABBTree3 entryTree;
        void trace_entry(RoundGate g)
        {
            lock (entryRec) {
                if (EntryTrace.Count >= 6 || Mesh == null) return;
                if (entryTree == null) { entryTree = new DMeshAABBTree3(Mesh, true); entryTree.FastWindingNumber(Vector3d.Zero); entryRec.Clear(); }
                var cv = dt.GetCell(g.C); Vector3d m = Vector3d.Zero; for (int q = 0; q < 4; ++q) m += dt.GetVertex(cv[q]); m /= 4;
                double phi = facet_empty_ball(g.C, g.I, out Vector3d from, out Vector3d to), a = alpha_at(g.C, g.I);
                double mind = double.MaxValue; for (int k = 0; k <= 64; ++k) mind = Math.Min(mind, oracle.Distance(from + (k / 64.0) * (to - from)));
                var r = (g.N, Math.Abs(entryTree.WindingNumber(to)), oracle.Distance(m) / a, oracle.Distance(from) / a, mind / a, oracle.Distance(to) / a, phi / a);
                bool parentIn = entryRec.TryGetValue(g.N, out var pr) && pr.w > 0.5;
                entryRec[g.C] = r;
                // the ball's center enters the solid (from outside of it) and is not just below the surface
                if (r.Item2 > 0.5 && !parentIn && r.Item6 > 0.2)
                    EntryTrace.Add($"w={r.Item2:F2} from={r.Item4:F2} min={r.Item5:F2} to={r.Item6:F2} phi={r.Item7:F2} steiner={steiner}");
            }
        }
        /// <summary> probe: outside volume (share of the box) and cells reachable from the box while the ball's center keeps t alpha from the input </summary>
        public static string ReachText;
        /// <summary> probe </summary>
        public static bool Reach;
        void reach_report()
        {
            var ts = new[] { 0.0, 0.8, 0.9, 0.95, 1.0, 1.04, 1.11, 1.3 };
            var sb = new System.Text.StringBuilder();
            double boxV = dt.Box.Volume;
            foreach (double t in ts) {
                var seen = new HashSet<int>(); var st = new Stack<int>();
                foreach (int c in dt.CellIndices())
                    if (label[c] == Outside)
                        for (int i = 0; i < 4; ++i) if (dt.Neighbour(c, i) < 0) { if (seen.Add(c)) st.Push(c); break; }
                double vol = 0; long n = 0;
                while (st.Count > 0) {
                    int c = st.Pop(); n++;
                    var cv = dt.GetCell(c); Vector3d a = dt.GetVertex(cv.a);
                    vol += Math.Abs((dt.GetVertex(cv.b) - a).Dot((dt.GetVertex(cv.c) - a).Cross(dt.GetVertex(cv.d) - a))) / 6;
                    for (int i = 0; i < 4; ++i) {
                        int m = dt.Neighbour(c, i);
                        if (m < 0 || label[m] != Outside || seen.Contains(m)) continue;
                        if (t > 0) { dual_edge(m, dt.FacetTo(m, c), out Vector3d from, out Vector3d to); if (oracle.FirstEntry(from, to, t * alpha) >= 0) continue; }
                        seen.Add(m); st.Push(m);
                    }
                }
                sb.Append(System.FormattableString.Invariant($"{t}:{vol / boxV:F4}/{n} "));
            }
            ReachText = sb.ToString();
        }
        /// <summary> probe </summary>
        public static int Guard = 0;
        /// <summary> probe </summary>
        public static long GuardHits;
        bool narrow_passage(int c, int i, Vector3d from, Vector3d to, out Vector3d p)
        {
            p = Vector3d.Zero;
            
            if (Guard < 0) return false;
            double r = Guard == 3 ? alpha_at(c, i) : alpha_at(c, i) - offset;
            if (!(r > 2 * offset)) return false;
            if (Guard < 2 && !(oracle.Distance(to) >= r)) return false;
            double t = oracle.FirstEntry(from, to, r);
            if (t < 0) return false;
            Interlocked.Increment(ref GuardHits);
            if (Guard == 0) return false;   // (probe: counts only)
            return project_to_offset(c, i, from + t * (to - from), out p);
        }

        void add_push(RoundGate g, int c, int i)
        {
            double r = TraverseByEmptyBall ? facet_empty_ball(c, i) : facet_radius(c, i);
            if (r > alpha_at(c, i))
                g.Pushes.Add((r, c, i));
        }

        // inserts a Steiner point on the offset surface (from cell hint); its new cells are inside, and their facets
        // towards outside cells are queued as gates. False if the triangulation rejects it (unchanged then)
        bool insert_steiner(Vector3d p, int hint, int which)
        {
            removedCells.Clear(); addedCells.Clear();
            // (no separation needed for correctness; tiny separations would only make slivers)
            long t2 = Stopwatch.GetTimestamp();
            var res = RejectInsertF != null && RejectInsertF(which) ? Delaunay3.InsertResult.Failed
                : dt.Insert(p, hint, 1e-9 * alpha, out int vid, removedCells, addedCells);
            ticksInsert += Stopwatch.GetTimestamp() - t2;
            if (res != Delaunay3.InsertResult.Inserted)
                return false;
            labelsManifold = false;
            steiner++;
            insertions++;
            vertexDistance.Add(offset);
            ensure_labels();
            foreach (int nc in addedCells)
                label[nc] = Inside;
            changedSinceTrial?.AddRange(addedCells);
            touched?.AddRange(addedCells);
            foreach (int nc in addedCells)
                for (int j = 0; j < 4; ++j)
                    if (label_of(dt.Neighbour(nc, j)) == Outside) push_gate(nc, j);
            return true;
        }

        void push_gate(int c, int i)
        {
            double r = TraverseByEmptyBall ? facet_empty_ball(c, i) : facet_radius(c, i);
            if (r > alpha_at(c, i))
                gates.Push(r, c, i, dt.CellStamp(c));
        }
    }
}
