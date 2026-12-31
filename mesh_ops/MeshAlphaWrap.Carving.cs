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
        long rule1, rule2, rulePassage, carved, rejected, rejected1, rejected2, popped;
        // successful insertions into this triangulation (the stars of the manifold step follow it)
        long insertions;
        int steiner;
        readonly List<int> removedCells = new List<int>(), addedCells = new List<int>();

        void reset_refinement_counts()
        {
            ticksIntersection = ticksTouch = ticksInsert = projectionFallbacks = 0;
            ticksCarve = ticksTrial = 0;
            split_phase(null);
            rule1 = rule2 = rulePassage = carved = rejected = rejected1 = rejected2 = popped = 0;
            insertions = 0;
            staleGates = requeuedGates = postponedGates = nearGates = 0;
            steiner = 0;
        }

        // gates whose Phi(f) changed after they were queued (see refine_and_carve): dropped, queued again
        long staleGates, requeuedGates, postponedGates, nearGates;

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
                    if (r != key && -1 / r != key) { requeuedGates++; gates.Push(r, c, i, stampC); continue; }
                    // (a postponed gate, key < 0, was tested before it was postponed)
                    if (key > 0 && stays_near(c, i)) { nearGates++; continue; }
                } else {
                    dual_edge(c, i, out from, out to);
                }

                Vector3d steinerPoint;
                bool insert = false;
                int which = 0;
                long t0 = Stopwatch.GetTimestamp();
                bool open = keeps_alpha(c, i, from, to), crossing = false, free = open;
                if (open) steinerPoint = Vector3d.Zero;     // (alpha > 2 * offset: the edge cannot reach the offset surface)
                else crossing = rule_intersection(from, to, out steinerPoint);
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
                } else if (!open && narrow_passage(c, i, from, to, out steinerPoint, out free)) {
                    // (a gap: only when no other gate is left)
                    if (key > 0) { postponedGates++; gates.Push(-1 / key, c, i, stampC); continue; }
                    insert = true; which = RulePassage;
                }
                if (insert) {
                    if (steiner >= MaxSteinerPoints) {
                        status = WrapStatus.PointLimitReached;
                        break;
                    }
                    // (rejected: too close to a vertex, or outside the box; see the result check)
                    if (!insert_steiner(steinerPoint, c, which)) {
                        rejected++;
                        if (which == 1) rejected1++; else if (which == 2) rejected2++;
                        continue;       // keep the cell: the facet stays on the result
                    }
                    if (which == 1) rule1++; else if (which == 2) rule2++; else rulePassage++;
                    continue;
                }
                // carve
                labelsManifold = false;
                label[c] = Outside;
                if (GuardNarrowPassages) anchor[c] = free ? to : anchor_of(c, i, from);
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
            if (nearGates > 0) Counts["gates_near"] = nearGates;
            if (requeuedGates > 0) Counts["gates_requeued"] = requeuedGates;
            if (postponedGates > 0) Counts["gates_postponed"] = postponedGates;
            Counts["steiner_intersection"] = rule1;
            Counts["steiner_projection"] = rule2;
            // points of the narrow-passage guard (GuardNarrowPassages), 0 where the carving met no gap narrower than the ball
            Counts["steiner_passage"] = rulePassage;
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

        // ---- round-based carving (Alpha Wrap 3.0 lever (B), docs/internal/design/ALPHA_WRAP_ROUNDS.md) ----
        //
        // A round: pop up to min(RoundWindow, queue / RoundQueueDivisor) gates in heap order; evaluate them in parallel
        // against the triangulation at the start of the round (read only: no cache, counter or triangulation field is
        // written); keep in heap order each gate whose read set misses the write sets of the gates kept before it (the
        // others go back into the queue); assign the vertex and cell ids of the kept insertions serially in heap order and
        // apply them in parallel (disjoint cells); compute the new gates in parallel from the state after the round and push
        // them serially in heap order. The kept gates of a round give the state that the serial loop gives when it pops them
        // one after the other (the note's lemma), so the wrap's guarantees hold; the schedule and every write depend on the
        // state only, so the result is the same for every MaxThreads.

        const int GateDrop = 0, GateRequeue = 1, GateRejected = 2, GateInsert = 3, GateCarve = 4, GateNear = 5;
        // rounds smaller than this run in a plain loop (a constant: the result does not depend on it)
        const int MinParallelRound = 16;

        /// <summary> one gate of a round: its evaluation (read only), then what the round did with it </summary>
        internal sealed class RoundGate
        {
            public double Key; public int C, I, Stamp, N;
            public int Kind, Which;
            public double NewKey;
            public Vector3d P;      // the point to insert, or the anchor of the carved cell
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
            WrapStatus status = carve_rounds_loop();
            if (status == WrapStatus.Success) RoundKindsF?.Invoke(0, 0, open_gates());
            return status;
        }

        // (tests) the facets between an inside and an outside cell that the ball still passes: after a carving only those of rejected points
        int open_gates()
        {
            int open = 0;
            for (int c = 0; c < dt.MaxCellID; ++c) {
                if (!dt.IsCell(c) || label[c] != Inside) continue;
                for (int i = 0; i < 4; ++i)
                    if (label_of(dt.Neighbour(c, i)) == Outside && (TraverseByEmptyBall ? facet_empty_ball(c, i) : facet_radius(c, i)) > alpha_at(c, i)) open++;
            }
            return open;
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
                long queued = gates.Count, popped0 = popped;
                for (int k = 0; k < window && gates.Count > 0; ++k) {
                    gates.Pop(out double key, out int c, out int i, out int stampC);
                    ++popped;
                    if (!(key > 0) && roundGates.Count > 0 && roundGates[0].Key > 0) {     // (not key < 0: -1 / Phi is -0.0 for an infinite Phi)
                        --popped;
                        gates.Push(key, c, i, stampC);      // (a postponed gate waits until no other gate is left)
                        break;
                    }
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
                RoundKindsF?.Invoke(roundGates.Count(g => g.Key > 0), roundGates.Count(g => !(g.Key > 0)), (int)(queued - gates.Count - (popped - popped0)));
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
                    if (g.Kind == GateNear) { nearGates++; continue; }
                    if (g.Kind == GateRequeue) { if (!(g.NewKey > 0)) postponedGates++; else requeuedGates++; roundKept.Add(g); continue; }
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
                            if (g.Which == 1) rejected1++; else if (g.Which == 2) rejected2++;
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
                    // carve: writes label[c] and anchor[c] only (n is read: it can be the outside cell of other gates of the round)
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
                if (g.Which == 1) rule1++; else if (g.Which == 2) rule2++; else rulePassage++;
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
            if (g.Kind == GateCarve && GuardNarrowPassages && r.P != g.P)     // (the anchor)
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
                if (r != g.Key && -1 / r != g.Key) { g.Kind = GateRequeue; g.NewKey = r; return; }
                if (g.Key > 0 && stays_near(c, i)) { g.Kind = GateNear; return; }
            } else {
                dual_edge(c, i, out from, out to);
            }
            long t0 = Stopwatch.GetTimestamp();
            bool open = keeps_alpha(c, i, from, to), crossing = false, free = open;
            Vector3d p = Vector3d.Zero;
            if (!open) crossing = rule_intersection(from, to, out p);       // (open: as in the serial loop)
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
            } else if (!open && narrow_passage(c, i, from, to, out p, out free)) {
                // (a gap: only when no other gate is left)
                if (g.Key > 0) { g.Kind = GateRequeue; g.NewKey = -1 / g.Key; return; }
                g.Kind = GateInsert; g.Which = RulePassage;
            } else {
                g.Kind = GateCarve;
                if (GuardNarrowPassages) g.P = free ? to : anchor_of(c, i, from);
                return;
            }
            g.P = p;
            dt.PlanInsert(p, c, roundMinSeparation, g.Plan, walkSeed);
        }

        // (tests) called by the narrow-passage guard, from several threads if MaxThreads is not 1: the dual edge, whether it is
        // stopped (false: the gate is carved), the point to insert (nothing is inserted while the gate is postponed)
        internal Action<Vector3d, Vector3d, bool, Vector3d> PassageTestF;
        // (tests) the numbers of ordinary and postponed gates of each round (never both), and of gates that got lost: left the
        // queue without being popped, or (at the end, with 0, 0) are still open
        internal Action<int, int, int> RoundKindsF;

        // RoundGate.Which / the `which` of insert_steiner: 1 and 2 are the paper's rules, 3 the pinch points, 4 the quality points
        const int RulePassage = 5;

        // the guard applies and the whole dual edge from -> to keeps alpha from the input. Most carved gates do; the query replaces that of rule 1
        bool keeps_alpha(int c, int i, Vector3d from, Vector3d to)
        {
            if (!GuardNarrowPassages) return false;
            double r = alpha_at(c, i);
            if (!(r > 2 * offset) || oracle.ComesWithin(from, to, r)) return false;
            PassageTestF?.Invoke(from, to, false, Vector3d.Zero);
            return true;
        }

        // Phi(f) is the clearance against the vertices inserted so far, not against the input: a gate can be larger than alpha
        // while the center of the ball, on its way along the dual edge from -> to, comes closer than alpha to the input (the
        // edge misses the thin offset surface, so rule 1 does not see it, and the cell slips between the input elements, so
        // rule 2 does not either). A way that ends there is a dead end (the last step into every concave corner) and is carved. A way
        // that ends with alpha of clearance again has passed a gap narrower than the ball: a leak, unless the space behind it is
        // open to the ball anyway. If a way that keeps alpha leads from the last such place (anchor) to its end, the ball fits and the gate is carved
        // (free). Else it is postponed until no other gate is left (key -1 / Phi, below all others). What is still
        // a gate then is stopped: the point p of the offset surface at the first place m of the edge at most alpha from the input is
        // inserted. p is at most alpha - offset from m, and the ball around m through the facet is empty and larger
        // than alpha: p lies at least min(offset, alpha - offset) inside it, so the ball is no longer empty, m leaves the dual edge, and the
        // separation and with it the termination (the paper's Lemma 2) hold. docs/internal/design/ALPHA_WRAP_PAPER_NOTES.md section 9.
        bool narrow_passage(int c, int i, Vector3d from, Vector3d to, out Vector3d p, out bool free)
        {
            p = Vector3d.Zero; free = false;
            if (!GuardNarrowPassages) return false;
            double r = alpha_at(c, i);
            if (!(r > 2 * offset)) return false;
            bool stop = false;
            if (!oracle.IsCloserThan(to, r)) {
                double t = oracle.FirstEntry(from, to, r, true);
                free = t < 0 || finds_way(anchor_of(c, i, from), to, r);
                stop = !free && project_to_offset(c, i, from + t * (to - from), out p);
            }
            PassageTestF?.Invoke(from, to, stop, p);
            return stop;
        }

        internal const int PassageWayDepth = 4;
        const int PassageWaySteps = 12;

        // (tests) called for every way found by the guard: its points, from the anchor to the center of the cell
        internal Action<List<Vector3d>> PassageWayF;

        // per carved cell: the last place on the ball's way into it where the center kept alpha (the end of the dual edge if that kept alpha
        // or a way led there, else the anchor of the cell it was carved from). Written with the label, read for the outside cell of a gate only
        Vector3d[] anchor = new Vector3d[0];

        Vector3d anchor_of(int c, int i, Vector3d from)
        {
            int n = dt.Neighbour(c, i);
            return n < 0 ? from : anchor[n];
        }

        // is there a way from the anchor to `to` that keeps r? The dual edges cross an opening wherever the vertices put them, often beside
        // its middle or in several short steps: the ball can fit although they come too close to the rim. The search is a heuristic; a way it finds
        // is none: each of its segments has been checked against the input
        bool finds_way(Vector3d a, Vector3d to, double r)
        {
            List<Vector3d> way = PassageWayF == null ? null : new List<Vector3d> { a };
            if (!WayAround(oracle, a, to, r, PassageWayDepth, way)) return false;
            PassageWayF?.Invoke(way);
            return true;
        }

        // a polyline of up to 2^depth segments from a to b that keeps r from the input. Reads only the input. False for an end that is not finite
        // (the queries of the oracle find nothing near such a segment)
        internal static bool WayAround(AlphaWrapOracle oracle, Vector3d a, Vector3d b, double r, int depth, List<Vector3d> way)
        {
            if (!a.IsFinite || !b.IsFinite) return false;
            double t0 = oracle.FirstEntry(a, b, r, true);
            if (t0 < 0) { way?.Add(b); return true; }
            double t1 = oracle.FirstEntry(b, a, r, true);
            if (depth == 0 || !(t0 > 0 && t1 > 0)) return false;     // (an end is too close itself)
            // the middle of the part that is too close, pushed away from the nearest place of the input, across the segment
            Vector3d dir = AlphaWrapOracle.Unit(b - a), start = a + 0.5 * (t0 + (1 - t1)) * (b - a), m = start;
            for (int k = 0; k < PassageWaySteps; ++k) {
                double d = Math.Sqrt(oracle.DistanceSquared(m, out Vector3d q));
                if (d > r) return WayAround(oracle, a, m, r, depth - 1, way) && WayAround(oracle, m, b, r, depth - 1, way);
                Vector3d away = (m - q) - (m - q).Dot(dir) * dir;
                double across = away.Length;
                if (!(across > 0.1 * d)) return false;
                m += (1.01 * r - d) * d / (across * across) * away;
                if (!(m.Distance(start) < r)) return false;
            }
            return false;
        }

        // the writes of a kept gate (disjoint from those of the other kept gates of its round)
        void apply_gate(RoundGate g)
        {
            if (g.Kind == GateInsert) {
                dt.ApplyInsert(g.Plan);
                foreach (int nc in g.Plan.NewIds) label[nc] = Inside;
            } else if (g.Kind == GateCarve) {
                label[g.C] = Outside;
                if (GuardNarrowPassages) anchor[g.C] = g.P;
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
