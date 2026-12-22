// Diagnostics of MeshRoundingRepair (#1047, pre-registration "what keeps 42327 and 1087141 unclean"): why no edit removed the defects
// that are left. Read only: off by default, and with it on the repair makes the same decisions, the same edits and the same mesh,
// bit for bit (MeshRoundingRepairDiagnosticsTests); the counters are written from the serial edit loop only.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        /// <summary>
        /// (diagnostics, #1047) collect RepairDiagnostics in the next Apply (Diagnostics); off by default. It changes no decision of the
        /// repair, only what it records
        /// </summary>
        internal bool CollectDiagnostics;
        // the same for every repair made on this thread (the repair inside ExactMeshBoolean; the benchmark's BOOLCMP_REPAIR_DIAG=1)
        [ThreadStatic] internal static bool DiagnosticsOnThisThread;
        /// <summary> (diagnostics) what the last Apply recorded, null where it was not asked for </summary>
        internal RepairDiagnostics Diagnostics;

        RepairDiagnostics diag;
        // the record of the defect the repair is working on (null outside such a step, and always without diagnostics)
        RepairDiagnostics.DefectRecord diagRec;
        // the largest component's diagonal (component_scales), the scale of the lengths in the diagnostics
        double largestDiagonal = double.NaN;
        // why improves rejected its last proposal (written on every evaluation, read only by the diagnostics)
        byte rejectedBy;
        const byte RejectDrift = 1, RejectLimit = 2, RejectNewDefect = 3, RejectNoGain = 4;
        // the defect of diagRec: a degenerate triangle (diagT1 -1), an intersecting pair, or a contact at diagAt
        int diagT0 = -1, diagT1 = -1;
        Index3i diagTv0, diagTv1;
        bool diagContact;
        Vector3d diagAt;
        int diagAcceptedBefore;

        static (int, int, int) diag_key(Index3i t)
        {
            int a = t.a, b = t.b, c = t.c, x;
            if (a > b) { x = a; a = b; b = x; }
            if (b > c) { x = b; b = c; c = x; }
            if (a > b) { x = a; a = b; b = x; }
            return (a, b, c);
        }

        static (int, int, int, int, int, int) diag_key(Index3i t, Index3i u)
        {
            var p = diag_key(t);
            var q = diag_key(u);
            if (q.CompareTo(p) < 0) { var x = p; p = q; q = x; }
            return (p.Item1, p.Item2, p.Item3, q.Item1, q.Item2, q.Item3);
        }

        // the repair starts to work on a degenerate triangle (t1 -1) or on the intersecting pair t0, t1
        void diag_begin(int t0, int t1)
        {
            diagContact = false;
            diagT0 = t0; diagT1 = t1;
            diagTv0 = Mesh.GetTriangle(t0);
            if (t1 < 0) {
                diagRec = diag.Degenerate(diag_key(diagTv0));
            } else {
                diagTv1 = Mesh.GetTriangle(t1);
                diagRec = diag.Pair(diag_key(diagTv0, diagTv1));
            }
            diagRec.Attempts++;
            diagAcceptedBefore = diagRec.Accepted;
        }

        // ... on the degenerate triangle t in the round of the joint stage: searched in that round (no longer left unsearched by its budget)
        void diag_begin_joint(int t, int round)
        {
            diag_begin(t, -1);
            diagRec.UnsearchedRounds &= ~(1 << round);
        }

        // the joint stage stopped on its own budget at bad[from] in the round: the degenerate triangles from there on that the round would
        // have searched (bad, not in an inside-out component) are left unsearched in it. Read only: the stage's memo of the inside-out
        // components is read, not written (a scratch memo for those it has not met)
        void diag_unsearched(List<int> bad, int from, int round, Dictionary<int, bool> insideOut)
        {
            Dictionary<int, bool> scratch = null;
            bool any = false;
            for (int i = from; i < bad.Count; ++i) {
                int t = bad[i];
                if (Mesh.IsTriangle(t) == false || is_bad(t) == false)
                    continue;
                bool inside;
                if (insideOut.TryGetValue(t, out inside) == false)
                    inside = in_inside_out_component(t, scratch ?? (scratch = new Dictionary<int, bool>()));
                if (inside)
                    continue;
                diag.Degenerate(diag_key(Mesh.GetTriangle(t))).UnsearchedRounds |= 1 << round;
                any = true;
            }
            if (any)
                diag.JointBudgetStops++;
        }

        // ... on the contact the rounding made at p
        void diag_begin_contact(Vector3d p)
        {
            diagContact = true;
            diagT0 = diagT1 = -1;
            diagAt = key(p);
            diagRec = diag.Contact(diagAt);
            diagRec.Attempts++;
            diagAcceptedBefore = diagRec.Accepted;
        }

        // the step on the defect is over: an edit it accepted that left the defect gone counts as a fix of it (a later Undone)
        void diag_end()
        {
            if (diagRec.Accepted > diagAcceptedBefore && diag_present() == false)
                diagRec.Fixed++;
            diagRec = null;
        }

        // the outcome of an evaluation made for the current defect (improves; rejectedBy says why it rejected)
        void diag_note(bool accepted)
        {
            if (accepted) {
                diagRec.Accepted++;
                return;
            }
            switch (rejectedBy) {
                case RejectDrift: diagRec.Drift++; break;
                case RejectLimit: diagRec.Limit++; break;
                case RejectNewDefect: diagRec.NewDefect++; break;
                default: diagRec.NoGain++; break;
            }
        }

        // is the defect of the current step still in the mesh (the same triangles, by id and corners, still degenerate or intersecting; the
        // contact: vertices of two exact points still at its position). No effort counter and no state of the repair is changed
        bool diag_present()
        {
            if (diagContact) {
                List<int> list;
                if (atPosition == null || PointIdF == null || atPosition.TryGetValue(diagAt, out list) == false)
                    return false;
                int first = -1;
                foreach (int v in list) {
                    int id = PointIdF(v);
                    if (id < 0) continue;
                    if (first < 0) first = id;
                    else if (id != first) return true;
                }
                return false;
            }
            if (Mesh.IsTriangle(diagT0) == false || Mesh.GetTriangle(diagT0) != diagTv0)
                return false;
            if (diagT1 < 0)
                return is_bad(diagT0);
            if (Mesh.IsTriangle(diagT1) == false || Mesh.GetTriangle(diagT1) != diagTv1)
                return false;
            return diag_intersects(diagTv0, diagTv1);
        }

        // intersects without the counters of the check mode (the same answer: the filter decides as the exact test)
        bool diag_intersects(Index3i a, Index3i b)
        {
            Triangle3d A = triangle(a), B = triangle(b);
            if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                return false;
            return TriangleTriangleFilter.IntersectsBeyondShared(canonical(a), ref A, canonical(b), ref B);
        }

        // the share of the bound that is left at v (room_at over the bound of its component), NaN where it is not known
        double diag_room(int v)
        {
            if (Mesh.IsVertex(v) == false || componentOf == null || v >= componentOf.Length)
                return double.NaN;
            // (a bound of 0, or none: no share of it is left; not 0 / 0 or a negative room over 0)
            double bound = maxLength_of(v);
            if (!(bound > 0))
                return 0;
            return room_at(v) / bound;
        }

        void diag_geometry(RepairDiagnostics.Entry e, Index3i t)
        {
            Vector3d a = Mesh.GetVertex(t.a), b = Mesh.GetVertex(t.b), c = Mesh.GetVertex(t.c);
            double d = largestDiagonal;
            double l0 = a.Distance(b), l1 = b.Distance(c), l2 = c.Distance(a);
            double shortest = Math.Min(l0, Math.Min(l1, l2)) / d, longest = Math.Max(l0, Math.Max(l1, l2)) / d;
            e.ShortestEdge = double.IsNaN(e.ShortestEdge) ? shortest : Math.Min(e.ShortestEdge, shortest);
            e.LongestEdge = double.IsNaN(e.LongestEdge) ? longest : Math.Max(e.LongestEdge, longest);
            double area = 0.5 * (b - a).Cross(c - a).Length / (d * d);
            e.Area = double.IsNaN(e.Area) ? area : Math.Min(e.Area, area);
            for (int k = 0; k < 3; ++k)
                diag_room_of(e, t[k]);
        }

        static void diag_set_room(RepairDiagnostics.Entry e, double r)
        {
            if (double.IsNaN(r))
                return;
            e.Room = double.IsNaN(e.Room) ? r : Math.Max(e.Room, r);
        }

        void diag_room_of(RepairDiagnostics.Entry e, int v) { diag_set_room(e, diag_room(v)); }

        // the defects left at the end of Apply, each with its cause (RepairDiagnostics.Cause) and its measures
        void diag_finish(List<int> bad, List<Index2i> pairs, List<List<int>> contacts)
        {
            diagRec = null;
            diag.Diagonal = largestDiagonal;
            diag.EvaluationLimitReached = EvaluationLimitReached;
            diag.StoppedByPairTests = StoppedByPairTests;
            diag.CornerStageStopped = CornerStageStopped;
            diag.MeasuredDriftRounds = MeasuredDriftRounds;
            diag.MeasuredDriftStopped = MeasuredDriftStopped;
            foreach (int t in bad) {
                var e = new RepairDiagnostics.Entry { Kind = RepairDiagnostics.DefectKind.Degenerate, T0 = t };
                RepairDiagnostics.DefectRecord rec = null;
                if (Mesh.IsTriangle(t)) {
                    Index3i tv = Mesh.GetTriangle(t);
                    diag.Degenerates.TryGetValue(diag_key(tv), out rec);
                    diag_geometry(e, tv);
                }
                diag.Add(e, rec);
            }
            foreach (Index2i p in pairs) {
                var e = new RepairDiagnostics.Entry { Kind = RepairDiagnostics.DefectKind.Intersection, T0 = p.a, T1 = p.b };
                RepairDiagnostics.DefectRecord rec = null;
                if (Mesh.IsTriangle(p.a) && Mesh.IsTriangle(p.b)) {
                    Index3i ta = Mesh.GetTriangle(p.a), tb = Mesh.GetTriangle(p.b);
                    diag.Pairs.TryGetValue(diag_key(ta, tb), out rec);
                    diag_geometry(e, ta);
                    diag_geometry(e, tb);
                }
                diag.Add(e, rec);
            }
            if (contacts != null)
                foreach (List<int> g in contacts) {
                    var e = new RepairDiagnostics.Entry { Kind = RepairDiagnostics.DefectKind.FalseContact, T0 = g[0] };
                    RepairDiagnostics.DefectRecord rec;
                    diag.Contacts.TryGetValue(key(Mesh.GetVertex(g[0])), out rec);
                    foreach (int v in g)
                        diag_room_of(e, v);
                    diag.Add(e, rec);
                }
        }
    }

    /// <summary>
    /// (diagnostics, #1047) why the defects that MeshRoundingRepair leaves were left: per defect it worked on (by the vertices of its
    /// triangles, or the position of a contact) the outcome of every evaluation made for it, and at the end, per defect left, one cause:
    ///   Undone (c): an edit made for it removed it, and it is back (the same triangles by their vertices; or the same contact position)
    ///   LimitReached (d): an evaluation for it hit the effort limit (MaxEvaluationsPerDefect, MaxPairTests, or the joint stage's own
    ///     budget), or the joint stage's budget ended a round before it searched this degenerate triangle in that round (and no later run
    ///     of that round searched it); or nothing else was recorded for it and the repair stopped at the limit
    ///   NewDefect (b): an evaluation within the bound was rejected because the edit adds a defect (a degenerate triangle, an
    ///     intersection beyond those it removes, a fold, a contact)
    ///   NoGain (b): evaluations within the bound were rejected only because the edit removes nothing (the defect stays, none is added;
    ///     also the joint stage's cheap probe, which leaves no fewer degenerate triangles)
    ///   NoCandidateInBound (a): every proposal for it was beyond the drift bound, or the position search found no room left at its
    ///     corners (room_at: the drift its triangles carry reached MaxDisplacement times the diagonal)
    ///   NotAttempted: no edit was proposed for it (every edit refused before an evaluation: edges longer than the bound, boundary,
    ///     bowtie or fixed corners, a vertex whose search already failed in that round), and the repair did not stop at a limit
    /// The first that applies, in this order. The causes of each kind add up to the remaining count of that kind (Count).
    /// A defect is known by its vertices: one whose triangles an edit replaced is a new defect for the record
    /// </summary>
    internal sealed class RepairDiagnostics
    {
        internal enum DefectKind { Degenerate, Intersection, FalseContact }
        internal enum Cause { Undone, LimitReached, NewDefect, NoGain, NoCandidateInBound, NotAttempted }
        internal static readonly string[] KindNames = { "deg", "int", "fc" };
        internal static readonly string[] CauseNames = { "c_undone", "d_limit", "b_new_defect", "b_no_gain", "a_no_candidate_in_bound", "not_attempted" };

        /// <summary> the evaluations of one defect: their outcomes, and the fixes </summary>
        internal sealed class DefectRecord
        {
            /// <summary> the steps that worked on it; corners without room (position or joint search); proposals beyond the bound </summary>
            public int Attempts, NoRoom, Drift;
            /// <summary> rejections within the bound: the edit adds a defect, or removes none; the joint stage's probes that failed </summary>
            public long NewDefect, NoGain, ProbeRejected;
            /// <summary> evaluations stopped by the limit; accepted edits; accepted edits after which the defect was gone </summary>
            public int Limit, Accepted, Fixed;
            /// <summary> the rounds of the joint stage (bit r: round r) whose budget ended before it searched this degenerate triangle </summary>
            public int UnsearchedRounds;
        }

        /// <summary> a defect left after the repair </summary>
        internal sealed class Entry
        {
            public DefectKind Kind;
            public Cause Cause;
            /// <summary> its triangles (T1 -1 for a degenerate one), or for a contact its smallest vertex </summary>
            public int T0, T1 = -1;
            /// <summary>
            /// the shortest and longest edge of its triangles over the largest component's diagonal (Diagonal), the smallest area over its
            /// square, and the largest share of the drift bound left at a corner (room_at over the bound); NaN where not known
            /// </summary>
            public double ShortestEdge = double.NaN, LongestEdge = double.NaN, Area = double.NaN, Room = double.NaN;
            /// <summary> its record, if the repair worked on it (null: never) </summary>
            public DefectRecord Record;
        }

        internal readonly Dictionary<(int, int, int), DefectRecord> Degenerates = new Dictionary<(int, int, int), DefectRecord>();
        internal readonly Dictionary<(int, int, int, int, int, int), DefectRecord> Pairs = new Dictionary<(int, int, int, int, int, int), DefectRecord>();
        internal readonly Dictionary<Vector3d, DefectRecord> Contacts = new Dictionary<Vector3d, DefectRecord>();
        /// <summary> the defects left, degenerate triangles, then intersecting pairs, then contacts, in the order of the repair's lists </summary>
        public readonly List<Entry> Remaining = new List<Entry>();
        readonly int[,] counts = new int[3, 6];
        /// <summary> the largest component's diagonal (the scale of the lengths) </summary>
        public double Diagonal = double.NaN;
        /// <summary> the repair's EvaluationLimitReached and StoppedByPairTests </summary>
        public bool EvaluationLimitReached, StoppedByPairTests;
        /// <summary> the removal of corners of valence 3 used up its own budget </summary>
        public bool CornerStageStopped;
        /// <summary> the rounds of the stage that measures the drift around the defects left, and whether it ended for its own limits (its
        /// evaluations, its pair tests, the parts of a measurement, the defects of a component); these do not set EvaluationLimitReached </summary>
        public int MeasuredDriftRounds;
        public bool MeasuredDriftStopped;
        /// <summary> the times the joint stage left degenerate triangles of a round unsearched because its own budget was spent (a summary: the
        /// triangles it left are those with DefectRecord.UnsearchedRounds) </summary>
        public long JointBudgetStops;

        internal DefectRecord Degenerate((int, int, int) k) { return get(Degenerates, k); }
        internal DefectRecord Pair((int, int, int, int, int, int) k) { return get(Pairs, k); }
        internal DefectRecord Contact(Vector3d p) { return get(Contacts, p); }

        static DefectRecord get<K>(Dictionary<K, DefectRecord> d, K k)
        {
            DefectRecord r;
            if (d.TryGetValue(k, out r) == false)
                d[k] = r = new DefectRecord();
            return r;
        }

        /// <summary> the defects left of a kind, and of those the ones with a cause </summary>
        public int Count(DefectKind k)
        {
            int n = 0;
            for (int c = 0; c < 6; ++c)
                n += counts[(int)k, c];
            return n;
        }
        public int Count(DefectKind k, Cause c) { return counts[(int)k, (int)c]; }

        internal static Cause Classify(DefectRecord r, bool stoppedAtLimit)
        {
            if (r != null) {
                if (r.Fixed > 0) return Cause.Undone;
                if (r.Limit > 0 || r.UnsearchedRounds != 0) return Cause.LimitReached;
                if (r.NewDefect > 0) return Cause.NewDefect;
                if (r.NoGain + r.ProbeRejected > 0) return Cause.NoGain;
                if (r.Drift + r.NoRoom > 0) return Cause.NoCandidateInBound;
            }
            return stoppedAtLimit ? Cause.LimitReached : Cause.NotAttempted;
        }

        internal void Add(Entry e, DefectRecord r)
        {
            e.Record = r;
            e.Cause = Classify(r, EvaluationLimitReached);
            counts[(int)e.Kind, (int)e.Cause]++;
            Remaining.Add(e);
        }

        static string quantiles(List<double> v)
        {
            if (v.Count == 0)
                return "-";
            v.Sort();
            var inv = CultureInfo.InvariantCulture;
            return string.Format(inv, "{0:G3},{1:G3},{2:G3}", v[0], v[v.Count / 2], v[v.Count - 1]);
        }

        /// <summary>
        /// one line: per kind the count left and its causes, the limits, and of the degenerate triangles the shortest edge over the
        /// diagonal and the room left (min, median, max)
        /// </summary>
        public string Summary()
        {
            var inv = CultureInfo.InvariantCulture;
            var sb = new StringBuilder();
            for (int k = 0; k < 3; ++k) {
                sb.Append(k == 0 ? "" : " ").Append(KindNames[k]).Append('=').Append(Count((DefectKind)k)).Append('(');
                for (int c = 0; c < 6; ++c)
                    sb.Append(c == 0 ? "" : " ").Append(CauseNames[c]).Append('=').Append(counts[k, c]);
                sb.Append(')');
            }
            sb.Append(" limit_reached=").Append(EvaluationLimitReached ? 1 : 0).Append(" by_pair_tests=").Append(StoppedByPairTests ? 1 : 0)
                .Append(" measured_rounds=").Append(MeasuredDriftRounds).Append(" measured_stopped=").Append(MeasuredDriftStopped ? 1 : 0)
                .Append(" joint_budget_stops=").Append(JointBudgetStops).Append(" diagonal=").Append(Diagonal.ToString("R", inv));
            var edges = new List<double>();
            var rooms = new List<double>();
            foreach (Entry e in Remaining)
                if (e.Kind == DefectKind.Degenerate) {
                    if (double.IsNaN(e.ShortestEdge) == false) edges.Add(e.ShortestEdge);
                    if (double.IsNaN(e.Room) == false) rooms.Add(e.Room);
                }
            sb.Append(" deg_short_edge_over_diag=").Append(quantiles(edges)).Append(" deg_room_share=").Append(quantiles(rooms))
                .Append(" corner_stopped=").Append(CornerStageStopped ? 1 : 0);
            return sb.ToString();
        }

        /// <summary> one line per defect left: kind, cause, triangles, measures and the counts of its record </summary>
        public IEnumerable<string> Lines()
        {
            var inv = CultureInfo.InvariantCulture;
            foreach (Entry e in Remaining) {
                DefectRecord r = e.Record ?? new DefectRecord();
                yield return string.Format(inv, "{0} {1} t={2},{3} short={4:G4} long={5:G4} area={6:G4} room={7:G4} attempts={8} no_room={9} drift={10} new_defect={11} no_gain={12} probe={13} limit={14} accepted={15} fixed={16} unsearched_rounds={17}",
                    new object[] { KindNames[(int)e.Kind], CauseNames[(int)e.Cause], e.T0, e.T1, e.ShortestEdge, e.LongestEdge, e.Area, e.Room,
                        r.Attempts, r.NoRoom, r.Drift, r.NewDefect, r.NoGain, r.ProbeRejected, r.Limit, r.Accepted, r.Fixed, r.UnsearchedRounds });
            }
        }
    }
}
