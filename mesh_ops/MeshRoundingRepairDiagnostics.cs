// Diagnostics of MeshRoundingRepair (#1047, pre-registration "what keeps 42327 and 1087141 unclean"): why no edit removed the defects
// that are left. Read only: off by default, and with it on the repair makes the same decisions, the same edits and the same mesh,
// bit for bit (MeshRoundingRepairDiagnosticsTests); the counters are written from the serial edit loop only.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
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
        /// <summary> (tests) with the diagnostics, also keep each recounted cluster candidate (RepairDiagnostics.KeepCandidates) </summary>
        internal bool CollectClusterCandidates;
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

        // ---- the cluster stage (spike, #1047 H3): why its candidates were rejected. Read only: nothing here writes a field that a
        // decision, an effort counter or the mesh reads; the recount below tests pairs with the filter directly (no counter of intersects)
        // and finds its candidates by its own scan of the triangles' boxes (no query of the repair's trees) ----

        // the kinds of candidate (RepairDiagnostics.ClusterKindNames) and the reasons (ClusterReasonNames)
        const int DiagPatch = 0, DiagWhole = 1, DiagPlane = 2;
        const int DiagAccepted = 0, DiagNewDefect = 1, DiagNoGain = 2, DiagDrift = 3, DiagLimit = 4, DiagTouch = 5, DiagRefused = 6,
            DiagNoRoom = 7, DiagNoNormal = 8;
        // the kind of the candidate try_cluster hands to try_move_many (-1: none), the one try_move_many is evaluating, whether it reached
        // improves, the round of the stage, the room of the ladder (the padding of the recount's region)
        int diagClusterKind = -1, diagKindNow = -1, diagClusterRound;
        // the rung exponent (the step is 2^e ulps), the sign (0: +, 1: -, 2: the plane) and the variant (patch index; patches: the whole
        // cluster; -1: the plane) of the candidate try_cluster hands to try_move_many; the cluster's triangles
        int diagClusterExp, diagClusterSign, diagClusterVariant;
        // (for the tests' log: the ladder's step and its first rung, ulp of the largest coordinate; NaN for the plane)
        double diagClusterStep, diagClusterBase;
        HashSet<int> diagClusterSet;
        bool diagEvaluated;
        double diagClusterPad;
        RepairDiagnostics.ClusterRecord diagCluster;
        /// <summary> (tests) a cluster proposal still in place (movedMany): none after Apply, and none after a recount </summary>
        internal bool ClusterProposalLeftOpen { get { return movedMany != null; } }
        // the recount's candidates: every triangle whose box (inclusive) meets diagCandRegion, at the mesh's ShapeTimestamp diagCandStamp
        readonly List<int> diagCand = new List<int>();
        readonly List<AxisAlignedBox3d> diagCandBox = new List<AxisAlignedBox3d>();
        AxisAlignedBox3d diagCandRegion = AxisAlignedBox3d.Empty;
        int diagCandStamp = -1;

        static bool diag_overlap(AxisAlignedBox3d a, AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        AxisAlignedBox3d diag_box_now(Index3i t)
        {
            var b = new AxisAlignedBox3d(Mesh.GetVertex(t.a));
            b.Contain(Mesh.GetVertex(t.b)); b.Contain(Mesh.GetVertex(t.c));
            return b;
        }

        // the stage starts: the defects it starts with
        void diag_cluster_stage(List<Index2i> pairs, List<int> bad)
        {
            diag.ClusterStageEntryPairs = pairs.Count;
            diag.ClusterStageEntryDegenerate = bad.Count;
            diagCandStamp = -1;
            diagCluster = null;
            diagClusterSet = null;
            // (the near-contact measurement's copy of the mesh at the stage's entry, MeshRoundingRepairContact.cs)
            diag_contact_stage();
        }

        // a cluster's record at the start of its try: its triangles, patches, the vertices the whole-cluster move moves, the corners that
        // may not move, the near-parallel layers, the largest dihedral between cluster triangles that share an edge, and the other triangles
        // at the moved vertices
        void diag_cluster_begin(List<int> cluster, List<List<int>> patches, List<Index2i> pairs)
        {
            var rec = new RepairDiagnostics.ClusterRecord { Round = diagClusterRound, Triangles = cluster.Count, Patches = patches.Count };
            diagCluster = rec;
            diag.Clusters.Add(rec);
            diagClusterSet = new HashSet<int>(cluster);
            if (diag.KeepCandidates)
                rec.TriangleIds = cluster.ToArray();
            foreach (Index2i p in pairs)
                if (diagClusterSet.Contains(p.a) || diagClusterSet.Contains(p.b))
                    rec.Pairs++;
            List<int> all = cluster_vertices(cluster);
            rec.MovedVertices = all.Count;
            var corners = new SortedSet<int>();
            double largest = 0;
            foreach (int t in cluster) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    corners.Add(tv[k]);
                    largest = Math.Max(largest, Mesh.GetVertex(tv[k]).MaxAbs);
                }
            }
            foreach (int v in corners)
                if (cluster_movable(v) == false)
                    rec.FixedVertices++;
            // the layers: the triangles' centroids along the mean normal, sorted, a new layer where the gap is above 64 ulps
            Vector3d n = cluster_normal(cluster);
            if (n != Vector3d.Zero) {
                var off = new List<double>();
                foreach (int t in cluster) {
                    Index3i tv = Mesh.GetTriangle(t);
                    off.Add(n.Dot((Mesh.GetVertex(tv.a) + Mesh.GetVertex(tv.b) + Mesh.GetVertex(tv.c)) / 3));
                }
                off.Sort();
                double tol = 64 * ulp(largest);
                rec.Layers = 1;
                for (int i = 1; i < off.Count; ++i)
                    if (off[i] - off[i - 1] > tol)
                        rec.Layers++;
            }
            // the dihedral: the angle between the normals of two cluster triangles across a shared edge, in degrees (0: flat)
            var inCluster = new HashSet<int>(cluster);
            rec.MaxDihedral = -1;
            foreach (int t in cluster) {
                Index3i nb = Mesh.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k) {
                    int u = nb[k];
                    if (u <= t || inCluster.Contains(u) == false)
                        continue;
                    Vector3d a = diag_cross(t), b = diag_cross(u);
                    if (a == Vector3d.Zero || b == Vector3d.Zero)
                        continue;
                    double angle = NormalAngleDegrees(a, b);
                    rec.MaxDihedral = Math.Max(rec.MaxDihedral, angle);
                }
            }
            var adjacent = new HashSet<int>();
            foreach (int v in all)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (inCluster.Contains(t) == false)
                        adjacent.Add(t);
            rec.AdjacentTriangles = adjacent.Count;
            // (its near-contact component at the stage's entry, at its first try)
            diag_contact_cluster(rec, cluster);
        }

        /// <summary>
        /// the angle between two ORIENTED normals (or any vectors along them), 0 to 180 degrees: 0 = the same direction (two flat neighbours),
        /// 90 = a right angle, 180 = opposite (a triangle folded back onto its neighbour). Not the angle between planes (see PlaneAngleDegrees).
        /// A zero vector gives NaN.
        /// </summary>
        internal static double NormalAngleDegrees(Vector3d a, Vector3d b)
        {
            if (a == Vector3d.Zero || b == Vector3d.Zero)
                return double.NaN;
            return Math.Atan2(a.Cross(b).Length, a.Dot(b)) * 180 / Math.PI;
        }

        /// <summary> the angle between two PLANES given by normals, 0 to 90 degrees: the orientation is ignored, so antiparallel normals give 0 (a fold and a flat pair look alike here) </summary>
        internal static double PlaneAngleDegrees(Vector3d a, Vector3d b)
        {
            double n = NormalAngleDegrees(a, b);
            return n > 90 ? 180 - n : n;
        }

        Vector3d diag_cross(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            Vector3d a = Mesh.GetVertex(tv.a);
            return (Mesh.GetVertex(tv.b) - a).Cross(Mesh.GetVertex(tv.c) - a);
        }

        // a variant or a candidate of the kind that never reached improves (reason: refused, no room, no normal)
        void diag_cluster_refused(int kind, int reason)
        {
            diag.ClusterRejects[kind, reason]++;
            if (diagCluster != null)
                diagCluster.Reasons[kind, reason]++;
        }

        // the outcome of a candidate that reached improves (accepted, or rejectedBy), and for one that got past the drift, the limit and
        // SharedPositionsTouch, the full recount of its defects before and after
        void diag_cluster_outcome(int kind, bool accepted, Dictionary<int, Vector3d> many, double displacement)
        {
            RepairDiagnostics.ClusterRecord rec = diagCluster;
            int reason;
            if (accepted) reason = DiagAccepted;
            else if (rejectedBy == RejectDrift) reason = DiagDrift;
            else if (rejectedBy == RejectLimit) reason = DiagLimit;
            else if (rejectedBy == RejectNewDefect && cluster_touches(many)) reason = DiagTouch;
            else if (rejectedBy == RejectNewDefect) reason = DiagNewDefect;
            else reason = DiagNoGain;
            diag.ClusterRejects[kind, reason]++;
            if (rec != null) {
                rec.Reasons[kind, reason]++;
                rec.Proposals[kind]++;
            }
            if (reason != DiagAccepted && reason != DiagNewDefect && reason != DiagNoGain)
                return;
            if (rec != null)
                rec.Exact[kind] = true;
            List<(int, int)> addedPairs = diag.KeepCandidates ? new List<(int, int)>() : null;
            // (the audit of the pair counting, #1047: the candidates of kind patch, sign +, at the rungs RepairDiagnostics.AuditRungs)
            diagAuditSlot = kind == DiagPatch && diagClusterSign == 0 ? Array.IndexOf(RepairDiagnostics.AuditRungs, diagClusterExp) : -1;
            RepairDiagnostics.ClusterCount c;
            try {
                c = diag_recount(many, displacement, addedPairs);
            } finally {
                diagAuditSlot = -1;
            }
            diag.ClusterRecounted++;
            if (c.Removed > 0) diag.ClusterRecountRemovesSome++;
            // the rung tallies, and the best of all recounted candidates of the cluster
            c.Kind = kind;
            c.Exp = diagClusterExp;
            c.Sign = diagClusterSign;
            double largestMoved = 0;
            foreach (KeyValuePair<int, Vector3d> e in many)
                largestMoved = Math.Max(largestMoved, Mesh.GetVertex(e.Key).MaxAbs);
            c.StepUlps = largestMoved > 0 ? displacement / ulp(largestMoved) : double.NaN;
            int sg = c.Sign, ex = c.Exp;
            diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungN]++;
            if (c.Removed > 0) diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungRemovesSome]++;
            diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungRemoved] += c.Removed;
            diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungAddedAdjacent] += c.AddedAdjacent;
            diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungAddedInside] += c.AddedInside;
            if (c.AddedAdjacent == 0 && c.Removed > 0) diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungClean]++;
            if (accepted) diag.ClusterRung[kind, sg, ex, RepairDiagnostics.RungAccepted]++;
            if (rec != null && (rec.BestAll == null || c.BetterOverall(rec.BestAll)))
                rec.BestAll = c;
            if (diag.KeepCandidates) {
                int first = int.MaxValue;
                foreach (int v in many.Keys)
                    first = Math.Min(first, v);
                diag.Candidates.Add(new RepairDiagnostics.CandidateRecord {
                    Cluster = diag.Clusters.Count - 1, Variant = diagClusterVariant, Kind = kind, Sign = sg, Exp = ex, Accepted = accepted, Count = c,
                    Step = diagClusterStep, Base = diagClusterBase,
                    Shift = many[first] - Mesh.GetVertex(first), AddedPairs = addedPairs
                });
            }
            if (accepted) {
                if (!(c.After < c.Before)) diag.ClusterAcceptedRecountNotBetter++;
                return;
            }
            if (c.Folds == 0 && c.After <= c.Before && c.Removed > 0) diag.ClusterRecountNoWorseRejected++;
            if (reason == DiagNewDefect)
                diag.ClusterNewDefect[kind, c.Folds > 0 ? 0 : c.DegAfter > c.DegBefore ? 1 : 2]++;
            // the least bad rejected candidate of the cluster: no fold first, then the smallest change of the count, then the most removed
            if (rec != null && (rec.Best == null || c.BetterThan(rec.Best)))
                rec.Best = c;
        }

        // the defects at the triangles of the candidate (removed, at the current positions; added, at many's): degenerate triangles, and the
        // intersecting pairs with one of them in it (each once), by the ids of their triangles (a moved triangle keeps its id); the folds
        // as improves finds them. The exact answers of the filter, the same as intersects gives, without its counters
        // (the pairs added are split by the cluster's triangles, diagClusterSet: added_inside both in it, added_adjacent else; addedPairs, if
        // not null, gets them)
        RepairDiagnostics.ClusterCount diag_recount(Dictionary<int, Vector3d> many, double displacement, List<(int, int)> addedPairs)
        {
            var c = new RepairDiagnostics.ClusterCount();
            // the region: the old and the new boxes of the triangles, padded by the ladder's room
            var region = AxisAlignedBox3d.Empty;
            var oldBox = new AxisAlignedBox3d[removed.Count];
            for (int i = 0; i < removed.Count; ++i) {
                oldBox[i] = diag_box_now(Mesh.GetTriangle(removed[i]));
                region.Contain(oldBox[i]);
            }
            var newBox = new AxisAlignedBox3d[added.Count];
            var newT = new Triangle3d[added.Count];
            movedMany = many;
            try {
                for (int i = 0; i < added.Count; ++i) {
                    newBox[i] = box(added[i]);
                    newT[i] = triangle(added[i]);
                    region.Contain(newBox[i]);
                }
            } finally {
                movedMany = null;
            }
            if (diagCandStamp != Mesh.ShapeTimestamp || diagCandRegion.Contains(region) == false) {
                var grown = region;
                if (diagClusterPad > 0 && diagClusterPad < double.PositiveInfinity)
                    grown.Expand(diagClusterPad);
                diagCandRegion = grown;
                diagCandStamp = Mesh.ShapeTimestamp;
                diagCand.Clear(); diagCandBox.Clear();
                foreach (int t in Mesh.TriangleIndices()) {
                    AxisAlignedBox3d b = diag_box_now(Mesh.GetTriangle(t));
                    if (diag_overlap(b, grown)) { diagCand.Add(t); diagCandBox.Add(b); }
                }
            }
            var removedSet = new HashSet<int>(removed);
            var oldPairs = new HashSet<(int, int)>();
            var oldCross = new Vector3d[removed.Count];
            Vector3d crossSum = Vector3d.Zero;
            for (int i = 0; i < removed.Count; ++i) {
                int r = removed[i];
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = triangle(t);
                oldCross[i] = (T.V1 - T.V0).Cross(T.V2 - T.V0);
                if (is_bad(t)) c.DegBefore++;
                double longest = Math.Max(T.V0.Distance(T.V1), Math.Max(T.V1.Distance(T.V2), T.V2.Distance(T.V0)));
                double own = many_displacement(t, many);
                if (oldCross[i].Length < 2 * OrientedArea * sizeArea_of(t.a) || oldCross[i].Length <= 2 * own * longest)
                    oldCross[i] = Vector3d.Zero;
                else
                    crossSum += oldCross[i];
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                Index3i ct = canonical(t);
                // (tests only: the scope of the old pairs narrowed to the cluster's triangles, the artefact the audit is to detect)
                if (AuditOldScopeClusterOnlyForTests && diagClusterSet != null && diagClusterSet.Contains(r) == false)
                    continue;
                for (int j = 0; j < diagCand.Count; ++j) {
                    int x = diagCand[j];
                    if (x == r || (removedSet.Contains(x) && x < r) || diag_overlap(oldBox[i], diagCandBox[j]) == false)
                        continue;
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, canonical(u), ref U))
                        oldPairs.Add(r < x ? (r, x) : (x, r));
                }
            }
            var newPairs = new HashSet<(int, int)>();
            movedMany = many;
            try {
                var degen = new bool[added.Count];
                var cn = new Index3i[added.Count];
                for (int i = 0; i < added.Count; ++i) {
                    Vector3d cross = (newT[i].V1 - newT[i].V0).Cross(newT[i].V2 - newT[i].V0);
                    Vector3d reference = addedFrom[i] >= 0 ? oldCross[addedFrom[i]] : crossSum;
                    if (cross.Dot(reference) <= 0 && reference != Vector3d.Zero)
                        c.Folds++;
                    if (is_bad(added[i])) c.DegAfter++;
                    degen[i] = ExactTriangleIntersection.IsDegenerate(ref newT[i]);
                    cn[i] = canonical(added[i]);
                }
                for (int i = 0; i < added.Count; ++i) {
                    if (degen[i])
                        continue;
                    int id = removed[addedFrom[i]];
                    for (int j = 0; j < diagCand.Count; ++j) {
                        int x = diagCand[j];
                        if (removedSet.Contains(x) || diag_overlap(newBox[i], diagCandBox[j]) == false)
                            continue;
                        Index3i u = Mesh.GetTriangle(x);
                        Triangle3d U = triangle(u);
                        if (ExactTriangleIntersection.IsDegenerate(ref U))
                            continue;
                        if (TriangleTriangleFilter.IntersectsBeyondShared(cn[i], ref newT[i], canonical(u), ref U))
                            newPairs.Add(id < x ? (id, x) : (x, id));
                    }
                    for (int k = i + 1; k < added.Count; ++k) {
                        if (degen[k] || diag_overlap(newBox[i], newBox[k]) == false)
                            continue;
                        int idk = removed[addedFrom[k]];
                        if (TriangleTriangleFilter.IntersectsBeyondShared(cn[i], ref newT[i], cn[k], ref newT[k]))
                            newPairs.Add(id < idk ? (id, idk) : (idk, id));
                    }
                }
            } finally {
                movedMany = null;
            }
            c.IntBefore = oldPairs.Count;
            c.IntAfter = newPairs.Count;
            foreach (var q in oldPairs) if (newPairs.Contains(q) == false) c.Removed++;
            List<(int, int)> audited = diagAuditSlot >= 0 ? new List<(int, int)>() : null;
            foreach (var q in newPairs)
                if (oldPairs.Contains(q) == false) {
                    c.Added++;
                    if (diagClusterSet != null && diagClusterSet.Contains(q.Item1) && diagClusterSet.Contains(q.Item2))
                        c.AddedInside++;
                    else
                        c.AddedAdjacent++;
                    if (addedPairs != null)
                        addedPairs.Add(q);
                    if (audited != null)
                        audited.Add(q);
                }
            if (addedPairs != null)
                addedPairs.Sort();
            if (audited != null) {
                audited.Sort();
                diagLastAudit = diag_audit(diagAuditSlot, many, removedSet, oldPairs, newPairs, audited);
            }
            return c;
        }

        // ---- the audit of the pair counting (#1047: are the pairs a candidate adds an artefact of the count?). Read only, as the recount:
        // it tests pairs with the filter directly, by its own scan of every triangle of the mesh (no region, no cache of the recount) ----

        // (the audit slot of the candidate diag_recount is counting, -1: none; the last audited candidate, for the tests)
        int diagAuditSlot = -1;
        RepairDiagnostics.AuditCandidate diagLastAudit;
        /// <summary> (tests only) the recount's old pairs only at the cluster's triangles: a scope mismatch that the audit must detect </summary>
        internal bool AuditOldScopeClusterOnlyForTests;
        // every triangle's box at the mesh's ShapeTimestamp diagAuditStamp (by triangle id; Empty where no triangle)
        AxisAlignedBox3d[] diagAuditBox;
        int diagAuditStamp = -1;

        // the class of a triangle of an added pair: in the cluster, not in it but at a moved vertex (removed and added again: it moves too),
        // or neither (unmoved, outside)
        static int diag_audit_class(int t, HashSet<int> cluster, HashSet<int> moved)
        {
            if (cluster != null && cluster.Contains(t)) return RepairDiagnostics.AuditCluster;
            if (moved.Contains(t)) return RepairDiagnostics.AuditMovedNon;
            return RepairDiagnostics.AuditUnmoved;
        }

        // the number of vertex ids two triangles share (0 to 3)
        internal static int SharedVertexIds(Index3i a, Index3i b)
        {
            int n = 0;
            for (int i = 0; i < 3; ++i)
                if (a[i] == b.a || a[i] == b.b || a[i] == b.c)
                    n++;
            return n;
        }

        // the intersecting pairs with one triangle of moved (by id), by brute force over every triangle of the mesh: the positions pos gives
        // (movedMany as it is set), the canonical ids, the same degenerate skip as the recount; not the recount's padded region or its cached
        // candidates: a box that does not overlap (inclusive, fresh from the exact positions) is the only filter, it means no intersection
        HashSet<(int, int)> diag_audit_brute(HashSet<int> moved, bool[] movedVertex)
        {
            // (every triangle of the mesh, by its fresh box at these positions; those that do not meet the box of all moved triangles
            // cannot meet any of them)
            var all = AxisAlignedBox3d.Empty;
            foreach (int r in moved)
                all.Contain(box(Mesh.GetTriangle(r)));
            var near = new List<int>();
            var nearBox = new List<AxisAlignedBox3d>();
            foreach (int x in Mesh.TriangleIndices()) {
                Index3i u = Mesh.GetTriangle(x);
                bool xMoves = movedMany != null && (movedVertex[u.a] || movedVertex[u.b] || movedVertex[u.c]);
                AxisAlignedBox3d bu = xMoves ? box(u) : diagAuditBox[x];
                if (diag_overlap(all, bu)) { near.Add(x); nearBox.Add(bu); }
            }
            var pairs = new HashSet<(int, int)>();
            foreach (int r in moved) {
                Index3i t = Mesh.GetTriangle(r);
                Triangle3d T = triangle(t);
                if (ExactTriangleIntersection.IsDegenerate(ref T))
                    continue;
                AxisAlignedBox3d bt = box(t);
                Index3i ct = canonical(t);
                for (int j = 0; j < near.Count; ++j) {
                    int x = near[j];
                    if (x == r || diag_overlap(bt, nearBox[j]) == false)
                        continue;
                    Index3i u = Mesh.GetTriangle(x);
                    Triangle3d U = triangle(u);
                    if (ExactTriangleIntersection.IsDegenerate(ref U))
                        continue;
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ct, ref T, canonical(u), ref U))
                        pairs.Add(r < x ? (r, x) : (x, r));
                }
            }
            return pairs;
        }

        // the audit of one candidate: each added pair classified, the old and new pair sets of the recount against brute force
        RepairDiagnostics.AuditCandidate diag_audit(int slot, Dictionary<int, Vector3d> many, HashSet<int> removedSet, HashSet<(int, int)> oldPairs,
            HashSet<(int, int)> newPairs, List<(int, int)> addedPairs)
        {
            var a = new RepairDiagnostics.AuditCandidate();
            // (the triangles at the moved vertices, found again from the mesh: not the recount's list)
            var movedT = new HashSet<int>();
            var movedVertex = new bool[Mesh.MaxVertexID];
            foreach (int v in many.Keys) {
                movedVertex[v] = true;
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    movedT.Add(t);
            }
            a.MovedSetDiffers = movedT.SetEquals(removedSet) == false;
            if (diagAuditStamp != Mesh.ShapeTimestamp || diagAuditBox == null || diagAuditBox.Length < Mesh.MaxTriangleID) {
                diagAuditBox = new AxisAlignedBox3d[Mesh.MaxTriangleID];
                foreach (int t in Mesh.TriangleIndices())
                    diagAuditBox[t] = diag_box_now(Mesh.GetTriangle(t));
                diagAuditStamp = Mesh.ShapeTimestamp;
            }
            Dictionary<int, Vector3d> save = movedMany;
            movedMany = null;
            try {
                // (1) - (3) at the unmoved mesh
                foreach (var q in addedPairs) {
                    var p = new RepairDiagnostics.AuditPair { A = q.Item1, B = q.Item2 };
                    Index3i ta = Mesh.GetTriangle(q.Item1), tb = Mesh.GetTriangle(q.Item2);
                    p.ClassA = diag_audit_class(q.Item1, diagClusterSet, movedT);
                    p.ClassB = diag_audit_class(q.Item2, diagClusterSet, movedT);
                    p.Shares = SharedVertexIds(ta, tb);
                    Index3i ca = canonical(ta), cb = canonical(tb);
                    p.TouchBefore = SharedVertexIds(ca, cb) > p.Shares;
                    Triangle3d A = triangle(ta), B = triangle(tb);
                    if (ExactTriangleIntersection.IsDegenerate(ref A) || ExactTriangleIntersection.IsDegenerate(ref B))
                        p.DegenerateBefore = true;
                    else
                        p.IntersectingBefore = TriangleTriangleFilter.IntersectsBeyondShared(ca, ref A, cb, ref B);
                    // (4, within the candidate) the key is ordered, and not there twice (as (a, b) and (b, a))
                    if (q.Item1 >= q.Item2 || newPairs.Contains((q.Item2, q.Item1)))
                        a.KeyBad++;
                    a.Pairs.Add(p);
                }
                // (6) the old pairs by brute force
                HashSet<(int, int)> oldBrute = diag_audit_brute(movedT, movedVertex);
                a.OldMissing = oldBrute.Count(q => oldPairs.Contains(q) == false);
                a.OldExtra = oldPairs.Count(q => oldBrute.Contains(q) == false);
                // ... and the new ones, at the proposed positions
                movedMany = many;
                HashSet<(int, int)> newBrute = diag_audit_brute(movedT, movedVertex);
                a.NewMissing = newBrute.Count(q => newPairs.Contains(q) == false);
                a.NewExtra = newPairs.Count(q => newBrute.Contains(q) == false);
            } finally {
                movedMany = save;
            }
            if (slot >= 0 && slot < RepairDiagnostics.AuditRungs.Length)
                diag.AuditAdd(slot, a);
            return a;
        }

        /// <summary>
        /// (tests) the recount and its audit of one translation, as the stage would count it: the vertices of many to their positions, the
        /// triangles at them removed and added again, the split by cluster. Only inside the cluster stage (AtClusterStageForTests), with the
        /// diagnostics on; tallied at the audit slot (-1: none). Changes nothing of the repair
        /// </summary>
        internal RepairDiagnostics.AuditCandidate AuditMoveForTests(List<int> cluster, Dictionary<int, Vector3d> many, int slot, out RepairDiagnostics.ClusterCount count)
        {
            removed.Clear(); added.Clear(); addedFrom.Clear();
            var seen = new HashSet<int>();
            var vs = new List<int>(many.Keys);
            vs.Sort();
            foreach (int v in vs)
                foreach (int t in Mesh.VtxTrianglesItr(v))
                    if (seen.Add(t)) {
                        removed.Add(t);
                        added.Add(Mesh.GetTriangle(t));
                        addedFrom.Add(removed.Count - 1);
                    }
            diagClusterSet = new HashSet<int>(cluster);
            diagClusterPad = 0;
            movedV = movedV2 = -1;
            movedMany = null;
            diagAuditSlot = slot < 0 ? int.MaxValue : slot;
            try {
                count = diag_recount(many, 0, null);
            } finally {
                diagAuditSlot = -1;
                removed.Clear(); added.Clear(); addedFrom.Clear();
            }
            return diagLastAudit;
        }
        /// <summary> (tests) called at the start of the cluster stage, in place of it (the stage then does nothing) </summary>
        internal Action<MeshRoundingRepair> AtClusterStageForTests;

        // the defects left at the end of Apply, each with its cause (RepairDiagnostics.Cause) and its measures
        void diag_finish(List<int> bad, List<Index2i> pairs, List<List<int>> contacts)
        {
            diagRec = null;
            diagContactSnap = null;
            diag.Diagonal = largestDiagonal;
            diag.EvaluationLimitReached = EvaluationLimitReached;
            diag.StoppedByPairTests = StoppedByPairTests;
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
        /// <summary> the times the joint stage left degenerate triangles of a round unsearched because its own budget was spent (a summary: the
        /// triangles it left are those with DefectRecord.UnsearchedRounds) </summary>
        public long JointBudgetStops;

        // ---- the cluster stage (spike, #1047 H3; recorded only where it ran) ----
        internal static readonly string[] ClusterKindNames = { "patch", "whole", "plane" };
        internal static readonly string[] ClusterReasonNames = { "acc", "nd", "ng", "drift", "lim", "touch", "ref", "room", "nonorm" };
        internal static readonly string[] ClusterNewDefectNames = { "ndf", "ndd", "ndi" };
        /// <summary>
        /// per kind of candidate (patch: one patch translated; whole: the whole cluster translated; plane: the whole cluster projected onto
        /// its plane) and reason: accepted; rejected by improves because it adds a defect (new_defect), removes none (no_gain), is beyond the
        /// drift bound (drift) or met the effort limit (limit); SharedPositionsTouch, a moved vertex onto another vertex's position (touch,
        /// within improves, an evaluation); never evaluated: the candidate refused by try_move_many or a variant with no movable vertex
        /// (fixed, boundary, bowtie, two components: refused), a variant with no room for the first rung (no_room), or no normal (no_normal).
        /// The first five and touch count candidates that reached improves (their sum is ClusterProposals); the last three count variants
        /// or candidates that did not
        /// </summary>
        internal readonly long[,] ClusterRejects = new long[3, 9];
        // (the short names of the lines: acc accepted, nd new_defect, ng no_gain, drift, lim limit, touch, ref refused, room no_room, nonorm
        // no_normal; ndf, ndd, ndi: the new_defect rejections by a fold, a degenerate triangle, an intersection)
        /// <summary> the new_defect rejections by the defect the recount finds: a fold, more degenerate triangles, else more intersections </summary>
        internal readonly long[,] ClusterNewDefect = new long[3, 3];
        /// <summary> the defects at the stage's start; clusters above ClusterMaxTriangles (per round); clusters the budget left untried or cut </summary>
        public int ClusterStageEntryPairs, ClusterStageEntryDegenerate, ClustersTooLarge, ClustersNotTried, ClustersCut;
        /// <summary> candidates recounted (those that got past drift, limit and touch); of them, those that remove a pair; rejected ones that
        /// fold nothing, remove a pair and leave no more defects (count before at most after); accepted ones the recount does not find better </summary>
        public long ClusterRecounted, ClusterRecountRemovesSome, ClusterRecountNoWorseRejected, ClusterAcceptedRecountNotBetter;
        /// <summary> one record per cluster try, in the order of the stage </summary>
        public readonly List<ClusterRecord> Clusters = new List<ClusterRecord>();

        /// <summary> the rungs the tallies hold (the ladder has at most this many; MeshRoundingRepair.ClusterLadderSteps) </summary>
        internal const int ClusterRungs = 48;
        /// <summary> the signs of the tallies: + (along the normal), - (against it), 0 (the plane projection, no ladder: its rung is 0) </summary>
        internal static readonly string[] ClusterSignNames = { "+", "-", "0" };
        /// <summary> the fields of a tally (RungN .. RungAccepted) </summary>
        internal const int RungN = 0, RungRemovesSome = 1, RungRemoved = 2, RungAddedAdjacent = 3, RungAddedInside = 4, RungClean = 5, RungAccepted = 6,
            RungFields = 7;
        /// <summary>
        /// every recounted candidate (of every cluster) by kind, sign (ClusterSignNames) and rung exponent e (the step is 2^e ulps of the
        /// largest coordinate of the moved vertices): candidates; of them those that remove a pair; the pairs removed; the pairs added with
        /// at least one triangle not in the cluster (added_adjacent) and with both in it (added_inside); the candidates that remove a pair
        /// and add none with a triangle outside the cluster (clean); the accepted ones
        /// </summary>
        internal readonly long[,,,] ClusterRung = new long[3, 3, ClusterRungs, RungFields];
        // ---- the audit of the pair counting (#1047): the candidates of kind patch, sign +, at the rungs AuditRungs ----
        /// <summary> the rungs (exponents e) the audit looks at </summary>
        internal static readonly int[] AuditRungs = { 0, 1, 4, 8 };
        /// <summary> the classes of a triangle of an added pair: in the cluster; not in it but at a moved vertex (it moves too); unmoved </summary>
        internal const int AuditCluster = 0, AuditMovedNon = 1, AuditUnmoved = 2;

        /// <summary> an added pair (A &lt; B, triangle ids) and what the audit found about it, at the mesh before the move </summary>
        internal sealed class AuditPair
        {
            public int A, B, ClassA, ClassB;
            /// <summary> the vertex ids the two share (0 to 3) </summary>
            public int Shares;
            /// <summary> intersecting before the move (the exact filter, canonical ids, no box); a triangle degenerate before (not tested);
            /// the two share more canonical ids than vertex ids (they touch at a position two vertices share, SharedPositionsTouch) </summary>
            public bool IntersectingBefore, DegenerateBefore, TouchBefore;
        }

        /// <summary> the audit of one candidate: its added pairs, and the recount's pair sets against brute force </summary>
        internal sealed class AuditCandidate
        {
            public readonly List<AuditPair> Pairs = new List<AuditPair>();
            /// <summary> pairs of the brute force the recount's old (new) set misses, and pairs of that set the brute force does not have </summary>
            public int OldMissing, OldExtra, NewMissing, NewExtra;
            /// <summary> keys not ordered or there both ways; the recount's removed triangles differ from those at the moved vertices </summary>
            public int KeyBad;
            public bool MovedSetDiffers;
            public bool OldMismatch { get { return OldMissing + OldExtra > 0; } }
            public bool NewMismatch { get { return NewMissing + NewExtra > 0; } }
        }

        /// <summary> the audit's sums of one rung over every cluster (and every round) </summary>
        internal sealed class AuditTally
        {
            public long Candidates, Added, Before, DegBefore, TouchBefore, KeyBad, OldMismatch, NewMismatch, MovedSetDiffers;
            public readonly long[] First = new long[3], Second = new long[3], Shares = new long[4];
            /// <summary> the unordered class pairs: cc, cm, cu, mm, mu, uu </summary>
            public readonly long[] Combo = new long[6];
            /// <summary> the added pairs, each once (by triangle ids) </summary>
            public readonly HashSet<(int, int)> Unique = new HashSet<(int, int)>();
        }

        internal readonly AuditTally[] Audit = { new AuditTally(), new AuditTally(), new AuditTally(), new AuditTally() };
        /// <summary> (tests, with KeepCandidates) every audited candidate, with its slot </summary>
        internal readonly List<(int slot, AuditCandidate audit)> AuditCandidates = new List<(int, AuditCandidate)>();

        /// <summary> the index into Combo of two classes (unordered) </summary>
        internal static int AuditCombo(int x, int y)
        {
            if (x > y) { int t = x; x = y; y = t; }
            return x == 0 ? y : x == 1 ? 2 + y : 5;
        }

        internal void AuditAdd(int slot, AuditCandidate a)
        {
            AuditTally t = Audit[slot];
            t.Candidates++;
            if (a.OldMismatch) t.OldMismatch++;
            if (a.NewMismatch) t.NewMismatch++;
            if (a.MovedSetDiffers) t.MovedSetDiffers++;
            t.KeyBad += a.KeyBad;
            foreach (AuditPair p in a.Pairs) {
                t.Added++;
                t.Unique.Add((p.A, p.B));
                if (p.IntersectingBefore) t.Before++;
                if (p.DegenerateBefore) t.DegBefore++;
                if (p.TouchBefore) t.TouchBefore++;
                t.First[p.ClassA]++;
                t.Second[p.ClassB]++;
                t.Combo[AuditCombo(p.ClassA, p.ClassB)]++;
                t.Shares[p.Shares]++;
            }
            if (KeepCandidates)
                AuditCandidates.Add((slot, a));
        }

        /// <summary>
        /// one line per audited rung: "e=E candidates=N added_pairs=A unique=U dup=A-U already_intersecting_before=B deg_before=..
        /// first_cluster/first_movednon/first_unmoved=../../.. second_...=../../.. combo_cc/cm/cu/mm/mu/uu=.. shares0/1/2/3=.. touch_before=..
        /// key_bad=.. moved_set_differs=.. old_mismatch=.. new_mismatch=.." (first: the smaller triangle id of the pair; unique: the pairs
        /// over every cluster and round of the rung, each once)
        /// </summary>
        public IEnumerable<string> AuditLines()
        {
            for (int s = 0; s < AuditRungs.Length; ++s) {
                AuditTally t = Audit[s];
                var sb = new StringBuilder();
                sb.Append("e=").Append(AuditRungs[s]).Append(" candidates=").Append(t.Candidates).Append(" added_pairs=").Append(t.Added)
                    .Append(" unique=").Append(t.Unique.Count).Append(" dup=").Append(t.Added - t.Unique.Count)
                    .Append(" already_intersecting_before=").Append(t.Before).Append(" deg_before=").Append(t.DegBefore)
                    .Append(" first_cluster/first_movednon/first_unmoved=").Append(string.Join("/", t.First))
                    .Append(" second_cluster/second_movednon/second_unmoved=").Append(string.Join("/", t.Second))
                    .Append(" combo_cc/cm/cu/mm/mu/uu=").Append(string.Join("/", t.Combo))
                    .Append(" shares0/1/2/3=").Append(string.Join("/", t.Shares)).Append(" touch_before=").Append(t.TouchBefore)
                    .Append(" key_bad=").Append(t.KeyBad).Append(" moved_set_differs=").Append(t.MovedSetDiffers)
                    .Append(" old_mismatch=").Append(t.OldMismatch).Append(" new_mismatch=").Append(t.NewMismatch);
                yield return sb.ToString();
            }
        }

        /// <summary> (tests) keep one CandidateRecord per recounted candidate in Candidates, and each cluster's triangles </summary>
        internal bool KeepCandidates;
        internal readonly List<CandidateRecord> Candidates = new List<CandidateRecord>();

        /// <summary> (tests) a recounted candidate: its cluster (index in Clusters), variant (patch index, patches for the whole cluster, -1
        /// for the plane), kind, sign, rung, step, its count, the shift of its first moved vertex (ascending id) and the pairs it adds </summary>
        internal sealed class CandidateRecord
        {
            public int Cluster, Variant, Kind, Sign, Exp;
            /// <summary> the ladder's step and its first rung (the step is Base times 2^Exp); NaN for the plane </summary>
            public double Step, Base;
            public bool Accepted;
            public ClusterCount Count;
            public Vector3d Shift;
            public List<(int, int)> AddedPairs;
        }

        /// <summary> the defects at a candidate's triangles, before and after (ids of the triangles; a moved triangle keeps its id) </summary>
        internal sealed class ClusterCount
        {
            public int IntBefore, IntAfter, DegBefore, DegAfter, Removed, Added, Folds, Kind = -1;
            /// <summary> of Added: the pairs with a triangle outside the cluster, and those with both in it </summary>
            public int AddedAdjacent, AddedInside;
            /// <summary> the rung exponent and sign (ClusterSignNames) of the candidate </summary>
            public int Exp = -1, Sign = -1;
            public double StepUlps = double.NaN;
            public int Before { get { return IntBefore + DegBefore; } }
            public int After { get { return IntAfter + DegAfter; } }
            // (the order of BestAll: fewer defects after, then more pairs removed, then the smaller step (the plane after every rung), then
            // the sign; a tie keeps the earlier candidate)
            internal bool BetterOverall(ClusterCount o)
            {
                if (After != o.After) return After < o.After;
                if (Removed != o.Removed) return Removed > o.Removed;
                int e = Sign == 2 ? int.MaxValue : Exp, oe = o.Sign == 2 ? int.MaxValue : o.Exp;
                if (e != oe) return e < oe;
                return Sign < o.Sign;
            }
            // (less bad: no fold first, then the smaller change of the count, then the more pairs removed)
            internal bool BetterThan(ClusterCount o)
            {
                if ((Folds > 0) != (o.Folds > 0)) return Folds == 0;
                if (After - Before != o.After - o.Before) return After - Before < o.After - o.Before;
                return Removed > o.Removed;
            }
        }

        /// <summary> a cluster the stage tried (numbers only) </summary>
        internal sealed class ClusterRecord
        {
            public int Round, Triangles, Patches, MovedVertices, FixedVertices, Layers, AdjacentTriangles;
            /// <summary> the intersecting pairs (of the round's list) with a triangle in the cluster </summary>
            public int Pairs;
            /// <summary> degrees between the normals of cluster triangles across a shared edge; -1 where none share an edge </summary>
            public double MaxDihedral;
            public readonly int[] Proposals = new int[3];
            public readonly bool[] Exact = new bool[3];
            public readonly int[,] Reasons = new int[3, 9];
            /// <summary> the least bad rejected candidate that got as far as the recount, or null </summary>
            public ClusterCount Best;
            /// <summary> the best of all recounted candidates, accepted ones included (ClusterCount.BetterOverall), or null </summary>
            public ClusterCount BestAll;
            /// <summary> (tests, with KeepCandidates) the cluster's triangles </summary>
            public int[] TriangleIds;
            /// <summary> its near-contact component at the stage's entry (measured at its first try, round 0; null otherwise or off) </summary>
            public ContactRecord Contact;
        }

        // ---- the near-contact component of the clusters (#1047; MeshRoundingRepairContact.cs) ----
        /// <summary> the k of the relation NEAR_k: distance at most 2^k ulps of the largest absolute coordinate of the mesh </summary>
        internal static readonly int[] ContactKs = { -2, -1, 0, 1, 2, 3, 4, 8 };

        /// <summary> the measurement of one cluster, per k of ContactKs (MeshRoundingRepair.ContactMeasure), and its gap </summary>
        internal sealed class ContactRecord
        {
            public readonly int[] Ring1 = new int[ContactKs.Length], Closure = new int[ContactKs.Length], Adjacent = new int[ContactKs.Length], NonAdjacent = new int[ContactKs.Length];
            public readonly bool[] Capped = new bool[ContactKs.Length];
            /// <summary> the number of triangles of the mesh at the stage's entry </summary>
            public int MeshTriangles;
            /// <summary> the distance to the nearest non-degenerate triangle outside the cluster that shares no vertex id with it, in ulps of
            /// the largest coordinate; +infinity where there is none </summary>
            public double GapUlps = double.PositiveInfinity;
        }

        // the nearest-rank quantile q of the sorted v
        static double rank(List<double> v, double q)
        {
            int i = (int)Math.Ceiling(q * v.Count) - 1;
            return v[Math.Max(0, Math.Min(v.Count - 1, i))];
        }

        static string ranks(List<double> v, IEnumerable<double> qs)
        {
            if (v.Count == 0)
                return string.Join("/", qs.Select(q => "-"));
            v.Sort();
            var inv = CultureInfo.InvariantCulture;
            return string.Join("/", qs.Select(q => rank(v, q).ToString("G4", inv)));
        }

        /// <summary> the gap's log2 in ulps, a gap of 0 (or below 2^-8 ulps) as -8 </summary>
        internal static double GapLog2(double gapUlps)
        {
            return Math.Log(Math.Max(gapUlps, 1.0 / 256), 2);
        }

        /// <summary>
        /// one line per k of ContactKs over every measured cluster: "k=K clusters=N ring1(min/med/p90/max)=.. closure(min/med/p90/max)=..
        /// capped=C nonadjacent_share=S gap_log2(min/med/p90)=.. gap_zero=Z gap_none=X" (nearest-rank quantiles; closure: the triangles
        /// outside the cluster the BFS reaches, at most the cap, capped: clusters beyond it; nonadjacent_share: of the closure triangles of
        /// all clusters, the share that shares no vertex id with its cluster; gap_log2: log2 of the gap in ulps, a gap of 0 counted as -8 and
        /// in gap_zero, none (no such triangle in the mesh) only in gap_none; "-" where no cluster was measured)
        /// </summary>
        public IEnumerable<string> ContactLines()
        {
            var inv = CultureInfo.InvariantCulture;
            var measured = Clusters.Where(r => r.Contact != null).Select(r => r.Contact).ToList();
            var gaps = new List<double>();
            int zero = 0, none = 0;
            foreach (ContactRecord c in measured) {
                if (double.IsPositiveInfinity(c.GapUlps)) { none++; continue; }
                if (c.GapUlps == 0) zero++;
                gaps.Add(GapLog2(c.GapUlps));
            }
            for (int i = 0; i < ContactKs.Length; ++i) {
                var ring = measured.Select(c => (double)c.Ring1[i]).ToList();
                var closure = measured.Select(c => (double)c.Closure[i]).ToList();
                long all = measured.Sum(c => (long)c.Closure[i]), non = measured.Sum(c => (long)c.NonAdjacent[i]);
                var sb = new StringBuilder();
                sb.Append("k=").Append(ContactKs[i]).Append(" clusters=").Append(measured.Count)
                    .Append(" ring1(min/med/p90/max)=").Append(ranks(ring, new[] { 0.0, 0.5, 0.9, 1.0 }))
                    .Append(" closure(min/med/p90/max)=").Append(ranks(closure, new[] { 0.0, 0.5, 0.9, 1.0 }))
                    .Append(" capped=").Append(measured.Count(c => c.Capped[i]))
                    .Append(" nonadjacent_share=").Append(all > 0 ? ((double)non / all).ToString("G3", inv) : "-")
                    .Append(" gap_log2(min/med/p90)=").Append(ranks(new List<double>(gaps), new[] { 0.0, 0.5, 0.9 }))
                    .Append(" gap_zero=").Append(zero).Append(" gap_none=").Append(none);
                yield return sb.ToString();
            }
        }

        // the categories of diag_cluster_class, per cluster (the flags of one cluster; a cluster counts in each that applies)
        internal const int ClassNoSharedEdge = 0, ClassFlat = 1, ClassBent = 2, ClassFolded = 3, ClassSingle = 4, ClassDegOnly = 5, ClassFixed = 6,
            ClassLayers0 = 7, ClassLayers1 = 8, ClassLayers2 = 9, ClassLayers3 = 10, ClassFold170 = 11, ClassCount = 12;
        internal static readonly string[] ClassNames = { "no_shared_edge", "flat", "bent", "folded", "single_tri", "deg_only", "fixed", "layers0",
            "layers1", "layers2", "layers3p", "fold170" };

        /// <summary> the categories (Class*) a cluster falls in </summary>
        internal static IEnumerable<int> Classes(ClusterRecord r)
        {
            if (r.MaxDihedral < 0) yield return ClassNoSharedEdge;
            else if (r.MaxDihedral < 1) yield return ClassFlat;
            else if (r.MaxDihedral < 90) yield return ClassBent;
            else yield return ClassFolded;
            // (folded counts every crease from 90 degrees; fold170 only the triangles turned back onto their neighbour: more than 170 degrees)
            if (r.MaxDihedral > 170) yield return ClassFold170;
            if (r.Triangles == 1) yield return ClassSingle;
            if (r.Pairs == 0) yield return ClassDegOnly;
            if (r.FixedVertices > 0) yield return ClassFixed;
            yield return r.Layers <= 0 ? ClassLayers0 : r.Layers == 1 ? ClassLayers1 : r.Layers == 2 ? ClassLayers2 : ClassLayers3;
        }

        /// <summary> one line: the clusters tried (all of them) counted by category (ClassNames; flat: largest dihedral below 1 degree,
        /// bent: below 90, folded: 90 or more (a sharp crease or a fold), fold170: more than 170 (a triangle folded back onto its neighbour); layers0: no normal) </summary>
        public string ClusterClassSummary()
        {
            var n = new long[ClassCount];
            foreach (ClusterRecord r in Clusters)
                foreach (int c in Classes(r))
                    n[c]++;
            var sb = new StringBuilder();
            sb.Append("clusters=").Append(Clusters.Count);
            for (int c = 0; c < ClassCount; ++c)
                sb.Append(' ').Append(ClassNames[c]).Append('=').Append(n[c]);
            return sb.ToString();
        }

        /// <summary>
        /// the rung tallies (ClusterRung), one or more lines per kind and sign that has a candidate:
        /// "kind=K sign=S e=E:n/removes_some/removed/added_adjacent/added_inside/clean/accepted ..." (rungs without a candidate left out;
        /// a line holds rungs until it would reach maxChars)
        /// </summary>
        public IEnumerable<string> ClusterRungLines(int maxChars = 580)
        {
            for (int k = 0; k < 3; ++k)
                for (int s = 0; s < 3; ++s) {
                    string head = "kind=" + ClusterKindNames[k] + " sign=" + ClusterSignNames[s];
                    var sb = new StringBuilder(head);
                    bool any = false;
                    for (int e = 0; e < ClusterRungs; ++e) {
                        if (ClusterRung[k, s, e, RungN] == 0)
                            continue;
                        var row = new StringBuilder();
                        row.Append(" e=").Append(e).Append(':');
                        for (int f = 0; f < RungFields; ++f)
                            row.Append(f == 0 ? "" : "/").Append(ClusterRung[k, s, e, f]);
                        if (any && sb.Length + row.Length > maxChars) {
                            yield return sb.ToString();
                            sb = new StringBuilder(head);
                        }
                        sb.Append(row);
                        any = true;
                    }
                    if (any)
                        yield return sb.ToString();
                }
        }

        /// <summary> one line: the stage's counts and the table of ClusterRejects (kind:reason=count, zeros left out) </summary>
        public string ClusterSummary()
        {
            var sb = new StringBuilder();
            sb.Append("entry_pairs=").Append(ClusterStageEntryPairs).Append(" entry_deg=").Append(ClusterStageEntryDegenerate)
                .Append(" clusters=").Append(Clusters.Count).Append(" too_large=").Append(ClustersTooLarge).Append(" not_tried=").Append(ClustersNotTried)
                .Append(" cut=").Append(ClustersCut).Append(" recounted=").Append(ClusterRecounted).Append(" removes_some=").Append(ClusterRecountRemovesSome)
                .Append(" no_worse_rejected=").Append(ClusterRecountNoWorseRejected).Append(" accepted_not_better=").Append(ClusterAcceptedRecountNotBetter);
            for (int k = 0; k < 3; ++k) {
                sb.Append(' ').Append(ClusterKindNames[k]).Append('(');
                bool first = true;
                for (int r = 0; r < 9; ++r)
                    if (ClusterRejects[k, r] != 0) {
                        sb.Append(first ? "" : " ").Append(ClusterReasonNames[r]).Append('=').Append(ClusterRejects[k, r]);
                        first = false;
                    }
                for (int r = 0; r < 3; ++r)
                    if (ClusterNewDefect[k, r] != 0) {
                        sb.Append(first ? "" : " ").Append(ClusterNewDefectNames[r]).Append('=').Append(ClusterNewDefect[k, r]);
                        first = false;
                    }
                sb.Append(')');
            }
            return sb.ToString();
        }

        /// <summary> one line per cluster try, the first max of them (numbers only) </summary>
        public IEnumerable<string> ClusterLines(int max)
        {
            var inv = CultureInfo.InvariantCulture;
            for (int i = 0; i < Clusters.Count && i < max; ++i) {
                ClusterRecord r = Clusters[i];
                var sb = new StringBuilder();
                sb.Append("i=").Append(i).Append(" round=").Append(r.Round).Append(" tris=").Append(r.Triangles).Append(" patches=").Append(r.Patches)
                    .Append(" moved=").Append(r.MovedVertices).Append(" fixed=").Append(r.FixedVertices).Append(" layers=").Append(r.Layers)
                    .Append(" max_dihedral=").Append(r.MaxDihedral.ToString("G4", inv)).Append(" adjacent=").Append(r.AdjacentTriangles);
                for (int k = 0; k < 3; ++k) {
                    sb.Append(' ').Append(ClusterKindNames[k]).Append("(n=").Append(r.Proposals[k]).Append(" exact=").Append(r.Exact[k] ? 1 : 0);
                    for (int q = 0; q < 9; ++q)
                        if (r.Reasons[k, q] != 0)
                            sb.Append(' ').Append(ClusterReasonNames[q]).Append('=').Append(r.Reasons[k, q]);
                    sb.Append(')');
                }
                ClusterCount b = r.Best;
                if (b == null)
                    sb.Append(" best=-");
                else
                    sb.Append(" best=").Append(ClusterKindNames[b.Kind]).Append(" int=").Append(b.IntBefore).Append('>').Append(b.IntAfter)
                        .Append(" deg=").Append(b.DegBefore).Append('>').Append(b.DegAfter).Append(" removed=").Append(b.Removed)
                        .Append(" added=").Append(b.Added).Append(" folds=").Append(b.Folds).Append(" step_ulps=").Append(b.StepUlps.ToString("G4", inv));
                sb.Append(" pairs=").Append(r.Pairs);
                ClusterCount a = r.BestAll;
                if (a == null)
                    sb.Append(" best_all=-");
                else
                    sb.Append(" best_all=").Append(ClusterKindNames[a.Kind]).Append(" best_step_exp=").Append(a.Exp).Append(" best_sign=")
                        .Append(ClusterSignNames[a.Sign]).Append(" best_before=").Append(a.Before).Append(" best_after=").Append(a.After)
                        .Append(" best_removed=").Append(a.Removed).Append(" best_added_adj=").Append(a.AddedAdjacent).Append(" best_added_in=")
                        .Append(a.AddedInside).Append(" best_folds=").Append(a.Folds);
                // (the closure at k = 8, ContactRecord; -1 where not measured: a later round, or the measurement off)
                sb.Append(" contact_k8_closure=").Append(r.Contact != null ? r.Contact.Closure[ContactKs.Length - 1] : -1);
                if (r.Contact != null)
                    sb.Append(" mesh_tris=").Append(r.Contact.MeshTriangles).Append(" closure_by_k=").Append(string.Join("/", r.Contact.Closure));
                yield return sb.ToString();
            }
        }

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
                .Append(" joint_budget_stops=").Append(JointBudgetStops).Append(" diagonal=").Append(Diagonal.ToString("R", inv));
            var edges = new List<double>();
            var rooms = new List<double>();
            foreach (Entry e in Remaining)
                if (e.Kind == DefectKind.Degenerate) {
                    if (double.IsNaN(e.ShortestEdge) == false) edges.Add(e.ShortestEdge);
                    if (double.IsNaN(e.Room) == false) rooms.Add(e.Room);
                }
            sb.Append(" deg_short_edge_over_diag=").Append(quantiles(edges)).Append(" deg_room_share=").Append(quantiles(rooms));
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
