// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

// Alpha wrap features: the plane pass, the crease snap pass, edge splits and flips
namespace gs
{
    internal partial class AlphaWrapFeaturePass
    {
        // ---- passes ----

        bool plane_pass()
        {
            int maxV = Mesh.MaxVertexID;
            for (int vid = 0; vid < maxV; ++vid) {
                if ((vid & 1023) == 0 && CancelF()) return false;
                if (!Mesh.IsVertex(vid)) continue;
                Label l = label(vid);
                if (l.Kind != 1) continue;
                Vector3d v = Mesh.GetVertex(vid);
                double off = l.D - l.N.Dot(v);
                if (Math.Abs(off) < 0.02 * offset) continue;
                if (RecordPlaneOrder != null) RecordPlaneOrder.Add(vid);
                if (try_move(vid, v + off * l.N)) PlaneMoves++; else { Rejected++; PlaneRejected++; if (RetryRefused) refusedPlanes.Add(new RefusedVertex { Vid = vid, Stamp = get_epoch(vid) }); }
            }
            return true;
        }

        // Keep candidate selection in sync with crease_snap_pass_rounds() and ComputeReplayOrder().
        bool crease_snap_pass()
        {
            int maxV = Mesh.MaxVertexID;
            var nbrs = new List<int>();
            for (int vid = 0; vid < maxV; ++vid) {
                if ((vid & 1023) == 0 && CancelF()) return false;
                if (!Mesh.IsVertex(vid)) continue;
                Label la = label(vid);
                if (la.Kind != 1) continue;
                Vector3d a = Mesh.GetVertex(vid);
                double bestD = double.PositiveInfinity;
                bool hasBest = false;
                Vector3d bestX = a;
                Label bestOther = default(Label);
                nbrs.Clear();
                foreach (int nb in Mesh.VtxVerticesItr(vid)) nbrs.Add(nb);
                nbrs.Sort();        // (a fixed order: ties between equally near lines go to the lower vertex id)
                foreach (int nb in nbrs) {
                    Label lb = label(nb);
                    if (!crossing(la, lb)) continue;
                    Vector3d b = Mesh.GetVertex(nb), m, x;
                    if (!crease_point(la, lb, 0.5 * a + 0.5 * b, out m)) continue;
                    double t = edge_param(a, b, m);
                    if (double.IsNaN(t) || t > SnapFraction || !input_crease(la, lb, m)) continue;
                    if (!crease_point(la, lb, a, out x)) continue;
                    double d = safe_dist(x, a);
                    if (!hasBest || d < bestD) { bestD = d; bestX = x; bestOther = lb; hasBest = true; }
                }
                if (!hasBest) continue;
                if (try_move(vid, bestX)) {
                    CreaseSnaps++;
                    set_label(vid, new Label { Kind = 2, N = la.N, D = la.D, N2 = bestOther.N, D2 = bestOther.D });
                } else { Rejected++; if (RetryRefused) refusedCreases.Add(new RefusedVertex { Vid = vid, Stamp = get_epoch(vid) }); }
            }
            return true;
        }

        struct FeatureMoveResult
        {
            public int Vid;
            public Vector3d Target;
            public Label NewLabel;
            public bool Accepted;
        }

        struct CreaseCandResult
        {
            public int Vid;
            public bool HasBest;
            public Vector3d BestX;
            public Label BestOther;
            public int VfQueries, VfAccepted;
            public long VfTicks;
        }

        sealed class FeatureScratch
        {
            public readonly List<int> Ring = new List<int>(12);
            public readonly List<Index3i> Ids = new List<Index3i>(12);
            public readonly List<Triangle3d> NewTris = new List<Triangle3d>(12);
            public readonly List<AxisAlignedBox3d> TriBoxes = new List<AxisAlignedBox3d>(12);
            public readonly List<Vector3d> SweptCorners = new List<Vector3d>(48);
            public readonly List<Triangle3d> SweptFaces = new List<Triangle3d>(48);
            public readonly List<int> Nbrs = new List<int>(12);
            public readonly TriangleHashGrid.QueryBuffer GridBuf = new TriangleHashGrid.QueryBuffer();
        }

        bool prefetch_all_labels(WorkerTeam team)
        {
            int maxV = Mesh.MaxVertexID;
            var todo = new List<int>(Mesh.VertexCount);
            for (int vid = 0; vid < maxV; ++vid)
                if (Mesh.IsVertex(vid) && !labelled[vid])
                    todo.Add(vid);
            if (todo.Count == 0) return true;

            const int Chunk = 4096;
            var fits = new int[Math.Min(Chunk, todo.Count)];
            WorkerTeam labelTeam = VarifoldPrefetch ? team : null;
            for (int off = 0; off < todo.Count; off += Chunk) {
                if (CancelF()) return false;
                int n = Math.Min(Chunk, todo.Count - off);
                int baseOff = off;
                AlphaWrapVertexRounds.Run(labelTeam, n, i => {
                    int vid = todo[baseOff + i];
                    labels[vid] = make_label(Mesh.GetVertex(vid), out fits[i]);
                    labelled[vid] = true;
                });
                for (int i = 0; i < n; ++i)
                    if (fits[i] > 0) { VarifoldPlaneQueries++; if (fits[i] == 2) VarifoldPlanesFitted++; }
            }
            return true;
        }

        void commit_moved_vertex(int vid, Vector3d target, List<int> commitRing, List<int> nbrBuf)
        {
            commitRing.Clear();
            Mesh.GetVtxTrianglesFast(vid, commitRing);
            Mesh.SetVertex(vid, target);
            bump_ring_epoch(vid, nbrBuf);
            for (int r = 0; r < commitRing.Count; ++r) {
                int t = commitRing[r];
                Index3i tv = Mesh.GetTriangle(t);
                grid.Update(t, AlphaWrapVertexRounds.TriBox(Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c)));
            }
        }

        bool plane_pass_rounds(WorkerTeam team, FeatureScratch[] scratches, FeatureMoveResult[] moveResults, AlphaWrapVertexRounds.BoxConflictSet conflicts)
        {
            if (!prefetch_all_labels(team)) return false;

            int maxV = Mesh.MaxVertexID;
            var targets = new Vector3d[maxV];
            var active = new List<int>(Mesh.VertexCount);
            for (int vid = 0; vid < maxV; ++vid) {
                if (!Mesh.IsVertex(vid)) continue;
                Label l = labels[vid];
                if (l.Kind != 1) continue;
                Vector3d v = Mesh.GetVertex(vid);
                double off = l.D - l.N.Dot(v);
                if (Math.Abs(off) < 0.02 * offset) continue;
                targets[vid] = v + off * l.N;
                active.Add(vid);
            }
            if (active.Count == 0) return true;

            int window = moveResults.Length;
            var nextActive = new List<int>(active.Count);
            List<int> commitRing = scratches[0].Ring;
            List<int> nbrBuf = scratches[0].Nbrs;
            Action<int, int> evalBody = (idx, wid) => evaluate_move_slot(scratches[wid], ref moveResults[idx]);

            while (active.Count > 0) {
                int pos = 0;
                nextActive.Clear();
                while (pos < active.Count) {
                    if (CancelF()) return false;
                    conflicts.BeginRound();
                    int batchCount = 0;
                    int consecConflicts = 0;
                    while (pos < active.Count && batchCount < window && !conflicts.HasWide) {
                        int vid = active[pos++];
                        AxisAlignedBox3d bx = AlphaWrapVertexRounds.MoveBox(Mesh, vid, targets[vid]);
                        if (conflicts.TryReserve(ref bx)) {
                            ref FeatureMoveResult r = ref moveResults[batchCount++];
                            r.Vid = vid;
                            r.Target = targets[vid];
                            consecConflicts = 0;
                        } else {
                            nextActive.Add(vid);
                            if (++consecConflicts >= AlphaWrapVertexRounds.MaxConsecutiveConflicts)
                                break;
                        }
                    }
                    if (batchCount == 0) continue;
                    if (RecordPlaneOrder != null) {
                        for (int idx = 0; idx < batchCount; ++idx) RecordPlaneOrder.Add(moveResults[idx].Vid);
                    }
                    PlaneSubRounds++;
                    AlphaWrapVertexRounds.Run(team, batchCount, evalBody);
                    for (int idx = 0; idx < batchCount; ++idx) {
                        ref FeatureMoveResult res = ref moveResults[idx];
                        if (res.Accepted) {
                            commit_moved_vertex(res.Vid, res.Target, commitRing, nbrBuf);
                            PlaneMoves++;
                        } else {
                            Rejected++;
                            PlaneRejected++;
                            if (RetryRefused) refusedPlanes.Add(new RefusedVertex { Vid = res.Vid, Stamp = get_epoch(res.Vid) });
                        }
                    }
                }
                var tmp = active; active = nextActive; nextActive = tmp;
            }
            return true;
        }

        bool crease_snap_pass_rounds(WorkerTeam team, FeatureScratch[] scratches, FeatureMoveResult[] moveResults, AlphaWrapVertexRounds.BoxConflictSet conflicts)
        {
            int maxV = Mesh.MaxVertexID;
            var active = new List<int>();
            var dirty = new bool[maxV];
            List<int> nbrBuf = scratches[0].Nbrs;
            for (int vid = 0; vid < maxV; ++vid) {
                if (!Mesh.IsVertex(vid)) continue;
                Label la = labels[vid];
                if (la.Kind != 1) continue;
                nbrBuf.Clear();
                Mesh.GetVtxNeighborsFast(vid, nbrBuf);
                bool hasCrossing = false;
                for (int i = 0; i < nbrBuf.Count; ++i) {
                    if (crossing(la, labels[nbrBuf[i]])) { hasCrossing = true; break; }
                }
                if (hasCrossing) {
                    active.Add(vid);
                    dirty[vid] = true;
                }
            }
            if (active.Count == 0) return true;

            var hasBest = new bool[maxV];
            var targets = new Vector3d[maxV];
            var bestOthers = new Label[maxV];
            var nextActive = new List<int>(active.Count);
            var toRefresh = new List<int>(active.Count);
            int window = moveResults.Length;
            var candResults = new CreaseCandResult[Math.Min(window, active.Count)];
            List<int> commitRing = scratches[0].Ring;
            Action<int, int> evalMoveBody = (idx, wid) => evaluate_move_slot(scratches[wid], ref moveResults[idx]);

            while (active.Count > 0) {
                toRefresh.Clear();
                for (int i = 0; i < active.Count; ++i) {
                    int vid = active[i];
                    if (dirty[vid]) toRefresh.Add(vid);
                }
                int chunkCap = candResults.Length;
                for (int off = 0; off < toRefresh.Count; off += chunkCap) {
                    if (CancelF()) return false;
                    int n = Math.Min(chunkCap, toRefresh.Count - off);
                    int baseOff = off;
                    AlphaWrapVertexRounds.Run(team, n, (i, wid) => compute_crease_target(scratches[wid], ref candResults[i], toRefresh[baseOff + i]));
                    for (int i = 0; i < n; ++i) {
                        ref CreaseCandResult cs = ref candResults[i];
                        int vid = cs.Vid;
                        VarifoldQueries += cs.VfQueries;
                        VarifoldQueryTicks += cs.VfTicks;
                        InputCreases += cs.VfAccepted;
                        hasBest[vid] = cs.HasBest;
                        targets[vid] = cs.BestX;
                        bestOthers[vid] = cs.BestOther;
                        dirty[vid] = false;
                    }
                }

                // Drop vertices with no valid crease target (a neighbor snapping only removes crossing edges, never creates one)
                int kept = 0;
                for (int i = 0; i < active.Count; ++i) {
                    int vid = active[i];
                    if (hasBest[vid]) active[kept++] = vid;
                }
                if (kept < active.Count)
                    active.RemoveRange(kept, active.Count - kept);
                if (active.Count == 0) break;

                int pos = 0;
                nextActive.Clear();
                while (pos < active.Count) {
                    if (CancelF()) return false;
                    conflicts.BeginRound();
                    int batchCount = 0;
                    int consecConflicts = 0;
                    while (pos < active.Count && batchCount < window && !conflicts.HasWide) {
                        int vid = active[pos++];
                        if (dirty[vid]) {
                            nextActive.Add(vid);
                            continue;
                        }
                        AxisAlignedBox3d bx = AlphaWrapVertexRounds.MoveBox(Mesh, vid, targets[vid]);
                        if (conflicts.TryReserve(ref bx)) {
                            ref FeatureMoveResult r = ref moveResults[batchCount++];
                            r.Vid = vid;
                            r.Target = targets[vid];
                            Label la = labels[vid];
                            Label lb = bestOthers[vid];
                            r.NewLabel = new Label { Kind = 2, N = la.N, D = la.D, N2 = lb.N, D2 = lb.D };
                            consecConflicts = 0;
                        } else {
                            nextActive.Add(vid);
                            if (++consecConflicts >= AlphaWrapVertexRounds.MaxConsecutiveConflicts)
                                break;
                        }
                    }
                    if (batchCount == 0) continue;
                    if (RecordCreaseOrder != null) {
                        for (int idx = 0; idx < batchCount; ++idx) RecordCreaseOrder.Add(moveResults[idx].Vid);
                    }
                    CreaseSubRounds++;
                    AlphaWrapVertexRounds.Run(team, batchCount, evalMoveBody);
                    for (int idx = 0; idx < batchCount; ++idx) {
                        ref FeatureMoveResult res = ref moveResults[idx];
                        if (res.Accepted) {
                            commit_moved_vertex(res.Vid, res.Target, commitRing, nbrBuf);
                            labels[res.Vid] = res.NewLabel;
                            for (int i = 0; i < nbrBuf.Count; ++i)
                                dirty[nbrBuf[i]] = true;
                            CreaseSnaps++;
                        } else {
                            Rejected++;
                            if (RetryRefused) refusedCreases.Add(new RefusedVertex { Vid = res.Vid, Stamp = get_epoch(res.Vid) });
                        }
                    }
                }
                var tmp = active; active = nextActive; nextActive = tmp;
            }
            return true;
        }

        void compute_crease_target(FeatureScratch sc, ref CreaseCandResult cs, int vid)
        {
            cs.Vid = vid;
            cs.HasBest = false;
            cs.BestX = Vector3d.Zero;
            cs.BestOther = default(Label);
            cs.VfQueries = 0;
            cs.VfAccepted = 0;
            cs.VfTicks = 0;

            Label la = labels[vid];
            if (la.Kind != 1) return;
            Vector3d a = Mesh.GetVertex(vid);
            double bestD = double.PositiveInfinity;
            sc.Nbrs.Clear();
            Mesh.GetVtxNeighborsFast(vid, sc.Nbrs);
            sc.Nbrs.Sort();
            for (int i = 0; i < sc.Nbrs.Count; ++i) {
                int nb = sc.Nbrs[i];
                Label lb = labels[nb];
                if (!crossing(la, lb)) continue;
                Vector3d b = Mesh.GetVertex(nb), m, x;
                if (!crease_point(la, lb, 0.5 * a + 0.5 * b, out m)) continue;
                double t = edge_param(a, b, m);
                if (double.IsNaN(t) || t > SnapFraction
                    || !input_crease_readonly(la, lb, m, ref cs.VfQueries, ref cs.VfTicks, ref cs.VfAccepted))
                    continue;
                if (!crease_point(la, lb, a, out x)) continue;
                double d = safe_dist(x, a);
                if (!cs.HasBest || d < bestD) { bestD = d; cs.BestX = x; cs.BestOther = lb; cs.HasBest = true; }
            }
        }

        void evaluate_move_slot(FeatureScratch sc, ref FeatureMoveResult res)
        {
            res.Accepted = false;
            int vid = res.Vid;
            Vector3d x = res.Target;
            if (!x.IsFinite || !far_enough(x)) return;

            sc.Ring.Clear();
            Mesh.GetVtxTrianglesFast(vid, sc.Ring);
            sc.Ids.Clear();
            sc.NewTris.Clear();
            sc.SweptCorners.Clear();
            sc.SweptFaces.Clear();

            int rn = sc.Ring.Count;
            for (int r = 0; r < rn; ++r) {
                int t = sc.Ring[r];
                Index3i tv = Mesh.GetTriangle(t);
                Triangle3d o = new Triangle3d(Mesh.GetVertex(tv.a), Mesh.GetVertex(tv.b), Mesh.GetVertex(tv.c));
                Triangle3d nt = new Triangle3d(tv.a == vid ? x : o.V0, tv.b == vid ? x : o.V1, tv.c == vid ? x : o.V2);
                Vector3d no, nn;
                if (!unit_normal(o, out no) || !NotDegenerate(nt, out nn) || nn.Dot(no) < cosTurn) return;
                if (min_angle(nt) < Math.Min(min_angle(o), MinAngleFloorDegrees) - 1e-9) return;
                if (max_angle(nt) > Math.Max(max_angle(o), MaxAngleCeilingDegrees) + 1e-9) return;
                sc.Ids.Add(tv);
                sc.NewTris.Add(nt);
                if (CheckSweep) {
                    sc.SweptCorners.Add(o.V0); sc.SweptCorners.Add(o.V1); sc.SweptCorners.Add(o.V2); sc.SweptCorners.Add(x);
                    sc.SweptFaces.Add(o);
                    sc.SweptFaces.Add(new Triangle3d(o.V0, o.V1, x));
                    sc.SweptFaces.Add(new Triangle3d(o.V1, o.V2, x));
                    sc.SweptFaces.Add(new Triangle3d(o.V2, o.V0, x));
                }
            }
            if (CheckSweep && Reducer.TetrahedraMeet(inputTree, sc.SweptCorners, sc.SweptFaces))
                return;
            if (Reducer.TrianglesTouch(inputTree, sc.NewTris))
                return;
            if (!AlphaWrapVertexRounds.ClearReadOnly(Mesh, grid, sc.GridBuf, sc.Ids, sc.NewTris, sc.TriBoxes, sc.Ring))
                return;
            res.Accepted = true;
        }

        bool split_pass()
        {
            var cross = new List<int>();
            foreach (int eid in Mesh.EdgeIndices()) {
                Index2i ev = Mesh.GetEdgeV(eid);
                if (crossing(label(ev.a), label(ev.b))) cross.Add(eid);
            }
            CrossingEdges = cross.Count;
            var ids = new List<Index3i>(4);
            var tris = new List<Triangle3d>(4);
            var removed = new HashSet<int>();
            int k = 0;
            foreach (int eid in cross) {
                if ((++k & 1023) == 0 && CancelF()) return false;
                int res = try_split_edge(eid, ids, tris, removed);
                if (res > 0) Splits++;
                else if (res < 0) { Rejected++; if (RetryRefused) refusedSplits.Add(eid); }
            }
            return true;
        }

        // returns +1 if split succeeded, 0 if edge is no longer a valid crossing crease edge, -1 if geometric/exact checks refused it
        int try_split_edge(int eid, List<Index3i> ids, List<Triangle3d> tris, HashSet<int> removed)
        {
            if (!Mesh.IsEdge(eid) || Mesh.IsBoundaryEdge(eid)) return 0;
            Index2i ev = Mesh.GetEdgeV(eid);
            Label la = label(ev.a), lb = label(ev.b);
            if (!crossing(la, lb)) return 0;
            Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b), m;
            if (!crease_point(la, lb, 0.5 * (a + b), out m) || !input_crease(la, lb, m)) return 0;
            // (a, b) in the order of triangle et.a = (a, b, c); et.b = (b, a, d)
            Index2i et = Mesh.GetEdgeT(eid);
            int va = ev.a, vb = ev.b;
            if (!traverses(Mesh.GetTriangle(et.a), va, vb)) { int s = va; va = vb; vb = s; Vector3d sp = a; a = b; b = sp; }
            int vc = opposite(et.a, va, vb), vd = opposite(et.b, va, vb);
            Vector3d c = Mesh.GetVertex(vc), d = Mesh.GetVertex(vd);
            const int NewId = int.MaxValue;
            ids.Clear(); tris.Clear(); removed.Clear();
            ids.Add(new Index3i(va, NewId, vc)); tris.Add(new Triangle3d(a, m, c));
            ids.Add(new Index3i(NewId, vb, vc)); tris.Add(new Triangle3d(m, b, c));
            ids.Add(new Index3i(vb, NewId, vd)); tris.Add(new Triangle3d(b, m, d));
            ids.Add(new Index3i(NewId, va, vd)); tris.Add(new Triangle3d(m, a, d));
            removed.Add(et.a); removed.Add(et.b);
            Triangle3d o0 = new Triangle3d(a, b, c), o1 = new Triangle3d(b, a, d);
            var olds = new[] { o0, o0, o1, o1 };
            if (!shapes_ok(tris, olds, o0, o1) || !far_enough(m)
                || (CheckSweep && sweeps_input(new[] { new Tet(a, b, c, m), new Tet(b, a, d, m) }))
                || !clear(ids, tris, removed))
                return -1;
            DMesh3.EdgeSplitInfo info;
            if (Mesh.SplitEdge(eid, out info) != MeshResult.Ok) return -1;
            Mesh.SetVertex(info.vNew, m);
            set_label(info.vNew, new Label { Kind = 2, N = la.N, D = la.D, N2 = lb.N, D2 = lb.D });
            bump_epoch(va); bump_epoch(vb); bump_epoch(vc); bump_epoch(vd); bump_epoch(info.vNew);
            var changed = new List<int>();
            foreach (int t in Mesh.VtxTrianglesItr(info.vNew)) changed.Add(t);
            regrid(removed, changed);
            return 1;
        }

        // an edge between two non-crease vertices whose opposite vertices are both crease vertices crosses the crease (the
        // vertices snapped in crease_snap_pass are not joined by the splits): flipped, so the edge runs along it
        bool flip_pass()
        {
            var edges = new List<int>(Mesh.EdgeIndices());
            var ids = new List<Index3i>(2);
            var tris = new List<Triangle3d>(2);
            var removed = new HashSet<int>();
            int k = 0;
            foreach (int eid in edges) {
                if ((++k & 1023) == 0 && CancelF()) return false;
                int res = try_flip_edge(eid, ids, tris, removed);
                if (res > 0) Flips++;
                else if (res < 0) { Rejected++; if (RetryRefused) refusedFlips.Add(eid); }
            }
            return true;
        }

        // returns +1 if flip succeeded, 0 if edge is no longer a flip candidate, -1 if geometric/exact checks refused it
        int try_flip_edge(int eid, List<Index3i> ids, List<Triangle3d> tris, HashSet<int> removed)
        {
            if (!Mesh.IsEdge(eid) || Mesh.IsBoundaryEdge(eid)) return 0;
            Index2i ev = Mesh.GetEdgeV(eid);
            Index2i et = Mesh.GetEdgeT(eid);
            int va = ev.a, vb = ev.b;
            if (!traverses(Mesh.GetTriangle(et.a), va, vb)) { int s = va; va = vb; vb = s; }
            int vc = opposite(et.a, va, vb), vd = opposite(et.b, va, vb);
            Label la = label(va), lb = label(vb), lc = label(vc), ld = label(vd);
            if (lc.Kind < 2 || ld.Kind < 2) return 0;
            if (la.Kind >= 2 && lb.Kind >= 2) return 0;
            if (la.Kind == 1 && lb.Kind == 1 && la.N.Dot(lb.N) >= cosCrease) return 0;
            if (Mesh.FindEdge(vc, vd) != DMesh3.InvalidID) return 0;
            Vector3d a = Mesh.GetVertex(va), b = Mesh.GetVertex(vb), c = Mesh.GetVertex(vc), d = Mesh.GetVertex(vd);
            // (a, b, c), (b, a, d) -> (c, a, d), (d, b, c), the same orientation
            ids.Clear(); tris.Clear(); removed.Clear();
            ids.Add(new Index3i(vc, va, vd)); tris.Add(new Triangle3d(c, a, d));
            ids.Add(new Index3i(vd, vb, vc)); tris.Add(new Triangle3d(d, b, c));
            removed.Add(et.a); removed.Add(et.b);
            Triangle3d o0 = new Triangle3d(a, b, c), o1 = new Triangle3d(b, a, d);
            if (!shapes_ok(tris, null, o0, o1)
                || (CheckSweep && sweeps_input(new[] { new Tet(a, b, c, d) }))
                || !clear(ids, tris, removed))
                return -1;
            DMesh3.EdgeFlipInfo info;
            if (Mesh.FlipEdge(eid, out info) != MeshResult.Ok) return -1;
            bump_epoch(va); bump_epoch(vb); bump_epoch(vc); bump_epoch(vd);
            regrid(removed, new[] { info.t0, info.t1 });
            return 1;
        }
    }
}
