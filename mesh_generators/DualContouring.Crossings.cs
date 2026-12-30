// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // the sign-changing edges and their cells, also updated incrementally
    public partial class DualContouring
    {
        // state of the last completed sparse refined FindCrossings(), for incremental updates when SetRefinement
        // grows the refined region monotonically at the same factor F
        bool incValid;
        int incF;
        AxisAlignedBox3d incBounds;
        double incCellSize, incIsoValue;
        bool incInsideIsLess;
        IEnumerable<Vector3i> incCandidateCells;
        int incCandidateCount;
        Func<Vector3i, double> incNodeValueF, incFineNodeValueF, incUnpropagatedNodeValueF, incUnpropagatedFineNodeValueF;
        bool incHadHiddenGap, incHadHiddenWall;
        Func<Vector3d, Vector3d, bool> incHiddenGapF, incHiddenWallF;
        HashSet<long> incRefined;
        HashSet<long> incCandidateKeys;
        List<Cell> incAllCells;
        List<GridEdge> incCrossings;
        List<GridEdge> incInsideEdges, incOutsideEdges;

        Vector3i coarse_block(Cell cell) { return cell.Coarse ? cell.Min / F : fdiv(cell.Min, F); }

        bool can_update_incrementally(out List<Vector3i> delta)
        {
            delta = null;
            if (!incValid || F <= 1 || F != incF || refined == null || refinedList == null || incRefined == null)
                return false;
            if (Bounds != incBounds || CellSize != incCellSize || IsoValue != incIsoValue || InsideIsLess != incInsideIsLess)
                return false;
            if (!ReferenceEquals(CandidateCells, incCandidateCells))
                return false;
            var candColl = CandidateCells as ICollection<Vector3i>;
            if (candColl == null || candColl.Count != incCandidateCount)
                return false;
            if (!Equals(NodeValueF, incNodeValueF) || !Equals(FineNodeValueF, incFineNodeValueF)
                || !Equals(UnpropagatedNodeValueF, incUnpropagatedNodeValueF) || !Equals(UnpropagatedFineNodeValueF, incUnpropagatedFineNodeValueF))
                return false;
            if (HiddenGapF != null && (!incHadHiddenGap || !Equals(HiddenGapF, incHiddenGapF)))
                return false;
            if (HiddenWallF != null && (!incHadHiddenWall || !Equals(HiddenWallF, incHiddenWallF)))
                return false;
            if (incRefined.Count > refined.Count)
                return false;
            foreach (long k in incRefined) {
                if (!refined.Contains(k))
                    return false;
            }
            delta = new List<Vector3i>(refined.Count - incRefined.Count);
            foreach (Vector3i c in refinedList) {
                if (!incRefined.Contains(node_key(c)))
                    delta.Add(c);
            }
            return true;
        }

        void save_incremental_state(HashSet<long> candidateKeys, List<Cell> allCells, List<GridEdge> crossingsList, List<GridEdge> insideEdges, List<GridEdge> outsideEdges)
        {
            if (!sparse || F <= 1 || refined == null || CancelF()) {
                incValid = false;
                return;
            }
            var candColl = CandidateCells as ICollection<Vector3i>;
            if (candColl == null) {
                incValid = false;
                return;
            }
            incValid = true;
            incF = F;
            incBounds = Bounds;
            incCellSize = CellSize;
            incIsoValue = IsoValue;
            incInsideIsLess = InsideIsLess;
            incCandidateCells = CandidateCells;
            incCandidateCount = candColl.Count;
            incNodeValueF = NodeValueF;
            incFineNodeValueF = FineNodeValueF;
            incUnpropagatedNodeValueF = UnpropagatedNodeValueF;
            incUnpropagatedFineNodeValueF = UnpropagatedFineNodeValueF;
            incHadHiddenGap = HiddenGapF != null;
            incHadHiddenWall = HiddenWallF != null;
            incHiddenGapF = HiddenGapF;
            incHiddenWallF = HiddenWallF;
            incRefined = refined;
            incCandidateKeys = candidateKeys;
            incAllCells = allCells;
            incCrossings = crossingsList;
            incInsideEdges = insideEdges;
            incOutsideEdges = outsideEdges;
        }

        List<GridEdge> find_crossings()
        {
            List<GridEdge> crossings = new List<GridEdge>();
            HiddenEdges = new List<HiddenEdge>();
            HiddenGapEdges = HiddenWallEdges = 0;
            if (sparse == false) {
                for (int k = 0; k < NK; ++k) {
                    for (int j = 0; j < NJ; ++j) {
                        for (int i = 0; i < NI; ++i) {
                            int c = i + NI * (j + NJ * k);
                            bool inside = is_inside(grid_value(c));
                            if (i + 1 < NI && inside != is_inside(grid_value(c + 1))) crossings.Add(new GridEdge(new Vector3i(i, j, k), 0, true));
                            if (j + 1 < NJ && inside != is_inside(grid_value(c + NI))) crossings.Add(new GridEdge(new Vector3i(i, j, k), 1, true));
                            if (k + 1 < NK && inside != is_inside(grid_value(c + NI * NJ))) crossings.Add(new GridEdge(new Vector3i(i, j, k), 2, true));
                        }
                    }
                }
                return crossings;
            }

            if (NodeValuesAreStored && F == 1 && HiddenGapF == null && HiddenWallF == null && candidate_crossings(crossings))
                return crossings;

            // sparse: the edges of each candidate cell, then of every cell around a crossing edge that was
            // not a candidate (its other edges can cross too; without them the surface would have holes),
            // until no new cells come up. Corners of each batch of cells are evaluated in parallel first.
            // With refinement, candidates inside refined cells are replaced by the fine candidates.
            int candCap = CandidateCells is ICollection<Vector3i> candColl ? candColl.Count : 0;
            List<Cell> cells = candCap > 0 ? new List<Cell>(candCap) : new List<Cell>();
            HashSet<long> visited = candCap > 0 ? new HashSet<long>(Math.Min(Math.Max(candCap * 2, 64), 1 << 22), EdgeKeyComparer.Instance) : new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in CandidateCells) {
                if (is_refined(c))
                    continue;
                Cell cell = new Cell(F * c, true);
                if (visited.Add(cell_key(cell)))
                    cells.Add(cell);
            }
            if (F > 1 && fineCandidates != null) {
                foreach (Vector3i c in fineCandidates) {
                    if (is_refined(fdiv(c, F)) == false)
                        continue;
                    Cell cell = new Cell(c, false);
                    if (visited.Add(cell_key(cell)))
                        cells.Add(cell);
                }
            }
            HashSet<long> candidateKeys = F > 1 ? new HashSet<long>(visited, EdgeKeyComparer.Instance) : null;
            HashSet<long>[] seen = new_seen_edges(candCap > 0 ? candCap / 2 : 64);
            List<GridEdge> insideEdges = new List<GridEdge>(), outsideEdges = new List<GridEdge>();
            List<Cell> allCells = new List<Cell>(cells);
            run_sparse_flood_fill(cells, visited, allCells, seen, crossings, insideEdges, outsideEdges);
            finish_sparse_crossings(allCells, crossings, insideEdges, outsideEdges);
            save_incremental_state(candidateKeys, allCells, crossings, insideEdges, outsideEdges);
            return crossings;
        }

        static HashSet<long>[] new_seen_edges(int cap)
        {
            int c = Math.Min(Math.Max(cap, 64), 1 << 20);
            var arr = new HashSet<long>[6];
            for (int i = 0; i < 6; ++i)
                arr[i] = new HashSet<long>(c, EdgeKeyComparer.Instance);
            return arr;
        }

        bool mark_seen(HashSet<long>[] seen, GridEdge e)
        {
            return seen[e.Axis * 2 + (e.Coarse ? 1 : 0)].Add(node_key(e.Start));
        }

        // Direct-mapped L1 cache over node_value within a single eval_corners wave (adjacent cells share corners up to 8x).
        sealed class CornerCache
        {
            const int Size = 2048;
            const int Mask = Size - 1;
            readonly long[] keys = new long[Size];
            readonly double[] vals = new double[Size];
            readonly byte[] used = new byte[Size];

            public double Get(Vector3i n, Func<Vector3i, double> eval)
            {
                long k = node_key(n);
                int slot = (int)(((ulong)k ^ ((ulong)k >> 21) ^ ((ulong)k >> 42)) & Mask);
                if (used[slot] != 0 && keys[slot] == k)
                    return vals[slot];
                double v = eval(n);
                keys[slot] = k;
                vals[slot] = v;
                used[slot] = 1;
                return v;
            }
        }

        /// <summary> (tests) the last search took its crossings from the candidate cells </summary>
        internal bool CrossingsFromCandidates;

        // The unrefined sparse grid whose candidate cells are closed: every cell around a crossing edge of a candidate is a
        // candidate (MeshOffset passes all sign-changing cells). The search below then finds nothing beyond them, so its
        // crossings are the edges from the origin corner of each candidate, here without hashing every edge (#3201). Same
        // order: by node, then axis. false (nothing added): not closed, the search runs.
        bool candidate_crossings(List<GridEdge> crossings)
        {
            CrossingsFromCandidates = false;
            var keys = new List<long>();
            var set = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in CandidateCells) {
                // node_of reads a key back only inside the range of the keys (MeshOffset's sparse grid can be larger):
                // there the search runs, as before this shortcut
                if (Math.Min(c.x, Math.Min(c.y, c.z)) <= -KeyBias || Math.Max(c.x, Math.Max(c.y, c.z)) >= KeyBias - 1)
                    return false;
                if (set.Add(node_key(c)))
                    keys.Add(node_key(c));
            }
            keys.Sort();
            int n = keys.Count;
            byte[] own = new byte[n];       // bit a: the edge along axis a from the origin corner crosses
            int open = 0;
            Action<int> one = (idx) => {
                Vector3i min = node_of(keys[idx]);
                int inside = 0;
                for (int lc = 0; lc < 8; ++lc)
                    if (is_inside(node_value(min + local_offset(lc))))
                        inside |= 1 << lc;
                for (int le = 0; le < 12; ++le) {
                    Index2i ce = cube_edge_corners[le];
                    if (((inside >> ce.a) & 1) == ((inside >> ce.b) & 1))
                        continue;
                    int axis = le / 4;
                    Vector3i start = min + local_offset(ce.a);
                    if (start == min)
                        own[idx] |= (byte)(1 << axis);
                    for (int q = 0; q < 4; ++q) {
                        Vector3i p = start;
                        p[(axis + 1) % 3] += edge_du[q]; p[(axis + 2) % 3] += edge_dv[q];
                        if (p != min && !set.Contains(node_key(p))) {
                            System.Threading.Interlocked.Exchange(ref open, 1);
                            return;
                        }
                    }
                }
            };
            if (ParallelCompute)
                gParallel.ForIndex(n, one);
            else
                for (int idx = 0; idx < n; ++idx) one(idx);
            if (open != 0)
                return false;
            CrossingsFromCandidates = true;
            for (int idx = 0; idx < n; ++idx) {
                if (own[idx] == 0)
                    continue;
                Vector3i min = node_of(keys[idx]);
                for (int axis = 0; axis < 3; ++axis)
                    if ((own[idx] & (1 << axis)) != 0)
                        crossings.Add(new GridEdge(min, axis, true));
            }
            return true;
        }

        // Incremental sparse crossing search after refined grew monotonically by delta at the same factor F.
        // Only coarse cells in delta and their face/edge neighbours (dirtyZone) can have changed node values,
        // interface decisions or edge classifications; every clean candidate cell outside dirtyZone is
        // unconditionally visited and every edge owned by at least one such cell keeps its exact classification.
        // Non-candidate cells are re-reached through the flood-fill so vanishing crossings cannot leave ghost
        // cycles; if any dirty boundary cell that could own a surviving interface decision is not revisited,
        // falls back to the full search so the result is always bit-identical.
        List<GridEdge> find_crossings_incremental(List<Vector3i> delta)
        {
            HashSet<long> deltaKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            HashSet<long> dirtyZone = new HashSet<long>(EdgeKeyComparer.Instance);
            var invalidatedFaces = new HashSet<EdgeKey>();
            Action<Vector3i, int> invalidateFace = (P, faceAxis) => {
                EdgeKey fk = new EdgeKey() { Node = node_key(P), Code = faceAxis };
                if (!invalidatedFaces.Add(fk))
                    return;
                faceDecisions.TryRemove(fk, out _);
                int fu = (faceAxis + 1) % 3, fv = (faceAxis + 2) % 3;
                Vector3i fn0 = F * P;
                for (int j = 1; j < F; ++j)
                    for (int i = 1; i < F; ++i)
                        sparseValues.TryRemove(node_key(fn0 + axis_vec(fu, i) + axis_vec(fv, j)), out _);
            };
            foreach (Vector3i c in delta) {
                deltaKeys.Add(node_key(c));
                for (int dz = -1; dz <= 1; ++dz)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dx = -1; dx <= 1; ++dx)
                            if (Math.Abs(dx) + Math.Abs(dy) + Math.Abs(dz) <= 2)
                                dirtyZone.Add(node_key(new Vector3i(c.x + dx, c.y + dy, c.z + dz)));

                // invalidate interface decisions and interior fine node values on the 12 coarse edges of c
                // and all 4 coarse faces incident to each edge (the 6 faces of c plus the adjacent interface faces
                // whose face_decision may have been the sole caller of edge_decision for that edge)
                for (int le = 0; le < 12; ++le) {
                    Index2i ce = cube_edge_corners[le];
                    Vector3i E = c + local_offset(ce.a);
                    int axis = le / 4;
                    edgeDecisions.TryRemove(new EdgeKey() { Node = node_key(E), Code = axis }, out _);
                    Vector3i n0 = F * E;
                    for (int t = 1; t < F; ++t)
                        sparseValues.TryRemove(node_key(n0 + axis_vec(axis, t)), out _);
                    int u = (axis + 1) % 3, v = (axis + 2) % 3;
                    invalidateFace(E, u);
                    invalidateFace(E - axis_vec(v, 1), u);
                    invalidateFace(E, v);
                    invalidateFace(E - axis_vec(u, 1), v);
                }
            }

            // fine candidate keys of the new call (for checking clean fine candidates and recording candidateKeys)
            HashSet<long> newFineCandKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            if (fineCandidates != null) {
                foreach (Vector3i c in fineCandidates) {
                    if (is_refined(fdiv(c, F)))
                        newFineCandKeys.Add(cell_key(new Cell(c, false)));
                }
            }

            // only clean CANDIDATE cells are kept unconditionally in cleanVisited: non-candidate cells (which
            // were only reached by flood-fill) are left to be rediscovered so a vanished dirty crossing cannot
            // leave a self-sustaining ghost cycle across the dirtyZone boundary
            HashSet<long> cleanVisited = new HashSet<long>(EdgeKeyComparer.Instance);
            HashSet<long> visited = new HashSet<long>(EdgeKeyComparer.Instance);
            HashSet<long> candidateKeys = new HashSet<long>(EdgeKeyComparer.Instance);
            List<Cell> allCells = new List<Cell>(incAllCells.Count);
            List<long> prevDirtyBoundary = new List<long>();
            foreach (Cell cell in incAllCells) {
                Vector3i blk = coarse_block(cell);
                long bk = node_key(blk);
                long ck = cell_key(cell);
                if (!dirtyZone.Contains(bk)) {
                    if (incCandidateKeys != null && incCandidateKeys.Contains(ck)) {
                        if (!cell.Coarse && !newFineCandKeys.Contains(ck)) {
                            // caller dropped a fine candidate in a clean block: its surviving interface decisions may be stale
                            sparseValues = new ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance);
                            edgeDecisions = new ConcurrentDictionary<EdgeKey, EdgeDecision>();
                            faceDecisions = new ConcurrentDictionary<EdgeKey, FaceDecision>();
                            return find_crossings();
                        }
                        if (cleanVisited.Add(ck)) {
                            visited.Add(ck);
                            candidateKeys.Add(ck);
                            allCells.Add(cell);
                        }
                    }
                } else if (!deltaKeys.Contains(bk) && dirty_cell_needs_visit_check(cell, blk, deltaKeys, dirtyZone)) {
                    prevDirtyBoundary.Add(ck);
                }
            }

            List<GridEdge> crossings = new List<GridEdge>(incCrossings.Count);
            HashSet<long>[] seen = new_seen_edges(incCrossings.Count);
            List<Cell> cells = new List<Cell>();
            foreach (GridEdge e in incCrossings) {
                bool touchesClean = false;
                for (int q = 0; q < 4; ++q) {
                    Cell qc;
                    if (quadrant_cell(e, q, out qc) && cleanVisited.Contains(cell_key(qc))) {
                        touchesClean = true;
                        break;
                    }
                }
                if (!touchesClean)
                    continue;
                crossings.Add(e);
                mark_seen(seen, e);
                // any neighbour (dirty, or non-candidate clean) adjacent to a kept clean crossing is reachable through it
                for (int q = 0; q < 4; ++q) {
                    Cell qc;
                    if (quadrant_cell(e, q, out qc) && visited.Add(cell_key(qc))) {
                        cells.Add(qc);
                        allCells.Add(qc);
                    }
                }
            }

            List<GridEdge> insideEdges = new List<GridEdge>(), outsideEdges = new List<GridEdge>();
            if (HiddenGapF != null && incInsideEdges != null) {
                foreach (GridEdge e in incInsideEdges) {
                    bool touchesClean = false;
                    for (int q = 0; q < 4; ++q) {
                        Cell qc;
                        if (quadrant_cell(e, q, out qc) && cleanVisited.Contains(cell_key(qc))) { touchesClean = true; break; }
                    }
                    if (touchesClean) {
                        insideEdges.Add(e);
                        mark_seen(seen, e);
                    }
                }
            }
            if (HiddenWallF != null && incOutsideEdges != null) {
                foreach (GridEdge e in incOutsideEdges) {
                    bool touchesClean = false;
                    for (int q = 0; q < 4; ++q) {
                        Cell qc;
                        if (quadrant_cell(e, q, out qc) && cleanVisited.Contains(cell_key(qc))) { touchesClean = true; break; }
                    }
                    if (touchesClean) {
                        outsideEdges.Add(e);
                        mark_seen(seen, e);
                    }
                }
            }

            foreach (Vector3i c in CandidateCells) {
                if (is_refined(c) || !dirtyZone.Contains(node_key(c)))
                    continue;
                Cell cell = new Cell(F * c, true);
                long ck = cell_key(cell);
                candidateKeys.Add(ck);
                if (visited.Add(ck)) {
                    cells.Add(cell);
                    allCells.Add(cell);
                }
            }
            if (fineCandidates != null) {
                foreach (Vector3i c in fineCandidates) {
                    if (is_refined(fdiv(c, F)) == false)
                        continue;
                    Cell cell = new Cell(c, false);
                    long ck = cell_key(cell);
                    candidateKeys.Add(ck);
                    if (visited.Add(ck)) {
                        cells.Add(cell);
                        allCells.Add(cell);
                    }
                }
            }

            run_sparse_flood_fill(cells, visited, allCells, seen, crossings, insideEdges, outsideEdges);

            // soundness check: if every dirty boundary cell that could touch a surviving interface decision
            // is still visited, no surviving edge/face decision is stale
            foreach (long dk in prevDirtyBoundary) {
                if (!visited.Contains(dk)) {
                    sparseValues = new ConcurrentDictionary<long, double>(EdgeKeyComparer.Instance);
                    edgeDecisions = new ConcurrentDictionary<EdgeKey, EdgeDecision>();
                    faceDecisions = new ConcurrentDictionary<EdgeKey, FaceDecision>();
                    return find_crossings();
                }
            }

            HiddenEdges = new List<HiddenEdge>();
            HiddenGapEdges = HiddenWallEdges = 0;
            finish_sparse_crossings(allCells, crossings, insideEdges, outsideEdges);
            save_incremental_state(candidateKeys, allCells, crossings, insideEdges, outsideEdges);
            LastFindCrossingsIncremental = true;
            return crossings;
        }

        // true if a previously visited cell in dirtyZone \ delta could touch a clean cell (outside dirtyZone)
        // or a surviving interface edge/face (between a refined and an unrefined block, neither in delta);
        // fine cells strictly inside a refined block or touching only delta cannot affect either
        bool dirty_cell_needs_visit_check(Cell cell, Vector3i blk, HashSet<long> deltaKeys, HashSet<long> dirtyZone)
        {
            if (cell.Coarse)
                return true;
            int rx = cell.Min.x - F * blk.x, ry = cell.Min.y - F * blk.y, rz = cell.Min.z - F * blk.z;
            int x0 = rx == 0 ? -1 : 0, x1 = rx == F - 1 ? 1 : 0;
            int y0 = ry == 0 ? -1 : 0, y1 = ry == F - 1 ? 1 : 0;
            int z0 = rz == 0 ? -1 : 0, z1 = rz == F - 1 ? 1 : 0;
            for (int dz = z0; dz <= z1; ++dz) {
                for (int dy = y0; dy <= y1; ++dy) {
                    for (int dx = x0; dx <= x1; ++dx) {
                        int d = Math.Abs(dx) + Math.Abs(dy) + Math.Abs(dz);
                        if (d == 0 || d > 2)
                            continue;
                        Vector3i nb = new Vector3i(blk.x + dx, blk.y + dy, blk.z + dz);
                        long nbk = node_key(nb);
                        if (deltaKeys.Contains(nbk))
                            continue;
                        if (!dirtyZone.Contains(nbk) || !is_refined(nb))
                            return true;
                    }
                }
            }
            return false;
        }

        void run_sparse_flood_fill(List<Cell> cells, HashSet<long> visited, List<Cell> allCells, HashSet<long>[] seen,
            List<GridEdge> crossings, List<GridEdge> insideEdges, List<GridEdge> outsideEdges)
        {
            List<GridEdge> edges = new List<GridEdge>(12);
            bool needHidden = HiddenGapF != null || HiddenWallF != null;
            Func<Vector3i, double> evalNode = node_value;
            while (cells.Count > 0) {
                List<Cell> batch = cells;
                byte[] masks = new byte[batch.Count];
                Action<int, CornerCache> eval_corners = (idx, cc) => {
                    Cell cell = batch[idx];
                    if (!cell.Coarse || F == 1) {
                        int m = 0;
                        Vector3i min = cell.Min;
                        for (int lc = 0; lc < 8; ++lc)
                            if (is_inside(cc.Get(min + local_offset(lc), evalNode)))
                                m |= 1 << lc;
                        masks[idx] = (byte)m;
                    } else {
                        int s = cell_size(cell);
                        for (int lc = 0; lc < 8; ++lc)
                            cc.Get(cell.Min + s * local_offset(lc), evalNode);
                        List<GridEdge> ce = new List<GridEdge>();
                        cell_edges(cell, ce);
                        foreach (GridEdge e in ce) {
                            cc.Get(e.Start, evalNode); cc.Get(e.End(F), evalNode);
                        }
                    }
                };
                if (ParallelCompute)
                    gParallel.ForRange(batch.Count, () => new CornerCache(), eval_corners);
                else {
                    var cc = new CornerCache();
                    for (int idx = 0; idx < batch.Count; ++idx) eval_corners(idx, cc);
                }

                cells = new List<Cell>();
                for (int bi = 0; bi < batch.Count; ++bi) {
                    Cell cell = batch[bi];
                    if (!cell.Coarse || F == 1) {
                        byte m = masks[bi];
                        if (!needHidden) {
                            if (m == 0 || m == 255)
                                continue;
                            for (int le = 0; le < 12; ++le) {
                                Index2i ce = cube_edge_corners[le];
                                if (((m >> ce.a) & 1) == ((m >> ce.b) & 1))
                                    continue;
                                GridEdge e = new GridEdge(cell.Min + local_offset(ce.a), le >> 2, cell.Coarse);
                                if (!mark_seen(seen, e))
                                    continue;
                                crossings.Add(e);
                                for (int q = 0; q < 4; ++q) {
                                    Cell nc;
                                    if (quadrant_cell(e, q, out nc) && (SearchWithinF == null || !nc.Coarse || SearchWithinF(fdiv(nc.Min, F))) && visited.Add(cell_key(nc))) {
                                        cells.Add(nc);
                                        allCells.Add(nc);
                                    }
                                }
                            }
                        } else {
                            for (int le = 0; le < 12; ++le) {
                                Index2i ce = cube_edge_corners[le];
                                GridEdge e = new GridEdge(cell.Min + local_offset(ce.a), le >> 2, cell.Coarse);
                                if (!mark_seen(seen, e))
                                    continue;
                                bool aInside = ((m >> ce.a) & 1) != 0;
                                if (aInside != (((m >> ce.b) & 1) != 0)) {
                                    crossings.Add(e);
                                    for (int q = 0; q < 4; ++q) {
                                        Cell nc;
                                        if (quadrant_cell(e, q, out nc) && (SearchWithinF == null || !nc.Coarse || SearchWithinF(fdiv(nc.Min, F))) && visited.Add(cell_key(nc))) {
                                            cells.Add(nc);
                                            allCells.Add(nc);
                                        }
                                    }
                                } else if (aInside && HiddenGapF != null)
                                    insideEdges.Add(e);
                                else if (!aInside && HiddenWallF != null)
                                    outsideEdges.Add(e);
                            }
                        }
                    } else {
                        cell_edges(cell, edges);
                        foreach (GridEdge e in edges) {
                            if (!mark_seen(seen, e))
                                continue;
                            bool aInside = is_inside(node_value(e.Start));
                            if (aInside != is_inside(node_value(e.End(F)))) {
                                crossings.Add(e);
                                for (int q = 0; q < 4; ++q) {
                                    Cell nc;
                                    if (quadrant_cell(e, q, out nc) && (SearchWithinF == null || !nc.Coarse || SearchWithinF(fdiv(nc.Min, F))) && visited.Add(cell_key(nc))) {
                                        cells.Add(nc);
                                        allCells.Add(nc);
                                    }
                                }
                            } else if (aInside && HiddenGapF != null)
                                insideEdges.Add(e);
                            else if (!aInside && HiddenWallF != null)
                                outsideEdges.Add(e);
                        }
                    }
                }
            }
        }

        // the hidden gap / wall results are of the grid edges of one grid and of one function
        Vector3d hiddenOrigin;
        double hiddenCellSize;
        Func<Vector3d, Vector3d, bool> hiddenGapOfResults, hiddenWallOfResults;
        void keep_hidden_results()
        {
            bool same = hiddenOrigin == Bounds.Min && hiddenCellSize == CellSize
                && (HiddenGapF == null || hiddenGapOfResults == null || Equals(HiddenGapF, hiddenGapOfResults))
                && (HiddenWallF == null || hiddenWallOfResults == null || Equals(HiddenWallF, hiddenWallOfResults));
            if (!same) {
                hiddenResults = new ConcurrentDictionary<EdgeKey, HiddenEdge?>();
                hiddenGapOfResults = hiddenWallOfResults = null;
            }
            hiddenOrigin = Bounds.Min; hiddenCellSize = CellSize;
            if (HiddenGapF != null) hiddenGapOfResults = HiddenGapF;
            if (HiddenWallF != null) hiddenWallOfResults = HiddenWallF;
        }

        void finish_sparse_crossings(List<Cell> allCells, List<GridEdge> crossings, List<GridEdge> insideEdges, List<GridEdge> outsideEdges)
        {
            var gapTimer = System.Diagnostics.Stopwatch.StartNew();
            // the outside diagonal of ambiguous faces (diagonal sign pattern): the face rule connects the
            // outside corners and separates the inside ones; material crossing the diagonal (a wall along the
            // other diagonal) is a hidden wall too
            List<GridEdge> diagonals = new List<GridEdge>();
            List<Vector3i> diagonalEnds = new List<Vector3i>();
            if (HiddenWallF != null) {
                HashSet<EdgeKey> seenFaces = new HashSet<EdgeKey>();
                foreach (Cell cell in allCells) {
                    int sz = cell_size(cell);
                    for (int f = 0; f < 6; ++f) {
                        int axis = f / 2, side = f % 2;
                        if (cell.Coarse && F > 1) {
                            Vector3i nb = cell.Min / F; nb[axis] += side == 0 ? -1 : 1;
                            if (is_refined(nb)) continue;       // split into fine faces
                        }
                        Vector3i fmin = cell.Min + axis_vec(axis, side * sz);
                        if (seenFaces.Add(new EdgeKey() { Node = node_key(fmin), Code = axis * 2 + (cell.Coarse ? 1 : 0) }) == false)
                            continue;
                        Index4i fc = cube_faces[f];
                        Vector3i[] corner = { cell.Min + sz * local_offset(fc.a), cell.Min + sz * local_offset(fc.b),
                                              cell.Min + sz * local_offset(fc.c), cell.Min + sz * local_offset(fc.d) };
                        bool ia = is_inside(node_value(corner[0])), ib = is_inside(node_value(corner[1]));
                        if (ia != is_inside(node_value(corner[2])) || ib != is_inside(node_value(corner[3])) || ia == ib)
                            continue;
                        int d0 = ia ? 1 : 0;        // outside diagonal: corners d0, d0 + 2
                        // as an edge: Axis encodes the face axis and diagonal, for the result cache
                        diagonals.Add(new GridEdge(corner[d0], 3 + axis * 2 + d0, cell.Coarse));
                        diagonalEnds.Add(corner[d0 + 2]);
                    }
                }
            }
            var hidden = new ConcurrentBag<KeyValuePair<long, HiddenEdge>>();
            for (int pass = 0; pass < 3; ++pass) {
                bool wall = pass >= 1;
                List<GridEdge> list = (pass == 0) ? insideEdges : (pass == 1) ? outsideEdges : diagonals;
                if (list.Count == 0)
                    continue;
                Action<int> test = (i) => {
                    GridEdge e = list[i];
                    // results (with the end points they were computed for) are kept for later searches
                    EdgeKey key = stable_edge_key(e, wall);
                    HiddenEdge? result;
                    if (hiddenResults.TryGetValue(key, out result) == false) {
                        Vector3d a = node_pos(e.Start), b = node_pos(pass == 2 ? diagonalEnds[i] : e.End(F));
                        bool isHidden = wall ? HiddenWallF(a, b) : HiddenGapF(a, b);
                        result = isHidden ? new HiddenEdge() { A = a, B = b, Wall = wall } : (HiddenEdge?)null;
                        hiddenResults[key] = result;
                    }
                    if (result.HasValue) {
                        if (wall) System.Threading.Interlocked.Increment(ref HiddenWallEdges);
                        else System.Threading.Interlocked.Increment(ref HiddenGapEdges);
                        hidden.Add(new KeyValuePair<long, HiddenEdge>(node_key(e.Start) * 20 + e.Axis * 2 + (wall ? 1 : 0), result.Value));
                    }
                };
                if (ParallelCompute)
                    gParallel.ForIndex(list.Count, test);
                else
                    for (int i = 0; i < list.Count; ++i) test(i);
            }
            var hiddenList = new List<KeyValuePair<long, HiddenEdge>>(hidden);
            hiddenList.Sort((x, y) => x.Key.CompareTo(y.Key));
            foreach (var kv in hiddenList)
                HiddenEdges.Add(kv.Value);
            gapMilliseconds = gapTimer.ElapsedMilliseconds;
            // deterministic order
            crossings.Sort((x, y) => {
                int c = node_key(x.Start).CompareTo(node_key(y.Start));
                if (c != 0) return c;
                c = x.Axis.CompareTo(y.Axis);
                return c != 0 ? c : x.Coarse.CompareTo(y.Coarse);
            });
        }
    }
}
