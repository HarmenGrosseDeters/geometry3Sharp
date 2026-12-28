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
        // outside cells not connected to the box boundary (enclosed by an insertion) become inside
        // (reached: pocketStamp[c] == pocketStampValue; the arrays are kept between the calls)
        int[] pocketStamp = new int[0];
        int pocketStampValue;
        readonly Stack<int> pocketStack = new Stack<int>();

        int remove_pockets(List<int> flipped = null)
        {
            if (pocketStamp.Length < dt.MaxCellID) {
                pocketStamp = new int[Math.Max(dt.MaxCellID, 2 * pocketStamp.Length)];
                pocketStampValue = 0;
            }
            if (++pocketStampValue == int.MaxValue) { Array.Clear(pocketStamp, 0, pocketStamp.Length); pocketStampValue = 1; }
            int[] reachedAt = pocketStamp;
            int mark = pocketStampValue;
            if (parallel_trials(dt.MaxCellID))
                return remove_pockets_parallel(reachedAt, mark, flipped);
            var stack = pocketStack;
            stack.Clear();
            foreach (int c in dt.CellIndices()) {
                if (label[c] != Outside) continue;
                for (int i = 0; i < 4; ++i)
                    if (dt.Neighbour(c, i) < 0) { reachedAt[c] = mark; stack.Push(c); break; }
            }
            while (stack.Count > 0) {
                int c = stack.Pop();
                for (int i = 0; i < 4; ++i) {
                    int n = dt.Neighbour(c, i);
                    if (n >= 0 && reachedAt[n] != mark && label[n] == Outside) { reachedAt[n] = mark; stack.Push(n); }
                }
            }
            int count = 0;
            foreach (int c in dt.CellIndices())
                if (label[c] == Outside && reachedAt[c] != mark) {
                    label[c] = Inside;
                    flipped?.Add(c);
                    count++;
                }
            Counts["pocket_cells"] = (Counts.TryGetValue("pocket_cells", out long pc) ? pc : 0) + count;
            return count;
        }

        /// <summary> (tests) the stars of the last triangulation (offsets, cells), built in parallel or not, with `threads` threads </summary>
        internal (int[] start, int[] cells) StarsForTests(bool parallel, int threads)
        {
            bool saved = ParallelTrials;
            int savedMin = MinParallelTrialCells;
            ParallelTrials = parallel;
            MinParallelTrialCells = 0;
            if (team != null) throw new InvalidOperationException("a test hook inside Compute");
            team = threads > 1 ? new WorkerTeam(threads) : null;
            try {
                starsOf = null;
                build_stars();
                int nv = dt.VertexCount;
                var start = new int[nv + 1];
                Array.Copy(starStart, start, nv + 1);
                var cells = new int[start[nv]];
                Array.Copy(starCells, cells, start[nv]);
                return (start, cells);
            } finally {
                team?.Dispose();
                team = null;
                ParallelTrials = saved;
                MinParallelTrialCells = savedMin;
            }
        }

        /// <summary>
        /// (tests) labels every cell of the last triangulation by outside(cell) and returns the vertices whose manifold-step
        /// check the parallel precheck finds to change nothing (all vertices checked, `threads` threads); the labels stay changed
        /// </summary>
        internal List<int> UnchangedByCheckForTests(Func<int, bool> outside, int threads)
        {
            foreach (int c in dt.CellIndices()) label[c] = outside(c) ? Outside : Inside;
            int savedMin = MinParallelTrialCells;
            MinParallelTrialCells = 0;
            if (team != null) throw new InvalidOperationException("a test hook inside Compute");
            team = new WorkerTeam(Math.Max(2, threads));
            try {
                starsOf = null;
                build_stars();
                var work = new Queue<int>();
                for (int v = 0; v < dt.VertexCount; ++v) work.Enqueue(v);
                precheck_stars(work);
                var res = new List<int>();
                for (int v = 0; v < dt.VertexCount; ++v)
                    if (starTrivial[v] == starMark) res.Add(v);
                return res;
            } finally {
                team.Dispose();
                team = null;
                MinParallelTrialCells = savedMin;
            }
        }

        /// <summary>
        /// (tests) labels every cell of the last triangulation by outside(cell), runs the pocket search (in parallel if
        /// parallel, with `threads` threads) and returns the cells it moved inside, in its order; the labels stay changed
        /// </summary>
        internal List<int> PocketsForTests(Func<int, bool> outside, bool parallel, int threads)
        {
            foreach (int c in dt.CellIndices()) label[c] = outside(c) ? Outside : Inside;
            var flipped = new List<int>();
            bool saved = ParallelTrials;
            int savedMin = MinParallelTrialCells;
            ParallelTrials = parallel;
            MinParallelTrialCells = 0;
            if (team != null) throw new InvalidOperationException("a test hook inside Compute");
            team = threads > 1 ? new WorkerTeam(threads) : null;
            try {
                remove_pockets(flipped);
            } finally {
                team?.Dispose();
                team = null;
                ParallelTrials = saved;
                MinParallelTrialCells = savedMin;
            }
            return flipped;
        }

        // remove_pockets with a level-synchronous search: the reached set is the outside region connected to the box boundary,
        // whatever the order; the flipped cells are collected per block of ids and joined in block order, which is the order of
        // the serial scan (increasing id)
        readonly List<List<int>> blockLists = new List<List<int>>();
        int remove_pockets_parallel(int[] reachedAt, int mark, List<int> flipped)
        {
            int nc = dt.MaxCellID;
            int blocks = (nc + TrialBlock - 1) / TrialBlock;
            while (blockLists.Count < Math.Max(blocks, 64)) blockLists.Add(new List<int>());
            // the outside cells on the box
            for_cell_blocks(nc, (b, c0, c1) => {
                var list = blockLists[b];
                list.Clear();
                for (int c = c0; c < c1; ++c) {
                    if (!dt.IsCell(c) || label[c] != Outside) continue;
                    for (int i = 0; i < 4; ++i)
                        if (dt.Neighbour(c, i) < 0) { reachedAt[c] = mark; list.Add(c); break; }
                }
            });
            var frontier = new List<int>();
            for (int b = 0; b < blocks; ++b) frontier.AddRange(blockLists[b]);
            var next = new List<int>();
            while (frontier.Count > 0) {
                int chunks = Math.Min(blockLists.Count, Math.Max(1, frontier.Count / 256));
                List<int> f = frontier;
                team.For(chunks, k => {
                    var list = blockLists[k];
                    list.Clear();
                    int i0 = (int)((long)f.Count * k / chunks), i1 = (int)((long)f.Count * (k + 1) / chunks);
                    for (int q = i0; q < i1; ++q) {
                        int c = f[q];
                        for (int i = 0; i < 4; ++i) {
                            int n = dt.Neighbour(c, i);
                            if (n < 0 || label[n] != Outside) continue;
                            int was = System.Threading.Volatile.Read(ref reachedAt[n]);
                            if (was != mark && System.Threading.Interlocked.CompareExchange(ref reachedAt[n], mark, was) == was)
                                list.Add(n);
                        }
                    }
                });
                next.Clear();
                for (int k = 0; k < chunks; ++k) next.AddRange(blockLists[k]);
                var t = frontier; frontier = next; next = t;
            }
            // the outside cells not reached become inside (if a worker throws here, some blocks are flipped and others not;
            // the exception ends Compute, nothing reads these labels again before the next setup)
            for_cell_blocks(nc, (b, c0, c1) => {
                var list = blockLists[b];
                list.Clear();
                for (int c = c0; c < c1; ++c)
                    if (dt.IsCell(c) && label[c] == Outside && reachedAt[c] != mark) {
                        label[c] = Inside;
                        list.Add(c);
                    }
            });
            int count = 0;
            for (int b = 0; b < blocks; ++b) {
                count += blockLists[b].Count;
                flipped?.AddRange(blockLists[b]);
            }
            Counts["pocket_cells"] = (Counts.TryGetValue("pocket_cells", out long pc) ? pc : 0) + count;
            return count;
        }

        // cells incident to each vertex (CSR), built for the triangulation starsOf after starsInsertions successful insertions
        // into it (only insertions change it: the manifold step changes labels)
        int[] starStart = new int[0], starCells = new int[0], starFill = new int[0];
        long starsInsertions = -1;
        Delaunay3 starsOf;
        void build_stars()
        {
            if (starsOf == dt && starsInsertions == insertions)
                return;
            starsOf = dt;
            starsInsertions = insertions;
            if (parallel_trials(dt.MaxCellID)) {
                build_stars_parallel();
                return;
            }
            int nv = dt.VertexCount;
            if (starStart.Length < nv + 1) starStart = new int[Math.Max(nv + 1, 2 * starStart.Length)];
            else Array.Clear(starStart, 0, nv + 1);
            foreach (int c in dt.CellIndices())
                for (int j = 0; j < 4; ++j) starStart[dt.CellVertex(c, j) + 1]++;
            for (int v = 0; v < nv; ++v) starStart[v + 1] += starStart[v];
            if (starCells.Length < starStart[nv]) starCells = new int[Math.Max(starStart[nv], 2 * starCells.Length)];
            if (starFill.Length < nv) starFill = new int[Math.Max(nv, 2 * starFill.Length)];
            else Array.Clear(starFill, 0, nv);
            int[] fill = starFill;
            foreach (int c in dt.CellIndices())
                for (int j = 0; j < 4; ++j) {
                    int v = dt.CellVertex(c, j);
                    starCells[starStart[v] + fill[v]++] = c;
                }
        }

        // ---- the trial passes in parallel (Alpha Wrap 3.0 lever (B), second part): the same results bit for bit ----

        /// <summary> (tests) false: the trial passes (stars, pockets, the vertex checks of the manifold step) in one thread </summary>
        internal bool ParallelTrials = true;
        // cells per block of a parallel pass over the cells (a constant: the result does not depend on it)
        const int TrialBlock = 4096;
        /// <summary> (tests) the size (cells; 4 per queued vertex) from which a trial pass runs in parallel; the result does not depend on it </summary>
        internal int MinParallelTrialCells = 4 * TrialBlock;

        bool parallel_trials(int cells) { return ParallelTrials && team != null && cells >= MinParallelTrialCells; }

        // body(c0, c1) for the blocks [c0, c1) of [0, n), on the team
        void for_cell_blocks(int n, Action<int, int, int> body)
        {
            int blocks = (n + TrialBlock - 1) / TrialBlock;
            team.For(blocks, b => body(b, b * TrialBlock, Math.Min(n, (b + 1) * TrialBlock)));
        }

        // the stars as build_stars makes them, in two partitions: the cells are split into T blocks, and each block sorts its
        // cells into T buckets by the vertex ranges they touch (a cell once per range); then part r counts and fills the stars
        // of range r from the buckets (r, block 0..T-1), in increasing cell id as the serial fill. Every part reads 1/T of the
        // cells and its own buckets; no atomics, no shared writes
        readonly List<List<int>> starBuckets = new List<List<int>>();

        void build_stars_parallel()
        {
            int nv = dt.VertexCount, nc = dt.MaxCellID;
            if (starStart.Length < nv + 1) starStart = new int[Math.Max(nv + 1, 2 * starStart.Length)];
            else Array.Clear(starStart, 0, nv + 1);
            int[] start = starStart;
            int parts = team.Threads;
            int range = Math.Max(1, (nv + parts - 1) / parts);      // vertex range r: [r * range, (r + 1) * range)
            while (starBuckets.Count < parts * parts) starBuckets.Add(new List<int>());
            team.For(parts, k => {
                int c0 = (int)((long)nc * k / parts), c1 = (int)((long)nc * (k + 1) / parts);
                for (int r = 0; r < parts; ++r) starBuckets[k * parts + r].Clear();
                for (int c = c0; c < c1; ++c) {
                    if (!dt.IsCell(c)) continue;
                    int r0 = dt.CellVertex(c, 0) / range, r1 = dt.CellVertex(c, 1) / range,
                        r2 = dt.CellVertex(c, 2) / range, r3 = dt.CellVertex(c, 3) / range;
                    starBuckets[k * parts + r0].Add(c);
                    if (r1 != r0) starBuckets[k * parts + r1].Add(c);
                    if (r2 != r0 && r2 != r1) starBuckets[k * parts + r2].Add(c);
                    if (r3 != r0 && r3 != r1 && r3 != r2) starBuckets[k * parts + r3].Add(c);
                }
            });
            team.For(parts, r => {
                int v0 = r * range, v1 = v0 + range;
                for (int k = 0; k < parts; ++k)
                    foreach (int c in starBuckets[k * parts + r])
                        for (int j = 0; j < 4; ++j) {
                            int v = dt.CellVertex(c, j);
                            if (v >= v0 && v < v1) start[v + 1]++;
                        }
            });
            for (int v = 0; v < nv; ++v) start[v + 1] += start[v];
            if (starCells.Length < start[nv]) starCells = new int[Math.Max(start[nv], 2 * starCells.Length)];
            if (starFill.Length < nv) starFill = new int[Math.Max(nv, 2 * starFill.Length)];
            else Array.Clear(starFill, 0, nv);
            int[] fill = starFill, cells = starCells;
            team.For(parts, r => {
                int v0 = r * range, v1 = v0 + range;
                for (int k = 0; k < parts; ++k)
                    foreach (int c in starBuckets[k * parts + r])
                        for (int j = 0; j < 4; ++j) {
                            int v = dt.CellVertex(c, j);
                            if (v >= v0 && v < v1) cells[start[v] + fill[v]++] = c;
                        }
            });
        }
    }
}
