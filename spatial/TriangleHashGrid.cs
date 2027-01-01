// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    /// <summary>
    /// Grid of triangle ids (non-negative, eg DMesh3 triangle ids) by the cells their bounding boxes overlap,
    /// with insert and remove, for meshes that change (eg during a reduction). Hierarchical: level 0 has the
    /// given cell size, each further level LevelFactor times larger cells; a triangle is stored on the
    /// finest level where its box overlaps at most MaxCellsPerTriangle cells, a query visits every level. So
    /// triangles that grow (late in a reduction) or a few large ones among many small ones cost neither a
    /// long list that every query visits nor a rebuild with coarser cells for all.
    /// Not thread-safe, also not for concurrent queries (Query marks the triangles it has seen).
    /// </summary>
    public class TriangleHashGrid
    {
        /// <summary> a triangle is stored on the finest level where its box overlaps at most this many cells </summary>
        public int MaxCellsPerTriangle = 16;
        /// <summary> cell size ratio of consecutive levels </summary>
        public const int LevelFactor = 4;

        Vector3d origin;
        double cellSize;

        // Per-level flat storage: open-addressed cell hash table (16-byte cache-aligned buckets, 62.5% max load,
        // backward-shift deletion) with single-triangle cells stored inline in Bucket.Head and 2+ triangle cells
        // stored in non-LOH 16 KB blocks of 64-byte chunks (14 triangle IDs per chunk). Cell creation/removal
        // order is tracked in CellOrderKeys with a LIFO free list matching Dictionary<long, List<int>>, and chunk
        // append / swap-with-last removal preserves exact List<int> element order.
        struct Bucket
        {
            public long Key;    // 0 = empty slot; valid cell keys are strictly positive
            public int Count;   // number of triangle IDs in this cell (>= 1 while occupied)
            public int Head;    // Count == 1: inline tid0; Count >= 2: head chunk index
        }

        sealed class LevelTable
        {
            // Each chunk is 16 ints (64 bytes): [nextChunk, prevOrTailChunk, tid0..tid13].
            // For the head chunk, slot 1 stores tailChunk; for every subsequent chunk, slot 1 stores prevChunk.
            // Chunks are stored in 16 KB blocks (256 chunks = 4,096 ints), staying well below the 85 KB LOH threshold.
            public const int ChunkShift = 4;
            public const int ChunkCap = 14;
            public const int ChunksPerBlockShift = 8;
            public const int ChunksPerBlock = 1 << ChunksPerBlockShift;
            public const int ChunksPerBlockMask = ChunksPerBlock - 1;
            const int BlockInts = ChunksPerBlock << ChunkShift;

            public Bucket[] Buckets;
            int[] bucketCellIdx;    // parallel to Buckets; touched only when creating/deleting/rehashing cells
            public int Mask;
            public int Shift;
            public int CellCount;
            int maxLoad;

            // Parallel LIFO-indexed cell key list matching Dictionary<long, List<int>> entry slots:
            // > 0: active cell key; <= 0: free slot encoding ~nextFree
            public long[] CellOrderKeys;
            public int CellHighWater;
            int freeCellHead;
            int freeCellCount;

            public int[][] ChunkBlocks;
            int chunkBlockCount;
            int chunkCount;
            int freeChunkHead;

            public LevelTable()
            {
                Buckets = new Bucket[16];
                bucketCellIdx = new int[16];
                Mask = 15;
                Shift = 60;     // 64 - log2(16)
                CellCount = 0;
                maxLoad = 10;   // 62.5% of 16
                CellOrderKeys = Array.Empty<long>();
                CellHighWater = 0;
                freeCellHead = -1;
                freeCellCount = 0;
                ChunkBlocks = Array.Empty<int[]>();
                chunkBlockCount = 0;
                chunkCount = 0;
                freeChunkHead = -1;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static int HashSlot(long key, int shift)
            {
                ulong h = (ulong)key;
                h = (h ^ (h >> 32)) * 0x9E3779B97F4A7C15UL;
                return (int)(h >> shift);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            int AllocCellOrderSlot(long cellKey)
            {
                int ci;
                if (freeCellCount > 0) {
                    ci = freeCellHead;
                    freeCellHead = (int)(~CellOrderKeys[ci]);
                    freeCellCount--;
                } else {
                    ci = CellHighWater++;
                    if (ci >= CellOrderKeys.Length)
                        Array.Resize(ref CellOrderKeys, CellOrderKeys.Length == 0 ? 16 : CellOrderKeys.Length * 2);
                }
                CellOrderKeys[ci] = cellKey;
                return ci;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            void FreeCellOrderSlot(int ci)
            {
                CellOrderKeys[ci] = ~((long)freeCellHead);
                freeCellHead = ci;
                freeCellCount++;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            int AllocChunk()
            {
                int idx = freeChunkHead;
                if (idx >= 0) {
                    int[] blk = ChunkBlocks[idx >> ChunksPerBlockShift];
                    freeChunkHead = blk[(idx & ChunksPerBlockMask) << ChunkShift];
                    return idx;
                }
                if (chunkCount >= (1 << 26))
                    throw new InvalidOperationException("TriangleHashGrid: chunk pool capacity exceeded");
                idx = chunkCount++;
                int bi = idx >> ChunksPerBlockShift;
                if (bi >= chunkBlockCount) {
                    if (bi >= ChunkBlocks.Length)
                        Array.Resize(ref ChunkBlocks, ChunkBlocks.Length == 0 ? 8 : ChunkBlocks.Length * 2);
                    ChunkBlocks[bi] = new int[BlockInts];
                    chunkBlockCount = bi + 1;
                }
                return idx;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            void FreeChunk(int idx)
            {
                int[] blk = ChunkBlocks[idx >> ChunksPerBlockShift];
                blk[(idx & ChunksPerBlockMask) << ChunkShift] = freeChunkHead;
                freeChunkHead = idx;
            }

            void GrowBuckets()
            {
                Bucket[] old = Buckets;
                int[] oldIdx = bucketCellIdx;
                if (old.Length >= (1 << 30))
                    throw new InvalidOperationException("TriangleHashGrid: bucket table capacity exceeded");
                int newCap = old.Length * 2;
                int newShift = Shift - 1;
                int newMask = newCap - 1;
                Bucket[] next = new Bucket[newCap];
                int[] nextIdx = new int[newCap];
                for (int i = 0; i < old.Length; ++i) {
                    long k = old[i].Key;
                    if (k == 0) continue;
                    int slot = HashSlot(k, newShift);
                    while (next[slot].Key != 0)
                        slot = (slot + 1) & newMask;
                    next[slot] = old[i];
                    nextIdx[slot] = oldIdx[i];
                }
                Buckets = next;
                bucketCellIdx = nextIdx;
                Mask = newMask;
                Shift = newShift;
                maxLoad = (newCap >> 3) * 5;
            }

            void DeleteBucket(int hole)
            {
                Bucket[] b = Buckets;
                int[] bci = bucketCellIdx;
                int m = Mask;
                int sh = Shift;
                int cur = (hole + 1) & m;
                while (b[cur].Key != 0) {
                    int ideal = HashSlot(b[cur].Key, sh);
                    if (((hole - ideal) & m) < ((cur - ideal) & m)) {
                        b[hole] = b[cur];
                        bci[hole] = bci[cur];
                        hole = cur;
                    }
                    cur = (cur + 1) & m;
                }
                b[hole] = default(Bucket);
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public int FindSlot(long cellKey)
            {
                Bucket[] b = Buckets;
                int m = Mask;
                int slot = HashSlot(cellKey, Shift);
                while (true) {
                    long k = b[slot].Key;
                    if (k == cellKey) return slot;
                    if (k == 0) return -1;
                    slot = (slot + 1) & m;
                }
            }

            [MethodImpl(JitHints.Optimize)]
            public void Add(long cellKey, int tid)
            {
                Bucket[] b = Buckets;
                int m = Mask;
                int slot = HashSlot(cellKey, Shift);
                while (true) {
                    long k = b[slot].Key;
                    if (k == 0) {
                        int ci = AllocCellOrderSlot(cellKey);
                        b[slot].Key = cellKey;
                        b[slot].Count = 1;
                        b[slot].Head = tid;
                        bucketCellIdx[slot] = ci;
                        if (++CellCount > maxLoad)
                            GrowBuckets();
                        return;
                    }
                    if (k == cellKey) {
                        int cnt = b[slot].Count;
                        if (cnt == 1) {
                            int ch = AllocChunk();
                            int[] blk = ChunkBlocks[ch >> ChunksPerBlockShift];
                            int off = (ch & ChunksPerBlockMask) << ChunkShift;
                            blk[off] = -1;
                            blk[off + 1] = ch;          // head's slot 1 stores tailChunk (here tail == head)
                            blk[off + 2] = b[slot].Head;
                            blk[off + 3] = tid;
                            b[slot].Head = ch;
                            b[slot].Count = 2;
                            return;
                        }
                        int head = b[slot].Head;
                        int[] hBlk = ChunkBlocks[head >> ChunksPerBlockShift];
                        int hOff = (head & ChunksPerBlockMask) << ChunkShift;
                        int tail = hBlk[hOff + 1];
                        int slotInTail = cnt % ChunkCap;
                        if (slotInTail == 0) {
                            int nc = AllocChunk();
                            int[] nBlk = ChunkBlocks[nc >> ChunksPerBlockShift];
                            int nOff = (nc & ChunksPerBlockMask) << ChunkShift;
                            int[] tBlk = ChunkBlocks[tail >> ChunksPerBlockShift];
                            int tOff = (tail & ChunksPerBlockMask) << ChunkShift;
                            tBlk[tOff] = nc;
                            nBlk[nOff] = -1;
                            nBlk[nOff + 1] = tail;      // non-head chunk's slot 1 stores prevChunk
                            nBlk[nOff + 2] = tid;
                            hBlk[hOff + 1] = nc;        // head's slot 1 tracks new tailChunk
                        } else {
                            int[] tBlk = ChunkBlocks[tail >> ChunksPerBlockShift];
                            int tOff = (tail & ChunksPerBlockMask) << ChunkShift;
                            tBlk[tOff + 2 + slotInTail] = tid;
                        }
                        b[slot].Count = cnt + 1;
                        return;
                    }
                    slot = (slot + 1) & m;
                }
            }

            [MethodImpl(JitHints.Optimize)]
            public void Remove(long cellKey, int tid)
            {
                Bucket[] b = Buckets;
                int m = Mask;
                int slot = HashSlot(cellKey, Shift);
                while (true) {
                    long k = b[slot].Key;
                    if (k == 0)
                        return;
                    if (k == cellKey) {
                        int cnt = b[slot].Count;
                        if (cnt == 1) {
                            if (b[slot].Head == tid) {
                                FreeCellOrderSlot(bucketCellIdx[slot]);
                                DeleteBucket(slot);
                                CellCount--;
                            }
                            return;
                        }
                        int[][] blocks = ChunkBlocks;
                        int head = b[slot].Head;
                        int cur = head;
                        int remaining = cnt;
                        while (cur >= 0) {
                            int[] blk = blocks[cur >> ChunksPerBlockShift];
                            int off = (cur & ChunksPerBlockMask) << ChunkShift;
                            int n = remaining < ChunkCap ? remaining : ChunkCap;
                            int dataBase = off + 2;
                            for (int i = 0; i < n; ++i) {
                                if (blk[dataBase + i] == tid) {
                                    // Swap-remove with the last element in the cell (matches List<int> order exactly).
                                    int[] hBlk = blocks[head >> ChunksPerBlockShift];
                                    int hOff = (head & ChunksPerBlockMask) << ChunkShift;
                                    int tail = hBlk[hOff + 1];
                                    int[] tBlk = blocks[tail >> ChunksPerBlockShift];
                                    int tOff = (tail & ChunksPerBlockMask) << ChunkShift;
                                    int lastIdx = cnt - 1;
                                    int lastSlot = lastIdx % ChunkCap;
                                    blk[dataBase + i] = tBlk[tOff + 2 + lastSlot];
                                    b[slot].Count = lastIdx;
                                    if (lastIdx == 1) {
                                        int e0 = tBlk[tOff + 2];
                                        FreeChunk(tail);
                                        b[slot].Head = e0;
                                    } else if (lastSlot == 0) {
                                        // Tail chunk just became empty (lastIdx >= ChunkCap, so tail != head).
                                        int prev = tBlk[tOff + 1];
                                        FreeChunk(tail);
                                        int[] pBlk = blocks[prev >> ChunksPerBlockShift];
                                        pBlk[(prev & ChunksPerBlockMask) << ChunkShift] = -1;
                                        hBlk[hOff + 1] = prev;
                                    }
                                    return;
                                }
                            }
                            remaining -= n;
                            cur = blk[off];
                        }
                        return;
                    }
                    slot = (slot + 1) & m;
                }
            }
        }

        // Per-level flat tables
        List<LevelTable> levels = new List<LevelTable>();
        readonly double[] levelSizes;

        // Per-triangle SoA arrays. Boxes are stored in non-LOH 24 KB blocks (512 boxes/block) to avoid LOH
        // resize churn on large meshes; stamps/versions/states stay flat for minimal indirection in hot loops.
        // states[tid]: 0 = absent, 1 = unplaced (Level == -1), level + 2 = placed on level
        const int BoxBlockShift = 9;
        const int BoxBlockSize = 1 << BoxBlockShift;
        const int BoxBlockMask = BoxBlockSize - 1;

        byte[] states = Array.Empty<byte>();
        int[] stamps = Array.Empty<int>();
        int[] versions = Array.Empty<int>();
        AxisAlignedBox3d[][] boxBlocks = Array.Empty<AxisAlignedBox3d[]>();
        int boxBlockCount;

        int count_present;
        int stamp;
        HashSet<int> unplaced = new HashSet<int>();

        const int MaxLevels = 20;
        const long Bias = 1 << 20;

        public TriangleHashGrid(Vector3d origin, double cellSize)
        {
            this.origin = origin;
            this.cellSize = cellSize;
            levelSizes = new double[MaxLevels];
            levelSizes[0] = cellSize;
            for (int l = 1; l < MaxLevels; ++l)
                levelSizes[l] = cellSize * Math.Pow(LevelFactor, l);
        }

        /// <summary> number of levels in use (diagnostics) </summary>
        public int LevelCount { get { return levels.Count; } }
        /// <summary> number of triangles in the grid </summary>
        public int Count { get { return count_present; } }

        // cell range of the box on the level; false if out of the key range (or not finite)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        bool cell_range(ref AxisAlignedBox3d box, int level, out Vector3i lo, out Vector3i hi)
        {
            double s = levelSizes[level];
            double ax = Math.Floor((box.Min.x - origin.x) / s), bx = Math.Floor((box.Max.x - origin.x) / s);
            if (!(ax >= -Bias + 1 && bx < Bias - 1 && ax <= bx)) { lo = hi = Vector3i.Zero; return false; }
            double ay = Math.Floor((box.Min.y - origin.y) / s), by = Math.Floor((box.Max.y - origin.y) / s);
            if (!(ay >= -Bias + 1 && by < Bias - 1 && ay <= by)) { lo = hi = Vector3i.Zero; return false; }
            double az = Math.Floor((box.Min.z - origin.z) / s), bz = Math.Floor((box.Max.z - origin.z) / s);
            if (!(az >= -Bias + 1 && bz < Bias - 1 && az <= bz)) { lo = hi = Vector3i.Zero; return false; }
            lo = new Vector3i((int)ax, (int)ay, (int)az);
            hi = new Vector3i((int)bx, (int)by, (int)bz);
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long count(Vector3i lo, Vector3i hi)
        {
            return (long)(hi.x - lo.x + 1) * (hi.y - lo.y + 1) * (hi.z - lo.z + 1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long key(int i, int j, int k)
        {
            return (i + Bias) | ((j + Bias) << 21) | ((k + Bias) << 42);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector3i unkey(long kk)
        {
            const long mask = (1 << 21) - 1;
            return new Vector3i((int)((kk & mask) - Bias), (int)(((kk >> 21) & mask) - Bias), (int)(((kk >> 42) & mask) - Bias));
        }

        void ensure_capacity(int tid)
        {
            if (tid >= states.Length) {
                int newLen = Math.Max(tid + 1, states.Length == 0 ? 64 : states.Length * 2);
                Array.Resize(ref states, newLen);
                Array.Resize(ref stamps, newLen);
                Array.Resize(ref versions, newLen);
            }
            int bi = tid >> BoxBlockShift;
            if (bi >= boxBlockCount) {
                if (bi >= boxBlocks.Length) {
                    int newBlocks = Math.Max(bi + 1, boxBlocks.Length == 0 ? 8 : boxBlocks.Length * 2);
                    Array.Resize(ref boxBlocks, newBlocks);
                }
                for (int b = boxBlockCount; b <= bi; ++b)
                    boxBlocks[b] = new AxisAlignedBox3d[BoxBlockSize];
                boxBlockCount = bi + 1;
            }
        }

        [MethodImpl(JitHints.Optimize)]
        public void Insert(int tid, AxisAlignedBox3d box)
        {
            if (tid < 0)
                throw new ArgumentOutOfRangeException("tid");
            if (tid < states.Length && states[tid] != 0)
                Remove(tid);
            if (tid >= states.Length || (tid >> BoxBlockShift) >= boxBlockCount)
                ensure_capacity(tid);
            boxBlocks[tid >> BoxBlockShift][tid & BoxBlockMask] = box;
            ++versions[tid];
            byte placedState = 1;
            for (int level = 0; level < MaxLevels; ++level) {
                // out of the key range far from the origin: coarser levels have a larger range
                if (cell_range(ref box, level, out Vector3i lo, out Vector3i hi) == false)
                    continue;
                if (count(lo, hi) > MaxCellsPerTriangle)
                    continue;
                while (levels.Count <= level)
                    levels.Add(new LevelTable());
                LevelTable table = levels[level];
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j) {
                        long kk = key(lo.x, j, k);
                        for (int i = lo.x; i <= hi.x; ++i, ++kk)
                            table.Add(kk, tid);
                    }
                placedState = (byte)(level + 2);
                break;
            }
            states[tid] = placedState;
            if (placedState == 1)
                unplaced.Add(tid);
            count_present++;
        }

        /// <summary>
        /// (internal) updates the box of an existing triangle tid in place. When tid remains on level 0 with the exact
        /// same cell set (the common case for small vertex moves), only the stored box is updated with zero hash table
        /// mutations or array allocations; otherwise falls back to Insert(tid, box).
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void Update(int tid, AxisAlignedBox3d box)
        {
            if ((uint)tid < (uint)states.Length && states[tid] == 2) {
                double s = levelSizes[0];
                ref AxisAlignedBox3d oldBox = ref boxBlocks[tid >> BoxBlockShift][tid & BoxBlockMask];
                double ax = Math.Floor((box.Min.x - origin.x) / s);
                double bx = Math.Floor((box.Max.x - origin.x) / s);
                if (ax >= -Bias + 1 && bx < Bias - 1 && ax <= bx
                    && ax == Math.Floor((oldBox.Min.x - origin.x) / s)
                    && bx == Math.Floor((oldBox.Max.x - origin.x) / s)) {
                    double ay = Math.Floor((box.Min.y - origin.y) / s);
                    double by = Math.Floor((box.Max.y - origin.y) / s);
                    if (ay >= -Bias + 1 && by < Bias - 1 && ay <= by
                        && ay == Math.Floor((oldBox.Min.y - origin.y) / s)
                        && by == Math.Floor((oldBox.Max.y - origin.y) / s)) {
                        double az = Math.Floor((box.Min.z - origin.z) / s);
                        double bz = Math.Floor((box.Max.z - origin.z) / s);
                        if (az >= -Bias + 1 && bz < Bias - 1 && az <= bz
                            && az == Math.Floor((oldBox.Min.z - origin.z) / s)
                            && bz == Math.Floor((oldBox.Max.z - origin.z) / s)) {
                            oldBox = box;
                            ++versions[tid];
                            return;
                        }
                    }
                }
            }
            Insert(tid, box);
        }

        [MethodImpl(JitHints.Optimize)]
        public void Remove(int tid)
        {
            if ((uint)tid >= (uint)states.Length)
                return;
            byte st = states[tid];
            if (st == 0)
                return;
            states[tid] = 0;
            count_present--;
            if (st == 1) {
                unplaced.Remove(tid);
                return;
            }
            int level = st - 2;
            LevelTable table = levels[level];
            if (cell_range(ref boxBlocks[tid >> BoxBlockShift][tid & BoxBlockMask], level, out Vector3i lo, out Vector3i hi)) {
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j) {
                        long kk = key(lo.x, j, k);
                        for (int i = lo.x; i <= hi.x; ++i, ++kk)
                            table.Remove(kk, tid);
                    }
            }
        }

        /// <summary> (internal) how often the triangle id was inserted or updated (0: never); changes whenever its stored box is set again </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal int VersionOf(int tid)
        {
            return ((uint)tid >= (uint)versions.Length) ? 0 : versions[tid];
        }

        /// <summary> the box stored for the triangle </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TryGetBox(int tid, out AxisAlignedBox3d box)
        {
            if ((uint)tid >= (uint)states.Length || states[tid] == 0) {
                box = AxisAlignedBox3d.Empty;
                return false;
            }
            box = boxBlocks[tid >> BoxBlockShift][tid & BoxBlockMask];
            return true;
        }

        /// <summary>
        /// calls f once for every triangle whose (closed) box intersects the given box, and for every triangle with a
        /// non-finite box; f must not insert or remove triangles
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        public void Query(AxisAlignedBox3d box, Action<int> f)
        {
            int curStamp = ++stamp;
            if (curStamp == int.MaxValue) {
                Array.Clear(stamps, 0, stamps.Length);
                curStamp = stamp = 1;
            }
            int[] st = stamps;
            AxisAlignedBox3d[][] bx = boxBlocks;
            double qMinX = box.Min.x, qMinY = box.Min.y, qMinZ = box.Min.z;
            double qMaxX = box.Max.x, qMaxY = box.Max.y, qMaxZ = box.Max.z;

            int nLevels = levels.Count;
            for (int level = 0; level < nLevels; ++level) {
                LevelTable table = levels[level];
                if (table.CellCount == 0)
                    continue;
                bool inRange = cell_range(ref box, level, out Vector3i lo, out Vector3i hi);
                Bucket[] buckets = table.Buckets;
                int[][] blocks = table.ChunkBlocks;
                if (inRange == false || count(lo, hi) > table.CellCount) {
                    // the box overlaps more cells than are occupied (or leaves the key range): visit occupied cells in exact slot order
                    long[] orderKeys = table.CellOrderKeys;
                    int high = table.CellHighWater;
                    for (int ci = 0; ci < high; ++ci) {
                        long kk = orderKeys[ci];
                        if (kk <= 0) continue;
                        if (inRange) {
                            Vector3i c = unkey(kk);
                            if (c.x < lo.x || c.x > hi.x || c.y < lo.y || c.y > hi.y || c.z < lo.z || c.z > hi.z)
                                continue;
                        }
                        int slot = table.FindSlot(kk);
                        if (slot >= 0)
                            visit_bucket(ref buckets[slot], blocks, st, bx, curStamp, qMinX, qMinY, qMinZ, qMaxX, qMaxY, qMaxZ, f);
                    }
                    continue;
                }
                int mask = table.Mask;
                int shift = table.Shift;
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j) {
                        long kk = key(lo.x, j, k);
                        for (int i = lo.x; i <= hi.x; ++i, ++kk) {
                            int slot = LevelTable.HashSlot(kk, shift);
                            while (true) {
                                long bk = buckets[slot].Key;
                                if (bk == kk) {
                                    visit_bucket(ref buckets[slot], blocks, st, bx, curStamp, qMinX, qMinY, qMinZ, qMaxX, qMaxY, qMaxZ, f);
                                    break;
                                }
                                if (bk == 0) break;
                                slot = (slot + 1) & mask;
                            }
                        }
                    }
            }
            if (unplaced.Count > 0) {
                foreach (int tid in unplaced) {
                    ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                    if (is_finite(ref b) == false || overlap(ref b, ref box))
                        f(tid);
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void visit_bucket(
            ref Bucket bucket, int[][] blocks, int[] st, AxisAlignedBox3d[][] bx, int curStamp,
            double qMinX, double qMinY, double qMinZ, double qMaxX, double qMaxY, double qMaxZ,
            Action<int> f)
        {
            int cnt = bucket.Count;
            if (cnt == 1) {
                int tid = bucket.Head;
                if (st[tid] != curStamp) {
                    st[tid] = curStamp;
                    ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                    if (b.Min.x <= qMaxX && qMinX <= b.Max.x && b.Min.y <= qMaxY && qMinY <= b.Max.y && b.Min.z <= qMaxZ && qMinZ <= b.Max.z)
                        f(tid);
                }
                return;
            }
            int ch = bucket.Head;
            int remaining = cnt;
            while (ch >= 0) {
                int[] blk = blocks[ch >> LevelTable.ChunksPerBlockShift];
                int off = (ch & LevelTable.ChunksPerBlockMask) << LevelTable.ChunkShift;
                int n = remaining < LevelTable.ChunkCap ? remaining : LevelTable.ChunkCap;
                int end = off + 2 + n;
                ch = blk[off];
                remaining -= n;
                if ((uint)end <= (uint)blk.Length) {
                    for (int p = off + 2; p < end; ++p) {
                        int tid = blk[p];
                        if (st[tid] == curStamp)
                            continue;
                        st[tid] = curStamp;
                        ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                        if (b.Min.x <= qMaxX && qMinX <= b.Max.x && b.Min.y <= qMaxY && qMinY <= b.Max.y && b.Min.z <= qMaxZ && qMinZ <= b.Max.z)
                            f(tid);
                    }
                }
            }
        }

        /// <summary> (internal) grid origin and base cell size (for spatial independent-set selection on the same grid) </summary>
        internal Vector3d Origin { get { return origin; } }
        internal double CellSize { get { return cellSize; } }

        /// <summary>
        /// (internal) caller-owned deduplication and output buffer for concurrent read-only queries (QueryReadOnly).
        /// Uses a compact generation-stamped open-addressed table so Clear() is O(1) without touching large per-mesh arrays.
        /// </summary>
        internal sealed class QueryBuffer
        {
            int[] keys = new int[256];
            int[] gens = new int[256];
            int gen = 1;
            int mask = 255;
            public readonly List<int> Results = new List<int>(64);

            public void Clear()
            {
                Results.Clear();
                if (++gen == int.MaxValue) {
                    Array.Clear(gens, 0, gens.Length);
                    gen = 1;
                }
            }

            public void Add(int tid)
            {
                if ((Results.Count + 1) * 2 > keys.Length)
                    grow();
                int slot = (int)(((uint)tid * 2654435761u) & (uint)mask);
                while (gens[slot] == gen) {
                    if (keys[slot] == tid) return;
                    slot = (slot + 1) & mask;
                }
                keys[slot] = tid;
                gens[slot] = gen;
                Results.Add(tid);
            }

            void grow()
            {
                int newLen = keys.Length * 2;
                int newMask = newLen - 1;
                int[] newKeys = new int[newLen];
                int[] newGens = new int[newLen];
                int g = gen;
                for (int i = 0; i < Results.Count; ++i) {
                    int tid = Results[i];
                    int slot = (int)(((uint)tid * 2654435761u) & (uint)newMask);
                    while (newGens[slot] == g)
                        slot = (slot + 1) & newMask;
                    newKeys[slot] = tid;
                    newGens[slot] = g;
                }
                keys = newKeys;
                gens = newGens;
                mask = newMask;
            }
        }

        /// <summary>
        /// (internal) thread-safe read-only query while no thread mutates the grid: collects every triangle id whose
        /// (closed) box intersects the given box (or whose box is non-finite) into buf.Results, each id at most once.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        internal void QueryReadOnly(AxisAlignedBox3d box, QueryBuffer buf)
        {
            buf.Clear();
            AxisAlignedBox3d[][] bx = boxBlocks;
            double qMinX = box.Min.x, qMinY = box.Min.y, qMinZ = box.Min.z;
            double qMaxX = box.Max.x, qMaxY = box.Max.y, qMaxZ = box.Max.z;

            int nLevels = levels.Count;
            for (int level = 0; level < nLevels; ++level) {
                LevelTable table = levels[level];
                if (table.CellCount == 0)
                    continue;
                bool inRange = cell_range(ref box, level, out Vector3i lo, out Vector3i hi);
                Bucket[] buckets = table.Buckets;
                int[][] blocks = table.ChunkBlocks;
                if (inRange == false || count(lo, hi) > table.CellCount) {
                    long[] orderKeys = table.CellOrderKeys;
                    int high = table.CellHighWater;
                    for (int ci = 0; ci < high; ++ci) {
                        long kk = orderKeys[ci];
                        if (kk <= 0) continue;
                        if (inRange) {
                            Vector3i c = unkey(kk);
                            if (c.x < lo.x || c.x > hi.x || c.y < lo.y || c.y > hi.y || c.z < lo.z || c.z > hi.z)
                                continue;
                        }
                        int slot = table.FindSlot(kk);
                        if (slot >= 0)
                            visit_bucket_readonly(ref buckets[slot], blocks, bx, qMinX, qMinY, qMinZ, qMaxX, qMaxY, qMaxZ, buf);
                    }
                    continue;
                }
                int mask = table.Mask;
                int shift = table.Shift;
                for (int k = lo.z; k <= hi.z; ++k)
                    for (int j = lo.y; j <= hi.y; ++j) {
                        long kk = key(lo.x, j, k);
                        for (int i = lo.x; i <= hi.x; ++i, ++kk) {
                            int slot = LevelTable.HashSlot(kk, shift);
                            while (true) {
                                long bk = buckets[slot].Key;
                                if (bk == kk) {
                                    visit_bucket_readonly(ref buckets[slot], blocks, bx, qMinX, qMinY, qMinZ, qMaxX, qMaxY, qMaxZ, buf);
                                    break;
                                }
                                if (bk == 0) break;
                                slot = (slot + 1) & mask;
                            }
                        }
                    }
            }
            if (unplaced.Count > 0) {
                foreach (int tid in unplaced) {
                    ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                    if (is_finite(ref b) == false || overlap(ref b, ref box))
                        buf.Add(tid);
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void visit_bucket_readonly(
            ref Bucket bucket, int[][] blocks, AxisAlignedBox3d[][] bx,
            double qMinX, double qMinY, double qMinZ, double qMaxX, double qMaxY, double qMaxZ,
            QueryBuffer buf)
        {
            int cnt = bucket.Count;
            if (cnt == 1) {
                int tid = bucket.Head;
                ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                if (b.Min.x <= qMaxX && qMinX <= b.Max.x && b.Min.y <= qMaxY && qMinY <= b.Max.y && b.Min.z <= qMaxZ && qMinZ <= b.Max.z)
                    buf.Add(tid);
                return;
            }
            int ch = bucket.Head;
            int remaining = cnt;
            while (ch >= 0) {
                int[] blk = blocks[ch >> LevelTable.ChunksPerBlockShift];
                int off = (ch & LevelTable.ChunksPerBlockMask) << LevelTable.ChunkShift;
                int n = remaining < LevelTable.ChunkCap ? remaining : LevelTable.ChunkCap;
                int end = off + 2 + n;
                ch = blk[off];
                remaining -= n;
                if ((uint)end <= (uint)blk.Length) {
                    for (int p = off + 2; p < end; ++p) {
                        int tid = blk[p];
                        ref AxisAlignedBox3d b = ref bx[tid >> BoxBlockShift][tid & BoxBlockMask];
                        if (b.Min.x <= qMaxX && qMinX <= b.Max.x && b.Min.y <= qMaxY && qMinY <= b.Max.y && b.Min.z <= qMaxZ && qMinZ <= b.Max.z)
                            buf.Add(tid);
                    }
                }
            }
        }

        /// <summary>
        /// (internal) would Query(box) call f for the present triangle tid? Exactly its test: the closed boxes overlap,
        /// or the triangle is not on a level and its box is not finite
        /// </summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal bool QueryMatches(int tid, ref AxisAlignedBox3d box)
        {
            if ((uint)tid >= (uint)states.Length)
                return false;
            byte st = states[tid];
            if (st == 0)
                return false;
            ref AxisAlignedBox3d b = ref boxBlocks[tid >> BoxBlockShift][tid & BoxBlockMask];
            if (st == 1 && is_finite(ref b) == false)
                return true;
            return overlap(ref b, ref box);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool is_finite(ref AxisAlignedBox3d b)
        {
            double s = b.Min.x + b.Min.y + b.Min.z + b.Max.x + b.Max.y + b.Max.z;
            return !(double.IsNaN(s) || double.IsInfinity(s));
        }

        // closed boxes (touching counts, also flat boxes of axis-aligned triangles)
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool overlap(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y
                && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }
    }
}
