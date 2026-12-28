// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;

namespace g3
{
    /// <summary>Result status of <see cref="MeshLayoutOptimizer"/>.</summary>
    public enum MeshLayoutOptimizerStatus
    {
        /// <summary>Triangle and vertex layout optimization succeeded.</summary>
        Success = 0,
        /// <summary>Input mesh, index buffer, vertex count, or cache size was invalid.</summary>
        InvalidInput = 1,
        /// <summary>Optimization was stopped via <see cref="MeshLayoutOptimizer.Cancel"/>.</summary>
        Cancelled = 2
    }

    /// <summary>Post-transform vertex cache efficiency metrics measured with both LRU and FIFO cache simulators.</summary>
    public readonly struct VertexCacheStats
    {
        /// <summary>Simulated cache size in vertices.</summary>
        public int CacheSize { get; }
        /// <summary>Number of triangles evaluated.</summary>
        public int TriangleCount { get; }
        /// <summary>Number of unique vertices referenced by the triangle list.</summary>
        public int UniqueVertexCount { get; }
        /// <summary>Total cache misses under LRU replacement.</summary>
        public long CacheMissesLru { get; }
        /// <summary>Average Cache Miss Ratio (misses / triangles) under LRU replacement.</summary>
        public double AcmrLru { get; }
        /// <summary>Average Transform-to-Vertex Ratio (misses / unique vertices) under LRU replacement.</summary>
        public double AtvrLru { get; }
        /// <summary>Total cache misses under FIFO replacement.</summary>
        public long CacheMissesFifo { get; }
        /// <summary>Average Cache Miss Ratio (misses / triangles) under FIFO replacement.</summary>
        public double AcmrFifo { get; }
        /// <summary>Average Transform-to-Vertex Ratio (misses / unique vertices) under FIFO replacement.</summary>
        public double AtvrFifo { get; }

        internal VertexCacheStats(
            int cacheSize,
            int triangleCount,
            int uniqueVertexCount,
            long cacheMissesLru,
            long cacheMissesFifo)
        {
            CacheSize = cacheSize;
            TriangleCount = triangleCount;
            UniqueVertexCount = uniqueVertexCount;
            CacheMissesLru = cacheMissesLru;
            CacheMissesFifo = cacheMissesFifo;
            AcmrLru = triangleCount > 0 ? (double)cacheMissesLru / triangleCount : 0.0;
            AtvrLru = uniqueVertexCount > 0 ? (double)cacheMissesLru / uniqueVertexCount : 0.0;
            AcmrFifo = triangleCount > 0 ? (double)cacheMissesFifo / triangleCount : 0.0;
            AtvrFifo = uniqueVertexCount > 0 ? (double)cacheMissesFifo / uniqueVertexCount : 0.0;
        }
    }

    /// <summary>
    /// Linear-speed post-transform vertex cache optimizer (Forsyth 2006) combined with optional pre-transform
    /// vertex-fetch reordering (first-use sequential remap). Supports raw triangle index buffers and <see cref="DMesh3"/>.
    /// </summary>
    /// <remarks>
    /// All tie-breaking uses strictly ascending triangle/vertex indices (zero hash-order dependence).
    /// Score exponents (<c>t^1.5</c> and <c>v^-0.5</c>) use exact multiplication and <see cref="Math.Sqrt"/>
    /// with zero platform libm calls.
    /// </remarks>
    public sealed class MeshLayoutOptimizer
    {
        /// <summary>Minimum supported vertex cache size.</summary>
        public const int MinCacheSize = 4;
        /// <summary>Maximum supported vertex cache size.</summary>
        public const int MaxCacheSize = 128;
        /// <summary>Default vertex cache size (32 vertices).</summary>
        public const int DefaultCacheSize = 32;

        // Forsyth (2006) scoring constants.
        const double LastTriScore = 0.75;
        const double ValenceBoostScale = 2.0;
        const int PrecomputedValenceTableSize = 64;

        DMesh3? inputMesh;
        int[]? inputIndices;
        int inputVertexCount;

        /// <summary>Target post-transform LRU vertex cache size (valid range <c>4..128</c>, default <c>32</c>).</summary>
        public int CacheSize { get; set; } = DefaultCacheSize;
        /// <summary>When true (default), vertices are remapped in sequential first-use order for pre-transform fetch locality.</summary>
        public bool OptimizeVertexFetch { get; set; } = true;
        /// <summary>Optional cooperative cancellation source checked periodically inside loops.</summary>
        public ProgressCancel? Cancel { get; set; }

        /// <summary>Status of the most recent <see cref="Compute"/> call.</summary>
        public MeshLayoutOptimizerStatus Status { get; private set; } = MeshLayoutOptimizerStatus.InvalidInput;
        /// <summary>Error description when <see cref="Status"/> is not <see cref="MeshLayoutOptimizerStatus.Success"/>.</summary>
        public string Error { get; private set; } = string.Empty;
        /// <summary>Reordered output mesh when constructed from a <see cref="DMesh3"/> (null for index-only mode or failure).</summary>
        public DMesh3? ResultMesh { get; private set; }
        /// <summary>Optimized triangle index buffer (length <c>3 * TriangleCount</c>).</summary>
        public int[] ResultIndices { get; private set; } = Array.Empty<int>();
        /// <summary>Maps input vertex ID to output vertex index (<c>-1</c> if unreferenced).</summary>
        public int[] OldToNewVertex { get; private set; } = Array.Empty<int>();
        /// <summary>Maps output vertex index to input vertex ID.</summary>
        public int[] NewToOldVertex { get; private set; } = Array.Empty<int>();
        /// <summary>Maps output triangle index to input triangle ID.</summary>
        public int[] NewToOldTriangle { get; private set; } = Array.Empty<int>();
        /// <summary>Cache efficiency metrics before optimization.</summary>
        public VertexCacheStats BeforeStats { get; private set; }
        /// <summary>Cache efficiency metrics after optimization.</summary>
        public VertexCacheStats AfterStats { get; private set; }

        /// <summary>Creates an optimizer targeting a <see cref="DMesh3"/> (input mesh is never modified).</summary>
        public MeshLayoutOptimizer(DMesh3 mesh)
        {
            inputMesh = mesh;
        }

        /// <summary>Creates an optimizer configured for raw index buffers via <see cref="SetIndices"/>.</summary>
        public MeshLayoutOptimizer()
        {
        }

        /// <summary>Configures a <see cref="DMesh3"/> input (clearing any previously set index buffer).</summary>
        public void SetMesh(DMesh3 mesh)
        {
            inputMesh = mesh;
            inputIndices = null;
            inputVertexCount = 0;
        }

        /// <summary>Configures a raw triangle index array input (clearing any previously set <see cref="DMesh3"/>).</summary>
        public void SetIndices(int[] indices, int vertexCount)
        {
            inputMesh = null;
            inputIndices = indices;
            inputVertexCount = vertexCount;
        }

        /// <summary>
        /// Evaluates post-transform LRU and FIFO vertex cache hit efficiency for a triangle index buffer.
        /// </summary>
        public static VertexCacheStats EvaluateVertexCache(int[] indices, int cacheSize = DefaultCacheSize)
        {
            if (indices == null)
                throw new ArgumentNullException(nameof(indices));
            if (cacheSize < MinCacheSize || cacheSize > MaxCacheSize)
                throw new ArgumentOutOfRangeException(nameof(cacheSize), "cacheSize must be in range 4..128.");
            if (indices.Length % 3 != 0)
                throw new ArgumentException("Index buffer length must be a multiple of 3.", nameof(indices));

            int triCount = indices.Length / 3;
            if (triCount == 0)
                return new VertexCacheStats(cacheSize, 0, 0, 0, 0);

            int maxVert = -1;
            for (int i = 0; i < indices.Length; ++i) {
                int v = indices[i];
                if (v < 0)
                    throw new ArgumentException("Index buffer contains a negative vertex index.", nameof(indices));
                if (v > maxVert)
                    maxVert = v;
            }

            // Track unique vertices safely without allocating oversized arrays for sparse high indices.
            long maxVertLong = (long)maxVert + 1L;
            long boolLimit = Math.Min(16_000_000L, Math.Max(65_536L, (long)indices.Length * 4L));
            int uniqueVerts;
            if (maxVertLong <= boolLimit) {
                var seen = new bool[(int)maxVertLong];
                uniqueVerts = 0;
                for (int i = 0; i < indices.Length; ++i) {
                    int v = indices[i];
                    if (!seen[v]) {
                        seen[v] = true;
                        uniqueVerts++;
                    }
                }
            } else {
                var sorted = new int[indices.Length];
                Array.Copy(indices, sorted, indices.Length);
                Array.Sort(sorted);
                uniqueVerts = 1;
                for (int i = 1; i < sorted.Length; ++i) {
                    if (sorted[i] != sorted[i - 1])
                        uniqueVerts++;
                }
            }

            // LRU simulation.
            var lru = new int[cacheSize];
            int lruCount = 0;
            long lruMisses = 0;
            for (int i = 0; i < indices.Length; ++i) {
                int v = indices[i];
                int hitPos = -1;
                for (int p = 0; p < lruCount; ++p) {
                    if (lru[p] == v) {
                        hitPos = p;
                        break;
                    }
                }
                if (hitPos >= 0) {
                    for (int p = hitPos; p > 0; --p)
                        lru[p] = lru[p - 1];
                    lru[0] = v;
                } else {
                    lruMisses++;
                    int move = lruCount < cacheSize ? lruCount : cacheSize - 1;
                    for (int p = move; p > 0; --p)
                        lru[p] = lru[p - 1];
                    lru[0] = v;
                    if (lruCount < cacheSize)
                        lruCount++;
                }
            }

            // FIFO simulation.
            var fifo = new int[cacheSize];
            int fifoCount = 0;
            int fifoHead = 0;
            long fifoMisses = 0;
            for (int i = 0; i < indices.Length; ++i) {
                int v = indices[i];
                bool hit = false;
                for (int p = 0; p < fifoCount; ++p) {
                    if (fifo[p] == v) {
                        hit = true;
                        break;
                    }
                }
                if (!hit) {
                    fifoMisses++;
                    fifo[fifoHead] = v;
                    fifoHead++;
                    if (fifoHead == cacheSize)
                        fifoHead = 0;
                    if (fifoCount < cacheSize)
                        fifoCount++;
                }
            }

            return new VertexCacheStats(cacheSize, triCount, uniqueVerts, lruMisses, fifoMisses);
        }

        /// <summary>Convenience wrapper optimizing a raw triangle index array.</summary>
        public static MeshLayoutOptimizerStatus OptimizeIndices(
            int[] indices,
            int vertexCount,
            out int[] optimizedIndices,
            out int[] oldToNewVertex,
            int cacheSize = DefaultCacheSize,
            bool optimizeVertexFetch = true,
            ProgressCancel? cancel = null)
        {
            var opt = new MeshLayoutOptimizer {
                CacheSize = cacheSize,
                OptimizeVertexFetch = optimizeVertexFetch,
                Cancel = cancel
            };
            opt.SetIndices(indices, vertexCount);
            opt.Compute();
            optimizedIndices = opt.ResultIndices;
            oldToNewVertex = opt.OldToNewVertex;
            return opt.Status;
        }

        /// <summary>Convenience wrapper returning a cache-optimized copy of <paramref name="mesh"/>.</summary>
        public static DMesh3? Optimize(
            DMesh3 mesh,
            out MeshLayoutOptimizerStatus status,
            out VertexCacheStats before,
            out VertexCacheStats after,
            int cacheSize = DefaultCacheSize,
            bool optimizeVertexFetch = true,
            ProgressCancel? cancel = null)
        {
            var opt = new MeshLayoutOptimizer(mesh) {
                CacheSize = cacheSize,
                OptimizeVertexFetch = optimizeVertexFetch,
                Cancel = cancel
            };
            opt.Compute();
            status = opt.Status;
            before = opt.BeforeStats;
            after = opt.AfterStats;
            return opt.ResultMesh;
        }

        /// <summary>
        /// Convenience wrapper optimizing flat double-precision <see cref="CompactMeshBuffersDouble"/> directly
        /// (reordering triangles and remapping positions, normals, UVs, colors, face groups, and ID maps).
        /// </summary>
        public static CompactMeshBuffersDouble? Optimize(
            CompactMeshBuffersDouble buffers,
            out MeshLayoutOptimizerStatus status,
            out VertexCacheStats before,
            out VertexCacheStats after,
            int cacheSize = DefaultCacheSize,
            bool optimizeVertexFetch = true,
            ProgressCancel? cancel = null)
        {
            if (buffers == null) {
                status = MeshLayoutOptimizerStatus.InvalidInput;
                before = default;
                after = default;
                return null;
            }
            var opt = new MeshLayoutOptimizer {
                CacheSize = cacheSize,
                OptimizeVertexFetch = optimizeVertexFetch,
                Cancel = cancel
            };
            opt.SetIndices(buffers.Indices, buffers.VertexCount);
            opt.Compute();
            status = opt.Status;
            before = opt.BeforeStats;
            after = opt.AfterStats;
            if (opt.Status != MeshLayoutOptimizerStatus.Success)
                return null;

            return RemapCompactBuffersDouble(buffers, opt.ResultIndices, opt.NewToOldVertex, opt.NewToOldTriangle);
        }

        /// <summary>
        /// Convenience wrapper optimizing flat single-precision <see cref="CompactMeshBuffersFloat"/> directly
        /// (reordering triangles and remapping positions, normals, UVs, colors, face groups, and ID maps).
        /// </summary>
        public static CompactMeshBuffersFloat? Optimize(
            CompactMeshBuffersFloat buffers,
            out MeshLayoutOptimizerStatus status,
            out VertexCacheStats before,
            out VertexCacheStats after,
            int cacheSize = DefaultCacheSize,
            bool optimizeVertexFetch = true,
            ProgressCancel? cancel = null)
        {
            if (buffers == null) {
                status = MeshLayoutOptimizerStatus.InvalidInput;
                before = default;
                after = default;
                return null;
            }
            var opt = new MeshLayoutOptimizer {
                CacheSize = cacheSize,
                OptimizeVertexFetch = optimizeVertexFetch,
                Cancel = cancel
            };
            opt.SetIndices(buffers.Indices, buffers.VertexCount);
            opt.Compute();
            status = opt.Status;
            before = opt.BeforeStats;
            after = opt.AfterStats;
            if (opt.Status != MeshLayoutOptimizerStatus.Success)
                return null;

            return RemapCompactBuffersFloat(buffers, opt.ResultIndices, opt.NewToOldVertex, opt.NewToOldTriangle);
        }

        /// <summary>Runs Forsyth post-transform cache optimization and optional pre-transform vertex-fetch reordering.</summary>
        /// <returns><c>true</c> if <see cref="Status"/> is <see cref="MeshLayoutOptimizerStatus.Success"/>.</returns>
        public bool Compute()
        {
            ResetState();

            if (CacheSize < MinCacheSize || CacheSize > MaxCacheSize)
                return Fail(MeshLayoutOptimizerStatus.InvalidInput, "CacheSize must be in range 4..128.");

            ProgressCancel? cancel = Cancel;
            if (cancel != null && cancel.Cancelled())
                return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");

            int[] sourceIndices;
            CompactMeshBuffersDouble? compactMesh = null;
            int[]? compactToMeshVert = null;
            int[]? sourceTriIds = null;
            int vertexCount;
            DMesh3? mesh = inputMesh;

            if (mesh != null) {
                int triCount = mesh.TriangleCount;
                long idxCountLong = (long)triCount * 3L;
                if (idxCountLong > int.MaxValue)
                    return Fail(MeshLayoutOptimizerStatus.InvalidInput, "Triangle index count exceeds Int32 range.");
                if (triCount == 0) {
                    BeforeStats = new VertexCacheStats(CacheSize, 0, 0, 0, 0);
                    ResultMesh = BuildEmptyMeshWithAttributes(mesh);
                    OldToNewVertex = NewFilledArray(mesh.MaxVertexID, -1);
                    NewToOldVertex = Array.Empty<int>();
                    ResultIndices = Array.Empty<int>();
                    NewToOldTriangle = Array.Empty<int>();
                    AfterStats = BeforeStats;
                    Status = MeshLayoutOptimizerStatus.Success;
                    Error = string.Empty;
                    return true;
                }
                compactMesh = DMesh3Buffers.ToCompactBuffersDouble(mesh, new MeshBufferExportOptions {
                    IncludeNormals = true,
                    IncludeUVs = true,
                    IncludeColors = true,
                    IncludeFaceGroups = true,
                    IncludeIdMaps = true,
                    OmitUnusedVertices = true
                });
                if (cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");
                vertexCount = compactMesh.VertexCount;
                sourceIndices = compactMesh.Indices;
                compactToMeshVert = compactMesh.CompactToMeshVertexId ?? IdentityArray(vertexCount);
                sourceTriIds = compactMesh.CompactToMeshTriangleId ?? IdentityArray(triCount);
            } else {
                int[]? raw = inputIndices;
                if (raw == null)
                    return Fail(MeshLayoutOptimizerStatus.InvalidInput, "No input mesh or index buffer was supplied.");
                if (inputVertexCount < 0)
                    return Fail(MeshLayoutOptimizerStatus.InvalidInput, "vertexCount must be non-negative.");
                if (raw.Length % 3 != 0)
                    return Fail(MeshLayoutOptimizerStatus.InvalidInput, "Index buffer length must be a multiple of 3.");
                vertexCount = inputVertexCount;
                for (int i = 0; i < raw.Length; ++i) {
                    int v = raw[i];
                    if (v < 0 || v >= vertexCount)
                        return Fail(MeshLayoutOptimizerStatus.InvalidInput, "Index buffer contains an out-of-range vertex index.");
                }
                sourceIndices = raw;
            }

            int numTris = sourceIndices.Length / 3;
            BeforeStats = EvaluateVertexCache(sourceIndices, CacheSize);

            if (numTris == 0) {
                OldToNewVertex = OptimizeVertexFetch ? NewFilledArray(vertexCount, -1) : IdentityArray(vertexCount);
                NewToOldVertex = OptimizeVertexFetch ? Array.Empty<int>() : IdentityArray(vertexCount);
                ResultIndices = Array.Empty<int>();
                NewToOldTriangle = Array.Empty<int>();
                AfterStats = BeforeStats;
                Status = MeshLayoutOptimizerStatus.Success;
                Error = string.Empty;
                return true;
            }

            // Build CSR vertex-to-triangle adjacency in ascending triangle index order.
            var activeCount = new int[vertexCount];
            for (int t = 0; t < numTris; ++t) {
                if ((t & 511) == 0 && cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");
                int b = 3 * t;
                int v0 = sourceIndices[b];
                int v1 = sourceIndices[b + 1];
                int v2 = sourceIndices[b + 2];
                activeCount[v0]++;
                if (v1 != v0)
                    activeCount[v1]++;
                if (v2 != v0 && v2 != v1)
                    activeCount[v2]++;
            }

            var vtxOffsets = new int[vertexCount + 1];
            for (int v = 0; v < vertexCount; ++v)
                vtxOffsets[v + 1] = vtxOffsets[v] + activeCount[v];

            var cursor = new int[vertexCount];
            Array.Copy(vtxOffsets, cursor, vertexCount);
            var vtxTris = new int[vtxOffsets[vertexCount]];
            var vtxTriCorner = new byte[vtxOffsets[vertexCount]];
            var vtxTriSlot = NewFilledArray(numTris * 3, -1);
            for (int t = 0; t < numTris; ++t) {
                if ((t & 511) == 0 && cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");
                int b = 3 * t;
                int v0 = sourceIndices[b];
                int v1 = sourceIndices[b + 1];
                int v2 = sourceIndices[b + 2];
                int p0 = cursor[v0]++;
                vtxTris[p0] = t;
                vtxTriCorner[p0] = 0;
                vtxTriSlot[b] = p0;
                if (v1 != v0) {
                    int p1 = cursor[v1]++;
                    vtxTris[p1] = t;
                    vtxTriCorner[p1] = 1;
                    vtxTriSlot[b + 1] = p1;
                }
                if (v2 != v0 && v2 != v1) {
                    int p2 = cursor[v2]++;
                    vtxTris[p2] = t;
                    vtxTriCorner[p2] = 2;
                    vtxTriSlot[b + 2] = p2;
                }
            }

            double[] cacheScoreTable = BuildCacheScoreTable(CacheSize);
            double[] valenceBoostTable = BuildValenceBoostTable(PrecomputedValenceTableSize);

            var vtxScore = new double[vertexCount];
            for (int v = 0; v < vertexCount; ++v)
                vtxScore[v] = ComputeVertexScore(-1, activeCount[v], cacheScoreTable, valenceBoostTable);

            var triScore = new double[numTris];
            for (int t = 0; t < numTris; ++t) {
                int b = 3 * t;
                int v0 = sourceIndices[b];
                int v1 = sourceIndices[b + 1];
                int v2 = sourceIndices[b + 2];
                double s = vtxScore[v0];
                if (v1 != v0) s += vtxScore[v1];
                if (v2 != v0 && v2 != v1) s += vtxScore[v2];
                triScore[t] = s;
            }

            var triAdded = new bool[numTris];
            var triStamp = new int[numTris];
            int stamp = 1;

            int extendedSize = CacheSize + 3;
            var lru = new int[extendedSize];
            var tmpLru = new int[extendedSize];
            int lruCount = 0;

            var orderedTris = new int[numTris];
            int outTriCount = 0;
            int nextFreeCursor = 0;
            int bestTri = 0;
            double bestScore = triScore[0];
            for (int t = 1; t < numTris; ++t) {
                double s = triScore[t];
                if (s > bestScore) {
                    bestScore = s;
                    bestTri = t;
                }
            }

            while (outTriCount < numTris) {
                if ((outTriCount & 511) == 0 && cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");

                if (bestTri < 0) {
                    while (nextFreeCursor < numTris && triAdded[nextFreeCursor])
                        nextFreeCursor++;
                    if (nextFreeCursor >= numTris)
                        break;
                    bestTri = nextFreeCursor;
                }

                orderedTris[outTriCount++] = bestTri;
                triAdded[bestTri] = true;

                int b = 3 * bestTri;
                int v0 = sourceIndices[b];
                int v1 = sourceIndices[b + 1];
                int v2 = sourceIndices[b + 2];

                // Remove bestTri from active triangle slices in O(1) via tracked swap-with-last.
                RemoveActiveTri(v0, b, vtxOffsets, activeCount, vtxTris, vtxTriCorner, vtxTriSlot);
                if (v1 != v0)
                    RemoveActiveTri(v1, b + 1, vtxOffsets, activeCount, vtxTris, vtxTriCorner, vtxTriSlot);
                if (v2 != v0 && v2 != v1)
                    RemoveActiveTri(v2, b + 2, vtxOffsets, activeCount, vtxTris, vtxTriCorner, vtxTriSlot);

                // Move triangle's distinct vertices to the front of the LRU cache while preserving evicted slots up to CacheSize + 3.
                int newCount = 0;
                tmpLru[newCount++] = v0;
                if (v1 != v0)
                    tmpLru[newCount++] = v1;
                if (v2 != v0 && v2 != v1)
                    tmpLru[newCount++] = v2;
                for (int i = 0; i < lruCount && newCount < extendedSize; ++i) {
                    int cv = lru[i];
                    if (cv != v0 && cv != v1 && cv != v2)
                        tmpLru[newCount++] = cv;
                }

                int[] swap = lru;
                lru = tmpLru;
                tmpLru = swap;
                lruCount = newCount;

                // Update vertex scores for all entries including up-to-3 evicted vertices.
                for (int i = 0; i < lruCount; ++i) {
                    int v = lru[i];
                    int pos = i < CacheSize ? i : -1;
                    vtxScore[v] = ComputeVertexScore(pos, activeCount[v], cacheScoreTable, valenceBoostTable);
                }

                // Recompute scores of active triangles incident to the updated cache entries and pick best strictly by score then smallest ID.
                int nextBestTri = -1;
                double nextBestScore = -1.0;
                stamp++;
                if (stamp == int.MaxValue) {
                    Array.Clear(triStamp, 0, triStamp.Length);
                    stamp = 1;
                }
                for (int i = 0; i < lruCount; ++i) {
                    int v = lru[i];
                    int start = vtxOffsets[v];
                    int len = activeCount[v];
                    for (int j = 0; j < len; ++j) {
                        int t = vtxTris[start + j];
                        if (triStamp[t] == stamp)
                            continue;
                        triStamp[t] = stamp;
                        int tb = 3 * t;
                        int a = sourceIndices[tb];
                        int c = sourceIndices[tb + 1];
                        int d = sourceIndices[tb + 2];
                        double s = vtxScore[a];
                        if (c != a) s += vtxScore[c];
                        if (d != a && d != c) s += vtxScore[d];
                        triScore[t] = s;
                        if (s > nextBestScore || (s == nextBestScore && (nextBestTri < 0 || t < nextBestTri))) {
                            nextBestScore = s;
                            nextBestTri = t;
                        }
                    }
                }

                // Drop evicted vertices beyond CacheSize.
                if (lruCount > CacheSize)
                    lruCount = CacheSize;

                bestTri = nextBestTri;
            }

            // Build reordered triangle index buffer + optional pre-transform vertex fetch remap.
            var optIndices = new int[numTris * 3];
            var newToOldTri = new int[numTris];
            int[] oldToNewVert;
            int[] newToOldVert;

            if (OptimizeVertexFetch) {
                oldToNewVert = NewFilledArray(vertexCount, -1);
                var n2o = new int[vertexCount];
                int nextVid = 0;
                for (int i = 0; i < numTris; ++i) {
                    if ((i & 511) == 0 && cancel != null && cancel.Cancelled())
                        return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");
                    int oldT = orderedTris[i];
                    newToOldTri[i] = sourceTriIds != null ? sourceTriIds[oldT] : oldT;
                    int sb = 3 * oldT;
                    int db = 3 * i;
                    for (int k = 0; k < 3; ++k) {
                        int oldV = sourceIndices[sb + k];
                        int newV = oldToNewVert[oldV];
                        if (newV < 0) {
                            newV = nextVid++;
                            oldToNewVert[oldV] = newV;
                            n2o[newV] = oldV;
                        }
                        optIndices[db + k] = newV;
                    }
                }
                newToOldVert = new int[nextVid];
                Array.Copy(n2o, newToOldVert, nextVid);
            } else if (mesh != null) {
                // For DMesh3 output, always build a compact vertex array while preserving ascending original vertex order.
                oldToNewVert = NewFilledArray(vertexCount, -1);
                var used = new bool[vertexCount];
                for (int i = 0; i < sourceIndices.Length; ++i)
                    used[sourceIndices[i]] = true;
                int usedCount = 0;
                for (int v = 0; v < vertexCount; ++v)
                    if (used[v])
                        usedCount++;
                newToOldVert = new int[usedCount];
                int nextVid = 0;
                for (int v = 0; v < vertexCount; ++v) {
                    if (used[v]) {
                        oldToNewVert[v] = nextVid;
                        newToOldVert[nextVid] = v;
                        nextVid++;
                    }
                }
                for (int i = 0; i < numTris; ++i) {
                    int oldT = orderedTris[i];
                    newToOldTri[i] = sourceTriIds![oldT];
                    int sb = 3 * oldT;
                    int db = 3 * i;
                    optIndices[db] = oldToNewVert[sourceIndices[sb]];
                    optIndices[db + 1] = oldToNewVert[sourceIndices[sb + 1]];
                    optIndices[db + 2] = oldToNewVert[sourceIndices[sb + 2]];
                }
            } else {
                oldToNewVert = IdentityArray(vertexCount);
                newToOldVert = IdentityArray(vertexCount);
                for (int i = 0; i < numTris; ++i) {
                    int oldT = orderedTris[i];
                    newToOldTri[i] = oldT;
                    int sb = 3 * oldT;
                    int db = 3 * i;
                    optIndices[db] = sourceIndices[sb];
                    optIndices[db + 1] = sourceIndices[sb + 1];
                    optIndices[db + 2] = sourceIndices[sb + 2];
                }
            }

            DMesh3? outMesh = null;
            if (mesh != null && compactMesh != null) {
                if (cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");

                // Remap compact buffers into optimized vertex/triangle order and import back via DMesh3Buffers.
                CompactMeshBuffersDouble reordered = RemapCompactBuffersDouble(compactMesh, optIndices, newToOldVert, orderedTris);
                if (cancel != null && cancel.Cancelled())
                    return Fail(MeshLayoutOptimizerStatus.Cancelled, "Operation cancelled.");

                var importOpts = new MeshBufferImportOptions {
                    FlipTriangleWinding = false,
                    NonManifoldPolicy = NonManifoldPolicy.Refuse,
                    RejectNonFinite = false,
                    SplitHighValenceVertices = false,
                    SkipDegenerateTriangles = false,
                    OriginOffset = Vector3d.Zero
                };
                MeshBufferImportResult importRes = DMesh3Buffers.FromIndexedTriangles(
                    reordered.Positions, reordered.Indices, importOpts,
                    reordered.Normals, reordered.UVs, reordered.Colors, reordered.FaceGroups);
                if (!importRes.Succeeded || importRes.Mesh == null)
                    return Fail(MeshLayoutOptimizerStatus.InvalidInput, "Failed to reconstruct reordered DMesh3 via DMesh3Buffers: " + importRes.Error);
                outMesh = importRes.Mesh;

                // Map compact vertex IDs back to original DMesh3 vertex IDs for OldToNewVertex / NewToOldVertex.
                int[] meshOldToNew = NewFilledArray(mesh.MaxVertexID, -1);
                var meshNewToOld = new int[newToOldVert.Length];
                for (int newV = 0; newV < newToOldVert.Length; ++newV) {
                    int origVid = compactToMeshVert![newToOldVert[newV]];
                    meshNewToOld[newV] = origVid;
                    meshOldToNew[origVid] = newV;
                }
                oldToNewVert = meshOldToNew;
                newToOldVert = meshNewToOld;
            }

            ResultMesh = outMesh;
            ResultIndices = optIndices;
            OldToNewVertex = oldToNewVert;
            NewToOldVertex = newToOldVert;
            NewToOldTriangle = newToOldTri;
            AfterStats = EvaluateVertexCache(optIndices, CacheSize);
            Status = MeshLayoutOptimizerStatus.Success;
            Error = string.Empty;
            return true;
        }

        static CompactMeshBuffersDouble RemapCompactBuffersDouble(
            CompactMeshBuffersDouble src,
            int[] optIndices,
            int[] newToOldVert,
            int[] newToOldCompactTri)
        {
            int nv = newToOldVert.Length;
            int nt = newToOldCompactTri.Length;
            var pos = nv == 0 ? Array.Empty<double>() : new double[checked(3 * nv)];
            for (int v = 0; v < nv; ++v) {
                int oldV = newToOldVert[v];
                int s3 = 3 * oldV;
                int d3 = 3 * v;
                pos[d3] = src.Positions[s3];
                pos[d3 + 1] = src.Positions[s3 + 1];
                pos[d3 + 2] = src.Positions[s3 + 2];
            }
            float[]? nrm = RemapFloatAttr(src.Normals, newToOldVert, 3);
            float[]? uv = RemapFloatAttr(src.UVs, newToOldVert, 2);
            float[]? col = RemapFloatAttr(src.Colors, newToOldVert, 3);
            int[]? groups = RemapIntTriAttr(src.FaceGroups, newToOldCompactTri);
            int[]? vIdMap = src.CompactToMeshVertexId != null ? RemapIntTriAttr(src.CompactToMeshVertexId, newToOldVert) : null;
            int[]? tIdMap = src.CompactToMeshTriangleId != null ? RemapIntTriAttr(src.CompactToMeshTriangleId, newToOldCompactTri) : null;
            return new CompactMeshBuffersDouble(pos, optIndices, nrm, uv, col, groups, nv, nt, vIdMap, tIdMap);
        }

        static CompactMeshBuffersFloat RemapCompactBuffersFloat(
            CompactMeshBuffersFloat src,
            int[] optIndices,
            int[] newToOldVert,
            int[] newToOldCompactTri)
        {
            int nv = newToOldVert.Length;
            int nt = newToOldCompactTri.Length;
            var pos = nv == 0 ? Array.Empty<float>() : new float[checked(3 * nv)];
            for (int v = 0; v < nv; ++v) {
                int oldV = newToOldVert[v];
                int s3 = 3 * oldV;
                int d3 = 3 * v;
                pos[d3] = src.Positions[s3];
                pos[d3 + 1] = src.Positions[s3 + 1];
                pos[d3 + 2] = src.Positions[s3 + 2];
            }
            float[]? nrm = RemapFloatAttr(src.Normals, newToOldVert, 3);
            float[]? uv = RemapFloatAttr(src.UVs, newToOldVert, 2);
            float[]? col = RemapFloatAttr(src.Colors, newToOldVert, 3);
            int[]? groups = RemapIntTriAttr(src.FaceGroups, newToOldCompactTri);
            int[]? vIdMap = src.CompactToMeshVertexId != null ? RemapIntTriAttr(src.CompactToMeshVertexId, newToOldVert) : null;
            int[]? tIdMap = src.CompactToMeshTriangleId != null ? RemapIntTriAttr(src.CompactToMeshTriangleId, newToOldCompactTri) : null;
            return new CompactMeshBuffersFloat(pos, optIndices, nrm, uv, col, groups, nv, nt, vIdMap, tIdMap);
        }

        static float[]? RemapFloatAttr(float[]? src, int[] newToOld, int stride)
        {
            if (src == null)
                return null;
            int n = newToOld.Length;
            if (n == 0)
                return Array.Empty<float>();
            var dst = new float[checked(n * stride)];
            for (int i = 0; i < n; ++i) {
                int s = newToOld[i] * stride;
                int d = i * stride;
                for (int c = 0; c < stride; ++c)
                    dst[d + c] = src[s + c];
            }
            return dst;
        }

        static int[]? RemapIntTriAttr(int[]? src, int[] newToOld)
        {
            if (src == null)
                return null;
            int n = newToOld.Length;
            if (n == 0)
                return Array.Empty<int>();
            var dst = new int[n];
            for (int i = 0; i < n; ++i)
                dst[i] = src[newToOld[i]];
            return dst;
        }

        void ResetState()
        {
            Status = MeshLayoutOptimizerStatus.InvalidInput;
            Error = string.Empty;
            ResultMesh = null;
            ResultIndices = Array.Empty<int>();
            OldToNewVertex = Array.Empty<int>();
            NewToOldVertex = Array.Empty<int>();
            NewToOldTriangle = Array.Empty<int>();
            BeforeStats = default;
            AfterStats = default;
        }

        bool Fail(MeshLayoutOptimizerStatus status, string error)
        {
            ResetState();
            Status = status;
            Error = error;
            return false;
        }

        static DMesh3 BuildEmptyMeshWithAttributes(DMesh3 src)
        {
            var dst = new DMesh3();
            if (src.HasVertexNormals)
                dst.EnableVertexNormals(Vector3f.AxisY);
            if (src.HasVertexUVs)
                dst.EnableVertexUVs(Vector2f.Zero);
            if (src.HasVertexColors)
                dst.EnableVertexColors(Vector3f.One);
            if (src.HasTriangleGroups)
                dst.EnableTriangleGroups(0);
            return dst;
        }

        static void RemoveActiveTri(int vid, int triCornerIndex, int[] vtxOffsets, int[] activeCount, int[] vtxTris, byte[] vtxTriCorner, int[] vtxTriSlot)
        {
            int pos = vtxTriSlot[triCornerIndex];
            if (pos < 0)
                return;
            int last = activeCount[vid] - 1;
            int lastPos = vtxOffsets[vid] + last;
            if (pos < lastPos) {
                int movedTri = vtxTris[lastPos];
                byte movedCorner = vtxTriCorner[lastPos];
                vtxTris[pos] = movedTri;
                vtxTriCorner[pos] = movedCorner;
                vtxTriSlot[3 * movedTri + movedCorner] = pos;
            }
            vtxTriSlot[triCornerIndex] = -1;
            activeCount[vid] = last;
        }

        static double[] BuildCacheScoreTable(int cacheSize)
        {
            var table = new double[cacheSize];
            double invRange = 1.0 / (cacheSize - 3);
            for (int pos = 0; pos < cacheSize; ++pos) {
                if (pos < 3) {
                    table[pos] = LastTriScore;
                } else {
                    double t = 1.0 - (pos - 3) * invRange;
                    if (t < 0.0)
                        t = 0.0;
                    // Exact t^1.5 without calling Math.Pow.
                    table[pos] = t * Math.Sqrt(t);
                }
            }
            return table;
        }

        static double[] BuildValenceBoostTable(int maxValence)
        {
            var table = new double[maxValence + 1];
            for (int v = 1; v <= maxValence; ++v) {
                // Exact v^-0.5 without calling Math.Pow.
                table[v] = ValenceBoostScale / Math.Sqrt(v);
            }
            return table;
        }

        static double ComputeVertexScore(int cachePos, int activeTris, double[] cacheScoreTable, double[] valenceBoostTable)
        {
            if (activeTris <= 0)
                return -1.0;
            double score = cachePos >= 0 ? cacheScoreTable[cachePos] : 0.0;
            double boost = activeTris < valenceBoostTable.Length
                ? valenceBoostTable[activeTris]
                : ValenceBoostScale / Math.Sqrt(activeTris);
            return score + boost;
        }

        static int[] NewFilledArray(int length, int value)
        {
            var a = new int[length];
            for (int i = 0; i < length; ++i)
                a[i] = value;
            return a;
        }

        static int[] IdentityArray(int length)
        {
            var a = new int[length];
            for (int i = 0; i < length; ++i)
                a[i] = i;
            return a;
        }
    }
}
