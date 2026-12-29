// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Status returned by <see cref="TerrainTilePyramid.Compute"/>.
    /// </summary>
    [Experimental("G3EXP006")]
    public enum TerrainTilePyramidStatus
    {
        /// <summary> All valid tiles converged with <c>SurfaceError &lt;= GuaranteedError</c> and watertight shared seams. </summary>
        Ok = 0,
        /// <summary> Missing or invalid grid, tile size, level count, height error, or non-finite origin/cell size. </summary>
        InvalidInput,
        /// <summary> The grid contains no valid cell with data at all. </summary>
        NoData,
        /// <summary> A seam or tile triangulation failed to converge or failed inside the constrained mesher. </summary>
        Failed,
        /// <summary> Computation was cancelled via <see cref="TerrainTilePyramid.CancelF"/>. </summary>
        Cancelled
    }

    /// <summary>
    /// One tile of a <see cref="TerrainTilePyramid"/> at a given detail level.
    /// </summary>
    [Experimental("G3EXP006")]
    public sealed class TerrainTile
    {
        /// <summary> Zero-based tile index along X. </summary>
        public int TileX { get; }
        /// <summary> Zero-based tile index along Y. </summary>
        public int TileY { get; }
        /// <summary> Zero-based level index (0 is finest, with error <see cref="TerrainTilePyramid.HeightError"/>). </summary>
        public int Level { get; }
        /// <summary> Inclusive minimum grid node index along X covered by this tile. </summary>
        public int CellX0 { get; }
        /// <summary> Inclusive minimum grid node index along Y covered by this tile. </summary>
        public int CellY0 { get; }
        /// <summary> Inclusive maximum grid node index along X covered by this tile. </summary>
        public int CellX1 { get; }
        /// <summary> Inclusive maximum grid node index along Y covered by this tile. </summary>
        public int CellY1 { get; }
        /// <summary> True when the tile contains at least one valid cell with data. </summary>
        public bool HasData { get; }
        /// <summary> Error bound targeted for this level (<c>HeightError * 4^Level</c>). </summary>
        public double GuaranteedError { get; }
        /// <summary> Upper bound of <c>max |TIN - S|</c> over <see cref="SurfaceMesh"/>, including world-coordinate rounding margin. </summary>
        public double SurfaceError { get; }
        /// <summary> Maximum vertical error at grid nodes inside <see cref="SurfaceMesh"/>. </summary>
        public double NodeError { get; }
        /// <summary>
        /// Recommended local origin for 32-bit export (tile center in XY, shared <see cref="TerrainTilePyramid.SharedDatumZ"/> in Z).
        /// </summary>
        public Vector3d TileOrigin { get; }
        /// <summary>
        /// Terrain surface mesh only (no walls), in grid world coordinates using canonical global indices.
        /// Use this for exact error checks, collision, and height queries.
        /// </summary>
        public DMesh3 SurfaceMesh { get; }
        /// <summary>
        /// Strictly 2-manifold render mesh containing <see cref="SurfaceMesh"/> plus vertical downward walls along
        /// shared interior seams backed by data on both sides, extending to per-seam common bottoms so adjacent tiles
        /// at any level pair meet with no visible cracks and without knowing the neighbour's level.
        /// </summary>
        public DMesh3 MeshWithWalls { get; }

        internal TerrainTile(
            int tileX, int tileY, int level,
            int cellX0, int cellY0, int cellX1, int cellY1,
            bool hasData,
            double guaranteedError, double surfaceError, double nodeError,
            Vector3d tileOrigin,
            DMesh3 surfaceMesh, DMesh3 meshWithWalls)
        {
            TileX = tileX;
            TileY = tileY;
            Level = level;
            CellX0 = cellX0;
            CellY0 = cellY0;
            CellX1 = cellX1;
            CellY1 = cellY1;
            HasData = hasData;
            GuaranteedError = guaranteedError;
            SurfaceError = surfaceError;
            NodeError = nodeError;
            TileOrigin = tileOrigin;
            SurfaceMesh = surfaceMesh;
            MeshWithWalls = meshWithWalls;
        }
    }

    /// <summary>
    /// Splits a <see cref="HeightGrid"/> into a grid of tiles across multiple levels of detail with guaranteed
    /// vertical surface error (<c>HeightError * 4^level</c>) and crack-free borders independent of build order and
    /// thread count, reusing <see cref="TerrainGridTin"/> with no second triangulator.
    /// <para>
    /// Shared interior seams are computed from the symmetric two-cell strip around each seam with its outer walls
    /// pre-selected (<c>E2W</c>), using global grid indices and canonical global output coordinates. Whenever a tile
    /// still fails to converge against its frozen seam vertices (because an interior point forces a diagonal flip
    /// across a corner or border strip), a monotone synchronous seam rescue pass adds the missing integer seam nodes
    /// on both neighbouring tiles and rebuilds the affected pair, guaranteeing <c>Status == Ok</c> and
    /// <c>SurfaceError &lt;= GuaranteedError</c> everywhere.
    /// </para>
    /// <para>
    /// Each tile provides both its pure terrain <see cref="TerrainTile.SurfaceMesh"/> and a strictly 2-manifold
    /// <see cref="TerrainTile.MeshWithWalls"/> whose shared interior seams drop vertically to a per-seam bottom line
    /// (<c>minZ(seam) - 2 * maxLevelError</c>, corners at the minimum of their two incident seams). This closes
    /// cracks between any pair of adjacent levels without knowing the neighbour's level, suitable for both game
    /// engines and self-selecting 3D Tiles viewers.
    /// </para>
    /// </summary>
    [Experimental("G3EXP006")]
    public class TerrainTilePyramid
    {
        /// <summary> Input height grid (DGM/DTM) in consistent length units. </summary>
        public HeightGrid Grid;
        /// <summary> Number of grid cells along each tile edge (at least 2; remainder tiles on East/North may be smaller). </summary>
        public int TileSize = 128;
        /// <summary> Number of detail levels (at least 1). Level <c>l</c> uses error <c>HeightError * 4^l</c>. </summary>
        public int LevelCount = 4;
        /// <summary> Guaranteed vertical surface error at level 0 (positive and finite, in height units). </summary>
        public double HeightError = 0.1;
        /// <summary> Cooperative cancellation callback polled between seam/tile phases and inside <see cref="TerrainGridTin"/>. </summary>
        public Func<bool> CancelF = () => false;

        /// <summary> Status of the most recent <see cref="Compute"/> call. </summary>
        public TerrainTilePyramidStatus Status { get; private set; }
        /// <summary> Human-readable diagnostic message when <see cref="Status"/> is not <see cref="TerrainTilePyramidStatus.Ok"/>. </summary>
        public string Message { get; private set; } = "";
        /// <summary> Number of tile columns along X. </summary>
        public int TilesX { get; private set; }
        /// <summary> Number of tile rows along Y. </summary>
        public int TilesY { get; private set; }
        /// <summary> Shared vertical datum (<c>0.5 * (minZ + maxZ)</c>) stored in every tile's <see cref="TerrainTile.TileOrigin"/>. </summary>
        public double SharedDatumZ { get; private set; }
        /// <summary> Error bound per level (<c>HeightError * 4^l</c>). </summary>
        public IReadOnlyList<double> LevelErrors { get; private set; } = new double[0];

        // Internal state retained for diagnostics and Stage 3 incremental digging.
        internal bool UseWallLockedPrepass = true;
        internal int TotalRescuePasses { get; private set; }
        internal int TotalRescuedSeams { get; private set; }
        internal int TotalRescuedNodes { get; private set; }
        internal int[][,][] BaseSeamsV;    // [level][sx, ty] (sx in 1..TilesX-1)
        internal int[][,][] BaseSeamsH;    // [level][tx, sy] (sy in 1..TilesY-1)
        internal int[][,][] ActiveSeamsV;  // [level][sx, ty]
        internal int[][,][] ActiveSeamsH;  // [level][tx, sy]
        internal bool[][,] HadRescueV;     // [level][sx, ty]
        internal bool[][,] HadRescueH;     // [level][tx, sy]
        internal double[,] SeamBottomV;    // [sx, ty]
        internal double[,] SeamBottomH;    // [tx, sy]

        TerrainTile[,,] _tiles;
        double[] _levelErrors;

        /// <summary>
        /// Returns the built tile at <paramref name="tileX"/>, <paramref name="tileY"/>, <paramref name="level"/>,
        /// or <c>null</c> if <see cref="Compute"/> has not succeeded.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException"> An index is outside the computed pyramid dimensions. </exception>
        public TerrainTile GetTile(int tileX, int tileY, int level)
        {
            if (_tiles == null)
                return null;
            if (tileX < 0 || tileX >= TilesX)
                throw new ArgumentOutOfRangeException(nameof(tileX), tileX, "must be in [0, " + (TilesX - 1) + "]");
            if (tileY < 0 || tileY >= TilesY)
                throw new ArgumentOutOfRangeException(nameof(tileY), tileY, "must be in [0, " + (TilesY - 1) + "]");
            if (level < 0 || level >= _levelErrors.Length)
                throw new ArgumentOutOfRangeException(nameof(level), level, "must be in [0, " + (_levelErrors.Length - 1) + "]");
            return _tiles[tileX, tileY, level];
        }

        /// <summary>
        /// Builds all tiles across all levels. Returns <c>true</c> on <see cref="TerrainTilePyramidStatus.Ok"/>.
        /// Can be called repeatedly on the same instance after changing properties.
        /// </summary>
        public bool Compute()
        {
            ResetState();

            HeightGrid g = Grid;
            if (g == null || g.Z == null || g.NX < 2 || g.NY < 2 || g.Z.Length != (long)g.NX * g.NY)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Grid must be non-null with at least 2 x 2 nodes and matching Z length.");
            if ((long)g.NX * g.NY > (1L << 26))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Grid is too large (more than 2^26 nodes).");
            if (!(g.CellSize > 0) || double.IsInfinity(g.CellSize))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Grid.CellSize must be positive and finite.");
            if (!IsFinite(g.X0) || !IsFinite(g.Y0))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "Grid origin (X0, Y0) must be finite.");
            if (TileSize < 2)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "TileSize must be at least 2.");
            if (LevelCount < 1)
                return Fail(TerrainTilePyramidStatus.InvalidInput, "LevelCount must be at least 1.");
            if (!(HeightError > 0) || double.IsInfinity(HeightError))
                return Fail(TerrainTilePyramidStatus.InvalidInput, "HeightError must be positive and finite.");

            var levelErrors = new double[LevelCount];
            double scale = 1.0;
            for (int l = 0; l < LevelCount; ++l) {
                double eps = HeightError * scale;
                if (!(eps > 0) || !IsFinite(eps))
                    return Fail(TerrainTilePyramidStatus.InvalidInput, "HeightError * 4^" + l + " overflows finite double range.");
                levelErrors[l] = eps;
                if (l + 1 < LevelCount) {
                    scale *= 4.0;
                    if (!IsFinite(scale))
                        return Fail(TerrainTilePyramidStatus.InvalidInput, "LevelCount is too large: 4^" + (l + 1) + " overflows double.");
                }
            }

            if (IsCancelled())
                return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

            // Scan valid cells and global vertical extent.
            double globalMinZ = double.PositiveInfinity, globalMaxZ = double.NegativeInfinity;
            bool anyValidCell = false;
            for (int cj = 0; cj < g.NY - 1 && !anyValidCell; ++cj)
                for (int ci = 0; ci < g.NX - 1 && !anyValidCell; ++ci)
                    if (CellOk(g, ci, cj)) anyValidCell = true;
            if (!anyValidCell)
                return Fail(TerrainTilePyramidStatus.NoData, "Grid contains no valid cell with data.");

            for (int k = 0; k < g.Z.Length; ++k) {
                double z = g.Z[k];
                if (!HeightGrid.IsData(z)) continue;
                if (!IsFinite(z))
                    return Fail(TerrainTilePyramidStatus.InvalidInput, "Grid contains infinite height value.");
                if (z < globalMinZ) globalMinZ = z;
                if (z > globalMaxZ) globalMaxZ = z;
            }
            double sharedDatumZ = 0.5 * (globalMinZ + globalMaxZ);
            double maxEps = levelErrors[LevelCount - 1];
            double wallDrop = 2.0 * maxEps;

            int tilesX = (g.NX - 2) / TileSize + 1;
            int tilesY = (g.NY - 2) / TileSize + 1;

            // Precompute per-seam wall bottom elevations (independent of level).
            var seamBottomV = new double[tilesX + 1, tilesY];
            var seamBottomH = new double[tilesX, tilesY + 1];
            for (int ty = 0; ty < tilesY; ++ty) {
                int gj0 = ty * TileSize, gj1 = Math.Min(gj0 + TileSize, g.NY - 1);
                for (int sx = 1; sx < tilesX; ++sx)
                    seamBottomV[sx, ty] = ComputeSeamBottomZ(g, true, sx * TileSize, gj0, gj1, wallDrop);
            }
            for (int tx = 0; tx < tilesX; ++tx) {
                int gi0 = tx * TileSize, gi1 = Math.Min(gi0 + TileSize, g.NX - 1);
                for (int sy = 1; sy < tilesY; ++sy)
                    seamBottomH[tx, sy] = ComputeSeamBottomZ(g, false, sy * TileSize, gi0, gi1, wallDrop);
            }

            // Build seams and tiles independently for each level.
            var baseV = new int[LevelCount][,][];
            var baseH = new int[LevelCount][,][];
            var activeV = new int[LevelCount][,][];
            var activeH = new int[LevelCount][,][];
            var hadRescueV = new bool[LevelCount][,];
            var hadRescueH = new bool[LevelCount][,];
            var tiles = new TerrainTile[tilesX, tilesY, LevelCount];

            for (int l = 0; l < LevelCount; ++l) {
                baseV[l] = new int[tilesX + 1, tilesY][];
                baseH[l] = new int[tilesX, tilesY + 1][];
                activeV[l] = new int[tilesX + 1, tilesY][];
                activeH[l] = new int[tilesX, tilesY + 1][];
                hadRescueV[l] = new bool[tilesX + 1, tilesY];
                hadRescueH[l] = new bool[tilesX, tilesY + 1];
            }

            // 1. Compute all base E2 seams across all (seam, level) pairs in parallel.
            var seamJobs = new List<(bool isVert, int a, int b, int level)>();
            for (int l = 0; l < LevelCount; ++l) {
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int sx = 1; sx < tilesX; ++sx)
                        seamJobs.Add((true, sx, ty, l));
                for (int sy = 1; sy < tilesY; ++sy)
                    for (int tx = 0; tx < tilesX; ++tx)
                        seamJobs.Add((false, tx, sy, l));
            }

            var seamOffsets = new int[seamJobs.Count][];
            var seamFail = new string[seamJobs.Count];
            var seamStatus = new TerrainGridTinStatus[seamJobs.Count];
            bool cancelled = false;
            bool wallLocked = UseWallLockedPrepass;
            Func<bool> cancelCheck = () => {
                if (cancelled) return true;
                if (IsCancelled()) { cancelled = true; return true; }
                return false;
            };

            gParallel.ForIndex(seamJobs.Count, idx => {
                if (cancelled) return;
                if (IsCancelled()) { cancelled = true; return; }
                var job = seamJobs[idx];
                bool prevSerial = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    int fixedIdx = job.isVert ? job.a * TileSize : job.b * TileSize;
                    int s0 = job.isVert ? job.b * TileSize : job.a * TileSize;
                    int s1 = Math.Min(s0 + TileSize, (job.isVert ? g.NY : g.NX) - 1);
                    seamOffsets[idx] = ComputeBaseSeamE2(
                        g, job.isVert, fixedIdx, s0, s1, levelErrors[job.level],
                        wallLocked, cancelCheck, out TerrainGridTinStatus st, out string msg);
                    seamStatus[idx] = st;
                    seamFail[idx] = msg;
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            });

            if (cancelled)
                return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");
            for (int idx = 0; idx < seamJobs.Count; ++idx) {
                if (seamStatus[idx] == TerrainGridTinStatus.Cancelled)
                    return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");
                if (seamStatus[idx] != TerrainGridTinStatus.Ok && seamStatus[idx] != TerrainGridTinStatus.NoData)
                    return Fail(TerrainTilePyramidStatus.Failed, "Seam computation failed: " + seamFail[idx]);
                var job = seamJobs[idx];
                if (job.isVert) {
                    baseV[job.level][job.a, job.b] = seamOffsets[idx];
                    activeV[job.level][job.a, job.b] = (int[])seamOffsets[idx].Clone();
                } else {
                    baseH[job.level][job.a, job.b] = seamOffsets[idx];
                    activeH[job.level][job.a, job.b] = (int[])seamOffsets[idx].Clone();
                }
            }

            // 2. For each level, build tiles and run synchronous monotone seam rescue until all tiles converge.
            int rescuePasses = 0, rescuedSeams = 0, rescuedNodes = 0;
            for (int l = 0; l < LevelCount; ++l) {
                double eps = levelErrors[l];
                var dirty = new List<(int tx, int ty)>(tilesX * tilesY);
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx)
                        dirty.Add((tx, ty));

                var rawTiles = new RawTile[tilesX, tilesY];
                while (dirty.Count > 0) {
                    if (IsCancelled())
                        return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                    var built = new RawTile[dirty.Count];
                    gParallel.ForIndex(dirty.Count, idx => {
                        if (cancelled) return;
                        if (IsCancelled()) { cancelled = true; return; }
                        var (tx, ty) = dirty[idx];
                        bool prevSerial = gParallel.SerialOnThisThread;
                        gParallel.SerialOnThisThread = true;
                        try {
                            built[idx] = BuildTileWithSeams(
                                g, tilesX, tilesY, TileSize, tx, ty, eps,
                                activeH[l], activeV[l], allowSeamSplit: false, cancelCheck);
                        } finally {
                            gParallel.SerialOnThisThread = prevSerial;
                        }
                    });
                    if (cancelled)
                        return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                    var failing = new List<int>();
                    for (int idx = 0; idx < dirty.Count; ++idx) {
                        var (tx, ty) = dirty[idx];
                        RawTile rt = built[idx];
                        if (rt.Status == TerrainGridTinStatus.Cancelled)
                            return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");
                        if (rt.Status == TerrainGridTinStatus.NotConverged)
                            failing.Add(idx);
                        else if (rt.Status != TerrainGridTinStatus.Ok && rt.Status != TerrainGridTinStatus.NoData)
                            return Fail(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} failed ({rt.Status}): {rt.Message}");
                        rawTiles[tx, ty] = rt;
                    }

                    if (failing.Count == 0)
                        break;

                    rescuePasses++;
                    var rescued = new RawTile[failing.Count];
                    gParallel.ForIndex(failing.Count, fi => {
                        if (cancelled) return;
                        if (IsCancelled()) { cancelled = true; return; }
                        var (tx, ty) = dirty[failing[fi]];
                        bool prevSerial = gParallel.SerialOnThisThread;
                        gParallel.SerialOnThisThread = true;
                        try {
                            rescued[fi] = BuildTileWithSeams(
                                g, tilesX, tilesY, TileSize, tx, ty, eps,
                                activeH[l], activeV[l], allowSeamSplit: true, cancelCheck);
                        } finally {
                            gParallel.SerialOnThisThread = prevSerial;
                        }
                    });
                    if (cancelled)
                        return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");

                    // Synchronous deterministic union per seam across all failing tiles.
                    var addV = new SortedDictionary<(int sx, int ty), SortedSet<int>>();
                    var addH = new SortedDictionary<(int tx, int sy), SortedSet<int>>();
                    for (int fi = 0; fi < failing.Count; ++fi) {
                        var (tx, ty) = dirty[failing[fi]];
                        RawTile rt = rescued[fi];
                        if (rt.Status == TerrainGridTinStatus.Cancelled)
                            return Fail(TerrainTilePyramidStatus.Cancelled, "cancelled");
                        if (rt.Status != TerrainGridTinStatus.Ok)
                            return Fail(TerrainTilePyramidStatus.Failed, $"Rescue failed for tile ({tx},{ty}) level {l} ({rt.Status}): {rt.Message}");

                        TileExtent(g, TileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                        if (tx > 0) CollectRescuedOffsets(g, rt.Mesh, true, ci0, cj0, cj1, activeV[l][tx, ty], addV, (tx, ty));
                        if (tx + 1 < tilesX) CollectRescuedOffsets(g, rt.Mesh, true, ci1, cj0, cj1, activeV[l][tx + 1, ty], addV, (tx + 1, ty));
                        if (ty > 0) CollectRescuedOffsets(g, rt.Mesh, false, cj0, ci0, ci1, activeH[l][tx, ty], addH, (tx, ty));
                        if (ty + 1 < tilesY) CollectRescuedOffsets(g, rt.Mesh, false, cj1, ci0, ci1, activeH[l][tx, ty + 1], addH, (tx, ty + 1));
                    }

                    var nextDirtySet = new SortedSet<(int ty, int tx)>();
                    foreach (var kv in addV) {
                        int sx = kv.Key.sx, ty = kv.Key.ty;
                        int[] merged = MergeOffsets(activeV[l][sx, ty], kv.Value, out int added);
                        if (added == 0) continue;
                        activeV[l][sx, ty] = merged;
                        if (!hadRescueV[l][sx, ty]) { hadRescueV[l][sx, ty] = true; rescuedSeams++; }
                        rescuedNodes += added;
                        nextDirtySet.Add((ty, sx - 1));
                        nextDirtySet.Add((ty, sx));
                    }
                    foreach (var kv in addH) {
                        int tx = kv.Key.tx, sy = kv.Key.sy;
                        int[] merged = MergeOffsets(activeH[l][tx, sy], kv.Value, out int added);
                        if (added == 0) continue;
                        activeH[l][tx, sy] = merged;
                        if (!hadRescueH[l][tx, sy]) { hadRescueH[l][tx, sy] = true; rescuedSeams++; }
                        rescuedNodes += added;
                        nextDirtySet.Add((sy - 1, tx));
                        nextDirtySet.Add((sy, tx));
                    }

                    if (nextDirtySet.Count == 0) {
                        var (ftx, fty) = dirty[failing[0]];
                        return Fail(TerrainTilePyramidStatus.Failed, $"Tile ({ftx},{fty}) level {l} failed to converge and rescue added no seam nodes.");
                    }

                    dirty = new List<(int tx, int ty)>(nextDirtySet.Count);
                    foreach (var p in nextDirtySet)
                        dirty.Add((p.tx, p.ty));
                }

                // 3. Wrap converged surface meshes with per-seam common-bottom manifold walls.
                var finalized = new TerrainTile[tilesX * tilesY];
                gParallel.ForIndex(tilesX * tilesY, flatIdx => {
                    int tx = flatIdx % tilesX, ty = flatIdx / tilesX;
                    TileExtent(g, TileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                    Vector3d origin = new Vector3d(
                        g.X0 + 0.5 * (ci0 + ci1) * g.CellSize,
                        g.Y0 + 0.5 * (cj0 + cj1) * g.CellSize,
                        sharedDatumZ);
                    RawTile rt = rawTiles[tx, ty];
                    if (!rt.HasData) {
                        finalized[flatIdx] = new TerrainTile(
                            tx, ty, l, ci0, cj0, ci1, cj1, false,
                            eps, 0.0, 0.0, origin,
                            new DMesh3(MeshComponents.None),
                            new DMesh3(MeshComponents.None));
                        return;
                    }
                    DMesh3 withWalls = BuildMeshWithWalls(
                        g, tilesX, tilesY, tx, ty, ci0, cj0, ci1, cj1,
                        rt.Mesh, seamBottomH, seamBottomV);
                    finalized[flatIdx] = new TerrainTile(
                        tx, ty, l, ci0, cj0, ci1, cj1, true,
                        eps, rt.SurfaceError, rt.NodeError, origin,
                        rt.Mesh, withWalls);
                });

                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx)
                        tiles[tx, ty, l] = finalized[tx + tilesX * ty];
            }

            TilesX = tilesX;
            TilesY = tilesY;
            SharedDatumZ = sharedDatumZ;
            _levelErrors = levelErrors;
            LevelErrors = Array.AsReadOnly((double[])levelErrors.Clone());
            BaseSeamsV = baseV;
            BaseSeamsH = baseH;
            ActiveSeamsV = activeV;
            ActiveSeamsH = activeH;
            HadRescueV = hadRescueV;
            HadRescueH = hadRescueH;
            SeamBottomV = seamBottomV;
            SeamBottomH = seamBottomH;
            TotalRescuePasses = rescuePasses;
            TotalRescuedSeams = rescuedSeams;
            TotalRescuedNodes = rescuedNodes;
            _tiles = tiles;
            Status = TerrainTilePyramidStatus.Ok;
            return true;
        }

        void ResetState()
        {
            Status = TerrainTilePyramidStatus.InvalidInput;
            Message = "";
            TilesX = 0;
            TilesY = 0;
            SharedDatumZ = 0.0;
            _levelErrors = null;
            LevelErrors = new double[0];
            _tiles = null;
            BaseSeamsV = null;
            BaseSeamsH = null;
            ActiveSeamsV = null;
            ActiveSeamsH = null;
            HadRescueV = null;
            HadRescueH = null;
            SeamBottomV = null;
            SeamBottomH = null;
            TotalRescuePasses = 0;
            TotalRescuedSeams = 0;
            TotalRescuedNodes = 0;
        }

        bool Fail(TerrainTilePyramidStatus status, string message)
        {
            Status = status;
            Message = message;
            return false;
        }

        bool IsCancelled()
        {
            Func<bool> cf = CancelF;
            return cf != null && cf();
        }

        static bool IsFinite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static bool CellOk(HeightGrid g, int ci, int cj)
        {
            if (ci < 0 || cj < 0 || ci >= g.NX - 1 || cj >= g.NY - 1) return false;
            return HeightGrid.IsData(g[ci, cj]) && HeightGrid.IsData(g[ci + 1, cj]) &&
                   HeightGrid.IsData(g[ci, cj + 1]) && HeightGrid.IsData(g[ci + 1, cj + 1]);
        }

        static void TileExtent(HeightGrid g, int tileSize, int tx, int ty, out int ci0, out int cj0, out int ci1, out int cj1)
        {
            ci0 = tx * tileSize;
            ci1 = Math.Min(ci0 + tileSize, g.NX - 1);
            cj0 = ty * tileSize;
            cj1 = Math.Min(cj0 + tileSize, g.NY - 1);
        }

        static HeightGrid CopySubGrid(HeightGrid g, int ci0, int cj0, int ci1, int cj1)
        {
            int nx = ci1 - ci0 + 1, ny = cj1 - cj0 + 1;
            var z = new double[nx * ny];
            for (int j = 0; j < ny; ++j)
                Array.Copy(g.Z, ci0 + g.NX * (cj0 + j), z, nx * j, nx);
            return new HeightGrid(z, nx, ny, g.X0 + ci0 * g.CellSize, g.Y0 + cj0 * g.CellSize, g.CellSize);
        }

        static double ComputeSeamBottomZ(HeightGrid g, bool isVert, int fixedIdx, int s0, int s1, double wallDrop)
        {
            double minZ = double.PositiveInfinity;
            for (int s = s0; s <= s1; ++s) {
                double z = isVert ? g[fixedIdx, s] : g[s, fixedIdx];
                if (HeightGrid.IsData(z) && z < minZ)
                    minZ = z;
            }
            return double.IsInfinity(minZ) ? double.NaN : minZ - wallDrop;
        }

        static SortedSet<int> MandatoryBreakpoints(HeightGrid g, bool isVert, int fixedIdx, int s0, int s1)
        {
            int len = s1 - s0;
            var kept = new SortedSet<int> { 0, len };
            for (int s = 1; s < len; ++s) {
                int gs = s0 + s;
                bool l0, l1, r0, r1;
                if (isVert) {
                    l0 = CellOk(g, fixedIdx - 1, gs - 1);
                    l1 = CellOk(g, fixedIdx - 1, gs);
                    r0 = CellOk(g, fixedIdx, gs - 1);
                    r1 = CellOk(g, fixedIdx, gs);
                } else {
                    l0 = CellOk(g, gs - 1, fixedIdx - 1);
                    l1 = CellOk(g, gs, fixedIdx - 1);
                    r0 = CellOk(g, gs - 1, fixedIdx);
                    r1 = CellOk(g, gs, fixedIdx);
                }
                if (l0 != l1 || r0 != r1)
                    kept.Add(s);
            }
            return kept;
        }

        static bool BothSidesHaveDataStep(HeightGrid g, bool isVert, int fixedIdx, int gs)
        {
            if (isVert)
                return CellOk(g, fixedIdx - 1, gs) && CellOk(g, fixedIdx, gs);
            return CellOk(g, gs, fixedIdx - 1) && CellOk(g, gs, fixedIdx);
        }

        static int[] ComputeBaseSeamE2(
            HeightGrid g, bool isVert, int fixedIdx, int s0, int s1, double eps,
            bool wallLockedPrepass, Func<bool> cancelCheck,
            out TerrainGridTinStatus status, out string message)
        {
            int len = s1 - s0;
            SortedSet<int> kept = MandatoryBreakpoints(g, isVert, fixedIdx, s0, s1);

            int ci0 = isVert ? Math.Max(0, fixedIdx - 1) : s0;
            int ci1 = isVert ? Math.Min(g.NX - 1, fixedIdx + 1) : s1;
            int cj0 = isVert ? s0 : Math.Max(0, fixedIdx - 1);
            int cj1 = isVert ? s1 : Math.Min(g.NY - 1, fixedIdx + 1);
            HeightGrid strip = CopySubGrid(g, ci0, cj0, ci1, cj1);

            bool hasAnyCell = false;
            for (int j = 0; j < strip.NY - 1 && !hasAnyCell; ++j)
                for (int i = 0; i < strip.NX - 1 && !hasAnyCell; ++i)
                    if (CellOk(strip, i, j)) hasAnyCell = true;

            if (!hasAnyCell) {
                status = TerrainGridTinStatus.NoData;
                message = "";
                return kept.ToArray();
            }

            var hook = new TerrainGridTinSeamHook {
                GlobalX0 = g.X0,
                GlobalY0 = g.Y0,
                GlobalNX = g.NX,
                GlobalNY = g.NY,
                OriginI = ci0,
                OriginJ = cj0
            };
            if (wallLockedPrepass) {
                int[] fullWall = new int[len + 1];
                for (int s = 0; s <= len; ++s) fullWall[s] = s;
                if (isVert) {
                    if (fixedIdx > ci0) hook.FrozenWest = fullWall;
                    if (fixedIdx < ci1) hook.FrozenEast = fullWall;
                } else {
                    if (fixedIdx > cj0) hook.FrozenSouth = fullWall;
                    if (fixedIdx < cj1) hook.FrozenNorth = fullWall;
                }
            }

            var tin = new TerrainGridTin {
                Grid = strip,
                Epsilon = eps,
                SeamHook = hook,
                CancelF = cancelCheck
            };

            bool seamIsInterior = isVert ? (fixedIdx > ci0 && fixedIdx < ci1) : (fixedIdx > cj0 && fixedIdx < cj1);
            if (seamIsInterior) {
                int[] arr = kept.ToArray();
                int k = 0;
                while (k + 1 < arr.Length) {
                    if (!BothSidesHaveDataStep(g, isVert, fixedIdx, s0 + arr[k])) { k++; continue; }
                    var pts = new List<Vector2d>();
                    while (k < arr.Length) {
                        int s = arr[k];
                        double wx = isVert ? g.X0 + fixedIdx * g.CellSize : g.X0 + (s0 + s) * g.CellSize;
                        double wy = isVert ? g.Y0 + (s0 + s) * g.CellSize : g.Y0 + fixedIdx * g.CellSize;
                        pts.Add(new Vector2d(wx, wy));
                        if (k + 1 >= arr.Length || !BothSidesHaveDataStep(g, isVert, fixedIdx, s0 + arr[k]))
                            break;
                        k++;
                    }
                    if (pts.Count >= 2)
                        tin.Breaklines.Add(new TerrainBreakline(pts));
                    k++;
                }
            }

            bool ok = tin.Compute();
            status = tin.Status;
            message = tin.Message;
            if (!ok && tin.Status != TerrainGridTinStatus.Ok)
                return kept.ToArray();

            double seamCoord = isVert ? g.X0 + fixedIdx * g.CellSize : g.Y0 + fixedIdx * g.CellSize;
            double crossTol = CoordTol(seamCoord, g);
            foreach (int vid in tin.Result.VertexIndices()) {
                Vector3d p = tin.Result.GetVertex(vid);
                double cross = isVert ? p.x : p.y;
                if (Math.Abs(cross - seamCoord) > crossTol) continue;
                double sCoord = (isVert ? (p.y - g.Y0) : (p.x - g.X0)) / g.CellSize - s0;
                int sr = (int)Math.Round(sCoord);
                if (Math.Abs(sCoord - sr) <= 1e-9) {
                    if (sr >= 0 && sr <= len) kept.Add(sr);
                } else {
                    int lo = Math.Max(0, (int)Math.Floor(sCoord));
                    int hi = Math.Min(len, (int)Math.Ceiling(sCoord));
                    kept.Add(lo);
                    kept.Add(hi);
                }
            }
            return kept.ToArray();
        }

        sealed class RawTile
        {
            public bool HasData;
            public DMesh3 Mesh;
            public double SurfaceError;
            public double NodeError;
            public TerrainGridTinStatus Status;
            public string Message = "";
        }

        static RawTile BuildTileWithSeams(
            HeightGrid g, int tilesX, int tilesY, int tileSize, int tx, int ty, double eps,
            int[,][] hSeams, int[,][] vSeams, bool allowSeamSplit, Func<bool> cancelCheck)
        {
            TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
            HeightGrid sub = CopySubGrid(g, ci0, cj0, ci1, cj1);

            bool hasData = false;
            for (int j = 0; j < sub.NY - 1 && !hasData; ++j)
                for (int i = 0; i < sub.NX - 1 && !hasData; ++i)
                    if (CellOk(sub, i, j)) hasData = true;
            if (!hasData)
                return new RawTile { HasData = false, Status = TerrainGridTinStatus.NoData };

            var hook = new TerrainGridTinSeamHook {
                GlobalX0 = g.X0,
                GlobalY0 = g.Y0,
                GlobalNX = g.NX,
                GlobalNY = g.NY,
                OriginI = ci0,
                OriginJ = cj0,
                FrozenSouth = ty > 0 ? hSeams[tx, ty] : null,
                FrozenNorth = ty + 1 < tilesY ? hSeams[tx, ty + 1] : null,
                FrozenWest = tx > 0 ? vSeams[tx, ty] : null,
                FrozenEast = tx + 1 < tilesX ? vSeams[tx + 1, ty] : null,
                AllowSeamSplit = allowSeamSplit
            };
            var tin = new TerrainGridTin {
                Grid = sub,
                Epsilon = eps,
                SeamHook = hook,
                CancelF = cancelCheck
            };
            tin.Compute();
            return new RawTile {
                HasData = true,
                Mesh = tin.Result,
                SurfaceError = tin.SurfaceError,
                NodeError = tin.NodeError,
                Status = tin.Status,
                Message = tin.Message
            };
        }

        static double CoordTol(double coord, HeightGrid g)
        {
            double maxExt = Math.Max(g.NX, g.NY) * g.CellSize;
            return 8.0 * 1.1102230246251565e-16 * (Math.Abs(coord) + maxExt) + 1e-12 * g.CellSize;
        }

        static void CollectRescuedOffsets(
            HeightGrid g, DMesh3 mesh, bool isVert, int fixedIdx, int s0, int s1, int[] existing,
            SortedDictionary<(int, int), SortedSet<int>> target, (int, int) key)
        {
            if (mesh == null || existing == null) return;
            int len = s1 - s0;
            double seamCoord = isVert ? g.X0 + fixedIdx * g.CellSize : g.Y0 + fixedIdx * g.CellSize;
            double tol = CoordTol(seamCoord, g);
            var existingSet = new HashSet<int>(existing);

            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                double cross = isVert ? p.x : p.y;
                if (Math.Abs(cross - seamCoord) > tol) continue;
                double sCoord = (isVert ? (p.y - g.Y0) : (p.x - g.X0)) / g.CellSize - s0;
                int sr = (int)Math.Round(sCoord);
                if (Math.Abs(sCoord - sr) <= 1e-9) {
                    if (sr >= 0 && sr <= len && !existingSet.Contains(sr))
                        AddCandidate(target, key, sr);
                } else {
                    int lo = Math.Max(0, (int)Math.Floor(sCoord));
                    int hi = Math.Min(len, (int)Math.Ceiling(sCoord));
                    if (!existingSet.Contains(lo)) AddCandidate(target, key, lo);
                    if (!existingSet.Contains(hi)) AddCandidate(target, key, hi);
                }
            }
        }

        static void AddCandidate(SortedDictionary<(int, int), SortedSet<int>> target, (int, int) key, int offset)
        {
            if (!target.TryGetValue(key, out SortedSet<int> set))
                target[key] = set = new SortedSet<int>();
            set.Add(offset);
        }

        static int[] MergeOffsets(int[] existing, SortedSet<int> additions, out int addedCount)
        {
            var merged = new SortedSet<int>(existing);
            addedCount = 0;
            foreach (int v in additions)
                if (merged.Add(v)) addedCount++;
            return addedCount == 0 ? existing : merged.ToArray();
        }

        static DMesh3 BuildMeshWithWalls(
            HeightGrid g, int tilesX, int tilesY, int tx, int ty,
            int ci0, int cj0, int ci1, int cj1,
            DMesh3 surfaceMesh, double[,] seamBottomH, double[,] seamBottomV)
        {
            var mesh = new DMesh3(surfaceMesh, false, false, false, false);
            if (tilesX == 1 && tilesY == 1)
                return mesh;

            double x0 = g.X0 + ci0 * g.CellSize, x1 = g.X0 + ci1 * g.CellSize;
            double y0 = g.Y0 + cj0 * g.CellSize, y1 = g.Y0 + cj1 * g.CellSize;
            double tolX0 = CoordTol(x0, g), tolX1 = CoordTol(x1, g);
            double tolY0 = CoordTol(y0, g), tolY1 = CoordTol(y1, g);

            var wallEdges = new List<(int a, int b)>();
            var bottomZ = new SortedDictionary<int, double>();

            void RecordVertexBottom(int vid, double zBot)
            {
                if (bottomZ.TryGetValue(vid, out double cur)) {
                    if (zBot < cur) bottomZ[vid] = zBot;
                } else {
                    bottomZ[vid] = zBot;
                }
            }

            void ScanSide(bool isVert, int fixedIdx, double seamCoord, double tol, double zBot)
            {
                if (double.IsNaN(zBot)) return;
                double org = isVert ? g.Y0 : g.X0;
                foreach (int eid in surfaceMesh.EdgeIndices()) {
                    if (!surfaceMesh.IsBoundaryEdge(eid)) continue;
                    Index2i ev = surfaceMesh.GetEdgeV(eid);
                    Vector3d pa = surfaceMesh.GetVertex(ev.a), pb = surfaceMesh.GetVertex(ev.b);
                    double ca = isVert ? pa.x : pa.y, cb = isVert ? pb.x : pb.y;
                    if (Math.Abs(ca - seamCoord) > tol || Math.Abs(cb - seamCoord) > tol) continue;

                    double sa = (isVert ? pa.y : pa.x) - org;
                    double sb = (isVert ? pb.y : pb.x) - org;
                    int ia = (int)Math.Round(sa / g.CellSize);
                    int ib = (int)Math.Round(sb / g.CellSize);
                    int lo = Math.Min(ia, ib), hi = Math.Max(ia, ib);
                    if (hi <= lo) continue;

                    bool hasBoth = false;
                    for (int k = lo; k < hi; ++k) {
                        if (BothSidesHaveDataStep(g, isVert, fixedIdx, k)) { hasBoth = true; break; }
                    }
                    if (!hasBoth) continue;

                    // Orient (a, b) identically to its incident surface triangle (CCW around tile interior)
                    // so wall quads (a, botA, botB) and (a, botB, b) share opposite edge directions and face outward.
                    int tid = surfaceMesh.GetEdgeT(eid).a;
                    Index3i tr = surfaceMesh.GetTriangle(tid);
                    int a = ev.a, b = ev.b;
                    bool matchForward = (tr.a == a && tr.b == b) || (tr.b == a && tr.c == b) || (tr.c == a && tr.a == b);
                    if (!matchForward) { int tmp = a; a = b; b = tmp; }

                    wallEdges.Add((a, b));
                    RecordVertexBottom(a, zBot);
                    RecordVertexBottom(b, zBot);
                }
            }

            if (tx > 0) ScanSide(true, ci0, x0, tolX0, seamBottomV[tx, ty]);
            if (tx + 1 < tilesX) ScanSide(true, ci1, x1, tolX1, seamBottomV[tx + 1, ty]);
            if (ty > 0) ScanSide(false, cj0, y0, tolY0, seamBottomH[tx, ty]);
            if (ty + 1 < tilesY) ScanSide(false, cj1, y1, tolY1, seamBottomH[tx, ty + 1]);

            if (wallEdges.Count == 0)
                return mesh;

            // Deterministic vertex allocation (SortedDictionary order) and wall quad emission.
            var bottomVid = new Dictionary<int, int>(bottomZ.Count);
            foreach (var kv in bottomZ) {
                Vector3d p = surfaceMesh.GetVertex(kv.Key);
                bottomVid[kv.Key] = mesh.AppendVertex(new Vector3d(p.x, p.y, kv.Value));
            }
            wallEdges.Sort((u, v) => u.a != v.a ? u.a.CompareTo(v.a) : u.b.CompareTo(v.b));
            foreach (var e in wallEdges) {
                int botA = bottomVid[e.a], botB = bottomVid[e.b];
                mesh.AppendTriangle(e.a, botA, botB);
                mesh.AppendTriangle(e.a, botB, e.b);
            }
            return mesh;
        }
    }
}
