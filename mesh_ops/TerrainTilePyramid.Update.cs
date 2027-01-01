// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Summary returned by <see cref="TerrainTilePyramid.UpdateRegion(int, int, int, int)"/> and
    /// <see cref="TerrainTilePyramid.UpdateRegion(AxisAlignedBox2d)"/>.
    /// </summary>
    [Experimental("G3EXP006")]
    public sealed class TerrainTileUpdateResult
    {
        /// <summary> Status of the incremental update. </summary>
        public TerrainTilePyramidStatus Status { get; }
        /// <summary> Diagnostic message when <see cref="Status"/> is not <see cref="TerrainTilePyramidStatus.Ok"/>. </summary>
        public string Message { get; }
        /// <summary> Number of `(seam, level)` base seams recomputed. </summary>
        public int RebuiltSeams { get; }
        /// <summary> Number of `(seam, level)` base seams whose vertex offsets changed. </summary>
        public int ChangedSeams { get; }
        /// <summary> Number of `(tile, level)` entries whose <see cref="TerrainTile.SurfaceMesh"/> was rebuilt. </summary>
        public int RebuiltTiles { get; }
        /// <summary> Number of `(tile, level)` entries whose <see cref="TerrainTile.MeshWithWalls"/> was rebuilt. </summary>
        public int RebuiltWallMeshes { get; }
        /// <summary> Number of synchronous seam rescue passes executed during the update. </summary>
        public int RescuePasses { get; }
        /// <summary> Coordinates <c>(tileX, tileY, level)</c> of every tile whose <see cref="TerrainTile.SurfaceMesh"/> was rebuilt, sorted deterministically by <c>(level, tileY, tileX)</c>. </summary>
        public IReadOnlyList<Index3i> RebuiltTileCoords { get; }
        /// <summary>
        /// Coordinates <c>(tileX, tileY, level)</c> of every tile whose <see cref="TerrainTile.MeshWithWalls"/> was rebuilt
        /// (including wall-only neighbours and tiles that became empty due to <c>NoData</c>), sorted deterministically by
        /// <c>(level, tileY, tileX)</c>. Always satisfies <c>RebuiltWallTileCoords.Count == RebuiltWallMeshes</c>.
        /// </summary>
        public IReadOnlyList<Index3i> RebuiltWallTileCoords { get; }
        /// <summary>
        /// <c>true</c> if <see cref="TerrainTilePyramid.SharedDatumZ"/> changed during this update and every tile's
        /// <see cref="TerrainTile.TileOrigin"/> Z coordinate was updated to match (untouched tiles keep their existing mesh references).
        /// </summary>
        public bool SharedDatumChanged { get; }

        internal TerrainTileUpdateResult(
            TerrainTilePyramidStatus status,
            string message,
            int rebuiltSeams,
            int changedSeams,
            int rebuiltTiles,
            int rebuiltWallMeshes,
            int rescuePasses,
            IReadOnlyList<Index3i> rebuiltTileCoords,
            IReadOnlyList<Index3i> rebuiltWallTileCoords,
            bool sharedDatumChanged)
        {
            Status = status;
            Message = message ?? "";
            RebuiltSeams = rebuiltSeams;
            ChangedSeams = changedSeams;
            RebuiltTiles = rebuiltTiles;
            RebuiltWallMeshes = rebuiltWallMeshes;
            RescuePasses = rescuePasses;
            RebuiltTileCoords = rebuiltTileCoords ?? new Index3i[0];
            RebuiltWallTileCoords = rebuiltWallTileCoords ?? new Index3i[0];
            SharedDatumChanged = sharedDatumChanged;
        }
    }

    public partial class TerrainTilePyramid
    {
        /// <summary>
        /// Incrementally updates the pyramid after heights in <see cref="Grid"/> changed inside the inclusive world
        /// rectangle <paramref name="region"/>. Rebuilds only affected tiles, seams whose two-cell strip overlaps the
        /// region, neighbours whose shared edge changed, and any seam-rescue component coupled to them, producing the
        /// same result bit-for-bit as a fresh <see cref="Compute"/>.
        /// <para>
        /// Blocks the caller and runs worker threads via <see cref="gParallel"/>, reading <see cref="Grid"/>.<c>Z</c> in place
        /// (the same <see cref="HeightGrid"/> and <c>Z</c> array instance must remain assigned). Concurrent calls or writing
        /// to <c>Grid.Z</c> while an update runs are not supported; background callers should queue height edits until this
        /// method returns. For interactive digging (multiple digs per second), use a small <see cref="TileSize"/> (e.g. <c>32</c>–<c>64</c>).
        /// </para>
        /// <para>
        /// Calls rejected upfront for invalid arguments or changed grid/pyramid settings return <see cref="TerrainTilePyramidStatus.InvalidInput"/>
        /// and record no box (preserving any existing pending boxes). Once an in-bounds edit is accepted, a non-<see cref="TerrainTilePyramidStatus.Ok"/>
        /// status or a thrown <see cref="CancelF"/> exception leaves the previously computed pyramid unchanged and keeps the clamped edit box
        /// in a bounded pending list (up to <c>256</c> boxes; overlapping or low-added-area boxes merge, and when full the pair adding the least
        /// area merges) processed on later <c>UpdateRegion</c> calls until one commits or <see cref="Compute"/> resets the pyramid.
        /// Re-upload <see cref="TerrainTile.SurfaceMesh"/> for <see cref="TerrainTileUpdateResult.RebuiltTileCoords"/>,
        /// <see cref="TerrainTile.MeshWithWalls"/> for <see cref="TerrainTileUpdateResult.RebuiltWallTileCoords"/>, and update
        /// <see cref="TerrainTile.TileOrigin"/> Z for all tiles when <see cref="TerrainTileUpdateResult.SharedDatumChanged"/> is <c>true</c>.
        /// </para>
        /// </summary>
        public TerrainTileUpdateResult UpdateRegion(AxisAlignedBox2d region)
        {
            if (_tiles == null || Grid == null)
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Call Compute() before UpdateRegion().");
            if (!IsFinite(region.Min.x) || !IsFinite(region.Min.y) || !IsFinite(region.Max.x) || !IsFinite(region.Max.y))
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Update region bounds must be finite.");
            if (region.Min.x > region.Max.x || region.Min.y > region.Max.y)
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Update region is empty or inverted.");

            HeightGrid g = Grid;
            if (!MatchesComputedState(g))
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Grid dimensions, origin, cell size, or pyramid settings changed; call Compute() instead.");

            double gx1 = g.X0 + (g.NX - 1) * g.CellSize;
            double gy1 = g.Y0 + (g.NY - 1) * g.CellSize;
            if (!IsFinite(gx1) || !IsFinite(gy1))
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Grid world bounds overflow finite double range.");

            // Strictly disjoint from the grid: clean no-op unless earlier failed/cancelled edit boxes are still pending.
            if (region.Max.x < g.X0 || region.Min.x > gx1 || region.Max.y < g.Y0 || region.Min.y > gy1) {
                if (_pendingBoxes.Count == 0)
                    return new TerrainTileUpdateResult(TerrainTilePyramidStatus.Ok, "", 0, 0, 0, 0, 0, new Index3i[0], new Index3i[0], false);
                return UpdateRegion(-1, -1, -1, -1);
            }

            int minI = region.Min.x <= g.X0 ? 0 : MathUtil.FloorToIntSaturating((region.Min.x - g.X0) / g.CellSize);
            int minJ = region.Min.y <= g.Y0 ? 0 : MathUtil.FloorToIntSaturating((region.Min.y - g.Y0) / g.CellSize);
            int maxI = region.Max.x >= gx1 ? g.NX - 1 : MathUtil.ToIntSaturating(Math.Ceiling((region.Max.x - g.X0) / g.CellSize));
            int maxJ = region.Max.y >= gy1 ? g.NY - 1 : MathUtil.ToIntSaturating(Math.Ceiling((region.Max.y - g.Y0) / g.CellSize));
            return UpdateRegion(minI, minJ, maxI, maxJ);
        }

        /// <summary>
        /// Incrementally updates the pyramid after heights in <see cref="Grid"/> changed inside the inclusive grid node
        /// box <c>[minI, maxI] x [minJ, maxJ]</c>. Rebuilds only affected tiles, seams whose two-cell strip overlaps
        /// the box, neighbours whose shared edge changed, and any seam-rescue component coupled to them, producing the
        /// same result bit-for-bit as a fresh <see cref="Compute"/>.
        /// <para>
        /// Blocks the caller and runs worker threads via <see cref="gParallel"/>, reading <see cref="Grid"/>.<c>Z</c> in place
        /// (the same <see cref="HeightGrid"/> and <c>Z</c> array instance must remain assigned). Concurrent calls or writing
        /// to <c>Grid.Z</c> while an update runs are not supported; background callers should queue height edits until this
        /// method returns. For interactive digging (multiple digs per second), use a small <see cref="TileSize"/> (e.g. <c>32</c>–<c>64</c>).
        /// </para>
        /// <para>
        /// Calls rejected upfront for invalid arguments or changed grid/pyramid settings return <see cref="TerrainTilePyramidStatus.InvalidInput"/>
        /// and record no box (preserving any existing pending boxes). Once an in-bounds edit is accepted, a non-<see cref="TerrainTilePyramidStatus.Ok"/>
        /// status or a thrown <see cref="CancelF"/> exception leaves the previously computed pyramid unchanged and keeps the clamped edit box
        /// in a bounded pending list (up to <c>256</c> boxes; overlapping or low-added-area boxes merge, and when full the pair adding the least
        /// area merges) processed on later <c>UpdateRegion</c> calls until one commits or <see cref="Compute"/> resets the pyramid.
        /// Re-upload <see cref="TerrainTile.SurfaceMesh"/> for <see cref="TerrainTileUpdateResult.RebuiltTileCoords"/>,
        /// <see cref="TerrainTile.MeshWithWalls"/> for <see cref="TerrainTileUpdateResult.RebuiltWallTileCoords"/>, and update
        /// <see cref="TerrainTile.TileOrigin"/> Z for all tiles when <see cref="TerrainTileUpdateResult.SharedDatumChanged"/> is <c>true</c>.
        /// </para>
        /// </summary>
        public TerrainTileUpdateResult UpdateRegion(int minI, int minJ, int maxI, int maxJ)
        {
            if (_tiles == null || Grid == null)
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Call Compute() before UpdateRegion().");
            HeightGrid g = Grid;
            if (!MatchesComputedState(g))
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Grid dimensions, origin, cell size, or pyramid settings changed; call Compute() instead.");
            if (minI > maxI || minJ > maxJ)
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Update index bounds must satisfy minI <= maxI and minJ <= maxJ.");

            // Outside the grid: clean no-op unless earlier failed/cancelled edit boxes are still pending.
            bool outsideGrid = maxI < 0 || maxJ < 0 || minI >= g.NX || minJ >= g.NY;
            if (outsideGrid) {
                if (_pendingBoxes.Count == 0)
                    return new TerrainTileUpdateResult(TerrainTilePyramidStatus.Ok, "", 0, 0, 0, 0, 0, new Index3i[0], new Index3i[0], false);
            } else {
                int cMinI = Math.Max(0, minI);
                int cMinJ = Math.Max(0, minJ);
                int cMaxI = Math.Min(g.NX - 1, maxI);
                int cMaxJ = Math.Min(g.NY - 1, maxJ);
                // Record into pending list BEFORE IsCancelled() or any work so failures/cancels/exceptions never drop dirty nodes.
                AddPendingBox(new GridBox(cMinI, cMinJ, cMaxI, cMaxJ), _computedTileSize);
            }

            if (IsCancelled())
                return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");

            int tilesX = TilesX, tilesY = TilesY, levelCount = _levelErrors.Length, tileSize = _computedTileSize;
            double wallDrop = _wallDrop;

            // 1. Recompute per-tile min/max heights (over valid cell corners) for tiles overlapping the changed box.
            var newTileMinZ = (double[,])_tileMinZ.Clone();
            var newTileMaxZ = (double[,])_tileMaxZ.Clone();
            double globalMinZ = double.PositiveInfinity, globalMaxZ = double.NegativeInfinity;
            for (int ty = 0; ty < tilesY; ++ty) {
                for (int tx = 0; tx < tilesX; ++tx) {
                    TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                    if (OverlapsAnyPendingBox(ci0, cj0, ci1, cj1))
                        ComputeTileMinMaxZ(g, tileSize, tx, ty, out newTileMinZ[tx, ty], out newTileMaxZ[tx, ty]);
                    if (newTileMinZ[tx, ty] < globalMinZ) globalMinZ = newTileMinZ[tx, ty];
                    if (newTileMaxZ[tx, ty] > globalMaxZ) globalMaxZ = newTileMaxZ[tx, ty];
                }
            }
            if (double.IsInfinity(globalMinZ))
                return FailUpdate(TerrainTilePyramidStatus.NoData, "Grid contains no valid cell with data.");
            double newDatumZ = 0.5 * globalMinZ + 0.5 * globalMaxZ;
            if (!IsFinite(newDatumZ))
                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Shared vertical datum overflows finite double range.");
            bool datumChanged = BitConverter.DoubleToInt64Bits(newDatumZ) != BitConverter.DoubleToInt64Bits(SharedDatumZ);

            // 2. Recompute SeamBottomV/H and data-coverage masks only for shared interior seams whose 2-cell strip overlaps the changed box.
            var newBottomV = (double[,])SeamBottomV.Clone();
            var newBottomH = (double[,])SeamBottomH.Clone();
            var newBothV = (bool[,][])_seamBothSidesV.Clone();
            var newBothH = (bool[,][])_seamBothSidesH.Clone();
            var wallDirty = new bool[tilesX, tilesY];
            var seamJobs = new List<(bool isVert, int a, int b, int level)>();

            for (int ty = 0; ty < tilesY; ++ty) {
                int gj0 = ty * tileSize, gj1 = Math.Min(gj0 + tileSize, g.NY - 1);
                for (int sx = 1; sx < tilesX; ++sx) {
                    int gx = sx * tileSize;
                    if (!OverlapsAnyPendingBox(gx - 1, gj0, gx + 1, gj1)) continue;
                    if (!TryComputeSeamBottomZ(g, true, gx, gj0, gj1, wallDrop, out double zBot))
                        return FailUpdate(TerrainTilePyramidStatus.InvalidInput, $"Wall bottom elevation overflows finite double range on vertical seam ({sx},{ty}).");
                    bool[] bothMask = ComputeSeamBothSidesMask(g, true, gx, gj0, gj1);
                    newBottomV[sx, ty] = zBot;
                    newBothV[sx, ty] = bothMask;
                    if (!SameBottomZ(zBot, SeamBottomV[sx, ty]) || !BoolArraysEqual(bothMask, _seamBothSidesV[sx, ty])) {
                        wallDirty[sx - 1, ty] = true;
                        wallDirty[sx, ty] = true;
                    }
                    for (int l = 0; l < levelCount; ++l)
                        seamJobs.Add((true, sx, ty, l));
                }
            }
            for (int sy = 1; sy < tilesY; ++sy) {
                int gy = sy * tileSize;
                for (int tx = 0; tx < tilesX; ++tx) {
                    int gi0 = tx * tileSize, gi1 = Math.Min(gi0 + tileSize, g.NX - 1);
                    if (!OverlapsAnyPendingBox(gi0, gy - 1, gi1, gy + 1)) continue;
                    if (!TryComputeSeamBottomZ(g, false, gy, gi0, gi1, wallDrop, out double zBot))
                        return FailUpdate(TerrainTilePyramidStatus.InvalidInput, $"Wall bottom elevation overflows finite double range on horizontal seam ({tx},{sy}).");
                    bool[] bothMask = ComputeSeamBothSidesMask(g, false, gy, gi0, gi1);
                    newBottomH[tx, sy] = zBot;
                    newBothH[tx, sy] = bothMask;
                    if (!SameBottomZ(zBot, SeamBottomH[tx, sy]) || !BoolArraysEqual(bothMask, _seamBothSidesH[tx, sy])) {
                        wallDirty[tx, sy - 1] = true;
                        wallDirty[tx, sy] = true;
                    }
                    for (int l = 0; l < levelCount; ++l)
                        seamJobs.Add((false, tx, sy, l));
                }
            }

            // 3. Recompute affected base seams across all levels in parallel.
            var seamOffsets = new int[seamJobs.Count][];
            var seamFail = new string[seamJobs.Count];
            var seamStatus = new TerrainGridTinStatus[seamJobs.Count];
            int cancelled = 0;
            bool wallLocked = UseWallLockedPrepass;
            Func<bool> cancelCheck = () => {
                if (Volatile.Read(ref cancelled) != 0) return true;
                if (IsCancelled()) { Interlocked.Exchange(ref cancelled, 1); return true; }
                return false;
            };

            gParallel.ForIndex(seamJobs.Count, idx => {
                if (cancelCheck()) return;
                var job = seamJobs[idx];
                bool prevSerial = gParallel.SerialOnThisThread;
                gParallel.SerialOnThisThread = true;
                try {
                    int fixedIdx = job.isVert ? job.a * tileSize : job.b * tileSize;
                    int s0 = job.isVert ? job.b * tileSize : job.a * tileSize;
                    int s1 = Math.Min(s0 + tileSize, (job.isVert ? g.NY : g.NX) - 1);
                    seamOffsets[idx] = ComputeBaseSeamE2(
                        g, job.isVert, fixedIdx, s0, s1, _levelErrors[job.level],
                        wallLocked, cancelCheck, out TerrainGridTinStatus st, out string msg);
                    seamStatus[idx] = st;
                    seamFail[idx] = msg;
                } finally {
                    gParallel.SerialOnThisThread = prevSerial;
                }
            });

            if (Volatile.Read(ref cancelled) != 0)
                return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");

            // Shallow-copy level seam tables so uncommitted updates never mutate live state on failure.
            var newBaseV = new int[levelCount][,][];
            var newBaseH = new int[levelCount][,][];
            var newActiveV = new int[levelCount][,][];
            var newActiveH = new int[levelCount][,][];
            var newHadRescueV = new bool[levelCount][,];
            var newHadRescueH = new bool[levelCount][,];
            var seedTiles = new SortedSet<(int ty, int tx)>[levelCount];
            for (int l = 0; l < levelCount; ++l) {
                newBaseV[l] = (int[,][])BaseSeamsV[l].Clone();
                newBaseH[l] = (int[,][])BaseSeamsH[l].Clone();
                newActiveV[l] = (int[,][])ActiveSeamsV[l].Clone();
                newActiveH[l] = (int[,][])ActiveSeamsH[l].Clone();
                newHadRescueV[l] = (bool[,])HadRescueV[l].Clone();
                newHadRescueH[l] = (bool[,])HadRescueH[l].Clone();
                seedTiles[l] = new SortedSet<(int ty, int tx)>();
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx) {
                        TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                        if (OverlapsAnyPendingBox(ci0, cj0, ci1, cj1))
                            seedTiles[l].Add((ty, tx));
                    }
            }

            int changedSeams = 0;
            for (int idx = 0; idx < seamJobs.Count; ++idx) {
                if (seamStatus[idx] == TerrainGridTinStatus.Cancelled)
                    return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");
                if (seamStatus[idx] == TerrainGridTinStatus.InvalidInput)
                    return FailUpdate(TerrainTilePyramidStatus.InvalidInput, "Seam input invalid: " + seamFail[idx]);
                if (seamStatus[idx] != TerrainGridTinStatus.Ok && seamStatus[idx] != TerrainGridTinStatus.NoData)
                    return FailUpdate(TerrainTilePyramidStatus.Failed, "Seam computation failed: " + seamFail[idx]);

                var job = seamJobs[idx];
                int l = job.level;
                if (job.isVert) {
                    bool changed = !IntArraysEqual(seamOffsets[idx], BaseSeamsV[l][job.a, job.b]);
                    newBaseV[l][job.a, job.b] = seamOffsets[idx];
                    if (changed) {
                        changedSeams++;
                        seedTiles[l].Add((job.b, job.a - 1));
                        seedTiles[l].Add((job.b, job.a));
                    }
                } else {
                    bool changed = !IntArraysEqual(seamOffsets[idx], BaseSeamsH[l][job.a, job.b]);
                    newBaseH[l][job.a, job.b] = seamOffsets[idx];
                    if (changed) {
                        changedSeams++;
                        seedTiles[l].Add((job.b - 1, job.a));
                        seedTiles[l].Add((job.b, job.a));
                    }
                }
            }

            // 4. For each level, expand seed tiles across old HadRescue seams and run exact synchronous rescue on the component.
            long maxRescuePasses = MaxRescuePassesOverride > 0
                ? MaxRescuePassesOverride
                : Math.Max(64L, ((long)tilesX + tilesY) * 8L) * levelCount;
            int rescuePasses = 0;
            int rebuiltTiles = 0, rebuiltWallMeshes = 0;
            var rebuiltCoords = new List<Index3i>();
            var rebuiltWallCoords = new List<Index3i>();
            var newTiles = (TerrainTile[,,])_tiles.Clone();

            for (int l = 0; l < levelCount; ++l) {
                double eps = _levelErrors[l];
                var comp = new SortedSet<(int ty, int tx)>(seedTiles[l]);
                ExpandAcrossHadRescue(comp, tilesX, tilesY, HadRescueV[l], HadRescueH[l]);

                var rawMap = new Dictionary<(int tx, int ty), RawTile>();
                if (comp.Count > 0) {
                    ResetInteriorSeams(comp, tilesX, tilesY, newBaseV[l], newBaseH[l], newActiveV[l], newActiveH[l], newHadRescueV[l], newHadRescueH[l]);
                    var dirty = new List<(int tx, int ty)>(comp.Count);
                    foreach (var p in comp) dirty.Add((p.tx, p.ty));

                    while (dirty.Count > 0) {
                        if (cancelCheck())
                            return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");

                        var built = new RawTile[dirty.Count];
                        gParallel.ForIndex(dirty.Count, idx => {
                            if (cancelCheck()) return;
                            var (tx, ty) = dirty[idx];
                            bool prevSerial = gParallel.SerialOnThisThread;
                            gParallel.SerialOnThisThread = true;
                            try {
                                built[idx] = BuildTileWithSeams(
                                    g, tilesX, tilesY, tileSize, tx, ty, eps,
                                    newActiveH[l], newActiveV[l], allowSeamSplit: false, cancelCheck);
                            } finally {
                                gParallel.SerialOnThisThread = prevSerial;
                            }
                        });
                        if (Volatile.Read(ref cancelled) != 0)
                            return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");

                        var failing = new List<int>();
                        for (int idx = 0; idx < dirty.Count; ++idx) {
                            var (tx, ty) = dirty[idx];
                            RawTile rt = built[idx];
                            if (rt == null || rt.Status == TerrainGridTinStatus.Cancelled)
                                return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");
                            if (rt.Status == TerrainGridTinStatus.NotConverged) {
                                failing.Add(idx);
                                continue;
                            }
                            if (rt.Status == TerrainGridTinStatus.InvalidInput)
                                return FailUpdate(TerrainTilePyramidStatus.InvalidInput, $"Tile ({tx},{ty}) level {l} input invalid: {rt.Message}");
                            if (rt.Status != TerrainGridTinStatus.Ok && rt.Status != TerrainGridTinStatus.NoData)
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} failed ({rt.Status}): {rt.Message}");
                            if (rt.HasData && (!IsFinite(rt.SurfaceError) || !IsFinite(rt.NodeError) || rt.SurfaceError > eps))
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} reported non-finite or excessive error ({rt.SurfaceError} > {eps}).");
                            rawMap[(tx, ty)] = rt;
                        }

                        if (failing.Count == 0)
                            break;

                        rescuePasses++;
                        if (rescuePasses > maxRescuePasses)
                            return FailUpdate(TerrainTilePyramidStatus.Failed, $"Exceeded rescue pass limit ({maxRescuePasses}) at level {l}.");

                        var rescued = new RawTile[failing.Count];
                        gParallel.ForIndex(failing.Count, fi => {
                            if (cancelCheck()) return;
                            var (tx, ty) = dirty[failing[fi]];
                            bool prevSerial = gParallel.SerialOnThisThread;
                            gParallel.SerialOnThisThread = true;
                            try {
                                rescued[fi] = BuildTileWithSeams(
                                    g, tilesX, tilesY, tileSize, tx, ty, eps,
                                    newActiveH[l], newActiveV[l], allowSeamSplit: true, cancelCheck);
                            } finally {
                                gParallel.SerialOnThisThread = prevSerial;
                            }
                        });
                        if (Volatile.Read(ref cancelled) != 0)
                            return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");

                        var addV = new SortedDictionary<(int sx, int ty), SortedSet<int>>();
                        var addH = new SortedDictionary<(int tx, int sy), SortedSet<int>>();
                        for (int fi = 0; fi < failing.Count; ++fi) {
                            var (tx, ty) = dirty[failing[fi]];
                            RawTile rt = rescued[fi];
                            if (rt == null || rt.Status == TerrainGridTinStatus.Cancelled)
                                return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");
                            if (rt.Status != TerrainGridTinStatus.Ok || !IsFinite(rt.SurfaceError) || rt.SurfaceError > eps)
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Rescue failed for tile ({tx},{ty}) level {l} ({rt.Status}): {rt.Message}");

                            TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                            if (tx > 0 && !CollectRescuedOffsets(g, rt.Mesh, true, ci0, cj0, cj1, newActiveV[l][tx, ty], addV, (tx, ty)))
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Rescue produced invalid vertical seam coordinate for tile ({tx},{ty}) level {l}.");
                            if (tx + 1 < tilesX && !CollectRescuedOffsets(g, rt.Mesh, true, ci1, cj0, cj1, newActiveV[l][tx + 1, ty], addV, (tx + 1, ty)))
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Rescue produced invalid vertical seam coordinate for tile ({tx},{ty}) level {l}.");
                            if (ty > 0 && !CollectRescuedOffsets(g, rt.Mesh, false, cj0, ci0, ci1, newActiveH[l][tx, ty], addH, (tx, ty)))
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Rescue produced invalid horizontal seam coordinate for tile ({tx},{ty}) level {l}.");
                            if (ty + 1 < tilesY && !CollectRescuedOffsets(g, rt.Mesh, false, cj1, ci0, ci1, newActiveH[l][tx, ty + 1], addH, (tx, ty + 1)))
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Rescue produced invalid horizontal seam coordinate for tile ({tx},{ty}) level {l}.");
                        }

                        // If a rescue node spills onto a boundary seam of comp, expand comp across the neighbour
                        // (and its old HadRescue component) and restart this level's synchronous fixed-point from BaseSeams
                        // so the result matches a full rebuild bit-for-bit.
                        bool spilledOutside = false;
                        foreach (var kv in addV) {
                            int sx = kv.Key.sx, ty = kv.Key.ty;
                            if (!HasNewOffset(newActiveV[l][sx, ty], kv.Value)) continue;
                            if (!comp.Contains((ty, sx - 1)) || !comp.Contains((ty, sx))) {
                                comp.Add((ty, sx - 1));
                                comp.Add((ty, sx));
                                spilledOutside = true;
                            }
                        }
                        foreach (var kv in addH) {
                            int tx = kv.Key.tx, sy = kv.Key.sy;
                            if (!HasNewOffset(newActiveH[l][tx, sy], kv.Value)) continue;
                            if (!comp.Contains((sy - 1, tx)) || !comp.Contains((sy, tx))) {
                                comp.Add((sy - 1, tx));
                                comp.Add((sy, tx));
                                spilledOutside = true;
                            }
                        }
                        if (spilledOutside) {
                            ExpandAcrossHadRescue(comp, tilesX, tilesY, HadRescueV[l], HadRescueH[l]);
                            ResetInteriorSeams(comp, tilesX, tilesY, newBaseV[l], newBaseH[l], newActiveV[l], newActiveH[l], newHadRescueV[l], newHadRescueH[l]);
                            rawMap.Clear();
                            dirty = new List<(int tx, int ty)>(comp.Count);
                            foreach (var p in comp) dirty.Add((p.tx, p.ty));
                            continue;
                        }

                        var progressedV = new HashSet<(int sx, int ty)>();
                        var progressedH = new HashSet<(int tx, int sy)>();
                        var nextDirtySet = new SortedSet<(int ty, int tx)>();
                        foreach (var kv in addV) {
                            int sx = kv.Key.sx, ty = kv.Key.ty;
                            int[] merged = MergeOffsets(newActiveV[l][sx, ty], kv.Value, out int added);
                            if (added == 0) continue;
                            newActiveV[l][sx, ty] = merged;
                            newHadRescueV[l][sx, ty] = true;
                            progressedV.Add((sx, ty));
                            nextDirtySet.Add((ty, sx - 1));
                            nextDirtySet.Add((ty, sx));
                        }
                        foreach (var kv in addH) {
                            int tx = kv.Key.tx, sy = kv.Key.sy;
                            int[] merged = MergeOffsets(newActiveH[l][tx, sy], kv.Value, out int added);
                            if (added == 0) continue;
                            newActiveH[l][tx, sy] = merged;
                            newHadRescueH[l][tx, sy] = true;
                            progressedH.Add((tx, sy));
                            nextDirtySet.Add((sy - 1, tx));
                            nextDirtySet.Add((sy, tx));
                        }

                        for (int fi = 0; fi < failing.Count; ++fi) {
                            var (tx, ty) = dirty[failing[fi]];
                            bool madeProgress =
                                (tx > 0 && progressedV.Contains((tx, ty))) ||
                                (tx + 1 < tilesX && progressedV.Contains((tx + 1, ty))) ||
                                (ty > 0 && progressedH.Contains((tx, ty))) ||
                                (ty + 1 < tilesY && progressedH.Contains((tx, ty + 1)));
                            if (!madeProgress)
                                return FailUpdate(TerrainTilePyramidStatus.Failed, $"Tile ({tx},{ty}) level {l} failed to converge and rescue added no seam nodes.");
                        }

                        dirty = new List<(int tx, int ty)>(nextDirtySet.Count);
                        foreach (var p in nextDirtySet)
                            dirty.Add((p.tx, p.ty));
                    }
                }

                // 5. Build wall meshes for tiles in comp and for wallDirty tiles whose SurfaceMesh stayed valid.
                var wallJobs = new List<(int tx, int ty, bool isNewSurface)>();
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int tx = 0; tx < tilesX; ++tx) {
                        bool inComp = comp.Contains((ty, tx));
                        if (inComp || wallDirty[tx, ty])
                            wallJobs.Add((tx, ty, inComp));
                    }

                var builtWallTiles = new TerrainTile[wallJobs.Count];
                var wallErrors = new string[wallJobs.Count];
                gParallel.ForIndex(wallJobs.Count, idx => {
                    if (cancelCheck()) return;
                    var (tx, ty, isNewSurface) = wallJobs[idx];
                    TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
                    Vector3d origin = new Vector3d(
                        g.X0 + 0.5 * (ci0 + ci1) * g.CellSize,
                        g.Y0 + 0.5 * (cj0 + cj1) * g.CellSize,
                        newDatumZ);
                    if (!origin.IsFinite) {
                        wallErrors[idx] = $"TileOrigin is non-finite for tile ({tx},{ty}) level {l}.";
                        return;
                    }
                    if (isNewSurface) {
                        RawTile rt = rawMap[(tx, ty)];
                        if (!rt.HasData) {
                            builtWallTiles[idx] = new TerrainTile(
                                tx, ty, l, ci0, cj0, ci1, cj1, false,
                                eps, 0.0, 0.0, origin,
                                new DMesh3(MeshComponents.None),
                                new DMesh3(MeshComponents.None));
                            return;
                        }
                        DMesh3 withWalls = BuildMeshWithWalls(
                            g, tilesX, tilesY, tx, ty, ci0, cj0, ci1, cj1,
                            rt.Mesh, newBottomH, newBottomV, out string err);
                        if (withWalls == null) {
                            wallErrors[idx] = $"Wall build failed for tile ({tx},{ty}) level {l}: {err}";
                            return;
                        }
                        builtWallTiles[idx] = new TerrainTile(
                            tx, ty, l, ci0, cj0, ci1, cj1, true,
                            eps, rt.SurfaceError, rt.NodeError, origin,
                            rt.Mesh, withWalls);
                    } else {
                        TerrainTile oldTile = _tiles[tx, ty, l];
                        if (!oldTile.HasData) {
                            builtWallTiles[idx] = new TerrainTile(
                                tx, ty, l, ci0, cj0, ci1, cj1, false,
                                eps, 0.0, 0.0, origin,
                                oldTile.SurfaceMesh, oldTile.MeshWithWalls);
                            return;
                        }
                        DMesh3 withWalls = BuildMeshWithWalls(
                            g, tilesX, tilesY, tx, ty, ci0, cj0, ci1, cj1,
                            oldTile.SurfaceMesh, newBottomH, newBottomV, out string err);
                        if (withWalls == null) {
                            wallErrors[idx] = $"Wall build failed for tile ({tx},{ty}) level {l}: {err}";
                            return;
                        }
                        builtWallTiles[idx] = new TerrainTile(
                            tx, ty, l, ci0, cj0, ci1, cj1, true,
                            eps, oldTile.SurfaceError, oldTile.NodeError, origin,
                            oldTile.SurfaceMesh, withWalls);
                    }
                });

                if (Volatile.Read(ref cancelled) != 0)
                    return FailUpdate(TerrainTilePyramidStatus.Cancelled, "cancelled");
                for (int idx = 0; idx < wallErrors.Length; ++idx) {
                    if (wallErrors[idx] != null)
                        return FailUpdate(TerrainTilePyramidStatus.Failed, wallErrors[idx]);
                }

                for (int idx = 0; idx < wallJobs.Count; ++idx) {
                    var (tx, ty, isNewSurface) = wallJobs[idx];
                    bool hadDataBefore = _tiles[tx, ty, l].HasData;
                    newTiles[tx, ty, l] = builtWallTiles[idx];
                    if (isNewSurface) {
                        rebuiltTiles++;
                        rebuiltCoords.Add(new Index3i(tx, ty, l));
                    }
                    if (builtWallTiles[idx].HasData || hadDataBefore) {
                        rebuiltWallMeshes++;
                        rebuiltWallCoords.Add(new Index3i(tx, ty, l));
                    }
                }

                if (datumChanged) {
                    for (int ty = 0; ty < tilesY; ++ty) {
                        for (int tx = 0; tx < tilesX; ++tx) {
                            if (comp.Contains((ty, tx)) || wallDirty[tx, ty]) continue;
                            TerrainTile oldTile = _tiles[tx, ty, l];
                            Vector3d origin = new Vector3d(oldTile.TileOrigin.x, oldTile.TileOrigin.y, newDatumZ);
                            newTiles[tx, ty, l] = new TerrainTile(
                                tx, ty, l, oldTile.CellX0, oldTile.CellY0, oldTile.CellX1, oldTile.CellY1,
                                oldTile.HasData, oldTile.GuaranteedError, oldTile.SurfaceError, oldTile.NodeError,
                                origin, oldTile.SurfaceMesh, oldTile.MeshWithWalls);
                        }
                    }
                }
            }

            // Recompute live rescue diagnostics from committed seam tables.
            int liveRescuedSeams = 0, liveRescuedNodes = 0;
            for (int l = 0; l < levelCount; ++l) {
                for (int ty = 0; ty < tilesY; ++ty)
                    for (int sx = 1; sx < tilesX; ++sx)
                        if (newHadRescueV[l][sx, ty]) {
                            liveRescuedSeams++;
                            liveRescuedNodes += CountAddedOffsets(newBaseV[l][sx, ty], newActiveV[l][sx, ty]);
                        }
                for (int sy = 1; sy < tilesY; ++sy)
                    for (int tx = 0; tx < tilesX; ++tx)
                        if (newHadRescueH[l][tx, sy]) {
                            liveRescuedSeams++;
                            liveRescuedNodes += CountAddedOffsets(newBaseH[l][tx, sy], newActiveH[l][tx, sy]);
                        }
            }

            // Commit atomically only after all levels succeed.
            SharedDatumZ = newDatumZ;
            _tileMinZ = newTileMinZ;
            _tileMaxZ = newTileMaxZ;
            SeamBottomV = newBottomV;
            SeamBottomH = newBottomH;
            _seamBothSidesV = newBothV;
            _seamBothSidesH = newBothH;
            BaseSeamsV = newBaseV;
            BaseSeamsH = newBaseH;
            ActiveSeamsV = newActiveV;
            ActiveSeamsH = newActiveH;
            HadRescueV = newHadRescueV;
            HadRescueH = newHadRescueH;
            TotalRescuePasses = rescuePasses;
            TotalRescuedSeams = liveRescuedSeams;
            TotalRescuedNodes = liveRescuedNodes;
            _tiles = newTiles;
            _pendingBoxes.Clear();
            Status = TerrainTilePyramidStatus.Ok;
            Message = "";
            return new TerrainTileUpdateResult(
                TerrainTilePyramidStatus.Ok, "",
                seamJobs.Count, changedSeams, rebuiltTiles, rebuiltWallMeshes, rescuePasses,
                rebuiltCoords.AsReadOnly(), rebuiltWallCoords.AsReadOnly(), datumChanged);
        }

        TerrainTileUpdateResult FailUpdate(TerrainTilePyramidStatus status, string message)
        {
            return new TerrainTileUpdateResult(status, message, 0, 0, 0, 0, 0, new Index3i[0], new Index3i[0], false);
        }

        bool MatchesComputedState(HeightGrid g)
        {
            return ReferenceEquals(g, _computedGrid)
                && ReferenceEquals(g.Z, _computedZ)
                && g.Z != null
                && g.Z.Length == (long)_computedNX * _computedNY
                && g.NX == _computedNX
                && g.NY == _computedNY
                && BitConverter.DoubleToInt64Bits(g.X0) == BitConverter.DoubleToInt64Bits(_computedX0)
                && BitConverter.DoubleToInt64Bits(g.Y0) == BitConverter.DoubleToInt64Bits(_computedY0)
                && BitConverter.DoubleToInt64Bits(g.CellSize) == BitConverter.DoubleToInt64Bits(_computedCellSize)
                && TileSize == _computedTileSize
                && LevelCount == _computedLevelCount
                && BitConverter.DoubleToInt64Bits(HeightError) == BitConverter.DoubleToInt64Bits(_computedHeightError)
                && UseWallLockedPrepass == _computedWallLocked;
        }

        static bool[] ComputeSeamBothSidesMask(HeightGrid g, bool isVert, int fixedIdx, int s0, int s1)
        {
            int len = s1 - s0;
            var mask = new bool[len];
            for (int k = 0; k < len; ++k)
                mask[k] = BothSidesHaveDataStep(g, isVert, fixedIdx, s0 + k);
            return mask;
        }

        static bool BoolArraysEqual(bool[] a, bool[] b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null || a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; ++i)
                if (a[i] != b[i]) return false;
            return true;
        }

        static bool HasNewOffset(int[] existing, SortedSet<int> additions)
        {
            foreach (int v in additions)
                if (Array.BinarySearch(existing, v) < 0)
                    return true;
            return false;
        }

        static int CountAddedOffsets(int[] baseArr, int[] activeArr)
        {
            int added = 0, bi = 0;
            for (int ai = 0; ai < activeArr.Length; ++ai) {
                while (bi < baseArr.Length && baseArr[bi] < activeArr[ai]) bi++;
                if (bi < baseArr.Length && baseArr[bi] == activeArr[ai]) bi++;
                else added++;
            }
            return added;
        }

        bool OverlapsAnyPendingBox(int ax0, int ay0, int ax1, int ay1)
        {
            for (int k = 0; k < _pendingBoxes.Count; ++k) {
                GridBox b = _pendingBoxes[k];
                if (OverlapsBox(ax0, ay0, ax1, ay1, b.MinI, b.MinJ, b.MaxI, b.MaxJ))
                    return true;
            }
            return false;
        }

        void AddPendingBox(GridBox box, int tileSize)
        {
            long tileSlack = ((long)tileSize * tileSize) / 4;
            while (true) {
                int bestIdx = -1;
                long bestAdded = long.MaxValue;
                for (int i = 0; i < _pendingBoxes.Count; ++i) {
                    GridBox e = _pendingBoxes[i];
                    bool overlaps = OverlapsBox(box.MinI, box.MinJ, box.MaxI, box.MaxJ, e.MinI, e.MinJ, e.MaxI, e.MaxJ);
                    long added = AddedArea(box, e);
                    long slackLimit = Math.Min(box.NodeArea + e.NodeArea, tileSlack);
                    if (!overlaps && added > slackLimit) continue;
                    if (added < bestAdded) {
                        bestAdded = added;
                        bestIdx = i;
                    }
                }
                if (bestIdx < 0) break;
                box = UnionBox(box, _pendingBoxes[bestIdx]);
                _pendingBoxes.RemoveAt(bestIdx);
            }
            _pendingBoxes.Add(box);

            int maxBoxes = MaxPendingBoxesOverride > 0 ? MaxPendingBoxesOverride : MaxPendingBoxes;
            while (_pendingBoxes.Count > maxBoxes) {
                int bestI = -1, bestJ = -1;
                long bestAdded = long.MaxValue;
                for (int i = 0; i < _pendingBoxes.Count; ++i) {
                    for (int j = i + 1; j < _pendingBoxes.Count; ++j) {
                        long added = AddedArea(_pendingBoxes[i], _pendingBoxes[j]);
                        if (added < bestAdded) {
                            bestAdded = added;
                            bestI = i;
                            bestJ = j;
                        }
                    }
                }
                GridBox combined = UnionBox(_pendingBoxes[bestI], _pendingBoxes[bestJ]);
                _pendingBoxes.RemoveAt(bestJ);
                _pendingBoxes.RemoveAt(bestI);
                bool absorbed = true;
                while (absorbed) {
                    absorbed = false;
                    for (int k = _pendingBoxes.Count - 1; k >= 0; --k) {
                        GridBox e = _pendingBoxes[k];
                        if (OverlapsBox(combined.MinI, combined.MinJ, combined.MaxI, combined.MaxJ, e.MinI, e.MinJ, e.MaxI, e.MaxJ)) {
                            combined = UnionBox(combined, e);
                            _pendingBoxes.RemoveAt(k);
                            absorbed = true;
                        }
                    }
                }
                _pendingBoxes.Add(combined);
            }
        }

        static GridBox UnionBox(GridBox a, GridBox b)
        {
            return new GridBox(
                Math.Min(a.MinI, b.MinI),
                Math.Min(a.MinJ, b.MinJ),
                Math.Max(a.MaxI, b.MaxI),
                Math.Max(a.MaxJ, b.MaxJ));
        }

        static long OverlapArea(GridBox a, GridBox b)
        {
            if (!OverlapsBox(a.MinI, a.MinJ, a.MaxI, a.MaxJ, b.MinI, b.MinJ, b.MaxI, b.MaxJ))
                return 0L;
            return (long)(Math.Min(a.MaxI, b.MaxI) - Math.Max(a.MinI, b.MinI) + 1)
                * (long)(Math.Min(a.MaxJ, b.MaxJ) - Math.Max(a.MinJ, b.MinJ) + 1);
        }

        static long AddedArea(GridBox a, GridBox b)
        {
            GridBox u = UnionBox(a, b);
            return u.NodeArea - (a.NodeArea + b.NodeArea - OverlapArea(a, b));
        }

        static bool OverlapsBox(int ax0, int ay0, int ax1, int ay1, int bx0, int by0, int bx1, int by1)
        {
            return ax0 <= bx1 && ax1 >= bx0 && ay0 <= by1 && ay1 >= by0;
        }

        static bool SameBottomZ(double a, double b)
        {
            if (double.IsNaN(a) && double.IsNaN(b)) return true;
            return BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
        }

        static bool IntArraysEqual(int[] a, int[] b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null || a.Length != b.Length) return false;
            for (int i = 0; i < a.Length; ++i)
                if (a[i] != b[i]) return false;
            return true;
        }

        static void ComputeTileMinMaxZ(HeightGrid g, int tileSize, int tx, int ty, out double minZ, out double maxZ)
        {
            TileExtent(g, tileSize, tx, ty, out int ci0, out int cj0, out int ci1, out int cj1);
            minZ = double.PositiveInfinity;
            maxZ = double.NegativeInfinity;
            for (int cj = cj0; cj < cj1; ++cj) {
                for (int ci = ci0; ci < ci1; ++ci) {
                    if (!CellOk(g, ci, cj)) continue;
                    double z00 = g[ci, cj], z10 = g[ci + 1, cj], z01 = g[ci, cj + 1], z11 = g[ci + 1, cj + 1];
                    double lo = Math.Min(Math.Min(z00, z10), Math.Min(z01, z11));
                    double hi = Math.Max(Math.Max(z00, z10), Math.Max(z01, z11));
                    if (lo < minZ) minZ = lo;
                    if (hi > maxZ) maxZ = hi;
                }
            }
        }

        static void ExpandAcrossHadRescue(
            SortedSet<(int ty, int tx)> comp, int tilesX, int tilesY,
            bool[,] hadRescueV, bool[,] hadRescueH)
        {
            var queue = new Queue<(int ty, int tx)>(comp);
            while (queue.Count > 0) {
                var (ty, tx) = queue.Dequeue();
                if (tx > 0 && hadRescueV[tx, ty] && comp.Add((ty, tx - 1)))
                    queue.Enqueue((ty, tx - 1));
                if (tx + 1 < tilesX && hadRescueV[tx + 1, ty] && comp.Add((ty, tx + 1)))
                    queue.Enqueue((ty, tx + 1));
                if (ty > 0 && hadRescueH[tx, ty] && comp.Add((ty - 1, tx)))
                    queue.Enqueue((ty - 1, tx));
                if (ty + 1 < tilesY && hadRescueH[tx, ty + 1] && comp.Add((ty + 1, tx)))
                    queue.Enqueue((ty + 1, tx));
            }
        }

        static void ResetInteriorSeams(
            SortedSet<(int ty, int tx)> comp, int tilesX, int tilesY,
            int[,][] baseV, int[,][] baseH,
            int[,][] activeV, int[,][] activeH,
            bool[,] hadRescueV, bool[,] hadRescueH)
        {
            foreach (var (ty, tx) in comp) {
                if (tx + 1 < tilesX && comp.Contains((ty, tx + 1))) {
                    activeV[tx + 1, ty] = (int[])baseV[tx + 1, ty].Clone();
                    hadRescueV[tx + 1, ty] = false;
                }
                if (ty + 1 < tilesY && comp.Contains((ty + 1, tx))) {
                    activeH[tx, ty + 1] = (int[])baseH[tx, ty + 1].Clone();
                    hadRescueH[tx, ty + 1] = false;
                }
            }
        }
    }
}
