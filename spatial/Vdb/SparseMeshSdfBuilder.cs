#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Computes an exact narrow-band signed distance field directly into a <see cref="SparseVoxelGrid{T}"/>
    /// (<c>float</c> or <c>double</c>) without allocating a dense 3D grid.
    /// Distances are negative inside the mesh and positive outside (matching <see cref="MeshSignedDistanceGrid"/>).
    /// Closed meshes receive exact triangle-inequality sign propagation inside leaves and constant-tile flood fill
    /// across deep interior blocks and enclosed cavities.
    /// </summary>
    public sealed class SparseMeshSdfBuilder
    {
        private const int MaxAllowedHalfWidth = 1024;
        private const int SafetyCoordMargin = 16;
        /// <summary>Default maximum root super-blocks scanned during Phase 3 interior tile sign fill.</summary>
        public const int DefaultMaxTileFillRootBlocks = 32_768;
        private const double Sqrt3 = 1.7320508075688774; // rounded up strictly above sqrt(3)
        private const double HalfDiagLeafFactor = 3.5 * Sqrt3;
        private const double HalfDiagMidFactor = 15.5 * Sqrt3;
        private const double HalfDiagRootFactor = 63.5 * Sqrt3;
        private const int MidLog2 = 5; // 32^3 voxels (4x4x4 leaves)
        private const int MidDim = 1 << MidLog2;
        private const int MidLeavesPerAxis = 1 << (MidLog2 - VdbCoords.LeafLog2); // 4
        private const int MidPerRootPerAxis = 1 << (VdbCoords.RootLog2 - MidLog2); // 4

        private static readonly int[] NeighborOffsets = {
            -1,  0,  0,
             1,  0,  0,
             0, -1,  0,
             0,  1,  0,
             0,  0, -1,
             0,  0,  1
        };

        /// <summary>Uniform voxel spacing in world units (finite, strictly positive).</summary>
        public double VoxelSize { get; set; } = 0.05;

        /// <summary>Narrow-band half-width in voxels (<c>[1, 1024]</c>, default 3).</summary>
        public int HalfWidthVoxels { get; set; } = 3;

        /// <summary>
        /// Optional world-space origin of voxel <c>(0, 0, 0)</c>.
        /// When null, anchors at the exact minimum corner of used triangle vertices (UTM-safe and <c>2^k</c>-invariant).
        /// Pass a shared origin when combining multiple meshes via <see cref="SparseLevelSetOps"/>.
        /// </summary>
        public Vector3d? Origin { get; set; }

        /// <summary>Maximum number of active leaf nodes permitted before throwing <see cref="InvalidOperationException"/>.</summary>
        public int MaxActiveLeaves { get; set; } = SparseVoxelGrid<float>.DefaultMaxActiveLeaves;

        /// <summary>
        /// Maximum number of <c>128³</c> root super-blocks covered by the mesh bounding box during closed-mesh
        /// interior tile flood fill. Exceeding this cap throws <see cref="InvalidOperationException"/> (never silently skips).
        /// </summary>
        public int MaxTileFillRootBlocks { get; set; } = DefaultMaxTileFillRootBlocks;

        /// <summary>Enable deterministic parallel leaf evaluation (bit-identical to serial).</summary>
        public bool AllowParallel { get; set; } = true;

        /// <summary>Use approximate <see cref="DMeshAABBTree3.FastWindingNumber"/> instead of exact <see cref="DMeshAABBTree3.WindingNumber"/>.</summary>
        public bool UseFastWinding { get; set; }

        /// <summary>Optional cancellation token polled throughout binning, leaf evaluation, and tile sign fill.</summary>
        public CancellationToken CancellationToken { get; set; }

        /// <summary>Test hook invoked after Phase 1 and per leaf/root block to test mid-run cancellation deterministically.</summary>
        internal Action? OnProgressForTest;

        /// <summary>Convenience static builder returning a <see cref="SparseVoxelGrid{T}"/> of <c>float</c>.</summary>
        public static SparseVoxelGrid<float> BuildFloat(
            DMesh3 mesh,
            double voxelSize,
            int halfWidthVoxels = 3,
            Vector3d? origin = null,
            int maxActiveLeaves = SparseVoxelGrid<float>.DefaultMaxActiveLeaves,
            bool allowParallel = true,
            bool useFastWinding = false,
            CancellationToken cancellationToken = default)
        {
            var builder = new SparseMeshSdfBuilder {
                VoxelSize = voxelSize,
                HalfWidthVoxels = halfWidthVoxels,
                Origin = origin,
                MaxActiveLeaves = maxActiveLeaves,
                AllowParallel = allowParallel,
                UseFastWinding = useFastWinding,
                CancellationToken = cancellationToken
            };
            return builder.BuildFloat(mesh);
        }

        /// <summary>Convenience static builder returning a <see cref="SparseVoxelGrid{T}"/> of <c>double</c>.</summary>
        public static SparseVoxelGrid<double> BuildDouble(
            DMesh3 mesh,
            double voxelSize,
            int halfWidthVoxels = 3,
            Vector3d? origin = null,
            int maxActiveLeaves = SparseVoxelGrid<double>.DefaultMaxActiveLeaves,
            bool allowParallel = true,
            bool useFastWinding = false,
            CancellationToken cancellationToken = default)
        {
            var builder = new SparseMeshSdfBuilder {
                VoxelSize = voxelSize,
                HalfWidthVoxels = halfWidthVoxels,
                Origin = origin,
                MaxActiveLeaves = maxActiveLeaves,
                AllowParallel = allowParallel,
                UseFastWinding = useFastWinding,
                CancellationToken = cancellationToken
            };
            return builder.BuildDouble(mesh);
        }

        /// <summary>Build a narrow-band SDF stored in <c>float</c> precision (distance computed in <c>double</c>).</summary>
        public SparseVoxelGrid<float> BuildFloat(DMesh3 mesh)
        {
            double bandWidth = ValidateAndPrepare(
                mesh,
                out Vector3d origin,
                out AxisAlignedBox3d meshBounds,
                out List<int> triIds,
                out DMeshAABBTree3 spatial,
                out bool isClosed);

            float fBand = (float)bandWidth;
            var grid = new SparseVoxelGrid<float>(origin, VoxelSize, fBand, HalfWidthVoxels, MaxActiveLeaves);
            PopulateGrid(
                grid,
                mesh,
                triIds,
                meshBounds,
                spatial,
                isClosed,
                bandWidth,
                v => VdbBitOps.NormalizeZero((float)VdbBitOps.Clamp(v, -bandWidth, bandWidth)),
                negBand: -fBand,
                posBand: fBand);
            return grid;
        }

        /// <summary>Build a narrow-band SDF stored in full <c>double</c> precision.</summary>
        public SparseVoxelGrid<double> BuildDouble(DMesh3 mesh)
        {
            double bandWidth = ValidateAndPrepare(
                mesh,
                out Vector3d origin,
                out AxisAlignedBox3d meshBounds,
                out List<int> triIds,
                out DMeshAABBTree3 spatial,
                out bool isClosed);

            var grid = new SparseVoxelGrid<double>(origin, VoxelSize, bandWidth, HalfWidthVoxels, MaxActiveLeaves);
            PopulateGrid(
                grid,
                mesh,
                triIds,
                meshBounds,
                spatial,
                isClosed,
                bandWidth,
                v => VdbBitOps.NormalizeZero(VdbBitOps.Clamp(v, -bandWidth, bandWidth)),
                negBand: -bandWidth,
                posBand: bandWidth);
            return grid;
        }

        private double ValidateAndPrepare(
            DMesh3 mesh,
            out Vector3d origin,
            out AxisAlignedBox3d meshBounds,
            out List<int> triIds,
            out DMeshAABBTree3 spatial,
            out bool isClosed)
        {
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (!(VoxelSize > 0.0) || !MathUtil.IsFinite(VoxelSize))
                throw new ArgumentOutOfRangeException(nameof(VoxelSize), "VoxelSize must be finite and strictly positive.");
            if (HalfWidthVoxels < 1 || HalfWidthVoxels > MaxAllowedHalfWidth)
                throw new ArgumentOutOfRangeException(nameof(HalfWidthVoxels), $"HalfWidthVoxels must be in [1, {MaxAllowedHalfWidth}].");
            if (MaxActiveLeaves < 0)
                throw new ArgumentOutOfRangeException(nameof(MaxActiveLeaves), "MaxActiveLeaves must be non-negative.");
            if (MaxTileFillRootBlocks < 0)
                throw new ArgumentOutOfRangeException(nameof(MaxTileFillRootBlocks), "MaxTileFillRootBlocks must be non-negative.");

            double bandWidth = HalfWidthVoxels * VoxelSize;
            if (!(bandWidth > 0.0) || !MathUtil.IsFinite(bandWidth))
                throw new ArgumentOutOfRangeException(nameof(VoxelSize), "Band width (HalfWidthVoxels * VoxelSize) must be finite and positive.");

            if (mesh.TriangleCount == 0)
                throw new ArgumentException("Input mesh contains no triangles.", nameof(mesh));

            meshBounds = AxisAlignedBox3d.Empty;
            triIds = new List<int>(mesh.TriangleCount);
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            int checkCounter = 0;

            foreach (int tid in mesh.TriangleIndices()) {
                if ((++checkCounter & 1023) == 0)
                    CancellationToken.ThrowIfCancellationRequested();
                mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                if (!v0.IsFinite || !v1.IsFinite || !v2.IsFinite)
                    throw new ArgumentException($"Input mesh contains non-finite vertex in triangle {tid}.", nameof(mesh));
                meshBounds.Contain(ref v0);
                meshBounds.Contain(ref v1);
                meshBounds.Contain(ref v2);
                triIds.Add(tid);
            }
            triIds.Sort();

            if (Origin.HasValue) {
                origin = Origin.Value;
                if (!origin.IsFinite)
                    throw new ArgumentException("Origin must be finite.", nameof(Origin));
            } else {
                origin = meshBounds.Min;
            }

            // Validate expanded voxel coordinates fit signed 32-bit int with margin for Marching Cubes neighbor lookups.
            Vector3d minW = meshBounds.Min - bandWidth * Vector3d.One;
            Vector3d maxW = meshBounds.Max + bandWidth * Vector3d.One;
            ValidateIndexRange(minW, origin, VoxelSize);
            ValidateIndexRange(maxW, origin, VoxelSize);

            isClosed = mesh.IsClosed();
            spatial = new DMeshAABBTree3(mesh, autoBuild: true);
            if (UseFastWinding) {
                spatial.FastWindingNumber(meshBounds.Center);
            } else {
                spatial.GetExactWindingCache();
            }

            return bandWidth;
        }

        private static void ValidateIndexRange(Vector3d worldPos, Vector3d origin, double voxelSize)
        {
            const long MinCoord = int.MinValue + SafetyCoordMargin;
            const long MaxCoord = int.MaxValue - SafetyCoordMargin;
            double ix = (worldPos.x - origin.x) / voxelSize;
            double iy = (worldPos.y - origin.y) / voxelSize;
            double iz = (worldPos.z - origin.z) / voxelSize;
            if (!VdbBitOps.TryFloorToInt64(ix, out long lx) ||
                !VdbBitOps.TryFloorToInt64(iy, out long ly) ||
                !VdbBitOps.TryFloorToInt64(iz, out long lz) ||
                lx < MinCoord || lx > MaxCoord ||
                ly < MinCoord || ly > MaxCoord ||
                lz < MinCoord || lz > MaxCoord) {
                throw new ArgumentException("Mesh bounds expanded by narrow band exceed signed 32-bit voxel range for this Origin and VoxelSize.");
            }
        }

        private void PopulateGrid<T>(
            SparseVoxelGrid<T> grid,
            DMesh3 mesh,
            List<int> triIds,
            AxisAlignedBox3d meshBounds,
            DMeshAABBTree3 spatial,
            bool isClosed,
            double bandWidth,
            Func<double, T> convert,
            T negBand,
            T posBand)
        {
            double voxelSize = grid.VoxelSize;
            Vector3d origin = grid.Origin;
            double halfWidthVox = grid.HalfWidthVoxels;
            long maxCandidateLeaves = Math.Max(64L, 4L * MaxActiveLeaves + 64L);
            Action? onProgress = OnProgressForTest;

            // Phase 1: Hierarchical triangle-to-leaf binning (128^3 -> 32^3 -> 8^3).
            var leafMap = new Dictionary<VdbBlockKey, List<int>>();

            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            for (int i = 0; i < triIds.Count; ++i) {
                if ((i & 255) == 0)
                    CancellationToken.ThrowIfCancellationRequested();
                int tid = triIds[i];
                mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                var tri = new Triangle3d(v0, v1, v2);
                double triMaxAbs = Math.Max(
                    VdbBitOps.MaxAbsComponent(in v0),
                    Math.Max(VdbBitOps.MaxAbsComponent(in v1), VdbBitOps.MaxAbsComponent(in v2)));

                double minX = Math.Min(v0.x, Math.Min(v1.x, v2.x)) - bandWidth;
                double minY = Math.Min(v0.y, Math.Min(v1.y, v2.y)) - bandWidth;
                double minZ = Math.Min(v0.z, Math.Min(v1.z, v2.z)) - bandWidth;
                double maxX = Math.Max(v0.x, Math.Max(v1.x, v2.x)) + bandWidth;
                double maxY = Math.Max(v0.y, Math.Max(v1.y, v2.y)) + bandWidth;
                double maxZ = Math.Max(v0.z, Math.Max(v1.z, v2.z)) + bandWidth;

                long iMin = (long)Math.Floor((minX - origin.x) / voxelSize) - 1;
                long jMin = (long)Math.Floor((minY - origin.y) / voxelSize) - 1;
                long kMin = (long)Math.Floor((minZ - origin.z) / voxelSize) - 1;
                long iMax = (long)Math.Ceiling((maxX - origin.x) / voxelSize) + 1;
                long jMax = (long)Math.Ceiling((maxY - origin.y) / voxelSize) + 1;
                long kMax = (long)Math.Ceiling((maxZ - origin.z) / voxelSize) + 1;

                long rx0 = iMin >> VdbCoords.RootLog2, rx1 = iMax >> VdbCoords.RootLog2;
                long ry0 = jMin >> VdbCoords.RootLog2, ry1 = jMax >> VdbCoords.RootLog2;
                long rz0 = kMin >> VdbCoords.RootLog2, rz1 = kMax >> VdbCoords.RootLog2;

                for (long rz = rz0; rz <= rz1; ++rz) {
                    for (long ry = ry0; ry <= ry1; ++ry) {
                        for (long rx = rx0; rx <= rx1; ++rx) {
                            long rOrigX = rx << VdbCoords.RootLog2;
                            long rOrigY = ry << VdbCoords.RootLog2;
                            long rOrigZ = rz << VdbCoords.RootLog2;

                            if (!BlockMayTouchTriangle(origin, voxelSize, rOrigX, rOrigY, rOrigZ, 63.5, HalfDiagRootFactor, halfWidthVox, triMaxAbs, ref tri))
                                continue;

                            long mx0 = Math.Max(iMin >> MidLog2, rx * MidPerRootPerAxis);
                            long mx1 = Math.Min(iMax >> MidLog2, rx * MidPerRootPerAxis + MidPerRootPerAxis - 1);
                            long my0 = Math.Max(jMin >> MidLog2, ry * MidPerRootPerAxis);
                            long my1 = Math.Min(jMax >> MidLog2, ry * MidPerRootPerAxis + MidPerRootPerAxis - 1);
                            long mz0 = Math.Max(kMin >> MidLog2, rz * MidPerRootPerAxis);
                            long mz1 = Math.Min(kMax >> MidLog2, rz * MidPerRootPerAxis + MidPerRootPerAxis - 1);

                            for (long mz = mz0; mz <= mz1; ++mz) {
                                for (long my = my0; my <= my1; ++my) {
                                    for (long mx = mx0; mx <= mx1; ++mx) {
                                        long mOrigX = mx << MidLog2;
                                        long mOrigY = my << MidLog2;
                                        long mOrigZ = mz << MidLog2;

                                        if (!BlockMayTouchTriangle(origin, voxelSize, mOrigX, mOrigY, mOrigZ, 15.5, HalfDiagMidFactor, halfWidthVox, triMaxAbs, ref tri))
                                            continue;

                                        long lx0 = Math.Max(iMin >> VdbCoords.LeafLog2, mx * MidLeavesPerAxis);
                                        long lx1 = Math.Min(iMax >> VdbCoords.LeafLog2, mx * MidLeavesPerAxis + MidLeavesPerAxis - 1);
                                        long ly0 = Math.Max(jMin >> VdbCoords.LeafLog2, my * MidLeavesPerAxis);
                                        long ly1 = Math.Min(jMax >> VdbCoords.LeafLog2, my * MidLeavesPerAxis + MidLeavesPerAxis - 1);
                                        long lz0 = Math.Max(kMin >> VdbCoords.LeafLog2, mz * MidLeavesPerAxis);
                                        long lz1 = Math.Min(kMax >> VdbCoords.LeafLog2, mz * MidLeavesPerAxis + MidLeavesPerAxis - 1);

                                        for (long lz = lz0; lz <= lz1; ++lz) {
                                            for (long ly = ly0; ly <= ly1; ++ly) {
                                                for (long lx = lx0; lx <= lx1; ++lx) {
                                                    long lOrigX = lx << VdbCoords.LeafLog2;
                                                    long lOrigY = ly << VdbCoords.LeafLog2;
                                                    long lOrigZ = lz << VdbCoords.LeafLog2;
                                                    if (!BlockMayTouchTriangle(origin, voxelSize, lOrigX, lOrigY, lOrigZ, 3.5, HalfDiagLeafFactor, halfWidthVox, triMaxAbs, ref tri))
                                                        continue;

                                                    var leafKey = new VdbBlockKey((int)lx, (int)ly, (int)lz);
                                                    if (!leafMap.TryGetValue(leafKey, out List<int>? list)) {
                                                        if (leafMap.Count >= maxCandidateLeaves) {
                                                            throw new InvalidOperationException(
                                                                $"SparseMeshSdfBuilder Phase 1 candidate leaf count exceeded bound ({maxCandidateLeaves}) for MaxActiveLeaves ({MaxActiveLeaves}).");
                                                        }
                                                        list = new List<int>(4);
                                                        leafMap[leafKey] = list;
                                                    }
                                                    list.Add(tid);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            onProgress?.Invoke();
            CancellationToken.ThrowIfCancellationRequested();

            if (leafMap.Count == 0)
                return;

            var candidateKeys = new List<VdbBlockKey>(leafMap.Count);
            foreach (VdbBlockKey k in leafMap.Keys)
                candidateKeys.Add(k);
            candidateKeys.Sort();

            // Phase 2: Exact distance + sign evaluation per candidate leaf (bit-identical parallel vs serial).
            var builtLeaves = new VdbLeafNode<T>?[candidateKeys.Count];
            int nonEmptyLeafCount = 0;
            int maxLeaves = MaxActiveLeaves;

            Action<int, LeafScratch> evalBody = (idx, scratch) => {
                CancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey lk = candidateKeys[idx];
                List<int> tris = leafMap[lk];
                VdbLeafNode<T>? leaf = EvaluateLeaf(
                    lk, tris, mesh, spatial, isClosed, origin, voxelSize, bandWidth,
                    convert, negBand, posBand, scratch);
                if (leaf != null) {
                    int count = Interlocked.Increment(ref nonEmptyLeafCount);
                    if (count > maxLeaves) {
                        throw new InvalidOperationException(
                            $"SparseMeshSdfBuilder exceeded MaxActiveLeaves ({maxLeaves}).");
                    }
                    builtLeaves[idx] = leaf;
                }
                onProgress?.Invoke();
            };

            if (AllowParallel && candidateKeys.Count > 1) {
                try {
                    gParallel.ForRange(candidateKeys.Count, () => new LeafScratch(), evalBody);
                } catch (AggregateException ae) {
                    RethrowUnwrapped(ae);
                }
            } else {
                var scratch = new LeafScratch();
                for (int idx = 0; idx < candidateKeys.Count; ++idx)
                    evalBody(idx, scratch);
            }

            // Phase 3a: Insert finalized leaves in canonical (Z, Y, X) order.
            for (int idx = 0; idx < builtLeaves.Length; ++idx) {
                CancellationToken.ThrowIfCancellationRequested();
                VdbLeafNode<T>? leaf = builtLeaves[idx];
                if (leaf != null)
                    grid.InsertLeaf(leaf);
            }

            // Phase 3b: Flood-fill constant interior tiles (-bandWidth) for closed meshes.
            if (isClosed)
                FillInteriorTiles(grid, meshBounds, spatial, bandWidth, negBand);
        }

        internal static void RethrowUnwrapped(AggregateException ae)
        {
            AggregateException flat = ae.Flatten();
            Exception? chosen = null;
            for (int i = 0; i < flat.InnerExceptions.Count; ++i) {
                Exception ex = flat.InnerExceptions[i];
                if (ex is OperationCanceledException) {
                    chosen = ex;
                    break;
                }
                if (chosen == null)
                    chosen = ex;
            }
            System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(chosen ?? ae).Throw();
        }

        private static bool BlockMayTouchTriangle(
            Vector3d origin, double voxelSize,
            long bOrigX, long bOrigY, long bOrigZ,
            double halfExtentVoxels, double halfDiagVoxels,
            double halfWidthVoxels, double triMaxAbs,
            ref Triangle3d tri)
        {
            Vector3d center = new Vector3d(
                origin.x + (bOrigX + halfExtentVoxels) * voxelSize,
                origin.y + (bOrigY + halfExtentVoxels) * voxelSize,
                origin.z + (bOrigZ + halfExtentVoxels) * voxelSize);
            // Shift to block center and normalize by voxelSize so distance computation stays O(1) at extreme scales (2^+-515).
            var localTri = new Triangle3d(
                (tri.V0 - center) / voxelSize,
                (tri.V1 - center) / voxelSize,
                (tri.V2 - center) / voxelSize);
            Vector3d zero = Vector3d.Zero;
            double d2 = DistPoint3Triangle3.DistanceSqr(ref zero, ref localTri, out _, out _);
            double dVoxels = Math.Sqrt(d2);
            if (!MathUtil.IsFinite(dVoxels))
                return true; // Never falsely reject on numeric overflow.
            double maxAbs = Math.Max(triMaxAbs, VdbBitOps.MaxAbsComponent(in center));
            double slackVoxels = 64.0 * MathUtil.Epsilon * (maxAbs / voxelSize);
            if (!MathUtil.IsFinite(slackVoxels))
                return true;
            return dVoxels <= halfWidthVoxels + halfDiagVoxels + slackVoxels;
        }

        private VdbLeafNode<T>? EvaluateLeaf<T>(
            VdbBlockKey leafKey,
            List<int> triIds,
            DMesh3 mesh,
            DMeshAABBTree3 spatial,
            bool isClosed,
            Vector3d origin,
            double voxelSize,
            double bandWidth,
            Func<double, T> convert,
            T negBand,
            T posBand,
            LeafScratch scratch)
        {
            VdbCoords.LeafKeyToOrigin(leafKey, out int ox, out int oy, out int oz);
            double[] distSqr = scratch.DistSqr;
            double[] dist = scratch.Dist;
            sbyte[] signs = scratch.Signs;
            bool[] inBand = scratch.InBand;
            ulong[] visited = scratch.Visited;
            int[] queue = scratch.Queue;

            for (int i = 0; i < VdbCoords.LeafSize; ++i) {
                distSqr[i] = double.PositiveInfinity;
                inBand[i] = false;
                signs[i] = 0;
            }

            bool scaleForExtreme = voxelSize < 1e-100 || voxelSize > 1e100;
            Vector3d leafOriginWorld = new Vector3d(
                origin.x + ox * voxelSize,
                origin.y + oy * voxelSize,
                origin.z + oz * voxelSize);
            double invVoxel = scaleForExtreme ? 1.0 / voxelSize : 1.0;

            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;

            // triIds are already collected in ascending triangle-ID order for deterministic min selection.
            for (int t = 0; t < triIds.Count; ++t) {
                mesh.GetTriVertices(triIds[t], ref v0, ref v1, ref v2);
                var tri = scaleForExtreme
                    ? new Triangle3d(
                        (v0 - leafOriginWorld) * invVoxel,
                        (v1 - leafOriginWorld) * invVoxel,
                        (v2 - leafOriginWorld) * invVoxel)
                    : new Triangle3d(v0, v1, v2);

                long iMin = Math.Max(ox, (long)Math.Floor((Math.Min(v0.x, Math.Min(v1.x, v2.x)) - bandWidth - origin.x) / voxelSize) - 1);
                long jMin = Math.Max(oy, (long)Math.Floor((Math.Min(v0.y, Math.Min(v1.y, v2.y)) - bandWidth - origin.y) / voxelSize) - 1);
                long kMin = Math.Max(oz, (long)Math.Floor((Math.Min(v0.z, Math.Min(v1.z, v2.z)) - bandWidth - origin.z) / voxelSize) - 1);
                long iMax = Math.Min(ox + VdbCoords.LeafMask, (long)Math.Ceiling((Math.Max(v0.x, Math.Max(v1.x, v2.x)) + bandWidth - origin.x) / voxelSize) + 1);
                long jMax = Math.Min(oy + VdbCoords.LeafMask, (long)Math.Ceiling((Math.Max(v0.y, Math.Max(v1.y, v2.y)) + bandWidth - origin.y) / voxelSize) + 1);
                long kMax = Math.Min(oz + VdbCoords.LeafMask, (long)Math.Ceiling((Math.Max(v0.z, Math.Max(v1.z, v2.z)) + bandWidth - origin.z) / voxelSize) + 1);

                int x0 = (int)(iMin - ox), x1 = (int)(iMax - ox);
                int y0 = (int)(jMin - oy), y1 = (int)(jMax - oy);
                int z0 = (int)(kMin - oz), z1 = (int)(kMax - oz);

                for (int lz = z0; lz <= z1; ++lz) {
                    double wz = scaleForExtreme ? lz : origin.z + (oz + lz) * voxelSize;
                    int zBase = lz << (VdbCoords.LeafLog2 * 2);
                    for (int ly = y0; ly <= y1; ++ly) {
                        double wy = scaleForExtreme ? ly : origin.y + (oy + ly) * voxelSize;
                        int zyBase = zBase | (ly << VdbCoords.LeafLog2);
                        for (int lx = x0; lx <= x1; ++lx) {
                            double wx = scaleForExtreme ? lx : origin.x + (ox + lx) * voxelSize;
                            var p = new Vector3d(wx, wy, wz);
                            double d2 = DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out _, out _);
                            int slot = zyBase | lx;
                            if (d2 < distSqr[slot])
                                distSqr[slot] = d2;
                        }
                    }
                }
            }

            int activeCount = 0;
            for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                double d2 = distSqr[slot];
                if (d2 < double.PositiveInfinity) {
                    double d = Math.Sqrt(d2);
                    if (scaleForExtreme)
                        d *= voxelSize;
                    dist[slot] = d;
                    if (d <= bandWidth) {
                        inBand[slot] = true;
                        activeCount++;
                    }
                } else {
                    dist[slot] = double.PositiveInfinity;
                }
            }

            if (activeCount == 0)
                return null;

            var leaf = new VdbLeafNode<T>(ox, oy, oz, posBand, false);

            // Compute signs for active voxels.
            if (isClosed) {
                double maxCoord = Math.Max(
                    Math.Max(Math.Abs(origin.x + ox * voxelSize), Math.Abs(origin.x + (ox + 7) * voxelSize)),
                    Math.Max(
                        Math.Max(Math.Abs(origin.y + oy * voxelSize), Math.Abs(origin.y + (oy + 7) * voxelSize)),
                        Math.Max(Math.Abs(origin.z + oz * voxelSize), Math.Abs(origin.z + (oz + 7) * voxelSize))));
                double minSafeSum = voxelSize * (1.0 + 1e-5) + 64.0 * MathUtil.Epsilon * maxCoord;

                for (int seed = 0; seed < VdbCoords.LeafSize; ++seed) {
                    if (!inBand[seed] || signs[seed] != 0)
                        continue;

                    double sd = dist[seed];
                    if (sd == 0.0) {
                        signs[seed] = 1;
                        continue;
                    }

                    double w = QueryWinding(spatial, origin, ox, oy, oz, seed, voxelSize);
                    sbyte sgn = w >= 0.5 ? (sbyte)-1 : (sbyte)1;
                    signs[seed] = sgn;

                    // Only propagate from unambiguous interior/exterior points away from surface principal value 0.5.
                    if (Math.Abs(w - 0.5) < 0.1)
                        continue;

                    int head = 0, tail = 0;
                    queue[tail++] = seed;
                    while (head < tail) {
                        int cur = queue[head++];
                        double cd = dist[cur];
                        int cx = cur & VdbCoords.LeafMask;
                        int cy = (cur >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int cz = cur >> (VdbCoords.LeafLog2 * 2);

                        for (int n = 0; n < 18; n += 3) {
                            int nx = cx + NeighborOffsets[n];
                            int ny = cy + NeighborOffsets[n + 1];
                            int nz = cz + NeighborOffsets[n + 2];
                            if ((uint)nx >= VdbCoords.LeafDim || (uint)ny >= VdbCoords.LeafDim || (uint)nz >= VdbCoords.LeafDim)
                                continue;
                            int nSlot = VdbCoords.LeafSlotFromLocal(nx, ny, nz);
                            if (!inBand[nSlot] || signs[nSlot] != 0)
                                continue;
                            double nd = dist[nSlot];
                            // Exact triangle inequality: if d(p,M) + d(q,M) > |p - q|, segment [p,q] cannot cross M.
                            if (nd > 0.0 && cd + nd > minSafeSum) {
                                signs[nSlot] = sgn;
                                queue[tail++] = nSlot;
                            }
                        }
                    }
                }
            } else {
                for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                    if (!inBand[slot]) continue;
                    if (dist[slot] == 0.0) {
                        signs[slot] = 1;
                        continue;
                    }
                    double w = QueryWinding(spatial, origin, ox, oy, oz, slot, voxelSize);
                    signs[slot] = w >= 0.5 ? (sbyte)-1 : (sbyte)1;
                }
            }

            // Write active voxels.
            for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                if (!inBand[slot]) continue;
                double signedDist = signs[slot] * dist[slot];
                leaf.SetValueOnBySlot(slot, convert(signedDist));
            }

            // Sign connected components of inactive voxels inside the leaf (closed meshes only).
            if (isClosed && activeCount < VdbCoords.LeafSize) {
                for (int i = 0; i < VdbCoords.LeafBitWords; ++i)
                    visited[i] = leaf.ActiveMask[i];

                for (int seed = 0; seed < VdbCoords.LeafSize; ++seed) {
                    if ((visited[seed >> 6] & (1UL << (seed & 63))) != 0)
                        continue;
                    double w = QueryWinding(spatial, origin, ox, oy, oz, seed, voxelSize);
                    T fillVal = w >= 0.5 ? negBand : posBand;

                    int head = 0, tail = 0;
                    visited[seed >> 6] |= 1UL << (seed & 63);
                    queue[tail++] = seed;
                    while (head < tail) {
                        int cur = queue[head++];
                        leaf.Values[cur] = fillVal;
                        int cx = cur & VdbCoords.LeafMask;
                        int cy = (cur >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int cz = cur >> (VdbCoords.LeafLog2 * 2);
                        for (int n = 0; n < 18; n += 3) {
                            int nx = cx + NeighborOffsets[n];
                            int ny = cy + NeighborOffsets[n + 1];
                            int nz = cz + NeighborOffsets[n + 2];
                            if ((uint)nx >= VdbCoords.LeafDim || (uint)ny >= VdbCoords.LeafDim || (uint)nz >= VdbCoords.LeafDim)
                                continue;
                            int nSlot = VdbCoords.LeafSlotFromLocal(nx, ny, nz);
                            int nw = nSlot >> 6;
                            ulong nbit = 1UL << (nSlot & 63);
                            if ((visited[nw] & nbit) != 0)
                                continue;
                            visited[nw] |= nbit;
                            queue[tail++] = nSlot;
                        }
                    }
                }
            }

            return leaf;
        }

        private void FillInteriorTiles<T>(
            SparseVoxelGrid<T> grid,
            AxisAlignedBox3d meshBounds,
            DMeshAABBTree3 spatial,
            double bandWidth,
            T negBand)
        {
            Vector3d origin = grid.Origin;
            double voxelSize = grid.VoxelSize;

            long iMin = (long)Math.Floor((meshBounds.Min.x - bandWidth - origin.x) / voxelSize) - 1;
            long jMin = (long)Math.Floor((meshBounds.Min.y - bandWidth - origin.y) / voxelSize) - 1;
            long kMin = (long)Math.Floor((meshBounds.Min.z - bandWidth - origin.z) / voxelSize) - 1;
            long iMax = (long)Math.Ceiling((meshBounds.Max.x + bandWidth - origin.x) / voxelSize) + 1;
            long jMax = (long)Math.Ceiling((meshBounds.Max.y + bandWidth - origin.y) / voxelSize) + 1;
            long kMax = (long)Math.Ceiling((meshBounds.Max.z + bandWidth - origin.z) / voxelSize) + 1;

            long rx0 = iMin >> VdbCoords.RootLog2, rx1 = iMax >> VdbCoords.RootLog2;
            long ry0 = jMin >> VdbCoords.RootLog2, ry1 = jMax >> VdbCoords.RootLog2;
            long rz0 = kMin >> VdbCoords.RootLog2, rz1 = kMax >> VdbCoords.RootLog2;

            double rootSpanCount = (double)(rx1 - rx0 + 1) * (ry1 - ry0 + 1) * (rz1 - rz0 + 1);
            if (rootSpanCount > MaxTileFillRootBlocks) {
                throw new InvalidOperationException(
                    $"SparseMeshSdfBuilder interior tile fill spans {rootSpanCount:G0} root blocks, exceeding MaxTileFillRootBlocks ({MaxTileFillRootBlocks}).");
            }
            Action? onProgress = OnProgressForTest;
            for (long rz = rz0; rz <= rz1; ++rz) {
                for (long ry = ry0; ry <= ry1; ++ry) {
                    for (long rx = rx0; rx <= rx1; ++rx) {
                        onProgress?.Invoke();
                        CancellationToken.ThrowIfCancellationRequested();
                        var rk = new VdbBlockKey((int)rx, (int)ry, (int)rz);
                        VdbRootEntry<T>? entry = grid.TryGetRootEntry(rk);
                        if (entry == null) {
                            Vector3d center = new Vector3d(
                                origin.x + ((rx << VdbCoords.RootLog2) + 63.5) * voxelSize,
                                origin.y + ((ry << VdbCoords.RootLog2) + 63.5) * voxelSize,
                                origin.z + ((rz << VdbCoords.RootLog2) + 63.5) * voxelSize);
                            double w = UseFastWinding ? spatial.FastWindingNumber(center) : spatial.WindingNumber(center);
                            if (w >= 0.5)
                                grid.SetTile(rk.X, rk.Y, rk.Z, negBand, isActive: false);
                        }
                    }
                }
            }

            // Fill connected components of empty 8^3 slots inside every allocated InternalNode.
            List<VdbBlockKey> rootKeys = grid.GetSortedRootKeys();
            var visited = new ulong[VdbCoords.InternalBitWords];
            var queue = new int[VdbCoords.InternalSize];
            bool anyTileChanged = false;

            for (int r = 0; r < rootKeys.Count; ++r) {
                onProgress?.Invoke();
                CancellationToken.ThrowIfCancellationRequested();
                VdbRootEntry<T>? entry = grid.TryGetRootEntry(rootKeys[r]);
                VdbInternalNode<T>? node = entry?.Child;
                if (node == null) continue;

                for (int w = 0; w < VdbCoords.InternalBitWords; ++w)
                    visited[w] = node.ChildMask[w];

                for (int seed = 0; seed < VdbCoords.InternalSize; ++seed) {
                    if ((visited[seed >> 6] & (1UL << (seed & 63))) != 0)
                        continue;

                    int sx = seed & VdbCoords.InternalMask;
                    int sy = (seed >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int sz = seed >> (VdbCoords.InternalLog2 * 2);
                    Vector3d center = new Vector3d(
                        origin.x + (node.OriginX + (sx << VdbCoords.LeafLog2) + 3.5) * voxelSize,
                        origin.y + (node.OriginY + (sy << VdbCoords.LeafLog2) + 3.5) * voxelSize,
                        origin.z + (node.OriginZ + (sz << VdbCoords.LeafLog2) + 3.5) * voxelSize);

                    double wn = UseFastWinding ? spatial.FastWindingNumber(center) : spatial.WindingNumber(center);
                    bool isInside = wn >= 0.5;

                    int head = 0, tail = 0;
                    visited[seed >> 6] |= 1UL << (seed & 63);
                    queue[tail++] = seed;
                    while (head < tail) {
                        int cur = queue[head++];
                        if (isInside) {
                            node.Values[cur] = negBand;
                            anyTileChanged = true;
                        }
                        int cx = cur & VdbCoords.InternalMask;
                        int cy = (cur >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                        int cz = cur >> (VdbCoords.InternalLog2 * 2);
                        for (int n = 0; n < 18; n += 3) {
                            int nx = cx + NeighborOffsets[n];
                            int ny = cy + NeighborOffsets[n + 1];
                            int nz = cz + NeighborOffsets[n + 2];
                            if ((uint)nx >= VdbCoords.InternalDim || (uint)ny >= VdbCoords.InternalDim || (uint)nz >= VdbCoords.InternalDim)
                                continue;
                            int nSlot = VdbCoords.InternalSlotFromLocal(nx, ny, nz);
                            int nw = nSlot >> 6;
                            ulong nbit = 1UL << (nSlot & 63);
                            if ((visited[nw] & nbit) != 0)
                                continue;
                            visited[nw] |= nbit;
                            queue[tail++] = nSlot;
                        }
                    }
                }
            }

            if (anyTileChanged)
                grid.TopologyVersion++;
        }

        private double QueryWinding(
            DMeshAABBTree3 spatial,
            Vector3d origin,
            int ox, int oy, int oz,
            int slot,
            double voxelSize)
        {
            int lx = slot & VdbCoords.LeafMask;
            int ly = (slot >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
            int lz = slot >> (VdbCoords.LeafLog2 * 2);
            var p = new Vector3d(
                origin.x + (ox + lx) * voxelSize,
                origin.y + (oy + ly) * voxelSize,
                origin.z + (oz + lz) * voxelSize);
            return UseFastWinding ? spatial.FastWindingNumber(p) : spatial.WindingNumber(p);
        }

        private sealed class LeafScratch
        {
            public readonly double[] DistSqr = new double[VdbCoords.LeafSize];
            public readonly double[] Dist = new double[VdbCoords.LeafSize];
            public readonly sbyte[] Signs = new sbyte[VdbCoords.LeafSize];
            public readonly bool[] InBand = new bool[VdbCoords.LeafSize];
            public readonly ulong[] Visited = new ulong[VdbCoords.LeafBitWords];
            public readonly int[] Queue = new int[VdbCoords.LeafSize];
        }
    }
}
