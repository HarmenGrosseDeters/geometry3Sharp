#nullable enable
using System;

namespace g3
{
    /// <summary>
    /// 3-level cached accessor (<c>Leaf -&gt; Internal -&gt; Root</c>) providing amortized <c>O(1)</c> lookups and writes
    /// into a <see cref="SparseVoxelGrid{T}"/>. Automatically invalidates cached nodes when
    /// <see cref="SparseVoxelGrid{T}.TopologyVersion"/> advances.
    /// Not thread-safe per instance: allocate one accessor per worker thread.
    /// </summary>
    public sealed class SparseGridAccessor<T>
    {
        private readonly SparseVoxelGrid<T> grid;
        private int cachedTopologyVersion;

        private bool hasRoot;
        private VdbBlockKey lastRootKey;
        private VdbRootEntry<T>? lastRootEntry;

        private bool hasInternal;
        private VdbBlockKey lastInternalKey;
        private VdbInternalNode<T>? lastInternalNode;

        private bool hasLeaf;
        private VdbBlockKey lastLeafKey;
        private VdbLeafNode<T>? lastLeafNode;

        internal long CacheHits;
        internal long RootLookups;

        /// <summary>Bind a new cached accessor to <paramref name="grid"/>.</summary>
        public SparseGridAccessor(SparseVoxelGrid<T> grid)
        {
            this.grid = grid ?? throw new ArgumentNullException(nameof(grid));
            cachedTopologyVersion = grid.TopologyVersion;
        }

        /// <summary>Grid accessed by this instance.</summary>
        public SparseVoxelGrid<T> Grid => grid;

        /// <summary>Clear all cached node pointers.</summary>
        public void InvalidateCache()
        {
            hasRoot = false;
            lastRootEntry = null;
            hasInternal = false;
            lastInternalNode = null;
            hasLeaf = false;
            lastLeafNode = null;
            cachedTopologyVersion = grid.TopologyVersion;
        }

        /// <summary>Read value at integer voxel <c>(x, y, z)</c>.</summary>
        public T GetValue(int x, int y, int z)
        {
            EnsureFreshCache();
            VdbBlockKey leafKey = VdbCoords.ToLeafKey(x, y, z);
            if (hasLeaf && leafKey == lastLeafKey) {
                CacheHits++;
                return lastLeafNode!.Values[VdbCoords.ToLeafSlot(x, y, z)];
            }

            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            VdbInternalNode<T>? internalNode = ResolveInternal(rootKey);
            if (internalNode == null) {
                return hasRoot && lastRootEntry != null ? lastRootEntry.TileValue : grid.BackgroundValue;
            }

            int iSlot = VdbCoords.ToInternalSlot(x, y, z);
            if (!internalNode.HasChild(iSlot))
                return internalNode.Values[iSlot];

            VdbLeafNode<T> leaf = internalNode.Children[iSlot]!;
            CacheLeaf(leafKey, leaf);
            return leaf.Values[VdbCoords.ToLeafSlot(x, y, z)];
        }

        /// <summary>Read value at integer voxel <paramref name="coord"/>.</summary>
        public T GetValue(Vector3i coord) => GetValue(coord.x, coord.y, coord.z);

        /// <summary>Return whether voxel <c>(x, y, z)</c> is active.</summary>
        public bool IsValueOn(int x, int y, int z)
        {
            EnsureFreshCache();
            VdbBlockKey leafKey = VdbCoords.ToLeafKey(x, y, z);
            if (hasLeaf && leafKey == lastLeafKey) {
                CacheHits++;
                return lastLeafNode!.IsValueOnBySlot(VdbCoords.ToLeafSlot(x, y, z));
            }

            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            VdbInternalNode<T>? internalNode = ResolveInternal(rootKey);
            if (internalNode == null) {
                return hasRoot && lastRootEntry != null && lastRootEntry.IsTileActive;
            }

            int iSlot = VdbCoords.ToInternalSlot(x, y, z);
            if (!internalNode.HasChild(iSlot))
                return internalNode.IsTileOn(iSlot);

            VdbLeafNode<T> leaf = internalNode.Children[iSlot]!;
            CacheLeaf(leafKey, leaf);
            return leaf.IsValueOnBySlot(VdbCoords.ToLeafSlot(x, y, z));
        }

        /// <summary>Query both active flag and value in one cached traversal.</summary>
        public bool ProbeValue(int x, int y, int z, out T value)
        {
            EnsureFreshCache();
            VdbBlockKey leafKey = VdbCoords.ToLeafKey(x, y, z);
            if (hasLeaf && leafKey == lastLeafKey) {
                CacheHits++;
                int lSlot = VdbCoords.ToLeafSlot(x, y, z);
                value = lastLeafNode!.Values[lSlot];
                return lastLeafNode.IsValueOnBySlot(lSlot);
            }

            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            VdbInternalNode<T>? internalNode = ResolveInternal(rootKey);
            if (internalNode == null) {
                if (hasRoot && lastRootEntry != null) {
                    value = lastRootEntry.TileValue;
                    return lastRootEntry.IsTileActive;
                }
                value = grid.BackgroundValue;
                return false;
            }

            int iSlot = VdbCoords.ToInternalSlot(x, y, z);
            if (!internalNode.HasChild(iSlot)) {
                value = internalNode.Values[iSlot];
                return internalNode.IsTileOn(iSlot);
            }

            VdbLeafNode<T> leaf = internalNode.Children[iSlot]!;
            CacheLeaf(leafKey, leaf);
            int slot = VdbCoords.ToLeafSlot(x, y, z);
            value = leaf.Values[slot];
            return leaf.IsValueOnBySlot(slot);
        }

        /// <summary>Set voxel <c>(x, y, z)</c> active with <paramref name="value"/> using the cached path.</summary>
        public void SetValueOn(int x, int y, int z, T value)
        {
            EnsureFreshCache();
            VdbBlockKey leafKey = VdbCoords.ToLeafKey(x, y, z);
            if (hasLeaf && leafKey == lastLeafKey) {
                CacheHits++;
                grid.SetValueOnCached(lastLeafNode!, VdbCoords.ToLeafSlot(x, y, z), value);
                return;
            }
            grid.SetValueOn(x, y, z, value);
            InvalidateCache();
            // Refresh leaf cache after possible allocation.
            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            VdbInternalNode<T>? internalNode = ResolveInternal(rootKey);
            if (internalNode != null) {
                int iSlot = VdbCoords.ToInternalSlot(x, y, z);
                if (internalNode.HasChild(iSlot))
                    CacheLeaf(leafKey, internalNode.Children[iSlot]!);
            }
        }

        /// <summary>Set voxel <paramref name="coord"/> active with <paramref name="value"/>.</summary>
        public void SetValueOn(Vector3i coord, T value) => SetValueOn(coord.x, coord.y, coord.z, value);

        /// <summary>Set voxel <c>(x, y, z)</c> inactive with <paramref name="value"/>.</summary>
        public void SetValueOff(int x, int y, int z, T value)
        {
            grid.SetValueOff(x, y, z, value);
            EnsureFreshCache();
        }

        private void EnsureFreshCache()
        {
            if (cachedTopologyVersion != grid.TopologyVersion)
                InvalidateCache();
        }

        private VdbInternalNode<T>? ResolveInternal(VdbBlockKey rootKey)
        {
            if (hasInternal && rootKey == lastInternalKey) {
                CacheHits++;
                return lastInternalNode;
            }
            if (hasRoot && rootKey == lastRootKey) {
                CacheHits++;
                return lastRootEntry?.Child;
            }

            RootLookups++;
            VdbRootEntry<T>? entry = grid.TryGetRootEntry(rootKey);
            hasRoot = true;
            lastRootKey = rootKey;
            lastRootEntry = entry;
            if (entry?.Child != null) {
                hasInternal = true;
                lastInternalKey = rootKey;
                lastInternalNode = entry.Child;
                return entry.Child;
            }
            return null;
        }

        private void CacheLeaf(VdbBlockKey leafKey, VdbLeafNode<T> leaf)
        {
            hasLeaf = true;
            lastLeafKey = leafKey;
            lastLeafNode = leaf;
        }
    }

    /// <summary>
    /// Float and double trilinear interpolation helpers over <see cref="SparseGridAccessor{T}"/>.
    /// Computes coordinates and blending weights in <see cref="double"/> for full UTM precision.
    /// </summary>
    public static class SparseGridSampling
    {
        /// <summary>Trilinear sample at continuous index-space coordinate <paramref name="indexPos"/>.</summary>
        public static double SampleTrilinear(this SparseGridAccessor<double> accessor, Vector3d indexPos)
        {
            if (accessor == null) throw new ArgumentNullException(nameof(accessor));
            if (!indexPos.IsFinite) return double.NaN;
            if (!TryFloorBase(indexPos, out int i0, out int j0, out int k0, out double fx, out double fy, out double fz))
                return accessor.Grid.BackgroundValue;

            double c000 = accessor.GetValue(i0, j0, k0);
            double c100 = accessor.GetValue(i0 + 1, j0, k0);
            double c010 = accessor.GetValue(i0, j0 + 1, k0);
            double c110 = accessor.GetValue(i0 + 1, j0 + 1, k0);
            double c001 = accessor.GetValue(i0, j0, k0 + 1);
            double c101 = accessor.GetValue(i0 + 1, j0, k0 + 1);
            double c011 = accessor.GetValue(i0, j0 + 1, k0 + 1);
            double c111 = accessor.GetValue(i0 + 1, j0 + 1, k0 + 1);

            double c00 = c000 + fx * (c100 - c000);
            double c10 = c010 + fx * (c110 - c010);
            double c01 = c001 + fx * (c101 - c001);
            double c11 = c011 + fx * (c111 - c011);
            double c0 = c00 + fy * (c10 - c00);
            double c1 = c01 + fy * (c11 - c01);
            return c0 + fz * (c1 - c0);
        }

        /// <summary>Trilinear sample at continuous index-space coordinate <paramref name="indexPos"/>.</summary>
        public static double SampleTrilinear(this SparseGridAccessor<float> accessor, Vector3d indexPos)
        {
            if (accessor == null) throw new ArgumentNullException(nameof(accessor));
            if (!indexPos.IsFinite) return double.NaN;
            if (!TryFloorBase(indexPos, out int i0, out int j0, out int k0, out double fx, out double fy, out double fz))
                return accessor.Grid.BackgroundValue;

            double c000 = accessor.GetValue(i0, j0, k0);
            double c100 = accessor.GetValue(i0 + 1, j0, k0);
            double c010 = accessor.GetValue(i0, j0 + 1, k0);
            double c110 = accessor.GetValue(i0 + 1, j0 + 1, k0);
            double c001 = accessor.GetValue(i0, j0, k0 + 1);
            double c101 = accessor.GetValue(i0 + 1, j0, k0 + 1);
            double c011 = accessor.GetValue(i0, j0 + 1, k0 + 1);
            double c111 = accessor.GetValue(i0 + 1, j0 + 1, k0 + 1);

            double c00 = c000 + fx * (c100 - c000);
            double c10 = c010 + fx * (c110 - c010);
            double c01 = c001 + fx * (c101 - c001);
            double c11 = c011 + fx * (c111 - c011);
            double c0 = c00 + fy * (c10 - c00);
            double c1 = c01 + fy * (c11 - c01);
            return c0 + fz * (c1 - c0);
        }

        /// <summary>Trilinear sample at world-space point <paramref name="worldPos"/>.</summary>
        public static double SampleTrilinearWorld(this SparseGridAccessor<double> accessor, Vector3d worldPos)
        {
            if (accessor == null) throw new ArgumentNullException(nameof(accessor));
            return accessor.SampleTrilinear(accessor.Grid.WorldToIndex(worldPos));
        }

        /// <summary>Trilinear sample at world-space point <paramref name="worldPos"/>.</summary>
        public static double SampleTrilinearWorld(this SparseGridAccessor<float> accessor, Vector3d worldPos)
        {
            if (accessor == null) throw new ArgumentNullException(nameof(accessor));
            return accessor.SampleTrilinear(accessor.Grid.WorldToIndex(worldPos));
        }

        private static bool TryFloorBase(
            Vector3d indexPos,
            out int i0, out int j0, out int k0,
            out double fx, out double fy, out double fz)
        {
            i0 = j0 = k0 = 0;
            fx = fy = fz = 0;
            if (!VdbBitOps.TryFloorToInt64(indexPos.x, out long lx) ||
                !VdbBitOps.TryFloorToInt64(indexPos.y, out long ly) ||
                !VdbBitOps.TryFloorToInt64(indexPos.z, out long lz)) {
                return false;
            }
            // Leave +1 room for the upper corner of the trilinear cell.
            if (lx < int.MinValue || lx >= int.MaxValue ||
                ly < int.MinValue || ly >= int.MaxValue ||
                lz < int.MinValue || lz >= int.MaxValue) {
                return false;
            }
            i0 = (int)lx;
            j0 = (int)ly;
            k0 = (int)lz;
            fx = indexPos.x - lx;
            fy = indexPos.y - ly;
            fz = indexPos.z - lz;
            return true;
        }
    }
}
