#nullable enable
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;

namespace g3
{
    /// <summary>
    /// Leaf node holding <c>8³ = 512</c> voxels and a 64-byte active bitmask (Museth 2013).
    /// Linear index layout is Z-major, Y-middle, X-minor: <c>(lz &lt;&lt; 6) | (ly &lt;&lt; 3) | lx</c>.
    /// </summary>
    public sealed class VdbLeafNode<T>
    {
        /// <summary>Global voxel origin X (always a multiple of 8).</summary>
        public readonly int OriginX;
        /// <summary>Global voxel origin Y (always a multiple of 8).</summary>
        public readonly int OriginY;
        /// <summary>Global voxel origin Z (always a multiple of 8).</summary>
        public readonly int OriginZ;
        /// <summary>Leaf coordinate key <c>(OriginX &gt;&gt; 3, OriginY &gt;&gt; 3, OriginZ &gt;&gt; 3)</c>.</summary>
        public readonly VdbBlockKey LeafKey;

        internal readonly ulong[] ActiveMask;
        internal readonly T[] Values;
        internal int ActiveCount;

        internal VdbLeafNode(int originX, int originY, int originZ, T fillValue, bool active)
        {
            OriginX = originX;
            OriginY = originY;
            OriginZ = originZ;
            LeafKey = new VdbBlockKey(
                originX >> VdbCoords.LeafLog2,
                originY >> VdbCoords.LeafLog2,
                originZ >> VdbCoords.LeafLog2);
            ActiveMask = new ulong[VdbCoords.LeafBitWords];
            Values = new T[VdbCoords.LeafSize];
            VdbBitOps.Fill(Values, fillValue);
            if (active) {
                VdbBitOps.Fill(ActiveMask, ulong.MaxValue);
                ActiveCount = VdbCoords.LeafSize;
            }
        }

        internal VdbLeafNode(VdbLeafNode<T> source)
        {
            OriginX = source.OriginX;
            OriginY = source.OriginY;
            OriginZ = source.OriginZ;
            LeafKey = source.LeafKey;
            ActiveMask = new ulong[VdbCoords.LeafBitWords];
            Values = new T[VdbCoords.LeafSize];
            Array.Copy(source.ActiveMask, ActiveMask, VdbCoords.LeafBitWords);
            Array.Copy(source.Values, Values, VdbCoords.LeafSize);
            ActiveCount = source.ActiveCount;
        }

        /// <summary>Number of active voxels stored in this leaf (<c>[0, 512]</c>).</summary>
        public int ActiveVoxelCount => ActiveCount;

        /// <summary>Read value at local slot <c>[0, 511]</c>.</summary>
        public T GetValueBySlot(int slot) => Values[slot];

        /// <summary>Return whether local slot <c>[0, 511]</c> is active.</summary>
        public bool IsValueOnBySlot(int slot)
        {
            return (ActiveMask[slot >> 6] & (1UL << (slot & 63))) != 0;
        }

        internal bool SetValueOnBySlot(int slot, T value)
        {
            Values[slot] = value;
            int word = slot >> 6;
            ulong bit = 1UL << (slot & 63);
            if ((ActiveMask[word] & bit) == 0) {
                ActiveMask[word] |= bit;
                ActiveCount++;
                return true;
            }
            return false;
        }

        internal bool SetValueOffBySlot(int slot, T value)
        {
            Values[slot] = value;
            int word = slot >> 6;
            ulong bit = 1UL << (slot & 63);
            if ((ActiveMask[word] & bit) != 0) {
                ActiveMask[word] &= ~bit;
                ActiveCount--;
                return true;
            }
            return false;
        }

        internal void RecountActive()
        {
            int count = 0;
            for (int w = 0; w < VdbCoords.LeafBitWords; ++w)
                count += VdbBitOps.PopCount(ActiveMask[w]);
            ActiveCount = count;
        }

        internal bool IsUniform(out T uniformValue, out bool uniformActive, Func<T, T, bool> equals)
        {
            bool allOn = ActiveCount == VdbCoords.LeafSize;
            bool allOff = ActiveCount == 0;
            if (!allOn && !allOff) {
                uniformValue = default!;
                uniformActive = false;
                return false;
            }
            T first = Values[0];
            for (int i = 1; i < VdbCoords.LeafSize; ++i) {
                if (!equals(first, Values[i])) {
                    uniformValue = default!;
                    uniformActive = false;
                    return false;
                }
            }
            uniformValue = first;
            uniformActive = allOn;
            return true;
        }
    }

    /// <summary>
    /// Internal tree node covering <c>128³</c> voxels as <c>16³ = 4,096</c> child-leaf or constant-tile slots.
    /// Invariant: for every slot, <c>ChildMask</c> and <c>ValueMask</c> are mutually exclusive.
    /// </summary>
    internal sealed class VdbInternalNode<T>
    {
        public readonly VdbBlockKey RootKey;
        public readonly int OriginX;
        public readonly int OriginY;
        public readonly int OriginZ;

        internal readonly ulong[] ChildMask;
        internal readonly ulong[] ValueMask;
        internal readonly VdbLeafNode<T>?[] Children;
        internal readonly T[] Values;
        internal int ChildCount;
        internal int ActiveTileCount;

        internal VdbInternalNode(VdbBlockKey rootKey, int originX, int originY, int originZ, T fillValue, bool active)
        {
            RootKey = rootKey;
            OriginX = originX;
            OriginY = originY;
            OriginZ = originZ;
            ChildMask = new ulong[VdbCoords.InternalBitWords];
            ValueMask = new ulong[VdbCoords.InternalBitWords];
            Children = new VdbLeafNode<T>?[VdbCoords.InternalSize];
            Values = new T[VdbCoords.InternalSize];
            VdbBitOps.Fill(Values, fillValue);
            if (active) {
                VdbBitOps.Fill(ValueMask, ulong.MaxValue);
                ActiveTileCount = VdbCoords.InternalSize;
            }
        }

        internal VdbInternalNode(VdbInternalNode<T> source)
        {
            RootKey = source.RootKey;
            OriginX = source.OriginX;
            OriginY = source.OriginY;
            OriginZ = source.OriginZ;
            ChildMask = new ulong[VdbCoords.InternalBitWords];
            ValueMask = new ulong[VdbCoords.InternalBitWords];
            Children = new VdbLeafNode<T>?[VdbCoords.InternalSize];
            Values = new T[VdbCoords.InternalSize];
            Array.Copy(source.ChildMask, ChildMask, VdbCoords.InternalBitWords);
            Array.Copy(source.ValueMask, ValueMask, VdbCoords.InternalBitWords);
            Array.Copy(source.Values, Values, VdbCoords.InternalSize);
            ChildCount = source.ChildCount;
            ActiveTileCount = source.ActiveTileCount;
            for (int w = 0; w < VdbCoords.InternalBitWords; ++w) {
                ulong bits = ChildMask[w];
                while (bits != 0) {
                    int b = VdbBitOps.TrailingZeroCount(bits);
                    bits &= bits - 1;
                    int slot = (w << 6) | b;
                    VdbLeafNode<T>? child = source.Children[slot];
                    if (child != null)
                        Children[slot] = new VdbLeafNode<T>(child);
                }
            }
        }

        internal bool HasChild(int slot)
        {
            return (ChildMask[slot >> 6] & (1UL << (slot & 63))) != 0;
        }

        internal bool IsTileOn(int slot)
        {
            return (ValueMask[slot >> 6] & (1UL << (slot & 63))) != 0;
        }

        internal void SetTileSlot(int slot, T value, bool active, out VdbLeafNode<T>? removedLeaf, out bool wasTileOn)
        {
            int word = slot >> 6;
            ulong bit = 1UL << (slot & 63);
            removedLeaf = null;
            wasTileOn = (ValueMask[word] & bit) != 0;
            if ((ChildMask[word] & bit) != 0) {
                removedLeaf = Children[slot];
                Children[slot] = null;
                ChildMask[word] &= ~bit;
                ChildCount--;
            }
            Values[slot] = value;
            if (active) {
                if (!wasTileOn) {
                    ValueMask[word] |= bit;
                    ActiveTileCount++;
                }
            } else {
                if (wasTileOn) {
                    ValueMask[word] &= ~bit;
                    ActiveTileCount--;
                }
            }
        }

        internal void SetChildSlot(int slot, VdbLeafNode<T> leaf)
        {
            int word = slot >> 6;
            ulong bit = 1UL << (slot & 63);
            if ((ValueMask[word] & bit) != 0) {
                ValueMask[word] &= ~bit;
                ActiveTileCount--;
            }
            if ((ChildMask[word] & bit) == 0) {
                ChildMask[word] |= bit;
                ChildCount++;
            }
            Children[slot] = leaf;
        }

        internal bool IsUniformTiles(out T uniformValue, out bool uniformActive, Func<T, T, bool> equals)
        {
            if (ChildCount != 0) {
                uniformValue = default!;
                uniformActive = false;
                return false;
            }
            bool allOn = ActiveTileCount == VdbCoords.InternalSize;
            bool allOff = ActiveTileCount == 0;
            if (!allOn && !allOff) {
                uniformValue = default!;
                uniformActive = false;
                return false;
            }
            T first = Values[0];
            for (int i = 1; i < VdbCoords.InternalSize; ++i) {
                if (!equals(first, Values[i])) {
                    uniformValue = default!;
                    uniformActive = false;
                    return false;
                }
            }
            uniformValue = first;
            uniformActive = allOn;
            return true;
        }
    }

    /// <summary>Root map entry representing either a <c>128³</c> constant tile or an <see cref="VdbInternalNode{T}"/>.</summary>
    internal sealed class VdbRootEntry<T>
    {
        public VdbInternalNode<T>? Child;
        public T TileValue;
        public bool IsTileActive;

        public VdbRootEntry(T tileValue, bool isTileActive)
        {
            Child = null;
            TileValue = tileValue;
            IsTileActive = isTileActive;
        }

        public VdbRootEntry(VdbInternalNode<T> child)
        {
            Child = child;
            TileValue = default!;
            IsTileActive = false;
        }

        public VdbRootEntry<T> Clone()
        {
            if (Child != null)
                return new VdbRootEntry<T>(new VdbInternalNode<T>(Child));
            return new VdbRootEntry<T>(TileValue, IsTileActive);
        }
    }

    /// <summary>
    /// Clean-room 3-level sparse hierarchical voxel grid (<c>Root 128³ -&gt; Internal 16³ -&gt; Leaf 8³</c>)
    /// modeled on Museth (2013, VDB) and Museth (2021, NanoVDB).
    /// Supports negative signed 32-bit coordinates, double-precision UTM-safe origins, constant interior/exterior
    /// tiles, memory capping via <see cref="MaxActiveLeaves"/>, pruning, cloning, and canonical <c>(Z, Y, X)</c> enumeration.
    /// </summary>
    public sealed class SparseVoxelGrid<T>
    {
        /// <summary>Default maximum number of allocated leaf nodes (~560 MiB for <c>float</c>, ~1.1 GiB for <c>double</c>).</summary>
        public const int DefaultMaxActiveLeaves = 262_144;

        private readonly Dictionary<VdbBlockKey, VdbRootEntry<T>> rootBlocks;
        private int leafCount;
        private int internalNodeCount;
        private long activeLeafVoxelCount;
        private long activeTileVoxelCount;
        private int maxActiveLeaves;

        /// <summary>
        /// Monotonic topology generation incremented whenever nodes are replaced, split, pruned, or cleared,
        /// allowing <see cref="SparseGridAccessor{T}"/> caches to invalidate deterministically.
        /// </summary>
        internal int TopologyVersion;

        /// <summary>World-space position of voxel index <c>(0, 0, 0)</c> stored in double precision (UTM-safe).</summary>
        public Vector3d Origin { get; }

        /// <summary>Uniform edge length of one voxel in world units (finite, strictly positive).</summary>
        public double VoxelSize { get; }

        /// <summary>Implicit value returned for unallocated background space.</summary>
        public T BackgroundValue { get; }

        private int halfWidthVoxels;

        /// <summary>Narrow-band half-width in voxels (0 for general non-SDF grids, &gt;= 1 for SDF grids).</summary>
        public int HalfWidthVoxels
        {
            get => halfWidthVoxels;
            set {
                if (value < 0)
                    throw new ArgumentOutOfRangeException(nameof(value), "HalfWidthVoxels must be non-negative.");
                halfWidthVoxels = value;
            }
        }

        /// <summary>Maximum number of allocated <c>8³</c> leaf nodes permitted before throwing <see cref="InvalidOperationException"/>.</summary>
        public int MaxActiveLeaves
        {
            get => maxActiveLeaves;
            set {
                if (value < 0)
                    throw new ArgumentOutOfRangeException(nameof(value), "MaxActiveLeaves must be non-negative.");
                maxActiveLeaves = value;
            }
        }

        /// <summary>Number of allocated <c>8³</c> leaf nodes.</summary>
        public int LeafCount => leafCount;

        /// <summary>Number of allocated <c>16³</c> internal nodes.</summary>
        public int InternalNodeCount => internalNodeCount;

        /// <summary>Number of entries in the root super-block dictionary (internal nodes plus constant root tiles).</summary>
        public int RootEntryCount => rootBlocks.Count;

        /// <summary>Total active voxel count across active leaves and active constant tiles.</summary>
        public long ActiveVoxelCount => activeLeafVoxelCount + activeTileVoxelCount;

        /// <summary>Active voxel count strictly within allocated <c>8³</c> leaf nodes.</summary>
        public long ActiveLeafVoxelCount => activeLeafVoxelCount;

        /// <summary>Approximate heap memory footprint of nodes, arrays, and masks in bytes.</summary>
        public long EstimatedMemoryBytes
        {
            get {
                int valBytes = EstimateValueSizeBytes();
                long leafBytes = (long)VdbCoords.LeafSize * valBytes + VdbCoords.LeafBitWords * 8L + 96L;
                long internalBytes = (long)VdbCoords.InternalSize * (valBytes + 8L) + VdbCoords.InternalBitWords * 16L + 128L;
                long rootBytes = (long)rootBlocks.Count * 64L;
                return leafCount * leafBytes + internalNodeCount * internalBytes + rootBytes;
            }
        }

        /// <summary>Create an empty sparse voxel grid.</summary>
        public SparseVoxelGrid(
            Vector3d origin,
            double voxelSize,
            T backgroundValue,
            int halfWidthVoxels = 0,
            int maxActiveLeaves = DefaultMaxActiveLeaves)
        {
            if (!origin.IsFinite)
                throw new ArgumentException("Origin must be finite.", nameof(origin));
            if (!(voxelSize > 0.0) || !MathUtil.IsFinite(voxelSize))
                throw new ArgumentOutOfRangeException(nameof(voxelSize), "VoxelSize must be finite and strictly positive.");
            if (halfWidthVoxels < 0)
                throw new ArgumentOutOfRangeException(nameof(halfWidthVoxels), "HalfWidthVoxels must be non-negative.");
            if (maxActiveLeaves < 0)
                throw new ArgumentOutOfRangeException(nameof(maxActiveLeaves), "MaxActiveLeaves must be non-negative.");

            Origin = origin;
            VoxelSize = voxelSize;
            BackgroundValue = backgroundValue;
            HalfWidthVoxels = halfWidthVoxels;
            this.maxActiveLeaves = maxActiveLeaves;
            rootBlocks = new Dictionary<VdbBlockKey, VdbRootEntry<T>>();
        }

        private SparseVoxelGrid(SparseVoxelGrid<T> source)
        {
            Origin = source.Origin;
            VoxelSize = source.VoxelSize;
            BackgroundValue = source.BackgroundValue;
            HalfWidthVoxels = source.HalfWidthVoxels;
            maxActiveLeaves = source.maxActiveLeaves;
            leafCount = source.leafCount;
            internalNodeCount = source.internalNodeCount;
            activeLeafVoxelCount = source.activeLeafVoxelCount;
            activeTileVoxelCount = source.activeTileVoxelCount;
            rootBlocks = new Dictionary<VdbBlockKey, VdbRootEntry<T>>(source.rootBlocks.Count);
            foreach (KeyValuePair<VdbBlockKey, VdbRootEntry<T>> kv in source.rootBlocks)
                rootBlocks[kv.Key] = kv.Value.Clone();
        }

        /// <summary>Create a deep copy preserving topology, tiles, values, active masks, and configuration.</summary>
        public SparseVoxelGrid<T> Clone() => new SparseVoxelGrid<T>(this);

        /// <summary>Create a fresh accessor with a 3-level node cache bound to this grid.</summary>
        public SparseGridAccessor<T> CreateAccessor() => new SparseGridAccessor<T>(this);

        /// <summary>Remove all nodes and tiles, resetting counters to zero.</summary>
        public void Clear()
        {
            rootBlocks.Clear();
            leafCount = 0;
            internalNodeCount = 0;
            activeLeafVoxelCount = 0;
            activeTileVoxelCount = 0;
            TopologyVersion++;
        }

        /// <summary>World-space position of integer voxel coordinate <c>(i, j, k)</c>.</summary>
        public Vector3d IndexToWorld(int i, int j, int k)
        {
            return new Vector3d(
                Origin.x + i * VoxelSize,
                Origin.y + j * VoxelSize,
                Origin.z + k * VoxelSize);
        }

        /// <summary>World-space position of integer voxel coordinate <paramref name="ijk"/>.</summary>
        public Vector3d IndexToWorld(Vector3i ijk) => IndexToWorld(ijk.x, ijk.y, ijk.z);

        /// <summary>World-space position of continuous index-space coordinate <paramref name="ijk"/>.</summary>
        public Vector3d IndexToWorld(Vector3d ijk)
        {
            return new Vector3d(
                Origin.x + ijk.x * VoxelSize,
                Origin.y + ijk.y * VoxelSize,
                Origin.z + ijk.z * VoxelSize);
        }

        /// <summary>Continuous index-space coordinate corresponding to world-space point <paramref name="worldPos"/>.</summary>
        public Vector3d WorldToIndex(Vector3d worldPos)
        {
            return new Vector3d(
                (worldPos.x - Origin.x) / VoxelSize,
                (worldPos.y - Origin.y) / VoxelSize,
                (worldPos.z - Origin.z) / VoxelSize);
        }

        /// <summary>Floored integer voxel coordinate corresponding to world-space point <paramref name="worldPos"/>.</summary>
        public Vector3i WorldToIndexFloor(Vector3d worldPos)
        {
            if (!worldPos.IsFinite)
                throw new ArgumentException("World position must be finite.", nameof(worldPos));
            Vector3d idx = WorldToIndex(worldPos);
            if (!VdbBitOps.TryFloorToInt64(idx.x, out long ix) ||
                !VdbBitOps.TryFloorToInt64(idx.y, out long iy) ||
                !VdbBitOps.TryFloorToInt64(idx.z, out long iz) ||
                ix < int.MinValue || ix > int.MaxValue ||
                iy < int.MinValue || iy > int.MaxValue ||
                iz < int.MinValue || iz > int.MaxValue) {
                throw new ArgumentOutOfRangeException(nameof(worldPos), "World position maps outside signed 32-bit voxel coordinates.");
            }
            return new Vector3i((int)ix, (int)iy, (int)iz);
        }

        /// <summary>Read value at voxel <c>(x, y, z)</c>.</summary>
        public T GetValue(int x, int y, int z)
        {
            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry))
                return BackgroundValue;
            VdbInternalNode<T>? internalNode = entry.Child;
            if (internalNode == null)
                return entry.TileValue;
            int iSlot = VdbCoords.ToInternalSlot(x, y, z);
            if (!internalNode.HasChild(iSlot))
                return internalNode.Values[iSlot];
            return internalNode.Children[iSlot]!.Values[VdbCoords.ToLeafSlot(x, y, z)];
        }

        /// <summary>Read value at voxel <paramref name="coord"/>.</summary>
        public T GetValue(Vector3i coord) => GetValue(coord.x, coord.y, coord.z);

        /// <summary>Return whether voxel <c>(x, y, z)</c> is active.</summary>
        public bool IsValueOn(int x, int y, int z)
        {
            VdbBlockKey rootKey = VdbCoords.ToRootKey(x, y, z);
            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry))
                return false;
            VdbInternalNode<T>? internalNode = entry.Child;
            if (internalNode == null)
                return entry.IsTileActive;
            int iSlot = VdbCoords.ToInternalSlot(x, y, z);
            if (!internalNode.HasChild(iSlot))
                return internalNode.IsTileOn(iSlot);
            return internalNode.Children[iSlot]!.IsValueOnBySlot(VdbCoords.ToLeafSlot(x, y, z));
        }

        /// <summary>Return whether voxel <paramref name="coord"/> is active.</summary>
        public bool IsValueOn(Vector3i coord) => IsValueOn(coord.x, coord.y, coord.z);

        /// <summary>Set voxel <c>(x, y, z)</c> active with <paramref name="value"/>, splitting constant tiles as needed.</summary>
        public void SetValueOn(int x, int y, int z, T value)
        {
            VdbCoords.Decompose(x, y, z, out VdbBlockKey rootKey, out int iSlot, out int lSlot);
            VdbLeafNode<T> leaf = EnsureLeafForWrite(rootKey, iSlot, x, y, z);
            if (leaf.SetValueOnBySlot(lSlot, value))
                activeLeafVoxelCount++;
        }

        /// <summary>Set voxel <paramref name="coord"/> active with <paramref name="value"/>.</summary>
        public void SetValueOn(Vector3i coord, T value) => SetValueOn(coord.x, coord.y, coord.z, value);

        /// <summary>Set voxel <c>(x, y, z)</c> inactive with <paramref name="value"/>.</summary>
        public void SetValueOff(int x, int y, int z, T value)
        {
            VdbCoords.Decompose(x, y, z, out VdbBlockKey rootKey, out int iSlot, out int lSlot);
            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry)) {
                if (EqualityComparer<T>.Default.Equals(value, BackgroundValue))
                    return;
                CheckLeafCapacity();
                entry = AllocateInternalNodeFromTile(rootKey, BackgroundValue, false);
            }
            if (entry.Child == null) {
                if (!entry.IsTileActive && EqualityComparer<T>.Default.Equals(value, entry.TileValue))
                    return;
                CheckLeafCapacity();
                entry = SplitRootTileToInternal(rootKey, entry);
            }

            VdbInternalNode<T> internalNode = entry.Child!;
            if (!internalNode.HasChild(iSlot)) {
                bool tileOn = internalNode.IsTileOn(iSlot);
                if (!tileOn && EqualityComparer<T>.Default.Equals(value, internalNode.Values[iSlot]))
                    return;
                VdbLeafNode<T> leaf = SplitInternalTileToLeaf(internalNode, iSlot, x, y, z);
                if (leaf.SetValueOffBySlot(lSlot, value))
                    activeLeafVoxelCount--;
                return;
            }

            if (internalNode.Children[iSlot]!.SetValueOffBySlot(lSlot, value))
                activeLeafVoxelCount--;
        }

        internal void SetValueOnCached(VdbLeafNode<T> leaf, int lSlot, T value)
        {
            if (leaf.SetValueOnBySlot(lSlot, value))
                activeLeafVoxelCount++;
        }

        /// <summary>Set voxel <c>(x, y, z)</c> inactive and assign <see cref="BackgroundValue"/>.</summary>
        public void SetValueOff(int x, int y, int z) => SetValueOff(x, y, z, BackgroundValue);

        /// <summary>Set voxel <paramref name="coord"/> inactive with <paramref name="value"/>.</summary>
        public void SetValueOff(Vector3i coord, T value) => SetValueOff(coord.x, coord.y, coord.z, value);

        /// <summary>
        /// Assign a constant <c>128³</c> root super-block tile at root coordinate <c>(bx, by, bz)</c>.
        /// Replaces any existing internal node and leaves beneath that block.
        /// </summary>
        public void SetTile(int bx, int by, int bz, T value, bool isActive)
        {
            VdbBlockKey rootKey = new VdbBlockKey(bx, by, bz);
            VdbCoords.RootKeyToOrigin(rootKey, out _, out _, out _);

            if (rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? existing))
                ReleaseRootEntryStats(existing);

            if (!isActive && EqualityComparer<T>.Default.Equals(value, BackgroundValue)) {
                rootBlocks.Remove(rootKey);
            } else {
                rootBlocks[rootKey] = new VdbRootEntry<T>(value, isActive);
                if (isActive)
                    activeTileVoxelCount += VdbCoords.RootVoxelCount;
            }
            TopologyVersion++;
        }

        /// <summary>
        /// Assign a constant <c>8³</c> tile at leaf-grid coordinate <c>(lx, ly, lz)</c>,
        /// replacing any existing leaf node at that slot.
        /// </summary>
        public void SetLeafTile(int lx, int ly, int lz, T value, bool isActive)
        {
            VdbBlockKey leafKey = new VdbBlockKey(lx, ly, lz);
            VdbCoords.LeafKeyToOrigin(leafKey, out int ox, out int oy, out int oz);
            VdbBlockKey rootKey = VdbCoords.ToRootKey(ox, oy, oz);
            int iSlot = VdbCoords.ToInternalSlot(ox, oy, oz);

            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry)) {
                if (!isActive && EqualityComparer<T>.Default.Equals(value, BackgroundValue))
                    return;
                entry = AllocateInternalNodeFromTile(rootKey, BackgroundValue, false);
            } else if (entry.Child == null) {
                if (entry.IsTileActive == isActive && EqualityComparer<T>.Default.Equals(value, entry.TileValue))
                    return;
                entry = SplitRootTileToInternal(rootKey, entry);
            }

            VdbInternalNode<T> internalNode = entry.Child!;
            internalNode.SetTileSlot(iSlot, value, isActive, out VdbLeafNode<T>? removedLeaf, out bool wasTileOn);
            if (removedLeaf != null) {
                leafCount--;
                activeLeafVoxelCount -= removedLeaf.ActiveCount;
            } else if (wasTileOn) {
                activeTileVoxelCount -= VdbCoords.LeafSize;
            }
            if (isActive)
                activeTileVoxelCount += VdbCoords.LeafSize;
            TopologyVersion++;
        }

        /// <summary>
        /// Collapse uniform leaves into <c>8³</c> internal tiles, uniform internal nodes into <c>128³</c> root tiles,
        /// and inactive background root tiles out of the root dictionary.
        /// </summary>
        public void Prune()
        {
            EqualityComparer<T> cmp = EqualityComparer<T>.Default;
            Prune((a, b) => cmp.Equals(a, b));
        }

        /// <summary>Collapse uniform leaves and internal nodes using a custom equality predicate.</summary>
        public void Prune(Func<T, T, bool> areEqual)
        {
            if (areEqual == null) throw new ArgumentNullException(nameof(areEqual));

            List<VdbBlockKey> keys = GetSortedRootKeys();
            bool changed = false;

            for (int r = 0; r < keys.Count; ++r) {
                VdbBlockKey rk = keys[r];
                VdbRootEntry<T> entry = rootBlocks[rk];
                VdbInternalNode<T>? internalNode = entry.Child;

                if (internalNode != null) {
                    for (int w = 0; w < VdbCoords.InternalBitWords; ++w) {
                        ulong bits = internalNode.ChildMask[w];
                        while (bits != 0) {
                            int b = VdbBitOps.TrailingZeroCount(bits);
                            bits &= bits - 1;
                            int slot = (w << 6) | b;
                            VdbLeafNode<T> leaf = internalNode.Children[slot]!;
                            if (leaf.IsUniform(out T uVal, out bool uActive, areEqual)) {
                                internalNode.SetTileSlot(slot, uVal, uActive, out _, out _);
                                leafCount--;
                                activeLeafVoxelCount -= leaf.ActiveCount;
                                if (uActive)
                                    activeTileVoxelCount += VdbCoords.LeafSize;
                                changed = true;
                            }
                        }
                    }

                    if (internalNode.IsUniformTiles(out T iVal, out bool iActive, areEqual)) {
                        activeTileVoxelCount -= (long)internalNode.ActiveTileCount * VdbCoords.LeafSize;
                        internalNodeCount--;
                        if (!iActive && areEqual(iVal, BackgroundValue)) {
                            rootBlocks.Remove(rk);
                        } else {
                            entry.Child = null;
                            entry.TileValue = iVal;
                            entry.IsTileActive = iActive;
                            if (iActive)
                                activeTileVoxelCount += VdbCoords.RootVoxelCount;
                        }
                        changed = true;
                    }
                } else {
                    if (!entry.IsTileActive && areEqual(entry.TileValue, BackgroundValue)) {
                        rootBlocks.Remove(rk);
                        changed = true;
                    }
                }
            }

            if (changed)
                TopologyVersion++;
        }

        /// <summary>Return all root super-block keys sorted canonically by <c>(Z, Y, X)</c>.</summary>
        public List<VdbBlockKey> GetSortedRootKeys()
        {
            var keys = new List<VdbBlockKey>(rootBlocks.Count);
            foreach (VdbBlockKey k in rootBlocks.Keys)
                keys.Add(k);
            keys.Sort();
            return keys;
        }

        /// <summary>Return all allocated leaf nodes sorted canonically by <c>(Z, Y, X)</c>.</summary>
        public List<VdbLeafNode<T>> GetSortedLeaves()
        {
            var leaves = new List<VdbLeafNode<T>>(leafCount);
            List<VdbBlockKey> rootKeys = GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                VdbInternalNode<T>? node = rootBlocks[rootKeys[r]].Child;
                if (node == null) continue;
                for (int w = 0; w < VdbCoords.InternalBitWords; ++w) {
                    ulong bits = node.ChildMask[w];
                    while (bits != 0) {
                        int b = VdbBitOps.TrailingZeroCount(bits);
                        bits &= bits - 1;
                        int slot = (w << 6) | b;
                        leaves.Add(node.Children[slot]!);
                    }
                }
            }
            return leaves;
        }

        /// <summary>Look up a leaf node by its leaf-grid coordinate key without allocating.</summary>
        public VdbLeafNode<T>? TryGetLeaf(VdbBlockKey leafKey)
        {
            long lx = (long)leafKey.X << VdbCoords.LeafLog2;
            long ly = (long)leafKey.Y << VdbCoords.LeafLog2;
            long lz = (long)leafKey.Z << VdbCoords.LeafLog2;
            if (lx < int.MinValue || lx > int.MaxValue ||
                ly < int.MinValue || ly > int.MaxValue ||
                lz < int.MinValue || lz > int.MaxValue) {
                return null;
            }
            int ox = (int)lx, oy = (int)ly, oz = (int)lz;
            VdbBlockKey rootKey = VdbCoords.ToRootKey(ox, oy, oz);
            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry) || entry.Child == null)
                return null;
            int iSlot = VdbCoords.ToInternalSlot(ox, oy, oz);
            if (!entry.Child.HasChild(iSlot))
                return null;
            return entry.Child.Children[iSlot];
        }

        /// <summary>Enumerate active voxels inside allocated leaf nodes in canonical <c>(Z, Y, X)</c> order.</summary>
        public IEnumerable<KeyValuePair<Vector3i, T>> EnumerateActiveLeafVoxels()
        {
            List<VdbLeafNode<T>> leaves = GetSortedLeaves();
            for (int i = 0; i < leaves.Count; ++i) {
                VdbLeafNode<T> leaf = leaves[i];
                for (int w = 0; w < VdbCoords.LeafBitWords; ++w) {
                    ulong bits = leaf.ActiveMask[w];
                    while (bits != 0) {
                        int b = VdbBitOps.TrailingZeroCount(bits);
                        bits &= bits - 1;
                        int slot = (w << 6) | b;
                        int lx = slot & VdbCoords.LeafMask;
                        int ly = (slot >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int lz = slot >> (VdbCoords.LeafLog2 * 2);
                        yield return new KeyValuePair<Vector3i, T>(
                            new Vector3i(leaf.OriginX + lx, leaf.OriginY + ly, leaf.OriginZ + lz),
                            leaf.Values[slot]);
                    }
                }
            }
        }

        /// <summary>Compute the inclusive bounding box of all active voxels (leaves and active tiles).</summary>
        public AxisAlignedBox3i ActiveBoundsInclusive
        {
            get {
                AxisAlignedBox3i box = AxisAlignedBox3i.Empty;
                List<VdbBlockKey> rootKeys = GetSortedRootKeys();
                for (int r = 0; r < rootKeys.Count; ++r) {
                    VdbBlockKey rk = rootKeys[r];
                    VdbRootEntry<T> entry = rootBlocks[rk];
                    if (entry.Child == null) {
                        if (entry.IsTileActive) {
                            VdbCoords.RootKeyToOrigin(rk, out int rx, out int ry, out int rz);
                            box.Contain(new Vector3i(rx, ry, rz));
                            box.Contain(new Vector3i(rx + VdbCoords.RootDim - 1, ry + VdbCoords.RootDim - 1, rz + VdbCoords.RootDim - 1));
                        }
                        continue;
                    }
                    VdbInternalNode<T> node = entry.Child;
                    for (int w = 0; w < VdbCoords.InternalBitWords; ++w) {
                        ulong vbits = node.ValueMask[w];
                        while (vbits != 0) {
                            int b = VdbBitOps.TrailingZeroCount(vbits);
                            vbits &= vbits - 1;
                            int slot = (w << 6) | b;
                            int ix = slot & VdbCoords.InternalMask;
                            int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                            int iz = slot >> (VdbCoords.InternalLog2 * 2);
                            int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                            int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                            int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);
                            box.Contain(new Vector3i(ox, oy, oz));
                            box.Contain(new Vector3i(ox + VdbCoords.LeafDim - 1, oy + VdbCoords.LeafDim - 1, oz + VdbCoords.LeafDim - 1));
                        }
                        ulong cbits = node.ChildMask[w];
                        while (cbits != 0) {
                            int b = VdbBitOps.TrailingZeroCount(cbits);
                            cbits &= cbits - 1;
                            int slot = (w << 6) | b;
                            VdbLeafNode<T> leaf = node.Children[slot]!;
                            if (leaf.ActiveCount == 0) continue;
                            for (int lw = 0; lw < VdbCoords.LeafBitWords; ++lw) {
                                ulong lbits = leaf.ActiveMask[lw];
                                while (lbits != 0) {
                                    int lb = VdbBitOps.TrailingZeroCount(lbits);
                                    lbits &= lbits - 1;
                                    int lslot = (lw << 6) | lb;
                                    int lx = lslot & VdbCoords.LeafMask;
                                    int ly = (lslot >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                                    int lz = lslot >> (VdbCoords.LeafLog2 * 2);
                                    box.Contain(new Vector3i(leaf.OriginX + lx, leaf.OriginY + ly, leaf.OriginZ + lz));
                                }
                            }
                        }
                    }
                }
                return box;
            }
        }

        internal VdbRootEntry<T>? TryGetRootEntry(VdbBlockKey rootKey)
        {
            return rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry) ? entry : null;
        }

        internal bool TryGetRootTile(VdbBlockKey rootKey, out T tileValue, out bool isActive)
        {
            if (rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry)) {
                if (entry.Child == null) {
                    tileValue = entry.TileValue;
                    isActive = entry.IsTileActive;
                    return true;
                }
                tileValue = default!;
                isActive = false;
                return false;
            }
            tileValue = BackgroundValue;
            isActive = false;
            return true;
        }

        internal VdbLeafNode<T> EnsureLeafForWrite(VdbBlockKey rootKey, int iSlot, int x, int y, int z)
        {
            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry)) {
                CheckLeafCapacity();
                entry = AllocateInternalNodeFromTile(rootKey, BackgroundValue, false);
                return AllocateLeafIntoInternal(entry.Child!, iSlot, x, y, z, BackgroundValue, false);
            }
            if (entry.Child == null) {
                CheckLeafCapacity();
                entry = SplitRootTileToInternal(rootKey, entry);
                return AllocateLeafIntoInternal(entry.Child!, iSlot, x, y, z, entry.Child!.Values[iSlot], entry.Child.IsTileOn(iSlot));
            }
            VdbInternalNode<T> node = entry.Child;
            if (!node.HasChild(iSlot)) {
                return SplitInternalTileToLeaf(node, iSlot, x, y, z);
            }
            return node.Children[iSlot]!;
        }

        /// <summary>
        /// Insert a pre-built leaf node directly at <c>leaf.LeafKey</c>, replacing any existing leaf or tile at that slot.
        /// </summary>
        internal void InsertLeaf(VdbLeafNode<T> leaf)
        {
            VdbBlockKey rootKey = VdbCoords.ToRootKey(leaf.OriginX, leaf.OriginY, leaf.OriginZ);
            int iSlot = VdbCoords.ToInternalSlot(leaf.OriginX, leaf.OriginY, leaf.OriginZ);

            if (!rootBlocks.TryGetValue(rootKey, out VdbRootEntry<T>? entry)) {
                CheckLeafCapacity();
                entry = AllocateInternalNodeFromTile(rootKey, BackgroundValue, false);
            } else if (entry.Child == null) {
                CheckLeafCapacity();
                entry = SplitRootTileToInternal(rootKey, entry);
            }

            VdbInternalNode<T> node = entry.Child!;
            bool replacingLeaf = node.HasChild(iSlot);
            if (!replacingLeaf)
                CheckLeafCapacity();

            if (replacingLeaf) {
                VdbLeafNode<T> old = node.Children[iSlot]!;
                activeLeafVoxelCount -= old.ActiveCount;
                node.Children[iSlot] = leaf;
                activeLeafVoxelCount += leaf.ActiveCount;
            } else {
                if (node.IsTileOn(iSlot))
                    activeTileVoxelCount -= VdbCoords.LeafSize;
                node.SetChildSlot(iSlot, leaf);
                leafCount++;
                activeLeafVoxelCount += leaf.ActiveCount;
            }
            TopologyVersion++;
        }

        private void CheckLeafCapacity()
        {
            if (leafCount >= maxActiveLeaves) {
                throw new InvalidOperationException(
                    $"SparseVoxelGrid exceeded MaxActiveLeaves ({maxActiveLeaves}).");
            }
        }

        private VdbRootEntry<T> AllocateInternalNodeFromTile(VdbBlockKey rootKey, T fillValue, bool active)
        {
            VdbCoords.RootKeyToOrigin(rootKey, out int rx, out int ry, out int rz);
            var node = new VdbInternalNode<T>(rootKey, rx, ry, rz, fillValue, active);
            var entry = new VdbRootEntry<T>(node);
            rootBlocks[rootKey] = entry;
            internalNodeCount++;
            TopologyVersion++;
            return entry;
        }

        private VdbRootEntry<T> SplitRootTileToInternal(VdbBlockKey rootKey, VdbRootEntry<T> entry)
        {
            T oldVal = entry.TileValue;
            bool oldActive = entry.IsTileActive;
            VdbCoords.RootKeyToOrigin(rootKey, out int rx, out int ry, out int rz);
            var node = new VdbInternalNode<T>(rootKey, rx, ry, rz, oldVal, oldActive);
            entry.Child = node;
            entry.TileValue = default!;
            entry.IsTileActive = false;
            internalNodeCount++;
            // Active tile voxels remain equivalent in count because node starts filled with oldActive slots.
            TopologyVersion++;
            return entry;
        }

        private VdbLeafNode<T> SplitInternalTileToLeaf(VdbInternalNode<T> node, int iSlot, int x, int y, int z)
        {
            CheckLeafCapacity();
            T oldVal = node.Values[iSlot];
            bool oldActive = node.IsTileOn(iSlot);
            return AllocateLeafIntoInternal(node, iSlot, x, y, z, oldVal, oldActive);
        }

        private VdbLeafNode<T> AllocateLeafIntoInternal(
            VdbInternalNode<T> node, int iSlot, int x, int y, int z, T fillValue, bool active)
        {
            int ox = x & ~VdbCoords.LeafMask;
            int oy = y & ~VdbCoords.LeafMask;
            int oz = z & ~VdbCoords.LeafMask;
            var leaf = new VdbLeafNode<T>(ox, oy, oz, fillValue, active);
            node.SetChildSlot(iSlot, leaf);
            leafCount++;
            if (active) {
                activeTileVoxelCount -= VdbCoords.LeafSize;
                activeLeafVoxelCount += VdbCoords.LeafSize;
            }
            TopologyVersion++;
            return leaf;
        }

        private void ReleaseRootEntryStats(VdbRootEntry<T> entry)
        {
            VdbInternalNode<T>? node = entry.Child;
            if (node == null) {
                if (entry.IsTileActive)
                    activeTileVoxelCount -= VdbCoords.RootVoxelCount;
                return;
            }
            internalNodeCount--;
            activeTileVoxelCount -= (long)node.ActiveTileCount * VdbCoords.LeafSize;
            for (int w = 0; w < VdbCoords.InternalBitWords; ++w) {
                ulong bits = node.ChildMask[w];
                while (bits != 0) {
                    int b = VdbBitOps.TrailingZeroCount(bits);
                    bits &= bits - 1;
                    int slot = (w << 6) | b;
                    VdbLeafNode<T> leaf = node.Children[slot]!;
                    leafCount--;
                    activeLeafVoxelCount -= leaf.ActiveCount;
                }
            }
        }

        private static int EstimateValueSizeBytes()
        {
            if (typeof(T) == typeof(float) || typeof(T) == typeof(int) || typeof(T) == typeof(uint))
                return 4;
            if (typeof(T) == typeof(double) || typeof(T) == typeof(long) || typeof(T) == typeof(ulong))
                return 8;
            if (typeof(T) == typeof(byte) || typeof(T) == typeof(sbyte) || typeof(T) == typeof(bool))
                return 1;
            if (typeof(T) == typeof(short) || typeof(T) == typeof(ushort))
                return 2;
            if (typeof(T).IsValueType) {
                try { return Marshal.SizeOf(typeof(T)); }
                catch { return 8; }
            }
            return 8;
        }
    }
}
