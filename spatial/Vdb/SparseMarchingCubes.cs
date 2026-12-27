#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Active-leaf-only Marching Cubes extractor for <see cref="SparseVoxelGrid{T}"/>.
    /// Processes only allocated active leaves plus unallocated negative-side boundary seam slices
    /// (<c>x=7</c>, <c>y=7</c>, <c>z=7</c>) touching an active leaf, assigned disjointly via a 7-bit seam mask.
    /// Deduplicates vertices by exact integer <c>GridEdgeKey</c> and emits triangles canonically in <c>(Z, Y, X)</c> order,
    /// producing bit-identical meshes for <c>AllowParallel = true</c> and <c>AllowParallel = false</c>.
    /// </summary>
    public sealed class SparseMarchingCubes
    {
        private const byte ActiveLeafFlag = 0x80;

        /// <summary>Iso-surface threshold; values strictly below this are inside (default 0.0 for SDFs).</summary>
        public double IsoValue { get; set; } = 0.0;

        /// <summary>
        /// Edge-crossing clamp margin as a fraction of voxel spacing (<c>[0, 0.45]</c>, default <c>2e-3</c>).
        /// Keeps crossings off exact grid corners so triangles stay above <c>MeshRobustRepair.NotCleanReason</c>&apos;s
        /// degenerate area floor (<c>1e-12 * diag²</c>) even on exact-on-node boxes up to <c>512³</c>.
        /// Set to <c>0.0</c> for unclamped linear interpolation.
        /// </summary>
        public double CornerClamp { get; set; } = 2e-3;

        /// <summary>Enable deterministic parallel per-leaf extraction (bit-identical to serial).</summary>
        public bool AllowParallel { get; set; } = true;

        /// <summary>Optional cancellation token polled per work block.</summary>
        public CancellationToken CancellationToken { get; set; }

        /// <summary>Test hook invoked per work block to test mid-run cancellation deterministically.</summary>
        internal Action? OnBlockForTest;

        /// <summary>Convenience static extraction for a <c>double</c> grid.</summary>
        public static DMesh3 ExtractMesh(
            SparseVoxelGrid<double> grid,
            double isoValue = 0.0,
            double cornerClamp = 2e-3,
            bool allowParallel = true,
            CancellationToken cancellationToken = default)
        {
            return new SparseMarchingCubes {
                IsoValue = isoValue,
                CornerClamp = cornerClamp,
                AllowParallel = allowParallel,
                CancellationToken = cancellationToken
            }.Extract(grid);
        }

        /// <summary>Convenience static extraction for a <c>float</c> grid.</summary>
        public static DMesh3 ExtractMesh(
            SparseVoxelGrid<float> grid,
            double isoValue = 0.0,
            double cornerClamp = 2e-3,
            bool allowParallel = true,
            CancellationToken cancellationToken = default)
        {
            return new SparseMarchingCubes {
                IsoValue = isoValue,
                CornerClamp = cornerClamp,
                AllowParallel = allowParallel,
                CancellationToken = cancellationToken
            }.Extract(grid);
        }

        /// <summary>Extract an outward-oriented triangle mesh from a <c>double</c> sparse grid.</summary>
        public DMesh3 Extract(SparseVoxelGrid<double> grid)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            return ExtractInternal(grid, static (v) => v, static (acc, x, y, z) => acc.GetValue(x, y, z));
        }

        /// <summary>Extract an outward-oriented triangle mesh from a <c>float</c> sparse grid.</summary>
        public DMesh3 Extract(SparseVoxelGrid<float> grid)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            return ExtractInternal(grid, static (v) => (double)v, static (acc, x, y, z) => (double)acc.GetValue(x, y, z));
        }

        private DMesh3 ExtractInternal<T>(
            SparseVoxelGrid<T> grid,
            Func<T, double> toDouble,
            Func<SparseGridAccessor<T>, int, int, int, double> sample)
        {
            if (!MathUtil.IsFinite(IsoValue))
                throw new ArgumentException("IsoValue must be finite.", nameof(IsoValue));
            if (!MathUtil.IsFinite(CornerClamp) || CornerClamp < 0.0 || CornerClamp > 0.45)
                throw new ArgumentOutOfRangeException(nameof(CornerClamp), "CornerClamp must be finite and in [0, 0.45].");

            var mesh = new DMesh3();
            List<VdbLeafNode<T>> activeLeaves = grid.GetSortedLeaves();
            if (activeLeaves.Count == 0)
                return mesh;

            // Collect active leaves and disjoint negative-side boundary seam slices of unallocated neighbor leaves.
            var workMap = new Dictionary<VdbBlockKey, byte>(activeLeaves.Count * 2);
            var activeLeafMap = new Dictionary<VdbBlockKey, VdbLeafNode<T>>(activeLeaves.Count);

            for (int i = 0; i < activeLeaves.Count; ++i) {
                VdbLeafNode<T> leaf = activeLeaves[i];
                activeLeafMap[leaf.LeafKey] = leaf;
                workMap[leaf.LeafKey] = ActiveLeafFlag;
            }

            const int MinLeafKey = int.MinValue >> VdbCoords.LeafLog2;
            for (int i = 0; i < activeLeaves.Count; ++i) {
                CancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey lk = activeLeaves[i].LeafKey;
                for (int dz = -1; dz <= 0; ++dz) {
                    if (dz == -1 && lk.Z == MinLeafKey) continue;
                    for (int dy = -1; dy <= 0; ++dy) {
                        if (dy == -1 && lk.Y == MinLeafKey) continue;
                        for (int dx = -1; dx <= 0; ++dx) {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            if (dx == -1 && lk.X == MinLeafKey) continue;
                            var nb = new VdbBlockKey(lk.X + dx, lk.Y + dy, lk.Z + dz);
                            if (activeLeafMap.ContainsKey(nb))
                                continue;
                            byte bit = SeamBit(dx, dy, dz);
                            if (workMap.TryGetValue(nb, out byte prev))
                                workMap[nb] = (byte)(prev | bit);
                            else
                                workMap[nb] = bit;
                        }
                    }
                }
            }

            var workKeys = new List<VdbBlockKey>(workMap.Count);
            foreach (VdbBlockKey k in workMap.Keys)
                workKeys.Add(k);
            workKeys.Sort();

            var results = new List<CellTri>?[workKeys.Count];
            double iso = IsoValue;
            double clamp = CornerClamp;
            Vector3d origin = grid.Origin;
            double voxelSize = grid.VoxelSize;
            double bg = toDouble(grid.BackgroundValue);
            Action? onBlock = OnBlockForTest;

            Action<int, WorkerScratch<T>> evalBlock = (idx, scratch) => {
                CancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey key = workKeys[idx];
                byte mask = workMap[key];
                VdbCoords.LeafKeyToOrigin(key, out int ox, out int oy, out int oz);

                List<CellTri>? tris = null;
                if ((mask & ActiveLeafFlag) != 0) {
                    VdbLeafNode<T> leaf = activeLeafMap[key];
                    PopulateLeafCornerBlock(leaf, scratch.Accessor, ox, oy, oz, bg, scratch.Block9, toDouble, sample);
                    tris = ExtractFromBlock9(ox, oy, oz, origin, voxelSize, iso, clamp, scratch.Block9, scratch.CornerVals, scratch.EdgeKeys, scratch.EdgePos);
                } else {
                    tris = ExtractSeamLeaf(ox, oy, oz, mask, origin, voxelSize, iso, clamp, bg, scratch.Accessor, sample, scratch.CornerVals, scratch.EdgeKeys, scratch.EdgePos);
                }
                results[idx] = tris;
                onBlock?.Invoke();
            };

            if (AllowParallel && workKeys.Count > 1) {
                try {
                    gParallel.ForRange(workKeys.Count, () => new WorkerScratch<T>(grid.CreateAccessor()), evalBlock);
                } catch (AggregateException ae) {
                    SparseMeshSdfBuilder.RethrowUnwrapped(ae);
                }
            } else {
                var scratch = new WorkerScratch<T>(grid.CreateAccessor());
                for (int i = 0; i < workKeys.Count; ++i)
                    evalBlock(i, scratch);
            }

            // Canonical serial assembly with exact integer edge deduplication.
            var edgeToVid = new Dictionary<GridEdgeKey, int>();
            for (int i = 0; i < results.Length; ++i) {
                CancellationToken.ThrowIfCancellationRequested();
                List<CellTri>? blockTris = results[i];
                if (blockTris == null) continue;
                for (int t = 0; t < blockTris.Count; ++t) {
                    CellTri tri = blockTris[t];
                    int v0 = GetOrAddVertex(mesh, edgeToVid, tri.E0, tri.P0);
                    int v1 = GetOrAddVertex(mesh, edgeToVid, tri.E1, tri.P1);
                    int v2 = GetOrAddVertex(mesh, edgeToVid, tri.E2, tri.P2);
                    if (v0 != v1 && v0 != v2 && v1 != v2)
                        mesh.AppendTriangle(v0, v1, v2);
                }
            }

            return mesh;
        }

        private static byte SeamBit(int dx, int dy, int dz)
        {
            if (dx == -1 && dy == 0 && dz == 0) return 1 << 0;
            if (dx == 0 && dy == -1 && dz == 0) return 1 << 1;
            if (dx == 0 && dy == 0 && dz == -1) return 1 << 2;
            if (dx == -1 && dy == -1 && dz == 0) return 1 << 3;
            if (dx == -1 && dy == 0 && dz == -1) return 1 << 4;
            if (dx == 0 && dy == -1 && dz == -1) return 1 << 5;
            return 1 << 6;
        }

        private static bool CellMatchesSeamMask(int cx, int cy, int cz, byte mask)
        {
            if ((mask & (1 << 0)) != 0 && cx == 7) return true;
            if ((mask & (1 << 1)) != 0 && cy == 7) return true;
            if ((mask & (1 << 2)) != 0 && cz == 7) return true;
            if ((mask & (1 << 3)) != 0 && cx == 7 && cy == 7) return true;
            if ((mask & (1 << 4)) != 0 && cx == 7 && cz == 7) return true;
            if ((mask & (1 << 5)) != 0 && cy == 7 && cz == 7) return true;
            if ((mask & (1 << 6)) != 0 && cx == 7 && cy == 7 && cz == 7) return true;
            return false;
        }

        private static double SampleSafe<T>(
            SparseGridAccessor<T> accessor, long x, long y, long z, double bg,
            Func<SparseGridAccessor<T>, int, int, int, double> sample)
        {
            if (x < int.MinValue || x > int.MaxValue ||
                y < int.MinValue || y > int.MaxValue ||
                z < int.MinValue || z > int.MaxValue) {
                return bg;
            }
            return sample(accessor, (int)x, (int)y, (int)z);
        }

        private static void PopulateLeafCornerBlock<T>(
            VdbLeafNode<T> leaf,
            SparseGridAccessor<T> accessor,
            int ox, int oy, int oz,
            double bg,
            double[] block9,
            Func<T, double> toDouble,
            Func<SparseGridAccessor<T>, int, int, int, double> sample)
        {
            // Fill inner 8x8x8 directly from leaf array; read +1 faces/edges/corner safely against int.MaxValue.
            for (int z = 0; z < 9; ++z) {
                int zOff = z * 81;
                for (int y = 0; y < 9; ++y) {
                    int zyOff = zOff + y * 9;
                    if (z < 8 && y < 8) {
                        int lzBase = (z << 6) | (y << 3);
                        for (int x = 0; x < 8; ++x)
                            block9[zyOff + x] = toDouble(leaf.Values[lzBase | x]);
                        block9[zyOff + 8] = SampleSafe(accessor, (long)ox + 8, (long)oy + y, (long)oz + z, bg, sample);
                    } else {
                        for (int x = 0; x < 9; ++x)
                            block9[zyOff + x] = SampleSafe(accessor, (long)ox + x, (long)oy + y, (long)oz + z, bg, sample);
                    }
                }
            }
        }

        private static List<CellTri>? ExtractFromBlock9(
            int ox, int oy, int oz,
            Vector3d origin, double voxelSize,
            double iso, double clamp,
            double[] block9,
            double[] f, GridEdgeKey[] edgeKeys, Vector3d[] edgePos)
        {
            List<CellTri>? tris = null;
            for (int cz = 0; cz < 8; ++cz) {
                if ((long)oz + cz >= int.MaxValue) continue;
                int z0 = cz * 81, z1 = z0 + 81;
                for (int cy = 0; cy < 8; ++cy) {
                    if ((long)oy + cy >= int.MaxValue) continue;
                    int y0 = cy * 9, y1 = y0 + 9;
                    for (int cx = 0; cx < 8; ++cx) {
                        if ((long)ox + cx >= int.MaxValue) continue;
                        f[0] = block9[z0 + y0 + cx];
                        f[1] = block9[z0 + y0 + cx + 1];
                        f[2] = block9[z1 + y0 + cx + 1];
                        f[3] = block9[z1 + y0 + cx];
                        f[4] = block9[z0 + y1 + cx];
                        f[5] = block9[z0 + y1 + cx + 1];
                        f[6] = block9[z1 + y1 + cx + 1];
                        f[7] = block9[z1 + y1 + cx];
                        EmitCell(ox + cx, oy + cy, oz + cz, origin, voxelSize, iso, clamp, f, edgeKeys, edgePos, ref tris);
                    }
                }
            }
            return tris;
        }

        private static List<CellTri>? ExtractSeamLeaf<T>(
            int ox, int oy, int oz,
            byte mask,
            Vector3d origin, double voxelSize,
            double iso, double clamp, double bg,
            SparseGridAccessor<T> accessor,
            Func<SparseGridAccessor<T>, int, int, int, double> sample,
            double[] f, GridEdgeKey[] edgeKeys, Vector3d[] edgePos)
        {
            List<CellTri>? tris = null;
            for (int cz = 0; cz < 8; ++cz) {
                if ((long)oz + cz >= int.MaxValue) continue;
                for (int cy = 0; cy < 8; ++cy) {
                    if ((long)oy + cy >= int.MaxValue) continue;
                    for (int cx = 0; cx < 8; ++cx) {
                        if ((long)ox + cx >= int.MaxValue) continue;
                        if (!CellMatchesSeamMask(cx, cy, cz, mask))
                            continue;
                        int x = ox + cx, y = oy + cy, z = oz + cz;
                        f[0] = SampleSafe(accessor, x, y, z, bg, sample);
                        f[1] = SampleSafe(accessor, (long)x + 1, y, z, bg, sample);
                        f[2] = SampleSafe(accessor, (long)x + 1, y, (long)z + 1, bg, sample);
                        f[3] = SampleSafe(accessor, x, y, (long)z + 1, bg, sample);
                        f[4] = SampleSafe(accessor, x, (long)y + 1, z, bg, sample);
                        f[5] = SampleSafe(accessor, (long)x + 1, (long)y + 1, z, bg, sample);
                        f[6] = SampleSafe(accessor, (long)x + 1, (long)y + 1, (long)z + 1, bg, sample);
                        f[7] = SampleSafe(accessor, x, (long)y + 1, (long)z + 1, bg, sample);
                        EmitCell(x, y, z, origin, voxelSize, iso, clamp, f, edgeKeys, edgePos, ref tris);
                    }
                }
            }
            return tris;
        }

        private static void EmitCell(
            int x, int y, int z,
            Vector3d origin, double voxelSize,
            double iso, double clamp,
            double[] f, GridEdgeKey[] edgeKeys, Vector3d[] edgePos,
            ref List<CellTri>? tris)
        {
            int cubeIndex = 0;
            for (int i = 0; i < 8; ++i) {
                double val = f[i];
                if (!MathUtil.IsFinite(val))
                    throw new ArgumentException($"Non-finite scalar value encountered at cell ({x}, {y}, {z}).");
                if (val < iso)
                    cubeIndex |= 1 << i;
            }

            int edgeMask = edgeTable[cubeIndex];
            if (edgeMask == 0)
                return;

            for (int e = 0; e < 12; ++e) {
                if ((edgeMask & (1 << e)) == 0)
                    continue;
                int lowCorner = EdgeLowCorner[e];
                int highCorner = EdgeHighCorner[e];
                int axis = EdgeAxis[e];

                int ex = x + CornerOffsets[lowCorner, 0];
                int ey = y + CornerOffsets[lowCorner, 1];
                int ez = z + CornerOffsets[lowCorner, 2];
                edgeKeys[e] = new GridEdgeKey(ex, ey, ez, (byte)axis);

                var pLow = new Vector3d(
                    origin.x + ex * voxelSize,
                    origin.y + ey * voxelSize,
                    origin.z + ez * voxelSize);
                int hx = x + CornerOffsets[highCorner, 0];
                int hy = y + CornerOffsets[highCorner, 1];
                int hz = z + CornerOffsets[highCorner, 2];
                var pHigh = new Vector3d(
                    origin.x + hx * voxelSize,
                    origin.y + hy * voxelSize,
                    origin.z + hz * voxelSize);

                edgePos[e] = InterpolateEdge(pLow, f[lowCorner], pHigh, f[highCorner], axis, iso, clamp);
            }

            if (tris == null)
                tris = new List<CellTri>(8);

            for (int t = 0; triTable[cubeIndex, t] != -1; t += 3) {
                int e0 = triTable[cubeIndex, t];
                int e1 = triTable[cubeIndex, t + 1];
                int e2 = triTable[cubeIndex, t + 2];
                tris.Add(new CellTri(edgeKeys[e0], edgePos[e0], edgeKeys[e1], edgePos[e1], edgeKeys[e2], edgePos[e2]));
            }
        }

        internal static Vector3d InterpolateEdgeForTest(
            Vector3d pA, double fA,
            Vector3d pB, double fB,
            int axis, double iso, double clamp)
        {
            return InterpolateEdge(pA, fA, pB, fB, axis, iso, clamp);
        }

        private static Vector3d InterpolateEdge(
            Vector3d pLow, double fLow,
            Vector3d pHigh, double fHigh,
            int axis, double iso, double clamp)
        {
            // Canonical endpoint ordering (fa <= fb) guarantees identical bits from all 4 incident cells.
            Vector3d pa = pLow, pb = pHigh;
            double fa = fLow, fb = fHigh;
            if (fHigh < fLow) {
                pa = pHigh; pb = pLow;
                fa = fHigh; fb = fLow;
            }

            double t;
            double gap = fb - fa;
            if (gap > 0.0 && MathUtil.IsFinite(gap)) {
                t = (iso - fa) / gap;
            } else if (fb > fa) {
                // Scale both values by 0.5 when fb - fa overflows to +Infinity (e.g. -1e308 to +1e308).
                double sfa = 0.5 * fa, sfb = 0.5 * fb, siso = 0.5 * iso;
                double sgap = sfb - sfa;
                t = (sgap > 0.0 && MathUtil.IsFinite(sgap)) ? (siso - sfa) / sgap : 0.5;
            } else {
                t = 0.5;
            }
            if (!MathUtil.IsFinite(t))
                t = 0.5;
            if (clamp > 0.0)
                t = VdbBitOps.Clamp(t, clamp, 1.0 - clamp);
            else
                t = VdbBitOps.Clamp(t, 0.0, 1.0);

            Vector3d p = pLow;
            double coord = pa[axis] + t * (pb[axis] - pa[axis]);
            // Keep crossing strictly inside the open edge even at UTM coordinates.
            double lo = Math.Min(pLow[axis], pHigh[axis]);
            double hi = Math.Max(pLow[axis], pHigh[axis]);
            if (coord <= lo) coord = VdbBitOps.NextUp(lo);
            if (coord >= hi) coord = VdbBitOps.NextDown(hi);
            if (coord > lo && coord < hi)
                p[axis] = coord;
            else
                p[axis] = (lo + hi) * 0.5;
            return p;
        }

        private static int GetOrAddVertex(DMesh3 mesh, Dictionary<GridEdgeKey, int> edgeToVid, GridEdgeKey key, Vector3d pos)
        {
            if (edgeToVid.TryGetValue(key, out int vid))
                return vid;
            vid = mesh.AppendVertex(pos);
            edgeToVid[key] = vid;
            return vid;
        }

        private readonly struct GridEdgeKey : IEquatable<GridEdgeKey>
        {
            public readonly int X;
            public readonly int Y;
            public readonly int Z;
            public readonly byte Axis;

            public GridEdgeKey(int x, int y, int z, byte axis)
            {
                X = x; Y = y; Z = z; Axis = axis;
            }

            public bool Equals(GridEdgeKey other)
            {
                return X == other.X && Y == other.Y && Z == other.Z && Axis == other.Axis;
            }

            public override bool Equals(object? obj) => obj is GridEdgeKey other && Equals(other);

            public override int GetHashCode()
            {
                unchecked {
                    uint h = (uint)X * 0x9E3779B1u;
                    h ^= (uint)Y * 0x85EBCA77u;
                    h = (h << 13) | (h >> 19);
                    h *= 0xC2B2AE3Du;
                    h ^= (uint)Z * 0x27D4EB2Fu;
                    h ^= (uint)Axis * 0x165667B1u;
                    h ^= h >> 16;
                    h *= 0x85EBCA6Bu;
                    h ^= h >> 13;
                    return (int)h;
                }
            }
        }

        private readonly struct CellTri
        {
            public readonly GridEdgeKey E0, E1, E2;
            public readonly Vector3d P0, P1, P2;

            public CellTri(GridEdgeKey e0, Vector3d p0, GridEdgeKey e1, Vector3d p1, GridEdgeKey e2, Vector3d p2)
            {
                E0 = e0; P0 = p0;
                E1 = e1; P1 = p1;
                E2 = e2; P2 = p2;
            }
        }

        private sealed class WorkerScratch<T>
        {
            public readonly SparseGridAccessor<T> Accessor;
            public readonly double[] Block9 = new double[9 * 9 * 9];
            public readonly double[] CornerVals = new double[8];
            public readonly GridEdgeKey[] EdgeKeys = new GridEdgeKey[12];
            public readonly Vector3d[] EdgePos = new Vector3d[12];

            public WorkerScratch(SparseGridAccessor<T> accessor) { Accessor = accessor; }
        }

        private static readonly int[,] CornerOffsets = {
            {0,0,0}, {1,0,0}, {1,0,1}, {0,0,1}, {0,1,0}, {1,1,0}, {1,1,1}, {0,1,1}
        };

        private static readonly int[] EdgeLowCorner  = { 0, 1, 3, 0, 4, 5, 7, 4, 0, 1, 2, 3 };
        private static readonly int[] EdgeHighCorner = { 1, 2, 2, 3, 5, 6, 6, 7, 4, 5, 6, 7 };
        private static readonly int[] EdgeAxis       = { 0, 2, 0, 2, 0, 2, 0, 2, 1, 1, 1, 1 };

        static readonly int[] edgeTable = new int[256] {
        0x0  , 0x109, 0x203, 0x30a, 0x406, 0x50f, 0x605, 0x70c,
        0x80c, 0x905, 0xa0f, 0xb06, 0xc0a, 0xd03, 0xe09, 0xf00,
        0x190, 0x99 , 0x393, 0x29a, 0x596, 0x49f, 0x795, 0x69c,
        0x99c, 0x895, 0xb9f, 0xa96, 0xd9a, 0xc93, 0xf99, 0xe90,
        0x230, 0x339, 0x33 , 0x13a, 0x636, 0x73f, 0x435, 0x53c,
        0xa3c, 0xb35, 0x83f, 0x936, 0xe3a, 0xf33, 0xc39, 0xd30,
        0x3a0, 0x2a9, 0x1a3, 0xaa , 0x7a6, 0x6af, 0x5a5, 0x4ac,
        0xbac, 0xaa5, 0x9af, 0x8a6, 0xfaa, 0xea3, 0xda9, 0xca0,
        0x460, 0x569, 0x663, 0x76a, 0x66 , 0x16f, 0x265, 0x36c,
        0xc6c, 0xd65, 0xe6f, 0xf66, 0x86a, 0x963, 0xa69, 0xb60,
        0x5f0, 0x4f9, 0x7f3, 0x6fa, 0x1f6, 0xff , 0x3f5, 0x2fc,
        0xdfc, 0xcf5, 0xfff, 0xef6, 0x9fa, 0x8f3, 0xbf9, 0xaf0,
        0x650, 0x759, 0x453, 0x55a, 0x256, 0x35f, 0x55 , 0x15c,
        0xe5c, 0xf55, 0xc5f, 0xd56, 0xa5a, 0xb53, 0x859, 0x950,
        0x7c0, 0x6c9, 0x5c3, 0x4ca, 0x3c6, 0x2cf, 0x1c5, 0xcc ,
        0xfcc, 0xec5, 0xdcf, 0xcc6, 0xbca, 0xac3, 0x9c9, 0x8c0,
        0x8c0, 0x9c9, 0xac3, 0xbca, 0xcc6, 0xdcf, 0xec5, 0xfcc,
        0xcc , 0x1c5, 0x2cf, 0x3c6, 0x4ca, 0x5c3, 0x6c9, 0x7c0,
        0x950, 0x859, 0xb53, 0xa5a, 0xd56, 0xc5f, 0xf55, 0xe5c,
        0x15c, 0x55 , 0x35f, 0x256, 0x55a, 0x453, 0x759, 0x650,
        0xaf0, 0xbf9, 0x8f3, 0x9fa, 0xef6, 0xfff, 0xcf5, 0xdfc,
        0x2fc, 0x3f5, 0xff , 0x1f6, 0x6fa, 0x7f3, 0x4f9, 0x5f0,
        0xb60, 0xa69, 0x963, 0x86a, 0xf66, 0xe6f, 0xd65, 0xc6c,
        0x36c, 0x265, 0x16f, 0x66 , 0x76a, 0x663, 0x569, 0x460,
        0xca0, 0xda9, 0xea3, 0xfaa, 0x8a6, 0x9af, 0xaa5, 0xbac,
        0x4ac, 0x5a5, 0x6af, 0x7a6, 0xaa , 0x1a3, 0x2a9, 0x3a0,
        0xd30, 0xc39, 0xf33, 0xe3a, 0x936, 0x83f, 0xb35, 0xa3c,
        0x53c, 0x435, 0x73f, 0x636, 0x13a, 0x33 , 0x339, 0x230,
        0xe90, 0xf99, 0xc93, 0xd9a, 0xa96, 0xb9f, 0x895, 0x99c,
        0x69c, 0x795, 0x49f, 0x596, 0x29a, 0x393, 0x99 , 0x190,
        0xf00, 0xe09, 0xd03, 0xc0a, 0xb06, 0xa0f, 0x905, 0x80c,
        0x70c, 0x605, 0x50f, 0x406, 0x30a, 0x203, 0x109, 0x0   };

        static readonly int[,] triTable = new int[256,16]
        {{-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 1, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 8, 3, 9, 8, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, 1, 2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 2, 10, 0, 2, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {2, 8, 3, 2, 10, 8, 10, 9, 8, -1, -1, -1, -1, -1, -1, -1},
        {3, 11, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 11, 2, 8, 11, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 9, 0, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 11, 2, 1, 9, 11, 9, 8, 11, -1, -1, -1, -1, -1, -1, -1},
        {3, 10, 1, 11, 10, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 10, 1, 0, 8, 10, 8, 11, 10, -1, -1, -1, -1, -1, -1, -1},
        {3, 9, 0, 3, 11, 9, 11, 10, 9, -1, -1, -1, -1, -1, -1, -1},
        {9, 8, 10, 10, 8, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 7, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 3, 0, 7, 3, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 1, 9, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 1, 9, 4, 7, 1, 7, 3, 1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 4, 7, 3, 0, 4, 1, 2, 10, -1, -1, -1, -1, -1, -1, -1},
        {9, 2, 10, 9, 0, 2, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1},
        {2, 10, 9, 2, 9, 7, 2, 7, 3, 7, 9, 4, -1, -1, -1, -1},
        {8, 4, 7, 3, 11, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {11, 4, 7, 11, 2, 4, 2, 0, 4, -1, -1, -1, -1, -1, -1, -1},
        {9, 0, 1, 8, 4, 7, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1},
        {4, 7, 11, 9, 4, 11, 9, 11, 2, 9, 2, 1, -1, -1, -1, -1},
        {3, 10, 1, 3, 11, 10, 7, 8, 4, -1, -1, -1, -1, -1, -1, -1},
        {1, 11, 10, 1, 4, 11, 1, 0, 4, 7, 11, 4, -1, -1, -1, -1},
        {4, 7, 8, 9, 0, 11, 9, 11, 10, 11, 0, 3, -1, -1, -1, -1},
        {4, 7, 11, 4, 11, 9, 9, 11, 10, -1, -1, -1, -1, -1, -1, -1},
        {9, 5, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 5, 4, 0, 8, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 5, 4, 1, 5, 0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {8, 5, 4, 8, 3, 5, 3, 1, 5, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, 9, 5, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 0, 8, 1, 2, 10, 4, 9, 5, -1, -1, -1, -1, -1, -1, -1},
        {5, 2, 10, 5, 4, 2, 4, 0, 2, -1, -1, -1, -1, -1, -1, -1},
        {2, 10, 5, 3, 2, 5, 3, 5, 4, 3, 4, 8, -1, -1, -1, -1},
        {9, 5, 4, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 11, 2, 0, 8, 11, 4, 9, 5, -1, -1, -1, -1, -1, -1, -1},
        {0, 5, 4, 0, 1, 5, 2, 3, 11, -1, -1, -1, -1, -1, -1, -1},
        {2, 1, 5, 2, 5, 8, 2, 8, 11, 4, 8, 5, -1, -1, -1, -1},
        {10, 3, 11, 10, 1, 3, 9, 5, 4, -1, -1, -1, -1, -1, -1, -1},
        {4, 9, 5, 0, 8, 1, 8, 10, 1, 8, 11, 10, -1, -1, -1, -1},
        {5, 4, 0, 5, 0, 11, 5, 11, 10, 11, 0, 3, -1, -1, -1, -1},
        {5, 4, 8, 5, 8, 10, 10, 8, 11, -1, -1, -1, -1, -1, -1, -1},
        {9, 7, 8, 5, 7, 9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 3, 0, 9, 5, 3, 5, 7, 3, -1, -1, -1, -1, -1, -1, -1},
        {0, 7, 8, 0, 1, 7, 1, 5, 7, -1, -1, -1, -1, -1, -1, -1},
        {1, 5, 3, 3, 5, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 7, 8, 9, 5, 7, 10, 1, 2, -1, -1, -1, -1, -1, -1, -1},
        {10, 1, 2, 9, 5, 0, 5, 3, 0, 5, 7, 3, -1, -1, -1, -1},
        {8, 0, 2, 8, 2, 5, 8, 5, 7, 10, 5, 2, -1, -1, -1, -1},
        {2, 10, 5, 2, 5, 3, 3, 5, 7, -1, -1, -1, -1, -1, -1, -1},
        {7, 9, 5, 7, 8, 9, 3, 11, 2, -1, -1, -1, -1, -1, -1, -1},
        {9, 5, 7, 9, 7, 2, 9, 2, 0, 2, 7, 11, -1, -1, -1, -1},
        {2, 3, 11, 0, 1, 8, 1, 7, 8, 1, 5, 7, -1, -1, -1, -1},
        {11, 2, 1, 11, 1, 7, 7, 1, 5, -1, -1, -1, -1, -1, -1, -1},
        {9, 5, 8, 8, 5, 7, 10, 1, 3, 10, 3, 11, -1, -1, -1, -1},
        {5, 7, 0, 5, 0, 9, 7, 11, 0, 1, 0, 10, 11, 10, 0, -1},
        {11, 10, 0, 11, 0, 3, 10, 5, 0, 8, 0, 7, 5, 7, 0, -1},
        {11, 10, 5, 7, 11, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {10, 6, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 0, 1, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 8, 3, 1, 9, 8, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1},
        {1, 6, 5, 2, 6, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 6, 5, 1, 2, 6, 3, 0, 8, -1, -1, -1, -1, -1, -1, -1},
        {9, 6, 5, 9, 0, 6, 0, 2, 6, -1, -1, -1, -1, -1, -1, -1},
        {5, 9, 8, 5, 8, 2, 5, 2, 6, 3, 2, 8, -1, -1, -1, -1},
        {2, 3, 11, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {11, 0, 8, 11, 2, 0, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1},
        {0, 1, 9, 2, 3, 11, 5, 10, 6, -1, -1, -1, -1, -1, -1, -1},
        {5, 10, 6, 1, 9, 2, 9, 11, 2, 9, 8, 11, -1, -1, -1, -1},
        {6, 3, 11, 6, 5, 3, 5, 1, 3, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 11, 0, 11, 5, 0, 5, 1, 5, 11, 6, -1, -1, -1, -1},
        {3, 11, 6, 0, 3, 6, 0, 6, 5, 0, 5, 9, -1, -1, -1, -1},
        {6, 5, 9, 6, 9, 11, 11, 9, 8, -1, -1, -1, -1, -1, -1, -1},
        {5, 10, 6, 4, 7, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 3, 0, 4, 7, 3, 6, 5, 10, -1, -1, -1, -1, -1, -1, -1},
        {1, 9, 0, 5, 10, 6, 8, 4, 7, -1, -1, -1, -1, -1, -1, -1},
        {10, 6, 5, 1, 9, 7, 1, 7, 3, 7, 9, 4, -1, -1, -1, -1},
        {6, 1, 2, 6, 5, 1, 4, 7, 8, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 5, 5, 2, 6, 3, 0, 4, 3, 4, 7, -1, -1, -1, -1},
        {8, 4, 7, 9, 0, 5, 0, 6, 5, 0, 2, 6, -1, -1, -1, -1},
        {7, 3, 9, 7, 9, 4, 3, 2, 9, 5, 9, 6, 2, 6, 9, -1},
        {3, 11, 2, 7, 8, 4, 10, 6, 5, -1, -1, -1, -1, -1, -1, -1},
        {5, 10, 6, 4, 7, 2, 4, 2, 0, 2, 7, 11, -1, -1, -1, -1},
        {0, 1, 9, 4, 7, 8, 2, 3, 11, 5, 10, 6, -1, -1, -1, -1},
        {9, 2, 1, 9, 11, 2, 9, 4, 11, 7, 11, 4, 5, 10, 6, -1},
        {8, 4, 7, 3, 11, 5, 3, 5, 1, 5, 11, 6, -1, -1, -1, -1},
        {5, 1, 11, 5, 11, 6, 1, 0, 11, 7, 11, 4, 0, 4, 11, -1},
        {0, 5, 9, 0, 6, 5, 0, 3, 6, 11, 6, 3, 8, 4, 7, -1},
        {6, 5, 9, 6, 9, 11, 4, 7, 9, 7, 11, 9, -1, -1, -1, -1},
        {10, 4, 9, 6, 4, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 10, 6, 4, 9, 10, 0, 8, 3, -1, -1, -1, -1, -1, -1, -1},
        {10, 0, 1, 10, 6, 0, 6, 4, 0, -1, -1, -1, -1, -1, -1, -1},
        {8, 3, 1, 8, 1, 6, 8, 6, 4, 6, 1, 10, -1, -1, -1, -1},
        {1, 4, 9, 1, 2, 4, 2, 6, 4, -1, -1, -1, -1, -1, -1, -1},
        {3, 0, 8, 1, 2, 9, 2, 4, 9, 2, 6, 4, -1, -1, -1, -1},
        {0, 2, 4, 4, 2, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {8, 3, 2, 8, 2, 4, 4, 2, 6, -1, -1, -1, -1, -1, -1, -1},
        {10, 4, 9, 10, 6, 4, 11, 2, 3, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 2, 2, 8, 11, 4, 9, 10, 4, 10, 6, -1, -1, -1, -1},
        {3, 11, 2, 0, 1, 6, 0, 6, 4, 6, 1, 10, -1, -1, -1, -1},
        {6, 4, 1, 6, 1, 10, 4, 8, 1, 2, 1, 11, 8, 11, 1, -1},
        {9, 6, 4, 9, 3, 6, 9, 1, 3, 11, 6, 3, -1, -1, -1, -1},
        {8, 11, 1, 8, 1, 0, 11, 6, 1, 9, 1, 4, 6, 4, 1, -1},
        {3, 11, 6, 3, 6, 0, 0, 6, 4, -1, -1, -1, -1, -1, -1, -1},
        {6, 4, 8, 11, 6, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {7, 10, 6, 7, 8, 10, 8, 9, 10, -1, -1, -1, -1, -1, -1, -1},
        {0, 7, 3, 0, 10, 7, 0, 9, 10, 6, 7, 10, -1, -1, -1, -1},
        {10, 6, 7, 1, 10, 7, 1, 7, 8, 1, 8, 0, -1, -1, -1, -1},
        {10, 6, 7, 10, 7, 1, 1, 7, 3, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 6, 1, 6, 8, 1, 8, 9, 8, 6, 7, -1, -1, -1, -1},
        {2, 6, 9, 2, 9, 1, 6, 7, 9, 0, 9, 3, 7, 3, 9, -1},
        {7, 8, 0, 7, 0, 6, 6, 0, 2, -1, -1, -1, -1, -1, -1, -1},
        {7, 3, 2, 6, 7, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {2, 3, 11, 10, 6, 8, 10, 8, 9, 8, 6, 7, -1, -1, -1, -1},
        {2, 0, 7, 2, 7, 11, 0, 9, 7, 6, 7, 10, 9, 10, 7, -1},
        {1, 8, 0, 1, 7, 8, 1, 10, 7, 6, 7, 10, 2, 3, 11, -1},
        {11, 2, 1, 11, 1, 7, 10, 6, 1, 6, 7, 1, -1, -1, -1, -1},
        {8, 9, 6, 8, 6, 7, 9, 1, 6, 11, 6, 3, 1, 3, 6, -1},
        {0, 9, 1, 11, 6, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {7, 8, 0, 7, 0, 6, 3, 11, 0, 11, 6, 0, -1, -1, -1, -1},
        {7, 11, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {7, 6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 0, 8, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 1, 9, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {8, 1, 9, 8, 3, 1, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1},
        {10, 1, 2, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, 3, 0, 8, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1},
        {2, 9, 0, 2, 10, 9, 6, 11, 7, -1, -1, -1, -1, -1, -1, -1},
        {6, 11, 7, 2, 10, 3, 10, 8, 3, 10, 9, 8, -1, -1, -1, -1},
        {7, 2, 3, 6, 2, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {7, 0, 8, 7, 6, 0, 6, 2, 0, -1, -1, -1, -1, -1, -1, -1},
        {2, 7, 6, 2, 3, 7, 0, 1, 9, -1, -1, -1, -1, -1, -1, -1},
        {1, 6, 2, 1, 8, 6, 1, 9, 8, 8, 7, 6, -1, -1, -1, -1},
        {10, 7, 6, 10, 1, 7, 1, 3, 7, -1, -1, -1, -1, -1, -1, -1},
        {10, 7, 6, 1, 7, 10, 1, 8, 7, 1, 0, 8, -1, -1, -1, -1},
        {0, 3, 7, 0, 7, 10, 0, 10, 9, 6, 10, 7, -1, -1, -1, -1},
        {7, 6, 10, 7, 10, 8, 8, 10, 9, -1, -1, -1, -1, -1, -1, -1},
        {6, 8, 4, 11, 8, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 6, 11, 3, 0, 6, 0, 4, 6, -1, -1, -1, -1, -1, -1, -1},
        {8, 6, 11, 8, 4, 6, 9, 0, 1, -1, -1, -1, -1, -1, -1, -1},
        {9, 4, 6, 9, 6, 3, 9, 3, 1, 11, 3, 6, -1, -1, -1, -1},
        {6, 8, 4, 6, 11, 8, 2, 10, 1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, 3, 0, 11, 0, 6, 11, 0, 4, 6, -1, -1, -1, -1},
        {4, 11, 8, 4, 6, 11, 0, 2, 9, 2, 10, 9, -1, -1, -1, -1},
        {10, 9, 3, 10, 3, 2, 9, 4, 3, 11, 3, 6, 4, 6, 3, -1},
        {8, 2, 3, 8, 4, 2, 4, 6, 2, -1, -1, -1, -1, -1, -1, -1},
        {0, 4, 2, 4, 6, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 9, 0, 2, 3, 4, 2, 4, 6, 4, 3, 8, -1, -1, -1, -1},
        {1, 9, 4, 1, 4, 2, 2, 4, 6, -1, -1, -1, -1, -1, -1, -1},
        {8, 1, 3, 8, 6, 1, 8, 4, 6, 6, 10, 1, -1, -1, -1, -1},
        {10, 1, 0, 10, 0, 6, 6, 0, 4, -1, -1, -1, -1, -1, -1, -1},
        {4, 6, 3, 4, 3, 8, 6, 10, 3, 0, 3, 9, 10, 9, 3, -1},
        {10, 9, 4, 6, 10, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 9, 5, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, 4, 9, 5, 11, 7, 6, -1, -1, -1, -1, -1, -1, -1},
        {5, 0, 1, 5, 4, 0, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1},
        {11, 7, 6, 8, 3, 4, 3, 5, 4, 3, 1, 5, -1, -1, -1, -1},
        {9, 5, 4, 10, 1, 2, 7, 6, 11, -1, -1, -1, -1, -1, -1, -1},
        {6, 11, 7, 1, 2, 10, 0, 8, 3, 4, 9, 5, -1, -1, -1, -1},
        {7, 6, 11, 5, 4, 10, 4, 2, 10, 4, 0, 2, -1, -1, -1, -1},
        {3, 4, 8, 3, 5, 4, 3, 2, 5, 10, 5, 2, 11, 7, 6, -1},
        {7, 2, 3, 7, 6, 2, 5, 4, 9, -1, -1, -1, -1, -1, -1, -1},
        {9, 5, 4, 0, 8, 6, 0, 6, 2, 6, 8, 7, -1, -1, -1, -1},
        {3, 6, 2, 3, 7, 6, 1, 5, 0, 5, 4, 0, -1, -1, -1, -1},
        {6, 2, 8, 6, 8, 7, 2, 1, 8, 4, 8, 5, 1, 5, 8, -1},
        {9, 5, 4, 10, 1, 6, 1, 7, 6, 1, 3, 7, -1, -1, -1, -1},
        {1, 6, 10, 1, 7, 6, 1, 0, 7, 8, 7, 0, 9, 5, 4, -1},
        {4, 0, 10, 4, 10, 5, 0, 3, 10, 6, 10, 7, 3, 7, 10, -1},
        {7, 6, 10, 7, 10, 8, 5, 4, 10, 4, 8, 10, -1, -1, -1, -1},
        {6, 9, 5, 6, 11, 9, 11, 8, 9, -1, -1, -1, -1, -1, -1, -1},
        {3, 6, 11, 0, 6, 3, 0, 5, 6, 0, 9, 5, -1, -1, -1, -1},
        {0, 11, 8, 0, 5, 11, 0, 1, 5, 5, 6, 11, -1, -1, -1, -1},
        {6, 11, 3, 6, 3, 5, 5, 3, 1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 10, 9, 5, 11, 9, 11, 8, 11, 5, 6, -1, -1, -1, -1},
        {0, 11, 3, 0, 6, 11, 0, 9, 6, 5, 6, 9, 1, 2, 10, -1},
        {11, 8, 5, 11, 5, 6, 8, 0, 5, 10, 5, 2, 0, 2, 5, -1},
        {6, 11, 3, 6, 3, 5, 2, 10, 3, 10, 5, 3, -1, -1, -1, -1},
        {5, 8, 9, 5, 2, 8, 5, 6, 2, 3, 8, 2, -1, -1, -1, -1},
        {9, 5, 6, 9, 6, 0, 0, 6, 2, -1, -1, -1, -1, -1, -1, -1},
        {1, 5, 8, 1, 8, 0, 5, 6, 8, 3, 8, 2, 6, 2, 8, -1},
        {1, 5, 6, 2, 1, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 3, 6, 1, 6, 10, 3, 8, 6, 5, 6, 9, 8, 9, 6, -1},
        {10, 1, 0, 10, 0, 6, 9, 5, 0, 5, 6, 0, -1, -1, -1, -1},
        {0, 3, 8, 5, 6, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {10, 5, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {11, 5, 10, 7, 5, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {11, 5, 10, 11, 7, 5, 8, 3, 0, -1, -1, -1, -1, -1, -1, -1},
        {5, 11, 7, 5, 10, 11, 1, 9, 0, -1, -1, -1, -1, -1, -1, -1},
        {10, 7, 5, 10, 11, 7, 9, 8, 1, 8, 3, 1, -1, -1, -1, -1},
        {11, 1, 2, 11, 7, 1, 7, 5, 1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, 1, 2, 7, 1, 7, 5, 7, 2, 11, -1, -1, -1, -1},
        {9, 7, 5, 9, 2, 7, 9, 0, 2, 2, 11, 7, -1, -1, -1, -1},
        {7, 5, 2, 7, 2, 11, 5, 9, 2, 3, 2, 8, 9, 8, 2, -1},
        {2, 5, 10, 2, 3, 5, 3, 7, 5, -1, -1, -1, -1, -1, -1, -1},
        {8, 2, 0, 8, 5, 2, 8, 7, 5, 10, 2, 5, -1, -1, -1, -1},
        {9, 0, 1, 5, 10, 3, 5, 3, 7, 3, 10, 2, -1, -1, -1, -1},
        {9, 8, 2, 9, 2, 1, 8, 7, 2, 10, 2, 5, 7, 5, 2, -1},
        {1, 3, 5, 3, 7, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 7, 0, 7, 1, 1, 7, 5, -1, -1, -1, -1, -1, -1, -1},
        {9, 0, 3, 9, 3, 5, 5, 3, 7, -1, -1, -1, -1, -1, -1, -1},
        {9, 8, 7, 5, 9, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {5, 8, 4, 5, 10, 8, 10, 11, 8, -1, -1, -1, -1, -1, -1, -1},
        {5, 0, 4, 5, 11, 0, 5, 10, 11, 11, 3, 0, -1, -1, -1, -1},
        {0, 1, 9, 8, 4, 10, 8, 10, 11, 10, 4, 5, -1, -1, -1, -1},
        {10, 11, 4, 10, 4, 5, 11, 3, 4, 9, 4, 1, 3, 1, 4, -1},
        {2, 5, 1, 2, 8, 5, 2, 11, 8, 4, 5, 8, -1, -1, -1, -1},
        {0, 4, 11, 0, 11, 3, 4, 5, 11, 2, 11, 1, 5, 1, 11, -1},
        {0, 2, 5, 0, 5, 9, 2, 11, 5, 4, 5, 8, 11, 8, 5, -1},
        {9, 4, 5, 2, 11, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {2, 5, 10, 3, 5, 2, 3, 4, 5, 3, 8, 4, -1, -1, -1, -1},
        {5, 10, 2, 5, 2, 4, 4, 2, 0, -1, -1, -1, -1, -1, -1, -1},
        {3, 10, 2, 3, 5, 10, 3, 8, 5, 4, 5, 8, 0, 1, 9, -1},
        {5, 10, 2, 5, 2, 4, 1, 9, 2, 9, 4, 2, -1, -1, -1, -1},
        {8, 4, 5, 8, 5, 3, 3, 5, 1, -1, -1, -1, -1, -1, -1, -1},
        {0, 4, 5, 1, 0, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {8, 4, 5, 8, 5, 3, 9, 0, 5, 0, 3, 5, -1, -1, -1, -1},
        {9, 4, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 11, 7, 4, 9, 11, 9, 10, 11, -1, -1, -1, -1, -1, -1, -1},
        {0, 8, 3, 4, 9, 7, 9, 11, 7, 9, 10, 11, -1, -1, -1, -1},
        {1, 10, 11, 1, 11, 4, 1, 4, 0, 7, 4, 11, -1, -1, -1, -1},
        {3, 1, 4, 3, 4, 8, 1, 10, 4, 7, 4, 11, 10, 11, 4, -1},
        {4, 11, 7, 9, 11, 4, 9, 2, 11, 9, 1, 2, -1, -1, -1, -1},
        {9, 7, 4, 9, 11, 7, 9, 1, 11, 2, 11, 1, 0, 8, 3, -1},
        {11, 7, 4, 11, 4, 2, 2, 4, 0, -1, -1, -1, -1, -1, -1, -1},
        {11, 7, 4, 11, 4, 2, 8, 3, 4, 3, 2, 4, -1, -1, -1, -1},
        {2, 9, 10, 2, 7, 9, 2, 3, 7, 7, 4, 9, -1, -1, -1, -1},
        {9, 10, 7, 9, 7, 4, 10, 2, 7, 8, 7, 0, 2, 0, 7, -1},
        {3, 7, 10, 3, 10, 2, 7, 4, 10, 1, 10, 0, 4, 0, 10, -1},
        {1, 10, 2, 8, 7, 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 9, 1, 4, 1, 7, 7, 1, 3, -1, -1, -1, -1, -1, -1, -1},
        {4, 9, 1, 4, 1, 7, 0, 8, 1, 8, 7, 1, -1, -1, -1, -1},
        {4, 0, 3, 7, 4, 3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {4, 8, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {9, 10, 8, 10, 11, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 0, 9, 3, 9, 11, 11, 9, 10, -1, -1, -1, -1, -1, -1, -1},
        {0, 1, 10, 0, 10, 8, 8, 10, 11, -1, -1, -1, -1, -1, -1, -1},
        {3, 1, 10, 11, 3, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 2, 11, 1, 11, 9, 9, 11, 8, -1, -1, -1, -1, -1, -1, -1},
        {3, 0, 9, 3, 9, 11, 1, 2, 9, 2, 11, 9, -1, -1, -1, -1},
        {0, 2, 11, 8, 0, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {3, 2, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {2, 3, 8, 2, 8, 10, 10, 8, 9, -1, -1, -1, -1, -1, -1, -1},
        {9, 10, 2, 0, 9, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {2, 3, 8, 2, 8, 10, 0, 1, 8, 1, 10, 8, -1, -1, -1, -1},
        {1, 10, 2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {1, 3, 8, 9, 1, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 9, 1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {0, 3, 8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
        {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1}};
    }
}
