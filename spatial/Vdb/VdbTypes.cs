#nullable enable
using System;

namespace g3
{
    /// <summary>
    /// Integer 3D block coordinate used for sparse root super-blocks (<c>128³</c>) and leaf nodes (<c>8³</c>).
    /// Ordered canonically by <c>(Z, Y, X)</c> to match slab/voxel traversal order across serial and parallel runs.
    /// </summary>
    public readonly struct VdbBlockKey : IEquatable<VdbBlockKey>, IComparable<VdbBlockKey>
    {
        /// <summary>Block X coordinate.</summary>
        public readonly int X;
        /// <summary>Block Y coordinate.</summary>
        public readonly int Y;
        /// <summary>Block Z coordinate.</summary>
        public readonly int Z;

        /// <summary>Create a block key at <c>(x, y, z)</c>.</summary>
        public VdbBlockKey(int x, int y, int z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        /// <inheritdoc />
        public bool Equals(VdbBlockKey other)
        {
            return X == other.X && Y == other.Y && Z == other.Z;
        }

        /// <inheritdoc />
        public override bool Equals(object? obj)
        {
            return obj is VdbBlockKey other && Equals(other);
        }

        /// <inheritdoc />
        public override int GetHashCode()
        {
            // Portable SplitMix-style mix (no HashCode.Combine on netstandard2.0/net48).
            unchecked {
                uint h = (uint)X * 0x9E3779B1u;
                h ^= (uint)Y * 0x85EBCA77u;
                h = (h << 13) | (h >> 19);
                h *= 0xC2B2AE3Du;
                h ^= (uint)Z * 0x27D4EB2Fu;
                h ^= h >> 16;
                h *= 0x85EBCA6Bu;
                h ^= h >> 13;
                return (int)h;
            }
        }

        /// <summary>Canonical comparison: Z major, Y middle, X minor.</summary>
        public int CompareTo(VdbBlockKey other)
        {
            int c = Z.CompareTo(other.Z);
            if (c != 0) return c;
            c = Y.CompareTo(other.Y);
            if (c != 0) return c;
            return X.CompareTo(other.X);
        }

        /// <summary>Equality operator.</summary>
        public static bool operator ==(VdbBlockKey a, VdbBlockKey b) => a.Equals(b);
        /// <summary>Inequality operator.</summary>
        public static bool operator !=(VdbBlockKey a, VdbBlockKey b) => !a.Equals(b);

        /// <inheritdoc />
        public override string ToString() => $"({X}, {Y}, {Z})";
    }

    /// <summary>
    /// Coordinate constants and Euclidean floor/modulo decomposition for the 3-level VDB tree
    /// (<c>Root 128³ -&gt; Internal 16³ -&gt; Leaf 8³</c>).
    /// Arithmetic right shifts ensure exact floor division and non-negative local offsets across all signed 32-bit coordinates.
    /// </summary>
    public static class VdbCoords
    {
        /// <summary>Log2 edge length of a leaf node (<c>2^3 = 8</c>).</summary>
        public const int LeafLog2 = 3;
        /// <summary>Edge length of a leaf node in voxels.</summary>
        public const int LeafDim = 1 << LeafLog2; // 8
        /// <summary>Total voxels in one leaf node.</summary>
        public const int LeafSize = LeafDim * LeafDim * LeafDim; // 512
        /// <summary>Bit mask extracting local leaf offset <c>[0, 7]</c>.</summary>
        public const int LeafMask = LeafDim - 1; // 7
        /// <summary>Number of <see cref="ulong"/> words in a leaf active bitmask.</summary>
        public const int LeafBitWords = LeafSize / 64; // 8

        /// <summary>Log2 branching factor of an internal node (<c>2^4 = 16</c> leaves per axis).</summary>
        public const int InternalLog2 = 4;
        /// <summary>Branching edge length of an internal node in leaf slots.</summary>
        public const int InternalDim = 1 << InternalLog2; // 16
        /// <summary>Total child/tile slots in one internal node.</summary>
        public const int InternalSize = InternalDim * InternalDim * InternalDim; // 4096
        /// <summary>Bit mask extracting internal slot coordinate <c>[0, 15]</c>.</summary>
        public const int InternalMask = InternalDim - 1; // 15
        /// <summary>Number of <see cref="ulong"/> words in an internal child/value bitmask.</summary>
        public const int InternalBitWords = InternalSize / 64; // 64

        /// <summary>Log2 edge length of a root super-block in voxels (<c>3 + 4 = 7 -&gt; 128</c>).</summary>
        public const int RootLog2 = LeafLog2 + InternalLog2; // 7
        /// <summary>Edge length of a root super-block in voxels.</summary>
        public const int RootDim = 1 << RootLog2; // 128
        /// <summary>Total voxels covered by one root super-block.</summary>
        public const long RootVoxelCount = (long)RootDim * RootDim * RootDim; // 2,097,152
        /// <summary>Bit mask extracting voxel offset within a root super-block <c>[0, 127]</c>.</summary>
        public const int RootMask = RootDim - 1; // 127

        /// <summary>Root super-block coordinate key for voxel <c>(x, y, z)</c>.</summary>
        public static VdbBlockKey ToRootKey(int x, int y, int z)
        {
            return new VdbBlockKey(x >> RootLog2, y >> RootLog2, z >> RootLog2);
        }

        /// <summary>Leaf coordinate key (<c>floor(coord / 8)</c>) for voxel <c>(x, y, z)</c>.</summary>
        public static VdbBlockKey ToLeafKey(int x, int y, int z)
        {
            return new VdbBlockKey(x >> LeafLog2, y >> LeafLog2, z >> LeafLog2);
        }

        /// <summary>Linear slot index <c>[0, 4095]</c> in an internal node (Z major, Y middle, X minor).</summary>
        public static int ToInternalSlot(int x, int y, int z)
        {
            int ix = (x >> LeafLog2) & InternalMask;
            int iy = (y >> LeafLog2) & InternalMask;
            int iz = (z >> LeafLog2) & InternalMask;
            return (iz << (InternalLog2 * 2)) | (iy << InternalLog2) | ix;
        }

        /// <summary>Linear slot index <c>[0, 4095]</c> from local internal coordinates <c>(ix, iy, iz)</c> in <c>[0, 15]</c>.</summary>
        public static int InternalSlotFromLocal(int ix, int iy, int iz)
        {
            return (iz << (InternalLog2 * 2)) | (iy << InternalLog2) | ix;
        }

        /// <summary>Linear voxel index <c>[0, 511]</c> in a leaf node (Z major, Y middle, X minor).</summary>
        public static int ToLeafSlot(int x, int y, int z)
        {
            int lx = x & LeafMask;
            int ly = y & LeafMask;
            int lz = z & LeafMask;
            return (lz << (LeafLog2 * 2)) | (ly << LeafLog2) | lx;
        }

        /// <summary>Linear voxel index <c>[0, 511]</c> from local leaf coordinates <c>(lx, ly, lz)</c> in <c>[0, 7]</c>.</summary>
        public static int LeafSlotFromLocal(int lx, int ly, int lz)
        {
            return (lz << (LeafLog2 * 2)) | (ly << LeafLog2) | lx;
        }

        /// <summary>Full Euclidean decomposition of signed voxel coordinate <c>(x, y, z)</c>.</summary>
        public static void Decompose(
            int x, int y, int z,
            out VdbBlockKey rootKey,
            out int internalSlot,
            out int leafSlot)
        {
            rootKey = ToRootKey(x, y, z);
            internalSlot = ToInternalSlot(x, y, z);
            leafSlot = ToLeafSlot(x, y, z);
        }

        /// <summary>Exact Euclidean floor division for <see cref="long"/> numerator and shift in <c>[0, 63]</c>.</summary>
        public static long FloorShiftRight(long value, int shift)
        {
            if (shift < 0 || shift >= 64)
                throw new ArgumentOutOfRangeException(nameof(shift), "Shift must be in [0, 63].");
            return value >> shift;
        }

        /// <summary>Convert a leaf key back to its global minimum voxel origin.</summary>
        public static void LeafKeyToOrigin(VdbBlockKey leafKey, out int ox, out int oy, out int oz)
        {
            long lx = (long)leafKey.X << LeafLog2;
            long ly = (long)leafKey.Y << LeafLog2;
            long lz = (long)leafKey.Z << LeafLog2;
            if (lx < int.MinValue || lx > int.MaxValue ||
                ly < int.MinValue || ly > int.MaxValue ||
                lz < int.MinValue || lz > int.MaxValue) {
                throw new ArgumentOutOfRangeException(nameof(leafKey), "Leaf key origin exceeds signed 32-bit voxel range.");
            }
            ox = (int)lx;
            oy = (int)ly;
            oz = (int)lz;
        }

        /// <summary>Convert a root super-block key back to its global minimum voxel origin.</summary>
        public static void RootKeyToOrigin(VdbBlockKey rootKey, out int ox, out int oy, out int oz)
        {
            long rx = (long)rootKey.X << RootLog2;
            long ry = (long)rootKey.Y << RootLog2;
            long rz = (long)rootKey.Z << RootLog2;
            if (rx < int.MinValue || rx > int.MaxValue ||
                ry < int.MinValue || ry > int.MaxValue ||
                rz < int.MinValue || rz > int.MaxValue) {
                throw new ArgumentOutOfRangeException(nameof(rootKey), "Root key origin exceeds signed 32-bit voxel range.");
            }
            ox = (int)rx;
            oy = (int)ry;
            oz = (int)rz;
        }
    }

    /// <summary>
    /// Portable bit, rounding, and IEEE-754 helpers compatible with <c>net48</c>, <c>netstandard2.0</c>, and <c>net10.0</c>.
    /// Avoids <c>BitOperations</c>, <c>MathF</c>, <c>Math.ScaleB</c>, and transcendental <c>libm</c> functions.
    /// </summary>
    internal static class VdbBitOps
    {
        // De Bruijn sequence for portable 64-bit trailing-zero count.
        private static readonly int[] DeBruijn64 = {
             0,  1,  2, 53,  3,  7, 54, 27,
             4, 38, 41,  8, 34, 55, 48, 28,
            62,  5, 39, 46, 44, 42, 22,  9,
            24, 35, 59, 56, 49, 18, 29, 11,
            63, 52,  6, 26, 37, 40, 33, 47,
            61, 45, 43, 21, 23, 58, 17, 10,
            51, 25, 36, 32, 60, 20, 57, 16,
            50, 31, 19, 15, 30, 14, 13, 12
        };

        /// <summary>Portable branchless SWAR population count for a 64-bit word.</summary>
        public static int PopCount(ulong x)
        {
            x -= (x >> 1) & 0x5555555555555555UL;
            x = (x & 0x3333333333333333UL) + ((x >> 2) & 0x3333333333333333UL);
            x = (x + (x >> 4)) & 0x0F0F0F0F0F0F0F0FUL;
            return (int)((x * 0x0101010101010101UL) >> 56);
        }

        /// <summary>Portable 64-bit trailing zero count (returns 64 when <paramref name="x"/> is 0).</summary>
        public static int TrailingZeroCount(ulong x)
        {
            if (x == 0) return 64;
            ulong lsb = x & (0UL - x);
            return DeBruijn64[unchecked((lsb * 0x022FDD63CC95386DUL) >> 58)];
        }

        /// <summary>Portable next representable double greater than <paramref name="x"/>.</summary>
        public static double NextUp(double x)
        {
            if (double.IsNaN(x) || x == double.PositiveInfinity) return x;
            if (x == 0.0) return double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(x);
            if (x > 0.0) bits += 1;
            else bits -= 1;
            return BitConverter.Int64BitsToDouble(bits);
        }

        /// <summary>Portable next representable double less than <paramref name="x"/>.</summary>
        public static double NextDown(double x)
        {
            if (double.IsNaN(x) || x == double.NegativeInfinity) return x;
            if (x == 0.0) return -double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(x);
            if (x > 0.0) bits -= 1;
            else bits += 1;
            return BitConverter.Int64BitsToDouble(bits);
        }

        /// <summary>Clamp a double to <c>[lo, hi]</c>, preserving <see cref="double.NaN"/> explicitly.</summary>
        public static double Clamp(double value, double lo, double hi)
        {
            if (double.IsNaN(value)) return double.NaN;
            if (value < lo) return lo;
            if (value > hi) return hi;
            return value;
        }

        /// <summary>Normalize signed negative zero to positive zero for canonical bit patterns.</summary>
        public static double NormalizeZero(double value) => value == 0.0 ? 0.0 : value;

        /// <summary>Normalize signed negative zero to positive zero for canonical bit patterns.</summary>
        public static float NormalizeZero(float value) => value == 0.0f ? 0.0f : value;

        /// <summary>Checked floor conversion from finite double to <see cref="long"/>.</summary>
        public static bool TryFloorToInt64(double value, out long result)
        {
            if (!MathUtil.IsFinite(value)) {
                result = 0;
                return false;
            }
            double f = Math.Floor(value);
            if (f < -9223372036854775808.0 || f >= 9223372036854775808.0) {
                result = 0;
                return false;
            }
            result = (long)f;
            return true;
        }

        /// <summary>Checked ceil conversion from finite double to <see cref="long"/>.</summary>
        public static bool TryCeilToInt64(double value, out long result)
        {
            if (!MathUtil.IsFinite(value)) {
                result = 0;
                return false;
            }
            double c = Math.Ceiling(value);
            if (c < -9223372036854775808.0 || c >= 9223372036854775808.0) {
                result = 0;
                return false;
            }
            result = (long)c;
            return true;
        }

        /// <summary>Portable array fill helper compatible with <c>netstandard2.0</c> and <c>net48</c>.</summary>
        public static void Fill<T>(T[] array, T value)
        {
            for (int i = 0; i < array.Length; ++i)
                array[i] = value;
        }

        /// <summary>Max absolute component of a 3D vector.</summary>
        public static double MaxAbsComponent(in Vector3d v)
        {
            double ax = Math.Abs(v.x);
            double ay = Math.Abs(v.y);
            double az = Math.Abs(v.z);
            return Math.Max(ax, Math.Max(ay, az));
        }

        /// <summary>Safe bit-level equality check for pruning generic values (avoids treating NaN inconsistently).</summary>
        public static bool BitEqual(double a, double b)
        {
            return BitConverter.DoubleToInt64Bits(NormalizeZero(a)) == BitConverter.DoubleToInt64Bits(NormalizeZero(b));
        }
    }
}
