#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;

namespace g3
{
    /// <summary>
    /// Sparse narrow-band level-set CSG (<c>Union</c>, <c>Difference</c>, <c>Intersection</c>, polynomial smooth blends),
    /// morphological offsets (<c>Offset</c>, <c>Dilate</c>, <c>Erode</c>, <c>Open</c>, <c>Close</c> with Godunov Eikonal
    /// fast marching beyond the band width), and double-buffered active-leaf smoothing (<c>SmoothGaussian</c>,
    /// <c>SmoothMeanCurvature</c>).
    /// Pure algebraic arithmetic plus <see cref="Math.Sqrt"/> (zero transcendental <c>libm</c> calls).
    /// </summary>
    public static class SparseLevelSetOps
    {
        /// <summary>Test hook invoked on loop checkpoints (thread-local so parallel tests stay isolated).</summary>
        [ThreadStatic]
        internal static Action? OnProgressForTest;

        private const int CancelPollInterval = 4096;

        private static readonly int[] NeighborOffsets = {
            -1,  0,  0,
             1,  0,  0,
             0, -1,  0,
             0,  1,  0,
             0,  0, -1,
             0,  0,  1
        };

        // ---------- Binary CSG (double) ----------

        /// <summary>Narrow-band CSG union: <c>min(a, b)</c>.</summary>
        public static SparseVoxelGrid<double> Union(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpDouble(a, b, CsgKind.Union, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Narrow-band CSG intersection: <c>max(a, b)</c>.</summary>
        public static SparseVoxelGrid<double> Intersection(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpDouble(a, b, CsgKind.Intersection, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Narrow-band CSG difference (<c>a \ b</c>): <c>max(a, -b)</c>.</summary>
        public static SparseVoxelGrid<double> Difference(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpDouble(a, b, CsgKind.Difference, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth union with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<double> SmoothUnion(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpDouble(a, b, CsgKind.SmoothUnion, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth intersection with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<double> SmoothIntersection(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpDouble(a, b, CsgKind.SmoothIntersection, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth difference (<c>a \ b</c>) with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<double> SmoothDifference(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpDouble(a, b, CsgKind.SmoothDifference, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        // ---------- Binary CSG (float) ----------

        /// <summary>Narrow-band CSG union: <c>min(a, b)</c>.</summary>
        public static SparseVoxelGrid<float> Union(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpFloat(a, b, CsgKind.Union, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Narrow-band CSG intersection: <c>max(a, b)</c>.</summary>
        public static SparseVoxelGrid<float> Intersection(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpFloat(a, b, CsgKind.Intersection, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Narrow-band CSG difference (<c>a \ b</c>): <c>max(a, -b)</c>.</summary>
        public static SparseVoxelGrid<float> Difference(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            return BinaryOpFloat(a, b, CsgKind.Difference, 0.0, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth union with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<float> SmoothUnion(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpFloat(a, b, CsgKind.SmoothUnion, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth intersection with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<float> SmoothIntersection(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpFloat(a, b, CsgKind.SmoothIntersection, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth difference (<c>a \ b</c>) with blend radius <paramref name="blendRadius"/> in <c>(0, bandWidth]</c> (world units).</summary>
        public static SparseVoxelGrid<float> SmoothDifference(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateCompatible(a, b);
            ValidateBlendRadius(blendRadius, a.BackgroundValue);
            return BinaryOpFloat(a, b, CsgKind.SmoothDifference, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        // ---------- Morphological Offsets ----------

        /// <summary>
        /// Signed level-set offset (<c>offsetDistance &gt; 0</c> dilates outward; <c>&lt; 0</c> erodes inward).
        /// Uses deterministic 3D Godunov Fast Marching so offsets larger than the narrow band preserve a crisp zero level set.
        /// Requires a finite strictly positive <see cref="SparseVoxelGrid{T}.BackgroundValue"/>.
        /// </summary>
        public static SparseVoxelGrid<double> Offset(
            SparseVoxelGrid<double> grid, double offsetDistance,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            if (!MathUtil.IsFinite(offsetDistance))
                throw new ArgumentException("Offset distance must be finite.", nameof(offsetDistance));
            int cap = ResolveCap(maxActiveLeaves, grid.MaxActiveLeaves);
            if (offsetDistance == 0.0) {
                SparseVoxelGrid<double> copy = grid.Clone();
                copy.MaxActiveLeaves = cap;
                return copy;
            }
            if (offsetDistance > 0.0)
                return DilateInternalDouble(grid, offsetDistance, cap, allowParallel, cancellationToken);

            // Erode(phi, d) = -Dilate(-phi, d); DilateInternalDouble preserves negative background sign.
            SparseVoxelGrid<double> negated = NegateDouble(grid, cap, cancellationToken);
            SparseVoxelGrid<double> dilatedNeg = DilateInternalDouble(negated, -offsetDistance, cap, allowParallel, cancellationToken);
            return NegateDouble(dilatedNeg, cap, cancellationToken);
        }

        /// <summary>Outward morphological dilation by <paramref name="radius"/> (&gt;= 0).</summary>
        public static SparseVoxelGrid<double> Dilate(
            SparseVoxelGrid<double> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            return Offset(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Inward morphological erosion by <paramref name="radius"/> (&gt;= 0).</summary>
        public static SparseVoxelGrid<double> Erode(
            SparseVoxelGrid<double> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            return Offset(grid, -radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Morphological opening: <c>Dilate(Erode(grid, radius), radius)</c>.</summary>
        public static SparseVoxelGrid<double> Open(
            SparseVoxelGrid<double> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            SparseVoxelGrid<double> eroded = Erode(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
            return Dilate(eroded, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Morphological closing: <c>Erode(Dilate(grid, radius), radius)</c>.</summary>
        public static SparseVoxelGrid<double> Close(
            SparseVoxelGrid<double> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            SparseVoxelGrid<double> dilated = Dilate(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
            return Erode(dilated, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Signed level-set offset on a <c>float</c> grid (internal Eikonal solve runs in <c>double</c>).</summary>
        public static SparseVoxelGrid<float> Offset(
            SparseVoxelGrid<float> grid, double offsetDistance,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            if (!MathUtil.IsFinite(offsetDistance))
                throw new ArgumentException("Offset distance must be finite.", nameof(offsetDistance));
            int cap = ResolveCap(maxActiveLeaves, grid.MaxActiveLeaves);
            if (offsetDistance == 0.0) {
                SparseVoxelGrid<float> copy = grid.Clone();
                copy.MaxActiveLeaves = cap;
                return copy;
            }
            SparseVoxelGrid<double> widened = ConvertFloatToDouble(grid, cap, cancellationToken);
            SparseVoxelGrid<double> offsetDouble = Offset(widened, offsetDistance, cap, allowParallel, cancellationToken);
            return ConvertDoubleToFloat(offsetDouble, cap, cancellationToken);
        }

        /// <summary>Outward morphological dilation on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> Dilate(
            SparseVoxelGrid<float> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            return Offset(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Inward morphological erosion on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> Erode(
            SparseVoxelGrid<float> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            return Offset(grid, -radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Morphological opening on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> Open(
            SparseVoxelGrid<float> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            SparseVoxelGrid<float> eroded = Erode(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
            return Dilate(eroded, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Morphological closing on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> Close(
            SparseVoxelGrid<float> grid, double radius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateNonNegativeRadius(radius);
            SparseVoxelGrid<float> dilated = Dilate(grid, radius, maxActiveLeaves, allowParallel, cancellationToken);
            return Erode(dilated, radius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        // ---------- Smoothing ----------

        /// <summary>Double-buffered 6-neighbor discrete Gaussian/Laplacian smoothing on active leaves.</summary>
        public static SparseVoxelGrid<double> SmoothGaussian(
            SparseVoxelGrid<double> grid, int iterations = 1, double weight = 0.5,
            bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            ValidateSmoothParams(iterations, weight);
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();

            double band = grid.BackgroundValue;
            Action? onProgress = OnProgressForTest;
            SparseVoxelGrid<double> src = grid.Clone();
            SparseVoxelGrid<double> dst = grid.Clone();
            List<VdbLeafNode<double>> srcLeaves = src.GetSortedLeaves();
            List<VdbLeafNode<double>> dstLeaves = dst.GetSortedLeaves();

            for (int iter = 0; iter < iterations; ++iter) {
                onProgress?.Invoke();
                CancellationTokenCheck(cancellationToken);
                Action<int, SparseGridAccessor<double>> body = (idx, acc) => {
                    onProgress?.Invoke();
                    cancellationToken.ThrowIfCancellationRequested();
                    VdbLeafNode<double> sLeaf = srcLeaves[idx];
                    VdbLeafNode<double> dLeaf = dstLeaves[idx];
                    int ox = sLeaf.OriginX, oy = sLeaf.OriginY, oz = sLeaf.OriginZ;
                    for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                        if (!sLeaf.IsValueOnBySlot(slot)) continue;
                        int lx = slot & VdbCoords.LeafMask;
                        int ly = (slot >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int lz = slot >> (VdbCoords.LeafLog2 * 2);
                        int x = ox + lx, y = oy + ly, z = oz + lz;
                        double c = sLeaf.Values[slot];
                        double sum =
                            SampleSafe(acc, (long)x - 1, y, z, band) + SampleSafe(acc, (long)x + 1, y, z, band) +
                            SampleSafe(acc, x, (long)y - 1, z, band) + SampleSafe(acc, x, (long)y + 1, z, band) +
                            SampleSafe(acc, x, y, (long)z - 1, band) + SampleSafe(acc, x, y, (long)z + 1, band);
                        double next = c + weight * (sum * (1.0 / 6.0) - c);
                        double clamped = VdbBitOps.Clamp(next, -band, band);
                        dLeaf.Values[slot] = MathUtil.IsFinite(clamped) ? VdbBitOps.NormalizeZero(clamped) : c;
                    }
                };
                RunParallelOrSerial(srcLeaves.Count, () => src.CreateAccessor(), body, allowParallel);
                Swap(ref src, ref dst);
                Swap(ref srcLeaves, ref dstLeaves);
            }
            return src;
        }

        /// <summary>Double-buffered scale-free 3D level-set mean curvature flow on active leaves (<paramref name="dt"/> in fraction of <c>h²</c>).</summary>
        public static SparseVoxelGrid<double> SmoothMeanCurvature(
            SparseVoxelGrid<double> grid, int iterations = 1, double dt = 0.1,
            bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            ValidateMeanCurvatureParams(iterations, dt);
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();

            double h = grid.VoxelSize;
            double invH = 1.0 / h;
            double band = grid.BackgroundValue;
            Action? onProgress = OnProgressForTest;

            SparseVoxelGrid<double> src = grid.Clone();
            SparseVoxelGrid<double> dst = grid.Clone();
            List<VdbLeafNode<double>> srcLeaves = src.GetSortedLeaves();
            List<VdbLeafNode<double>> dstLeaves = dst.GetSortedLeaves();

            for (int iter = 0; iter < iterations; ++iter) {
                onProgress?.Invoke();
                CancellationTokenCheck(cancellationToken);
                Action<int, SparseGridAccessor<double>> body = (idx, acc) => {
                    onProgress?.Invoke();
                    cancellationToken.ThrowIfCancellationRequested();
                    VdbLeafNode<double> sLeaf = srcLeaves[idx];
                    VdbLeafNode<double> dLeaf = dstLeaves[idx];
                    int ox = sLeaf.OriginX, oy = sLeaf.OriginY, oz = sLeaf.OriginZ;
                    for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                        if (!sLeaf.IsValueOnBySlot(slot)) continue;
                        int lx = slot & VdbCoords.LeafMask;
                        int ly = (slot >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int lz = slot >> (VdbCoords.LeafLog2 * 2);
                        int x = ox + lx, y = oy + ly, z = oz + lz;

                        // Normalize all finite differences by h first so intermediates stay O(1) at extreme scales (2^+-515).
                        double c = sLeaf.Values[slot];
                        double cn = c * invH;
                        double xp = SampleSafe(acc, (long)x + 1, y, z, band) * invH;
                        double xm = SampleSafe(acc, (long)x - 1, y, z, band) * invH;
                        double yp = SampleSafe(acc, x, (long)y + 1, z, band) * invH;
                        double ym = SampleSafe(acc, x, (long)y - 1, z, band) * invH;
                        double zp = SampleSafe(acc, x, y, (long)z + 1, band) * invH;
                        double zm = SampleSafe(acc, x, y, (long)z - 1, band) * invH;

                        double gx = 0.5 * (xp - xm);
                        double gy = 0.5 * (yp - ym);
                        double gz = 0.5 * (zp - zm);
                        double gradSq = gx * gx + gy * gy + gz * gz;
                        if (!MathUtil.IsFinite(gradSq) || !(gradSq > 1e-12)) {
                            dLeaf.Values[slot] = c;
                            continue;
                        }

                        double dxx = xp - 2.0 * cn + xm;
                        double dyy = yp - 2.0 * cn + ym;
                        double dzz = zp - 2.0 * cn + zm;

                        double dxy = 0.25 * (
                            SampleSafe(acc, (long)x + 1, (long)y + 1, z, band) * invH -
                            SampleSafe(acc, (long)x + 1, (long)y - 1, z, band) * invH -
                            SampleSafe(acc, (long)x - 1, (long)y + 1, z, band) * invH +
                            SampleSafe(acc, (long)x - 1, (long)y - 1, z, band) * invH);
                        double dxz = 0.25 * (
                            SampleSafe(acc, (long)x + 1, y, (long)z + 1, band) * invH -
                            SampleSafe(acc, (long)x + 1, y, (long)z - 1, band) * invH -
                            SampleSafe(acc, (long)x - 1, y, (long)z + 1, band) * invH +
                            SampleSafe(acc, (long)x - 1, y, (long)z - 1, band) * invH);
                        double dyz = 0.25 * (
                            SampleSafe(acc, x, (long)y + 1, (long)z + 1, band) * invH -
                            SampleSafe(acc, x, (long)y + 1, (long)z - 1, band) * invH -
                            SampleSafe(acc, x, (long)y - 1, (long)z + 1, band) * invH +
                            SampleSafe(acc, x, (long)y - 1, (long)z - 1, band) * invH);

                        double num = (gy * gy + gz * gz) * dxx +
                                     (gx * gx + gz * gz) * dyy +
                                     (gx * gx + gy * gy) * dzz -
                                     2.0 * (gx * gy * dxy + gx * gz * dxz + gy * gz * dyz);

                        double deltaVoxels = VdbBitOps.Clamp(dt * (num / gradSq), -0.5, 0.5);
                        if (!MathUtil.IsFinite(deltaVoxels)) {
                            dLeaf.Values[slot] = c;
                            continue;
                        }
                        double next = VdbBitOps.Clamp(c + deltaVoxels * h, -band, band);
                        dLeaf.Values[slot] = MathUtil.IsFinite(next) ? VdbBitOps.NormalizeZero(next) : c;
                    }
                };
                RunParallelOrSerial(srcLeaves.Count, () => src.CreateAccessor(), body, allowParallel);
                Swap(ref src, ref dst);
                Swap(ref srcLeaves, ref dstLeaves);
            }
            return src;
        }

        /// <summary>Double-buffered 6-neighbor Gaussian smoothing on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> SmoothGaussian(
            SparseVoxelGrid<float> grid, int iterations = 1, double weight = 0.5,
            bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            ValidateSmoothParams(iterations, weight);
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();
            SparseVoxelGrid<double> widened = ConvertFloatToDouble(grid, grid.MaxActiveLeaves, cancellationToken);
            SparseVoxelGrid<double> smoothed = SmoothGaussian(widened, iterations, weight, allowParallel, cancellationToken);
            return ConvertDoubleToFloat(smoothed, grid.MaxActiveLeaves, cancellationToken);
        }

        /// <summary>Double-buffered mean curvature flow smoothing on a <c>float</c> grid.</summary>
        public static SparseVoxelGrid<float> SmoothMeanCurvature(
            SparseVoxelGrid<float> grid, int iterations = 1, double dt = 0.1,
            bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            ValidatePositiveFiniteBackground(grid.BackgroundValue, nameof(grid));
            ValidateMeanCurvatureParams(iterations, dt);
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();
            SparseVoxelGrid<double> widened = ConvertFloatToDouble(grid, grid.MaxActiveLeaves, cancellationToken);
            SparseVoxelGrid<double> smoothed = SmoothMeanCurvature(widened, iterations, dt, allowParallel, cancellationToken);
            return ConvertDoubleToFloat(smoothed, grid.MaxActiveLeaves, cancellationToken);
        }

        // ---------- Internal Implementation ----------

        private static double SmoothMin(double a, double b, double k)
        {
            double h = Math.Max(k - Math.Abs(a - b), 0.0) / k;
            return Math.Min(a, b) - h * h * k * 0.25;
        }

        private static double SmoothMax(double a, double b, double k)
        {
            return -SmoothMin(-a, -b, k);
        }

        internal enum CsgKind
        {
            Union,
            Intersection,
            Difference,
            SmoothUnion,
            SmoothIntersection,
            SmoothDifference
        }

        /// <summary>Test helper exposing the unclamped smooth-CSG scalar evaluator so outer clamping cannot mask saturation guards.</summary>
        internal static double EvalSmoothRawForTest(double va, double vb, double band, double k, CsgKind kind)
        {
            return EvalCsgScalarUnclamped(va, vb, band, band, band, kind, k);
        }

        private static void ValidatePositiveFiniteBackground(double bg, string paramName)
        {
            if (!(bg > 0.0) || !MathUtil.IsFinite(bg))
                throw new ArgumentException("Grid BackgroundValue must be finite and strictly positive for level-set operations.", paramName);
        }

        private static void ValidateCompatible(SparseVoxelGrid<double> a, SparseVoxelGrid<double> b)
        {
            if (a == null) throw new ArgumentNullException(nameof(a));
            if (b == null) throw new ArgumentNullException(nameof(b));
            if (a.VoxelSize != b.VoxelSize)
                throw new ArgumentException("Grids must have identical VoxelSize for CSG operations.");
            if (a.Origin != b.Origin)
                throw new ArgumentException("Grids must have identical Origin for CSG operations.");
            if (a.HalfWidthVoxels != b.HalfWidthVoxels)
                throw new ArgumentException("Grids must have identical HalfWidthVoxels for CSG operations.");
            ValidatePositiveFiniteBackground(a.BackgroundValue, nameof(a));
            ValidatePositiveFiniteBackground(b.BackgroundValue, nameof(b));
            if (a.BackgroundValue != b.BackgroundValue)
                throw new ArgumentException("Grids must have identical BackgroundValue for CSG operations.");
        }

        private static void ValidateCompatible(SparseVoxelGrid<float> a, SparseVoxelGrid<float> b)
        {
            if (a == null) throw new ArgumentNullException(nameof(a));
            if (b == null) throw new ArgumentNullException(nameof(b));
            if (a.VoxelSize != b.VoxelSize)
                throw new ArgumentException("Grids must have identical VoxelSize for CSG operations.");
            if (a.Origin != b.Origin)
                throw new ArgumentException("Grids must have identical Origin for CSG operations.");
            if (a.HalfWidthVoxels != b.HalfWidthVoxels)
                throw new ArgumentException("Grids must have identical HalfWidthVoxels for CSG operations.");
            ValidatePositiveFiniteBackground(a.BackgroundValue, nameof(a));
            ValidatePositiveFiniteBackground(b.BackgroundValue, nameof(b));
            if (a.BackgroundValue != b.BackgroundValue)
                throw new ArgumentException("Grids must have identical BackgroundValue for CSG operations.");
        }

        private static void ValidateBlendRadius(double k, double bandWidth)
        {
            if (!(k > 0.0) || !MathUtil.IsFinite(k) || k > bandWidth)
                throw new ArgumentOutOfRangeException(nameof(k), "Blend radius must be finite and in (0, BackgroundValue].");
        }

        private static void ValidateNonNegativeRadius(double radius)
        {
            if (radius < 0.0 || !MathUtil.IsFinite(radius))
                throw new ArgumentOutOfRangeException(nameof(radius), "Radius must be finite and non-negative.");
        }

        private static void ValidateSmoothParams(int iterations, double weight)
        {
            if (iterations < 0)
                throw new ArgumentOutOfRangeException(nameof(iterations), "Iterations must be non-negative.");
            if (!(weight > 0.0) || weight > 1.0 || !MathUtil.IsFinite(weight))
                throw new ArgumentOutOfRangeException(nameof(weight), "Weight must be finite and in (0, 1].");
        }

        private static void ValidateMeanCurvatureParams(int iterations, double dt)
        {
            if (iterations < 0)
                throw new ArgumentOutOfRangeException(nameof(iterations), "Iterations must be non-negative.");
            if (!(dt > 0.0) || dt > 0.25 || !MathUtil.IsFinite(dt))
                throw new ArgumentOutOfRangeException(nameof(dt), "dt must be finite and in (0, 0.25].");
        }

        private static int ResolveCap(int? overrideCap, int defaultCap)
        {
            int cap = overrideCap ?? defaultCap;
            if (cap < 0) throw new ArgumentOutOfRangeException(nameof(overrideCap), "MaxActiveLeaves must be non-negative.");
            return cap;
        }

        private static double SampleSafe(SparseGridAccessor<double> acc, long x, long y, long z, double bg)
        {
            if (x < int.MinValue || x > int.MaxValue ||
                y < int.MinValue || y > int.MaxValue ||
                z < int.MinValue || z > int.MaxValue) {
                return bg;
            }
            return acc.GetValue((int)x, (int)y, (int)z);
        }

        private static void CancellationTokenCheck(CancellationToken token) => token.ThrowIfCancellationRequested();

        private static void Swap<T>(ref T a, ref T b)
        {
            T tmp = a;
            a = b;
            b = tmp;
        }

        private static void RunParallelOrSerial<TLocal>(
            int count, Func<TLocal> localInit, Action<int, TLocal> body, bool allowParallel)
        {
            if (allowParallel && count > 1) {
                try {
                    gParallel.ForRange(count, localInit, body);
                } catch (AggregateException ae) {
                    SparseMeshSdfBuilder.RethrowUnwrapped(ae);
                }
            } else {
                TLocal local = localInit();
                for (int i = 0; i < count; ++i)
                    body(i, local);
            }
        }

        private static SparseVoxelGrid<double> BinaryOpDouble(
            SparseVoxelGrid<double> a,
            SparseVoxelGrid<double> b,
            CsgKind kind,
            double smoothK,
            int? maxActiveLeaves,
            bool allowParallel,
            CancellationToken cancellationToken)
        {
            ValidateCompatible(a, b);
            int cap = ResolveCap(maxActiveLeaves, Math.Max(a.MaxActiveLeaves, b.MaxActiveLeaves));
            int outHalfWidth = a.HalfWidthVoxels;
            double bgA = a.BackgroundValue;
            double bgB = b.BackgroundValue;
            double outBand = bgA;
            Action? onProgress = OnProgressForTest;

            var result = new SparseVoxelGrid<double>(a.Origin, a.VoxelSize, outBand, outHalfWidth, cap);

            var rootKeySet = new HashSet<VdbBlockKey>();
            foreach (VdbBlockKey rk in a.GetSortedRootKeys()) rootKeySet.Add(rk);
            foreach (VdbBlockKey rk in b.GetSortedRootKeys()) rootKeySet.Add(rk);
            var rootKeys = new List<VdbBlockKey>(rootKeySet);
            rootKeys.Sort();

            // Determine leaf keys to evaluate and propagate pure tile slots.
            var leafKeys = new List<VdbBlockKey>();
            var pendingRootTiles = new List<KeyValuePair<VdbBlockKey, double>>();
            var pendingLeafTiles = new List<KeyValuePair<VdbBlockKey, double>>();

            for (int r = 0; r < rootKeys.Count; ++r) {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? ea = a.TryGetRootEntry(rk);
                VdbRootEntry<double>? eb = b.TryGetRootEntry(rk);
                VdbInternalNode<double>? na = ea?.Child;
                VdbInternalNode<double>? nb = eb?.Child;

                double aRootTile = ea == null ? a.BackgroundValue : ea.TileValue;
                double bRootTile = eb == null ? b.BackgroundValue : eb.TileValue;

                if (na == null && nb == null) {
                    double rv = EvalCsgScalar(aRootTile, bRootTile, bgA, bgB, outBand, kind, smoothK);
                    if (!VdbBitOps.BitEqual(rv, outBand))
                        pendingRootTiles.Add(new KeyValuePair<VdbBlockKey, double>(rk, rv));
                    continue;
                }

                VdbCoords.RootKeyToOrigin(rk, out int rx, out int ry, out int rz);
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    bool ha = na != null && na.HasChild(slot);
                    bool hb = nb != null && nb.HasChild(slot);
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = rx + (ix << VdbCoords.LeafLog2);
                    int oy = ry + (iy << VdbCoords.LeafLog2);
                    int oz = rz + (iz << VdbCoords.LeafLog2);
                    var lk = new VdbBlockKey(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2);

                    if (ha || hb) {
                        leafKeys.Add(lk);
                    } else {
                        double va = na != null ? na.Values[slot] : aRootTile;
                        double vb = nb != null ? nb.Values[slot] : bRootTile;
                        double rv = EvalCsgScalar(va, vb, bgA, bgB, outBand, kind, smoothK);
                        if (!VdbBitOps.BitEqual(rv, outBand))
                            pendingLeafTiles.Add(new KeyValuePair<VdbBlockKey, double>(lk, rv));
                    }
                }
            }

            // Evaluate leaves deterministically (parallel == serial).
            var builtLeaves = new VdbLeafNode<double>?[leafKeys.Count];
            int nonEmptyLeaves = 0;
            Action<int, CsgAccessorsDouble> evalBody = (idx, acc) => {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey lk = leafKeys[idx];
                VdbCoords.LeafKeyToOrigin(lk, out int ox, out int oy, out int oz);
                VdbLeafNode<double>? la = a.TryGetLeaf(lk);
                VdbLeafNode<double>? lb = b.TryGetLeaf(lk);
                double aTile = la == null ? acc.A.GetValue(ox, oy, oz) : 0.0;
                double bTile = lb == null ? acc.B.GetValue(ox, oy, oz) : 0.0;

                var outLeaf = new VdbLeafNode<double>(ox, oy, oz, outBand, false);
                bool anyOn = false;
                bool anyNonBg = false;
                for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                    double va = la != null ? la.Values[slot] : aTile;
                    double vb = lb != null ? lb.Values[slot] : bTile;
                    double rv = EvalCsgScalar(va, vb, bgA, bgB, outBand, kind, smoothK);
                    outLeaf.Values[slot] = rv;
                    if (!VdbBitOps.BitEqual(rv, outBand))
                        anyNonBg = true;
                    if (Math.Abs(rv) < outBand) {
                        outLeaf.SetValueOnBySlot(slot, rv);
                        anyOn = true;
                    }
                }
                if (anyOn || anyNonBg) {
                    int count = Interlocked.Increment(ref nonEmptyLeaves);
                    if (count > cap)
                        throw new InvalidOperationException($"SparseLevelSetOps exceeded MaxActiveLeaves ({cap}).");
                    builtLeaves[idx] = outLeaf;
                }
            };

            RunParallelOrSerial(
                leafKeys.Count,
                () => new CsgAccessorsDouble(a.CreateAccessor(), b.CreateAccessor()),
                evalBody,
                allowParallel);

            for (int i = 0; i < pendingRootTiles.Count; ++i)
                result.SetTile(pendingRootTiles[i].Key.X, pendingRootTiles[i].Key.Y, pendingRootTiles[i].Key.Z, pendingRootTiles[i].Value, false);
            for (int i = 0; i < pendingLeafTiles.Count; ++i)
                result.SetLeafTile(pendingLeafTiles[i].Key.X, pendingLeafTiles[i].Key.Y, pendingLeafTiles[i].Key.Z, pendingLeafTiles[i].Value, false);
            for (int i = 0; i < builtLeaves.Length; ++i) {
                VdbLeafNode<double>? leaf = builtLeaves[i];
                if (leaf != null)
                    result.InsertLeaf(leaf);
            }

            result.Prune((x, y) => VdbBitOps.BitEqual(x, y));
            return result;
        }

        private static double EvalCsgScalarUnclamped(
            double va, double vb, double bgA, double bgB, double outBand,
            CsgKind kind, double smoothK)
        {
            switch (kind) {
                case CsgKind.Union:
                    return Math.Min(va, vb);
                case CsgKind.Intersection:
                    return Math.Max(va, vb);
                case CsgKind.Difference:
                    return Math.Max(va, -vb);
                case CsgKind.SmoothUnion:
                    if (Math.Abs(va) >= bgA && Math.Abs(vb) >= bgB)
                        return Math.Min(va, vb) >= 0.0 ? outBand : -outBand;
                    return SmoothMin(va, vb, smoothK);
                case CsgKind.SmoothIntersection:
                    if (Math.Abs(va) >= bgA && Math.Abs(vb) >= bgB)
                        return Math.Max(va, vb) >= 0.0 ? outBand : -outBand;
                    return SmoothMax(va, vb, smoothK);
                case CsgKind.SmoothDifference: {
                    double bb = -vb;
                    if (Math.Abs(va) >= bgA && Math.Abs(bb) >= bgB)
                        return Math.Max(va, bb) >= 0.0 ? outBand : -outBand;
                    return SmoothMax(va, bb, smoothK);
                }
                default:
                    throw new ArgumentOutOfRangeException(nameof(kind));
            }
        }

        private static double EvalCsgScalar(
            double va, double vb, double bgA, double bgB, double outBand,
            CsgKind kind, double smoothK)
        {
            double rv = EvalCsgScalarUnclamped(va, vb, bgA, bgB, outBand, kind, smoothK);
            return VdbBitOps.NormalizeZero(VdbBitOps.Clamp(rv, -outBand, outBand));
        }

        private static SparseVoxelGrid<float> BinaryOpFloat(
            SparseVoxelGrid<float> a,
            SparseVoxelGrid<float> b,
            CsgKind kind,
            double smoothK,
            int? maxActiveLeaves,
            bool allowParallel,
            CancellationToken cancellationToken)
        {
            ValidateCompatible(a, b);
            int cap = ResolveCap(maxActiveLeaves, Math.Max(a.MaxActiveLeaves, b.MaxActiveLeaves));
            SparseVoxelGrid<double> da = ConvertFloatToDouble(a, cap, cancellationToken);
            SparseVoxelGrid<double> db = ConvertFloatToDouble(b, cap, cancellationToken);
            SparseVoxelGrid<double> dr = BinaryOpDouble(da, db, kind, smoothK, cap, allowParallel, cancellationToken);
            return ConvertDoubleToFloat(dr, cap, cancellationToken);
        }

        private static SparseVoxelGrid<double> DilateInternalDouble(
            SparseVoxelGrid<double> grid,
            double distance,
            int maxActiveLeaves,
            bool allowParallel,
            CancellationToken cancellationToken)
        {
            double h = grid.VoxelSize;
            int halfWidth = grid.HalfWidthVoxels > 0 ? grid.HalfWidthVoxels : 3;
            double band = Math.Abs(grid.BackgroundValue);
            if (!(band > 0.0) || !MathUtil.IsFinite(band))
                band = halfWidth * h;

            double maxMarchDist = distance + band;
            double negBand = -band;
            // Preserve the sign of grid.BackgroundValue so Erode(phi, d) = -Dilate(-phi, d) keeps unallocated root blocks at +band.
            double resultBg = grid.BackgroundValue < 0.0 ? negBand : band;
            bool bgIsNeg = resultBg < 0.0;
            Action? onProgress = OnProgressForTest;

            // Temporary sparse grids for Godunov Fast Marching distances and accepted states.
            var distGrid = new SparseVoxelGrid<double>(grid.Origin, h, double.PositiveInfinity, halfWidth, maxActiveLeaves);
            var distAcc = distGrid.CreateAccessor();
            var srcAcc = grid.CreateAccessor();
            var heap = new FmmMinHeap();

            var result = new SparseVoxelGrid<double>(grid.Origin, h, resultBg, halfWidth, maxActiveLeaves);

            List<VdbBlockKey> rootKeys = grid.GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? entry = grid.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    if (entry.TileValue <= 0.0) {
                        if (!bgIsNeg)
                            result.SetTile(rk.X, rk.Y, rk.Z, negBand, false);
                    } else if (bgIsNeg) {
                        result.SetTile(rk.X, rk.Y, rk.Z, band, false);
                    }
                    continue;
                }
                VdbInternalNode<double> node = entry.Child;
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                    int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                    int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);

                    if (!node.HasChild(slot)) {
                        if (node.Values[slot] <= 0.0) {
                            if (!bgIsNeg)
                                result.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, negBand, false);
                        } else if (bgIsNeg) {
                            result.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, band, false);
                        }
                        continue;
                    }

                    VdbLeafNode<double> leaf = node.Children[slot]!;
                    for (int ls = 0; ls < VdbCoords.LeafSize; ++ls) {
                        double v = leaf.Values[ls];
                        int lx = ls & VdbCoords.LeafMask;
                        int ly = (ls >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                        int lz = ls >> (VdbCoords.LeafLog2 * 2);
                        int x = ox + lx, y = oy + ly, z = oz + lz;

                        if (v <= 0.0) {
                            // Keep original interior marked at distance 0 (never re-pushed).
                            distAcc.SetValueOn(x, y, z, 0.0);
                            double shifted = VdbBitOps.NormalizeZero(v - distance);
                            if (shifted <= negBand) {
                                if (!bgIsNeg)
                                    result.SetValueOff(x, y, z, negBand);
                            } else {
                                result.SetValueOn(x, y, z, shifted);
                            }
                        } else if (leaf.IsValueOnBySlot(ls) && v <= maxMarchDist) {
                            distAcc.SetValueOn(x, y, z, v);
                            heap.Push(new FmmNode(v, x, y, z));
                        }
                    }
                }
            }

            // Seed crossing-adjacent positive voxels across discontinuous jumps (e.g. raw SetTile/CSG).
            List<VdbLeafNode<double>> seedLeaves = grid.GetSortedLeaves();
            for (int i = 0; i < seedLeaves.Count; ++i) {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbLeafNode<double> leaf = seedLeaves[i];
                int ox = leaf.OriginX, oy = leaf.OriginY, oz = leaf.OriginZ;
                for (int ls = 0; ls < VdbCoords.LeafSize; ++ls) {
                    double v = leaf.Values[ls];
                    if (v > 0.0) continue;
                    int lx = ls & VdbCoords.LeafMask;
                    int ly = (ls >> VdbCoords.LeafLog2) & VdbCoords.LeafMask;
                    int lz = ls >> (VdbCoords.LeafLog2 * 2);
                    int x = ox + lx, y = oy + ly, z = oz + lz;
                    for (int n = 0; n < 18; n += 3) {
                        long lnx = (long)x + NeighborOffsets[n];
                        long lny = (long)y + NeighborOffsets[n + 1];
                        long lnz = (long)z + NeighborOffsets[n + 2];
                        if (lnx < int.MinValue || lnx > int.MaxValue ||
                            lny < int.MinValue || lny > int.MaxValue ||
                            lnz < int.MinValue || lnz > int.MaxValue) {
                            continue;
                        }
                        int nx = (int)lnx, ny = (int)lny, nz = (int)lnz;
                        double nv = srcAcc.GetValue(nx, ny, nz);
                        TrySeedCrossing(nx, ny, nz, v, nv, h, maxMarchDist, distAcc, heap);
                    }
                }
            }

            // Seed boundary faces of pure negative tiles (and positive tiles bordering negative background during Erode).
            for (int r = 0; r < rootKeys.Count; ++r) {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? entry = grid.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    VdbCoords.RootKeyToOrigin(rk, out int rx, out int ry, out int rz);
                    if (entry.TileValue <= 0.0)
                        SeedBoxFacesExterior(grid, srcAcc, distAcc, heap, rx, ry, rz, VdbCoords.RootDim, entry.TileValue, h, maxMarchDist);
                    else if (bgIsNeg)
                        SeedBoxFacesInterior(grid, srcAcc, distAcc, heap, rx, ry, rz, VdbCoords.RootDim, entry.TileValue, h, maxMarchDist);
                    continue;
                }
                VdbInternalNode<double> node = entry.Child;
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    if (node.HasChild(slot)) continue;
                    double tv = node.Values[slot];
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                    int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                    int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);
                    if (tv <= 0.0)
                        SeedBoxFacesExterior(grid, srcAcc, distAcc, heap, ox, oy, oz, VdbCoords.LeafDim, tv, h, maxMarchDist);
                    else if (bgIsNeg)
                        SeedBoxFacesInterior(grid, srcAcc, distAcc, heap, ox, oy, oz, VdbCoords.LeafDim, tv, h, maxMarchDist);
                }
            }

            // Accepted set: mark voxels popped from heap via a separate sparse byte grid (0=far, 1=accepted).
            var acceptedGrid = new SparseVoxelGrid<byte>(grid.Origin, h, 0, 0, maxActiveLeaves);
            var acceptedAcc = acceptedGrid.CreateAccessor();

            long maxFmmPops = Math.Max(65_536L, (long)maxActiveLeaves * VdbCoords.LeafSize * 2L);
            long pops = 0;
            while (heap.Count > 0) {
                ++pops;
                if (pops == 1 || (pops & 15) == 0)
                    onProgress?.Invoke();
                if ((pops & (CancelPollInterval - 1)) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                if (pops > maxFmmPops) {
                    throw new InvalidOperationException(
                        $"SparseLevelSetOps FMM exceeded pop budget ({maxFmmPops}) for MaxActiveLeaves ({maxActiveLeaves}).");
                }

                FmmNode cur = heap.Pop();
                if (cur.Dist > maxMarchDist)
                    break;
                if (acceptedAcc.GetValue(cur.X, cur.Y, cur.Z) != 0)
                    continue;

                double curDist = distAcc.GetValue(cur.X, cur.Y, cur.Z);
                if (cur.Dist > curDist)
                    continue;

                acceptedAcc.SetValueOn(cur.X, cur.Y, cur.Z, 1);

                for (int n = 0; n < 18; n += 3) {
                    long lnx = (long)cur.X + NeighborOffsets[n];
                    long lny = (long)cur.Y + NeighborOffsets[n + 1];
                    long lnz = (long)cur.Z + NeighborOffsets[n + 2];
                    if (lnx < int.MinValue || lnx > int.MaxValue ||
                        lny < int.MinValue || lny > int.MaxValue ||
                        lnz < int.MinValue || lnz > int.MaxValue) {
                        continue;
                    }
                    int nx = (int)lnx, ny = (int)lny, nz = (int)lnz;
                    if (acceptedAcc.GetValue(nx, ny, nz) != 0)
                        continue;
                    double nv = srcAcc.GetValue(nx, ny, nz);
                    if (nv <= 0.0)
                        continue;

                    double updated = SolveGodunovEikonal(nx, ny, nz, h, distAcc, acceptedAcc);
                    if (updated <= maxMarchDist && updated < distAcc.GetValue(nx, ny, nz)) {
                        // Preserve exact seeded positive narrow-band values instead of replacing with upwind estimate.
                        if (!srcAcc.IsValueOn(nx, ny, nz) || nv >= band) {
                            distAcc.SetValueOn(nx, ny, nz, updated);
                            heap.Push(new FmmNode(updated, nx, ny, nz));
                        }
                    }
                }
            }

            // Remap distances u -> phi' = u - distance into result grid.
            List<VdbLeafNode<double>> distLeaves = distGrid.GetSortedLeaves();
            var builtResultLeaves = new VdbLeafNode<double>?[distLeaves.Count];
            Action<int, int> remapBody = (idx, _) => {
                onProgress?.Invoke();
                cancellationToken.ThrowIfCancellationRequested();
                VdbLeafNode<double> dl = distLeaves[idx];
                VdbLeafNode<double>? srcLeaf = grid.TryGetLeaf(dl.LeafKey);
                VdbLeafNode<double>? existing = result.TryGetLeaf(dl.LeafKey);
                double srcTileFill = negBand;
                if (srcLeaf == null)
                    srcTileFill = grid.GetValue(dl.OriginX, dl.OriginY, dl.OriginZ) <= 0.0 ? negBand : band;

                var outLeaf = existing != null
                    ? new VdbLeafNode<double>(existing)
                    : new VdbLeafNode<double>(dl.OriginX, dl.OriginY, dl.OriginZ, srcTileFill, false);

                bool changed = existing != null;
                for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                    if (!dl.IsValueOnBySlot(slot)) {
                        // Keep unreached positive voxels in srcLeaf at +band (crucial when resultBg == -band during Erode).
                        if (srcLeaf != null && srcLeaf.Values[slot] > 0.0) {
                            if (!VdbBitOps.BitEqual(outLeaf.Values[slot], band) || outLeaf.IsValueOnBySlot(slot))
                                changed = true;
                            outLeaf.SetValueOffBySlot(slot, band);
                        }
                        continue;
                    }
                    if (srcLeaf != null && srcLeaf.Values[slot] <= 0.0)
                        continue;
                    double u = dl.Values[slot];
                    double phiNew = VdbBitOps.NormalizeZero(u - distance);
                    if (phiNew <= negBand) {
                        if (!VdbBitOps.BitEqual(outLeaf.Values[slot], negBand) || outLeaf.IsValueOnBySlot(slot))
                            changed = true;
                        outLeaf.SetValueOffBySlot(slot, negBand);
                    } else if (phiNew < band) {
                        outLeaf.SetValueOnBySlot(slot, phiNew);
                        changed = true;
                    } else {
                        if (!VdbBitOps.BitEqual(outLeaf.Values[slot], band) || outLeaf.IsValueOnBySlot(slot))
                            changed = true;
                        outLeaf.SetValueOffBySlot(slot, band);
                    }
                }
                if (changed)
                    builtResultLeaves[idx] = outLeaf;
            };

            RunParallelOrSerial(distLeaves.Count, () => 0, remapBody, allowParallel);

            for (int i = 0; i < builtResultLeaves.Length; ++i) {
                VdbLeafNode<double>? leaf = builtResultLeaves[i];
                if (leaf != null)
                    result.InsertLeaf(leaf);
            }

            result.Prune((x, y) => VdbBitOps.BitEqual(x, y));
            return result;
        }

        private static void TrySeedCrossing(
            int nx, int ny, int nz, double v, double nv, double h, double maxMarchDist,
            SparseGridAccessor<double> distAcc, FmmMinHeap heap)
        {
            if (nv <= 0.0 || distAcc.IsValueOn(nx, ny, nz))
                return;
            // Scale gap check when nv - v overflows (e.g. extreme values).
            double denom = nv - v;
            double dEst;
            if (denom > 0.0 && MathUtil.IsFinite(denom)) {
                dEst = (nv / denom) * h;
            } else {
                double snv = 0.5 * nv, sv = 0.5 * v;
                double sdenom = snv - sv;
                dEst = (sdenom > 0.0 && MathUtil.IsFinite(sdenom)) ? (snv / sdenom) * h : 0.5 * h;
            }
            dEst = Math.Min(nv, Math.Max(0.0, dEst));
            if (dEst <= maxMarchDist) {
                distAcc.SetValueOn(nx, ny, nz, dEst);
                heap.Push(new FmmNode(dEst, nx, ny, nz));
            }
        }

        private static void SeedBoxFacesExterior(
            SparseVoxelGrid<double> grid, SparseGridAccessor<double> srcAcc,
            SparseGridAccessor<double> distAcc, FmmMinHeap heap,
            int ox, int oy, int oz, int dim, double tv, double h, double maxMarchDist)
        {
            for (int face = 0; face < 6; ++face) {
                int axis = face >> 1;
                int dir = (face & 1) == 0 ? -1 : 1;
                long plane = (axis == 0 ? (long)ox : axis == 1 ? (long)oy : (long)oz) + (dir < 0 ? -1L : dim);
                if (plane < int.MinValue || plane > int.MaxValue)
                    continue;
                // Skip whole 128x128 face immediately if adjacent root super-block is also a pure negative tile.
                if (dim == VdbCoords.RootDim) {
                    long nx = axis == 0 ? plane : ox;
                    long ny = axis == 1 ? plane : oy;
                    long nz = axis == 2 ? plane : oz;
                    VdbRootEntry<double>? nbRoot = grid.TryGetRootEntry(VdbCoords.ToRootKey((int)nx, (int)ny, (int)nz));
                    if (nbRoot == null ? grid.BackgroundValue <= 0.0 : (nbRoot.Child == null && nbRoot.TileValue <= 0.0))
                        continue;
                }
                for (int v = 0; v < dim; ++v) {
                    for (int u = 0; u < dim; ++u) {
                        int nx = axis == 0 ? (int)plane : ox + u;
                        int ny = axis == 1 ? (int)plane : (axis == 0 ? oy + u : oy + v);
                        int nz = axis == 2 ? (int)plane : oz + v;
                        double nv = srcAcc.GetValue(nx, ny, nz);
                        TrySeedCrossing(nx, ny, nz, tv, nv, h, maxMarchDist, distAcc, heap);
                    }
                }
            }
        }

        private static void SeedBoxFacesInterior(
            SparseVoxelGrid<double> grid, SparseGridAccessor<double> srcAcc,
            SparseGridAccessor<double> distAcc, FmmMinHeap heap,
            int ox, int oy, int oz, int dim, double tv, double h, double maxMarchDist)
        {
            for (int face = 0; face < 6; ++face) {
                int axis = face >> 1;
                int dir = (face & 1) == 0 ? -1 : 1;
                long outPlane = (axis == 0 ? (long)ox : axis == 1 ? (long)oy : (long)oz) + (dir < 0 ? -1L : dim);
                int inPlane = (axis == 0 ? ox : axis == 1 ? oy : oz) + (dir < 0 ? 0 : dim - 1);
                if (outPlane < int.MinValue || outPlane > int.MaxValue)
                    continue;
                // Skip whole 128x128 face immediately if adjacent root super-block is also a pure positive tile.
                if (dim == VdbCoords.RootDim) {
                    long nx = axis == 0 ? outPlane : ox;
                    long ny = axis == 1 ? outPlane : oy;
                    long nz = axis == 2 ? outPlane : oz;
                    VdbRootEntry<double>? nbRoot = grid.TryGetRootEntry(VdbCoords.ToRootKey((int)nx, (int)ny, (int)nz));
                    if (nbRoot != null && nbRoot.Child == null && nbRoot.TileValue > 0.0)
                        continue;
                }
                for (int v = 0; v < dim; ++v) {
                    for (int u = 0; u < dim; ++u) {
                        int ix = axis == 0 ? inPlane : ox + u;
                        int iy = axis == 1 ? inPlane : (axis == 0 ? oy + u : oy + v);
                        int iz = axis == 2 ? inPlane : oz + v;
                        int oxn = axis == 0 ? (int)outPlane : ix;
                        int oyn = axis == 1 ? (int)outPlane : iy;
                        int ozn = axis == 2 ? (int)outPlane : iz;
                        double ov = srcAcc.GetValue(oxn, oyn, ozn);
                        if (ov <= 0.0)
                            TrySeedCrossing(ix, iy, iz, ov, tv, h, maxMarchDist, distAcc, heap);
                    }
                }
            }
        }

        private static double SolveGodunovEikonal(
            int x, int y, int z, double h,
            SparseGridAccessor<double> distAcc,
            SparseGridAccessor<byte> acceptedAcc)
        {
            double ux = Math.Min(
                AcceptedDist((long)x - 1, y, z, distAcc, acceptedAcc),
                AcceptedDist((long)x + 1, y, z, distAcc, acceptedAcc));
            double uy = Math.Min(
                AcceptedDist(x, (long)y - 1, z, distAcc, acceptedAcc),
                AcceptedDist(x, (long)y + 1, z, distAcc, acceptedAcc));
            double uz = Math.Min(
                AcceptedDist(x, y, (long)z - 1, distAcc, acceptedAcc),
                AcceptedDist(x, y, (long)z + 1, distAcc, acceptedAcc));

            // Sort a <= b <= c.
            double a = ux, b = uy, c = uz;
            if (a > b) { double t = a; a = b; b = t; }
            if (b > c) { double t = b; b = c; c = t; }
            if (a > b) { double t = a; a = b; b = t; }

            if (double.IsPositiveInfinity(a))
                return double.PositiveInfinity;

            // Shift by a and scale by 1/h to prevent h^2 overflow/underflow at extreme scales (2^+-515) and cancellation.
            double invH = 1.0 / h;
            double db = (b - a) * invH;
            if (double.IsPositiveInfinity(b) || 1.0 <= db) {
                double u1 = a + h;
                return MathUtil.IsFinite(u1) ? u1 : double.PositiveInfinity;
            }

            // 2D upwind: w^2 + (w - db)^2 = 1
            double disc2 = 2.0 - db * db;
            double w2 = disc2 >= 0.0 ? 0.5 * (db + Math.Sqrt(disc2)) : 1.0;
            double dc = (c - a) * invH;
            if (double.IsPositiveInfinity(c) || w2 <= dc) {
                double u2 = a + w2 * h;
                return MathUtil.IsFinite(u2) ? u2 : double.PositiveInfinity;
            }

            // 3D upwind: w^2 + (w - db)^2 + (w - dc)^2 = 1
            double s = db + dc;
            double diffBC = dc - db;
            double disc3 = 3.0 - (db * db + dc * dc + diffBC * diffBC);
            if (!MathUtil.IsFinite(disc3) || disc3 < 0.0) {
                double u2 = a + w2 * h;
                return MathUtil.IsFinite(u2) ? u2 : double.PositiveInfinity;
            }
            double w3 = (s + Math.Sqrt(disc3)) * (1.0 / 3.0);
            double u3 = a + w3 * h;
            return MathUtil.IsFinite(u3) ? u3 : double.PositiveInfinity;
        }

        private static double AcceptedDist(
            long x, long y, long z,
            SparseGridAccessor<double> distAcc,
            SparseGridAccessor<byte> acceptedAcc)
        {
            if (x < int.MinValue || x > int.MaxValue ||
                y < int.MinValue || y > int.MaxValue ||
                z < int.MinValue || z > int.MaxValue) {
                return double.PositiveInfinity;
            }
            return acceptedAcc.GetValue((int)x, (int)y, (int)z) != 0
                ? distAcc.GetValue((int)x, (int)y, (int)z)
                : double.PositiveInfinity;
        }

        private static SparseVoxelGrid<double> NegateDouble(
            SparseVoxelGrid<double> src, int cap, CancellationToken cancellationToken)
        {
            var dst = new SparseVoxelGrid<double>(src.Origin, src.VoxelSize, VdbBitOps.NormalizeZero(-src.BackgroundValue), src.HalfWidthVoxels, cap);
            List<VdbBlockKey> rootKeys = src.GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? entry = src.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    double tv = VdbBitOps.NormalizeZero(-entry.TileValue);
                    if (!VdbBitOps.BitEqual(tv, dst.BackgroundValue) || entry.IsTileActive)
                        dst.SetTile(rk.X, rk.Y, rk.Z, tv, entry.IsTileActive);
                    continue;
                }
                VdbInternalNode<double> node = entry.Child;
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                    int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                    int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);
                    if (!node.HasChild(slot)) {
                        double tv = VdbBitOps.NormalizeZero(-node.Values[slot]);
                        if (!VdbBitOps.BitEqual(tv, dst.BackgroundValue) || node.IsTileOn(slot))
                            dst.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, tv, node.IsTileOn(slot));
                    } else {
                        VdbLeafNode<double> sLeaf = node.Children[slot]!;
                        var dLeaf = new VdbLeafNode<double>(ox, oy, oz, dst.BackgroundValue, false);
                        Array.Copy(sLeaf.ActiveMask, dLeaf.ActiveMask, VdbCoords.LeafBitWords);
                        dLeaf.ActiveCount = sLeaf.ActiveCount;
                        for (int ls = 0; ls < VdbCoords.LeafSize; ++ls)
                            dLeaf.Values[ls] = VdbBitOps.NormalizeZero(-sLeaf.Values[ls]);
                        dst.InsertLeaf(dLeaf);
                    }
                }
            }
            return dst;
        }

        private static SparseVoxelGrid<double> ConvertFloatToDouble(
            SparseVoxelGrid<float> src, int cap, CancellationToken cancellationToken)
        {
            var dst = new SparseVoxelGrid<double>(src.Origin, src.VoxelSize, src.BackgroundValue, src.HalfWidthVoxels, cap);
            CopyTree(src, dst, v => VdbBitOps.NormalizeZero((double)v), cancellationToken);
            return dst;
        }

        private static SparseVoxelGrid<float> ConvertDoubleToFloat(
            SparseVoxelGrid<double> src, int cap, CancellationToken cancellationToken)
        {
            var dst = new SparseVoxelGrid<float>(src.Origin, src.VoxelSize, (float)src.BackgroundValue, src.HalfWidthVoxels, cap);
            CopyTree(src, dst, v => VdbBitOps.NormalizeZero((float)v), cancellationToken);
            return dst;
        }

        private static void CopyTree<TSrc, TDst>(
            SparseVoxelGrid<TSrc> src, SparseVoxelGrid<TDst> dst, Func<TSrc, TDst> convert, CancellationToken cancellationToken)
        {
            List<VdbBlockKey> rootKeys = src.GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<TSrc>? entry = src.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    TDst tv = convert(entry.TileValue);
                    if (!EqualityComparer<TDst>.Default.Equals(tv, dst.BackgroundValue) || entry.IsTileActive)
                        dst.SetTile(rk.X, rk.Y, rk.Z, tv, entry.IsTileActive);
                    continue;
                }
                VdbInternalNode<TSrc> node = entry.Child;
                for (int slot = 0; slot < VdbCoords.InternalSize; ++slot) {
                    int ix = slot & VdbCoords.InternalMask;
                    int iy = (slot >> VdbCoords.InternalLog2) & VdbCoords.InternalMask;
                    int iz = slot >> (VdbCoords.InternalLog2 * 2);
                    int ox = node.OriginX + (ix << VdbCoords.LeafLog2);
                    int oy = node.OriginY + (iy << VdbCoords.LeafLog2);
                    int oz = node.OriginZ + (iz << VdbCoords.LeafLog2);
                    if (!node.HasChild(slot)) {
                        TDst tv = convert(node.Values[slot]);
                        if (!EqualityComparer<TDst>.Default.Equals(tv, dst.BackgroundValue) || node.IsTileOn(slot))
                            dst.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, tv, node.IsTileOn(slot));
                    } else {
                        VdbLeafNode<TSrc> sLeaf = node.Children[slot]!;
                        var dLeaf = new VdbLeafNode<TDst>(ox, oy, oz, dst.BackgroundValue, false);
                        Array.Copy(sLeaf.ActiveMask, dLeaf.ActiveMask, VdbCoords.LeafBitWords);
                        dLeaf.ActiveCount = sLeaf.ActiveCount;
                        for (int ls = 0; ls < VdbCoords.LeafSize; ++ls)
                            dLeaf.Values[ls] = convert(sLeaf.Values[ls]);
                        dst.InsertLeaf(dLeaf);
                    }
                }
            }
        }

        private readonly struct CsgAccessorsDouble
        {
            public readonly SparseGridAccessor<double> A;
            public readonly SparseGridAccessor<double> B;
            public CsgAccessorsDouble(SparseGridAccessor<double> a, SparseGridAccessor<double> b) { A = a; B = b; }
        }

        private readonly struct FmmNode : IComparable<FmmNode>
        {
            public readonly double Dist;
            public readonly int X;
            public readonly int Y;
            public readonly int Z;

            public FmmNode(double dist, int x, int y, int z)
            {
                Dist = dist;
                X = x;
                Y = y;
                Z = z;
            }

            public int CompareTo(FmmNode other)
            {
                int c = Dist.CompareTo(other.Dist);
                if (c != 0) return c;
                c = Z.CompareTo(other.Z);
                if (c != 0) return c;
                c = Y.CompareTo(other.Y);
                if (c != 0) return c;
                return X.CompareTo(other.X);
            }
        }

        // Portable deterministic binary min-heap (no PriorityQueue<,> on netstandard2.0/net48).
        private sealed class FmmMinHeap
        {
            private FmmNode[] items = new FmmNode[256];
            private int count;

            public int Count => count;

            public void Push(FmmNode item)
            {
                if (count == items.Length)
                    Array.Resize(ref items, items.Length * 2);
                int i = count++;
                items[i] = item;
                while (i > 0) {
                    int parent = (i - 1) >> 1;
                    if (items[i].CompareTo(items[parent]) >= 0) break;
                    FmmNode tmp = items[i];
                    items[i] = items[parent];
                    items[parent] = tmp;
                    i = parent;
                }
            }

            public FmmNode Pop()
            {
                FmmNode top = items[0];
                int last = --count;
                if (last > 0) {
                    items[0] = items[last];
                    int i = 0;
                    while (true) {
                        int left = (i << 1) + 1;
                        if (left >= last) break;
                        int right = left + 1;
                        int smallest = (right < last && items[right].CompareTo(items[left]) < 0) ? right : left;
                        if (items[i].CompareTo(items[smallest]) <= 0) break;
                        FmmNode tmp = items[i];
                        items[i] = items[smallest];
                        items[smallest] = tmp;
                        i = smallest;
                    }
                }
                return top;
            }
        }
    }
}
