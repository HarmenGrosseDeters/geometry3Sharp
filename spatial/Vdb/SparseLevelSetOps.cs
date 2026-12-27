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

        /// <summary>Polynomial smooth union with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<double> SmoothUnion(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
            return BinaryOpDouble(a, b, CsgKind.SmoothUnion, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth intersection with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<double> SmoothIntersection(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
            return BinaryOpDouble(a, b, CsgKind.SmoothIntersection, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth difference (<c>a \ b</c>) with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<double> SmoothDifference(
            SparseVoxelGrid<double> a, SparseVoxelGrid<double> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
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

        /// <summary>Polynomial smooth union with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<float> SmoothUnion(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
            return BinaryOpFloat(a, b, CsgKind.SmoothUnion, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth intersection with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<float> SmoothIntersection(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
            return BinaryOpFloat(a, b, CsgKind.SmoothIntersection, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        /// <summary>Polynomial smooth difference (<c>a \ b</c>) with blend radius <paramref name="blendRadius"/> (&gt; 0, world units).</summary>
        public static SparseVoxelGrid<float> SmoothDifference(
            SparseVoxelGrid<float> a, SparseVoxelGrid<float> b, double blendRadius,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            ValidateBlendRadius(blendRadius);
            return BinaryOpFloat(a, b, CsgKind.SmoothDifference, blendRadius, maxActiveLeaves, allowParallel, cancellationToken);
        }

        // ---------- Morphological Offsets ----------

        /// <summary>
        /// Signed level-set offset (<c>offsetDistance &gt; 0</c> dilates outward; <c>&lt; 0</c> erodes inward).
        /// Uses deterministic 3D Godunov Fast Marching so offsets larger than the narrow band preserve a crisp zero level set.
        /// </summary>
        public static SparseVoxelGrid<double> Offset(
            SparseVoxelGrid<double> grid, double offsetDistance,
            int? maxActiveLeaves = null, bool allowParallel = true, CancellationToken cancellationToken = default)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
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

            // Erode(phi, d) = -Dilate(-phi, d)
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
            ValidateSmoothParams(iterations, weight);
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();

            double band = Math.Abs(grid.BackgroundValue);
            SparseVoxelGrid<double> src = grid.Clone();
            SparseVoxelGrid<double> dst = grid.Clone();
            List<VdbLeafNode<double>> srcLeaves = src.GetSortedLeaves();
            List<VdbLeafNode<double>> dstLeaves = dst.GetSortedLeaves();

            for (int iter = 0; iter < iterations; ++iter) {
                CancellationTokenCheck(cancellationToken);
                Action<int, SparseGridAccessor<double>> body = (idx, acc) => {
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
                            acc.GetValue(x - 1, y, z) + acc.GetValue(x + 1, y, z) +
                            acc.GetValue(x, y - 1, z) + acc.GetValue(x, y + 1, z) +
                            acc.GetValue(x, y, z - 1) + acc.GetValue(x, y, z + 1);
                        double next = c + weight * (sum * (1.0 / 6.0) - c);
                        dLeaf.Values[slot] = VdbBitOps.NormalizeZero(VdbBitOps.Clamp(next, -band, band));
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
            if (iterations < 0) throw new ArgumentOutOfRangeException(nameof(iterations), "Iterations must be non-negative.");
            if (!(dt > 0.0) || dt > 0.25 || !MathUtil.IsFinite(dt))
                throw new ArgumentOutOfRangeException(nameof(dt), "dt must be finite and in (0, 0.25].");
            if (iterations == 0 || grid.LeafCount == 0)
                return grid.Clone();

            double h = grid.VoxelSize;
            double band = Math.Abs(grid.BackgroundValue);
            double maxStep = 0.5 * h;
            double inv2h = 0.5 / h;
            double invH2 = 1.0 / (h * h);
            double inv4H2 = 0.25 * invH2;
            double stepScale = dt * h * h;

            SparseVoxelGrid<double> src = grid.Clone();
            SparseVoxelGrid<double> dst = grid.Clone();
            List<VdbLeafNode<double>> srcLeaves = src.GetSortedLeaves();
            List<VdbLeafNode<double>> dstLeaves = dst.GetSortedLeaves();

            for (int iter = 0; iter < iterations; ++iter) {
                CancellationTokenCheck(cancellationToken);
                Action<int, SparseGridAccessor<double>> body = (idx, acc) => {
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
                        double xp = acc.GetValue(x + 1, y, z), xm = acc.GetValue(x - 1, y, z);
                        double yp = acc.GetValue(x, y + 1, z), ym = acc.GetValue(x, y - 1, z);
                        double zp = acc.GetValue(x, y, z + 1), zm = acc.GetValue(x, y, z - 1);

                        double gx = (xp - xm) * inv2h;
                        double gy = (yp - ym) * inv2h;
                        double gz = (zp - zm) * inv2h;
                        double gradSq = gx * gx + gy * gy + gz * gz;
                        if (!(gradSq > 1e-12)) {
                            dLeaf.Values[slot] = c;
                            continue;
                        }

                        double dxx = (xp - 2.0 * c + xm) * invH2;
                        double dyy = (yp - 2.0 * c + ym) * invH2;
                        double dzz = (zp - 2.0 * c + zm) * invH2;

                        double dxy = (acc.GetValue(x + 1, y + 1, z) - acc.GetValue(x + 1, y - 1, z) -
                                      acc.GetValue(x - 1, y + 1, z) + acc.GetValue(x - 1, y - 1, z)) * inv4H2;
                        double dxz = (acc.GetValue(x + 1, y, z + 1) - acc.GetValue(x + 1, y, z - 1) -
                                      acc.GetValue(x - 1, y, z + 1) + acc.GetValue(x - 1, y, z - 1)) * inv4H2;
                        double dyz = (acc.GetValue(x, y + 1, z + 1) - acc.GetValue(x, y + 1, z - 1) -
                                      acc.GetValue(x, y - 1, z + 1) + acc.GetValue(x, y - 1, z - 1)) * inv4H2;

                        double num = (gy * gy + gz * gz) * dxx +
                                     (gx * gx + gz * gz) * dyy +
                                     (gx * gx + gy * gy) * dzz -
                                     2.0 * (gx * gy * dxy + gx * gz * dxz + gy * gz * dyz);

                        double delta = VdbBitOps.Clamp(stepScale * (num / gradSq), -maxStep, maxStep);
                        dLeaf.Values[slot] = VdbBitOps.NormalizeZero(VdbBitOps.Clamp(c + delta, -band, band));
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

        private enum CsgKind
        {
            Union,
            Intersection,
            Difference,
            SmoothUnion,
            SmoothIntersection,
            SmoothDifference
        }

        private static void ValidateCompatible<T>(SparseVoxelGrid<T> a, SparseVoxelGrid<T> b)
        {
            if (a == null) throw new ArgumentNullException(nameof(a));
            if (b == null) throw new ArgumentNullException(nameof(b));
            if (a.VoxelSize != b.VoxelSize)
                throw new ArgumentException("Grids must have identical VoxelSize for CSG operations.");
            if (a.Origin != b.Origin)
                throw new ArgumentException("Grids must have identical Origin for CSG operations.");
        }

        private static void ValidateBlendRadius(double k)
        {
            if (!(k > 0.0) || !MathUtil.IsFinite(k))
                throw new ArgumentOutOfRangeException(nameof(k), "Blend radius must be finite and strictly positive.");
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

        private static int ResolveCap(int? overrideCap, int defaultCap)
        {
            int cap = overrideCap ?? defaultCap;
            if (cap < 0) throw new ArgumentOutOfRangeException(nameof(overrideCap), "MaxActiveLeaves must be non-negative.");
            return cap;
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
            int outHalfWidth = Math.Max(a.HalfWidthVoxels, b.HalfWidthVoxels);
            double bgA = Math.Abs(a.BackgroundValue);
            double bgB = Math.Abs(b.BackgroundValue);
            double outBand = Math.Max(bgA, bgB);
            if (!(outBand > 0.0) || !MathUtil.IsFinite(outBand))
                outBand = outHalfWidth * a.VoxelSize;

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

        private static double EvalCsgScalar(
            double va, double vb, double bgA, double bgB, double outBand,
            CsgKind kind, double smoothK)
        {
            double rv;
            switch (kind) {
                case CsgKind.Union:
                    rv = Math.Min(va, vb);
                    break;
                case CsgKind.Intersection:
                    rv = Math.Max(va, vb);
                    break;
                case CsgKind.Difference:
                    rv = Math.Max(va, -vb);
                    break;
                case CsgKind.SmoothUnion:
                    if (Math.Abs(va) >= bgA && Math.Abs(vb) >= bgB)
                        return Math.Min(va, vb) >= 0.0 ? outBand : -outBand;
                    rv = SmoothMin(va, vb, smoothK);
                    break;
                case CsgKind.SmoothIntersection:
                    if (Math.Abs(va) >= bgA && Math.Abs(vb) >= bgB)
                        return Math.Max(va, vb) >= 0.0 ? outBand : -outBand;
                    rv = SmoothMax(va, vb, smoothK);
                    break;
                case CsgKind.SmoothDifference: {
                    double bb = -vb;
                    if (Math.Abs(va) >= bgA && Math.Abs(bb) >= bgB)
                        return Math.Max(va, bb) >= 0.0 ? outBand : -outBand;
                    rv = SmoothMax(va, bb, smoothK);
                    break;
                }
                default:
                    throw new ArgumentOutOfRangeException(nameof(kind));
            }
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

            // Temporary sparse grids for Godunov Fast Marching distances and accepted states.
            var distGrid = new SparseVoxelGrid<double>(grid.Origin, h, double.PositiveInfinity, halfWidth, maxActiveLeaves);
            var distAcc = distGrid.CreateAccessor();
            var srcAcc = grid.CreateAccessor();
            var heap = new FmmMinHeap();

            // Copy pure interior root/internal tiles straight to result later; seed all positive narrow-band voxels.
            var result = new SparseVoxelGrid<double>(grid.Origin, h, band, halfWidth, maxActiveLeaves);

            List<VdbBlockKey> rootKeys = grid.GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? entry = grid.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    if (entry.TileValue <= 0.0)
                        result.SetTile(rk.X, rk.Y, rk.Z, negBand, false);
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
                        if (node.Values[slot] <= 0.0)
                            result.SetLeafTile(ox >> VdbCoords.LeafLog2, oy >> VdbCoords.LeafLog2, oz >> VdbCoords.LeafLog2, negBand, false);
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
                            if (shifted <= negBand)
                                result.SetValueOff(x, y, z, negBand);
                            else
                                result.SetValueOn(x, y, z, shifted);
                        } else if (leaf.IsValueOnBySlot(ls) && v <= maxMarchDist) {
                            distAcc.SetValueOn(x, y, z, v);
                            heap.Push(new FmmNode(v, x, y, z));
                        }
                    }
                }
            }

            // Seed crossing-adjacent exterior voxels across discontinuous jumps (e.g. after raw SetTile/CSG).
            List<VdbLeafNode<double>> seedLeaves = grid.GetSortedLeaves();
            for (int i = 0; i < seedLeaves.Count; ++i) {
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
                        int nx = x + NeighborOffsets[n];
                        int ny = y + NeighborOffsets[n + 1];
                        int nz = z + NeighborOffsets[n + 2];
                        double nv = srcAcc.GetValue(nx, ny, nz);
                        if (nv <= 0.0) continue;
                        if (distAcc.IsValueOn(nx, ny, nz)) continue;
                        // Estimate crossing along edge [p (v <= 0), q (nv > 0)].
                        double denom = nv - v;
                        double dEst = denom > 0.0 ? (nv / denom) * h : h;
                        dEst = Math.Min(nv, Math.Max(0.0, dEst));
                        if (dEst <= maxMarchDist) {
                            distAcc.SetValueOn(nx, ny, nz, dEst);
                            heap.Push(new FmmNode(dEst, nx, ny, nz));
                        }
                    }
                }
            }

            // Accepted set: mark voxels popped from heap via a separate sparse byte grid (0=far, 1=accepted).
            var acceptedGrid = new SparseVoxelGrid<byte>(grid.Origin, h, 0, 0, maxActiveLeaves);
            var acceptedAcc = acceptedGrid.CreateAccessor();

            int pops = 0;
            while (heap.Count > 0) {
                if ((++pops & (CancelPollInterval - 1)) == 0)
                    cancellationToken.ThrowIfCancellationRequested();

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
                    if (lnx < int.MinValue + 1 || lnx > int.MaxValue - 1 ||
                        lny < int.MinValue + 1 || lny > int.MaxValue - 1 ||
                        lnz < int.MinValue + 1 || lnz > int.MaxValue - 1) {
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
                cancellationToken.ThrowIfCancellationRequested();
                VdbLeafNode<double> dl = distLeaves[idx];
                VdbLeafNode<double>? srcLeaf = grid.TryGetLeaf(dl.LeafKey);
                VdbLeafNode<double>? existing = result.TryGetLeaf(dl.LeafKey);
                var outLeaf = existing != null
                    ? new VdbLeafNode<double>(existing)
                    : new VdbLeafNode<double>(dl.OriginX, dl.OriginY, dl.OriginZ, band, false);

                bool changed = existing != null;
                for (int slot = 0; slot < VdbCoords.LeafSize; ++slot) {
                    if (!dl.IsValueOnBySlot(slot)) continue;
                    if (srcLeaf != null && srcLeaf.Values[slot] <= 0.0)
                        continue;
                    double u = dl.Values[slot];
                    double phiNew = VdbBitOps.NormalizeZero(u - distance);
                    if (phiNew <= negBand) {
                        outLeaf.SetValueOffBySlot(slot, negBand);
                        changed = true;
                    } else if (phiNew < band) {
                        outLeaf.SetValueOnBySlot(slot, phiNew);
                        changed = true;
                    } else {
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

        private static double SolveGodunovEikonal(
            int x, int y, int z, double h,
            SparseGridAccessor<double> distAcc,
            SparseGridAccessor<byte> acceptedAcc)
        {
            double ux = Math.Min(
                AcceptedDist(x - 1, y, z, distAcc, acceptedAcc),
                AcceptedDist(x + 1, y, z, distAcc, acceptedAcc));
            double uy = Math.Min(
                AcceptedDist(x, y - 1, z, distAcc, acceptedAcc),
                AcceptedDist(x, y + 1, z, distAcc, acceptedAcc));
            double uz = Math.Min(
                AcceptedDist(x, y, z - 1, distAcc, acceptedAcc),
                AcceptedDist(x, y, z + 1, distAcc, acceptedAcc));

            // Sort a <= b <= c.
            double a = ux, b = uy, c = uz;
            if (a > b) { double t = a; a = b; b = t; }
            if (b > c) { double t = b; b = c; c = t; }
            if (a > b) { double t = a; a = b; b = t; }

            if (double.IsPositiveInfinity(a))
                return double.PositiveInfinity;

            // 1D upwind
            double u1 = a + h;
            if (u1 <= b || double.IsPositiveInfinity(b))
                return u1;

            // 2D upwind: (u - a)^2 + (u - b)^2 = h^2
            double diffAB = b - a;
            double disc2 = 2.0 * h * h - diffAB * diffAB;
            double u2 = disc2 >= 0.0 ? 0.5 * (a + b + Math.Sqrt(disc2)) : u1;
            if (u2 <= c || double.IsPositiveInfinity(c))
                return u2;

            // 3D upwind: (u - a)^2 + (u - b)^2 + (u - c)^2 = h^2
            double s = a + b + c;
            double disc3 = s * s - 3.0 * (a * a + b * b + c * c - h * h);
            if (disc3 < 0.0)
                return u2;
            return (s + Math.Sqrt(disc3)) * (1.0 / 3.0);
        }

        private static double AcceptedDist(
            int x, int y, int z,
            SparseGridAccessor<double> distAcc,
            SparseGridAccessor<byte> acceptedAcc)
        {
            return acceptedAcc.GetValue(x, y, z) != 0 ? distAcc.GetValue(x, y, z) : double.PositiveInfinity;
        }

        private static SparseVoxelGrid<double> NegateDouble(
            SparseVoxelGrid<double> src, int cap, CancellationToken cancellationToken)
        {
            var dst = new SparseVoxelGrid<double>(src.Origin, src.VoxelSize, -src.BackgroundValue, src.HalfWidthVoxels, cap);
            List<VdbBlockKey> rootKeys = src.GetSortedRootKeys();
            for (int r = 0; r < rootKeys.Count; ++r) {
                cancellationToken.ThrowIfCancellationRequested();
                VdbBlockKey rk = rootKeys[r];
                VdbRootEntry<double>? entry = src.TryGetRootEntry(rk);
                if (entry == null) continue;
                if (entry.Child == null) {
                    dst.SetTile(rk.X, rk.Y, rk.Z, VdbBitOps.NormalizeZero(-entry.TileValue), entry.IsTileActive);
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
                    dst.SetTile(rk.X, rk.Y, rk.Z, convert(entry.TileValue), entry.IsTileActive);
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
