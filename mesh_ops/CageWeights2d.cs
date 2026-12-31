// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;
using System.Threading;
using g3;

namespace gs
{
    /// <summary>
    /// Weight formulation used by <see cref="CageWeights2d"/>.
    /// </summary>
    public enum CageWeightMethod
    {
        /// <summary>
        /// Closed-form Mean-Value Coordinates (Hormann and Floater 2006), evaluated without trigonometry.
        /// Exact linear reproduction and partition of unity everywhere inside and outside simple cages; weights may be negative outside concave regions.
        /// </summary>
        MeanValue = 0,

        /// <summary>
        /// Harmonic 2D cage weights (Joshi et al. 2007), solved on a constrained Delaunay interior mesh via cotangent Laplacian and <see cref="SparseCholesky"/>.
        /// Strictly non-negative inside concave cages with partition of unity and linear reproduction.
        /// </summary>
        Harmonic = 1
    }

    /// <summary>
    /// Outcome status of <see cref="CageWeights2d.Compute"/>.
    /// </summary>
    public enum CageWeightsStatus
    {
        /// <summary> <see cref="CageWeights2d.Compute"/> has not yet run on the current instance. </summary>
        NotComputed = 0,

        /// <summary> Weights were computed successfully. </summary>
        Success = 1,

        /// <summary> Input cage or target points are missing, non-finite, degenerate, or self-intersecting. </summary>
        InvalidInput = 2,

        /// <summary> Interior triangulation of the cage failed (harmonic mode only). </summary>
        TriangulationFailed = 3,

        /// <summary> Numerical solve failed (zero normalization sum or non-SPD Laplacian). </summary>
        SolveFailed = 4,

        /// <summary> Computation was cancelled through <see cref="CageWeights2d.Cancellation"/>. </summary>
        Cancelled = 5
    }

    /// <summary>
    /// Computes 2D cage deformation weights (Mean-Value or Harmonic) binding target points to a simple closed polygon cage,
    /// and deforms bound points in real time as exact affine combinations of deformed cage vertices.
    /// </summary>
    /// <remarks>
    /// <para>Both methods preserve partition of unity (sum of weights equals 1) and linear reproduction (deforming the cage by any
    /// translation, rotation, or affine transform reproduces the exact transform at interior points). Inputs are internally centered
    /// and scaled by an exact power of two, making power-of-two scaling bit-identical and UTM translations accurate.</para>
    /// <para>No platform transcendental functions are called; Mean-Value Coordinates use the cancellation-free algebraic half-angle
    /// tangent formula of Hormann and Floater (2006), and Harmonic weights compute cotangents purely as <c>dot / |cross|</c>.</para>
    /// <para>Parallel loops write disjoint rows without shared reductions, guaranteeing bit-for-bit identical output to serial execution.
    /// Instances are reusable across repeated <see cref="Compute"/> calls.</para>
    /// </remarks>
    public sealed class CageWeights2d
    {
        /// <summary> Simple closed cage polygon with at least 3 finite vertices and no self-intersections. </summary>
        public Polygon2d? Cage;

        /// <summary> Target 2D points to bind to <see cref="Cage"/>. </summary>
        public IReadOnlyList<Vector2d>? Points;

        /// <summary> Coordinate formulation to compute (default: <see cref="CageWeightMethod.MeanValue"/>). </summary>
        public CageWeightMethod Method = CageWeightMethod.MeanValue;

        /// <summary>
        /// Target edge length for interior triangulation in <see cref="CageWeightMethod.Harmonic"/> mode.
        /// When less than or equal to 0, defaults to <c>cageBounds.DiagonalLength / 16.0</c>.
        /// </summary>
        public double HarmonicTargetEdgeLength = 0.0;

        /// <summary> Enables deterministic parallel evaluation across query points when beneficial. </summary>
        public bool UseParallel = true;

        /// <summary> Optional cancellation token checked during validation, meshing, solve, and evaluation. </summary>
        public CancellationToken Cancellation = default;

        /// <summary> Status of the most recent <see cref="Compute"/> call. </summary>
        public CageWeightsStatus Status { get; private set; } = CageWeightsStatus.NotComputed;

        /// <summary> Human-readable failure detail when <see cref="Status"/> is not <see cref="CageWeightsStatus.Success"/>. </summary>
        public string Error { get; private set; } = "";

        /// <summary> Number of bound query points from the most recent successful <see cref="Compute"/> call. </summary>
        public int PointCount { get; private set; }

        /// <summary> Number of cage vertices from the most recent successful <see cref="Compute"/> call. </summary>
        public int CageVertexCount { get; private set; }

        /// <summary>
        /// Row-major weight matrix of length <c>PointCount * CageVertexCount</c>, where entry
        /// <c>pointIndex * CageVertexCount + cageVertexIndex</c> is the weight of that cage vertex for that point.
        /// Null when <see cref="Status"/> is not <see cref="CageWeightsStatus.Success"/>.
        /// </summary>
        public double[]? Weights { get; private set; }

        /// <summary> Returns the computed weight for <paramref name="pointIndex"/> and <paramref name="cageVertexIndex"/>. </summary>
        /// <exception cref="InvalidOperationException">Weights have not been computed successfully.</exception>
        /// <exception cref="ArgumentOutOfRangeException">An index is outside <c>[0, PointCount)</c> or <c>[0, CageVertexCount)</c>.</exception>
        public double GetWeight(int pointIndex, int cageVertexIndex)
        {
            double[]? weights = Weights;
            if (weights == null || Status != CageWeightsStatus.Success)
                throw new InvalidOperationException("CageWeights2d.GetWeight: weights have not been computed successfully.");
            if ((uint)pointIndex >= (uint)PointCount)
                throw new ArgumentOutOfRangeException(nameof(pointIndex));
            if ((uint)cageVertexIndex >= (uint)CageVertexCount)
                throw new ArgumentOutOfRangeException(nameof(cageVertexIndex));
            return weights[pointIndex * CageVertexCount + cageVertexIndex];
        }

        /// <summary>
        /// Computes cage weights for the current <see cref="Cage"/>, <see cref="Points"/>, and <see cref="Method"/>.
        /// Clears previous outputs before running so the instance can be safely reused.
        /// </summary>
        /// <returns><c>true</c> if <see cref="Status"/> is <see cref="CageWeightsStatus.Success"/>; otherwise <c>false</c>.</returns>
        public bool Compute()
        {
            Status = CageWeightsStatus.NotComputed;
            Error = "";
            PointCount = 0;
            CageVertexCount = 0;
            Weights = null;

            if (Cancellation.IsCancellationRequested)
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");

            if (Cage == null || Cage.VertexCount < 3)
                return Fail(CageWeightsStatus.InvalidInput, "Cage must be non-null and contain at least 3 vertices.");
            if (Points == null)
                return Fail(CageWeightsStatus.InvalidInput, "Points must be non-null.");
            if (Method != CageWeightMethod.MeanValue && Method != CageWeightMethod.Harmonic)
                return Fail(CageWeightsStatus.InvalidInput, "Unknown CageWeightMethod.");
            if (Method == CageWeightMethod.Harmonic && (!MathUtil.IsFinite(HarmonicTargetEdgeLength) || HarmonicTargetEdgeLength < 0.0))
                return Fail(CageWeightsStatus.InvalidInput, "HarmonicTargetEdgeLength must be finite and non-negative.");

            int m = Cage.VertexCount;
            int n = Points.Count;

            // Validate cage vertices and compute exact power-of-two normalization frame.
            double minX = double.PositiveInfinity, minY = double.PositiveInfinity;
            double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity;
            for (int i = 0; i < m; ++i) {
                Vector2d v = Cage[i];
                if (!MathUtil.IsFinite(v.x) || !MathUtil.IsFinite(v.y))
                    return Fail(CageWeightsStatus.InvalidInput, "Cage contains a non-finite vertex.");
                if (v.x < minX) minX = v.x;
                if (v.x > maxX) maxX = v.x;
                if (v.y < minY) minY = v.y;
                if (v.y > maxY) maxY = v.y;
            }

            double width = maxX - minX;
            double height = maxY - minY;
            double extent = width > height ? width : height;
            if (!MathUtil.IsFinite(width) || !MathUtil.IsFinite(height) || !(extent > 0.0))
                return Fail(CageWeightsStatus.InvalidInput, "Cage bounds are degenerate or non-finite.");

            int exp = CeilPow2Exponent(extent);
            if (exp < -1000 || exp > 1000)
                return Fail(CageWeightsStatus.InvalidInput, "Cage extent is outside the representable normalization range.");

            double invScale = Pow2(-exp);
            Vector2d origin = new Vector2d(0.5 * minX + 0.5 * maxX, 0.5 * minY + 0.5 * maxY);
            if (!MathUtil.IsFinite(origin.x) || !MathUtil.IsFinite(origin.y) || !MathUtil.IsFinite(invScale) || !(invScale > 0.0))
                return Fail(CageWeightsStatus.InvalidInput, "Cage normalization frame is non-finite.");

            var localCage = new Vector2d[m];
            for (int i = 0; i < m; ++i) {
                Vector2d v = Cage[i];
                double lx = (v.x - origin.x) * invScale;
                double ly = (v.y - origin.y) * invScale;
                if (!MathUtil.IsFinite(lx) || !MathUtil.IsFinite(ly))
                    return Fail(CageWeightsStatus.InvalidInput, "Normalized cage vertex is non-finite.");
                localCage[i] = new Vector2d(lx == 0.0 ? 0.0 : lx, ly == 0.0 ? 0.0 : ly);
            }

            string? invalidReason = ValidateSimplePolygon(localCage, Cancellation);
            if (Cancellation.IsCancellationRequested)
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
            if (invalidReason != null)
                return Fail(CageWeightsStatus.InvalidInput, invalidReason);

            // Validate target points and normalize into the same frame.
            var localPoints = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                Vector2d p = Points[i];
                if (!MathUtil.IsFinite(p.x) || !MathUtil.IsFinite(p.y))
                    return Fail(CageWeightsStatus.InvalidInput, "Points contains a non-finite coordinate.");
                double lx = (p.x - origin.x) * invScale;
                double ly = (p.y - origin.y) * invScale;
                if (!MathUtil.IsFinite(lx) || !MathUtil.IsFinite(ly))
                    return Fail(CageWeightsStatus.InvalidInput, "Normalized query point is non-finite.");
                localPoints[i] = new Vector2d(lx == 0.0 ? 0.0 : lx, ly == 0.0 ? 0.0 : ly);
            }

            if (n == 0) {
                PointCount = 0;
                CageVertexCount = m;
                Weights = Array.Empty<double>();
                Status = CageWeightsStatus.Success;
                return true;
            }

            double localWidth = width * invScale;
            double localHeight = height * invScale;
            double localDiag = Math.Sqrt(localWidth * localWidth + localHeight * localHeight);

            long weightEntries = (long)n * m;
            if (weightEntries > MaxWeightEntries)
                return Fail(CageWeightsStatus.InvalidInput, $"Weight matrix size {n} x {m} exceeds maximum supported entry count ({MaxWeightEntries}).");

            double[] weights = new double[weightEntries];
            bool ok = Method == CageWeightMethod.MeanValue
                ? ComputeMeanValue(localCage, localPoints, localDiag, weights)
                : ComputeHarmonic(localCage, localPoints, localDiag, invScale, weights);

            if (!ok)
                return false;

            PointCount = n;
            CageVertexCount = m;
            Weights = weights;
            Status = CageWeightsStatus.Success;
            return true;
        }

        const long MaxWeightEntries = int.MaxValue / sizeof(double);

        /// <summary>
        /// Evaluates deformed positions for all bound points given deformed cage vertex positions.
        /// </summary>
        /// <param name="deformedCage">New cage vertex coordinates, matching <see cref="CageVertexCount"/>.</param>
        /// <returns>An array of <see cref="PointCount"/> deformed 2D positions.</returns>
        public Vector2d[] Deform(IReadOnlyList<Vector2d> deformedCage)
        {
            if (Weights == null || Status != CageWeightsStatus.Success)
                throw new InvalidOperationException("CageWeights2d.Deform: weights have not been computed successfully.");
            var destination = new Vector2d[PointCount];
            DeformInto(deformedCage, destination);
            return destination;
        }

        /// <summary>
        /// Evaluates deformed positions into a caller-supplied output array (safe for in-place aliasing when
        /// <paramref name="deformedCage"/> and <paramref name="destination"/> reference the same array).
        /// Allocates only <c>O(CageVertexCount)</c> scratch arrays for translation-accurate offsets.
        /// </summary>
        /// <param name="deformedCage">New finite cage vertex coordinates, matching <see cref="CageVertexCount"/>.</param>
        /// <param name="destination">Output array of length at least <see cref="PointCount"/>.</param>
        /// <exception cref="InvalidOperationException">Weights have not been computed successfully.</exception>
        /// <exception cref="ArgumentNullException"><paramref name="deformedCage"/> or <paramref name="destination"/> is null.</exception>
        /// <exception cref="ArgumentException">Array lengths mismatch or <paramref name="deformedCage"/> contains a non-finite coordinate.</exception>
        public void DeformInto(IReadOnlyList<Vector2d> deformedCage, Vector2d[] destination)
        {
            double[]? weights = Weights;
            if (weights == null || Status != CageWeightsStatus.Success)
                throw new InvalidOperationException("CageWeights2d.DeformInto: weights have not been computed successfully.");
            if (deformedCage == null)
                throw new ArgumentNullException(nameof(deformedCage));
            if (destination == null)
                throw new ArgumentNullException(nameof(destination));
            int m = CageVertexCount;
            int n = PointCount;
            if (deformedCage.Count != m)
                throw new ArgumentException($"Expected {m} deformed cage vertices, got {deformedCage.Count}.", nameof(deformedCage));
            if (destination.Length < n)
                throw new ArgumentException($"Destination length {destination.Length} is smaller than PointCount {n}.", nameof(destination));
            if (n == 0)
                return;

            // Validate all vertices and snapshot offsets before writing destination so aliasing is safe.
            Vector2d d0 = deformedCage[0];
            if (!MathUtil.IsFinite(d0.x) || !MathUtil.IsFinite(d0.y))
                throw new ArgumentException("Deformed cage contains a non-finite vertex at index 0.", nameof(deformedCage));

            var relX = new double[m];
            var relY = new double[m];
            bool useAnchored = true;
            for (int j = 1; j < m; ++j) {
                Vector2d dj = deformedCage[j];
                if (!MathUtil.IsFinite(dj.x) || !MathUtil.IsFinite(dj.y))
                    throw new ArgumentException($"Deformed cage contains a non-finite vertex at index {j}.", nameof(deformedCage));
                double rx = dj.x - d0.x;
                double ry = dj.y - d0.y;
                if (!MathUtil.IsFinite(rx) || !MathUtil.IsFinite(ry)) {
                    useAnchored = false;
                    break;
                }
                relX[j] = rx;
                relY[j] = ry;
            }

            if (useAnchored) {
                // Anchor affine combination at deformedCage[0] so large translations (e.g. UTM) never amplify weight rounding.
                if (UseParallel && n >= 256) {
                    gParallel.ForRange(n, i => DeformRowAnchored(weights, i * m, m, d0, relX, relY, destination, i));
                } else {
                    for (int i = 0; i < n; ++i)
                        DeformRowAnchored(weights, i * m, m, d0, relX, relY, destination, i);
                }
            } else {
                // Extreme coordinates spanning opposite sides of +-1e308: halve before summing to avoid intermediate overflow.
                var halfX = new double[m];
                var halfY = new double[m];
                for (int j = 0; j < m; ++j) {
                    Vector2d dj = deformedCage[j];
                    halfX[j] = 0.5 * dj.x;
                    halfY[j] = 0.5 * dj.y;
                }
                if (UseParallel && n >= 256) {
                    gParallel.ForRange(n, i => DeformRowHalved(weights, i * m, m, halfX, halfY, destination, i));
                } else {
                    for (int i = 0; i < n; ++i)
                        DeformRowHalved(weights, i * m, m, halfX, halfY, destination, i);
                }
            }
        }

        static void DeformRowAnchored(double[] weights, int row, int m, Vector2d d0, double[] relX, double[] relY, Vector2d[] destination, int outIdx)
        {
            double sx = 0.0;
            double sy = 0.0;
            for (int j = 1; j < m; ++j) {
                double w = weights[row + j];
                sx += w * relX[j];
                sy += w * relY[j];
            }
            destination[outIdx] = new Vector2d(d0.x + sx, d0.y + sy);
        }

        static void DeformRowHalved(double[] weights, int row, int m, double[] halfX, double[] halfY, Vector2d[] destination, int outIdx)
        {
            double sx = 0.0;
            double sy = 0.0;
            for (int j = 0; j < m; ++j) {
                double w = weights[row + j];
                sx += w * halfX[j];
                sy += w * halfY[j];
            }
            destination[outIdx] = new Vector2d(2.0 * sx, 2.0 * sy);
        }

        bool ComputeMeanValue(Vector2d[] localCage, Vector2d[] localPoints, double localDiag, double[] weights)
        {
            int m = localCage.Length;
            int n = localPoints.Length;
            double eps = 1e-13 * localDiag;
            int failedIndex = -1;
            int cancelled = 0;

            void EvalRow(int idx, Vector2d[] sBuf, double[] rBuf, double[] tBuf)
            {
                if (Volatile.Read(ref cancelled) != 0)
                    return;
                if ((idx & 63) == 0 && Cancellation.IsCancellationRequested) {
                    Volatile.Write(ref cancelled, 1);
                    return;
                }
                if (!ComputeMeanValuePoint(localCage, localPoints[idx], eps, sBuf, rBuf, tBuf, weights, idx * m)) {
                    while (true) {
                        int cur = Volatile.Read(ref failedIndex);
                        if (cur != -1 && idx >= cur)
                            break;
                        if (Interlocked.CompareExchange(ref failedIndex, idx, cur) == cur)
                            break;
                    }
                }
            }

            if (UseParallel && n >= 64) {
                gParallel.ForRange(n,
                    () => (new Vector2d[m], new double[m], new double[m]),
                    (idx, buf) => EvalRow(idx, buf.Item1, buf.Item2, buf.Item3));
            } else {
                var sBuf = new Vector2d[m];
                var rBuf = new double[m];
                var tBuf = new double[m];
                for (int idx = 0; idx < n; ++idx) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
                    if (!ComputeMeanValuePoint(localCage, localPoints[idx], eps, sBuf, rBuf, tBuf, weights, idx * m))
                        return Fail(CageWeightsStatus.SolveFailed, $"Mean-value normalization failed at point {idx}.");
                }
            }

            if (cancelled != 0 || Cancellation.IsCancellationRequested)
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
            if (failedIndex >= 0)
                return Fail(CageWeightsStatus.SolveFailed, $"Mean-value normalization failed at point {failedIndex}.");
            return true;
        }

        static bool ComputeMeanValuePoint(
            Vector2d[] cage,
            Vector2d p,
            double eps,
            Vector2d[] s,
            double[] r,
            double[] t,
            double[] weights,
            int row)
        {
            int m = cage.Length;
            double maxAbs = 0.0;
            for (int i = 0; i < m; ++i) {
                double sx = cage[i].x - p.x;
                double sy = cage[i].y - p.y;
                s[i] = new Vector2d(sx, sy);
                double ax = Math.Abs(sx);
                double ay = Math.Abs(sy);
                if (ax > maxAbs) maxAbs = ax;
                if (ay > maxAbs) maxAbs = ay;
            }

            // Rescale extreme far-field offsets to prevent overflow in s_i x s_{i+1} and r_i * r_{i+1}.
            double localEps = eps;
            if (maxAbs > 1e100) {
                int e = Math.Min(CeilPow2Exponent(maxAbs), 1022);
                double inv = Pow2(-e);
                if (!(inv > 0.0) || !MathUtil.IsFinite(inv))
                    return false;
                for (int i = 0; i < m; ++i)
                    s[i] = new Vector2d(s[i].x * inv, s[i].y * inv);
                localEps = eps * inv;
            }

            for (int i = 0; i < m; ++i) {
                double ri = Math.Sqrt(s[i].x * s[i].x + s[i].y * s[i].y);
                r[i] = ri;
                if (ri <= localEps) {
                    weights[row + i] = 1.0;
                    return true;
                }
            }

            // Hormann and Floater (2006) Algorithm 1: cancellation-free algebraic half-angle tangent.
            for (int i = 0; i < m; ++i) {
                int next = i + 1 == m ? 0 : i + 1;
                double siX = s[i].x, siY = s[i].y;
                double snX = s[next].x, snY = s[next].y;
                double ri = r[i];
                double rn = r[next];
                double area = siX * snY - siY * snX;
                double dot = siX * snX + siY * snY;

                if (Math.Abs(area) <= localEps * (ri + rn) && dot < 0.0) {
                    double denom = ri + rn;
                    weights[row + i] = rn / denom;
                    weights[row + next] = ri / denom;
                    return true;
                }

                double rr = ri * rn;
                t[i] = dot >= 0.0 ? area / (rr + dot) : (rr - dot) / area;
            }

            double weightSum = 0.0;
            for (int i = 0; i < m; ++i) {
                int prev = i == 0 ? m - 1 : i - 1;
                double wi = (t[prev] + t[i]) / r[i];
                weights[row + i] = wi;
                weightSum += wi;
            }

            if (!MathUtil.IsFinite(weightSum) || Math.Abs(weightSum) == 0.0)
                return false;

            double invSum = 1.0 / weightSum;
            for (int i = 0; i < m; ++i) {
                double w = weights[row + i] * invSum;
                if (!MathUtil.IsFinite(w))
                    return false;
                weights[row + i] = w;
            }
            return true;
        }

        bool ComputeHarmonic(Vector2d[] localCage, Vector2d[] localPoints, double localDiag, double invScale, double[] weights)
        {
            int m = localCage.Length;
            int n = localPoints.Length;

            // Build constrained input: ring defines the interior domain, segments tag each cage edge with Marker = edgeIdx + 1.
            var ringIdx = new int[m];
            var segments = new List<Mesh2Segment>(m);
            for (int j = 0; j < m; ++j) {
                ringIdx[j] = j;
                segments.Add(new Mesh2Segment(j, j + 1 == m ? 0 : j + 1, marker: j + 1));
            }
            var input = new ConstrainedMesh2Input {
                Points = new List<Vector2d>(localCage),
                Rings = new List<Mesh2Ring> { new Mesh2Ring(ringIdx, hole: false, marker: 0) },
                Segments = segments
            };

            double targetH = HarmonicTargetEdgeLength > 0.0 ? HarmonicTargetEdgeLength * invScale : localDiag / 16.0;
            if (!(targetH > 0.0) || !MathUtil.IsFinite(targetH))
                return Fail(CageWeightsStatus.InvalidInput, "Effective HarmonicTargetEdgeLength is non-finite or zero.");
            double maxArea = (Math.Sqrt(3.0) * 0.25) * targetH * targetH;
            if (!(maxArea > 0.0) || !MathUtil.IsFinite(maxArea))
                return Fail(CageWeightsStatus.InvalidInput, "Derived maximum triangle area is non-finite or zero.");

            double defaultSteinerLimit = 10.0 * (2.0 * m) + 100000.0;
            double localArea = Math.Abs(ComputeAnchoredSignedArea2(localCage)) * 0.5;
            if (localArea / maxArea > 2.0 * (m + defaultSteinerLimit) + 4.0)
                return Fail(CageWeightsStatus.TriangulationFailed, "HarmonicTargetEdgeLength is too fine for the default Steiner limit.");

            var mesher = new QualityMesh2 {
                MinAngle = 20.0,
                MaxArea = maxArea,
                Conforming = false
            };

            ConstrainedTriangulation2Result triResult;
            try {
                triResult = mesher.Compute(input, Cancellation);
            } catch (OperationCanceledException) {
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
            } catch (Exception ex) {
                return Fail(CageWeightsStatus.TriangulationFailed, ex.Message);
            }

            if (Cancellation.IsCancellationRequested)
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
            if (triResult.Status != Triangulation2Status.Success || triResult.Mesh == null || triResult.Mesh.TriangleCount == 0)
                return Fail(CageWeightsStatus.TriangulationFailed, triResult.FailureDetail ?? triResult.Status.ToString());
            if (triResult.Mesh.SteinerLimitReached)
                return Fail(CageWeightsStatus.TriangulationFailed, "Interior triangulation hit SteinerLimit before meeting HarmonicTargetEdgeLength.");
            if (triResult.Mesh.DroppedInputPoints.Length > 0 || triResult.Mesh.DroppedInputSegments.Length > 0)
                return Fail(CageWeightsStatus.TriangulationFailed, "Cage vertices or edges were dropped during triangulation (feature narrower than 2^-41 tolerance).");

            ConstrainedMesh2 mesh = triResult.Mesh;
            int nv = mesh.Vertices.Count;
            int nt = mesh.TriangleCount;

            long meshWeightEntries = (long)nv * m;
            if (meshWeightEntries > MaxWeightEntries)
                return Fail(CageWeightsStatus.TriangulationFailed, $"Harmonic mesh weight matrix {nv} x {m} exceeds maximum supported entry count ({MaxWeightEntries}).");

            var meshToCage = new int[nv];
            for (int i = 0; i < nv; ++i)
                meshToCage[i] = -1;
            for (int j = 0; j < m; ++j) {
                int mv = mesh.InputToVertex[j];
                if (mv < 0 || mv >= nv || meshToCage[mv] >= 0)
                    return Fail(CageWeightsStatus.TriangulationFailed, "Cage vertices were merged during triangulation.");
                meshToCage[mv] = j;
            }

            // Identify boundary vertices from mesh topology.
            var isBoundary = new bool[nv];
            for (int t = 0; t < nt; ++t) {
                Index3i tri = mesh.Triangles[t];
                Index3i nbs = mesh.Neighbours[t];
                for (int k = 0; k < 3; ++k) {
                    if (nbs[k] < 0) {
                        isBoundary[tri[(k + 1) % 3]] = true;
                        isBoundary[tri[(k + 2) % 3]] = true;
                    }
                }
            }

            // Record candidate cage edge indices for boundary Steiner vertices from subsegment markers.
            var steinerCandidates = new Dictionary<int, List<int>>();
            for (int s = 0; s < mesh.Subsegments.Count; ++s) {
                Mesh2Subsegment sub = mesh.Subsegments[s];
                AddSteinerMarker(sub.A, sub, isBoundary, meshToCage, steinerCandidates);
                AddSteinerMarker(sub.B, sub, isBoundary, meshToCage, steinerCandidates);
            }

            // Assign exact linear boundary weights (at most 2 nonzero cage vertices per mesh boundary vertex).
            var bdyCageA = new int[nv];
            var bdyCageB = new int[nv];
            var bdyWeightA = new double[nv];
            var bdyWeightB = new double[nv];
            for (int i = 0; i < nv; ++i) {
                bdyCageA[i] = -1;
                bdyCageB[i] = -1;
            }

            for (int v = 0; v < nv; ++v) {
                if (!isBoundary[v])
                    continue;
                int cageIdx = meshToCage[v];
                if (cageIdx >= 0) {
                    bdyCageA[v] = cageIdx;
                    bdyWeightA[v] = 1.0;
                    continue;
                }

                Vector2d pv = mesh.Vertices[v];
                int edgeIdx = SelectHostCageEdge(pv, localCage, steinerCandidates.TryGetValue(v, out List<int>? cands) ? cands : null);
                int nextIdx = edgeIdx + 1 == m ? 0 : edgeIdx + 1;
                double u = ProjectOntoSegmentParam(pv, localCage[edgeIdx], localCage[nextIdx]);
                bdyCageA[v] = edgeIdx;
                bdyWeightA[v] = 1.0 - u;
                bdyCageB[v] = nextIdx;
                bdyWeightB[v] = u;
            }

            // Map interior vertices to solver unknowns.
            var interiorIdx = new int[nv];
            int nInt = 0;
            for (int v = 0; v < nv; ++v)
                interiorIdx[v] = isBoundary[v] ? -1 : nInt++;

            // Dense harmonic weight table across all mesh vertices (nv x m).
            var meshWeights = new double[meshWeightEntries];
            for (int v = 0; v < nv; ++v) {
                if (!isBoundary[v])
                    continue;
                int row = v * m;
                meshWeights[row + bdyCageA[v]] += bdyWeightA[v];
                if (bdyCageB[v] >= 0)
                    meshWeights[row + bdyCageB[v]] += bdyWeightB[v];
            }

            if (nInt > 0) {
                // Assemble symmetric positive-definite cotangent Laplacian purely algebraically (cot = dot / |cross|).
                var edgeWeights = new Dictionary<long, double>(EdgeKeyComparer.Instance);
                for (int t = 0; t < nt; ++t) {
                    Index3i tri = mesh.Triangles[t];
                    for (int k = 0; k < 3; ++k) {
                        int apex = tri[k];
                        int u = tri[(k + 1) % 3];
                        int v = tri[(k + 2) % 3];
                        Vector2d pa = mesh.Vertices[apex];
                        Vector2d pu = mesh.Vertices[u];
                        Vector2d pv = mesh.Vertices[v];
                        double e1x = pu.x - pa.x, e1y = pu.y - pa.y;
                        double e2x = pv.x - pa.x, e2y = pv.y - pa.y;
                        double dot = e1x * e2x + e1y * e2y;
                        double crossAbs = Math.Abs(e1x * e2y - e1y * e2x);
                        double halfCot = crossAbs > 0.0 ? 0.5 * dot / crossAbs : 0.0;
                        long key = MakeEdgeKey(u, v);
                        if (edgeWeights.TryGetValue(key, out double cur))
                            edgeWeights[key] = cur + halfCot;
                        else
                            edgeWeights[key] = halfCot;
                    }
                }

                // Sort keys so diagonal, Cholesky assembly, and RHS accumulation follow a deterministic order.
                var sortedKeys = new List<long>(edgeWeights.Keys);
                sortedKeys.Sort();

                var diag = new double[nInt];
                var rhsTerms = new List<(int row, double coeff)>[m];
                for (int j = 0; j < m; ++j)
                    rhsTerms[j] = new List<(int row, double coeff)>();

                var chol = new SparseCholesky(nInt);
                for (int eIdx = 0; eIdx < sortedKeys.Count; ++eIdx) {
                    long key = sortedKeys[eIdx];
                    double w = edgeWeights[key];
                    // Clamping tiny negative cotangent sums guarantees an M-matrix (strictly non-negative harmonic weights).
                    if (w <= 0.0)
                        continue;
                    int u = (int)(key >> 32);
                    int v = (int)(key & 0xFFFFFFFFL);
                    int iu = interiorIdx[u];
                    int iv = interiorIdx[v];
                    if (iu >= 0 && iv >= 0) {
                        diag[iu] += w;
                        diag[iv] += w;
                        chol.Add(iu, iv, -w);
                    } else if (iu >= 0) {
                        diag[iu] += w;
                        AddRhsContribution(rhsTerms, iu, v, w, bdyCageA, bdyCageB, bdyWeightA, bdyWeightB);
                    } else if (iv >= 0) {
                        diag[iv] += w;
                        AddRhsContribution(rhsTerms, iv, u, w, bdyCageA, bdyCageB, bdyWeightA, bdyWeightB);
                    }
                }

                for (int i = 0; i < nInt; ++i) {
                    if (!(diag[i] > 0.0) || !MathUtil.IsFinite(diag[i]))
                        return Fail(CageWeightsStatus.SolveFailed, $"Laplacian diagonal is non-positive at interior unknown {i}.");
                    chol.Add(i, i, diag[i]);
                }

                if (Cancellation.IsCancellationRequested)
                    return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");

                if (!chol.Factorize())
                    return Fail(CageWeightsStatus.SolveFailed, chol.Error ?? "SparseCholesky factorization failed.");

                var rhs = new double[nInt];
                var sol = new double[nInt];
                for (int j = 0; j < m; ++j) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
                    Array.Clear(rhs, 0, nInt);
                    List<(int row, double coeff)> terms = rhsTerms[j];
                    for (int k = 0; k < terms.Count; ++k)
                        rhs[terms[k].row] += terms[k].coeff;
                    chol.Solve(rhs, sol);
                    for (int v = 0; v < nv; ++v) {
                        int iv = interiorIdx[v];
                        if (iv >= 0) {
                            double val = sol[iv];
                            if (!MathUtil.IsFinite(val))
                                return Fail(CageWeightsStatus.SolveFailed, $"Non-finite harmonic weight solved for cage vertex {j}.");
                            meshWeights[v * m + j] = val;
                        }
                    }
                }

                for (int v = 0; v < nv; ++v) {
                    if (interiorIdx[v] < 0)
                        continue;
                    int row = v * m;
                    double rowSum = 0.0;
                    for (int j = 0; j < m; ++j)
                        rowSum += meshWeights[row + j];
                    if (!MathUtil.IsFinite(rowSum) || Math.Abs(rowSum - 1.0) > 1e-6)
                        return Fail(CageWeightsStatus.SolveFailed, $"Harmonic weight partition-of-unity check failed at mesh vertex {v} (sum={rowSum}).");
                }
            }

            // Locate each query point and interpolate barycentrically (outside points project onto the nearest cage edge).
            int cancelled = 0;
            void EvalQuery(int qIdx)
            {
                if (Volatile.Read(ref cancelled) != 0)
                    return;
                if ((qIdx & 63) == 0 && Cancellation.IsCancellationRequested) {
                    Volatile.Write(ref cancelled, 1);
                    return;
                }
                EvaluateHarmonicPoint(mesh, localCage, meshWeights, m, localPoints[qIdx], weights, qIdx * m);
            }

            if (UseParallel && n >= 64) {
                gParallel.ForRange(n, EvalQuery);
            } else {
                for (int qIdx = 0; qIdx < n; ++qIdx) {
                    if (Cancellation.IsCancellationRequested)
                        return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
                    EvaluateHarmonicPoint(mesh, localCage, meshWeights, m, localPoints[qIdx], weights, qIdx * m);
                }
            }

            if (cancelled != 0 || Cancellation.IsCancellationRequested)
                return Fail(CageWeightsStatus.Cancelled, "Computation was cancelled.");
            return true;
        }

        static void EvaluateHarmonicPoint(
            ConstrainedMesh2 mesh,
            Vector2d[] localCage,
            double[] meshWeights,
            int m,
            Vector2d p,
            double[] outWeights,
            int row)
        {
            if (Math.Abs(p.x) <= 1e69 && Math.Abs(p.y) <= 1e69 && mesh.TryLocate(p, out int triId)) {
                Index3i tri = mesh.Triangles[triId];
                Vector2d a = mesh.Vertices[tri.a];
                Vector2d b = mesh.Vertices[tri.b];
                Vector2d c = mesh.Vertices[tri.c];
                double v0x = b.x - a.x, v0y = b.y - a.y;
                double v1x = c.x - a.x, v1y = c.y - a.y;
                double v2x = p.x - a.x, v2y = p.y - a.y;
                double area2 = v0x * v1y - v0y * v1x;
                if (area2 != 0.0) {
                    double l1 = (v2x * v1y - v2y * v1x) / area2;
                    double l2 = (v0x * v2y - v0y * v2x) / area2;
                    double l0 = 1.0 - l1 - l2;
                    int ra = tri.a * m;
                    int rb = tri.b * m;
                    int rc = tri.c * m;
                    for (int j = 0; j < m; ++j)
                        outWeights[row + j] = l0 * meshWeights[ra + j] + l1 * meshWeights[rb + j] + l2 * meshWeights[rc + j];
                    return;
                }
            }

            // Outside the cage (or beyond TryLocate coordinate limit): project onto the nearest cage edge.
            int bestEdge = 0;
            double bestU = 0.0;
            double pMax = Math.Max(Math.Abs(p.x), Math.Abs(p.y));
            if (pMax > 1e100) {
                // Far-field exact ordering: ||p - q||^2 - ||p||^2 = -2 ||p|| (pHat . q) + ||q||^2.
                // Maximize (pHat . q) first, breaking ties by smallest ||q||^2 so huge |p| never swallows O(1) cage offsets.
                double invP = Pow2(-Math.Min(CeilPow2Exponent(pMax), 1022));
                double phx = p.x * invP;
                double phy = p.y * invP;
                double bestDot = double.NegativeInfinity;
                double bestQ2 = double.PositiveInfinity;
                for (int e = 0; e < m; ++e) {
                    int next = e + 1 == m ? 0 : e + 1;
                    Vector2d a = localCage[e];
                    Vector2d b = localCage[next];
                    double u = ProjectOntoSegmentParamFar(phx, phy, a, b);
                    double qx = a.x + u * (b.x - a.x);
                    double qy = a.y + u * (b.y - a.y);
                    double dot = phx * qx + phy * qy;
                    double q2 = qx * qx + qy * qy;
                    if (dot > bestDot || (dot == bestDot && q2 < bestQ2)) {
                        bestDot = dot;
                        bestQ2 = q2;
                        bestEdge = e;
                        bestU = u;
                    }
                }
            } else {
                double bestDist2 = double.PositiveInfinity;
                for (int e = 0; e < m; ++e) {
                    int next = e + 1 == m ? 0 : e + 1;
                    double d2 = PointToSegmentDistSq(p, localCage[e], localCage[next], out double u);
                    if (d2 < bestDist2) {
                        bestDist2 = d2;
                        bestEdge = e;
                        bestU = u;
                    }
                }
            }
            int bestNext = bestEdge + 1 == m ? 0 : bestEdge + 1;
            outWeights[row + bestEdge] = 1.0 - bestU;
            outWeights[row + bestNext] = bestU;
        }

        static double ProjectOntoSegmentParamFar(double phx, double phy, Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double len2 = dx * dx + dy * dy;
            if (!(len2 > 0.0))
                return 0.0;
            double pDotD = phx * dx + phy * dy;
            if (pDotD > 0.0)
                return 1.0;
            if (pDotD < 0.0)
                return 0.0;
            double u = -(a.x * dx + a.y * dy) / len2;
            if (!(u > 0.0)) return 0.0;
            if (u >= 1.0) return 1.0;
            return u;
        }

        static void AddRhsContribution(
            List<(int row, double coeff)>[] rhsTerms,
            int interiorRow,
            int boundaryVertex,
            double edgeWeight,
            int[] bdyCageA,
            int[] bdyCageB,
            double[] bdyWeightA,
            double[] bdyWeightB)
        {
            int ca = bdyCageA[boundaryVertex];
            if (ca >= 0) {
                double c = edgeWeight * bdyWeightA[boundaryVertex];
                if (c != 0.0)
                    rhsTerms[ca].Add((interiorRow, c));
            }
            int cb = bdyCageB[boundaryVertex];
            if (cb >= 0) {
                double c = edgeWeight * bdyWeightB[boundaryVertex];
                if (c != 0.0)
                    rhsTerms[cb].Add((interiorRow, c));
            }
        }

        static void AddSteinerMarker(
            int v,
            Mesh2Subsegment sub,
            bool[] isBoundary,
            int[] meshToCage,
            Dictionary<int, List<int>> candidates)
        {
            if (!isBoundary[v] || meshToCage[v] >= 0)
                return;
            if (!candidates.TryGetValue(v, out List<int>? list)) {
                list = new List<int>(2);
                candidates[v] = list;
            }
            if (sub.Marker > 0) {
                int idx = sub.Marker - 1;
                if (!list.Contains(idx))
                    list.Add(idx);
            } else if (sub.Markers != null) {
                for (int i = 0; i < sub.Markers.Length; ++i) {
                    int mk = sub.Markers[i];
                    if (mk > 0) {
                        int idx = mk - 1;
                        if (!list.Contains(idx))
                            list.Add(idx);
                    }
                }
            }
        }

        static int SelectHostCageEdge(Vector2d pv, Vector2d[] localCage, List<int>? candidates)
        {
            int m = localCage.Length;
            if (candidates != null && candidates.Count == 1 && candidates[0] >= 0 && candidates[0] < m)
                return candidates[0];

            int bestEdge = 0;
            double bestDist2 = double.PositiveInfinity;
            if (candidates != null && candidates.Count > 0) {
                candidates.Sort();
                for (int i = 0; i < candidates.Count; ++i) {
                    int e = candidates[i];
                    if (e < 0 || e >= m)
                        continue;
                    int next = e + 1 == m ? 0 : e + 1;
                    double d2 = PointToSegmentDistSq(pv, localCage[e], localCage[next], out _);
                    if (d2 < bestDist2) {
                        bestDist2 = d2;
                        bestEdge = e;
                    }
                }
                if (bestDist2 < double.PositiveInfinity)
                    return bestEdge;
            }

            for (int e = 0; e < m; ++e) {
                int next = e + 1 == m ? 0 : e + 1;
                double d2 = PointToSegmentDistSq(pv, localCage[e], localCage[next], out _);
                if (d2 < bestDist2) {
                    bestDist2 = d2;
                    bestEdge = e;
                }
            }
            return bestEdge;
        }

        static double ProjectOntoSegmentParam(Vector2d p, Vector2d a, Vector2d b)
        {
            double dx = b.x - a.x;
            double dy = b.y - a.y;
            double px = p.x - a.x;
            double py = p.y - a.y;
            if (!MathUtil.IsFinite(dx) || !MathUtil.IsFinite(dy) || !MathUtil.IsFinite(px) || !MathUtil.IsFinite(py)) {
                double maxCoord = Math.Max(Math.Max(Math.Abs(p.x), Math.Abs(p.y)),
                    Math.Max(Math.Max(Math.Abs(a.x), Math.Abs(a.y)), Math.Max(Math.Abs(b.x), Math.Abs(b.y))));
                if (!(maxCoord > 0.0) || !MathUtil.IsFinite(maxCoord))
                    return 0.0;
                double invCoord = 1.0 / maxCoord;
                dx = b.x * invCoord - a.x * invCoord;
                dy = b.y * invCoord - a.y * invCoord;
                px = p.x * invCoord - a.x * invCoord;
                py = p.y * invCoord - a.y * invCoord;
            }

            double maxAbs = Math.Max(Math.Max(Math.Abs(dx), Math.Abs(dy)), Math.Max(Math.Abs(px), Math.Abs(py)));
            if (!(maxAbs > 0.0) || !MathUtil.IsFinite(maxAbs))
                return 0.0;
            if (maxAbs > 1e100 || maxAbs < 1e-100) {
                double inv = 1.0 / maxAbs;
                dx *= inv;
                dy *= inv;
                px *= inv;
                py *= inv;
            }

            double len2 = dx * dx + dy * dy;
            if (!(len2 > 0.0))
                return 0.0;
            double u = (px * dx + py * dy) / len2;
            if (!(u > 0.0)) return 0.0;
            if (u >= 1.0) return 1.0;
            return u;
        }

        static double PointToSegmentDistSq(Vector2d p, Vector2d a, Vector2d b, out double u)
        {
            u = ProjectOntoSegmentParam(p, a, b);
            double qx = a.x + u * (b.x - a.x) - p.x;
            double qy = a.y + u * (b.y - a.y) - p.y;
            return qx * qx + qy * qy;
        }

        static double ComputeAnchoredSignedArea2(Vector2d[] poly)
        {
            int m = poly.Length;
            Vector2d p0 = poly[0];
            double sum = 0.0;
            for (int i = 1; i < m - 1; ++i) {
                double ax = poly[i].x - p0.x, ay = poly[i].y - p0.y;
                double bx = poly[i + 1].x - p0.x, by = poly[i + 1].y - p0.y;
                sum += ax * by - ay * bx;
            }
            return sum;
        }

        static string? ValidateSimplePolygon(Vector2d[] poly, CancellationToken cancellation)
        {
            int m = poly.Length;
            var seen = new HashSet<Vector2d>();
            for (int i = 0; i < m; ++i) {
                Vector2d a = poly[i];
                if (!seen.Add(a))
                    return $"Cage contains duplicate vertex at index {i}.";
                Vector2d b = poly[i + 1 == m ? 0 : i + 1];
                if (a.x == b.x && a.y == b.y)
                    return $"Cage edge {i} is degenerate (zero length).";
            }

            // A simple closed polygon has zero area iff all vertices are collinear.
            bool allCollinear = true;
            for (int i = 2; i < m; ++i) {
                if (ExactPredicates.Orient2d(poly[0], poly[1], poly[i]) != 0) {
                    allCollinear = false;
                    break;
                }
            }
            if (allCollinear)
                return "Cage has zero area.";

            // Reject 180-degree adjacent foldbacks (straight collinear vertices are allowed).
            // Normalize direction vectors by max component so tiny collinear segments never underflow dot to 0.
            for (int i = 0; i < m; ++i) {
                Vector2d prev = poly[i == 0 ? m - 1 : i - 1];
                Vector2d curr = poly[i];
                Vector2d next = poly[i + 1 == m ? 0 : i + 1];
                if (ExactPredicates.Orient2d(prev, curr, next) == 0) {
                    double v1x = prev.x - curr.x, v1y = prev.y - curr.y;
                    double v2x = next.x - curr.x, v2y = next.y - curr.y;
                    double s1 = Math.Max(Math.Abs(v1x), Math.Abs(v1y));
                    double s2 = Math.Max(Math.Abs(v2x), Math.Abs(v2y));
                    if (s1 == 0.0 || s2 == 0.0)
                        return $"Cage folds back on itself at vertex {i}.";
                    double dot = (v1x / s1) * (v2x / s2) + (v1y / s1) * (v2y / s2);
                    if (dot >= 0.0)
                        return $"Cage folds back on itself at vertex {i}.";
                }
            }

            // Reject intersections or touches between non-adjacent edges using exact orientation tests.
            for (int i = 0; i < m; ++i) {
                if ((i & 31) == 0 && cancellation.IsCancellationRequested)
                    return null;
                Vector2d a = poly[i];
                Vector2d b = poly[i + 1 == m ? 0 : i + 1];
                double minAx = a.x < b.x ? a.x : b.x;
                double maxAx = a.x > b.x ? a.x : b.x;
                double minAy = a.y < b.y ? a.y : b.y;
                double maxAy = a.y > b.y ? a.y : b.y;

                for (int j = i + 2; j < m; ++j) {
                    if (i == 0 && j == m - 1)
                        continue;
                    Vector2d c = poly[j];
                    Vector2d d = poly[j + 1 == m ? 0 : j + 1];
                    double minCx = c.x < d.x ? c.x : d.x;
                    double maxCx = c.x > d.x ? c.x : d.x;
                    if (maxAx < minCx || maxCx < minAx)
                        continue;
                    double minCy = c.y < d.y ? c.y : d.y;
                    double maxCy = c.y > d.y ? c.y : d.y;
                    if (maxAy < minCy || maxCy < minAy)
                        continue;
                    if (SegmentsIntersectOrTouch(a, b, c, d))
                        return $"Cage edges {i} and {j} intersect or touch.";
                }
            }
            return null;
        }

        static bool SegmentsIntersectOrTouch(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            int o1 = ExactPredicates.Orient2d(a, b, c);
            int o2 = ExactPredicates.Orient2d(a, b, d);
            int o3 = ExactPredicates.Orient2d(c, d, a);
            int o4 = ExactPredicates.Orient2d(c, d, b);

            if (o1 * o2 < 0 && o3 * o4 < 0)
                return true;
            if (o1 == 0 && OnClosedSegment(a, b, c))
                return true;
            if (o2 == 0 && OnClosedSegment(a, b, d))
                return true;
            if (o3 == 0 && OnClosedSegment(c, d, a))
                return true;
            if (o4 == 0 && OnClosedSegment(c, d, b))
                return true;
            return false;
        }

        static bool OnClosedSegment(Vector2d a, Vector2d b, Vector2d p)
        {
            return p.x >= Math.Min(a.x, b.x) && p.x <= Math.Max(a.x, b.x)
                && p.y >= Math.Min(a.y, b.y) && p.y <= Math.Max(a.y, b.y);
        }

        static long MakeEdgeKey(int u, int v)
        {
            return u < v ? ((long)u << 32) | (uint)v : ((long)v << 32) | (uint)u;
        }

        static int CeilPow2Exponent(double value)
        {
            long bits = BitConverter.DoubleToInt64Bits(value);
            int biased = (int)((bits >> 52) & 0x7FFL);
            long frac = bits & 0xFFFFFFFFFFFFFL;
            if (biased == 0) {
                // Subnormal: value = frac * 2^-1074
                int e = -1074;
                while (frac > 1) {
                    frac = (frac + 1) >> 1;
                    ++e;
                }
                return e;
            }
            int exp = biased - 1023;
            return frac == 0 ? exp : exp + 1;
        }

        static double Pow2(int exp)
        {
            if (exp < -1022)
                return 0.0;
            if (exp > 1023)
                return double.PositiveInfinity;
            return BitConverter.Int64BitsToDouble(((long)(exp + 1023)) << 52);
        }

        bool Fail(CageWeightsStatus status, string error)
        {
            Status = status;
            Error = error;
            return false;
        }
    }
}
