#nullable enable
using System;
using System.Collections.Generic;
using g3;
using gs;
using System.Threading;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class CageWeights2dTests
    {
        static Polygon2d SquareCage(bool clockwise = false)
        {
            var pts = new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(2.0, 0.0),
                new Vector2d(2.0, 2.0),
                new Vector2d(0.0, 2.0)
            };
            if (clockwise) Array.Reverse(pts);
            return new Polygon2d(pts);
        }

        static Polygon2d LShapeCage()
        {
            return new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(4.0, 0.0),
                new Vector2d(4.0, 1.5),
                new Vector2d(1.5, 1.5),
                new Vector2d(1.5, 4.0),
                new Vector2d(0.0, 4.0)
            });
        }

        static Polygon2d UShapeCage()
        {
            // Deep concave U-channel spanning [0, 6] x [0, 5] with inner cutout [1.5, 4.5] x [1.2, 5.0].
            return new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(6.0, 0.0),
                new Vector2d(6.0, 5.0),
                new Vector2d(4.5, 5.0),
                new Vector2d(4.5, 1.2),
                new Vector2d(1.5, 1.2),
                new Vector2d(1.5, 5.0),
                new Vector2d(0.0, 5.0)
            });
        }

        static Polygon2d StarCage()
        {
            // 5-pointed star generated with algebraic ratios (zero trig).
            var pts = new Vector2d[10];
            double[] rx = { 0.0, -0.35, -0.95, -0.57, -0.59, 0.0, 0.59, 0.57, 0.95, 0.35 };
            double[] ry = { 1.0, 0.48, 0.31, -0.18, -0.81, -0.60, -0.81, -0.18, 0.31, 0.48 };
            for (int i = 0; i < 10; ++i)
                pts[i] = new Vector2d(3.0 * rx[i], 3.0 * ry[i]);
            return new Polygon2d(pts);
        }

        static List<Vector2d> SampleInteriorPoints(Polygon2d cage, int nx, int ny)
        {
            AxisAlignedBox2d b = cage.GetBounds();
            var pts = new List<Vector2d>();
            for (int j = 0; j < ny; ++j) {
                double y = b.Min.y + (j + 0.5) * b.Height / ny;
                for (int i = 0; i < nx; ++i) {
                    double x = b.Min.x + (i + 0.5) * b.Width / nx;
                    var p = new Vector2d(x, y);
                    if (cage.Contains(p))
                        pts.Add(p);
                }
            }
            Assert.True(pts.Count >= 10, "expected sufficient interior samples");
            return pts;
        }

        static void AssertPartitionAndLinearReproduction(CageWeights2d solver, Polygon2d cage, IReadOnlyList<Vector2d> pts, bool requireNonNegative)
        {
            Assert.Equal(CageWeightsStatus.Success, solver.Status);
            Assert.Equal(pts.Count, solver.PointCount);
            Assert.Equal(cage.VertexCount, solver.CageVertexCount);
            Assert.NotNull(solver.Weights);

            for (int i = 0; i < pts.Count; ++i) {
                double sum = 0.0;
                double rx = 0.0, ry = 0.0;
                for (int j = 0; j < cage.VertexCount; ++j) {
                    double w = solver.GetWeight(i, j);
                    Assert.True(MathUtil.IsFinite(w), $"non-finite weight at ({i}, {j})");
                    if (requireNonNegative)
                        Assert.True(w >= -1e-9, $"negative harmonic weight {w} at ({i}, {j})");
                    sum += w;
                    rx += w * cage[j].x;
                    ry += w * cage[j].y;
                }
                Assert.True(Math.Abs(sum - 1.0) <= 1e-12, $"partition of unity failed at point {i}: sum={sum}");
                double err = Math.Sqrt((rx - pts[i].x) * (rx - pts[i].x) + (ry - pts[i].y) * (ry - pts[i].y));
                Assert.True(err <= 1e-11, $"linear reproduction failed at point {i}: err={err}");
            }
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void ConvexSquare_BothOrientations_PartitionAndLinearReproduction(CageWeightMethod method)
        {
            foreach (bool cw in new[] { false, true }) {
                Polygon2d cage = SquareCage(cw);
                List<Vector2d> pts = SampleInteriorPoints(cage, 7, 7);
                var solver = new CageWeights2d { Cage = cage, Points = pts, Method = method };
                Assert.True(solver.Compute(), solver.Error);
                AssertPartitionAndLinearReproduction(solver, cage, pts, requireNonNegative: true);
            }
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void ConcaveCages_PartitionAndLinearReproduction_HarmonicNonNegative(CageWeightMethod method)
        {
            foreach (Polygon2d cage in new[] { LShapeCage(), UShapeCage(), StarCage() }) {
                List<Vector2d> pts = SampleInteriorPoints(cage, 13, 13);
                var solver = new CageWeights2d { Cage = cage, Points = pts, Method = method };
                Assert.True(solver.Compute(), solver.Error);
                AssertPartitionAndLinearReproduction(solver, cage, pts, requireNonNegative: method == CageWeightMethod.Harmonic);
            }
        }

        [Fact]
        public void UShape_HarmonicWeightsAreStrictlyNonNegativeEverywhereInside()
        {
            Polygon2d u = UShapeCage();
            // Sample densely along both vertical arms and the bottom bridge including near reflex corners.
            var pts = new List<Vector2d>();
            for (int j = 1; j <= 11; ++j) {
                double y = 5.0 * j / 12.0;
                pts.Add(new Vector2d(0.75, y));
                pts.Add(new Vector2d(5.25, y));
                pts.Add(new Vector2d(1.35, y < 1.2 ? y : Math.Min(4.9, y)));
                pts.Add(new Vector2d(4.65, y < 1.2 ? y : Math.Min(4.9, y)));
            }
            for (int i = 1; i <= 11; ++i) {
                double x = 6.0 * i / 12.0;
                pts.Add(new Vector2d(x, 0.3));
                pts.Add(new Vector2d(x, 0.6));
                pts.Add(new Vector2d(x, 1.05));
            }
            // Also verify interior vertices just inside the top of each arm.
            var solver = new CageWeights2d {
                Cage = u,
                Points = pts,
                Method = CageWeightMethod.Harmonic,
                HarmonicTargetEdgeLength = 0.35
            };
            Assert.True(solver.Compute(), solver.Error);
            AssertPartitionAndLinearReproduction(solver, u, pts, requireNonNegative: true);

            // Contrast check: vertex 0 (bottom-left) must have near-zero influence at the tip of the right arm (5.25, 4.5).
            int tipIdx = pts.Count;
            pts.Add(new Vector2d(5.25, 4.5));
            solver.Points = pts;
            Assert.True(solver.Compute(), solver.Error);
            double wFar = solver.GetWeight(tipIdx, 0);
            Assert.InRange(wFar, -1e-9, 0.05);
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void VertexAndEdgeCoincidence_ExactBoundaryInterpolation(CageWeightMethod method)
        {
            Polygon2d cage = UShapeCage();
            var pts = new List<Vector2d>();
            for (int j = 0; j < cage.VertexCount; ++j)
                pts.Add(cage[j]);
            for (int j = 0; j < cage.VertexCount; ++j) {
                Vector2d a = cage[j];
                Vector2d b = cage[(j + 1) % cage.VertexCount];
                pts.Add(new Vector2d(0.5 * (a.x + b.x), 0.5 * (a.y + b.y)));
            }

            var solver = new CageWeights2d { Cage = cage, Points = pts, Method = method };
            Assert.True(solver.Compute(), solver.Error);

            int m = cage.VertexCount;
            for (int i = 0; i < m; ++i) {
                for (int j = 0; j < m; ++j) {
                    double expected = i == j ? 1.0 : 0.0;
                    Assert.True(Math.Abs(solver.GetWeight(i, j) - expected) <= 1e-12,
                        $"vertex {i} weight for {j}: got {solver.GetWeight(i, j)}, expected {expected}");
                }
            }
            for (int e = 0; e < m; ++e) {
                int next = (e + 1) % m;
                for (int j = 0; j < m; ++j) {
                    double expected = (j == e || j == next) ? 0.5 : 0.0;
                    Assert.True(Math.Abs(solver.GetWeight(m + e, j) - expected) <= 1e-12,
                        $"edge {e} midpoint weight for {j}: got {solver.GetWeight(m + e, j)}, expected {expected}");
                }
            }
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void RigidAndAffineDeformation_ReproducesExactTransformedPoints(CageWeightMethod method)
        {
            Polygon2d cage = LShapeCage();
            List<Vector2d> pts = SampleInteriorPoints(cage, 8, 8);
            var solver = new CageWeights2d { Cage = cage, Points = pts, Method = method };
            Assert.True(solver.Compute(), solver.Error);

            // Rigid rotation + translation.
            double c = 0.8, s = 0.6; // exact 3-4-5 rotation
            var shift = new Vector2d(12.5, -7.25);
            Vector2d Rigid(Vector2d p) => new Vector2d(c * p.x - s * p.y + shift.x, s * p.x + c * p.y + shift.y);

            var rigidCage = new Vector2d[cage.VertexCount];
            for (int j = 0; j < cage.VertexCount; ++j) rigidCage[j] = Rigid(cage[j]);
            Vector2d[] rigidOut = solver.Deform(rigidCage);
            for (int i = 0; i < pts.Count; ++i)
                Assert.True(rigidOut[i].Distance(Rigid(pts[i])) <= 1e-10, $"rigid mismatch at {i}");

            // General affine shear + anisotropic scale + translation.
            Vector2d Affine(Vector2d p) => new Vector2d(1.7 * p.x + 0.45 * p.y - 3.0, -0.25 * p.x + 0.85 * p.y + 5.5);
            var affineCage = new Vector2d[cage.VertexCount];
            for (int j = 0; j < cage.VertexCount; ++j) affineCage[j] = Affine(cage[j]);
            var buffer = new Vector2d[pts.Count];
            solver.DeformInto(affineCage, buffer);
            for (int i = 0; i < pts.Count; ++i)
                Assert.True(buffer[i].Distance(Affine(pts[i])) <= 1e-10, $"affine mismatch at {i}");
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void Invariance_OverAll2DSimilarities_Pow2BitIdentical(CageWeightMethod method)
        {
            Polygon2d baseCage = UShapeCage();
            List<Vector2d> basePts = SampleInteriorPoints(baseCage, 7, 7);
            double hBase = method == CageWeightMethod.Harmonic ? 0.15 : 0.0;
            var baseSolver = new CageWeights2d { Cage = baseCage, Points = basePts, Method = method, HarmonicTargetEdgeLength = hBase };
            Assert.True(baseSolver.Compute(), baseSolver.Error);
            double[] w0 = baseSolver.Weights!;

            var diffs = new List<string>();
            foreach (Similarity sim in Similarity.All2D()) {
                var tc = new Vector2d[baseCage.VertexCount];
                for (int j = 0; j < baseCage.VertexCount; ++j) tc[j] = sim.Apply2d(baseCage[j]);
                var tp = new Vector2d[basePts.Count];
                for (int i = 0; i < basePts.Count; ++i) tp[i] = sim.Apply2d(basePts[i]);

                var tcPoly = new Polygon2d(tc);
                var s = new CageWeights2d {
                    Cage = tcPoly,
                    Points = tp,
                    Method = method,
                    HarmonicTargetEdgeLength = method == CageWeightMethod.Harmonic ? hBase * sim.Scale : 0.0
                };
                Assert.True(s.Compute(), $"{sim.Name}: {s.Error}");
                double[] ws = s.Weights!;
                Assert.Equal(w0.Length, ws.Length);

                // Every frame keeps exact partition of unity, non-negativity (for Harmonic), and linear reproduction.
                for (int i = 0; i < tp.Length; ++i) {
                    double sum = 0.0, rx = 0.0, ry = 0.0;
                    for (int j = 0; j < tc.Length; ++j) {
                        double w = ws[i * tc.Length + j];
                        Assert.True(MathUtil.IsFinite(w));
                        if (method == CageWeightMethod.Harmonic)
                            Assert.True(w >= -1e-9, $"{sim.Name}: negative harmonic weight {w}");
                        sum += w;
                        rx += w * (tc[j].x - tc[0].x);
                        ry += w * (tc[j].y - tc[0].y);
                    }
                    Assert.True(Math.Abs(sum - 1.0) <= 1e-11, $"{sim.Name}: sum={sum}");
                    double ex = tc[0].x + rx - tp[i].x;
                    double ey = tc[0].y + ry - tp[i].y;
                    double err = Math.Sqrt(ex * ex + ey * ey);
                    double posTol = 1e-9 * Math.Max(1.0, sim.Scale);
                    Assert.True(err <= posTol, $"{sim.Name}: linear repro err={err}");
                }

                if (sim.IsExact) {
                    for (int k = 0; k < w0.Length; ++k)
                        Assert.Equal(BitConverter.DoubleToInt64Bits(w0[k]), BitConverter.DoubleToInt64Bits(ws[k]));
                } else {
                    double maxDiff = 0.0;
                    int worstK = 0;
                    for (int k = 0; k < w0.Length; ++k) {
                        double d = Math.Abs(w0[k] - ws[k]);
                        if (d > maxDiff) { maxDiff = d; worstK = k; }
                    }
                    // Harmonic solves a P1 FEM discretization whose triangulation varies under non-power-of-two transforms;
                    // at h = 0.15 around the 270-degree re-entrant corner, weights still agree within 0.025.
                    double tol = method == CageWeightMethod.MeanValue
                        ? (sim == Similarity.RotatedZUtmMillimetre ? 1e-6 : 1e-8)
                        : 2.5e-2;
                    if (maxDiff > tol) {
                        int wi = worstK / baseCage.VertexCount, wj = worstK % baseCage.VertexCount;
                        diffs.Add($"{sim.Name}: {maxDiff:G6} at pt[{wi}]={basePts[wi]} v{wj} ({w0[worstK]:G6} vs {ws[worstK]:G6})");
                    }
                }
            }
            Assert.True(diffs.Count == 0, $"{method} invariance diffs: {string.Join("; ", diffs)}");
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void Determinism_ParallelEqualsSerialBitForBit(CageWeightMethod method)
        {
            Polygon2d cage = UShapeCage();
            // Generate >= 260 points so both Compute (>= 64) and DeformInto (>= 256) enter parallel loops.
            List<Vector2d> pts = SampleInteriorPoints(cage, 28, 28);
            Assert.True(pts.Count >= 260, $"only {pts.Count} points");

            var deformed = new Vector2d[cage.VertexCount];
            for (int j = 0; j < cage.VertexCount; ++j)
                deformed[j] = cage[j] + new Vector2d(0.1 * j, -0.05 * j);

            var par = new CageWeights2d { Cage = cage, Points = pts, Method = method, UseParallel = true };
            var ser = new CageWeights2d { Cage = cage, Points = pts, Method = method, UseParallel = false };
            Assert.True(par.Compute(), par.Error);
            Assert.True(ser.Compute(), ser.Error);

            for (int k = 0; k < par.Weights!.Length; ++k)
                Assert.Equal(BitConverter.DoubleToInt64Bits(ser.Weights![k]), BitConverter.DoubleToInt64Bits(par.Weights[k]));

            Vector2d[] dp = par.Deform(deformed);
            Vector2d[] ds = ser.Deform(deformed);
            for (int i = 0; i < dp.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(ds[i].x), BitConverter.DoubleToInt64Bits(dp[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ds[i].y), BitConverter.DoubleToInt64Bits(dp[i].y));
            }

            // Also verify reversed serial order under gParallel.SerialOnThisThread matches bit-for-bit.
            var forced = new CageWeights2d { Cage = cage, Points = pts, Method = method, UseParallel = true };
            bool prevSerial = gParallel.SerialOnThisThread;
            int prevOrder = gParallel.SerialOrderOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                gParallel.SerialOrderOnThisThread = -1;
                Assert.True(forced.Compute(), forced.Error);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
                gParallel.SerialOrderOnThisThread = prevOrder;
            }
            for (int k = 0; k < par.Weights.Length; ++k)
                Assert.Equal(BitConverter.DoubleToInt64Bits(par.Weights[k]), BitConverter.DoubleToInt64Bits(forced.Weights![k]));
        }

        [Fact]
        public void Reuse_ResetsStateAcrossMethodsAndFailures()
        {
            var solver = new CageWeights2d {
                Cage = SquareCage(),
                Points = new[] { new Vector2d(1.0, 1.0) },
                Method = CageWeightMethod.MeanValue
            };
            Assert.True(solver.Compute());
            Assert.Equal(0.25, solver.GetWeight(0, 0), 12);

            solver.Method = CageWeightMethod.Harmonic;
            Assert.True(solver.Compute());
            Assert.InRange(solver.GetWeight(0, 0), 0.249, 0.251);

            // Failure clears previous weights and counts.
            solver.Cage = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 2), new Vector2d(2, 0), new Vector2d(0, 2)
            });
            Assert.False(solver.Compute());
            Assert.Equal(CageWeightsStatus.InvalidInput, solver.Status);
            Assert.Null(solver.Weights);
            Assert.Equal(0, solver.PointCount);
            Assert.Equal(0, solver.CageVertexCount);

            // Valid recompute succeeds again.
            solver.Cage = LShapeCage();
            solver.Points = new[] { new Vector2d(0.5, 0.5), new Vector2d(0.5, 3.0) };
            solver.Method = CageWeightMethod.MeanValue;
            Assert.True(solver.Compute());
            Assert.Equal(CageWeightsStatus.Success, solver.Status);
            Assert.Equal(2, solver.PointCount);
        }

        [Fact]
        public void InvalidInputsAndCancellation_HandledCleanly()
        {
            var pts = new[] { new Vector2d(0.5, 0.5) };

            // Null cage / < 3 vertices / null points
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(null, pts));
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(new Polygon2d(new[] { Vector2d.Zero, Vector2d.AxisX }), pts));
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(SquareCage(), null));

            // Self-intersecting bowtie
            var bowtie = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 2), new Vector2d(2, 0), new Vector2d(0, 2)
            });
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(bowtie, pts));

            // Collinear zero-area polygon
            var line = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0)
            });
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(line, pts));

            // Duplicate vertex
            var dup = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 0), new Vector2d(0, 2)
            });
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(dup, pts));

            // Non-finite vertex and point
            var badCage = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(double.NaN, 0), new Vector2d(0, 2)
            });
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(badCage, pts));
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(SquareCage(), new[] { new Vector2d(double.PositiveInfinity, 0) }));

            // Foldback edge
            var foldback = new Polygon2d(new[] {
                new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(1, 0), new Vector2d(2, 2), new Vector2d(0, 2)
            });
            Assert.Equal(CageWeightsStatus.InvalidInput, RunStatus(foldback, pts));

            // Pre-cancelled token
            using var cts = new CancellationTokenSource();
            cts.Cancel();
            foreach (CageWeightMethod m in new[] { CageWeightMethod.MeanValue, CageWeightMethod.Harmonic }) {
                var cancelled = new CageWeights2d { Cage = SquareCage(), Points = pts, Method = m, Cancellation = cts.Token };
                Assert.False(cancelled.Compute());
                Assert.Equal(CageWeightsStatus.Cancelled, cancelled.Status);
            }

            // Calling Deform/GetWeight before Compute throws
            var fresh = new CageWeights2d();
            Assert.Throws<InvalidOperationException>(() => fresh.GetWeight(0, 0));
            Assert.Throws<InvalidOperationException>(() => fresh.Deform(new Vector2d[3]));
        }

        [Fact]
        public void EdgeCases_EmptyPoints_CoarseHarmonic_OutsideFallback_AndFarFieldMeanValue()
        {
            // Empty points
            var empty = new CageWeights2d { Cage = SquareCage(), Points = Array.Empty<Vector2d>() };
            Assert.True(empty.Compute());
            Assert.Equal(0, empty.PointCount);
            Assert.Empty(empty.Deform(new[] { Vector2d.Zero, Vector2d.AxisX, Vector2d.One, Vector2d.AxisY }));

            // Harmonic with very large target edge length (zero interior vertices)
            var coarse = new CageWeights2d {
                Cage = SquareCage(),
                Points = new[] { new Vector2d(1.0, 1.0), new Vector2d(3.0, 1.0) }, // inside + outside
                Method = CageWeightMethod.Harmonic,
                HarmonicTargetEdgeLength = 100.0
            };
            Assert.True(coarse.Compute(), coarse.Error);
            for (int i = 0; i < 2; ++i) {
                double sum = 0.0;
                for (int j = 0; j < 4; ++j) {
                    double w = coarse.GetWeight(i, j);
                    Assert.InRange(w, -1e-12, 1.0 + 1e-12);
                    sum += w;
                }
                Assert.Equal(1.0, sum, 12);
            }

            // MeanValue far-field point within double precision stays finite and satisfies partition of unity.
            var far = new CageWeights2d {
                Cage = SquareCage(),
                Points = new[] { new Vector2d(1e8, 0.0) },
                Method = CageWeightMethod.MeanValue
            };
            Assert.True(far.Compute(), far.Error);
            double farSum = 0.0;
            for (int j = 0; j < 4; ++j) {
                double w = far.GetWeight(0, j);
                Assert.True(MathUtil.IsFinite(w));
                farSum += w;
            }
            Assert.True(Math.Abs(farSum - 1.0) <= 1e-7, $"farSum={farSum}");

            // At 1e150 the unit cage collapses to a single point in double precision; must fail cleanly without NaN or throw.
            var collapsed = new CageWeights2d {
                Cage = SquareCage(),
                Points = new[] { new Vector2d(1e150, 0.0) },
                Method = CageWeightMethod.MeanValue
            };
            Assert.False(collapsed.Compute());
            Assert.Equal(CageWeightsStatus.SolveFailed, collapsed.Status);
            Assert.Null(collapsed.Weights);
        }

        static double Pow2(int exp) => BitConverter.Int64BitsToDouble(((long)(exp + 1023)) << 52);

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void ExtremeScales_2PowMinus540_And_2Pow540_BitIdentical(CageWeightMethod method)
        {
            Polygon2d baseCage = UShapeCage();
            List<Vector2d> basePts = SampleInteriorPoints(baseCage, 7, 7);
            var baseSolver = new CageWeights2d { Cage = baseCage, Points = basePts, Method = method };
            Assert.True(baseSolver.Compute(), baseSolver.Error);
            double[] w0 = baseSolver.Weights!;

            foreach (int exp in new[] { -540, 540 }) {
                double scale = Pow2(exp);
                var tc = new Vector2d[baseCage.VertexCount];
                for (int j = 0; j < baseCage.VertexCount; ++j)
                    tc[j] = new Vector2d(baseCage[j].x * scale, baseCage[j].y * scale);
                var tp = new Vector2d[basePts.Count];
                for (int i = 0; i < basePts.Count; ++i)
                    tp[i] = new Vector2d(basePts[i].x * scale, basePts[i].y * scale);

                var s = new CageWeights2d { Cage = new Polygon2d(tc), Points = tp, Method = method };
                Assert.True(s.Compute(), $"scale 2^{exp}: {s.Error}");
                for (int k = 0; k < w0.Length; ++k)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(w0[k]), BitConverter.DoubleToInt64Bits(s.Weights![k]));
            }
        }

        [Fact]
        public void TinyCollinearSegments_AreAccepted_NotRejectedAsFoldback()
        {
            double tiny = Pow2(-540);
            var cage = new Polygon2d(new[] {
                new Vector2d(0.0, 0.0),
                new Vector2d(tiny, 0.0),
                new Vector2d(2.0 * tiny, 0.0),
                new Vector2d(2.0 * tiny, 2.0 * tiny),
                new Vector2d(0.0, 2.0 * tiny)
            });
            var pts = new[] { new Vector2d(tiny, tiny) };
            var solver = new CageWeights2d { Cage = cage, Points = pts, Method = CageWeightMethod.MeanValue };
            Assert.True(solver.Compute(), solver.Error);
            AssertPartitionAndLinearReproduction(solver, cage, pts, requireNonNegative: true);
        }

        [Fact]
        public void Harmonic_FarOutsideQuery_ProjectsOntoNearestEdge_AndSteinerLimitFails()
        {
            // Square [0, 2]^2: (1e160, 0) is strictly closest to corner (2, 0) (vertex 1), NOT vertex 0.
            Polygon2d cage = SquareCage();
            var solver = new CageWeights2d { Cage = cage, Points = new[] { new Vector2d(1e160, 0.0) }, Method = CageWeightMethod.Harmonic };
            Assert.True(solver.Compute(), solver.Error);
            Assert.Equal(0.0, solver.GetWeight(0, 0), 12);
            Assert.Equal(1.0, solver.GetWeight(0, 1), 12);
            Assert.Equal(0.0, solver.GetWeight(0, 2), 12);
            Assert.Equal(0.0, solver.GetWeight(0, 3), 12);

            // Centered at y = 1: (1e160, 1) and (1e308, 1) project onto the midpoint of right edge x = 2 (vertices 1 and 2).
            foreach (double fx in new[] { 1e160, 1e308 }) {
                solver.Points = new[] { new Vector2d(fx, 1.0) };
                Assert.True(solver.Compute(), solver.Error);
                Assert.Equal(0.0, solver.GetWeight(0, 0), 12);
                Assert.Equal(0.5, solver.GetWeight(0, 1), 12);
                Assert.Equal(0.5, solver.GetWeight(0, 2), 12);
                Assert.Equal(0.0, solver.GetWeight(0, 3), 12);
            }

            // Extremely fine HarmonicTargetEdgeLength hits Steiner limit guard and returns TriangulationFailed.
            var tooFine = new CageWeights2d {
                Cage = cage,
                Points = new[] { new Vector2d(1.0, 1.0) },
                Method = CageWeightMethod.Harmonic,
                HarmonicTargetEdgeLength = 1e-100
            };
            Assert.False(tooFine.Compute());
            Assert.Equal(CageWeightsStatus.TriangulationFailed, tooFine.Status);
            Assert.Null(tooFine.Weights);
        }

        [Fact]
        public void DeformInto_SupportsAliasing_RejectsNonFinite_AndHandlesMaxDoubleCage()
        {
            Polygon2d cage = SquareCage();
            // Bind 4 points (matching CageVertexCount == 4) to test safe in-place aliasing.
            var pts = new[] {
                new Vector2d(0.5, 0.5),
                new Vector2d(1.5, 0.5),
                new Vector2d(1.5, 1.5),
                new Vector2d(0.5, 1.5)
            };
            var solver = new CageWeights2d { Cage = cage, Points = pts, Method = CageWeightMethod.MeanValue };
            Assert.True(solver.Compute(), solver.Error);

            var shifted = new[] {
                new Vector2d(10.0, 0.0), new Vector2d(12.0, 0.0),
                new Vector2d(12.0, 2.0), new Vector2d(10.0, 2.0)
            };
            Vector2d[] expected = solver.Deform(shifted);
            var aliased = (Vector2d[])shifted.Clone();
            solver.DeformInto(aliased, aliased);
            for (int i = 0; i < expected.Length; ++i)
                Assert.Equal(expected[i], aliased[i]);

            // Non-finite deformed cage vertex throws ArgumentException.
            var bad = (Vector2d[])shifted.Clone();
            bad[2] = new Vector2d(double.NaN, 2.0);
            Assert.Throws<ArgumentException>(() => solver.DeformInto(bad, new Vector2d[4]));

            // Extreme +-1e308 deformed cage must avoid dj - d0 overflow and stay finite.
            var extreme = new[] {
                new Vector2d(-1e308, -1e308), new Vector2d(1e308, -1e308),
                new Vector2d(1e308, 1e308), new Vector2d(-1e308, 1e308)
            };
            Vector2d[] extremeOut = solver.Deform(extreme);
            for (int i = 0; i < extremeOut.Length; ++i) {
                Assert.True(MathUtil.IsFinite(extremeOut[i].x) && MathUtil.IsFinite(extremeOut[i].y));
                double ex = (pts[i].x - 1.0) * 1e308;
                double ey = (pts[i].y - 1.0) * 1e308;
                Assert.True(Math.Abs(extremeOut[i].x - ex) <= 1e-10 * 1e308);
                Assert.True(Math.Abs(extremeOut[i].y - ey) <= 1e-10 * 1e308);
            }
        }

        [Theory]
        [InlineData(CageWeightMethod.MeanValue)]
        [InlineData(CageWeightMethod.Harmonic)]
        public void MidRunCancellation_ReportsCancelled(CageWeightMethod method)
        {
            using var cts = new CancellationTokenSource();
            var pts = new CancellingPointList(SampleInteriorPoints(UShapeCage(), 16, 16), cancelAtRead: 5, cts);
            var solver = new CageWeights2d {
                Cage = UShapeCage(),
                Points = pts,
                Method = method,
                UseParallel = false,
                Cancellation = cts.Token
            };
            Assert.False(solver.Compute());
            Assert.Equal(CageWeightsStatus.Cancelled, solver.Status);
            Assert.Null(solver.Weights);
        }

        sealed class CancellingPointList : IReadOnlyList<Vector2d>
        {
            readonly List<Vector2d> inner;
            readonly int cancelAtRead;
            readonly CancellationTokenSource cts;
            int reads;

            public CancellingPointList(List<Vector2d> inner, int cancelAtRead, CancellationTokenSource cts)
            {
                this.inner = inner;
                this.cancelAtRead = cancelAtRead;
                this.cts = cts;
            }

            public int Count => inner.Count;
            public Vector2d this[int index] {
                get {
                    if (++reads == cancelAtRead)
                        cts.Cancel();
                    return inner[index];
                }
            }
            public IEnumerator<Vector2d> GetEnumerator() => inner.GetEnumerator();
            System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
        }

        static CageWeightsStatus RunStatus(Polygon2d? cage, IReadOnlyList<Vector2d>? pts)
        {
            var s = new CageWeights2d { Cage = cage, Points = pts };
            s.Compute();
            return s.Status;
        }
    }
}
