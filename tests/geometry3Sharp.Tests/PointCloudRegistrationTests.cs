#nullable enable
using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class PointCloudRegistrationTests
    {
        // ---- Deterministic procedural asymmetric shapes (no mesh files, zero RNG nondeterminism) ----

        struct UniformRng
        {
            ulong state;

            public UniformRng(ulong seed)
            {
                state = seed == 0UL ? 0x9E3779B97F4A7C15UL : seed;
            }

            public double NextDouble()
            {
                ulong z = unchecked(state += 0x9E3779B97F4A7C15UL);
                z = unchecked((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL);
                z = unchecked((z ^ (z >> 27)) * 0x94D049BB133111EBUL);
                z ^= z >> 31;
                return (z >> 11) * (1.0 / (1UL << 53));
            }

            public double NextGaussianApprox()
            {
                double sum = 0.0;
                for (int i = 0; i < 12; ++i)
                    sum += NextDouble();
                return sum - 6.0;
            }
        }

        // Wrapper that cancels mid-read during CopyAndValidateCloud without wall-clock timing flakiness.
        sealed class CancellingPointList : IReadOnlyList<Vector3d>
        {
            readonly Vector3d[] inner;
            readonly int cancelAtIndex;
            readonly CancellationTokenSource cts;
            bool fired;

            public CancellingPointList(Vector3d[] inner, int cancelAtIndex, CancellationTokenSource cts)
            {
                this.inner = inner;
                this.cancelAtIndex = cancelAtIndex;
                this.cts = cts;
            }

            public int Count => inner.Length;

            public Vector3d this[int index]
            {
                get {
                    if (!fired && index == cancelAtIndex) {
                        fired = true;
                        cts.Cancel();
                    }
                    return inner[index];
                }
            }

            public IEnumerator<Vector3d> GetEnumerator() => ((IEnumerable<Vector3d>)inner).GetEnumerator();
            IEnumerator IEnumerable.GetEnumerator() => inner.GetEnumerator();
        }

        static (Vector3d[] Points, Vector3d[] Normals) BuildLBracket(double step = 0.09)
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.35, 0.55)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.32, 0.88, 0.55))
            };
            return SampleBoxUnion(boxes, step);
        }

        static (Vector3d[] Points, Vector3d[] Normals) BuildDyadicSteppedRig()
        {
            // Pure dyadic coordinates (no trig) so pinned TupleEvaluations counts are identical across platforms.
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.5, 0.25)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.25), new Vector3d(0.5, 0.5, 0.5)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.5), new Vector3d(0.25, 0.25, 0.75))
            };
            var pts = new List<Vector3d>();
            var nrms = new List<Vector3d>();
            double step = 0.125;

            bool InsideOther(int self, Vector3d p)
            {
                for (int b = 0; b < boxes.Length; ++b) {
                    if (b == self) continue;
                    AxisAlignedBox3d bx = boxes[b];
                    if (p.x >= bx.Min.x && p.x <= bx.Max.x &&
                        p.y >= bx.Min.y && p.y <= bx.Max.y &&
                        p.z >= bx.Min.z && p.z <= bx.Max.z)
                        return true;
                }
                return false;
            }

            void Emit(int self, Vector3d o, Vector3d u, int nu, Vector3d v, int nv, Vector3d n)
            {
                for (int iu = 0; iu < nu; ++iu) {
                    double du = (iu + 0.5) * step;
                    for (int iv = 0; iv < nv; ++iv) {
                        double dv = (iv + 0.5) * step;
                        Vector3d p = o + du * u + dv * v;
                        if (!InsideOther(self, p)) {
                            pts.Add(p);
                            nrms.Add(n);
                        }
                    }
                }
            }

            for (int i = 0; i < boxes.Length; ++i) {
                AxisAlignedBox3d bx = boxes[i];
                int nx = (int)(bx.Width / step);
                int ny = (int)(bx.Height / step);
                int nz = (int)(bx.Depth / step);
                Emit(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, nx, Vector3d.AxisY, ny, -Vector3d.AxisZ);
                Emit(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Max.z), Vector3d.AxisX, nx, Vector3d.AxisY, ny, Vector3d.AxisZ);
                Emit(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, nx, Vector3d.AxisZ, nz, -Vector3d.AxisY);
                Emit(i, new Vector3d(bx.Min.x, bx.Max.y, bx.Min.z), Vector3d.AxisX, nx, Vector3d.AxisZ, nz, Vector3d.AxisY);
                Emit(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, ny, Vector3d.AxisZ, nz, -Vector3d.AxisX);
                Emit(i, new Vector3d(bx.Max.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, ny, Vector3d.AxisZ, nz, Vector3d.AxisX);
            }
            return (pts.ToArray(), nrms.ToArray());
        }

        static (Vector3d[] Points, Vector3d[] Normals) BuildSteppedBlock(double step = 0.10)
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.2, 0.82, 0.30)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.72, 0.82, 0.62)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.34, 0.44, 0.96))
            };
            return SampleBoxUnion(boxes, step);
        }

        static (Vector3d[] Points, Vector3d[] Normals) BuildCompositeMultiBox(double step = 0.10)
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(-0.55, -0.25, 0.0), new Vector3d(0.55, 0.25, 0.30)),
                new AxisAlignedBox3d(new Vector3d(0.15, 0.0, 0.0), new Vector3d(0.55, 0.72, 0.52)),
                new AxisAlignedBox3d(new Vector3d(-0.55, -0.25, 0.30), new Vector3d(-0.18, 0.12, 0.88))
            };
            return SampleBoxUnion(boxes, step);
        }

        static (Vector3d[] Points, Vector3d[] Normals) SampleBoxUnion(AxisAlignedBox3d[] boxes, double step)
        {
            var pts = new List<Vector3d>();
            var nrms = new List<Vector3d>();
            double eps = 1e-6 * step;

            bool InsideAnyOther(int self, Vector3d p)
            {
                for (int b = 0; b < boxes.Length; ++b) {
                    if (b == self) continue;
                    AxisAlignedBox3d bx = boxes[b];
                    if (p.x >= bx.Min.x - eps && p.x <= bx.Max.x + eps &&
                        p.y >= bx.Min.y - eps && p.y <= bx.Max.y + eps &&
                        p.z >= bx.Min.z - eps && p.z <= bx.Max.z + eps)
                        return true;
                }
                return false;
            }

            void EmitFace(int self, Vector3d origin, Vector3d uAxis, double uLen, Vector3d vAxis, double vLen, Vector3d n)
            {
                int nu = Math.Max(2, (int)Math.Ceiling(uLen / step) + 1);
                int nv = Math.Max(2, (int)Math.Ceiling(vLen / step) + 1);
                for (int iu = 0; iu < nu; ++iu) {
                    double u = (iu + 0.5) * uLen / nu;
                    for (int iv = 0; iv < nv; ++iv) {
                        double v = (iv + 0.5) * vLen / nv;
                        Vector3d p = origin + u * uAxis + v * vAxis;
                        if (InsideAnyOther(self, p)) continue;
                        pts.Add(p);
                        nrms.Add(n);
                    }
                }
            }

            for (int i = 0; i < boxes.Length; ++i) {
                AxisAlignedBox3d bx = boxes[i];
                double wx = bx.Width, wy = bx.Height, wz = bx.Depth;
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisY, wy, -Vector3d.AxisZ);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Max.z), Vector3d.AxisX, wx, Vector3d.AxisY, wy, Vector3d.AxisZ);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisZ, wz, -Vector3d.AxisY);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Max.y, bx.Min.z), Vector3d.AxisX, wx, Vector3d.AxisZ, wz, Vector3d.AxisY);
                EmitFace(i, new Vector3d(bx.Min.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, wy, Vector3d.AxisZ, wz, -Vector3d.AxisX);
                EmitFace(i, new Vector3d(bx.Max.x, bx.Min.y, bx.Min.z), Vector3d.AxisY, wy, Vector3d.AxisZ, wz, Vector3d.AxisX);
            }

            return (pts.ToArray(), nrms.ToArray());
        }

        static (Vector3d[] Points, Vector3d[] Normals) TransformCloud(Vector3d[] pts, Vector3d[] nrms, Matrix3d r, Vector3d t)
        {
            var tp = new Vector3d[pts.Length];
            var tn = new Vector3d[nrms.Length];
            for (int i = 0; i < pts.Length; ++i) {
                tp[i] = r * pts[i] + t;
                tn[i] = (r * nrms[i]).Normalized;
            }
            return (tp, tn);
        }

        static double Diagonal(Vector3d[] pts)
        {
            var box = AxisAlignedBox3d.Empty;
            for (int i = 0; i < pts.Length; ++i) box.Contain(pts[i]);
            return box.DiagonalLength;
        }

        static double RotationErrorDeg(Matrix3d expected, Matrix3d actual)
        {
            Matrix3d diff = expected.Transpose() * actual;
            double trace = diff[0, 0] + diff[1, 1] + diff[2, 2];
            double cosA = Math.Max(-1.0, Math.Min(1.0, 0.5 * (trace - 1.0)));
            return Math.Acos(cosA) * (180.0 / Math.PI);
        }

        static void AssertProperRotation(Matrix3d r, double tol = 1e-9)
        {
            Assert.True(r.Row0.IsFinite && r.Row1.IsFinite && r.Row2.IsFinite);
            Matrix3d id = r.Transpose() * r;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    Assert.True(Math.Abs(id[i, j] - (i == j ? 1.0 : 0.0)) <= tol, $"R^T*R[{i},{j}]={id[i, j]}");
            Assert.True(Math.Abs(r.Determinant - 1.0) <= tol, $"det(R)={r.Determinant}");
        }

        static void AssertBitEqualMatrix(Matrix3d a, Matrix3d b)
        {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c)
                    Assert.Equal(BitConverter.DoubleToInt64Bits(a[r, c]), BitConverter.DoubleToInt64Bits(b[r, c]));
        }

        static void AssertBitEqualVector(Vector3d a, Vector3d b)
        {
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
        }

        static double Pow2(int exp)
        {
            return BitConverter.Int64BitsToDouble((long)(exp + 1023) << 52);
        }

        // ---- Accuracy & Robustness Tests ----

        [Fact]
        public void FullOverlap_LargeRotation_RecoversExactTransform_WithAndWithoutNormals()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.10);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.3, 0.7, 0.5).Normalized, 137.0);
            var tTrue = new Vector3d(2.4, -1.7, 3.1);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
            double diag = Diagonal(srcPts);

            PointCloudRegistrationResult withNormals = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm);
            Assert.True(withNormals.IsSuccess, $"{withNormals.Status}: {withNormals.Message}");
            Assert.False(withNormals.TupleBudgetExhausted);
            AssertProperRotation(withNormals.Rotation);
            Assert.True(withNormals.Translation.IsFinite);
            Assert.True(MathUtil.IsFinite(withNormals.Rmse) && withNormals.Rmse < 1e-4 * diag, $"RMSE={withNormals.Rmse}, diag={diag}");
            Assert.True(MathUtil.IsFinite(withNormals.PointToPlaneRmse) && withNormals.PointToPlaneRmse < 1e-4 * diag);
            Assert.True(RotationErrorDeg(rTrue, withNormals.Rotation) < 0.05, $"rotErr={RotationErrorDeg(rTrue, withNormals.Rotation)}");
            Assert.True((withNormals.Translation - tTrue).Length < 1e-4 * diag, $"transErr={(withNormals.Translation - tTrue).Length}");
            Assert.True(withNormals.InlierRatio > 0.98, $"inlierRatio={withNormals.InlierRatio}");
            Assert.True((withNormals.Transform(srcPts[0]) - dstPts[0]).Length < 1e-4 * diag);

            PointCloudRegistrationResult noNormals = PointCloudRegistration.Register(srcPts, dstPts);
            Assert.True(noNormals.IsSuccess, $"{noNormals.Status}: {noNormals.Message}");
            AssertProperRotation(noNormals.Rotation);
            Assert.True(MathUtil.IsFinite(noNormals.Rmse) && noNormals.Rmse < 1e-4 * diag, $"RMSE={noNormals.Rmse}, diag={diag}");
            Assert.True(MathUtil.IsFinite(noNormals.PointToPlaneRmse) && noNormals.PointToPlaneRmse < 1e-4 * diag);
            Assert.True(RotationErrorDeg(rTrue, noNormals.Rotation) < 0.05, $"rotErr={RotationErrorDeg(rTrue, noNormals.Rotation)}");
            Assert.True((noNormals.Translation - tTrue).Length < 1e-4 * diag, $"transErr={(noNormals.Translation - tTrue).Length}");
            Assert.True(noNormals.InlierRatio > 0.95, $"inlierRatio={noNormals.InlierRatio}");
        }

        [Fact]
        public void FullOverlap_ExtremeRotation165Deg_SteppedBlock()
        {
            var (srcPts, srcNrm) = BuildSteppedBlock(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(-0.6, 0.4, 0.7).Normalized, 165.0);
            var tTrue = new Vector3d(-5.2, 4.1, -2.8);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
            double diag = Diagonal(srcPts);

            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            AssertProperRotation(res.Rotation);
            Assert.True(res.Rmse < 1e-4 * diag, $"RMSE={res.Rmse}");
            Assert.True(RotationErrorDeg(rTrue, res.Rotation) < 0.05, $"rotErr={RotationErrorDeg(rTrue, res.Rotation)}");
            Assert.True((res.Translation - tTrue).Length < 1e-4 * diag, $"transErr={(res.Translation - tTrue).Length}");
        }

        [Fact]
        public void GlobalOnly_RecoversCoarseTransform_WithoutInitialGuess()
        {
            var (srcPts, srcNrm) = BuildCompositeMultiBox(0.10);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.2, -0.8, 0.55).Normalized, 112.0);
            var tTrue = new Vector3d(1.8, 2.3, -1.5);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
            double diag = Diagonal(srcPts);

            var options = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.GlobalOnly,
                GlobalMaxIterations = 12
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, options);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            Assert.False(res.TupleBudgetExhausted);
            AssertProperRotation(res.CoarseRotation);
            Assert.Equal(res.CoarseRotation, res.Rotation);
            Assert.Equal(res.CoarseTranslation, res.Translation);
            Assert.True(res.CorrespondenceCount >= 6, $"corrs={res.CorrespondenceCount}");
            Assert.True(res.TupleCount > 0, $"tuples={res.TupleCount}");
            Assert.True(res.GlobalIterations <= 12);
            Assert.True(RotationErrorDeg(rTrue, res.CoarseRotation) < 5.0, $"coarseRotErr={RotationErrorDeg(rTrue, res.CoarseRotation)}");
            Assert.True((res.CoarseTranslation - tTrue).Length < 0.10 * diag, $"coarseTransErr={(res.CoarseTranslation - tTrue).Length}");
        }

        [Fact]
        public void PartialOverlap_WithNoiseAndOutliers_RecoversTransform()
        {
            var (basePts, baseNrm) = BuildSteppedBlock(0.10);
            double diag = Diagonal(basePts);
            var rng = new UniformRng(0x123456789ABCDEF0UL);

            var srcPts = new List<Vector3d>();
            var srcNrm = new List<Vector3d>();
            var dstBasePts = new List<Vector3d>();
            var dstBaseNrm = new List<Vector3d>();
            double noiseSigma = 0.002 * diag;

            for (int i = 0; i < basePts.Length; ++i) {
                Vector3d p = basePts[i];
                Vector3d n = baseNrm[i];
                if (p.x <= 0.94) {
                    srcPts.Add(p + new Vector3d(rng.NextGaussianApprox() * noiseSigma, rng.NextGaussianApprox() * noiseSigma, rng.NextGaussianApprox() * noiseSigma));
                    srcNrm.Add(n);
                }
                if (p.x >= 0.22) {
                    dstBasePts.Add(p + new Vector3d(rng.NextGaussianApprox() * noiseSigma, rng.NextGaussianApprox() * noiseSigma, rng.NextGaussianApprox() * noiseSigma));
                    dstBaseNrm.Add(n);
                }
            }

            int srcOutliers = (int)(srcPts.Count * 0.18);
            int dstOutliers = (int)(dstBasePts.Count * 0.18);
            for (int i = 0; i < srcOutliers; ++i) {
                srcPts.Add(new Vector3d(-0.6 + 2.4 * rng.NextDouble(), -0.6 + 2.0 * rng.NextDouble(), -0.5 + 2.0 * rng.NextDouble()));
                srcNrm.Add(new Vector3d(rng.NextGaussianApprox(), rng.NextGaussianApprox(), rng.NextGaussianApprox()).Normalized);
            }
            for (int i = 0; i < dstOutliers; ++i) {
                dstBasePts.Add(new Vector3d(-0.6 + 2.4 * rng.NextDouble(), -0.6 + 2.0 * rng.NextDouble(), -0.5 + 2.0 * rng.NextDouble()));
                dstBaseNrm.Add(new Vector3d(rng.NextGaussianApprox(), rng.NextGaussianApprox(), rng.NextGaussianApprox()).Normalized);
            }

            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.5, -0.5, 0.7071).Normalized, 105.0);
            var tTrue = new Vector3d(3.2, -2.1, 1.4);
            var (dstPts, dstNrm) = TransformCloud(dstBasePts.ToArray(), dstBaseNrm.ToArray(), rTrue, tTrue);

            var options = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.GlobalThenFine,
                Loss = RegistrationRobustLoss.Tukey,
                FineMaxIterations = 80
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, options);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            AssertProperRotation(res.Rotation);
            Assert.True(RotationErrorDeg(rTrue, res.Rotation) < 2.0, $"rotErr={RotationErrorDeg(rTrue, res.Rotation)}");
            Assert.True((res.Translation - tTrue).Length < 0.03 * diag, $"transErr={(res.Translation - tTrue).Length}, diag={diag}");
            Assert.True(res.InlierRatio > 0.35, $"inlierRatio={res.InlierRatio}");
        }

        [Fact]
        public void SymmetricIcp_FineOnly_ConvergesFromMisalignment()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.10);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.4, 0.2, 0.9).Normalized, 18.0);
            var tTrue = new Vector3d(0.10, -0.07, 0.06);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
            double diag = Diagonal(srcPts);

            var options = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.FineOnly,
                Loss = RegistrationRobustLoss.None,
                InitialRotation = Matrix3d.Identity,
                InitialTranslation = Vector3d.Zero
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, options);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            Assert.True(res.Iterations > 0 && res.Iterations < options.FineMaxIterations, $"iters={res.Iterations}");
            Assert.True(res.Rmse < 1e-5 * diag, $"RMSE={res.Rmse}");
            Assert.True(res.PointToPlaneRmse < 1e-5 * diag);
            Assert.True(RotationErrorDeg(rTrue, res.Rotation) < 0.01, $"rotErr={RotationErrorDeg(rTrue, res.Rotation)}");
            Assert.True((res.Translation - tTrue).Length < 1e-5 * diag);
        }

        [Fact]
        public void SymmetricIcp_HuberAndTukey_RejectGrossOutliers()
        {
            var (srcBase, srcNrmBase) = BuildSteppedBlock(0.11);
            double diag = Diagonal(srcBase);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.2, 0.9, 0.3).Normalized, 6.0);
            var tTrue = new Vector3d(0.04, -0.03, 0.02);
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, rTrue, tTrue);

            var srcPts = new List<Vector3d>(srcBase);
            var srcNrm = new List<Vector3d>(srcNrmBase);
            var dstPts = new List<Vector3d>(dstBase);
            var dstNrm = new List<Vector3d>(dstNrmBase);
            int nOut = srcBase.Length / 5;
            double shift = 0.14 * diag;
            for (int i = 0; i < nOut; ++i) {
                int idx = (int)((long)i * srcBase.Length / nOut);
                if (Math.Abs(srcNrmBase[idx].z) > 0.8) {
                    srcPts.Add(srcBase[idx]);
                    srcNrm.Add(srcNrmBase[idx]);
                    dstPts.Add(rTrue * srcBase[idx] + tTrue + new Vector3d(0.0, 0.0, shift));
                    dstNrm.Add(rTrue * srcNrmBase[idx]);
                } else {
                    srcPts.Add(srcBase[idx] + new Vector3d(0.0, 0.0, -shift));
                    srcNrm.Add(new Vector3d(0.0, 0.0, 1.0));
                    dstPts.Add(rTrue * srcBase[idx] + tTrue + new Vector3d(0.0, 0.0, 0.05 * diag));
                    dstNrm.Add(new Vector3d(0.0, 0.0, 1.0));
                }
            }

            PointCloudRegistrationResult RunLoss(RegistrationRobustLoss loss, double lossScale)
            {
                var opt = new PointCloudRegistrationOptions {
                    Mode = PointCloudRegistrationMode.FineOnly,
                    Loss = loss,
                    MaxCorrespondenceDistance = 0.30 * diag,
                    MaxNormalAngleDeg = 85.0,
                    FineMaxIterations = 60,
                    LossScale = lossScale
                };
                return PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, opt);
            }

            PointCloudRegistrationResult resNone = RunLoss(RegistrationRobustLoss.None, 0.0);
            PointCloudRegistrationResult resHuber = RunLoss(RegistrationRobustLoss.Huber, 0.04 * diag);
            PointCloudRegistrationResult resHuberAuto = RunLoss(RegistrationRobustLoss.Huber, 0.0);
            PointCloudRegistrationResult resTukey = RunLoss(RegistrationRobustLoss.Tukey, 0.04 * diag);

            Assert.True(resNone.Status == PointCloudRegistrationStatus.Success || resNone.Status == PointCloudRegistrationStatus.NotConverged,
                $"Unexpected None status: {resNone.Status} {resNone.Message}");
            Assert.True(resHuber.IsSuccess, $"{resHuber.Status}: {resHuber.Message}");
            Assert.True(resHuberAuto.IsSuccess, $"{resHuberAuto.Status}: {resHuberAuto.Message}");
            Assert.True(resTukey.IsSuccess, $"{resTukey.Status}: {resTukey.Message}");

            double errNone = (resNone.Translation - tTrue).Length;
            double errHuber = (resHuber.Translation - tTrue).Length;
            double errHuberAuto = (resHuberAuto.Translation - tTrue).Length;
            double errTukey = (resTukey.Translation - tTrue).Length;
            Assert.True(errHuber < errNone, $"Huber err {errHuber} should beat None err {errNone}");
            Assert.True(errHuberAuto < errNone, $"Huber(auto) err {errHuberAuto} should beat None err {errNone}");
            Assert.True(errTukey < errNone, $"Tukey err {errTukey} should beat None err {errNone}");
            Assert.True(errTukey < 0.01 * diag, $"Tukey transErr={errTukey}, diag={diag}");
            Assert.True(RotationErrorDeg(rTrue, resTukey.Rotation) < 0.5, $"Tukey rotErr={RotationErrorDeg(rTrue, resTukey.Rotation)}");
        }

        [Fact]
        public void IsolatedZeroSpfhPointsWithCallerNormals_ExcludedFromMatching()
        {
            var (basePts, baseNrm) = BuildSteppedBlock(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.3, -0.6, 0.74).Normalized, 118.0);
            var tTrue = new Vector3d(1.5, -1.0, 2.0);
            var (dstBase, dstNrmBase) = TransformCloud(basePts, baseNrm, rTrue, tTrue);
            double diag = Diagonal(basePts);

            // Stack 10 points strictly along their normal vector so edgeDir x n == 0 -> hasSpfh == false.
            var srcPts = new List<Vector3d>(basePts);
            var srcNrm = new List<Vector3d>(baseNrm);
            var dstPts = new List<Vector3d>(dstBase);
            var dstNrm = new List<Vector3d>(dstNrmBase);
            for (int i = 0; i < 10; ++i) {
                var p = new Vector3d(5.0, 0.0, i * 0.005);
                var n = Vector3d.AxisZ;
                srcPts.Add(p);
                srcNrm.Add(n);
                dstPts.Add(rTrue * p + tTrue);
                dstNrm.Add((rTrue * n).Normalized);
            }

            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            Assert.True(RotationErrorDeg(rTrue, res.Rotation) < 0.1);
            Assert.True((res.Translation - tTrue).Length < 1e-3 * diag);

            // A cloud consisting solely of normal-aligned points has zero valid FPFH descriptors -> DegenerateInput.
            var linePts = new Vector3d[16];
            var lineNrm = new Vector3d[16];
            for (int i = 0; i < 16; ++i) {
                linePts[i] = new Vector3d(0.0, 0.0, i * 0.1);
                lineNrm[i] = Vector3d.AxisZ;
            }
            PointCloudRegistrationResult deg = PointCloudRegistration.Register(linePts, linePts, lineNrm, lineNrm);
            Assert.Equal(PointCloudRegistrationStatus.DegenerateInput, deg.Status);
        }

        // ---- Invariance, Extreme Scales, Determinism, Reuse, Immutability ----

        [Fact]
        public void SimilarityAll_Invariance_WithSuppliedAndAutoNormals()
        {
            var (srcBase, srcNrmBase) = BuildLBracket(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.4, -0.5, 0.76).Normalized, 120.0);
            var tTrue = new Vector3d(1.5, -0.75, 0.5);
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, rTrue, tTrue);
            double diag = Diagonal(srcBase);

            foreach (bool useNormals in new[] { true, false }) {
                PointCloudRegistrationResult baseRes = PointCloudRegistration.Register(
                    srcBase, dstBase, useNormals ? srcNrmBase : null, useNormals ? dstNrmBase : null);
                Assert.True(baseRes.IsSuccess, $"useNormals={useNormals}: {baseRes.Status} - {baseRes.Message}");

                foreach (Similarity sim in Similarity.All()) {
                    var srcS = new Vector3d[srcBase.Length];
                    var dstS = new Vector3d[dstBase.Length];
                    var srcNS = new Vector3d[srcNrmBase.Length];
                    var dstNS = new Vector3d[dstNrmBase.Length];
                    for (int i = 0; i < srcBase.Length; ++i) {
                        srcS[i] = sim.Apply(srcBase[i]);
                        srcNS[i] = sim.ApplyDirection(srcNrmBase[i]);
                    }
                    for (int i = 0; i < dstBase.Length; ++i) {
                        dstS[i] = sim.Apply(dstBase[i]);
                        dstNS[i] = sim.ApplyDirection(dstNrmBase[i]);
                    }

                    PointCloudRegistrationResult res = PointCloudRegistration.Register(
                        srcS, dstS, useNormals ? srcNS : null, useNormals ? dstNS : null);
                    Assert.True(res.IsSuccess, $"useNormals={useNormals}, {sim.Name}: {res.Status} - {res.Message}");
                    AssertProperRotation(res.Rotation);

                    if (sim.IsExact) {
                        AssertBitEqualMatrix(baseRes.Rotation, res.Rotation);
                        AssertBitEqualVector(baseRes.Translation * sim.Scale, res.Translation);
                        Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Rmse * sim.Scale), BitConverter.DoubleToInt64Bits(res.Rmse));
                        Assert.Equal(baseRes.InlierCount, res.InlierCount);
                        Assert.Equal(baseRes.Iterations, res.Iterations);
                        Assert.Equal(baseRes.TupleCount, res.TupleCount);
                        Assert.Equal(baseRes.TupleEvaluations, res.TupleEvaluations);
                    } else {
                        Matrix3d rBack = sim.Rotation.Transpose() * res.Rotation * sim.Rotation;
                        Vector3d tBack = sim.Rotation.Transpose() * ((res.Rotation * sim.Translation + res.Translation - sim.Translation) / sim.Scale);
                        double tol = Math.Max(1e-4, 64.0 * sim.Resolution(diag) / diag);
                        Assert.True(RotationErrorDeg(rTrue, rBack) < 0.05, $"useNormals={useNormals}, {sim.Name}: rotErr={RotationErrorDeg(rTrue, rBack)}");
                        Assert.True((tBack - tTrue).Length < tol * diag, $"useNormals={useNormals}, {sim.Name}: transErr={(tBack - tTrue).Length}");
                    }
                }
            }
        }

        [Fact]
        public void ExtremeScales_Pow2_50_500_MaxRange_SubnormalNormals_AndUtm1e6()
        {
            var (srcBase, srcNrmBase) = BuildLBracket(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.1, 0.8, 0.59).Normalized, 97.0);
            var tTrue = new Vector3d(2.0, -1.25, 0.75);
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, rTrue, tTrue);
            double diag = Diagonal(srcBase);

            PointCloudRegistrationResult baseRes = PointCloudRegistration.Register(srcBase, dstBase, srcNrmBase, dstNrmBase);
            Assert.True(baseRes.IsSuccess);

            foreach (int exp in new[] { -500, -50, -20, 20, 50, 500 }) {
                double s = Pow2(exp);
                var srcS = new Vector3d[srcBase.Length];
                var dstS = new Vector3d[dstBase.Length];
                for (int i = 0; i < srcBase.Length; ++i) {
                    srcS[i] = srcBase[i] * s;
                    dstS[i] = dstBase[i] * s;
                }
                PointCloudRegistrationResult res = PointCloudRegistration.Register(srcS, dstS, srcNrmBase, dstNrmBase);
                Assert.True(res.IsSuccess, $"scale=2^{exp}: {res.Status} - {res.Message}");
                AssertBitEqualMatrix(baseRes.Rotation, res.Rotation);
                AssertBitEqualVector(baseRes.Translation * s, res.Translation);
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Rmse * s), BitConverter.DoubleToInt64Bits(res.Rmse));
            }

            // +-1e308 span (90-degree exact axis rotation keeps coordinates finite within double.MaxValue).
            double huge = 1e308;
            var r90 = new Matrix3d(0, -1, 0, 1, 0, 0, 0, 0, 1);
            var srcHuge = new Vector3d[srcBase.Length];
            var dstHuge = new Vector3d[srcBase.Length];
            var dstHugeN = new Vector3d[srcNrmBase.Length];
            for (int i = 0; i < srcBase.Length; ++i) {
                Vector3d centered = srcBase[i] - new Vector3d(0.5, 0.44, 0.275);
                srcHuge[i] = centered * huge;
                dstHuge[i] = r90 * srcHuge[i];
                dstHugeN[i] = r90 * srcNrmBase[i];
            }
            PointCloudRegistrationResult hugeRes = PointCloudRegistration.Register(srcHuge, dstHuge, srcNrmBase, dstHugeN);
            Assert.True(hugeRes.IsSuccess, $"1e308: {hugeRes.Status} - {hugeRes.Message}");
            Assert.True(RotationErrorDeg(r90, hugeRes.Rotation) < 0.05);
            Assert.True(MathUtil.IsFinite(hugeRes.Rmse));

            // Subnormal caller normals (1e-315) and near-cancelling voxel normal sum.
            var subSrcN = new Vector3d[srcNrmBase.Length];
            var subDstN = new Vector3d[dstNrmBase.Length];
            for (int i = 0; i < srcNrmBase.Length; ++i) {
                subSrcN[i] = srcNrmBase[i] * 1e-315;
                subDstN[i] = dstNrmBase[i] * 1e-315;
            }
            PointCloudRegistrationResult subRes = PointCloudRegistration.Register(srcBase, dstBase, subSrcN, subDstN);
            Assert.True(subRes.IsSuccess, $"subnormal normals: {subRes.Status} - {subRes.Message}");
            Assert.True(RotationErrorDeg(rTrue, subRes.Rotation) < 0.05);
            Assert.True((subRes.Translation - tTrue).Length < 1e-4 * diag);

            // UTM offset (~1e6).
            var utmOffset = new Vector3d(1254321.5, 5712043.25, 312.75);
            var srcUtm = new Vector3d[srcBase.Length];
            var dstUtm = new Vector3d[dstBase.Length];
            for (int i = 0; i < srcBase.Length; ++i) {
                srcUtm[i] = srcBase[i] + utmOffset;
                dstUtm[i] = dstBase[i] + utmOffset;
            }
            PointCloudRegistrationResult utmRes = PointCloudRegistration.Register(srcUtm, dstUtm, srcNrmBase, dstNrmBase);
            Assert.True(utmRes.IsSuccess, $"UTM: {utmRes.Status} - {utmRes.Message}");
            Vector3d tBack = utmRes.Rotation * utmOffset + utmRes.Translation - utmOffset;
            Assert.True(RotationErrorDeg(rTrue, utmRes.Rotation) < 0.05);
            Assert.True((tBack - tTrue).Length < 1e-4 * diag, $"UTM transErr={(tBack - tTrue).Length}");
        }

        [Fact]
        public void Determinism_ParallelEqualsSerial_BitIdentical()
        {
            var (srcPts, srcNrm) = BuildSteppedBlock(0.10);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(-0.3, 0.85, 0.4).Normalized, 128.0);
            var tTrue = new Vector3d(1.7, -2.5, 0.9);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);

            var parOpt = new PointCloudRegistrationOptions { AllowParallel = true };
            var serOpt = new PointCloudRegistrationOptions { AllowParallel = false };

            PointCloudRegistrationResult par1 = PointCloudRegistration.Register(srcPts, dstPts, null, null, parOpt);
            PointCloudRegistrationResult par2 = PointCloudRegistration.Register(srcPts, dstPts, null, null, parOpt);
            PointCloudRegistrationResult ser = PointCloudRegistration.Register(srcPts, dstPts, null, null, serOpt);

            Assert.True(par1.IsSuccess, $"{par1.Status}: {par1.Message}");
            Assert.True(ser.IsSuccess, $"{ser.Status}: {ser.Message}");

            foreach (PointCloudRegistrationResult other in new[] { par2, ser }) {
                Assert.Equal(par1.Status, other.Status);
                AssertBitEqualMatrix(par1.Rotation, other.Rotation);
                AssertBitEqualVector(par1.Translation, other.Translation);
                AssertBitEqualMatrix(par1.CoarseRotation, other.CoarseRotation);
                AssertBitEqualVector(par1.CoarseTranslation, other.CoarseTranslation);
                Assert.Equal(BitConverter.DoubleToInt64Bits(par1.Rmse), BitConverter.DoubleToInt64Bits(other.Rmse));
                Assert.Equal(BitConverter.DoubleToInt64Bits(par1.PointToPlaneRmse), BitConverter.DoubleToInt64Bits(other.PointToPlaneRmse));
                Assert.Equal(par1.InlierCount, other.InlierCount);
                Assert.Equal(par1.Iterations, other.Iterations);
                Assert.Equal(par1.GlobalIterations, other.GlobalIterations);
                Assert.Equal(par1.CorrespondenceCount, other.CorrespondenceCount);
                Assert.Equal(par1.TupleCount, other.TupleCount);
                Assert.Equal(par1.TupleEvaluations, other.TupleEvaluations);
                Assert.Equal(par1.TupleBudgetExhausted, other.TupleBudgetExhausted);
            }
        }

        [Fact]
        public void Reuse_ComputeTwiceOnSameInstance_MatchesFreshInstance()
        {
            var (ptsA, nrmA) = BuildLBracket(0.11);
            var (dstA, dstNrmA) = TransformCloud(ptsA, nrmA, Matrix3d.AxisAngleD(Vector3d.AxisZ, 95.0), new Vector3d(1, 2, 3));
            var (ptsB, nrmB) = BuildSteppedBlock(0.11);
            var (dstB, dstNrmB) = TransformCloud(ptsB, nrmB, Matrix3d.AxisAngleD(new Vector3d(1, 1, 0).Normalized, 142.0), new Vector3d(-2, 0.5, 1.5));

            var reused = new PointCloudRegistration();
            Assert.True(reused.Compute(ptsA, dstA, nrmA, dstNrmA).IsSuccess);
            Assert.Equal(PointCloudRegistrationStatus.TooFewPoints, reused.Compute(new Vector3d[2], dstB).Status);

            PointCloudRegistrationResult resBReused = reused.Compute(ptsB, dstB, nrmB, dstNrmB);
            PointCloudRegistrationResult resBFresh = new PointCloudRegistration().Compute(ptsB, dstB, nrmB, dstNrmB);

            Assert.True(resBReused.IsSuccess);
            Assert.Equal(resBFresh.Status, resBReused.Status);
            AssertBitEqualMatrix(resBFresh.Rotation, resBReused.Rotation);
            AssertBitEqualVector(resBFresh.Translation, resBReused.Translation);
            Assert.Equal(resBFresh.InlierCount, resBReused.InlierCount);
            Assert.Equal(resBFresh.Iterations, resBReused.Iterations);
        }

        [Fact]
        public void InputImmutability_DoesNotMutateCallerArrays()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.12);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisY, 100.0), new Vector3d(0.5, -0.5, 0.25));
            for (int i = 0; i < srcNrm.Length; ++i) srcNrm[i] *= 3.0;
            for (int i = 0; i < dstNrm.Length; ++i) dstNrm[i] *= 0.25;

            var srcPtsSnap = (Vector3d[])srcPts.Clone();
            var dstPtsSnap = (Vector3d[])dstPts.Clone();
            var srcNrmSnap = (Vector3d[])srcNrm.Clone();
            var dstNrmSnap = (Vector3d[])dstNrm.Clone();

            Assert.True(PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm).IsSuccess);

            for (int i = 0; i < srcPts.Length; ++i) {
                AssertBitEqualVector(srcPtsSnap[i], srcPts[i]);
                AssertBitEqualVector(srcNrmSnap[i], srcNrm[i]);
            }
            for (int i = 0; i < dstPts.Length; ++i) {
                AssertBitEqualVector(dstPtsSnap[i], dstPts[i]);
                AssertBitEqualVector(dstNrmSnap[i], dstNrm[i]);
            }
        }

        // ---- Cancellation, Budgets, Helpers & Error Paths ----

        [Fact]
        public void Cancellation_PreCancelledAndMidRun_ReturnsCancelled_AndInstanceStaysUsable()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.12);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisZ, 90.0), new Vector3d(1, 0, 0));

            // 1. Pre-cancelled.
            using (var ctsPre = new CancellationTokenSource()) {
                ctsPre.Cancel();
                var reg = new PointCloudRegistration();
                PointCloudRegistrationResult res = reg.Compute(srcPts, dstPts, srcNrm, dstNrm, ctsPre.Token);
                Assert.Equal(PointCloudRegistrationStatus.Cancelled, res.Status);
                Assert.False(res.IsSuccess);
                Assert.True(double.IsNaN(res.Rmse));
                Assert.True(reg.Compute(srcPts, dstPts, srcNrm, dstNrm, CancellationToken.None).IsSuccess);
            }

            // 2. Mid-copy cancellation via IReadOnlyList wrapper.
            using (var ctsCopy = new CancellationTokenSource()) {
                var wrapped = new CancellingPointList(srcPts, srcPts.Length / 2, ctsCopy);
                var reg = new PointCloudRegistration();
                Assert.Equal(PointCloudRegistrationStatus.Cancelled, reg.Compute(wrapped, dstPts, srcNrm, dstNrm, ctsCopy.Token).Status);
                Assert.True(reg.Compute(srcPts, dstPts, srcNrm, dstNrm, CancellationToken.None).IsSuccess);
            }

            // 3. Mid-pipeline checkpoints inside global and fine loops.
            foreach (string stage in new[] { "fpfh", "fgr", "gnc", "icp", "icp_iter" }) {
                using var ctsStage = new CancellationTokenSource();
                var reg = new PointCloudRegistration {
                    PhaseHook = (s) => { if (s == stage) ctsStage.Cancel(); }
                };
                PointCloudRegistrationResult cancelled = reg.Compute(srcPts, dstPts, srcNrm, dstNrm, ctsStage.Token);
                Assert.Equal(PointCloudRegistrationStatus.Cancelled, cancelled.Status);
                reg.PhaseHook = null;
                Assert.True(reg.Compute(srcPts, dstPts, srcNrm, dstNrm, CancellationToken.None).IsSuccess);
            }
        }

        [Fact]
        public void Budget_DefaultPinned_ExactBoundary_AndExhaustionStatus()
        {
            Assert.Equal(200000, new PointCloudRegistrationOptions().MaxTupleEvaluations);

            var (srcPts, srcNrm) = BuildCompositeMultiBox(0.11);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisX, 110.0), new Vector3d(1.0, 2.0, -1.0));

            PointCloudRegistrationResult baseline = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm,
                new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly });
            Assert.True(baseline.IsSuccess, $"{baseline.Status}: {baseline.Message}");
            Assert.False(baseline.TupleBudgetExhausted);
            int exactTotal = baseline.TupleEvaluations;
            Assert.True(exactTotal > 10);

            // At exact cap T: completes cleanly without truncation.
            PointCloudRegistrationResult atCap = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm,
                new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly, MaxTupleEvaluations = exactTotal });
            Assert.True(atCap.IsSuccess, $"{atCap.Status}: {atCap.Message}");
            Assert.False(atCap.TupleBudgetExhausted);
            Assert.Equal(exactTotal, atCap.TupleEvaluations);

            // At T - 1: strictly fails with BudgetExceeded (kills > vs >= mutant).
            PointCloudRegistrationResult belowCap = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm,
                new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly, MaxTupleEvaluations = exactTotal - 1 });
            Assert.Equal(PointCloudRegistrationStatus.BudgetExceeded, belowCap.Status);
            Assert.True(belowCap.TupleBudgetExhausted);
            Assert.Equal(exactTotal - 1, belowCap.TupleEvaluations);
        }

        [Fact]
        public void Budget_TupleEvaluations_InvariantUnderPow2AndRenumbering()
        {
            var (srcBase, srcNrmBase) = BuildDyadicSteppedRig();
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, Matrix3d.Identity, new Vector3d(1.0, -0.5, 0.25));

            var opt = new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly };
            PointCloudRegistrationResult baseRes = PointCloudRegistration.Register(srcBase, dstBase, srcNrmBase, dstNrmBase, opt);
            Assert.True(baseRes.IsSuccess, $"{baseRes.Status}: {baseRes.Message}");
            const int expected = 51394;
            Assert.Equal(expected, baseRes.TupleEvaluations);

            // Pow2 invariance.
            foreach (double s in new[] { Pow2(-10), Pow2(10) }) {
                var sPts = new Vector3d[srcBase.Length];
                var dPts = new Vector3d[dstBase.Length];
                for (int i = 0; i < srcBase.Length; ++i) {
                    sPts[i] = srcBase[i] * s;
                    dPts[i] = dstBase[i] * s;
                }
                PointCloudRegistrationResult scaled = PointCloudRegistration.Register(sPts, dPts, srcNrmBase, dstNrmBase, opt);
                Assert.True(scaled.IsSuccess);
                Assert.Equal(expected, scaled.TupleEvaluations);
            }

            // Input point renumbering invariance.
            var rng = new UniformRng(0xCAFEBABE12345678UL);
            var perm = new int[srcBase.Length];
            for (int i = 0; i < perm.Length; ++i) perm[i] = i;
            for (int i = perm.Length - 1; i > 0; --i) {
                int k = (int)(rng.NextDouble() * (i + 1));
                int tmp = perm[i]; perm[i] = perm[k]; perm[k] = tmp;
            }
            var pSrc = new Vector3d[srcBase.Length];
            var pSrcN = new Vector3d[srcBase.Length];
            var pDst = new Vector3d[dstBase.Length];
            var pDstN = new Vector3d[dstBase.Length];
            for (int i = 0; i < perm.Length; ++i) {
                pSrc[i] = srcBase[perm[i]];
                pSrcN[i] = srcNrmBase[perm[i]];
                pDst[i] = dstBase[perm[i]];
                pDstN[i] = dstNrmBase[perm[i]];
            }
            PointCloudRegistrationResult renumbered = PointCloudRegistration.Register(pSrc, pDst, pSrcN, pDstN, opt);
            Assert.True(renumbered.IsSuccess);
            Assert.Equal(expected, renumbered.TupleEvaluations);
        }

        [Fact]
        public void Budget_WorkCounterSizeSeries_BoundedByPoolCap()
        {
            const int worstCaseCap = (320 * 319) / 2 + (64 * 63 * 62) / 6;
            double[] steps = { 0.24, 0.16, 0.10 };
            int[] evals = new int[steps.Length];
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.2, 0.6, 0.77).Normalized, 100.0);
            var tTrue = new Vector3d(1.0, -1.0, 0.5);

            for (int i = 0; i < steps.Length; ++i) {
                var (srcPts, srcNrm) = BuildSteppedBlock(steps[i]);
                var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
                PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm,
                    new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly });
                Assert.True(res.IsSuccess, $"step={steps[i]}: {res.Status} - {res.Message}");
                Assert.False(res.TupleBudgetExhausted);
                int p = Math.Min(res.CorrespondenceCount, 320);
                int tp = Math.Min(p, 64);
                int stepBound = (p * (p - 1)) / 2 + (tp * (tp - 1) * (tp - 2)) / 6;
                Assert.InRange(res.TupleEvaluations, 1, Math.Min(stepBound, worstCaseCap));
                evals[i] = res.TupleEvaluations;
            }
            Assert.True(evals[2] > 0 && evals[1] > 0 && evals[0] > 0);
        }

        [Fact]
        public void NotConverged_WhenFineMaxIterationsIsOne_ReturnsNotConverged()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.11);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisZ, 15.0), new Vector3d(0.15, -0.10, 0.05));

            var opt = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.FineOnly,
                FineMaxIterations = 1,
                RelativeRotationTolerance = 1e-12,
                RelativeTranslationTolerance = 1e-12
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, opt);
            Assert.Equal(PointCloudRegistrationStatus.NotConverged, res.Status);
            Assert.Equal(1, res.Iterations);
            AssertProperRotation(res.Rotation);
            Assert.True(MathUtil.IsFinite(res.Rmse));
        }

        [Fact]
        public void ApiHelpers_Coplanar_DownsampleCaps_AndLengthOptionRange()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.12);
            Matrix3d rTrue = Matrix3d.AxisAngleD(Vector3d.AxisZ, 25.0);
            var tTrue = new Vector3d(0.4, -0.3, 0.2);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);

            // SetInitialTransform, ToFrame, TransformVector.
            var optFrame = new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.FineOnly };
            var initFrame = new Frame3d(tTrue, new Quaterniond(rTrue));
            optFrame.SetInitialTransform(initFrame);
            PointCloudRegistrationResult resFrame = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, optFrame);
            Assert.True(resFrame.IsSuccess);
            Frame3d outFrame = resFrame.ToFrame();
            Assert.True((outFrame.FromFrameP(srcPts[0]) - dstPts[0]).Length < 1e-6);
            Assert.True((resFrame.TransformVector(srcNrm[0]) - dstNrm[0]).Length < 1e-6);

            Assert.Throws<ArgumentException>(() => optFrame.SetInitialTransform(new Frame3d(Vector3d.Zero, Quaterniond.Zero)));
            Assert.Throws<ArgumentException>(() => optFrame.SetInitialTransform(new Frame3d(new Vector3d(double.NaN, 0, 0), Quaterniond.Identity)));

            // MaxNormalAngleDeg = 180.0 and NormalNeighbors = 4 boundary.
            var opt180 = new PointCloudRegistrationOptions { MaxNormalAngleDeg = 180.0, NormalNeighbors = 4 };
            Assert.True(PointCloudRegistration.Register(srcPts, dstPts, null, null, opt180).IsSuccess);

            // DownsampleCapped with MaxGlobalPoints = 10 boundary (coarsens aggressively cleanly without crash).
            var optMinCap = new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly, MaxGlobalPoints = 10 };
            PointCloudRegistrationResult resMinCap = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, optMinCap);
            Assert.True(resMinCap.Rotation.Row0.IsFinite && resMinCap.Translation.IsFinite);
            Assert.True(resMinCap.Status == PointCloudRegistrationStatus.Success || resMinCap.Status == PointCloudRegistrationStatus.InsufficientCorrespondences || resMinCap.Status == PointCloudRegistrationStatus.TooFewPoints);

            // Auto-voxel retry path when downsampling drops below MinCorrespondences (10-point non-coplanar cloud).
            var smallRig = new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0.8, 0), new Vector3d(0, 0, 0.6),
                new Vector3d(1, 0.8, 0), new Vector3d(0.5, 0.2, 0.5), new Vector3d(0.2, 0.6, 0.4),
                new Vector3d(0.8, 0.1, 0.3), new Vector3d(0.1, 0.1, 0.02), new Vector3d(0.1, 0.1, 0.02)
            };
            var smallRigNrm = new[] {
                Vector3d.AxisZ, Vector3d.AxisZ, Vector3d.AxisY, Vector3d.AxisX,
                Vector3d.AxisZ, new Vector3d(1, 1, 1).Normalized, Vector3d.AxisY,
                Vector3d.AxisX, new Vector3d(1, 0, 0), new Vector3d(-1, 1e-315, 0)
            };
            PointCloudRegistrationResult retryRes = PointCloudRegistration.Register(smallRig, smallRig, smallRigNrm, smallRigNrm,
                new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.GlobalOnly, MinCorrespondences = 6 });
            Assert.True(retryRes.Rotation.Row0.IsFinite && retryRes.Translation.IsFinite);

            // Coplanar cloud stays finite without throwing.
            var planePts = new List<Vector3d>();
            for (int y = 0; y < 6; ++y)
                for (int x = 0; x < 6; ++x)
                    planePts.Add(new Vector3d(x * 0.2, y * 0.2, 0.0));
            PointCloudRegistrationResult planeRes = PointCloudRegistration.Register(planePts, planePts);
            Assert.True(planeRes.Rotation.Row0.IsFinite && planeRes.Translation.IsFinite);

            // Positive length option underflow and overflow return InvalidInput instead of silent auto mode.
            var bigPts = new Vector3d[srcPts.Length];
            var smallPts = new Vector3d[srcPts.Length];
            for (int i = 0; i < srcPts.Length; ++i) {
                bigPts[i] = srcPts[i] * 1e200;
                smallPts[i] = srcPts[i] * 1e-200;
            }
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput,
                PointCloudRegistration.Register(bigPts, bigPts, srcNrm, srcNrm, new PointCloudRegistrationOptions { VoxelSize = 1e-300 }).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput,
                PointCloudRegistration.Register(smallPts, smallPts, srcNrm, srcNrm, new PointCloudRegistrationOptions { VoxelSize = 1e200 }).Status);
        }

        [Fact]
        public void InvalidInputs_AndDegenerateCases_ReturnExpectedStatuses()
        {
            var (validPts, validNrm) = BuildLBracket(0.16);

            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(null!, validPts).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, null!).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, new Vector3d[1], null).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, null, new Vector3d[1]).Status);

            var badOptions = new PointCloudRegistrationOptions[] {
                new PointCloudRegistrationOptions { VoxelSize = -0.1 },
                new PointCloudRegistrationOptions { VoxelSize = double.NaN },
                new PointCloudRegistrationOptions { FeatureRadius = -1.0 },
                new PointCloudRegistrationOptions { NormalRadius = double.PositiveInfinity },
                new PointCloudRegistrationOptions { NormalNeighbors = 3 },
                new PointCloudRegistrationOptions { NormalNeighbors = 257 },
                new PointCloudRegistrationOptions { MaxCorrespondenceDistance = -0.5 },
                new PointCloudRegistrationOptions { MaxNormalAngleDeg = 181.0 },
                new PointCloudRegistrationOptions { TupleScale = 0.0 },
                new PointCloudRegistrationOptions { TupleScale = 1.1 },
                new PointCloudRegistrationOptions { GlobalMaxIterations = 0 },
                new PointCloudRegistrationOptions { FineMaxIterations = 0 },
                new PointCloudRegistrationOptions { LossScale = -0.1 },
                new PointCloudRegistrationOptions { MinCorrespondences = 2 },
                new PointCloudRegistrationOptions { MaxGlobalPoints = 9 },
                new PointCloudRegistrationOptions { MaxGlobalPoints = 50001 },
                new PointCloudRegistrationOptions { MaxTupleEvaluations = -1 },
                new PointCloudRegistrationOptions { Mode = (PointCloudRegistrationMode)99 },
                new PointCloudRegistrationOptions { Loss = (RegistrationRobustLoss)99 },
                new PointCloudRegistrationOptions { InitialTranslation = new Vector3d(double.NaN, 0, 0) },
                new PointCloudRegistrationOptions { InitialRotation = new Matrix3d(2, 0, 0, 0, 2, 0, 0, 0, 2) },
                new PointCloudRegistrationOptions { InitialRotation = new Matrix3d(-1, 0, 0, 0, 1, 0, 0, 0, 1) }
            };
            foreach (PointCloudRegistrationOptions opt in badOptions)
                Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, validNrm, validNrm, opt).Status);

            var nanPts = (Vector3d[])validPts.Clone();
            nanPts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(nanPts, validPts).Status);

            var zeroNrm = (Vector3d[])validNrm.Clone();
            zeroNrm[0] = Vector3d.Zero;
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, zeroNrm, validNrm).Status);

            var twoPts = new[] { Vector3d.Zero, Vector3d.AxisX };
            Assert.Equal(PointCloudRegistrationStatus.TooFewPoints, PointCloudRegistration.Register(twoPts, validPts).Status);

            var coincident = new Vector3d[12];
            for (int i = 0; i < coincident.Length; ++i) coincident[i] = new Vector3d(1, 2, 3);
            Assert.Equal(PointCloudRegistrationStatus.DegenerateInput, PointCloudRegistration.Register(coincident, validPts).Status);

            var collinear = new Vector3d[12];
            for (int i = 0; i < collinear.Length; ++i) collinear[i] = new Vector3d(i * 0.1, 0.0, 0.0);
            Assert.Equal(PointCloudRegistrationStatus.DegenerateInput, PointCloudRegistration.Register(collinear, collinear).Status);
        }

        // ---- Separately Sampled, Cut-Off, Symmetric & Ambiguity Gate Tests ----

        static (Vector3d[] Points, Vector3d[] Normals) SampleMeshDeterministically(DMesh3 mesh, int count, ulong seed)
        {
            var rng = new UniformRng(seed);
            var tids = new List<int>(mesh.TriangleCount);
            var cdf = new double[mesh.TriangleCount];
            double total = 0.0;
            int idx = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                double a = mesh.GetTriArea(tid);
                total += a;
                cdf[idx++] = total;
                tids.Add(tid);
            }
            var pts = new Vector3d[count];
            var nrm = new Vector3d[count];
            Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
            for (int i = 0; i < count; ++i) {
                double u = rng.NextDouble() * total;
                int lo = Array.BinarySearch(cdf, u);
                if (lo < 0) lo = ~lo;
                if (lo >= tids.Count) lo = tids.Count - 1;
                int tid = tids[lo];
                mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
                double r1 = Math.Sqrt(rng.NextDouble());
                double r2 = rng.NextDouble();
                pts[i] = (1.0 - r1) * v0 + (r1 * (1.0 - r2)) * v1 + (r1 * r2) * v2;
                nrm[i] = mesh.GetTriNormal(tid);
            }
            return (pts, nrm);
        }

        static (Vector3d[] Points, Vector3d[] Normals) PlaneCutCloud(
            Vector3d[] pts, Vector3d[] nrm, Vector3d dir, double keepFrac, bool keepHigh)
        {
            int n = pts.Length;
            var proj = new double[n];
            for (int i = 0; i < n; ++i) proj[i] = pts[i].Dot(dir);
            var sorted = (double[])proj.Clone();
            Array.Sort(sorted);
            int cutIdx = keepHigh
                ? Math.Max(0, Math.Min(n - 1, (int)((1.0 - keepFrac) * n)))
                : Math.Max(0, Math.Min(n - 1, (int)(keepFrac * n)));
            double thresh = sorted[cutIdx];
            var outP = new List<Vector3d>(n);
            var outN = new List<Vector3d>(n);
            for (int i = 0; i < n; ++i) {
                if (keepHigh ? (proj[i] >= thresh) : (proj[i] <= thresh)) {
                    outP.Add(pts[i]);
                    outN.Add(nrm[i]);
                }
            }
            return (outP.ToArray(), outN.ToArray());
        }

        static DMesh3 BuildAsymmetricMeshForSampling()
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.4, 0.45, 0.30)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.45, 0.0), new Vector3d(0.42, 1.05, 0.55)),
                new AxisAlignedBox3d(new Vector3d(0.85, 0.0, 0.30), new Vector3d(1.30, 0.35, 0.85)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, -0.35), new Vector3d(0.55, 0.38, 0.0))
            };
            var acc = new DMesh3();
            var ed = new MeshEditor(acc);
            foreach (AxisAlignedBox3d bx in boxes) {
                var g = new TrivialBox3Generator { Box = new Box3d(bx) };
                g.Generate();
                ed.AppendMesh(g.MakeDMesh());
            }
            return acc;
        }

        [Fact]
        public void SymmetricShapes_CubeCylinderSphereAndPlane_ReturnAmbiguous()
        {
            DMesh3 cube = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            DMesh3 cyl = new CappedCylinderGenerator { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1.5f, Slices = 48 }.Generate().MakeDMesh();
            DMesh3 sph = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 14 }.Generate().MakeDMesh();

            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.3, 0.7, -0.6).Normalized, 113.0);
            var tTrue = new Vector3d(1.2, -0.8, 0.9);

            foreach ((string name, DMesh3 mesh, ulong seed) in new[] { ("Cube", cube, 101UL), ("Cylinder", cyl, 202UL), ("Sphere", sph, 303UL) }) {
                var (sp, sn) = SampleMeshDeterministically(mesh, 1400, seed);
                var (tbp, tbn) = SampleMeshDeterministically(mesh, 1400, seed + 1000UL);
                var (tp, tn) = TransformCloud(tbp, tbn, rTrue, tTrue);

                PointCloudRegistrationResult res = PointCloudRegistration.Register(sp, tp, sn, tn);
                Assert.True(res.Status == PointCloudRegistrationStatus.Ambiguous,
                    $"{name}: expected Ambiguous, got {res.Status} ({res.Message})");
                Assert.False(res.IsSuccess);
                AssertProperRotation(res.Rotation);
            }

            // Planar patch (continuous 3-DOF sliding/rotation degeneracy) also returns Ambiguous.
            var planePts = new List<Vector3d>();
            var planeNrm = new List<Vector3d>();
            for (int y = 0; y < 12; ++y) {
                for (int x = 0; x < 12; ++x) {
                    planePts.Add(new Vector3d(x * 0.1, y * 0.1, 0.0));
                    planeNrm.Add(Vector3d.AxisZ);
                }
            }
            var (tpPlane, tnPlane) = TransformCloud(planePts.ToArray(), planeNrm.ToArray(), rTrue, tTrue);
            PointCloudRegistrationResult planeRes = PointCloudRegistration.Register(planePts, tpPlane, planeNrm, tnPlane);
            Assert.Equal(PointCloudRegistrationStatus.Ambiguous, planeRes.Status);
            Assert.False(planeRes.IsSuccess);
        }

        [Fact]
        public void SeparatelySampled_FullAndCutOffOverlap_ZeroWrongSuccesses()
        {
            DMesh3 mesh = BuildAsymmetricMeshForSampling();
            double diag = mesh.CachedBounds.DiagonalLength;
            var (evalPts, _) = SampleMeshDeterministically(mesh, 200, 999UL);

            // 1. Separately sampled full overlap recovers true pose cleanly.
            var (sFull, sFullN) = SampleMeshDeterministically(mesh, 1600, 1001UL);
            var (tFullBase, tFullBaseN) = SampleMeshDeterministically(mesh, 1600, 2002UL);
            Matrix3d rFull = Matrix3d.AxisAngleD(new Vector3d(0.4, -0.6, 0.7).Normalized, 127.0);
            var tFull = new Vector3d(-1.3, 2.1, -0.7);
            var (tFullPts, tFullNrm) = TransformCloud(tFullBase, tFullBaseN, rFull, tFull);

            PointCloudRegistrationResult fullRes = PointCloudRegistration.Register(sFull, tFullPts, sFullN, tFullNrm);
            Assert.True(fullRes.IsSuccess, $"Full separately sampled failed: {fullRes.Status} ({fullRes.Message})");
            double fullErr = 0.0;
            for (int i = 0; i < evalPts.Length; ++i)
                fullErr += ((rFull * evalPts[i] + tFull) - fullRes.Transform(evalPts[i])).LengthSquared;
            fullErr = Math.Sqrt(fullErr / evalPts.Length);
            Assert.True(fullErr < 0.005 * diag, $"Full separately sampled pose error {fullErr / diag:F5} * diag");

            // 2. Cut-off partial overlaps (60% and 30%) across multiple cut planes & rotations: ZERO wrong Success!
            var cutDirs = new[] {
                new Vector3d(1, 0, 0),
                new Vector3d(0, 1, 0),
                new Vector3d(1, 1, 0.5).Normalized,
                new Vector3d(-0.4, 0.8, -0.5).Normalized
            };
            double[] angles = { 75.0, 132.0, 164.0, 98.0 };
            int rightCount = 0;
            for (int k = 0; k < cutDirs.Length; ++k) {
                foreach (double ov in new[] { 0.6, 0.3 }) {
                    double keepFrac = 0.5 * (1.0 + ov);
                    var (fs, fsn) = SampleMeshDeterministically(mesh, 1600, 3000UL + (ulong)(k * 17) + (ov > 0.5 ? 0UL : 500UL));
                    var (ft, ftn) = SampleMeshDeterministically(mesh, 1600, 4000UL + (ulong)(k * 17) + (ov > 0.5 ? 0UL : 500UL));
                    var (sp, sn) = PlaneCutCloud(fs, fsn, cutDirs[k], keepFrac, keepHigh: false);
                    var (tbp, tbn) = PlaneCutCloud(ft, ftn, cutDirs[k], keepFrac, keepHigh: true);

                    Matrix3d rT = Matrix3d.AxisAngleD(new Vector3d(0.2 + 0.1 * k, -0.7, 0.6 - 0.1 * k).Normalized, angles[k]);
                    var tT = new Vector3d(0.5 * k, -0.8, 1.1);
                    var (tp, tn) = TransformCloud(tbp, tbn, rT, tT);

                    PointCloudRegistrationResult res = PointCloudRegistration.Register(sp, tp, sn, tn);
                    if (res.IsSuccess) {
                        double rms = 0.0;
                        for (int i = 0; i < evalPts.Length; ++i)
                            rms += ((rT * evalPts[i] + tT) - res.Transform(evalPts[i])).LengthSquared;
                        rms = Math.Sqrt(rms / evalPts.Length);
                        Assert.True(rms <= 0.01 * diag,
                            $"Wrong Success on k={k}, ov={ov}: err/diag={rms / diag:F4}, inlierRatio={res.InlierRatio:F3}");
                        rightCount++;
                    } else {
                        Assert.True(
                            res.Status == PointCloudRegistrationStatus.Ambiguous ||
                            res.Status == PointCloudRegistrationStatus.InsufficientCorrespondences ||
                            res.Status == PointCloudRegistrationStatus.NotConverged,
                            $"Unexpected non-success status {res.Status}");
                    }
                }
            }
            Assert.True(rightCount >= 2, $"Expected at least 2 true partial-overlap recoveries, got {rightCount}");
        }

        [Fact]
        public void DisjointHalvesAndIncompatibleShapes_NeverReportSuccess()
        {
            // Disjoint non-overlapping halves of an asymmetric shape must never return Success.
            DMesh3 mesh = BuildAsymmetricMeshForSampling();
            var (fs, fsn) = SampleMeshDeterministically(mesh, 1400, 7701UL);
            var (ft, ftn) = SampleMeshDeterministically(mesh, 1400, 7702UL);
            var (leftP, leftN) = PlaneCutCloud(fs, fsn, Vector3d.AxisX, 0.35, keepHigh: false);
            var (rightP, rightN) = PlaneCutCloud(ft, ftn, Vector3d.AxisX, 0.35, keepHigh: true);
            Matrix3d rRot = Matrix3d.AxisAngleD(new Vector3d(0.3, 0.8, -0.5).Normalized, 117.0);
            var (rightTP, rightTN) = TransformCloud(rightP, rightN, rRot, new Vector3d(1.5, -1.0, 0.5));

            PointCloudRegistrationResult disjointRes = PointCloudRegistration.Register(leftP, rightTP, leftN, rightTN);
            Assert.False(disjointRes.IsSuccess, $"Disjoint halves wrongly reported Success (inlierRatio={disjointRes.InlierRatio:F3})");

            // Symmetric box with a prominent asymmetric corner block (~22% of surface area):
            // full cloud resolves uniquely; symmetric body alone is Ambiguous.
            var symBody = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.6, 0.4, 0.3)) }.Generate().MakeDMesh();
            var withTab = new DMesh3(symBody);
            var tab = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.35, 0.20, 0.55), new Vector3d(0.30, 0.25, 0.25)) }.Generate().MakeDMesh();
            new MeshEditor(withTab).AppendMesh(tab);

            var (sTab, sTabN) = SampleMeshDeterministically(withTab, 1400, 8801UL);
            var (tTabB, tTabBN) = SampleMeshDeterministically(withTab, 1400, 8802UL);
            Matrix3d r180 = Matrix3d.AxisAngleD(Vector3d.AxisZ, 180.0);
            var (tTab, tTabN) = TransformCloud(tTabB, tTabBN, r180, new Vector3d(0.8, -0.4, 0.2));
            PointCloudRegistrationResult uniqueRes = PointCloudRegistration.Register(sTab, tTab, sTabN, tTabN);
            Assert.True(uniqueRes.IsSuccess, $"Box-with-tab expected Success, got {uniqueRes.Status} ({uniqueRes.Message})");
            Assert.True(RotationErrorDeg(r180, uniqueRes.Rotation) < 1.0, $"rotErr={RotationErrorDeg(r180, uniqueRes.Rotation)}");

            var (sSym, sSymN) = SampleMeshDeterministically(symBody, 1400, 8803UL);
            var (tSymB, tSymBN) = SampleMeshDeterministically(symBody, 1400, 8804UL);
            var (tSym, tSymN) = TransformCloud(tSymB, tSymBN, r180, new Vector3d(0.8, -0.4, 0.2));
            PointCloudRegistrationResult symRes = PointCloudRegistration.Register(sSym, tSym, sSymN, tSymN);
            Assert.Equal(PointCloudRegistrationStatus.Ambiguous, symRes.Status);
            Assert.False(symRes.IsSuccess);

            // FineOnly mode on a planar patch and a sphere must still return Ambiguous via 6-DOF Hessian conditioning.
            var planePts = new List<Vector3d>();
            var planeNrm = new List<Vector3d>();
            for (int y = 0; y < 12; ++y)
                for (int x = 0; x < 12; ++x) {
                    planePts.Add(new Vector3d(x * 0.1, y * 0.1, 0.0));
                    planeNrm.Add(Vector3d.AxisZ);
                }
            var fineOpt = new PointCloudRegistrationOptions { Mode = PointCloudRegistrationMode.FineOnly };
            PointCloudRegistrationResult finePlane = PointCloudRegistration.Register(planePts, planePts, planeNrm, planeNrm, fineOpt);
            Assert.Equal(PointCloudRegistrationStatus.Ambiguous, finePlane.Status);

            DMesh3 sph = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 14 }.Generate().MakeDMesh();
            var (sphS, sphSN) = SampleMeshDeterministically(sph, 1200, 9101UL);
            var (sphT, sphTN) = SampleMeshDeterministically(sph, 1200, 9102UL);
            PointCloudRegistrationResult fineSph = PointCloudRegistration.Register(sphS, sphT, sphSN, sphTN, fineOpt);
            Assert.Equal(PointCloudRegistrationStatus.Ambiguous, fineSph.Status);

            // Uniformly inflated copy (1.06x scale): high coarse overlap and unique orientation,
            // but surfaces sit apart so Gate 2 tight point-to-plane residual must reject it.
            var (lSrc, lSrcN) = BuildLBracket(0.08);
            var lInflated = new Vector3d[lSrc.Length];
            for (int i = 0; i < lSrc.Length; ++i) lInflated[i] = lSrc[i] * 1.06;
            PointCloudRegistrationResult scaleMismatch = PointCloudRegistration.Register(lSrc, lInflated, lSrcN, lSrcN, fineOpt);
            Assert.Equal(PointCloudRegistrationStatus.InsufficientCorrespondences, scaleMismatch.Status);
            Assert.False(scaleMismatch.IsSuccess);
        }

        [Fact]
        public void TouchingBoxes_PartialOverlapAndOutliers_ZeroWrongSuccesses()
        {
            // Regression for review repro: big box (half-size 0.3 x 0.15 x 0.2) + small corner tab (0.1^3 at (0.1, 0.25, 0.05)).
            // Previously produced 7/48 wrong 180-deg-flipped Success results at 30% overlap.
            var mesh = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.3, 0.15, 0.2)) }.Generate().MakeDMesh();
            var tab = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.25, 0.05), new Vector3d(0.1, 0.1, 0.1)) }.Generate().MakeDMesh();
            MeshEditor.Append(mesh, tab);
            var tree = new DMeshAABBTree3(mesh, true);
            double diag = mesh.CachedBounds.DiagonalLength;

            var rng = new UniformRng(20261227UL);
            Vector3d RandomUnit()
            {
                var v = new Vector3d(rng.NextGaussianApprox(), rng.NextGaussianApprox(), rng.NextGaussianApprox());
                return v.LengthSquared > 1e-12 ? v.Normalized : Vector3d.AxisX;
            }
            Matrix3d RandomRot()
            {
                double u1 = rng.NextDouble();
                double u2 = rng.NextDouble() * 2.0 * Math.PI;
                double u3 = rng.NextDouble() * 2.0 * Math.PI;
                var q = new Quaterniond(
                    Math.Sqrt(1.0 - u1) * Math.Sin(u2),
                    Math.Sqrt(1.0 - u1) * Math.Cos(u2),
                    Math.Sqrt(u1) * Math.Sin(u3),
                    Math.Sqrt(u1) * Math.Cos(u3));
                return q.ToRotationMatrix();
            }

            (Vector3d[] Pts, Vector3d[] Nrm) AddOutliers(Vector3d[] pts, Vector3d[] nrm, double outlierFrac)
            {
                if (outlierFrac <= 0.0) return (pts, nrm);
                int nOut = (int)(pts.Length * outlierFrac / (1.0 - outlierFrac));
                var bb = AxisAlignedBox3d.Empty;
                foreach (Vector3d p in pts) bb.Contain(p);
                double d = bb.DiagonalLength;
                var op = new Vector3d[pts.Length + nOut];
                var on = new Vector3d[nrm.Length + nOut];
                Array.Copy(pts, op, pts.Length);
                Array.Copy(nrm, on, nrm.Length);
                for (int k = 0; k < nOut; ++k) {
                    op[pts.Length + k] = bb.Center + new Vector3d(
                        (rng.NextDouble() - 0.5) * 1.5 * d,
                        (rng.NextDouble() - 0.5) * 1.5 * d,
                        (rng.NextDouble() - 0.5) * 1.5 * d);
                    on[nrm.Length + k] = RandomUnit();
                }
                return (op, on);
            }

            int fullOk = 0;
            foreach (double ov in new[] { 1.0, 0.6, 0.3 }) {
                foreach (double outF in new[] { 0.0, 0.2 }) {
                    for (int trial = 0; trial < 4; ++trial) {
                        var (sP, sN) = SampleMeshDeterministically(mesh, 1800, 10000UL + (ulong)(trial * 101 + (int)(ov * 1000) + (int)(outF * 100)));
                        var (tP, tN) = SampleMeshDeterministically(mesh, 1800, 20000UL + (ulong)(trial * 101 + (int)(ov * 1000) + (int)(outF * 100)));
                        if (ov < 1.0) {
                            Vector3d cutDir = RandomUnit();
                            double kf = 0.5 + 0.5 * ov;
                            (sP, sN) = PlaneCutCloud(sP, sN, cutDir, kf, keepHigh: false);
                            (tP, tN) = PlaneCutCloud(tP, tN, cutDir, kf, keepHigh: true);
                        }
                        (sP, sN) = AddOutliers(sP, sN, outF);
                        (tP, tN) = AddOutliers(tP, tN, outF);
                        Matrix3d rTrue = RandomRot();
                        Vector3d tTrue = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * diag;
                        (tP, tN) = TransformCloud(tP, tN, rTrue, tTrue);

                        PointCloudRegistrationResult res = PointCloudRegistration.Register(sP, tP, sN, tN);
                        if (!res.IsSuccess) continue;

                        double maxPose = 0.0;
                        double maxSurf = 0.0;
                        Matrix3d rTrueT = rTrue.Transpose();
                        foreach (int vid in mesh.VertexIndices()) {
                            Vector3d v = mesh.GetVertex(vid);
                            Vector3d pEst = res.Transform(v);
                            double pe = (pEst - (rTrue * v + tTrue)).Length / diag;
                            if (pe > maxPose) maxPose = pe;
                            Vector3d pBack = rTrueT * (pEst - tTrue);
                            double se = Math.Sqrt(tree.FindNearestTriangle(pBack, out double d2) >= 0 ? d2 : 0.0) / diag;
                            if (se > maxSurf) maxSurf = se;
                        }
                        Assert.True(maxPose < 1e-2 || maxSurf < 1e-2,
                            $"Wrong Success ov={ov:F1} out={outF:F1} trial={trial}: poseErr={maxPose:F4}, surfErr={maxSurf:F4}");
                        if (ov == 1.0 && outF == 0.0 && maxPose < 1e-3)
                            fullOk++;
                    }
                }
            }
            Assert.True(fullOk >= 3, $"Expected clean full-overlap touching-boxes recovery, got {fullOk}/4");
        }

        [Fact]
        public void SurfaceConsistency_RefusesFreeSpaceContradiction()
        {
            var (basePts, baseNrm) = BuildSteppedBlock(0.08);
            double diag = Diagonal(basePts);

            // Add a coherent slab floating in front of the top face (+Z) of source only (~30% of source).
            var srcPts = new List<Vector3d>(basePts);
            var srcNrm = new List<Vector3d>(baseNrm);
            int extraTarget = (int)(basePts.Length * 0.45);
            int side = (int)Math.Ceiling(Math.Sqrt(extraTarget));
            for (int ix = 0; ix < side && srcPts.Count - basePts.Length < extraTarget; ++ix) {
                for (int iy = 0; iy < side && srcPts.Count - basePts.Length < extraTarget; ++iy) {
                    double x = 0.05 + 1.1 * ix / Math.Max(1, side - 1);
                    double y = 0.05 + 0.7 * iy / Math.Max(1, side - 1);
                    double z = 0.9 + 0.14 * diag;
                    srcPts.Add(new Vector3d(x, y, z));
                    srcNrm.Add(Vector3d.AxisZ);
                }
            }

            var opts = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.FineOnly,
                Loss = RegistrationRobustLoss.Tukey,
                FineMaxIterations = 30
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, basePts, srcNrm, baseNrm, opts);
            Assert.Equal(PointCloudRegistrationStatus.InsufficientCorrespondences, res.Status);
            Assert.Contains("free space", res.Message);
        }

        [Fact]
        public void SurfaceConsistency_RefusesCoherentResidualBias_AllowsZeroMeanNoise()
        {
            var (basePts, baseNrm) = BuildSteppedBlock(0.08);
            double diag = Diagonal(basePts);

            // Constant outward shell offset along every normal: stationary for symmetric point-to-plane ICP,
            // so the residual magnitude (~0.002 * diag) is spatially coherent across all faces.
            var offsetPts = new Vector3d[basePts.Length];
            double offset = 0.0022 * diag;
            for (int i = 0; i < basePts.Length; ++i)
                offsetPts[i] = basePts[i] + baseNrm[i] * offset;

            var opts = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.FineOnly,
                Loss = RegistrationRobustLoss.Tukey,
                FineMaxIterations = 30
            };
            PointCloudRegistrationResult biased = PointCloudRegistration.Register(offsetPts, basePts, baseNrm, baseNrm, opts);
            Assert.Equal(PointCloudRegistrationStatus.InsufficientCorrespondences, biased.Status);
            Assert.Contains("coherent point-to-plane residual bias", biased.Message);

            // Zero-mean normal noise of the same magnitude cancels locally and must still succeed.
            var rng = new UniformRng(0xCAFEBABE12345678UL);
            var noisyPts = new Vector3d[basePts.Length];
            double sigma = 0.0022 * diag;
            for (int i = 0; i < basePts.Length; ++i)
                noisyPts[i] = basePts[i] + baseNrm[i] * (rng.NextGaussianApprox() * sigma);

            PointCloudRegistrationResult noisy = PointCloudRegistration.Register(noisyPts, basePts, baseNrm, baseNrm, opts);
            Assert.True(noisy.IsSuccess, $"{noisy.Status}: {noisy.Message}");
        }
    }
}
