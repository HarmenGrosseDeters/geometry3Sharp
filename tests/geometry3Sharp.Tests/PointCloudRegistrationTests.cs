#nullable enable
using System;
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
                // SplitMix64 (Steele, Lea & Flood 2014) for identical sequences on net10.0 and net48.
                ulong z = unchecked(state += 0x9E3779B97F4A7C15UL);
                z = unchecked((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL);
                z = unchecked((z ^ (z >> 27)) * 0x94D049BB133111EBUL);
                z ^= z >> 31;
                return (z >> 11) * (1.0 / (1UL << 53));
            }

            public double NextGaussianApprox()
            {
                // Irwin-Hall (sum of 12 uniforms - 6): standard deviation 1.0, zero libm calls.
                double sum = 0.0;
                for (int i = 0; i < 12; ++i)
                    sum += NextDouble();
                return sum - 6.0;
            }
        }

        static (Vector3d[] Points, Vector3d[] Normals) BuildLBracket(double step = 0.09)
        {
            var boxes = new[] {
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(1.0, 0.35, 0.55)),
                new AxisAlignedBox3d(new Vector3d(0.0, 0.0, 0.0), new Vector3d(0.32, 0.88, 0.55))
            };
            return SampleBoxUnion(boxes, step);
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
                        p.z >= bx.Min.z - eps && p.z <= bx.Max.z + eps) {
                        // Skip points strictly inside another box or lying inside a shared interior face.
                        return true;
                    }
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
                        if (InsideAnyOther(self, p))
                            continue;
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
            for (int i = 0; i < pts.Length; ++i)
                box.Contain(pts[i]);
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

        // ---- Accuracy & Robustness Tests ----

        [Fact]
        public void FullOverlap_LargeRotation_RecoversExactTransform_WithAndWithoutNormals()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.10);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.3, 0.7, 0.5).Normalized, 137.0);
            var tTrue = new Vector3d(2.4, -1.7, 3.1);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, rTrue, tTrue);
            double diag = Diagonal(srcPts);

            // With supplied normals.
            PointCloudRegistrationResult withNormals = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm);
            Assert.True(withNormals.IsSuccess, $"{withNormals.Status}: {withNormals.Message}");
            AssertProperRotation(withNormals.Rotation);
            Assert.True(withNormals.Translation.IsFinite);
            Assert.True(MathUtil.IsFinite(withNormals.Rmse) && withNormals.Rmse < 1e-4 * diag, $"RMSE={withNormals.Rmse}, diag={diag}");
            Assert.True(RotationErrorDeg(rTrue, withNormals.Rotation) < 0.05, $"rotErr={RotationErrorDeg(rTrue, withNormals.Rotation)}");
            Assert.True((withNormals.Translation - tTrue).Length < 1e-4 * diag, $"transErr={(withNormals.Translation - tTrue).Length}");
            Assert.True(withNormals.InlierRatio > 0.98, $"inlierRatio={withNormals.InlierRatio}");
            Assert.True((withNormals.Transform(srcPts[0]) - dstPts[0]).Length < 1e-4 * diag);

            // Without supplied normals (exercises PCA + MST orientation + FPFH + FGR + symmetric ICP).
            PointCloudRegistrationResult noNormals = PointCloudRegistration.Register(srcPts, dstPts);
            Assert.True(noNormals.IsSuccess, $"{noNormals.Status}: {noNormals.Message}");
            AssertProperRotation(noNormals.Rotation);
            Assert.True(MathUtil.IsFinite(noNormals.Rmse) && noNormals.Rmse < 1e-4 * diag, $"RMSE={noNormals.Rmse}, diag={diag}");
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
                Mode = PointCloudRegistrationMode.GlobalOnly
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, options);
            Assert.True(res.IsSuccess, $"{res.Status}: {res.Message}");
            AssertProperRotation(res.CoarseRotation);
            Assert.Equal(res.CoarseRotation, res.Rotation);
            Assert.Equal(res.CoarseTranslation, res.Translation);
            Assert.True(res.CorrespondenceCount >= 6, $"corrs={res.CorrespondenceCount}");
            Assert.True(res.TupleCount > 0, $"tuples={res.TupleCount}");
            Assert.True(RotationErrorDeg(rTrue, res.CoarseRotation) < 5.0, $"coarseRotErr={RotationErrorDeg(rTrue, res.CoarseRotation)}");
            Assert.True((res.CoarseTranslation - tTrue).Length < 0.10 * diag, $"coarseTransErr={(res.CoarseTranslation - tTrue).Length}");
        }

        [Fact]
        public void PartialOverlap_WithNoiseAndOutliers_RecoversTransform()
        {
            var (basePts, baseNrm) = BuildSteppedBlock(0.10);
            double diag = Diagonal(basePts);
            var rng = new UniformRng(0x123456789ABCDEF0UL);

            // Keep ~65% mutual overlap along X (distinct clipped ends in source and target).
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

            // Inject ~18% gross outliers around the bounding box of both clouds.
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
            double rotErr = RotationErrorDeg(rTrue, res.Rotation);
            double transErr = (res.Translation - tTrue).Length;
            Assert.True(rotErr < 2.0, $"rotErr={rotErr}");
            Assert.True(transErr < 0.03 * diag, $"transErr={transErr}, diag={diag}");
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

            // Place 20% biased outliers within MaxCorrespondenceDistance along +Z so L2 pulls off-axis.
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

            PointCloudRegistrationResult RunLoss(RegistrationRobustLoss loss)
            {
                var opt = new PointCloudRegistrationOptions {
                    Mode = PointCloudRegistrationMode.FineOnly,
                    Loss = loss,
                    MaxCorrespondenceDistance = 0.30 * diag,
                    MaxNormalAngleDeg = 85.0,
                    FineMaxIterations = 60,
                    LossScale = loss == RegistrationRobustLoss.None ? 0.0 : 0.04 * diag
                };
                return PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, opt);
            }

            PointCloudRegistrationResult resNone = RunLoss(RegistrationRobustLoss.None);
            PointCloudRegistrationResult resHuber = RunLoss(RegistrationRobustLoss.Huber);
            PointCloudRegistrationResult resTukey = RunLoss(RegistrationRobustLoss.Tukey);

            Assert.True(resHuber.IsSuccess, $"{resHuber.Status}: {resHuber.Message}");
            Assert.True(resTukey.IsSuccess, $"{resTukey.Status}: {resTukey.Message}");

            double errNone = (resNone.Translation - tTrue).Length;
            double errHuber = (resHuber.Translation - tTrue).Length;
            double errTukey = (resTukey.Translation - tTrue).Length;
            Assert.True(errHuber < errNone, $"Huber err {errHuber} should beat None err {errNone}");
            Assert.True(errTukey < errNone, $"Tukey err {errTukey} should beat None err {errNone}");
            Assert.True(errTukey < 0.01 * diag, $"Tukey transErr={errTukey}, diag={diag}");
            Assert.True(RotationErrorDeg(rTrue, resTukey.Rotation) < 0.5, $"Tukey rotErr={RotationErrorDeg(rTrue, resTukey.Rotation)}");
        }

        // ---- Invariance, Extreme Scale, Reuse, Determinism, Immutability ----

        [Fact]
        public void SimilarityAll_Invariance_ExactPowerOfTwoAndUtm()
        {
            var (srcBase, srcNrmBase) = BuildLBracket(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.4, -0.5, 0.76).Normalized, 120.0);
            var tTrue = new Vector3d(1.5, -0.75, 0.5);
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, rTrue, tTrue);
            double diag = Diagonal(srcBase);

            PointCloudRegistrationResult baseRes = PointCloudRegistration.Register(srcBase, dstBase, srcNrmBase, dstNrmBase);
            Assert.True(baseRes.IsSuccess, $"{baseRes.Status}: {baseRes.Message}");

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

                PointCloudRegistrationResult res = PointCloudRegistration.Register(srcS, dstS, srcNS, dstNS);
                Assert.True(res.IsSuccess, $"{sim.Name}: {res.Status} - {res.Message}");
                AssertProperRotation(res.Rotation);

                if (sim.IsExact) {
                    AssertBitEqualMatrix(baseRes.Rotation, res.Rotation);
                    AssertBitEqualVector(baseRes.Translation * sim.Scale, res.Translation);
                    Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Rmse * sim.Scale), BitConverter.DoubleToInt64Bits(res.Rmse));
                    Assert.Equal(baseRes.InlierCount, res.InlierCount);
                    Assert.Equal(baseRes.Iterations, res.Iterations);
                    Assert.Equal(baseRes.TupleCount, res.TupleCount);
                } else {
                    Matrix3d rBack = sim.Rotation.Transpose() * res.Rotation * sim.Rotation;
                    Vector3d tBack = sim.Rotation.Transpose() * ((res.Rotation * sim.Translation + res.Translation - sim.Translation) / sim.Scale);
                    double rotErr = RotationErrorDeg(rTrue, rBack);
                    double transErr = (tBack - tTrue).Length;
                    double tol = Math.Max(1e-4, 64.0 * sim.Resolution(diag) / diag);
                    Assert.True(rotErr < 0.05, $"{sim.Name}: rotErr={rotErr}");
                    Assert.True(transErr < tol * diag, $"{sim.Name}: transErr={transErr}, tol*diag={tol * diag}");
                }
            }
        }

        [Fact]
        public void ExtremeScales_Pow2Minus20AndPlus20_AndUtm1e6()
        {
            var (srcBase, srcNrmBase) = BuildLBracket(0.11);
            Matrix3d rTrue = Matrix3d.AxisAngleD(new Vector3d(0.1, 0.8, 0.59).Normalized, 97.0);
            var tTrue = new Vector3d(2.0, -1.25, 0.75);
            var (dstBase, dstNrmBase) = TransformCloud(srcBase, srcNrmBase, rTrue, tTrue);
            double diag = Diagonal(srcBase);

            PointCloudRegistrationResult baseRes = PointCloudRegistration.Register(srcBase, dstBase, srcNrmBase, dstNrmBase);
            Assert.True(baseRes.IsSuccess);

            double[] scales = { 1.0 / (1 << 20), (double)(1 << 20) };
            foreach (double s in scales) {
                var srcS = new Vector3d[srcBase.Length];
                var dstS = new Vector3d[dstBase.Length];
                for (int i = 0; i < srcBase.Length; ++i) {
                    srcS[i] = srcBase[i] * s;
                    dstS[i] = dstBase[i] * s;
                }
                PointCloudRegistrationResult res = PointCloudRegistration.Register(srcS, dstS, srcNrmBase, dstNrmBase);
                Assert.True(res.IsSuccess, $"scale={s}: {res.Status} - {res.Message}");
                AssertBitEqualMatrix(baseRes.Rotation, res.Rotation);
                AssertBitEqualVector(baseRes.Translation * s, res.Translation);
                Assert.Equal(BitConverter.DoubleToInt64Bits(baseRes.Rmse * s), BitConverter.DoubleToInt64Bits(res.Rmse));
            }

            // Large UTM offset (~1e6).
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
            PointCloudRegistrationResult resA = reused.Compute(ptsA, dstA, nrmA, dstNrmA);
            Assert.True(resA.IsSuccess);

            // Interleave a failing call to verify state resets cleanly.
            PointCloudRegistrationResult resFail = reused.Compute(new Vector3d[2], dstB);
            Assert.Equal(PointCloudRegistrationStatus.TooFewPoints, resFail.Status);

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
            // Scale caller normals to verify normalization does not mutate caller storage.
            for (int i = 0; i < srcNrm.Length; ++i) srcNrm[i] *= 3.0;
            for (int i = 0; i < dstNrm.Length; ++i) dstNrm[i] *= 0.25;

            var srcPtsSnap = (Vector3d[])srcPts.Clone();
            var dstPtsSnap = (Vector3d[])dstPts.Clone();
            var srcNrmSnap = (Vector3d[])srcNrm.Clone();
            var dstNrmSnap = (Vector3d[])dstNrm.Clone();

            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm);
            Assert.True(res.IsSuccess);

            for (int i = 0; i < srcPts.Length; ++i) {
                AssertBitEqualVector(srcPtsSnap[i], srcPts[i]);
                AssertBitEqualVector(srcNrmSnap[i], srcNrm[i]);
            }
            for (int i = 0; i < dstPts.Length; ++i) {
                AssertBitEqualVector(dstPtsSnap[i], dstPts[i]);
                AssertBitEqualVector(dstNrmSnap[i], dstNrm[i]);
            }
        }

        // ---- Status, Budget, Cancellation, and Error-Path Tests ----

        [Fact]
        public void Cancellation_PreCancelled_ReturnsCancelled_AndInstanceStaysUsable()
        {
            var (srcPts, srcNrm) = BuildLBracket(0.12);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisZ, 90.0), new Vector3d(1, 0, 0));

            using var cts = new CancellationTokenSource();
            cts.Cancel();
            var reg = new PointCloudRegistration();
            PointCloudRegistrationResult cancelled = reg.Compute(srcPts, dstPts, srcNrm, dstNrm, cts.Token);
            Assert.Equal(PointCloudRegistrationStatus.Cancelled, cancelled.Status);
            Assert.False(cancelled.IsSuccess);
            Assert.True(double.IsNaN(cancelled.Rmse));

            // Reusing after cancellation must succeed cleanly.
            PointCloudRegistrationResult ok = reg.Compute(srcPts, dstPts, srcNrm, dstNrm, CancellationToken.None);
            Assert.True(ok.IsSuccess);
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
        public void TupleEvaluationBudget_IsStrictlyEnforced()
        {
            var (srcPts, srcNrm) = BuildCompositeMultiBox(0.11);
            var (dstPts, dstNrm) = TransformCloud(srcPts, srcNrm, Matrix3d.AxisAngleD(Vector3d.AxisX, 110.0), new Vector3d(1.0, 2.0, -1.0));

            var opt = new PointCloudRegistrationOptions {
                Mode = PointCloudRegistrationMode.GlobalOnly,
                MaxTupleEvaluations = 25
            };
            PointCloudRegistrationResult res = PointCloudRegistration.Register(srcPts, dstPts, srcNrm, dstNrm, opt);
            Assert.True(res.TupleEvaluations <= 25, $"tupleEvals={res.TupleEvaluations} exceeded budget 25");
        }

        [Fact]
        public void InvalidInputs_AndDegenerateCases_ReturnExpectedStatuses()
        {
            var (validPts, validNrm) = BuildLBracket(0.16);

            // Null checks & mismatched normal lengths.
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(null!, validPts).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, null!).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, new Vector3d[1], null).Status);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, null, new Vector3d[1]).Status);

            var badOptions = new PointCloudRegistrationOptions[] {
                new PointCloudRegistrationOptions { VoxelSize = -0.1 },
                new PointCloudRegistrationOptions { VoxelSize = double.NaN },
                new PointCloudRegistrationOptions { FeatureRadius = -1.0 },
                new PointCloudRegistrationOptions { NormalRadius = double.PositiveInfinity },
                new PointCloudRegistrationOptions { NormalNeighbors = 2 },
                new PointCloudRegistrationOptions { MaxCorrespondenceDistance = -0.5 },
                new PointCloudRegistrationOptions { MaxNormalAngleDeg = 181.0 },
                new PointCloudRegistrationOptions { TupleScale = 0.0 },
                new PointCloudRegistrationOptions { TupleScale = 1.1 },
                new PointCloudRegistrationOptions { GlobalMaxIterations = 0 },
                new PointCloudRegistrationOptions { FineMaxIterations = 0 },
                new PointCloudRegistrationOptions { LossScale = -0.1 },
                new PointCloudRegistrationOptions { MinCorrespondences = 2 },
                new PointCloudRegistrationOptions { MaxGlobalPoints = 5 },
                new PointCloudRegistrationOptions { MaxTupleEvaluations = -1 },
                new PointCloudRegistrationOptions { Mode = (PointCloudRegistrationMode)99 },
                new PointCloudRegistrationOptions { Loss = (RegistrationRobustLoss)99 },
                new PointCloudRegistrationOptions { InitialTranslation = new Vector3d(double.NaN, 0, 0) },
                new PointCloudRegistrationOptions { InitialRotation = new Matrix3d(2, 0, 0, 0, 2, 0, 0, 0, 2) },
                new PointCloudRegistrationOptions { InitialRotation = new Matrix3d(-1, 0, 0, 0, 1, 0, 0, 0, 1) }
            };
            foreach (PointCloudRegistrationOptions opt in badOptions) {
                Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, validNrm, validNrm, opt).Status);
            }

            // Non-finite point and normal, zero-length normal.
            var nanPts = (Vector3d[])validPts.Clone();
            nanPts[0] = new Vector3d(double.NaN, 0, 0);
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(nanPts, validPts).Status);

            var zeroNrm = (Vector3d[])validNrm.Clone();
            zeroNrm[0] = Vector3d.Zero;
            Assert.Equal(PointCloudRegistrationStatus.InvalidInput, PointCloudRegistration.Register(validPts, validPts, zeroNrm, validNrm).Status);

            // Too few points.
            var twoPts = new[] { Vector3d.Zero, Vector3d.AxisX };
            Assert.Equal(PointCloudRegistrationStatus.TooFewPoints, PointCloudRegistration.Register(twoPts, validPts).Status);

            // Coincident points (zero extent).
            var coincident = new Vector3d[12];
            for (int i = 0; i < coincident.Length; ++i) coincident[i] = new Vector3d(1, 2, 3);
            Assert.Equal(PointCloudRegistrationStatus.DegenerateInput, PointCloudRegistration.Register(coincident, validPts).Status);

            // Collinear points (degenerate covariance normals).
            var collinear = new Vector3d[12];
            for (int i = 0; i < collinear.Length; ++i) collinear[i] = new Vector3d(i * 0.1, 0.0, 0.0);
            Assert.Equal(PointCloudRegistrationStatus.DegenerateInput, PointCloudRegistration.Register(collinear, collinear).Status);
        }
    }
}
