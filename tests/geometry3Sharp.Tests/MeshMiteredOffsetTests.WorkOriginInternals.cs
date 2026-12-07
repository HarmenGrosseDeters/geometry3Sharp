// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Internal unit tests for MeshMiteredOffset.ExactOriginAxis (#2214), isolated from public-API
    /// regression tests so tools/new_tests_on_base.py can run MeshMiteredOffsetTests.WorkOrigin.cs
    /// directly against origin/master.
    /// </summary>
    public class MeshMiteredOffsetTests_WorkOriginInternals
    {
        static double TwoDiffError(double a, double b)
        {
            double s = a - b;
            double bb = s - a;
            return (a - (s - bb)) + (-b - bb);
        }

        [Fact]
        public void ExactOriginAxis_UtmPositiveAndNegative_ReturnsExactMidpoint()
        {
            // Positive UTM range (Sterbenz holds: 0.5 * max <= min)
            var posVerts = new[] {
                new Vector3d(632116.84549150, 5712043.03532103, 113.75),
                new Vector3d(632117.12345678, 5712043.41234567, 114.25),
                new Vector3d(632117.72592894, 5712043.96323340, 115.75),
            };
            double ox = MeshMiteredOffset.ExactOriginAxis(posVerts, 0, 632116.84549150, 632117.72592894);
            double oy = MeshMiteredOffset.ExactOriginAxis(posVerts, 1, 5712043.03532103, 5712043.96323340);
            double oz = MeshMiteredOffset.ExactOriginAxis(posVerts, 2, 113.75, 115.75);

            Assert.Equal(0.5 * 632116.84549150 + 0.5 * 632117.72592894, ox);
            Assert.Equal(0.5 * 5712043.03532103 + 0.5 * 5712043.96323340, oy);
            Assert.Equal(114.75, oz);
            foreach (Vector3d v in posVerts) {
                Assert.Equal(0.0, TwoDiffError(v.x, ox));
                Assert.Equal(0.0, TwoDiffError(v.y, oy));
                Assert.Equal(0.0, TwoDiffError(v.z, oz));
            }

            // Negative UTM range
            var negVerts = new[] {
                new Vector3d(-632117.72592894, -5712043.96323340, -115.75),
                new Vector3d(-632116.84549150, -5712043.03532103, -113.75),
            };
            double nox = MeshMiteredOffset.ExactOriginAxis(negVerts, 0, -632117.72592894, -632116.84549150);
            Assert.Equal(0.5 * (-632117.72592894) + 0.5 * (-632116.84549150), nox);
            foreach (Vector3d v in negVerts)
                Assert.Equal(0.0, TwoDiffError(v.x, nox));
        }

        [Fact]
        public void ExactOriginAxis_ExactDyadicNearOrigin_KeepsCenteredMidpoint()
        {
            var boxVerts = new[] { new Vector3d(0, 0, -2), new Vector3d(1, 10, 14) };
            Assert.Equal(0.5, MeshMiteredOffset.ExactOriginAxis(boxVerts, 0, 0.0, 1.0));
            Assert.Equal(5.0, MeshMiteredOffset.ExactOriginAxis(boxVerts, 1, 0.0, 10.0));
            Assert.Equal(6.0, MeshMiteredOffset.ExactOriginAxis(boxVerts, 2, -2.0, 14.0));
        }

        [Fact]
        public void ExactOriginAxis_AsymmetricNonExactNearOrigin_ReturnsZero()
        {
            // Asymmetric range [-0.3, 0.7] with midpoint 0.2 and a vertex near 0 where v - 0.2 rounds (all three axes).
            var vertsX = new[] {
                new Vector3d(-0.3, 0, 0),
                new Vector3d(-1e-17, 0, 0),
                new Vector3d(0.7, 0, 0),
            };
            Assert.NotEqual(0.0, TwoDiffError(-1e-17, 0.2));
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(vertsX, 0, -0.3, 0.7));

            var vertsY = new[] {
                new Vector3d(0, -0.3, 0),
                new Vector3d(0, -1e-17, 0),
                new Vector3d(0, 0.7, 0),
            };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(vertsY, 1, -0.3, 0.7));

            var vertsZ = new[] {
                new Vector3d(0, 0, -0.3),
                new Vector3d(0, 0, -1e-17),
                new Vector3d(0, 0, 0.7),
            };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(vertsZ, 2, -0.3, 0.7));

            // Symmetric range [-1, 1] has midpoint 0 -> returns 0.
            var symVerts = new[] { new Vector3d(-1.0, 0, 0), new Vector3d(1.0, 0, 0) };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(symVerts, 0, -1.0, 1.0));
        }

        [Fact]
        public void ExactOriginAxis_SubnormalFloorOverflowAndPow2ScaleEquivariance()
        {
            // Subnormal midpoint (< 2^-1020) returns 0.0.
            double tiny = ExactPoint3.ScaleB(1.0, -1025);
            var tinyVerts = new[] { new Vector3d(tiny, 0, 0), new Vector3d(2.0 * tiny, 0, 0) };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(tinyVerts, 0, tiny, 2.0 * tiny));

            // Non-finite midpoint (including empty vertex list) and genuinely overflowing TwoDiff subtraction return 0.0.
            var hugeVerts = new[] { new Vector3d(-1.5e308, 0, 0), new Vector3d(1.0e308, 0, 0) };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(hugeVerts, 0, 0.0, 1.0e308));
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(Array.Empty<Vector3d>(), 0, double.NaN, 1.0));
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(Array.Empty<Vector3d>(), 0, 0.0, double.PositiveInfinity));

            // 2^k scale equivariance on both exact-midpoint (UTM) and zero-origin (asymmetric) inputs.
            var utm = new[] { new Vector3d(632116.845, 0, 0), new Vector3d(632117.725, 0, 0) };
            double baseUtm = MeshMiteredOffset.ExactOriginAxis(utm, 0, 632116.845, 632117.725);
            Assert.NotEqual(0.0, baseUtm);

            var asym = new[] { new Vector3d(-0.3, 0, 0), new Vector3d(-1e-17, 0, 0), new Vector3d(0.7, 0, 0) };
            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(asym, 0, -0.3, 0.7));

            foreach (int k in new[] { -50, -10, 10, 50 }) {
                var sUtm = new[] {
                    new Vector3d(ExactPoint3.ScaleB(utm[0].x, k), 0, 0),
                    new Vector3d(ExactPoint3.ScaleB(utm[1].x, k), 0, 0),
                };
                Assert.Equal(ExactPoint3.ScaleB(baseUtm, k),
                    MeshMiteredOffset.ExactOriginAxis(sUtm, 0, sUtm[0].x, sUtm[1].x));

                var sAsym = new[] {
                    new Vector3d(ExactPoint3.ScaleB(asym[0].x, k), 0, 0),
                    new Vector3d(ExactPoint3.ScaleB(asym[1].x, k), 0, 0),
                    new Vector3d(ExactPoint3.ScaleB(asym[2].x, k), 0, 0),
                };
                Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(sAsym, 0, sAsym[0].x, sAsym[2].x));
            }
        }

        [Fact]
        public void ExactOriginAxis_TwoDiffSecondTermOnly_ReturnsZero()
        {
            // Construct [min, max] = [-1.0, 1.0 + 2^-52] so mid = 2^-53. For every vertex a in this range,
            // s = a - mid loses the low bit of mid while keeping a recoverable: t1 = a - (s - bb) == 0.0,
            // and only the second TwoDiff term t2 = -mid - bb is nonzero (kills mutants that drop -mid - bb).
            double mn = -1.0;
            double mx = 1.0 + ExactPoint3.ScaleB(1.0, -52);
            double mid = 0.5 * mn + 0.5 * mx;
            Assert.Equal(ExactPoint3.ScaleB(1.0, -53), mid);

            var verts = new[] { new Vector3d(mn, 0, 0), new Vector3d(mx, 0, 0) };
            foreach (Vector3d v in verts) {
                double a = v.x;
                double s = a - mid;
                double bb = s - a;
                double t1 = a - (s - bb);
                double t2 = -mid - bb;
                Assert.Equal(0.0, t1);
                Assert.NotEqual(0.0, t2);
            }

            Assert.Equal(0.0, MeshMiteredOffset.ExactOriginAxis(verts, 0, mn, mx));
        }
    }
}
