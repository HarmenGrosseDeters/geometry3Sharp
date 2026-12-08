using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R51 (InPlaceIterativeCurveSmooth Alpha NaN).
    /// </summary>
    public class InPlaceIterativeCurveSmoothTests
    {
        static DCurve3 MakeOpenCurve(Func<Vector3d, Vector3d> map)
        {
            Vector3d[] pts = {
                new Vector3d(0, 0, 0),
                new Vector3d(1, 0, 0),
                new Vector3d(2, 1, 0),
                new Vector3d(3, 0, 0)
            };
            return new DCurve3(pts.Select(map).ToList(), false);
        }

        [Fact]
        public void AlphaNaN_ThrowsArgumentExceptionInConstructorAndSetterWithoutCorruptingCurve()
        {
            DCurve3 curve = MakeOpenCurve(p => p);
            Vector3d[] before = curve.Vertices.ToArray();

            Assert.Throws<ArgumentException>(() => new InPlaceIterativeCurveSmooth(curve, float.NaN));
            Assert.Equal(before, curve.Vertices.ToArray());

            var smoother = new InPlaceIterativeCurveSmooth(curve, 0.25f);
            Assert.Throws<ArgumentException>(() => smoother.Alpha = float.NaN);
            Assert.Equal(0.25f, smoother.Alpha);
            smoother.UpdateDeformation(1);
            Assert.All(curve.Vertices, v => Assert.True(v.IsFinite));
        }

        [Fact]
        public void NonNaNAlpha_ClampsToZeroOneAndSmoothsAsBefore()
        {
            DCurve3 c1 = MakeOpenCurve(p => p);
            var sPosInf = new InPlaceIterativeCurveSmooth(c1, float.PositiveInfinity);
            Assert.Equal(1.0f, sPosInf.Alpha);
            sPosInf.UpdateDeformation(1);
            Assert.All(c1.Vertices, v => Assert.True(v.IsFinite));

            DCurve3 c2 = MakeOpenCurve(p => p);
            Vector3d[] before = c2.Vertices.ToArray();
            var sNegInf = new InPlaceIterativeCurveSmooth(c2, float.NegativeInfinity);
            Assert.Equal(0.0f, sNegInf.Alpha);
            sNegInf.UpdateDeformation(1);
            Assert.Equal(before, c2.Vertices.ToArray());
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_OpenCurveSmooth_FiniteAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DCurve3 refCurve = MakeOpenCurve(p => p);
            new InPlaceIterativeCurveSmooth(refCurve, 0.25f).UpdateDeformation(3);

            DCurve3 moved = MakeOpenCurve(s.Apply);
            new InPlaceIterativeCurveSmooth(moved, 0.25f).UpdateDeformation(3);
            Assert.All(moved.Vertices, v => Assert.True(v.IsFinite));

            if (s.IsExact) {
                for (int i = 0; i < refCurve.VertexCount; ++i)
                    Assert.Equal(s.Apply(refCurve[i]), moved[i]);
            } else {
                double tol = 1e-8 * s.Scale + 32 * s.Scale * s.Resolution(3);
                for (int i = 0; i < refCurve.VertexCount; ++i)
                    Assert.True(moved[i].Distance(s.Apply(refCurve[i])) <= tol, $"{name} v{i}");
            }
        }
    }
}
