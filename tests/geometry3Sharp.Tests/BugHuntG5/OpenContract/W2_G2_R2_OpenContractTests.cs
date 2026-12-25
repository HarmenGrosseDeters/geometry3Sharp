using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G2_R2_OpenContractTests
    {
        [Fact]
        public void SkeletalRicciBlend3d_AndNary_NonPositiveBlendPower_DoesNotReturnInf()
        {
            var sa = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 },
                FalloffDistance = 1.0
            };
            var sb = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = new Vector3d(10.0, 0.0, 0.0), Radius = 1.0 },
                FalloffDistance = 1.0
            };

            Vector3d pFar = new Vector3d(0.0, 100.0, 0.0);
            var ricciZero = new SkeletalRicciBlend3d { A = sa, B = sb, BlendPower = 0.0 };
            double v0 = ricciZero.Value(ref pFar);
            Assert.True(!double.IsInfinity(v0) && !double.IsNaN(v0));

            var naryZero = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { sa, sb },
                BlendPower = 0.0
            };
            double vn0 = naryZero.Value(ref pFar);
            Assert.True(!double.IsInfinity(vn0) && !double.IsNaN(vn0));

            var naryEmptyNeg = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d>(),
                BlendPower = -2.0
            };
            double vEmpty = naryEmptyNeg.Value(ref pFar);
            Assert.True(!double.IsInfinity(vEmpty) && !double.IsNaN(vEmpty));
        }

        [Fact]
        public void SkeletalRicciNaryBlend3d_NegativeInsideInputsPerXmlDoc_FailsSignAndFiniteContract()
        {
            var s0 = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var s1 = new ImplicitSphere3d { Origin = new Vector3d(5.0, 0.0, 0.0), Radius = 1.0 };
            Vector3d pCenter = Vector3d.Zero;

            var nary2 = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { s0, s1 },
                BlendPower = 2.0
            };
            Assert.True(nary2.Value(ref pCenter) < 0.0);

            var naryFrac = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { s0, s1 },
                BlendPower = 1.5
            };
            Assert.False(double.IsNaN(naryFrac.Value(ref pCenter)));
        }

        [Fact]
        public void ImplicitBox3d_DefaultConstructed_DistantPointIsStrictlyPositive()
        {
            var obox = new ImplicitBox3d();
            Vector3d pFar = new Vector3d(10.0, 20.0, 30.0);
            Assert.True(obox.Value(ref pFar) > 0.0);
        }
    }
}
