using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.OpenContract
{
    public class W2_G2_R1_OpenContractTests
    {
        [Fact]
        public void SkeletalRicciBlend_ZeroBlendPower_DoesNotReturnInfinityOnZeroInputs()
        {
            var s1 = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 },
                FalloffDistance = 1.0
            };
            var s2 = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = new Vector3d(2.0, 0.0, 0.0), Radius = 1.0 },
                FalloffDistance = 1.0
            };

            var ricci = new SkeletalRicciBlend3d { A = s1, B = s2, BlendPower = 0.0 };
            var nary = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { s1, s2 },
                BlendPower = 0.0
            };

            Vector3d farPt = new Vector3d(100.0, 0.0, 0.0);
            double vRicci = ricci.Value(ref farPt);
            double vNary = nary.Value(ref farPt);
            Assert.True(MathUtil.IsFinite(vRicci), "Expected finite value, got " + vRicci);
            Assert.True(MathUtil.IsFinite(vNary), "Expected finite value, got " + vNary);
        }

        [Fact]
        public void SkeletalRicciNaryBlend_NegativeSignedDistanceInputs_MatchesDocumentedBooleanUnionOrFinite()
        {
            var s1 = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var s2 = new ImplicitSphere3d { Origin = new Vector3d(0.5, 0.0, 0.0), Radius = 1.0 };
            Vector3d inside = Vector3d.Zero;

            var nary15 = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { s1, s2 },
                BlendPower = 1.5
            };
            double v15 = nary15.Value(ref inside);
            Assert.False(double.IsNaN(v15), "Expected non-NaN value for BlendPower=1.5, got NaN");

            var nary20 = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { s1, s2 },
                BlendPower = 2.0
            };
            double v20 = nary20.Value(ref inside);
            Assert.True(v20 < 0.0, "Expected negative value inside union, got " + v20);
        }

        [Fact]
        public void ImplicitBox3d_DefaultConstructed_DoesNotReturnZeroEverywhere()
        {
            var box = new ImplicitBox3d();
            Vector3d farPt = new Vector3d(10.0, 20.0, 30.0);
            double v = box.Value(ref farPt);
            Assert.True(v > 0.0, "Expected positive distance far from origin, got " + v);
        }
    }
}
