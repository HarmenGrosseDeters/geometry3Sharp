using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G2_R2_ConfirmedTests
    {
        [Fact]
        public void ImplicitHalfSpace3d_IntersectWithSphere_BoundsContainsHemisphere()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var hsOrigin = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisZ };
            var hsShifted = new ImplicitHalfSpace3d { Origin = new Vector3d(10.0, 0.0, 0.0), Normal = Vector3d.AxisZ };

            var inter1 = new ImplicitIntersection3d { A = sphere, B = hsOrigin };
            var inter2 = new ImplicitIntersection3d { A = sphere, B = hsShifted };

            Vector3d pt = new Vector3d(0.5, 0.0, -0.5);
            Assert.True(inter1.Value(ref pt) < 0.0);
            Assert.True(inter2.Value(ref pt) < 0.0);

            Assert.True(inter1.Bounds().Contains(pt));
            Assert.True(inter2.Bounds().Contains(pt));
        }

        [Fact]
        public void ImplicitHalfSpace3d_LargeOrigin_BoundsContainsPlanePointsInSphere()
        {
            Vector3d center = new Vector3d(100.0, 0.0, 0.0);
            var sphere = new ImplicitSphere3d { Origin = center, Radius = 5.0 };
            var hs = new ImplicitHalfSpace3d { Origin = center, Normal = Vector3d.AxisZ };
            var inter = new ImplicitIntersection3d { A = sphere, B = hs };

            Vector3d pt = new Vector3d(100.0, 0.0, -2.0);
            Assert.True(inter.Value(ref pt) < 0.0);
            Assert.True(inter.Bounds().Contains(pt));
        }

        [Fact]
        public void ImplicitHalfSpace3d_SampledIntersection_ContainsInteriorPoints()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 2.0 };
            var hs = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisZ };
            var inter = new ImplicitIntersection3d { A = sphere, B = hs };

            var sampler = new ImplicitFieldSampler3d(new AxisAlignedBox3d(Vector3d.Zero, 3.0), 0.5);
            sampler.Sample(inter);

            Vector3i idx = sampler.Indexer.ToGrid(new Vector3d(0.0, 0.0, -1.0));
            Assert.True(sampler.Grid[idx.x, idx.y, idx.z] < 0.0f);
        }

        [Fact]
        public void ImplicitSmoothIntersection3d_Bounds_MatchesBoxIntersection()
        {
            var a = new ImplicitSphere3d { Origin = new Vector3d(-0.5, 0.0, 0.0), Radius = 1.0 };
            var b = new ImplicitSphere3d { Origin = new Vector3d(0.5, 0.0, 0.0), Radius = 1.0 };
            var overlap = new ImplicitSmoothIntersection3d { A = a, B = b };

            AxisAlignedBox3d expected = a.Bounds().Intersect(b.Bounds());
            AxisAlignedBox3d actual = overlap.Bounds();
            Assert.Equal(expected.Min.x, actual.Min.x, 12);
            Assert.Equal(expected.Max.x, actual.Max.x, 12);

            var far = new ImplicitSphere3d { Origin = new Vector3d(10.0, 0.0, 0.0), Radius = 1.0 };
            var disjoint = new ImplicitSmoothIntersection3d { A = a, B = far };
            Assert.Equal(0.0, disjoint.Bounds().Volume);
        }

        [Fact]
        public void ImplicitSmoothDifference3d_Bounds_ContainedInABounds()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var b = new ImplicitAxisAlignedBox3d {
                AABox = new AxisAlignedBox3d(new Vector3d(0.0, -100.0, -100.0), new Vector3d(100.0, 100.0, 100.0))
            };
            var diff = new ImplicitSmoothDifference3d { A = a, B = b };

            Assert.True(a.Bounds().Contains(diff.Bounds()));
        }

        [Fact]
        public void ImplicitBlend3d_Bounds_ContainsBlendedZeroIsosurface_DefaultParams()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.01 };
            var b = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.01 };
            var blend = new ImplicitBlend3d { A = a, B = b };

            Vector3d pt = new Vector3d(0.05, 0.0, 0.0);
            Assert.True(blend.Value(ref pt) < 0.0);
            Assert.True(blend.Bounds().Contains(pt));
        }

        [Fact]
        public void ImplicitBlend3d_Bounds_ContainsBlendedZeroIsosurface_CustomBlend()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var b = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var blend = new ImplicitBlend3d {
                A = a,
                B = b,
                WeightA = 1.0,
                WeightB = 1.0,
                Blend = 5.0
            };

            Vector3d pt = new Vector3d(2.0, 0.0, 0.0);
            Assert.True(blend.Value(ref pt) < 0.0);
            Assert.True(blend.Bounds().Contains(pt));

            var ptA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.0 };
            var ptB = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.0 };
            var ptBlend = new ImplicitBlend3d { A = ptA, B = ptB };
            Vector3d probe = new Vector3d(0.02, 0.0, 0.0);
            Assert.True(ptBlend.Value(ref probe) < 0.0);
            Assert.True(ptBlend.Bounds().Contains(probe));
        }

        [Fact]
        public void ImplicitBlend3d_Value_ContinuousAcrossSqrSum1e12_ZeroBlend()
        {
            var a = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX };
            var b = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisY };
            var blend = new ImplicitBlend3d { A = a, B = b, Blend = 0.0 };

            Vector3d p1 = new Vector3d(707000.0, 707000.0, 0.0);
            Vector3d p2 = new Vector3d(707200.0, 707200.0, 0.0);
            double v1 = blend.Value(ref p1);
            double v2 = blend.Value(ref p2);

            Assert.True(Math.Abs(v2 - v1) < 500.0);
        }

        [Fact]
        public void ImplicitBlend3d_Value_NoSignFlipAcrossSqrSum1e12()
        {
            var a = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX };
            var b = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisY };
            var blend = new ImplicitBlend3d {
                A = a,
                B = b,
                WeightA = 100000.0,
                WeightB = 100000.0,
                Blend = 100000.0
            };

            Vector3d p1 = new Vector3d(100.0, 999999.0, 0.0);
            Vector3d p2 = new Vector3d(100.0, 1000001.0, 0.0);
            double v1 = blend.Value(ref p1);
            double v2 = blend.Value(ref p2);

            Assert.True(v1 < 0.0 && v2 < 0.0);
            Assert.True(Math.Abs(v2 - v1) < 10.0);
        }

        [Fact]
        public void ImplicitBlend3d_Value_NanParamsPropagateAboveSqrSum1e12()
        {
            var a = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX };
            var b = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisY };
            var blend = new ImplicitBlend3d { A = a, B = b, Blend = double.NaN };

            Vector3d pt = new Vector3d(0.0, 2000000.0, 0.0);
            Assert.True(double.IsNaN(blend.Value(ref pt)));
        }

        [Fact]
        public void ImplicitBlend3d_ZeroBlend_MatchesExactRFunctionScale()
        {
            var a = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisX };
            var b = new ImplicitHalfSpace3d { Origin = Vector3d.Zero, Normal = Vector3d.AxisY };
            var blend = new ImplicitBlend3d { A = a, B = b, Blend = 0.0 };

            Vector3d pt = new Vector3d(1000.0, 1000.0, 0.0);
            double expected = (2.0 / 3.0) * 1000.0;
            Assert.True(Math.Abs(blend.Value(ref pt) - expected) < 1e-9);
        }

        [Fact]
        public void ImplicitSmoothUnion3d_AsymmetricDistances_PreservesSignAndMagnitude()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var b = new ImplicitSphere3d { Origin = new Vector3d(1e8, 0.0, 0.0), Radius = 1.0 };
            var su = new ImplicitSmoothUnion3d { A = a, B = b };

            Vector3d pIn = new Vector3d(1.0 - 1e-9, 0.0, 0.0);
            Vector3d pOut = new Vector3d(1.0 + 1e-9, 0.0, 0.0);
            double vIn = su.Value(ref pIn);
            double vOut = su.Value(ref pOut);

            Assert.True(vIn < 0.0 && Math.Abs(vIn - (-1e-9)) < 1e-12);
            Assert.True(vOut > 0.0 && Math.Abs(vOut - 1e-9) < 1e-12);
        }

        [Fact]
        public void ImplicitSmoothIntersection3d_AsymmetricDistances_PreservesSignAndMagnitude()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var b = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1e8 };
            var si = new ImplicitSmoothIntersection3d { A = a, B = b };

            Vector3d pIn = new Vector3d(1.0 - 1e-9, 0.0, 0.0);
            Vector3d pOut = new Vector3d(1.0 + 1e-9, 0.0, 0.0);
            double vIn = si.Value(ref pIn);
            double vOut = si.Value(ref pOut);

            Assert.True(vIn < 0.0 && Math.Abs(vIn - (-1e-9)) < 1e-12);
            Assert.True(vOut > 0.0 && Math.Abs(vOut - 1e-9) < 1e-12);
        }

        [Fact]
        public void ImplicitSmoothDifference3d_AsymmetricDistances_PreservesSignAndMagnitude()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1e8 };
            var b = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sd = new ImplicitSmoothDifference3d { A = a, B = b };

            Vector3d pHole = new Vector3d(1.0 - 1e-9, 0.0, 0.0);
            Vector3d pSolid = new Vector3d(1.0 + 1e-9, 0.0, 0.0);
            double vHole = sd.Value(ref pHole);
            double vSolid = sd.Value(ref pSolid);

            Assert.True(vHole > 0.0 && Math.Abs(vHole - 1e-9) < 1e-12);
            Assert.True(vSolid < 0.0 && Math.Abs(vSolid - (-1e-9)) < 1e-12);
        }

        [Fact]
        public void ImplicitBlend3d_AsymmetricDistances_PreservesMagnitude()
        {
            var a = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var b = new ImplicitSphere3d { Origin = new Vector3d(9e5, 0.0, 0.0), Radius = 1.0 };
            var blend = new ImplicitBlend3d { A = a, B = b, Blend = 0.0 };

            Vector3d pIn = new Vector3d(1.0 - 1e-9, 0.0, 0.0);
            double vIn = blend.Value(ref pIn);

            Assert.True(vIn < 0.0 && Math.Abs(vIn - (-1e-9)) < 1e-12);
        }

        [Fact]
        public void ImplicitSmoothBooleans_WithEmptyAABoxChild_DoesNotReturnNaN()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var emptyBox = new ImplicitAxisAlignedBox3d { AABox = AxisAlignedBox3d.Empty };

            var su = new ImplicitSmoothUnion3d { A = sphere, B = emptyBox };
            var sd = new ImplicitSmoothDifference3d { A = sphere, B = emptyBox };
            var si = new ImplicitSmoothIntersection3d { A = sphere, B = emptyBox };

            Vector3d pIn = new Vector3d(0.5, 0.0, 0.0);
            Vector3d pOut = new Vector3d(2.0, 0.0, 0.0);

            Assert.True(Math.Abs(su.Value(ref pIn) - (-0.5)) < 1e-12);
            Assert.True(Math.Abs(su.Value(ref pOut) - 1.0) < 1e-12);
            Assert.True(Math.Abs(sd.Value(ref pIn) - (-0.5)) < 1e-12);
            Assert.True(Math.Abs(sd.Value(ref pOut) - 1.0) < 1e-12);
            Assert.True(!double.IsNaN(si.Value(ref pOut)) && si.Value(ref pOut) > 0.0);
        }

        [Fact]
        public void SkeletalRicciBlend3d_HighBlendPower_DoesNotUnderflowOrOverflow()
        {
            var sa = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 },
                FalloffDistance = 1.0
            };
            var sb = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = new Vector3d(10.0, 0.0, 0.0), Radius = 1.0 },
                FalloffDistance = 1.0
            };

            var ricciUnder = new SkeletalRicciBlend3d { A = sa, B = sb, BlendPower = 1000.0 };
            Vector3d pSurf = new Vector3d(1.0, 0.0, 0.0);
            Assert.True(Math.Abs(ricciUnder.Value(ref pSurf) - DistanceFieldToSkeletalField.ZeroIsocontour) < 1e-12);

            var doubled = new SkeletalBlend3d { A = sa, B = sa };
            var ricciOver = new SkeletalRicciBlend3d { A = doubled, B = sb, BlendPower = 1024.0 };
            Vector3d pOrigin = Vector3d.Zero;
            Assert.True(Math.Abs(ricciOver.Value(ref pOrigin) - 2.0) < 1e-12);
        }

        [Fact]
        public void SkeletalRicciNaryBlend3d_HighBlendPower_DoesNotUnderflowOrOverflow()
        {
            var sa = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 },
                FalloffDistance = 1.0
            };
            var sb = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = new Vector3d(10.0, 0.0, 0.0), Radius = 1.0 },
                FalloffDistance = 1.0
            };

            var naryUnder = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { sa, sb },
                BlendPower = 1000.0
            };
            Vector3d pSurf = new Vector3d(1.0, 0.0, 0.0);
            Assert.True(Math.Abs(naryUnder.Value(ref pSurf) - DistanceFieldToSkeletalField.ZeroIsocontour) < 1e-12);

            var doubled = new SkeletalBlend3d { A = sa, B = sa };
            var naryOver = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { doubled, sb },
                BlendPower = 1024.0
            };
            Vector3d pOrigin = Vector3d.Zero;
            Assert.True(Math.Abs(naryOver.Value(ref pOrigin) - 2.0) < 1e-12);
        }

        [Fact]
        public void DistanceFieldToSkeletalField_ZeroAndInfiniteFalloff_DoesNotReturnNaN()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };

            var skZero = new DistanceFieldToSkeletalField { DistanceField = sphere, FalloffDistance = 0.0 };
            Vector3d pSurf = new Vector3d(1.0, 0.0, 0.0);
            double v0 = skZero.Value(ref pSurf);
            Assert.False(double.IsNaN(v0));
            Assert.True(Math.Abs(v0 - DistanceFieldToSkeletalField.ZeroIsocontour) < 1e-12);

            var skInf = new DistanceFieldToSkeletalField {
                DistanceField = sphere,
                FalloffDistance = double.PositiveInfinity
            };
            Vector3d pOrigin = Vector3d.Zero;
            double vInf = skInf.Value(ref pOrigin);
            Assert.False(double.IsNaN(vInf));
        }

        [Fact]
        public void ImplicitAxisAlignedBox3d_AndImplicitBox3d_NanQueryOrBounds_ReturnsNaN()
        {
            var aabb = new ImplicitAxisAlignedBox3d { AABox = new AxisAlignedBox3d(-1.0, -1.0, -1.0, 1.0, 1.0, 1.0) };
            Vector3d pNan0 = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d pNan5 = new Vector3d(double.NaN, 5.0, 0.0);
            Assert.True(double.IsNaN(aabb.Value(ref pNan0)));
            Assert.True(double.IsNaN(aabb.Value(ref pNan5)));

            var aabbNan = new ImplicitAxisAlignedBox3d { AABox = new AxisAlignedBox3d(double.NaN, -1.0, -1.0, 1.0, 1.0, 1.0) };
            Vector3d pZero = Vector3d.Zero;
            Assert.True(double.IsNaN(aabbNan.Value(ref pZero)));

            var obox = new ImplicitBox3d { Box = new Box3d(Vector3d.Zero, Vector3d.One) };
            Assert.True(double.IsNaN(obox.Value(ref pNan0)));
            Assert.True(double.IsNaN(obox.Value(ref pNan5)));
        }

        [Fact]
        public void NegativeRadiusOffsetExtent_BoundsNotInvertedAndConsistentWithEmptySolid()
        {
            var unitSphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };

            var farSphere = new ImplicitSphere3d { Origin = new Vector3d(100.0, 0.0, 0.0), Radius = 1.0 };
            var eroded = new ImplicitOffset3d { A = farSphere, Offset = -2.0 };
            var unionEroded = new ImplicitUnion3d { A = unitSphere, B = eroded };
            Assert.True(unionEroded.Bounds().Max.x <= 1.0 + 1e-12);

            var negSphere = new ImplicitSphere3d { Origin = new Vector3d(100.0, 0.0, 0.0), Radius = -5.0 };
            var unionNegSphere = new ImplicitUnion3d { A = unitSphere, B = negSphere };
            Assert.True(unionNegSphere.Bounds().Max.x <= 1.0 + 1e-12);

            var negLine = new ImplicitLine3d {
                Segment = new Segment3d(Vector3d.Zero, Vector3d.AxisX),
                Radius = -5.0
            };
            Assert.Equal(0.0, negLine.Bounds().Volume);

            var negBox = new ImplicitBox3d { Box = new Box3d(Vector3d.Zero, new Vector3d(-1.0, 1.0, 1.0)) };
            Assert.Equal(0.0, negBox.Bounds().Volume);
        }

        [Fact]
        public void ImplicitShell3d_InvertedAndPartialNanIntervals_HandlesCleanly()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };

            var invShell = new ImplicitShell3d { A = sphere, Inside = new Interval1d(2.0, 1.0) };
            Vector3d pBelow = new Vector3d(3.0 - 1e-6, 0.0, 0.0);
            Vector3d pAt = new Vector3d(3.0, 0.0, 0.0);
            Assert.True(Math.Abs(invShell.Value(ref pAt) - invShell.Value(ref pBelow)) < 1e-3);
            Assert.Equal(0.0, invShell.Bounds().Volume);

            var nanShellA = new ImplicitShell3d { A = sphere, Inside = new Interval1d(double.NaN, 1.0) };
            Vector3d pOut = new Vector3d(3.0, 0.0, 0.0);
            Assert.True(double.IsNaN(nanShellA.Value(ref pOut)));

            var nanShellB = new ImplicitShell3d { A = sphere, Inside = new Interval1d(-0.5, double.NaN) };
            Vector3d pIn = Vector3d.Zero;
            Assert.True(double.IsNaN(nanShellB.Value(ref pIn)));
        }
    }
}
