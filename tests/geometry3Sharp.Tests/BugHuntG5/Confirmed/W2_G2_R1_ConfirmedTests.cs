using System;
using System.Collections.Generic;
using Xunit;
using g3;

namespace g3.Tests.BugHuntG5.Confirmed
{
    public class W2_G2_R1_ConfirmedTests
    {
        [Fact]
        public void SmoothUnion_SphereAndDenseGridOutside_PreservesInteriorSignAndValue()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var grid = new DenseGrid3f(4, 4, 4, 1.0f);
            var gridImplicit = new DenseGridTrilinearImplicit(grid, new Vector3d(5.0, 5.0, 5.0), 0.5);
            var smoothUnion = new ImplicitSmoothUnion3d { A = sphere, B = gridImplicit };

            Vector3d pt = Vector3d.Zero;
            double v = smoothUnion.Value(ref pt);
            Assert.True(MathUtil.IsFinite(v), "Expected finite value, got " + v);
            Assert.True(v < -0.9, "Expected strictly negative value near -1.0, got " + v);
            Assert.True(Math.Abs(v - (-1.0)) <= 1e-6, "Expected value near -1.0, got " + v);
        }

        [Fact]
        public void SmoothDifference_SphereMinusDenseGridOutside_PreservesInteriorSignAndValue()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var grid = new DenseGrid3f(4, 4, 4, 1.0f);
            var gridImplicit = new DenseGridTrilinearImplicit(grid, new Vector3d(5.0, 5.0, 5.0), 0.5);
            var smoothDiff = new ImplicitSmoothDifference3d { A = sphere, B = gridImplicit };

            Vector3d pt = Vector3d.Zero;
            double v = smoothDiff.Value(ref pt);
            Assert.True(MathUtil.IsFinite(v), "Expected finite value, got " + v);
            Assert.True(v < -0.9, "Expected strictly negative value near -1.0, got " + v);
            Assert.True(Math.Abs(v - (-1.0)) <= 1e-6, "Expected value near -1.0, got " + v);
        }

        [Fact]
        public void SmoothBooleanOps_SmallAndLargeRealisticScales_PreserveSignAndMagnitude()
        {
            Vector3d origin = Vector3d.Zero;

            var smallSphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1e-8 };
            var farSphere = new ImplicitSphere3d { Origin = new Vector3d(1e9, 0.0, 0.0), Radius = 1.0 };
            var smoothUnion = new ImplicitSmoothUnion3d { A = smallSphere, B = farSphere };
            double vUnion = smoothUnion.Value(ref origin);
            Assert.True(vUnion < -0.99e-8 && Math.Abs(vUnion - (-1e-8)) <= 1e-10,
                "SmoothUnion expected -1e-8, got " + vUnion);

            var largeSphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1e9 };
            var smoothInter = new ImplicitSmoothIntersection3d { A = largeSphere, B = smallSphere };
            double vInter = smoothInter.Value(ref origin);
            Assert.True(vInter < -0.99e-8 && Math.Abs(vInter - (-1e-8)) <= 1e-10,
                "SmoothIntersection expected -1e-8, got " + vInter);

            var nearbyTool = new ImplicitSphere3d { Origin = new Vector3d(1.0 + 1e-8, 0.0, 0.0), Radius = 1.0 };
            var smoothDiff = new ImplicitSmoothDifference3d { A = largeSphere, B = nearbyTool };
            double vDiff = smoothDiff.Value(ref origin);
            Assert.True(vDiff < -0.99e-8 && Math.Abs(vDiff - (-1e-8)) <= 1e-10,
                "SmoothDifference expected -1e-8, got " + vDiff);
        }

        [Fact]
        public void SmoothBooleanOps_WithEmptyAABox_ReturnsFiniteInsteadOfNaN()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var emptyBox = new ImplicitAxisAlignedBox3d { AABox = AxisAlignedBox3d.Empty };

            Vector3d ptIn = Vector3d.Zero;
            Vector3d ptOut = new Vector3d(2.0, 0.0, 0.0);

            double vUnion = new ImplicitSmoothUnion3d { A = sphere, B = emptyBox }.Value(ref ptIn);
            Assert.True(MathUtil.IsFinite(vUnion) && Math.Abs(vUnion - (-1.0)) <= 1e-9,
                "SmoothUnion with empty box expected -1.0, got " + vUnion);

            double vDiff = new ImplicitSmoothDifference3d { A = sphere, B = emptyBox }.Value(ref ptIn);
            Assert.True(MathUtil.IsFinite(vDiff) && Math.Abs(vDiff - (-1.0)) <= 1e-9,
                "SmoothDifference with empty box expected -1.0, got " + vDiff);

            double vInter = new ImplicitSmoothIntersection3d { A = sphere, B = emptyBox }.Value(ref ptOut);
            Assert.False(double.IsNaN(vInter), "SmoothIntersection with empty box returned NaN");
            Assert.True(vInter > 0.0, "SmoothIntersection with empty box expected positive, got " + vInter);
        }

        [Fact]
        public void HalfSpace_Bounds_ContainsSurfaceAndInteriorPoints()
        {
            var hs = new ImplicitHalfSpace3d { Origin = new Vector3d(4.0, 0.0, 0.0), Normal = Vector3d.AxisX };
            AxisAlignedBox3d b = hs.Bounds();

            Vector3d onPlane = new Vector3d(4.0, 1.0, 0.0);
            Vector3d inside = new Vector3d(3.0, 0.0, 0.0);

            Assert.True(b.Width > 0.0 && b.Height > 0.0 && b.Depth > 0.0,
                "Expected positive bounds dimensions, got " + b.Width + "x" + b.Height + "x" + b.Depth);
            Assert.True(b.Contains(onPlane), "Bounds should contain surface point " + onPlane);
            Assert.True(b.Contains(inside), "Bounds should contain interior point " + inside);
        }

        [Fact]
        public void IntersectionWithHalfSpace_Bounds_ContainsClippedHemisphere()
        {
            var sphere = new ImplicitSphere3d { Origin = new Vector3d(4.0, 0.0, 0.0), Radius = 1.0 };
            var hs = new ImplicitHalfSpace3d { Origin = new Vector3d(4.0, 0.0, 0.0), Normal = Vector3d.AxisX };

            var inter = new ImplicitIntersection3d { A = sphere, B = hs };
            var naryInter = new ImplicitNaryIntersection3d {
                Children = new List<BoundedImplicitFunction3d> { sphere, hs }
            };

            Vector3d interior = new Vector3d(3.5, 0.25, 0.25);
            Assert.True(inter.Value(ref interior) < 0.0);

            AxisAlignedBox3d b = inter.Bounds();
            AxisAlignedBox3d nb = naryInter.Bounds();
            Assert.True(b.Contains(interior), "Intersection bounds missed interior point; bounds=" + b);
            Assert.True(nb.Contains(interior), "NaryIntersection bounds missed interior point; bounds=" + nb);
            Assert.True(b.Width >= 1.0 - 1e-9, "Expected clipped hemisphere width >= 1.0, got " + b.Width);
        }

        [Fact]
        public void IntersectionWithHalfSpace_OffsetOriginOnSamePlane_BoundsNonEmpty()
        {
            var sphere = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var hs = new ImplicitHalfSpace3d { Origin = new Vector3d(0.0, 5.0, 0.0), Normal = Vector3d.AxisX };
            var inter = new ImplicitIntersection3d { A = sphere, B = hs };

            Vector3d interior = new Vector3d(-0.5, 0.0, 0.0);
            Assert.True(inter.Value(ref interior) < 0.0);
            Assert.True(inter.Bounds().Contains(interior),
                "Intersection bounds missed interior point; bounds=" + inter.Bounds());
        }

        [Fact]
        public void SmoothIntersection_Bounds_IsIntersectionNotUnion()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 2.0 };
            var sB = new ImplicitSphere3d { Origin = new Vector3d(2.0, 0.0, 0.0), Radius = 2.0 };
            var overlap = new ImplicitSmoothIntersection3d { A = sA, B = sB };
            AxisAlignedBox3d bOverlap = overlap.Bounds();
            Assert.True(bOverlap.Min.x >= -1e-12 && bOverlap.Max.x <= 2.0 + 1e-12,
                "Expected X bounds [0, 2], got [" + bOverlap.Min.x + ", " + bOverlap.Max.x + "]");

            var sC = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sD = new ImplicitSphere3d { Origin = new Vector3d(100.0, 0.0, 0.0), Radius = 1.0 };
            var disjoint = new ImplicitSmoothIntersection3d { A = sC, B = sD };
            AxisAlignedBox3d bDisjoint = disjoint.Bounds();
            Assert.True(bDisjoint.Width == 0.0 && bDisjoint.Height == 0.0 && bDisjoint.Depth == 0.0,
                "Expected empty bounds for disjoint intersection, got " + bDisjoint);
        }

        [Fact]
        public void SmoothDifference_Bounds_DoesNotExpandToIncludeDistantSubtrahend()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sB = new ImplicitSphere3d { Origin = new Vector3d(100.0, 0.0, 0.0), Radius = 1.0 };
            var diff = new ImplicitSmoothDifference3d { A = sA, B = sB };
            AxisAlignedBox3d b = diff.Bounds();
            Assert.True(b.Max.x <= 1.0 + 1e-12 && b.Width <= 2.0 + 1e-12,
                "Expected bounds within A [-1, 1], got " + b);
        }

        [Fact]
        public void ImplicitBlend3d_ZeroBlend_MatchesExactRFunctionFactor()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sB = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var blend = new ImplicitBlend3d { A = sA, B = sB, Blend = 0.0 };

            Vector3d pt = new Vector3d(101.0, 0.0, 0.0);
            double v = blend.Value(ref pt);
            double expected = 200.0 / 3.0;
            Assert.True(Math.Abs(v - expected) <= 1e-11,
                "Expected " + expected + ", got " + v);
        }

        [Fact]
        public void ImplicitBlend3d_Value_ContinuousAcrossSqrSum1e12()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sB = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var blend = new ImplicitBlend3d { A = sA, B = sB, Blend = 0.0 };

            Vector3d pt1 = new Vector3d(707107.0, 0.0, 0.0);
            Vector3d pt2 = new Vector3d(707108.0, 0.0, 0.0);
            double v1 = blend.Value(ref pt1);
            double v2 = blend.Value(ref pt2);
            Assert.True(Math.Abs(v2 - v1) <= 2.0,
                "Expected Lipschitz jump <= 2.0 across unit step, got " + (v2 - v1));
        }

        [Fact]
        public void ImplicitBlend3d_ZeroIsocontour_ContinuousWhenOtherPrimitiveAt1e6()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sB = new ImplicitSphere3d { Origin = new Vector3d(1e6 + 1.0, 0.0, 0.0), Radius = 1.0 };
            var blend = new ImplicitBlend3d {
                A = sA,
                B = sB,
                Blend = 100.0,
                WeightA = 100000.0,
                WeightB = 100000.0
            };

            Vector3d pt1 = new Vector3d(0.02, 0.0, 1.0);
            Vector3d pt2 = new Vector3d(-0.02, 0.0, 1.0);
            double v1 = blend.Value(ref pt1);
            double v2 = blend.Value(ref pt2);
            Assert.True(Math.Abs(v2 - v1) <= 0.1,
                "Expected continuous transition across 0.04 step, got v1=" + v1 + " v2=" + v2);
        }

        [Fact]
        public void ImplicitBlend3d_Bounds_ContainsBlendedInteriorPoints_DefaultParamsSmallScale()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.01 };
            var sB = new ImplicitSphere3d { Origin = new Vector3d(0.01, 0.0, 0.0), Radius = 0.01 };
            var blend = new ImplicitBlend3d { A = sA, B = sB };

            Vector3d pt = new Vector3d(0.0, 0.03, 0.0);
            double v = blend.Value(ref pt);
            Assert.True(v < 0.0, "Expected interior point with v < 0, got " + v);
            Assert.True(blend.Bounds().Contains(pt),
                "Bounds " + blend.Bounds() + " failed to contain interior point " + pt);
        }

        [Fact]
        public void ImplicitBlend3d_Bounds_ContainsBlendedInteriorPoints_LargeBlendWeight()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var sB = new ImplicitSphere3d { Origin = new Vector3d(1.0, 0.0, 0.0), Radius = 1.0 };
            var blend = new ImplicitBlend3d {
                A = sA,
                B = sB,
                Blend = 10.0,
                WeightA = 10.0,
                WeightB = 10.0
            };

            Vector3d pt = new Vector3d(0.0, 3.0, 0.0);
            double v = blend.Value(ref pt);
            Assert.True(v < 0.0, "Expected interior point with v < 0, got " + v);
            Assert.True(blend.Bounds().Contains(pt),
                "Bounds " + blend.Bounds() + " failed to contain interior point " + pt);
        }

        [Fact]
        public void ImplicitAxisAlignedBox3d_NaNQueryPoint_ReturnsNaN()
        {
            var box = new ImplicitAxisAlignedBox3d {
                AABox = new AxisAlignedBox3d(new Vector3d(-1.0, -1.0, -1.0), new Vector3d(1.0, 1.0, 1.0))
            };

            Vector3d p1 = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d p2 = new Vector3d(double.NaN, 3.0, 0.0);
            Vector3d p3 = new Vector3d(double.NaN, double.NaN, double.NaN);

            Assert.True(double.IsNaN(box.Value(ref p1)), "Expected NaN for p1, got " + box.Value(ref p1));
            Assert.True(double.IsNaN(box.Value(ref p2)), "Expected NaN for p2, got " + box.Value(ref p2));
            Assert.True(double.IsNaN(box.Value(ref p3)), "Expected NaN for p3, got " + box.Value(ref p3));
        }

        [Fact]
        public void ImplicitBox3d_NaNQueryPoint_ReturnsNaN()
        {
            var obox = new ImplicitBox3d {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            };

            Vector3d p1 = new Vector3d(double.NaN, 0.0, 0.0);
            Vector3d p2 = new Vector3d(double.NaN, 10.0, 10.0);

            Assert.True(double.IsNaN(obox.Value(ref p1)), "Expected NaN for p1, got " + obox.Value(ref p1));
            Assert.True(double.IsNaN(obox.Value(ref p2)), "Expected NaN for p2, got " + obox.Value(ref p2));
        }

        [Fact]
        public void ImplicitOffset3d_LargeNegativeOffset_BoundsNotInvertedAndDoesNotCorruptUnion()
        {
            var sA = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 };
            var eroded = new ImplicitOffset3d { A = sA, Offset = -2.0 };
            AxisAlignedBox3d eb = eroded.Bounds();

            bool isFiniteInverted = eb != AxisAlignedBox3d.Empty &&
                (eb.Min.x > eb.Max.x || eb.Min.y > eb.Max.y || eb.Min.z > eb.Max.z);
            Assert.False(isFiniteInverted, "Expected Empty or non-inverted bounds, got " + eb);

            var sB = new ImplicitSphere3d { Origin = new Vector3d(10.0, 10.0, 10.0), Radius = 1.0 };
            var union = new ImplicitUnion3d { A = eroded, B = sB };
            AxisAlignedBox3d ub = union.Bounds();
            Assert.True(ub.Min.x >= 9.0 - 1e-12 && ub.Max.x <= 11.0 + 1e-12,
                "Union bounds should equal B [9, 11], got " + ub);
        }

        [Fact]
        public void SkeletalRicciBlend_LargeBlendPower_DoesNotUnderflowOnZeroIsocontourOrOverflow()
        {
            var sNear = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 },
                FalloffDistance = 1.0
            };
            var sFar = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = new Vector3d(10.0, 0.0, 0.0), Radius = 1.0 },
                FalloffDistance = 1.0
            };

            var ricci = new SkeletalRicciBlend3d { A = sNear, B = sFar, BlendPower = 900.0 };
            var nary = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { sNear, sFar },
                BlendPower = 900.0
            };

            Vector3d onSurface = new Vector3d(1.0, 0.0, 0.0);
            double vRicci = ricci.Value(ref onSurface);
            double vNary = nary.Value(ref onSurface);
            Assert.True(Math.Abs(vRicci - DistanceFieldToSkeletalField.ZeroIsocontour) <= 1e-6,
                "Expected 0.421875, got " + vRicci);
            Assert.True(Math.Abs(vNary - DistanceFieldToSkeletalField.ZeroIsocontour) <= 1e-6,
                "Expected 0.421875, got " + vNary);

            var pointField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 0.0 };
            var ricciBig = new SkeletalRicciBlend3d { A = pointField, B = pointField, BlendPower = 200.0 };
            var naryBig = new SkeletalRicciNaryBlend3d {
                Children = new List<BoundedImplicitFunction3d> { pointField, pointField },
                BlendPower = 200.0
            };

            Vector3d pt100 = new Vector3d(100.0, 0.0, 0.0);
            double expected = 100.0 * Math.Pow(2.0, 1.0 / 200.0);
            double vRicciBig = ricciBig.Value(ref pt100);
            double vNaryBig = naryBig.Value(ref pt100);
            Assert.True(MathUtil.IsFinite(vRicciBig) && Math.Abs(vRicciBig - expected) <= 1e-3,
                "Expected " + expected + ", got " + vRicciBig);
            Assert.True(MathUtil.IsFinite(vNaryBig) && Math.Abs(vNaryBig - expected) <= 1e-3,
                "Expected " + expected + ", got " + vNaryBig);
        }

        [Fact]
        public void DistanceFieldToSkeletalField_ZeroFalloff_DoesNotReturnNaNOnSurface()
        {
            var df = new DistanceFieldToSkeletalField {
                DistanceField = new ImplicitSphere3d { Origin = Vector3d.Zero, Radius = 1.0 }
            };

            Vector3d onSurface = new Vector3d(1.0, 0.0, 0.0);
            double v = df.Value(ref onSurface);
            Assert.False(double.IsNaN(v), "Expected non-NaN on surface with FalloffDistance=0");
            Assert.True(v >= 0.0 && v <= 1.0, "Expected value in [0, 1], got " + v);
        }
    }
}
